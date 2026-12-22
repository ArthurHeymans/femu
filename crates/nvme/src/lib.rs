//! PCIe NVMe 1.4/2.0 controller model for UEFI boot firmware and Linux bring-up.
//!
//! Supports Admin queues (Identify Controller/Namespace/NSList, Create/Delete
//! I/O SQ/CQ, Set/Get Features, Get Log Page) and NVM I/O queues (Read, Write,
//! Flush) with PRP1, PRP2, and single-level PRP lists.
//!
//! Default construction via [`Nvme::new`] preserves instant, lenient semantics
//! for fast Linux/firmware boots. [`Nvme::with_config`] enables opt-in strict
//! spec validation, virtual-time `CSTS.RDY`/`CSTS.SHST` transitions,
//! multi-namespace geometries (including 4 KiB LBA and sparse NSIDs), and
//! real-world Linux `NVME_QUIRK_*` personalities.

#![forbid(unsafe_code)]

use femu_storage::tcg::{Direction, Rejected, SecuritySubsystem};
use std::any::Any;
use std::collections::BTreeMap;
use std::fmt;

use zerocopy::{
    FromBytes, FromZeros, Immutable, IntoBytes,
    little_endian::{U16, U32, U64},
};

use femu_bus::{
    Clock, Device, DmaBus, DmaConfig, DmaTranslator, DmaView, DmaViolation, IdentityDma, Ram, Width,
};
use femu_pci::{
    Bdf, CMD_MEM_ENABLE, DeviceViolation, EndpointViolation, Header, Identity, PciDma, PciEndpoint,
    PcieFunction, QuiesceIssue,
};

/// NVMe controller MMIO BAR0 size (16 KiB).
pub const BAR0_SIZE: u32 = 0x4000;

/// Default sector size in bytes (512 bytes, `2^9`).
const DEFAULT_LBA_SHIFT: u8 = 9;
const DEFAULT_SECTOR_SIZE: usize = 1 << DEFAULT_LBA_SHIFT;

// NVMe controller register offsets.
const REG_CAP_LO: u64 = 0x00;
const REG_CAP_HI: u64 = 0x04;
const REG_VS: u64 = 0x08;
const REG_INTMS: u64 = 0x0c;
const REG_INTMC: u64 = 0x10;
const REG_CC: u64 = 0x14;
const REG_CSTS: u64 = 0x1c;
const REG_AQA: u64 = 0x24;
const REG_ASQ_LO: u64 = 0x28;
const REG_ASQ_HI: u64 = 0x2c;
const REG_ACQ_LO: u64 = 0x30;
const REG_ACQ_HI: u64 = 0x34;
const REG_CRTO: u64 = 0x68;

// Admin opcodes.
const ADMIN_DELETE_SQ: u8 = 0x00;
const ADMIN_CREATE_SQ: u8 = 0x01;
const ADMIN_GET_LOG_PAGE: u8 = 0x02;
const ADMIN_DELETE_CQ: u8 = 0x04;
const ADMIN_CREATE_CQ: u8 = 0x05;
const ADMIN_IDENTIFY: u8 = 0x06;
const ADMIN_ABORT: u8 = 0x08;
const ADMIN_SET_FEATURES: u8 = 0x09;
const ADMIN_GET_FEATURES: u8 = 0x0a;
const ADMIN_ASYNC_EVENT: u8 = 0x0c;
const ADMIN_SECURITY_SEND: u8 = 0x81;
const ADMIN_SECURITY_RECEIVE: u8 = 0x82;

// NVM I/O opcodes.
const NVM_FLUSH: u8 = 0x00;
const NVM_WRITE: u8 = 0x01;
const NVM_READ: u8 = 0x02;

// NVMe CQE Status Field encodings (bits 31:17 of DW3, shifted down by 17).
// Bits 7:0 = SC, bits 10:8 = SCT, bit 14 = DNR.
const STATUS_SUCCESS: u16 = 0x0000;
const STATUS_INVALID_OPCODE: u16 = 0x0001;
const STATUS_INVALID_FIELD: u16 = 0x0002;
const STATUS_INVALID_FIELD_DNR: u16 = (1 << 14) | STATUS_INVALID_FIELD;
const STATUS_DATA_TRANSFER_ERROR: u16 = 0x0004;
const STATUS_INTERNAL_ERROR: u16 = 0x0006;
const STATUS_INVALID_NAMESPACE: u16 = 0x000b;
const STATUS_LBA_OUT_OF_RANGE: u16 = 0x0080;
const STATUS_INVALID_QUEUE_ID: u16 = 0x0101;
const STATUS_INVALID_QUEUE_SIZE: u16 = 0x0102;
const STATUS_INVALID_QUEUE_DELETION: u16 = 0x010c;
const STATUS_UNRECOVERED_READ_RETRYABLE: u16 = (2 << 8) | 0x81;
const STATUS_UNRECOVERED_READ_DNR: u16 = (1 << 14) | (2 << 8) | 0x81;

/// Which doorbell register was rung.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Doorbell {
    Sq,
    Cq,
}

impl fmt::Display for Doorbell {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Sq => f.write_str("SQ"),
            Self::Cq => f.write_str("CQ"),
        }
    }
}

/// An NVMe specification or DMA contract violation observed during emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NvmeViolation {
    Dma(DmaViolation),
    /// ASQ or ACQ written with width other than 32-bit DWORD when strict split-writes are required.
    Non32BitQueueBaseWrite {
        reg: &'static str,
        width: Width,
    },
    /// Controller enabled without writing both low and high 32-bit halves of ASQ or ACQ.
    PartialQueueBaseWrite {
        reg: &'static str,
    },
    /// High DWORD of ASQ or ACQ written before its low DWORD.
    QueueBaseWriteOrder {
        reg: &'static str,
    },
    /// ASQ or ACQ base address is not 4 KiB page-aligned.
    QueueBaseUnaligned {
        reg: &'static str,
        value: u64,
    },
    /// AQA, ASQ, or ACQ written while `CC.EN == 1` or `CSTS.RDY == 1`.
    RegisterWriteWhileEnabled {
        reg: &'static str,
    },
    /// Doorbell rung while controller is not genuinely ready.
    DoorbellWhileNotReady {
        qid: u16,
        kind: Doorbell,
    },
    /// Doorbell value >= queue size.
    DoorbellOutOfRange {
        qid: u16,
        kind: Doorbell,
        value: u16,
        queue_size: u16,
    },
    /// Doorbell rung for a non-existent queue.
    DoorbellInvalidQueue {
        qid: u16,
        kind: Doorbell,
    },
    /// PRP2, PRP-list entry, or queue creation PRP1 is not properly aligned.
    PrpUnaligned {
        label: &'static str,
        addr: u64,
    },
    /// Required PRP address is zero.
    PrpZeroAddress {
        label: &'static str,
    },
    /// Transfer size exceeds controller `MDTS`.
    MdtsExceeded {
        transfer_bytes: usize,
        max_bytes: usize,
    },
    /// `CC.EN=1` programmed with unsupported `IOSQES` or `IOCQES`.
    InvalidIoQueueEntrySize {
        iosqes: u8,
        iocqes: u8,
    },
    /// Attempted to delete an I/O CQ while an I/O SQ still references it.
    DeleteCqWithActiveSq {
        cqid: u16,
        sqid: u16,
    },
}

impl fmt::Display for NvmeViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dma(v) => write!(f, "{v}"),
            Self::Non32BitQueueBaseWrite { reg, width } => {
                write!(f, "NVMe {reg} written with non-32-bit width {width:?}")
            }
            Self::PartialQueueBaseWrite { reg } => {
                write!(f, "NVMe {reg} partially written before CC.EN=1")
            }
            Self::QueueBaseWriteOrder { reg } => {
                write!(f, "NVMe {reg} high DWORD written before low DWORD")
            }
            Self::QueueBaseUnaligned { reg, value } => {
                write!(f, "NVMe {reg} base {value:#x} is not 4 KiB aligned")
            }
            Self::RegisterWriteWhileEnabled { reg } => {
                write!(f, "NVMe {reg} written while controller enabled/ready")
            }
            Self::DoorbellWhileNotReady { qid, kind } => {
                write!(
                    f,
                    "NVMe {kind} doorbell qid={qid} rung while controller not ready"
                )
            }
            Self::DoorbellOutOfRange {
                qid,
                kind,
                value,
                queue_size,
            } => write!(
                f,
                "NVMe {kind} doorbell qid={qid} value {value} >= queue size {queue_size}"
            ),
            Self::DoorbellInvalidQueue { qid, kind } => {
                write!(f, "NVMe {kind} doorbell rung for non-existent qid={qid}")
            }
            Self::PrpUnaligned { label, addr } => {
                write!(f, "NVMe misaligned PRP ({label}): {addr:#x}")
            }
            Self::PrpZeroAddress { label } => {
                write!(f, "NVMe zero PRP address ({label})")
            }
            Self::MdtsExceeded {
                transfer_bytes,
                max_bytes,
            } => write!(
                f,
                "NVMe transfer {transfer_bytes} bytes exceeds MDTS limit {max_bytes} bytes"
            ),
            Self::InvalidIoQueueEntrySize { iosqes, iocqes } => write!(
                f,
                "NVMe CC.EN=1 with invalid IOSQES={iosqes} IOCQES={iocqes}"
            ),
            Self::DeleteCqWithActiveSq { cqid, sqid } => write!(
                f,
                "NVMe Delete CQ {cqid} attempted while SQ {sqid} is still bound"
            ),
        }
    }
}

impl DeviceViolation for NvmeViolation {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn dma(&self) -> Option<&DmaViolation> {
        match self {
            Self::Dma(violation) => Some(violation),
            _ => None,
        }
    }
}

/// Configuration for one NVMe namespace.
#[derive(Clone, Debug)]
pub struct NvmeNamespaceConfig {
    /// 1-based Namespace ID (sparse IDs such as NSID 2 without NSID 1 are supported).
    pub nsid: u32,
    /// Backing storage bytes (automatically padded to a multiple of the active LBA size).
    pub disk: Vec<u8>,
    /// Active LBA size exponent (`9` = 512 B, `12` = 4096 B).
    pub lba_shift: u8,
    /// Whether the namespace is active (inactive namespaces are omitted from CNS 0x02).
    pub active: bool,
    /// Optional LBA format table `(lbads_shift, metadata_bytes)`; if empty, uses `[(lba_shift, 0)]`.
    pub lba_formats: Vec<(u8, u16)>,
    /// Index into `lba_formats` reported in `FLBAS`.
    pub flbas_index: u8,
}

impl NvmeNamespaceConfig {
    /// Active 512-byte-sector namespace.
    pub fn new_512(nsid: u32, disk: Vec<u8>) -> Self {
        Self {
            nsid,
            disk,
            lba_shift: 9,
            active: true,
            lba_formats: vec![(9, 0)],
            flbas_index: 0,
        }
    }

    /// Active 4 KiB-sector namespace (advertising LBAF0=512 B, LBAF1=4096 B with FLBAS=1).
    pub fn new_4k(nsid: u32, disk: Vec<u8>) -> Self {
        Self {
            nsid,
            disk,
            lba_shift: 12,
            active: true,
            lba_formats: vec![(9, 0), (12, 0)],
            flbas_index: 1,
        }
    }

    /// Inactive namespace slot (counts toward `NN`, omitted from active list CNS `0x02`).
    pub fn inactive(nsid: u32) -> Self {
        Self {
            nsid,
            disk: Vec::new(),
            lba_shift: 9,
            active: false,
            lba_formats: vec![(9, 0)],
            flbas_index: 0,
        }
    }
}

/// Command error / quirk fault-injection settings.
#[derive(Clone, Debug, Default)]
pub struct NvmeFaultConfig {
    /// Number of initial NVM Read commands that fail with retryable Media Error (`DNR=0`, `SCT=2`, `SC=0x81`).
    pub retryable_media_errors: u32,
    /// If set, NVM Read commands targeting this NSID always fail with `DNR=1` Media Error.
    pub dnr_media_error_nsid: Option<u32>,
    /// Reject Identify CNS `0x02` (Active NSID List) with Invalid Field (`NVME_QUIRK_IDENTIFY_CNS` / NVMe 1.0).
    pub fail_identify_cns02: bool,
    /// Number of initial NVM I/O commands that return transient Internal Error (`DNR=0`, `SCT=0`, `SC=0x06`).
    pub transient_io_errors: u32,
}

/// Configuration & quirk personality for [`Nvme::with_config`].
#[derive(Clone, Debug)]
pub struct NvmeConfig {
    pub vendor: u16,
    pub device: u16,
    pub version: u32,
    pub model: String,
    pub serial: String,
    pub firmware: String,
    /// Zero-based `CAP.MQES` (default `255` = 256 entries; `1` models `NVME_QUIRK_QDEPTH_ONE`).
    pub mqes: u16,
    /// `CAP.DSTRD` doorbell stride exponent (`4 << dstrd` bytes).
    pub dstrd: u8,
    /// `CAP.TO` controller ready timeout in 500 ms units.
    pub cap_to: u8,
    /// Optional NVMe 2.0 `CRTO.CRWMT` (in 500 ms units). `Some(0)` models buggy drives reporting `CRTO=0`.
    pub crto_crwmt: Option<u16>,
    /// Identify Controller `MDTS` (`0` = unlimited, otherwise `2^mdts * 4 KiB`).
    pub mdts: u8,
    /// Optional PCI legacy interrupt pin (`Some(1)` = `INTA#`, `None` = polled-only).
    pub interrupt_pin: Option<u8>,
    /// DMA bus addressing policy (`BIT64` or `BIT32`).
    pub dma_config: DmaConfig,
    /// Enforce 32-bit ordered low-then-high writes to `ASQ` and `ACQ`.
    pub strict_32bit_queue_base: bool,
    /// Enforce strict PRP1/PRP2/PRP-list alignment, non-zero pointers, and `MDTS`.
    pub strict_prp: bool,
    /// Enforce controller lifecycle rules (no config writes while enabled, valid IOSQES/IOCQES, CQ delete order).
    pub strict_lifecycle: bool,
    /// Virtual-time delay from `CC.EN=1` until `CSTS.RDY=1` (honoring `CAP.TO`/`CRTO`).
    pub enable_delay_ns: u64,
    /// Virtual-time delay from `CC.EN=0` until `CSTS.RDY=0`.
    pub disable_delay_ns: u64,
    /// Virtual-time delay from `CC.SHN=1/2` until `CSTS.SHST=2`.
    pub shutdown_delay_ns: u64,
    /// Require clean `CC.SHN` -> `CSTS.SHST=2` shutdown in [`Nvme::check_quiesced`].
    pub require_clean_shutdown: bool,
    /// Command error injection settings.
    pub faults: NvmeFaultConfig,
    /// Opal security subsystem behind Security Send/Receive.
    pub security: Option<SecuritySubsystem>,
}

impl Default for NvmeConfig {
    fn default() -> Self {
        Self {
            vendor: 0x144d,
            device: 0xa808,
            version: 0x0001_0400,
            model: "FEMU NVMe SSD".to_owned(),
            serial: "FEMU-NVME-0001".to_owned(),
            firmware: "1.0".to_owned(),
            mqes: 255,
            dstrd: 0,
            cap_to: 0x14,
            crto_crwmt: None,
            mdts: 5,
            interrupt_pin: None,
            dma_config: DmaConfig::BIT64,
            strict_32bit_queue_base: false,
            strict_prp: false,
            strict_lifecycle: false,
            enable_delay_ns: 0,
            disable_delay_ns: 0,
            shutdown_delay_ns: 0,
            require_clean_shutdown: false,
            faults: NvmeFaultConfig::default(),
            security: None,
        }
    }
}

impl NvmeConfig {
    /// Strict spec-enforcing NVMe 1.4 configuration.
    ///
    /// Note: `strict_32bit_queue_base` stays `false` by default because the NVMe
    /// specification permits 64-bit and high-first DWORD writes to `ASQ`/`ACQ`;
    /// enable it explicitly to test controllers with a split low-first quirk.
    pub fn strict() -> Self {
        Self {
            strict_32bit_queue_base: false,
            strict_prp: true,
            strict_lifecycle: true,
            require_clean_shutdown: true,
            ..Self::default()
        }
    }
}

#[derive(Clone, Debug)]
struct NamespaceState {
    disk: Vec<u8>,
    lba_shift: u8,
    active: bool,
    lba_formats: Vec<(u8, u16)>,
    flbas_index: u8,
}

impl NamespaceState {
    fn from_config(mut cfg: NvmeNamespaceConfig) -> Self {
        let block_size = 1usize << cfg.lba_shift;
        if cfg.active {
            if cfg.disk.is_empty() {
                cfg.disk.resize(block_size * 256, 0);
            } else if !cfg.disk.len().is_multiple_of(block_size) {
                let rem = block_size - (cfg.disk.len() % block_size);
                cfg.disk.resize(cfg.disk.len() + rem, 0);
            }
        }
        let lba_formats = if cfg.lba_formats.is_empty() {
            vec![(cfg.lba_shift, 0)]
        } else {
            cfg.lba_formats
        };
        Self {
            disk: cfg.disk,
            lba_shift: cfg.lba_shift,
            active: cfg.active,
            lba_formats,
            flbas_index: cfg.flbas_index,
        }
    }

    fn block_size(&self) -> usize {
        1usize << self.lba_shift
    }
}

#[derive(Clone, Debug)]
struct SubQueue {
    base: u64,
    size: u16,
    head: u16,
    tail: u16,
    cqid: u16,
}

#[derive(Clone, Debug)]
struct CompQueue {
    base: u64,
    size: u16,
    head: u16,
    tail: u16,
    phase: bool,
    irq_vector: Option<u16>,
}

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
struct Submission {
    opcode: u8,
    flags: u8,
    cid: U16,
    nsid: U32,
    _reserved: U64,
    metadata: U64,
    prp1: U64,
    prp2: U64,
    cdw10: U32,
    cdw11: U32,
    cdw12: U32,
    _cdw13_15: [U32; 3],
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct Completion {
    result: U32,
    _reserved: U32,
    sq_head: U16,
    sqid: U16,
    cid: U16,
    status_and_phase: U16,
}

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
struct IdentifyController {
    vendor: U16,
    subsystem_vendor: U16,
    serial: [u8; 20],
    model: [u8; 40],
    firmware: [u8; 8],
    _unused72: [u8; 5],
    mdts: u8,
    controller_id: U16,
    version: U32,
    _unused84: [u8; 256 - 84],
    optional_admin_commands: U16,
    _unused258: [u8; 512 - 258],
    sq_entry_size: u8,
    cq_entry_size: u8,
    _unused514: U16,
    namespace_count: U32,
    _unused520: [u8; 4096 - 520],
}

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
struct LbaFormat {
    metadata_size: U16,
    data_size_log2: u8,
    relative_performance: u8,
}

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
struct IdentifyNamespace {
    size: U64,
    capacity: U64,
    utilization: U64,
    features: u8,
    last_format: u8,
    active_format: u8,
    _unused27: [u8; 128 - 27],
    formats: [LbaFormat; 16],
    _unused192: [u8; 4096 - 192],
}

/// Ordered 32-bit low-then-high write state for `ASQ` and `ACQ`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum QBase {
    Unset,
    LoOnly(u32),
    Ready(u64),
}

impl QBase {
    const fn addr(self) -> u64 {
        match self {
            Self::Unset => 0,
            Self::LoOnly(lo) => lo as u64,
            Self::Ready(addr) => addr,
        }
    }

    fn write_lo(&mut self, lo: u32) {
        *self = Self::LoOnly(lo);
    }

    fn write_hi(
        &mut self,
        hi: u32,
        reg: &'static str,
        strict: bool,
        violations: &mut Vec<NvmeViolation>,
    ) {
        match *self {
            Self::Unset => {
                if strict {
                    violations.push(NvmeViolation::QueueBaseWriteOrder { reg });
                }
                *self = Self::Ready(u64::from(hi) << 32);
            }
            Self::LoOnly(lo) => {
                *self = Self::Ready(u64::from(lo) | (u64::from(hi) << 32));
            }
            Self::Ready(prev) => {
                *self = Self::Ready((prev & 0xffff_ffff) | (u64::from(hi) << 32));
            }
        }
    }

    fn write_u64(&mut self, value: u64) {
        *self = Self::Ready(value);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ShutdownKind {
    Clean,
    Unclean,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CtrlState {
    /// Never enabled since reset.
    Reset,
    /// `CC.EN=1` written, waiting for `CSTS.RDY=1`.
    Enabling { ready_at_ns: u64 },
    /// `CSTS.RDY=1`, accepting admin and I/O commands.
    Ready,
    /// `CC.SHN=1/2` written, waiting for `CSTS.SHST=2`.
    ShuttingDown { complete_at_ns: u64 },
    /// `CSTS.SHST=2` reached; awaiting `CC.EN=0` disable.
    ShutdownComplete,
    /// `CC.EN=0` written, waiting for `CSTS.RDY=0`.
    Disabling {
        disabled_at_ns: u64,
        shutdown: ShutdownKind,
    },
    /// Disabled after clean `CC.SHN -> CSTS.SHST=2`.
    DisabledClean,
    /// Disabled after being enabled without completing `CC.SHN`.
    DisabledUnclean,
}

/// NVMe controller state + PCIe configuration space + backing namespaces.
pub struct Nvme {
    pub pci: PcieFunction,
    config: NvmeConfig,
    clock: Option<Clock>,
    namespaces: BTreeMap<u32, NamespaceState>,
    intms: u32,
    cc: u32,
    csts: u32,
    aqa: u32,
    asq: QBase,
    acq: QBase,
    state: CtrlState,
    sqs: BTreeMap<u16, SubQueue>,
    cqs: BTreeMap<u16, CompQueue>,
    pending: bool,
    /// Interrupt-enabled completion posted since the last MSI.
    pub msi_pending: bool,
    pub reads: u64,
    pub writes: u64,
    pub retries_injected: u64,
    pub dnr_errors_injected: u64,
    dma: DmaBus,
    violations: Vec<NvmeViolation>,
}

impl Nvme {
    /// Distinguish drives attached to different sockets across resets.
    pub fn with_serial(mut self, serial: String) -> Self {
        self.config.serial = serial;
        self
    }

    /// Creates a new default NVMe controller backed by a single 512-byte-sector
    /// namespace (NSID 1), padded to a 512-byte multiple.
    pub fn new(mut disk: Vec<u8>) -> Self {
        if disk.is_empty() {
            disk.resize(DEFAULT_SECTOR_SIZE * 2048, 0);
        } else if !disk.len().is_multiple_of(DEFAULT_SECTOR_SIZE) {
            let rem = DEFAULT_SECTOR_SIZE - (disk.len() % DEFAULT_SECTOR_SIZE);
            disk.resize(disk.len() + rem, 0);
        }
        Self::with_config(
            NvmeConfig::default(),
            vec![NvmeNamespaceConfig::new_512(1, disk)],
            None,
        )
    }

    /// Creates an NVMe controller backed by a single 512-byte-sector namespace
    /// with PCI `INTA#` enabled for interrupt-driven OS drivers.
    pub fn new_with_intx(mut disk: Vec<u8>) -> Self {
        if disk.is_empty() {
            disk.resize(DEFAULT_SECTOR_SIZE * 2048, 0);
        } else if !disk.len().is_multiple_of(DEFAULT_SECTOR_SIZE) {
            let rem = DEFAULT_SECTOR_SIZE - (disk.len() % DEFAULT_SECTOR_SIZE);
            disk.resize(disk.len() + rem, 0);
        }
        let cfg = NvmeConfig {
            interrupt_pin: Some(1),
            ..NvmeConfig::default()
        };
        Self::with_config(cfg, vec![NvmeNamespaceConfig::new_512(1, disk)], None)
    }

    /// Creates an NVMe controller with custom configuration, namespaces, and optional virtual clock.
    pub fn with_config(
        config: NvmeConfig,
        namespaces: Vec<NvmeNamespaceConfig>,
        clock: Option<Clock>,
    ) -> Self {
        let pci = Self::endpoint(&config);
        let mut ns_map = BTreeMap::new();
        for ns in namespaces {
            ns_map.insert(ns.nsid, NamespaceState::from_config(ns));
        }
        let dma = DmaBus::new(config.dma_config);
        Self {
            pci,
            config,
            clock,
            namespaces: ns_map,
            intms: 0,
            cc: 0,
            csts: 0,
            aqa: 0,
            asq: QBase::Unset,
            acq: QBase::Unset,
            state: CtrlState::Reset,
            sqs: BTreeMap::new(),
            cqs: BTreeMap::new(),
            pending: false,
            msi_pending: false,
            reads: 0,
            writes: 0,
            retries_injected: 0,
            dnr_errors_injected: 0,
            dma,
            violations: Vec::new(),
        }
    }

    fn endpoint(config: &NvmeConfig) -> PcieFunction {
        let mut pci = PcieFunction::new(Identity {
            vendor: config.vendor,
            device: config.device,
            revision: 0x00,
            class: 0x01_08_02,
            header_type: 0x00,
        });
        pci.header.set_mmio64_bar(0, BAR0_SIZE, false);
        for i in 2..6 {
            pci.header.set_unused_bar(i);
        }
        let subsys = u32::from(config.vendor) | (u32::from(config.device) << 16);
        pci.header.write(0x2c, Width::B4, u64::from(subsys));
        if let Some(pin) = config.interrupt_pin {
            pci.header.interrupt_pin.set(pin);
        }

        pci
    }

    /// Returns the enabled BAR0 MMIO base address, if Memory Space Enable (bit 1) is set.
    pub fn bar0(&self) -> Option<u64> {
        let cmd = self.pci.header.command.get();
        if cmd & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let lo = u64::from(self.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.pci.header.bar[1].get());
        let addr = lo | (hi << 32);
        if addr == 0 || addr == 0xffff_c000 || addr == 0xffff_ffff_ffff_c000 {
            return None;
        }
        Some(addr)
    }

    pub fn has_pending(&self) -> bool {
        self.pending
    }

    /// Returns a copy of NSID 1's backing disk bytes (or empty if NSID 1 does not exist).
    pub fn disk_bytes(&self) -> Vec<u8> {
        self.namespaces
            .get(&1)
            .map(|ns| ns.disk.clone())
            .unwrap_or_default()
    }

    /// Returns a copy of the given namespace's backing disk bytes.
    pub fn namespace_bytes(&self, nsid: u32) -> Option<Vec<u8>> {
        self.namespaces.get(&nsid).map(|ns| ns.disk.clone())
    }

    pub fn dma_violations(&self) -> &[DmaViolation] {
        self.dma.violations()
    }

    /// Drains all controller and DMA violations recorded so far.
    pub fn take_violations(&mut self) -> Vec<NvmeViolation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(
            self.dma
                .take_violations()
                .into_iter()
                .map(NvmeViolation::Dma),
        );
        out
    }

    /// Arms or disarms the post-handoff DMA trap on this controller's [`DmaBus`].
    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    /// Verifies that the controller is completely quiesced for OS handoff.
    pub fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        self.tick_clock();
        let mut errs = Vec::new();
        if self.cc & 1 != 0 {
            errs.push(format!("CC.EN still set (CC={:#x})", self.cc));
        }
        if self.csts & 1 != 0 {
            errs.push(format!("CSTS.RDY still set (CSTS={:#x})", self.csts));
        }
        if self.pci.header.command.get() & 0x04 != 0 {
            errs.push(format!(
                "PCI Bus Master Enable still set (CMD={:#x})",
                self.pci.header.command.get()
            ));
        }
        if self.pending {
            errs.push("controller still has pending submission queue work".to_owned());
        }
        if self.config.require_clean_shutdown && self.state == CtrlState::DisabledUnclean {
            errs.push(
                "controller was disabled without completing CC.SHN -> CSTS.SHST=2 shutdown"
                    .to_owned(),
            );
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    /// Earliest virtual timestamp (ns) at which a controller state transition completes.
    pub fn next_event_ns(&self) -> Option<u64> {
        match self.state {
            CtrlState::Enabling { ready_at_ns } => Some(ready_at_ns),
            CtrlState::ShuttingDown { complete_at_ns } => Some(complete_at_ns),
            CtrlState::Disabling { disabled_at_ns, .. } => Some(disabled_at_ns),
            CtrlState::Reset
            | CtrlState::Ready
            | CtrlState::ShutdownComplete
            | CtrlState::DisabledClean
            | CtrlState::DisabledUnclean => None,
        }
    }

    /// Advances any virtual-time state transitions (enable, shutdown, disable).
    pub fn tick_clock(&mut self) {
        let Some(now) = self.clock.as_ref().map(Clock::now) else {
            return;
        };
        match self.state {
            CtrlState::Enabling { ready_at_ns } => {
                if now >= ready_at_ns {
                    self.finish_enable();
                }
            }
            CtrlState::ShuttingDown { complete_at_ns } => {
                if now >= complete_at_ns {
                    self.state = CtrlState::ShutdownComplete;
                    self.csts = (self.csts & !0x0c) | (2 << 2);
                }
            }
            CtrlState::Disabling {
                disabled_at_ns,
                shutdown,
            } => {
                if now >= disabled_at_ns {
                    self.state = match shutdown {
                        ShutdownKind::Clean => CtrlState::DisabledClean,
                        ShutdownKind::Unclean => CtrlState::DisabledUnclean,
                    };
                    self.csts = 0;
                    self.reset_queues();
                }
            }
            CtrlState::Reset
            | CtrlState::Ready
            | CtrlState::ShutdownComplete
            | CtrlState::DisabledClean
            | CtrlState::DisabledUnclean => {}
        }
    }

    const MAX_COMMANDS_PER_TICK: usize = 64;

    fn max_queue_entries(&self) -> u16 {
        self.config.mqes.saturating_add(1).max(2)
    }

    fn cap(&self) -> u64 {
        let mut cap = u64::from(self.config.mqes)
            | (1u64 << 16)
            | (u64::from(self.config.cap_to) << 24)
            | (u64::from(self.config.dstrd & 0x0f) << 32)
            | (1u64 << 37);
        if self.config.crto_crwmt.is_some() {
            cap |= 1u64 << 59;
        }
        cap
    }

    fn reset_queues(&mut self) {
        self.sqs.clear();
        self.cqs.clear();
        self.pending = false;
        self.msi_pending = false;
        // NVMe Controller Reset (CC.EN 1->0) preserves AQA, ASQ, and ACQ.
    }

    fn finish_enable(&mut self) {
        let asqs = (((self.aqa & 0x0fff) as u16) + 1).max(2);
        let acqs = ((((self.aqa >> 16) & 0x0fff) as u16) + 1).max(2);
        self.sqs.insert(
            0,
            SubQueue {
                base: self.asq.addr() & !0xfff,
                size: asqs,
                head: 0,
                tail: 0,
                cqid: 0,
            },
        );
        self.cqs.insert(
            0,
            CompQueue {
                base: self.acq.addr() & !0xfff,
                size: acqs,
                head: 0,
                tail: 0,
                phase: true,
                irq_vector: Some(0),
            },
        );
        self.state = CtrlState::Ready;
        self.csts = 1;
    }

    fn begin_enable(&mut self) {
        if self.config.strict_32bit_queue_base {
            if !matches!(self.asq, QBase::Ready(_)) {
                self.violations
                    .push(NvmeViolation::PartialQueueBaseWrite { reg: "ASQ" });
            }
            if !matches!(self.acq, QBase::Ready(_)) {
                self.violations
                    .push(NvmeViolation::PartialQueueBaseWrite { reg: "ACQ" });
            }
        }
        if self.config.strict_32bit_queue_base || self.config.strict_prp {
            let asq = self.asq.addr();
            if asq & 0xfff != 0 {
                self.violations.push(NvmeViolation::QueueBaseUnaligned {
                    reg: "ASQ",
                    value: asq,
                });
            }
            let acq = self.acq.addr();
            if acq & 0xfff != 0 {
                self.violations.push(NvmeViolation::QueueBaseUnaligned {
                    reg: "ACQ",
                    value: acq,
                });
            }
        }
        if self.config.strict_lifecycle {
            let iosqes = ((self.cc >> 16) & 0xf) as u8;
            let iocqes = ((self.cc >> 20) & 0xf) as u8;
            if iosqes != 6 || iocqes != 4 {
                self.violations
                    .push(NvmeViolation::InvalidIoQueueEntrySize { iosqes, iocqes });
            }
        }

        if let Some(clock) = self.clock.as_ref()
            && self.config.enable_delay_ns > 0
        {
            let ready_at_ns = clock.now().saturating_add(self.config.enable_delay_ns);
            self.state = CtrlState::Enabling { ready_at_ns };
            self.csts = 0;
        } else {
            self.finish_enable();
        }
    }

    fn begin_disable(&mut self) {
        let shutdown = if self.state == CtrlState::ShutdownComplete {
            ShutdownKind::Clean
        } else {
            ShutdownKind::Unclean
        };
        if let Some(clock) = self.clock.as_ref()
            && self.config.disable_delay_ns > 0
        {
            let disabled_at_ns = clock.now().saturating_add(self.config.disable_delay_ns);
            self.state = CtrlState::Disabling {
                disabled_at_ns,
                shutdown,
            };
        } else {
            self.state = match shutdown {
                ShutdownKind::Clean => CtrlState::DisabledClean,
                ShutdownKind::Unclean => CtrlState::DisabledUnclean,
            };
            self.csts = 0;
            self.reset_queues();
        }
    }

    fn begin_shutdown(&mut self) {
        if let Some(clock) = self.clock.as_ref()
            && self.config.shutdown_delay_ns > 0
        {
            let complete_at_ns = clock.now().saturating_add(self.config.shutdown_delay_ns);
            self.csts = (self.csts & !0x0c) | (1 << 2);
            self.state = CtrlState::ShuttingDown { complete_at_ns };
        } else {
            self.csts = (self.csts & !0x0c) | (2 << 2);
            self.state = CtrlState::ShutdownComplete;
        }
    }

    /// Processes pending submission queue entries using DMA against `ram`
    /// with identity address translation.
    pub fn process(&mut self, ram: &mut Ram) {
        self.process_dma(ram, &IdentityDma);
    }

    /// Returns whether any interrupt-enabled completion queue has unconsumed
    /// entries and legacy pin interrupt vector 0 is unmasked in `INTMS`.
    pub fn interrupt_pending(&self) -> bool {
        if self.state != CtrlState::Ready || (self.intms & 1) != 0 {
            return false;
        }
        self.cqs
            .values()
            .any(|cq| cq.irq_vector.is_some() && cq.head != cq.tail)
    }

    /// Processes up to `Self::MAX_COMMANDS_PER_TICK` pending submission queue
    /// entries using [`DmaBus`] against `ram`, translating device IOVAs through
    /// `xlat`. Returns early if PCI Bus Master Enable is off.
    pub fn process_dma(&mut self, ram: &mut Ram, xlat: &impl DmaTranslator) {
        self.tick_clock();
        if !self.pending || self.state != CtrlState::Ready {
            return;
        }
        if self.pci.header.command.get() & 0x4 == 0 {
            return;
        }
        self.pending = false;
        let mut dma_bus = std::mem::take(&mut self.dma);
        {
            let mut dma = dma_bus.view(ram, xlat);
            let qids: Vec<u16> = self.sqs.keys().copied().collect();
            let mut budget = Self::MAX_COMMANDS_PER_TICK;
            for qid in qids {
                while budget > 0 {
                    let (sq_base, sq_head, sq_size, cqid) = match self.sqs.get(&qid) {
                        Some(sq) if sq.size > 0 && sq.head != sq.tail && sq.tail < sq.size => {
                            (sq.base, sq.head, sq.size, sq.cqid)
                        }
                        _ => break,
                    };
                    if self.cq_full(cqid) {
                        break;
                    }
                    budget -= 1;
                    let mut sqe = Submission::new_zeroed();
                    let ok = sq_base
                        .checked_add(u64::from(sq_head) * size_of::<Submission>() as u64)
                        .is_some_and(|sqe_addr| {
                            dma.read_bytes("nvme_sqe", sqe_addr, 4, sqe.as_mut_bytes())
                        });
                    let next_head = (sq_head + 1) % sq_size;
                    if let Some(sq) = self.sqs.get_mut(&qid) {
                        sq.head = next_head;
                    }
                    if !ok {
                        continue;
                    }
                    let (status, dw0) = if qid == 0 {
                        self.exec_admin(&sqe, &mut dma)
                    } else {
                        self.exec_nvm(&sqe, &mut dma)
                    };
                    if let Some(status) = status {
                        self.post_cqe(
                            &mut dma,
                            cqid,
                            Completion {
                                result: dw0.into(),
                                _reserved: U32::ZERO,
                                sq_head: next_head.into(),
                                sqid: qid.into(),
                                cid: sqe.cid,
                                status_and_phase: (status << 1).into(),
                            },
                        );
                    }
                }
            }
        }
        self.dma = dma_bus;
        if self.sqs.values().any(|sq| {
            sq.size > 0 && sq.head != sq.tail && sq.tail < sq.size && !self.cq_full(sq.cqid)
        }) {
            self.pending = true;
        }
    }

    fn cq_full(&self, cqid: u16) -> bool {
        self.cqs
            .get(&cqid)
            .is_some_and(|cq| cq.size > 0 && (cq.tail + 1) % cq.size == cq.head)
    }

    fn post_cqe<T: DmaTranslator>(
        &mut self,
        dma: &mut DmaView<'_, T>,
        cqid: u16,
        mut cqe: Completion,
    ) {
        let Some(cq) = self.cqs.get_mut(&cqid) else {
            return;
        };
        if cq.size == 0 {
            return;
        }
        let next_tail = (cq.tail + 1) % cq.size;
        if next_tail == cq.head {
            return;
        }
        let Some(cqe_addr) = cq
            .base
            .checked_add(u64::from(cq.tail) * size_of::<Completion>() as u64)
        else {
            return;
        };
        cqe.status_and_phase |= u16::from(cq.phase);
        if !dma.write_bytes("nvme_cqe", cqe_addr, 4, cqe.as_bytes()) {
            return;
        }
        if cq.irq_vector == Some(0) && self.pci.msi_message().is_some() {
            self.msi_pending = true;
        }
        cq.tail = next_tail;
        if cq.tail == 0 {
            cq.phase = !cq.phase;
        }
    }

    fn max_nsid(&self) -> u32 {
        self.namespaces.keys().next_back().copied().unwrap_or(0)
    }

    fn exec_admin<T: DmaTranslator>(
        &mut self,
        sqe: &Submission,
        dma: &mut DmaView<'_, T>,
    ) -> (Option<u16>, u32) {
        let opcode = sqe.opcode;
        let nsid = sqe.nsid.get();
        let prp1 = sqe.prp1.get();
        let prp2 = sqe.prp2.get();
        let cdw10 = sqe.cdw10.get();
        let cdw11 = sqe.cdw11.get();

        match opcode {
            ADMIN_IDENTIFY => {
                let cns = cdw10 & 0xff;
                let mut buf = [0u8; 4096];
                match cns {
                    0x01 => {
                        let id: &mut IdentifyController = zerocopy::transmute_mut!(&mut buf);
                        id.vendor.set(self.config.vendor);
                        id.subsystem_vendor = id.vendor;
                        write_ascii(&mut id.serial, self.config.serial.as_bytes());
                        write_ascii(&mut id.model, self.config.model.as_bytes());
                        write_ascii(&mut id.firmware, self.config.firmware.as_bytes());
                        id.mdts = self.config.mdts;
                        id.version.set(self.config.version);
                        // OACS bit 0: Security Send and Receive.
                        id.optional_admin_commands
                            .set(u16::from(self.config.security.is_some()));
                        id.sq_entry_size = 0x66; // Required and maximum sizes are 2^6 bytes.
                        id.cq_entry_size = 0x44;
                        id.namespace_count.set(self.max_nsid());
                        let subnqn = format!(
                            "nqn.2014-08.org.nvmexpress:femu-{}",
                            self.config.serial.trim()
                        );
                        let nqn_bytes = subnqn.as_bytes();
                        let len = nqn_bytes.len().min(255);
                        buf[768..768 + len].copy_from_slice(&nqn_bytes[..len]);
                    }
                    0x00 => {
                        let max_nn = self.max_nsid();
                        if nsid == 0 || (self.config.strict_lifecycle && nsid > max_nn) {
                            return (Some(STATUS_INVALID_NAMESPACE), 0);
                        }
                        if let Some(ns) = self.namespaces.get(&nsid)
                            && ns.active
                        {
                            let id: &mut IdentifyNamespace = zerocopy::transmute_mut!(&mut buf);
                            id.size.set((ns.disk.len() / ns.block_size()) as u64);
                            id.capacity = id.size;
                            id.utilization = id.size;
                            id.last_format =
                                ns.lba_formats.len().min(id.formats.len()).saturating_sub(1) as u8;
                            id.active_format = ns.flbas_index & 0x0f;
                            for (entry, &(lbads, ms)) in id.formats.iter_mut().zip(&ns.lba_formats)
                            {
                                entry.metadata_size.set(ms);
                                entry.data_size_log2 = lbads;
                            }
                        }
                    }
                    0x02 => {
                        if self.config.faults.fail_identify_cns02 {
                            return (Some(STATUS_INVALID_FIELD), 0);
                        }
                        if nsid >= 0xffff_fffe {
                            return (Some(STATUS_INVALID_NAMESPACE), 0);
                        }
                        let ids: &mut [U32; 1024] = zerocopy::transmute_mut!(&mut buf);
                        let active = self
                            .namespaces
                            .range(nsid + 1..)
                            .filter(|(_, ns)| ns.active);
                        for (slot, (&id, _)) in ids.iter_mut().zip(active) {
                            slot.set(id);
                        }
                    }
                    _ => {}
                }
                if !dma_write_prp(
                    dma,
                    prp1,
                    prp2,
                    &buf,
                    self.config.strict_prp,
                    &mut self.violations,
                ) {
                    return (Some(STATUS_DATA_TRANSFER_ERROR), 0);
                }
                (Some(STATUS_SUCCESS), 0)
            }
            ADMIN_CREATE_CQ => {
                let qid = (cdw10 & 0xffff) as u16;
                let size = ((cdw10 >> 16) & 0xffff) + 1;
                if qid == 0 || size < 2 || size > u32::from(self.max_queue_entries()) {
                    return (Some(STATUS_INVALID_QUEUE_SIZE), 0);
                }
                if self.cqs.contains_key(&qid) {
                    return (Some(STATUS_INVALID_QUEUE_ID), 0);
                }
                if self.config.strict_prp {
                    if prp1 == 0 {
                        self.violations
                            .push(NvmeViolation::PrpZeroAddress { label: "create_cq" });
                        return (Some(STATUS_INVALID_FIELD), 0);
                    }
                    if prp1 & 0xfff != 0 {
                        self.violations.push(NvmeViolation::PrpUnaligned {
                            label: "create_cq",
                            addr: prp1,
                        });
                        return (Some(STATUS_INVALID_FIELD), 0);
                    }
                }
                self.cqs.insert(
                    qid,
                    CompQueue {
                        base: prp1 & !0xfff,
                        size: size as u16,
                        head: 0,
                        tail: 0,
                        phase: true,
                        irq_vector: (cdw11 & 0x2 != 0).then_some((cdw11 >> 16) as u16),
                    },
                );
                (Some(STATUS_SUCCESS), 0)
            }
            ADMIN_CREATE_SQ => {
                let qid = (cdw10 & 0xffff) as u16;
                let size = ((cdw10 >> 16) & 0xffff) + 1;
                let cqid = (cdw11 >> 16) as u16;
                if qid == 0 || size < 2 || size > u32::from(self.max_queue_entries()) {
                    return (Some(STATUS_INVALID_QUEUE_SIZE), 0);
                }
                if !self.cqs.contains_key(&cqid) || self.sqs.contains_key(&qid) {
                    return (Some(STATUS_INVALID_QUEUE_ID), 0);
                }
                if self.config.strict_prp {
                    if prp1 == 0 {
                        self.violations
                            .push(NvmeViolation::PrpZeroAddress { label: "create_sq" });
                        return (Some(STATUS_INVALID_FIELD), 0);
                    }
                    if prp1 & 0xfff != 0 {
                        self.violations.push(NvmeViolation::PrpUnaligned {
                            label: "create_sq",
                            addr: prp1,
                        });
                        return (Some(STATUS_INVALID_FIELD), 0);
                    }
                }
                self.sqs.insert(
                    qid,
                    SubQueue {
                        base: prp1 & !0xfff,
                        size: size as u16,
                        head: 0,
                        tail: 0,
                        cqid,
                    },
                );
                (Some(STATUS_SUCCESS), 0)
            }
            ADMIN_DELETE_SQ => {
                let qid = (cdw10 & 0xffff) as u16;
                if qid == 0 || !self.sqs.contains_key(&qid) {
                    return (Some(STATUS_INVALID_QUEUE_ID), 0);
                }
                self.sqs.remove(&qid);
                (Some(STATUS_SUCCESS), 0)
            }
            ADMIN_DELETE_CQ => {
                let qid = (cdw10 & 0xffff) as u16;
                if qid == 0 || !self.cqs.contains_key(&qid) {
                    return (Some(STATUS_INVALID_QUEUE_ID), 0);
                }
                if let Some((&sqid, _)) = self.sqs.iter().find(|(_, sq)| sq.cqid == qid) {
                    if self.config.strict_lifecycle {
                        self.violations
                            .push(NvmeViolation::DeleteCqWithActiveSq { cqid: qid, sqid });
                    }
                    return (Some(STATUS_INVALID_QUEUE_DELETION), 0);
                }
                self.cqs.remove(&qid);
                (Some(STATUS_SUCCESS), 0)
            }
            ADMIN_SET_FEATURES => {
                let fid = cdw10 & 0xff;
                let dw0 = if fid == 0x07 { 0x000f_000f } else { 0 };
                (Some(STATUS_SUCCESS), dw0)
            }
            ADMIN_GET_FEATURES => {
                let fid = cdw10 & 0xff;
                let dw0 = if fid == 0x07 { 0x000f_000f } else { 0 };
                (Some(STATUS_SUCCESS), dw0)
            }
            ADMIN_GET_LOG_PAGE => {
                let numdl = (cdw10 >> 16) as usize;
                let len = ((numdl + 1) * 4).min(4096);
                let zeros = vec![0u8; len];
                if !dma_write_prp(
                    dma,
                    prp1,
                    prp2,
                    &zeros,
                    self.config.strict_prp,
                    &mut self.violations,
                ) {
                    return (Some(STATUS_DATA_TRANSFER_ERROR), 0);
                }
                (Some(STATUS_SUCCESS), 0)
            }
            ADMIN_SECURITY_SEND | ADMIN_SECURITY_RECEIVE => {
                let Some(security) = &self.config.security else {
                    return (Some(STATUS_INVALID_OPCODE), 0);
                };
                // CDW10: SECP 31:24, SPSP 23:8, NSSF 7:0. CDW11: length in bytes.
                let [_nssf, sp_low, sp_high, protocol] = cdw10.to_le_bytes();
                let sp_specific = u16::from_le_bytes([sp_low, sp_high]);
                let length = cdw11 as usize;
                let direction = if opcode == ADMIN_SECURITY_SEND {
                    Direction::Send
                } else {
                    Direction::Receive
                };
                if self.config.mdts > 0 && length > mdts_max_bytes(self.config.mdts) {
                    security.refuse(direction, protocol, sp_specific, length);
                    return (Some(STATUS_INVALID_FIELD_DNR), 0);
                }
                let (accepted, transferred) = if opcode == ADMIN_SECURITY_SEND {
                    let mut data = vec![0; length];
                    let read = dma_read_prp(
                        dma,
                        prp1,
                        prp2,
                        &mut data,
                        self.config.strict_prp,
                        &mut self.violations,
                    );
                    let accepted = if read {
                        security.send(protocol, sp_specific, &data).is_ok()
                    } else {
                        security.refuse(direction, protocol, sp_specific, length);
                        false
                    };
                    (accepted || !read, read)
                } else {
                    match security.receive(protocol, sp_specific, length) {
                        Ok(reply) => (
                            true,
                            dma_write_prp(
                                dma,
                                prp1,
                                prp2,
                                &reply,
                                self.config.strict_prp,
                                &mut self.violations,
                            ),
                        ),
                        Err(Rejected) => (false, true),
                    }
                };
                let status = match (accepted, transferred) {
                    (_, false) => STATUS_DATA_TRANSFER_ERROR,
                    (false, true) => STATUS_INVALID_FIELD_DNR,
                    (true, true) => STATUS_SUCCESS,
                };
                (Some(status), 0)
            }
            ADMIN_ASYNC_EVENT => (None, 0),
            ADMIN_ABORT => (Some(STATUS_SUCCESS), 0),
            _ => (Some(STATUS_INVALID_OPCODE), 0),
        }
    }

    fn exec_nvm<T: DmaTranslator>(
        &mut self,
        sqe: &Submission,
        dma: &mut DmaView<'_, T>,
    ) -> (Option<u16>, u32) {
        let opcode = sqe.opcode;
        let nsid = sqe.nsid.get();
        let prp1 = sqe.prp1.get();
        let prp2 = sqe.prp2.get();
        let slba = u64::from(sqe.cdw10.get()) | (u64::from(sqe.cdw11.get()) << 32);
        let nlb = u64::from(sqe.cdw12.get() & 0xffff) + 1;

        if self.config.faults.transient_io_errors > 0 {
            self.config.faults.transient_io_errors -= 1;
            self.retries_injected += 1;
            return (Some(STATUS_INTERNAL_ERROR), 0);
        }

        if opcode == NVM_FLUSH && nsid == 0xffff_ffff {
            return (Some(STATUS_SUCCESS), 0);
        }

        let Some(ns) = self.namespaces.get(&nsid).filter(|ns| ns.active) else {
            return (Some(STATUS_INVALID_NAMESPACE), 0);
        };
        let block_size = ns.block_size() as u64;
        let disk_len = ns.disk.len() as u64;

        match opcode {
            NVM_READ => {
                if self.config.faults.dnr_media_error_nsid == Some(nsid) {
                    self.dnr_errors_injected += 1;
                    return (Some(STATUS_UNRECOVERED_READ_DNR), 0);
                }
                if self.config.faults.retryable_media_errors > 0 {
                    self.config.faults.retryable_media_errors -= 1;
                    self.retries_injected += 1;
                    return (Some(STATUS_UNRECOVERED_READ_RETRYABLE), 0);
                }
                let Some(byte_off) = slba.checked_mul(block_size) else {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                };
                let Some(byte_len) = nlb.checked_mul(block_size) else {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                };
                let Some(end) = byte_off.checked_add(byte_len) else {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                };
                if end > disk_len {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                }
                if self.config.strict_prp && self.config.mdts > 0 {
                    let max_bytes = mdts_max_bytes(self.config.mdts);
                    if byte_len as usize > max_bytes {
                        self.violations.push(NvmeViolation::MdtsExceeded {
                            transfer_bytes: byte_len as usize,
                            max_bytes,
                        });
                        return (Some(STATUS_INVALID_FIELD), 0);
                    }
                }
                let data = &self.namespaces[&nsid].disk[byte_off as usize..end as usize];
                if !dma_write_prp(
                    dma,
                    prp1,
                    prp2,
                    data,
                    self.config.strict_prp,
                    &mut self.violations,
                ) {
                    return (Some(STATUS_DATA_TRANSFER_ERROR), 0);
                }
                self.reads += 1;
                (Some(STATUS_SUCCESS), 0)
            }
            NVM_WRITE => {
                let Some(byte_off) = slba.checked_mul(block_size) else {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                };
                let Some(byte_len) = nlb.checked_mul(block_size) else {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                };
                let Some(end) = byte_off.checked_add(byte_len) else {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                };
                if end > disk_len {
                    return (Some(STATUS_LBA_OUT_OF_RANGE), 0);
                }
                if self.config.strict_prp && self.config.mdts > 0 {
                    let max_bytes = mdts_max_bytes(self.config.mdts);
                    if byte_len as usize > max_bytes {
                        self.violations.push(NvmeViolation::MdtsExceeded {
                            transfer_bytes: byte_len as usize,
                            max_bytes,
                        });
                        return (Some(STATUS_INVALID_FIELD), 0);
                    }
                }
                let mut data = vec![0u8; byte_len as usize];
                if !dma_read_prp(
                    dma,
                    prp1,
                    prp2,
                    &mut data,
                    self.config.strict_prp,
                    &mut self.violations,
                ) {
                    return (Some(STATUS_DATA_TRANSFER_ERROR), 0);
                }
                self.writes += 1;
                self.namespaces.get_mut(&nsid).expect("checked above").disk
                    [byte_off as usize..end as usize]
                    .copy_from_slice(&data);
                (Some(STATUS_SUCCESS), 0)
            }
            NVM_FLUSH => (Some(STATUS_SUCCESS), 0),
            _ => (Some(STATUS_INVALID_OPCODE), 0),
        }
    }
}

fn mdts_max_bytes(mdts: u8) -> usize {
    1usize
        .checked_shl(u32::from(mdts))
        .and_then(|pages| pages.checked_mul(4096))
        .unwrap_or(usize::MAX)
}

fn write_ascii(dst: &mut [u8], s: &[u8]) {
    dst.fill(b' ');
    let n = s.len().min(dst.len());
    dst[..n].copy_from_slice(&s[..n]);
}

enum PrpBuf<'a> {
    ToHost(&'a [u8]),
    FromHost(&'a mut [u8]),
}

impl PrpBuf<'_> {
    fn len(&self) -> usize {
        match self {
            Self::ToHost(b) => b.len(),
            Self::FromHost(b) => b.len(),
        }
    }

    fn labels(&self) -> (&'static str, &'static str, &'static str) {
        match self {
            Self::ToHost(_) => ("nvme_prp1_write", "nvme_prp2_write", "nvme_prp_write"),
            Self::FromHost(_) => ("nvme_prp1_read", "nvme_prp2_read", "nvme_prp_read"),
        }
    }

    fn transfer<T: DmaTranslator>(
        &mut self,
        dma: &mut DmaView<'_, T>,
        label: &'static str,
        addr: u64,
        range: std::ops::Range<usize>,
    ) -> bool {
        match self {
            Self::ToHost(data) => dma.write_bytes(label, addr, 1, &data[range]),
            Self::FromHost(data) => dma.read_bytes(label, addr, 1, &mut data[range]),
        }
    }
}

fn check_prp(
    addr: u64,
    align_mask: u64,
    label: &'static str,
    violations: &mut Vec<NvmeViolation>,
) -> bool {
    if addr == 0 {
        violations.push(NvmeViolation::PrpZeroAddress { label });
        return false;
    }
    if addr & align_mask != 0 {
        violations.push(NvmeViolation::PrpUnaligned { label, addr });
        return false;
    }
    true
}

const PAGE_SIZE_BYTES: usize = 0x1000;
const PAGE_SIZE: u64 = 0x1000;
const PAGE_MASK: u64 = PAGE_SIZE - 1;
const LAST_PRP_ENTRY_OFFSET: u64 = PAGE_SIZE - 8;
const PRP_LIST_ALIGN_MASK: u64 = 0x7;
const MAX_PRP_LIST_HOPS: usize = 64;

/// Transfers `buf` following NVMe PRP1 / PRP2 / PRP list rules (4 KiB pages).
fn dma_prp<T: DmaTranslator>(
    dma: &mut DmaView<'_, T>,
    prp1: u64,
    prp2: u64,
    mut buf: PrpBuf<'_>,
    strict_prp: bool,
    violations: &mut Vec<NvmeViolation>,
) -> bool {
    if strict_prp && !check_prp(prp1, 3, "prp1", violations) {
        return false;
    }
    let (prp1_label, prp2_label, list_label) = buf.labels();
    let total = buf.len();
    let first_chunk = (0x1000 - (prp1 as usize & 0xfff)).min(total);
    if !buf.transfer(dma, prp1_label, prp1, 0..first_chunk) {
        return false;
    }
    let mut done = first_chunk;
    if done >= total {
        return true;
    }
    let remaining = total - done;
    if remaining <= 0x1000 {
        if strict_prp && !check_prp(prp2, 0xfff, "prp2", violations) {
            return false;
        }
        return buf.transfer(dma, prp2_label, prp2, done..total);
    }
    if strict_prp && !check_prp(prp2, 0x7, "prp2_list", violations) {
        return false;
    }
    let mut list_addr = prp2;
    let mut list_hops = 0usize;
    while done < total {
        let Some(entry) = dma.read_u64("nvme_prp_list", list_addr, 8) else {
            return false;
        };
        let remaining = total - done;
        // NVMe 1.4 §4.4: the last qword of a 4 KiB PRP list page chains to
        // the next PRP list page whenever more than one data page remains.
        if (list_addr & PAGE_MASK) == LAST_PRP_ENTRY_OFFSET && remaining > PAGE_SIZE_BYTES {
            if list_hops >= MAX_PRP_LIST_HOPS {
                return false;
            }
            list_hops += 1;
            if strict_prp && !check_prp(entry, PRP_LIST_ALIGN_MASK, "prp_list_next", violations) {
                return false;
            }
            list_addr = entry;
            continue;
        }
        if strict_prp && !check_prp(entry, 0xfff, "prp_list_entry", violations) {
            return false;
        }
        let Some(next_list) = list_addr.checked_add(8) else {
            return false;
        };
        list_addr = next_list;
        let chunk = 0x1000.min(remaining);
        if !buf.transfer(dma, list_label, entry, done..done + chunk) {
            return false;
        }
        done += chunk;
    }
    true
}

/// Transfers `data` into guest `ram` following NVMe PRP1 / PRP2 / PRP list rules (4 KiB pages).
fn dma_write_prp<T: DmaTranslator>(
    dma: &mut DmaView<'_, T>,
    prp1: u64,
    prp2: u64,
    data: &[u8],
    strict_prp: bool,
    violations: &mut Vec<NvmeViolation>,
) -> bool {
    dma_prp(
        dma,
        prp1,
        prp2,
        PrpBuf::ToHost(data),
        strict_prp,
        violations,
    )
}

/// Transfers `data.len()` bytes from guest `ram` following NVMe PRP1 / PRP2 / PRP list rules.
fn dma_read_prp<T: DmaTranslator>(
    dma: &mut DmaView<'_, T>,
    prp1: u64,
    prp2: u64,
    data: &mut [u8],
    strict_prp: bool,
    violations: &mut Vec<NvmeViolation>,
) -> bool {
    dma_prp(
        dma,
        prp1,
        prp2,
        PrpBuf::FromHost(data),
        strict_prp,
        violations,
    )
}

impl Device for Nvme {
    // PCIe fundamental reset (PERST#), not just CC.EN. Namespace contents,
    // device identity and host-side diagnostics survive removal of power.
    fn reset(&mut self) {
        self.pci = Self::endpoint(&self.config);
        self.reset_queues();
        self.state = CtrlState::Reset;
        self.intms = 0;
        self.cc = 0;
        self.csts = 0;
        self.aqa = 0;
        self.asq = QBase::Unset;
        self.acq = QBase::Unset;
        self.dma.set_quiesced(false);
    }

    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.tick_clock();
        if width == Width::B8 && offset == REG_CAP_LO {
            return self.cap();
        }
        if width == Width::B8 && offset == REG_ASQ_LO {
            return self.asq.addr();
        }
        if width == Width::B8 && offset == REG_ACQ_LO {
            return self.acq.addr();
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let val = match aligned {
            REG_CAP_LO => self.cap() as u32,
            REG_CAP_HI => (self.cap() >> 32) as u32,
            REG_VS => self.config.version,
            REG_INTMS | REG_INTMC => self.intms,
            REG_CC => self.cc,
            REG_CSTS => self.csts,
            REG_AQA => self.aqa,
            REG_ASQ_LO => self.asq.addr() as u32,
            REG_ASQ_HI => (self.asq.addr() >> 32) as u32,
            REG_ACQ_LO => self.acq.addr() as u32,
            REG_ACQ_HI => (self.acq.addr() >> 32) as u32,
            REG_CRTO => u32::from(self.config.crto_crwmt.unwrap_or(0)),
            _ => 0,
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.tick_clock();
        if width == Width::B8 {
            match offset {
                REG_ASQ_LO => {
                    if self.config.strict_lifecycle && (self.cc & 1 != 0 || self.csts & 1 != 0) {
                        self.violations
                            .push(NvmeViolation::RegisterWriteWhileEnabled { reg: "ASQ" });
                    }
                    if self.config.strict_32bit_queue_base {
                        self.violations
                            .push(NvmeViolation::Non32BitQueueBaseWrite { reg: "ASQ", width });
                    }
                    self.asq.write_u64(value);
                    return;
                }
                REG_ACQ_LO => {
                    if self.config.strict_lifecycle && (self.cc & 1 != 0 || self.csts & 1 != 0) {
                        self.violations
                            .push(NvmeViolation::RegisterWriteWhileEnabled { reg: "ACQ" });
                    }
                    if self.config.strict_32bit_queue_base {
                        self.violations
                            .push(NvmeViolation::Non32BitQueueBaseWrite { reg: "ACQ", width });
                    }
                    self.acq.write_u64(value);
                    return;
                }
                _ => {}
            }
        }
        let aligned = offset & !3;
        let Some(part) = femu_bus::block::Write::new(offset, width, value).part(aligned, 4) else {
            return;
        };
        let val32 = if matches!(aligned, REG_INTMS | REG_INTMC) {
            // W1S/W1C registers: pass only explicitly written bits without RMW.
            part.apply(0, u32::MAX.into(), 0)
        } else {
            let cur = match aligned {
                REG_CC => self.cc,
                REG_AQA => self.aqa,
                REG_ASQ_LO => self.asq.addr() as u32,
                REG_ASQ_HI => (self.asq.addr() >> 32) as u32,
                REG_ACQ_LO => self.acq.addr() as u32,
                REG_ACQ_HI => (self.acq.addr() >> 32) as u32,
                _ => 0,
            };
            part.apply(u64::from(cur), u32::MAX.into(), 0)
        } as u32;
        if aligned >= 0x1000 {
            let stride = 4u64 << (self.config.dstrd & 0x0f);
            let rel = aligned - 0x1000;
            if !rel.is_multiple_of(stride) {
                return;
            }
            let Ok(db_index) = u16::try_from(rel / stride) else {
                return;
            };
            let qid = db_index / 2;
            let kind = if db_index % 2 == 1 {
                Doorbell::Cq
            } else {
                Doorbell::Sq
            };
            if self.state != CtrlState::Ready {
                if self.config.strict_lifecycle {
                    self.violations
                        .push(NvmeViolation::DoorbellWhileNotReady { qid, kind });
                }
                return;
            }
            match kind {
                Doorbell::Cq => {
                    let head = (val32 & 0xffff) as u16;
                    let mut woke_cq = false;
                    match self.cqs.get_mut(&qid) {
                        Some(cq) if head < cq.size => {
                            cq.head = head;
                            woke_cq = true;
                        }
                        Some(cq) => {
                            if self.config.strict_lifecycle {
                                self.violations.push(NvmeViolation::DoorbellOutOfRange {
                                    qid,
                                    kind: Doorbell::Cq,
                                    value: head,
                                    queue_size: cq.size,
                                });
                            }
                        }
                        None => {
                            if self.config.strict_lifecycle {
                                self.violations.push(NvmeViolation::DoorbellInvalidQueue {
                                    qid,
                                    kind: Doorbell::Cq,
                                });
                            }
                        }
                    }
                    if woke_cq
                        && self.sqs.values().any(|sq| {
                            sq.cqid == qid
                                && sq.size > 0
                                && sq.head != sq.tail
                                && sq.tail < sq.size
                                && !self.cq_full(qid)
                        })
                    {
                        self.pending = true;
                    }
                }
                Doorbell::Sq => {
                    let tail = (val32 & 0xffff) as u16;
                    match self.sqs.get_mut(&qid) {
                        Some(sq) if tail < sq.size => {
                            sq.tail = tail;
                            self.pending = true;
                        }
                        Some(sq) => {
                            if self.config.strict_lifecycle {
                                self.violations.push(NvmeViolation::DoorbellOutOfRange {
                                    qid,
                                    kind: Doorbell::Sq,
                                    value: tail,
                                    queue_size: sq.size,
                                });
                            }
                        }
                        None => {
                            if self.config.strict_lifecycle {
                                self.violations.push(NvmeViolation::DoorbellInvalidQueue {
                                    qid,
                                    kind: Doorbell::Sq,
                                });
                            }
                        }
                    }
                }
            }
            return;
        }
        match aligned {
            REG_INTMS => self.intms |= val32,
            REG_INTMC => self.intms &= !val32,
            REG_CC => {
                let was_en = self.cc & 1 != 0;
                let was_shn = (self.cc >> 14) & 0x3;
                self.cc = val32;
                let now_en = self.cc & 1 != 0;
                let now_shn = (self.cc >> 14) & 0x3;
                if !was_en && now_en {
                    self.begin_enable();
                } else if was_en && !now_en {
                    self.begin_disable();
                } else if now_en && was_shn == 0 && (now_shn == 1 || now_shn == 2) {
                    self.begin_shutdown();
                }
            }
            REG_AQA => {
                if self.config.strict_lifecycle && (self.cc & 1 != 0 || self.csts & 1 != 0) {
                    self.violations
                        .push(NvmeViolation::RegisterWriteWhileEnabled { reg: "AQA" });
                }
                self.aqa = val32;
            }
            REG_ASQ_LO => {
                if self.config.strict_lifecycle && (self.cc & 1 != 0 || self.csts & 1 != 0) {
                    self.violations
                        .push(NvmeViolation::RegisterWriteWhileEnabled { reg: "ASQ" });
                }
                if self.config.strict_32bit_queue_base && width != Width::B4 {
                    self.violations.push(NvmeViolation::Non32BitQueueBaseWrite {
                        reg: "ASQ_LO",
                        width,
                    });
                }
                self.asq.write_lo(val32);
            }
            REG_ASQ_HI => {
                if self.config.strict_lifecycle && (self.cc & 1 != 0 || self.csts & 1 != 0) {
                    self.violations
                        .push(NvmeViolation::RegisterWriteWhileEnabled { reg: "ASQ" });
                }
                if self.config.strict_32bit_queue_base && width != Width::B4 {
                    self.violations.push(NvmeViolation::Non32BitQueueBaseWrite {
                        reg: "ASQ_HI",
                        width,
                    });
                }
                self.asq.write_hi(
                    val32,
                    "ASQ",
                    self.config.strict_32bit_queue_base,
                    &mut self.violations,
                );
            }
            REG_ACQ_LO => {
                if self.config.strict_lifecycle && (self.cc & 1 != 0 || self.csts & 1 != 0) {
                    self.violations
                        .push(NvmeViolation::RegisterWriteWhileEnabled { reg: "ACQ" });
                }
                if self.config.strict_32bit_queue_base && width != Width::B4 {
                    self.violations.push(NvmeViolation::Non32BitQueueBaseWrite {
                        reg: "ACQ_LO",
                        width,
                    });
                }
                self.acq.write_lo(val32);
            }
            REG_ACQ_HI => {
                if self.config.strict_lifecycle && (self.cc & 1 != 0 || self.csts & 1 != 0) {
                    self.violations
                        .push(NvmeViolation::RegisterWriteWhileEnabled { reg: "ACQ" });
                }
                if self.config.strict_32bit_queue_base && width != Width::B4 {
                    self.violations.push(NvmeViolation::Non32BitQueueBaseWrite {
                        reg: "ACQ_HI",
                        width,
                    });
                }
                self.acq.write_hi(
                    val32,
                    "ACQ",
                    self.config.strict_32bit_queue_base,
                    &mut self.violations,
                );
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & !3 {
            REG_CAP_LO => Some("cap_lo".into()),
            REG_CAP_HI => Some("cap_hi".into()),
            REG_VS => Some("vs".into()),
            REG_CC => Some("cc".into()),
            REG_CSTS => Some("csts".into()),
            REG_AQA => Some("aqa".into()),
            REG_ASQ_LO => Some("asq_lo".into()),
            REG_ASQ_HI => Some("asq_hi".into()),
            REG_ACQ_LO => Some("acq_lo".into()),
            REG_ACQ_HI => Some("acq_hi".into()),
            REG_CRTO => Some("crto".into()),
            off if off >= 0x1000 => Some(format!("doorbell[{:#x}]", (off - 0x1000) / 4)),
            _ => None,
        }
    }
}

impl PciEndpoint for Nvme {
    fn label(&self) -> &'static str {
        "nvme"
    }

    fn config(&self) -> &Header {
        &self.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        self.bar0().map(|base| (base, u64::from(BAR0_SIZE)))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn assign_bars(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        let size = u64::from(BAR0_SIZE);
        let base = (*next_mmio32 + (size - 1)) & !(size - 1);
        *next_mmio32 = base + size;
        self.pci.write(0x10, Width::B4, base & 0xffff_ffff);
        self.pci.write(0x14, Width::B4, base >> 32);
        self.pci.write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE));
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.dma.set_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        Nvme::next_event_ns(self)
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        EndpointViolation::from_device(bdf, "nvme", Nvme::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        QuiesceIssue::still_running(bdf, "nvme", Nvme::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_pc::test_board::{BoardViolation, TestBoard};
    use femu_pc::{Access, Chipset};

    #[test]
    fn security_commands_carry_the_com_id_in_cdw10_bits_23_to_8() {
        let security = SecuritySubsystem::default();
        let mut nvme = Nvme::with_config(
            NvmeConfig {
                security: Some(security.clone()),
                ..NvmeConfig::default()
            },
            vec![NvmeNamespaceConfig::new_512(1, vec![0; 4096])],
            None,
        );
        nvme.pci.write(4, Width::B2, 6); // Memory and bus master
        nvme.write(REG_AQA, Width::B4, (7 << 16) | 7);
        nvme.write(REG_ASQ_LO, Width::B8, 0x1000);
        nvme.write(REG_ACQ_LO, Width::B8, 0x2000);
        nvme.write(REG_CC, Width::B4, (4 << 20) | (6 << 16) | 1);
        let mut ram = Ram::new(0x1_0000);
        // Linux nvme_sec_submit() layout, then the ComID byte-swapped, then
        // eight bits too low.
        for (slot, cdw10) in [0x0112_3400u32, 0x0134_1200, 0x0100_1234]
            .into_iter()
            .enumerate()
        {
            let mut sqe = Submission::new_zeroed();
            sqe.opcode = ADMIN_SECURITY_RECEIVE;
            sqe.prp1.set(0x4000);
            sqe.cdw10.set(cdw10);
            sqe.cdw11.set(512);
            for (i, byte) in sqe.as_bytes().iter().enumerate() {
                ram.write(0x1000 + (slot * 64 + i) as u64, Width::B1, u64::from(*byte));
            }
        }
        nvme.write(0x1000, Width::B4, 3);
        nvme.process(&mut ram);
        let seen: Vec<_> = security
            .commands()
            .iter()
            .map(|c| (c.protocol, c.sp_specific, c.length, c.accepted))
            .collect();
        assert_eq!(
            seen,
            [
                (1, 0x1234, 512, true),
                (1, 0x3412, 512, false),
                (1, 0x0012, 512, false),
            ]
        );
        // The ComPacket header names the ComID.
        assert_eq!(ram.read(0x4004, Width::B2), 0x3412);
        let status = ram.read(0x2000 + 16 + 14, Width::B2) as u16 >> 1;
        assert_eq!(status, STATUS_INVALID_FIELD_DNR);
    }

    #[test]
    fn strict_split_writes_virtual_delays_and_test_board_shutdown() {
        let clock = Clock::new();
        let mut board = TestBoard::new(0x2_0000, clock.clone());
        let bdf = Bdf::new(0, 4, 0);
        let cfg = NvmeConfig {
            strict_32bit_queue_base: true,
            enable_delay_ns: 1_500_000_000,
            shutdown_delay_ns: 100_000_000,
            disable_delay_ns: 50_000_000,
            ..NvmeConfig::strict()
        };
        let nvme = Nvme::with_config(
            cfg,
            vec![
                NvmeNamespaceConfig::inactive(1),
                NvmeNamespaceConfig::new_4k(2, vec![0xaa; 8192]),
            ],
            Some(clock.clone()),
        );
        board.pci.add_endpoint(bdf, Box::new(nvme));
        let (bar0, _) = board.pci.endpoint(bdf).unwrap().mmio_window().unwrap();

        // 64-bit write to ASQ is flagged in strict mode via TestBoard::take_violations.
        board
            .memory(bar0 + REG_AQA, Access::default())
            .unwrap()
            .device
            .write(REG_AQA, Width::B4, (7 << 16) | 7);
        board
            .memory(bar0 + REG_ASQ_LO, Access::default())
            .unwrap()
            .device
            .write(REG_ASQ_LO, Width::B8, 0x1000);
        board
            .memory(bar0 + REG_ACQ_LO, Access::default())
            .unwrap()
            .device
            .write(REG_ACQ_LO, Width::B4, 0x2000);
        board
            .memory(bar0 + REG_ACQ_HI, Access::default())
            .unwrap()
            .device
            .write(REG_ACQ_HI, Width::B4, 0);
        assert!(board.take_violations().iter().any(|v| matches!(
            v,
            BoardViolation::Pci(EndpointViolation::Device { label: "nvme", detail, .. })
                if matches!(
                    detail.as_any().downcast_ref::<NvmeViolation>(),
                    Some(NvmeViolation::Non32BitQueueBaseWrite { reg: "ASQ", .. })
                )
        )));

        // Enable controller: RDY stays 0 until enable_delay_ns elapses.
        board
            .memory(bar0 + REG_CC, Access::default())
            .unwrap()
            .device
            .write(REG_CC, Width::B4, (4 << 20) | (6 << 16) | 1);
        assert_eq!(
            board
                .memory(bar0 + REG_CSTS, Access::default())
                .unwrap()
                .device
                .read(REG_CSTS, Width::B4)
                & 1,
            0
        );
        assert_eq!(board.next_event_ns(), Some(1_500_000_000));

        clock.advance(1_500_000_000);
        assert_eq!(
            board
                .memory(bar0 + REG_CSTS, Access::default())
                .unwrap()
                .device
                .read(REG_CSTS, Width::B4)
                & 1,
            1
        );
        assert_eq!(board.next_event_ns(), None);

        // Normal shutdown: SHST=1 then SHST=2 after 100 ms.
        board
            .memory(bar0 + REG_CC, Access::default())
            .unwrap()
            .device
            .write(REG_CC, Width::B4, (4 << 20) | (6 << 16) | (1 << 14) | 1);
        assert_eq!(
            (board
                .memory(bar0 + REG_CSTS, Access::default())
                .unwrap()
                .device
                .read(REG_CSTS, Width::B4)
                >> 2)
                & 3,
            1
        );
        clock.advance(100_000_000);
        assert_eq!(
            (board
                .memory(bar0 + REG_CSTS, Access::default())
                .unwrap()
                .device
                .read(REG_CSTS, Width::B4)
                >> 2)
                & 3,
            2
        );

        // Disable: RDY=1 then RDY=0 after 50 ms.
        board
            .memory(bar0 + REG_CC, Access::default())
            .unwrap()
            .device
            .write(REG_CC, Width::B4, (4 << 20) | (6 << 16));
        assert_eq!(
            board
                .memory(bar0 + REG_CSTS, Access::default())
                .unwrap()
                .device
                .read(REG_CSTS, Width::B4)
                & 1,
            1
        );
        clock.advance(50_000_000);
        assert_eq!(
            board
                .memory(bar0 + REG_CSTS, Access::default())
                .unwrap()
                .device
                .read(REG_CSTS, Width::B4)
                & 1,
            0
        );

        // Clear BME and verify clean handoff audit.
        board.pci.endpoint_mut(bdf).unwrap().config_mut().write(
            0x04,
            Width::B2,
            u64::from(CMD_MEM_ENABLE),
        );
        let report = board.audit_post_handoff(10_000_000, 16);
        assert!(report.is_clean(), "expected clean report, got: {report:?}");
    }
}
