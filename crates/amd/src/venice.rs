//! AMD Venice (EPYC 9006, Socket SP7, Family 1Ah Model 50h, Zen 6 + Weisshorn IOD + Qilian FCH)
//! processor and SoC chipset model.
//!
//! Runs both vendor SP7 firmware (GIGABYTE MD25-CG0) and native `fstart`
//! firmware on the same hardware model with persistent structured logging of
//! SMU, MPIO, PSP, SPI, CXL, IPMI, and PXE activity.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::io::Write;
use std::rc::Rc;

use femu_bus::{AddressMap, Clock, Device, Hit, Latch, Line, Ram, Width};
use femu_i2c::{DESIGNWARE_MMIO_LEN, DesignWareConfig, DesignWareI2c, I2cBus, I2cSpeed};
use femu_net::pxe::{PxeConfig, PxeWire};
use femu_net::{IntelGbE, IntelGbEConfig, LinkMode, MacFamily, WireBackend};
use femu_nvme::{self as nvme, Nvme};
use femu_pc::cmos::Cmos;
use femu_pc::ioapic::IoApic;
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pc::uart::Uart;
use femu_pc::{Access, Chipset, CpuModel, CpuTopology, CpuVendor, MsrSpec, ResetKind};
use femu_pci::cxl::{CXL_CHBCR_LEN, CxlPort, CxlType3State};
use femu_pci::fabric::bridge_forwards_mmio;
use femu_pci::{
    Bdf, CMD_BUS_MASTER, CMD_INTX_DISABLE, CMD_MEM_ENABLE, ConfigAddress, Header, Identity,
    PciEndpoint, PcieFunction,
};
use femu_spi::{AmdSpi100Config, AmdSpi100Controller, NorFlash, NorFlashConfig};
use femu_usb::{XHCI_MMIO_LEN, XhciConfig, XhciController};

use crate::apob::{CxlApobRegion, HoleType, MemoryHole};
use crate::apob_v2::{VeniceApobConfig, build_venice_apob_v2};
use crate::bmc::{Ast2700Sio, AstVga, IpmiKcs, KcsUnknownPolicy};
use crate::fch::{
    AcpiPmTimer, AmdSmbus, AmdTpm, ApmPort, Cf9Reset, FchEspiMmio, FchSmiStatusMmio, FlashMmapView,
    PciIntr, PostPort, SwSmiState,
};
use crate::gpio::{AMD_GPIO_MMIO_LEN, AmdGpio, PinConfig};
use crate::iommu::{AmdIommu, IommuTranslator};
use crate::phoenix::{CXL_CHBCR_BASE, Hpet};
use crate::psp_boot::PspBootImage;
use crate::smn::{IOMMU_CAP_HEADER_DEFAULT, IOMMU_CAP_MISC_DEFAULT};
use crate::venice_smn::{C2P_STATUS_INVALID_PARAM, MailboxLogEntry, VeniceSmn};

/// AMD IOMMU MMIO window size (512 KiB per root bridge).
const IOMMU_MMIO_LEN: u64 = 0x8_0000;
/// Base SMN offset for per-RB IOMMU PCI capability block (`0x13f0_0040 + rb * 0x10_0000`).
const VENICE_IOMMU_SMN_BASE: u32 = 0x13f0_0000;
/// Default 256 GiB HPA base for the synthetic CXL region reported in APOB V2.
const DEFAULT_CXL_HPA_BASE: u64 = 0x40_0000_0000;

/// Qilian FCH DesignWare I2C controller MMIO bases (I2C0..I2C3).
const I2C_BASES: [u64; 4] = [0xfedc_2000, 0xfedc_3000, 0xfedc_4000, 0xfedc_5000];
/// FCH PCI_INTR sources for DesignWare I2C0..I2C3.
const I2C_SOURCES: [u8; 4] = [0x70, 0x71, 0x72, 0x73];

/// AMD EPYC 9006 Venice (Family 1Ah Model 50h Stepping 1 / SP7 B0 — 3 IOS per IOD).
pub const SIGNATURE: u32 = 0x00b5_0f01;

const AMD_VENDOR: u16 = 0x1022;

/// Default low RAM size (2 GiB).
pub const DEFAULT_TOM: u64 = 0x8000_0000;

/// Maximum supported cores per CCD in this model (shared by CPU and APOB V2).
const MAX_CORES: usize = 16;

const MSR_MMIO_CONF_BASE: u32 = 0xc001_0058;

/// Static CPUID leaves for AMD Venice (Zen 6 / SP7).
const CPUID: &[((u32, u32), [u32; 4])] = &[
    // Leaf 0: "AuthenticAMD", max basic leaf 0x10
    (
        (0x0, 0),
        [0x0000_0010, 0x6874_7541, 0x444d_4163, 0x6974_6e65],
    ),
    // Leaf 1: signature 00b50f01, SSE3..AVX/x2APIC(bit 21)/AES/RDRAND/OSXSAVE, FPU..SSE2/APIC/MTRR/PAE/MSR/TSC
    ((0x1, 0), [SIGNATURE, 0x0010_0800, 0x7ef8_320b, 0x178b_fbff]),
    // Leaf 5: MONITOR/MWAIT
    (
        (0x5, 0),
        [0x0000_0040, 0x0000_0040, 0x0000_0003, 0x0000_0011],
    ),
    // Leaf 6: ARAT
    ((0x6, 0), [0x0000_0004, 0, 0, 0]),
    // Leaf 7.0: FSGSBASE, BMI1, AVX2, SMEP, BMI2, RDSEED, ADX, SMAP, CLFLUSHOPT, SHA
    (
        (0x7, 0),
        [0x0000_0000, 0x219c_91a9, 0x0040_0004, 0x0000_0000],
    ),
    // Leaf 0xd.0..2: XSAVE (x87 + SSE + AVX)
    ((0xd, 0), [0x0000_0007, 0x0000_0340, 0x0000_0340, 0]),
    ((0xd, 1), [0x0000_0001, 0x0000_0340, 0, 0]),
    ((0xd, 2), [0x0000_0100, 0x0000_0240, 0, 0]),
    // Extended leaf 0x8000_0000: max extended leaf 0x8000_0026
    (
        (0x8000_0000, 0),
        [0x8000_0026, 0x6874_7541, 0x444d_4163, 0x6974_6e65],
    ),
    // Leaf 0x8000_0001: Venice signature, PkgType=2 (SP7) in EBX[31:28], LM/NX/SYSCALL/RDTSCP/1GB pages
    (
        (0x8000_0001, 0),
        [SIGNATURE, 0x2000_0000, 0x75c2_37ff, 0x2fd3_fbff],
    ),
    // Brand string: "AMD EPYC 9006 Venice SP7                        "
    (
        (0x8000_0002, 0),
        [0x2044_4d41, 0x4359_5045, 0x3030_3920, 0x6556_2036],
    ),
    (
        (0x8000_0003, 0),
        [0x6563_696e, 0x3750_5320, 0x2020_2020, 0x2020_2020],
    ),
    (
        (0x8000_0004, 0),
        [0x2020_2020, 0x2020_2020, 0x2020_2020, 0x0000_0000],
    ),
    // L1 / L2 / L3 cache
    (
        (0x8000_0005, 0),
        [0xff40_ff40, 0xff40_ff40, 0x2008_0140, 0x2008_0140],
    ),
    (
        (0x8000_0006, 0),
        [0x6000_6400, 0x6400_6400, 0x0400_6140, 0x0200_9140],
    ),
    // Advanced power management (invariant TSC)
    ((0x8000_0007, 0), [0, 0, 0, 0x0000_6599]),
    // Address sizes: 52-bit physical (0x34), 48-bit virtual (0x30)
    ((0x8000_0008, 0), [0x0000_3034, 0x3193_f257, 0x0000_4000, 0]),
    // SVM
    (
        (0x8000_000a, 0),
        [0x0000_0001, 0x0000_8000, 0x0000_0000, 0x1ebf_9cff],
    ),
    // Extended topology 0x8000_001e
    ((0x8000_001e, 0), [0, 0, 0, 0]),
    // SME/SEV
    ((0x8000_001f, 0), [0, 0, 0, 0]),
];

fn cpuid(leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4] {
    let subleaf = match leaf {
        0x4 | 0x7 | 0xb | 0xd | 0x1f | 0x8000_001d | 0x8000_0026 => subleaf,
        _ => 0,
    };
    let entry = CPUID.iter().find(|(key, _)| *key == (leaf, subleaf));
    let mut regs = entry.map_or([0; 4], |(_, regs)| *regs);
    let num_cores = topology.cores.max(1) as u32;
    let apic_id = u32::from(topology.apic_id);
    let core_shift = if num_cores <= 1 {
        0
    } else {
        num_cores.next_power_of_two().trailing_zeros()
    };

    match leaf {
        0x1 => {
            regs[1] = (regs[1] & !0x00ff_0000) | ((num_cores & 0xff) << 16);
        }
        0xb => match subleaf {
            0 => regs = [0, 1, 0x0100, apic_id],
            1 => regs = [core_shift, num_cores, 0x0201, apic_id],
            _ => regs = [0, 0, subleaf & 0xff, apic_id],
        },
        // AMD Extended CPU Topology (leaf 0x8000_0026)
        // level_type: 1=thread, 2=core, 3=CCX/CCD, 4=socket
        0x8000_0026 => match subleaf {
            0 => regs = [0, 1, 1 << 8, apic_id], // thread shift 0
            1 => regs = [core_shift, num_cores, (2 << 8) | 1, apic_id], // core
            2 => regs = [core_shift, num_cores, (3 << 8) | 2, apic_id], // CCX/CCD
            3 => regs = [core_shift + 1, num_cores, (4 << 8) | 3, apic_id], // socket
            _ => regs = [0, 0, subleaf & 0xff, apic_id],
        },
        0x8000_0008 => {
            let nc = num_cores.saturating_sub(1) & 0xff;
            let apic_id_size = core_shift.min(0xf);
            regs[2] = (regs[2] & !0x0000_f0ff) | (apic_id_size << 12) | nc;
        }
        0x8000_001e => {
            regs[0] = apic_id;
            regs[1] = apic_id;
            regs[2] = 0;
        }
        _ => {}
    }
    regs
}

fn venice_msrs() -> Vec<MsrSpec> {
    let mut msrs = vec![
        MsrSpec::rw(0x1b, 0x0000_0000_fee0_0900), // IA32_APIC_BASE (BSP + EN)
        MsrSpec::ro(0xfe, 0x0000_0000_0000_0508), // IA32_MTRRCAP
        MsrSpec::rw(0x277, 0x0007_0406_0007_0406), // IA32_PAT
        MsrSpec::rw(0x2ff, 0x0000_0000_0000_0c06), // IA32_MTRR_DEF_TYPE
        MsrSpec::rw(0xda0, 0),                    // IA32_XSS
        MsrSpec::rw(0xc000_0080, 0),              // IA32_EFER
        MsrSpec::rw(0xc000_0081, 0),              // STAR
        MsrSpec::rw(0xc000_0082, 0),              // LSTAR
        MsrSpec::rw(0xc000_0083, 0),              // CSTAR
        MsrSpec::rw(0xc000_0084, 0),              // SFMASK
        MsrSpec::rw(0xc000_0100, 0),              // FS_BASE
        MsrSpec::rw(0xc000_0101, 0),              // GS_BASE
        MsrSpec::rw(0xc000_0102, 0),              // KERNEL_GS_BASE
        MsrSpec::rw(0xc000_0103, 0),              // TSC_AUX
        MsrSpec::rw(0xc000_0104, 0x0000_0001_0000_0000), // TSC_RATIO
        // AMD Family 1Ah MSRs
        MsrSpec::rw(0xc001_0010, 0x001c_0000), // SYS_CFG
        MsrSpec::rw(0xc001_0015, 0x0000_0000_0100_0000), // HWCR (TscFreqSel)
        MsrSpec::rw(0xc001_001a, DEFAULT_TOM), // TOP_MEM
        MsrSpec::rw(0xc001_001d, 0),           // TOP_MEM2
        MsrSpec::rw(0xc001_0020, 0),           // PATCH_LOADER
        MsrSpec::rw(MSR_MMIO_CONF_BASE, 0x0000_0020), // MMIO_CONF_BASE (BusRange=8, disabled until SEC enables)
        MsrSpec::rw(0xc001_0061, 0x0000_0000_0000_0070), // PSTATE_CUR_LIM
        MsrSpec::rw(0xc001_0062, 0),                  // PSTATE_CTL
        MsrSpec::ro(0xc001_0063, 0),                  // PSTATE_STAT
        MsrSpec::rw(0xc001_0064, 0x8000_0138_0000_0002), // PSTATE_0 (Family 1Ah FID=2 -> 10 MHz for fast sim delays)
        MsrSpec::rw(0xc001_0073, 0),                     // CSTATE_BASE_ADDR
        MsrSpec::rw(0xc001_0111, 0x0000_0000_0003_0000), // SMM_BASE
        MsrSpec::rw(0xc001_0112, 0),                     // SMM_TSEG_BASE
        MsrSpec::rw(0xc001_0113, 0),                     // SMM_TSEG_MASK
        MsrSpec::rw(0xc001_0114, 0),                     // VM_CR
        MsrSpec::rw(0xc001_0115, 0),                     // IGNNE
        MsrSpec::rw(0xc001_0116, 0),                     // SMM_CTL
        MsrSpec::rw(0xc001_0117, 0),                     // VM_HSAVE_PA
        MsrSpec::rw(0xc001_0140, 0),                     // OS_VW_ID_LENGTH
        MsrSpec::rw(0xc001_1004, 0),                     // CPUID_EXT_FEATURES
        MsrSpec::rw(0xc001_1005, 0),                     // CPUID_FEATURES
        MsrSpec::rw(0xc001_1020, 0),                     // LS_CFG
        MsrSpec::rw(0xc001_1021, 0),                     // IC_CFG
        MsrSpec::rw(0xc001_1022, 0),                     // DC_CFG
        MsrSpec::rw(0xc001_1023, 0),                     // TW_CFG
        MsrSpec::rw(0xc001_1029, 0),                     // DE_CFG
        MsrSpec::rw(0xc001_102a, 0),                     // L2_CFG
        MsrSpec::rw(0xc001_102b, 0),                     // L2_PF_CFG
        MsrSpec::rw(0xc001_102d, 0),                     // LS_CFG2
        MsrSpec::rw(0xc001_102e, 0),                     // BP_CFG
        MsrSpec::rw(0xc001_102f, 0),                     // EX_CFG
        MsrSpec::rw(0xc001_103a, 0x0000_0100),           // IBS_CTL (LvtOffsetVal=1, LvtOffset=0)
    ];
    // Fixed + 8 variable MTRRs
    msrs.push(MsrSpec::rw(0x250, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.push(MsrSpec::rw(0x258, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.push(MsrSpec::rw(0x259, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.extend((0x268..=0x26f).map(|idx| MsrSpec::rw(idx, 0x1e1e_1e1e_1e1e_1e1e)));
    msrs.extend((0x200..0x210).map(|idx| MsrSpec::rw(idx, 0)));
    msrs
}

/// Returns the Venice SP7 `CpuModel` for the given core count.
pub fn venice_cpu(cores: usize) -> CpuModel {
    CpuModel {
        vendor: CpuVendor::Amd,
        signature: SIGNATURE,
        cpuid,
        msrs: venice_msrs(),
        cores: cores.clamp(1, MAX_CORES),
        tsc_mhz: 3200,
        smm_format: femu_pc::SmmFormat::Amd64,
    }
}

/// Configuration for [`Venice`] chipset creation (board-specific knobs live here).
#[derive(Debug, Clone)]
pub struct VeniceConfig {
    pub sockets: u8,
    pub dies_per_socket: u8,
    pub cores: usize,
    /// Enable SPI write protection (ROM Armor lockdown) from reset.
    pub spi_lockdown: bool,
    /// Pull FCH GPIO inputs high at reset (e.g., active-low Clear-CMOS jumper open).
    pub gpio_default_high: bool,
    /// Up to 3 Qilian eSPI0 I/O decode ranges `(base, size)` pre-programmed by ABL.
    pub espi_io_ranges: Vec<(u16, u8)>,
    /// Attach an Intel 82574L GbE NIC behind `00:01.0` with virtual PXE/DHCP/TFTP wire.
    pub enable_nic: bool,
    /// Link speed/state for the onboard Intel 82574L NIC.
    pub nic_link: LinkMode,
    /// Filename advertised over DHCP/TFTP on the NIC wire.
    pub pxe_filename: String,
    /// Optional PXE bootfile served by the virtual TFTP server on the NIC wire.
    pub pxe_bootfile: Vec<u8>,
    /// Attach a CXL 2.0/3.0 Type-3 Memory Expander behind `00:01.1`.
    pub enable_cxl: bool,
    /// CXL volatile memory capacity in bytes (default 4 GiB).
    pub cxl_capacity: u64,
}

impl Default for VeniceConfig {
    fn default() -> Self {
        Self {
            sockets: 1,
            dies_per_socket: 2,
            cores: 1,
            spi_lockdown: false,
            gpio_default_high: false,
            espi_io_ranges: Vec::new(),
            enable_nic: true,
            nic_link: LinkMode::Speed1000Full,
            pxe_filename: "boot.efi".into(),
            pxe_bootfile: b"FEMU-VENICE-PXE-BOOTFILE".to_vec(),
            enable_cxl: true,
            cxl_capacity: 4 * 1024 * 1024 * 1024,
        }
    }
}

/// Shared wrapper around [`PxeWire`] so `Venice` can inspect PXE counters without draining.
struct SharedPxeWire(Rc<RefCell<PxeWire>>);

impl WireBackend for SharedPxeWire {
    fn on_tx(&mut self, frame: &[u8]) {
        self.0.borrow_mut().on_tx(frame);
    }

    fn poll_rx(&mut self) -> Option<Vec<u8>> {
        self.0.borrow_mut().poll_rx()
    }

    fn link_up(&self) -> bool {
        self.0.borrow().link_up()
    }
}

/// W1C FCH `PMxC0` (`S5_RESET_STATUS`) register at `0xFED8_03C0`.
#[derive(Default)]
struct S5ResetStatus(u32);

impl Device for S5ResetStatus {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let shift = (offset & 3) * 8;
        (u64::from(self.0) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let shift = (offset & 3) * 8;
        let mask = ((width.mask() as u32) << shift) & ((value as u32) << shift);
        self.0 &= !mask;
    }

    fn name(&self, _offset: u64) -> Option<String> {
        Some("fch_s5_reset_status".into())
    }
}

/// Venice IOD Host Bridge (`bus:00.0`, `1022:153a`) providing SMN index/data access.
struct VeniceHostBridge {
    header: Header,
    smn: Rc<RefCell<VeniceSmn>>,
    smn_idx_60: u32,
    smn_idx_b8: u32,
    smn_idx_c4: u32,
    extra: Latch<0xfc0>,
}

impl VeniceHostBridge {
    fn new(smn: Rc<RefCell<VeniceSmn>>) -> Self {
        let header = Header::new(Identity {
            vendor: AMD_VENDOR,
            device: 0x153a, // Venice/Weisshorn Root Complex
            revision: 0x00,
            class: 0x06_00_00,
            header_type: 0x80,
        });
        Self {
            header,
            smn,
            smn_idx_60: 0,
            smn_idx_b8: 0,
            smn_idx_c4: 0,
            extra: Latch::default(),
        }
    }
}

impl Device for VeniceHostBridge {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset < 0x40 {
            return self.header.read(offset, width);
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let val = match aligned {
            0x60 => self.smn_idx_60,
            0x64 => self.smn.borrow_mut().read(self.smn_idx_60),
            0xb8 => self.smn_idx_b8,
            0xbc => self.smn.borrow_mut().read(self.smn_idx_b8),
            0xc4 => self.smn_idx_c4,
            0xc8 => self.smn.borrow_mut().read(self.smn_idx_c4),
            _ => return self.extra.read(offset - 0x40, width),
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset < 0x40 {
            self.header.write(offset, width, value);
            return;
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let shifted = ((value as u32) << shift) & mask;
        match aligned {
            0x60 => self.smn_idx_60 = (self.smn_idx_60 & !mask) | shifted,
            0x64 => {
                let mut smn = self.smn.borrow_mut();
                let cur = if width == Width::B4 {
                    0
                } else {
                    smn.read(self.smn_idx_60)
                };
                smn.write(self.smn_idx_60, (cur & !mask) | shifted);
            }
            0xb8 => self.smn_idx_b8 = (self.smn_idx_b8 & !mask) | shifted,
            0xbc => {
                let mut smn = self.smn.borrow_mut();
                let cur = if width == Width::B4 {
                    0
                } else {
                    smn.read(self.smn_idx_b8)
                };
                smn.write(self.smn_idx_b8, (cur & !mask) | shifted);
            }
            0xc4 => self.smn_idx_c4 = (self.smn_idx_c4 & !mask) | shifted,
            0xc8 => {
                let mut smn = self.smn.borrow_mut();
                let cur = if width == Width::B4 {
                    0
                } else {
                    smn.read(self.smn_idx_c4)
                };
                smn.write(self.smn_idx_c4, (cur & !mask) | shifted);
            }
            _ => self.extra.write(offset - 0x40, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & !3 {
            0x60 => Some("smn_index_60".into()),
            0x64 => Some(format!("smn[{:#010x}]", self.smn_idx_60)),
            0xb8 => Some("smn_index".into()),
            0xbc => Some(format!("smn[{:#010x}]", self.smn_idx_b8)),
            0xc4 => Some("smn_index_c4".into()),
            0xc8 => Some(format!("smn[{:#010x}]", self.smn_idx_c4)),
            _ if offset < 0x40 => self.header.name(offset),
            _ => None,
        }
    }
}

/// Data Fabric v4.5 (Wh) PCI device group (`00:18.0..7` per IOD).
///
/// Supports direct broadcast accesses and FICAA (`F4x08C`) / FICAD (`F4x0B8`)
/// instance-targeted indirect accesses, pre-populated with Venice topology and
/// 32-slot 56-bit `F7x200` DRAM address maps.
struct DataFabricIod {
    socket: u8,
    die: u8,
    ficaa: u32,
    /// Broadcast registers keyed by `(func, offset)`.
    regs: BTreeMap<(u8, u16), u32>,
    /// Instance-specific registers keyed by `(instance, func, offset)`.
    inst_regs: BTreeMap<(u8, u8, u16), u32>,
}

impl DataFabricIod {
    fn new(socket: u8, die: u8, total_sockets: u8, dies_per_socket: u8, tom: u64) -> Self {
        let mut regs = BTreeMap::new();
        let mut inst_regs = BTreeMap::new();

        // SystemFabricIdMask1 (F4x1B4: SocketIdShift=7 in [11:8]) &
        // SystemFabricIdMask2 (F4x1B8: SocketIdMask=0x80 in [31:16]).
        regs.insert((4, 0x1b4), (7 << 8) | 6);
        regs.insert((4, 0x1b8), (0x0080 << 16) | 0x0040);

        // SystemCfg (F0x44): broadcast value
        let total_nodes = u32::from(total_sockets) * u32::from(dies_per_socket);
        regs.insert((0, 0x44), (1 << 6) | total_nodes);

        // Pre-populate F0x44 (enabled bit 6) and F0x50 (FabricID in [15:8])
        // for IOS/IOM/CCM/CS instances (matches Venice B0/A0 DFv4.5).
        let die_fid_base = (u32::from(socket) << 7) | (u32::from(die) << 6);
        for inst in 0..0x40u8 {
            let fid = die_fid_base | u32::from(inst);
            inst_regs.insert((inst, 0, 0x44), 1 << 6);
            inst_regs.insert((inst, 0, 0x50), (fid << 8) | 0x0e);
        }

        // Pre-populate CfgAddrMap (F0xC80..F0xCAC) for all 3 SP7 IOS root bridges per IOD:
        // IOD0 (IOS 0x26..0x28): buses 0x00..0x1F, 0x20..0x3F, 0x40..0x7F
        // IOD1 (IOS 0x66..0x68): buses 0x80..0x9F, 0xA0..0xBF, 0xC0..0xFF
        let rbs_per_iod: u32 = 3;
        let mut pair = 0u16;
        for d in 0..u32::from(dies_per_socket.max(1)) {
            let die_base = d * 0x80;
            for rb in 0..rbs_per_iod {
                let bus_base = die_base + rb * 0x20;
                let bus_lim = if rb + 1 == rbs_per_iod {
                    die_base + 0x7f
                } else {
                    bus_base + 0x1f
                };
                let dst_fid = (d << 6) | (0x26 + rb);
                regs.insert((0, 0xc80 + pair * 8), (bus_base << 16) | 3);
                regs.insert((0, 0xc84 + pair * 8), (bus_lim << 16) | dst_fid);
                pair += 1;
            }
        }

        // Pre-populate Venice DramHoleControl (F7x104 & F0x104): DramHoleValid=1, Base=TOM[31:24].
        let dram_hole_ctl = ((tom as u32) & 0xff00_0000) | 1;
        regs.insert((7, 0x104), dram_hole_ctl);
        regs.insert((0, 0x104), dram_hole_ctl);

        // Pre-populate Venice 56-bit DRAM Address Map slot 0 at F7x200..F7x210 (stride 0x20):
        //   +0x00 DramBaseLow  = 0
        //   +0x04 DramBaseHigh = 0
        //   +0x08 DramLimitLow = (tom - 1) low 32
        //   +0x0C DramLimitHigh = (tom - 1) high 24
        //   +0x10 DramAddressCtl = AddrRngVal (bit 0) | DstFabricID << 16
        let limit = tom.saturating_sub(1);
        regs.insert((7, 0x200), 0);
        regs.insert((7, 0x204), 0);
        regs.insert((7, 0x208), limit as u32);
        regs.insert((7, 0x20c), ((limit >> 32) & 0x00ff_ffff) as u32);
        regs.insert((7, 0x210), 1 | (die_fid_base << 16));

        Self {
            socket,
            die,
            ficaa: 0,
            regs,
            inst_regs,
        }
    }

    fn read_func(&self, func: u8, offset: u16) -> u32 {
        match (func, offset) {
            (f, 0x00) => {
                // AMD Venice Data Fabric PCI device IDs (1022:166A + func)
                let dev_id = 0x166au32 + u32::from(f);
                (dev_id << 16) | u32::from(AMD_VENDOR)
            }
            (_, 0x08) => 0x0600_0000, // Host bridge class
            (_, 0x0c) => 0x0080_0000, // Multi-function
            (4, 0x8c) => self.ficaa,
            (4, 0xb8) => {
                let target_off = (((self.ficaa >> 1) & 0x3ff) << 2) as u16;
                let target_func = ((self.ficaa >> 11) & 7) as u8;
                let inst = ((self.ficaa >> 16) & 0xff) as u8;
                if let Some(&v) = self.inst_regs.get(&(inst, target_func, target_off)) {
                    v
                } else {
                    self.regs
                        .get(&(target_func, target_off))
                        .copied()
                        .unwrap_or(0)
                }
            }
            _ => self.regs.get(&(func, offset)).copied().unwrap_or(0),
        }
    }

    fn write_func(&mut self, func: u8, offset: u16, value: u32) {
        match (func, offset) {
            (4, 0x8c) => self.ficaa = value,
            (4, 0xb8) => {
                let target_off = (((self.ficaa >> 1) & 0x3ff) << 2) as u16;
                let target_func = ((self.ficaa >> 11) & 7) as u8;
                let inst = ((self.ficaa >> 16) & 0xff) as u8;
                if (self.ficaa & 1) != 0 {
                    self.inst_regs
                        .insert((inst, target_func, target_off), value);
                } else {
                    self.regs.insert((target_func, target_off), value);
                }
            }
            _ => {
                self.regs.insert((func, offset), value);
            }
        }
    }

    fn label(&self, func: u8, offset: u16) -> String {
        format!("df_s{}d{}_f{func}[{offset:#05x}]", self.socket, self.die)
    }
}

/// Per-function PCI Device handle for one Data Fabric function (`00:18..1B.0..7`).
struct DataFabricFunc {
    df: Rc<RefCell<DataFabricIod>>,
    func: u8,
}

impl Device for DataFabricFunc {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = (offset & !3) as u16;
        let shift = (offset & 3) * 8;
        let v = self.df.borrow().read_func(self.func, aligned);
        (u64::from(v) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = (offset & !3) as u16;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let mut df = self.df.borrow_mut();
        let cur = if width == Width::B4 {
            0
        } else {
            df.read_func(self.func, aligned)
        };
        let next = (cur & !mask) | (((value as u32) << shift) & mask);
        df.write_func(self.func, aligned, next);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(self.df.borrow().label(self.func, (offset & !3) as u16))
    }
}

/// PCI Device handle for Qilian FCH SMBus (`00:14.0`) and LPC/eSPI (`00:14.3`).
struct FchPciFunc {
    spi: AmdSpi100Controller,
    bdf: Bdf,
    extra: Latch<0x100>,
}

impl Device for FchPciFunc {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset < 0x100
            && let Some(v) = self.spi.pci_read(self.bdf, offset, width)
            && (v != 0
                || offset < 0x40
                || (0x6c..=0x6f).contains(&offset)
                || (0xa0..=0xa3).contains(&offset))
        {
            return v;
        }
        if offset < 0x100 {
            self.extra.read(offset, width)
        } else {
            0
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset < 0x100 {
            self.extra.write(offset, width, value);
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("fch_{}[{offset:#04x}]", self.bdf))
    }
}

/// Simple PCIe GPP Root Port (Type 1 bridge) forwarding a fixed secondary bus.
struct GppBridge {
    header: Header,
    extra: Latch<0xfc0>,
}

impl GppBridge {
    fn new(sec_bus: u8) -> Self {
        Self::with_range(sec_bus, sec_bus)
    }

    fn with_range(sec_bus: u8, sub_bus: u8) -> Self {
        let mut header = Header::new(Identity {
            vendor: AMD_VENDOR,
            device: 0x153c, // Venice PCIe GPP Bridge
            revision: 0x00,
            class: 0x06_04_00,
            header_type: 0x81,
        });
        // Primary=0, Secondary=sec_bus, Subordinate=sub_bus; Command resets to 0 per PCIe spec.
        header.write(
            0x18,
            Width::B4,
            (u64::from(sub_bus) << 16) | (u64::from(sec_bus) << 8),
        );
        header.status.set(0x0010); // Capabilities List
        header.capabilities_ptr.set(0x58); // PCIe cap
        let mut extra = Latch::<0xfc0>::default();
        // PCIe Capability at 0x58: Root Port (type 4), Link Up (DL_ACTIVE)
        extra.write(0x58 - 0x40, Width::B4, 0x0042_0010);
        extra.write(0x68 - 0x40, Width::B4, 0x2105_0000); // Link Status: DL_ACTIVE + Gen5 x16
        Self { header, extra }
    }

    fn secondary_bus(&mut self) -> u8 {
        self.header.read(0x19, Width::B1) as u8
    }

    fn subordinate_bus(&mut self) -> u8 {
        self.header.read(0x1a, Width::B1) as u8
    }

    fn forwards_mem_addr(&self, addr: u64) -> bool {
        bridge_forwards_mmio(&self.header, addr)
    }

    fn forwards_dma(&self) -> bool {
        (self.header.command.get() & CMD_BUS_MASTER) != 0
    }
}

impl Device for GppBridge {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset < 0x40 {
            self.header.read(offset, width)
        } else {
            self.extra.read(offset - 0x40, width)
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset < 0x40 {
            self.header.write(offset, width, value);
        } else {
            self.extra.write(offset - 0x40, width, value);
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        if offset < 0x40 {
            self.header.name(offset)
        } else {
            Some(format!("gpp_bridge[{offset:#05x}]"))
        }
    }
}

/// Port 0xCD6/0xCD7 AMD FCH PMIO index/data pair.
struct FchPmioPort {
    index: u8,
    regs: [u8; 256],
}

impl Default for FchPmioPort {
    fn default() -> Self {
        let mut regs = [0u8; 256];
        regs[0x00] = 0x01; // AcpiMmioEn
        regs[0x04] = 0x01;
        regs[0x60] = 0x00; // PM1_EVT = 0x0800
        regs[0x61] = 0x08;
        regs[0x62] = 0x04; // PM1_CNT = 0x0804
        regs[0x63] = 0x08;
        regs[0x64] = 0x08; // PM_TMR = 0x0808
        regs[0x65] = 0x08;
        Self { index: 0, regs }
    }
}

impl Device for FchPmioPort {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0 => u64::from(self.index),
            1 => u64::from(self.regs[self.index as usize]),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match offset {
            0 => self.index = value as u8,
            1 => self.regs[self.index as usize] = value as u8,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0 => "fch_pmio_idx".into(),
            1 => format!("fch_pmio[{:#04x}]", self.index),
            _ => return None,
        })
    }
}

/// PSP BAR MMIO window (1 MiB) forwarding accesses to `VeniceSmn` at `0x0380_0000 + offset`.
struct PspBarMmio {
    smn: Rc<RefCell<VeniceSmn>>,
}

impl Device for PspBarMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = (offset & !3) as u32;
        let shift = (offset & 3) * 8;
        let val = self.smn.borrow_mut().read(0x0380_0000 + aligned);
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = (offset & !3) as u32;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let mut smn = self.smn.borrow_mut();
        let cur = if width == Width::B4 {
            0
        } else {
            smn.read(0x0380_0000 + aligned)
        };
        let next = (cur & !mask) | (((value as u32) << shift) & mask);
        smn.write(0x0380_0000 + aligned, next);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("psp_bar[{offset:#07x}]"))
    }
}

/// Per-RB AMD IOMMU PCI function (`<rb_bus>:00.2`, `1022:153b`) aliasing its
/// capability block (`0x40..0x54`) directly to that IOD's SMN (`0x13f0_0040 + rb * 0x10_0000`).
struct VeniceIommuSlot {
    pci: VeniceIommuPci,
    iommu: AmdIommu,
}

struct VeniceIommuPci {
    func: PcieFunction,
    smn: Rc<RefCell<VeniceSmn>>,
    smn_base: u32,
}

impl VeniceIommuPci {
    fn new(smn: Rc<RefCell<VeniceSmn>>, rb_on_iod: u32) -> Self {
        let smn_base = VENICE_IOMMU_SMN_BASE + rb_on_iod * 0x10_0000;
        {
            let mut s = smn.borrow_mut();
            s.write(smn_base + 0x40, IOMMU_CAP_HEADER_DEFAULT);
            s.write(smn_base + 0x44, 0);
            s.write(smn_base + 0x48, 0);
            s.write(smn_base + 0x50, IOMMU_CAP_MISC_DEFAULT);
        }
        let mut func = PcieFunction::new(Identity {
            vendor: AMD_VENDOR,
            device: 0x153b, // Venice/Weisshorn IOMMU
            revision: 0x00,
            class: 0x08_06_00,
            header_type: 0x00,
        });
        for bar in 0..6 {
            func.header.set_unused_bar(bar);
        }
        func.header.status.set(0x0010); // Capabilities List
        func.header.capabilities_ptr.set(0x40);
        Self {
            func,
            smn,
            smn_base,
        }
    }

    fn mmio_base(&self) -> Option<u64> {
        let mut s = self.smn.borrow_mut();
        let lo = s.read(self.smn_base + 0x44);
        if lo & 1 == 0 {
            return None;
        }
        let hi = s.read(self.smn_base + 0x48);
        let base = (u64::from(hi) << 32) | u64::from(lo & !0x7_ffff);
        (base != 0).then_some(base)
    }
}

impl Device for VeniceIommuPci {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if (0x40..0x54).contains(&offset) {
            let aligned = (offset as u32) & !3;
            let shift = (offset & 3) * 8;
            let val = self.smn.borrow_mut().read(self.smn_base + aligned);
            return (u64::from(val) >> shift) & width.mask();
        }
        self.func.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if (0x40..0x54).contains(&offset) {
            let aligned = (offset as u32) & !3;
            let shift = (offset & 3) * 8;
            let mask = (width.mask() as u32).wrapping_shl(shift as u32);
            let shifted = (value as u32).wrapping_shl(shift as u32) & mask;
            let mut smn = self.smn.borrow_mut();
            let cur = if width == Width::B4 {
                0
            } else {
                smn.read(self.smn_base + aligned)
            };
            smn.write(self.smn_base + aligned, (cur & !mask) | shifted);
            return;
        }
        self.func.write(offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("iommu_pci[{offset:#x}]"))
    }
}

fn resolve_ioapic_rte(
    iommus: &BTreeMap<u8, VeniceIommuSlot>,
    ram: &mut Ram,
    bus: u8,
    dev_id: u16,
    rte: u64,
) -> Option<u8> {
    iommus.get(&bus).map_or_else(
        || Some((rte & 0xff) as u8),
        |slot| slot.iommu.resolve_ioapic_vector(ram, dev_id, rte),
    )
}

/// Complete AMD Venice SP7 chipset implementing [`femu_pc::Chipset`].
pub struct Venice {
    pub config: VeniceConfig,
    pub ram: Ram,
    pub flash: NorFlash,
    pub boot: PspBootImage,
    /// Per-IOD SMN fabrics (index = `(socket << 1) | die`).
    pub smns: Vec<Rc<RefCell<VeniceSmn>>>,
    host_bridges: Vec<VeniceHostBridge>,
    df_funcs: Vec<DataFabricFunc>,
    /// Qilian FCH PCI config functions (`00:14.0` SMBus, `00:14.3` LPC/eSPI).
    fch_smbus: FchPciFunc,
    fch_lpc: FchPciFunc,
    /// Strict AMD FCH SPI100 controller at `0xFEC1_0000`.
    pub spi: AmdSpi100Controller,
    /// PCIe GPP bridges:
    /// - `00:01.0` -> bus 2 (NIC)
    /// - `00:01.1` -> bus 3 (CXL)
    /// - `00:01.2` -> bus 4 (NVMe)
    /// - `00:01.3` -> bus 6 (AST1150 -> AST2600/2700 VGA on bus 7)
    /// - `00:08.1` -> bus 5 (Internal Bus A: NBIF stub + FCH xHCI0)
    gpp_nic: GppBridge,
    gpp_cxl: GppBridge,
    gpp_nvme: GppBridge,
    gpp_vga: GppBridge,
    gpp_bus_a: GppBridge,
    /// Per-root-bridge AMD IOMMU PCI functions (`<rb_bus>:00.2`) and MMIO controllers.
    iommus: BTreeMap<u8, VeniceIommuSlot>,
    /// Optional PCIe NVMe SSD behind `00:01.2`.
    pub nvme: Option<Nvme>,
    /// Onboard ASPEED AST1150 bridge -> AST2600/2700 VGA behind `00:01.3`.
    vga_bridge: PcieFunction,
    vga: AstVga,
    /// Internal Bus A multifunction NBIF stub (`bus_a:00.0`) + FCH USB 3.x xHCI0 (`bus_a:00.3`).
    nbif_stub: PcieFunction,
    pub xhci: XhciController,
    /// Optional Intel 82574L GbE NIC behind `00:01.0`.
    pub nic: Option<IntelGbE>,
    pxe_wire: Option<Rc<RefCell<PxeWire>>>,
    /// Optional paired CXL Host Bridge (CHBCR) and Type-3 Memory Expander behind `00:01.1`.
    cxl: Option<CxlPort>,
    /// FCH peripherals.
    pub io: AddressMap,
    pic: Pic,
    isa_irqs: [Line; 16],
    pci_intr: PciIntr,
    pit: Pit,
    pit_irq: Line,
    pit_prev_level: bool,
    com1_irq: Line,
    nic_irq: Line,
    pub cmos: Cmos,
    cf9: Cf9Reset,
    fch_ioapic: IoApic,
    /// Per-root-bridge NBIO IOAPICs tagged with their RB bus for IOMMU DevID routing.
    nbio_ioapics: Vec<(u8, IoApic)>,
    psp_bar_mmio: PspBarMmio,
    pub fch_gpio: AmdGpio,
    i2c: [DesignWareI2c; 4],
    i2c_irqs: [Line; 4],
    fch_espi0: FchEspiMmio,
    pub smbus: AmdSmbus,
    pub tpm: Option<AmdTpm>,
    fch_acpi_mmio: Latch<0x2000>,
    fch_secondary_mmio: Latch<0x2000>,
    s5_reset_status: S5ResetStatus,
    sw_smi: Rc<RefCell<SwSmiState>>,
    apm_port: ApmPort,
    fch_smi_sts: FchSmiStatusMmio,
    hpet: Hpet,
    flash_mmio: FlashMmapView,
    ipmi_kcs: IpmiKcs,
    pci_cfg_addr: ConfigAddress,
    mmconf_base: u64,
    mmconf_len: u64,
    mmconf_enabled: bool,
    /// Persistent (non-drained) boot/ROM-Armor event log for `--mailbox-log`.
    boot_log: Vec<String>,
    trace_events: Vec<String>,
}

impl Venice {
    pub fn new(
        raw_flash: Vec<u8>,
        boot: PspBootImage,
        clock: Clock,
        console: Box<dyn Write>,
        config: VeniceConfig,
    ) -> Self {
        let mut ram = Ram::new(DEFAULT_TOM as usize);
        let load_ram = |ram: &mut Ram, base: u64, data: &[u8]| {
            let mut off = 0usize;
            while off + 8 <= data.len() {
                let v = u64::from_le_bytes(data[off..off + 8].try_into().unwrap());
                ram.write(base + off as u64, Width::B8, v);
                off += 8;
            }
            while off < data.len() {
                ram.write(base + off as u64, Width::B1, u64::from(data[off]));
                off += 1;
            }
        };
        // Load PSP-prepared 0x62 reset image and $BL2 table into DRAM.
        load_ram(&mut ram, boot.reset_dst, &boot.reset_image);
        load_ram(&mut ram, boot.bl2_ram_addr, &boot.bl2_bytes);

        // Populate synthetic APOB V2 at entry 0x61 destination.
        if let Some(apob_dst) = boot.apob_dst {
            let cxl_regions = if config.enable_cxl && config.cxl_capacity > 0 {
                vec![CxlApobRegion {
                    base: DEFAULT_CXL_HPA_BASE,
                    size: config.cxl_capacity,
                    socket: 0,
                    phys_nbio_map: 0x01,
                    interleave_ways: 0, // 1-way
                    interleave_granularity: 0,
                }]
            } else {
                Vec::new()
            };
            let apob_cfg = VeniceApobConfig {
                top_of_system_memory: DEFAULT_TOM,
                sockets: config.sockets,
                dies_per_socket: config.dies_per_socket,
                ccds_per_die: 1,
                cores_per_ccd: config.cores.clamp(1, MAX_CORES) as u8,
                threads_per_core: 1,
                cxl_regions,
                ..Default::default()
            };
            let holes = [MemoryHole {
                base: DEFAULT_TOM,
                size: 0x1_0000_0000 - DEFAULT_TOM,
                kind: HoleType::Mmio,
            }];
            let apob_bytes = build_venice_apob_v2(&apob_cfg, &holes);
            load_ram(&mut ram, apob_dst, &apob_bytes);
        }

        // Single shared NorFlash backing SPI100, ROM2/ROM3 MMIO, SMN ROM window, and peek.
        let nor_cfg = if raw_flash.len() > 32 * 1024 * 1024 {
            NorFlashConfig::w25q512jv()
        } else {
            NorFlashConfig::w25q256jv()
        };
        let nor_flash = NorFlash::from_bytes(raw_flash, nor_cfg);
        let mut spi_cfg = AmdSpi100Config::phoenix();
        spi_cfg.write_protected = config.spi_lockdown;
        spi_cfg.cycle_delay_ns = 0;
        let spi = AmdSpi100Controller::new(spi_cfg, nor_flash.clone(), clock.clone());
        let fch_smbus = FchPciFunc {
            spi: spi.clone(),
            bdf: Bdf::new(0, 0x14, 0),
            extra: Latch::default(),
        };
        let mut fch_lpc = FchPciFunc {
            spi: spi.clone(),
            bdf: Bdf::new(0, 0x14, 3),
            extra: Latch::default(),
        };
        // Program Qilian FCH LPC ROM3 64-bit base (`0x2FFD_0000_0000`) at 0xA8/0xAC
        // so DXE drivers such as AmdApcbDxeV4 find the linear 64 MiB flash window.
        fch_lpc.extra.write(0xa8, Width::B4, 0x0000_0000);
        fch_lpc.extra.write(0xac, Width::B4, 0x0000_2ffd);

        // Per-IOD SMN fabrics, Host Bridges, and Data Fabric functions (8 funcs per IOD).
        let total_iods =
            usize::from(config.sockets.max(1)) * usize::from(config.dies_per_socket.max(1));
        let mut smns = Vec::with_capacity(total_iods);
        let mut host_bridges = Vec::with_capacity(total_iods);
        let mut df_funcs = Vec::with_capacity(total_iods * 8);
        for s in 0..config.sockets.max(1) {
            for d in 0..config.dies_per_socket.max(1) {
                let idx = usize::from((s << 1) | d);
                let smn = Rc::new(RefCell::new(VeniceSmn::new(idx, nor_flash.clone())));
                host_bridges.push(VeniceHostBridge::new(Rc::clone(&smn)));
                smns.push(smn);
                let df = Rc::new(RefCell::new(DataFabricIod::new(
                    s,
                    d,
                    config.sockets.max(1),
                    config.dies_per_socket.max(1),
                    DEFAULT_TOM,
                )));
                for func in 0..8u8 {
                    df_funcs.push(DataFabricFunc {
                        df: Rc::clone(&df),
                        func,
                    });
                }
            }
        }

        // Optional Intel 82574L NIC with virtual PXE/DHCP/TFTP wire (reusing femu-net::pxe).
        let nic_irq = Line::new();
        let (nic, pxe_wire) = if config.enable_nic {
            let nic_cfg = IntelGbEConfig::new(MacFamily::Discrete82574L)
                .with_mac([0x00, 0x16, 0x3e, 0x52, 0x54, 0x01])
                .with_link(config.nic_link)
                .with_bar0_base(0xf020_0000)
                .with_interrupt_line(11);
            let wire = Rc::new(RefCell::new(PxeWire::new(PxeConfig::new(
                config.pxe_filename.clone(),
                config.pxe_bootfile.clone(),
            ))));
            let nic = IntelGbE::new(nic_cfg, Box::new(SharedPxeWire(Rc::clone(&wire))))
                .with_irq_line(nic_irq.clone());
            (Some(nic), Some(wire))
        } else {
            (None, None)
        };

        // Optional paired CXL Host Bridge (CHBCR) and Type-3 Memory Expander.
        let cxl = config.enable_cxl.then(|| CxlPort::new(config.cxl_capacity));

        // Legacy I/O address map (AST2700 SIO, COM1/COM2, POST 0x80, PMIO, PM_TMR).
        let mut io = AddressMap::new();
        let _ = io.map(0x2e, 2, "ast2700_sio", Ast2700Sio::default());
        let _ = io.map(0x4e, 2, "ast2700_sio_alt", Ast2700Sio::default());
        let _ = io.map(0x80, 4, "post80", PostPort::default());
        let _ = io.map(0x92, 1, "port92", Latch::<1>::default());
        let com1_irq = Line::new();
        let _ = io.map(0x2f8, 8, "com2", Uart::new(Box::new(std::io::sink())));
        let _ = io.map(
            0x3f8,
            8,
            "com1",
            Uart::new(console).with_interrupt(com1_irq.clone()),
        );
        let _ = io.map(0x400, 8, "acpi_pm1_400", Latch::<8>::default());
        let _ = io.map(0x408, 4, "acpi_pm_tmr_408", AcpiPmTimer::new(clock.clone()));
        let _ = io.map(0x800, 8, "acpi_pm1", Latch::<8>::default());
        let _ = io.map(0x808, 4, "acpi_pm_tmr", AcpiPmTimer::new(clock.clone()));
        let _ = io.map(0xcd6, 2, "fch_pmio", FchPmioPort::default());

        let isa_irqs: [Line; 16] = std::array::from_fn(|_| Line::new());
        let pit_irq = isa_irqs[0].clone();
        let pit = Pit::new(clock.clone(), pit_irq.clone());
        let pic = Pic::new(isa_irqs.clone());
        let cmos = Cmos::default();

        let mut nbio_ioapics = Vec::with_capacity(total_iods * 4);
        for iod in 0..total_iods {
            let die_base_bus = (iod as u8).wrapping_mul(0x80);
            for rb in 0..4u8 {
                let rb_bus = die_base_bus.wrapping_add(rb.wrapping_mul(0x20));
                nbio_ioapics.push((rb_bus, IoApic::with_8bit_id()));
            }
        }

        let psp_bar_mmio = PspBarMmio {
            smn: Rc::clone(&smns[0]),
        };
        let mut fch_gpio = AmdGpio::new(256);
        if !config.gpio_default_high {
            // PinConfig::default() is active_low=true (unasserted line => PinSts=1).
            // When gpio_default_high is false, switch to active_low=false so unasserted
            // pins read low (PinSts=0) without falsely asserting InterruptSts.
            for pin in 0..256u16 {
                fch_gpio.configure_pin(
                    pin,
                    PinConfig {
                        active_low: false,
                        ..PinConfig::default()
                    },
                );
            }
        }
        let i2c_irqs: [Line; 4] = std::array::from_fn(|_| Line::new());
        let i2c = std::array::from_fn(|_| {
            DesignWareI2c::new(
                DesignWareConfig::amd_fch(I2cSpeed::Standard100k),
                clock.clone(),
                I2cBus::new_shared(),
            )
        });

        // Per-root-bridge AMD IOMMUs: IOD0 (00, 20, 40) and IOD1 (80, A0, C0),
        // each aliasing its PCI capability block (`0x40..0x54`) to SMN `0x13f0_0040 + rb * 0x10_0000`.
        let mut iommus = BTreeMap::new();
        for (iod_idx, smn) in smns.iter().enumerate() {
            let die_base_bus = (iod_idx as u8).wrapping_mul(0x80);
            for rb in 0..3u32 {
                let bus = die_base_bus.wrapping_add((rb as u8).wrapping_mul(0x20));
                iommus.insert(
                    bus,
                    VeniceIommuSlot {
                        pci: VeniceIommuPci::new(Rc::clone(smn), rb),
                        iommu: AmdIommu::default(),
                    },
                );
            }
        }

        // Internal Bus A multifunction NBIF stub (bus_a:00.0) + FCH USB 3.x xHCI0 (bus_a:00.3).
        let nbif_stub = PcieFunction::new(Identity {
            vendor: AMD_VENDOR,
            device: 0x153e,
            revision: 0x00,
            class: 0x06_00_00,
            header_type: 0x80,
        });
        let mut xhci = XhciController::new(XhciConfig::amd_fch(4, 2), clock.clone());
        xhci.pci.header.interrupt_pin.set(4); // INTD#

        // Onboard ASPEED AST1150 -> AST2600/2700 VGA behind 00:01.3 (bus 6 -> bus 7).
        let mut vga_bridge = AstVga::ast1150_bridge();
        vga_bridge.write(0x18, Width::B4, (7u64 << 16) | (7u64 << 8) | 6u64);
        let vga = AstVga::ast2600();
        let sw_smi = Rc::new(RefCell::new(SwSmiState::default()));
        let mut fch_acpi_mmio = Latch::<0x2000>::default();
        // Default FCH PMIO Smbus0En (0x300): bit 4 = enable, bits 15:8 = 0x0B00
        fch_acpi_mmio.write(0x300, Width::B2, 0x0b10);
        // Default FCH PMIO SmiCmd port = 0xB2 (at FCH ACPI MMIO + 0x36A)
        fch_acpi_mmio.write(0x36a, Width::B2, 0x00b2);

        // Program board-supplied Qilian eSPI0 (0xFEC2_0000) I/O decode ranges (up to 3).
        let mut fch_espi0 = FchEspiMmio::default();
        fch_espi0.program_io_ranges(&config.espi_io_ranges);

        let boot_line = format!(
            "VENICE PSP boot: slot={:?} bl2={:#x} 0x62={:#x}@{:#010x} cs_base={:#010x} apob={:?} spi_lock={}",
            boot.boot_slot,
            boot.bios_dir_off,
            boot.reset_image.len(),
            boot.reset_dst,
            boot.reset_cs_base,
            boot.apob_dst.map(|a| format!("{a:#010x}")),
            config.spi_lockdown,
        );
        let boot_log = vec![boot_line.clone()];
        let trace_events = vec![boot_line];

        Self {
            config,
            ram,
            flash: nor_flash.clone(),
            boot,
            smns,
            host_bridges,
            df_funcs,
            fch_smbus,
            fch_lpc,
            spi,
            gpp_nic: GppBridge::new(2),
            gpp_cxl: GppBridge::new(3),
            gpp_nvme: GppBridge::new(4),
            gpp_vga: GppBridge::with_range(6, 7),
            gpp_bus_a: GppBridge::new(5),
            iommus,
            nvme: None,
            vga_bridge,
            vga,
            nbif_stub,
            xhci,
            nic,
            pxe_wire,
            cxl,
            io,
            pic,
            isa_irqs,
            pci_intr: PciIntr::default(),
            pit,
            pit_irq,
            pit_prev_level: false,
            com1_irq,
            nic_irq,
            cmos,
            cf9: Cf9Reset::default(),
            fch_ioapic: IoApic::with_8bit_id(),
            nbio_ioapics,
            psp_bar_mmio,
            fch_gpio,
            i2c,
            i2c_irqs,
            fch_espi0,
            smbus: AmdSmbus::default(),
            tpm: None,
            fch_acpi_mmio,
            fch_secondary_mmio: Latch::default(),
            s5_reset_status: S5ResetStatus::default(),
            apm_port: ApmPort(Rc::clone(&sw_smi)),
            fch_smi_sts: FchSmiStatusMmio(Rc::clone(&sw_smi)),
            sw_smi,
            hpet: Hpet::new(clock),
            flash_mmio: FlashMmapView(nor_flash),
            ipmi_kcs: IpmiKcs::with_product_id(0x2700, KcsUnknownPolicy::RejectInvalid),
            pci_cfg_addr: ConfigAddress::default(),
            mmconf_base: 0,
            mmconf_len: 0,
            mmconf_enabled: false,
            boot_log,
            trace_events,
        }
    }

    /// Returns the attached CXL Type-3 expander state, if present.
    pub fn cxl_state(&self) -> Option<&Rc<RefCell<CxlType3State>>> {
        self.cxl.as_ref().map(|port| &port.endpoint.state)
    }

    /// Persistent (non-drained) boot and ROM Armor event log for `--mailbox-log`.
    pub fn boot_log(&self) -> &[String] {
        &self.boot_log
    }

    /// Snapshot of PXE wire counters `(dhcp_offers, dhcp_acks, tftp_started, tftp_completed)`.
    pub fn pxe_stats(&self) -> Option<(u64, u64, u64, u64)> {
        self.pxe_wire.as_ref().map(|w| {
            let w = w.borrow();
            (
                w.dhcp_offers,
                w.dhcp_acks,
                w.tftp_downloads_started,
                w.tftp_downloads_completed,
            )
        })
    }

    /// Initial `CS.base` programmed by PSP before releasing x86.
    pub fn reset_cs_base(&self) -> u64 {
        self.boot.reset_cs_base
    }

    /// Returns all structured SMU/MPIO/PSP mailbox calls across all IODs for diffing.
    pub fn mailbox_log(&self) -> Vec<MailboxLogEntry> {
        let mut all = Vec::new();
        for smn in &self.smns {
            all.extend(smn.borrow().mailbox_log.iter().cloned());
        }
        all
    }

    /// Returns boot/platform trace events recorded during initialization.
    pub fn trace_events(&self) -> &[String] {
        &self.trace_events
    }

    /// Returns `(enabled, base, len)` of the ECAM / MMCONF window.
    pub fn mmconf(&self) -> (bool, u64, u64) {
        (self.mmconf_enabled, self.mmconf_base, self.mmconf_len)
    }

    /// Attaches a PCIe NVMe SSD controller behind `00:01.2`, backed by `disk`.
    pub fn attach_nvme(&mut self, disk: Vec<u8>) {
        self.nvme = Some(Nvme::new(disk));
    }

    /// Attaches a TPM 2.0 interface (CRB or TIS) at `0xFED4_0000`.
    pub fn attach_tpm(&mut self, tpm: AmdTpm) {
        self.tpm = Some(tpm);
    }

    /// Returns a copy of the attached NVMe disk bytes, if present.
    pub fn nvme_disk_bytes(&self) -> Option<Vec<u8>> {
        self.nvme.as_ref().map(Nvme::disk_bytes)
    }

    /// Returns whether a CF9 platform reset is pending.
    pub fn reset_pending(&self) -> bool {
        self.cf9.triggered
    }

    /// Returns a full copy of the SPI NOR flash image.
    pub fn flash_bytes(&self) -> Vec<u8> {
        let mut out = vec![0xffu8; self.flash.len()];
        self.flash.read_raw(0, &mut out);
        out
    }

    fn xhci_bar0(&self) -> Option<u64> {
        if self.xhci.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let lo = u64::from(self.xhci.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.xhci.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        (base != 0).then_some(base)
    }

    fn iommu_mmio_base_for(&self, addr: u64) -> Option<(u8, u64)> {
        for (&bus, slot) in &self.iommus {
            if let Some(base) = slot.pci.mmio_base()
                && addr >= base
                && addr < base.saturating_add(IOMMU_MMIO_LEN)
            {
                return Some((bus, base));
            }
        }
        None
    }

    fn rom3_base(&mut self) -> Option<u64> {
        let lo = self.fch_lpc.extra.read(0xa8, Width::B4);
        let hi = self.fch_lpc.extra.read(0xac, Width::B4);
        let base = (hi << 32) | (lo & !0x03ff_ffff);
        (base != 0).then_some(base)
    }

    fn pci_hit(&mut self, bdf: Bdf, reg: u64) -> Option<Hit<'_>> {
        let nic_bus = self.gpp_nic.secondary_bus();
        let cxl_bus = self.gpp_cxl.secondary_bus();
        let nvme_bus = self.gpp_nvme.secondary_bus();
        let bus_a = self.gpp_bus_a.secondary_bus();
        let vga_br_bus = self.gpp_vga.secondary_bus();
        let vga_br_sub = self.gpp_vga.subordinate_bus();
        let vga_bus = self.vga_bridge.read(0x19, Width::B1) as u8;
        match (bdf.bus, bdf.device, bdf.function) {
            // IOD0 Root Bridges matching DF bus map (0x00, 0x20, 0x40)
            (0x00 | 0x20 | 0x40, 0x00, 0) => {
                Some(Hit::new(&mut self.host_bridges[0], reg, "pci iod0_nb"))
            }
            // IOD1 Root Bridges matching DF bus map (0x80, 0xA0, 0xC0) if dual-IOD
            (0x80 | 0xa0 | 0xc0, 0x00, 0) if self.host_bridges.len() > 1 => {
                Some(Hit::new(&mut self.host_bridges[1], reg, "pci iod1_nb"))
            }
            // Per-root-bridge AMD IOMMUs (<rb_bus>:00.2)
            (bus, 0x00, 2) if self.iommus.contains_key(&bus) => self
                .iommus
                .get_mut(&bus)
                .map(|slot| Hit::new(&mut slot.pci, reg, "iommu_pci")),
            // GPP Root Port for NIC (00:01.0 -> secondary bus, default 2; always present as fn 0)
            (0x00, 0x01, 0) => Some(Hit::new(&mut self.gpp_nic, reg, "pci 00:01.0")),
            // GPP Root Port for CXL (00:01.1 -> secondary bus, default 3)
            (0x00, 0x01, 1) if self.cxl.is_some() => {
                Some(Hit::new(&mut self.gpp_cxl, reg, "pci 00:01.1"))
            }
            // GPP Root Port for NVMe (00:01.2 -> secondary bus, default 4)
            (0x00, 0x01, 2) => Some(Hit::new(&mut self.gpp_nvme, reg, "pci 00:01.2")),
            // GPP Root Port for onboard BMC VGA (00:01.3 -> secondary bus, default 6)
            (0x00, 0x01, 3) => Some(Hit::new(&mut self.gpp_vga, reg, "pci 00:01.3")),
            // Internal PCIe GPP Bridge 0 to Bus A (00:08.1 -> secondary bus, default 5)
            (0x00, 0x08, 1) => Some(Hit::new(&mut self.gpp_bus_a, reg, "pci 00:08.1")),
            // Intel 82574L NIC behind GPP NIC bridge
            (bus, 0x00, 0) if bus != 0 && bus == nic_bus => self
                .nic
                .as_mut()
                .map(|n| Hit::new(n.config_mut(), reg, "pci nic_82574l")),
            // CXL Type-3 Memory Expander behind GPP CXL bridge
            (bus, 0x00, 0) if bus != 0 && bus == cxl_bus => self
                .cxl
                .as_mut()
                .map(|port| Hit::new(&mut port.endpoint.pci, reg, "pci cxl_t3")),
            // NVMe SSD behind GPP NVMe bridge
            (bus, 0x00, 0) if bus != 0 && bus == nvme_bus => self
                .nvme
                .as_mut()
                .map(|nvme| Hit::new(&mut nvme.pci, reg, "nvme_pci")),
            // Internal Bus A: NBIF multifunction stub (bus_a:00.0) & FCH xHCI0 (bus_a:00.3)
            (bus, 0x00, 0) if bus != 0 && bus == bus_a => {
                Some(Hit::new(&mut self.nbif_stub, reg, "nbif_pci"))
            }
            (bus, 0x00, 3) if bus != 0 && bus == bus_a => {
                Some(Hit::new(&mut self.xhci.pci, reg, "xhci_pci"))
            }
            // AST1150 bridge -> AST2600/2700 VGA behind 00:01.3
            (bus, 0x00, 0) if bus != 0 && bus == vga_br_bus => {
                Some(Hit::new(&mut self.vga_bridge, reg, "ast1150_bridge"))
            }
            (bus, 0x00, 0)
                if bus != 0
                    && bus == vga_bus
                    && vga_br_bus != 0
                    && bus > vga_br_bus
                    && bus <= vga_br_sub =>
            {
                Some(Hit::new(self.vga.config_mut(), reg, "ast_vga"))
            }
            // Qilian FCH SMBus (00:14.0) & LPC/eSPI (00:14.3)
            (0x00, 0x14, 0) => Some(Hit::new(&mut self.fch_smbus, reg, "pci 00:14.0 (SMBus)")),
            (0x00, 0x14, 3) => Some(Hit::new(&mut self.fch_lpc, reg, "pci 00:14.3 (LPC)")),
            // Data Fabric v4.5: 00:18..1B.0..7
            (0x00, dev @ 0x18..=0x1b, func @ 0..=7) => {
                let idx = ((dev - 0x18) as usize) * 8 + (func as usize);
                self.df_funcs
                    .get_mut(idx)
                    .map(|df| Hit::new(df, reg, "pci df"))
            }
            _ => None,
        }
    }

    fn handle_pending_mpio_get_ask(&mut self) {
        const ASK_STRIDE: u64 = 0x34;
        for smn_rc in &self.smns {
            let pending = smn_rc.borrow_mut().pending_mpio_get_ask.take();
            if let Some((buf, count, state)) = pending {
                let mut per_group = [0u32; 16];
                for i in 0..u64::from(count) {
                    let ask = buf + i * ASK_STRIDE;
                    if ask + ASK_STRIDE > self.ram.len() as u64 {
                        break;
                    }
                    let lane_word = self.ram.read(ask, Width::B4) as u32;
                    let start_lane = lane_word & 0xffff;
                    let group = ((start_lane / 16) as usize).min(15);
                    let local_port = per_group[group];
                    per_group[group] = per_group[group].saturating_add(1);
                    let status_word = u32::from(state) | (local_port << 16);
                    self.ram
                        .write(ask + 0x20, Width::B4, u64::from(status_word));
                }
                smn_rc.borrow_mut().complete_mpio_get_ask();
            }
        }
    }

    fn handle_pending_psp_armor(&mut self) {
        for smn_rc in &self.smns {
            let pending = smn_rc.borrow_mut().pending_psp_cmd.take();
            if let Some((cmd, buf)) = pending {
                let ram_len = self.ram.len() as u64;
                let status = match cmd {
                    // ARMOR_ENTER_SMM_MODE (0x50): write flash_size to buf+0x08, lock SPI100.
                    0x50 => {
                        if buf == 0 || buf + 0x10 > ram_len {
                            C2P_STATUS_INVALID_PARAM
                        } else {
                            self.spi.set_write_protected(true);
                            self.ram.write(buf + 0x04, Width::B4, 0);
                            self.ram
                                .write(buf + 0x08, Width::B4, self.flash.len() as u64);
                            let msg = format!(
                                "PSP ROM Armor ENTER_SMM_MODE (buf={buf:#018x}) => flash_size={:#x} spi_locked=true",
                                self.flash.len()
                            );
                            self.boot_log.push(msg.clone());
                            self.trace_events.push(msg);
                            0
                        }
                    }
                    // ARMOR_SPI_TRANSACTION (0x51): execute RA_READ(1)/RA_WRITE(2)/RA_ERASE(3) against NorFlash.
                    0x51 => {
                        if buf == 0 || buf + 0x20 > ram_len {
                            C2P_STATUS_INVALID_PARAM
                        } else {
                            let tx = self.ram.read(buf + 0x08, Width::B4) as u32;
                            let data_ptr = self.ram.read(buf + 0x0c, Width::B8);
                            let offset = self.ram.read(buf + 0x14, Width::B4) as u32;
                            let size = self.ram.read(buf + 0x18, Width::B4) as usize;
                            let in_flash = (offset as usize)
                                .checked_add(size)
                                .is_some_and(|end| end <= self.flash.len());
                            let st = match tx {
                                1 if in_flash
                                    && data_ptr != 0
                                    && data_ptr.saturating_add(size as u64) <= ram_len =>
                                {
                                    let mut tmp = vec![0u8; size];
                                    self.flash.read_raw(offset, &mut tmp);
                                    for (i, &b) in tmp.iter().enumerate() {
                                        self.ram.write(
                                            data_ptr + i as u64,
                                            Width::B1,
                                            u64::from(b),
                                        );
                                    }
                                    0
                                }
                                2 if in_flash
                                    && data_ptr != 0
                                    && data_ptr.saturating_add(size as u64) <= ram_len =>
                                {
                                    let mut tmp = vec![0u8; size];
                                    for (i, slot) in tmp.iter_mut().enumerate() {
                                        *slot = self.ram.read(data_ptr + i as u64, Width::B1) as u8;
                                    }
                                    self.flash.program_raw(offset, &tmp);
                                    0
                                }
                                3 if in_flash
                                    && (offset & 0xfff) == 0
                                    && size > 0
                                    && (size & 0xfff) == 0 =>
                                {
                                    for sector in (offset..offset + size as u32).step_by(0x1000) {
                                        self.flash.erase_raw(sector, 0x1000);
                                    }
                                    0
                                }
                                _ => C2P_STATUS_INVALID_PARAM,
                            };
                            self.ram.write(buf + 0x04, Width::B4, u64::from(st));
                            let msg = format!(
                                "PSP ROM Armor SPI_TRANSACTION tx={tx} off={offset:#x} len={size:#x} => status={st:#x}"
                            );
                            self.boot_log.push(msg.clone());
                            self.trace_events.push(msg);
                            st
                        }
                    }
                    _ => C2P_STATUS_INVALID_PARAM,
                };
                smn_rc.borrow_mut().complete_psp_cmd(status);
            }
        }
    }
}

impl Chipset for Venice {
    fn memory(&mut self, addr: u64, _access: Access) -> Option<Hit<'_>> {
        // 1. DRAM (0..DEFAULT_TOM)
        if addr < self.ram.len() as u64 {
            return Some(Hit::new(&mut self.ram, addr, "ram").quiet());
        }

        // 2. ECAM / MMCONF window
        if self.mmconf_enabled
            && addr >= self.mmconf_base
            && addr < self.mmconf_base + self.mmconf_len
        {
            let off = addr - self.mmconf_base;
            let bus = ((off >> 20) & 0xff) as u8;
            let dev = ((off >> 15) & 0x1f) as u8;
            let func = ((off >> 12) & 0x7) as u8;
            let reg = off & 0xfff;
            let bdf = Bdf::new(bus, dev, func);
            return self.pci_hit(bdf, reg);
        }

        // 3. Intel 82574L NIC BAR0 (128 KiB), gated by root port aperture/MSE + endpoint MSE
        let nic_hit = self
            .gpp_nic
            .forwards_mem_addr(addr)
            .then(|| {
                self.nic.as_ref().and_then(|nic| {
                    let mse = (nic.config().command.get() & CMD_MEM_ENABLE) != 0;
                    let bar0 = u64::from(nic.config().bar[0].get() & !0xf);
                    (mse && bar0 != 0
                        && bar0 < 0xfffe_0000
                        && addr >= bar0
                        && addr < bar0 + 0x2_0000)
                        .then(|| addr - bar0)
                })
            })
            .flatten();
        if let Some(off) = nic_hit {
            return self
                .nic
                .as_mut()
                .map(|nic| Hit::new(nic, off, "nic_82574l"));
        }

        // 4. CXL Type-3 BAR0 (Component/HDM) and BAR2 (Device/Mailbox), gated by root port window
        if self.gpp_cxl.forwards_mem_addr(addr)
            && self
                .cxl
                .as_ref()
                .is_some_and(|port| port.decodes_bars(addr))
        {
            return self.cxl.as_mut().and_then(|port| port.bar_memory(addr));
        }

        // 4a. CXL Host Bridge Component Registers (CHBCR, 64 KiB):
        //     decoded at MPIO 0x30 registered trap base(s), falling back to CXL_CHBCR_BASE.
        if self.cxl.is_some() {
            let chbcr_base = {
                let smn = self.smns[0].borrow();
                if smn.chbcr_traps.is_empty() {
                    (CXL_CHBCR_BASE..CXL_CHBCR_BASE + CXL_CHBCR_LEN)
                        .contains(&addr)
                        .then_some(CXL_CHBCR_BASE)
                } else {
                    smn.chbcr_traps
                        .iter()
                        .map(|&(trap, _)| trap)
                        .find(|&base| addr >= base && addr < base.saturating_add(CXL_CHBCR_LEN))
                }
            };
            if let Some(base) = chbcr_base {
                return self
                    .cxl
                    .as_mut()
                    .map(|port| Hit::new(&mut port.host_bridge, addr - base, "cxl_chbcr"));
            }
        }

        // 4a2. CXL.mem committed HPA memory (gated by host-bridge + endpoint HDM decoders)
        if self.cxl.as_ref().is_some_and(|port| port.decodes_mem(addr)) {
            return self.cxl.as_mut().and_then(|port| port.cxl_memory(addr));
        }

        // 4b. AMD IOMMU MMIO (512 KiB per root bridge)
        if let Some((bus, iommu_base)) = self.iommu_mmio_base_for(addr) {
            return self
                .iommus
                .get_mut(&bus)
                .map(|slot| Hit::new(&mut slot.iommu, addr - iommu_base, "iommu"));
        }

        // 4c. PCIe NVMe controller BAR0 MMIO (gated by root port window + Command.MSE)
        if self.gpp_nvme.forwards_mem_addr(addr)
            && let Some(bar0) = self.nvme.as_ref().and_then(Nvme::bar0)
            && addr >= bar0
            && addr < bar0 + u64::from(nvme::BAR0_SIZE)
        {
            return self
                .nvme
                .as_mut()
                .map(|nvme| Hit::new(nvme, addr - bar0, "nvme"));
        }

        // 4d. Internal FCH xHCI0 controller BAR0 MMIO (64 KiB, gated by Bus A bridge window + MSE)
        if self.gpp_bus_a.forwards_mem_addr(addr)
            && let Some(bar0) = self.xhci_bar0()
            && addr >= bar0
            && addr < bar0 + XHCI_MMIO_LEN
        {
            return Some(Hit::new(&mut self.xhci, addr - bar0, "xhci"));
        }

        // 4e. Onboard ASPEED BMC VGA BAR MMIO windows (gated by root port, AST1150 bridge, and endpoint)
        if self.gpp_vga.forwards_mem_addr(addr)
            && bridge_forwards_mmio(&self.vga_bridge.header, addr)
            && (self.vga.config().command.get() & CMD_MEM_ENABLE) != 0
            && let Some((bar, base, _)) = self
                .vga
                .mmio_windows()
                .into_iter()
                .find(|&(_, base, len)| addr >= base && addr < base + len)
        {
            return self
                .vga
                .bar_device_for(bar)
                .map(|dev| Hit::new(dev, addr - base, "ast_vga"));
        }

        // 5. PSP BAR MMIO (1 MiB, programmed via SMN 0x13B1_02E0/02E4 on IOD0)
        if let Some(psp_base) = self.smns[0].borrow().psp_bar_base()
            && addr >= psp_base
            && addr < psp_base + 0x10_0000
        {
            return Some(Hit::new(&mut self.psp_bar_mmio, addr - psp_base, "psp_bar"));
        }

        // 5b. NBIO IOAPICs (256 B each, programmed via SMN 0x13B1_02F0/02F4 + rb*0x10_0000)
        for (iod_idx, smn_rc) in self.smns.iter().enumerate() {
            let smn = smn_rc.borrow();
            for rb in 0..4u32 {
                if let Some(base) = smn.ioapic_bar_base(rb)
                    && addr >= base
                    && addr < base + 0x100
                {
                    let idx = iod_idx * 4 + rb as usize;
                    drop(smn);
                    return Some(Hit::new(
                        &mut self.nbio_ioapics[idx].1,
                        addr - base,
                        "nbio_ioapic",
                    ));
                }
            }
            if let Some(fch_base) = smn.fch_acpi_mmio_base
                && addr >= fch_base
                && addr < fch_base + 0x2000
            {
                drop(smn);
                return Some(Hit::new(
                    &mut self.fch_secondary_mmio,
                    addr - fch_base,
                    "fch_secondary_mmio",
                ));
            }
        }

        // 6. FCH IOAPIC (0xFEC0_0000, 4 KiB)
        if (0xfec0_0000..0xfec0_1000).contains(&addr) {
            return Some(Hit::new(
                &mut self.fch_ioapic,
                addr - 0xfec0_0000,
                "fch_ioapic",
            ));
        }

        // 6. AMD SPI100 MMIO (0xFEC1_0000, 4 KiB)
        let (spi_base, spi_len) = self.spi.mmio_window();
        if addr >= spi_base && addr < spi_base + spi_len {
            return Some(Hit::new(&mut self.spi, addr - spi_base, "amd_spi100"));
        }

        // 6b. Qilian FCH eSPI0 MMIO (0xFEC2_0000, 4 KiB)
        if (0xfec2_0000..0xfec2_1000).contains(&addr) {
            return Some(Hit::new(
                &mut self.fch_espi0,
                addr - 0xfec2_0000,
                "fch_espi0",
            ));
        }

        // 7. HPET (0xFED0_0000, 1 KiB)
        if (0xfed0_0000..0xfed0_0400).contains(&addr) {
            return Some(Hit::new(&mut self.hpet, addr - 0xfed0_0000, "hpet"));
        }

        // 7b. Optional TPM 2.0 (CRB or TIS at 0xFED4_0000)
        if self
            .tpm
            .as_ref()
            .is_some_and(|tpm| (AmdTpm::BASE..AmdTpm::BASE + tpm.mmio_len()).contains(&addr))
        {
            return self
                .tpm
                .as_mut()
                .map(|tpm| Hit::new(tpm, addr - AmdTpm::BASE, "tpm2"));
        }

        // 8. Qilian FCH GPIO (0xFED8_1500..0xFED8_1900)
        if (0xfed8_1500..0xfed8_1500 + AMD_GPIO_MMIO_LEN).contains(&addr) {
            return Some(Hit::new(&mut self.fch_gpio, addr - 0xfed8_1500, "fch_gpio"));
        }

        // 8b. FCH SMI status/pointer registers (0xFED8_0280..0x298, W1C)
        if (0xfed8_0280..0xfed8_0298).contains(&addr) {
            return Some(Hit::new(
                &mut self.fch_smi_sts,
                addr - 0xfed8_0280,
                "fch_smi_sts",
            ));
        }

        // 8c. FCH PMxC0 (S5_RESET_STATUS, 0xFED8_03C0): dedicated W1C register
        if (0xfed8_03c0..0xfed8_03c4).contains(&addr) {
            return Some(Hit::new(
                &mut self.s5_reset_status,
                addr - 0xfed8_03c0,
                "fch_s5_reset_status",
            ));
        }

        // 8d. Qilian FCH SMBus host controller (0xFED8_0A00..0xFED8_0A20)
        if (AmdSmbus::MMIO_BASE..AmdSmbus::MMIO_BASE + AmdSmbus::LEN).contains(&addr) {
            return Some(Hit::new(
                &mut self.smbus,
                addr - AmdSmbus::MMIO_BASE,
                "fch_smbus",
            ));
        }

        // 9. Qilian FCH ACPI MMIO (0xFED8_0000..0xFED8_2000)
        if (0xfed8_0000..0xfed8_2000).contains(&addr) {
            return Some(Hit::new(
                &mut self.fch_acpi_mmio,
                addr - 0xfed8_0000,
                "fch_acpi_mmio",
            ));
        }

        // 9b. Qilian FCH DesignWare I2C0..I2C3 (0xFEDC_2000..0xFEDC_6000)
        for (idx, &base) in I2C_BASES.iter().enumerate() {
            if (base..base + DESIGNWARE_MMIO_LEN).contains(&addr) {
                return Some(Hit::new(&mut self.i2c[idx], addr - base, "fch_i2c"));
            }
        }

        // 10. Top 16 MiB Flash MMIO window (0xFF00_0000..0x1_0000_0000 -> BIOS region 0..16 MiB)
        if (0xff00_0000..0x1_0000_0000).contains(&addr) {
            return Some(Hit::new(
                &mut self.flash_mmio,
                addr - 0xff00_0000,
                "flash_rom",
            ));
        }

        // 11. Venice 64 MiB linear ROM3 window (base from FCH LPC 00:14.3 0xA8/0xAC)
        if let Some(rom3) = self.rom3_base()
            && (rom3..rom3 + 0x0400_0000).contains(&addr)
        {
            return Some(Hit::new(&mut self.flash_mmio, addr - rom3, "flash_rom3"));
        }

        None
    }

    fn port(&mut self, port: u16, _width: Width) -> Option<Hit<'_>> {
        // PIC
        if (0x20..=0x21).contains(&port) {
            return Some(Hit::new(
                &mut self.pic.master,
                u64::from(port - 0x20),
                "pic",
            ));
        }
        if (0xa0..=0xa1).contains(&port) {
            return Some(Hit::new(&mut self.pic.slave, u64::from(port - 0xa0), "pic"));
        }
        // PIT
        if (0x40..=0x43).contains(&port) {
            return Some(Hit::new(&mut self.pit, u64::from(port - 0x40), "pit"));
        }
        // CMOS/RTC
        if (0x70..=0x73).contains(&port) {
            return Some(Hit::new(&mut self.cmos, u64::from(port - 0x70), "cmos"));
        }
        // SW SMI command port (default 0xB2/0xB3, or relocated via FCH PMIO +0x36A)
        let smi_cmd = self.fch_acpi_mmio.read(0x36a, Width::B2) as u16;
        let smi_port = if smi_cmd != 0 { smi_cmd } else { 0xb2 };
        if (smi_port..smi_port.saturating_add(2)).contains(&port) {
            return Some(Hit::new(
                &mut self.apm_port,
                u64::from(port - smi_port),
                "apm_smi",
            ));
        }
        // FCH SMBus I/O window controlled by PMx00 (0xFED8_0300: bit 4 = enable, [15:8] = base)
        let pm00 = self.fch_acpi_mmio.read(0x300, Width::B2) as u16;
        if (pm00 & 0x0010) != 0 {
            let smbus_base = pm00 & 0xff00;
            if smbus_base != 0
                && (smbus_base..smbus_base.saturating_add(AmdSmbus::LEN as u16)).contains(&port)
            {
                return Some(Hit::new(
                    &mut self.smbus,
                    u64::from(port - smbus_base),
                    "fch_smbus",
                ));
            }
        }
        // FCH PCI_INTR routing table (0xC00/0xC01)
        if (0xc00..=0xc01).contains(&port) {
            return Some(Hit::new(
                &mut self.pci_intr,
                u64::from(port - 0xc00),
                "pci_intr",
            ));
        }
        // IPMI KCS (0xCA2/0xCA3)
        if port == 0xca2 || port == 0xca3 {
            return Some(Hit::new(
                &mut self.ipmi_kcs,
                u64::from(port - 0xca2),
                "ipmi_kcs",
            ));
        }
        // Port 0xCF9 Reset Control Register
        if port == 0xcf9 {
            return Some(Hit::new(&mut self.cf9, 0, "cf9_reset"));
        }
        // PCI Mechanism #1 (0xCF8 / 0xCFC..0xCFF)
        if port == 0xcf8 {
            return Some(Hit::new(&mut self.pci_cfg_addr, 0, "pci_cfg_addr"));
        }
        if (0xcfc..=0xcff).contains(&port) {
            if let Some((bdf, reg)) = self.pci_cfg_addr.target(port) {
                return self.pci_hit(bdf, reg);
            }
            return None;
        }
        self.io
            .lookup(u64::from(port))
            .map(|(dev, off, label)| Hit::new(dev, off, label.to_owned()))
    }

    fn peek(&mut self, addr: u64, _access: Access, buf: &mut [u8]) -> usize {
        if addr < self.ram.len() as u64 {
            let start = addr as usize;
            let avail = (self.ram.len() - start).min(buf.len());
            for (i, slot) in buf[..avail].iter_mut().enumerate() {
                *slot = self.ram.read((start + i) as u64, Width::B1) as u8;
            }
            return avail;
        }
        if (0xff00_0000..0x1_0000_0000).contains(&addr) {
            let start = (addr - 0xff00_0000) as usize;
            if start < self.flash.len() {
                let avail = (self.flash.len() - start).min(buf.len());
                self.flash.read_raw(start as u32, &mut buf[..avail]);
                return avail;
            }
        }
        if let Some(ref cxl) = self.cxl {
            let n = cxl.peek(addr, buf);
            if n > 0 {
                return n;
            }
        }
        0
    }

    fn tick(&mut self) {
        self.pit.tick();
        self.hpet.tick(&mut self.fch_ioapic);
        // Mirror ISA PIT (IRQ0 -> IOAPIC pin 2) without consuming pit_irq's edge so 8259 PIC
        // still sees legacy timer interrupts.
        let pit_lvl = self.pit_irq.level();
        if pit_lvl && !self.pit_prev_level {
            self.fch_ioapic.raise(2);
        }
        self.pit_prev_level = pit_lvl;
        self.fch_ioapic.set_level(4, self.com1_irq.level());
        self.spi.tick();
        self.handle_pending_mpio_get_ask();
        self.handle_pending_psp_armor();
        // Process IOMMU command buffers across all root bridges.
        for slot in self.iommus.values_mut() {
            slot.iommu.process_commands(&mut self.ram);
        }
        // Tick NVMe DMA (gated by root port Command.BME, translated through IOD0 RB0 IOMMU).
        let nvme_bus = self.gpp_nvme.secondary_bus();
        if nvme_bus != 0
            && self.gpp_nvme.forwards_dma()
            && let Some(nvme) = &mut self.nvme
            && nvme.has_pending()
            && let Some(slot) = self.iommus.get(&0)
        {
            let xlat = IommuTranslator {
                iommu: &slot.iommu,
                dev_id: u16::from(nvme_bus) << 8,
            };
            nvme.process_dma(&mut self.ram, &xlat);
        }
        // Tick internal FCH xHCI0 DMA (gated by Bus Master Enable, independent of MSE)
        // and mirror PCI Status.IS / INTx.
        let xhci_cmd = self.xhci.pci.header.command.get();
        if self.xhci_bar0().is_some() {
            self.xhci.set_dma_bme_enabled(
                self.gpp_bus_a.forwards_dma() && (xhci_cmd & CMD_BUS_MASTER != 0),
            );
            self.xhci.process(&mut self.ram);
        }
        let xhci_int_pending = self.xhci.interrupt_pending();
        let xhci_sts = self.xhci.pci.header.status.get();
        self.xhci.pci.header.status.set(if xhci_int_pending {
            xhci_sts | (1 << 3)
        } else {
            xhci_sts & !(1 << 3)
        });
        let xhci_irq_active = xhci_int_pending && (xhci_cmd & CMD_INTX_DISABLE) == 0;
        if let Some((_, ioapic)) = self.nbio_ioapics.first_mut() {
            ioapic.set_level(3, xhci_irq_active);
        }
        // Tick FCH DesignWare I2C controllers and deliver routed level-triggered interrupts.
        for (idx, (ctrl, line)) in self.i2c.iter_mut().zip(self.i2c_irqs.iter()).enumerate() {
            ctrl.process();
            line.set(ctrl.interrupt_pending());
            self.pci_intr.deliver_level(
                I2C_SOURCES[idx],
                line,
                &mut self.fch_ioapic,
                &self.isa_irqs,
            );
        }
        // Tick Intel 82574L NIC DMA + wire RX/TX (gated by root port Command.BME)
        if self.gpp_nic.forwards_dma()
            && let Some(ref mut nic) = self.nic
        {
            nic.process(&mut self.ram);
        }
        self.fch_ioapic.set_level(11, self.nic_irq.level());
        if let Some(tpm) = &mut self.tpm {
            tpm.tick(&mut self.ram);
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        [
            self.hpet.next_event_ns(),
            self.xhci.next_event_ns(),
            self.tpm.as_ref().and_then(AmdTpm::next_event_ns),
        ]
        .into_iter()
        .flatten()
        .chain(self.i2c.iter().filter_map(DesignWareI2c::next_event_ns))
        .min()
    }

    fn interrupt_pending(&mut self) -> bool {
        let iommus = &self.iommus;
        let ram = &mut self.ram;
        let fch = self
            .fch_ioapic
            .highest_pending_vector_with(|rte| resolve_ioapic_rte(iommus, ram, 0, 0x00a0, rte))
            .is_some();
        fch || self.nbio_ioapics.iter().any(|(bus, io)| {
            let dev_id = (u16::from(*bus) << 8) | 0x0001;
            io.highest_pending_vector_with(|rte| resolve_ioapic_rte(iommus, ram, *bus, dev_id, rte))
                .is_some()
        }) || self.pic.pending()
    }

    fn take_smi(&mut self) -> bool {
        let mut st = self.sw_smi.borrow_mut();
        std::mem::take(&mut st.pending)
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        let iommus = &self.iommus;
        let ram = &mut self.ram;
        if let Some(v) = self
            .fch_ioapic
            .acknowledge_with(|rte| resolve_ioapic_rte(iommus, ram, 0, 0x00a0, rte))
        {
            return v;
        }
        for (bus, io) in &mut self.nbio_ioapics {
            let dev_id = (u16::from(*bus) << 8) | 0x0001;
            if let Some(v) =
                io.acknowledge_with(|rte| resolve_ioapic_rte(iommus, ram, *bus, dev_id, rte))
            {
                return v;
            }
        }
        self.pic.acknowledge()
    }

    fn eoi(&mut self, vector: u8) {
        let iommus = &self.iommus;
        let ram = &mut self.ram;
        self.fch_ioapic.eoi_with(vector, |rte| {
            resolve_ioapic_rte(iommus, ram, 0, 0x00a0, rte)
        });
        for (bus, io) in &mut self.nbio_ioapics {
            let dev_id = (u16::from(*bus) << 8) | 0x0001;
            io.eoi_with(vector, |rte| {
                resolve_ioapic_rte(iommus, ram, *bus, dev_id, rte)
            });
        }
    }

    fn take_reset(&mut self) -> Option<ResetKind> {
        if std::mem::take(&mut self.cf9.triggered) {
            Some(ResetKind::Platform)
        } else {
            None
        }
    }

    fn msr_written(&mut self, index: u32, value: u64) {
        if index == MSR_MMIO_CONF_BASE {
            self.mmconf_enabled = value & 1 != 0;
            let raw_bits = (value >> 2) & 0xf;
            let bus_bits = if raw_bits == 0 { 8 } else { raw_bits.min(12) };
            self.mmconf_len = 1u64 << (20 + bus_bits);
            self.mmconf_base = value & 0x000f_ffff_fff0_0000;
        }
    }

    fn take_released_cores(&mut self) -> u64 {
        let cores_per_ccd = self.config.cores.clamp(1, MAX_CORES) as u32;
        let mut mask = 0u64;
        for smn in &self.smns {
            for (ccd, thread_bit) in smn.borrow_mut().pending_ap_launches.drain(..) {
                let ap = ccd.saturating_mul(cores_per_ccd).saturating_add(thread_bit);
                if ap < 64 {
                    mask |= 1u64 << ap;
                }
            }
        }
        mask
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        let mut out = std::mem::take(&mut self.trace_events);
        out.extend(self.fch_espi0.take_trace_events());
        out.extend(self.ipmi_kcs.take_trace_events());
        for v in self.spi.take_violations() {
            out.push(format!("SPI VIOLATION: {v}"));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_venice(gpio_default_high: bool) -> Venice {
        let mut boot = PspBootImage {
            efs_off: 0,
            efs_gen_word: 0,
            flash_window_base: 0,
            boot_slot: crate::psp_boot::PspBootSlot::Single,
            active_slot_range: None,
            bios_dir_off: 0,
            bl2_ram_addr: 0x10_0000,
            bl2_bytes: vec![0; 0x100],
            reset_dst: 0x7000_0000,
            reset_image: vec![0x90; 0x1000],
            reset_cs_base: 0x7000_0000,
            apob_dst: Some(0x0020_0000),
            rom_page: 0,
        };
        boot.reset_image[0xfff] = 0xf4;
        Venice::new(
            vec![0xff; 16 * 1024 * 1024],
            boot,
            Clock::new(),
            Box::new(std::io::sink()),
            VeniceConfig {
                gpio_default_high,
                ..VeniceConfig::default()
            },
        )
    }

    #[test]
    fn venice_exposes_rom3_base_gpio_polarity_iommus_cxl_mem_and_fch_peripherals() {
        // 1. gpio_default_high=true => PinSts(bit 16)=1, InterruptSts(bit 28)=0.
        let mut v = test_venice(true);
        let pin0 = {
            let hit = v.memory(0xfed8_1500, Access::default()).unwrap();
            hit.device.read(hit.offset, Width::B4) as u32
        };
        assert_ne!(pin0 & (1 << 16), 0, "PinSts must read high");
        assert_eq!(pin0 & (1 << 28), 0, "InterruptSts must start clear");

        // gpio_default_high=false => PinSts=0, InterruptSts=0.
        let mut v_low = test_venice(false);
        let pin0_low = {
            let hit = v_low.memory(0xfed8_1500, Access::default()).unwrap();
            hit.device.read(hit.offset, Width::B4) as u32
        };
        assert_eq!(pin0_low & (1 << 16), 0, "PinSts must read low");
        assert_eq!(pin0_low & (1 << 28), 0, "InterruptSts must start clear");

        // 2. FCH LPC 00:14.3 exposes Venice ROM3 64-bit base (0x2FFD_0000_0000) at 0xA8/0xAC.
        let rom3_lo = {
            let hit = v.pci_hit(Bdf::new(0, 0x14, 3), 0xa8).unwrap();
            hit.device.read(hit.offset, Width::B4)
        };
        let rom3_hi = {
            let hit = v.pci_hit(Bdf::new(0, 0x14, 3), 0xac).unwrap();
            hit.device.read(hit.offset, Width::B4)
        };
        assert_eq!((rom3_hi << 32) | rom3_lo, 0x2ffd_0000_0000);

        // 3. Per-RB IOMMUs (IOD0 + IOD1) alias PCI capability 0x40..0x54 to SMN and decode 512 KiB MMIO.
        for bus in [0x00u8, 0x20, 0x40, 0x80, 0xa0, 0xc0] {
            let id = {
                let hit = v.pci_hit(Bdf::new(bus, 0, 2), 0x00).unwrap();
                hit.device.read(hit.offset, Width::B4) as u32
            };
            assert_eq!(id & 0xffff, 0x1022);
        }
        // Programming RB0 IOMMU base via SMN moves the 512 KiB MMIO decoder and reflects in PCI 0x44.
        assert!(v.memory(0xfe80_0030, Access::default()).is_none());
        v.smns[0].borrow_mut().write(0x13f0_0044, 0xfe80_0001);
        let pci_bar = {
            let hit = v.pci_hit(Bdf::new(0, 0, 2), 0x44).unwrap();
            hit.device.read(hit.offset, Width::B4) as u32
        };
        assert_eq!(pci_bar, 0xfe80_0001);
        let iommu0_efr = {
            let hit = v.memory(0xfe80_0030, Access::default()).unwrap();
            hit.device.read(hit.offset, Width::B8)
        };
        assert_ne!(iommu0_efr, 0);

        // 4. CXL Type-3 BAR0 gated by root port aperture/MSE, and CXL.mem gated by MPIO-trapped CHBCR.
        {
            let hit = v.pci_hit(Bdf::new(3, 0, 0), 0x10).unwrap();
            hit.device.write(hit.offset, Width::B4, 0xe910_0000);
        }
        {
            let hit = v.pci_hit(Bdf::new(3, 0, 0), 0x04).unwrap();
            hit.device
                .write(hit.offset, Width::B2, u64::from(CMD_MEM_ENABLE));
        }
        // Root port 00:01.1 starts with Command=0, so CXL BAR0 must not decode yet.
        assert!(v.memory(0xe910_1010, Access::default()).is_none());
        // Program 00:01.1 Memory Base/Limit = 0xe910_0000..0xe91f_ffff and enable MSE.
        {
            let hit = v.pci_hit(Bdf::new(0, 1, 1), 0x20).unwrap();
            hit.device.write(hit.offset, Width::B4, 0xe910_e910);
        }
        {
            let hit = v.pci_hit(Bdf::new(0, 1, 1), 0x04).unwrap();
            hit.device
                .write(hit.offset, Width::B2, u64::from(CMD_MEM_ENABLE));
        }
        let hpa = DEFAULT_CXL_HPA_BASE;
        for (off, val) in [
            (0x1020u64, hpa & 0xffff_ffff),
            (0x1024, hpa >> 32),
            (0x1028, 0x4000_0000),
            (0x102c, 0),
            (0x1030, 1 << 9), // Commit
            (0x1014, 1 << 1), // HDM Global Enable
        ] {
            let hit = v.memory(0xe910_0000 + off, Access::default()).unwrap();
            hit.device.write(hit.offset, Width::B4, val);
        }
        // Endpoint HDM is committed, but CHBCR is not yet enabled/committed, so HPA must not decode.
        assert!(v.memory(hpa + 0x1230, Access::default()).is_none());
        // Register CHBCR trap at 0xfe61_0000 via Venice MPIO opcode 0x30 and commit host-bridge HDM decoder 0.
        let chbcr_trap = 0xfe61_0000u64;
        {
            use crate::venice_smn::{WH_MPIO_ARG0, WH_MPIO_CTRL, WH_MPIO_DOORBELL};
            let mut smn = v.smns[0].borrow_mut();
            smn.write(WH_MPIO_ARG0, chbcr_trap as u32);
            smn.write(WH_MPIO_ARG0 + 4, (chbcr_trap >> 32) as u32);
            smn.write(WH_MPIO_ARG0 + 8, 0);
            smn.write(WH_MPIO_ARG0 + 12, 0);
            smn.write(WH_MPIO_ARG0 + 16, 0);
            smn.write(WH_MPIO_ARG0 + 20, 0);
            smn.write(WH_MPIO_CTRL, 0x30 << 8);
            smn.write(WH_MPIO_DOORBELL, 1);
            assert_eq!(smn.read(WH_MPIO_CTRL), 0x8000_0001);
        }
        for (off, val) in [
            (0x1020u64, hpa & 0xffff_ffff),
            (0x1024, hpa >> 32),
            (0x1028, 0x4000_0000),
            (0x102c, 0),
            (0x1030, 1 << 9), // Commit
            (0x1014, 1 << 1), // HDM Global Enable
        ] {
            let hit = v.memory(chbcr_trap + off, Access::default()).unwrap();
            hit.device.write(hit.offset, Width::B4, val);
        }
        {
            let hit = v.memory(hpa + 0x1230, Access::default()).unwrap();
            hit.device
                .write(hit.offset, Width::B8, 0x0123_4567_89ab_cdef);
        }
        let readback = {
            let hit = v.memory(hpa + 0x1230, Access::default()).unwrap();
            hit.device.read(hit.offset, Width::B8)
        };
        assert_eq!(readback, 0x0123_4567_89ab_cdef);
        let mut peek_buf = [0u8; 8];
        assert_eq!(v.peek(hpa + 0x1230, Access::default(), &mut peek_buf), 8);
        assert_eq!(u64::from_le_bytes(peek_buf), 0x0123_4567_89ab_cdef);

        // 5. NVMe, xHCI, BMC VGA, and I2C decode cleanly with expected vendor IDs.
        v.attach_nvme(vec![0u8; 4096]);
        let nvme_vid = {
            let hit = v.pci_hit(Bdf::new(4, 0, 0), 0x00).unwrap();
            hit.device.read(hit.offset, Width::B2)
        };
        assert_eq!(nvme_vid, 0x144d);
        let xhci_vid = {
            let hit = v.pci_hit(Bdf::new(5, 0, 3), 0x00).unwrap();
            hit.device.read(hit.offset, Width::B2)
        };
        assert_eq!(xhci_vid, 0x1022);
        let vga_vid = {
            let hit = v.pci_hit(Bdf::new(7, 0, 0), 0x00).unwrap();
            hit.device.read(hit.offset, Width::B2)
        };
        assert_eq!(vga_vid, 0x1a03);
        assert!(v.memory(0xfedc_2000, Access::default()).is_some()); // I2C0
    }
}
