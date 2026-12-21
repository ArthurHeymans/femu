//! Strict AHCI 1.3.1 PCI host controller model on [`femu_bus::DmaBus`] and
//! [`femu_pci::PciEndpoint`].

use std::any::Any;
use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, Line, Ram, Width};
use femu_pci::{
    Bdf, CMD_IO_ENABLE, CMD_MEM_ENABLE, EndpointViolation, Header, Identity, PciDma, PciEndpoint,
    PcieFunction, QuiesceIssue,
};

use zerocopy::{FromZeros, IntoBytes};

use crate::device::{
    ATA_CMD_IDENTIFY_PACKET, ATA_CMD_PACKET, ATA_STS_BSY, ATA_STS_DRDY, ATA_STS_DRQ, ATA_STS_ERR,
    AhciDevice, CommandOutcome, LinkProfile, TransferKind,
};
use crate::violation::AhciViolation;
use crate::wire::{
    CommandHeader, HeaderFlags, PhysicalRegion, PioSetup, RegionFlags, RegisterD2h, RegisterH2d,
};

/// AHCI ABAR (BAR5) MMIO window size (8 KiB: covers HBA regs + up to 32 ports).
pub const AHCI_MMIO_LEN: u64 = 0x2000;
const ICH7_ABAR_LEN: u64 = 1024;
const ICH7_MOBILE_PORTS: u32 = 0x5;
/// Decoy MMIO BAR size (4 KiB) for BAR0/BAR1.
pub const DECOY_MMIO_LEN: u64 = 0x1000;
/// Decoy I/O BAR sizes for BAR2/BAR3/BAR4.
pub const DECOY_IO_LEN: u16 = 0x20;

const PORT_BASE: u64 = 0x100;
const PORT_SIZE: u64 = 0x80;
const MAX_PORTS: usize = 32;

// PCI config offsets
const INTEL_MAP_OFFSET: u64 = 0x90;
const INTEL_PCS_OFFSET: u64 = 0x92;
const INTEL_PCS_WINDOW_END: u64 = 0x94;

// HBA register offsets
const HBA_CAP: u64 = 0x00;
const HBA_GHC: u64 = 0x04;
const HBA_IS: u64 = 0x08;
const HBA_PI: u64 = 0x0c;
const HBA_VS: u64 = 0x10;
const HBA_CAP2: u64 = 0x24;
const HBA_BOHC: u64 = 0x28;

// GHC bits
const GHC_HR: u32 = 1 << 0;
const GHC_IE: u32 = 1 << 1;
const GHC_AE: u32 = 1 << 31;

// BOHC bits
const BOHC_BOS: u32 = 1 << 0;
const BOHC_OOS: u32 = 1 << 1;
const BOHC_OOC: u32 = 1 << 3;
const BOHC_BB: u32 = 1 << 4;

// Port register offsets
const PX_CLB: u64 = 0x00;
const PX_CLBU: u64 = 0x04;
const PX_FB: u64 = 0x08;
const PX_FBU: u64 = 0x0c;
const PX_IS: u64 = 0x10;
const PX_IE: u64 = 0x14;
const PX_CMD: u64 = 0x18;
const PX_TFD: u64 = 0x20;
const PX_SIG: u64 = 0x24;
const PX_SSTS: u64 = 0x28;
const PX_SCTL: u64 = 0x2c;
const PX_SERR: u64 = 0x30;
const PX_SACT: u64 = 0x34;
const PX_CI: u64 = 0x38;
const PX_SNTF: u64 = 0x3c;

// PxCMD bits
const PXCMD_ST: u32 = 1 << 0;
const PXCMD_SUD: u32 = 1 << 1;
const PXCMD_POD: u32 = 1 << 2;
const PXCMD_CLO: u32 = 1 << 3;
const PXCMD_FRE: u32 = 1 << 4;
const PXCMD_FR: u32 = 1 << 14;
const PXCMD_CR: u32 = 1 << 15;
const PXCMD_HPCP: u32 = 1 << 18;
const PXCMD_ESP: u32 = 1 << 21;
const PXCMD_ATAPI: u32 = 1 << 24;
const PXCMD_ICC_SHIFT: u32 = 28;

// PxIS bits
const PXIS_DHRS: u32 = 1 << 0;
const PXIS_PSS: u32 = 1 << 1;
const PXIS_DPS: u32 = 1 << 5;
const PXIS_TFES: u32 = 1 << 30;

/// Configuration for [`AhciController`].
#[derive(Debug, Clone)]
pub struct AhciConfig {
    pub pci_identity: Identity,
    /// Number of ports advertised in `CAP.NP + 1` (1..=32).
    pub num_ports: u8,
    /// Ports Implemented bitmap (`HBA.PI`).
    pub ports_implemented: u32,
    /// Number of command slots (`CAP.NCS + 1`, 1..=32).
    pub num_cmd_slots: u8,
    /// `CAP.S64A`: 64-bit DMA addressing capability.
    pub s64a: bool,
    /// `CAP.SSS`: Staggered Spin-Up supported.
    pub supports_sss: bool,
    /// `CAP.SCLO`: Command List Override supported.
    pub supports_clo: bool,
    /// `CAP.SXS`: External SATA supported.
    pub supports_sxs: bool,
    /// `CAP.SAM`: Supports AHCI Mode Only (when false, `GHC.AE` resets to 0).
    pub supports_ahci_only: bool,
    /// Populate non-zero decoy BAR0..BAR4 (MMIO + I/O) and trap if accessed.
    pub decoy_bars: bool,
    /// Intel Cougar Point / Panther Point PCS (`0x92`) quirk: ports are gated
    /// off until the driver enables them in PCI config `0x92` after HBA reset.
    pub intel_pcs_quirk: bool,
    /// Virtual time for `GHC.HR` HBA reset to complete.
    pub hba_reset_delay_ns: u64,
    /// Virtual time for `BOHC` BIOS/OS handoff (0 = `CAP2.BOH = 0`).
    pub bios_handoff_delay_ns: u64,
    /// Virtual time for `PxCMD.CR` and `PxCMD.FR` to clear after clearing `ST`/`FRE`.
    pub stop_delay_ns: u64,
    /// Virtual time for `PxCMD.CLO` to complete.
    pub clo_delay_ns: u64,
}

impl AhciConfig {
    /// Intel 6-series Cougar Point Mobile AHCI (`8086:1c03`, e.g. ThinkPad X220):
    /// decoy BAR0..BAR4, Intel PCS quirk, Staggered Spin-Up, 64-bit DMA.
    pub fn intel_cougar_point(num_ports: u8) -> Self {
        let ports_implemented = if num_ports >= 32 {
            u32::MAX
        } else {
            (1u32 << num_ports) - 1
        };
        Self {
            pci_identity: Identity {
                vendor: 0x8086,
                device: 0x1c03,
                revision: 0x04,
                class: 0x01_06_01,
                header_type: 0,
            },
            num_ports,
            ports_implemented,
            num_cmd_slots: 32,
            s64a: true,
            supports_sss: true,
            supports_clo: true,
            supports_sxs: true,
            supports_ahci_only: false,
            decoy_bars: true,
            intel_pcs_quirk: true,
            hba_reset_delay_ns: 5_000_000,
            bios_handoff_delay_ns: 0,
            stop_delay_ns: 1_000_000,
            clo_delay_ns: 1_000_000,
        }
    }

    /// Intel ICH9 AHCI (`8086:2922`, QEMU Q35 default): PCS-capable, 64-bit DMA.
    pub fn intel_ich9(num_ports: u8) -> Self {
        let mut cfg = Self::intel_cougar_point(num_ports);
        cfg.pci_identity.device = 0x2922;
        cfg.intel_pcs_quirk = true;
        cfg.supports_sss = false;
        cfg
    }

    /// 32-bit-only AHCI controller (`CAP.S64A = 0`, `CAP.SCLO = 0`) modeling legacy
    /// JMicron / Marvell / Silicon Image / early AMD SB600 controllers.
    pub fn legacy_32bit(num_ports: u8) -> Self {
        let mut cfg = Self::intel_ich9(num_ports);
        cfg.pci_identity = Identity {
            vendor: 0x1022,
            device: 0x7901,
            revision: 0x00,
            class: 0x01_06_01,
            header_type: 0,
        };
        cfg.intel_pcs_quirk = false;
        cfg.s64a = false;
        cfg.supports_clo = false;
        cfg.supports_sss = true;
        cfg.bios_handoff_delay_ns = 15_000_000;
        cfg
    }
}

/// Shared PCI PCS state between [`AhciPci`] and [`AhciController`].
#[derive(Debug, Default)]
struct PcsState {
    enabled: bool,
    enable_mask: u16,
    present_mask: u16,
}

/// PCI configuration space wrapper that intercepts Intel PCS (`0x92`).
pub struct AhciPci {
    pub func: PcieFunction,
    // ICH7-M resets in IDE mode. MAP[7:6] selects the visible PCI function.
    ich7_map: Option<u8>,
    pcs: Rc<RefCell<PcsState>>,
}

impl AhciPci {
    fn new(cfg: &AhciConfig, pcs: Rc<RefCell<PcsState>>) -> Self {
        let mut func = PcieFunction::new(cfg.pci_identity);
        if cfg.decoy_bars {
            func.header.set_mmio_bar(0, DECOY_MMIO_LEN as u32);
            func.header.set_mmio_bar(1, DECOY_MMIO_LEN as u32);
            func.header.set_io_bar(2, u32::from(DECOY_IO_LEN));
            func.header.set_io_bar(3, u32::from(DECOY_IO_LEN));
            func.header.set_io_bar(4, u32::from(DECOY_IO_LEN));
        }
        func.header.set_mmio_bar(5, AHCI_MMIO_LEN as u32);
        Self {
            func,
            pcs,
            ich7_map: None,
        }
    }

    fn abar_len(&self) -> u64 {
        if self.ich7_map.is_some() {
            ICH7_ABAR_LEN
        } else {
            AHCI_MMIO_LEN
        }
    }

    fn ahci_selected(&self) -> bool {
        self.ich7_map.is_none_or(|map| map & 0xc0 == 0x40)
    }

    fn select_map(&mut self, map: u8) {
        self.ich7_map = Some(map);
        let (device, class) = if self.ahci_selected() {
            (0x27c5, 0x010601)
        } else {
            (0x27c4, 0x01018a)
        };
        self.func.header.device.set(device);
        self.func.header.revision_class.set(class << 8 | 2);
    }

    fn read_pcs_u16(&self) -> u16 {
        let st = self.pcs.borrow();
        if self.ich7_map.is_some() {
            return st.enable_mask & 0xf | (st.present_mask & st.enable_mask & 0xf) << 4;
        }
        let present = (st.present_mask & st.enable_mask) << 8;
        (st.enable_mask & 0x3f) | present
    }
}

impl Device for AhciPci {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let pcs_enabled = self.pcs.borrow().enabled;
        let end = offset.saturating_add(width.bytes());
        if pcs_enabled && offset < INTEL_PCS_WINDOW_END && end > INTEL_MAP_OFFSET {
            let mut low = u32::from_le_bytes({
                let [b0, b1, ..] = self.func.read(INTEL_MAP_OFFSET, Width::B2).to_le_bytes();
                [b0, b1, 0, 0]
            });
            if let Some(map) = self.ich7_map {
                low = (low & 0xff00) | u32::from(map);
            }
            let [l0, l1, ..] = low.to_le_bytes();
            let [p0, p1] = self.read_pcs_u16().to_le_bytes();
            let pcs_window = [l0, l1, p0, p1];
            let mut out = [0u8; 8];
            for (slot, reg) in out
                .iter_mut()
                .take(usize::try_from(width.bytes()).unwrap_or(8))
                .zip(offset..end)
            {
                *slot = if (INTEL_MAP_OFFSET..INTEL_PCS_WINDOW_END).contains(&reg) {
                    pcs_window[usize::try_from(reg - INTEL_MAP_OFFSET).unwrap_or(0)]
                } else {
                    self.func.read(reg, Width::B1).to_le_bytes()[0]
                };
            }
            return u64::from_le_bytes(out);
        }
        self.func.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let pcs_enabled = self.pcs.borrow().enabled;
        if pcs_enabled && (0x90..0x94).contains(&offset) {
            let n = width.bytes();
            let mut cur_pcs = self.pcs.borrow().enable_mask;
            for i in 0..n {
                let reg = offset + i;
                let byte = ((value >> (i * 8)) & 0xff) as u8;
                if reg == 0x90 && self.ich7_map.is_some() {
                    self.select_map(byte);
                } else if reg == INTEL_PCS_OFFSET {
                    let mask = if self.ich7_map.is_some() { 0xf } else { 0x3f };
                    cur_pcs = (cur_pcs & 0xff00) | u16::from(byte & mask);
                } else if reg == INTEL_PCS_OFFSET + 1 {
                    // Upper byte (bits 8..13) is read-only port presence.
                } else {
                    self.func.write(reg, Width::B1, u64::from(byte));
                }
            }
            self.pcs.borrow_mut().enable_mask = cur_pcs;
            return;
        }
        self.func.write(offset, width, value);
    }

    fn reset(&mut self) {
        let pin = self.func.header.interrupt_pin.get();
        self.func.reset();
        self.func.header.interrupt_pin.set(pin);
        if self.ich7_map.is_some() {
            self.select_map(0);
        }
        self.pcs.borrow_mut().enable_mask = 0;
    }
}

/// Decoy BAR trap device: any read or write records [`AhciViolation::WrongBarAccess`].
pub struct DecoyBarTrap {
    bar: u8,
    violations: Rc<RefCell<Vec<AhciViolation>>>,
}

impl Device for DecoyBarTrap {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.violations
            .borrow_mut()
            .push(AhciViolation::WrongBarAccess {
                bar: self.bar,
                offset,
                write: false,
            });
        width.mask()
    }

    fn write(&mut self, offset: u64, _width: Width, _value: u64) {
        self.violations
            .borrow_mut()
            .push(AhciViolation::WrongBarAccess {
                bar: self.bar,
                offset,
                write: true,
            });
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LinkStage {
    /// Before spin-up / PCS enable.
    Disabled,
    /// Running initial link profile (before any COMRESET).
    Initial { start_ns: u64 },
    /// COMRESET is asserted (`PxSCTL.DET == 1`).
    InComreset,
    /// Running post-COMRESET link profile.
    PostComreset { start_ns: u64 },
    /// PHY offline (`PxSCTL.DET == 4`).
    Offline,
}

/// Lifecycle state of an AHCI port's link/signature/command engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PortActivity {
    /// Link is not established (`PxSSTS.DET != 3`).
    LinkDown,
    /// Link is up, waiting for initial `PxTFD.BSY` to clear before delivering signature FIS.
    /// `clear_at_ns = None` models stuck BSY until COMRESET.
    WaitingBsy { clear_at_ns: Option<u64> },
    /// Link is up and initial signature FIS has been delivered; ready to execute commands.
    Ready,
    /// Port halted on fatal error (`TFES`), DMA error, or `HangBusy`; cleared on `ST`
    /// transition, `CLO` completion, or `COMRESET`.
    ErrorHalted,
}

/// Per-port software reset state (AHCI 1.3.1 §10.4.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SoftReset {
    Idle,
    Asserted,
}

struct PortState {
    clb: u32,
    clbu: u32,
    fb: u32,
    fbu: u32,
    is: u32,
    ie: u32,
    cmd: u32,
    tfd: u32,
    sig: u32,
    sctl: u32,
    serr: u32,
    sact: u32,
    ci: u32,
    sntf: u32,

    device: Option<AhciDevice>,
    link_stage: LinkStage,
    activity: PortActivity,
    /// Time at which `PxCMD.CR` clears after `ST` 1->0.
    cr_clear_at_ns: Option<u64>,
    /// Time at which `PxCMD.FR` clears after `FRE` 1->0.
    fr_clear_at_ns: Option<u64>,
    /// Time at which `PxCMD.CLO` finishes.
    clo_done_at_ns: Option<u64>,
    /// Pending command latency `(slot, ready_at_ns)`.
    pending_cmd: Option<(u8, u64)>,
    soft_reset: SoftReset,
}

impl PortState {
    fn new(supports_sss: bool) -> Self {
        let mut cmd = PXCMD_POD;
        if !supports_sss {
            cmd |= PXCMD_SUD;
        }
        Self {
            clb: 0,
            clbu: 0,
            fb: 0,
            fbu: 0,
            is: 0,
            ie: 0,
            cmd,
            tfd: 0x7f,
            sig: 0xffff_ffff,
            sctl: 0,
            serr: 0,
            sact: 0,
            ci: 0,
            sntf: 0,
            device: None,
            link_stage: LinkStage::Disabled,
            activity: PortActivity::LinkDown,
            cr_clear_at_ns: None,
            fr_clear_at_ns: None,
            clo_done_at_ns: None,
            pending_cmd: None,
            soft_reset: SoftReset::Idle,
        }
    }

    fn reset_hw(&mut self, supports_sss: bool) {
        let mut cmd = PXCMD_POD;
        if !supports_sss {
            cmd |= PXCMD_SUD;
        }
        if let Some(dev) = &self.device {
            if dev.esata() {
                cmd |= PXCMD_ESP;
            }
            if dev.hot_plug() {
                cmd |= PXCMD_HPCP;
            }
        }
        self.clb = 0;
        self.clbu = 0;
        self.fb = 0;
        self.fbu = 0;
        self.is = 0;
        self.ie = 0;
        self.cmd = cmd;
        self.tfd = 0x7f;
        self.sig = 0xffff_ffff;
        self.sctl = 0;
        self.serr = 0;
        self.sact = 0;
        self.ci = 0;
        self.sntf = 0;
        self.link_stage = LinkStage::Disabled;
        self.activity = PortActivity::LinkDown;
        self.cr_clear_at_ns = None;
        self.fr_clear_at_ns = None;
        self.clo_done_at_ns = None;
        self.pending_cmd = None;
        self.soft_reset = SoftReset::Idle;
    }

    fn evaluate_det(&self, now: u64, pcs_ok: bool) -> (u32, Option<u64>) {
        let Some(dev) = &self.device else {
            return (0, None);
        };
        if !pcs_ok || (self.cmd & PXCMD_SUD) == 0 {
            return (0, None);
        }
        match self.link_stage {
            LinkStage::Disabled | LinkStage::InComreset => (0, None),
            LinkStage::Offline => (4, None),
            LinkStage::Initial { start_ns } => match dev.link_profile() {
                LinkProfile::Immediate => (3, None),
                LinkProfile::FlappingAfterComreset { initial_det, .. } => (*initial_det, None),
                LinkProfile::DelayedPhases(phases) => eval_phases(start_ns, now, phases),
            },
            LinkStage::PostComreset { start_ns } => match dev.link_profile() {
                LinkProfile::Immediate => (3, None),
                LinkProfile::FlappingAfterComreset {
                    post_comreset_phases,
                    ..
                } => eval_phases(start_ns, now, post_comreset_phases),
                LinkProfile::DelayedPhases(phases) => eval_phases(start_ns, now, phases),
            },
        }
    }

    fn ssts(&self, now: u64, pcs_ok: bool) -> u32 {
        let (det, _) = self.evaluate_det(now, pcs_ok);
        if det == 3 { 0x0000_0133 } else { det }
    }
}

fn eval_phases(start_ns: u64, now: u64, phases: &[(u64, u32)]) -> (u32, Option<u64>) {
    let mut cursor = start_ns;
    for &(dur, det) in phases {
        let end = cursor.saturating_add(dur);
        if now < end {
            return (det, Some(end));
        }
        cursor = end;
    }
    (3, None)
}

/// Strict AHCI 1.3.1 host controller with PCI config, decoy BAR traps, virtual time,
/// [`DmaBus`] contract checking, and [`PciEndpoint`] integration.
pub struct AhciController {
    pub config: AhciConfig,
    pub pci: AhciPci,
    clock: Clock,
    dma: DmaBus,
    irq_line: Option<Line>,
    pcs: Rc<RefCell<PcsState>>,
    violations: Rc<RefCell<Vec<AhciViolation>>>,
    decoy_traps: [DecoyBarTrap; 5],

    // HBA registers
    ghc: u32,
    hba_is: u32,
    bohc: u32,
    hba_reset_done_ns: Option<u64>,
    bohc_handoff_done_ns: Option<u64>,

    ports: Vec<PortState>,
}

impl AhciController {
    /// Mobile ICH7 has ports 0 and 2 wired on the X60. The disk is only
    /// accessible through AHCI after firmware selects it at D31:F2 MAP.
    pub fn ich7m(clock: Clock, irq: Line) -> Self {
        let mut cfg = AhciConfig::intel_ich9(4);
        cfg.pci_identity.device = 0x27c5;
        cfg.pci_identity.revision = 2;
        cfg.decoy_bars = false;
        cfg.s64a = false;
        cfg.ports_implemented = ICH7_MOBILE_PORTS;
        let mut hba = Self::new(cfg, clock).with_irq_line(irq);
        hba.pci.select_map(0);
        hba.pci.func.header.set_mmio_bar(5, ICH7_ABAR_LEN as u32);
        hba.pci.func.header.interrupt_pin.set(2);
        hba
    }

    pub fn new(config: AhciConfig, clock: Clock) -> Self {
        let num_ports = config.num_ports.clamp(1, MAX_PORTS as u8);
        let pcs = Rc::new(RefCell::new(PcsState {
            enabled: config.intel_pcs_quirk,
            enable_mask: 0,
            present_mask: 0,
        }));
        let pci = AhciPci::new(&config, pcs.clone());
        let dma_cfg = if config.s64a {
            DmaConfig::BIT64
        } else {
            DmaConfig::BIT32
        };
        let violations = Rc::new(RefCell::new(Vec::new()));
        let decoy_traps = std::array::from_fn(|i| DecoyBarTrap {
            bar: i as u8,
            violations: violations.clone(),
        });

        let ghc = if config.supports_ahci_only { GHC_AE } else { 0 };
        let bohc = if config.bios_handoff_delay_ns > 0 {
            BOHC_BOS
        } else {
            0
        };
        let ports = (0..num_ports as usize)
            .map(|_| PortState::new(config.supports_sss))
            .collect();

        Self {
            config,
            pci,
            clock,
            dma: DmaBus::new(dma_cfg),
            irq_line: None,
            pcs,
            violations,
            decoy_traps,
            ghc,
            hba_is: 0,
            bohc,
            hba_reset_done_ns: None,
            bohc_handoff_done_ns: None,
            ports,
        }
    }

    /// Connects an interrupt line driven by `GHC.IE && (IS != 0)`.
    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self
    }

    fn update_irq(&mut self) {
        if let Some(line) = &self.irq_line {
            let active = self.pci.ahci_selected()
                && self.ghc & GHC_IE != 0
                && self.hba_is != 0
                && self.pci.func.header.command.get() & femu_pci::CMD_INTX_DISABLE == 0;
            line.set(active);
        }
    }

    /// Attaches a SATA or ATAPI device to `port` (0-based).
    pub fn attach(&mut self, port: usize, device: AhciDevice) {
        assert!(port < self.ports.len(), "AHCI port {port} out of range");
        let esata = device.esata();
        let hot_plug = device.hot_plug();
        let p = &mut self.ports[port];
        p.device = Some(device);
        if esata {
            p.cmd |= PXCMD_ESP;
        }
        if hot_plug {
            p.cmd |= PXCMD_HPCP;
        }
        if port < 6 {
            self.pcs.borrow_mut().present_mask |= 1 << port;
        }
    }

    /// Returns the raw disk image bytes of a SATA disk attached to `port`, if any.
    pub fn port_disk_bytes(&self, port: usize) -> Option<&[u8]> {
        match self.ports.get(port)?.device.as_ref()? {
            AhciDevice::Sata(disk) => Some(&disk.data),
            AhciDevice::Atapi(_) => None,
        }
    }

    pub fn decoy_trap(&mut self, bar: usize) -> &mut DecoyBarTrap {
        &mut self.decoy_traps[bar]
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    pub fn take_violations(&mut self) -> Vec<AhciViolation> {
        let mut out = std::mem::take(&mut *self.violations.borrow_mut());
        for v in self.dma.take_violations() {
            out.push(AhciViolation::Dma(v));
        }
        out
    }

    /// Verifies that `ExitBootServices` quiesced the controller cleanly:
    /// `GHC.IE == 0`, and for every implemented port: `ST`, `CR`, `FRE`, `FR`, `IE`, `CI`, `SACT` == 0.
    pub fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        self.update_timers();
        let mut errs = Vec::new();
        if self.ghc & GHC_IE != 0 {
            errs.push(format!("GHC.IE still set ({:#x})", self.ghc));
        }
        for (i, p) in self.ports.iter().enumerate() {
            if self.config.ports_implemented & (1 << i) == 0 {
                continue;
            }
            if p.cmd & (PXCMD_ST | PXCMD_CR | PXCMD_FRE | PXCMD_FR) != 0 {
                errs.push(format!(
                    "port {i} still running after handoff (PxCMD={:#x})",
                    p.cmd
                ));
            }
            if p.ie != 0 {
                errs.push(format!(
                    "port {i} interrupts still enabled (PxIE={:#x})",
                    p.ie
                ));
            }
            if p.ci != 0 || p.sact != 0 {
                errs.push(format!(
                    "port {i} commands still active (PxCI={:#x}, PxSACT={:#x})",
                    p.ci, p.sact
                ));
            }
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    fn cap_reg(&self) -> u32 {
        let np = u32::from(self.config.num_ports.saturating_sub(1)) & 0x1f;
        let ncs = u32::from(self.config.num_cmd_slots.saturating_sub(1)) & 0x1f;
        let speed = if self.pci.ich7_map.is_some() { 1 } else { 3 };
        let mut cap = np | (ncs << 8) | (speed << 20);
        if self.config.supports_sxs {
            cap |= 1 << 5;
        }
        if self.config.supports_ahci_only {
            cap |= 1 << 18;
        }
        if self.config.supports_clo {
            cap |= 1 << 24;
        }
        if self.config.supports_sss {
            cap |= 1 << 27;
        }
        if self.config.s64a {
            cap |= 1 << 31;
        }
        cap
    }

    fn cap2_reg(&self) -> u32 {
        u32::from(self.config.bios_handoff_delay_ns > 0)
    }

    fn pcs_port_enabled(&self, port: usize) -> bool {
        if !self.config.intel_pcs_quirk || port >= 6 {
            return true;
        }
        self.pcs.borrow().enable_mask & (1 << port) != 0
    }

    fn update_timers(&mut self) {
        let now = self.clock.now();

        if let Some(done) = self.hba_reset_done_ns
            && now >= done
        {
            self.hba_reset_done_ns = None;
            self.ghc = if self.config.supports_ahci_only {
                GHC_AE
            } else {
                0
            };
            self.hba_is = 0;
            // AHCI §10.4.3: GHC.HR must not reset PCI configuration space (including Intel PCS 0x92).
            for p in &mut self.ports {
                p.reset_hw(self.config.supports_sss);
            }
        }

        if let Some(done) = self.bohc_handoff_done_ns
            && now >= done
        {
            self.bohc_handoff_done_ns = None;
            self.bohc = (self.bohc & !(BOHC_BOS | BOHC_BB)) | BOHC_OOS | BOHC_OOC;
        }

        for i in 0..self.ports.len() {
            let pcs_ok = self.pcs_port_enabled(i);
            let p = &mut self.ports[i];

            if let Some(t) = p.cr_clear_at_ns
                && now >= t
            {
                p.cr_clear_at_ns = None;
                p.cmd &= !PXCMD_CR;
            }
            if let Some(t) = p.fr_clear_at_ns
                && now >= t
            {
                p.fr_clear_at_ns = None;
                p.cmd &= !PXCMD_FR;
            }
            if let Some(t) = p.clo_done_at_ns
                && now >= t
            {
                p.clo_done_at_ns = None;
                p.cmd &= !PXCMD_CLO;
                p.tfd &= !(u32::from(ATA_STS_BSY) | u32::from(ATA_STS_DRQ));
                if matches!(
                    p.activity,
                    PortActivity::ErrorHalted | PortActivity::WaitingBsy { .. }
                ) {
                    p.activity = PortActivity::Ready;
                }
            }

            if p.link_stage == LinkStage::Disabled
                && p.device.is_some()
                && pcs_ok
                && (p.cmd & PXCMD_SUD) != 0
            {
                p.link_stage = LinkStage::Initial { start_ns: now };
            }

            let (det, _) = p.evaluate_det(now, pcs_ok);
            if det == 3 && p.activity == PortActivity::LinkDown {
                if let Some(dev) = &p.device {
                    if dev.faults().stuck_bsy_until_comreset {
                        p.tfd = u32::from(ATA_STS_BSY);
                        p.activity = PortActivity::WaitingBsy { clear_at_ns: None };
                    } else if dev.faults().initial_bsy_delay_ns > 0 {
                        p.tfd = u32::from(ATA_STS_BSY);
                        p.activity = PortActivity::WaitingBsy {
                            clear_at_ns: Some(
                                now.saturating_add(dev.faults().initial_bsy_delay_ns),
                            ),
                        };
                    } else {
                        p.tfd = u32::from(ATA_STS_DRDY);
                        p.sig = dev.signature();
                        p.activity = PortActivity::Ready;
                    }
                }
            } else if det != 3 {
                p.activity = PortActivity::LinkDown;
            }

            if let PortActivity::WaitingBsy {
                clear_at_ns: Some(t),
            } = p.activity
                && now >= t
                && let Some(dev) = &p.device
            {
                p.tfd = u32::from(ATA_STS_DRDY);
                p.sig = dev.signature();
                p.activity = PortActivity::Ready;
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let now = self.clock.now();
        let mut next: Option<u64> = None;
        let mut consider = |t: u64| {
            next = Some(next.map_or(t, |cur| cur.min(t)));
        };

        if let Some(t) = self.hba_reset_done_ns {
            consider(t);
        }
        if let Some(t) = self.bohc_handoff_done_ns {
            consider(t);
        }
        for (i, p) in self.ports.iter().enumerate() {
            if let Some(t) = p.cr_clear_at_ns {
                consider(t);
            }
            if let Some(t) = p.fr_clear_at_ns {
                consider(t);
            }
            if let Some(t) = p.clo_done_at_ns {
                consider(t);
            }
            if let PortActivity::WaitingBsy {
                clear_at_ns: Some(t),
            } = p.activity
            {
                consider(t);
            }
            if let Some((_, t)) = p.pending_cmd {
                consider(t);
            }
            let pcs_ok = self.pcs_port_enabled(i);
            let (_, link_next) = p.evaluate_det(now, pcs_ok);
            if let Some(t) = link_next {
                consider(t);
            }
        }
        next
    }

    /// Processes active port command lists via [`DmaBus`].
    pub fn process(&mut self, ram: &mut Ram) {
        self.update_timers();
        if self.hba_reset_done_ns.is_some() {
            return;
        }
        let now = self.clock.now();
        let num_ports = self.ports.len();
        for port_idx in 0..num_ports {
            if self.config.ports_implemented & (1 << port_idx) == 0 {
                continue;
            }
            let (st_cr, ci, ready) = {
                let p = &self.ports[port_idx];
                (
                    (p.cmd & PXCMD_ST) != 0 && (p.cmd & PXCMD_CR) != 0,
                    p.ci,
                    p.activity == PortActivity::Ready,
                )
            };
            if !st_cr || ci == 0 || !ready {
                continue;
            }

            let slot = ci.trailing_zeros() as u8;
            let latency = self.ports[port_idx]
                .device
                .as_ref()
                .map_or(0, |d| d.faults().command_latency_ns);
            if latency > 0 {
                match self.ports[port_idx].pending_cmd {
                    Some((s, ready_at)) if s == slot => {
                        if now < ready_at {
                            continue;
                        }
                        self.ports[port_idx].pending_cmd = None;
                    }
                    _ => {
                        self.ports[port_idx].pending_cmd =
                            Some((slot, now.saturating_add(latency)));
                        continue;
                    }
                }
            }

            self.execute_slot(ram, port_idx, slot);
        }
    }

    fn execute_slot(&mut self, ram: &mut Ram, port_idx: usize, slot: u8) {
        let port_u8 = port_idx as u8;
        let s64a = self.config.s64a;
        let (clb, fb, fre) = {
            let p = &self.ports[port_idx];
            (
                u64::from(p.clb) | if s64a { u64::from(p.clbu) << 32 } else { 0 },
                u64::from(p.fb) | if s64a { u64::from(p.fbu) << 32 } else { 0 },
                (p.cmd & PXCMD_FRE) != 0,
            )
        };

        if !self.dma.read_bytes(ram, "ahci.clb", clb, 1024, &mut []) {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }
        if fre && !self.dma.read_bytes(ram, "ahci.fb", fb, 256, &mut []) {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }

        let hdr_addr = clb + u64::from(slot) * size_of::<CommandHeader>() as u64;
        let mut hdr = CommandHeader::new_zeroed();
        if !self
            .dma
            .read_bytes(ram, "ahci.cmd_hdr", hdr_addr, 32, hdr.as_mut_bytes())
        {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }
        let address_mask = if s64a { u64::MAX } else { u64::from(u32::MAX) };
        let ctba = hdr.table_address.get() & address_mask;
        let flags = hdr.flags.get();
        let cfl = HeaderFlags::CFL.read(flags);
        let atapi_flag = HeaderFlags::ATAPI.is_set(flags);
        let is_write = HeaderFlags::WRITE.is_set(flags);
        let prdtl = hdr.prdt_length.get();

        if !(5..=16).contains(&cfl) {
            self.violations
                .borrow_mut()
                .push(AhciViolation::InvalidCommand {
                    port: port_u8,
                    slot,
                    reason: "CFL must be between 5 and 16 DWORDs",
                });
            self.fail_port_tfe(ram, port_idx, ATA_STS_DRDY | ATA_STS_ERR, 0x04);
            return;
        }

        let mut cfis = RegisterH2d::new_zeroed();
        if !self
            .dma
            .read_bytes(ram, "ahci.cfis", ctba, 128, cfis.as_mut_bytes())
        {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }
        let mut acmd = [0u8; 16];
        if !self
            .dma
            .read_bytes(ram, "ahci.acmd", ctba + 0x40, 16, &mut acmd)
        {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }

        if cfis.kind != 0x27 {
            self.violations
                .borrow_mut()
                .push(AhciViolation::InvalidCommand {
                    port: port_u8,
                    slot,
                    reason: "CFIS must be H2D Register FIS (0x27)",
                });
            self.fail_port_tfe(ram, port_idx, ATA_STS_DRDY | ATA_STS_ERR, 0x04);
            return;
        }

        // AHCI 1.3.1 §10.4.1 Software Reset: H2D Register FIS with C=0.
        if (cfis.flags & 0x80) == 0 {
            let srst = (cfis.control & 0x04) != 0;
            let clear_bsy = HeaderFlags::CLEAR_BUSY.is_set(flags);
            let p = &mut self.ports[port_idx];
            if srst {
                p.soft_reset = SoftReset::Asserted;
                p.tfd = u32::from(if clear_bsy { ATA_STS_DRDY } else { ATA_STS_BSY });
                p.ci &= !(1u32 << slot);
            } else {
                p.ci &= !(1u32 << slot);
                if p.soft_reset == SoftReset::Asserted {
                    p.soft_reset = SoftReset::Idle;
                    if let Some(dev) = p.device.as_ref() {
                        let sig = dev.signature();
                        p.sig = sig;
                        p.tfd = u32::from(ATA_STS_DRDY);
                        let fre = (p.cmd & PXCMD_FRE) != 0;
                        p.is |= PXIS_DHRS;
                        let raise_irq = p.is & p.ie != 0;
                        if fre {
                            let d2h = RegisterD2h::reset(sig);
                            let _ = self.dma.write_bytes(
                                ram,
                                "ahci.rfis",
                                fb + 0x40,
                                4,
                                d2h.as_bytes(),
                            );
                        }
                        if raise_irq {
                            self.hba_is |= 1 << port_idx;
                            self.update_irq();
                        }
                    }
                }
            }
            return;
        }

        let mut prdt_entries = Vec::with_capacity(usize::from(prdtl));
        let mut any_ioc = false;
        for idx in 0..usize::from(prdtl) {
            let entry_addr = ctba + 0x80 + (idx as u64) * size_of::<PhysicalRegion>() as u64;
            let mut region = PhysicalRegion::new_zeroed();
            if !self
                .dma
                .read_bytes(ram, "ahci.prdt", entry_addr, 16, region.as_mut_bytes())
            {
                self.ports[port_idx].activity = PortActivity::ErrorHalted;
                return;
            }
            let dba = region.data_address.get() & address_mask;
            let dbc_raw = RegionFlags::BYTE_COUNT.read(region.flags.get());
            if dbc_raw & 1 == 0 {
                self.violations
                    .borrow_mut()
                    .push(AhciViolation::InvalidCommand {
                        port: port_u8,
                        slot,
                        reason: "PRDT DBC byte count must be even (bit 0 == 1)",
                    });
            }
            let byte_count = (dbc_raw + 1) as usize;
            any_ioc |= RegionFlags::INTERRUPT.is_set(region.flags.get());
            prdt_entries.push((dba, byte_count));
        }

        let write_data = if is_write {
            let total: usize = prdt_entries.iter().map(|(_, len)| *len).sum();
            let mut buf = vec![0u8; total];
            let mut off = 0;
            for &(dba, len) in &prdt_entries {
                if !self
                    .dma
                    .read_bytes(ram, "ahci.data_out", dba, 2, &mut buf[off..off + len])
                {
                    self.ports[port_idx].activity = PortActivity::ErrorHalted;
                    return;
                }
                off += len;
            }
            Some(buf)
        } else {
            None
        };

        let outcome = match self.ports[port_idx].device.as_mut() {
            Some(AhciDevice::Sata(disk)) => {
                if atapi_flag {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::InvalidCommand {
                            port: port_u8,
                            slot,
                            reason: "ATAPI bit set in CommandHeader for SATA disk",
                        });
                }
                disk.execute_fis(&cfis, write_data.as_deref())
            }
            Some(AhciDevice::Atapi(drive)) => match cfis.command {
                ATA_CMD_IDENTIFY_PACKET => {
                    if atapi_flag {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::InvalidCommand {
                                port: port_u8,
                                slot,
                                reason: "ATAPI bit must be 0 for IDENTIFY PACKET DEVICE (0xA1)",
                            });
                    }
                    drive.execute_identify_packet()
                }
                ATA_CMD_PACKET => {
                    if !atapi_flag {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::InvalidCommand {
                                port: port_u8,
                                slot,
                                reason: "ATAPI bit must be 1 for PACKET command (0xA0)",
                            });
                    }
                    // Both DMA (feature_l & 1 == 1) and PIO (feature_l & 1 == 0) PACKET commands are valid.
                    drive.execute_packet(&acmd)
                }
                _ => CommandOutcome::TaskFileError {
                    status: ATA_STS_DRDY | ATA_STS_ERR,
                    error: 0x04,
                },
            },
            None => CommandOutcome::TaskFileError {
                status: ATA_STS_DRDY | ATA_STS_ERR,
                error: 0x04,
            },
        };

        match outcome {
            CommandOutcome::Success {
                read_data,
                status,
                transfer,
                sector_count,
            } => {
                let mut transferred: usize = 0;
                if !is_write && !read_data.is_empty() {
                    let mut src_off = 0;
                    for &(dba, len) in &prdt_entries {
                        if src_off >= read_data.len() {
                            break;
                        }
                        let chunk = len.min(read_data.len() - src_off);
                        if !self.dma.write_bytes(
                            ram,
                            "ahci.data_in",
                            dba,
                            2,
                            &read_data[src_off..src_off + chunk],
                        ) {
                            self.ports[port_idx].activity = PortActivity::ErrorHalted;
                            return;
                        }
                        src_off += chunk;
                        transferred += chunk;
                    }
                } else if is_write {
                    let expected = match self.ports[port_idx].device.as_ref() {
                        Some(AhciDevice::Sata(disk)) => disk.write_byte_len(&cfis),
                        _ => 0,
                    };
                    transferred = write_data.as_ref().map_or(0, |buf| expected.min(buf.len()));
                }

                let prdbc =
                    hdr_addr + std::mem::offset_of!(CommandHeader, bytes_transferred) as u64;
                let _ = self.dma.write_u32(
                    ram,
                    "ahci.prdbc",
                    prdbc,
                    4,
                    u32::try_from(transferred).unwrap_or(u32::MAX),
                );

                if fre {
                    if matches!(transfer, TransferKind::PioIn | TransferKind::PioOut) {
                        let pio =
                            PioSetup::new(status, transferred, transfer == TransferKind::PioIn);
                        let _ =
                            self.dma
                                .write_bytes(ram, "ahci.psfis", fb + 0x20, 4, pio.as_bytes());
                    }
                    // PIO reads finish with E_Status in the setup FIS itself.
                    if transfer != TransferKind::PioIn {
                        let d2h = RegisterD2h::new(status, 0, sector_count);
                        let _ =
                            self.dma
                                .write_bytes(ram, "ahci.rfis", fb + 0x40, 4, d2h.as_bytes());
                    }
                }

                let p = &mut self.ports[port_idx];
                p.tfd = u32::from(status);
                p.ci &= !(1 << slot);
                match transfer {
                    TransferKind::PioIn => p.is |= PXIS_PSS,
                    TransferKind::PioOut | TransferKind::Dma | TransferKind::NonData => {
                        p.is |= PXIS_DHRS;
                    }
                }
                if any_ioc {
                    p.is |= PXIS_DPS;
                }
                if p.is & p.ie != 0 {
                    self.hba_is |= 1 << port_idx;
                    self.update_irq();
                }
            }
            CommandOutcome::TaskFileError { status, error } => {
                self.fail_port_tfe(ram, port_idx, status, error);
            }
            CommandOutcome::HangBusy => {
                let p = &mut self.ports[port_idx];
                p.tfd = u32::from(ATA_STS_BSY);
                p.activity = PortActivity::ErrorHalted;
            }
        }
    }

    fn fail_port_tfe(&mut self, ram: &mut Ram, port_idx: usize, status: u8, error: u8) {
        let s64a = self.config.s64a;
        let (fb, fre) = {
            let p = &self.ports[port_idx];
            (
                u64::from(p.fb) | if s64a { u64::from(p.fbu) << 32 } else { 0 },
                (p.cmd & PXCMD_FRE) != 0,
            )
        };
        if fre && fb != 0 {
            let d2h = RegisterD2h::new(status, error, 0);
            let _ = self
                .dma
                .write_bytes(ram, "ahci.rfis", fb + 0x40, 4, d2h.as_bytes());
        }
        let p = &mut self.ports[port_idx];
        p.tfd = u32::from(status) | (u32::from(error) << 8);
        p.is |= PXIS_TFES | PXIS_DHRS;
        p.activity = PortActivity::ErrorHalted;
        if p.is & p.ie != 0 {
            self.hba_is |= 1 << port_idx;
            self.update_irq();
        }
    }

    fn read_hba_reg(&mut self, offset: u64) -> u32 {
        match offset {
            HBA_CAP => self.cap_reg(),
            HBA_GHC => self.ghc,
            HBA_IS => self.hba_is,
            HBA_PI => self.config.ports_implemented,
            HBA_VS => 0x0001_0301,
            HBA_CAP2 => self.cap2_reg(),
            HBA_BOHC => self.bohc,
            _ => 0,
        }
    }

    fn write_hba_reg(&mut self, offset: u64, value: u32) {
        match offset {
            HBA_GHC => {
                if value & GHC_HR != 0 {
                    if self.bohc & BOHC_BOS != 0 {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::BiosOwnedActive);
                    }
                    self.ghc |= GHC_HR;
                    let delay = self.config.hba_reset_delay_ns;
                    if delay == 0 {
                        self.hba_reset_done_ns = Some(self.clock.now());
                        self.update_timers();
                    } else {
                        self.hba_reset_done_ns = Some(self.clock.now().saturating_add(delay));
                    }
                    return;
                }
                if !self.config.supports_ahci_only {
                    if value & GHC_AE != 0 {
                        self.ghc |= GHC_AE;
                    } else {
                        self.ghc &= !GHC_AE;
                    }
                }
                if value & GHC_IE != 0 {
                    self.ghc |= GHC_IE;
                } else {
                    self.ghc &= !GHC_IE;
                }
                self.update_irq();
            }
            HBA_PI if self.pci.ich7_map.is_some() => {
                // Firmware can expose a subset of the chipset's SATA ports.
                self.config.ports_implemented = value & ICH7_MOBILE_PORTS;
            }
            HBA_IS => {
                self.hba_is &= !value;
                self.update_irq();
            }
            HBA_BOHC if self.config.bios_handoff_delay_ns > 0 => {
                if value & BOHC_OOC != 0 {
                    self.bohc &= !BOHC_OOC;
                }
                let old_oos = (self.bohc & BOHC_OOS) != 0;
                let new_oos = (value & BOHC_OOS) != 0;
                if !old_oos && new_oos {
                    self.bohc |= BOHC_OOS | BOHC_OOC;
                    if (self.bohc & BOHC_BOS) != 0 {
                        self.bohc |= BOHC_BB;
                        if self.bohc_handoff_done_ns.is_none() {
                            self.bohc_handoff_done_ns = Some(
                                self.clock
                                    .now()
                                    .saturating_add(self.config.bios_handoff_delay_ns),
                            );
                        }
                    }
                }
            }
            _ => {}
        }
    }

    fn read_port_reg(&mut self, port_idx: usize, reg: u64) -> u32 {
        if !self.config.supports_ahci_only && (self.ghc & GHC_AE) == 0 {
            self.violations
                .borrow_mut()
                .push(AhciViolation::PortAccessWithoutAhciEnable {
                    port: port_idx as u8,
                    offset: reg,
                    write: false,
                });
        }
        let now = self.clock.now();
        let pcs_ok = self.pcs_port_enabled(port_idx);
        let Some(p) = self.ports.get(port_idx) else {
            return 0;
        };
        match reg {
            PX_CLB => p.clb,
            PX_CLBU => {
                if self.config.s64a {
                    p.clbu
                } else {
                    0
                }
            }
            PX_FB => p.fb,
            PX_FBU => {
                if self.config.s64a {
                    p.fbu
                } else {
                    0
                }
            }
            PX_IS => p.is,
            PX_IE => p.ie,
            PX_CMD => p.cmd,
            PX_TFD => p.tfd,
            PX_SIG => p.sig,
            PX_SSTS => {
                let status = p.ssts(now, pcs_ok);
                if self.pci.ich7_map.is_some() && status & 0xf == 3 {
                    (status & !0xf0) | 0x10
                } else {
                    status
                }
            }
            PX_SCTL => p.sctl,
            PX_SERR => p.serr,
            PX_SACT => p.sact,
            PX_CI => p.ci,
            PX_SNTF => p.sntf,
            _ => 0,
        }
    }

    fn write_port_reg(&mut self, port_idx: usize, reg: u64, value: u32) {
        let port_u8 = port_idx as u8;
        if !self.config.supports_ahci_only && (self.ghc & GHC_AE) == 0 {
            self.violations
                .borrow_mut()
                .push(AhciViolation::PortAccessWithoutAhciEnable {
                    port: port_u8,
                    offset: reg,
                    write: true,
                });
        }
        if port_idx >= self.ports.len() || self.config.ports_implemented & (1 << port_idx) == 0 {
            self.violations
                .borrow_mut()
                .push(AhciViolation::UnimplementedPortAccess {
                    port: port_u8,
                    offset: reg,
                    write: true,
                });
            return;
        }
        let now = self.clock.now();
        let stop_delay = self.config.stop_delay_ns;
        let clo_delay = self.config.clo_delay_ns;
        let supports_sss = self.config.supports_sss;
        let supports_clo = self.config.supports_clo;
        let s64a = self.config.s64a;
        let bios_owned = (self.bohc & BOHC_BOS) != 0;
        let p = &mut self.ports[port_idx];

        match reg {
            PX_CLB => {
                if p.cmd & (PXCMD_ST | PXCMD_CR) != 0 {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::ClbWriteWhileRunning { port: port_u8 });
                } else {
                    p.clb = value;
                }
            }
            PX_CLBU => {
                if p.cmd & (PXCMD_ST | PXCMD_CR) != 0 {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::ClbWriteWhileRunning { port: port_u8 });
                } else if s64a {
                    p.clbu = value;
                }
            }
            PX_FB => {
                if p.cmd & (PXCMD_FRE | PXCMD_FR) != 0 {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::FbWriteWhileRunning { port: port_u8 });
                } else {
                    p.fb = value;
                }
            }
            PX_FBU => {
                if p.cmd & (PXCMD_FRE | PXCMD_FR) != 0 {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::FbWriteWhileRunning { port: port_u8 });
                } else if s64a {
                    p.fbu = value;
                }
            }
            PX_IS => {
                p.is &= !value;
            }
            PX_IE => {
                p.ie = value;
                if p.is & p.ie != 0 {
                    self.hba_is |= 1 << port_idx;
                }
            }
            PX_CMD => {
                let old = p.cmd;
                let old_st = old & PXCMD_ST != 0;
                let new_st = value & PXCMD_ST != 0;
                let old_fre = old & PXCMD_FRE != 0;
                let new_fre = value & PXCMD_FRE != 0;

                if old_fre && !new_fre {
                    if new_st || (old & PXCMD_CR) != 0 {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::ClearFreWhileRunning { port: port_u8 });
                    }
                    p.cmd &= !PXCMD_FRE;
                    if stop_delay == 0 {
                        p.cmd &= !PXCMD_FR;
                        p.fr_clear_at_ns = None;
                    } else {
                        p.fr_clear_at_ns = Some(now.saturating_add(stop_delay));
                    }
                } else if !old_fre && new_fre {
                    p.cmd |= PXCMD_FRE | PXCMD_FR;
                    p.fr_clear_at_ns = None;
                }

                if !old_st && new_st {
                    if bios_owned {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::BiosOwnedActive);
                    }
                    if p.cmd & PXCMD_FRE == 0 {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::StartWithoutFre { port: port_u8 });
                    }
                    if p.cmd & PXCMD_CR != 0 {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::StartWhileCrActive { port: port_u8 });
                    }
                    if p.tfd & (u32::from(ATA_STS_BSY) | u32::from(ATA_STS_DRQ)) != 0 {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::StartWhileDeviceBusy {
                                port: port_u8,
                                tfd: p.tfd,
                            });
                    }
                    p.cmd |= PXCMD_ST | PXCMD_CR;
                    p.cr_clear_at_ns = None;
                    if p.activity == PortActivity::ErrorHalted {
                        p.activity = PortActivity::Ready;
                    }
                } else if old_st && !new_st {
                    p.cmd &= !PXCMD_ST;
                    p.ci = 0;
                    p.sact = 0;
                    if p.activity == PortActivity::ErrorHalted {
                        p.activity = PortActivity::Ready;
                    }
                    p.pending_cmd = None;
                    if stop_delay == 0 {
                        p.cmd &= !PXCMD_CR;
                        p.cr_clear_at_ns = None;
                    } else {
                        p.cr_clear_at_ns = Some(now.saturating_add(stop_delay));
                    }
                }

                if supports_sss {
                    if value & PXCMD_SUD != 0 {
                        p.cmd |= PXCMD_SUD;
                    } else {
                        p.cmd &= !PXCMD_SUD;
                    }
                }

                if supports_clo && (value & PXCMD_CLO) != 0 {
                    p.cmd |= PXCMD_CLO;
                    if clo_delay == 0 {
                        p.cmd &= !PXCMD_CLO;
                        p.tfd &= !(u32::from(ATA_STS_BSY) | u32::from(ATA_STS_DRQ));
                        if matches!(
                            p.activity,
                            PortActivity::ErrorHalted | PortActivity::WaitingBsy { .. }
                        ) {
                            p.activity = PortActivity::Ready;
                        }
                    } else {
                        p.clo_done_at_ns = Some(now.saturating_add(clo_delay));
                    }
                }

                if value & PXCMD_ATAPI != 0 {
                    p.cmd |= PXCMD_ATAPI;
                } else {
                    p.cmd &= !PXCMD_ATAPI;
                }

                let _icc = (value >> PXCMD_ICC_SHIFT) & 0xf;
            }
            PX_SCTL => {
                let old_det = p.sctl & 0xf;
                let new_det = value & 0xf;
                p.sctl = value;
                match new_det {
                    1 => {
                        p.link_stage = LinkStage::InComreset;
                        p.activity = PortActivity::LinkDown;
                        p.tfd = 0x7f;
                        p.sig = 0xffff_ffff;
                        p.ci = 0;
                        p.sact = 0;
                        p.pending_cmd = None;
                    }
                    0 if old_det == 1 => {
                        if let Some(dev) = p.device.as_mut() {
                            dev.faults_mut().stuck_bsy_until_comreset = false;
                        }
                        p.link_stage = LinkStage::PostComreset { start_ns: now };
                    }
                    4 => {
                        p.link_stage = LinkStage::Offline;
                        p.activity = PortActivity::LinkDown;
                    }
                    _ => {}
                }
            }
            PX_SERR => {
                p.serr &= !value;
            }
            PX_SACT => {
                p.sact |= value;
            }
            PX_CI => {
                if value != 0 && (p.cmd & PXCMD_ST) == 0 {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::CommandIssuedWhileStopped {
                            port: port_u8,
                            ci: value,
                        });
                    return;
                }
                p.ci |= value;
            }
            PX_SNTF => {
                p.sntf &= !value;
            }
            _ => {}
        }
    }
}

impl Device for AhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.update_timers();
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let word = if aligned < PORT_BASE {
            self.read_hba_reg(aligned)
        } else {
            let rel = aligned - PORT_BASE;
            let port_idx = (rel / PORT_SIZE) as usize;
            let reg = rel % PORT_SIZE;
            self.read_port_reg(port_idx, reg)
        };
        (u64::from(word) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.update_timers();
        let aligned = offset & !3;
        let Some(part) = femu_bus::block::Write::new(offset, width, value).part(aligned, 4) else {
            return;
        };
        let is_w1c = if aligned < PORT_BASE {
            aligned == HBA_IS
        } else {
            matches!(
                (aligned - PORT_BASE) % PORT_SIZE,
                PX_IS | PX_SERR | PX_SNTF | PX_SACT | PX_CI
            )
        };
        let write_val = if is_w1c {
            // Do not read-modify-write W1C/RW1 registers: writing back existing
            // 1-bits would spuriously clear sibling bits or re-trigger commands.
            part.apply(0, u32::MAX.into(), 0)
        } else {
            let cur = if aligned < PORT_BASE {
                self.read_hba_reg(aligned)
            } else {
                let rel = aligned - PORT_BASE;
                self.read_port_reg((rel / PORT_SIZE) as usize, rel % PORT_SIZE)
            };
            // BOHC.OOC is W1C; mask it out of `old` so `write_hba_reg` clears it
            // only when the access explicitly writes a 1 to bit 3.
            let old = if aligned == HBA_BOHC {
                cur & !BOHC_OOC
            } else {
                cur
            };
            part.apply(u64::from(old), u32::MAX.into(), 0)
        } as u32;

        if aligned < PORT_BASE {
            self.write_hba_reg(aligned, write_val);
        } else {
            let rel = aligned - PORT_BASE;
            let port_idx = (rel / PORT_SIZE) as usize;
            let reg = rel % PORT_SIZE;
            self.write_port_reg(port_idx, reg, write_val);
        }
        self.update_irq();
    }

    fn reset(&mut self) {
        if self.pci.ich7_map.is_some() {
            self.config.ports_implemented = ICH7_MOBILE_PORTS;
        }
        self.ghc = if self.config.supports_ahci_only {
            GHC_AE
        } else {
            0
        };
        self.hba_is = 0;
        self.bohc = if self.config.bios_handoff_delay_ns > 0 {
            BOHC_BOS
        } else {
            0
        };
        self.hba_reset_done_ns = None;
        self.bohc_handoff_done_ns = None;
        self.dma.set_quiesced(false);
        let supports_sss = self.config.supports_sss;
        for port in &mut self.ports {
            port.reset_hw(supports_sss);
        }
        self.update_irq();
    }
}

impl PciEndpoint for AhciController {
    fn label(&self) -> &'static str {
        "ahci"
    }

    fn config(&self) -> &Header {
        &self.pci.func.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci.func.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let base = u64::from(self.pci.func.header.bar[5].get() & !0xf);
        (base != 0 && self.pci.ahci_selected()).then_some((base, self.pci.abar_len()))
    }

    fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        if self.pci.func.header.command.get() & CMD_MEM_ENABLE == 0 {
            return Vec::new();
        }
        let mut out = Vec::new();
        if self.config.decoy_bars {
            for idx in 0..2 {
                let base = u64::from(self.pci.func.header.bar[idx].get() & !0xf);
                if base != 0 {
                    out.push((idx as u8, base, DECOY_MMIO_LEN));
                }
            }
        }
        let abar = u64::from(self.pci.func.header.bar[5].get() & !0xf);
        if abar != 0 && self.pci.ahci_selected() {
            out.push((5, abar, self.pci.abar_len()));
        }
        out
    }

    fn io_windows(&self) -> Vec<(u8, u16, u16)> {
        if !self.config.decoy_bars || self.pci.func.header.command.get() & CMD_IO_ENABLE == 0 {
            return Vec::new();
        }
        let mut out = Vec::new();
        for idx in 2..5 {
            let base = (self.pci.func.header.bar[idx].get() & !0x3) as u16;
            if base != 0 {
                out.push((idx as u8, base, DECOY_IO_LEN));
            }
        }
        out
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn bar_device_for(&mut self, bar: u8) -> Option<&mut dyn Device> {
        match bar {
            0..=4 => Some(&mut self.decoy_traps[usize::from(bar)]),
            5 => Some(self),
            _ => None,
        }
    }

    fn assign_bars(&mut self, next_mmio32: &mut u64, next_io: &mut u16) {
        let mut cmd = CMD_MEM_ENABLE;
        if self.config.decoy_bars {
            for idx in 0..2 {
                let base = (*next_mmio32 + (DECOY_MMIO_LEN - 1)) & !(DECOY_MMIO_LEN - 1);
                *next_mmio32 = base + DECOY_MMIO_LEN;
                self.pci
                    .write(0x10 + (idx as u64) * 4, Width::B4, base & 0xffff_ffff);
            }
            for idx in 2..5 {
                let base = (*next_io + (DECOY_IO_LEN - 1)) & !(DECOY_IO_LEN - 1);
                *next_io = base.wrapping_add(DECOY_IO_LEN);
                self.pci
                    .write(0x10 + (idx as u64) * 4, Width::B4, u64::from(base));
            }
            cmd |= CMD_IO_ENABLE;
        }
        let len = self.pci.abar_len();
        let abar = (*next_mmio32 + (len - 1)) & !(len - 1);
        *next_mmio32 = abar + len;
        self.pci.write(0x24, Width::B4, abar & 0xffff_ffff);
        self.pci.write(0x04, Width::B2, u64::from(cmd));
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.dma.set_bme_enabled(dma.bme_allowed());
        if self.pci.ahci_selected() {
            self.process(dma.ram_mut());
        }
        self.update_irq();
    }

    fn next_event_ns(&self) -> Option<u64> {
        AhciController::next_event_ns(self)
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        self.take_violations()
            .into_iter()
            .map(|v| match v {
                AhciViolation::Dma(violation) => EndpointViolation::Dma { bdf, violation },
                other => EndpointViolation::Device {
                    bdf,
                    label: "ahci",
                    detail: Box::new(other),
                },
            })
            .collect()
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        match AhciController::check_quiesced(self) {
            Ok(()) => Vec::new(),
            Err(list) => list
                .into_iter()
                .map(|detail| QuiesceIssue::ControllerStillRunning {
                    bdf,
                    label: "ahci",
                    detail,
                })
                .collect(),
        }
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}
