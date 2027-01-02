//! Strict AHCI 1.3.1 PCI host controller model on [`femu_bus::DmaBus`] and
//! [`femu_pci::PciEndpoint`].

use std::any::Any;
use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{
    Clock, Device, DmaBus, DmaConfig, DmaPort, Line, LoanUse, Loans, NextTick, Reg, Width,
};
use femu_pci::{
    Bdf, CMD_IO_ENABLE, CMD_MEM_ENABLE, EndpointViolation, Header, Identity, PciDma, PciEndpoint,
    PcieFunction, QuiesceIssue,
};

use tock_registers::fields::Field;
use tock_registers::register_bitfields;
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
const SPT_ABAR_LEN: u64 = 0x800;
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

register_bitfields![u32,
    Cap [
        /// Number of ports, minus one.
        NP OFFSET(0) NUMBITS(5) [],
        SXS OFFSET(5) NUMBITS(1) [],
        /// Number of command slots, minus one.
        NCS OFFSET(8) NUMBITS(5) [],
        SAM OFFSET(18) NUMBITS(1) [],
        /// Interface speed.
        ISS OFFSET(20) NUMBITS(4) [
            Gen1 = 1,
            Gen3 = 3,
        ],
        SCLO OFFSET(24) NUMBITS(1) [],
        SSS OFFSET(27) NUMBITS(1) [],
        S64A OFFSET(31) NUMBITS(1) [],
    ],
    Ghc [
        HR OFFSET(0) NUMBITS(1) [],
        IE OFFSET(1) NUMBITS(1) [],
        AE OFFSET(31) NUMBITS(1) [],
    ],
    Bohc [
        /// BIOS owned semaphore.
        BOS OFFSET(0) NUMBITS(1) [],
        /// OS owned semaphore.
        OOS OFFSET(1) NUMBITS(1) [],
        /// OS ownership change.
        OOC OFFSET(3) NUMBITS(1) [],
        /// BIOS busy.
        BB OFFSET(4) NUMBITS(1) [],
    ],
    PxCmd [
        ST OFFSET(0) NUMBITS(1) [],
        SUD OFFSET(1) NUMBITS(1) [],
        POD OFFSET(2) NUMBITS(1) [],
        CLO OFFSET(3) NUMBITS(1) [],
        FRE OFFSET(4) NUMBITS(1) [],
        FR OFFSET(14) NUMBITS(1) [],
        CR OFFSET(15) NUMBITS(1) [],
        /// What firmware says about the port, once.
        HPCP OFFSET(18) NUMBITS(1) [],
        MPSP OFFSET(19) NUMBITS(1) [],
        CPD OFFSET(20) NUMBITS(1) [],
        ESP OFFSET(21) NUMBITS(1) [],
        ATAPI OFFSET(24) NUMBITS(1) [],
    ],
    PxIs [
        DHRS OFFSET(0) NUMBITS(1) [],
        PSS OFFSET(1) NUMBITS(1) [],
        DPS OFFSET(5) NUMBITS(1) [],
        TFES OFFSET(30) NUMBITS(1) [],
    ],
];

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
    /// `BAR5` (ABAR) MMIO aperture size in bytes (power of two; default [`AHCI_MMIO_LEN`]).
    pub abar_len: u64,
    /// The capabilities in `PxCMD` that firmware sets up. As on Intel PCHs,
    /// the first write after `PLTRST#` decides them, and `PI`. With `None`
    /// they are fixed.
    pub firmware_setup: Option<u32>,
    /// Bitmask of writable port-enable bits in Intel PCS (`0x92`): 6 for CPT, 4 for ICH7, 3 for SPT-LP.
    pub pcs_enable_mask: u16,
    /// Preserve bit 15 (`PCS.OOB_RETRY`) on Sunrise Point-LP.
    pub pcs_oob_retry: bool,
    /// Intel SATA indexed registers: `SIRI` (`0xa0`) selects which of 64 dwords
    /// `STRD` (`0xa4`) accesses.
    pub intel_sir: bool,
    /// The PCI capabilities of the SATA functions of a 6 or 7 series PCH.
    pub pch_capabilities: bool,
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
    fn initial_ghc(&self) -> Reg<u32, Ghc::Register> {
        Reg::new(Ghc::AE.val(self.supports_ahci_only.into()).value)
    }

    fn initial_bohc(&self) -> Reg<u32, Bohc::Register> {
        Reg::new(Bohc::BOS.val((self.bios_handoff_delay_ns > 0).into()).value)
    }

    /// Intel 6-series Cougar Point Mobile AHCI (`8086:1c03`, e.g. ThinkPad X220):
    /// decoy BAR0..BAR4, Intel PCS quirk, Staggered Spin-Up, 64-bit DMA.
    /// Sunrise Point-LP AHCI (`8086:9d03`, rev `0x21`, 3 ports, 2 KiB BAR5).
    /// Timing delays come from [`Self::intel_cougar_point`]; boards that zero
    /// delays for fast POST polling override them in the board layer.
    pub fn sunrise_point_lp() -> Self {
        let mut cfg = Self::intel_cougar_point(3);
        cfg.pch_capabilities = false;
        cfg.pci_identity = Identity::intel(0x9d03, 0x21, 0x01_06_01, 0x00);
        cfg.abar_len = SPT_ABAR_LEN;
        cfg.pcs_enable_mask = 0x07;
        cfg.pcs_oob_retry = true;
        cfg
    }

    /// As a PCH leaves reset, for a machine that runs its firmware.
    pub fn set_up_by_firmware(mut self) -> Self {
        self.firmware_setup = Some(PCH_PX_CMD_SETUP);
        self
    }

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
            abar_len: AHCI_MMIO_LEN,
            firmware_setup: None,
            pcs_enable_mask: 0x3f,
            pcs_oob_retry: false,
            intel_sir: true,
            pch_capabilities: true,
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
        cfg.pch_capabilities = false;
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
        cfg.intel_sir = false;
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
    writable_mask: u16,
    oob_retry: bool,
}

/// The Intel SATA initialization registers: 64 dwords behind an index and a
/// data register. Ones firmware never wrote read 0, as their reset values are
/// not documented.
#[derive(Device)]
#[device(reset = Self::forget)]
struct SataInit {
    #[reg(0x0, mask = 0xfc, write = Self::index_written)]
    siri: Reg<u32>,
    /// Holds a copy of the selected register.
    #[reg(0x4, write = Self::data_written, name = Self::data_name)]
    strd: Reg<u32>,

    registers: [u32; 64],
}

impl SataInit {
    const CONFIG_OFFSET: u64 = 0xa0;
    const LEN: u64 = 8;

    fn new() -> Self {
        Self {
            siri: Reg::default(),
            strd: Reg::default(),
            registers: [0; 64],
        }
    }

    fn selected(&mut self) -> &mut u32 {
        &mut self.registers[self.siri.get() as usize / 4]
    }

    fn index_written(&mut self, _old: u32) {
        let value = *self.selected();
        self.strd.set(value);
    }

    fn data_written(&mut self, _old: u32) {
        *self.selected() = self.strd.get();
    }

    fn data_name(&self) -> String {
        format!("strd[{:02x}]", self.siri.get())
    }

    fn forget(&mut self) {
        self.registers.fill(0);
    }
}

/// The capabilities of an Intel SATA function from 70h on. It sends one
/// message for all ports, with a 32-bit address, unlike [`femu_pci::Msi64`].
#[derive(Device)]
struct SataCapabilities {
    #[reg(0x00, ro, reset = 0xa801)]
    power_id: Reg<u16>,
    #[reg(0x02, ro, reset = self.power_defaults.0)]
    power: Reg<u16>,
    #[reg(0x04, mask = 0x0103, w1c = 0x8000, reset = self.power_defaults.1)]
    power_control: Reg<u16>,
    #[reg(0x10, ro, reset = 0x7005)]
    msi_id: Reg<u16>,
    #[reg(0x12, mask = 0x0001)]
    msi_control: Reg<u16>,
    #[reg(0x14, mask = 0xffff_fffc)]
    msi_address: Reg<u32>,
    #[reg(0x18)]
    msi_data: Reg<u16>,
    #[reg(0x38, ro, reset = 0x0010_0012)]
    sata: Reg<u32>,
    #[reg(0x3c, ro, reset = 0x0000_0048)]
    sata_bar: Reg<u32>,

    /// The power management capabilities and control after reset.
    power_defaults: (u16, u16),
}

impl SataCapabilities {
    const POWER: u8 = 0x70;
    const MSI: u8 = 0x80;

    fn new(power_defaults: (u16, u16)) -> Self {
        let mut capabilities = Self {
            power_id: Reg::default(),
            power: Reg::default(),
            power_control: Reg::default(),
            msi_id: Reg::default(),
            msi_control: Reg::default(),
            msi_address: Reg::default(),
            msi_data: Reg::default(),
            sata: Reg::default(),
            sata_bar: Reg::default(),
            power_defaults,
        };
        capabilities.reset();
        capabilities
    }

    /// Datasheet 307013, 12.1.26 to 12.1.39 and table 12-1. The table has 0 in
    /// the number of messages, although the text says four.
    fn ich7m() -> Self {
        Self::new((0x4002, 0))
    }

    /// The 6 series PCH (datasheet 324645, 14.1.23 to 14.1.35) and the 7
    /// series (326776, 14.1.27 to 14.1.39). A return from D3hot does not reset
    /// the function (NSFRST). The next capability would be the function level
    /// reset at B0h. That is not modelled, so the list ends before it.
    fn pch() -> Self {
        Self::new((0x4003, 1 << 3))
    }

    /// Where in the capabilities a configuration register is, if it is.
    fn offset(register: u64) -> Option<u64> {
        matches!(register, 0x70..0x78 | 0x80..0x8c | 0xa8..0xb0)
            .then(|| register - u64::from(Self::POWER))
    }
}

/// What a SATA function has besides AHCI.
enum SataFunction {
    Plain,
    Pch(SataCapabilities),
    /// It resets in IDE mode. MAP[7:6] selects the visible PCI function.
    Ich7M {
        map: u8,
        capabilities: SataCapabilities,
    },
}

impl SataFunction {
    fn capabilities(&self) -> Option<&SataCapabilities> {
        match self {
            Self::Plain => None,
            Self::Pch(capabilities) | Self::Ich7M { capabilities, .. } => Some(capabilities),
        }
    }

    fn capabilities_mut(&mut self) -> Option<&mut SataCapabilities> {
        match self {
            Self::Plain => None,
            Self::Pch(capabilities) | Self::Ich7M { capabilities, .. } => Some(capabilities),
        }
    }

    /// MAP of an ICH7-M.
    fn map(&self) -> Option<u8> {
        match self {
            Self::Ich7M { map, .. } => Some(*map),
            Self::Plain | Self::Pch(_) => None,
        }
    }
}

/// PCI configuration space wrapper that intercepts Intel PCS (`0x92`).
pub struct AhciPci {
    pub func: PcieFunction,
    function: SataFunction,
    abar_len: u64,
    pcs: Rc<RefCell<PcsState>>,
    sata_init: Option<SataInit>,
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
        func.header.set_mmio_bar(5, cfg.abar_len as u32);
        let function = if cfg.pch_capabilities {
            func.header.capabilities_ptr.set(SataCapabilities::MSI);
            func.header.status.set(femu_pci::PCI_STATUS_CAP_LIST);
            SataFunction::Pch(SataCapabilities::pch())
        } else {
            SataFunction::Plain
        };
        Self {
            func,
            pcs,
            function,
            abar_len: cfg.abar_len,
            sata_init: cfg.intel_sir.then(SataInit::new),
        }
    }

    fn sata_init_offset(offset: u64) -> Option<u64> {
        offset
            .checked_sub(SataInit::CONFIG_OFFSET)
            .filter(|at| *at < SataInit::LEN)
    }

    fn abar_len(&self) -> u64 {
        if self.function.map().is_some() {
            ICH7_ABAR_LEN
        } else {
            self.abar_len
        }
    }

    fn ahci_selected(&self) -> bool {
        self.function.map().is_none_or(|map| map & 0xc0 == 0x40)
    }

    /// In D3hot only the configuration space is there.
    fn ahci_runs(&self) -> bool {
        let in_d3hot = |capabilities: &SataCapabilities| capabilities.power_control.get() & 3 == 3;
        self.ahci_selected() && !self.function.capabilities().is_some_and(in_d3hot)
    }

    /// The message for an interrupt, if software wants one instead of INTx.
    fn msi_message(&self) -> Option<(u64, u16)> {
        let msi = self.function.capabilities()?;
        (msi.msi_control.get() & 1 != 0).then(|| (msi.msi_address.get().into(), msi.msi_data.get()))
    }

    fn select_map(&mut self, value: u8) {
        let SataFunction::Ich7M { map, .. } = &mut self.function else {
            return;
        };
        *map = value;
        let (device, class) = if self.ahci_selected() {
            (0x27c5, 0x010601)
        } else {
            (0x27c4, 0x01018a)
        };
        self.func.header.device.set(device);
        self.func.header.revision_class.set(class << 8 | 2);
        // 12.1.18: an IDE function has no messages.
        let first = if self.ahci_selected() && value & 3 == 0 {
            SataCapabilities::MSI
        } else {
            SataCapabilities::POWER
        };
        self.func.header.capabilities_ptr.set(first);
    }

    /// Firmware can hide the SATA capability of an ICH7-M with SCRD, 94h bit
    /// 30 (12.1.35). It is not in the list of an IDE function either (12.1.26).
    fn update_sata_capability(&mut self) {
        let disabled = self.func.read(0x94, Width::B4) & (1 << 30) != 0;
        let listed = self.ahci_selected() && !disabled;
        if let SataFunction::Ich7M { capabilities, .. } = &mut self.function {
            capabilities
                .power_id
                .set(if listed { 0xa801 } else { 0x0001 });
            let (sata, sata_bar) = if disabled {
                (0, 0)
            } else {
                (0x0010_0012, 0x48)
            };
            capabilities.sata.set(sata);
            capabilities.sata_bar.set(sata_bar);
        }
    }

    fn read_pcs_u16(&self) -> u16 {
        let st = self.pcs.borrow();
        if self.function.map().is_some() {
            return st.enable_mask & 0xf | (st.present_mask & st.enable_mask & 0xf) << 4;
        }
        let present = (st.present_mask & st.enable_mask & st.writable_mask) << 8;
        let retry = if st.oob_retry {
            st.enable_mask & (1 << 15)
        } else {
            0
        };
        (st.enable_mask & st.writable_mask) | present | retry
    }
}

impl Device for AhciPci {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if let (Some(init), Some(at)) = (&mut self.sata_init, Self::sata_init_offset(offset)) {
            return init.read(at, width);
        }
        if let Some(at) = SataCapabilities::offset(offset) {
            self.update_sata_capability();
            if let Some(capabilities) = self.function.capabilities_mut() {
                return capabilities.read(at, width);
            }
        }
        let pcs_enabled = self.pcs.borrow().enabled;
        let end = offset.saturating_add(width.bytes());
        if pcs_enabled && offset < INTEL_PCS_WINDOW_END && end > INTEL_MAP_OFFSET {
            let mut low = u32::from_le_bytes({
                let [b0, b1, ..] = self.func.read(INTEL_MAP_OFFSET, Width::B2).to_le_bytes();
                [b0, b1, 0, 0]
            });
            if let Some(map) = self.function.map() {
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
        if let (Some(init), Some(at)) = (&mut self.sata_init, Self::sata_init_offset(offset)) {
            return init.write(at, width, value);
        }
        if let Some(at) = SataCapabilities::offset(offset)
            && let Some(capabilities) = self.function.capabilities_mut()
        {
            return capabilities.write(at, width, value);
        }
        let pcs_enabled = self.pcs.borrow().enabled;
        if pcs_enabled && (0x90..0x94).contains(&offset) {
            let n = width.bytes();
            let mut cur_pcs = self.pcs.borrow().enable_mask;
            for i in 0..n {
                let reg = offset + i;
                let byte = ((value >> (i * 8)) & 0xff) as u8;
                if reg == 0x90 && self.function.map().is_some() {
                    self.select_map(byte);
                } else if reg == INTEL_PCS_OFFSET {
                    let mask = self.pcs.borrow().writable_mask as u8;
                    cur_pcs = (cur_pcs & 0xff00) | u16::from(byte & mask);
                } else if reg == INTEL_PCS_OFFSET + 1 {
                    // Bits 13:8 are read-only port presence; bit 15 is OOB_RETRY on SPT-LP.
                    if self.pcs.borrow().oob_retry {
                        cur_pcs = (cur_pcs & !(1 << 15)) | (u16::from(byte & 0x80) << 8);
                    }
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
        if let Some(capabilities) = self.function.capabilities_mut() {
            capabilities.reset();
        }
        self.select_map(0);
        self.pcs.borrow_mut().enable_mask = 0;
        if let Some(init) = &mut self.sata_init {
            init.reset();
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match (&self.sata_init, Self::sata_init_offset(offset)) {
            (Some(init), Some(at)) => init.name(at),
            _ => self.func.name(offset),
        }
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

/// The number of a command in [`Loans`].
fn task(port_idx: usize, slot: u8) -> u32 {
    port_idx as u32 * 32 + u32::from(slot)
}

fn port_and_slot(task: u32) -> (u8, u8) {
    ((task / 32) as u8, (task % 32) as u8)
}

/// A command as software left it in memory.
struct Command {
    header: CommandHeader,
    table: u64,
    fis: RegisterH2d,
    packet: [u8; 16],
    /// Address and length of each buffer, after [`read_regions`](Self::read_regions).
    regions: Vec<(u64, usize)>,
    interrupt: bool,
}

enum BadCommand {
    /// The controller could not read it. [`DmaBus`] knows why.
    Unreadable,
    Malformed(&'static str),
}

impl Command {
    const REGIONS: u64 = 0x80;

    fn read(dma: &mut DmaBus, port: &mut DmaPort<'_>, header_at: u64) -> Result<Self, BadCommand> {
        // Without 64-bit addressing the upper halves are reserved.
        let mask = dma.config().max_addr;
        let mut read = |label, at, align, out: &mut [u8]| {
            dma.read_bytes(port, label, at, align, out)
                .then_some(())
                .ok_or(BadCommand::Unreadable)
        };
        let mut header = CommandHeader::new_zeroed();
        read("ahci.cmd_hdr", header_at, 32, header.as_mut_bytes())?;
        if !(5..=16).contains(&HeaderFlags::CFL.read(header.flags.get())) {
            return Err(BadCommand::Malformed("CFL must be between 5 and 16 DWORDs"));
        }
        let table = header.table_address.get() & mask;
        let mut command = Self {
            header,
            table,
            fis: RegisterH2d::new_zeroed(),
            packet: [0; 16],
            regions: Vec::new(),
            interrupt: false,
        };
        read("ahci.cfis", table, 128, command.fis.as_mut_bytes())?;
        // The table is in memory, so these sums do not overflow.
        read("ahci.acmd", table + 0x40, 16, &mut command.packet)?;
        if command.fis.kind != 0x27 {
            let reason = "CFIS must be H2D Register FIS (0x27)";
            return Err(BadCommand::Malformed(reason));
        }
        Ok(command)
    }

    /// Reads the buffers, up to one that the controller cannot read.
    fn read_regions(&mut self, dma: &mut DmaBus, port: &mut DmaPort<'_>) -> Result<(), BadCommand> {
        let mask = dma.config().max_addr;
        for index in 0..u64::from(self.header.prdt_length.get()) {
            let mut region = PhysicalRegion::new_zeroed();
            let at = self.table + Self::REGIONS + index * size_of::<PhysicalRegion>() as u64;
            if !dma.read_bytes(port, "ahci.prdt", at, 16, region.as_mut_bytes()) {
                return Err(BadCommand::Unreadable);
            }
            let flags = region.flags.get();
            let len = RegionFlags::BYTE_COUNT.read(flags) as usize + 1;
            let start = region.data_address.get() & mask;
            self.regions.push((start, len));
            self.interrupt |= RegionFlags::INTERRUPT.is_set(flags);
        }
        Ok(())
    }

    fn has(&self, flag: Field<u16, HeaderFlags::Register>) -> bool {
        flag.is_set(self.header.flags.get())
    }

    /// AHCI 1.3.1 §10.4.1 Software Reset: H2D Register FIS with C=0.
    fn is_reset(&self) -> bool {
        self.fis.flags & 0x80 == 0
    }

    fn table(&self) -> std::ops::Range<u64> {
        let regions = self.regions.len() * size_of::<PhysicalRegion>();
        self.table..self.table + Self::REGIONS + regions as u64
    }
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
    is: Reg<u32, PxIs::Register>,
    ie: u32,
    cmd: Reg<u32, PxCmd::Register>,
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
    /// The commands in `ci` whose table and buffers are in [`Loans`].
    lent: u32,
    soft_reset: SoftReset,
    /// The capabilities in `PxCMD` as firmware wrote them.
    setup: Option<u32>,
}

/// Capabilities of a port in `PxCMD` that are R/WO on a PCH. CPD is reserved.
const PCH_PX_CMD_SETUP: u32 =
    PxCmd::HPCP::SET.value | PxCmd::MPSP::SET.value | PxCmd::ESP::SET.value;

impl PortState {
    fn new(supports_sss: bool) -> Self {
        let mut cmd = Reg::default();
        cmd.write(PxCmd::POD::SET + PxCmd::SUD.val((!supports_sss).into()));
        Self {
            clb: 0,
            clbu: 0,
            fb: 0,
            fbu: 0,
            is: Reg::default(),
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
            lent: 0,
            soft_reset: SoftReset::Idle,
            setup: None,
        }
    }

    fn set_up(&mut self, value: u32, capabilities: u32) {
        let setup = *self.setup.get_or_insert(value & capabilities);
        let others = self.cmd.get() & !capabilities;
        self.cmd.set(others | setup);
    }

    /// Attaches a device, which sets the port capabilities that depend on it.
    fn attach(&mut self, device: AhciDevice) {
        self.cmd.modify(
            PxCmd::ESP.val(device.esata().into()) + PxCmd::HPCP.val(device.hot_plug().into()),
        );
        self.device = Some(device);
    }

    /// Resets everything but the attached device, as `PLTRST#` does.
    fn reset_hw(&mut self, supports_sss: bool) {
        let device = self.device.take();
        *self = Self::new(supports_sss);
        if let Some(device) = device {
            self.attach(device);
        }
    }

    /// `GHC.HR` also leaves what firmware set up.
    fn reset_hba(&mut self, supports_sss: bool, capabilities: Option<u32>) {
        let setup = self.setup;
        self.reset_hw(supports_sss);
        if let (Some(setup), Some(capabilities)) = (setup, capabilities) {
            self.set_up(setup, capabilities);
        }
    }

    /// `PxCLB` must not change while this holds.
    fn command_list_running(&self) -> bool {
        self.cmd.is_set(PxCmd::ST) || self.cmd.is_set(PxCmd::CR)
    }

    /// `PxFB` must not change while this holds.
    fn fis_receive_running(&self) -> bool {
        self.cmd.is_set(PxCmd::FRE) || self.cmd.is_set(PxCmd::FR)
    }

    fn evaluate_det(&self, now: u64, pcs_ok: bool) -> (u32, Option<u64>) {
        let Some(dev) = &self.device else {
            return (0, None);
        };
        if !pcs_ok || !self.cmd.is_set(PxCmd::SUD) {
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
    /// With [`check_dma`](Self::check_dma), the memory that commands use.
    loans: Option<Loans>,
    irq_line: Option<Line>,
    pcs: Rc<RefCell<PcsState>>,
    violations: Rc<RefCell<Vec<AhciViolation>>>,
    decoy_traps: [DecoyBarTrap; 5],

    // HBA registers
    ghc: Reg<u32, Ghc::Register>,
    hba_is: u32,
    /// An interrupt message that waits to be sent.
    msi_pending: bool,
    /// The bits in IS that a message was already for.
    msi_reported: u32,
    bohc: Reg<u32, Bohc::Register>,
    pi_reset: u32,
    pi_locked: bool,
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
        cfg.abar_len = ICH7_ABAR_LEN;
        cfg.pcs_enable_mask = 0x0f;
        let mut hba = Self::new(cfg, clock).with_irq_line(irq);
        hba.pci.function = SataFunction::Ich7M {
            map: 0,
            capabilities: SataCapabilities::ich7m(),
        };
        hba.pci
            .func
            .header
            .status
            .set(femu_pci::PCI_STATUS_CAP_LIST);
        hba.pci.reset();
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
            writable_mask: config.pcs_enable_mask,
            oob_retry: config.pcs_oob_retry,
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

        let ports = (0..num_ports as usize)
            .map(|_| PortState::new(config.supports_sss))
            .collect();

        Self {
            pci,
            clock,
            dma: DmaBus::new(dma_cfg),
            loans: None,
            irq_line: None,
            pcs,
            violations,
            decoy_traps,
            ghc: config.initial_ghc(),
            hba_is: 0,
            msi_pending: false,
            msi_reported: 0,
            bohc: config.initial_bohc(),
            pi_reset: config.ports_implemented,
            pi_locked: false,
            hba_reset_done_ns: None,
            bohc_handoff_done_ns: None,
            ports,
            config,
        }
    }

    /// Connects an interrupt line driven by `GHC.IE && (IS != 0)`.
    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self
    }

    /// Makes commands of the attached drives take `latency_ns` and keeps
    /// account of the memory they use meanwhile. Without a latency a command
    /// is done before the processor can get anything wrong.
    pub fn check_dma(&mut self, latency_ns: u64) -> Loans {
        for device in self.ports.iter_mut().filter_map(|p| p.device.as_mut()) {
            device.faults_mut().command_latency_ns = latency_ns;
        }
        self.loans.get_or_insert_default().clone()
    }

    /// Lends the table of a command, and as much of the buffers as it
    /// transfers. SeaBIOS leaves an entry of 4 MiB at address 0 in commands
    /// without data. The model does not know how much a packet transfers.
    fn lend_command(&self, loans: &Loans, port: &mut DmaPort<'_>, port_idx: usize, slot: u8) {
        // What is wrong with the command is reported when it executes.
        let mut dma = DmaBus::new(self.dma.config());
        let header_at = self.command_header(port_idx, slot);
        let Ok(mut command) = Command::read(&mut dma, port, header_at) else {
            return;
        };
        if !command.is_reset() && command.read_regions(&mut dma, port).is_err() {
            return;
        }
        let task = task(port_idx, slot);
        loans.lend(task, "command table", command.table(), LoanUse::Reads);
        let mut left = match &self.ports[port_idx].device {
            Some(AhciDevice::Sata(disk)) if !command.is_reset() => disk.transfer_len(&command.fis),
            _ => 0,
        };
        let usage = if command.has(HeaderFlags::WRITE) {
            LoanUse::Reads
        } else {
            LoanUse::Writes
        };
        for &(start, len) in &command.regions {
            let len = len.min(left);
            left -= len;
            if len > 0 {
                let range = start..start.saturating_add(len as u64);
                loans.lend(task, "data buffer", range, usage);
            }
        }
    }

    /// Takes back the memory of commands that ended. One that software aborts
    /// uses its memory until the command list stops (PxCMD.CR). So does one
    /// that failed, because its bit in PxCI stays set until then.
    fn return_memory(&mut self) {
        let Some(loans) = &self.loans else {
            return;
        };
        for port in &mut self.ports {
            port.lent &= port.ci;
        }
        loans.keep(|task| {
            let (port_idx, slot) = port_and_slot(task);
            let port = &self.ports[usize::from(port_idx)];
            port.ci & 1 << slot != 0 || port.cr_clear_at_ns.is_some()
        });
    }

    fn command_header(&self, port_idx: usize, slot: u8) -> u64 {
        let port = &self.ports[port_idx];
        // PxCLBU is read-only 0 without 64-bit addressing.
        let list = u64::from(port.clbu) << 32 | u64::from(port.clb);
        list.saturating_add(u64::from(slot) * size_of::<CommandHeader>() as u64)
    }

    fn update_irq(&mut self) {
        // A reset clears IE and IS (§10.4.3), here only when it is done.
        let enabled = self.pci.ahci_runs() && self.ghc.is_set(Ghc::IE) && !self.ghc.is_set(Ghc::HR);
        let interrupts = if enabled { self.hba_is } else { 0 };
        let messages = self.pci.msi_message().is_some();
        // AHCI 1.3.1 §10.7.2.1: a message for each bit that gets set. One that
        // nobody took yet is gone with the interrupts it was for.
        let new = interrupts & !self.msi_reported != 0;
        self.msi_pending = messages && interrupts != 0 && (self.msi_pending || new);
        self.msi_reported = if messages { interrupts } else { 0 };
        femu_pci::update_intx_line(
            self.irq_line.as_ref(),
            interrupts != 0 && !messages,
            self.pci.func.header.command.get(),
        );
    }

    /// Attaches a SATA or ATAPI device to `port` (0-based).
    pub fn attach(&mut self, port: usize, device: AhciDevice) {
        assert!(port < self.ports.len(), "AHCI port {port} out of range");
        self.ports[port].attach(device);
        if port < 6 {
            self.pcs.borrow_mut().present_mask |= 1 << port;
        }
    }

    /// Returns the medium of a SATA disk attached to `port`, if any.
    pub fn port_medium(&self, port: usize) -> Option<&femu_storage::medium::Medium> {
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
        if let Some(loans) = &self.loans {
            out.extend(loans.take_violations().into_iter().map(|access| {
                let (port, slot) = port_and_slot(access.task);
                AhciViolation::CommandMemoryInUse { port, slot, access }
            }));
        }
        out
    }

    /// Verifies that `ExitBootServices` quiesced the controller cleanly:
    /// `GHC.IE == 0`, and for every implemented port: `ST`, `CR`, `FRE`, `FR`, `IE`, `CI`, `SACT` == 0.
    pub fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        self.update_timers();
        let mut errs = Vec::new();
        if self.ghc.is_set(Ghc::IE) {
            errs.push(format!("GHC.IE still set ({:#x})", self.ghc.get()));
        }
        for (i, p) in self.ports.iter().enumerate() {
            if self.config.ports_implemented & (1 << i) == 0 {
                continue;
            }
            if p.command_list_running() || p.fis_receive_running() {
                errs.push(format!(
                    "port {i} still running after handoff (PxCMD={:#x})",
                    p.cmd.get()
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
        let config = &self.config;
        let speed = if self.pci.function.map().is_some() {
            Cap::ISS::Gen1
        } else {
            Cap::ISS::Gen3
        };
        (Cap::NP.val(config.num_ports.saturating_sub(1).into())
            + Cap::SXS.val(config.supports_sxs.into())
            + Cap::NCS.val(config.num_cmd_slots.saturating_sub(1).into())
            + Cap::SAM.val(config.supports_ahci_only.into())
            + speed
            + Cap::SCLO.val(config.supports_clo.into())
            + Cap::SSS.val(config.supports_sss.into())
            + Cap::S64A.val(config.s64a.into()))
        .value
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
            self.ghc = self.config.initial_ghc();
            self.hba_is = 0;
            // AHCI §10.4.3: GHC.HR must not reset PCI configuration space (including Intel PCS 0x92).
            for p in &mut self.ports {
                p.reset_hba(self.config.supports_sss, self.config.firmware_setup);
            }
        }

        if let Some(done) = self.bohc_handoff_done_ns
            && now >= done
        {
            self.bohc_handoff_done_ns = None;
            self.bohc
                .modify(Bohc::BOS::CLEAR + Bohc::BB::CLEAR + Bohc::OOS::SET + Bohc::OOC::SET);
        }

        for i in 0..self.ports.len() {
            let pcs_ok = self.pcs_port_enabled(i);
            let p = &mut self.ports[i];

            if let Some(t) = p.cr_clear_at_ns
                && now >= t
            {
                p.cr_clear_at_ns = None;
                p.cmd.modify(PxCmd::CR::CLEAR);
            }
            if let Some(t) = p.fr_clear_at_ns
                && now >= t
            {
                p.fr_clear_at_ns = None;
                p.cmd.modify(PxCmd::FR::CLEAR);
            }
            if let Some(t) = p.clo_done_at_ns
                && now >= t
            {
                p.clo_done_at_ns = None;
                p.cmd.modify(PxCmd::CLO::CLEAR);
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
                && p.cmd.is_set(PxCmd::SUD)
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
        self.return_memory();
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
    pub fn process(&mut self, port: &mut DmaPort<'_>) {
        self.update_timers();
        if self.hba_reset_done_ns.is_some() || !port.is_master() {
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
                    p.cmd.matches_all(PxCmd::ST::SET + PxCmd::CR::SET),
                    p.ci,
                    p.activity == PortActivity::Ready,
                )
            };
            if !st_cr || ci == 0 || !ready {
                continue;
            }

            if let Some(loans) = &self.loans {
                let new = ci & !self.ports[port_idx].lent;
                for slot in (0..32).filter(|slot| new & 1 << slot != 0) {
                    self.lend_command(loans, port, port_idx, slot);
                }
                self.ports[port_idx].lent = ci;
            }

            // A command that started ends before the next one starts.
            let started = self.ports[port_idx].pending_cmd.map(|(slot, _)| slot);
            let slot = started
                .filter(|slot| ci & 1 << slot != 0)
                .unwrap_or(ci.trailing_zeros() as u8);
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

            self.execute_slot(port, port_idx, slot);
        }
        self.return_memory();
    }

    fn execute_slot(&mut self, port: &mut DmaPort<'_>, port_idx: usize, slot: u8) {
        let port_u8 = port_idx as u8;
        let s64a = self.config.s64a;
        let (clb, fb, fre) = {
            let p = &self.ports[port_idx];
            (
                u64::from(p.clb) | if s64a { u64::from(p.clbu) << 32 } else { 0 },
                u64::from(p.fb) | if s64a { u64::from(p.fbu) << 32 } else { 0 },
                p.cmd.is_set(PxCmd::FRE),
            )
        };

        if !self.dma.read_bytes(port, "ahci.clb", clb, 1024, &mut []) {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }
        if fre && !self.dma.read_bytes(port, "ahci.fb", fb, 256, &mut []) {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }

        let hdr_addr = self.command_header(port_idx, slot);
        let mut command = match Command::read(&mut self.dma, port, hdr_addr) {
            Ok(command) => command,
            Err(BadCommand::Unreadable) => {
                self.ports[port_idx].activity = PortActivity::ErrorHalted;
                return;
            }
            Err(BadCommand::Malformed(reason)) => {
                let violation = AhciViolation::InvalidCommand {
                    port: port_u8,
                    slot,
                    reason,
                };
                self.violations.borrow_mut().push(violation);
                self.fail_port_tfe(port, port_idx, ATA_STS_DRDY | ATA_STS_ERR, 0x04);
                return;
            }
        };
        let atapi_flag = command.has(HeaderFlags::ATAPI);
        let is_write = command.has(HeaderFlags::WRITE);

        if command.is_reset() {
            let srst = (command.fis.control & 0x04) != 0;
            let clear_bsy = command.has(HeaderFlags::CLEAR_BUSY);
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
                        let fre = p.cmd.is_set(PxCmd::FRE);
                        p.is.modify(PxIs::DHRS::SET);
                        let raise_irq = p.is.get() & p.ie != 0;
                        if fre {
                            let d2h = RegisterD2h::reset(sig);
                            let _ = self.dma.write_bytes(
                                port,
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

        let readable = command.read_regions(&mut self.dma, port).is_ok();
        let cfis = &command.fis;
        let prdt_entries = &command.regions;
        for _ in prdt_entries.iter().filter(|(_, len)| len % 2 != 0) {
            self.violations
                .borrow_mut()
                .push(AhciViolation::InvalidCommand {
                    port: port_u8,
                    slot,
                    reason: "PRDT DBC byte count must be even (bit 0 == 1)",
                });
        }
        if !readable {
            self.ports[port_idx].activity = PortActivity::ErrorHalted;
            return;
        }

        let write_data = if is_write {
            let total: usize = prdt_entries.iter().map(|(_, len)| *len).sum();
            let mut buf = vec![0u8; total];
            let mut off = 0;
            for &(dba, len) in prdt_entries {
                if !self
                    .dma
                    .read_bytes(port, "ahci.data_out", dba, 2, &mut buf[off..off + len])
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
                disk.execute_fis(cfis, write_data.as_deref())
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
                    drive.execute_packet(&command.packet)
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
                    for &(dba, len) in prdt_entries {
                        if src_off >= read_data.len() {
                            break;
                        }
                        let chunk = len.min(read_data.len() - src_off);
                        if !self.dma.write_bytes(
                            port,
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
                        Some(AhciDevice::Sata(disk)) => disk.write_byte_len(cfis),
                        _ => 0,
                    };
                    transferred = write_data.as_ref().map_or(0, |buf| expected.min(buf.len()));
                }

                let prdbc =
                    hdr_addr + std::mem::offset_of!(CommandHeader, bytes_transferred) as u64;
                let _ = self.dma.write_u32(
                    port,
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
                                .write_bytes(port, "ahci.psfis", fb + 0x20, 4, pio.as_bytes());
                    }
                    // PIO reads finish with E_Status in the setup FIS itself.
                    if transfer != TransferKind::PioIn {
                        let d2h = RegisterD2h::new(status, 0, sector_count);
                        let _ =
                            self.dma
                                .write_bytes(port, "ahci.rfis", fb + 0x40, 4, d2h.as_bytes());
                    }
                }

                let p = &mut self.ports[port_idx];
                p.tfd = u32::from(status);
                p.ci &= !(1 << slot);
                match transfer {
                    TransferKind::PioIn => p.is.modify(PxIs::PSS::SET),
                    TransferKind::PioOut | TransferKind::Dma | TransferKind::NonData => {
                        p.is.modify(PxIs::DHRS::SET);
                    }
                }
                if command.interrupt {
                    p.is.modify(PxIs::DPS::SET);
                }
                if p.is.get() & p.ie != 0 {
                    self.hba_is |= 1 << port_idx;
                    self.update_irq();
                }
            }
            CommandOutcome::TaskFileError { status, error } => {
                self.fail_port_tfe(port, port_idx, status, error);
            }
            CommandOutcome::HangBusy => {
                let p = &mut self.ports[port_idx];
                p.tfd = u32::from(ATA_STS_BSY);
                p.activity = PortActivity::ErrorHalted;
            }
        }
    }

    fn fail_port_tfe(&mut self, port: &mut DmaPort<'_>, port_idx: usize, status: u8, error: u8) {
        let s64a = self.config.s64a;
        let (fb, fre) = {
            let p = &self.ports[port_idx];
            (
                u64::from(p.fb) | if s64a { u64::from(p.fbu) << 32 } else { 0 },
                p.cmd.is_set(PxCmd::FRE),
            )
        };
        if fre && fb != 0 {
            let d2h = RegisterD2h::new(status, error, 0);
            let _ = self
                .dma
                .write_bytes(port, "ahci.rfis", fb + 0x40, 4, d2h.as_bytes());
        }
        let p = &mut self.ports[port_idx];
        p.tfd = u32::from(status) | (u32::from(error) << 8);
        p.is.modify(PxIs::TFES::SET + PxIs::DHRS::SET);
        p.activity = PortActivity::ErrorHalted;
        if p.is.get() & p.ie != 0 {
            self.hba_is |= 1 << port_idx;
            self.update_irq();
        }
    }

    fn read_hba_reg(&mut self, offset: u64) -> u32 {
        match offset {
            HBA_CAP => self.cap_reg(),
            HBA_GHC => self.ghc.get(),
            HBA_IS => self.hba_is,
            HBA_PI => self.config.ports_implemented,
            HBA_VS => 0x0001_0301,
            HBA_CAP2 => self.cap2_reg(),
            HBA_BOHC => self.bohc.get(),
            _ => 0,
        }
    }

    fn write_hba_reg(&mut self, offset: u64, value: u32) {
        match offset {
            HBA_GHC => {
                let value = Reg::<u32, Ghc::Register>::new(value);
                if value.is_set(Ghc::HR) {
                    if self.bohc.is_set(Bohc::BOS) {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::BiosOwnedActive);
                    }
                    self.ghc.modify(Ghc::HR::SET);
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
                    self.ghc.modify(Ghc::AE.val(value.read(Ghc::AE)));
                }
                self.ghc.modify(Ghc::IE.val(value.read(Ghc::IE)));
                self.update_irq();
            }
            HBA_PI if self.pci.function.map().is_some() => {
                // Firmware can expose a subset of the chipset's SATA ports.
                self.config.ports_implemented = value & ICH7_MOBILE_PORTS;
            }
            HBA_PI if self.config.firmware_setup.is_some() && !self.pi_locked => {
                let mask = 1u32
                    .checked_shl(u32::from(self.config.num_ports))
                    .map_or(u32::MAX, |v| v - 1);
                self.config.ports_implemented = value & mask;
                // 6-series datasheet (324645) 14.4.1.4: R/WO, reset by PLTRST#.
                self.pi_locked = true;
            }
            HBA_IS => {
                let cleared = self.hba_is & value;
                self.hba_is &= !value;
                // A port that still has an interrupt sets its bit again.
                for (port, state) in self.ports.iter().enumerate() {
                    if state.is.get() & state.ie != 0 {
                        self.hba_is |= 1 << port;
                    }
                }
                // Another message for what is left, or set again.
                if cleared != 0 {
                    self.msi_reported = 0;
                }
                self.update_irq();
            }
            HBA_BOHC if self.config.bios_handoff_delay_ns > 0 => {
                let value = Reg::<u32, Bohc::Register>::new(value);
                if value.is_set(Bohc::OOC) {
                    self.bohc.modify(Bohc::OOC::CLEAR);
                }
                if !self.bohc.is_set(Bohc::OOS) && value.is_set(Bohc::OOS) {
                    self.bohc.modify(Bohc::OOS::SET + Bohc::OOC::SET);
                    if self.bohc.is_set(Bohc::BOS) {
                        self.bohc.modify(Bohc::BB::SET);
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

    /// Software may not access the registers of a port that is not in `PI`.
    fn port_exists(&self, port_idx: usize, offset: u64, write: bool) -> bool {
        let exists =
            port_idx < self.ports.len() && self.config.ports_implemented & (1 << port_idx) != 0;
        if !exists {
            self.violations
                .borrow_mut()
                .push(AhciViolation::UnimplementedPortAccess {
                    port: port_idx as u8,
                    offset,
                    write,
                });
        }
        exists
    }

    /// A read by software, which has rules.
    fn read_port(&mut self, port_idx: usize, reg: u64) -> u32 {
        if !self.port_exists(port_idx, reg, false) {
            return 0;
        }
        // AHCI 1.3.1 10.1.1: firmware sets up the capabilities in PxCMD
        // first, and only then sets GHC.AE.
        let sets_up = reg == PX_CMD && self.config.firmware_setup.is_some();
        if !self.config.supports_ahci_only && !self.ghc.is_set(Ghc::AE) && !sets_up {
            self.violations
                .borrow_mut()
                .push(AhciViolation::PortAccessWithoutAhciEnable {
                    port: port_idx as u8,
                    offset: reg,
                    write: false,
                });
        }
        self.port_reg(port_idx, reg)
    }

    fn port_reg(&self, port_idx: usize, reg: u64) -> u32 {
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
            PX_IS => p.is.get(),
            PX_IE => p.ie,
            PX_CMD => p.cmd.get(),
            PX_TFD => p.tfd,
            PX_SIG => p.sig,
            PX_SSTS => {
                let status = p.ssts(now, pcs_ok);
                if self.pci.function.map().is_some() && status & 0xf == 3 {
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
        if !self.port_exists(port_idx, reg, true) {
            return;
        }
        let port_u8 = port_idx as u8;
        let sets_up = reg == PX_CMD
            && self.config.firmware_setup.is_some_and(|capabilities| {
                let port = &self.ports[port_idx];
                port.setup.is_none() && (port.cmd.get() ^ value) & !capabilities == 0
            });
        if !self.config.supports_ahci_only && !self.ghc.is_set(Ghc::AE) && !sets_up {
            self.violations
                .borrow_mut()
                .push(AhciViolation::PortAccessWithoutAhciEnable {
                    port: port_u8,
                    offset: reg,
                    write: true,
                });
        }
        let now = self.clock.now();
        let stop_delay = self.config.stop_delay_ns;
        let clo_delay = self.config.clo_delay_ns;
        let supports_sss = self.config.supports_sss;
        let supports_clo = self.config.supports_clo;
        let s64a = self.config.s64a;
        let bios_owned = self.bohc.is_set(Bohc::BOS);
        let firmware_setup = self.config.firmware_setup;
        let p = &mut self.ports[port_idx];

        match reg {
            PX_CLB => {
                if p.command_list_running() {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::ClbWriteWhileRunning { port: port_u8 });
                } else {
                    p.clb = value;
                }
            }
            PX_CLBU => {
                if p.command_list_running() {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::ClbWriteWhileRunning { port: port_u8 });
                } else if s64a {
                    p.clbu = value;
                }
            }
            PX_FB => {
                if p.fis_receive_running() {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::FbWriteWhileRunning { port: port_u8 });
                } else {
                    p.fb = value;
                }
            }
            PX_FBU => {
                if p.fis_receive_running() {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::FbWriteWhileRunning { port: port_u8 });
                } else if s64a {
                    p.fbu = value;
                }
            }
            PX_IS => {
                let status = p.is.get() & !value;
                p.is.set(status);
            }
            PX_IE => {
                p.ie = value;
                if p.is.get() & p.ie != 0 {
                    self.hba_is |= 1 << port_idx;
                }
            }
            PX_CMD => {
                if let Some(capabilities) = firmware_setup {
                    p.set_up(value, capabilities);
                }
                let old = p.cmd;
                let new = Reg::<u32, PxCmd::Register>::new(value);
                let (old_st, new_st) = (old.is_set(PxCmd::ST), new.is_set(PxCmd::ST));
                let (old_fre, new_fre) = (old.is_set(PxCmd::FRE), new.is_set(PxCmd::FRE));

                if old_fre && !new_fre {
                    if new_st || old.is_set(PxCmd::CR) {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::ClearFreWhileRunning { port: port_u8 });
                    }
                    p.cmd.modify(PxCmd::FRE::CLEAR);
                    if stop_delay == 0 {
                        p.cmd.modify(PxCmd::FR::CLEAR);
                        p.fr_clear_at_ns = None;
                    } else {
                        p.fr_clear_at_ns = Some(now.saturating_add(stop_delay));
                    }
                } else if !old_fre && new_fre {
                    p.cmd.modify(PxCmd::FRE::SET + PxCmd::FR::SET);
                    p.fr_clear_at_ns = None;
                }

                if !old_st && new_st {
                    if bios_owned {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::BiosOwnedActive);
                    }
                    if !p.cmd.is_set(PxCmd::FRE) {
                        self.violations
                            .borrow_mut()
                            .push(AhciViolation::StartWithoutFre { port: port_u8 });
                    }
                    if p.cmd.is_set(PxCmd::CR) {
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
                    p.cmd.modify(PxCmd::ST::SET + PxCmd::CR::SET);
                    p.cr_clear_at_ns = None;
                    if p.activity == PortActivity::ErrorHalted {
                        p.activity = PortActivity::Ready;
                    }
                } else if old_st && !new_st {
                    p.cmd.modify(PxCmd::ST::CLEAR);
                    p.ci = 0;
                    p.sact = 0;
                    if p.activity == PortActivity::ErrorHalted {
                        p.activity = PortActivity::Ready;
                    }
                    p.pending_cmd = None;
                    if stop_delay == 0 {
                        p.cmd.modify(PxCmd::CR::CLEAR);
                        p.cr_clear_at_ns = None;
                    } else {
                        p.cr_clear_at_ns = Some(now.saturating_add(stop_delay));
                    }
                }

                if supports_sss {
                    p.cmd.modify(PxCmd::SUD.val(new.read(PxCmd::SUD)));
                }

                if supports_clo && new.is_set(PxCmd::CLO) {
                    p.cmd.modify(PxCmd::CLO::SET);
                    if clo_delay == 0 {
                        p.cmd.modify(PxCmd::CLO::CLEAR);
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

                p.cmd.modify(PxCmd::ATAPI.val(new.read(PxCmd::ATAPI)));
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
                if value != 0 && !p.cmd.is_set(PxCmd::ST) {
                    self.violations
                        .borrow_mut()
                        .push(AhciViolation::CommandIssuedWhileStopped {
                            port: port_u8,
                            ci: value,
                        });
                    return;
                }
                let issued = value & !p.ci;
                p.ci |= value;
                if let Some(loans) = &self.loans {
                    for slot in (0..32).filter(|slot| issued & 1 << slot != 0) {
                        let at = self.command_header(port_idx, slot);
                        let end = at.saturating_add(size_of::<CommandHeader>() as u64);
                        let task = task(port_idx, slot);
                        loans.lend(task, "command header", at..end, LoanUse::Reads);
                    }
                }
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
            self.read_port(port_idx, reg)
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
                self.port_reg((rel / PORT_SIZE) as usize, rel % PORT_SIZE)
            };
            // BOHC.OOC is W1C; mask it out of `old` so `write_hba_reg` clears it
            // only when the access explicitly writes a 1 to bit 3.
            let old = if aligned == HBA_BOHC {
                cur & !Bohc::OOC::SET.value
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
        self.return_memory();
        self.update_irq();
    }

    fn reset(&mut self) {
        self.config.ports_implemented = self.pi_reset;
        self.pi_locked = false;
        self.ghc = self.config.initial_ghc();
        self.hba_is = 0;
        self.bohc = self.config.initial_bohc();
        self.hba_reset_done_ns = None;
        self.bohc_handoff_done_ns = None;
        self.dma.set_quiesced(false);
        let supports_sss = self.config.supports_sss;
        for port in &mut self.ports {
            port.reset_hw(supports_sss);
        }
        self.return_memory();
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
        (base != 0 && self.pci.ahci_runs()).then_some((base, self.pci.abar_len()))
    }

    fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        if self.pci.func.header.command.get() & CMD_MEM_ENABLE == 0 || !self.pci.ahci_runs() {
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
        if abar != 0 {
            out.push((5, abar, self.pci.abar_len()));
        }
        out
    }

    fn io_windows(&self) -> Vec<(u8, u16, u16)> {
        let decoded = self.pci.func.header.command.get() & CMD_IO_ENABLE != 0;
        if !self.config.decoy_bars || !decoded || !self.pci.ahci_runs() {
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
        if self.pci.ahci_runs() {
            self.process(dma);
        }
        self.update_irq();
    }

    fn pending_msi(&self) -> Option<(u64, u16)> {
        self.pci.msi_message().filter(|_| self.msi_pending)
    }

    fn msi_sent(&mut self) {
        self.msi_pending = false;
    }

    fn next_event_ns(&self) -> Option<u64> {
        AhciController::next_event_ns(self)
    }

    /// The controller fetches commands only after software issues them in
    /// `PxCI`; until they are done it looks on every tick. Otherwise only
    /// its timers give it work.
    fn next_tick(&self) -> NextTick {
        if self.ports.iter().any(|p| p.ci != 0) {
            return NextTick::Every;
        }
        NextTick::at_deadline(AhciController::next_event_ns(self))
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        EndpointViolation::from_device(bdf, "ahci", AhciController::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        QuiesceIssue::still_running(bdf, "ahci", AhciController::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}
