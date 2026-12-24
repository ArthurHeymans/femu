//! Intel Sunrise Point-LP (100-series mobile) PCH model.
//!
//! Covers the core bus-0 PCH functions used by Skylake/Kaby Lake-U firmware
//! (`fstart` and Lenovo ThinkPad T480 vendor BIOS):
//! - `00:1f.0` LPC bridge (enforcing `IOD`/`IOE`/`GEN1..4_DEC` decode windows)
//! - `00:1f.1` P2SB (`SBREG_BAR` / PCR, `HPTC`, `IOAC`, `P2SBC`, IOSF `SBI`)
//! - `00:1f.2` PMC (`ABASE`, `ACTL` including `SCI_SELECT`, `PWRMBASE`, `GEN_PMCON_A/B`, `ETR3`)
//! - `00:1f.4` SMBus (reusing [`crate::i801::Smbus`], `SMBBA`, `TCOBASE`/`TCOCTL` lock)
//! - `00:1f.5` SPI (reusing [`IntelSpiController`] in `pch100_visible` mode with shared [`SpiFlash`])
//! - `00:16.0` MEI #1 (mounted inside [`PciFabric`] with [`MeFirmware::Csme11`])
//! - `PWRM` (`ST_PG_FDIS_PMC_1/2`, `NST_PG_FDIS_1`)
//! - `ABASE` (`PmIo` with live 3.579545 MHz PM timer) and `TCOBASE` (`TcoIo` watchdog + `TCO_LOCK`)
//! - Legacy PIC, PIT, CMOS/RTC (gated by `PID_RTC.RC.UE`), 120-pin IOAPIC, 8-timer HPET,
//!   ITSS PIRQ/GSI routing, and LPC-gated pluggable board PIO ports.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use femu_bus::{AddressMap, Clock, Device, Hit, Latch, Line, Ram, Reg, SparseRegs, Width};
use femu_pc::Access;
use femu_pc::cmos::Cmos;
use femu_pc::hpet::Hpet;
use femu_pc::i8042::I8042;
use femu_pc::ioapic::IoApic;
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pci::{
    Bdf, ConfigAddress, Function, Header, Identity, PciEndpoint, PciFabric, PcieFunction, Route,
};
use femu_spi::intel::{IntelSpiConfig, IntelSpiController};
use tock_registers::register_bitfields;

use crate::bd82x6x::{Heci, MEI, MeFirmware};
use crate::hda::Hda;
use crate::i801::Smbus;
use crate::ich::{Absent, Apm, within};
use crate::spi::SpiFlash;

pub const XHCI: Bdf = Bdf::new(0, 0x14, 0);
pub const THERMAL: Bdf = Bdf::new(0, 0x14, 2);
pub const SATA: Bdf = Bdf::new(0, 0x17, 0);
pub const LPC: Bdf = Bdf::new(0, 0x1f, 0);
pub const P2SB: Bdf = Bdf::new(0, 0x1f, 1);
pub const PMC: Bdf = Bdf::new(0, 0x1f, 2);
pub const HDA: Bdf = Bdf::new(0, 0x1f, 3);
pub const SMBUS: Bdf = Bdf::new(0, 0x1f, 4);
pub const SPI: Bdf = Bdf::new(0, 0x1f, 5);
pub const GBE: Bdf = Bdf::new(0, 0x1f, 6);

/// Standard Sunrise Point-LP PCR sideband window length (`SBREG_BAR`, 16 MiB).
pub const PCR_BASE: u64 = 0xfd00_0000;
pub const PCR_LEN: u64 = 0x0100_0000;
/// Standard Power Management MMIO window (`PWRMBASE`, 64 KiB).
pub const PWRM_BASE: u64 = 0xfe00_0000;
pub const PWRM_LEN: u64 = 0x0001_0000;
/// Standard SPI MMIO window (`BAR0` of `00:1f.5`, 4 KiB).
pub const SPI_BASE: u64 = 0xfe01_0000;
pub const SPI_LEN: u64 = 0x1000;
/// Standard ACPI PM I/O base (`ABASE`).
pub const ACPI_BASE: u16 = 0x1800;
pub const ACPI_LEN: u64 = 0x100;
/// Standard TCO I/O base (`TCOBASE`).
pub const TCO_BASE: u16 = 0x0400;
pub const TCO_LEN: u64 = 0x20;
/// Standard IOAPIC MMIO base.
pub const IOAPIC_BASE: u64 = 0xfec0_0000;
/// Default Intel TXT public space (reads 0 when TXT is inactive).
pub const TXT_BASE: u64 = 0xfed3_0000;
pub const TXT_LEN: u64 = 0x1000;
/// Maximum top-of-4-GiB alias length for the BIOS region below 1 MiB.
const LEGACY_FLASH: u64 = 0x2_0000;
/// ACPI PM timer / TCO tick frequencies.
const PM_TMR_HZ: u64 = 3_579_545;
const TCO_TICK_NS: u64 = 600_000_000;

/// Sunrise Point-LP CSME 11 ChipsetInit HSIO CRC for T480 (C-stepping `0x9d4e` rev `0x21`):
/// `[crc=0x1aec, version=0x34, family=0x82]` little-endian (`fstart` `hsio/data.rs:831`).
pub const SPT_LP_CSME11_HSIO_CRC: u32 = 0x8234_1aec;

/// `PWRM` MMIO register offsets (`coreboot/src/soc/intel/skylake/include/soc/pm.h`).
const PWRM_ST_PG_FDIS_PMC_1: u32 = 0x620;
const PWRM_ST_PG_FDIS_PMC_2: u32 = 0x624;
const PWRM_NST_PG_FDIS_1: u32 = 0x628;

/// PMC PCI config (`00:1f.2`) bits (`coreboot/src/soc/intel/skylake/include/soc/pmc.h`).
const GEN_PMCON_A_DISB: u32 = 1 << 23;
const GEN_PMCON_A_MEM_SR: u32 = 1 << 21;
const GEN_PMCON_A_W1C: u32 = (1 << 18) | (1 << 16); // MS4V | GBL_RST_STS
const GEN_PMCON_B_ACPI_BASE_LOCK: u32 = 1 << 17;
const GEN_PMCON_B_HOST_RST_STS: u32 = 1 << 9;
const GEN_PMCON_B_W1C: u32 = (1 << 14) | GEN_PMCON_B_HOST_RST_STS | (1 << 1); // SUS_PWR_FLR | HOST_RST_STS | PWR_FLR
const ETR3_CF9_GLB_RST: u32 = 1 << 20;
const ETR3_CF9_LOCK: u32 = 1 << 31;
const FDIS_PMC1_GBE: u32 = 1 << 0;
const FDIS_PMC1_LOCK: u32 = 1 << 31;
const NST_FDIS1_SATA: u32 = 1 << 22;
const NST_FDIS1_ADSP: u32 = 1 << 23;

/// PCR Port IDs used in Sunrise Point-LP routing and reset defaults.
const PID_RTC: u32 = 0xc3;
const PID_ITSS: u32 = 0xc4;
const PID_USB2: u8 = 0xca;
const PID_FIA: u32 = 0xcf;
const PID_SPA: u32 = 0xe0;
const PID_SPB: u32 = 0xe1;
const PID_SPC: u32 = 0xe2;
const PID_SPD: u32 = 0xe3;
const PID_SPE: u32 = 0xe4;
const PID_SPF: u32 = 0xc9;

const fn is_high_rp_pid(pid: u8) -> bool {
    matches!(pid as u32, PID_SPB | PID_SPD | PID_SPF)
}

const fn is_low_rp_pid(pid: u8) -> bool {
    matches!(pid as u32, PID_SPA | PID_SPC | PID_SPE)
}

const fn is_rp_pid(pid: u8) -> bool {
    is_low_rp_pid(pid) || is_high_rp_pid(pid)
}

const fn gpio_intsel(pid: u8, reg: u16) -> Option<u8> {
    if reg < 0x400 || (reg & 7) != 4 {
        return None;
    }
    let pad = (reg - 0x400) / 8;
    // Hardware-assigned Sunrise Point-LP IOxAPIC IRQs per community
    // (`coreboot/src/soc/intel/skylake/include/soc/gpio_defs.h`).
    match (pid, pad) {
        (0xaf, 0..=47) => Some(0x18 + pad as u8), // COM0: GPP_A0..B23
        (0xae, 0..=47) => Some(0x48 + pad as u8), // COM1: GPP_C0..D23
        (0xae, 48..=71) => Some(0x18 + (pad - 48) as u8), // COM1: GPP_E0..E23
        (0xac, 0..=31) => Some(0x30 + pad as u8), // COM3: GPP_F0..G7
        (0xad, 0..=11) => Some(0x50 + pad as u8), // COM2: GPD0..GPD11
        _ => None,
    }
}

/// Sideband PCR register space (`SBREG_BAR`, 16 MiB) backed by [`SparseRegs`].
pub struct Pcr {
    regs: SparseRegs,
    locked_pads: BTreeSet<u32>,
}

impl Default for Pcr {
    fn default() -> Self {
        Self::new()
    }
}

impl Pcr {
    pub fn new() -> Self {
        Self {
            regs: SparseRegs::new(),
            locked_pads: BTreeSet::new(),
        }
    }

    pub fn set_u32(&mut self, offset: u32, value: u32) {
        self.regs.set_u32(offset, value);
    }

    pub fn get_u32(&self, offset: u32) -> u32 {
        self.regs.get_u32(offset)
    }

    pub fn reset(&mut self) {
        self.regs.clear();
        self.locked_pads.clear();
    }

    pub fn lock_pad(&mut self, pcr_off: u32, data: u32) {
        self.regs.set_u32(pcr_off, data);
        if data != 0 {
            self.locked_pads.insert(pcr_off & !3);
        } else {
            self.locked_pads.remove(&(pcr_off & !3));
        }
    }

    /// Returns whether FIA `LOS` (`PID_FIA` `+0x250 + (lane / 8) * 4`) assigns
    /// `rp` (1-based root port `1..=12`, SPT-LP FIA lane `rp + 3`) to PCIe (`owner == 0`).
    /// (`fstart` `sunrise_point/hsio.rs:205`, `pcie/fabric.rs:42-43,181-186`).
    pub fn fia_rp_is_pcie(&self, rp: u32) -> bool {
        let lane = rp.saturating_sub(1) + 4;
        let reg = (PID_FIA << 16) | (0x250 + (lane / 8) * 4);
        let val = self.regs.get_u32(reg);
        let owner = (val >> ((lane % 8) * 4)) & 0xf;
        owner == 0
    }

    /// Whether `PID_RTC.RC.UE` (bit 2 of offset `0x3400`) enables upper CMOS (`0x72..=0x77`).
    pub fn rtc_upper_enabled(&self) -> bool {
        self.regs.get_u32((PID_RTC << 16) | 0x3400) & (1 << 2) != 0
    }

    fn default_byte(&self, addr: u32) -> u8 {
        let pid = ((addr >> 16) & 0xff) as u8;
        let reg = (addr & 0xffff) as u16;
        if let Some(irq) = gpio_intsel(pid, reg) {
            return irq;
        }
        // PCIe controller PCD registers (SPA..SPF) reset with identity
        // function-number maps: even controllers 0..=3, odd controllers 4..=7.
        if is_low_rp_pid(pid) && reg < 2 {
            return [0x10, 0x32][reg as usize];
        }
        if is_high_rp_pid(pid) && reg < 2 {
            return [0x54, 0x76][reg as usize];
        }
        0
    }
}

impl Device for Pcr {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.regs
            .read_with(offset, width, |addr| self.default_byte(addr))
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let locked = &self.locked_pads;
        self.regs.write_with(offset, width, value, |addr| {
            // PadDw1[7:0] (INTSEL) is RO; SBI-locked pad registers ignore writes.
            let pid = ((addr >> 16) & 0xff) as u8;
            let reg = (addr & 0xffff) as u16;
            gpio_intsel(pid, reg).is_none() && !locked.contains(&(addr & !3))
        });
    }

    fn name(&self, offset: u64) -> Option<String> {
        let pid = (offset >> 16) & 0xff;
        let reg = offset & 0xffff;
        Some(format!("pid_{pid:#04x}+{reg:#06x}"))
    }
}

/// Power Management MMIO space (`PWRMBASE`, 64 KiB) enforcing
/// `ST_PG_FDIS_PMC_1` lock bit 31 and warm-reset retention of `ST_PG_FDIS_PMC_1/2`.
pub struct Pwrm {
    regs: SparseRegs,
}

impl Default for Pwrm {
    fn default() -> Self {
        Self::new()
    }
}

impl Pwrm {
    pub fn new() -> Self {
        Self {
            regs: SparseRegs::new(),
        }
    }

    pub fn warm_reset(&mut self, global: bool) {
        let fdis1 = self.regs.get_u32(PWRM_ST_PG_FDIS_PMC_1);
        let fdis2 = self.regs.get_u32(PWRM_ST_PG_FDIS_PMC_2);
        self.regs.clear();
        if global {
            return;
        }
        // ST_PG_FDIS_PMC_1/2 survive CF9 warm resets (cleared only on global/G3 reset).
        if fdis1 != 0 {
            self.regs.set_u32(PWRM_ST_PG_FDIS_PMC_1, fdis1);
        }
        if fdis2 != 0 {
            self.regs.set_u32(PWRM_ST_PG_FDIS_PMC_2, fdis2);
        }
    }
}

impl Device for Pwrm {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.regs.read_with(offset, width, |_| 0)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let fdis1_locked = self.regs.get_u32(PWRM_ST_PG_FDIS_PMC_1) & FDIS_PMC1_LOCK != 0;
        self.regs.write_with(offset, width, value, |addr| {
            !(fdis1_locked && (PWRM_ST_PG_FDIS_PMC_1..PWRM_ST_PG_FDIS_PMC_1 + 4).contains(&addr))
        });
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("pwrm+{offset:#06x}"))
    }
}

/// ACPI PM I/O register block (`ABASE`, 256 bytes) using `#[derive(Device)]`
/// (mirroring `ich::PowerManagement`).
#[derive(Device)]
struct PmIoRegs {
    #[reg(0x00, mask = 0, w1c = 0xffff)]
    pm1_sts: Reg<u16>,
    #[reg(0x02)]
    pm1_en: Reg<u16>,
    #[reg(0x04)]
    pm1_cnt: Reg<u32>,
    #[reg(0x08, ro, read = Self::read_pm_timer)]
    pm1_tmr: Reg<u32>,
    #[block(0x0c, len = 0x24)]
    mid: Latch<0x24>,
    #[reg(0x30)]
    smi_en: Reg<u32>,
    #[reg(0x34, mask = 0, w1c = 0xffff_ffff)]
    smi_sts: Reg<u32>,
    #[block(0x38, len = 0x1c)]
    mid_hi: Latch<0x1c>,
    /// `OC_WDT_CTL` (`+0x54`): high byte bits 1:0 are W1C status, bit 7 is WO reload strobe.
    #[reg(0x54, mask = 0x7fff_ffff, w1c = 0x0300_0000)]
    oc_wdt_ctl: Reg<u32>,
    #[block(0x58, len = 0x28)]
    pre_gpe: Latch<0x28>,
    #[reg(0x80, mask = 0, w1c = 0xffff_ffff)]
    gpe0_sts: [Reg<u32>; 4],
    #[reg(0x90)]
    gpe0_en: [Reg<u32>; 4],
    #[block(0xa0, len = 0x60)]
    high: Latch<0x60>,
    clock: Clock,
}

impl PmIoRegs {
    fn read_pm_timer(&mut self) -> u32 {
        let ticks = (u128::from(self.clock.now()) * u128::from(PM_TMR_HZ)) / 1_000_000_000;
        (ticks as u32) & 0x00ff_ffff
    }
}

/// ACPI PM I/O wrapper that owns the SCI output line exclusively.
pub struct PmIo {
    regs: PmIoRegs,
    sci_line: Line,
}

impl PmIo {
    pub fn new(clock: Clock, sci_line: Line) -> Self {
        Self {
            regs: PmIoRegs {
                pm1_sts: Reg::default(),
                pm1_en: Reg::default(),
                pm1_cnt: Reg::default(),
                pm1_tmr: Reg::default(),
                mid: Latch::default(),
                smi_en: Reg::default(),
                smi_sts: Reg::default(),
                mid_hi: Latch::default(),
                oc_wdt_ctl: Reg::default(),
                pre_gpe: Latch::default(),
                gpe0_sts: Default::default(),
                gpe0_en: Default::default(),
                high: Latch::default(),
                clock,
            },
            sci_line,
        }
    }

    /// Sets a GPE0 status bit (`0..128`) and recomputes the SCI output line.
    pub fn set_gpe0_sts(&mut self, bit: u8) {
        let idx = usize::from(bit / 32);
        if let Some(word) = self.regs.gpe0_sts.get_mut(idx) {
            let next = word.get() | (1u32 << (bit % 32));
            word.set(next);
            self.update_sci();
        }
    }

    pub fn smi_en(&self) -> u32 {
        self.regs.smi_en.get()
    }

    pub fn raise_smi_sts(&mut self, bits: u32) {
        let next = self.regs.smi_sts.get() | bits;
        self.regs.smi_sts.set(next);
    }

    pub fn reset(&mut self) {
        self.regs.reset();
        self.sci_line.set(false);
    }

    fn update_sci(&self) {
        let pm1 = self.regs.pm1_sts.get() & self.regs.pm1_en.get() != 0;
        let gpe = self
            .regs
            .gpe0_sts
            .iter()
            .zip(self.regs.gpe0_en.iter())
            .any(|(s, e)| s.get() & e.get() != 0);
        let sci_en = self.regs.pm1_cnt.get() & 1 != 0;
        self.sci_line.set(sci_en && (pm1 || gpe));
    }
}

impl Device for PmIo {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.regs.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.regs.write(offset, width, value);
        self.update_sci();
    }

    fn reset(&mut self) {
        self.reset();
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.regs.name(offset)
    }
}

register_bitfields![u16,
    TCO1_CNT [
        TMR_HLT OFFSET(11) NUMBITS(1) [],
        LOCK OFFSET(12) NUMBITS(1) []
    ]
];

/// TCO watchdog I/O block (`TCOBASE`, 32 bytes) with `TCO_LOCK` and a live
/// countdown timer driven by [`Clock`].
#[derive(Device)]
#[device(reset = Self::reset_state)]
pub struct TcoIo {
    #[reg(0x00, write = Self::rld_written)]
    tco_rld: Reg<u16>,
    #[reg(0x02)]
    tco_dat_in: Reg<u8>,
    #[reg(0x03)]
    tco_dat_out: Reg<u8>,
    #[reg(0x04, mask = 0, w1c = 0xffff)]
    tco1_sts: Reg<u16>,
    #[reg(0x06, mask = 0, w1c = 0xffff)]
    tco2_sts: Reg<u16>,
    #[reg(0x08, lock = self.tco_locked())]
    tco1_cnt: Reg<u16, TCO1_CNT::Register>,
    #[block(0x0a, len = 0x08)]
    mid: Latch<0x08>,
    #[reg(0x12, mask = 0x03ff, reset = 0x0004)]
    tco_tmr: Reg<u16>,
    #[block(0x14, len = 0x0c)]
    tail: Latch<0x0c>,
    clock: Clock,
    counter: u16,
    next_tick_ns: u64,
}

impl TcoIo {
    pub fn new(clock: Clock) -> Self {
        let now = clock.now();
        Self {
            tco_rld: Reg::default(),
            tco_dat_in: Reg::default(),
            tco_dat_out: Reg::default(),
            tco1_sts: Reg::default(),
            tco2_sts: Reg::default(),
            tco1_cnt: Reg::default(),
            mid: Latch::default(),
            tco_tmr: Reg::new(0x0004),
            tail: Latch::default(),
            clock,
            counter: 4,
            next_tick_ns: now.saturating_add(TCO_TICK_NS),
        }
    }

    fn tco_locked(&self) -> bool {
        self.tco1_cnt.is_set(TCO1_CNT::LOCK)
    }

    fn rld_written(&mut self, _old: u16) {
        self.counter = self.tco_tmr.get() & 0x03ff;
        self.next_tick_ns = self.clock.now().saturating_add(TCO_TICK_NS);
    }

    fn reset_state(&mut self) {
        self.counter = 4;
        self.next_tick_ns = self.clock.now().saturating_add(TCO_TICK_NS);
    }

    pub fn tick(&mut self) {
        if self.tco1_cnt.is_set(TCO1_CNT::TMR_HLT) {
            return;
        }
        let now = self.clock.now();
        if now >= self.next_tick_ns {
            self.next_tick_ns = now.saturating_add(TCO_TICK_NS);
            if self.counter > 0 {
                self.counter -= 1;
            }
            if self.counter == 0 {
                let next = self.tco1_sts.get() | (1 << 3); // TCO_TIMEOUT
                self.tco1_sts.set(next);
                self.counter = self.tco_tmr.get() & 0x03ff;
            }
        }
    }

    pub fn reset(&mut self) {
        Device::reset(self);
    }
}

/// Sunrise Point-LP LPC bridge (`00:1f.0`) enforcing `IOD` (`0x80`),
/// `IOE` (`0x82`), and `GEN1..4_DEC` (`0x84..0x90`) decode windows.
#[derive(Device)]
pub struct LpcBridge {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[block(0x40, len = 0x40)]
    pub specific_40: Latch<0x40>,
    #[reg(0x80)]
    pub iod: Reg<u16>,
    #[reg(0x82)]
    pub ioe: Reg<u16>,
    #[reg(0x84)]
    pub gen_dec: [Reg<u32>; 4],
    #[reg(0x94)]
    pub specific_94: Reg<u32>,
    #[reg(0x98)]
    pub gen_mem: Reg<u32>,
    #[block(0x9c, len = 0x64)]
    pub specific_9c: Latch<0x64>,
}

impl LpcBridge {
    pub fn new(identity: Identity) -> Self {
        let mut lpc = Self {
            header: Header::new(identity),
            specific_40: Latch::default(),
            iod: Reg::default(),
            ioe: Reg::default(),
            gen_dec: Default::default(),
            specific_94: Reg::default(),
            gen_mem: Reg::default(),
            specific_9c: Latch::default(),
        };
        lpc.reset();
        lpc
    }

    /// Returns whether the LPC bridge forwards I/O `port` per `IOD`/`IOE`/`GEN1..4_DEC`
    /// (`fstart` `sunrise_point/lpc.rs:14-64`).
    pub fn decodes_port(&self, port: u16) -> bool {
        const COM_BASES: [u16; 8] = [0x3f8, 0x2f8, 0x220, 0x228, 0x238, 0x2e8, 0x338, 0x3e8];
        const LPT_BASES: [u16; 3] = [0x378, 0x278, 0x3bc];
        let iod = self.iod.get();
        let ioe = self.ioe.get();
        if ioe & (1 << 0) != 0 {
            let base = COM_BASES[usize::from(iod & 7)];
            if (base..base + 8).contains(&port) {
                return true;
            }
        }
        if ioe & (1 << 1) != 0 {
            let base = COM_BASES[usize::from((iod >> 4) & 7)];
            if (base..base + 8).contains(&port) {
                return true;
            }
        }
        if ioe & (1 << 2) != 0
            && let Some(&base) = LPT_BASES.get(usize::from((iod >> 8) & 3))
            && (base..base + 8).contains(&port)
        {
            return true;
        }
        if ioe & (1 << 3) != 0 {
            let base = if iod & (1 << 12) != 0 { 0x370 } else { 0x3f0 };
            if (base..base + 8).contains(&port) {
                return true;
            }
        }
        if ioe & (1 << 8) != 0 && (0x200..0x208).contains(&port) {
            return true;
        }
        if ioe & (1 << 9) != 0 && (0x208..0x210).contains(&port) {
            return true;
        }
        if ioe & (1 << 10) != 0 && matches!(port, 0x60 | 0x64) {
            return true;
        }
        if ioe & (1 << 11) != 0 && matches!(port, 0x62 | 0x66) {
            return true;
        }
        if ioe & (1 << 12) != 0 && matches!(port, 0x2e | 0x2f) {
            return true;
        }
        if ioe & (1 << 13) != 0 && matches!(port, 0x4e | 0x4f) {
            return true;
        }
        for reg in &self.gen_dec {
            let val = reg.get();
            if val & 1 == 0 {
                continue;
            }
            let base = (val & 0xfffc) as u16;
            let len = (((val >> 16) & 0xfc) as u16).saturating_add(4);
            if port >= base && port < base.saturating_add(len) {
                return true;
            }
        }
        false
    }

    pub fn preprogram_direct_decodes(&mut self) {
        // COM_A (0x3f8), KBC (0x60/0x64), EC (0x62/0x66), SuperIO (0x2e/0x2f), EC_4E (0x4e/0x4f).
        self.iod.set(0x0010);
        self.ioe.set(0x3c03);
    }

    pub fn reset(&mut self) {
        Device::reset(self);
    }
}

/// Sunrise Point-LP PMC (`00:1f.2`) using `#[derive(Device)]`.
/// Resets `ABASE`, `ACTL`, and `PWRMBASE` disabled (0) on cold reset
/// (`coreboot` `skylake/bootblock/pch.c:28-98`).
/// `GEN_PMCON_A` (`0xa0`), `GEN_PMCON_B` (`0xa4`), and `ETR3` (`0xac`) live here
/// in PMC PCI config space (`fstart` `sunrise_point/pmc.rs:357,389,405,443`).
#[derive(Device)]
pub struct Pmc {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[reg(0x40, mask = 0xff00, reset = 1, lock = self.gen_pmcon_b.get() & GEN_PMCON_B_ACPI_BASE_LOCK != 0)]
    pub abase: Reg<u32>,
    #[reg(0x44)]
    pub actl: Reg<u32>,
    #[reg(0x48, mask = 0xffff_0000)]
    pub pwrmbase: Reg<u32>,
    #[block(0x4c, len = 0x54)]
    pub specific_4c: Latch<0x54>,
    #[reg(0xa0, mask = !GEN_PMCON_A_W1C, w1c = GEN_PMCON_A_W1C)]
    pub gen_pmcon_a: Reg<u32>,
    #[reg(0xa4, mask = !GEN_PMCON_B_W1C, w1c = GEN_PMCON_B_W1C, write = Self::gen_pmcon_b_written)]
    pub gen_pmcon_b: Reg<u32>,
    #[block(0xa8, len = 0x04)]
    pub specific_a8: Latch<0x04>,
    #[reg(0xac, lock = self.etr3.get() & ETR3_CF9_LOCK != 0)]
    pub etr3: Reg<u32>,
    #[block(0xb0, len = 0x50)]
    pub specific_b0: Latch<0x50>,
}

impl Pmc {
    pub fn new(identity: Identity) -> Self {
        let mut pmc = Self {
            header: Header::new(identity),
            abase: Reg::default(),
            actl: Reg::default(),
            pwrmbase: Reg::default(),
            specific_4c: Latch::default(),
            gen_pmcon_a: Reg::default(),
            gen_pmcon_b: Reg::default(),
            specific_a8: Latch::default(),
            etr3: Reg::default(),
            specific_b0: Latch::default(),
        };
        pmc.reset();
        pmc
    }

    pub fn preprogram_defaults(&mut self) {
        self.abase.set(u32::from(ACPI_BASE) | 1);
        self.actl.set(0x0000_0180); // ACPI_EN | PWRM_EN, SCI_SELECT=0 (IRQ 9)
        self.pwrmbase.set(PWRM_BASE as u32);
    }

    pub fn global_reset_requested(&self) -> bool {
        self.etr3.get() & ETR3_CF9_GLB_RST != 0
    }

    fn gen_pmcon_b_written(&mut self, old: u32) {
        // ACPI_BASE_LOCK (bit 17) is RW/O: once set, partial or full writes cannot clear it.
        if old & GEN_PMCON_B_ACPI_BASE_LOCK != 0 {
            let next = self.gen_pmcon_b.get() | GEN_PMCON_B_ACPI_BASE_LOCK;
            self.gen_pmcon_b.set(next);
        }
    }

    pub fn warm_reset(&mut self, global: bool) {
        let pmcon_a = self.gen_pmcon_a.get() & (GEN_PMCON_A_DISB | GEN_PMCON_A_MEM_SR);
        let pmcon_b = self.gen_pmcon_b.get() & GEN_PMCON_B_W1C;
        Device::reset(self);
        if global {
            self.gen_pmcon_a.set(1 << 16); // GBL_RST_STS
        } else {
            self.gen_pmcon_a.set(pmcon_a);
            self.gen_pmcon_b.set(pmcon_b | GEN_PMCON_B_HOST_RST_STS);
        }
    }

    pub fn acpi_base(&self) -> Option<u16> {
        let base = self.abase.get() & 0xff00;
        (self.actl.get() & 0x80 != 0 && base != 0).then_some(base as u16)
    }

    pub fn pwrm_base(&self) -> Option<u64> {
        let bar = self.pwrmbase.get() & 0xffff_0000;
        (self.actl.get() & 0x100 != 0 && bar != 0).then_some(u64::from(bar))
    }

    /// Decodes `ACTL.SCI_SELECT` (`0x44[2:0]`, `fstart` `sunrise_point/irq.rs:142-150`).
    pub fn sci_irq(&self) -> u8 {
        match self.actl.get() & 0x7 {
            0 => 9,
            1 => 10,
            2 => 11,
            v @ 4..=7 => 16 + (v as u8),
            _ => 9,
        }
    }

    pub fn reset(&mut self) {
        Device::reset(self);
    }
}

/// Sunrise Point-LP SMBus (`00:1f.4`) configuration space enforcing `TCOCTL.LOCK`
/// (RW/O bit 0) over `TCOBASE` and `TCOCTL.ENABLE` (`fstart` `sunrise_point/tco.rs:86-98`).
#[derive(Device)]
#[device(reset = Self::reset_state)]
pub struct SmbusCfg {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[block(0x40, len = 0x10)]
    pub specific_40: Latch<0x10>,
    #[reg(0x50, mask = 0xffe1, reset = 1, lock = self.tco_locked)]
    pub tcobase: Reg<u32>,
    #[reg(0x54, write = Self::tcoctl_written)]
    pub tcoctl: Reg<u32>,
    #[block(0x58, len = 0xa8)]
    pub specific_58: Latch<0xa8>,
    tco_locked: bool,
}

impl SmbusCfg {
    pub fn new(identity: Identity) -> Self {
        let mut header = Header::new(identity);
        header.set_io_bar(4, 0x20);
        let mut cfg = Self {
            header,
            specific_40: Latch::default(),
            tcobase: Reg::default(),
            tcoctl: Reg::default(),
            specific_58: Latch::default(),
            tco_locked: false,
        };
        cfg.reset();
        cfg
    }

    pub fn preprogram_defaults(&mut self) {
        self.header.write(0x20, Width::B4, 0xefa1); // SMBBA
        self.header.command.set(0x01); // IOSE
        self.tcobase.set(u32::from(TCO_BASE) | 1);
        self.tcoctl.set(0x0000_0100); // TCO_BASE_EN
    }

    fn tcoctl_written(&mut self, old: u32) {
        if self.tco_locked {
            self.tcoctl.set(old);
            return;
        }
        // TCO_BASE_LOCK (bit 0) is RW/O and protects TCOBASE + TCO_BASE_EN.
        if self.tcoctl.get() & 1 != 0 {
            self.tco_locked = true;
        }
    }

    fn reset_state(&mut self) {
        self.tco_locked = false;
        self.header.set_io_bar(4, 0x20);
    }

    pub fn smbus_base(&self) -> Option<u16> {
        let cmd = self.header.command.get();
        let bar = self.header.bar[4].get();
        let base = bar & 0xffe0;
        (cmd & 1 != 0 && bar & 1 != 0 && base != 0).then_some(base as u16)
    }

    pub fn tco_base(&self) -> Option<u16> {
        let base = self.tcobase.get() & 0xffe0;
        (self.tcoctl.get() & 0x100 != 0 && base != 0).then_some(base as u16)
    }

    pub fn reset(&mut self) {
        Device::reset(self);
    }
}

/// IOSF Sideband Interface (`SBI`) opcodes supported by Sunrise Point-LP P2SB.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SbiOpcode {
    MemRead,
    MemWrite,
    PciConfigRead,
    PciConfigWrite,
    PcrRead,
    PcrWrite,
    GpioLockUnlock,
}

impl TryFrom<u8> for SbiOpcode {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0x00 => Ok(Self::MemRead),
            0x01 => Ok(Self::MemWrite),
            0x04 => Ok(Self::PciConfigRead),
            0x05 => Ok(Self::PciConfigWrite),
            0x06 => Ok(Self::PcrRead),
            0x07 => Ok(Self::PcrWrite),
            0x13 => Ok(Self::GpioLockUnlock),
            _ => Err(()),
        }
    }
}

/// Sunrise Point-LP P2SB (`00:1f.1`) using `#[derive(Device)]` for `HPTC`,
/// `IOAC`, `SBI` (modeled on `iobp.rs`), and `P2SBC` (`HIDE` + `LOCK`).
/// Resets `SBREG_BAR`, `HPTC`, and `IOAC` disabled (0) on cold reset.
#[derive(Device)]
#[device(reset = Self::reset_state)]
struct P2sbRegs {
    #[block(0x00, len = 0x40)]
    header: Header,
    #[block(0x40, len = 0x20)]
    specific_40: Latch<0x20>,
    #[reg(0x60)]
    hptc: Reg<u8>,
    #[block(0x61, len = 0x03)]
    specific_61: Latch<0x03>,
    #[reg(0x64)]
    ioac: Reg<u16>,
    #[block(0x66, len = 0x6a)]
    specific_66: Latch<0x6a>,
    #[reg(0xd0)]
    sbi_addr: Reg<u32>,
    #[reg(0xd4)]
    sbi_data: Reg<u32>,
    #[reg(0xd8)]
    sbi_stat: Reg<u16>,
    #[reg(0xda)]
    sbi_ext: Reg<u16>,
    #[block(0xdc, len = 0x04)]
    specific_dc: Latch<0x04>,
    #[reg(0xe0, write = Self::p2sbc_written)]
    p2sbc: Reg<u32>,
    #[block(0xe4, len = 0x1c)]
    specific_e4: Latch<0x1c>,
    locked: bool,
}

impl P2sbRegs {
    fn p2sbc_written(&mut self, old: u32) {
        if self.locked {
            // Once P2SBC.LOCK (bit 31) is set, HIDE and LOCK cannot change.
            self.p2sbc.set(old);
            return;
        }
        if self.p2sbc.get() & (1 << 31) != 0 {
            self.locked = true;
        }
    }

    fn reset_state(&mut self) {
        self.locked = false;
        self.header.set_mmio64_bar(0, PCR_LEN as u32, false);
    }
}

pub struct P2sb {
    regs: P2sbRegs,
    pcr_pending_sbi: bool,
    usb2_sbi: BTreeMap<u16, u32>,
}

impl P2sb {
    pub fn new() -> Self {
        let mut header = Header::new(Identity::intel(0x9d20, 0x21, 0x05_80_00, 0x80));
        header.set_mmio64_bar(0, PCR_LEN as u32, false);
        Self {
            regs: P2sbRegs {
                header,
                specific_40: Latch::default(),
                hptc: Reg::default(),
                specific_61: Latch::default(),
                ioac: Reg::default(),
                specific_66: Latch::default(),
                sbi_addr: Reg::default(),
                sbi_data: Reg::default(),
                sbi_stat: Reg::default(),
                sbi_ext: Reg::default(),
                specific_dc: Latch::default(),
                p2sbc: Reg::default(),
                specific_e4: Latch::default(),
                locked: false,
            },
            pcr_pending_sbi: false,
            usb2_sbi: BTreeMap::new(),
        }
    }

    pub fn preprogram_defaults(&mut self) {
        self.regs.header.write(0x10, Width::B4, PCR_BASE);
        self.regs.header.command.set(0x02); // MSE
        self.regs.hptc.set(0x80); // HPET at 0xfed0_0000
        self.regs.ioac.set(0x0100); // IOAPIC at 0xfec0_0000
    }

    pub fn reset(&mut self) {
        self.regs.reset();
        self.pcr_pending_sbi = false;
        self.usb2_sbi.clear();
    }

    pub fn hidden(&self) -> bool {
        self.regs.p2sbc.get() & 0x0000_0100 != 0
    }

    /// Returns the active `SBREG_BAR` MMIO window base if memory decode is enabled.
    pub fn pcr_base(&self) -> Option<u64> {
        if self.regs.header.command.get() & 2 == 0 {
            return None;
        }
        let base = self.regs.header.mmio64_base(0)? & !(PCR_LEN - 1);
        (base != 0).then_some(base)
    }

    /// Active HPET MMIO base decoded from `HPTC` (`0x60`: bit 7 enable, bits 1:0 offset).
    pub fn hpet_base(&self) -> Option<u64> {
        let hptc = self.regs.hptc.get();
        (hptc & 0x80 != 0).then(|| Hpet::BASE + u64::from(hptc & 0x03) * 0x1000)
    }

    /// Active IOAPIC MMIO base decoded from `IOAC` (`0x64`: bit 8 enable, bits 7:0 `[19:12]`).
    pub fn ioapic_base(&self) -> Option<u64> {
        let ioac = self.regs.ioac.get();
        (ioac & 0x0100 != 0).then(|| IOAPIC_BASE | (u64::from(ioac & 0xff) << 12))
    }
}

impl Default for P2sb {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for P2sb {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if self.hidden() {
            return width.mask();
        }
        self.regs.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if self.hidden() {
            // While hidden, P2SB returns all-1s but still accepts P2SBC.HIDE (0xe1 bit 0)
            // unless locked by P2SBC.LOCK (bit 31).
            if !self.regs.locked && offset <= 0xe1 && offset + width.bytes() > 0xe1 {
                let byte = ((value >> ((0xe1 - offset) * 8)) & 1) as u32;
                let cur = self.regs.p2sbc.get();
                self.regs.p2sbc.set((cur & !0x0100) | (byte << 8));
            }
            return;
        }
        self.regs.write(offset, width, value);
        if offset < 0xda && offset + width.bytes() > 0xd8 && self.regs.sbi_stat.get() & 1 != 0 {
            self.pcr_pending_sbi = true;
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.regs.name(offset)
    }
}

/// Config-space adapter for `00:1f.5` SPI that forwards `BIOS_CNTL` (`0xdc`)
/// directly to [`IntelSpiController`] and resets `BAR0` disabled (0).
pub struct SpiConfig {
    pub func: Function,
    pub spi: IntelSpiController,
}

impl SpiConfig {
    fn new(identity: Identity, spi: IntelSpiController) -> Self {
        let mut func = Function::new(identity);
        func.header.set_mmio_bar(0, SPI_LEN as u32);
        Self { func, spi }
    }

    fn preprogram_defaults(&mut self) {
        self.func.header.write(0x10, Width::B4, SPI_BASE);
        self.func.header.command.set(0x02); // MSE
        self.spi.set_spibar_pci(SPI_BASE as u32);
    }

    fn reset(&mut self) {
        self.func.reset();
        self.func.header.set_mmio_bar(0, SPI_LEN as u32);
        self.spi.set_spibar_pci(0);
    }

    fn os_hidden(&mut self) -> bool {
        self.func.specific.read(0x9d, Width::B1) & (1 << 1) != 0
    }
}

impl Device for SpiConfig {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let hidden = self.os_hidden();
        let mut out = 0u64;
        for i in 0..width.bytes() {
            let reg = offset + i;
            let b = if hidden && reg < 4 {
                0xff
            } else if reg == 0xdc {
                self.spi.pci_read(SPI, reg, Width::B1).unwrap_or(0)
            } else {
                self.func.read(reg, Width::B1)
            };
            out |= b << (i * 8);
        }
        out
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let hidden = self.os_hidden();
        let mut bar_changed = false;
        for i in 0..width.bytes() {
            let reg = offset + i;
            let b = (value >> (i * 8)) & 0xff;
            if hidden && !matches!(reg, 0xdc | 0xdd) {
                continue;
            }
            if reg == 0xdc {
                self.spi.pci_write(SPI, reg, Width::B1, b);
            } else {
                self.func.write(reg, Width::B1, b);
                if (0x10..0x14).contains(&reg) {
                    bar_changed = true;
                }
            }
        }
        if bar_changed {
            self.spi.set_spibar_pci(self.func.header.bar[0].get());
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.func.name(offset)
    }
}

/// Sunrise Point-LP PCIe root port exposing 4 KiB extended config space.
/// Enforces `LCTL.DISABLE` (`0x50` bit 4), `MPC.LOCK` (`0xd8` bit 31), and
/// `ALC.BLOCK` (`0x338` bit 26) -> `LTSSM` (`0x328[28:24]`).
pub struct RootPort {
    func: PcieFunction,
    blocked_ltssm: u32,
}

impl RootPort {
    pub fn new(device_id: u16, rp: u32, width: u32, blocked_ltssm: u32) -> Self {
        let mut func = PcieFunction::new(Identity::intel(device_id, 0xf1, 0x06_04_00, 0x81));
        func.header.configure_type1_bridge();
        func.header.interrupt_pin.set(((rp - 1) % 4 + 1) as u8);
        let lcap = (rp << 24) | (width << 4) | 3; // Gen3 (8 GT/s), configured width, PN=rp
        func.configure_pcie_root_port(0x40, lcap, 0, 0);
        // Empty root port sits in LTSSM Detect.Quiet (0x01).
        func.specific.write(0x328 - 0x40, Width::B4, 0x0100_0000);
        Self {
            func,
            blocked_ltssm,
        }
    }

    pub fn new_from_fia(device_id: u16, rp: u32, width: u32, pcr: &Pcr) -> Self {
        let blocked_ltssm = if pcr.fia_rp_is_pcie(rp) { 0x01 } else { 0x0e };
        Self::new(device_id, rp, width, blocked_ltssm)
    }
}

impl Device for RootPort {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.func.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let end = offset.saturating_add(width.bytes());
        // Enforce MPC.LOCK (0xd8 bit 31) protecting MPC.
        if offset < 0xdc && end > 0xd8 && self.func.read(0xd8, Width::B4) & (1 << 31) != 0 {
            return;
        }
        self.func.write(offset, width, value);
        // LCTL.DISABLE (0x50 bit 4) puts LTSSM in Disabled (0x0e).
        if offset < 0x54 && end > 0x50 {
            let lctl = self.func.read(0x50, Width::B2);
            if lctl & (1 << 4) != 0 {
                self.func.write(0x328, Width::B4, 0x0e00_0000);
            }
        }
        if offset < 0x33c && end > 0x338 {
            let alc = self.func.read(0x338, Width::B4) as u32;
            if alc & (1 << 26) != 0 {
                self.func
                    .write(0x328, Width::B4, u64::from(self.blocked_ltssm) << 24);
            }
        }
    }

    fn reset(&mut self) {
        self.func.reset();
        self.func.write(0x328, Width::B4, 0x0100_0000);
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.func.name(offset)
    }
}

impl PciEndpoint for RootPort {
    fn label(&self) -> &'static str {
        "pcie_rp"
    }

    fn config(&self) -> &Header {
        &self.func.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        self
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// Sunrise Point-LP HD Audio controller endpoint (`00:1f.3`) wrapping
/// [`crate::hda::Hda`] (real `GCTL.CRST` and W1C `STATESTS`).
pub struct HdaEndpoint {
    func: Function,
    hda: Hda,
}

impl HdaEndpoint {
    pub fn new() -> Self {
        let mut func = Function::new(Identity::intel(0x9d71, 0x21, 0x04_03_00, 0x00));
        func.header.set_mmio64_bar(0, Hda::LEN as u32, false);
        Self {
            func,
            hda: Hda::default(),
        }
    }
}

impl Default for HdaEndpoint {
    fn default() -> Self {
        Self::new()
    }
}

impl PciEndpoint for HdaEndpoint {
    fn label(&self) -> &'static str {
        "hda"
    }

    fn config(&self) -> &Header {
        &self.func.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.func
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        Some((self.func.header.mmio64_base(0)?, Hda::LEN))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(&mut self.hda)
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// Typed Sunrise Point-LP Thermal Subsystem MMIO (`00:14.2`, 4 KiB BAR0)
/// matching `fstart` `sunrise_point/thermal.rs:116-130`.
#[derive(Device, Default)]
pub struct ThermalMmio {
    #[reg(0x04, lock = self.control.get() & 0x80 != 0)]
    control: Reg<u8>,
    #[reg(0x06, mask = 0, w1c = 0xff)]
    status: Reg<u8>,
    #[reg(0x08, lock = self.enable.get() & 0x80 != 0)]
    enable: Reg<u8>,
    #[reg(0x0a, lock = self.report_lock.get() & 1 != 0)]
    report_lock: Reg<u8>,
    #[reg(0x0c, lock = self.smi.get() & 0x80 != 0)]
    smi: Reg<u8>,
    #[reg(0x10)]
    catastrophic: Reg<u16>,
    #[reg(0x1c, lock = self.power.get() & 0x8000 != 0)]
    power: Reg<u16>,
    #[reg(0x40, lock = self.levels.get() & 0x8000_0000 != 0)]
    levels: Reg<u32>,
    #[reg(0x50, lock = self.levels2.get() & 0x8000 != 0)]
    levels2: Reg<u16>,
    #[reg(0x60)]
    hot: Reg<u16>,
    #[reg(0x62, lock = self.hot_control.get() & 1 != 0)]
    hot_control: Reg<u8>,
    #[reg(0x80, mask = 0, w1c = 0xff)]
    auxiliary_status: Reg<u8>,
    #[reg(0xa4)]
    misc_a4: Reg<u16>,
    #[reg(0xc0)]
    misc0: Reg<u8>,
    #[reg(0xc4)]
    misc4: Reg<u32>,
    #[reg(0xc8)]
    misc8: Reg<u32>,
    #[reg(0xcc, ro)]
    calibration: Reg<u16>,
    #[reg(0xd0)]
    misc_d0: Reg<u32>,
    #[reg(0xe0)]
    misc_e0: Reg<u32>,
    #[reg(0xe4)]
    misc_e4: Reg<u32>,
    #[reg(0xe8)]
    misc_e8: Reg<u32>,
    #[reg(0xf0, ro)]
    disabled: Reg<u8>,
}

/// Sunrise Point-LP Thermal Subsystem (`00:14.2`, 4 KiB BAR0).
pub struct ThermalEndpoint {
    func: Function,
    mmio: ThermalMmio,
}

impl ThermalEndpoint {
    pub fn new() -> Self {
        let mut func = Function::new(Identity::intel(0x9d31, 0x21, 0x11_80_00, 0x00));
        func.header.set_mmio64_bar(0, 0x1000, false);
        Self {
            func,
            mmio: ThermalMmio::default(),
        }
    }
}

impl Default for ThermalEndpoint {
    fn default() -> Self {
        Self::new()
    }
}

impl PciEndpoint for ThermalEndpoint {
    fn label(&self) -> &'static str {
        "thermal"
    }

    fn config(&self) -> &Header {
        &self.func.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.func
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        Some((self.func.header.mmio64_base(0)?, 0x1000))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(&mut self.mmio)
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// Stub PCI function mounted in [`PciFabric`] when no full endpoint model exists.
struct StubFunction(Function);

impl PciEndpoint for StubFunction {
    fn label(&self) -> &'static str {
        "pci"
    }

    fn config(&self) -> &Header {
        &self.0.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.0
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// Dynamic I/O port router hook for live devices whose LPC BARs change at runtime
/// (e.g. a co-simulated MEC1653 EC).
pub trait DynamicPortRouter {
    fn route(&mut self, port: u16) -> Option<Hit<'_>>;
    fn tick(&mut self) {}
    fn take_sci_gpe(&mut self) -> Option<u8> {
        None
    }
    fn take_error(&mut self) -> Option<String> {
        None
    }
    fn next_event_ns(&self) -> Option<u64> {
        None
    }
    fn reset(&mut self) {}
}

/// Sunrise Point-LP southbridge state.
pub struct SunrisePoint {
    pub clock: Clock,
    pub ram: Ram,
    pub spi_flash: SpiFlash,
    pub spi: IntelSpiController,
    pub spi_cfg: SpiConfig,
    pub lpc: LpcBridge,
    pub p2sb: P2sb,
    pub pmc: Pmc,
    pub smbus_cfg: SmbusCfg,
    pub smbus: Smbus,
    pub pcr: Pcr,
    pub pwrm: Pwrm,
    pub pmio: PmIo,
    pub tco: TcoIo,
    pub apm: Apm,
    pub smi: bool,
    pub config_address: ConfigAddress,
    pub fabric: PciFabric,
    endpoint_irqs: BTreeMap<Bdf, Line>,
    /// Legacy ISA producer lines (IRQ0..15).
    pub irqs: [Line; 16],
    /// Dedicated SCI producer line driven by [`PmIo`].
    sci_line: Line,
    /// Combined PIC input wires (`ISA | SCI | PCI-to-PIC`).
    pic_inputs: [Line; 16],
    pub pic: Pic,
    pub pit: Pit,
    pub cmos: Cmos,
    pub ioapic: IoApic,
    pub hpet: Hpet,
    pub ports: AddressMap,
    dynamic_ports: Option<Box<dyn DynamicPortRouter>>,
    pub post_code: Latch<1>,
    pub debug_port_86: Latch<1>,
    pub txt_space: Latch<0x1000>,
    pub absent: Absent,
    pcr_straps: Vec<(u32, u32)>,
    kbc_reset: Option<Rc<RefCell<I8042>>>,
    ec_error: Option<String>,
}

impl SunrisePoint {
    #[expect(
        clippy::too_many_arguments,
        reason = "mirrors SandyBridge::new identity parameters"
    )]
    pub fn new(
        flash: Vec<u8>,
        lpc_id: Identity,
        pmc_id: Identity,
        smbus_id: Identity,
        spi_id: Identity,
        mei_id: Identity,
        extra_functions: impl IntoIterator<Item = (Bdf, Identity)>,
        clock: Clock,
    ) -> Self {
        let jedec = SpiFlash::default_jedec_id(flash.len());
        let spi_flash = SpiFlash::new(flash, jedec);

        let mut spi_cfg_init = IntelSpiConfig::pch100_visible();
        spi_cfg_init.flockdn = false;
        spi_cfg_init.sseq_lockdn = false;
        let spi = IntelSpiController::new(spi_cfg_init, spi_flash.nor().clone(), clock.clone());
        let spi_cfg = SpiConfig::new(spi_id, spi.clone());

        let irqs: [Line; 16] = std::array::from_fn(|_| Line::default());
        let pic_inputs: [Line; 16] = std::array::from_fn(|_| Line::default());
        let pic = Pic::new(pic_inputs.clone());
        let pit = Pit::new(clock.clone(), irqs[0].clone());
        let sci_line = Line::default();

        let mut fabric = PciFabric::with_clock(0, clock.clone());
        // Host bridge (`00:00.0`) is owned by `Skylake`.
        fabric.remove_endpoint(Bdf::new(0, 0, 0));
        // Mount HECI directly in `PciFabric` (mirrors `sandybridge.rs:329-330`).
        let mut endpoint_irqs = BTreeMap::new();
        let mei_irq = Line::default();
        let heci = Heci::new(
            "mei_mmio",
            mei_id,
            MeFirmware::Csme11 {
                hsio_crc: SPT_LP_CSME11_HSIO_CRC,
            },
        )
        .with_irq_line(mei_irq.clone());
        endpoint_irqs.insert(MEI, mei_irq);
        fabric.insert_endpoint(MEI, Box::new(heci));
        for (bdf, id) in extra_functions {
            fabric.insert_endpoint(bdf, Box::new(StubFunction(Function::new(id))));
        }

        let mut pch = Self {
            clock: clock.clone(),
            ram: Ram::new(0),
            spi_flash,
            spi,
            spi_cfg,
            lpc: LpcBridge::new(lpc_id),
            p2sb: P2sb::new(),
            pmc: Pmc::new(pmc_id),
            smbus_cfg: SmbusCfg::new(smbus_id),
            smbus: Smbus::default(),
            pcr: Pcr::new(),
            pwrm: Pwrm::new(),
            pmio: PmIo::new(clock.clone(), sci_line.clone()),
            tco: TcoIo::new(clock.clone()),
            apm: Apm::default(),
            smi: false,
            config_address: ConfigAddress::default(),
            fabric,
            endpoint_irqs,
            irqs,
            sci_line,
            pic_inputs,
            pic,
            pit,
            cmos: Cmos::new(clock.clone()),
            ioapic: IoApic::with_intel_pch(),
            hpet: Hpet::intel_pch(clock),
            ports: AddressMap::new(),
            dynamic_ports: None,
            post_code: Latch::default(),
            debug_port_86: Latch::default(),
            txt_space: Latch::default(),
            absent: Absent,
            pcr_straps: Vec::new(),
            kbc_reset: None,
            ec_error: None,
        };
        pch.seed_pcr_defaults();
        pch
    }

    /// Pre-programs PCH BARs and LPC decodes for direct-kernel boot without
    /// running firmware bootblock initialization.
    pub fn preprogram_boot_decodes(&mut self) {
        self.p2sb.preprogram_defaults();
        self.pmc.preprogram_defaults();
        self.spi_cfg.preprogram_defaults();
        self.smbus_cfg.preprogram_defaults();
        self.lpc.preprogram_direct_decodes();
    }

    /// Registers a board-level PCR strap value to apply now and re-apply on warm reset.
    pub fn add_pcr_strap(&mut self, offset: u32, value: u32) {
        self.pcr_straps.push((offset, value));
        self.pcr.set_u32(offset, value);
    }

    /// Registers a fallback PS/2 controller so `0x64` pulse reset reaches `Chipset::take_reset`.
    pub fn set_kbc_reset(&mut self, kbc: Rc<RefCell<I8042>>) {
        self.kbc_reset = Some(kbc);
    }

    pub fn take_kbc_reset(&mut self) -> Option<femu_pc::ResetKind> {
        let reset = self
            .kbc_reset
            .as_ref()
            .is_some_and(|k| k.borrow_mut().take_reset());
        if !reset {
            return None;
        }
        if self.cmos.dump()[0x0f] != 0 {
            Some(femu_pc::ResetKind::CpuInit)
        } else {
            Some(femu_pc::ResetKind::Platform)
        }
    }

    pub fn take_ec_error(&mut self) -> Option<String> {
        self.ec_error.take()
    }

    fn seed_pcr_defaults(&mut self) {
        // ITSS PIRQA..H routing defaults (PID 0xc4, offset 0x3100..0x3108): disabled (0x80).
        // guess: SPT resets PIRQA..H to disabled (0x80) to match ICH reset behavior.
        self.pcr.set_u32((PID_ITSS << 16) | 0x3100, 0x8080_8080);
        self.pcr.set_u32((PID_ITSS << 16) | 0x3104, 0x8080_8080);
        // RTC URC/RC (PID 0xc3, offset 0x3400): enable upper RAM and 0x70..0x77.
        self.pcr.set_u32((PID_RTC << 16) | 0x3400, 0x0000_0004);
        for &(off, val) in &self.pcr_straps {
            self.pcr.set_u32(off, val);
        }
    }

    pub fn isa_irq_line(&self, irq: u8) -> Line {
        assert!(irq < 16, "ISA IRQ {irq} out of range 0..16");
        self.irqs[usize::from(irq)].clone()
    }

    pub fn endpoint_irq_line(&mut self, bdf: Bdf) -> Line {
        self.endpoint_irqs.entry(bdf).or_default().clone()
    }

    pub fn set_dynamic_ports(&mut self, router: Box<dyn DynamicPortRouter>) {
        self.dynamic_ports = Some(router);
    }

    fn pirq_for(&mut self, bdf: Bdf) -> Option<(u8, u8)> {
        let pin = self.fabric.endpoint(bdf)?.config().interrupt_pin.get();
        if !(1..=4).contains(&pin) {
            return None;
        }
        let orig_pin = pin - 1;
        let (root_bdf, swizzled_pin) = if bdf.bus == 0 {
            (bdf, orig_pin)
        } else {
            // Walk downstream -> upstream through ancestor bridges (PCI-to-PCI Bridge §9.1).
            let chain = self.fabric.ancestor_bridges(bdf.bus)?;
            let mut cur_dev = bdf.device;
            let mut cur_pin = orig_pin;
            for bridge in chain.iter().rev() {
                cur_pin = (cur_dev.wrapping_add(cur_pin)) & 3;
                cur_dev = bridge.device;
            }
            let root = *chain.first()?;
            (root, cur_pin)
        };
        let pirq = pch_gsi(root_bdf)
            .map(|gsi| (gsi - 16 + if bdf.bus == 0 { 0 } else { swizzled_pin }) & 3)
            .unwrap_or_else(|| (root_bdf.device.wrapping_add(swizzled_pin)) & 3);
        Some((orig_pin, pirq))
    }

    fn route_pci_function(&mut self, bdf: Bdf) -> Option<Route> {
        let (pin, pirq) = self.pirq_for(bdf)?;
        let reg = (PID_ITSS << 16) | (0x3100 + u32::from(pirq));
        let raw = self.pcr.read(u64::from(reg), Width::B1) as u8;
        let pic_irq = (raw & 0x80 == 0 && (1..16).contains(&raw)).then_some(raw);
        let gsi = 16 + pirq;
        Some(Route {
            function: bdf,
            pin,
            pirq,
            gsi,
            pic_irq,
        })
    }

    pub fn interrupt_routes(&mut self) -> Vec<Route> {
        self.fabric
            .bdfs()
            .into_iter()
            .filter_map(|bdf| self.route_pci_function(bdf))
            .collect()
    }

    fn func_or_ancestor_disabled(&self, bdf: Bdf) -> bool {
        let fdis1 = self.pwrm.regs.get_u32(PWRM_ST_PG_FDIS_PMC_1);
        let nst = self.pwrm.regs.get_u32(PWRM_NST_PG_FDIS_1);
        if is_func_disabled(fdis1, nst, bdf) {
            return true;
        }
        self.fabric
            .ancestor_bridges(bdf.bus)
            .is_some_and(|chain| chain.into_iter().any(|b| is_func_disabled(fdis1, nst, b)))
    }

    fn poll_endpoint_irqs(&mut self) {
        let mut asserted_gsis = 0u32;
        let mut asserted_pci_pic = 0u16;
        let bdfs: Vec<Bdf> = self.endpoint_irqs.keys().copied().collect();
        for bdf in bdfs {
            let disabled = self.func_or_ancestor_disabled(bdf);
            let intx_disabled = self
                .fabric
                .endpoint(bdf)
                .is_some_and(|ep| ep.config().command.get() & (1 << 10) != 0);
            let suppress = disabled || intx_disabled;
            let (level, rising) = {
                let line = self.endpoint_irqs.get(&bdf).expect("endpoint irq entry");
                // Always drain the edge latch so suppressed pulses don't replay on re-enable.
                let edge = line.take_edge();
                (!suppress && line.level(), !suppress && edge)
            };
            let route = (!disabled).then(|| self.route_pci_function(bdf)).flatten();
            if let Some(route) = route {
                if level {
                    asserted_gsis |= 1 << route.gsi;
                    if let Some(irq) = route.pic_irq {
                        asserted_pci_pic |= 1u16 << irq;
                    }
                }
                if rising {
                    self.ioapic.raise(route.gsi);
                }
            }
        }
        let sci_irq = self.pmc.sci_irq();
        let sci_level = self.sci_line.level();
        if sci_irq >= 16 && sci_level {
            asserted_gsis |= 1 << sci_irq;
        }
        for irq in 0..16usize {
            let isa_level = self.irqs[irq].level();
            let isa_edge = self.irqs[irq].take_edge();
            let is_sci = irq == usize::from(sci_irq);
            if irq != 2 {
                let gsi = if irq == 0 { 2 } else { irq as u8 };
                if isa_edge {
                    self.ioapic.raise(gsi);
                }
                self.ioapic
                    .set_level(gsi, isa_level || (is_sci && sci_level));
            }
            let combined =
                isa_level || (is_sci && sci_level) || (asserted_pci_pic & (1u16 << irq) != 0);
            if isa_edge {
                // Pulse even when already high so recurring PIT/HPET/PS2 edges reach the PIC.
                self.pic_inputs[irq].pulse();
            } else {
                self.pic_inputs[irq].set(combined);
            }
        }
        for pin in 16..24 {
            self.ioapic.set_level(pin, asserted_gsis & (1 << pin) != 0);
        }
    }

    pub fn attach_endpoint(&mut self, bdf: Bdf, endpoint: Box<dyn PciEndpoint>) {
        self.fabric.insert_endpoint(bdf, endpoint);
    }

    pub fn spi_base(&self) -> Option<u64> {
        let cmd = self.spi_cfg.func.header.command.get();
        let bar = self.spi_cfg.func.header.bar[0].get() & 0xffff_f000;
        (cmd & 2 != 0 && bar != 0).then_some(u64::from(bar))
    }

    pub fn bios_rom_len(&self) -> u64 {
        self.spi_flash.bios_len() as u64
    }

    pub fn flash_offset(&self, addr: u64) -> Option<u64> {
        let len = self.bios_rom_len();
        if len == 0 {
            return None;
        }
        let top = 1u64 << 32;
        if let Some(base) = top.checked_sub(len)
            && let Some(off) = within(addr, base, len)
        {
            return Some(off);
        }
        let legacy = len.min(LEGACY_FLASH);
        if let Some(off) = within(addr, 0x10_0000 - legacy, legacy) {
            return Some(len - legacy + off);
        }
        None
    }

    pub fn peek_bios(&self, off: u64, buf: &mut [u8]) -> usize {
        self.spi_flash.peek_bios(off, buf)
    }

    pub fn peek_igd_gmadr(&self, addr: u64, buf: &mut [u8]) -> Option<usize> {
        let igd = self.fabric.endpoint(Bdf::new(0, 0x02, 0))?;
        let uhd = igd.as_any().downcast_ref::<crate::gen9::Uhd620>()?;
        uhd.peek_gmadr(addr, buf)
    }

    fn execute_pending_sbi(&mut self) {
        if !self.p2sb.pcr_pending_sbi {
            return;
        }
        self.p2sb.pcr_pending_sbi = false;
        let addr = self.p2sb.regs.sbi_addr.get();
        let data = self.p2sb.regs.sbi_data.get();
        let stat = self.p2sb.regs.sbi_stat.get();
        let ext = self.p2sb.regs.sbi_ext.get();
        let pid = (addr >> 24) as u8;
        let reg = (addr & 0xffff) as u16;
        let pcr_off = (u32::from(pid) << 16) | u32::from(reg);
        let raw_opcode = (stat >> 8) as u8;
        let fbe = (ext >> 12) as u8;

        let ok = match SbiOpcode::try_from(raw_opcode) {
            Ok(SbiOpcode::PciConfigRead | SbiOpcode::PciConfigWrite) => {
                let fid = (ext & 0xff) as u8;
                let bdf = if is_rp_pid(pid) {
                    let func_hi = u8::from(is_high_rp_pid(pid)) * 4;
                    Bdf::new(0, fid >> 3, func_hi | (fid & 3))
                } else {
                    Bdf::new(0, fid >> 3, fid & 7)
                };
                let dev: Option<&mut dyn Device> = if bdf == LPC {
                    Some(&mut self.lpc)
                } else if bdf == PMC {
                    Some(&mut self.pmc)
                } else if bdf == SMBUS {
                    Some(&mut self.smbus_cfg)
                } else if bdf == SPI {
                    Some(&mut self.spi_cfg)
                } else {
                    self.fabric.endpoint_mut(bdf).map(|ep| ep.config_mut())
                };
                if let Some(dev) = dev {
                    if raw_opcode == 0x04 {
                        let result = dev.read(u64::from(reg), Width::B4) as u32;
                        self.p2sb.regs.sbi_data.set(result);
                    } else {
                        for byte_idx in 0..4u32 {
                            if fbe & (1 << byte_idx) != 0 {
                                let b = ((data >> (byte_idx * 8)) & 0xff) as u64;
                                dev.write(u64::from(reg) + u64::from(byte_idx), Width::B1, b);
                            }
                        }
                    }
                    true
                } else {
                    if raw_opcode == 0x04 {
                        self.p2sb.regs.sbi_data.set(0xffff_ffff);
                    }
                    false
                }
            }
            Ok(SbiOpcode::PcrRead | SbiOpcode::MemRead) => {
                let result = if pid == PID_USB2 {
                    self.p2sb.usb2_sbi.get(&reg).copied().unwrap_or(0)
                } else {
                    self.pcr.read(u64::from(pcr_off), Width::B4) as u32
                };
                self.p2sb.regs.sbi_data.set(result);
                true
            }
            Ok(SbiOpcode::PcrWrite | SbiOpcode::MemWrite) => {
                if pid == PID_USB2 {
                    let cur = self.p2sb.usb2_sbi.entry(reg).or_insert(0);
                    let mut bytes = cur.to_le_bytes();
                    for (byte_idx, slot) in bytes.iter_mut().enumerate() {
                        if fbe & (1 << byte_idx) != 0 {
                            *slot = ((data >> (byte_idx * 8)) & 0xff) as u8;
                        }
                    }
                    *cur = u32::from_le_bytes(bytes);
                } else {
                    for byte_idx in 0..4u32 {
                        if fbe & (1 << byte_idx) != 0 {
                            let b = ((data >> (byte_idx * 8)) & 0xff) as u64;
                            self.pcr.write(u64::from(pcr_off + byte_idx), Width::B1, b);
                        }
                    }
                }
                true
            }
            Ok(SbiOpcode::GpioLockUnlock) => {
                self.pcr.lock_pad(pcr_off, data);
                true
            }
            Err(()) => false,
        };

        let response = if ok { 0 } else { 0x0002 };
        self.p2sb.regs.sbi_stat.set((stat & !0x0007) | response);
    }

    pub fn config(&mut self, bdf: Bdf, reg: u64) -> Hit<'_> {
        if bdf == LPC {
            return Hit::new(&mut self.lpc, reg, "lpc");
        }
        if bdf == P2SB {
            if !self.p2sb.hidden() {
                self.execute_pending_sbi();
            }
            return Hit::new(&mut self.p2sb, reg, "p2sb");
        }
        if bdf == PMC {
            return Hit::new(&mut self.pmc, reg, "pmc");
        }
        if bdf == SMBUS {
            return Hit::new(&mut self.smbus_cfg, reg, "smbus");
        }
        if bdf == SPI {
            return Hit::new(&mut self.spi_cfg, reg, "spi_cfg");
        }
        if self.func_or_ancestor_disabled(bdf) || self.fabric.ancestor_bridges(bdf.bus).is_none() {
            return Hit::new(&mut self.absent, reg, "func_disabled").quiet();
        }
        if let Some(ep) = self.fabric.endpoint_mut(bdf) {
            return Hit::new(ep.config_mut(), reg, "pci_ep");
        }
        Hit::new(&mut self.absent, reg, "pci_absent").quiet()
    }

    pub fn decode_mmio(&mut self, addr: u64, access: Access, igd_enabled: bool) -> Option<Hit<'_>> {
        if let Some(base) = self.p2sb.pcr_base()
            && let Some(off) = within(addr, base, PCR_LEN)
        {
            return Some(Hit::new(&mut self.pcr, off, "pcr"));
        }
        if let Some(base) = self.pmc.pwrm_base()
            && let Some(off) = within(addr, base, PWRM_LEN)
        {
            return Some(Hit::new(&mut self.pwrm, off, "pwrm"));
        }
        if let Some(base) = self.spi_base()
            && let Some(off) = within(addr, base, SPI_LEN)
        {
            self.spi.set_in_smm(access.smm);
            return Some(Hit::new(&mut self.spi, off, "spi"));
        }
        if let Some(base) = self.p2sb.ioapic_base()
            && let Some(off) = within(addr, base, IoApic::LEN)
        {
            return Some(Hit::new(&mut self.ioapic, off, "ioapic"));
        }
        if let Some(base) = self.p2sb.hpet_base()
            && let Some(off) = within(addr, base, Hpet::LEN)
        {
            return Some(Hit::new(&mut self.hpet, off, "hpet"));
        }
        if let Some(off) = within(addr, TXT_BASE, TXT_LEN) {
            return Some(Hit::new(&mut self.txt_space, off, "txt"));
        }
        if let Some(off) = self.flash_offset(addr) {
            return Some(Hit::new(&mut self.spi_flash, off, "flash").rom());
        }
        let fdis1 = self.pwrm.regs.get_u32(PWRM_ST_PG_FDIS_PMC_1);
        let nst = self.pwrm.regs.get_u32(PWRM_NST_PG_FDIS_1);
        self.fabric.mmio_hit_except(addr, |bdf| {
            (!igd_enabled && bdf == Bdf::new(0, 0x02, 0)) || is_func_disabled(fdis1, nst, bdf)
        })
    }

    pub fn decode_port(&mut self, port: u16, igd_enabled: bool) -> Option<Hit<'_>> {
        if matches!(port, 0x20 | 0x21 | 0xa0 | 0xa1 | 0x4d0 | 0x4d1) {
            return Some(Hit::new(&mut self.pic, u64::from(port), "pic"));
        }
        if matches!(port, 0x40..=0x43) {
            return Some(Hit::new(&mut self.pit, u64::from(port - 0x40), "pit"));
        }
        if port == 0x61 {
            return Some(Hit::new(&mut self.pit, Pit::SYSTEM_CONTROL, "pit_sys"));
        }
        if matches!(port, 0x70..=0x71)
            || (matches!(port, 0x72..=0x77) && self.pcr.rtc_upper_enabled())
        {
            return Some(Hit::new(&mut self.cmos, u64::from(port - 0x70), "cmos"));
        }
        if port == 0x80 {
            return Some(Hit::new(&mut self.post_code, 0, "post80"));
        }
        if port == 0x86 {
            return Some(Hit::new(&mut self.debug_port_86, 0, "ec_dbg86"));
        }
        if matches!(port, 0xb2 | 0xb3) {
            return Some(Hit::new(&mut self.apm, u64::from(port - 0xb2), "apm"));
        }
        if let Some(base) = self.pmc.acpi_base()
            && let Some(off) = within(u64::from(port), u64::from(base), ACPI_LEN)
        {
            return Some(Hit::new(&mut self.pmio, off, "pmio"));
        }
        if let Some(base) = self.smbus_cfg.tco_base()
            && let Some(off) = within(u64::from(port), u64::from(base), TCO_LEN)
        {
            return Some(Hit::new(&mut self.tco, off, "tco"));
        }
        if let Some(base) = self.smbus_cfg.smbus_base()
            && let Some(off) = within(u64::from(port), u64::from(base), 0x20)
        {
            return Some(Hit::new(&mut self.smbus, off, "smbus_io"));
        }
        if self.lpc.decodes_port(port) {
            if let Some((dev, off, label)) = self.ports.lookup(u64::from(port)) {
                let label = label.to_owned();
                return Some(Hit::new(dev, off, label));
            }
            if let Some(router) = self.dynamic_ports.as_mut()
                && let Some(hit) = router.route(port)
            {
                return Some(hit);
            }
        }
        let fdis1 = self.pwrm.regs.get_u32(PWRM_ST_PG_FDIS_PMC_1);
        let nst = self.pwrm.regs.get_u32(PWRM_NST_PG_FDIS_1);
        self.fabric.pio_hit_except(port, |bdf| {
            (!igd_enabled && bdf == Bdf::new(0, 0x02, 0)) || is_func_disabled(fdis1, nst, bdf)
        })
    }

    pub fn tick(&mut self) {
        self.execute_pending_sbi();
        if let Some(router) = self.dynamic_ports.as_mut() {
            router.tick();
            if let Some(gpe) = router.take_sci_gpe() {
                self.pmio.set_gpe0_sts(gpe);
            }
            if let Some(err) = router.take_error() {
                self.ec_error.get_or_insert(err);
            }
        }
        match self.hpet.legacy_irq0() {
            None => self.pit.tick(),
            Some(true) => self.irqs[0].pulse(),
            Some(false) => {}
        }
        self.tco.tick();
        self.spi.tick();
        let fdis1 = self.pwrm.regs.get_u32(PWRM_ST_PG_FDIS_PMC_1);
        let nst = self.pwrm.regs.get_u32(PWRM_NST_PG_FDIS_1);
        self.fabric
            .tick_all_except(&mut self.ram, |bdf| is_func_disabled(fdis1, nst, bdf));
        self.poll_endpoint_irqs();
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        [
            self.pit.next_event_ns(),
            self.hpet.next_event_ns(),
            self.spi.next_event_ns(),
            self.fabric.next_event_ns(),
            self.dynamic_ports.as_ref().and_then(|r| r.next_event_ns()),
        ]
        .into_iter()
        .flatten()
        .min()
    }

    pub fn interrupt_pending(&mut self) -> bool {
        self.interrupt_pending_for(0)
    }

    pub fn interrupt_pending_for(&mut self, apic_id: u32) -> bool {
        self.poll_endpoint_irqs();
        let pic = apic_id == 0 && self.pic.pending();
        let ioapic = self
            .ioapic
            .highest_pending_vector_with(|rte| {
                IoApic::rte_matches_apic(rte, apic_id).then_some((rte & 0xff) as u8)
            })
            .is_some();
        pic || ioapic
    }

    pub fn acknowledge_interrupt(&mut self) -> u8 {
        self.acknowledge_interrupt_for(0)
    }

    pub fn acknowledge_interrupt_for(&mut self, apic_id: u32) -> u8 {
        self.ioapic
            .acknowledge_with(|rte| {
                IoApic::rte_matches_apic(rte, apic_id).then_some((rte & 0xff) as u8)
            })
            .unwrap_or_else(|| self.pic.acknowledge())
    }

    pub fn take_smi(&mut self) -> bool {
        const GLOBAL: u32 = 1 << 0;
        const APM: u32 = 1 << 5;
        if std::mem::take(&mut self.apm.written)
            && self.pmio.smi_en() & (GLOBAL | APM) == GLOBAL | APM
        {
            self.pmio.raise_smi_sts(APM);
            self.smi = true;
        }
        std::mem::take(&mut self.smi)
    }

    pub fn take_endpoint_violations(&mut self) -> Vec<femu_pci::EndpointViolation> {
        self.fabric.take_violations()
    }

    pub fn warm_reset(&mut self, from_cf9: bool) {
        let global = from_cf9 && self.pmc.global_reset_requested();

        self.lpc.reset();
        self.p2sb.reset();
        self.pmc.warm_reset(global);
        self.smbus_cfg.reset();
        self.smbus.reset();
        self.spi.reset_registers();
        self.spi_cfg.reset();
        self.pmio.reset();
        self.tco.reset();
        self.apm.reset();
        self.smi = false;
        self.config_address.reset();

        self.fabric.reset_endpoints();
        for line in self.endpoint_irqs.values() {
            line.set(false);
            let _ = line.take_edge();
        }
        for irq in &self.irqs {
            irq.set(false);
            let _ = irq.take_edge();
        }
        self.sci_line.set(false);
        let _ = self.sci_line.take_edge();

        self.pic.reset();
        self.pit.reset();
        self.ioapic.reset();
        self.hpet.reset();
        self.post_code.reset();
        self.debug_port_86.reset();
        self.txt_space.reset();
        self.ports.reset();
        if let Some(kbc) = &self.kbc_reset {
            kbc.borrow_mut().reset();
        }
        if let Some(router) = &mut self.dynamic_ports {
            router.reset();
        }
        self.ec_error = None;

        self.pcr.reset();
        self.seed_pcr_defaults();
        self.pwrm.warm_reset(global);
    }
}

/// Integrated PCH PCI interrupt routing (`coreboot/src/soc/intel/skylake/include/soc/irq.h`
/// and `fstart/crates/driver-intel/src/sunrise_point/irq.rs`).
fn pch_gsi(bdf: Bdf) -> Option<u8> {
    if bdf.bus != 0 {
        return None;
    }
    match (bdf.device, bdf.function) {
        (0x02, 0) | (0x14, 0) | (0x16, 0) | (0x17, 0) | (0x1f, 3) | (0x1f, 4) | (0x1f, 6) => {
            Some(16)
        }
        (0x14, 2) | (0x16, 2) => Some(18),
        (0x16, 1) => Some(17),
        (0x16, 3) => Some(19),
        (0x1c, f) if f < 8 => Some(16 + (f & 3)),
        (0x1d, f) if f < 4 => Some(16 + (f & 3)),
        _ => None,
    }
}

/// Returns true when `bdf` is hidden by `ST_PG_FDIS_PMC_1` or `NST_PG_FDIS_1`.
fn is_func_disabled(fdis1: u32, nst: u32, bdf: Bdf) -> bool {
    if bdf == GBE {
        return fdis1 & FDIS_PMC1_GBE != 0;
    }
    if bdf == SATA {
        return nst & NST_FDIS1_SATA != 0;
    }
    if bdf == HDA {
        return nst & NST_FDIS1_ADSP != 0;
    }
    if bdf.bus == 0 && bdf.device == 0x1c && bdf.function < 8 {
        return nst & (1 << (2 + u32::from(bdf.function))) != 0;
    }
    if bdf.bus == 0 && bdf.device == 0x1d && bdf.function < 4 {
        return nst & (1 << (10 + u32::from(bdf.function))) != 0;
    }
    false
}
