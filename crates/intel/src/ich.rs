//! Shared Intel ICH7/ICH8 southbridge, 6-series PCH, and legacy PC peripherals.
//!
//! Northbridge chipsets (`i945`, `gm965`, `sandybridge`) compose
//! [`IchSouthbridge`] with their own host bridge and MCHBAR decoders.

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use femu_bus::{
    AddressMap, Clock, Device, DmaTranslator, Hit, Latch, Line, Memory, Ram, Refused, Reg,
    Translated, Width,
};
use femu_pc::Access;
use femu_pc::ata::{self, AtaChannel};
use femu_pc::cmos::Cmos;
use femu_pc::ec::AcpiEc;
use femu_pc::hpet::Hpet;
use femu_pc::i8042::I8042;
use femu_pc::ioapic::IoApic;
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pci::{
    Bdf, CMD_BUS_MASTER, ConfigAddress, Function, Header, Identity, PciDma, PciEndpoint, Route,
};
use femu_spi::SpiViolation;
use femu_spi::intel::{IntelSpiConfig, IntelSpiController};
use tock_registers::register_bitfields;

use crate::ehci::Ehci;
use crate::gma950::{self, Gma950};
use crate::hda::Hda;
use crate::i801::Smbus;
use crate::iobp::CptIobp;
use crate::spi::{Ich7Spi, Ich8Spi, SpiFlash};

register_bitfields![u8,
    /// Host bridge offset 9Dh (8-bit): System Management RAM Control.
    pub SMRAMC [
        /// Compatible SMRAM base segment (fixed to 010b = A0000h..BFFFFh).
        C_BASE_SEG OFFSET(0) NUMBITS(3) [
            Legacy = 0b010
        ],
        /// Global SMRAM enable.
        G_SMRAME OFFSET(3) NUMBITS(1) [],
        /// Locks SMRAMC and ESMRAMC until reset and clears D_OPEN.
        D_LCK OFFSET(4) NUMBITS(1) [],
        /// Closes SMRAM to data accesses.
        D_CLS OFFSET(5) NUMBITS(1) [],
        /// Opens SMRAM to non-SMM accesses while unlocked.
        D_OPEN OFFSET(6) NUMBITS(1) []
    ],
    /// Host bridge offset 9Eh (8-bit): Extended System Management RAM Control.
    pub ESMRAMC [
        /// TSEG enable.
        T_EN OFFSET(0) NUMBITS(1) [],
        /// TSEG size below TOLUD (or below IGD stolen memory).
        TSEG_SZ OFFSET(1) NUMBITS(2) [
            OneMiB = 0,
            TwoMiB = 1,
            EightMiB = 2,
            Reserved = 3
        ],
        /// SMM space error status (write-1-to-clear).
        E_SMERR OFFSET(6) NUMBITS(1) [],
        /// High SMRAM enable (FEDA0000h..FEDBFFFFh).
        H_SMRAME OFFSET(7) NUMBITS(1) []
    ]
];

pub const HOST_BRIDGE: Bdf = Bdf::new(0, 0, 0);
pub const PEG: Bdf = Bdf::new(0, 1, 0);
pub const IGD: Bdf = Bdf::new(0, 2, 0);
pub const HDA: Bdf = Bdf::new(0, 0x1b, 0);
pub const PCI_BRIDGE: Bdf = Bdf::new(0, 0x1e, 0);
pub const LPC: Bdf = Bdf::new(0, 0x1f, 0);
pub const SATA: Bdf = Bdf::new(0, 0x1f, 2);
pub const SMBUS: Bdf = Bdf::new(0, 0x1f, 3);
/// Wellsburg's second AHCI controller.
pub const SSATA: Bdf = Bdf::new(0, 0x11, 4);
pub const XHCI: Bdf = Bdf::new(0, 0x14, 0);

pub const GIB4: u64 = 1 << 32;
pub const MIB: usize = 1024 * 1024;
pub(crate) const MIB_U64: u64 = 1024 * 1024;
/// The top of the flash is also decoded just below 1 MiB.
const LEGACY_FLASH: u64 = 0x2_0000;
const GM965_GTTMMADR_LEN: u64 = MIB_U64;
const GM965_GTTMMADR_MASK: u32 = !0xf_ffff;
const I945_GTTMMADR_MASK: u32 = !0x7_ffff;

register_bitfields![u64,
    /// Host bridge PCIEXBAR enable and window size encoding.
    pub PCIEXBAR [
        EN OFFSET(0) NUMBITS(1) [],
        LENGTH OFFSET(1) NUMBITS(2) [
            Mib256 = 0,
            Mib128 = 1,
            Mib64 = 2,
            Reserved = 3
        ]
    ],
    /// Byte offset inside an ECAM window decomposed into BDF and register.
    ECAM_OFFSET [
        REG OFFSET(0) NUMBITS(12) [],
        FUNC OFFSET(12) NUMBITS(3) [],
        DEV OFFSET(15) NUMBITS(5) [],
        BUS OFFSET(20) NUMBITS(8) []
    ]
];

/// Decodes an ECAM memory access against a host bridge `PCIEXBAR` register.
///
/// `addr_mask` selects the platform's supported physical base bits (e.g.
/// `0xf000_0000` on 945GM, `0x000f_ffff_f000_0000` on GM965).
pub(crate) fn decode_pciexbar(addr: u64, pciexbar: u64, addr_mask: u64) -> Option<(Bdf, u64)> {
    if !PCIEXBAR::EN.is_set(pciexbar) {
        return None;
    }
    let size = match PCIEXBAR::LENGTH.read_as_enum(pciexbar) {
        Some(PCIEXBAR::LENGTH::Value::Mib256) => 256 * MIB_U64,
        Some(PCIEXBAR::LENGTH::Value::Mib128) => 128 * MIB_U64,
        Some(PCIEXBAR::LENGTH::Value::Mib64) => 64 * MIB_U64,
        Some(PCIEXBAR::LENGTH::Value::Reserved) | None => return None,
    };
    let base = pciexbar & !(size - 1) & addr_mask;
    within(addr, base, size).map(decode_ecam)
}

/// The function and register at `offset` in an ECAM window.
pub(crate) fn decode_ecam(offset: u64) -> (Bdf, u64) {
    let bdf = Bdf::new(
        ECAM_OFFSET::BUS.read(offset) as u8,
        ECAM_OFFSET::DEV.read(offset) as u8,
        ECAM_OFFSET::FUNC.read(offset) as u8,
    );
    (bdf, ECAM_OFFSET::REG.read(offset))
}

/// The offset of `addr` in a window of `len` bytes at `base`.
pub fn within(addr: u64, base: u64, len: u64) -> Option<u64> {
    addr.checked_sub(base).filter(|offset| *offset < len)
}

/// Where the DMA of each requester reaches main memory: an IOMMU in front
/// of the host bridge.
pub(crate) trait RequesterDma {
    /// Where `iova` is for `requester`, or how it is refused there.
    fn translate(
        &self,
        requester: Bdf,
        memory: &dyn Memory,
        iova: u64,
        write: bool,
    ) -> Result<u64, Refused>;
}

/// One requester's view of a [`RequesterDma`].
struct ForRequester<'a> {
    dma: &'a dyn RequesterDma,
    requester: Bdf,
    /// How the last refused page was refused.
    refused: Cell<Refused>,
}

impl<'a> ForRequester<'a> {
    fn new(dma: &'a dyn RequesterDma, requester: Bdf) -> Self {
        Self {
            dma,
            requester,
            refused: Cell::new(Refused::Untranslated { addr: 0, len: 0 }),
        }
    }
}

impl DmaTranslator for ForRequester<'_> {
    fn translate(&self, memory: &dyn Memory, iova: u64, write: bool) -> Option<u64> {
        self.dma
            .translate(self.requester, memory, iova, write)
            .inspect_err(|&refused| self.refused.set(refused))
            .ok()
    }

    fn refused(&self, addr: u64, len: usize) -> Refused {
        match self.refused.get() {
            Refused::Untranslated { .. } => Refused::Untranslated { addr, len },
            Refused::NotMemory { .. } => Refused::NotMemory { addr, len },
        }
    }
}

/// The vector of an I/O APIC redirection entry that nothing remaps.
fn raw_vector(_: &Ram, rte: u64) -> Option<u8> {
    Some(rte as u8)
}

/// The southbridge generation: decides register layouts that moved between
/// otherwise compatible parts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IchGeneration {
    /// ICH7 (82801GBM): ICH7 SPI at RCBA+0x3020, UHCI/EHCI at function 0..3/7.
    Ich7,
    /// ICH8 (82801HBM): ICH8 SPI at RCBA+0x3020.
    Ich8,
    /// 6-series PCH (Cougar Point) and C610 (Wellsburg): ICH9-style SPI at
    /// RCBA+0x3800, 128-byte GPIO block, EHCI-only USB at function 0 of
    /// devices 1Ah and 1Dh.
    Pch6,
}

impl IchGeneration {
    /// The function number of the EHCI controllers in devices 1Ah and 1Dh.
    pub const fn ehci_function(self) -> u8 {
        match self {
            Self::Pch6 => 0,
            Self::Ich7 | Self::Ich8 => 7,
        }
    }

    /// Bytes decoded at GPIOBASE.
    pub const fn gpio_len(self) -> u64 {
        match self {
            Self::Pch6 => 0x80,
            Self::Ich7 | Self::Ich8 => 0x40,
        }
    }
}

/// Backed Up Control (RCBA + 0x3414).
const BUC: u64 = 0x3414;

/// Which ICH SPI register layout is wired into RCBA.
pub enum IchSpi {
    Ich7(Box<Ich7Spi>),
    Ich8(Box<Ich8Spi>),
    /// PCH6 (Cougar Point / ICH9-compatible layout at RCBA+0x3800) backed by `femu-spi`.
    Pch(Box<IntelSpiController>),
}

impl IchSpi {
    /// The SPI host controller's offset in RCBA on ICH9 and later.
    pub const PCH_RCBA_OFFSET: u64 = 0x3800;
    /// PCH SPIBAR window length (`0x000..0x200`).
    pub const PCH_LEN: u64 = 0x200;

    pub fn rcba_window(&self) -> (u64, u64) {
        match self {
            Self::Ich7(_) => (Ich7Spi::RCBA_OFFSET, Ich7Spi::LEN),
            Self::Ich8(_) => (Ich8Spi::RCBA_OFFSET, Ich8Spi::LEN),
            Self::Pch(_) => (Self::PCH_RCBA_OFFSET, Self::PCH_LEN),
        }
    }
    pub fn reset_registers(&mut self) {
        match self {
            Self::Ich7(spi) => spi.reset_registers(),
            Self::Ich8(spi) => spi.reset_registers(),
            Self::Pch(spi) => spi.reset_registers(),
        }
    }
}

impl IchSouthbridge {
    /// What firmware did wrong with the SPI controller or its flash.
    pub fn take_spi_violations(&self) -> Vec<SpiViolation> {
        match &self.spi {
            IchSpi::Ich7(_) | IchSpi::Ich8(_) => self.flash.nor().take_violations(),
            IchSpi::Pch(spi) => spi.take_violations(),
        }
    }
}

impl Device for IchSpi {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        match self {
            Self::Ich7(spi) => spi.read(offset, width),
            Self::Ich8(spi) => spi.read(offset, width),
            Self::Pch(spi) => spi.read(offset, width),
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match self {
            Self::Ich7(spi) => spi.write(offset, width, value),
            Self::Ich8(spi) => spi.write(offset, width, value),
            Self::Pch(spi) => spi.write(offset, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match self {
            Self::Ich7(spi) => spi.name(offset),
            Self::Ich8(spi) => spi.name(offset),
            Self::Pch(spi) => spi.name(offset),
        }
    }
}

/// LPC bridge, device 31 function 0.
#[derive(Device)]
pub struct Lpc {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    /// Bit 0 reads as one: the block is in I/O space.
    #[reg(0x40, mask = 0xff80, reset = 1)]
    pub pmbase: Reg<u32>,
    #[reg(0x44)]
    pub acpi_cntl: Reg<u8>,
    #[reg(0x48, mask = 0xffc0, reset = 1)]
    pub gpiobase: Reg<u32>,
    #[reg(0x4c)]
    pub gpio_cntl: Reg<u8>,
    #[block(0x50, len = 0x10)]
    pub specific_50: Latch<0x10>,
    /// PIRQA..PIRQD routing control (bit 7 = disabled, bits 3:0 = 8259 IRQ).
    #[reg(0x60, mask = 0x8f, reset = 0x80)]
    pub pirq_abcd: [Reg<u8>; 4],
    #[block(0x64, len = 4)]
    pub specific_64: Latch<4>,
    /// PIRQE..PIRQH routing control (bit 7 = disabled, bits 3:0 = 8259 IRQ).
    #[reg(0x68, mask = 0x8f, reset = 0x80)]
    pub pirq_efgh: [Reg<u8>; 4],
    /// IBDF: the requester ID the I/O APIC sends its interrupts with.
    #[reg(0x6c, reset = 0x00f8)]
    pub ibdf: Reg<u16>,
    #[block(0x6e, len = 0x6e)]
    pub specific_6e: Latch<0x6e>,
    #[reg(0xdc, read = Self::read_bios_control, write = Self::bios_control_written)]
    bios_control: Reg<u8>,
    #[block(0xdd, len = 0x13)]
    specific_dd: Latch<0x13>,
    pch_spi: Option<IntelSpiController>,
    #[reg(0xf0)]
    pub rcba: Reg<u32>,
}

impl Lpc {
    fn read_bios_control(&mut self) -> u8 {
        self.pch_spi
            .as_ref()
            .map_or_else(|| self.bios_control.get(), IntelSpiController::bios_cntl)
    }

    fn bios_control_written(&mut self, _old: u8) {
        if let Some(spi) = &self.pch_spi {
            // PCH6 enforces BIOSWE and the sticky locks in the SPI controller.
            spi.pci_write(LPC, 0xdc, Width::B1, self.bios_control.get().into());
        }
    }
}

/// The power management I/O block at PMBASE.
#[derive(Device)]
pub struct PowerManagement {
    /// PM1 status (write-1-to-clear).
    #[reg(0x00, mask = 0, w1c = 0xffff)]
    pub pm1_sts: Reg<u16>,
    #[block(0x02, len = 0x06)]
    pub low: Latch<0x06>,
    /// 24-bit 3.579545 MHz ACPI power management timer (PM1_TMR).
    #[reg(0x08, ro, read = Self::read_pm_timer)]
    pub pm1_tmr: Reg<u32>,
    #[block(0x0c, len = 0x1c)]
    pub mid: Latch<0x1c>,
    /// GPE0 status (write-1-to-clear).
    #[reg(0x28, mask = 0, w1c = 0xffff_ffff)]
    pub gpe0_sts: Reg<u32>,
    #[block(0x2c, len = 0x04)]
    pub gpe0_en: Latch<0x04>,
    /// Bit 0 enables SMIs at all; bit 5 enables the one the APM control
    /// port raises.
    #[reg(0x30)]
    pub smi_en: Reg<u32>,
    #[reg(0x34, mask = 0, w1c = 0xffff_ffff)]
    pub smi_sts: Reg<u32>,
    #[reg(0x38)]
    pub alt_gp_smi_en: Reg<u16>,
    /// Alternate GPI SMI status (write-1-to-clear).
    #[reg(0x3a, mask = 0, w1c = 0xffff)]
    pub alt_gp_smi_sts: Reg<u16>,
    #[block(0x3c, len = 0x08)]
    pub mid_hi: Latch<0x08>,
    /// Device activity status (write-1-to-clear).
    #[reg(0x44, mask = 0, w1c = 0xffff)]
    pub devact_sts: Reg<u16>,
    #[block(0x46, len = 0x3a)]
    pub high: Latch<0x3a>,

    clock: Clock,
}

impl PowerManagement {
    pub fn new(clock: Clock) -> Self {
        Self {
            pm1_sts: Reg::default(),
            low: Latch::default(),
            pm1_tmr: Reg::default(),
            mid: Latch::default(),
            gpe0_sts: Reg::default(),
            gpe0_en: Latch::default(),
            smi_en: Reg::default(),
            smi_sts: Reg::default(),
            alt_gp_smi_en: Reg::default(),
            alt_gp_smi_sts: Reg::default(),
            mid_hi: Latch::default(),
            devact_sts: Reg::default(),
            high: Latch::default(),
            clock,
        }
    }

    fn read_pm_timer(&mut self) -> u32 {
        // 3.579545 MHz = 3_579_545 ticks per 1_000_000_000 ns, 24-bit wrap.
        let ticks = u128::from(self.clock.now()) * 3_579_545 / 1_000_000_000;
        (ticks as u32) & 0x00ff_ffff
    }
}

/// The APM control and status ports, B2h and B3h. Writing the control port
/// is how software asks for an SMI.
#[derive(Device, Default)]
pub struct Apm {
    #[reg(0, write = Self::control_written)]
    pub control: Reg<u8>,
    #[reg(1)]
    pub status: Reg<u8>,

    pub written: bool,
}

impl Apm {
    fn control_written(&mut self, _old: u8) {
        self.written = true;
    }
}

/// A function that is not there: configuration reads return all ones.
pub struct Absent;

impl Device for Absent {
    fn read(&mut self, _offset: u64, width: Width) -> u64 {
        width.mask()
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}
}

/// Minimal legacy VGA I/O register block (`0x3c0..0x3df`).
///
/// Latches CRTC (`0x3d4`/`0x3d5`), Sequencer (`0x3c4`/`0x3c5`), and Graphics
/// Controller (`0x3ce`/`0x3cf`) indexed registers, and toggles the vertical
/// retrace bit on Input Status 1 (`0x3da`) so VBIOS and POST video probes
/// detect a live VGA adapter without spinning on retrace.
pub struct VgaIo {
    crtc_idx: u8,
    crtc: [u8; 256],
    seq_idx: u8,
    seq: [u8; 256],
    gc_idx: u8,
    gc: [u8; 256],
    misc: u8,
    retrace: bool,
}

impl Default for VgaIo {
    fn default() -> Self {
        Self {
            crtc_idx: 0,
            crtc: [0; 256],
            seq_idx: 0,
            seq: [0; 256],
            gc_idx: 0,
            gc: [0; 256],
            misc: 0,
            retrace: false,
        }
    }
}

impl Device for VgaIo {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let port = 0x3c0 + offset;
        let val = match port {
            0x3c4 => self.seq_idx,
            0x3c5 => self.seq[usize::from(self.seq_idx)],
            0x3cc => self.misc,
            0x3ce => self.gc_idx,
            0x3cf => self.gc[usize::from(self.gc_idx)],
            0x3d4 => self.crtc_idx,
            0x3d5 => self.crtc[usize::from(self.crtc_idx)],
            0x3da => {
                self.retrace = !self.retrace;
                if self.retrace { 0x09 } else { 0x00 }
            }
            _ => 0,
        };
        u64::from(val)
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let port = 0x3c0 + offset;
        let b = value as u8;
        match port {
            0x3c2 => self.misc = b,
            0x3c4 => self.seq_idx = b,
            0x3c5 => self.seq[usize::from(self.seq_idx)] = b,
            0x3ce => self.gc_idx = b,
            0x3cf => self.gc[usize::from(self.gc_idx)] = b,
            0x3d4 => self.crtc_idx = b,
            0x3d5 => self.crtc[usize::from(self.crtc_idx)] = b,
            _ => {}
        }
    }

    fn reset(&mut self) {
        *self = Self::default();
    }
}

/// Bus Master IDE (BMIDE) 16-byte I/O block (`BAR4` of `00:1f.2`).
///
/// Primary status (offset `0x02`) and secondary status (offset `0x0a`) use
/// write-1-to-clear on bits 2:1 (interrupt and DMA error).
#[derive(Default)]
struct Bmide {
    regs: [u8; 16],
}

impl Bmide {
    fn set_interrupt(&mut self, secondary: bool) {
        self.regs[if secondary { 0x0a } else { 0x02 }] |= 0x04;
    }
}

impl Device for Bmide {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut bytes = [0u8; 8];
        for (i, slot) in bytes[..width.bytes() as usize].iter_mut().enumerate() {
            if let Some(&b) = self.regs.get(offset as usize + i) {
                *slot = b;
            }
        }
        u64::from_le_bytes(bytes)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let raw = value.to_le_bytes();
        for (i, &b) in raw[..width.bytes() as usize].iter().enumerate() {
            let idx = offset as usize + i;
            if let Some(slot) = self.regs.get_mut(idx) {
                if idx == 0x02 || idx == 0x0a {
                    let cleared = *slot & !(b & 0x06);
                    *slot = (cleared & 0x07) | (b & 0x60);
                } else {
                    *slot = b;
                }
            }
        }
    }

    fn reset(&mut self) {
        self.regs = [0; 16];
    }
}

/// ICH/PCH GPIO I/O space (`0x80` bytes at `GPIOBASE`).
///
/// For pins configured as inputs in `GP_IO_SEL` (`+0x04`, reset all-inputs),
/// reads of `GP_LVL` (`+0x0c`) return the board-strapped external pin level
/// rather than the software output latch.
pub struct IchGpio {
    regs: Latch<0x80>,
    lvl_strap: u32,
    lvl2_strap: u32,
}

impl Default for IchGpio {
    fn default() -> Self {
        let mut gpio = Self {
            regs: Latch::default(),
            lvl_strap: 0,
            lvl2_strap: 0,
        };
        gpio.reset();
        gpio
    }
}

impl IchGpio {
    pub fn set_lvl_strap(&mut self, value: u32) {
        self.lvl_strap = value;
    }

    pub fn set_lvl2_strap(&mut self, value: u32) {
        self.lvl2_strap = value;
    }

    /// Whether a register holds the byte at `offset`. The rest of the block
    /// is decoded but reserved: it reads 0 and drops writes. On a PCH with
    /// GPIOBASE at 480h that includes the ELCR ports at 4D0h, which the block
    /// hides (seen on an X220).
    const fn has_register(offset: u64) -> bool {
        matches!(
            offset,
            0x00..=0x07 | 0x0c..=0x0f | 0x18..=0x3b | 0x40..=0x4b | 0x60..=0x6b
        )
    }

    fn effective_lvl(&mut self, io_sel_off: u64, lvl_off: u64, strap: u32) -> u32 {
        let io_sel = self.regs.read(io_sel_off, Width::B4) as u32;
        let out_latch = self.regs.read(lvl_off, Width::B4) as u32;
        (out_latch & !io_sel) | (strap & io_sel)
    }
}

impl Device for IchGpio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let len = width.bytes();
        let bank = [
            (0x04u64, 0x0cu64, self.lvl_strap),
            (0x34, 0x38, self.lvl2_strap),
        ]
        .into_iter()
        .find(|&(_, lvl_off, _)| offset < lvl_off + 4 && offset + len > lvl_off);
        if let Some((io_sel_off, lvl_off, strap)) = bank {
            let lvl = self.effective_lvl(io_sel_off, lvl_off, strap).to_le_bytes();
            let mut val = 0u64;
            for i in 0..len {
                let addr = offset + i;
                let byte = if (lvl_off..lvl_off + 4).contains(&addr) {
                    lvl[(addr - lvl_off) as usize]
                } else {
                    self.regs.read(addr, Width::B1) as u8
                };
                val |= u64::from(byte) << (i * 8);
            }
            return val;
        }
        self.regs.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        for i in 0..width.bytes() {
            if Self::has_register(offset + i) {
                self.regs
                    .write(offset + i, Width::B1, value >> (8 * i) & 0xff);
            }
        }
    }

    fn reset(&mut self) {
        self.regs.reset();
        // Model simplification: default GP_IO_SEL / GP_IO_SEL2 to all-inputs so
        // board straps read back before firmware programs direction registers.
        self.regs.write(0x04, Width::B4, 0xffff_ffff);
        self.regs.write(0x34, Width::B4, 0xffff_ffff);
    }
}

/// Where a [`PciEndpoint`] is attached.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum EndpointSlot {
    Root(Bdf),
    /// Behind the PCI-to-PCI bridge, as `(device, function)`.
    Bridge(u8, u8),
}

/// When the endpoints next ask for a tick ([`PciEndpoint::next_tick_ns`]).
#[derive(Debug, Default)]
struct TickSchedule {
    /// The endpoints in the order a tick visits them, and when each is due.
    /// Ticks look at every one, so they go by position, not by slot.
    slots: Vec<EndpointSlot>,
    due: Vec<u64>,
    /// The earliest of them; until then a tick leaves all endpoints alone.
    earliest: u64,
}

impl TickSchedule {
    /// An access reached the endpoint at `slot`: it may have work now.
    fn touch(&mut self, slot: EndpointSlot) {
        if let Some(index) = self.slots.iter().position(|&s| s == slot) {
            self.due[index] = 0;
        }
        self.earliest = 0;
    }

    /// The endpoints changed, or a reset made each of them new.
    fn forget(&mut self) {
        self.slots.clear();
        self.due.clear();
        self.earliest = 0;
    }

    /// When the endpoint at `slot`, the `index`th a tick visits, is due. One
    /// not seen there before is due now, and so are all after it.
    fn due(&mut self, index: usize, slot: EndpointSlot) -> u64 {
        if self.slots.get(index) != Some(&slot) {
            self.slots.truncate(index);
            self.due.truncate(index);
            self.slots.push(slot);
            self.due.push(0);
        }
        self.due[index]
    }
}

/// Common Intel ICH southbridge, PCI bus, RAM/VRAM, and legacy PC peripherals.
pub struct IchSouthbridge {
    pub generation: IchGeneration,
    pub flash: SpiFlash,
    pub spi: IchSpi,
    pub config_address: ConfigAddress,
    pub lpc: Lpc,
    pub functions: BTreeMap<Bdf, Function>,
    /// Rich PCI endpoints (with BAR MMIO windows, DMA, and strict validation).
    pub pci_endpoints: BTreeMap<Bdf, Box<dyn PciEndpoint>>,
    /// Per-endpoint interrupt lines routed dynamically through RCBA `DxxIP`/`DxxIR`.
    endpoint_irqs: BTreeMap<Bdf, (Line, Option<usize>)>,
    /// Set when any of `endpoint_irqs` changes level.
    endpoint_irq_changed: Rc<Cell<bool>>,
    /// Whether one of `endpoint_irqs` was high or rose at the last look.
    endpoint_irqs_active: bool,
    /// When the endpoints next ask for a tick. Attach endpoints with
    /// [`attach_pci_endpoint`](Self::attach_pci_endpoint) or
    /// [`attach_endpoint_behind_pci_bridge`](Self::attach_endpoint_behind_pci_bridge),
    /// which tell it.
    endpoint_ticks: TickSchedule,
    clock: Clock,
    /// Devices attached behind the ICH PCI-to-PCI bridge (`00:1e.0`), keyed by `(dev, func)`.
    pci_bridge_children: BTreeMap<(u8, u8), Function>,
    /// Rich [`PciEndpoint`] devices attached behind the ICH PCI-to-PCI bridge (`00:1e.0`).
    pub pci_bridge_endpoints: BTreeMap<(u8, u8), Box<dyn PciEndpoint>>,
    pub absent: Absent,
    pub ram: Ram,
    /// Legacy VGA video memory (A0000h..C0000h) when not claimed by SMRAM.
    pub vram: Ram,
    pub pic: Pic,
    irqs: [Line; 16],
    pub pit: Pit,
    pub cmos: Cmos,
    pub i8042: I8042,
    pub ata_primary: AtaChannel,
    pub ata_secondary: AtaChannel,
    ata_primary_irq: Line,
    ata_secondary_irq: Line,
    bmide: Bmide,
    pub ec: AcpiEc,
    pub ioapic: IoApic,
    pub rcba: Latch<0x4000>,
    /// Cougar Point IOBP at RCBA + 2330h (PCH6 only).
    pub iobp: CptIobp,
    pub power_management: PowerManagement,
    pub apm: Apm,
    smi: bool,
    /// GPIO registers at GPIOBASE (64 bytes on ICH, 128 on the PCH).
    pub gpio: IchGpio,
    pub smbus: Smbus,
    pub gma: Gma950,
    pub vga_io: VgaIo,
    pub hda: Hda,
    pub ehci_1a: Ehci,
    pub ehci_1d: Ehci,
    /// Devices at fixed I/O ports.
    pub ports: AddressMap,
    /// Board-specific MMIO devices (e.g. ThinkPad LPC security EEPROM).
    pub mmio: AddressMap,
}

/// Returns whether `PAM0..PAM6` permit a DRAM read or write at `addr`.
/// Returns `false` for the legacy VGA/SMRAM aperture (`0xa_0000..0xc_0000`).
pub(crate) fn pam_allows(addr: u64, write: bool, pam: &[u8; 7]) -> bool {
    let attribute = match addr {
        0xa_0000..0xc_0000 => return false,
        0xf_0000..0x10_0000 => pam[0] >> 4,
        0xc_0000..0xf_0000 => {
            let segment = (addr - 0xc_0000) >> 14;
            pam[1 + segment as usize / 2] >> (segment % 2 * 4)
        }
        _ => return true,
    };
    attribute & if write { 2 } else { 1 } != 0
}

impl IchSouthbridge {
    pub fn new(
        flash: Vec<u8>,
        lpc: Identity,
        functions: impl IntoIterator<Item = (Bdf, Identity)>,
        generation: IchGeneration,
        clock: Clock,
    ) -> Self {
        let interrupts: [Line; 16] = std::array::from_fn(|_| Line::new());
        let irqs = interrupts.clone();
        let ata_primary_irq = Line::new();
        let ata_secondary_irq = Line::new();
        let jedec_id = SpiFlash::default_jedec_id(flash.len());
        let flash = SpiFlash::new(flash, jedec_id);
        flash.nor().set_clock(clock.clone());
        let spi = match generation {
            IchGeneration::Ich7 => IchSpi::Ich7(Box::new(Ich7Spi::new(flash.clone()))),
            IchGeneration::Ich8 => IchSpi::Ich8(Box::new(Ich8Spi::new(flash.clone()))),
            IchGeneration::Pch6 => {
                let mut cfg = IntelSpiConfig::ich9();
                cfg.cycle_delay_ns = 0;
                IchSpi::Pch(Box::new(IntelSpiController::new(
                    cfg,
                    flash.nor().clone(),
                    clock.clone(),
                )))
            }
        };
        let mut sb = Self {
            generation,
            flash,
            config_address: ConfigAddress::default(),
            lpc: Lpc {
                header: Header::new(lpc),
                pmbase: Reg::default(),
                acpi_cntl: Reg::default(),
                gpiobase: Reg::default(),
                gpio_cntl: Reg::default(),
                specific_50: Latch::default(),
                pirq_abcd: Default::default(),
                specific_64: Latch::default(),
                pirq_efgh: Default::default(),
                ibdf: Reg::default(),
                specific_6e: Latch::default(),
                bios_control: Reg::default(),
                specific_dd: Latch::default(),
                pch_spi: match &spi {
                    IchSpi::Pch(controller) => Some(controller.as_ref().clone()),
                    IchSpi::Ich7(_) | IchSpi::Ich8(_) => None,
                },
                rcba: Reg::default(),
            },
            spi,
            functions: functions
                .into_iter()
                .map(|(bdf, identity)| (bdf, Function::new(identity)))
                .collect(),
            pci_endpoints: BTreeMap::new(),
            endpoint_irqs: BTreeMap::new(),
            endpoint_irq_changed: Rc::default(),
            endpoint_irqs_active: false,
            endpoint_ticks: TickSchedule::default(),
            clock: clock.clone(),
            pci_bridge_children: BTreeMap::new(),
            pci_bridge_endpoints: BTreeMap::new(),
            absent: Absent,
            ram: Ram::new(0),
            vram: Ram::new(0x2_0000),
            pit: Pit::new(clock.clone(), interrupts[0].clone()),
            i8042: I8042::new(interrupts[1].clone()),
            ata_primary: AtaChannel::new(ata_primary_irq.clone()),
            ata_secondary: AtaChannel::new(ata_secondary_irq.clone()),
            ata_primary_irq,
            ata_secondary_irq,
            bmide: Bmide::default(),
            // C610 §12.5.11 / ICH: ELCR2 bits 5 (IRQ13) and 0 (IRQ8) are reserved edge-triggered.
            pic: Pic::with_elcr2_mask(interrupts, 0xde),
            irqs,
            cmos: Cmos::new(clock.clone()),
            ec: AcpiEc::default(),
            ioapic: match generation {
                IchGeneration::Pch6 => IoApic::default().with_extended_destination(),
                IchGeneration::Ich7 | IchGeneration::Ich8 => IoApic::default(),
            },
            rcba: Latch::default(),
            iobp: CptIobp::default(),
            power_management: PowerManagement::new(clock),
            apm: Apm::default(),
            smi: false,
            gpio: IchGpio::default(),
            smbus: Smbus::default(),
            gma: Gma950::default(),
            vga_io: VgaIo::default(),
            hda: Hda::default(),
            ehci_1a: Ehci::new(4, 2),
            ehci_1d: Ehci::new(6, 3),
            ports: AddressMap::new(),
            mmio: AddressMap::new(),
        };
        sb.lpc.reset();
        sb.configure_standard_bars();
        sb.init_rcba_straps();
        sb
    }

    /// Configures board-strapped external pin levels for `GP_LVL` (`GPIOBASE + 0x0c`).
    pub fn set_gpio_lvl_strap(&mut self, value: u32) {
        self.gpio.set_lvl_strap(value);
    }

    /// Configures board-strapped external pin levels for `GP_LVL2` (`GPIOBASE + 0x38`).
    pub fn set_gpio_lvl2_strap(&mut self, value: u32) {
        self.gpio.set_lvl2_strap(value);
    }

    fn init_rcba_straps(&mut self) {
        if self.generation == IchGeneration::Pch6 {
            // GCS (RCBA + 0x3410): Boot BIOS Straps (bits 11:10) = 0b11 (SPI).
            self.rcba.write(0x3410, Width::B4, 0x0c00);
        }
    }

    fn configure_standard_bars(&mut self) {
        if let Some(igd) = self.functions.get_mut(&IGD) {
            igd.header.set_mmio_bar(0, 512 * 1024); // MMADR / GTTMMADR
            igd.header.set_io_bar(1, 8); // IOBAR
            igd.header.set_mmio_bar_flags(2, 256 * 1024 * 1024, 0x08); // GMADR (prefetchable)
            igd.header.set_mmio_bar(3, 256 * 1024); // GTTADR
        }
        if let Some(hda) = self.functions.get_mut(&HDA) {
            hda.header.set_mmio_bar(0, 16 * 1024);
        }
        // UHCI (00:1a.0..1, 00:1d.0..3) and EHCI (00:1a.7, 00:1d.7); the
        // PCH has no UHCI and its EHCI controllers are function 0.
        let ehci = self.generation.ehci_function();
        for dev in [0x1a, 0x1d] {
            for func in (0..4).filter(|&func| func != ehci) {
                if let Some(uhci) = self.functions.get_mut(&Bdf::new(0, dev, func)) {
                    uhci.header.set_io_bar(4, 32);
                }
            }
            if let Some(ehci) = self.functions.get_mut(&Bdf::new(0, dev, ehci)) {
                ehci.header.set_mmio_bar(0, 1024);
            }
        }
        if let Some(ide) = self.functions.get_mut(&Bdf::new(0, 0x1f, 1)) {
            ide.header.set_io_bar(0, 8);
            ide.header.set_io_bar(1, 4);
            ide.header.set_io_bar(2, 8);
            ide.header.set_io_bar(3, 4);
            ide.header.set_io_bar(4, 16);
        }
        if let Some(smbus) = self.functions.get_mut(&SMBUS) {
            if self.generation == IchGeneration::Pch6 {
                smbus.header.set_mmio64_bar(0, 256, false);
            }
            smbus.header.set_io_bar(4, 32);
        }
        if let Some(sata) = self.functions.get_mut(&SATA) {
            sata.header.set_io_bar(0, 8);
            sata.header.set_io_bar(1, 4);
            sata.header.set_io_bar(2, 8);
            sata.header.set_io_bar(3, 4);
            sata.header.set_io_bar(4, 16);
            sata.header.set_mmio_bar(5, 2048); // ABAR (AHCI)
            sata.header.interrupt_pin.set(2); // INTB#
        }
    }

    /// Attaches a PCI function behind the ICH PCI-to-PCI bridge (`00:1e.0`).
    pub fn attach_behind_pci_bridge(&mut self, device: u8, function: u8, identity: Identity) {
        self.pci_bridge_children
            .insert((device, function), Function::new(identity));
    }

    /// Attaches a rich [`PciEndpoint`] behind the ICH PCI-to-PCI bridge (`00:1e.0`),
    /// replacing any stub [`Function`] at `(device, function)`.
    pub fn attach_endpoint_behind_pci_bridge(
        &mut self,
        device: u8,
        function: u8,
        endpoint: Box<dyn PciEndpoint>,
    ) {
        self.pci_bridge_children.remove(&(device, function));
        self.endpoint_ticks.forget();
        self.pci_bridge_endpoints
            .insert((device, function), endpoint);
    }

    /// Decodes a PCI config access for LPC, southbridge functions, or children
    /// behind `00:1e.0`. Host bridge and PEG are handled by the northbridge first.
    pub fn config_southbridge(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        let label = format!("pci {bdf}");
        if bdf.bus != 0
            && let Some(sec_bus) = self
                .functions
                .get_mut(&PCI_BRIDGE)
                .map(|b| b.header.read(0x19, Width::B1) as u8)
            && sec_bus != 0
            && sec_bus == bdf.bus
        {
            if let Some(ep) = self
                .pci_bridge_endpoints
                .get_mut(&(bdf.device, bdf.function))
            {
                self.endpoint_ticks
                    .touch(EndpointSlot::Bridge(bdf.device, bdf.function));
                return Hit::new(ep.config_mut(), register, label);
            }
            if let Some(child) = self
                .pci_bridge_children
                .get_mut(&(bdf.device, bdf.function))
            {
                return if register < 0x100 {
                    Hit::new(child, register, label)
                } else {
                    Hit::new(&mut self.absent, register, format!("{label} (extended)"))
                };
            }
        }
        if let Some(ep) = self.pci_endpoints.get_mut(&bdf) {
            self.endpoint_ticks.touch(EndpointSlot::Root(bdf));
            return Hit::new(ep.config_mut(), register, label);
        }
        let device: &mut dyn Device = match bdf {
            LPC => &mut self.lpc,
            _ => match self.functions.get_mut(&bdf) {
                Some(function) => {
                    // SATA PCS (0x92): in non-combined IDE mode, primary master/slave map
                    // to P0/P2 and secondary master/slave map to P1/P3 (P4/P5 stay absent).
                    // ICH7 reports P0P..P3P in 8-bit 0x92[7:4]; ICH8 uses 16-bit 0x92..0x93
                    // with P0P..P5P in bits 13:8 (byte 0x93[5:0]).
                    if bdf == SATA && (0x90..=0x93).contains(&register) {
                        let present = u64::from(self.ata_primary.has_drive(0))
                            | u64::from(self.ata_secondary.has_drive(0)) << 1
                            | u64::from(self.ata_primary.has_drive(1)) << 2
                            | u64::from(self.ata_secondary.has_drive(1)) << 3;
                        if self.generation != IchGeneration::Ich7 {
                            let pcs_hi = function.specific.read(0x53, Width::B1) & 0xc0;
                            function.specific.write(0x53, Width::B1, pcs_hi | present);
                        } else {
                            let pcs = function.specific.read(0x52, Width::B1) & 0x0f;
                            function
                                .specific
                                .write(0x52, Width::B1, pcs | (present << 4));
                        }
                    }
                    function
                }
                None => return Hit::new(&mut self.absent, register, format!("{label} (absent)")),
            },
        };
        if register < 0x100 {
            Hit::new(device, register, label)
        } else {
            Hit::new(&mut self.absent, register, format!("{label} (extended)"))
        }
    }

    /// The offset in the flash BIOS region that `addr` decodes to. No register
    /// moves it. One that does has to be in what a chipset answers
    /// [`moved`](femu_pc::Chipset::moved) from.
    pub fn flash_offset(&self, addr: u64) -> Option<u64> {
        let len = self.flash.bios_len() as u64;
        let legacy = len.min(LEGACY_FLASH);
        within(addr, GIB4 - len, len)
            .or_else(|| Some(within(addr, (1 << 20) - legacy, legacy)? + len - legacy))
    }

    /// Where the HPET is. HPTC (RCBA 3404h) enables it with bit 7 and picks
    /// one of four 4 KiB slots with bits 1:0.
    pub(crate) fn hpet_base(&mut self) -> Option<u64> {
        let hptc = self.rcba.read(0x3404, Width::B1);
        (hptc & 0x80 != 0).then_some(Hpet::BASE + ((hptc & 3) << 12))
    }

    /// The HPET register `addr` reaches.
    pub(crate) fn hpet_offset(&mut self, addr: u64) -> Option<u64> {
        within(addr, self.hpet_base()?, Hpet::LEN)
    }

    /// The RAM at `offset`, which `addr` decoded to. `windows` are the bases
    /// of the register blocks smaller than a page that decode before RAM.
    pub(crate) fn ram_hit(
        &mut self,
        addr: u64,
        offset: u64,
        windows: impl IntoIterator<Item = Option<u64>>,
    ) -> Hit<'_> {
        let mut windows = windows.into_iter().flatten();
        let shared = windows.any(|base| base >> 12 == addr >> 12);
        let hit = Hit::new(&mut self.ram, offset, "ram");
        if shared { hit.quiet() } else { hit.ram() }
    }

    /// Backing RAM bytes currently allocated by the memory controller.
    pub fn ram_bytes(&self) -> &[u8] {
        self.ram.bytes().unwrap_or(&[])
    }

    /// Printable lines from the legacy 80x25 VGA text buffer at B8000h.
    pub fn vga_text(&self) -> Vec<String> {
        let Some(vram) = self.vram.bytes() else {
            return Vec::new();
        };
        (0..25)
            .filter_map(|row| {
                let line: String = (0..80)
                    .map(|col| {
                        let ch = vram
                            .get(0x1_8000 + (row * 80 + col) * 2)
                            .copied()
                            .unwrap_or(0);
                        if (0x20..0x7f).contains(&ch) {
                            ch as char
                        } else {
                            ' '
                        }
                    })
                    .collect();
                let trimmed = line.trim_end();
                (!trimmed.is_empty()).then(|| trimmed.to_owned())
            })
            .collect()
    }

    /// The 8259 PIC IRQ a PIRQ line (`0..8`) is routed to, if enabled.
    pub fn pirq_pic_irq(&self, pirq: u8) -> Option<u8> {
        let reg = match pirq {
            0..4 => self.lpc.pirq_abcd[usize::from(pirq)].get(),
            4..8 => self.lpc.pirq_efgh[usize::from(pirq - 4)].get(),
            _ => return None,
        };
        (reg & 0x80 == 0).then_some(reg & 0x0f)
    }

    /// RCBA `(DxxIP, DxxIR)` register offsets for bus-0 ICH/PCH devices.
    fn device_ip_ir_offsets(device: u8) -> Option<(u64, u64)> {
        match device {
            20 => Some((0x3128, 0x3160)), // xHCI (Panther Point / Lynx Point / C610)
            22 => Some((0x3124, 0x315c)), // MEI (Ibex Peak / Cougar Point / Lynx Point / C610)
            25 => Some((0x3118, 0x3150)),
            26 => Some((0x3114, 0x314c)),
            27 => Some((0x3110, 0x3148)),
            28 => Some((0x310c, 0x3146)),
            29 => Some((0x3108, 0x3144)),
            30 => Some((0x3104, 0x3142)),
            31 => Some((0x3100, 0x3140)),
            _ => None,
        }
    }

    fn device_ir_offset(device: u8) -> Option<u64> {
        Self::device_ip_ir_offsets(device).map(|(_, ir)| ir)
    }

    fn has_pci_function(&self, bdf: Bdf) -> bool {
        self.functions.contains_key(&bdf) || self.pci_endpoints.contains_key(&bdf)
    }

    fn pci_header(&self, bdf: Bdf) -> Option<&Header> {
        self.functions
            .get(&bdf)
            .map(|f| &f.header)
            .or_else(|| self.pci_endpoints.get(&bdf).map(|ep| ep.config()))
    }

    /// Resolves the RCBA interrupt route (`DxxIP` -> `DxxIR` -> `PIRQx_ROUT` / GSI)
    /// for any bus-0 PCI function or attached [`PciEndpoint`].
    pub fn route_pci_function(&mut self, bdf: Bdf) -> Option<Route> {
        if bdf.bus != 0 || !self.has_pci_function(bdf) {
            return None;
        }
        if bdf == IGD {
            return Some(Route {
                function: IGD,
                pin: 0,
                pirq: 0,
                gsi: 16,
                pic_irq: self.pirq_pic_irq(0),
            });
        }
        // sSATA has no D17IP/D17IR pair. C610 §15.1.21 marks its pin
        // read-only, and the F06 DSDT routes it to PIRQA..PIRQD (GSI 16..19).
        if bdf == SSATA {
            let pin = self
                .pci_header(bdf)
                .map(|h| u64::from(h.interrupt_pin.get()))
                .and_then(|p| p.checked_sub(1))
                .filter(|&p| p < 4)? as u8;
            return Some(Route {
                function: bdf,
                pin,
                pirq: pin,
                gsi: 16 + pin,
                pic_irq: self.pirq_pic_irq(pin),
            });
        }
        let (ip_off, ir_off) = Self::device_ip_ir_offsets(bdf.device)?;
        let raw_pin = (self.rcba.read(ip_off, Width::B4) >> (4 * u64::from(bdf.function))) & 0x0f;
        let pin = raw_pin.checked_sub(1).filter(|&p| p < 4).or_else(|| {
            self.pci_header(bdf)
                .map(|h| u64::from(h.interrupt_pin.get()))
                .and_then(|p| p.checked_sub(1))
                .filter(|&p| p < 4)
        })?;
        let pirq = ((self.rcba.read(ir_off, Width::B2) >> (4 * pin)) & 7) as u8;
        Some(Route {
            function: bdf,
            pin: pin as u8,
            pirq,
            gsi: 16 + pirq,
            pic_irq: self.pirq_pic_irq(pirq),
        })
    }

    /// Where the interrupt pins of bus-0 functions go (APIC GSI and PIC IRQ),
    /// as the root complex and LPC PIRQ registers are programmed now.
    pub fn interrupt_routes(&mut self) -> Vec<Route> {
        let functions = self.functions.keys().chain(self.pci_endpoints.keys());
        let functions: BTreeSet<Bdf> = functions.copied().collect();
        functions
            .into_iter()
            .filter(|bdf| {
                // Leave out the pins that firmware has not programmed.
                Self::device_ip_ir_offsets(bdf.device).is_none_or(|(ip, _)| {
                    let pins = self.rcba.read(ip, Width::B4);
                    (1..=4).contains(&(pins >> (4 * u64::from(bdf.function)) & 0xf))
                })
            })
            .collect::<Vec<_>>()
            .into_iter()
            .filter_map(|bdf| self.route_pci_function(bdf))
            .collect()
    }

    pub fn route_behind_bridge(
        &mut self,
        bridge: Bdf,
        child_bus: u8,
        child_device: u8,
        child_pin: u8,
    ) -> Option<Route> {
        if bridge.bus != 0 || child_pin >= 4 || !self.functions.contains_key(&bridge) {
            return None;
        }
        let ir = Self::device_ir_offset(bridge.device)?;
        let pirqs = self.rcba.read(ir, Width::B2);
        let swizzled = if bridge.device == 28 {
            Route::swizzle(Route::swizzle(child_pin, child_device), bridge.function)
        } else {
            Route::swizzle(child_pin, child_device)
        };
        let pirq = (pirqs >> (4 * swizzled) & 7) as u8;
        Some(Route {
            function: Bdf::new(child_bus, child_device, 0),
            pin: child_pin,
            pirq,
            gsi: 16 + pirq,
            pic_irq: self.pirq_pic_irq(pirq),
        })
    }

    /// Reads the IGD stolen memory base (`BSM`, 00:02.0 offset 5Ch) if present.
    pub fn igd_bsm(&mut self) -> u64 {
        self.functions
            .get_mut(&IGD)
            .map(|igd| igd.specific.read(0x1c, Width::B4) & 0xfff0_0000)
            .unwrap_or(0)
    }
}

/// Where the DRAM below 4 GiB is, by the registers of the host bridge.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct LowDram {
    /// Its end, no further than what is installed.
    pub top: u64,
    pub tseg: Option<(u64, u64)>,
    pub smramc: u8,
    pub pam: [u8; 7],
}

impl LowDram {
    pub fn reaches(&self, addr: u64, access: Access) -> bool {
        if addr >= self.top {
            return false;
        }
        let smramc = Reg::<u8, SMRAMC::Register>::new(self.smramc);
        let enabled = smramc.is_set(SMRAMC::G_SMRAME);
        let closed = smramc.is_set(SMRAMC::D_CLS);
        let open = smramc.is_set(SMRAMC::D_OPEN) && !closed;
        if (0xa_0000..0xc_0000).contains(&addr) {
            return enabled
                && if access.smm {
                    !closed || access.fetch
                } else {
                    open
                };
        }
        let in_tseg = self
            .tseg
            .is_some_and(|(base, end)| (base..end).contains(&addr));
        if enabled && in_tseg {
            // D_CLS closes compatible SMRAM (0xa0000..0xc0000), not TSEG
            // (fstart skylake/sa_registers.rs:21-22).
            return access.smm || open;
        }
        pam_allows(addr, access.write, &self.pam)
    }
}

impl IchSouthbridge {
    /// The RAM at `addr`. What backs it grows to all of `dram`.
    pub(crate) fn low_dram(&mut self, addr: u64, access: Access, dram: &LowDram) -> Option<u64> {
        dram.reaches(addr, access).then(|| {
            self.ram.grow(dram.top as usize);
            addr
        })
    }

    /// Returns a handle to ISA PIC IRQ line `irq` (`0..16`).
    pub fn irq_line(&self, irq: usize) -> Line {
        self.irqs[irq].clone()
    }

    /// Returns a per-endpoint interrupt [`Line`] for `bdf` that is dynamically
    /// routed through RCBA `DxxIP`/`DxxIR` -> `PIRQx_ROUT` (PIC) and IOAPIC GSI.
    pub fn endpoint_irq_line(&mut self, bdf: Bdf) -> Line {
        self.endpoint_irqs
            .entry(bdf)
            .or_insert_with(|| (Line::with_flag(self.endpoint_irq_changed.clone()), None))
            .0
            .clone()
    }

    /// Attaches a rich [`PciEndpoint`] at `bdf`, replacing any stub [`Function`].
    pub fn attach_pci_endpoint(&mut self, bdf: Bdf, endpoint: Box<dyn PciEndpoint>) {
        self.functions.remove(&bdf);
        self.endpoint_ticks.forget();
        self.pci_endpoints.insert(bdf, endpoint);
    }

    pub fn tick(&mut self) {
        self.tick_with_hpet(None, None);
    }

    /// `dma` is where DMA reaches main memory, for a host bridge that has a
    /// say, by requester.
    pub(crate) fn tick_with_hpet(
        &mut self,
        legacy_irq0: Option<bool>,
        dma: Option<&dyn RequesterDma>,
    ) {
        match legacy_irq0 {
            None => self.pit.tick(),
            Some(true) => self.irqs[0].pulse(),
            Some(false) => {}
        }
        self.poll_ata_irqs();
        let now = self.clock.now();
        if now < self.endpoint_ticks.earliest {
            self.poll_endpoint_irqs();
            return;
        }
        let mut earliest = u64::MAX;
        let mut index = 0;
        for (slot, ep) in self
            .pci_endpoints
            .iter_mut()
            .map(|(&bdf, ep)| (EndpointSlot::Root(bdf), ep))
            .chain(
                self.pci_bridge_endpoints
                    .iter_mut()
                    .map(|(&(dev, func), ep)| (EndpointSlot::Bridge(dev, func), ep)),
            )
        {
            let due = self.endpoint_ticks.due(index, slot);
            index += 1;
            if now < due {
                earliest = earliest.min(due);
                continue;
            }
            // A conventional PCI bridge requests for the devices behind it with
            // its own ID (VT-d specification, 3.9.2).
            let requester = match slot {
                EndpointSlot::Root(bdf) => bdf,
                EndpointSlot::Bridge(..) => PCI_BRIDGE,
            };
            let bme = ep.config().command.get() & CMD_BUS_MASTER != 0;
            match dma {
                Some(dma) => {
                    let mut memory = Translated {
                        memory: &mut self.ram,
                        translator: ForRequester::new(dma, requester),
                    };
                    ep.tick(&mut PciDma::new(&mut memory, bme));
                }
                None => ep.tick(&mut PciDma::new(&mut self.ram, bme)),
            }
            let due = ep.next_tick_ns().unwrap_or(u64::MAX);
            self.endpoint_ticks.due[index - 1] = due;
            earliest = earliest.min(due);
        }
        self.endpoint_ticks.slots.truncate(index);
        self.endpoint_ticks.due.truncate(index);
        self.endpoint_ticks.earliest = earliest;
        self.poll_endpoint_irqs();
    }

    /// Up to when [`tick_with_hpet`](Self::tick_with_hpet) changes nothing,
    /// with the HPET's [`legacy_irq0_due`](Hpet::legacy_irq0_due)
    /// for `legacy_irq0_due`. An endpoint line that is asserted, or changed
    /// since the last look, is looked at again on every tick.
    pub(crate) fn quiet_until(&self, legacy_irq0_due: Option<u64>) -> Option<u64> {
        if self.endpoint_irqs_active || self.endpoint_irq_changed.get() {
            return None;
        }
        let timer = legacy_irq0_due.unwrap_or_else(|| self.pit.next_event_ns().unwrap_or(u64::MAX));
        Some(timer.min(self.endpoint_ticks.earliest))
    }

    /// Sends one waiting interrupt message, if it is for this processor.
    pub fn take_msi(&mut self, apic_id: u32) -> Option<u8> {
        self.pci_endpoints.values_mut().find_map(|endpoint| {
            let (address, data) = endpoint.pending_msi()?;
            if endpoint.config().command.get() & CMD_BUS_MASTER == 0 {
                return None;
            }
            let vector = femu_pc::lapic::msi_vector(address, data, apic_id)?;
            endpoint.msi_sent();
            Some(vector)
        })
    }

    fn pci_pic_irq(&mut self, bdf: Bdf) -> Option<usize> {
        if let Some(route) = self.route_pci_function(bdf)
            && let Some(irq) = route.pic_irq
            && (1..16).contains(&irq)
        {
            return Some(usize::from(irq));
        }
        self.pci_header(bdf)
            .map(|h| usize::from(h.interrupt_line.get()))
            .filter(|&line| (1..16).contains(&line))
    }

    fn poll_endpoint_irqs(&mut self) {
        // With every line low and none changed, the last look stands.
        if !self.endpoint_irq_changed.replace(false) && !self.endpoint_irqs_active {
            return;
        }
        let mut asserted_gsis = 0u32;
        let mut asserted_pic_irqs = [false; 16];
        let mut touched_pic_irqs = [false; 16];
        // This runs every tick, and nearly all lines are low and still. Such
        // a line drives nothing, so it needs no route: only the others are
        // looked up below, in the same order.
        let mut active = Vec::new();
        for (&bdf, (line, asserted)) in &mut self.endpoint_irqs {
            let (level, rising) = (line.level(), line.take_edge());
            if level || rising {
                active.push((bdf, level, rising, *asserted));
            } else if let Some(old) = asserted.take() {
                touched_pic_irqs[old] = true;
            }
        }
        self.endpoint_irqs_active = !active.is_empty();
        let mut updates = Vec::with_capacity(active.len());
        for (bdf, level, rising, old_pic) in active {
            let route = self.route_pci_function(bdf);
            let target_pic = if level { self.pci_pic_irq(bdf) } else { None };
            if let Some(irq) = target_pic {
                asserted_pic_irqs[irq] = true;
            }
            if let Some(route) = route {
                if level {
                    asserted_gsis |= 1 << route.gsi;
                }
                if rising {
                    self.ioapic.raise(route.gsi);
                }
            }
            if target_pic != old_pic {
                updates.push((bdf, old_pic, target_pic));
            }
        }
        // PCI INTx is shared and level triggered. Hold both the PIC IRQ and the
        // IOAPIC GSI asserted until every function routed to them deasserts.
        for (bdf, old_pic, target_pic) in updates {
            if let Some(old) = old_pic {
                touched_pic_irqs[old] = true;
            }
            if let Some(new_irq) = target_pic {
                touched_pic_irqs[new_irq] = true;
            }
            if let Some((_, asserted)) = self.endpoint_irqs.get_mut(&bdf) {
                *asserted = target_pic;
            }
        }
        for ((line, touched), asserted) in self
            .irqs
            .iter()
            .zip(touched_pic_irqs)
            .zip(asserted_pic_irqs)
            .skip(1)
        {
            if touched {
                line.set(asserted);
            }
        }
        for pin in 16..24 {
            self.ioapic.set_level(pin, asserted_gsis & (1 << pin) != 0);
        }
    }

    fn sata_native_pic_irq(&mut self) -> Option<usize> {
        self.pci_pic_irq(SATA)
    }

    fn forward_ata_irq(&mut self, secondary: bool) {
        self.bmide.set_interrupt(secondary);
        let native_mask = if secondary { 4 } else { 1 };
        let legacy_irq = if secondary { 15 } else { 14 };
        let is_native = self
            .functions
            .get(&SATA)
            .is_some_and(|s| (s.header.revision_class.get() >> 8) & native_mask != 0);
        let irq = if is_native {
            self.sata_native_pic_irq().unwrap_or(legacy_irq)
        } else {
            legacy_irq
        };
        self.irqs[irq].pulse();
    }

    fn poll_ata_irqs(&mut self) {
        if self.ata_primary_irq.take_edge() {
            self.forward_ata_irq(false);
        }
        if self.ata_secondary_irq.take_edge() {
            self.forward_ata_irq(true);
        }
    }

    pub fn interrupt_pending(&mut self) -> bool {
        self.interrupt_pending_with(0, raw_vector)
    }

    /// Whether an interrupt waits for the local APIC `apic_id`: the 8259
    /// only interrupts the bootstrap processor, and `resolve` gives the
    /// vector an I/O APIC redirection entry delivers there, if any, as the
    /// destination or an interrupt remapping unit decides.
    pub fn interrupt_pending_with(
        &mut self,
        apic_id: u32,
        resolve: impl Fn(&Ram, u64) -> Option<u8>,
    ) -> bool {
        self.poll_ata_irqs();
        let (pic, mut edges) = self.pic.pending_with_edges();
        while edges != 0 {
            let irq = edges.trailing_zeros() as u8;
            edges &= edges - 1;
            // ISA IRQ0 is wired to GSI 2. Pin 0 carries the PIC's ExtINT.
            if irq != 2 {
                self.ioapic.raise(if irq == 0 { 2 } else { irq });
            }
        }
        let ram = &self.ram;
        apic_id == 0 && pic
            || self
                .ioapic
                .highest_pending_vector_with(|rte| resolve(ram, rte))
                .is_some()
    }

    pub fn take_smi(&mut self) -> bool {
        const GLOBAL: u32 = 1 << 0;
        const APM: u32 = 1 << 5;
        if std::mem::take(&mut self.apm.written) {
            let pm = &mut self.power_management;
            if pm.smi_en.get() & (GLOBAL | APM) == GLOBAL | APM {
                let status = pm.smi_sts.get() | APM;
                pm.smi_sts.set(status);
                self.smi = true;
            }
        }
        std::mem::take(&mut self.smi)
    }

    pub fn take_reset(&mut self) -> Option<femu_pc::ResetKind> {
        if !self.i8042.take_reset() {
            return None;
        }
        // Standard ICH RCIN# (8042 0xFE) asserts CPU-only INIT# so CMOS shutdown
        // status (reg 0x0f != 0, e.g. 0040:0067 resume) keeps chipset state intact.
        // When shutdown status is 0x00, ThinkPad H8 EC / BIOS Setup exit expects a
        // full platform reset (clearing SMRAM D_LCK, PAM, and PCI BARs).
        if self.cmos.dump()[0x0f] != 0 {
            Some(femu_pc::ResetKind::CpuInit)
        } else {
            Some(femu_pc::ResetKind::Platform)
        }
    }

    pub fn warm_reset(&mut self) {
        self.lpc.reset();
        for func in self.functions.values_mut() {
            func.reset();
        }
        for child in self.pci_bridge_children.values_mut() {
            child.reset();
        }
        self.endpoint_ticks.forget();
        for ep in self
            .pci_endpoints
            .values_mut()
            .chain(self.pci_bridge_endpoints.values_mut())
        {
            ep.config_mut().reset();
            if let Some(dev) = ep.bar_device() {
                dev.reset();
            }
        }
        for (line, asserted) in self.endpoint_irqs.values_mut() {
            line.set(false);
            if let Some(old) = asserted.take() {
                self.irqs[old].set(false);
            }
        }
        self.configure_standard_bars();
        self.pic.master.reset();
        self.pic.slave.reset();
        self.pit.reset();
        self.i8042.reset();
        self.ata_primary.reset();
        self.ata_secondary.reset();
        self.bmide.reset();
        self.ioapic.reset();
        self.ehci_1a.reset();
        self.ehci_1d.reset();
        self.hda.reset();
        self.gma.reset();
        self.vga_io.reset();
        self.cmos.reset();
        // BUC (top swap, LAN disable) is in the RTC well: a reset keeps it.
        let buc = self.rcba.read(BUC, Width::B1);
        self.rcba.reset();
        self.rcba.write(BUC, Width::B1, buc);
        self.iobp.reset();
        self.spi.reset_registers();
        self.init_rcba_straps();
        self.power_management.reset();
        self.gpio.reset();
        self.smi = false;
        self.apm.written = false;
        self.vram = Ram::new(0x2_0000);
    }

    pub fn acknowledge_interrupt(&mut self) -> u8 {
        self.acknowledge_interrupt_with(raw_vector)
    }

    /// Like [`Self::acknowledge_interrupt`], with the I/O APIC redirection
    /// entries resolved to vectors by `resolve`.
    pub fn acknowledge_interrupt_with(&mut self, resolve: impl Fn(&Ram, u64) -> Option<u8>) -> u8 {
        let ram = &self.ram;
        self.ioapic
            .acknowledge_with(|rte| resolve(ram, rte))
            .unwrap_or_else(|| self.pic.acknowledge())
    }

    /// The RAM behind the GM965 graphics aperture (GMADR, BAR2) at `addr`.
    fn gm965_aperture(&self, addr: u64) -> Option<u64> {
        const LEN: u64 = 256 << 20;
        let igd = self.functions.get(&IGD)?;
        if self.generation == IchGeneration::Ich7 || igd.header.command.get() & 2 == 0 {
            return None;
        }
        let low = u64::from(igd.header.bar[2].get() & 0xf000_0000);
        let base = u64::from(igd.header.bar[3].get()) << 32 | low;
        if base == 0 {
            return None;
        }
        self.gma.gm965_translate(within(addr, base, LEN)?)
    }

    /// Decodes southbridge MMIO windows (VRAM, flash, RCBA+SPI, IOAPIC, GMA, HDA, board MMIO).
    pub fn decode_mmio(&mut self, addr: u64) -> Option<Hit<'_>> {
        self.decode_mmio_inner(addr, true)
    }

    /// Like [`Self::decode_mmio`], omitting the legacy GMA950 BAR0 decoder for
    /// chipsets (such as Sandy Bridge) that own IGD MMIO directly.
    pub(crate) fn decode_mmio_without_igd(&mut self, addr: u64) -> Option<Hit<'_>> {
        self.decode_mmio_inner(addr, false)
    }

    fn decode_mmio_inner(&mut self, addr: u64, decode_igd: bool) -> Option<Hit<'_>> {
        if self
            .functions
            .get(&IGD)
            .is_some_and(|igd| igd.header.command.get() & 2 != 0)
            && let Some(offset) = within(addr, 0xa_0000, 0x2_0000)
        {
            return Some(Hit::new(&mut self.vram, offset, "vram").quiet());
        }
        if let Some(offset) = self.flash_offset(addr) {
            return Some(Hit::new(&mut self.flash, offset, "flash").rom());
        }

        let rcba = self.lpc.rcba.get();
        if rcba & 1 != 0
            && let Some(offset) = within(addr, u64::from(rcba & !0x3fff), 0x4000)
        {
            let (spi_base, spi_len) = self.spi.rcba_window();
            if let Some(spi_off) = within(offset, spi_base, spi_len) {
                return Some(Hit::new(&mut self.spi, spi_off, "spi"));
            }
            if self.generation == IchGeneration::Pch6
                && let Some(iobp_off) = within(offset, CptIobp::RCBA_OFFSET, CptIobp::LEN)
            {
                return Some(Hit::new(&mut self.iobp, iobp_off, "iobp"));
            }
            return Some(Hit::new(&mut self.rcba, offset, "rcba"));
        }

        if self.rcba.read(0x31ff, Width::B1) & 1 != 0
            && let Some(offset) = within(addr, 0xfec0_0000, IoApic::LEN)
        {
            return Some(Hit::new(&mut self.ioapic, offset, "ioapic"));
        }

        if decode_igd
            && let Some(igd) = self.functions.get(&IGD)
            && igd.header.command.get() & 2 != 0
        {
            // GM965/ICH8 uses a 64-bit GTTMMADR (BAR0+BAR1, 1 MiB); 945GM/ICH7 uses
            // a 32-bit BAR0 (512 KiB).
            let (base, len) = if self.generation == IchGeneration::Ich7 {
                (
                    u64::from(igd.header.bar[0].get() & I945_GTTMMADR_MASK),
                    gma950::MMIO_LEN,
                )
            } else {
                let [l0, l1, l2, l3] =
                    (igd.header.bar[0].get() & GM965_GTTMMADR_MASK).to_le_bytes();
                let [h0, h1, h2, h3] = igd.header.bar[1].get().to_le_bytes();
                (
                    u64::from_le_bytes([l0, l1, l2, l3, h0, h1, h2, h3]),
                    GM965_GTTMMADR_LEN,
                )
            };
            if base != 0
                && let Some(offset) = within(addr, base, len)
            {
                return Some(Hit::new(&mut self.gma, offset, "gma950"));
            }
        }

        if decode_igd && let Some(offset) = self.gm965_aperture(addr) {
            return Some(Hit::new(&mut self.ram, offset, "gmadr").quiet());
        }

        if let Some(hda) = self.functions.get(&HDA)
            && hda.header.command.get() & 2 != 0
        {
            let base = u64::from(hda.header.bar[0].get() & !0x3fff);
            if base != 0
                && let Some(offset) = within(addr, base, Hda::LEN)
            {
                return Some(Hit::new(&mut self.hda, offset, "hda"));
            }
        }

        let ehci = self.generation.ehci_function();
        for (bdf, ehci, label) in [
            (Bdf::new(0, 0x1a, ehci), &mut self.ehci_1a, "ehci1a"),
            (Bdf::new(0, 0x1d, ehci), &mut self.ehci_1d, "ehci1d"),
        ] {
            if let Some(func) = self.functions.get(&bdf)
                && func.header.command.get() & 2 != 0
            {
                let base = u64::from(func.header.bar[0].get() & !0x3ff);
                if base != 0
                    && let Some(offset) = within(addr, base, Ehci::LEN)
                {
                    return Some(Hit::new(ehci, offset, label));
                }
            }
        }

        for (slot, ep) in self
            .pci_endpoints
            .iter_mut()
            .map(|(&bdf, ep)| (EndpointSlot::Root(bdf), ep))
            .chain(
                self.pci_bridge_endpoints
                    .iter_mut()
                    .map(|(&(dev, func), ep)| (EndpointSlot::Bridge(dev, func), ep)),
            )
        {
            if ep.config().command.get() & 2 == 0 {
                continue;
            }
            let hit = ep
                .mmio_windows()
                .into_iter()
                .find_map(|(bar_idx, base, len)| {
                    within(addr, base, len).map(|offset| (bar_idx, offset))
                });
            if let Some((bar_idx, offset)) = hit {
                let label = ep.label();
                if let Some(dev) = ep.bar_device_for(bar_idx) {
                    self.endpoint_ticks.touch(slot);
                    return Some(Hit::new(dev, offset, label));
                }
            }
        }

        let (device, offset, name) = self.mmio.lookup(addr)?;
        Some(Hit::new(device, offset, name.to_owned()))
    }

    /// Decodes southbridge I/O ports (PMBASE, GPIOBASE, SMBus, GMA I/O, SATA, legacy PC, board ports).
    /// PCI CF8/CFC is handled by the northbridge wrapper.
    pub fn decode_port(&mut self, port: u16) -> Option<Hit<'_>> {
        self.decode_port_inner(port, true)
    }

    /// Like [`Self::decode_port`], omitting the legacy GMA950 IOBAR decoder for
    /// chipsets (such as Sandy Bridge) that own IGD I/O decoding directly.
    pub(crate) fn decode_port_without_igd(&mut self, port: u16) -> Option<Hit<'_>> {
        self.decode_port_inner(port, false)
    }

    fn decode_port_inner(&mut self, port: u16, decode_igd: bool) -> Option<Hit<'_>> {
        let port64 = u64::from(port);
        let pmbase = u64::from(self.lpc.pmbase.get() & 0xff80);
        if pmbase != 0
            && self.lpc.acpi_cntl.get() & 0x80 != 0
            && let Some(offset) = within(port64, pmbase, 0x80)
        {
            return Some(Hit::new(&mut self.power_management, offset, "pm"));
        }
        let gpio_len = self.generation.gpio_len();
        let gpiobase = u64::from(self.lpc.gpiobase.get()) & 0xffff & !(gpio_len - 1);
        if gpiobase != 0
            && self.lpc.gpio_cntl.get() & 0x10 != 0
            && let Some(offset) = within(port64, gpiobase, gpio_len)
        {
            // Named, so a log shows writes that go nowhere.
            let label = if IchGpio::has_register(offset) {
                "gpio"
            } else {
                "gpio reserved"
            };
            return Some(Hit::new(&mut self.gpio, offset, label));
        }

        if let Some(function) = self.functions.get_mut(&SMBUS) {
            let base = u64::from(function.header.bar[4].get() & 0xffe0);
            let enabled = function.header.command.get() & 1 != 0
                && function.specific.read(0, Width::B1) & 1 != 0;
            if enabled && let Some(offset) = within(port64, base, Smbus::LEN) {
                return Some(Hit::new(&mut self.smbus, offset, "smbus"));
            }
        }

        if decode_igd
            && let Some(igd) = self.functions.get(&IGD)
            && igd.header.command.get() & 1 != 0
        {
            // 945GM places IOBAR in BAR1; GM965 places IOBAR in BAR4 (BAR1 is
            // the high dword of 64-bit GTTMMADR and must not be decoded as I/O).
            let bar_idx = if self.generation == IchGeneration::Ich7 {
                1
            } else {
                4
            };
            let raw = igd.header.bar[bar_idx].get();
            if raw & 1 != 0 {
                let base = u64::from(raw & 0xfff8);
                if base != 0
                    && let Some(offset) = within(port64, base, 8)
                {
                    return Some(Hit::new(&mut self.gma, gma950::IO_INDEX + offset, "gma950"));
                }
            }
        }

        if let Some(sata) = self.functions.get(&SATA)
            && sata.header.command.get() & 1 != 0
        {
            let b0 = u64::from(sata.header.bar[0].get() & 0xfff8);
            if b0 != 0
                && let Some(offset) = within(port64, b0, 8)
            {
                return Some(Hit::new(&mut self.ata_primary, offset, "ata0"));
            }
            let b1 = u64::from(sata.header.bar[1].get() & 0xfffc);
            if b1 != 0 && port64 == b1 + 2 {
                return Some(Hit::new(&mut self.ata_primary, ata::CONTROL_OFFSET, "ata0"));
            }
            let b2 = u64::from(sata.header.bar[2].get() & 0xfff8);
            if b2 != 0
                && let Some(offset) = within(port64, b2, 8)
            {
                return Some(Hit::new(&mut self.ata_secondary, offset, "ata1"));
            }
            let b3 = u64::from(sata.header.bar[3].get() & 0xfffc);
            if b3 != 0 && port64 == b3 + 2 {
                return Some(Hit::new(
                    &mut self.ata_secondary,
                    ata::CONTROL_OFFSET,
                    "ata1",
                ));
            }
            let b4 = u64::from(sata.header.bar[4].get() & 0xfff0);
            if b4 != 0
                && let Some(offset) = within(port64, b4, 16)
            {
                return Some(Hit::new(&mut self.bmide, offset, "bmide"));
            }
        }

        let offset = port64 & 1;
        match port {
            0x20 | 0x21 => return Some(Hit::new(&mut self.pic.master, offset, "pic master")),
            0xa0 | 0xa1 => return Some(Hit::new(&mut self.pic.slave, offset, "pic slave")),
            0x40..0x44 => return Some(Hit::new(&mut self.pit, port64 - 0x40, "pit")),
            0x60 | 0x64 => return Some(Hit::new(&mut self.i8042, port64 - 0x60, "i8042")),
            0x61 => return Some(Hit::new(&mut self.pit, Pit::SYSTEM_CONTROL, "pit")),
            0x62 | 0x66 => return Some(Hit::new(&mut self.ec, port64 - 0x62, "ec")),
            0x70..0x74 => return Some(Hit::new(&mut self.cmos, port64 - 0x70, "cmos")),
            0xb2 | 0xb3 => return Some(Hit::new(&mut self.apm, port64 - 0xb2, "apm")),
            0x170..0x178 => {
                return Some(Hit::new(&mut self.ata_secondary, port64 - 0x170, "ata1"));
            }
            0x1f0..0x1f8 => {
                return Some(Hit::new(&mut self.ata_primary, port64 - 0x1f0, "ata0"));
            }
            0x376 => {
                return Some(Hit::new(
                    &mut self.ata_secondary,
                    ata::CONTROL_OFFSET,
                    "ata1",
                ));
            }
            0x3c0..0x3e0 => {
                return Some(Hit::new(&mut self.vga_io, port64 - 0x3c0, "vga"));
            }
            0x3f6 => {
                return Some(Hit::new(&mut self.ata_primary, ata::CONTROL_OFFSET, "ata0"));
            }
            0x4d0 | 0x4d1 => return Some(Hit::new(&mut self.pic, port64, "elcr")),
            _ => {}
        }

        for (slot, ep) in self
            .pci_endpoints
            .iter_mut()
            .map(|(&bdf, ep)| (EndpointSlot::Root(bdf), ep))
            .chain(
                self.pci_bridge_endpoints
                    .iter_mut()
                    .map(|(&(dev, func), ep)| (EndpointSlot::Bridge(dev, func), ep)),
            )
        {
            if ep.config().command.get() & 1 == 0 {
                continue;
            }
            let hit = ep
                .io_windows()
                .into_iter()
                .find_map(|(bar_idx, base, len)| {
                    within(port64, u64::from(base), u64::from(len)).map(|offset| (bar_idx, offset))
                });
            if let Some((bar_idx, offset)) = hit {
                let label = ep.label();
                let bias = ep.io_bar_offset(bar_idx);
                if let Some(dev) = ep.bar_device_for(bar_idx) {
                    self.endpoint_ticks.touch(slot);
                    return Some(Hit::new(dev, bias + offset, label));
                }
            }
        }

        let (device, offset, name) = self.ports.lookup(port64)?;
        Some(Hit::new(device, offset, name.to_owned()))
    }
}

#[cfg(test)]
mod tests {
    use femu_pc::ata::AtaDrive;

    use super::*;

    fn id(device: u16, class: u32) -> Identity {
        Identity {
            vendor: 0x8086,
            device,
            revision: 0,
            class,
            header_type: 0,
        }
    }

    #[test]
    fn bmide_status_is_w1c_on_interrupt_and_error_bits() {
        let mut bmide = Bmide::default();
        bmide.regs[0x02] = 0x01; // DMA active (RO bit 0)
        bmide.set_interrupt(false);
        assert_eq!(bmide.read(0x02, Width::B1), 0x05);

        // Writing 0x64 clears bit 2 (W1C), preserves bit 0, and sets DMA-capable bits 6:5.
        bmide.write(0x02, Width::B1, 0x64);
        assert_eq!(bmide.read(0x02, Width::B1), 0x61);

        bmide.set_interrupt(true);
        assert_eq!(bmide.read(0x0a, Width::B1), 0x04);
        bmide.write(0x0a, Width::B1, 0x04);
        assert_eq!(bmide.read(0x0a, Width::B1), 0x00);
    }

    #[test]
    fn sata_pcs_reports_port_present_for_ich7_and_ich8() {
        let drive = || AtaDrive::new(vec![0; 512], "TEST");

        // ICH8: 16-bit PCS at 0x92..0x93, P0P=bit 8 (pri master), P2P=bit 10 (pri slave).
        let mut ich8 = IchSouthbridge::new(
            vec![0; 0x1000],
            id(0x2815, 0x06_01_00),
            [(SATA, id(0x2828, 0x01_01_8f))],
            IchGeneration::Ich8,
            Clock::new(),
        );
        ich8.ata_primary.attach(0, drive());
        ich8.ata_primary.attach(1, drive());
        let hit = ich8.config_southbridge(SATA, 0x92);
        assert_eq!(hit.device.read(hit.offset, Width::B2) >> 8, 0x05);

        // ICH7: 8-bit PCS at 0x92, P0P=bit 4 (pri master), P1P=bit 5 (sec master).
        let mut ich7 = IchSouthbridge::new(
            vec![0; 0x1000],
            id(0x27b9, 0x06_01_00),
            [(SATA, id(0x27c4, 0x01_01_8a))],
            IchGeneration::Ich7,
            Clock::new(),
        );
        ich7.ata_primary.attach(0, drive());
        ich7.ata_secondary.attach(0, drive());
        let hit = ich7.config_southbridge(SATA, 0x92);
        assert_eq!(hit.device.read(hit.offset, Width::B1) & 0xf0, 0x30);
    }

    #[test]
    fn forward_ata_irq_routes_legacy_vs_native_pirq() {
        // Legacy compatibility mode (PI=0x8a): routes to ISA IRQ 14.
        let mut ich7 = IchSouthbridge::new(
            vec![0; 0x1000],
            id(0x27b9, 0x06_01_00),
            [(SATA, id(0x27c4, 0x01_01_8a))],
            IchGeneration::Ich7,
            Clock::new(),
        );
        ich7.ata_primary_irq.pulse();
        ich7.tick();
        assert!(ich7.irqs[14].take_edge());
        assert_eq!(ich7.bmide.read(0x02, Width::B1) & 0x04, 0x04);

        // Native PCI IDE mode (PI=0x8f): routes via D31IP.SIP -> D31IR -> PIRQx_ROUT.
        let mut ich8 = IchSouthbridge::new(
            vec![0; 0x1000],
            id(0x2815, 0x06_01_00),
            [(SATA, id(0x2828, 0x01_01_8f))],
            IchGeneration::Ich8,
            Clock::new(),
        );
        // SIP=2 (INTB#), D31IR INTB# -> PIRQC (2), PIRQC -> PIC IRQ 11.
        ich8.rcba.write(0x3100, Width::B4, 2 << 8);
        ich8.rcba.write(0x3140, Width::B2, 2 << 4);
        ich8.lpc.write(0x62, Width::B1, 11);
        ich8.ata_primary_irq.pulse();
        ich8.tick();
        assert!(ich8.irqs[11].take_edge());
        assert!(!ich8.irqs[14].take_edge());
    }

    #[test]
    fn d25_rcba_routing_drives_pic_and_updates_dynamically() {
        let gbe_bdf = Bdf::new(0, 0x19, 0);
        let mut ich8 = IchSouthbridge::new(
            vec![0; 0x1000],
            id(0x2815, 0x06_01_00),
            [(gbe_bdf, id(0x1049, 0x02_00_00))],
            IchGeneration::Ich8,
            Clock::new(),
        );
        // D25IP (0x3118) INTA# (1) -> D25IR (0x3150) PIRQE (4) -> PIC IRQ 10 (LPC 0x68).
        ich8.rcba.write(0x3118, Width::B4, 1);
        ich8.rcba.write(0x3150, Width::B2, 4);
        ich8.lpc.write(0x68, Width::B1, 10);

        let route = ich8
            .interrupt_routes()
            .into_iter()
            .find(|r| r.function == gbe_bdf)
            .expect("D25 route");
        assert_eq!(
            (route.pin, route.pirq, route.gsi, route.pic_irq),
            (0, 4, 20, Some(10))
        );

        let irq = ich8.endpoint_irq_line(gbe_bdf);
        irq.set(true);
        ich8.tick();
        assert!(ich8.irqs[10].level());

        // Reprogramming PIRQE -> PIC IRQ 11 moves the asserted line cleanly.
        ich8.lpc.write(0x68, Width::B1, 11);
        ich8.tick();
        assert!(!ich8.irqs[10].level());
        assert!(ich8.irqs[11].level());

        irq.set(false);
        ich8.tick();
        assert!(!ich8.irqs[11].level());
    }

    #[test]
    fn a_pch_gpio_block_at_480_hides_the_elcr() {
        let elcr_after_write = |generation, gpiobase: u64| {
            let mut ich = IchSouthbridge::new(
                vec![0; 0x1000],
                id(0x1c4f, 0x06_01_00),
                [],
                generation,
                Clock::new(),
            );
            ich.lpc.write(0x48, Width::B4, gpiobase | 1);
            ich.lpc.write(0x4c, Width::B1, 0x10);
            let hit = ich.decode_port(0x4d1).expect("ELCR2 decodes");
            hit.device.write(hit.offset, Width::B1, 0x02);
            let hit = ich.decode_port(0x4d1).expect("ELCR2 decodes");
            hit.device.read(hit.offset, Width::B1)
        };
        assert_eq!(elcr_after_write(IchGeneration::Pch6, 0x480), 0);
        assert_eq!(elcr_after_write(IchGeneration::Pch6, 0x580), 0x02);
        // The ICH7 block ends at 4BFh.
        assert_eq!(elcr_after_write(IchGeneration::Ich7, 0x480), 0x02);
    }

    #[test]
    fn ich_gpio_preserves_input_straps_across_lvl_writes_and_reset() {
        let mut gpio = IchGpio::default();
        gpio.set_lvl_strap(1 << 22);
        // After reset all pins are inputs, so GP_LVL reflects the strap.
        assert_eq!(gpio.read(0x0c, Width::B4), 1 << 22);
        // Configure pin 0 as output (bit 0 = 0), keep pin 22 as input (bit 22 = 1).
        gpio.write(0x04, Width::B4, !(1u64 << 0));
        // Writing 0x01 to GP_LVL drives output pin 0 high without clearing input pin 22.
        gpio.write(0x0c, Width::B4, 1);
        assert_eq!(gpio.read(0x0c, Width::B4), (1 << 22) | 1);
        // Warm reset restores GP_IO_SEL to all-inputs and preserves the board strap.
        gpio.reset();
        assert_eq!(gpio.read(0x0c, Width::B4), 1 << 22);
    }
}
