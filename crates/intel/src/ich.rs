//! Shared Intel ICH7/ICH8 southbridge and legacy PC peripherals.
//!
//! Northbridge chipsets (`i945`, `gm965`) compose [`IchSouthbridge`] with their
//! own host bridge and MCHBAR decoders.

use std::collections::BTreeMap;

use femu_bus::{AddressMap, Clock, Device, Hit, Latch, Line, Ram, Reg, Width};
use femu_pc::Access;
use femu_pc::ata::{self, AtaChannel};
use femu_pc::cmos::Cmos;
use femu_pc::ec::AcpiEc;
use femu_pc::i8042::I8042;
use femu_pc::ioapic::IoApic;
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pci::{Bdf, ConfigAddress, Function, Header, Identity, Route};
use tock_registers::register_bitfields;

use crate::gma950::{self, Gma950};
use crate::hda::Hda;
use crate::i801::Smbus;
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

pub const GIB4: u64 = 1 << 32;
/// The top of the flash is also decoded just below 1 MiB.
const LEGACY_FLASH: u64 = 0x2_0000;

/// The offset of `addr` in a window of `len` bytes at `base`.
pub fn within(addr: u64, base: u64, len: u64) -> Option<u64> {
    addr.checked_sub(base).filter(|offset| *offset < len)
}

/// Which ICH SPI register layout is wired into RCBA+0x3020.
pub enum IchSpi {
    Ich7(Box<Ich7Spi>),
    Ich8(Box<Ich8Spi>),
}

impl IchSpi {
    pub fn rcba_window(&self) -> (u64, u64) {
        match self {
            Self::Ich7(_) => (Ich7Spi::RCBA_OFFSET, Ich7Spi::LEN),
            Self::Ich8(_) => (Ich8Spi::RCBA_OFFSET, Ich8Spi::LEN),
        }
    }
}

impl Device for IchSpi {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        match self {
            Self::Ich7(spi) => spi.read(offset, width),
            Self::Ich8(spi) => spi.read(offset, width),
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match self {
            Self::Ich7(spi) => spi.write(offset, width, value),
            Self::Ich8(spi) => spi.write(offset, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match self {
            Self::Ich7(spi) => spi.name(offset),
            Self::Ich8(spi) => spi.name(offset),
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
    #[block(0x6c, len = 0x84)]
    pub specific_6c: Latch<0x84>,
    #[reg(0xf0)]
    pub rcba: Reg<u32>,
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

/// Common Intel ICH southbridge, PCI bus, RAM/VRAM, and legacy PC peripherals.
pub struct IchSouthbridge {
    pub flash: SpiFlash,
    pub spi: IchSpi,
    pub config_address: ConfigAddress,
    pub lpc: Lpc,
    pub functions: BTreeMap<Bdf, Function>,
    /// Devices attached behind the ICH PCI-to-PCI bridge (`00:1e.0`), keyed by `(dev, func)`.
    pci_bridge_children: BTreeMap<(u8, u8), Function>,
    pub absent: Absent,
    pub ram: Ram,
    /// Legacy VGA video memory (A0000h..C0000h) when not claimed by SMRAM.
    pub vram: Ram,
    pub pic: Pic,
    pub pit: Pit,
    pub cmos: Cmos,
    pub i8042: I8042,
    pub ata_primary: AtaChannel,
    pub ata_secondary: AtaChannel,
    bmide: Latch<16>,
    pub ec: AcpiEc,
    pub ioapic: IoApic,
    pub rcba: Latch<0x4000>,
    pub power_management: PowerManagement,
    pub apm: Apm,
    smi: bool,
    pub gpio: Latch<0x40>,
    pub smbus: Smbus,
    pub gma: Gma950,
    pub hda: Hda,
    /// Devices at fixed I/O ports.
    pub ports: AddressMap,
    /// Board-specific MMIO devices (e.g. ThinkPad LPC security EEPROM).
    pub mmio: AddressMap,
}

impl IchSouthbridge {
    pub fn new(
        flash: Vec<u8>,
        lpc: Identity,
        functions: impl IntoIterator<Item = (Bdf, Identity)>,
        ich8_spi: bool,
        clock: Clock,
    ) -> Self {
        let interrupts: [Line; 16] = std::array::from_fn(|_| Line::new());
        let jedec_id = SpiFlash::default_jedec_id(flash.len());
        let flash = SpiFlash::new(flash, jedec_id);
        let spi = if ich8_spi {
            IchSpi::Ich8(Box::new(Ich8Spi::new(flash.clone())))
        } else {
            IchSpi::Ich7(Box::new(Ich7Spi::new(flash.clone())))
        };
        let mut sb = Self {
            flash,
            spi,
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
                specific_6c: Latch::default(),
                rcba: Reg::default(),
            },
            functions: functions
                .into_iter()
                .map(|(bdf, identity)| (bdf, Function::new(identity)))
                .collect(),
            pci_bridge_children: BTreeMap::new(),
            absent: Absent,
            ram: Ram::new(0),
            vram: Ram::new(0x2_0000),
            pit: Pit::new(clock.clone(), interrupts[0].clone()),
            i8042: I8042::new(interrupts[1].clone()),
            ata_primary: AtaChannel::new(interrupts[14].clone()),
            ata_secondary: AtaChannel::new(interrupts[15].clone()),
            bmide: Latch::default(),
            pic: Pic::new(interrupts),
            cmos: Cmos::default(),
            ec: AcpiEc::default(),
            ioapic: IoApic::default(),
            rcba: Latch::default(),
            power_management: PowerManagement::new(clock),
            apm: Apm::default(),
            smi: false,
            gpio: Latch::default(),
            smbus: Smbus::default(),
            gma: Gma950::default(),
            hda: Hda::default(),
            ports: AddressMap::new(),
            mmio: AddressMap::new(),
        };
        sb.lpc.reset();
        sb.configure_standard_bars();
        sb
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
        // UHCI (00:1a.0..1, 00:1d.0..3) and EHCI (00:1a.7, 00:1d.7)
        for dev in [0x1a, 0x1d] {
            for func in 0..4 {
                if let Some(uhci) = self.functions.get_mut(&Bdf::new(0, dev, func)) {
                    uhci.header.set_io_bar(4, 32);
                }
            }
            if let Some(ehci) = self.functions.get_mut(&Bdf::new(0, dev, 7)) {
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
            smbus.header.set_io_bar(4, 32);
        }
        if let Some(sata) = self.functions.get_mut(&SATA) {
            sata.header.set_io_bar(0, 8);
            sata.header.set_io_bar(1, 4);
            sata.header.set_io_bar(2, 8);
            sata.header.set_io_bar(3, 4);
            sata.header.set_io_bar(4, 16);
            sata.header.set_mmio_bar(5, 2048); // ABAR (AHCI)
        }
    }

    /// Attaches a PCI function behind the ICH PCI-to-PCI bridge (`00:1e.0`).
    pub fn attach_behind_pci_bridge(&mut self, device: u8, function: u8, identity: Identity) {
        self.pci_bridge_children
            .insert((device, function), Function::new(identity));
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
            && let Some(child) = self
                .pci_bridge_children
                .get_mut(&(bdf.device, bdf.function))
        {
            return if register < 0x100 {
                Hit::new(child, register, label)
            } else {
                Hit::new(&mut self.absent, register, format!("{label} (extended)"))
            };
        }
        let device: &mut dyn Device = match bdf {
            LPC => &mut self.lpc,
            _ => match self.functions.get_mut(&bdf) {
                Some(function) => {
                    // SATA PCS (0x92): bits 7:4 report port-present status.
                    if bdf == SATA && (0x90..=0x93).contains(&register) {
                        let present = u64::from(self.ata_primary.has_drive(0)) << 4
                            | u64::from(self.ata_primary.has_drive(1)) << 5
                            | u64::from(self.ata_secondary.has_drive(0)) << 6
                            | u64::from(self.ata_secondary.has_drive(1)) << 7;
                        let pcs = function.specific.read(0x52, Width::B1) & 0x0f;
                        function.specific.write(0x52, Width::B1, pcs | present);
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

    /// The offset in the flash BIOS region that `addr` decodes to.
    pub fn flash_offset(&self, addr: u64) -> Option<u64> {
        let len = self.flash.bios_len() as u64;
        let legacy = len.min(LEGACY_FLASH);
        within(addr, GIB4 - len, len)
            .or_else(|| Some(within(addr, (1 << 20) - legacy, legacy)? + len - legacy))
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

    fn device_ir_offset(device: u8) -> Option<u64> {
        match device {
            26 => Some(0x314c),
            27 => Some(0x3148),
            28 => Some(0x3146),
            29 => Some(0x3144),
            30 => Some(0x3142),
            31 => Some(0x3140),
            _ => None,
        }
    }

    /// Where the interrupt pins of bus-0 functions go (APIC GSI and PIC IRQ),
    /// as the root complex and LPC PIRQ registers are programmed now.
    pub fn interrupt_routes(&mut self) -> Vec<Route> {
        const DEVICES: [(u8, u64, u64); 6] = [
            (26, 0x3114, 0x314c),
            (27, 0x3110, 0x3148),
            (28, 0x310c, 0x3146),
            (29, 0x3108, 0x3144),
            (30, 0x3104, 0x3142),
            (31, 0x3100, 0x3140),
        ];
        let mut routes = Vec::new();
        if self.functions.contains_key(&IGD) {
            routes.push(Route {
                function: IGD,
                pin: 0,
                pirq: 0,
                gsi: 16,
                pic_irq: self.pirq_pic_irq(0),
            });
        }
        for (device, pins, pirqs) in DEVICES {
            let pins = self.rcba.read(pins, Width::B4);
            let pirqs = self.rcba.read(pirqs, Width::B2);
            for function in 0..8 {
                let bdf = Bdf::new(0, device, function);
                let Some(pin) = (pins >> (4 * function) & 0xf).checked_sub(1) else {
                    continue;
                };
                if pin < 4 && self.functions.contains_key(&bdf) {
                    let pirq = (pirqs >> (4 * pin) & 7) as u8;
                    routes.push(Route {
                        function: bdf,
                        pin: pin as u8,
                        pirq,
                        gsi: 16 + pirq,
                        pic_irq: self.pirq_pic_irq(pirq),
                    });
                }
            }
        }
        routes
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

    /// Common RAM/SMRAM/PAM offset resolution given `top`, `tseg_range`, `smramc`, and `pam`.
    pub fn resolve_ram_offset(
        &mut self,
        addr: u64,
        access: Access,
        top: u64,
        tseg_range: Option<(u64, u64)>,
        smramc: &Reg<u8, SMRAMC::Register>,
        pam: &[Reg<u8>; 7],
    ) -> Option<u64> {
        if addr >= top {
            return None;
        }
        self.ram.grow(top as usize);

        let smram_enabled = smramc.is_set(SMRAMC::G_SMRAME);
        let smram_open = smramc.is_set(SMRAMC::D_OPEN);
        let smram_closed = smramc.is_set(SMRAMC::D_CLS);

        if (0xa_0000..0xc_0000).contains(&addr) {
            if !smram_enabled {
                return None;
            }
            let allowed = if access.smm {
                !(smram_closed && !access.fetch)
            } else {
                smram_open && !smram_closed
            };
            return allowed.then_some(addr);
        }

        if smram_enabled
            && let Some((base, limit)) = tseg_range
            && (base..limit).contains(&addr)
        {
            let allowed = access.smm || (smram_open && !smram_closed);
            return allowed.then_some(addr);
        }

        let attribute = match addr {
            0xf_0000..0x10_0000 => pam[0].get() >> 4,
            0xc_0000..0xf_0000 => {
                let segment = (addr - 0xc_0000) >> 14;
                pam[1 + segment as usize / 2].get() >> (segment % 2 * 4)
            }
            _ => return Some(addr),
        };
        let enabled = attribute & if access.write { 2 } else { 1 } != 0;
        enabled.then_some(addr)
    }

    pub fn tick(&mut self) {
        self.pit.tick();
    }

    pub fn interrupt_pending(&mut self) -> bool {
        self.pic.pending()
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

    pub fn acknowledge_interrupt(&mut self) -> u8 {
        self.pic.acknowledge()
    }

    /// Decodes southbridge MMIO windows (VRAM, flash, RCBA+SPI, IOAPIC, GMA, HDA, board MMIO).
    pub fn decode_mmio(&mut self, addr: u64) -> Option<Hit<'_>> {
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
            return Some(Hit::new(&mut self.rcba, offset, "rcba"));
        }

        if self.rcba.read(0x31ff, Width::B1) & 1 != 0
            && let Some(offset) = within(addr, 0xfec0_0000, IoApic::LEN)
        {
            return Some(Hit::new(&mut self.ioapic, offset, "ioapic"));
        }

        if let Some(igd) = self.functions.get(&IGD)
            && igd.header.command.get() & 2 != 0
        {
            let base = u64::from(igd.header.bar[0].get() & !0x7_ffff);
            if base != 0
                && let Some(offset) = within(addr, base, gma950::MMIO_LEN)
            {
                return Some(Hit::new(&mut self.gma, offset, "gma950"));
            }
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

        let (device, offset, name) = self.mmio.lookup(addr)?;
        Some(Hit::new(device, offset, name.to_owned()))
    }

    /// Decodes southbridge I/O ports (PMBASE, GPIOBASE, SMBus, GMA I/O, SATA, legacy PC, board ports).
    /// PCI CF8/CFC is handled by the northbridge wrapper.
    pub fn decode_port(&mut self, port: u16) -> Option<Hit<'_>> {
        let port64 = u64::from(port);
        let pmbase = u64::from(self.lpc.pmbase.get() & 0xff80);
        if pmbase != 0
            && self.lpc.acpi_cntl.get() & 0x80 != 0
            && let Some(offset) = within(port64, pmbase, 0x80)
        {
            return Some(Hit::new(&mut self.power_management, offset, "pm"));
        }
        let gpiobase = u64::from(self.lpc.gpiobase.get() & 0xffc0);
        if gpiobase != 0
            && self.lpc.gpio_cntl.get() & 0x10 != 0
            && let Some(offset) = within(port64, gpiobase, 0x40)
        {
            return Some(Hit::new(&mut self.gpio, offset, "gpio"));
        }

        if let Some(function) = self.functions.get_mut(&SMBUS) {
            let base = u64::from(function.header.bar[4].get() & 0xffe0);
            let enabled = function.header.command.get() & 1 != 0
                && function.specific.read(0, Width::B1) & 1 != 0;
            if enabled && let Some(offset) = within(port64, base, Smbus::LEN) {
                return Some(Hit::new(&mut self.smbus, offset, "smbus"));
            }
        }

        if let Some(igd) = self.functions.get(&IGD)
            && igd.header.command.get() & 1 != 0
        {
            let base = u64::from(igd.header.bar[1].get() & 0xfff8);
            if base != 0
                && let Some(offset) = within(port64, base, 8)
            {
                return Some(Hit::new(&mut self.gma, gma950::IO_INDEX + offset, "gma950"));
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
            0x3f6 => {
                return Some(Hit::new(&mut self.ata_primary, ata::CONTROL_OFFSET, "ata0"));
            }
            _ => {}
        }

        let (device, offset, name) = self.ports.lookup(port64)?;
        Some(Hit::new(device, offset, name.to_owned()))
    }
}
