//! Intel 945GM with an ICH7-M: what the two chips decode, and where.
//!
//! The chipset is the address decoder. A window such as the power management
//! I/O block has no fixed place; each access is decoded against the base and
//! enable registers as they are at that moment, as the hardware does.

use std::collections::BTreeMap;

use femu_bus::{AddressMap, Clock, Device, Hit, Latch, Line, Ram, Reg, Rom, Width};
use femu_pc::ata::{self, AtaChannel};
use femu_pc::cmos::Cmos;
use femu_pc::ec::AcpiEc;
use femu_pc::i8042::I8042;
use femu_pc::ioapic::IoApic;
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pc::{Access, Chipset};
use femu_pci::{Bdf, ConfigAddress, Function, Header, Identity, Route};
use tock_registers::register_bitfields;

use crate::gma950::{self, Gma950};
use crate::i801::Smbus;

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

pub const PEG: Bdf = Bdf::new(0, 1, 0);
pub const IGD: Bdf = Bdf::new(0, 2, 0);

const GIB4: u64 = 1 << 32;
/// The top of the flash is also decoded just below 1 MiB.
const LEGACY_FLASH: u64 = 0x2_0000;
/// What one count of a rank boundary register stands for. The datasheet says
/// 128 MiB; firmware that boots the real machine programs 32 MiB units.
const RANK_BOUNDARY_UNIT: u64 = 32 << 20;

pub const HOST_BRIDGE: Bdf = Bdf::new(0, 0, 0);
pub const LPC: Bdf = Bdf::new(0, 0x1f, 0);
pub const SATA: Bdf = Bdf::new(0, 0x1f, 2);
pub const SMBUS: Bdf = Bdf::new(0, 0x1f, 3);

/// The offset of `addr` in a window of `len` bytes at `base`.
fn within(addr: u64, base: u64, len: u64) -> Option<u64> {
    addr.checked_sub(base).filter(|offset| *offset < len)
}

/// Host bridge, device 0 function 0.
#[derive(Device)]
pub struct HostBridge {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[reg(0x40)]
    pub epbar: Reg<u32>,
    #[reg(0x44)]
    pub mchbar: Reg<u32>,
    #[reg(0x48)]
    pub pciexbar: Reg<u32>,
    #[reg(0x4c)]
    pub dmibar: Reg<u32>,
    #[block(0x50, len = 0x40)]
    pub specific: Latch<0x40>,
    /// Programmable attribute maps: which of the segments from C0000h to
    /// FFFFFh read from and write to RAM.
    #[reg(0x90)]
    pub pam: [Reg<u8>; 7],
    #[block(0x97, len = 5)]
    pub specific_97: Latch<5>,
    /// Top of low usable RAM, in bits 7:3 as address bits 31:27.
    #[reg(0x9c, mask = 0xf8, reset = 0x08)]
    pub tolud: Reg<u8>,
    /// System management RAM control. D_LCK freezes this register and ESMRAMC
    /// until reset and clears D_OPEN.
    #[reg(0x9d, mask = 0x78, reset = 0x02, lock = self.smram_locked(), write = Self::smramc_written)]
    pub smramc: Reg<u8, SMRAMC::Register>,
    /// Extended system management RAM control (TSEG size and enable).
    #[reg(0x9e, mask = 0x87, w1c = 0x40, reset = 0x38, lock = self.smram_locked())]
    pub esmramc: Reg<u8, ESMRAMC::Register>,
    #[block(0x9f, len = 0x61)]
    pub specific_9f: Latch<0x61>,
}

impl HostBridge {
    fn smram_locked(&self) -> bool {
        self.smramc.is_set(SMRAMC::D_LCK)
    }

    fn smramc_written(&mut self, _old: u8) {
        if self.smramc.is_set(SMRAMC::D_LCK) {
            self.smramc.modify(SMRAMC::D_OPEN::CLEAR);
        }
    }

    fn tseg_size(&self) -> u64 {
        if !self.esmramc.is_set(ESMRAMC::T_EN) {
            return 0;
        }
        match self.esmramc.read_as_enum(ESMRAMC::TSEG_SZ) {
            Some(ESMRAMC::TSEG_SZ::Value::OneMiB) => 1 << 20,
            Some(ESMRAMC::TSEG_SZ::Value::TwoMiB) => 2 << 20,
            Some(ESMRAMC::TSEG_SZ::Value::EightMiB) => 8 << 20,
            _ => 0,
        }
    }
}

/// The memory controller registers at MCHBAR.
#[derive(Device)]
pub struct Mchbar {
    #[block(0x000, len = 0x100)]
    pub low: Latch<0x100>,
    /// Channel 0 rank boundaries: the top of each rank, cumulative.
    #[reg(0x100)]
    pub c0drb: [Reg<u8>; 4],
    #[block(0x104, len = 0x7c)]
    pub channel0: Latch<0x7c>,
    #[reg(0x180)]
    pub c1drb: [Reg<u8>; 4],
    #[block(0x184, len = 0x7c)]
    pub channel1: Latch<0x7c>,
    /// DRAM channel control. Bits 1:0 select how the channels are combined.
    #[reg(0x200)]
    pub dcc: Reg<u32>,
    #[block(0x204, len = 0xf4)]
    pub mid_lo: Latch<0xf4>,
    /// Receive-enable mode and strobe sampling status (bits 16/17 ch0, 18/19 ch1).
    #[reg(0x2f8, read = Self::read_rcvenmt)]
    pub rcvenmt: Reg<u32>,
    #[block(0x2fc, len = 0x904)]
    pub mid_hi: Latch<0x904>,
    /// Clock configuration: bits 2:0 = FSB strap (3 = 667 MHz on mobile 945GM),
    /// bits 6:4 = memory clock (4 = DDR2-667).
    #[reg(0xc00, reset = 0x43)]
    pub clkcfg: Reg<u32>,
    #[block(0xc04, len = 0x33fc)]
    pub high: Latch<0x33fc>,
}

impl Mchbar {
    /// Synthesizes DQS preamble/burst strobe sampling bits from the programmed
    /// coarse (`C0DRT1`/`C1DRT1` byte +3) and medium (`RCVENMT` bits 3:0) delays.
    fn read_rcvenmt(&mut self) -> u32 {
        let base = self.rcvenmt.get() & !0x000f_0000;
        let ch0_coarse = (self.channel0.read(0x117 - 0x104, Width::B1) & 0x0f) as u8;
        let ch1_coarse = (self.channel1.read(0x197 - 0x184, Width::B1) & 0x0f) as u8;
        let ch0_mc = (ch0_coarse << 2) | ((base >> 2) & 3) as u8;
        let ch1_mc = (ch1_coarse << 2) | (base & 3) as u8;
        let sample = |mc: u8, low_bit: u32, high_bit: u32| -> u32 {
            if mc >= 0x14 {
                1 << high_bit
            } else if mc >= 0x08 {
                1 << low_bit
            } else {
                0
            }
        };
        base | sample(ch0_mc, 16, 17) | sample(ch1_mc, 18, 19)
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

    written: bool,
}

impl Apm {
    fn control_written(&mut self, _old: u8) {
        self.written = true;
    }
}

/// A function that is not there: configuration reads return all ones.
struct Absent;

impl Device for Absent {
    fn read(&mut self, _offset: u64, width: Width) -> u64 {
        width.mask()
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}
}

pub struct I945Ich7 {
    flash: Rom,
    config_address: ConfigAddress,
    pub host: HostBridge,
    pub lpc: Lpc,
    functions: BTreeMap<Bdf, Function>,
    absent: Absent,
    pub mchbar: Mchbar,
    ram: Ram,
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
    epbar: Latch<0x1000>,
    dmibar: Latch<0x1000>,
    pub rcba: Latch<0x4000>,
    pub power_management: PowerManagement,
    pub apm: Apm,
    smi: bool,
    gpio: Latch<0x40>,
    pub smbus: Smbus,
    pub gma: Gma950,
    /// PCIe graphics port (00:01.0) extended config when enabled via DEVEN.D1EN.
    peg_ext: Latch<0x400>,
    /// Devices at fixed I/O ports.
    pub ports: AddressMap,
    /// Board-specific MMIO devices (e.g. ThinkPad LPC security EEPROM).
    pub mmio: AddressMap,
}

impl I945Ich7 {
    /// `functions` are the PCI functions on the board besides the host and
    /// LPC bridges, which get `host` and `lpc` as their identities.
    pub fn new(
        flash: Vec<u8>,
        host: Identity,
        lpc: Identity,
        functions: impl IntoIterator<Item = (Bdf, Identity)>,
        clock: Clock,
    ) -> Self {
        let interrupts: [Line; 16] = std::array::from_fn(|_| Line::new());
        let mut chipset = Self {
            flash: Rom::new(flash),
            config_address: ConfigAddress::default(),
            host: HostBridge {
                header: Header::new(host),
                epbar: Reg::default(),
                mchbar: Reg::default(),
                pciexbar: Reg::default(),
                dmibar: Reg::default(),
                specific: Latch::default(),
                pam: Default::default(),
                specific_97: Latch::default(),
                tolud: Reg::default(),
                smramc: Reg::default(),
                esmramc: Reg::default(),
                specific_9f: Latch::default(),
            },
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
            absent: Absent,
            mchbar: Mchbar {
                low: Latch::default(),
                c0drb: Default::default(),
                channel0: Latch::default(),
                c1drb: Default::default(),
                channel1: Latch::default(),
                dcc: Reg::default(),
                mid_lo: Latch::default(),
                rcvenmt: Reg::default(),
                mid_hi: Latch::default(),
                clkcfg: Reg::default(),
                high: Latch::default(),
            },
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
            epbar: Latch::default(),
            dmibar: Latch::default(),
            rcba: Latch::default(),
            power_management: PowerManagement::new(clock),
            apm: Apm::default(),
            smi: false,
            gpio: Latch::default(),
            smbus: Smbus::default(),
            gma: Gma950::default(),
            peg_ext: Latch::default(),
            ports: AddressMap::new(),
            mmio: AddressMap::new(),
        };
        chipset.host.reset();
        chipset.lpc.reset();
        chipset.mchbar.reset();
        if let Some(igd) = chipset.functions.get_mut(&IGD) {
            igd.header.set_mmio_bar(0, 512 * 1024); // MMADR
            igd.header.set_io_bar(1, 8); // IOBAR
            igd.header.set_mmio_bar_flags(2, 256 * 1024 * 1024, 0x08); // GMADR (prefetchable)
            igd.header.set_mmio_bar(3, 256 * 1024); // GTTADR
        }
        if let Some(hda) = chipset.functions.get_mut(&Bdf::new(0, 0x1b, 0)) {
            hda.header.set_mmio_bar(0, 16 * 1024);
        }
        for func in 0..4 {
            if let Some(uhci) = chipset.functions.get_mut(&Bdf::new(0, 0x1d, func)) {
                uhci.header.set_io_bar(4, 32);
            }
        }
        if let Some(ehci) = chipset.functions.get_mut(&Bdf::new(0, 0x1d, 7)) {
            ehci.header.set_mmio_bar(0, 1024);
        }
        if let Some(ide) = chipset.functions.get_mut(&Bdf::new(0, 0x1f, 1)) {
            ide.header.set_io_bar(0, 8);
            ide.header.set_io_bar(1, 4);
            ide.header.set_io_bar(2, 8);
            ide.header.set_io_bar(3, 4);
            ide.header.set_io_bar(4, 16);
        }
        if let Some(smbus) = chipset.functions.get_mut(&SMBUS) {
            smbus.header.set_io_bar(4, 32);
        }
        if let Some(sata) = chipset.functions.get_mut(&SATA) {
            sata.header.set_io_bar(0, 8);
            sata.header.set_io_bar(1, 4);
            sata.header.set_io_bar(2, 8);
            sata.header.set_io_bar(3, 4);
            sata.header.set_io_bar(4, 16);
        }
        chipset
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        let label = format!("pci {bdf}");
        if bdf == PEG && self.host.specific.read(0x04, Width::B1) & 2 != 0 && register < 0x400 {
            return Hit::new(&mut self.peg_ext, register, label);
        }
        let device: &mut dyn Device = match bdf {
            HOST_BRIDGE => &mut self.host,
            LPC => &mut self.lpc,
            _ => match self.functions.get_mut(&bdf) {
                Some(function) => {
                    // ICH7-M SATA PCS (0x92): bits 7:4 report port-present status
                    // (P0P/P1P = primary master/slave, P2P/P3P = secondary master/slave).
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
        // Extended configuration space is not modelled.
        if register < 0x100 {
            Hit::new(device, register, label)
        } else {
            Hit::new(&mut self.absent, register, format!("{label} (extended)"))
        }
    }

    /// The offset in the flash image that `addr` decodes to.
    fn flash_offset(&self, addr: u64) -> Option<u64> {
        let len = self.flash.len() as u64;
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

    /// RCBA `DxxIR` offset for a southbridge device (27..=31).
    fn device_ir_offset(device: u8) -> Option<u64> {
        match device {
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
        /// Device, and the offsets of its DxxIP and DxxIR in RCBA.
        const DEVICES: [(u8, u64, u64); 5] = [
            (27, 0x3110, 0x3148),
            (28, 0x310c, 0x3146),
            (29, 0x3108, 0x3144),
            (30, 0x3104, 0x3142),
            (31, 0x3100, 0x3140),
        ];
        let mut routes = Vec::new();
        // Northbridge integrated graphics (00:02.0) drives INTA# -> PIRQA.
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
                // A pin field is 0 for none, 1 to 4 for INTA# to INTD#.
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

    /// Computes where an interrupt pin of a device behind a bus-0 southbridge
    /// bridge (`00:1c.x` PCIe root ports or `00:1e.0` PCI bridge) routes after
    /// standard PCI pin swizzling.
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
        // PCIe root ports (00:1c.f) rotate by function number as well as slot.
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

    /// How much RAM the memory controller decodes: up to the highest rank
    /// boundary, and no further than the top of low usable RAM. Nothing
    /// before firmware has programmed the boundaries.
    fn ram_top(&self) -> u64 {
        let top = |ranks: &[Reg<u8>; 4]| ranks.iter().map(|r| u64::from(r.get())).max();
        let channel0 = top(&self.mchbar.c0drb).unwrap_or(0);
        let channel1 = top(&self.mchbar.c1drb).unwrap_or(0);
        // Interleaved channels each count their own ranks; otherwise the
        // second channel continues where the first ends.
        let ranks = if self.mchbar.dcc.get() & 3 == 2 {
            channel0 + channel1
        } else {
            channel0.max(channel1)
        };
        let tolud = u64::from(self.host.tolud.get() & 0xf8) << 24;
        (ranks * RANK_BOUNDARY_UNIT).min(tolud)
    }

    /// TSEG address range `[base, top)` when TSEG is enabled, sitting just
    /// below IGD stolen memory (BSM at 00:02.0 offset 5Ch) or TOLUD.
    fn tseg_range(&mut self) -> Option<(u64, u64)> {
        let size = self.host.tseg_size();
        if size == 0 {
            return None;
        }
        let tolud = u64::from(self.host.tolud.get() & 0xf8) << 24;
        // BSM sits at config offset 5Ch (offset 1Ch inside Function::specific).
        let bsm = self
            .functions
            .get_mut(&IGD)
            .map(|igd| igd.specific.read(0x1c, Width::B4) & 0xfff0_0000)
            .unwrap_or(0);
        let top = if bsm != 0 && bsm < tolud { bsm } else { tolud };
        let base = top.checked_sub(size)?;
        Some((base, top))
    }

    /// The offset in RAM that `addr` decodes to, for a read, write, or fetch.
    fn ram_offset(&mut self, addr: u64, access: Access) -> Option<u64> {
        let top = self.ram_top();
        if addr >= top {
            return None;
        }
        self.ram.grow(top as usize);

        let smram_enabled = self.host.smramc.is_set(SMRAMC::G_SMRAME);
        let smram_open = self.host.smramc.is_set(SMRAMC::D_OPEN);
        let smram_closed = self.host.smramc.is_set(SMRAMC::D_CLS);

        if (0xa_0000..0xc_0000).contains(&addr) {
            // Legacy video memory unless compatible SMRAM is enabled and allowed.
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
            && let Some((base, limit)) = self.tseg_range()
            && (base..limit).contains(&addr)
        {
            let allowed = access.smm || (smram_open && !smram_closed);
            return allowed.then_some(addr);
        }

        let attribute = match addr {
            0xf_0000..0x10_0000 => self.host.pam[0].get() >> 4,
            0xc_0000..0xf_0000 => {
                let segment = (addr - 0xc_0000) >> 14;
                self.host.pam[1 + segment as usize / 2].get() >> (segment % 2 * 4)
            }
            _ => return Some(addr),
        };
        // Bit 0 sends reads to RAM, bit 1 writes; the rest goes to the bus.
        let enabled = attribute & if access.write { 2 } else { 1 } != 0;
        enabled.then_some(addr)
    }
}

impl Chipset for I945Ich7 {
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        let source = if let Some(offset) = self.ram_offset(addr, access) {
            &self.ram.bytes().expect("RAM has bytes")[offset as usize..]
        } else if let Some(offset) = self.flash_offset(addr) {
            &self.flash.bytes().expect("a ROM has bytes")[offset as usize..]
        } else {
            return 0;
        };
        let len = source.len().min(buf.len());
        buf[..len].copy_from_slice(&source[..len]);
        len
    }

    fn tick(&mut self) {
        self.pit.tick();
    }

    fn interrupt_pending(&mut self) -> bool {
        self.pic.pending()
    }

    fn take_smi(&mut self) -> bool {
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

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.pic.acknowledge()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        if let Some(offset) = self.ram_offset(addr, access) {
            return Some(Hit::new(&mut self.ram, offset, "ram").quiet());
        }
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

        // Each of these has its enable in bit 0 of the base register.
        let enabled = |base: u32| base & 1 != 0;
        let (mchbar, epbar, dmibar) = (
            self.host.mchbar.get(),
            self.host.epbar.get(),
            self.host.dmibar.get(),
        );
        let rcba = self.lpc.rcba.get();
        let window = |base: u32, align: u32, len: u64| {
            enabled(base).then(|| within(addr, u64::from(base & !(align - 1)), len))?
        };
        if let Some(offset) = window(rcba, 0x4000, 0x4000) {
            return Some(Hit::new(&mut self.rcba, offset, "rcba"));
        }
        if let Some(offset) = window(mchbar, 0x4000, 0x4000) {
            return Some(Hit::new(&mut self.mchbar, offset, "mchbar"));
        }
        if let Some(offset) = window(epbar, 0x1000, 0x1000) {
            return Some(Hit::new(&mut self.epbar, offset, "epbar"));
        }
        if let Some(offset) = window(dmibar, 0x1000, 0x1000) {
            return Some(Hit::new(&mut self.dmibar, offset, "dmibar"));
        }

        // The I/O APIC is decoded once APIC enable (bit 0 of the other
        // interrupt control register, RCBA 31FFh) is set.
        if self.rcba.read(0x31ff, Width::B1) & 1 != 0
            && let Some(offset) = within(addr, 0xfec0_0000, IoApic::LEN)
        {
            return Some(Hit::new(&mut self.ioapic, offset, "ioapic"));
        }

        // Integrated graphics (00:02.0) BAR 0: 512 KiB MMIO display registers.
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

        // Memory-mapped configuration: 256, 128 or 64 MiB, one MiB per bus.
        let pciexbar = self.host.pciexbar.get();
        let size = 0x1000_0000u64 >> (pciexbar >> 1 & 3);
        let base = u64::from(pciexbar) & !(size - 1) & 0xf000_0000;
        if enabled(pciexbar)
            && let Some(offset) = within(addr, base, size)
        {
            let bdf = Bdf::new(
                (offset >> 20) as u8,
                (offset >> 15 & 0x1f) as u8,
                (offset >> 12 & 7) as u8,
            );
            return Some(self.config(bdf, offset & 0xfff));
        }

        let (device, offset, name) = self.mmio.lookup(addr)?;
        Some(Hit::new(device, offset, name.to_owned()))
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.config_address, 0, "pci address").quiet());
        }
        if (ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port) {
            let (bdf, register) = self.config_address.target(port)?;
            return Some(self.config(bdf, register));
        }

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

        // The SMBus function places its registers with BAR 4 and enables
        // them with HST_EN in its host configuration register (40h).
        if let Some(function) = self.functions.get_mut(&SMBUS) {
            let base = u64::from(function.header.bar[4].get() & 0xffe0);
            let enabled = function.header.command.get() & 1 != 0
                && function.specific.read(0, Width::B1) & 1 != 0;
            if enabled && let Some(offset) = within(port64, base, Smbus::LEN) {
                return Some(Hit::new(&mut self.smbus, offset, "smbus"));
            }
        }

        // Integrated graphics (00:02.0) BAR 1: 8-byte I/O index/data window.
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

        // SATA/IDE (00:1f.2) native I/O BARs 0..4 (command/control + BMIDE).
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

        // The legacy devices inside the southbridge.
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

#[cfg(test)]
mod tests {
    use super::*;

    fn id(device: u16) -> Identity {
        Identity {
            vendor: 0x8086,
            device,
            revision: 0,
            class: 0,
            header_type: 0,
        }
    }

    fn test_chipset() -> I945Ich7 {
        let mut chipset = I945Ich7::new(vec![0; 0x1000], id(0x27a0), id(0x27b9), [], Clock::new());
        // 128 MiB of RAM: rank 0 boundary = 4 * 32 MiB, TOLUD = 128 MiB (0x08).
        chipset.mchbar.c0drb[0].set(4);
        chipset.host.tolud.set(0x08);
        chipset
    }

    #[test]
    fn smram_lock_clears_open_and_freezes_smramc_and_esmramc() {
        let mut chipset = test_chipset();
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x02);
        assert_eq!(chipset.host.read(0x9e, Width::B1), 0x38);

        // Configure 2 MiB TSEG and open SMRAM.
        chipset.host.write(0x9e, Width::B1, 0x03);
        assert_eq!(chipset.host.read(0x9e, Width::B1) & 0x07, 0x03);
        chipset.host.write(0x9d, Width::B1, 0x4a); // D_OPEN | G_SMRAME | Legacy
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x4a);

        // Locking with D_OPEN still set in the write must clear D_OPEN.
        chipset.host.write(0x9d, Width::B1, 0x5a); // D_OPEN | D_LCK | G_SMRAME | Legacy
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x1a);

        // Subsequent writes to SMRAMC and ESMRAMC are ignored until reset.
        chipset.host.write(0x9d, Width::B1, 0x4a);
        chipset.host.write(0x9e, Width::B1, 0x00);
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x1a);
        assert_eq!(chipset.host.read(0x9e, Width::B1) & 0x07, 0x03);

        chipset.host.reset();
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x02);
        assert_eq!(chipset.host.read(0x9e, Width::B1), 0x38);
    }

    #[test]
    fn smram_enforcement_gates_abseg_and_tseg_by_smm_mode() {
        let mut chipset = test_chipset();
        let abseg = 0xa_0000;
        let tseg = (128 << 20) - (2 << 20); // 2 MiB below 128 MiB TOLUD
        let normal = Access::default();
        let smm = Access {
            smm: true,
            ..Access::default()
        };

        // Initially G_SMRAME=0: ABSEG is legacy video (not RAM), TSEG is normal RAM.
        chipset.host.write(0x9e, Width::B1, 0x03); // 2 MiB TSEG enabled
        assert!(chipset.memory(abseg, normal).is_none());
        assert!(chipset.memory(tseg, normal).is_some());

        // Open SMRAM: non-SMM writes reach both ABSEG and TSEG.
        chipset.host.write(0x9d, Width::B1, 0x4a);
        chipset
            .memory(
                tseg,
                Access {
                    write: true,
                    ..normal
                },
            )
            .expect("open TSEG writable")
            .device
            .write(tseg, Width::B4, 0xdead_beef);
        assert!(chipset.memory(abseg, normal).is_some());

        // Lock SMRAM: non-SMM accesses are rejected; SMM accesses still reach RAM.
        chipset.host.write(0x9d, Width::B1, 0x1a);
        assert!(chipset.memory(abseg, normal).is_none());
        assert!(chipset.memory(tseg, normal).is_none());
        let mut buf = [0u8; 4];
        assert_eq!(chipset.peek(tseg, normal, &mut buf), 0);
        assert_eq!(chipset.peek(tseg, smm, &mut buf), 4);
        assert_eq!(u32::from_le_bytes(buf), 0xdead_beef);
        assert!(chipset.memory(abseg, smm).is_some());
    }
}
