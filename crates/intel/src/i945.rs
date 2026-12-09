//! Intel 945GM with an ICH7-M: what the two chips decode, and where.
//!
//! The chipset is the address decoder. A window such as the power management
//! I/O block has no fixed place; each access is decoded against the base and
//! enable registers as they are at that moment, as the hardware does.

use std::collections::BTreeMap;

use femu_bus::{AddressMap, Clock, Device, Hit, Latch, Line, Ram, Reg, Rom, Width};
use femu_pc::Chipset;
use femu_pc::ioapic::IoApic;
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pci::{Bdf, ConfigAddress, Function, Header, Identity, Route};

use crate::i801::Smbus;

const GIB4: u64 = 1 << 32;
/// The top of the flash is also decoded just below 1 MiB.
const LEGACY_FLASH: u64 = 0x2_0000;
/// What one count of a rank boundary register stands for. The datasheet says
/// 128 MiB; firmware that boots the real machine programs 32 MiB units.
const RANK_BOUNDARY_UNIT: u64 = 32 << 20;

pub const HOST_BRIDGE: Bdf = Bdf::new(0, 0, 0);
pub const LPC: Bdf = Bdf::new(0, 0x1f, 0);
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
    #[block(0x9d, len = 0x63)]
    pub specific_9d: Latch<0x63>,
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
    #[block(0x204, len = 0x3dfc)]
    pub high: Latch<0x3dfc>,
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
    #[block(0x50, len = 0xa0)]
    pub specific: Latch<0xa0>,
    #[reg(0xf0)]
    pub rcba: Reg<u32>,
}

/// The power management I/O block at PMBASE.
#[derive(Device, Default)]
pub struct PowerManagement {
    #[block(0x00, len = 0x30)]
    pub low: Latch<0x30>,
    /// Bit 0 enables SMIs at all; bit 5 enables the one the APM control
    /// port raises.
    #[reg(0x30)]
    pub smi_en: Reg<u32>,
    #[reg(0x34, mask = 0, w1c = 0xffff_ffff)]
    pub smi_sts: Reg<u32>,
    #[block(0x38, len = 0x48)]
    pub high: Latch<0x48>,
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
    pub pic: Pic,
    pub pit: Pit,
    pub ioapic: IoApic,
    epbar: Latch<0x1000>,
    dmibar: Latch<0x1000>,
    pub rcba: Latch<0x4000>,
    pub power_management: PowerManagement,
    pub apm: Apm,
    smi: bool,
    gpio: Latch<0x40>,
    pub smbus: Smbus,
    /// Devices at fixed I/O ports.
    pub ports: AddressMap,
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
                specific_9d: Latch::default(),
            },
            lpc: Lpc {
                header: Header::new(lpc),
                pmbase: Reg::default(),
                acpi_cntl: Reg::default(),
                gpiobase: Reg::default(),
                gpio_cntl: Reg::default(),
                specific: Latch::default(),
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
                high: Latch::default(),
            },
            ram: Ram::new(0),
            pit: Pit::new(clock, interrupts[0].clone()),
            pic: Pic::new(interrupts),
            ioapic: IoApic::default(),
            epbar: Latch::default(),
            dmibar: Latch::default(),
            rcba: Latch::default(),
            power_management: PowerManagement::default(),
            apm: Apm::default(),
            smi: false,
            gpio: Latch::default(),
            smbus: Smbus::default(),
            ports: AddressMap::new(),
        };
        chipset.host.reset();
        chipset.lpc.reset();
        chipset
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        let label = format!("pci {bdf}");
        let device: &mut dyn Device = match bdf {
            HOST_BRIDGE => &mut self.host,
            LPC => &mut self.lpc,
            _ => match self.functions.get_mut(&bdf) {
                Some(function) => function,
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

    /// Where the interrupt pins of the southbridge's own functions go in
    /// APIC mode, as the root complex registers are programmed now.
    ///
    /// Each device has a register naming the pin of every function (DxxIP)
    /// and one naming the PIRQ each pin drives (DxxIR); PIRQA to PIRQH are
    /// I/O APIC inputs 16 to 23. Functions behind bridges and the graphics
    /// device are not covered.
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
                    let pirq = pirqs >> (4 * pin) & 7;
                    routes.push(Route {
                        function: bdf,
                        pin: pin as u8,
                        gsi: 16 + pirq as u8,
                    });
                }
            }
        }
        routes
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

    /// The offset in RAM that `addr` decodes to, for a read or a write.
    fn ram_offset(&mut self, addr: u64, write: bool) -> Option<u64> {
        let top = self.ram_top();
        if addr >= top {
            return None;
        }
        self.ram.grow(top as usize);
        let attribute = match addr {
            // Legacy video memory is never RAM.
            0xa_0000..0xc_0000 => return None,
            0xf_0000..0x10_0000 => self.host.pam[0].get() >> 4,
            0xc_0000..0xf_0000 => {
                let segment = (addr - 0xc_0000) >> 14;
                self.host.pam[1 + segment as usize / 2].get() >> (segment % 2 * 4)
            }
            _ => return Some(addr),
        };
        // Bit 0 sends reads to RAM, bit 1 writes; the rest goes to the bus.
        let enabled = attribute & if write { 2 } else { 1 } != 0;
        enabled.then_some(addr)
    }
}

impl Chipset for I945Ich7 {
    fn peek(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        let source = if let Some(offset) = self.ram_offset(addr, false) {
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

    fn memory(&mut self, addr: u64, write: bool) -> Option<Hit<'_>> {
        if let Some(offset) = self.ram_offset(addr, write) {
            return Some(Hit::new(&mut self.ram, offset, "ram").quiet());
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

        // Memory-mapped configuration: 256, 128 or 64 MiB, one MiB per bus.
        let pciexbar = self.host.pciexbar.get();
        let size = 0x1000_0000u64 >> (pciexbar >> 1 & 3);
        let base = u64::from(pciexbar) & !(size - 1) & 0xf000_0000;
        if let Some(offset) = enabled(pciexbar).then(|| within(addr, base, size))? {
            let bdf = Bdf::new(
                (offset >> 20) as u8,
                (offset >> 15 & 0x1f) as u8,
                (offset >> 12 & 7) as u8,
            );
            return Some(self.config(bdf, offset & 0xfff));
        }
        None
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
        if self.lpc.acpi_cntl.get() & 0x80 != 0
            && let Some(offset) = within(port64, pmbase, 0x80)
        {
            return Some(Hit::new(&mut self.power_management, offset, "pm"));
        }
        let gpiobase = u64::from(self.lpc.gpiobase.get() & 0xffc0);
        if self.lpc.gpio_cntl.get() & 0x10 != 0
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

        // The legacy devices inside the southbridge.
        let offset = port64 & 1;
        match port {
            0x20 | 0x21 => return Some(Hit::new(&mut self.pic.master, offset, "pic master")),
            0xa0 | 0xa1 => return Some(Hit::new(&mut self.pic.slave, offset, "pic slave")),
            0x40..0x44 => return Some(Hit::new(&mut self.pit, port64 - 0x40, "pit")),
            0x61 => return Some(Hit::new(&mut self.pit, Pit::SYSTEM_CONTROL, "pit")),
            0xb2 | 0xb3 => return Some(Hit::new(&mut self.apm, port64 - 0xb2, "apm")),
            _ => {}
        }

        let (device, offset, name) = self.ports.lookup(port64)?;
        Some(Hit::new(device, offset, name.to_owned()))
    }
}
