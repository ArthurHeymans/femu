//! Intel 945GM with an ICH7-M: what the two chips decode, and where.
//!
//! The chipset is the address decoder. A window such as the power management
//! I/O block has no fixed place; each access is decoded against the base and
//! enable registers as they are at that moment, as the hardware does.

use std::borrow::Cow;
use std::collections::BTreeMap;

use femu_bus::{AddressMap, Device, Latch, Reg, Rom, Width};
use femu_pci::{Bdf, ConfigAddress, Function, Header, Identity};

use crate::i801::Smbus;

const GIB4: u64 = 1 << 32;
/// The top of the flash is also decoded just below 1 MiB.
const LEGACY_FLASH: u64 = 0x2_0000;

pub const HOST_BRIDGE: Bdf = Bdf::new(0, 0, 0);
pub const LPC: Bdf = Bdf::new(0, 0x1f, 0);
pub const SMBUS: Bdf = Bdf::new(0, 0x1f, 3);

/// The device an access reaches.
pub struct Hit<'a> {
    pub device: &'a mut dyn Device,
    pub offset: u64,
    /// What the access log calls the device.
    pub label: Cow<'static, str>,
    /// Plain memory and plumbing, which the access log leaves out.
    pub quiet: bool,
    /// Read-only memory: a write goes nowhere.
    pub rom: bool,
}

impl<'a> Hit<'a> {
    pub fn new(
        device: &'a mut dyn Device,
        offset: u64,
        label: impl Into<Cow<'static, str>>,
    ) -> Self {
        Self {
            device,
            offset,
            label: label.into(),
            quiet: false,
            rom: false,
        }
    }

    fn quiet(mut self) -> Self {
        self.quiet = true;
        self
    }
}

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
    #[block(0x50, len = 0xb0)]
    pub specific: Latch<0xb0>,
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
    mchbar: Latch<0x4000>,
    epbar: Latch<0x1000>,
    dmibar: Latch<0x1000>,
    rcba: Latch<0x4000>,
    power_management: Latch<0x80>,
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
    ) -> Self {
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
            mchbar: Latch::default(),
            epbar: Latch::default(),
            dmibar: Latch::default(),
            rcba: Latch::default(),
            power_management: Latch::default(),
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

    /// Code or data bytes at `addr` when it is plain memory.
    pub fn peek(&self, addr: u64, buf: &mut [u8]) -> usize {
        let Some(offset) = self.flash_offset(addr) else {
            return 0;
        };
        let source = &self.flash.bytes().expect("a ROM has bytes")[offset as usize..];
        let len = source.len().min(buf.len());
        buf[..len].copy_from_slice(&source[..len]);
        len
    }

    pub fn memory(&mut self, addr: u64) -> Option<Hit<'_>> {
        if let Some(offset) = self.flash_offset(addr) {
            let mut hit = Hit::new(&mut self.flash, offset, "flash").quiet();
            hit.rom = true;
            return Some(hit);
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

    pub fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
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

        let (device, offset, name) = self.ports.lookup(port64)?;
        Some(Hit::new(device, offset, name.to_owned()))
    }
}
