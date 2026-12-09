//! PCI configuration space: addresses, the configuration header and the
//! port-based access mechanism.

#![forbid(unsafe_code)]

use std::fmt;

use femu_bus::{Device, Latch, Reg, Width};

/// Bus, device and function.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Bdf {
    pub bus: u8,
    pub device: u8,
    pub function: u8,
}

impl Bdf {
    pub const fn new(bus: u8, device: u8, function: u8) -> Self {
        Self {
            bus,
            device,
            function,
        }
    }
}

impl fmt::Display for Bdf {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:02x}:{:02x}.{}", self.bus, self.device, self.function)
    }
}

/// Where the interrupt pin of one function ends up: its chipset PIRQ line,
/// APIC global system interrupt, and legacy 8259 PIC IRQ (if enabled).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Route {
    pub function: Bdf,
    /// 0 is INTA#.
    pub pin: u8,
    /// 0 is PIRQA, 7 is PIRQH.
    pub pirq: u8,
    pub gsi: u8,
    pub pic_irq: Option<u8>,
}

impl Route {
    /// Standard PCI-to-PCI bridge interrupt pin swizzling.
    pub const fn swizzle(child_pin: u8, child_device: u8) -> u8 {
        (child_pin + child_device) & 3
    }
}

impl fmt::Display for Route {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let pin = char::from(b'A' + self.pin);
        let pirq = char::from(b'A' + self.pirq);
        write!(
            f,
            "{} INT{pin}# -> PIRQ{pirq} -> GSI {}",
            self.function, self.gsi
        )?;
        if let Some(irq) = self.pic_irq {
            write!(f, " (PIC IRQ {irq})")?;
        }
        Ok(())
    }
}

/// What a function reports about itself and never changes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Identity {
    pub vendor: u16,
    pub device: u16,
    pub revision: u8,
    /// Base class, subclass and programming interface, as `0xBBSSPP`.
    pub class: u32,
    pub header_type: u8,
}

/// The first 64 bytes of a type 0 configuration space.
///
/// Base address registers are plain storage: sizing a BAR is not modelled.
#[derive(Device, Default)]
pub struct Header {
    #[reg(0x00, ro, reset = self.identity.vendor)]
    pub vendor: Reg<u16>,
    #[reg(0x02, ro, reset = self.identity.device)]
    pub device: Reg<u16>,
    #[reg(0x04, mask = 0x0547)]
    pub command: Reg<u16>,
    #[reg(0x06, w1c = 0xf900)]
    pub status: Reg<u16>,
    #[reg(0x08, ro, reset = u32::from(self.identity.revision) | self.identity.class << 8)]
    pub revision_class: Reg<u32>,
    #[reg(0x0c)]
    pub cache_line_size: Reg<u8>,
    #[reg(0x0d)]
    pub latency_timer: Reg<u8>,
    #[reg(0x0e, ro, reset = self.identity.header_type)]
    pub header_type: Reg<u8>,
    #[reg(0x10)]
    pub bar: [Reg<u32>; 6],
    #[reg(0x2c)]
    pub subsystem: Reg<u32>,
    #[reg(0x3c)]
    pub interrupt_line: Reg<u8>,
    #[reg(0x3d)]
    pub interrupt_pin: Reg<u8>,

    identity: Identity,
}

impl Header {
    pub fn new(identity: Identity) -> Self {
        let mut header = Self {
            identity,
            ..Self::default()
        };
        header.reset();
        header
    }
}

/// A function with nothing behind its device-specific registers: they hold
/// what firmware writes.
#[derive(Device)]
pub struct Function {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[block(0x40, len = 0xc0)]
    pub specific: Latch<0xc0>,
}

impl Function {
    pub fn new(identity: Identity) -> Self {
        Self {
            header: Header::new(identity),
            specific: Latch::default(),
        }
    }
}

/// Configuration mechanism #1: the address register at port CF8h. Data
/// accesses at CFCh to CFFh go to the register it selects.
///
/// As a [`Device`] it is the address register itself. Only a 32-bit access
/// reaches it; narrower ones belong to whatever else is decoded there.
#[derive(Debug, Default)]
pub struct ConfigAddress(u32);

impl ConfigAddress {
    pub const PORT: u16 = 0xcf8;
    pub const DATA: u16 = 0xcfc;

    /// The function and register a data access at `port` reaches, if the
    /// address register enables configuration cycles.
    pub fn target(&self, port: u16) -> Option<(Bdf, u64)> {
        let enabled = self.0 & 1 << 31 != 0;
        let bdf = Bdf::new(
            (self.0 >> 16) as u8,
            (self.0 >> 11 & 0x1f) as u8,
            (self.0 >> 8 & 7) as u8,
        );
        let register = u64::from(self.0 & 0xfc) + u64::from(port - Self::DATA);
        enabled.then_some((bdf, register))
    }
}

impl Device for ConfigAddress {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        self.0.into()
    }

    fn write(&mut self, _offset: u64, _width: Width, value: u64) {
        self.0 = value as u32 & 0x80ff_fffc;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mechanism_one_addresses_a_register() {
        let mut address = ConfigAddress::default();
        assert_eq!(address.target(0xcfc), None);
        address.write(0, Width::B4, 0x8000_f8f3);
        assert_eq!(address.target(0xcfe), Some((Bdf::new(0, 0x1f, 0), 0xf2)));
        assert_eq!(Bdf::new(0, 0x1f, 0).to_string(), "00:1f.0");
    }

    #[test]
    fn the_header_reports_its_identity_and_keeps_it() {
        let mut function = Function::new(Identity {
            vendor: 0x8086,
            device: 0x27b9,
            revision: 2,
            class: 0x06_01_00,
            header_type: 0x80,
        });
        function.write(0, Width::B4, 0);
        assert_eq!(function.read(0, Width::B4), 0x27b9_8086);
        assert_eq!(function.read(8, Width::B4), 0x0601_0002);
        assert_eq!(function.read(0xe, Width::B1), 0x80);
        function.write(0xf0, Width::B4, 0xfed1_c001);
        assert_eq!(function.read(0xf0, Width::B4), 0xfed1_c001);
        assert_eq!(function.name(0x04).as_deref(), Some("header.command"));
    }
}
