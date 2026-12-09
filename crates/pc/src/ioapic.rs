//! The I/O APIC: its registers, reached through an index and a data window.
//!
//! The redirection table holds what firmware and the operating system
//! program. Interrupts are not yet delivered through it.

use femu_bus::{Device, Width};

/// Interrupt inputs, and so redirection table entries.
pub const PINS: usize = 24;
/// Version 20h, with the highest entry index in bits 23:16.
const VERSION: u32 = 0x20 | (PINS as u32 - 1) << 16;
/// An entry is masked after reset.
const MASKED: u64 = 1 << 16;
/// Delivery status and remote IRR are read-only; the rest is reserved.
const ENTRY_WRITABLE: u64 = 0xff00_0000_0001_afff;

pub struct IoApic {
    index: u8,
    id: u32,
    pub redirection: [u64; PINS],
}

impl Default for IoApic {
    fn default() -> Self {
        Self {
            index: 0,
            id: 0,
            redirection: [MASKED; PINS],
        }
    }
}

impl IoApic {
    pub const LEN: u64 = 0x20;
    const INDEX: u64 = 0x00;
    const DATA: u64 = 0x10;

    /// The redirection entry and which half of it `index` selects.
    fn entry(index: u8) -> Option<(usize, u32)> {
        let offset = usize::from(index.checked_sub(0x10)?);
        (offset / 2 < PINS).then_some((offset / 2, (offset % 2 * 32) as u32))
    }
}

impl Device for IoApic {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match (offset, self.index, Self::entry(self.index)) {
            (Self::INDEX, ..) => self.index.into(),
            (Self::DATA, 0, _) => self.id.into(),
            (Self::DATA, 1, _) => VERSION.into(),
            (Self::DATA, _, Some((pin, shift))) => self.redirection[pin] >> shift & 0xffff_ffff,
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match (offset, self.index, Self::entry(self.index)) {
            (Self::INDEX, ..) => self.index = value as u8,
            (Self::DATA, 0, _) => self.id = value as u32 & 0x0f00_0000,
            (Self::DATA, _, Some((pin, shift))) => {
                let writable = ENTRY_WRITABLE & 0xffff_ffff << shift;
                let entry = &mut self.redirection[pin];
                *entry = *entry & !writable | value << shift & writable;
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match (offset, Self::entry(self.index)) {
            (Self::INDEX, _) => Some("index".into()),
            (Self::DATA, Some((pin, 0))) => Some(format!("redirection[{pin}].low")),
            (Self::DATA, Some((pin, _))) => Some(format!("redirection[{pin}].high")),
            (Self::DATA, None) => Some(format!("register[{:#x}]", self.index)),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registers_are_reached_through_the_index() {
        let mut apic = IoApic::default();
        apic.write(0x00, Width::B1, 1);
        assert_eq!(apic.read(0x10, Width::B4), 0x0017_0020);
        apic.write(0x10, Width::B4, 0xffff_ffff);
        assert_eq!(apic.read(0x10, Width::B4), 0x0017_0020, "read-only");

        // Pin 2: both halves, with the read-only bits left alone.
        apic.write(0x00, Width::B1, 0x14);
        assert_eq!(
            apic.read(0x10, Width::B4),
            0x0001_0000,
            "masked after reset"
        );
        apic.write(0x10, Width::B4, 0xffff_ffff);
        apic.write(0x00, Width::B1, 0x15);
        apic.write(0x10, Width::B4, 0x0100_0000);
        assert_eq!(apic.redirection[2], 0x0100_0000_0001_afff);
        assert_eq!(apic.name(0x10).as_deref(), Some("redirection[2].high"));
    }
}
