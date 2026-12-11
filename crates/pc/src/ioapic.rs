//! The I/O APIC: its registers, reached through an index and a data window.
//!
//! The redirection table holds what firmware and the operating system
//! program. Edge interrupts on unmasked entries are delivered; an edge on
//! a masked entry is ignored, as the 82093AA does, so an interrupt routed
//! to a pin the OS never enabled is lost as on hardware.

use femu_bus::{Device, Width};

/// Interrupt inputs, and so redirection table entries.
pub const PINS: usize = 24;
/// Version 20h, with the highest entry index in bits 23:16.
const VERSION: u32 = 0x20 | (PINS as u32 - 1) << 16;
/// An entry is masked after reset.
const MASKED: u64 = 1 << 16;
/// Delivery status and remote IRR are read-only; the rest is reserved.
const ENTRY_WRITABLE: u64 = 0xff00_0000_0001_afff;

/// Width of the `IOAPIC_ID` register field (bits 27:24 on Intel 82093AA,
/// bits 31:24 on AMD FCH/NBIO).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum IdWidth {
    Four,
    Eight,
}

impl IdWidth {
    const fn mask(self) -> u32 {
        match self {
            Self::Four => 0x0f00_0000,
            Self::Eight => 0xff00_0000,
        }
    }
}

pub struct IoApic {
    index: u8,
    id: u32,
    id_width: IdWidth,
    pub redirection: [u64; PINS],
    pending: u32,
}

impl Default for IoApic {
    fn default() -> Self {
        Self {
            index: 0,
            id: 0,
            id_width: IdWidth::Four,
            redirection: [MASKED; PINS],
            pending: 0,
        }
    }
}

impl IoApic {
    pub const LEN: u64 = 0x20;
    const INDEX: u64 = 0x00;
    const DATA: u64 = 0x10;

    /// An I/O APIC with an 8-bit ID field (`bits 31:24`, as on AMD FCH/NBIO).
    pub fn with_8bit_id() -> Self {
        Self {
            id_width: IdWidth::Eight,
            ..Self::default()
        }
    }

    /// Returns the current raw `IOAPIC_ID` register value.
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Programs the raw `IOAPIC_ID` register value (masked by `id_width`).
    pub fn set_id(&mut self, value: u32) {
        self.id = value & self.id_width.mask();
    }

    /// An edge on interrupt input pin (`0..PINS`).
    pub fn raise(&mut self, pin: u8) {
        if usize::from(pin) < PINS && self.redirection[usize::from(pin)] & MASKED == 0 {
            self.pending |= 1u32 << pin;
        }
    }

    /// True when at least one unmasked pin has a pending interrupt with a valid vector.
    pub fn pending(&self) -> bool {
        (0..PINS).any(|pin| {
            (self.pending & (1u32 << pin)) != 0
                && (self.redirection[pin] & MASKED) == 0
                && (self.redirection[pin] & 0xff) >= 0x20
        })
    }

    /// Acknowledges the lowest-numbered pending unmasked pin and returns its vector.
    pub fn acknowledge(&mut self) -> Option<u8> {
        for pin in 0..PINS {
            let bit = 1u32 << pin;
            if (self.pending & bit) != 0
                && (self.redirection[pin] & MASKED) == 0
                && (self.redirection[pin] & 0xff) >= 0x20
            {
                self.pending &= !bit;
                return Some((self.redirection[pin] & 0xff) as u8);
            }
        }
        None
    }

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
            (Self::DATA, 0, _) => self.id = value as u32 & self.id_width.mask(),
            (Self::DATA, _, Some((pin, shift))) => {
                let writable = ENTRY_WRITABLE & 0xffff_ffff << shift;
                let entry = &mut self.redirection[pin];
                *entry = *entry & !writable | value << shift & writable;
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        let id_width = self.id_width;
        *self = Self {
            id_width,
            ..Self::default()
        };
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

    #[test]
    fn raises_and_acknowledges_unmasked_pin() {
        let mut apic = IoApic::default();
        apic.raise(22);
        assert!(!apic.pending(), "masked pin stays quiet");
        assert_eq!(apic.acknowledge(), None);

        // Unmask pin 22 with vector 0x56: the earlier edge was lost.
        apic.write(0x00, Width::B1, 0x10 + 22 * 2);
        apic.write(0x10, Width::B4, 0x56);
        assert!(!apic.pending(), "an edge on a masked pin is ignored");
        apic.raise(22);
        assert!(apic.pending());
        assert_eq!(apic.acknowledge(), Some(0x56));
        assert!(!apic.pending());
    }

    #[test]
    fn id_width_matches_controller_variant() {
        let mut intel = IoApic::default();
        intel.write(0x00, Width::B1, 0);
        intel.write(0x10, Width::B4, 0x2100_0000);
        assert_eq!(intel.read(0x10, Width::B4), 0x0100_0000);

        let mut amd = IoApic::with_8bit_id();
        amd.write(0x00, Width::B1, 0);
        amd.write(0x10, Width::B4, 0x2100_0000);
        assert_eq!(amd.read(0x10, Width::B4), 0x2100_0000);
    }
}
