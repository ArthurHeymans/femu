//! The I/O APIC: its registers, reached through an index and a data window.
//!
//! The redirection table holds what firmware and the operating system
//! program. Edge interrupts on unmasked entries are delivered; an edge on
//! a masked entry is ignored, as the 82093AA does, so an interrupt routed
//! to a pin the OS never enabled is lost as on hardware.

use femu_bus::{Device, Width};

/// Default interrupt inputs (standard 82093AA / FCH IO-APIC).
pub const PINS: usize = 24;
/// Maximum supported interrupt inputs (32 for AMD NBIO, 120 for Intel PCH IO-APICs).
pub const MAX_PINS: usize = 120;
/// An entry is masked after reset.
const MASKED: u64 = 1 << 16;
/// Trigger mode bit in a redirection entry (0 = edge, 1 = level).
const LEVEL_TRIGGERED: u64 = 1 << 15;
/// Remote IRR status bit in a redirection entry (read-only, set while level IRQ in service).
const REMOTE_IRR: u64 = 1 << 14;
/// Delivery status and remote IRR are read-only; the rest is reserved.
const ENTRY_WRITABLE: u64 = 0xff00_0000_0001_afff;
/// The extended destination ID (bits 55:48) of an Intel ICH9 and later
/// I/O APIC. Under VT-d interrupt remapping it carries bit 48, the
/// remappable format, and the low bits of the interrupt index.
const EXTENDED_DESTINATION: u64 = 0x00ff_0000_0000_0000;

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

/// Whether `IOAPICVER[23:16]` (max redirection entry) can still be programmed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Redirection {
    Fixed,
    WriteOnce,
    Locked,
}

pub struct IoApic {
    index: u8,
    id: u32,
    id_width: IdWidth,
    pins: usize,
    redirection_policy: Redirection,
    /// The redirection entry bits software can write.
    entry_writable: u64,
    pub redirection: [u64; MAX_PINS],
    /// Latched pending edge interrupts.
    pending: u128,
    /// Current asserted level of each input pin.
    line_level: u128,
    /// Level-triggered interrupts currently in service awaiting LAPIC EOI.
    remote_irr: u128,
}

impl Default for IoApic {
    fn default() -> Self {
        Self {
            index: 0,
            id: 0,
            id_width: IdWidth::Four,
            pins: PINS,
            redirection_policy: Redirection::Fixed,
            entry_writable: ENTRY_WRITABLE,
            redirection: [MASKED; MAX_PINS],
            pending: 0,
            line_level: 0,
            remote_irr: 0,
        }
    }
}

impl IoApic {
    pub const LEN: u64 = 0x50;
    const INDEX: u64 = 0x00;
    const DATA: u64 = 0x10;
    const EOI: u64 = 0x40;

    /// An I/O APIC with an 8-bit ID field (`bits 31:24`, as on AMD FCH/NBIO).
    pub fn with_8bit_id() -> Self {
        Self::with_8bit_id_and_pins(PINS)
    }

    /// An I/O APIC with an 8-bit ID field and `pins` inputs (`1..=120`).
    pub fn with_8bit_id_and_pins(pins: usize) -> Self {
        assert!((1..=MAX_PINS).contains(&pins));
        Self {
            id_width: IdWidth::Eight,
            pins,
            ..Self::default()
        }
    }

    /// An Intel PCH I/O APIC with an 8-bit ID field and write-once `IOAPICVER[23:16]`
    /// (allowing firmware to configure up to 120 redirection entries on 100-series+ PCH).
    pub fn with_intel_pch() -> Self {
        Self {
            id_width: IdWidth::Eight,
            redirection_policy: Redirection::WriteOnce,
            ..Self::default()
        }
    }

    /// Makes the extended destination ID (redirection entry bits 55:48)
    /// writable, as on an Intel ICH9 or later I/O APIC.
    pub fn with_extended_destination(mut self) -> Self {
        self.entry_writable |= EXTENDED_DESTINATION;
        self
    }

    /// Returns the current raw `IOAPIC_ID` register value.
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Programs the raw `IOAPIC_ID` register value (masked by `id_width`).
    pub fn set_id(&mut self, value: u32) {
        self.id = value & self.id_width.mask();
    }

    /// An edge on interrupt input pin (`0..self.pins`).
    pub fn raise(&mut self, pin: u8) {
        if usize::from(pin) < self.pins && self.redirection[usize::from(pin)] & MASKED == 0 {
            self.pending |= 1u128 << pin;
        }
    }

    /// Drives the level of interrupt input pin (`0..self.pins`).
    ///
    /// For edge-triggered pins (trigger mode = 0), a rising edge latches the
    /// interrupt if unmasked. For level-triggered pins (trigger mode = 1), the
    /// asserted level remains pending until deasserted and re-triggers after
    /// EOI if the line is still asserted.
    pub fn set_level(&mut self, pin: u8, asserted: bool) {
        let idx = usize::from(pin);
        if idx >= self.pins {
            return;
        }
        let bit = 1u128 << pin;
        let was_asserted = (self.line_level & bit) != 0;
        if asserted {
            self.line_level |= bit;
            if !was_asserted && (self.redirection[idx] & LEVEL_TRIGGERED) == 0 {
                self.raise(pin);
            }
        } else {
            self.line_level &= !bit;
        }
    }

    /// Broadcast EOI for `vector`: clears Remote IRR on any level-triggered pin
    /// programmed with `vector`, allowing a still-asserted line to re-fire.
    pub fn eoi(&mut self, vector: u8) {
        self.eoi_with(vector, |entry| Some((entry & 0xff) as u8));
    }

    /// Broadcast EOI for `vector` with an RTE-to-vector resolver (e.g. IOMMU IRTE).
    pub fn eoi_with(&mut self, vector: u8, mut resolve: impl FnMut(u64) -> Option<u8>) {
        for pin in 0..self.pins {
            let bit = 1u128 << pin;
            if (self.remote_irr & bit) != 0 && resolve(self.redirection[pin]) == Some(vector) {
                self.remote_irr &= !bit;
            }
        }
    }

    /// Pins that could be ready: an edge is latched, or the level is high and
    /// not in service.
    fn requesting_pins(&self) -> impl Iterator<Item = usize> + use<> {
        let mut pins = self.pending | (self.line_level & !self.remote_irr);
        std::iter::from_fn(move || {
            let pin = pins.checked_ilog2()?;
            pins &= !(1u128 << pin);
            Some(pin as usize)
        })
    }

    fn pin_ready_with(
        &self,
        pin: usize,
        resolve: &mut impl FnMut(u64) -> Option<u8>,
    ) -> Option<u8> {
        let entry = self.redirection[pin];
        if (entry & MASKED) != 0 {
            return None;
        }
        let bit = 1u128 << pin;
        let active = if (entry & LEVEL_TRIGGERED) != 0 {
            (self.line_level & bit) != 0 && (self.remote_irr & bit) == 0
        } else {
            (self.pending & bit) != 0
        };
        // Only walk the IOMMU interrupt table for an input requesting service.
        if !active {
            return None;
        }
        resolve(entry).filter(|&vector| vector >= 0x20)
    }

    /// Returns whether an IOAPIC redirection entry `entry` targets `apic_id`.
    /// Supports physical destination mode (including broadcast `0xff`) and flat
    /// logical destination mode (assuming flat logical ID `1 << (apic_id & 7)`).
    pub fn rte_matches_apic(entry: u64, apic_id: u32) -> bool {
        let dest = ((entry >> 56) & 0xff) as u32;
        let logical = (entry & (1 << 11)) != 0;
        crate::lapic::Destination::from_mode(dest, logical).matches_apic(apic_id, false)
    }

    /// Highest-priority pending vector on this I/O APIC, if any.
    pub fn highest_pending_vector(&self) -> Option<u8> {
        self.highest_pending_vector_with(|entry| Some((entry & 0xff) as u8))
    }

    /// Highest-priority pending vector using an RTE-to-vector resolver (e.g. IOMMU IRTE).
    pub fn highest_pending_vector_with(
        &self,
        mut resolve: impl FnMut(u64) -> Option<u8>,
    ) -> Option<u8> {
        self.requesting_pins()
            .filter_map(|pin| self.pin_ready_with(pin, &mut resolve))
            .max()
    }

    /// True when at least one unmasked pin has a pending interrupt, wherever
    /// an IOMMU would send it.
    pub fn requesting(&self) -> bool {
        self.highest_pending_vector_with(|_| Some(u8::MAX))
            .is_some()
    }

    /// True when at least one unmasked pin has a pending interrupt with a valid vector.
    pub fn pending(&self) -> bool {
        (self.pending | (self.line_level & !self.remote_irr)) != 0
            && self.highest_pending_vector().is_some()
    }

    /// Acknowledges the highest-priority pending unmasked pin and returns its vector.
    pub fn acknowledge(&mut self) -> Option<u8> {
        self.acknowledge_with(|entry| Some((entry & 0xff) as u8))
    }

    /// Acknowledges the highest-priority pending unmasked pin using an RTE-to-vector resolver.
    pub fn acknowledge_with(&mut self, mut resolve: impl FnMut(u64) -> Option<u8>) -> Option<u8> {
        let (pin, vec) = (0..self.pins)
            .filter_map(|pin| self.pin_ready_with(pin, &mut resolve).map(|vec| (pin, vec)))
            .max_by_key(|&(_, vec)| vec)?;
        let bit = 1u128 << pin;
        if (self.redirection[pin] & LEVEL_TRIGGERED) != 0 {
            self.remote_irr |= bit;
        } else {
            self.pending &= !bit;
        }
        Some(vec)
    }

    /// The redirection entry and which half of it `index` selects.
    fn entry(&self, index: u8) -> Option<(usize, u32)> {
        let offset = usize::from(index.checked_sub(0x10)?);
        (offset / 2 < self.pins).then_some((offset / 2, (offset % 2 * 32) as u32))
    }
}

impl Device for IoApic {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match (offset, self.index, self.entry(self.index)) {
            (Self::INDEX, ..) => self.index.into(),
            (Self::DATA, 0, _) => self.id.into(),
            (Self::DATA, 1, _) => u64::from(0x20 | ((self.pins as u32 - 1) << 16)),
            (Self::DATA, _, Some((pin, shift))) => {
                let mut entry = self.redirection[pin];
                if (self.remote_irr & (1u128 << pin)) != 0 {
                    entry |= REMOTE_IRR;
                }
                entry >> shift & 0xffff_ffff
            }
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match (offset, self.index, self.entry(self.index)) {
            (Self::INDEX, ..) => self.index = value as u8,
            (Self::DATA, 0, _) if width == Width::B4 => {
                self.id = value as u32 & self.id_width.mask();
            }
            (Self::DATA, 1, _)
                if width == Width::B4 && self.redirection_policy == Redirection::WriteOnce =>
            {
                let mre = ((value >> 16) & 0xff) as usize;
                if mre < MAX_PINS {
                    self.pins = mre + 1;
                }
                self.redirection_policy = Redirection::Locked;
            }
            (Self::DATA, _, Some((pin, shift))) if width == Width::B4 => {
                let writable = self.entry_writable & 0xffff_ffff << shift;
                let entry = &mut self.redirection[pin];
                *entry = *entry & !writable | value << shift & writable;
            }
            // Explicit EOI register (IOAPIC version 0x20): clears Remote IRR on
            // pins matching the raw RTE vector field (used under interrupt remapping).
            (Self::EOI, ..) => self.eoi(value as u8),
            _ => {}
        }
    }

    fn reset(&mut self) {
        let id_width = self.id_width;
        let entry_writable = self.entry_writable;
        let redirection_policy = match self.redirection_policy {
            Redirection::Fixed => Redirection::Fixed,
            Redirection::WriteOnce | Redirection::Locked => Redirection::WriteOnce,
        };
        let pins = if redirection_policy == Redirection::WriteOnce {
            PINS
        } else {
            self.pins
        };
        *self = Self {
            id_width,
            entry_writable,
            pins,
            redirection_policy,
            ..Self::default()
        };
    }

    fn name(&self, offset: u64) -> Option<String> {
        match (offset, self.entry(self.index)) {
            (Self::INDEX, _) => Some("index".into()),
            (Self::DATA, Some((pin, 0))) => Some(format!("redirection[{pin}].low")),
            (Self::DATA, Some((pin, _))) => Some(format!("redirection[{pin}].high")),
            (Self::DATA, None) => Some(format!("register[{:#x}]", self.index)),
            (Self::EOI, _) => Some("eoi".into()),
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
    fn extended_destination_is_writable_where_present() {
        for (mut apic, high) in [
            (IoApic::default(), 0xff00_0000),
            (IoApic::default().with_extended_destination(), 0xffff_0000),
        ] {
            apic.write(0x00, Width::B1, 0x11);
            apic.write(0x10, Width::B4, 0xffff_ffff);
            assert_eq!(apic.read(0x10, Width::B4), high);
            apic.reset();
            apic.write(0x00, Width::B1, 0x11);
            apic.write(0x10, Width::B4, 0xffff_ffff);
            assert_eq!(apic.read(0x10, Width::B4), high, "kept across reset");
        }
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

        // 32-pin IOAPIC must deliver pins above 23 (e.g. pin 31 on NBIO).
        let mut wide = IoApic::with_8bit_id_and_pins(32);
        wide.write(0x00, Width::B1, 0x10 + 31 * 2);
        wide.write(0x10, Width::B4, 0x67 | LEVEL_TRIGGERED);
        wide.set_level(31, true);
        assert!(wide.pending());
        assert_eq!(wide.acknowledge(), Some(0x67));
        assert!(!wide.pending(), "Remote IRR blocks re-delivery until EOI");
        wide.eoi(0x67);
        assert!(wide.pending(), "EOI clears Remote IRR on pin 31");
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

    #[test]
    fn level_triggered_pin_tracks_remote_irr_and_retriggers_after_eoi() {
        let mut apic = IoApic::with_8bit_id();
        // Assert pin 13 while masked; unmasking a level-triggered pin must deliver it.
        apic.set_level(13, true);
        assert!(!apic.pending());

        // Program pin 13: level-triggered (bit 15), unmasked, vector 0x65.
        apic.write(0x00, Width::B1, 0x10 + 13 * 2);
        apic.write(0x10, Width::B4, (1 << 15) | 0x65);
        assert!(apic.pending());
        assert_eq!(apic.acknowledge(), Some(0x65));
        // Remote IRR (bit 14) is set while in service, suppressing redelivery.
        assert_ne!(apic.read(0x10, Width::B4) & (1 << 14), 0);
        assert!(!apic.pending());

        // EOI while line is still asserted re-triggers immediately (no lost interrupt).
        apic.eoi(0x65);
        assert_eq!(apic.read(0x10, Width::B4) & (1 << 14), 0);
        assert!(apic.pending());
        assert_eq!(apic.acknowledge(), Some(0x65));

        // Deassert line before EOI: stays quiet after EOI.
        apic.set_level(13, false);
        apic.eoi(0x65);
        assert!(!apic.pending());
    }

    #[test]
    fn explicit_eoi_register_clears_remapped_pin_and_blocked_suppresses_delivery() {
        let mut apic = IoApic::with_8bit_id();
        // Pin 4: level-triggered, raw RTE vector/index = 0x05 (remapped to 0x42).
        apic.write(0x00, Width::B1, 0x10 + 4 * 2);
        apic.write(0x10, Width::B4, (1 << 15) | 0x05);
        apic.set_level(4, true);

        // Blocked resolver suppresses delivery.
        assert_eq!(apic.highest_pending_vector_with(|_| None), None);
        assert_eq!(apic.acknowledge_with(|_| None), None);

        // Remapped resolver delivers 0x42 and sets Remote IRR.
        assert_eq!(apic.acknowledge_with(|_| Some(0x42)), Some(0x42));
        assert_ne!(apic.read(0x10, Width::B4) & (1 << 14), 0);

        // Explicit EOI register at 0x40 matches the raw RTE vector (0x05).
        apic.write(0x40, Width::B4, 0x05);
        assert_eq!(apic.read(0x10, Width::B4) & (1 << 14), 0);
    }
}
