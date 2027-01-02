//! Byte enables on writes to the host controllers' registers.
//!
//! EHCI 1.0 §2.3, OHCI 1.0a §7 and xHCI 1.2 §5.4 and §5.6 ask software for
//! dword accesses, but give no result for others. The models write the bytes
//! that an access covers, as on a bus with byte enables. Registers that must be
//! written whole, and doorbells, which hold no bytes to keep, take their value
//! from [`DwordWrite::whole`].

use femu_bus::Width;
use femu_bus::block::{Part, Write, overlap};

use crate::violation::Violation;

/// True if an access at `offset` covers all of the register at `at`.
pub(crate) fn covers(offset: u64, width: Width, at: u64, len: u64) -> bool {
    overlap(offset, width, at, len).is_some_and(|(_, count)| count == len)
}

/// The part of a write that lands in one dword register.
pub(crate) struct DwordWrite {
    /// The offset of the register.
    pub at: u64,
    /// The offset and width of the whole write.
    offset: u64,
    width: Width,
    part: Part,
}

impl DwordWrite {
    /// Splits a write into the registers it touches, the low one first.
    pub fn split(offset: u64, width: Width, value: u64) -> impl Iterator<Item = Self> {
        let write = Write::new(offset, width, value);
        (offset & !3..=offset.saturating_add(width.bytes() - 1))
            .step_by(4)
            .filter_map(move |at| {
                let part = write.part(at, 4)?;
                Some(Self {
                    at,
                    offset,
                    width,
                    part,
                })
            })
    }

    /// The value for a `register` that has to be written whole. Reports a write
    /// that leaves out a part of it, which the caller then ignores.
    pub fn whole(&self, register: &'static str, violations: &mut Vec<Violation>) -> Option<u32> {
        if covers(self.offset, self.width, self.at, 4) {
            return Some(self.value());
        }
        violations.push(Violation::PartialRegisterWrite {
            register,
            offset: self.offset,
            width: self.width,
        });
        None
    }

    /// The register after this write, as [`Part::apply`].
    pub fn apply(&self, old: u32, writable: u32, write_one_to_clear: u32) -> u32 {
        let new = self
            .part
            .apply(old.into(), writable.into(), write_one_to_clear.into());
        new as u32
    }

    /// The written bits, with zeros in the bytes that the write leaves out.
    pub fn value(&self) -> u32 {
        self.apply(0, u32::MAX, 0)
    }
}
