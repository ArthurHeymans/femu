//! Address spaces and the device interface.
//!
//! A [`Device`] sees offsets relative to its own base and nothing else. An
//! [`AddressMap`] routes absolute addresses to devices and reports addresses
//! nobody claims as [`Unmapped`], so each machine decides what an unclaimed
//! access means (open bus on x86, a bus fault elsewhere).

#![forbid(unsafe_code)]

mod map;
mod mem;

pub use map::{AddressMap, Overlap, RegionInfo, Unmapped};
pub use mem::{Ram, Rom};

/// The size of one bus access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Width {
    B1 = 1,
    B2 = 2,
    B4 = 4,
    B8 = 8,
}

impl Width {
    pub const fn bytes(self) -> u64 {
        self as u64
    }

    pub const fn bits(self) -> u32 {
        self as u32 * 8
    }

    /// All-ones for this width, which is also what an undriven bus reads as.
    pub const fn mask(self) -> u64 {
        u64::MAX >> (64 - self.bits())
    }

    pub const fn sign_bit(self) -> u64 {
        1 << (self.bits() - 1)
    }

    pub const fn from_bytes(bytes: usize) -> Option<Self> {
        match bytes {
            1 => Some(Self::B1),
            2 => Some(Self::B2),
            4 => Some(Self::B4),
            8 => Some(Self::B8),
            _ => None,
        }
    }

    /// Sign-extends a value of this width to 64 bits.
    pub const fn sign_extend(self, value: u64) -> u64 {
        let shift = 64 - self.bits();
        (((value << shift) as i64) >> shift) as u64
    }
}

/// A peripheral or memory behind an [`AddressMap`].
///
/// Values are little-endian and occupy the low `width` bits. `read` takes
/// `&mut self` because reading a register can have side effects.
pub trait Device {
    fn read(&mut self, offset: u64, width: Width) -> u64;

    fn write(&mut self, offset: u64, width: Width, value: u64);

    /// The backing bytes of a plain memory, if this is one. Callers use it to
    /// fetch code without a dispatch per byte.
    fn bytes(&self) -> Option<&[u8]> {
        None
    }
}
