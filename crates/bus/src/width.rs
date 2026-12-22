//! Bus access width shared by CPU and device models.

#[cfg(verus_only)]
use vstd::prelude::*;

/// The size of one bus access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Width {
    B1 = 1,
    B2 = 2,
    B4 = 4,
    B8 = 8,
}

#[cfg(verus_only)]
verus! {
    pub open spec fn spec_bytes(w: Width) -> u64 {
        match w {
            Width::B1 => 1,
            Width::B2 => 2,
            Width::B4 => 4,
            Width::B8 => 8,
        }
    }

    pub open spec fn spec_bits(w: Width) -> u32 {
        match w {
            Width::B1 => 8,
            Width::B2 => 16,
            Width::B4 => 32,
            Width::B8 => 64,
        }
    }

    pub open spec fn spec_mask(w: Width) -> u64 {
        match w {
            Width::B1 => 0xffu64,
            Width::B2 => 0xffffu64,
            Width::B4 => 0xffff_ffffu64,
            Width::B8 => 0xffff_ffff_ffff_ffffu64,
        }
    }

    pub open spec fn spec_sign_bit(w: Width) -> u64 {
        match w {
            Width::B1 => 0x80u64,
            Width::B2 => 0x8000u64,
            Width::B4 => 0x8000_0000u64,
            Width::B8 => 0x8000_0000_0000_0000u64,
        }
    }
}

#[cfg_attr(verus_only, verus_verify)]
impl Width {
    #[cfg_attr(verus_only, verus_spec(r => ensures r == spec_bytes(self)))]
    pub const fn bytes(self) -> u64 {
        self as u64
    }

    #[cfg_attr(verus_only, verus_spec(r => ensures r == spec_bits(self)))]
    pub const fn bits(self) -> u32 {
        self as u32 * 8
    }

    /// All-ones for this width, which is also what an undriven bus reads as.
    #[cfg_attr(verus_only, verus_spec(r => ensures r == spec_mask(self)))]
    pub const fn mask(self) -> u64 {
        let shift = 64 - self.bits();
        let res = u64::MAX >> shift;
        #[cfg(verus_only)]
        proof! {
            assert(
                (shift == 56u32 ==> res == 0xffu64)
                && (shift == 48u32 ==> res == 0xffffu64)
                && (shift == 32u32 ==> res == 0xffff_ffffu64)
                && (shift == 0u32 ==> res == 0xffff_ffff_ffff_ffffu64)
            ) by (bit_vector)
                requires res == u64::MAX >> shift;
        }
        res
    }

    #[cfg_attr(verus_only, verus_spec(r => ensures r == spec_sign_bit(self)))]
    pub const fn sign_bit(self) -> u64 {
        let shift = self.bits() - 1;
        let res = 1u64 << shift;
        #[cfg(verus_only)]
        proof! {
            assert(
                (shift == 7u32 ==> res == 0x80u64)
                && (shift == 15u32 ==> res == 0x8000u64)
                && (shift == 31u32 ==> res == 0x8000_0000u64)
                && (shift == 63u32 ==> res == 0x8000_0000_0000_0000u64)
            ) by (bit_vector)
                requires res == 1u64 << shift;
        }
        res
    }

    #[cfg_attr(verus_only, verus_spec(r =>
        ensures
            r.is_some() == (bytes == 1 || bytes == 2 || bytes == 4 || bytes == 8),
            r matches Some(w) ==> spec_bytes(w) == bytes as u64,
    ))]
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
    #[cfg_attr(verus_only, verus_spec(r =>
        ensures
            r == if value & spec_sign_bit(self) != 0 {
                value | !spec_mask(self)
            } else {
                value & spec_mask(self)
            },
    ))]
    pub const fn sign_extend(self, value: u64) -> u64 {
        let shift = 64 - self.bits();
        let res = (((value << shift) as i64) >> shift) as u64;
        #[cfg(verus_only)]
        proof! {
            let mask = spec_mask(self);
            let sign = spec_sign_bit(self);
            assert(
                res == if value & sign != 0 {
                    value | !mask
                } else {
                    value & mask
                }
            ) by (bit_vector)
                requires
                    (shift == 56u32 && mask == 0xffu64 && sign == 0x80u64)
                    || (shift == 48u32 && mask == 0xffffu64 && sign == 0x8000u64)
                    || (shift == 32u32 && mask == 0xffff_ffffu64 && sign == 0x8000_0000u64)
                    || (shift == 0u32 && mask == 0xffff_ffff_ffff_ffffu64 && sign == 0x8000_0000_0000_0000u64),
                    res == (((value << shift) as i64) >> shift) as u64;
        }
        res
    }
}
