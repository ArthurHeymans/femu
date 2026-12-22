//! Core registers, STATUS32, condition codes, and ARC600 auxiliary registers.

/// ARC600 interrupt priority level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum IrqLevel {
    Level1,
    Level2,
}

/// Validated 6-bit ARCompact core register index (`0..64`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CoreReg(u8);

impl CoreReg {
    pub(crate) const R0: Self = Self(0);
    pub(crate) const GP: Self = Self(26);
    pub(crate) const SP: Self = Self(28);
    pub(crate) const ILINK1: Self = Self(29);
    pub(crate) const ILINK2: Self = Self(30);
    pub(crate) const BLINK: Self = Self(31);
    pub(crate) const MLO: Self = Self(57);
    pub(crate) const MMID: Self = Self(58);
    pub(crate) const MHI: Self = Self(59);
    pub(crate) const LP_COUNT: Self = Self(60);
    pub(crate) const RESERVED_61: Self = Self(61);
    pub(crate) const LIMM: Self = Self(62);
    pub(crate) const PCL: Self = Self(63);

    /// Construct from a 6-bit register field (`0..=63`).
    #[inline]
    pub(crate) const fn from_u6(bits: u8) -> Self {
        Self(bits & 0x3f)
    }

    /// Map a 3-bit 16-bit instruction register field (`0..=7`) to `r0..r3, r12..r15`.
    #[inline]
    pub(crate) const fn from_short(bits: u8) -> Self {
        const TABLE: [u8; 8] = [0, 1, 2, 3, 12, 13, 14, 15];
        Self(TABLE[(bits & 0x7) as usize])
    }

    #[inline]
    pub(crate) const fn index(self) -> usize {
        self.0 as usize
    }

    #[inline]
    pub(crate) const fn is_limm(self) -> bool {
        self.0 == Self::LIMM.0
    }

    #[inline]
    pub(crate) const fn is_pcl(self) -> bool {
        self.0 == Self::PCL.0
    }

    #[inline]
    pub(crate) const fn is_reserved(self) -> bool {
        self.0 == Self::RESERVED_61.0
    }

    #[inline]
    pub(crate) const fn irq_link_level(self) -> Option<IrqLevel> {
        match self.0 {
            29 => Some(IrqLevel::Level1),
            30 => Some(IrqLevel::Level2),
            _ => None,
        }
    }

    /// True if this core register may be written by a normal ALU/MOV instruction.
    /// `r62` (LIMM) discards writes and is represented as `None` destination.
    /// `r57..=r59` (MLO/MMID/MHI) are read-only multiply result registers.
    /// `r61` is reserved; `r63` (PCL) is read-only.
    #[inline]
    pub(crate) const fn is_writable_general(self) -> bool {
        self.0 <= 31 || self.0 == Self::LP_COUNT.0
    }

    /// True if this core register is a valid destination of a memory load (`LD`, `POP_S`, `EX`).
    #[inline]
    pub(crate) const fn is_writable_load(self) -> bool {
        self.0 <= 31
    }
}

/// ARC600 STATUS32 architectural status register (`AUX 0x0A`).
///
/// Architectural ARC600 bit subset (PRM Figure 45, p.51):
/// - Bit 0: `H` (Halt)
/// - Bit 1: `E1` (Level 1 interrupt enable)
/// - Bit 2: `E2` (Level 2 interrupt enable)
/// - Bit 8: `V` (Overflow)
/// - Bit 9: `C` (Carry / Borrow)
/// - Bit 10: `N` (Negative)
/// - Bit 11: `Z` (Zero)
///
/// ARC700-only bits (`A1`, `A2`, `AE`, `DE`, `U`, `L`) are always 0 on ARC600.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct Status32(u32);

impl Status32 {
    pub(crate) const H: u32 = 1 << 0;
    pub(crate) const E1: u32 = 1 << 1;
    pub(crate) const E2: u32 = 1 << 2;
    pub(crate) const V: u32 = 1 << 8;
    pub(crate) const C: u32 = 1 << 9;
    pub(crate) const N: u32 = 1 << 10;
    pub(crate) const Z: u32 = 1 << 11;

    /// Writable/visible architectural mask for STATUS32 on ARC600.
    pub(crate) const ARCH_MASK: u32 =
        Self::Z | Self::N | Self::C | Self::V | Self::E2 | Self::E1 | Self::H;
    /// Saved link mask for STATUS32_L1 / STATUS32_L2 (bit 0 reserved, always 0).
    pub(crate) const LINK_MASK: u32 = Self::Z | Self::N | Self::C | Self::V | Self::E2 | Self::E1;

    #[inline]
    pub(crate) const fn new() -> Self {
        Self(0)
    }

    #[inline]
    pub(crate) const fn bits(self) -> u32 {
        self.0 & Self::ARCH_MASK
    }

    #[inline]
    pub(crate) const fn link_bits(self) -> u32 {
        self.0 & Self::LINK_MASK
    }

    #[inline]
    pub(crate) const fn from_link_bits(raw: u32) -> Self {
        Self(raw & Self::LINK_MASK)
    }

    #[inline]
    pub(crate) const fn is_halted(self) -> bool {
        (self.0 & Self::H) != 0
    }

    #[inline]
    pub(crate) const fn e1(self) -> bool {
        (self.0 & Self::E1) != 0
    }

    #[inline]
    pub(crate) const fn e2(self) -> bool {
        (self.0 & Self::E2) != 0
    }

    #[inline]
    pub(crate) const fn z(self) -> bool {
        (self.0 & Self::Z) != 0
    }

    #[inline]
    pub(crate) const fn n(self) -> bool {
        (self.0 & Self::N) != 0
    }

    #[inline]
    pub(crate) const fn c(self) -> bool {
        (self.0 & Self::C) != 0
    }

    #[inline]
    pub(crate) const fn v(self) -> bool {
        (self.0 & Self::V) != 0
    }

    #[inline]
    pub(crate) fn set_halted(&mut self, halted: bool) {
        if halted {
            self.0 |= Self::H;
        } else {
            self.0 &= !Self::H;
        }
    }

    #[inline]
    pub(crate) fn set_zn(&mut self, z: bool, n: bool) {
        self.0 &= !(Self::Z | Self::N);
        if z {
            self.0 |= Self::Z;
        }
        if n {
            self.0 |= Self::N;
        }
    }

    #[inline]
    pub(crate) fn set_znc(&mut self, z: bool, n: bool, c: bool) {
        self.0 &= !(Self::Z | Self::N | Self::C);
        if z {
            self.0 |= Self::Z;
        }
        if n {
            self.0 |= Self::N;
        }
        if c {
            self.0 |= Self::C;
        }
    }

    #[inline]
    pub(crate) fn set_znv(&mut self, z: bool, n: bool, v: bool) {
        self.0 &= !(Self::Z | Self::N | Self::V);
        if z {
            self.0 |= Self::Z;
        }
        if n {
            self.0 |= Self::N;
        }
        if v {
            self.0 |= Self::V;
        }
    }

    #[inline]
    pub(crate) fn set_zncv(&mut self, z: bool, n: bool, c: bool, v: bool) {
        self.0 &= !(Self::Z | Self::N | Self::C | Self::V);
        if z {
            self.0 |= Self::Z;
        }
        if n {
            self.0 |= Self::N;
        }
        if c {
            self.0 |= Self::C;
        }
        if v {
            self.0 |= Self::V;
        }
    }

    /// Apply the `FLAG src` instruction semantics (PRM p.236-237).
    /// Returns `true` if the halt bit was set.
    #[inline]
    pub(crate) fn apply_flag(&mut self, src: u32) -> bool {
        if (src & Self::H) != 0 {
            self.0 |= Self::H;
            true
        } else {
            self.0 = src & Self::LINK_MASK;
            false
        }
    }

    #[inline]
    pub(crate) fn enter_irq(&mut self, level: IrqLevel) {
        match level {
            IrqLevel::Level1 => self.0 &= !Self::E1,
            IrqLevel::Level2 => self.0 &= !(Self::E1 | Self::E2),
        }
    }

    #[inline]
    pub(crate) fn restore_from_link(&mut self, saved: Status32) {
        self.0 = saved.link_bits();
    }

    /// Format legacy ARCtangent-A4 `STATUS` auxiliary register (`AUX 0x00`, PRM Figure 38).
    #[inline]
    pub(crate) const fn legacy_status(self, next_pc: u32) -> u32 {
        let flags = (if self.z() { 1 << 31 } else { 0 })
            | (if self.n() { 1 << 30 } else { 0 })
            | (if self.c() { 1 << 29 } else { 0 })
            | (if self.v() { 1 << 28 } else { 0 })
            | (if self.e2() { 1 << 27 } else { 0 })
            | (if self.e1() { 1 << 26 } else { 0 })
            | (if self.is_halted() { 1 << 25 } else { 0 });
        flags | ((next_pc >> 2) & 0x00ff_ffff)
    }
}

/// ARCompact condition codes (PRM Table 50 & Table 86).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum CondCode {
    Al,
    Eq,
    Ne,
    Pl,
    Mi,
    Cs,
    Cc,
    Vs,
    Vc,
    Gt,
    Ge,
    Lt,
    Le,
    Hi,
    Ls,
    Pnz,
    Ss,
    Sc,
}

impl CondCode {
    pub(crate) fn try_from_bits(q: u8) -> Result<Self, String> {
        match q {
            0x00 => Ok(Self::Al),
            0x01 => Ok(Self::Eq),
            0x02 => Ok(Self::Ne),
            0x03 => Ok(Self::Pl),
            0x04 => Ok(Self::Mi),
            0x05 => Ok(Self::Cs),
            0x06 => Ok(Self::Cc),
            0x07 => Ok(Self::Vs),
            0x08 => Ok(Self::Vc),
            0x09 => Ok(Self::Gt),
            0x0a => Ok(Self::Ge),
            0x0b => Ok(Self::Lt),
            0x0c => Ok(Self::Le),
            0x0d => Ok(Self::Hi),
            0x0e => Ok(Self::Ls),
            0x0f => Ok(Self::Pnz),
            0x10 => Ok(Self::Ss),
            0x11 => Ok(Self::Sc),
            _ => Err(format!("illegal ARCompact condition code 0x{q:02x}")),
        }
    }

    #[inline]
    pub(crate) const fn eval(self, s: Status32, sat: bool) -> bool {
        let (z, n, c, v) = (s.z(), s.n(), s.c(), s.v());
        match self {
            Self::Al => true,
            Self::Eq => z,
            Self::Ne => !z,
            Self::Pl => !n,
            Self::Mi => n,
            Self::Cs => c,
            Self::Cc => !c,
            Self::Vs => v,
            Self::Vc => !v,
            Self::Gt => !z && (n == v),
            Self::Ge => n == v,
            Self::Lt => n != v,
            Self::Le => z || (n != v),
            Self::Hi => !c && !z,
            Self::Ls => c || z,
            Self::Pnz => !n && !z,
            Self::Ss => sat,
            Self::Sc => !sat,
        }
    }
}

/// Standard ARC600 auxiliary register numbers (PRM Table 6, 7, 8, 9).
pub(crate) mod aux {
    pub(crate) const STATUS: u32 = 0x00;
    pub(crate) const SEMAPHORE: u32 = 0x01;
    pub(crate) const LP_START: u32 = 0x02;
    pub(crate) const LP_END: u32 = 0x03;
    pub(crate) const IDENTITY: u32 = 0x04;
    pub(crate) const DEBUG: u32 = 0x05;
    pub(crate) const PC: u32 = 0x06;
    pub(crate) const STATUS32: u32 = 0x0a;
    pub(crate) const STATUS32_L1: u32 = 0x0b;
    pub(crate) const STATUS32_L2: u32 = 0x0c;
    pub(crate) const MULHI: u32 = 0x12;
    pub(crate) const INT_VECTOR_BASE: u32 = 0x25;
    pub(crate) const AUX_MACMODE: u32 = 0x41;
    pub(crate) const AUX_IRQ_LV12: u32 = 0x43;

    // Build Configuration Registers (read-only, 0x60..=0x7F and 0xC0..=0xFF)
    pub(crate) const BCR_VER: u32 = 0x60;
    pub(crate) const BTA_LINK_BUILD: u32 = 0x63;
    pub(crate) const EA_BUILD: u32 = 0x65;
    pub(crate) const VECBASE_AC_BUILD: u32 = 0x68;
    pub(crate) const RF_BUILD: u32 = 0x6e;
    pub(crate) const TIMER_BUILD: u32 = 0x75;
    pub(crate) const MULTIPLY_BUILD: u32 = 0x7b;
    pub(crate) const SWAP_BUILD: u32 = 0x7c;
    pub(crate) const NORM_BUILD: u32 = 0x7d;
    pub(crate) const MINMAX_BUILD: u32 = 0x7e;
    pub(crate) const BARREL_BUILD: u32 = 0x7f;

    pub(crate) const AUX_IRQ_LEV: u32 = 0x200;
    pub(crate) const AUX_IRQ_HINT: u32 = 0x201;
    pub(crate) const ICAUSE1: u32 = 0x40a;
    pub(crate) const ICAUSE2: u32 = 0x40b;

    /// ARC 600 basecase version 2 (PRM p.49).
    pub(crate) const IDENTITY_ARC600_V2: u32 = 0x0000_0022;
    /// Default ARC600 AUX_IRQ_LEV: IRQ6 & IRQ7 level 2, others level 1 (PRM Table 23).
    pub(crate) const DEFAULT_IRQ_LEV: u32 = (1 << 6) | (1 << 7);

    // AUX_MACMODE bits (PRM Figure 71)
    pub(crate) const MACMODE_CS: u32 = 1 << 1;
    pub(crate) const MACMODE_S2: u32 = 1 << 4;
    pub(crate) const MACMODE_S1: u32 = 1 << 8;
}
