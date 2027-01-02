//! The register file that x87 and MMX instructions share.

/// Invalid operation, of the status word.
pub(crate) const IE: u16 = 1 << 0;
/// The invalid operation was a stack overflow or underflow.
const SF: u16 = 1 << 6;
/// After a stack fault: set by an overflow, clear after an underflow.
const C1: u16 = 1 << 9;
const TOP_SHIFT: u32 = 11;
const TOP: u16 = 7 << TOP_SHIFT;

const EXPONENT_BIAS: i32 = 16383;
const INTEGER_BIT: u64 = 1 << 63;
const SIGN: u16 = 1 << 15;
/// Set in every NaN and infinity, and by a write to the MMX register.
const MAX_EXPONENT: u16 = 0x7fff;

/// An x87 register: a number in double extended precision, or an MMX value
/// in the significand.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct F80 {
    pub significand: u64,
    /// The sign in bit 15, above the biased exponent.
    pub sign_exponent: u16,
}

impl F80 {
    pub(crate) const ZERO: Self = Self {
        significand: 0,
        sign_exponent: 0,
    };
    /// The quiet NaN a masked invalid operation stores (SDM Vol. 1 4.8.3.7).
    pub(crate) const INDEFINITE: Self = Self {
        significand: 0b11 << 62,
        sign_exponent: SIGN | MAX_EXPONENT,
    };

    pub(crate) fn negated(self) -> Self {
        Self {
            sign_exponent: self.sign_exponent ^ SIGN,
            ..self
        }
    }

    pub(crate) fn abs(self) -> Self {
        Self {
            sign_exponent: self.sign_exponent & !SIGN,
            ..self
        }
    }

    /// The nearest `f64`, which is what x87 arithmetic computes with here.
    pub(crate) fn to_f64(self) -> f64 {
        let negative = self.sign_exponent & SIGN != 0;
        let sign = if negative { -1.0 } else { 1.0 };
        let mant = self.significand;
        let exp = i32::from(self.sign_exponent & MAX_EXPONENT);
        if mant == 0 && exp == 0 {
            return sign * 0.0;
        }
        // Unsupported, and invalid as an operand (SDM Vol. 1 8.2.2).
        if exp != 0 && mant & INTEGER_BIT == 0 {
            return Self::INDEFINITE.to_f64();
        }
        if exp == i32::from(MAX_EXPONENT) {
            let fraction = (mant & !INTEGER_BIT) >> 11;
            return if mant == INTEGER_BIT {
                sign * f64::INFINITY
            } else {
                let quiet = f64::INFINITY.to_bits() | 1 << 51 | fraction;
                f64::from_bits(u64::from(negative) << 63 | quiet)
            };
        }
        let bias = if exp == 0 {
            EXPONENT_BIAS - 1
        } else {
            EXPONENT_BIAS
        };
        let mut e = exp - bias - 63;
        if e < -2000 {
            return sign * 0.0;
        }
        if e > 2000 {
            return sign * f64::INFINITY;
        }
        // Scale in steps so values near f64's subnormal range (e.g. 2^-1020)
        // do not underflow the intermediate power-of-two factor to 0.0.
        let mut val = mant as f64;
        while e < -1022 {
            let step = (e + 1022).max(-1022);
            val *= 2.0f64.powi(step);
            e -= step;
        }
        while e > 1023 {
            let step = (e - 1023).min(1023);
            val *= 2.0f64.powi(step);
            e -= step;
        }
        sign * val * 2.0f64.powi(e)
    }
}

/// Exact.
impl From<f64> for F80 {
    fn from(val: f64) -> Self {
        let bits = val.to_bits();
        let sign = ((bits >> 63) as u16) << 15;
        let exp64 = ((bits >> 52) & 0x7ff) as i32;
        let frac = bits & 0x000f_ffff_ffff_ffff;
        let (significand, exponent) = match (exp64, frac) {
            (0, 0) => (0, 0),
            (0, _) => {
                let lz = frac.leading_zeros() as i32 - 11;
                (frac << (11 + lz), (EXPONENT_BIAS - 1022 - lz) as u16)
            }
            (0x7ff, _) => (INTEGER_BIT | frac << 11, MAX_EXPONENT),
            _ => (
                INTEGER_BIT | frac << 11,
                (exp64 - 1023 + EXPONENT_BIAS) as u16,
            ),
        };
        Self {
            significand,
            sign_exponent: sign | exponent,
        }
    }
}

/// Exact.
impl From<i64> for F80 {
    fn from(val: i64) -> Self {
        let magnitude = val.unsigned_abs();
        if magnitude == 0 {
            return Self::ZERO;
        }
        let shift = magnitude.leading_zeros();
        let sign = if val < 0 { SIGN } else { 0 };
        Self {
            significand: magnitude << shift,
            sign_exponent: sign | (EXPONENT_BIAS as u16 + 63 - shift as u16),
        }
    }
}

/// The x87 state, which is also the MMX state.
///
/// Registers hold all 80 bits, so loads, exchanges, 80-bit stores and saved
/// images are exact. Arithmetic, compares and conversions to integers go
/// through `f64`: a 53-bit significand and the exponent range of a double,
/// whatever the precision control says. Exceptions are never delivered: an
/// invalid operation always has its masked response.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Fpu {
    pub control: u16,
    /// The status word, with TOP in bits 13:11.
    pub status: u16,
    /// The tag word as FXSAVE abridges it: bit n is set if `registers[n]`
    /// holds a value.
    pub tag: u8,
    /// The physical registers. MMn is the significand of `registers[n]`, and
    /// ST(i) is `registers[(TOP + i) % 8]`.
    pub registers: [F80; 8],
}

/// The state XRSTOR initializes x87 to (SDM Vol. 1 13.6).
impl Default for Fpu {
    fn default() -> Self {
        Self {
            control: 0x037f,
            status: 0,
            tag: 0,
            registers: [F80::ZERO; 8],
        }
    }
}

impl Fpu {
    /// FNINIT, which keeps the registers but tags them empty.
    pub(crate) fn init(&mut self) {
        *self = Self {
            registers: self.registers,
            ..Self::default()
        };
    }

    /// The physical register ST(`i`) is.
    pub(crate) fn physical(&self, i: usize) -> usize {
        let top = usize::from((self.status & TOP) >> TOP_SHIFT);
        (top + i) % 8
    }

    fn set_top(&mut self, top: usize) {
        self.status = self.status & !TOP | (top as u16) << TOP_SHIFT;
    }

    fn is_empty(&self, physical: usize) -> bool {
        self.tag & 1 << physical == 0
    }

    /// ST(`i`). An empty register is a stack underflow and has no value.
    pub(crate) fn st(&mut self, i: usize) -> Option<F80> {
        let n = self.physical(i);
        self.status &= !C1;
        if self.is_empty(n) {
            self.status |= IE | SF;
            return None;
        }
        Some(self.registers[n])
    }

    /// Writes ST(`i`). `None` is the result of an invalid operation.
    pub(crate) fn set_st(&mut self, i: usize, value: Option<F80>) {
        let n = self.physical(i);
        self.registers[n] = value.unwrap_or(F80::INDEFINITE);
        self.tag |= 1 << n;
    }

    /// Pushes `value`, or what an invalid operation leaves. An underflow from
    /// reading the value hides the overflow of a full stack.
    pub(crate) fn push(&mut self, value: Option<F80>) {
        let n = self.physical(7);
        self.set_top(n);
        let overflow = value.is_some() && !self.is_empty(n);
        self.status &= !C1;
        if overflow {
            self.status |= IE | SF | C1;
        }
        self.set_st(0, value.filter(|_| !overflow));
    }

    pub(crate) fn pop(&mut self) {
        self.tag &= !(1 << self.physical(0));
        self.set_top(self.physical(1));
    }

    /// What every MMX instruction but EMMS does to TOP and the tags (SDM
    /// Vol. 3A, table 15-2).
    fn enter_mmx(&mut self) {
        self.set_top(0);
        self.tag = 0xff;
    }

    pub(crate) fn mm(&mut self, n: usize) -> u64 {
        self.enter_mmx();
        self.registers[n].significand
    }

    pub(crate) fn set_mm(&mut self, n: usize, value: u64) {
        self.enter_mmx();
        self.registers[n] = F80 {
            significand: value,
            sign_exponent: SIGN | MAX_EXPONENT,
        };
    }

    /// EMMS, which also sets TOP to 0 (SDM Vol. 3A, table 15-2).
    pub(crate) fn leave_mmx(&mut self) {
        self.set_top(0);
        self.tag = 0;
    }
}
