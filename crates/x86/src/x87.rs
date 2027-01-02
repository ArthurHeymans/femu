//! The register file that x87 and MMX instructions share.

use std::cmp::Ordering;
use std::ops::{Add, Div, Mul, Sub};

use crate::simd::round_f64_mode;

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
/// Clear in a signaling NaN.
const QUIET_BIT: u64 = 1 << 62;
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

    /// The exact value of a narrower number. A signaling NaN stays one.
    pub(crate) fn widen(bits: u64, format: Format) -> Self {
        let Format {
            fraction_bits,
            max_exponent,
        } = format;
        let fraction = bits & ((1 << fraction_bits) - 1);
        let exponent = bits >> fraction_bits & max_exponent;
        let negative = bits >> fraction_bits > max_exponent;
        let rebias = EXPONENT_BIAS - format.bias();
        let (significand, exponent) = if exponent == max_exponent {
            (INTEGER_BIT | fraction << (63 - fraction_bits), MAX_EXPONENT)
        } else if exponent != 0 {
            (
                INTEGER_BIT | fraction << (63 - fraction_bits),
                (exponent as i32 + rebias) as u16,
            )
        } else if fraction != 0 {
            let shift = fraction.leading_zeros();
            let below_normal = shift as i32 - (63 - fraction_bits) as i32;
            (fraction << shift, (1 + rebias - below_normal) as u16)
        } else {
            (0, 0)
        };
        Self {
            significand,
            sign_exponent: if negative { SIGN | exponent } else { exponent },
        }
    }

    /// An encoding that is no number (SDM Vol. 1 8.2.2), as most MMX values
    /// are.
    fn is_unsupported(self) -> bool {
        self.sign_exponent & MAX_EXPONENT != 0 && self.significand & INTEGER_BIT == 0
    }

    fn is_nan(self) -> bool {
        self.sign_exponent & MAX_EXPONENT == MAX_EXPONENT && self.significand > INTEGER_BIT
    }

    fn is_signaling(self) -> bool {
        self.is_nan() && self.significand & QUIET_BIT == 0
    }

    fn quieted(self) -> Self {
        Self {
            significand: self.significand | QUIET_BIT,
            ..self
        }
    }

    /// The order of two numbers that are not NaNs.
    fn order(self, other: Self) -> Ordering {
        // A denormal has the exponent of the smallest normal number.
        let magnitude = |v: Self| ((v.sign_exponent & MAX_EXPONENT).max(1), v.significand);
        let negative = |v: Self| v.sign_exponent & SIGN != 0;
        if self.significand | other.significand == 0 {
            return Ordering::Equal;
        }
        match (negative(self), negative(other)) {
            (false, false) => magnitude(self).cmp(&magnitude(other)),
            (true, true) => magnitude(other).cmp(&magnitude(self)),
            (true, false) => Ordering::Less,
            (false, true) => Ordering::Greater,
        }
    }

    /// The nearest `f64`.
    pub(crate) fn to_f64(self) -> f64 {
        f64::from_bits(self.narrow(Format::DOUBLE, 0))
    }

    /// The number in `format`, rounded once as the rounding control `rc` says.
    pub(crate) fn narrow(self, format: Format, rc: u8) -> u64 {
        let Format {
            fraction_bits,
            max_exponent,
        } = format;
        let negative = self.sign_exponent & SIGN != 0;
        let infinity = max_exponent << fraction_bits;
        let exponent = self.sign_exponent & MAX_EXPONENT;
        // Of the format's normal numbers, the smallest have exponent 0 here.
        let scale = i32::from(exponent) - EXPONENT_BIAS + format.bias() - 1;
        let magnitude = if exponent == MAX_EXPONENT {
            infinity | (self.significand & !INTEGER_BIT) >> (63 - fraction_bits)
        } else {
            // The significand to keep, above the 64 bits rounded away.
            let shift = (63 - fraction_bits).saturating_add_signed((-scale).max(0));
            let exact = match shift {
                0..=64 => u128::from(self.significand) << 64 >> shift,
                _ => u128::from(self.significand != 0),
            };
            let (kept, lost) = ((exact >> 64) as u64, exact as u64);
            let up = match rc {
                0 => lost > 1 << 63 || lost == 1 << 63 && kept & 1 != 0,
                1 => negative && lost != 0,
                2 => !negative && lost != 0,
                _ => false,
            };
            // The integer bit, and a carry out of the fraction, add one to
            // the exponent.
            let finite = (scale.max(0) as u64) << fraction_bits;
            if scale < max_exponent as i32 && finite + kept + u64::from(up) < infinity {
                finite + kept + u64::from(up)
            } else {
                let away = match rc {
                    0 => true,
                    1 => negative,
                    2 => !negative,
                    _ => false,
                };
                infinity - u64::from(!away)
            }
        };
        let sign = (max_exponent + 1) << fraction_bits;
        if negative {
            sign | magnitude
        } else {
            magnitude
        }
    }
}

/// The layout of the narrower memory operands.
#[derive(Clone, Copy)]
pub(crate) struct Format {
    fraction_bits: u32,
    max_exponent: u64,
}

impl Format {
    pub(crate) const SINGLE: Self = Self {
        fraction_bits: 23,
        max_exponent: 0xff,
    };
    pub(crate) const DOUBLE: Self = Self {
        fraction_bits: 52,
        max_exponent: 0x7ff,
    };

    fn bias(self) -> i32 {
        (self.max_exponent >> 1) as i32
    }
}

/// What x87 arithmetic computes with here: `fraction * 2^exponent`, with the
/// 53-bit significand of a double and the range of an 80-bit number. An `f64`
/// would take large finite numbers for infinities, and small ones for zeros.
#[derive(Clone, Copy)]
pub(crate) struct Scaled {
    /// Below 2, zero or infinite as an operand; a NaN if the operation that
    /// made it was invalid.
    fraction: f64,
    exponent: i32,
}

impl Scaled {
    /// The fraction that goes with `exponent`, which is no smaller. A number
    /// 2^500 times smaller than another does not change their sum, so neither
    /// does making it larger than it is.
    fn fraction_at(self, exponent: i32) -> f64 {
        self.fraction * 2f64.powi((self.exponent - exponent).max(-500))
    }

    /// The square root, which is invalid below zero.
    pub(crate) fn sqrt(self) -> Self {
        let odd = self.exponent.rem_euclid(2);
        Self {
            fraction: (self.fraction * f64::from(1 + odd)).sqrt(),
            exponent: self.exponent.div_euclid(2),
        }
    }

    /// Rounds to an integer as the rounding control `rc` says.
    pub(crate) fn round(self, rc: u8) -> Self {
        if self.exponent > 52 {
            return self;
        }
        // Everything below 1/2 rounds alike.
        let value = self.fraction * 2f64.powi(self.exponent.max(-2));
        Self {
            fraction: round_f64_mode(value, rc),
            exponent: 0,
        }
    }
}

impl Add for Scaled {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        let exponent = self.exponent.max(other.exponent);
        Self {
            fraction: self.fraction_at(exponent) + other.fraction_at(exponent),
            exponent,
        }
    }
}

impl Sub for Scaled {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        let fraction = -other.fraction;
        self + Self { fraction, ..other }
    }
}

impl Mul for Scaled {
    type Output = Self;

    fn mul(self, other: Self) -> Self {
        Self {
            fraction: self.fraction * other.fraction,
            exponent: self.exponent + other.exponent,
        }
    }
}

impl Div for Scaled {
    type Output = Self;

    fn div(self, other: Self) -> Self {
        Self {
            fraction: self.fraction / other.fraction,
            exponent: self.exponent - other.exponent,
        }
    }
}

/// The number, which is no NaN, with its significand rounded to 53 bits.
impl From<F80> for Scaled {
    fn from(val: F80) -> Self {
        let exponent = val.sign_exponent & MAX_EXPONENT;
        let magnitude = if exponent == MAX_EXPONENT {
            f64::INFINITY
        } else {
            val.significand as f64 / INTEGER_BIT as f64
        };
        let negative = val.sign_exponent & SIGN != 0;
        Self {
            fraction: if negative { -magnitude } else { magnitude },
            exponent: i32::from(exponent.max(1)) - EXPONENT_BIAS,
        }
    }
}

/// Exact, unless the number is too large or too small for an F80.
impl From<Scaled> for F80 {
    fn from(val: Scaled) -> Self {
        let fraction = Self::widen(val.fraction.to_bits(), Format::DOUBLE);
        if val.fraction == 0.0 || val.fraction.is_infinite() {
            return fraction;
        }
        let sign = fraction.sign_exponent & SIGN;
        let exponent = i32::from(fraction.sign_exponent & MAX_EXPONENT) + val.exponent;
        let (significand, exponent) = match exponent {
            1..0x7fff => (fraction.significand, exponent as u16),
            0x7fff.. => (INTEGER_BIT, MAX_EXPONENT),
            // A denormal, rounded to nearest. It may round up to a normal
            // number, which has the integer bit and exponent 1.
            _ => {
                let shift = exponent.abs_diff(1).min(65);
                let exact = u128::from(fraction.significand) << 64 >> shift;
                let (kept, lost) = ((exact >> 64) as u64, exact as u64);
                let up = lost > 1 << 63 || lost == 1 << 63 && kept & 1 != 0;
                let significand = kept + u64::from(up);
                (significand, u16::from(significand >= INTEGER_BIT))
            }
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
/// images are exact, and so are compares. Narrower stores round once.
/// Arithmetic rounds the significand to 53 bits, whatever the precision
/// control says. Conversions to integers go through `f64`. Exceptions are
/// never delivered: an invalid operation always has its masked response.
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

    /// What a conversion to another format or a compare takes `value` for. A
    /// signaling NaN and an unsupported encoding are invalid.
    pub(crate) fn operand(&mut self, value: Option<F80>) -> Option<F80> {
        let value = value?;
        if value.is_signaling() || value.is_unsupported() {
            self.status |= IE;
        }
        (!value.is_unsupported()).then(|| {
            if value.is_nan() {
                value.quieted()
            } else {
                value
            }
        })
    }

    /// Arithmetic on `operands`, with the results SDM Vol. 1 tables 4-8 and
    /// 8-10 give for NaNs and invalid operations.
    pub(crate) fn compute<const N: usize>(
        &mut self,
        operands: [Option<F80>; N],
        f: impl FnOnce([Scaled; N]) -> Scaled,
    ) -> Option<F80> {
        let numbers = operands.map(|value| self.operand(value));
        if numbers.contains(&None) {
            return None;
        }
        // Of two NaNs the larger significand wins, before they are quieted:
        // that prefers a quiet NaN.
        let nan = operands
            .into_iter()
            .flatten()
            .filter(|value| value.is_nan())
            .max_by_key(|value| (value.significand, value.sign_exponent & SIGN == 0));
        if let Some(nan) = nan {
            return Some(nan.quieted());
        }
        let result = f(numbers.map(|value| value.unwrap_or(F80::INDEFINITE).into()));
        if result.fraction.is_nan() {
            self.status |= IE;
            return None;
        }
        Some(result.into())
    }

    /// How `a` compares to `b`; `None` if they are unordered, which an
    /// `ordered` compare objects to.
    pub(crate) fn compare(
        &mut self,
        a: Option<F80>,
        b: Option<F80>,
        ordered: bool,
    ) -> Option<Ordering> {
        let order = self
            .operand(a)
            .zip(self.operand(b))
            .filter(|(a, b)| !a.is_nan() && !b.is_nan())
            .map(|(a, b)| a.order(b));
        if ordered && order.is_none() {
            self.status |= IE;
        }
        order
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
