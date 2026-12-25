//! Scalar floating point, and the arithmetic that SIMD shares with it.
//!
//! Values travel as their bits in a `u64`. The host rounds to nearest, which
//! is what `FPCR` selects out of reset; other modes only affect conversions
//! and `FRINT`. Exception flags are not collected.

use crate::cpu::Cpu;
use crate::decode::Word;
use crate::op::VectorFn;

const DEFAULT_NAN_32: u64 = 0x7fc0_0000;
const DEFAULT_NAN_64: u64 = 0x7ff8_0000_0000_0000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Arithmetic {
    Add,
    Sub,
    Mul,
    /// Like `Mul`, but zero times infinity is two.
    MulExtended,
    Div,
    Max,
    Min,
    /// The number wins over a quiet NaN.
    MaxNumber,
    MinNumber,
    /// `2 - a * b` and `(3 - a * b) / 2` in one rounding.
    ReciprocalStep,
    RootStep,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Rounding {
    NearestEven,
    Up,
    Down,
    Zero,
    NearestAway,
}

impl Rounding {
    /// As in `FPCR.RMode` and the `rmode` field of conversions.
    pub fn from_bits(bits: u32) -> Self {
        match bits & 3 {
            0 => Self::NearestEven,
            1 => Self::Up,
            2 => Self::Down,
            _ => Self::Zero,
        }
    }

    fn apply(self, value: f64) -> f64 {
        match self {
            Self::NearestEven => value.round_ties_even(),
            Self::Up => value.ceil(),
            Self::Down => value.floor(),
            Self::Zero => value.trunc(),
            Self::NearestAway => value.round(),
        }
    }
}

macro_rules! arithmetic {
    ($name:ident, $float:ty, $bits:ty, $quiet:expr, $default:expr) => {
        fn $name(op: Arithmetic, a: u64, b: u64) -> u64 {
            let (x, y) = (
                <$float>::from_bits(a as $bits),
                <$float>::from_bits(b as $bits),
            );
            let zero_times_infinity = x == 0.0 && y.is_infinite() || x.is_infinite() && y == 0.0;
            let result = match op {
                // Only a quiet NaN gives way to a number.
                Arithmetic::MaxNumber | Arithmetic::MinNumber
                    if x.is_nan() && !y.is_nan() && a & $quiet != 0 =>
                {
                    y
                }
                Arithmetic::MaxNumber | Arithmetic::MinNumber
                    if y.is_nan() && !x.is_nan() && b & $quiet != 0 =>
                {
                    x
                }
                Arithmetic::Add => x + y,
                Arithmetic::Sub => x - y,
                Arithmetic::MulExtended if zero_times_infinity => {
                    (2.0 as $float).copysign(x.signum() * y.signum())
                }
                Arithmetic::Mul | Arithmetic::MulExtended => x * y,
                Arithmetic::Div => x / y,
                Arithmetic::ReciprocalStep if zero_times_infinity => 2.0,
                Arithmetic::RootStep if zero_times_infinity => 1.5,
                Arithmetic::ReciprocalStep => (-x).mul_add(y, 2.0),
                Arithmetic::RootStep => (-x / 2.0).mul_add(y, 1.5),
                _ if x.is_nan() || y.is_nan() => <$float>::NAN,
                // Zeros differ by their sign.
                Arithmetic::Max | Arithmetic::MaxNumber => {
                    if x > y || x == y && x.is_sign_positive() {
                        x
                    } else {
                        y
                    }
                }
                Arithmetic::Min | Arithmetic::MinNumber => {
                    if x < y || x == y && x.is_sign_negative() {
                        x
                    } else {
                        y
                    }
                }
            };
            if !result.is_nan() {
                return result.to_bits().into();
            }
            if x.is_nan() {
                a | $quiet
            } else if y.is_nan() {
                b | $quiet
            } else {
                $default
            }
        }
    };
}

arithmetic!(arithmetic32, f32, u32, 1 << 22, DEFAULT_NAN_32);
arithmetic!(arithmetic64, f64, u64, 1 << 51, DEFAULT_NAN_64);

pub(crate) fn arithmetic(double: bool, op: Arithmetic, a: u64, b: u64) -> u64 {
    if double {
        arithmetic64(op, a, b)
    } else {
        arithmetic32(op, a, b)
    }
}

/// `addend + a * b` with one rounding.
pub(crate) fn fused(double: bool, addend: u64, a: u64, b: u64) -> u64 {
    if double {
        let [c, x, y] = [addend, a, b].map(f64::from_bits);
        let result = x.mul_add(y, c);
        if !result.is_nan() {
            return result.to_bits();
        }
        let operands = [(c, addend), (x, a), (y, b)];
        let nan = operands.into_iter().find(|(value, _)| value.is_nan());
        nan.map_or(DEFAULT_NAN_64, |(_, bits)| bits | 1 << 51)
    } else {
        let [c, x, y] = [addend, a, b].map(|bits| f32::from_bits(bits as u32));
        let result = x.mul_add(y, c);
        if !result.is_nan() {
            return result.to_bits().into();
        }
        let operands = [(c, addend), (x, a), (y, b)];
        let nan = operands.into_iter().find(|(value, _)| value.is_nan());
        nan.map_or(DEFAULT_NAN_32, |(_, bits)| bits | 1 << 22)
    }
}

pub(crate) fn sign_bit(double: bool) -> u64 {
    if double { 1 << 63 } else { 1 << 31 }
}

/// The value as a double, which holds every single exactly.
pub(crate) fn to_f64(double: bool, bits: u64) -> f64 {
    if double {
        f64::from_bits(bits)
    } else {
        f32::from_bits(bits as u32).into()
    }
}

pub(crate) fn square_root(double: bool, bits: u64) -> u64 {
    let value = to_f64(double, bits);
    if value.is_nan() {
        return quiet(double, bits);
    }
    if value < 0.0 {
        return if double {
            DEFAULT_NAN_64
        } else {
            DEFAULT_NAN_32
        };
    }
    if double {
        value.sqrt().to_bits()
    } else {
        f32::from_bits(bits as u32).sqrt().to_bits().into()
    }
}

fn quiet(double: bool, bits: u64) -> u64 {
    bits | if double { 1 << 51 } else { 1 << 22 }
}

pub(crate) fn round_integral(double: bool, bits: u64, rounding: Rounding) -> u64 {
    let value = to_f64(double, bits);
    if value.is_nan() {
        return quiet(double, bits);
    }
    let result = rounding.apply(value);
    if double {
        result.to_bits()
    } else {
        // Integral values of a single's range are singles.
        (result as f32).to_bits().into()
    }
}

/// Converts to an integer of `wide` or 32 bits, saturating. NaN becomes zero.
pub(crate) fn to_integer(
    double: bool,
    bits: u64,
    rounding: Rounding,
    fraction: u32,
    signed: bool,
    wide: bool,
) -> u64 {
    let scaled = to_f64(double, bits) * 2f64.powi(fraction as i32);
    let value = rounding.apply(scaled);
    // Casts from floating point saturate the same way.
    match (signed, wide) {
        (true, true) => value as i64 as u64,
        (true, false) => u64::from(value as i32 as u32),
        (false, true) => value as u64,
        (false, false) => u64::from(value as u32),
    }
}

pub(crate) fn from_integer(
    double: bool,
    value: u64,
    signed: bool,
    wide: bool,
    fraction: u32,
) -> u64 {
    let value = match (signed, wide) {
        (true, true) => i128::from(value as i64),
        (true, false) => i128::from(value as i32),
        (false, true) => i128::from(value),
        (false, false) => i128::from(value as u32),
    };
    if double {
        (value as f64 / 2f64.powi(fraction as i32)).to_bits()
    } else {
        (value as f32 / 2f32.powi(fraction as i32)).to_bits().into()
    }
}

/// The N, Z, C and V flags of a comparison.
fn compare(double: bool, a: u64, b: u64) -> u8 {
    match to_f64(double, a).partial_cmp(&to_f64(double, b)) {
        Some(std::cmp::Ordering::Less) => 0b1000,
        Some(std::cmp::Ordering::Equal) => 0b0110,
        Some(std::cmp::Ordering::Greater) => 0b0010,
        None => 0b0011,
    }
}

pub(crate) fn half_to_double(bits: u16) -> f64 {
    let sign = if bits >> 15 != 0 { -1.0 } else { 1.0 };
    let fraction = f64::from(bits & 0x3ff);
    match bits >> 10 & 0x1f {
        0 => sign * fraction * 2f64.powi(-24),
        0x1f if bits & 0x3ff == 0 => sign * f64::INFINITY,
        0x1f => {
            let payload = u64::from(bits & 0x3ff) << 42 | 1 << 51 | 0x7ff << 52;
            f64::from_bits(u64::from(bits >> 15) << 63 | payload)
        }
        exponent => sign * (1024.0 + fraction) * 2f64.powi(i32::from(exponent) - 25),
    }
}

pub(crate) fn double_to_half(value: f64) -> u16 {
    let bits = value.to_bits();
    let sign = (bits >> 48) as u16 & 0x8000;
    if value.is_nan() {
        return sign | 0x7e00 | (bits >> 42) as u16 & 0x3ff;
    }
    let magnitude = value.abs();
    if magnitude >= 65520.0 {
        return sign | 0x7c00;
    }
    // Rounds to the spacing of halves near the value. A carry into the
    // exponent is just what the encoding needs.
    let exponent = ((bits >> 52 & 0x7ff) as i32 - 1023).max(-14);
    let units = (magnitude * 2f64.powi(10 - exponent)).round_ties_even() as u16;
    let biased = (exponent + 14) as u16;
    sign | ((biased << 10) + units)
}

/// Widens or narrows between the types of the `ptype` field.
fn convert(from: u32, to: u32, bits: u64) -> Option<u64> {
    let value = match from {
        0 => f64::from(f32::from_bits(bits as u32)),
        1 => f64::from_bits(bits),
        3 => half_to_double(bits as u16),
        _ => return None,
    };
    Some(match to {
        0 => single_from(value).into(),
        1 => value.to_bits(),
        3 => double_to_half(value).into(),
        _ => return None,
    })
}

/// Narrows to a single. The host's cast may change the sign of a NaN.
pub(crate) fn single_from(value: f64) -> u32 {
    if value.is_nan() {
        let bits = value.to_bits();
        return (bits >> 32) as u32 & 1 << 31 | 0x7fc0_0000 | (bits >> 29) as u32 & 0x3f_ffff;
    }
    (value as f32).to_bits()
}

/// Narrows to a single for a later rounding: inexact results become odd.
pub(crate) fn single_to_odd(value: f64) -> u32 {
    if value.is_nan() || value.is_infinite() {
        return single_from(value);
    }
    let nearest = value as f32;
    let exact = f64::from(nearest);
    if exact == value {
        return nearest.to_bits();
    }
    // Rounded towards zero, then the lowest bit records the lost ones.
    let away = nearest.is_infinite() || exact.abs() > value.abs();
    (nearest.to_bits() - u32::from(away)) | 1
}

/// `FRECPX`: a power of two whose exponent is the inverse of the operand's.
pub(crate) fn reciprocal_exponent(double: bool, bits: u64) -> u64 {
    if to_f64(double, bits).is_nan() {
        return quiet(double, bits);
    }
    let (shift, mask) = if double { (52, 0x7ff) } else { (23, 0xff) };
    let exponent = match bits >> shift & mask {
        0 => mask - 1,
        exponent => !exponent & mask,
    };
    bits & sign_bit(double) | exponent << shift
}

/// The constant that an 8-bit floating-point immediate stands for.
pub(crate) fn expand_immediate(double: bool, imm: u32) -> u64 {
    let imm = u64::from(imm);
    let (sign, high, low) = (imm >> 7 & 1, imm >> 6 & 1, imm & 0x3f);
    let repeat = |bits: u32| if high != 0 { (1u64 << bits) - 1 } else { 0 };
    if double {
        sign << 63 | (high ^ 1) << 62 | repeat(8) << 54 | low << 48
    } else {
        sign << 31 | (high ^ 1) << 30 | repeat(5) << 25 | low << 19
    }
}

impl Cpu {
    /// The scalar in a vector register.
    fn scalar(&self, double: bool, n: u8) -> u64 {
        let low = self.v[usize::from(n)] as u64;
        if double { low } else { low & 0xffff_ffff }
    }

    fn set_scalar(&mut self, n: u8, bits: u64) {
        self.v[usize::from(n)] = bits.into();
    }

    pub(crate) fn current_rounding(&self) -> Rounding {
        Rounding::from_bits(self.fpcr >> 22)
    }
}

/// The scalar type of an instruction, if it is a single or a double.
fn is_double(w: Word) -> Option<bool> {
    match w.field(23, 22) {
        0 => Some(false),
        1 => Some(true),
        _ => None,
    }
}

pub(crate) fn select(w: Word) -> Option<VectorFn> {
    if w.field(31, 24) == 0x1f {
        return Some(multiply_add);
    }
    if w.field(30, 24) != 0x1e {
        return None;
    }
    if !w.bit(21) {
        return Some(convert_fixed);
    }
    if w.field(15, 10) == 0 {
        return Some(convert_integer);
    }
    if w.bit(31) {
        return None;
    }
    Some(match w.field(15, 10) {
        op if op & 0b01_1111 == 0b01_0000 => one_source,
        op if op & 0b00_1111 == 0b00_1000 => compare_registers,
        op if op & 0b00_0111 == 0b00_0100 => immediate,
        op => match op & 3 {
            1 => compare_if,
            2 => two_source,
            3 => select_if,
            _ => return None,
        },
    })
}

fn multiply_add(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let Some(double) = is_double(w) else {
        return false;
    };
    let (negate_all, negate_product) = (w.bit(21), w.bit(15));
    let sign = sign_bit(double);
    let mut addend = cpu.scalar(double, w.ra());
    let mut a = cpu.scalar(double, w.rn());
    let b = cpu.scalar(double, w.rm());
    if negate_all {
        addend ^= sign;
    }
    if negate_all != negate_product {
        a ^= sign;
    }
    cpu.set_scalar(w.rd(), fused(double, addend, a, b));
    true
}

fn convert_fixed(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let Some(double) = is_double(w) else {
        return false;
    };
    let (wide, fraction) = (w.bit(31), 64 - w.field(15, 10));
    match w.field(20, 16) {
        op @ (0b00010 | 0b00011) => {
            let value = cpu.reg(w.rn());
            let bits = from_integer(double, value, op & 1 == 0, wide, fraction);
            cpu.set_scalar(w.rd(), bits);
        }
        op @ (0b11000 | 0b11001) => {
            let bits = cpu.scalar(double, w.rn());
            let value = to_integer(double, bits, Rounding::Zero, fraction, op & 1 == 0, wide);
            cpu.set_reg(w.rd(), value);
        }
        _ => return false,
    }
    true
}

fn convert_integer(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let wide = w.bit(31);
    let (kind, rmode, opcode) = (w.field(23, 22), w.field(20, 19), w.field(18, 16));
    let (rd, rn) = (w.rd(), w.rn());
    match (opcode, rmode) {
        // FMOV between register files keeps the bits.
        (6 | 7, 0) if matches!((wide, kind), (false, 0) | (true, 1)) => {
            if opcode == 6 {
                cpu.set_reg(rd, cpu.scalar(wide, rn));
            } else {
                let value = cpu.reg(rn);
                cpu.set_scalar(rd, if wide { value } else { value & 0xffff_ffff });
            }
            return true;
        }
        (6, 1) if wide && kind == 2 => {
            cpu.set_reg(rd, (cpu.v[usize::from(rn)] >> 64) as u64);
            return true;
        }
        (7, 1) if wide && kind == 2 => {
            let register = &mut cpu.v[usize::from(rd)];
            *register = *register & u128::from(u64::MAX) | u128::from(cpu.x[usize::from(rn)]) << 64;
            return true;
        }
        _ => {}
    }
    let Some(double) = is_double(w) else {
        return false;
    };
    let rounding = match (opcode, rmode) {
        (0 | 1, _) => Rounding::from_bits(rmode),
        (4 | 5, 0) => Rounding::NearestAway,
        (2 | 3, 0) => {
            let bits = from_integer(double, cpu.reg(rn), opcode == 2, wide, 0);
            cpu.set_scalar(rd, bits);
            return true;
        }
        _ => return false,
    };
    let bits = cpu.scalar(double, rn);
    let value = to_integer(double, bits, rounding, 0, opcode & 1 == 0, wide);
    cpu.set_reg(rd, value);
    true
}

fn one_source(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let opcode = w.field(20, 15);
    let kind = w.field(23, 22);
    if let to @ 0b000_100..=0b000_111 = opcode {
        let bits = cpu.v[usize::from(w.rn())] as u64;
        let Some(result) = convert(kind, to & 3, bits) else {
            return false;
        };
        cpu.set_scalar(w.rd(), result);
        return true;
    }
    let Some(double) = is_double(w) else {
        return false;
    };
    let bits = cpu.scalar(double, w.rn());
    let result = match opcode {
        0 => bits,
        1 => bits & !sign_bit(double),
        2 => bits ^ sign_bit(double),
        3 => square_root(double, bits),
        8..=11 => round_integral(double, bits, Rounding::from_bits(opcode)),
        12 => round_integral(double, bits, Rounding::NearestAway),
        14 | 15 => round_integral(double, bits, cpu.current_rounding()),
        _ => return false,
    };
    cpu.set_scalar(w.rd(), result);
    true
}

fn two_source(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let Some(double) = is_double(w) else {
        return false;
    };
    let (a, b) = (cpu.scalar(double, w.rn()), cpu.scalar(double, w.rm()));
    let (op, negate) = match w.field(15, 12) {
        0 => (Arithmetic::Mul, false),
        1 => (Arithmetic::Div, false),
        2 => (Arithmetic::Add, false),
        3 => (Arithmetic::Sub, false),
        4 => (Arithmetic::Max, false),
        5 => (Arithmetic::Min, false),
        6 => (Arithmetic::MaxNumber, false),
        7 => (Arithmetic::MinNumber, false),
        8 => (Arithmetic::Mul, true),
        _ => return false,
    };
    let result = arithmetic(double, op, a, b);
    let sign = if negate { sign_bit(double) } else { 0 };
    cpu.set_scalar(w.rd(), result ^ sign);
    true
}

fn compare_registers(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let Some(double) = is_double(w) else {
        return false;
    };
    if w.field(15, 14) != 0 || w.field(2, 0) != 0 {
        return false;
    }
    let zero = w.bit(3);
    let b = if zero { 0 } else { cpu.scalar(double, w.rm()) };
    cpu.nzcv = compare(double, cpu.scalar(double, w.rn()), b);
    true
}

fn compare_if(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let Some(double) = is_double(w) else {
        return false;
    };
    cpu.nzcv = if cpu.condition(w.field(15, 12) as u8) {
        compare(
            double,
            cpu.scalar(double, w.rn()),
            cpu.scalar(double, w.rm()),
        )
    } else {
        w.field(3, 0) as u8
    };
    true
}

fn select_if(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let Some(double) = is_double(w) else {
        return false;
    };
    let from = if cpu.condition(w.field(15, 12) as u8) {
        w.rn()
    } else {
        w.rm()
    };
    cpu.set_scalar(w.rd(), cpu.scalar(double, from));
    true
}

fn immediate(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let Some(double) = is_double(w) else {
        return false;
    };
    if w.field(9, 5) != 0 {
        return false;
    }
    cpu.set_scalar(w.rd(), expand_immediate(double, w.field(20, 13)));
    true
}
