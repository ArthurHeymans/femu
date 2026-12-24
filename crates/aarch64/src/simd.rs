//! Advanced SIMD.
//!
//! An operation is a function on lanes, which are at most 64 bits and travel
//! in a `u64`. Scalar instructions are the same operations on one lane.

use crate::cpu::Cpu;
use crate::crypto;
use crate::decode::Word;
use crate::fp::{self, Arithmetic, Rounding};
use crate::op::VectorFn;

/// `FPSR.QC`: something saturated.
const SATURATED: u32 = 1 << 27;

/// The lanes an instruction works on.
#[derive(Clone, Copy)]
struct Shape {
    /// Bits per lane.
    bits: u32,
    lanes: u32,
}

impl Shape {
    fn new(w: Word, size: u32) -> Self {
        let bits = 8 << size;
        let total = if w.bit(30) { 128 } else { 64 };
        Self {
            bits,
            lanes: if is_scalar(w) { 1 } else { total / bits },
        }
    }

    fn mask(self) -> u64 {
        u64::MAX >> (64 - self.bits)
    }

    fn get(self, value: u128, lane: u32) -> u64 {
        (value >> (self.bits * lane)) as u64 & self.mask()
    }

    fn signed(self, value: u64) -> i128 {
        let up = 64 - self.bits;
        i128::from((value << up) as i64 >> up)
    }

    /// The lane as a number.
    fn number(self, value: u64, signed: bool) -> i128 {
        if signed {
            self.signed(value)
        } else {
            i128::from(value)
        }
    }

    fn build(self, mut lane: impl FnMut(u32) -> u64) -> u128 {
        (0..self.lanes).fold(0, |all, i| {
            all | u128::from(lane(i) & self.mask()) << (self.bits * i)
        })
    }

    /// The range of numbers a lane holds.
    fn range(self, signed: bool) -> (i128, i128) {
        if signed {
            (-1 << (self.bits - 1), (1 << (self.bits - 1)) - 1)
        } else {
            (0, (1 << self.bits) - 1)
        }
    }

    /// Lanes twice as wide.
    fn widened(self) -> Self {
        Self {
            bits: 2 * self.bits,
            ..self
        }
    }
}

fn is_scalar(w: Word) -> bool {
    w.bit(28)
}

fn all_ones(yes: bool) -> u64 {
    if yes { u64::MAX } else { 0 }
}

pub(crate) fn select(w: Word) -> Option<VectorFn> {
    let scalar = is_scalar(w);
    // Bit 31 is clear in all of them. Scalar forms have bit 30 set.
    if w.bit(31) || scalar && !w.bit(30) {
        return None;
    }
    if w.bit(24) {
        return Some(match (w.bit(10), w.bit(23)) {
            (false, _) => by_element,
            (true, false) if w.field(22, 19) != 0 => shift_immediate,
            (true, false) if !scalar => modified_immediate,
            _ => return None,
        });
    }
    let low = w.field(11, 10);
    if w.bit(21) {
        return Some(match (w.field(20, 17), low) {
            (_, 1 | 3) => three_same,
            (_, 0) => three_different,
            (0b0000, _) => two_registers,
            (0b1000, _) if scalar => pairwise,
            (0b1000, _) => across,
            (0b0100, _) if scalar && !w.bit(29) => crypto::sha_two,
            (0b0100, _) if w.field(31, 22) == 0b01_0011_1000 => crypto::aes,
            _ => return None,
        });
    }
    if w.bit(15) {
        return None;
    }
    Some(match (scalar, w.bit(29), low) {
        (true, false, 0) if w.field(23, 22) == 0 => crypto::sha_three,
        (_, _, 1 | 3) if w.field(23, 22) == 0 => copy,
        (false, false, 0) if w.field(23, 22) == 0 => table,
        (false, false, 2) => permute,
        (false, true, 0 | 2) if w.field(23, 22) == 0 => extract,
        _ => return None,
    })
}

/// Operands and lanes of most instructions.
struct Operands {
    w: Word,
    d: usize,
    n: u128,
    m: u128,
    old: u128,
    unsigned: bool,
    size: u32,
}

impl Operands {
    fn new(cpu: &Cpu, word: u32) -> Self {
        let w = Word(word);
        let d = usize::from(w.rd());
        Self {
            w,
            d,
            n: cpu.v[usize::from(w.rn())],
            m: cpu.v[usize::from(w.rm())],
            old: cpu.v[d],
            unsigned: w.bit(29),
            size: w.field(23, 22),
        }
    }
}

impl Cpu {
    /// Fits a number into a lane and notes if it had to change.
    fn saturate(&mut self, shape: Shape, value: i128, signed: bool) -> u64 {
        let (low, high) = shape.range(signed);
        let result = value.clamp(low, high);
        if result != value {
            self.fpsr |= SATURATED;
        }
        result as u64
    }

    /// Shifts left by a signed amount, as `SSHL` and its relatives do.
    fn shift_by_register(
        &mut self,
        shape: Shape,
        value: i128,
        amount: i32,
        signed: bool,
        round: bool,
        saturate: bool,
    ) -> u64 {
        let result = if amount >= 0 {
            if saturate || (amount as u32) < shape.bits {
                // Numbers have at most 64 bits, so this keeps an overflow
                // visible.
                value << amount.min(63)
            } else {
                0
            }
        } else {
            shift_right(value, amount.unsigned_abs(), round)
        };
        if saturate {
            // Beyond the lane size everything but zero overflows.
            let result = if amount >= shape.bits as i32 && value != 0 {
                if value < 0 { i128::MIN } else { i128::MAX }
            } else {
                result
            };
            self.saturate(shape, result, signed)
        } else {
            result as u64
        }
    }
}

fn shift_right(value: i128, amount: u32, round: bool) -> i128 {
    let amount = amount.min(100);
    let half = if round && amount > 0 {
        1 << (amount - 1)
    } else {
        0
    };
    (value + half) >> amount
}

fn three_same(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let opcode = o.w.field(15, 11);
    if opcode >= 0b11000 {
        return three_same_fp(cpu, &o, opcode);
    }
    if opcode == 0b00011 {
        if is_scalar(o.w) {
            return false;
        }
        let (n, m, d) = (o.n, o.m, o.old);
        let result = match (o.unsigned, o.size) {
            (false, 0) => n & m,
            (false, 1) => n & !m,
            (false, 2) => n | m,
            (false, _) => n | !m,
            (true, 0) => n ^ m,
            // BSL, BIT, BIF
            (true, 1) => n & d | m & !d,
            (true, 2) => n & m | d & !m,
            (true, _) => n & !m | d & m,
        };
        cpu.v[o.d] = result & all(o.w);
        return true;
    }
    let shape = Shape::new(o.w, o.size);
    let signed = !o.unsigned;
    let lanes = |i| (shape.get(o.n, i), shape.get(o.m, i), shape.get(o.old, i));
    let pair = |i: u32| {
        let half = shape.lanes / 2;
        let (from, at) = if i < half { (o.n, i) } else { (o.m, i - half) };
        (shape.get(from, 2 * at), shape.get(from, 2 * at + 1))
    };
    let number = |value| shape.number(value, signed);
    let wide_lanes = o.size == 3;
    // 64-bit lanes only come in pairs or as scalars, and scalars mostly have
    // 64 bits.
    let scalar = is_scalar(o.w);
    if wide_lanes && !scalar && !o.w.bit(30) {
        return false;
    }
    let result = match opcode {
        // Halving adds and subtracts, with and without rounding.
        0b00000 => shape.build(|i| ((number(lanes(i).0) + number(lanes(i).1)) >> 1) as u64),
        0b00010 => shape.build(|i| ((number(lanes(i).0) + number(lanes(i).1) + 1) >> 1) as u64),
        0b00100 => shape.build(|i| ((number(lanes(i).0) - number(lanes(i).1)) >> 1) as u64),
        0b00001 => shape.build(|i| {
            let sum = number(lanes(i).0) + number(lanes(i).1);
            cpu.saturate(shape, sum, signed)
        }),
        0b00101 => shape.build(|i| {
            let difference = number(lanes(i).0) - number(lanes(i).1);
            cpu.saturate(shape, difference, signed)
        }),
        0b00110 => shape.build(|i| all_ones(number(lanes(i).0) > number(lanes(i).1))),
        0b00111 => shape.build(|i| all_ones(number(lanes(i).0) >= number(lanes(i).1))),
        0b01000..=0b01011 => shape.build(|i| {
            let (n, m, _) = lanes(i);
            let (saturate, round) = (opcode & 1 != 0, opcode & 2 != 0);
            cpu.shift_by_register(shape, number(n), (m as i8).into(), signed, round, saturate)
        }),
        0b01100 => shape.build(|i| number(lanes(i).0).max(number(lanes(i).1)) as u64),
        0b01101 => shape.build(|i| number(lanes(i).0).min(number(lanes(i).1)) as u64),
        0b01110 | 0b01111 => shape.build(|i| {
            let (n, m, d) = lanes(i);
            let difference = number(n).abs_diff(number(m)) as u64;
            difference.wrapping_add(if opcode & 1 != 0 { d } else { 0 })
        }),
        0b10000 if signed => shape.build(|i| lanes(i).0.wrapping_add(lanes(i).1)),
        0b10000 => shape.build(|i| lanes(i).0.wrapping_sub(lanes(i).1)),
        0b10001 if signed => shape.build(|i| all_ones(lanes(i).0 & lanes(i).1 != 0)),
        0b10001 => shape.build(|i| all_ones(lanes(i).0 == lanes(i).1)),
        0b10010 => shape.build(|i| {
            let (n, m, d) = lanes(i);
            let product = n.wrapping_mul(m);
            if signed {
                d.wrapping_add(product)
            } else {
                d.wrapping_sub(product)
            }
        }),
        0b10011 if signed => shape.build(|i| lanes(i).0.wrapping_mul(lanes(i).1)),
        0b10011 if o.size == 0 => {
            shape.build(|i| crypto::polynomial_multiply(lanes(i).0, lanes(i).1) as u64)
        }
        0b10100 => shape.build(|i| number(pair(i).0).max(number(pair(i).1)) as u64),
        0b10101 => shape.build(|i| number(pair(i).0).min(number(pair(i).1)) as u64),
        0b10110 if matches!(o.size, 1 | 2) => shape.build(|i| {
            let (n, m, _) = lanes(i);
            doubling_high(cpu, shape, n, m, o.unsigned)
        }),
        0b10111 if signed => shape.build(|i| pair(i).0.wrapping_add(pair(i).1)),
        _ => return false,
    };
    cpu.v[o.d] = result;
    true
}

/// `SQDMULH` and, with rounding, `SQRDMULH`.
fn doubling_high(cpu: &mut Cpu, shape: Shape, n: u64, m: u64, round: bool) -> u64 {
    let product = 2 * shape.signed(n) * shape.signed(m);
    let high = shift_right(product, shape.bits, round);
    cpu.saturate(shape, high, true)
}

/// The bits of the register that the instruction covers.
fn all(w: Word) -> u128 {
    if w.bit(30) {
        u128::MAX
    } else {
        u64::MAX.into()
    }
}

fn three_same_fp(cpu: &mut Cpu, o: &Operands, opcode: u32) -> bool {
    let (double, variant) = (o.size & 1 != 0, o.size & 2 != 0);
    if double && !o.w.bit(30) {
        return false;
    }
    let shape = Shape::new(o.w, if double { 3 } else { 2 });
    let sign = fp::sign_bit(double);
    let float = |bits| fp::to_f64(double, bits);
    let lanes = |i| (shape.get(o.n, i), shape.get(o.m, i));
    let pair = |i: u32| {
        let half = shape.lanes / 2;
        let (from, at) = if i < half { (o.n, i) } else { (o.m, i - half) };
        (shape.get(from, 2 * at), shape.get(from, 2 * at + 1))
    };
    let minimum = |max, min| if variant { min } else { max };
    let simple = |op| shape.build(|i| fp::arithmetic(double, op, lanes(i).0, lanes(i).1));
    let paired = |op| shape.build(|i| fp::arithmetic(double, op, pair(i).0, pair(i).1));
    let compare = |test: fn(f64, f64) -> bool, magnitude: bool| {
        shape.build(|i| {
            let (n, m) = lanes(i);
            let keep = if magnitude { !sign } else { u64::MAX };
            all_ones(test(float(n & keep), float(m & keep)))
        })
    };
    cpu.v[o.d] = match (opcode, o.unsigned) {
        (0b11000, false) => simple(minimum(Arithmetic::MaxNumber, Arithmetic::MinNumber)),
        (0b11000, true) => paired(minimum(Arithmetic::MaxNumber, Arithmetic::MinNumber)),
        (0b11001, false) => shape.build(|i| {
            let (n, m) = lanes(i);
            let n = if variant { n ^ sign } else { n };
            fp::fused(double, shape.get(o.old, i), n, m)
        }),
        (0b11010, false) => simple(minimum(Arithmetic::Add, Arithmetic::Sub)),
        (0b11010, true) if !variant => paired(Arithmetic::Add),
        // FABD
        (0b11010, true) => {
            shape.build(|i| fp::arithmetic(double, Arithmetic::Sub, lanes(i).0, lanes(i).1) & !sign)
        }
        (0b11011, false) if !variant => simple(Arithmetic::MulExtended),
        (0b11011, true) if !variant => simple(Arithmetic::Mul),
        (0b11100, false) if !variant => compare(|a, b| a == b, false),
        (0b11100, true) if !variant => compare(|a, b| a >= b, false),
        (0b11100, true) => compare(|a, b| a > b, false),
        (0b11101, true) if !variant => compare(|a, b| a >= b, true),
        (0b11101, true) => compare(|a, b| a > b, true),
        (0b11110, false) => simple(minimum(Arithmetic::Max, Arithmetic::Min)),
        (0b11110, true) => paired(minimum(Arithmetic::Max, Arithmetic::Min)),
        (0b11111, false) => simple(minimum(Arithmetic::ReciprocalStep, Arithmetic::RootStep)),
        (0b11111, true) if !variant => simple(Arithmetic::Div),
        _ => return false,
    };
    true
}

fn three_different(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let opcode = o.w.field(15, 12);
    let scalar = is_scalar(o.w);
    let polynomial = opcode == 0b1110;
    if o.size == 3 && !polynomial {
        return false;
    }
    let bits = 8 << o.size;
    let narrow = Shape {
        bits,
        lanes: if scalar { 1 } else { 64 / bits },
    };
    let wide = narrow.widened();
    let signed = !o.unsigned;
    // The second forms take the upper halves.
    let upper = if o.w.bit(30) && !scalar { 64 } else { 0 };
    let (n, m) = (o.n >> upper, o.m >> upper);
    let lanes = |i| {
        let (n, m) = (narrow.get(n, i), narrow.get(m, i));
        (narrow.number(n, signed), narrow.number(m, signed))
    };
    if polynomial {
        cpu.v[o.d] = match o.size {
            0 => wide
                .build(|i| crypto::polynomial_multiply(narrow.get(n, i), narrow.get(m, i)) as u64),
            3 => crypto::polynomial_multiply(n as u64, m as u64),
            _ => return false,
        };
        return !o.unsigned && !scalar;
    }
    let wide_n = |i| wide.number(wide.get(o.n, i), signed);
    let old = |i| wide.get(o.old, i);
    let result = match opcode {
        0b0000 => wide.build(|i| (lanes(i).0 + lanes(i).1) as u64),
        0b0001 => wide.build(|i| (wide_n(i) + lanes(i).1) as u64),
        0b0010 => wide.build(|i| (lanes(i).0 - lanes(i).1) as u64),
        0b0011 => wide.build(|i| (wide_n(i) - lanes(i).1) as u64),
        // ADDHN, SUBHN and, unsigned, their rounding forms
        0b0100 | 0b0110 => {
            let result = narrow.build(|i| {
                let (n, m) = (wide.get(o.n, i), wide.get(o.m, i));
                let sum = if opcode == 0b0100 {
                    n.wrapping_add(m)
                } else {
                    n.wrapping_sub(m)
                };
                let half = if o.unsigned { 1 << (bits - 1) } else { 0 };
                sum.wrapping_add(half) >> bits
            });
            cpu.v[o.d] = merge_narrow(o.w, o.old, result);
            return !scalar;
        }
        0b0101 => wide.build(|i| {
            let (n, m) = lanes(i);
            old(i).wrapping_add(n.abs_diff(m) as u64)
        }),
        0b0111 => wide.build(|i| lanes(i).0.abs_diff(lanes(i).1) as u64),
        0b1000 => wide.build(|i| old(i).wrapping_add((lanes(i).0 * lanes(i).1) as u64)),
        0b1010 => wide.build(|i| old(i).wrapping_sub((lanes(i).0 * lanes(i).1) as u64)),
        0b1100 => wide.build(|i| (lanes(i).0 * lanes(i).1) as u64),
        0b1001 | 0b1011 | 0b1101 if signed && o.size != 0 => wide.build(|i| {
            let (n, m) = lanes(i);
            let kind = match opcode {
                0b1001 => Doubling::Add,
                0b1011 => Doubling::Subtract,
                _ => Doubling::Replace,
            };
            doubling_long(cpu, wide, kind, old(i), n, m)
        }),
        _ => return false,
    };
    cpu.v[o.d] = result;
    !scalar || opcode & 1 != 0 && opcode & 8 != 0
}

/// What a saturating doubling multiplication does with the old value.
#[derive(Clone, Copy)]
enum Doubling {
    Replace,
    Add,
    Subtract,
}

/// `SQDMULL`, `SQDMLAL` and `SQDMLSL`.
fn doubling_long(cpu: &mut Cpu, wide: Shape, kind: Doubling, old: u64, n: i128, m: i128) -> u64 {
    let product = cpu.saturate(wide, 2 * n * m, true);
    let (product, old) = (wide.signed(product), wide.signed(old));
    let sum = match kind {
        Doubling::Replace => product,
        Doubling::Add => old + product,
        Doubling::Subtract => old - product,
    };
    cpu.saturate(wide, sum, true)
}

/// Narrowing instructions fill the low half and clear the rest, or keep the
/// low half and fill the upper.
fn merge_narrow(w: Word, old: u128, result: u128) -> u128 {
    if w.bit(30) && !is_scalar(w) {
        old & u128::from(u64::MAX) | result << 64
    } else {
        result
    }
}

fn by_element(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let opcode = o.w.field(15, 12);
    let scalar = is_scalar(o.w);
    let (h, l, m) = (o.w.field(11, 11), o.w.field(21, 21), o.w.field(20, 20));
    let float = matches!(opcode, 0b0001 | 0b0101 | 0b1001);
    // Halfword lanes need the M bit for the index and have 16 registers.
    let size = if float { 2 + (o.size & 1) } else { o.size };
    let (index, register) = match size {
        1 => (h << 2 | l << 1 | m, o.w.field(19, 16)),
        2 => (h << 1 | l, o.w.field(20, 16)),
        3 if l == 0 => (h, o.w.field(20, 16)),
        _ => return false,
    };
    let shape = Shape::new(o.w, size);
    let element = shape.get(cpu.v[register as usize], index);
    if float {
        if o.size & 2 == 0 || size == 3 && !o.w.bit(30) {
            return false;
        }
        let double = size == 3;
        let result = shape.build(|i| {
            let n = shape.get(o.n, i);
            match (opcode, o.unsigned) {
                (0b0001, _) => fp::fused(double, shape.get(o.old, i), n, element),
                (0b0101, _) => {
                    let n = n ^ fp::sign_bit(double);
                    fp::fused(double, shape.get(o.old, i), n, element)
                }
                (_, false) => fp::arithmetic(double, Arithmetic::Mul, n, element),
                (_, true) => fp::arithmetic(double, Arithmetic::MulExtended, n, element),
            }
        });
        cpu.v[o.d] = result;
        return true;
    }
    if size == 3 {
        return false;
    }
    let signed = !o.unsigned;
    let upper = if o.w.bit(30) && !scalar { 64 } else { 0 };
    let narrow = Shape {
        bits: shape.bits,
        lanes: if scalar { 1 } else { 64 / shape.bits },
    };
    let wide = narrow.widened();
    let long = |i| {
        let n = narrow.get(o.n >> upper, i);
        (narrow.number(n, signed), narrow.number(element, signed))
    };
    let old = |i| wide.get(o.old, i);
    let result = match (opcode, o.unsigned) {
        (0b1000, false) => shape.build(|i| shape.get(o.n, i).wrapping_mul(element)),
        (0b0000 | 0b0100, true) => shape.build(|i| {
            let product = shape.get(o.n, i).wrapping_mul(element);
            let old = shape.get(o.old, i);
            if opcode == 0 {
                old.wrapping_add(product)
            } else {
                old.wrapping_sub(product)
            }
        }),
        (0b1100 | 0b1101, false) => {
            shape.build(|i| doubling_high(cpu, shape, shape.get(o.n, i), element, opcode & 1 != 0))
        }
        (0b0010, _) => wide.build(|i| old(i).wrapping_add((long(i).0 * long(i).1) as u64)),
        (0b0110, _) => wide.build(|i| old(i).wrapping_sub((long(i).0 * long(i).1) as u64)),
        (0b1010, _) => wide.build(|i| (long(i).0 * long(i).1) as u64),
        (0b0011 | 0b0111 | 0b1011, false) => wide.build(|i| {
            let (n, m) = long(i);
            let kind = match opcode {
                0b0011 => Doubling::Add,
                0b0111 => Doubling::Subtract,
                _ => Doubling::Replace,
            };
            doubling_long(cpu, wide, kind, old(i), n, m)
        }),
        _ => return false,
    };
    cpu.v[o.d] = result;
    true
}

fn shift_immediate(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let encoded = o.w.field(22, 16);
    let size = o.w.field(22, 19).ilog2();
    let scalar = is_scalar(o.w);
    let shape = Shape::new(o.w, size);
    let (right, left) = (2 * shape.bits - encoded, encoded - shape.bits);
    let signed = !o.unsigned;
    let opcode = o.w.field(15, 11);
    let n = |i| shape.get(o.n, i);
    let number = |i| shape.number(n(i), signed);
    let old = |i| shape.get(o.old, i);
    if matches!(opcode, 0b10000..=0b10100) {
        return shift_and_resize(cpu, &o, size, opcode, right, left);
    }
    if size == 3 && !o.w.bit(30) {
        return false;
    }
    let result = match (opcode, o.unsigned) {
        // Shifts right, rounding with bit 2, accumulating with bit 1.
        (0b00000 | 0b00010 | 0b00100 | 0b00110, _) => shape.build(|i| {
            let shifted = shift_right(number(i), right, opcode & 4 != 0) as u64;
            shifted.wrapping_add(if opcode & 2 != 0 { old(i) } else { 0 })
        }),
        // SRI keeps the bits that the shift leaves open, as SLI does.
        (0b01000, true) => shape.build(|i| {
            let open = shape.mask().checked_shr(right).unwrap_or(0);
            old(i) & !open | n(i).checked_shr(right).unwrap_or(0) & open
        }),
        (0b01010, false) => shape.build(|i| n(i) << left),
        (0b01010, true) => shape.build(|i| old(i) & !(shape.mask() << left) | n(i) << left),
        // SQSHLU, then SQSHL and UQSHL
        (0b01100, true) => shape.build(|i| {
            let value = shape.signed(n(i)) << left;
            cpu.saturate(shape, value, false)
        }),
        (0b01110, _) => shape.build(|i| {
            let value = number(i) << left;
            cpu.saturate(shape, value, signed)
        }),
        (0b11100, _) if size >= 2 => {
            shape.build(|i| fp::from_integer(size == 3, n(i), signed, size == 3, right))
        }
        (0b11111, _) if size >= 2 => shape.build(|i| {
            let wide = size == 3;
            fp::to_integer(wide, n(i), Rounding::Zero, right, signed, wide)
        }),
        _ => return false,
    };
    cpu.v[o.d] = result;
    !scalar || size == 3 || opcode & 0b01000 != 0
}

/// The shifts that halve or double the lane size.
fn shift_and_resize(
    cpu: &mut Cpu,
    o: &Operands,
    size: u32,
    opcode: u32,
    right: u32,
    left: u32,
) -> bool {
    if size == 3 {
        return false;
    }
    let scalar = is_scalar(o.w);
    let bits = 8 << size;
    let narrow = Shape {
        bits,
        lanes: if scalar { 1 } else { 64 / bits },
    };
    let wide = narrow.widened();
    if opcode == 0b10100 {
        // SSHLL, USHLL
        let upper = if o.w.bit(30) { 64 } else { 0 };
        cpu.v[o.d] = wide
            .build(|i| (narrow.number(narrow.get(o.n >> upper, i), !o.unsigned) << left) as u64);
        return !scalar;
    }
    let round = opcode & 1 != 0;
    // The plain forms and SQSHRUN share an opcode; the others saturate.
    let (from_signed, to_signed, saturate) = match (opcode & 2 != 0, o.unsigned) {
        (false, false) => (false, false, false),
        (false, true) => (true, false, true),
        (true, unsigned) => (!unsigned, !unsigned, true),
    };
    let result = narrow.build(|i| {
        let value = shift_right(wide.number(wide.get(o.n, i), from_signed), right, round);
        if saturate {
            cpu.saturate(narrow, value, to_signed)
        } else {
            value as u64
        }
    });
    cpu.v[o.d] = merge_narrow(o.w, o.old, result);
    !scalar || saturate
}

fn modified_immediate(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let imm = u64::from(w.field(18, 16) << 5 | w.field(9, 5));
    let (mode, op) = (w.field(15, 12), w.bit(29));
    let double_word = |value: u64| value | value << 32;
    let quad = |value: u64| double_word(value | value << 16);
    let value = match mode {
        0b0000..=0b0111 => double_word(imm << (8 * (mode >> 1))),
        0b1000..=0b1011 => quad(imm << (8 * (mode >> 1 & 1))),
        // Shifts ones in.
        0b1100 => double_word(imm << 8 | 0xff),
        0b1101 => double_word(imm << 16 | 0xffff),
        0b1110 if !op => imm * 0x0101_0101_0101_0101,
        0b1110 => (0..8)
            .filter(|bit| imm >> bit & 1 != 0)
            .fold(0, |value, byte| value | 0xff << (8 * byte)),
        _ if !op => double_word(fp::expand_immediate(false, imm as u32)),
        _ => fp::expand_immediate(true, imm as u32),
    };
    if w.bit(11) || mode == 0b1111 && op && !w.bit(30) {
        return false;
    }
    let value = u128::from(value) << 64 | u128::from(value);
    let d = usize::from(w.rd());
    let old = cpu.v[d];
    let combine = mode < 0b1100 && mode & 1 != 0;
    let result = match (combine, op) {
        (true, false) => old | value,
        (true, true) => old & !value,
        (false, true) if mode < 0b1110 => !value,
        _ => value,
    };
    cpu.v[d] = result & all(w);
    true
}

fn copy(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let (imm5, imm4) = (w.field(20, 16), w.field(14, 11));
    let size = imm5.trailing_zeros();
    if size > 3 {
        return false;
    }
    let shape = Shape::new(w, size);
    let index = imm5 >> (size + 1);
    let (d, n) = (usize::from(w.rd()), usize::from(w.rn()));
    let insert = |old: u128, at: u32, value: u64| {
        let shift = shape.bits * at;
        old & !(u128::from(shape.mask()) << shift) | u128::from(value & shape.mask()) << shift
    };
    match (w.bit(29), imm4) {
        // DUP from an element, which is also the scalar form, or a register
        (false, 0b0000) => {
            let value = shape.get(cpu.v[n], index);
            cpu.v[d] = shape.build(|_| value);
        }
        _ if is_scalar(w) => return false,
        (false, 0b0001) => {
            let value = cpu.reg(w.rn());
            cpu.v[d] = shape.build(|_| value);
        }
        (false, 0b0011) => cpu.v[d] = insert(cpu.v[d], index, cpu.reg(w.rn())),
        (false, 0b0101 | 0b0111) => {
            let value = shape.get(cpu.v[n], index);
            let wide = w.bit(30);
            let result = if imm4 == 0b0111 {
                value
            } else if wide {
                shape.signed(value) as u64
            } else {
                shape.signed(value) as u64 & 0xffff_ffff
            };
            cpu.set_reg(w.rd(), result);
        }
        (true, _) => {
            let value = shape.get(cpu.v[n], imm4 >> size);
            cpu.v[d] = insert(cpu.v[d], index, value);
        }
        _ => return false,
    }
    true
}

fn table(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let registers = w.field(14, 13) as usize + 1;
    let first = usize::from(w.rn());
    let lookup: Vec<u8> = (0..registers)
        .flat_map(|r| cpu.v[(first + r) % 32].to_le_bytes())
        .collect();
    let d = usize::from(w.rd());
    let (old, indices) = (cpu.v[d], cpu.v[usize::from(w.rm())]);
    let extend = w.bit(12);
    let shape = Shape::new(w, 0);
    cpu.v[d] = shape.build(|i| {
        let index = shape.get(indices, i) as usize;
        let missing = if extend { shape.get(old, i) } else { 0 };
        lookup.get(index).map_or(missing, |&byte| byte.into())
    });
    true
}

fn permute(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let shape = Shape::new(o.w, o.size);
    if o.size == 3 && !o.w.bit(30) {
        return false;
    }
    let second = u32::from(o.w.bit(14));
    let half = shape.lanes / 2;
    let either = |from_m: bool, lane| shape.get(if from_m { o.m } else { o.n }, lane);
    cpu.v[o.d] = match o.w.field(13, 12) {
        // UZP: every other lane of the pair
        1 => shape.build(|i| {
            let at = 2 * i + second;
            either(at >= shape.lanes, at % shape.lanes)
        }),
        // TRN
        2 => shape.build(|i| either(i & 1 != 0, (i & !1) + second)),
        // ZIP
        3 => shape.build(|i| either(i & 1 != 0, i / 2 + second * half)),
        _ => return false,
    };
    true
}

fn extract(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let shift = 8 * o.w.field(14, 11);
    cpu.v[o.d] = if o.w.bit(30) {
        if shift == 0 {
            o.n
        } else {
            o.n >> shift | o.m << (128 - shift)
        }
    } else {
        if shift >= 64 {
            return false;
        }
        let low = u128::from(u64::MAX);
        ((o.n & low | o.m << 64) >> shift) & low
    };
    true
}

fn across(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let opcode = o.w.field(16, 12);
    let signed = !o.unsigned;
    if matches!(opcode, 0b01100 | 0b01111) {
        // FMAXNMV and FMAXV, on four singles
        if !o.unsigned || !o.w.bit(30) || o.size & 1 != 0 {
            return false;
        }
        let op = match (opcode, o.size & 2 != 0) {
            (0b01100, false) => Arithmetic::MaxNumber,
            (0b01100, true) => Arithmetic::MinNumber,
            (_, false) => Arithmetic::Max,
            (_, true) => Arithmetic::Min,
        };
        let shape = Shape::new(o.w, 2);
        let of = |a, b| fp::arithmetic(false, op, a, b);
        let low = of(shape.get(o.n, 0), shape.get(o.n, 1));
        let high = of(shape.get(o.n, 2), shape.get(o.n, 3));
        cpu.v[o.d] = of(low, high).into();
        return true;
    }
    if o.size == 3 || o.size == 2 && !o.w.bit(30) {
        return false;
    }
    let shape = Shape::new(o.w, o.size);
    let numbers = (0..shape.lanes).map(|i| shape.number(shape.get(o.n, i), signed));
    let (result, bits) = match opcode {
        0b00011 => (numbers.sum(), 2 * shape.bits),
        0b11011 if signed => (numbers.sum(), shape.bits),
        0b01010 => (numbers.max().unwrap_or(0), shape.bits),
        0b11010 => (numbers.min().unwrap_or(0), shape.bits),
        _ => return false,
    };
    cpu.v[o.d] = u128::from(result as u64 & u64::MAX >> (64 - bits));
    true
}

/// The scalar pairwise instructions.
fn pairwise(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let opcode = o.w.field(16, 12);
    if !o.unsigned {
        // ADDP
        cpu.v[o.d] = u128::from((o.n as u64).wrapping_add((o.n >> 64) as u64));
        return opcode == 0b11011 && o.size == 3;
    }
    let double = o.size & 1 != 0;
    let minimum = o.size & 2 != 0;
    let op = match (opcode, minimum) {
        (0b01100, false) => Arithmetic::MaxNumber,
        (0b01100, true) => Arithmetic::MinNumber,
        (0b01101, false) => Arithmetic::Add,
        (0b01111, false) => Arithmetic::Max,
        (0b01111, true) => Arithmetic::Min,
        _ => return false,
    };
    let shape = Shape::new(o.w, if double { 3 } else { 2 });
    let result = fp::arithmetic(double, op, shape.get(o.n, 0), shape.get(o.n, 1));
    cpu.v[o.d] = result.into();
    true
}

fn two_registers(cpu: &mut Cpu, word: u32) -> bool {
    let o = Operands::new(cpu, word);
    let opcode = o.w.field(16, 12);
    let scalar = is_scalar(o.w);
    let float = matches!(opcode, 0b01100..=0b01111 | 0b11000..=0b11111);
    if float {
        return two_registers_fp(cpu, &o, opcode);
    }
    let shape = Shape::new(o.w, o.size);
    let signed = !o.unsigned;
    let n = |i| shape.get(o.n, i);
    let old = |i| shape.get(o.old, i);
    let as_signed = |i| shape.signed(n(i));
    let reverse = |container: u32| {
        let group = container / shape.bits;
        shape.build(|i| n(i ^ (group - 1)))
    };
    let bytes = Shape::new(o.w, 0);
    let long = || Shape {
        bits: 2 * shape.bits,
        lanes: shape.lanes / 2,
    };
    let pair = |i: u32| {
        let number = |lane| shape.number(n(lane), signed);
        (number(2 * i) + number(2 * i + 1)) as u64
    };
    if o.size == 3 && !scalar && !o.w.bit(30) {
        return false;
    }
    cpu.v[o.d] = match (opcode, o.unsigned) {
        (0b00000, false) if o.size < 3 => reverse(64),
        (0b00000, true) if o.size < 2 => reverse(32),
        (0b00001, false) if o.size == 0 => reverse(16),
        (0b00010, _) if o.size < 3 => long().build(pair),
        (0b00110, _) if o.size < 3 => {
            let shape = long();
            shape.build(|i| shape.get(o.old, i).wrapping_add(pair(i)))
        }
        // SUQADD, USQADD: adds a number of the other signedness
        (0b00011, _) => shape.build(|i| {
            let sum = shape.number(old(i), signed) + shape.number(n(i), !signed);
            cpu.saturate(shape, sum, signed)
        }),
        (0b00100, _) if o.size < 3 => shape.build(|i| {
            let value = n(i) << (64 - shape.bits);
            if signed {
                let same = (value ^ value << 1).leading_zeros();
                u64::from(same.min(shape.bits - 1))
            } else {
                u64::from(value.leading_zeros().min(shape.bits))
            }
        }),
        (0b00101, false) if o.size == 0 => shape.build(|i| n(i).count_ones().into()),
        (0b00101, true) if o.size == 0 => !o.n & all(o.w),
        (0b00101, true) if o.size == 1 => {
            bytes.build(|i| (bytes.get(o.n, i) as u8).reverse_bits().into())
        }
        (0b00111, _) => shape.build(|i| {
            let value = as_signed(i);
            let value = if signed { value.abs() } else { -value };
            cpu.saturate(shape, value, true)
        }),
        (0b01000, false) => shape.build(|i| all_ones(as_signed(i) > 0)),
        (0b01000, true) => shape.build(|i| all_ones(as_signed(i) >= 0)),
        (0b01001, false) => shape.build(|i| all_ones(as_signed(i) == 0)),
        (0b01001, true) => shape.build(|i| all_ones(as_signed(i) <= 0)),
        (0b01010, false) => shape.build(|i| all_ones(as_signed(i) < 0)),
        (0b01011, false) => shape.build(|i| as_signed(i).unsigned_abs() as u64),
        (0b01011, true) => shape.build(|i| n(i).wrapping_neg()),
        (0b10010 | 0b10100, _) if o.size < 3 => return narrow(cpu, &o, opcode),
        // SHLL: shifts by the lane size
        (0b10011, true) if o.size < 3 && !scalar => {
            let upper = if o.w.bit(30) { 64 } else { 0 };
            let source = Shape {
                bits: shape.bits,
                lanes: 64 / shape.bits,
            };
            let wide = source.widened();
            wide.build(|i| source.get(o.n >> upper, i) << shape.bits)
        }
        (0b10110 | 0b10111, _) => return convert_size(cpu, &o, opcode),
        _ => return false,
    };
    true
}

/// `XTN`, `SQXTUN`, `SQXTN` and `UQXTN`.
fn narrow(cpu: &mut Cpu, o: &Operands, opcode: u32) -> bool {
    let bits = 8 << o.size;
    let shape = Shape {
        bits,
        lanes: if is_scalar(o.w) { 1 } else { 64 / bits },
    };
    let wide = shape.widened();
    let result = shape.build(|i| {
        let value = wide.get(o.n, i);
        match (opcode, o.unsigned) {
            (0b10010, false) => value,
            (0b10010, true) => cpu.saturate(shape, wide.signed(value), false),
            (_, unsigned) => cpu.saturate(shape, wide.number(value, !unsigned), !unsigned),
        }
    });
    cpu.v[o.d] = merge_narrow(o.w, o.old, result);
    true
}

/// `FCVTN` and `FCVTL`, between halves, singles and doubles.
fn convert_size(cpu: &mut Cpu, o: &Operands, opcode: u32) -> bool {
    if o.unsigned && opcode == 0b10110 && o.size == 1 {
        // FCVTXN, which has a scalar form
        let lanes = if is_scalar(o.w) { 1 } else { 2 };
        let shape = Shape { bits: 32, lanes };
        let wide = shape.widened();
        let result = shape.build(|i| fp::single_to_odd(f64::from_bits(wide.get(o.n, i))).into());
        cpu.v[o.d] = merge_narrow(o.w, o.old, result);
        return true;
    }
    if is_scalar(o.w) || o.unsigned || o.size > 1 {
        return false;
    }
    let to_double = o.size == 1;
    let shape = Shape {
        bits: if to_double { 32 } else { 16 },
        lanes: if to_double { 2 } else { 4 },
    };
    let wide = shape.widened();
    if opcode == 0b10110 {
        let result = shape.build(|i| {
            let value = fp::to_f64(to_double, wide.get(o.n, i));
            if to_double {
                fp::single_from(value).into()
            } else {
                fp::double_to_half(value).into()
            }
        });
        cpu.v[o.d] = merge_narrow(o.w, o.old, result);
    } else {
        let upper = if o.w.bit(30) { 64 } else { 0 };
        cpu.v[o.d] = wide.build(|i| {
            let bits = shape.get(o.n >> upper, i);
            if to_double {
                fp::to_f64(false, bits).to_bits()
            } else {
                fp::single_from(fp::half_to_double(bits as u16)).into()
            }
        });
    }
    true
}

fn two_registers_fp(cpu: &mut Cpu, o: &Operands, opcode: u32) -> bool {
    let (double, variant) = (o.size & 1 != 0, o.size & 2 != 0);
    if double && !o.w.bit(30) {
        return false;
    }
    let shape = Shape::new(o.w, if double { 3 } else { 2 });
    let n = |i| shape.get(o.n, i);
    let sign = fp::sign_bit(double);
    let current = cpu.current_rounding();
    let compare = |test: fn(f64) -> bool| shape.build(|i| all_ones(test(fp::to_f64(double, n(i)))));
    let round = |rounding| shape.build(|i| fp::round_integral(double, n(i), rounding));
    let integer =
        |rounding| shape.build(|i| fp::to_integer(double, n(i), rounding, 0, !o.unsigned, double));
    cpu.v[o.d] = match (opcode, variant, o.unsigned) {
        (0b01100, true, false) => compare(|x| x > 0.0),
        (0b01100, true, true) => compare(|x| x >= 0.0),
        (0b01101, true, false) => compare(|x| x == 0.0),
        (0b01101, true, true) => compare(|x| x <= 0.0),
        (0b01110, true, false) => compare(|x| x < 0.0),
        (0b01111, true, false) => shape.build(|i| n(i) & !sign),
        (0b01111, true, true) => shape.build(|i| n(i) ^ sign),
        (0b11000, false, false) => round(Rounding::NearestEven),
        (0b11000, false, true) => round(Rounding::NearestAway),
        (0b11000, true, false) => round(Rounding::Up),
        (0b11001, false, false) => round(Rounding::Down),
        (0b11001, true, false) => round(Rounding::Zero),
        (0b11001, _, true) => round(current),
        (0b11010, false, _) => integer(Rounding::NearestEven),
        (0b11010, true, _) => integer(Rounding::Up),
        (0b11011, false, _) => integer(Rounding::Down),
        (0b11011, true, _) => integer(Rounding::Zero),
        (0b11100, false, _) => integer(Rounding::NearestAway),
        (0b11100, true, _) if !double && !is_scalar(o.w) => shape.build(|i| {
            let value = n(i);
            let estimate = if o.unsigned {
                root_table(value >> 23).filter(|_| value >> 30 != 0)
            } else {
                (value >> 31 != 0).then(|| reciprocal_table(value >> 23))
            };
            // Operands below the table's range saturate.
            estimate.map_or(u64::MAX, |estimate| estimate << 23)
        }),
        (0b11111, true, false) if is_scalar(o.w) => {
            shape.build(|i| fp::reciprocal_exponent(double, n(i)))
        }
        (0b11101, false, _) => {
            shape.build(|i| fp::from_integer(double, n(i), !o.unsigned, double, 0))
        }
        (0b11101, true, false) => shape.build(|i| reciprocal_estimate(double, n(i))),
        (0b11101, true, true) => shape.build(|i| root_estimate(double, n(i))),
        (0b11111, true, true) => shape.build(|i| fp::square_root(double, n(i))),
        _ => return false,
    };
    true
}

/// `RecipEstimate` of the architecture: 256/512 to 511/512 as the numerator,
/// and 512/256 down to 256/256 in return.
fn reciprocal_table(operand: u64) -> u64 {
    ((1 << 19) / (2 * operand + 1)).div_ceil(2)
}

/// `RecipSqrtEstimate`, for 128/512 to 511/512.
fn root_table(operand: u64) -> Option<u64> {
    let a = if operand < 256 {
        2 * operand + 1
    } else {
        2 * (operand / 2 * 2 + 1)
    };
    let b = (512..1024).find(|b| a * (b + 1) * (b + 1) >= 1 << 28)?;
    Some(b.div_ceil(2))
}

/// `FRECPE`
fn reciprocal_estimate(double: bool, bits: u64) -> u64 {
    let value = fp::to_f64(double, bits);
    if value == 0.0 || !value.is_finite() || value.is_subnormal() {
        return fp::arithmetic(double, Arithmetic::Div, one(double), bits);
    }
    let raw = value.to_bits();
    let estimate = reciprocal_table(256 + (raw >> 44 & 0xff));
    let exponent = (raw >> 52 & 0x7ff) as i32 - 1022;
    let result = estimate as f64 / 256.0 * 2f64.powi(-exponent);
    encode(double, result.copysign(value))
}

/// `FRSQRTE`
fn root_estimate(double: bool, bits: u64) -> u64 {
    let value = fp::to_f64(double, bits);
    let raw = value.to_bits();
    let exponent = (raw >> 52 & 0x7ff) as i32 - 1022;
    // The operand, scaled to a quarter up to one, in 512ths.
    let odd = exponent & 1 != 0;
    let scaled = if odd {
        128 + (raw >> 45 & 0x7f)
    } else {
        256 + (raw >> 44 & 0xff)
    };
    let regular = value > 0.0 && value.is_finite() && !value.is_subnormal();
    match root_table(scaled) {
        Some(estimate) if regular => {
            let half = (exponent + i32::from(odd)) / 2;
            encode(double, estimate as f64 / 256.0 * 2f64.powi(-half))
        }
        _ => {
            let root = fp::square_root(double, bits);
            fp::arithmetic(double, Arithmetic::Div, one(double), root)
        }
    }
}

fn one(double: bool) -> u64 {
    encode(double, 1.0)
}

fn encode(double: bool, value: f64) -> u64 {
    if double {
        value.to_bits()
    } else {
        fp::single_from(value).into()
    }
}
