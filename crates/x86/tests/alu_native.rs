//! Checks the arithmetic and its flags against the processor running the
//! tests, which is the one implementation of x86 nobody argues with.
//!
//! Flags the architecture leaves undefined are masked out of the comparison.
//! DAA and DAS do not exist in 64-bit mode, so they are checked against
//! decimal arithmetic instead.
#![cfg(target_arch = "x86_64")]

use std::arch::asm;

use femu_x86::arith::{self, Shift};
use femu_x86::{AF, CF, OF, PF, SF, STATUS, Width, ZF};

const WIDTHS: [Width; 4] = [Width::B1, Width::B2, Width::B4, Width::B8];

/// Runs `$body` between loading and saving the flags register.
macro_rules! with_flags {
    ($flags:ident, $body:expr, $($operands:tt)*) => {
        asm!("push {f}", "popfq", $body, "pushfq", "pop {f}", f = inout(reg) $flags, $($operands)*)
    };
}

/// `insn dst, src` at every width.
macro_rules! binary {
    ($name:ident, $insn:literal) => {
        fn $name(w: Width, a: u64, b: u64, flags: u64) -> (u64, u64) {
            let (mut a, mut f) = (a, flags);
            unsafe {
                match w {
                    Width::B1 => {
                        let mut low = a as u8;
                        with_flags!(f, concat!($insn, " {a}, {b}"),
                            a = inout(reg_byte) low, b = in(reg_byte) b as u8);
                        a = low.into();
                    }
                    Width::B2 => with_flags!(f, concat!($insn, " {a:x}, {b:x}"),
                        a = inout(reg) a, b = in(reg) b),
                    Width::B4 => with_flags!(f, concat!($insn, " {a:e}, {b:e}"),
                        a = inout(reg) a, b = in(reg) b),
                    Width::B8 => with_flags!(f, concat!($insn, " {a:r}, {b:r}"),
                        a = inout(reg) a, b = in(reg) b),
                }
            }
            (a & w.mask(), f)
        }
    };
}

/// `insn dst` at every width.
macro_rules! unary {
    ($name:ident, $insn:literal) => {
        fn $name(w: Width, a: u64, flags: u64) -> (u64, u64) {
            let (mut a, mut f) = (a, flags);
            unsafe {
                match w {
                    Width::B1 => {
                        let mut low = a as u8;
                        with_flags!(f, concat!($insn, " {a}"), a = inout(reg_byte) low);
                        a = low.into();
                    }
                    Width::B2 => with_flags!(f, concat!($insn, " {a:x}"), a = inout(reg) a),
                    Width::B4 => with_flags!(f, concat!($insn, " {a:e}"), a = inout(reg) a),
                    Width::B8 => with_flags!(f, concat!($insn, " {a:r}"), a = inout(reg) a),
                }
            }
            (a & w.mask(), f)
        }
    };
}

/// `insn dst, cl` at every width.
macro_rules! by_cl {
    ($name:ident, $insn:literal) => {
        fn $name(w: Width, a: u64, count: u8, flags: u64) -> (u64, u64) {
            let (mut a, mut f) = (a, flags);
            unsafe {
                match w {
                    Width::B1 => {
                        let mut low = a as u8;
                        with_flags!(f, concat!($insn, " {a}, cl"),
                            a = inout(reg_byte) low, in("cl") count);
                        a = low.into();
                    }
                    Width::B2 => with_flags!(f, concat!($insn, " {a:x}, cl"),
                        a = inout(reg) a, in("cl") count),
                    Width::B4 => with_flags!(f, concat!($insn, " {a:e}, cl"),
                        a = inout(reg) a, in("cl") count),
                    Width::B8 => with_flags!(f, concat!($insn, " {a:r}, cl"),
                        a = inout(reg) a, in("cl") count),
                }
            }
            (a & w.mask(), f)
        }
    };
}

/// `insn dst, fill, cl`, which has no byte form.
macro_rules! double_by_cl {
    ($name:ident, $insn:literal) => {
        fn $name(w: Width, a: u64, fill: u64, count: u8, flags: u64) -> (u64, u64) {
            let (mut a, mut f) = (a, flags);
            unsafe {
                match w {
                    Width::B1 => unreachable!(),
                    Width::B2 => with_flags!(f, concat!($insn, " {a:x}, {b:x}, cl"),
                        a = inout(reg) a, b = in(reg) fill, in("cl") count),
                    Width::B4 => with_flags!(f, concat!($insn, " {a:e}, {b:e}, cl"),
                        a = inout(reg) a, b = in(reg) fill, in("cl") count),
                    Width::B8 => with_flags!(f, concat!($insn, " {a:r}, {b:r}, cl"),
                        a = inout(reg) a, b = in(reg) fill, in("cl") count),
                }
            }
            (a & w.mask(), f)
        }
    };
}

/// `insn src` on the accumulator pair: `(lo, hi)` in, `(lo, hi, flags)` out.
macro_rules! accumulator {
    ($name:ident, $insn:literal) => {
        fn $name(w: Width, lo: u64, hi: u64, src: u64) -> (u64, u64, u64) {
            let (mut lo, mut hi, mut f) = (lo, hi, 0x202u64);
            unsafe {
                match w {
                    Width::B1 => {
                        let mut ax = (hi as u16) << 8 | lo as u16 & 0xff;
                        with_flags!(f, concat!($insn, " {b}"),
                            b = in(reg_byte) src as u8, inout("ax") ax);
                        (lo, hi) = (u64::from(ax & 0xff), u64::from(ax >> 8));
                    }
                    Width::B2 => with_flags!(f, concat!($insn, " {b:x}"),
                        b = in(reg) src, inout("rax") lo, inout("rdx") hi),
                    Width::B4 => with_flags!(f, concat!($insn, " {b:e}"),
                        b = in(reg) src, inout("rax") lo, inout("rdx") hi),
                    Width::B8 => with_flags!(f, concat!($insn, " {b:r}"),
                        b = in(reg) src, inout("rax") lo, inout("rdx") hi),
                }
            }
            (lo & w.mask(), hi & w.mask(), f)
        }
    };
}

binary!(native_add, "add");
binary!(native_adc, "adc");
binary!(native_sub, "sub");
binary!(native_sbb, "sbb");
binary!(native_and, "and");
binary!(native_or, "or");
binary!(native_xor, "xor");
unary!(native_inc, "inc");
unary!(native_dec, "dec");
unary!(native_neg, "neg");
by_cl!(native_rol, "rol");
by_cl!(native_ror, "ror");
by_cl!(native_rcl, "rcl");
by_cl!(native_rcr, "rcr");
by_cl!(native_shl, "shl");
by_cl!(native_shr, "shr");
by_cl!(native_sar, "sar");
double_by_cl!(native_shld, "shld");
double_by_cl!(native_shrd, "shrd");
accumulator!(native_mul, "mul");
accumulator!(native_imul, "imul");
accumulator!(native_div, "div");
accumulator!(native_idiv, "idiv");

/// A small deterministic generator; the values only need to be varied.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    /// Mostly random, with the boundary values that break flag logic mixed in.
    fn operand(&mut self, w: Width) -> u64 {
        let edges = [
            0,
            1,
            2,
            w.mask(),
            w.mask() - 1,
            w.sign_bit(),
            w.sign_bit() - 1,
            0xf,
            0x10,
        ];
        let pick = self.next();
        let value = if pick.is_multiple_of(4) {
            edges[(pick >> 8) as usize % edges.len()]
        } else {
            self.next()
        };
        value & w.mask()
    }

    /// Incoming status flags, as an EFLAGS image the host accepts.
    fn flags(&mut self) -> u32 {
        self.next() as u32 & STATUS
    }
}

/// Bit 1 is always set and IF has to stay set while the test runs.
fn host_flags(status: u32) -> u64 {
    u64::from(status) | 0x202
}

const ROUNDS: usize = 20_000;

#[track_caller]
fn assert_same(what: &str, w: Width, ours: (u64, u32), theirs: (u64, u64), defined: u32) {
    let theirs = (theirs.0, theirs.1 as u32 & STATUS);
    assert_eq!(
        (ours.0, ours.1 & defined),
        (theirs.0, theirs.1 & defined),
        "{what} at {w:?}: flags are ours {:#x}, the processor's {:#x}",
        ours.1,
        theirs.1
    );
}

#[test]
fn add_sub_and_logic() {
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    for w in WIDTHS {
        for _ in 0..ROUNDS {
            let (a, b, flags) = (rng.operand(w), rng.operand(w), rng.flags());
            let (carry, host) = (flags & CF != 0, host_flags(flags));
            let what = format!("{a:#x}, {b:#x}, carry {carry}");
            assert_same(
                &format!("add {what}"),
                w,
                arith::add(w, a, b, false),
                native_add(w, a, b, host),
                STATUS,
            );
            assert_same(
                &format!("adc {what}"),
                w,
                arith::add(w, a, b, carry),
                native_adc(w, a, b, host),
                STATUS,
            );
            assert_same(
                &format!("sub {what}"),
                w,
                arith::sub(w, a, b, false),
                native_sub(w, a, b, host),
                STATUS,
            );
            assert_same(
                &format!("sbb {what}"),
                w,
                arith::sub(w, a, b, carry),
                native_sbb(w, a, b, host),
                STATUS,
            );
            assert_same(
                &format!("neg {a:#x}"),
                w,
                arith::sub(w, 0, a, false),
                native_neg(w, a, host),
                STATUS,
            );
            // AF is undefined after a logical operation.
            let defined = STATUS & !AF;
            assert_same(
                &format!("and {what}"),
                w,
                (a & b, arith::logic(w, a & b)),
                native_and(w, a, b, host),
                defined,
            );
            assert_same(
                &format!("or {what}"),
                w,
                (a | b, arith::logic(w, a | b)),
                native_or(w, a, b, host),
                defined,
            );
            assert_same(
                &format!("xor {what}"),
                w,
                (a ^ b, arith::logic(w, a ^ b)),
                native_xor(w, a, b, host),
                defined,
            );
            assert_same(
                &format!("inc {a:#x}"),
                w,
                arith::inc(w, a, flags),
                native_inc(w, a, host),
                STATUS,
            );
            assert_same(
                &format!("dec {a:#x}"),
                w,
                arith::dec(w, a, flags),
                native_dec(w, a, host),
                STATUS,
            );
        }
    }
}

#[test]
fn shifts_and_rotates() {
    type Native = fn(Width, u64, u8, u64) -> (u64, u64);
    let ops: [(Shift, Native, u32); 7] = [
        // Rotates touch CF and OF only; shifts leave AF undefined.
        (Shift::Rol, native_rol, STATUS),
        (Shift::Ror, native_ror, STATUS),
        (Shift::Rcl, native_rcl, STATUS),
        (Shift::Rcr, native_rcr, STATUS),
        (Shift::Shl, native_shl, STATUS & !AF),
        (Shift::Shr, native_shr, STATUS & !AF),
        (Shift::Sar, native_sar, STATUS & !AF),
    ];
    let mut rng = Rng(0x2545_f491_4f6c_dd1d);
    for w in WIDTHS {
        for _ in 0..ROUNDS {
            let (a, flags) = (rng.operand(w), rng.flags());
            // Every count a byte can hold, so the masking is covered too.
            let count = rng.next() as u8;
            let masked = count & if w == Width::B8 { 0x3f } else { 0x1f };
            for (op, native, defined) in ops {
                // OF is defined for single-bit shifts only. A masked count of
                // zero must leave every flag alone, so compare them all.
                let defined = match masked {
                    0 => STATUS,
                    1 => defined,
                    _ => defined & !OF,
                };
                assert_same(
                    &format!("{op:?} {a:#x} by {count} with flags {flags:#x}"),
                    w,
                    arith::shift(op, w, a, count.into(), flags),
                    native(w, a, count, host_flags(flags)),
                    defined,
                );
            }
        }
    }
}

#[test]
fn double_shifts() {
    let mut rng = Rng(0xd1b5_4a32_d192_ed03);
    for dw in [
        arith::DoubleShiftWidth::B2,
        arith::DoubleShiftWidth::B4,
        arith::DoubleShiftWidth::B8,
    ] {
        let w = dw.width();
        for _ in 0..ROUNDS {
            let (a, fill, flags) = (rng.operand(w), rng.operand(w), rng.flags());
            let count = rng.next() as u8;
            let masked = u32::from(count & if w == Width::B8 { 0x3f } else { 0x1f });
            if masked > w.bits() {
                // Undefined: result and flags.
                continue;
            }
            let defined = match masked {
                0 => STATUS,
                1 => STATUS & !AF,
                _ => STATUS & !(AF | OF),
            };
            let what = format!("{a:#x}, {fill:#x} by {count}");
            let host = host_flags(flags);
            assert_same(
                &format!("shld {what}"),
                w,
                arith::shift_double(true, dw, a, fill, count.into(), flags),
                native_shld(w, a, fill, count, host),
                defined,
            );
            assert_same(
                &format!("shrd {what}"),
                w,
                arith::shift_double(false, dw, a, fill, count.into(), flags),
                native_shrd(w, a, fill, count, host),
                defined,
            );
        }
    }
}

#[test]
fn multiply_and_divide() {
    let mut rng = Rng(0x94d0_49bb_1331_11eb);
    let mut divided = 0;
    for w in WIDTHS {
        for _ in 0..ROUNDS {
            let (a, b) = (rng.operand(w), rng.operand(w));
            // Only CF and OF are defined after a multiply.
            let (lo, hi, flags) = arith::mul(w, a, b);
            let (nlo, nhi, nflags) = native_mul(w, a, 0, b);
            assert_eq!((lo, hi), (nlo, nhi), "mul {a:#x}, {b:#x} at {w:?}");
            assert_eq!(
                flags & (CF | OF),
                nflags as u32 & (CF | OF),
                "mul {a:#x}, {b:#x} at {w:?}"
            );
            let (lo, hi, flags) = arith::imul(w, a, b);
            let (nlo, nhi, nflags) = native_imul(w, a, 0, b);
            assert_eq!((lo, hi), (nlo, nhi), "imul {a:#x}, {b:#x} at {w:?}");
            assert_eq!(
                flags & (CF | OF),
                nflags as u32 & (CF | OF),
                "imul {a:#x}, {b:#x} at {w:?}"
            );

            // A divide error would kill the test process, so the processor is
            // only asked about divisions the model says succeed. A small high
            // half keeps most of them in range.
            let hi = rng.operand(w) % 4;
            let hi = if rng.next().is_multiple_of(2) {
                hi
            } else {
                w.mask() - hi
            };
            if let Some(ours) = arith::div(w, a, hi, b) {
                let (q, r, _) = native_div(w, a, hi, b);
                assert_eq!(ours, (q, r), "div {hi:#x}:{a:#x} by {b:#x} at {w:?}");
                divided += 1;
            }
            if let Some(ours) = arith::idiv(w, a, hi, b) {
                let (q, r, _) = native_idiv(w, a, hi, b);
                assert_eq!(ours, (q, r), "idiv {hi:#x}:{a:#x} by {b:#x} at {w:?}");
                divided += 1;
            }
        }
    }
    assert!(
        divided > ROUNDS,
        "too few divisions were comparable: {divided}"
    );
}

/// The divide errors, which cannot be run natively: a zero divisor, and a
/// quotient one past each end of the representable range.
#[test]
fn divide_errors() {
    for w in WIDTHS {
        assert_eq!(arith::div(w, 1, 0, 0), None);
        assert_eq!(arith::idiv(w, 1, 0, 0), None);
        // hi:lo = 2^bits, so the quotient by 1 needs one bit too many.
        assert_eq!(arith::div(w, 0, 1, 1), None);
        assert_eq!(arith::div(w, w.mask(), 0, 1), Some((w.mask(), 0)));
        // The most negative quotient fits; negating it does not.
        let min = (w.sign_bit(), w.mask());
        assert_eq!(arith::idiv(w, min.0, min.1, 1), Some((w.sign_bit(), 0)));
        assert_eq!(arith::idiv(w, min.0, min.1, w.mask()), None);
    }
    // i128::MIN / -1 must return None (#DE) instead of panicking on overflow.
    assert_eq!(
        arith::idiv(Width::B8, 0, Width::B8.sign_bit(), u64::MAX),
        None
    );
}

fn bcd(n: u32) -> u8 {
    (n / 10 * 16 + n % 10) as u8
}

/// DAA and DAS exist to make binary add and subtract work on packed decimal,
/// so that is what they are held to, for every pair of two-digit numbers.
#[test]
fn decimal_adjust_does_decimal_arithmetic() {
    for a in 0..100 {
        for b in 0..100 {
            for carry in [false, true] {
                let c = u32::from(carry);
                let (sum, flags) = arith::add(Width::B1, bcd(a).into(), bcd(b).into(), carry);
                let (res, flags) = arith::decimal_adjust(false, sum as u8, flags);
                assert_eq!(res, bcd((a + b + c) % 100), "{a} + {b} + {c}");
                assert_eq!(flags & CF != 0, a + b + c >= 100, "{a} + {b} + {c}");
                assert_eq!(flags & ZF != 0, res == 0, "{a} + {b} + {c}");
                assert_eq!(flags & SF != 0, res >= 0x80, "{a} + {b} + {c}");
                assert_eq!(
                    flags & PF != 0,
                    res.count_ones() % 2 == 0,
                    "{a} + {b} + {c}"
                );

                let (diff, flags) = arith::sub(Width::B1, bcd(a).into(), bcd(b).into(), carry);
                let (res, flags) = arith::decimal_adjust(true, diff as u8, flags);
                assert_eq!(res, bcd((100 + a - b - c) % 100), "{a} - {b} - {c}");
                assert_eq!(flags & CF != 0, a < b + c, "{a} - {b} - {c}");
            }
        }
    }
}
