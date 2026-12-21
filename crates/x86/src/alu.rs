//! Integer arithmetic and its status flags.
//!
//! Every function is pure: operands and incoming flags in, result and outgoing
//! flags out. Where the architecture leaves a flag undefined, the value chosen
//! here is noted; `tests/alu_native.rs` checks the defined ones against the
//! host processor.

use femu_bus::Width;

pub const CF: u32 = 1 << 0;
pub const PF: u32 = 1 << 2;
pub const AF: u32 = 1 << 4;
pub const ZF: u32 = 1 << 6;
pub const SF: u32 = 1 << 7;
pub const TF: u32 = 1 << 8;
pub const IF: u32 = 1 << 9;
pub const DF: u32 = 1 << 10;
pub const OF: u32 = 1 << 11;

/// The six flags arithmetic instructions produce.
pub const STATUS: u32 = CF | PF | AF | ZF | SF | OF;

fn flag(set: bool, bit: u32) -> u32 {
    if set { bit } else { 0 }
}

/// SF, ZF and PF of a result.
fn szp(w: Width, res: u64) -> u32 {
    flag(res & w.sign_bit() != 0, SF)
        | flag(res & w.mask() == 0, ZF)
        | flag((res as u8).count_ones().is_multiple_of(2), PF)
}

fn with_status(flags: u32, status: u32) -> u32 {
    flags & !STATUS | status
}

/// `a + b + carry`.
pub fn add(w: Width, a: u64, b: u64, carry: bool) -> (u64, u32) {
    let (a, b) = (a & w.mask(), b & w.mask());
    let wide = u128::from(a) + u128::from(b) + u128::from(carry);
    let res = wide as u64 & w.mask();
    let status = szp(w, res)
        | flag(wide >> w.bits() != 0, CF)
        | flag((a ^ b ^ res) & 0x10 != 0, AF)
        | flag((a ^ res) & (b ^ res) & w.sign_bit() != 0, OF);
    (res, status)
}

/// `a - b - borrow`.
pub fn sub(w: Width, a: u64, b: u64, borrow: bool) -> (u64, u32) {
    let (a, b) = (a & w.mask(), b & w.mask());
    let res = a.wrapping_sub(b).wrapping_sub(u64::from(borrow)) & w.mask();
    let status = szp(w, res)
        | flag(u128::from(a) < u128::from(b) + u128::from(borrow), CF)
        | flag((a ^ b ^ res) & 0x10 != 0, AF)
        | flag((a ^ b) & (a ^ res) & w.sign_bit() != 0, OF);
    (res, status)
}

/// Flags of AND, OR, XOR and TEST. AF is undefined; it reads as clear.
pub fn logic(w: Width, res: u64) -> u32 {
    szp(w, res)
}

/// INC and DEC leave CF alone.
pub fn inc(w: Width, a: u64, flags: u32) -> (u64, u32) {
    let (res, status) = add(w, a, 1, false);
    (res, with_status(flags, status & !CF | flags & CF))
}

pub fn dec(w: Width, a: u64, flags: u32) -> (u64, u32) {
    let (res, status) = sub(w, a, 1, false);
    (res, with_status(flags, status & !CF | flags & CF))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Shift {
    Rol,
    Ror,
    Rcl,
    Rcr,
    Shl,
    Shr,
    Sar,
}

/// Shifts and rotates. A masked count of zero changes nothing, flags included.
///
/// OF is defined for a count of one only. For other counts it holds what the
/// one-bit rule gives when applied to the final result.
pub fn shift(op: Shift, w: Width, a: u64, count: u64, flags: u32) -> (u64, u32) {
    let bits = u64::from(w.bits());
    let a = a & w.mask();
    let count = count & if w == Width::B8 { 0x3f } else { 0x1f };
    if count == 0 {
        return (a, flags);
    }
    let top = |v: u64| v & w.sign_bit() != 0;
    let carry_in = u64::from(flags & CF != 0);
    match op {
        Shift::Rol | Shift::Ror => {
            let n = (count % bits) as u32;
            let res = if n == 0 {
                a
            } else if op == Shift::Rol {
                (a << n | a >> (bits as u32 - n)) & w.mask()
            } else {
                (a >> n | a << (bits as u32 - n)) & w.mask()
            };
            let (cf, of) = if op == Shift::Rol {
                (res & 1 != 0, top(res) != (res & 1 != 0))
            } else {
                (top(res), top(res) != top(res << 1))
            };
            (res, flags & !(CF | OF) | flag(cf, CF) | flag(of, OF))
        }
        Shift::Rcl | Shift::Rcr => {
            // Rotate through carry: a (bits + 1)-wide rotation.
            let n = (count % (bits + 1)) as u32;
            if n == 0 {
                return (a, flags);
            }
            let wide = u128::from(a) | u128::from(carry_in) << bits;
            let span = bits as u32 + 1;
            let rotated = if op == Shift::Rcl {
                wide << n | wide >> (span - n)
            } else {
                wide >> n | wide << (span - n)
            };
            let res = rotated as u64 & w.mask();
            let cf = rotated >> bits & 1 != 0;
            let of = if op == Shift::Rcl {
                top(res) != cf
            } else {
                top(res) != top(res << 1)
            };
            (res, flags & !(CF | OF) | flag(cf, CF) | flag(of, OF))
        }
        Shift::Shl | Shift::Shr | Shift::Sar => {
            let (res, cf, of) = match op {
                Shift::Shl => {
                    let wide = u128::from(a) << count.min(127);
                    let res = wide as u64 & w.mask();
                    let cf = wide >> bits & 1 != 0;
                    (res, cf, top(res) != cf)
                }
                Shift::Shr => {
                    let cf = count <= bits && a >> (count - 1) & 1 != 0;
                    let res = if count >= bits { 0 } else { a >> count };
                    (res, cf, top(a))
                }
                _ => {
                    let signed = w.sign_extend(a) as i64;
                    let cf = signed >> (count - 1).min(63) & 1 != 0;
                    let res = (signed >> count.min(63)) as u64 & w.mask();
                    (res, cf, false)
                }
            };
            let status = szp(w, res) | flag(cf, CF) | flag(of, OF);
            (res, with_status(flags, status))
        }
    }
}

/// SHLD (`left`) and SHRD: shift `a`, filling from `fill`.
///
/// A count above the operand width is undefined, and only reachable with
/// 16-bit operands. The shift then continues into `a` again.
pub fn shift_double(left: bool, w: Width, a: u64, fill: u64, count: u64, flags: u32) -> (u64, u32) {
    let bits = w.bits();
    let original = a & w.mask();
    let (mut a, mut fill) = (original, fill & w.mask());
    let mut count = (count & if w == Width::B8 { 0x3f } else { 0x1f }) as u32;
    if count == 0 {
        return (a, flags);
    }
    if count > bits {
        (a, fill) = (fill, a);
        count -= bits;
    }
    let (res, cf) = if left {
        let wide = (u128::from(a) << bits | u128::from(fill)) << count;
        ((wide >> bits) as u64, a >> (bits - count) & 1 != 0)
    } else {
        let wide = (u128::from(fill) << bits | u128::from(a)) >> count;
        (wide as u64, a >> (count - 1) & 1 != 0)
    };
    let res = res & w.mask();
    let of = (original ^ res) & w.sign_bit() != 0;
    let status = szp(w, res) | flag(cf, CF) | flag(of, OF);
    (res, with_status(flags, status))
}

/// Unsigned multiply. Returns the low and high halves; CF and OF are set when
/// the high half is non-zero. SF, ZF, AF and PF are undefined and read clear.
pub fn mul(w: Width, a: u64, b: u64) -> (u64, u64, u32) {
    let wide = u128::from(a & w.mask()) * u128::from(b & w.mask());
    let lo = wide as u64 & w.mask();
    let hi = (wide >> w.bits()) as u64 & w.mask();
    (lo, hi, flag(hi != 0, CF | OF))
}

/// Signed multiply. CF and OF are set when the product does not fit the low
/// half.
pub fn imul(w: Width, a: u64, b: u64) -> (u64, u64, u32) {
    let wide = i128::from(w.sign_extend(a) as i64) * i128::from(w.sign_extend(b) as i64);
    let lo = wide as u64 & w.mask();
    let hi = (wide >> w.bits()) as u64 & w.mask();
    let fits = wide == i128::from(w.sign_extend(lo) as i64);
    (lo, hi, flag(!fits, CF | OF))
}

/// Unsigned divide of `hi:lo` by `divisor`. `None` is a divide error.
pub fn div(w: Width, lo: u64, hi: u64, divisor: u64) -> Option<(u64, u64)> {
    let divisor = u128::from(divisor & w.mask());
    if divisor == 0 {
        return None;
    }
    let dividend = u128::from(hi & w.mask()) << w.bits() | u128::from(lo & w.mask());
    let quotient = dividend / divisor;
    (quotient <= u128::from(w.mask())).then(|| (quotient as u64, (dividend % divisor) as u64))
}

/// Signed divide of `hi:lo` by `divisor`. `None` is a divide error.
pub fn idiv(w: Width, lo: u64, hi: u64, divisor: u64) -> Option<(u64, u64)> {
    let divisor = i128::from(w.sign_extend(divisor) as i64);
    if divisor == 0 {
        return None;
    }
    let bits = w.bits();
    let raw = u128::from(hi & w.mask()) << bits | u128::from(lo & w.mask());
    // Sign-extend the double-width dividend.
    let dividend = ((raw << (128 - 2 * bits)) as i128) >> (128 - 2 * bits);
    let quotient = dividend.checked_div(divisor)?;
    let min = -(1i128 << (bits - 1));
    (min..-min).contains(&quotient).then(|| {
        (
            quotient as u64 & w.mask(),
            (dividend % divisor) as u64 & w.mask(),
        )
    })
}

/// DAA (`subtract == false`) and DAS on AL. OF is undefined.
pub fn decimal_adjust(subtract: bool, al: u8, flags: u32) -> (u8, u32) {
    let step = |v: u8, by: u8| {
        if subtract {
            v.wrapping_sub(by)
        } else {
            v.wrapping_add(by)
        }
    };
    let low = al & 0xf > 9 || flags & AF != 0;
    let high = al > 0x99 || flags & CF != 0;
    let mut res = al;
    if low {
        res = step(res, 6);
    }
    if high {
        res = step(res, 0x60);
    }
    // DAS also carries when the low adjustment borrows out of AL.
    let cf = high || (subtract && low && al < 6);
    let status = szp(Width::B1, u64::from(res)) | flag(cf, CF) | flag(low, AF);
    (res, with_status(flags, status))
}

/// AAA (`subtract == false`) and AAS on AX. SF, ZF, PF and OF are undefined.
pub fn ascii_adjust(subtract: bool, ax: u16, flags: u32) -> (u16, u32) {
    let adjust = ax & 0xf > 9 || flags & AF != 0;
    let res = match (adjust, subtract) {
        (false, _) => ax,
        (true, false) => ax.wrapping_add(0x106),
        (true, true) => ax.wrapping_sub(6).wrapping_sub(0x100),
    };
    let status = flag(adjust, CF | AF);
    (res & 0xff0f, flags & !(CF | AF) | status)
}

/// Flags left by AAM and AAD, which describe the new AL.
pub fn ascii_mul_div(al: u8, flags: u32) -> u32 {
    with_status(flags, szp(Width::B1, u64::from(al)))
}
