//! Pure ARMv6 barrel-shifter and add-with-carry arithmetic shared by the ARM
//! and Thumb executors and verified directly by Kani and Verus.

#[cfg(verus_only)]
use vstd::prelude::*;

/// Computes `a + b + carry_in`, returning `(result, carry_out, signed_overflow)`.
#[cfg_attr(verus_only, verus_spec(r =>
    ensures
        r.0 == (a as int + b as int + (if carry_in { 1int } else { 0int })) as u32,
        r.1 == (a as int + b as int + (if carry_in { 1int } else { 0int }) > 0xffff_ffff),
        r.2 == (
            (a as i32 as int + b as i32 as int + (if carry_in { 1int } else { 0int }))
                != r.0 as i32 as int
        ),
))]
pub(crate) fn add_with_carry(a: u32, b: u32, carry_in: bool) -> (u32, bool, bool) {
    let c = carry_in as u64;
    let unsigned = (a as u64) + (b as u64) + c;
    let res = unsigned as u32;
    let carry = unsigned > 0xffff_ffff;
    let signed = (a as i32 as i64) + (b as i32 as i64) + (carry_in as i64);
    let overflow = signed != (res as i32 as i64);
    (res, carry, overflow)
}

/// Immediate barrel shift (`amount < 32`), returning `(value, carry_out)`.
#[cfg_attr(verus_only, verus_spec(
    requires amount < 32,
))]
pub(crate) fn shift_imm(val: u32, shift_type: u32, amount: u32, c_in: bool) -> (u32, bool) {
    match shift_type & 3 {
        // LSL
        0 => {
            if amount == 0 {
                (val, c_in)
            } else {
                (val << amount, (val >> (32 - amount)) & 1 != 0)
            }
        }
        // LSR
        1 => {
            if amount == 0 {
                (0, (val >> 31) != 0)
            } else {
                (val >> amount, (val >> (amount - 1)) & 1 != 0)
            }
        }
        // ASR
        2 => {
            if amount == 0 {
                let sign = (val >> 31) != 0;
                (if sign { u32::MAX } else { 0 }, sign)
            } else {
                (
                    ((val as i32) >> amount) as u32,
                    (val >> (amount - 1)) & 1 != 0,
                )
            }
        }
        // ROR / RRX
        _ => {
            if amount == 0 {
                // RRX
                (((c_in as u32) << 31) | (val >> 1), (val & 1) != 0)
            } else {
                (val.rotate_right(amount), (val >> (amount - 1)) & 1 != 0)
            }
        }
    }
}

/// Register-controlled barrel shift, returning `(value, carry_out)`.
pub(crate) fn shift_reg(val: u32, shift_type: u32, amount: u32, c_in: bool) -> (u32, bool) {
    let s = amount & 0xff;
    if s == 0 {
        return (val, c_in);
    }
    match shift_type & 3 {
        // LSL
        0 => {
            if s < 32 {
                (val << s, (val >> (32 - s)) & 1 != 0)
            } else if s == 32 {
                (0, (val & 1) != 0)
            } else {
                (0, false)
            }
        }
        // LSR
        1 => {
            if s < 32 {
                (val >> s, (val >> (s - 1)) & 1 != 0)
            } else if s == 32 {
                (0, (val >> 31) != 0)
            } else {
                (0, false)
            }
        }
        // ASR
        2 => {
            if s < 32 {
                (((val as i32) >> s) as u32, (val >> (s - 1)) & 1 != 0)
            } else {
                let sign = (val >> 31) != 0;
                (if sign { u32::MAX } else { 0 }, sign)
            }
        }
        // ROR
        _ => {
            let r = s & 31;
            #[cfg(verus_only)]
            proof! {
                assert(r <= 31) by (bit_vector)
                    requires r == s & 31u32;
            }
            if r == 0 {
                (val, (val >> 31) != 0)
            } else {
                (val.rotate_right(r), (val >> (r - 1)) & 1 != 0)
            }
        }
    }
}
