//! Integer, branch and system instructions.

use femu_bus::Width;

use crate::Env;
use crate::cpu::{Cpu, Stop};
use crate::op::{Binary, Bitfield, Branch, Logic, MulAdd, Op, Shift, Unary, ZR};
use crate::sysreg::{SysReg, sctlr};

/// Adds with carry. The flags are N, Z, C, V from bit 3 down.
#[inline]
fn add(wide: bool, a: u64, b: u64, carry: bool) -> (u64, u8) {
    let (result, carry_out, overflow) = if wide {
        let (sum, c1) = a.overflowing_add(b);
        let (sum, c2) = sum.overflowing_add(carry.into());
        (sum, c1 || c2, (a ^ sum) & (b ^ sum) & 1 << 63 != 0)
    } else {
        let (a, b) = (a as u32, b as u32);
        let sum = u64::from(a) + u64::from(b) + u64::from(carry);
        let low = sum as u32;
        let overflow = (a ^ low) & (b ^ low) & 1 << 31 != 0;
        (u64::from(low), sum >> 32 != 0, overflow)
    };
    let flags = sign_zero(wide, result) | u8::from(carry_out) << 1 | u8::from(overflow);
    (result, flags)
}

/// The N and Z flags of a result.
#[inline]
fn sign_zero(wide: bool, result: u64) -> u8 {
    let sign = result >> if wide { 63 } else { 31 } & 1;
    (sign as u8) << 3 | u8::from(result == 0) << 2
}

#[inline]
fn shift(wide: bool, value: u64, kind: Shift, amount: u32) -> u64 {
    if wide {
        match kind {
            Shift::Lsl => value << amount,
            Shift::Lsr => value >> amount,
            Shift::Asr => (value as i64 >> amount) as u64,
            Shift::Ror => value.rotate_right(amount),
        }
    } else {
        let value = value as u32;
        u64::from(match kind {
            Shift::Lsl => value << amount,
            Shift::Lsr => value >> amount,
            Shift::Asr => (value as i32 >> amount) as u32,
            Shift::Ror => value.rotate_right(amount),
        })
    }
}

fn crc32(crc: u32, value: u64, width: Width, castagnoli: bool) -> u32 {
    // Bit-reversed polynomials, as the registers hold reflected values.
    let polynomial: u32 = if castagnoli { 0x82f6_3b78 } else { 0xedb8_8320 };
    let bytes = value.to_le_bytes();
    bytes[..width.bytes() as usize]
        .iter()
        .fold(crc, |crc, &byte| {
            (0..8).fold(crc ^ u32::from(byte), |crc, _| {
                crc >> 1 ^ if crc & 1 != 0 { polynomial } else { 0 }
            })
        })
}

fn bitfield(kind: Bitfield, wide: bool, old: u64, value: u64, rotate: u8, top: u8) -> u64 {
    let bits = if wide { 64 } else { 32 };
    let (rotate, top) = (u32::from(rotate), u32::from(top));
    // Either a field moves down to bit 0, or the low bits move up.
    let (length, field, at) = if top >= rotate {
        let length = top - rotate + 1;
        (length, value >> rotate, 0)
    } else {
        (top + 1, value, bits - rotate)
    };
    let ones = u64::MAX >> (64 - length);
    let placed = (field & ones) << at;
    let result = match kind {
        Bitfield::Unsigned => placed,
        Bitfield::Insert => old & !(ones << at) | placed,
        Bitfield::Signed => {
            let up = 64 - length - at;
            ((placed << up) as i64 >> up) as u64
        }
    };
    if wide { result } else { result & 0xffff_ffff }
}

impl Cpu {
    #[inline]
    pub(crate) fn reg(&self, n: u8) -> u64 {
        self.x[usize::from(n & 63)]
    }

    #[inline]
    pub(crate) fn set_reg(&mut self, n: u8, value: u64) {
        self.x[usize::from(n & 63)] = value;
        self.x[usize::from(ZR)] = 0;
    }

    #[inline]
    pub(crate) fn condition(&self, cond: u8) -> bool {
        let [n, z, c, v] = [3, 2, 1, 0].map(|bit| self.nzcv >> bit & 1 != 0);
        let holds = match cond >> 1 {
            0 => z,
            1 => c,
            2 => n,
            3 => v,
            4 => c && !z,
            5 => n == v,
            6 => n == v && !z,
            _ => return true,
        };
        holds != (cond & 1 != 0)
    }

    /// Runs one instruction and moves the program counter. An instruction
    /// that returns an error has not changed anything.
    #[inline]
    pub(crate) fn execute(&mut self, env: &mut impl Env, op: Op) -> Result<(), Box<Stop>> {
        let narrow = |wide: bool, value: u64| if wide { value } else { value & 0xffff_ffff };
        match op {
            Op::Undefined => return Err(Stop::undefined()),
            Op::Nop => {}
            Op::AddImm {
                wide,
                rd,
                rn,
                operand,
                carry,
                flags,
            } => {
                let (result, nzcv) = add(wide, self.reg(rn), operand, carry);
                self.set_reg(rd, result);
                if flags {
                    self.nzcv = nzcv;
                }
            }
            Op::AddShifted {
                wide,
                sub,
                flags,
                rd,
                rn,
                rm,
                shift: kind,
                amount,
            } => {
                let operand = shift(wide, self.reg(rm), kind, amount.into());
                self.add_op(wide, sub, flags, rd, rn, operand);
            }
            Op::AddExtended {
                wide,
                sub,
                flags,
                rd,
                rn,
                rm,
                extend,
                shift,
            } => {
                let operand = extend.apply(self.reg(rm)) << shift;
                self.add_op(wide, sub, flags, rd, rn, operand);
            }
            Op::AddCarry {
                wide,
                sub,
                flags,
                rd,
                rn,
                rm,
            } => {
                let operand = if sub { !self.reg(rm) } else { self.reg(rm) };
                let carry = self.nzcv >> 1 & 1 != 0;
                let (result, nzcv) = add(wide, self.reg(rn), operand, carry);
                self.set_reg(rd, result);
                if flags {
                    self.nzcv = nzcv;
                }
            }
            Op::LogicImm {
                wide,
                op,
                rd,
                rn,
                mask,
            } => self.logic(wide, op, rd, rn, mask),
            Op::LogicShifted {
                wide,
                op,
                invert,
                rd,
                rn,
                rm,
                shift: kind,
                amount,
            } => {
                let operand = shift(wide, self.reg(rm), kind, amount.into());
                self.logic(wide, op, rd, rn, if invert { !operand } else { operand });
            }
            Op::MovImm { rd, value } => self.set_reg(rd, value),
            Op::MovKeep {
                wide,
                rd,
                shift,
                value,
            } => {
                let kept = self.reg(rd) & !(0xffff << shift);
                self.set_reg(rd, narrow(wide, kept | u64::from(value) << shift));
            }
            Op::Adr { rd, page, offset } => {
                let offset = i64::from(offset);
                let address = if page {
                    (self.pc & !0xfff).wrapping_add_signed(offset << 12)
                } else {
                    self.pc.wrapping_add_signed(offset)
                };
                self.set_reg(rd, address);
            }
            Op::Bitfield {
                kind,
                wide,
                rd,
                rn,
                rotate,
                top,
            } => {
                let value = narrow(wide, self.reg(rn));
                self.set_reg(rd, bitfield(kind, wide, self.reg(rd), value, rotate, top));
            }
            Op::Extract {
                wide,
                rd,
                rn,
                rm,
                lsb,
            } => {
                let (high, low) = (self.reg(rn), self.reg(rm));
                let result = if wide {
                    (u128::from(high) << 64 | u128::from(low)) >> lsb
                } else {
                    u128::from((high << 32 | low & 0xffff_ffff) >> lsb & 0xffff_ffff)
                };
                self.set_reg(rd, result as u64);
            }
            Op::Select {
                wide,
                rd,
                rn,
                rm,
                cond,
                invert,
                increment,
            } => {
                let result = if self.condition(cond) {
                    self.reg(rn)
                } else {
                    let other = self.reg(rm);
                    let other = if invert { !other } else { other };
                    other.wrapping_add(increment.into())
                };
                self.set_reg(rd, narrow(wide, result));
            }
            Op::CompareIf {
                wide,
                sub,
                rn,
                operand,
                cond,
                nzcv,
            } => {
                self.nzcv = if self.condition(cond) {
                    let operand = operand.map_or_else(u64::from, |rm| self.reg(rm));
                    let operand = if sub { !operand } else { operand };
                    add(wide, self.reg(rn), operand, sub).1
                } else {
                    nzcv
                };
            }
            Op::Unary { op, wide, rd, rn } => {
                let value = self.reg(rn);
                self.set_reg(rd, unary(op, wide, value));
            }
            Op::Binary {
                op,
                wide,
                rd,
                rn,
                rm,
            } => {
                let result = binary(op, wide, self.reg(rn), self.reg(rm));
                self.set_reg(rd, result);
            }
            Op::MulAdd {
                op,
                wide,
                sub,
                rd,
                rn,
                rm,
                ra,
            } => {
                let (n, m, a) = (self.reg(rn), self.reg(rm), self.reg(ra));
                let product = match op {
                    MulAdd::Low => n.wrapping_mul(m),
                    MulAdd::Long { signed: true } => {
                        (i64::from(n as i32) * i64::from(m as i32)) as u64
                    }
                    MulAdd::Long { signed: false } => u64::from(n as u32) * u64::from(m as u32),
                    MulAdd::High { signed: true } => {
                        ((i128::from(n as i64) * i128::from(m as i64)) >> 64) as u64
                    }
                    MulAdd::High { signed: false } => {
                        ((u128::from(n) * u128::from(m)) >> 64) as u64
                    }
                };
                let result = match op {
                    MulAdd::High { .. } => product,
                    _ if sub => a.wrapping_sub(product),
                    _ => a.wrapping_add(product),
                };
                self.set_reg(rd, narrow(wide, result));
            }
            Op::Branch { kind, offset } => {
                if let Branch::Call = kind {
                    self.x[30] = self.pc + 4;
                }
                self.pc = self.pc.wrapping_add_signed(offset.into());
                return Ok(());
            }
            Op::BranchReg { kind, rn } => {
                let target = self.reg(rn);
                if let Branch::Call = kind {
                    self.x[30] = self.pc + 4;
                }
                self.pc = target;
                return Ok(());
            }
            Op::BranchIf { cond, offset } => {
                if self.condition(cond) {
                    self.pc = self.pc.wrapping_add_signed(offset.into());
                    return Ok(());
                }
            }
            Op::CompareBranch {
                wide,
                nonzero,
                rt,
                offset,
            } => {
                if (narrow(wide, self.reg(rt)) != 0) == nonzero {
                    self.pc = self.pc.wrapping_add_signed(offset.into());
                    return Ok(());
                }
            }
            Op::TestBranch {
                bit,
                nonzero,
                rt,
                offset,
            } => {
                if (self.reg(rt) >> bit & 1 != 0) == nonzero {
                    self.pc = self.pc.wrapping_add_signed(offset.into());
                    return Ok(());
                }
            }
            Op::ExceptionReturn => return self.exception_return(),
            Op::Call { kind, imm } => return Err(self.call(kind, imm)),
            Op::LoadLiteral {
                access,
                width,
                rt,
                offset,
            } => {
                let address = self.pc.wrapping_add_signed(offset.into());
                self.load_store(env, access, width, rt, address, false)?;
            }
            Op::LoadStore {
                access,
                width,
                rt,
                rn,
                offset,
            } => self.single(env, access, width, rt, rn, offset)?,
            Op::Pair {
                access,
                width,
                rt,
                rt2,
                rn,
                offset,
            } => self.pair(env, access, width, [rt, rt2], rn, offset)?,
            Op::Exclusive {
                kind,
                width,
                rt,
                rt2,
                rn,
            } => self.exclusive(env, kind, width, rt, rt2, rn)?,
            Op::VectorLiteral { size, rt, offset } => {
                self.check_fp()?;
                let address = self.pc.wrapping_add_signed(offset.into());
                self.v[usize::from(rt)] = self.load_vector(env, address, size)?;
            }
            Op::VectorLoadStore {
                load,
                size,
                rt,
                rn,
                offset,
            } => {
                self.check_fp()?;
                self.vector_single(env, load, size, rt, rn, offset)?;
            }
            Op::VectorPair {
                load,
                size,
                rt,
                rt2,
                rn,
                offset,
            } => {
                self.check_fp()?;
                self.vector_pair(env, load, size, [rt, rt2], rn, offset)?;
            }
            Op::VectorStructure(word) => {
                self.check_fp()?;
                self.vector_structure(env, word)?;
            }
            Op::Vector { run, word } => {
                self.check_fp()?;
                if !run(self, word) {
                    return Err(Stop::undefined());
                }
            }
            Op::MoveFromSystem { rt, reg } => {
                let value = self.read_sysreg(env, reg, rt)?;
                self.set_reg(rt, value);
            }
            Op::MoveToSystem { rt, reg } => {
                let value = self.reg(rt);
                self.write_sysreg(env, reg, rt, value)?;
            }
            Op::SetPstate { field, imm } => self.set_pstate(field, imm)?,
            Op::System { rt, reg } => {
                let value = self.reg(rt);
                self.system_op(env, reg, rt, value)?;
            }
            Op::WaitForInterrupt => {
                self.sleeping = true;
                self.recheck = true;
            }
            Op::WaitForEvent => {
                // Another core may be the one to send the event, so let it.
                self.yielded = !std::mem::take(&mut self.event);
                self.recheck = true;
            }
            Op::SendEvent => self.event = true,
            Op::ClearExclusive => self.exclusive = None,
        }
        self.pc = self.pc.wrapping_add(4);
        Ok(())
    }

    #[inline]
    fn add_op(&mut self, wide: bool, sub: bool, flags: bool, rd: u8, rn: u8, operand: u64) {
        let operand = if sub { !operand } else { operand };
        let (result, nzcv) = add(wide, self.reg(rn), operand, sub);
        self.set_reg(rd, result);
        if flags {
            self.nzcv = nzcv;
        }
    }

    #[inline]
    fn logic(&mut self, wide: bool, op: Logic, rd: u8, rn: u8, operand: u64) {
        let a = self.reg(rn);
        let result = match op {
            Logic::And | Logic::Ands => a & operand,
            Logic::Orr => a | operand,
            Logic::Eor => a ^ operand,
        };
        let result = if wide { result } else { result & 0xffff_ffff };
        self.set_reg(rd, result);
        if op == Logic::Ands {
            self.nzcv = sign_zero(wide, result);
        }
    }

    #[inline]
    pub(crate) fn check_fp(&self) -> Result<(), Box<Stop>> {
        match self.fp_trap {
            None => Ok(()),
            Some(target) => Err(self.fp_disabled(target)),
        }
    }

    fn call(&self, kind: crate::op::Call, imm: u16) -> Box<Stop> {
        use crate::op::Call;
        // HCR_EL2.TSC comes before SCR_EL3.SMD.
        if kind == Call::Smc && self.el == 1 && !self.secure() && self.sys.hcr >> 19 & 1 != 0 {
            return Stop::trapped_smc(imm);
        }
        // SCR_EL3.SMD and HCE, and HVC from secure state.
        let refused = match kind {
            Call::Smc => self.el == 0 || self.sys.scr >> 7 & 1 != 0,
            Call::Hvc => {
                self.el == 0
                    || self.sys.scr >> 8 & 1 == 0 && self.el < 3
                    || self.secure() && self.el < 3
            }
            Call::Svc | Call::Brk => false,
        };
        if refused {
            Stop::undefined()
        } else {
            Stop::call(kind, imm)
        }
    }

    fn set_pstate(&mut self, field: u8, imm: u8) -> Result<(), Box<Stop>> {
        if self.el == 0 && matches!(field, 0b011_110 | 0b011_111) && !self.el0_may(sctlr::UMA) {
            let reg = SysReg::new(0, 3, 4, imm.into(), (field & 7).into());
            return Err(Stop::trapped(reg, ZR, false, 1));
        }
        match field {
            0b000_101 if self.el != 0 => self.select_stack(imm & 1 != 0),
            0b011_110 => self.daif |= imm,
            0b011_111 => self.daif &= !imm,
            _ => return Err(Stop::undefined()),
        }
        self.recheck = true;
        Ok(())
    }
}

fn unary(op: Unary, wide: bool, value: u64) -> u64 {
    let low = value as u32;
    match (op, wide) {
        (Unary::ReverseBits, true) => value.reverse_bits(),
        (Unary::ReverseBits, false) => low.reverse_bits().into(),
        (Unary::ReverseBytes16, _) => {
            let swapped = (value & 0x00ff_00ff_00ff_00ff) << 8 | value >> 8 & 0x00ff_00ff_00ff_00ff;
            if wide { swapped } else { swapped & 0xffff_ffff }
        }
        (Unary::ReverseBytes32, _) => value.swap_bytes().rotate_left(32),
        (Unary::ReverseBytes, true) => value.swap_bytes(),
        (Unary::ReverseBytes, false) => low.swap_bytes().into(),
        (Unary::LeadingZeros, true) => value.leading_zeros().into(),
        (Unary::LeadingZeros, false) => low.leading_zeros().into(),
        // The bits after the sign bit that equal it.
        (Unary::LeadingSigns, true) => ((value ^ value << 1) | 1).leading_zeros().into(),
        (Unary::LeadingSigns, false) => ((low ^ low << 1) | 1).leading_zeros().into(),
    }
}

fn binary(op: Binary, wide: bool, a: u64, b: u64) -> u64 {
    match (op, wide) {
        // Division by zero gives zero.
        (Binary::UnsignedDivide, true) => a.checked_div(b).unwrap_or(0),
        (Binary::UnsignedDivide, false) => (a as u32).checked_div(b as u32).unwrap_or(0).into(),
        (Binary::SignedDivide, _) if (if wide { b } else { b & 0xffff_ffff }) == 0 => 0,
        (Binary::SignedDivide, true) => (a as i64).wrapping_div(b as i64) as u64,
        (Binary::SignedDivide, false) => ((a as i32).wrapping_div(b as i32) as u32).into(),
        (Binary::Shift(kind), _) => shift(wide, a, kind, b as u32 & if wide { 63 } else { 31 }),
        (Binary::Crc32 { width, castagnoli }, _) => crc32(a as u32, b, width, castagnoli).into(),
    }
}
