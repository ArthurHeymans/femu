//! Instructions.

use femu_bus::Width;

use super::csr::{EXTENDED, STATUS, TrapMode};
use super::mmu::Kind;
use super::{Cpu, Env, Privilege, Stop, cause};
use crate::Trap;
use crate::insn::{Insn, Major};

/// Single-precision values sit in the registers with these bits set.
const BOXED: u64 = 0xffff_ffff_0000_0000;

fn sign_extend(value: u32) -> u64 {
    value as i32 as u64
}

fn illegal(insn: Insn) -> Stop {
    Stop::new(cause::ILLEGAL_INSTRUCTION, insn.0.into())
}

fn multiply_high(a: u64, b: u64, a_signed: bool, b_signed: bool) -> u64 {
    let wide = |value: u64, signed: bool| match signed {
        true => i128::from(value as i64),
        false => i128::from(value),
    };
    (wide(a, a_signed).wrapping_mul(wide(b, b_signed)) >> 64) as u64
}

/// The M extension on 64 bits.
fn multiply_divide(funct3: u32, a: u64, b: u64) -> u64 {
    let (sa, sb) = (a as i64, b as i64);
    match funct3 {
        0 => a.wrapping_mul(b),
        1 => multiply_high(a, b, true, true),
        2 => multiply_high(a, b, true, false),
        3 => multiply_high(a, b, false, false),
        4 if b == 0 => u64::MAX,
        4 => sa.wrapping_div(sb) as u64,
        5 => a.checked_div(b).unwrap_or(u64::MAX),
        6 if b == 0 => a,
        6 => sa.wrapping_rem(sb) as u64,
        _ => a.checked_rem(b).unwrap_or(a),
    }
}

/// The same on 32 bits, for the instructions that have a W at the end.
fn multiply_divide_word(funct3: u32, a: u32, b: u32) -> Option<u32> {
    let (sa, sb) = (a as i32, b as i32);
    Some(match funct3 {
        0 => a.wrapping_mul(b),
        4 if b == 0 => u32::MAX,
        4 => sa.wrapping_div(sb) as u32,
        5 => a.checked_div(b).unwrap_or(u32::MAX),
        6 if b == 0 => a,
        6 => sa.wrapping_rem(sb) as u32,
        7 => a.checked_rem(b).unwrap_or(a),
        _ => return None,
    })
}

/// What an atomic operation leaves in memory.
fn atomic(operation: u32, old: u64, operand: u64, width: Width) -> Option<u64> {
    // Comparisons are of the width of the access.
    let signed = |value: u64| match width {
        Width::B4 => i64::from(value as i32),
        _ => value as i64,
    };
    let unsigned = |value: u64| value & width.mask();
    let pick = |first: bool| if first { old } else { operand };
    Some(match operation {
        0x00 => old.wrapping_add(operand),
        0x01 => operand,
        0x04 => old ^ operand,
        0x08 => old | operand,
        0x0c => old & operand,
        0x10 => pick(signed(old) < signed(operand)),
        0x14 => pick(signed(old) > signed(operand)),
        0x18 => pick(unsigned(old) < unsigned(operand)),
        0x1c => pick(unsigned(old) > unsigned(operand)),
        _ => return None,
    })
}

fn width_of(funct3: u32) -> Width {
    match funct3 & 3 {
        0 => Width::B1,
        1 => Width::B2,
        2 => Width::B4,
        _ => Width::B8,
    }
}

impl Cpu {
    /// Executes `insn` and returns where to go on.
    pub(super) fn execute(
        &mut self,
        env: &mut impl Env,
        insn: Insn,
        next: u64,
    ) -> Result<u64, Stop> {
        let a = self.x[insn.rs1()];
        let b = self.x[insn.rs2()];
        let Some(major) = insn.major() else {
            self.execute_rv64(env, insn, a, b)?;
            return Ok(next);
        };
        match major {
            Major::Lui => self.set(insn.rd(), sign_extend(insn.imm_u())),
            Major::Auipc => {
                let target = self.pc.wrapping_add(sign_extend(insn.imm_u()));
                self.set(insn.rd(), target);
            }
            Major::Jal => {
                self.set(insn.rd(), next);
                return Ok(self.pc.wrapping_add(sign_extend(insn.imm_j())));
            }
            Major::Jalr => {
                self.set(insn.rd(), next);
                return Ok(a.wrapping_add(sign_extend(insn.imm_i())) & !1);
            }
            Major::Branch => {
                let taken = match insn.funct3() {
                    0 => a == b,
                    1 => a != b,
                    4 => (a as i64) < b as i64,
                    5 => a as i64 >= b as i64,
                    6 => a < b,
                    7 => a >= b,
                    _ => return Err(illegal(insn)),
                };
                if taken {
                    return Ok(self.pc.wrapping_add(sign_extend(insn.imm_b())));
                }
            }
            Major::Load => {
                if insn.funct3() == 7 {
                    return Err(illegal(insn));
                }
                let addr = a.wrapping_add(sign_extend(insn.imm_i()));
                let value = self.load(env, addr, width_of(insn.funct3()))?;
                let value = match insn.funct3() {
                    0 => value as i8 as u64,
                    1 => value as i16 as u64,
                    2 => value as i32 as u64,
                    _ => value,
                };
                self.set(insn.rd(), value);
            }
            Major::Store => {
                if insn.funct3() > 3 {
                    return Err(illegal(insn));
                }
                let addr = a.wrapping_add(sign_extend(insn.imm_s()));
                self.store(env, addr, width_of(insn.funct3()), b)?;
            }
            Major::OpImm => {
                let value = self.immediate(insn, a)?;
                self.set(insn.rd(), value);
            }
            Major::Op => {
                let value = match insn.funct7() {
                    1 => multiply_divide(insn.funct3(), a, b),
                    _ => Self::operate(insn, a, b)?,
                };
                self.set(insn.rd(), value);
            }
            Major::MiscMem => match insn.funct3() {
                // FENCE and FENCE.I: memory is coherent and nothing is cached.
                0 | 1 => {}
                _ => return Err(illegal(insn)),
            },
            Major::System => return self.system(env, insn, next),
        }
        Ok(next)
    }

    fn immediate(&self, insn: Insn, a: u64) -> Result<u64, Stop> {
        let imm = sign_extend(insn.imm_i());
        let shift = insn.0 >> 20 & 0x3f;
        Ok(match (insn.funct3(), insn.0 >> 26) {
            (0, _) => a.wrapping_add(imm),
            (1, 0) => a << shift,
            (2, _) => u64::from((a as i64) < imm as i64),
            (3, _) => u64::from(a < imm),
            (4, _) => a ^ imm,
            (5, 0) => a >> shift,
            (5, 0x10) => (a as i64 >> shift) as u64,
            (6, _) => a | imm,
            (7, _) => a & imm,
            _ => return Err(illegal(insn)),
        })
    }

    fn operate(insn: Insn, a: u64, b: u64) -> Result<u64, Stop> {
        let shift = b & 0x3f;
        Ok(match (insn.funct7(), insn.funct3()) {
            (0, 0) => a.wrapping_add(b),
            (0x20, 0) => a.wrapping_sub(b),
            (0, 1) => a << shift,
            (0, 2) => u64::from((a as i64) < b as i64),
            (0, 3) => u64::from(a < b),
            (0, 4) => a ^ b,
            (0, 5) => a >> shift,
            (0x20, 5) => (a as i64 >> shift) as u64,
            (0, 6) => a | b,
            (0, 7) => a & b,
            _ => return Err(illegal(insn)),
        })
    }

    /// The opcodes that RV32IM does not have.
    fn execute_rv64(&mut self, env: &mut impl Env, insn: Insn, a: u64, b: u64) -> Result<(), Stop> {
        match insn.0 & 0x7f {
            // OP-IMM-32
            0x1b => {
                let word = a as u32;
                let shift = insn.0 >> 20 & 0x1f;
                let value = match (insn.funct3(), insn.funct7()) {
                    (0, _) => word.wrapping_add(insn.imm_i()),
                    (1, 0) => word << shift,
                    (5, 0) => word >> shift,
                    (5, 0x20) => (word as i32 >> shift) as u32,
                    _ => return Err(illegal(insn)),
                };
                self.set(insn.rd(), sign_extend(value));
            }
            // OP-32
            0x3b => {
                let (x, y) = (a as u32, b as u32);
                let shift = y & 0x1f;
                let value = match (insn.funct7(), insn.funct3()) {
                    (0, 0) => x.wrapping_add(y),
                    (0x20, 0) => x.wrapping_sub(y),
                    (0, 1) => x << shift,
                    (0, 5) => x >> shift,
                    (0x20, 5) => (x as i32 >> shift) as u32,
                    (1, funct3) => {
                        multiply_divide_word(funct3, x, y).ok_or_else(|| illegal(insn))?
                    }
                    _ => return Err(illegal(insn)),
                };
                self.set(insn.rd(), sign_extend(value));
            }
            0x2f => self.execute_atomic(env, insn, a, b)?,
            0x07 | 0x27 | 0x43 | 0x47 | 0x4b | 0x4f | 0x53 => self.execute_float(env, insn, a)?,
            0x57 => {
                let what = format!("a vector instruction, {:08x}", insn.0);
                return Err(Stop::Trap(Trap::Unimplemented(what)));
            }
            // The T-Head instructions. Those without a result maintain caches.
            0x0b if self.csrs.mxstatus.is_set(EXTENDED::INSTRUCTIONS) => {
                if insn.funct3() != 0 || insn.rd() != 0 {
                    let what = format!("a T-Head instruction, {:08x}", insn.0);
                    return Err(Stop::Trap(Trap::Unimplemented(what)));
                }
                // TH.SFENCE.VMAS
                if insn.funct7() == 2 {
                    self.tlb.flush();
                }
            }
            _ => return Err(illegal(insn)),
        }
        Ok(())
    }

    fn execute_atomic(
        &mut self,
        env: &mut impl Env,
        insn: Insn,
        addr: u64,
        operand: u64,
    ) -> Result<(), Stop> {
        let width = match insn.funct3() {
            2 => Width::B4,
            3 => Width::B8,
            _ => return Err(illegal(insn)),
        };
        let shown = |value: u64| match width {
            Width::B4 => value as i32 as u64,
            _ => value,
        };
        match insn.funct7() >> 2 {
            // LR
            0x02 if insn.rs2() != 0 => return Err(illegal(insn)),
            0x02 => {
                let physical = self.atomic_address(env, addr, width, Kind::Load)?;
                let value = self.load(env, addr, width)?;
                self.reservation = Some(physical);
                self.set(insn.rd(), shown(value));
            }
            // SC
            0x03 => {
                let physical = self.atomic_address(env, addr, width, Kind::Store)?;
                let holds = self.reservation.take() == Some(physical);
                if holds {
                    self.store(env, addr, width, operand)?;
                }
                self.set(insn.rd(), u64::from(!holds));
            }
            operation => {
                // Checked before the load, which could have an effect.
                atomic(operation, 0, 0, width).ok_or_else(|| illegal(insn))?;
                // A page that cannot be written is a store fault, also for the
                // load in front.
                self.atomic_address(env, addr, width, Kind::Store)?;
                let old = self.load(env, addr, width)?;
                let new = atomic(operation, old, operand, width).ok_or_else(|| illegal(insn))?;
                self.store(env, addr, width, new)?;
                self.set(insn.rd(), shown(old));
            }
        }
        Ok(())
    }

    /// Moves of floating-point registers. Arithmetic stops the run.
    fn execute_float(&mut self, env: &mut impl Env, insn: Insn, a: u64) -> Result<(), Stop> {
        if self.csrs.mstatus.matches_all(STATUS::FS::Off) {
            return Err(illegal(insn));
        }
        let (rs1, rs2) = (self.f[insn.rs1()], self.f[insn.rs2()]);
        let value = match (insn.0 & 0x7f, insn.funct3(), insn.funct7()) {
            (0x07, funct3 @ (2 | 3), _) => {
                let addr = a.wrapping_add(sign_extend(insn.imm_i()));
                let value = self.load(env, addr, width_of(funct3))?;
                if funct3 == 2 { value | BOXED } else { value }
            }
            (0x27, funct3 @ (2 | 3), _) => {
                let addr = a.wrapping_add(sign_extend(insn.imm_s()));
                return self.store(env, addr, width_of(funct3), rs2);
            }
            // FSGNJ.D, FSGNJN.D and FSGNJX.D, which also move
            (0x53, funct3 @ 0..=2, 0x11) => {
                let sign = match funct3 {
                    0 => rs2,
                    1 => !rs2,
                    _ => rs1 ^ rs2,
                };
                rs1 & !(1 << 63) | sign & 1 << 63
            }
            (0x53, _, 0x70 | 0x71 | 0x78 | 0x79) if insn.rs2() != 0 => {
                return Err(illegal(insn));
            }
            // FMV.X.W and FMV.X.D
            (0x53, 0, 0x70) => {
                self.set(insn.rd(), sign_extend(rs1 as u32));
                return Ok(());
            }
            (0x53, 0, 0x71) => {
                self.set(insn.rd(), rs1);
                return Ok(());
            }
            // FMV.W.X and FMV.D.X
            (0x53, 0, 0x78) => a | BOXED,
            (0x53, 0, 0x79) => a,
            _ => {
                let what = format!("floating-point arithmetic, {:08x}", insn.0);
                return Err(Stop::Trap(Trap::Unimplemented(what)));
            }
        };
        self.f[insn.rd()] = value;
        self.csrs.mstatus.modify(STATUS::FS::Dirty);
        Ok(())
    }

    fn system(&mut self, env: &mut impl Env, insn: Insn, next: u64) -> Result<u64, Stop> {
        if insn.funct3() == 4 {
            return Err(illegal(insn));
        }
        if insn.funct3() != 0 {
            self.access_csr(env, insn)?;
            return Ok(next);
        }
        match insn.0 {
            // ECALL
            0x0000_0073 => Err(Stop::new(
                cause::ENVIRONMENT_CALL + self.privilege as u64,
                0,
            )),
            // EBREAK
            0x0010_0073 => Err(Stop::new(cause::BREAKPOINT, self.pc)),
            // MRET
            0x3020_0073 if self.privilege == Privilege::Machine => {
                Ok(self.return_from(TrapMode::Machine))
            }
            // SRET
            0x1020_0073
                if self.privilege >= Privilege::Supervisor
                    && !self.supervisor_traps(STATUS::TSR) =>
            {
                Ok(self.return_from(TrapMode::Supervisor))
            }
            // WFI
            0x1050_0073
                if self.privilege >= Privilege::Supervisor
                    && !self.supervisor_traps(STATUS::TW) =>
            {
                self.sleeping = true;
                self.recheck = true;
                Ok(next)
            }
            // SFENCE.VMA
            word if word & 0xfe00_7fff == 0x1200_0073
                && self.privilege >= Privilege::Supervisor
                && !self.supervisor_traps(STATUS::TVM) =>
            {
                self.tlb.flush();
                Ok(next)
            }
            _ => Err(illegal(insn)),
        }
    }
}
