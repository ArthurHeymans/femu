//! ARMv7-A 32-bit Thumb-2 instruction decoder and executor.

use femu_bus::Width;

use crate::Env;
use crate::arith::{add_with_carry, shift_imm, shift_reg};
use crate::arm::{self, rev16, revsh};
use crate::cpu::{CPSR_C, CPSR_MODE_MASK, CPSR_Q, Cpu, Stop};

/// Expands a 12-bit Thumb-2 modified immediate (`i:imm3:imm8`) with carry out.
fn thumb_expand_imm_c(imm12: u32, carry_in: bool) -> (u32, bool) {
    let top2 = (imm12 >> 10) & 3;
    if top2 == 0 {
        let imm8 = imm12 & 0xff;
        let val = match (imm12 >> 8) & 3 {
            0 => imm8,
            1 => (imm8 << 16) | imm8,
            2 => (imm8 << 24) | (imm8 << 8),
            3 => (imm8 << 24) | (imm8 << 16) | (imm8 << 8) | imm8,
            _ => unreachable!(),
        };
        (val, carry_in)
    } else {
        let rot = (imm12 >> 7) & 0x1f;
        let unrotated = 0x80 | (imm12 & 0x7f);
        let val = unrotated.rotate_right(rot);
        (val, (val >> 31) != 0)
    }
}

/// Executes a 32-bit Thumb-2 instruction `(hw1, hw2)` where `hw1 >= 0xe800`.
pub fn exec(cpu: &mut Cpu, env: &mut impl Env, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let op1 = (hw1 >> 11) & 3; // 1=0b01 (0xe800..), 2=0b10 (0xf000..), 3=0b11 (0xf800..)
    let op2 = (hw1 >> 4) & 0x7f;
    let op = (hw2 >> 15) & 1;

    match (op1, op) {
        // op1 == 01 (hw1: 11101...)
        (1, _) => match op2 {
            // Load/store multiple (op2 = 00xx_x0x)
            _ if (op2 & 0x64) == 0x00 => exec_ldm_stm(cpu, env, hw1, hw2),
            // Load/store dual, exclusive, table branch (op2 = 00xx_x1x)
            _ if (op2 & 0x64) == 0x04 => exec_ld_st_dual_excl_tb(cpu, env, hw1, hw2),
            // Data-processing (shifted register) (op2 = 010x_xxx)
            _ if (op2 & 0x60) == 0x20 => exec_dp_shifted_reg(cpu, hw1, hw2),
            // Coprocessor (op2 = 1xxx_xxx)
            _ if (op2 & 0x40) == 0x40 => exec_coproc(cpu, env, hw1, hw2),
            _ => Err(unimpl(hw1, hw2)),
        },
        // op1 == 10 (hw1: 11110...)
        (2, 0) => {
            if (op2 & 0x20) == 0 {
                exec_dp_mod_imm(cpu, hw1, hw2)
            } else {
                exec_dp_plain_imm(cpu, hw1, hw2)
            }
        }
        (2, 1) => exec_branch_and_misc(cpu, env, hw1, hw2),
        // op1 == 11 (hw1: 11111...)
        (3, _) => match op2 {
            // Store single data item (op2 = 000x_xx0)
            _ if (op2 & 0x71) == 0x00 => exec_store_single(cpu, env, hw1, hw2),
            // Load byte / halfword / word (op2 = 00xx_xx1)
            _ if (op2 & 0x61) == 0x01 => exec_load_single(cpu, env, hw1, hw2),
            // Data-processing (register) (op2 = 010x_xxx)
            _ if (op2 & 0x70) == 0x20 => exec_dp_reg(cpu, hw1, hw2),
            // Multiply, multiply accumulate, absolute diff (op2 = 0110_xxx)
            _ if (op2 & 0x78) == 0x30 => exec_mul(cpu, hw1, hw2),
            // Long multiply, divide (op2 = 0111_xxx)
            _ if (op2 & 0x78) == 0x38 => exec_long_mul_div(cpu, hw1, hw2),
            // Coprocessor (op2 = 1xxx_xxx)
            _ if (op2 & 0x40) == 0x40 => exec_coproc(cpu, env, hw1, hw2),
            _ => Err(unimpl(hw1, hw2)),
        },
        _ => Err(unimpl(hw1, hw2)),
    }
}

fn unimpl(hw1: u16, hw2: u16) -> Stop {
    crate::unimplemented_trap!("Thumb-2 {hw1:04x}_{hw2:04x}").into()
}

fn exec_dp_mod_imm(cpu: &mut Cpu, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let i = u32::from((hw1 >> 10) & 1);
    let op = (hw1 >> 5) & 0xf;
    let s = ((hw1 >> 4) & 1) != 0;
    let rn = (hw1 & 0xf) as usize;
    let imm3 = u32::from((hw2 >> 12) & 7);
    let rd = ((hw2 >> 8) & 0xf) as usize;
    let imm8 = u32::from(hw2 & 0xff);
    let imm12 = (i << 11) | (imm3 << 8) | imm8;
    let carry_in = (cpu.cpsr & CPSR_C) != 0;
    let (imm32, carry_out) = thumb_expand_imm_c(imm12, carry_in);
    let rn_val = if rn == 15 { 0 } else { cpu.reg(rn) };

    exec_dp_alu(cpu, op, s, rn, rd, rn_val, imm32, carry_out)
}

fn exec_dp_shifted_reg(cpu: &mut Cpu, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let op = (hw1 >> 5) & 0xf;
    let s = ((hw1 >> 4) & 1) != 0;
    let rn = (hw1 & 0xf) as usize;
    let imm3 = u32::from((hw2 >> 12) & 7);
    let rd = ((hw2 >> 8) & 0xf) as usize;
    let imm2 = u32::from((hw2 >> 6) & 3);
    let stype = u32::from((hw2 >> 4) & 3);
    let rm = (hw2 & 0xf) as usize;
    let shift_n = (imm3 << 2) | imm2;
    let carry_in = (cpu.cpsr & CPSR_C) != 0;
    let (shifted, carry_out) = shift_imm(cpu.reg(rm), stype, shift_n, carry_in);
    let rn_val = if rn == 15 { 0 } else { cpu.reg(rn) };

    exec_dp_alu(cpu, op, s, rn, rd, rn_val, shifted, carry_out)
}

#[expect(
    clippy::too_many_arguments,
    reason = "decoded Thumb-2 ALU operands passed directly"
)]
fn exec_dp_alu(
    cpu: &mut Cpu,
    op: u16,
    s: bool,
    rn: usize,
    rd: usize,
    a: u32,
    b: u32,
    carry_out: bool,
) -> Result<(), Stop> {
    let carry_in = (cpu.cpsr & CPSR_C) != 0;
    match op {
        0x0 => {
            // AND / TST (rd == 15 && s)
            let res = a & b;
            if rd != 15 {
                cpu.set_reg(rd, res);
            }
            if s {
                cpu.set_nzc(res, carry_out);
            }
        }
        0x1 => {
            // BIC
            let res = a & !b;
            cpu.set_reg(rd, res);
            if s {
                cpu.set_nzc(res, carry_out);
            }
        }
        0x2 => {
            // ORR / MOV (rn == 15)
            let res = if rn == 15 { b } else { a | b };
            cpu.set_reg(rd, res);
            if s {
                cpu.set_nzc(res, carry_out);
            }
        }
        0x3 => {
            // ORN / MVN (rn == 15)
            let res = if rn == 15 { !b } else { a | !b };
            cpu.set_reg(rd, res);
            if s {
                cpu.set_nzc(res, carry_out);
            }
        }
        0x4 => {
            // EOR / TEQ (rd == 15 && s)
            let res = a ^ b;
            if rd != 15 {
                cpu.set_reg(rd, res);
            }
            if s {
                cpu.set_nzc(res, carry_out);
            }
        }
        0x8 => {
            // ADD / CMN (rd == 15 && s)
            let (res, c, v) = add_with_carry(a, b, false);
            if rd != 15 {
                cpu.set_reg(rd, res);
            }
            if s {
                cpu.set_nzcv(res, c, v);
            }
        }
        0xa => {
            // ADC
            let (res, c, v) = add_with_carry(a, b, carry_in);
            cpu.set_reg(rd, res);
            if s {
                cpu.set_nzcv(res, c, v);
            }
        }
        0xb => {
            // SBC
            let (res, c, v) = add_with_carry(a, !b, carry_in);
            cpu.set_reg(rd, res);
            if s {
                cpu.set_nzcv(res, c, v);
            }
        }
        0xd => {
            // SUB / CMP (rd == 15 && s)
            let (res, c, v) = add_with_carry(a, !b, true);
            if rd != 15 {
                cpu.set_reg(rd, res);
            }
            if s {
                cpu.set_nzcv(res, c, v);
            }
        }
        0xe => {
            // RSB
            let (res, c, v) = add_with_carry(!a, b, true);
            cpu.set_reg(rd, res);
            if s {
                cpu.set_nzcv(res, c, v);
            }
        }
        _ => {
            return Err(crate::unimplemented_trap!("Thumb-2 ALU op {op:#x}").into());
        }
    }
    Ok(())
}

fn exec_dp_plain_imm(cpu: &mut Cpu, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let op = (hw1 >> 4) & 0x1f;
    let i = u32::from((hw1 >> 10) & 1);
    let rn = (hw1 & 0xf) as usize;
    let imm3 = u32::from((hw2 >> 12) & 7);
    let rd = ((hw2 >> 8) & 0xf) as usize;
    let imm8 = u32::from(hw2 & 0xff);

    match op {
        // ADDW / ADR (add)
        0x00 => {
            let imm12 = (i << 11) | (imm3 << 8) | imm8;
            let base = if rn == 15 {
                cpu.reg(15) & !3
            } else {
                cpu.reg(rn)
            };
            cpu.set_reg(rd, base.wrapping_add(imm12));
            Ok(())
        }
        // MOVW
        0x04 => {
            let imm4 = u32::from(hw1 & 0xf);
            let imm16 = (imm4 << 12) | (i << 11) | (imm3 << 8) | imm8;
            cpu.set_reg(rd, imm16);
            Ok(())
        }
        // SUBW / ADR (sub)
        0x0a => {
            let imm12 = (i << 11) | (imm3 << 8) | imm8;
            let base = if rn == 15 {
                cpu.reg(15) & !3
            } else {
                cpu.reg(rn)
            };
            cpu.set_reg(rd, base.wrapping_sub(imm12));
            Ok(())
        }
        // MOVT
        0x0c => {
            let imm4 = u32::from(hw1 & 0xf);
            let imm16 = (imm4 << 12) | (i << 11) | (imm3 << 8) | imm8;
            cpu.set_reg(rd, (imm16 << 16) | (cpu.reg(rd) & 0xffff));
            Ok(())
        }
        // SSAT / SSAT16 / USAT / USAT16
        0x10 | 0x12 | 0x18 | 0x1a => {
            let unsigned = op >= 0x18;
            let sh = (op & 2) != 0;
            let shift = (imm3 << 2) | u32::from((hw2 >> 6) & 3);
            let sat_imm = u32::from(hw2 & 0x1f);
            if sh && shift == 0 {
                // SSAT16 (op == 0x12) / USAT16 (op == 0x1a): saturate each 16-bit halfword.
                let raw = cpu.reg(rn);
                let mut out = 0u32;
                for i in 0..2 {
                    let h = i32::from(((raw >> (i * 16)) & 0xffff) as i16);
                    let sat = if unsigned {
                        let max = (1i32 << sat_imm) - 1;
                        if h > max {
                            cpu.cpsr |= CPSR_Q;
                            max as u16
                        } else if h < 0 {
                            cpu.cpsr |= CPSR_Q;
                            0
                        } else {
                            h as u16
                        }
                    } else {
                        let max = (1i32 << sat_imm) - 1;
                        let min = -(1i32 << sat_imm);
                        if h > max {
                            cpu.cpsr |= CPSR_Q;
                            max as u16
                        } else if h < min {
                            cpu.cpsr |= CPSR_Q;
                            min as u16
                        } else {
                            h as u16
                        }
                    };
                    out |= u32::from(sat) << (i * 16);
                }
                cpu.set_reg(rd, out);
                return Ok(());
            }
            let raw = cpu.reg(rn) as i32;
            let val = if sh {
                i64::from(raw >> shift)
            } else {
                i64::from(raw.wrapping_shl(shift))
            };
            let res = if unsigned {
                let max = (1i64 << sat_imm) - 1;
                if val > max {
                    cpu.cpsr |= CPSR_Q;
                    max as u32
                } else if val < 0 {
                    cpu.cpsr |= CPSR_Q;
                    0
                } else {
                    val as u32
                }
            } else {
                let max = (1i64 << sat_imm) - 1;
                let min = -(1i64 << sat_imm);
                if val > max {
                    cpu.cpsr |= CPSR_Q;
                    max as u32
                } else if val < min {
                    cpu.cpsr |= CPSR_Q;
                    min as u32
                } else {
                    val as u32
                }
            };
            cpu.set_reg(rd, res);
            Ok(())
        }
        // SBFX / UBFX
        0x14 | 0x1c => {
            let lsb = (imm3 << 2) | u32::from((hw2 >> 6) & 3);
            let width = u32::from(hw2 & 0x1f) + 1;
            let shifted = cpu.reg(rn) >> lsb;
            let res = if op == 0x1c {
                let mask = if width >= 32 {
                    u32::MAX
                } else {
                    (1u32 << width) - 1
                };
                shifted & mask
            } else {
                let shift_l = 32u32.saturating_sub(width);
                (((shifted << shift_l) as i32) >> shift_l) as u32
            };
            cpu.set_reg(rd, res);
            Ok(())
        }
        // BFI / BFC
        0x16 => {
            let lsb = (imm3 << 2) | u32::from((hw2 >> 6) & 3);
            let msb = u32::from(hw2 & 0x1f);
            if msb >= lsb {
                let width = msb - lsb + 1;
                let mask = if width >= 32 {
                    u32::MAX
                } else {
                    (1u32 << width) - 1
                };
                let src = if rn == 15 { 0 } else { cpu.reg(rn) };
                let dst = cpu.reg(rd);
                cpu.set_reg(rd, (dst & !(mask << lsb)) | ((src & mask) << lsb));
            }
            Ok(())
        }
        _ => Err(unimpl(hw1, hw2)),
    }
}

fn exec_branch_and_misc(
    cpu: &mut Cpu,
    _env: &mut impl Env,
    hw1: u16,
    hw2: u16,
) -> Result<(), Stop> {
    let op1 = (hw1 >> 4) & 0x7f;
    let op2 = (hw2 >> 12) & 0x7;

    // BL (op2 = 1x1)
    if (op2 & 0x5) == 0x5 {
        let s = u32::from((hw1 >> 10) & 1);
        let j1 = u32::from((hw2 >> 13) & 1);
        let j2 = u32::from((hw2 >> 11) & 1);
        let i1 = (!(j1 ^ s)) & 1;
        let i2 = (!(j2 ^ s)) & 1;
        let imm10 = u32::from(hw1 & 0x3ff);
        let imm11 = u32::from(hw2 & 0x7ff);
        let raw = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1);
        let off = (((raw as i32) << 7) >> 7) as u32;
        let next_pc = cpu.r[15].wrapping_add(4);
        cpu.r[14] = next_pc | 1;
        cpu.r[15] = next_pc.wrapping_add(off);
        cpu.pc_written = true;
        return Ok(());
    }

    // BLX (imm) (op2 = 1x0)
    if (op2 & 0x5) == 0x4 {
        let s = u32::from((hw1 >> 10) & 1);
        let j1 = u32::from((hw2 >> 13) & 1);
        let j2 = u32::from((hw2 >> 11) & 1);
        let i1 = (!(j1 ^ s)) & 1;
        let i2 = (!(j2 ^ s)) & 1;
        let imm10h = u32::from(hw1 & 0x3ff);
        let imm10l = u32::from((hw2 >> 1) & 0x3ff);
        let raw = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10h << 12) | (imm10l << 2);
        let off = (((raw as i32) << 7) >> 7) as u32;
        let next_pc = cpu.r[15].wrapping_add(4);
        cpu.r[14] = next_pc | 1;
        let target = (next_pc & !3).wrapping_add(off);
        cpu.branch_exchange(target & !3); // target is ARM mode
        return Ok(());
    }

    // Unconditional B.W (op2 = 0x1)
    if (op2 & 0x5) == 0x1 {
        let s = u32::from((hw1 >> 10) & 1);
        let j1 = u32::from((hw2 >> 13) & 1);
        let j2 = u32::from((hw2 >> 11) & 1);
        let i1 = (!(j1 ^ s)) & 1;
        let i2 = (!(j2 ^ s)) & 1;
        let imm10 = u32::from(hw1 & 0x3ff);
        let imm11 = u32::from(hw2 & 0x7ff);
        let raw = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1);
        let off = (((raw as i32) << 7) >> 7) as u32;
        cpu.r[15] = cpu.r[15].wrapping_add(4).wrapping_add(off);
        cpu.pc_written = true;
        return Ok(());
    }

    // Conditional B.W (op2 = 0x0, op1[5:2] != 111x)
    if (op2 & 0x5) == 0x0 && (op1 & 0x38) != 0x38 {
        let cond = u32::from((hw1 >> 6) & 0xf);
        if cpu.cond_passed(cond) {
            let s = u32::from((hw1 >> 10) & 1);
            let j1 = u32::from((hw2 >> 13) & 1);
            let j2 = u32::from((hw2 >> 11) & 1);
            let imm6 = u32::from(hw1 & 0x3f);
            let imm11 = u32::from(hw2 & 0x7ff);
            let raw = (s << 20) | (j2 << 19) | (j1 << 18) | (imm6 << 12) | (imm11 << 1);
            let off = (((raw as i32) << 11) >> 11) as u32;
            cpu.r[15] = cpu.r[15].wrapping_add(4).wrapping_add(off);
            cpu.pc_written = true;
        }
        return Ok(());
    }

    // Misc control instructions (op2 = 0x0, op1 = 0111_xxx)
    if (op2 & 0x5) == 0x0 {
        // MSR (hw1 = 0xf38n / 0xf39n)
        if (hw1 & 0xffe0) == 0xf380 {
            let rn = (hw1 & 0xf) as usize;
            let r = ((hw1 >> 4) & 1) != 0;
            let mask = u32::from((hw2 >> 8) & 0xf);
            let val = cpu.reg(rn);
            let mut bitmask = 0u32;
            if mask & 1 != 0 {
                bitmask |= 0x0000_00ff;
            }
            if mask & 2 != 0 {
                bitmask |= 0x0000_ff00;
            }
            if mask & 4 != 0 {
                bitmask |= 0x00ff_0000;
            }
            if mask & 8 != 0 {
                bitmask |= 0xff00_0000;
            }
            if !cpu.privileged() {
                bitmask &= 0xf80f_0000;
            }
            if r {
                let spsr = (cpu.spsr() & !bitmask) | (val & bitmask);
                cpu.set_spsr(spsr);
            } else {
                // MSR CPSR never writes execution-state bits (T=bit 5, IT=bits 15:10 & 26:25, J=bit 24).
                let cpsr_mask = bitmask & !0x0700_fc20;
                let new_cpsr = (cpu.cpsr & !cpsr_mask) | (val & cpsr_mask);
                cpu.write_cpsr(new_cpsr);
            }
            cpu.context_changed = true;
            return Ok(());
        }
        // MRS (hw1 = 0xf3ef / 0xf3ff)
        if (hw1 & 0xffef) == 0xf3ef {
            let r = ((hw1 >> 4) & 1) != 0;
            let rd = ((hw2 >> 8) & 0xf) as usize;
            // MRS CPSR reads T, J, and IT bits as zero.
            let val = if r {
                cpu.spsr()
            } else {
                cpu.cpsr & !0x0700_fc20
            };
            cpu.set_reg(rd, val);
            return Ok(());
        }
        // Hints & CPS.W (hw1 = 0xf3af)
        if hw1 == 0xf3af {
            if (hw2 & 0xff00) == 0x8000 {
                // NOP / YIELD / WFE / WFI / SEV
                if (hw2 & 0xff) == 3 {
                    cpu.halted = true;
                    cpu.context_changed = true;
                }
                return Ok(());
            }
            if (hw2 & 0xf800) == 0x8000 {
                // CPS.W: imod = hw2[10:9], M = hw2[8], A/I/F = hw2[7:5], mode = hw2[4:0]
                if cpu.privileged() {
                    let imod = (hw2 >> 9) & 3;
                    let mmod = (hw2 >> 8) & 1 != 0;
                    let aif = u32::from((hw2 >> 5) & 7) << 6;
                    let mut cpsr = cpu.cpsr;
                    if imod == 2 {
                        cpsr &= !aif;
                    } else if imod == 3 {
                        cpsr |= aif;
                    }
                    if mmod {
                        cpsr = (cpsr & !CPSR_MODE_MASK) | u32::from(hw2 & 0x1f);
                    }
                    cpu.write_cpsr(cpsr);
                    cpu.context_changed = true;
                }
                return Ok(());
            }
        }
        // Barriers & CLREX (hw1 = 0xf3bf)
        if hw1 == 0xf3bf {
            match (hw2 >> 4) & 0xf {
                2 => cpu.exclusive_addr = None, // CLREX
                4..=6 => {}                     // DSB / DMB / ISB
                _ => {}
            }
            return Ok(());
        }
        // SUBS PC, LR, #imm8 (hw1 = 0xf3de)
        if hw1 == 0xf3de {
            let imm8 = u32::from(hw2 & 0xff);
            let target = cpu.reg(14).wrapping_sub(imm8);
            let spsr = cpu.spsr();
            cpu.write_cpsr(spsr);
            cpu.r[15] = target;
            cpu.pc_written = true;
            cpu.context_changed = true;
            return Ok(());
        }
    }

    Err(unimpl(hw1, hw2))
}

fn exec_load_single(cpu: &mut Cpu, env: &mut impl Env, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let size = (hw1 >> 5) & 3; // 0=byte, 1=half, 2=word
    let sign = ((hw1 >> 8) & 1) != 0;
    let u_imm12 = ((hw1 >> 7) & 1) != 0;
    let rn = (hw1 & 0xf) as usize;
    let rt = ((hw2 >> 12) & 0xf) as usize;
    let width = match size {
        0 => Width::B1,
        1 => Width::B2,
        2 => Width::B4,
        _ => return Err(unimpl(hw1, hw2)),
    };

    let (addr, writeback_val) = if rn == 15 {
        // PC-relative literal load
        let imm12 = u32::from(hw2 & 0xfff);
        let base = (cpu.r[15].wrapping_add(4)) & !3;
        let a = if u_imm12 {
            base.wrapping_add(imm12)
        } else {
            base.wrapping_sub(imm12)
        };
        (a, None)
    } else if u_imm12 {
        // Unsigned 12-bit offset
        let imm12 = u32::from(hw2 & 0xfff);
        (cpu.reg(rn).wrapping_add(imm12), None)
    } else if (hw2 & 0x0800) != 0 {
        // Immediate 8-bit with P/U/W (or unprivileged)
        let p = ((hw2 >> 10) & 1) != 0;
        let u = ((hw2 >> 9) & 1) != 0;
        let w = ((hw2 >> 8) & 1) != 0;
        let imm8 = u32::from(hw2 & 0xff);
        let base = cpu.reg(rn);
        let offset_addr = if u {
            base.wrapping_add(imm8)
        } else {
            base.wrapping_sub(imm8)
        };
        let a = if p { offset_addr } else { base };
        (a, w.then_some(offset_addr))
    } else if (hw2 & 0x0fc0) == 0x0000 {
        // Shifted register offset
        let rm = (hw2 & 0xf) as usize;
        let shift = u32::from((hw2 >> 4) & 3);
        let a = cpu.reg(rn).wrapping_add(cpu.reg(rm) << shift);
        (a, None)
    } else {
        return Err(unimpl(hw1, hw2));
    };

    // PLD/PLI hints (rt == 15 on byte/halfword load)
    if rt == 15 && size != 2 {
        return Ok(());
    }

    let raw = cpu.read_mem(env, addr, width, false)?;
    let val = match (size, sign) {
        (0, false) => raw & 0xff,
        (0, true) => ((raw as i8) as i32) as u32,
        (1, false) => raw & 0xffff,
        (1, true) => ((raw as i16) as i32) as u32,
        (2, _) => raw,
        _ => unreachable!(),
    };
    if let Some(wb) = writeback_val {
        cpu.set_reg(rn, wb);
    }
    if rt == 15 {
        cpu.branch_exchange(val);
    } else {
        cpu.set_reg(rt, val);
    }
    Ok(())
}

fn exec_store_single(cpu: &mut Cpu, env: &mut impl Env, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let size = (hw1 >> 5) & 3;
    let u_imm12 = ((hw1 >> 7) & 1) != 0;
    let rn = (hw1 & 0xf) as usize;
    let rt = ((hw2 >> 12) & 0xf) as usize;
    let width = match size {
        0 => Width::B1,
        1 => Width::B2,
        2 => Width::B4,
        _ => return Err(unimpl(hw1, hw2)),
    };

    let (addr, writeback_val) = if u_imm12 {
        let imm12 = u32::from(hw2 & 0xfff);
        (cpu.reg(rn).wrapping_add(imm12), None)
    } else if (hw2 & 0x0800) != 0 {
        let p = ((hw2 >> 10) & 1) != 0;
        let u = ((hw2 >> 9) & 1) != 0;
        let w = ((hw2 >> 8) & 1) != 0;
        let imm8 = u32::from(hw2 & 0xff);
        let base = cpu.reg(rn);
        let offset_addr = if u {
            base.wrapping_add(imm8)
        } else {
            base.wrapping_sub(imm8)
        };
        let a = if p { offset_addr } else { base };
        (a, w.then_some(offset_addr))
    } else if (hw2 & 0x0fc0) == 0x0000 {
        let rm = (hw2 & 0xf) as usize;
        let shift = u32::from((hw2 >> 4) & 3);
        (cpu.reg(rn).wrapping_add(cpu.reg(rm) << shift), None)
    } else {
        return Err(unimpl(hw1, hw2));
    };

    cpu.write_mem(env, addr, width, cpu.reg(rt), false)?;
    if let Some(wb) = writeback_val {
        cpu.set_reg(rn, wb);
    }
    Ok(())
}

fn exec_ldm_stm(cpu: &mut Cpu, env: &mut impl Env, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let op = (hw1 >> 7) & 3; // 1 = IA, 2 = DB
    let l = ((hw1 >> 4) & 1) != 0;
    let w = ((hw1 >> 5) & 1) != 0;
    let rn = (hw1 & 0xf) as usize;
    let reglist = hw2;
    let count = reglist.count_ones();
    let base = cpu.reg(rn);

    let (mut addr, final_base) = match op {
        1 => (base, base.wrapping_add(count * 4)), // IA
        2 => {
            let start = base.wrapping_sub(count * 4);
            (start, start)
        } // DB
        _ => return Err(unimpl(hw1, hw2)),
    };

    if l {
        let mut loaded = [0u32; 16];
        for (i, slot) in loaded.iter_mut().enumerate() {
            if (reglist >> i) & 1 != 0 {
                *slot = cpu.read_mem(env, addr, Width::B4, false)?;
                addr = addr.wrapping_add(4);
            }
        }
        if w && (reglist >> rn) & 1 == 0 {
            cpu.set_reg(rn, final_base);
        }
        for (i, &val) in loaded.iter().enumerate().take(15) {
            if (reglist >> i) & 1 != 0 {
                cpu.set_reg(i, val);
            }
        }
        if (reglist >> 15) & 1 != 0 {
            cpu.branch_exchange(loaded[15]);
        }
    } else {
        for i in 0..16 {
            if (reglist >> i) & 1 != 0 {
                cpu.write_mem(env, addr, Width::B4, cpu.reg(i), false)?;
                addr = addr.wrapping_add(4);
            }
        }
        if w {
            cpu.set_reg(rn, final_base);
        }
    }
    Ok(())
}

fn exec_ld_st_dual_excl_tb(
    cpu: &mut Cpu,
    env: &mut impl Env,
    hw1: u16,
    hw2: u16,
) -> Result<(), Stop> {
    let p = ((hw1 >> 8) & 1) != 0;
    let u = ((hw1 >> 7) & 1) != 0;
    let w = ((hw1 >> 5) & 1) != 0;
    let l = ((hw1 >> 4) & 1) != 0;
    let rn = (hw1 & 0xf) as usize;
    let rt = ((hw2 >> 12) & 0xf) as usize;
    let rt2 = ((hw2 >> 8) & 0xf) as usize;

    // TBB / TBH (p=0, u=1, w=0, l=1, op3=0000/0001)
    if !p && u && !w && l {
        let op3 = (hw2 >> 4) & 0xf;
        let rm = (hw2 & 0xf) as usize;
        let base = if rn == 15 {
            cpu.r[15].wrapping_add(4)
        } else {
            cpu.reg(rn)
        };
        match op3 {
            0x0 => {
                // TBB
                let off = cpu.read_mem(env, base.wrapping_add(cpu.reg(rm)), Width::B1, false)?;
                cpu.r[15] = cpu.r[15].wrapping_add(4).wrapping_add(off * 2);
                cpu.pc_written = true;
                return Ok(());
            }
            0x1 => {
                // TBH
                let off =
                    cpu.read_mem(env, base.wrapping_add(cpu.reg(rm) << 1), Width::B2, false)?;
                cpu.r[15] = cpu.r[15].wrapping_add(4).wrapping_add(off * 2);
                cpu.pc_written = true;
                return Ok(());
            }
            0x4 => {
                // LDREXB
                let v = cpu.read_mem(env, cpu.reg(rn), Width::B1, false)?;
                cpu.exclusive_addr = Some(cpu.reg(rn));
                cpu.set_reg(rt, v & 0xff);
                return Ok(());
            }
            0x5 => {
                // LDREXH
                let v = cpu.read_mem(env, cpu.reg(rn), Width::B2, false)?;
                cpu.exclusive_addr = Some(cpu.reg(rn));
                cpu.set_reg(rt, v & 0xffff);
                return Ok(());
            }
            0x7 => {
                // LDREXD
                let a = cpu.reg(rn);
                let lo = cpu.read_mem(env, a, Width::B4, false)?;
                let hi = cpu.read_mem(env, a.wrapping_add(4), Width::B4, false)?;
                cpu.exclusive_addr = Some(a);
                cpu.set_reg(rt, lo);
                cpu.set_reg(rt2, hi);
                return Ok(());
            }
            _ => return Err(unimpl(hw1, hw2)),
        }
    }

    // STREXB / STREXH / STREXD (p=0, u=1, w=0, l=0)
    if !p && u && !w && !l {
        let op3 = (hw2 >> 4) & 0xf;
        let rd = (hw2 & 0xf) as usize;
        let a = cpu.reg(rn);
        match op3 {
            0x4 | 0x5 => {
                let width = if op3 == 0x4 { Width::B1 } else { Width::B2 };
                if cpu.exclusive_monitor_ok(env, a) {
                    cpu.write_mem(env, a, width, cpu.reg(rt), false)?;
                    cpu.exclusive_addr = None;
                    cpu.set_reg(rd, 0);
                } else {
                    cpu.set_reg(rd, 1);
                }
                return Ok(());
            }
            0x7 => {
                if cpu.exclusive_monitor_ok(env, a) {
                    cpu.write_mem(env, a, Width::B4, cpu.reg(rt), false)?;
                    cpu.write_mem(env, a.wrapping_add(4), Width::B4, cpu.reg(rt2), false)?;
                    cpu.exclusive_addr = None;
                    cpu.set_reg(rd, 0);
                } else {
                    cpu.set_reg(rd, 1);
                }
                return Ok(());
            }
            _ => return Err(unimpl(hw1, hw2)),
        }
    }

    // LDREX / STREX word (p=0, u=0, w=0)
    if !p && !u && !w {
        let imm8 = u32::from(hw2 & 0xff) << 2;
        let a = cpu.reg(rn).wrapping_add(imm8);
        if l {
            let v = cpu.read_mem(env, a, Width::B4, false)?;
            cpu.exclusive_addr = Some(a);
            cpu.set_reg(rt, v);
        } else {
            let rd = rt2;
            if cpu.exclusive_monitor_ok(env, a) {
                cpu.write_mem(env, a, Width::B4, cpu.reg(rt), false)?;
                cpu.exclusive_addr = None;
                cpu.set_reg(rd, 0);
            } else {
                cpu.set_reg(rd, 1);
            }
        }
        return Ok(());
    }

    // LDRD / STRD (p=1 or w=1)
    if p || w {
        let imm8 = u32::from(hw2 & 0xff) << 2;
        let base = if rn == 15 {
            (cpu.r[15].wrapping_add(4)) & !3
        } else {
            cpu.reg(rn)
        };
        let offset_addr = if u {
            base.wrapping_add(imm8)
        } else {
            base.wrapping_sub(imm8)
        };
        let a = if p { offset_addr } else { base };
        if l {
            let lo = cpu.read_mem(env, a, Width::B4, false)?;
            let hi = cpu.read_mem(env, a.wrapping_add(4), Width::B4, false)?;
            if w {
                cpu.set_reg(rn, offset_addr);
            }
            cpu.set_reg(rt, lo);
            cpu.set_reg(rt2, hi);
        } else {
            cpu.write_mem(env, a, Width::B4, cpu.reg(rt), false)?;
            cpu.write_mem(env, a.wrapping_add(4), Width::B4, cpu.reg(rt2), false)?;
            if w {
                cpu.set_reg(rn, offset_addr);
            }
        }
        return Ok(());
    }

    Err(unimpl(hw1, hw2))
}

fn exec_dp_reg(cpu: &mut Cpu, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let op1 = (hw1 >> 4) & 0xf;
    let rn = (hw1 & 0xf) as usize;
    let rd = ((hw2 >> 8) & 0xf) as usize;
    let op2 = (hw2 >> 4) & 0xf;
    let rm = (hw2 & 0xf) as usize;

    // Register-controlled shifts: LSL/LSR/ASR/ROR (op2 == 0)
    if op2 == 0 && (op1 <= 7) {
        let stype = u32::from(op1 >> 1);
        let s = (op1 & 1) != 0;
        let carry_in = (cpu.cpsr & CPSR_C) != 0;
        let (res, carry_out) = shift_reg(cpu.reg(rn), stype, cpu.reg(rm) & 0xff, carry_in);
        cpu.set_reg(rd, res);
        if s {
            cpu.set_nzc(res, carry_out);
        }
        return Ok(());
    }

    // Sign/Zero extend (op2 in 0x8..=0xb)
    if (0x8..=0xb).contains(&op2) && op1 <= 5 {
        let rot = u32::from(op2 & 3) * 8;
        let rotated = cpu.reg(rm).rotate_right(rot);
        let add = if rn == 15 { 0 } else { cpu.reg(rn) };
        let res = match op1 {
            0 => add.wrapping_add(((rotated as i16) as i32) as u32), // SXTH / SXTAH
            1 => add.wrapping_add(rotated & 0xffff),                 // UXTH / UXTAH
            2 => {
                // SXTB16 / SXTAB16
                let lo = ((rotated as i8) as i16) as u16;
                let hi = (((rotated >> 16) as i8) as i16) as u16;
                let alo = (add as u16).wrapping_add(lo);
                let ahi = ((add >> 16) as u16).wrapping_add(hi);
                u32::from(alo) | (u32::from(ahi) << 16)
            }
            3 => {
                // UXTB16 / UXTAB16
                let lo = (rotated & 0xff) as u16;
                let hi = ((rotated >> 16) & 0xff) as u16;
                let alo = (add as u16).wrapping_add(lo);
                let ahi = ((add >> 16) as u16).wrapping_add(hi);
                u32::from(alo) | (u32::from(ahi) << 16)
            }
            4 => add.wrapping_add(((rotated as i8) as i32) as u32), // SXTB / SXTAB
            5 => add.wrapping_add(rotated & 0xff),                  // UXTB / UXTAB
            _ => unreachable!(),
        };
        cpu.set_reg(rd, res);
        return Ok(());
    }

    // Parallel addition and subtraction (op1 in 0x8..=0xe, op2 in {0,1,2,4,5,6})
    if op1 >= 8 && matches!(op2, 0 | 1 | 2 | 4 | 5 | 6) {
        let a = cpu.reg(rn);
        let b = cpu.reg(rm);
        let unsigned = (op2 & 4) != 0;
        let mode = op2 & 3; // 0 = normal (sets GE), 1 = saturating, 2 = halving
        let mut ge = (cpu.cpsr >> 16) & 0xf;
        let res = match op1 & 7 {
            // ADD8 (0) / SUB8 (4)
            0 | 4 => {
                let is_sub = (op1 & 4) != 0;
                let mut out = 0u32;
                let mut new_ge = 0u32;
                for i in 0..4 {
                    let av = (a >> (i * 8)) & 0xff;
                    let bv = (b >> (i * 8)) & 0xff;
                    let byte: u8 = if unsigned {
                        let d = if is_sub {
                            (av as i32) - (bv as i32)
                        } else {
                            (av as i32) + (bv as i32)
                        };
                        match mode {
                            0 => {
                                if (is_sub && d >= 0) || (!is_sub && d >= 0x100) {
                                    new_ge |= 1 << i;
                                }
                                d as u8
                            }
                            1 => d.clamp(0, 0xff) as u8,
                            2 => (d >> 1) as u8,
                            _ => unreachable!(),
                        }
                    } else {
                        let d = if is_sub {
                            i32::from(av as i8) - i32::from(bv as i8)
                        } else {
                            i32::from(av as i8) + i32::from(bv as i8)
                        };
                        match mode {
                            0 => {
                                if d >= 0 {
                                    new_ge |= 1 << i;
                                }
                                d as u8
                            }
                            1 => d.clamp(-128, 127) as u8,
                            2 => (d >> 1) as u8,
                            _ => unreachable!(),
                        }
                    };
                    out |= u32::from(byte) << (i * 8);
                }
                if mode == 0 {
                    ge = new_ge;
                }
                out
            }
            // ADD16 (1) / ASX (2) / SUB16 (5) / SAX (6)
            op @ (1 | 2 | 5 | 6) => {
                let (lo_sub, hi_sub, swap_b) = match op {
                    1 => (false, false, false), // ADD16
                    2 => (true, false, true),   // ASX: hi=a_hi+b_lo, lo=a_lo-b_hi
                    5 => (true, true, false),   // SUB16
                    6 => (false, true, true),   // SAX: hi=a_hi-b_lo, lo=a_lo+b_hi
                    _ => unreachable!(),
                };
                let mut out = 0u32;
                let mut new_ge = 0u32;
                for i in 0..2 {
                    let av = (a >> (i * 16)) & 0xffff;
                    let b_idx = if swap_b { 1 - i } else { i };
                    let bv = (b >> (b_idx * 16)) & 0xffff;
                    let is_sub = if i == 0 { lo_sub } else { hi_sub };
                    let hw: u16 = if unsigned {
                        let d = if is_sub {
                            (av as i32) - (bv as i32)
                        } else {
                            (av as i32) + (bv as i32)
                        };
                        match mode {
                            0 => {
                                if (is_sub && d >= 0) || (!is_sub && d >= 0x1_0000) {
                                    new_ge |= 0x3 << (i * 2);
                                }
                                d as u16
                            }
                            1 => d.clamp(0, 0xffff) as u16,
                            2 => (d >> 1) as u16,
                            _ => unreachable!(),
                        }
                    } else {
                        let d = if is_sub {
                            i32::from(av as i16) - i32::from(bv as i16)
                        } else {
                            i32::from(av as i16) + i32::from(bv as i16)
                        };
                        match mode {
                            0 => {
                                if d >= 0 {
                                    new_ge |= 0x3 << (i * 2);
                                }
                                d as u16
                            }
                            1 => d.clamp(-32768, 32767) as u16,
                            2 => (d >> 1) as u16,
                            _ => unreachable!(),
                        }
                    };
                    out |= u32::from(hw) << (i * 16);
                }
                if mode == 0 {
                    ge = new_ge;
                }
                out
            }
            _ => return Err(unimpl(hw1, hw2)),
        };
        if mode == 0 {
            cpu.cpsr = (cpu.cpsr & !(0xf << 16)) | (ge << 16);
        }
        cpu.set_reg(rd, res);
        return Ok(());
    }

    // Misc ops: REV/REV16/RBIT/REVSH/CLZ/SEL (op1 == 0x9..=0xb, op2 in 0x8..=0xb)
    match (op1, op2) {
        (0x9, 0x8) => {
            cpu.set_reg(rd, cpu.reg(rm).swap_bytes()); // REV
            Ok(())
        }
        (0x9, 0x9) => {
            cpu.set_reg(rd, rev16(cpu.reg(rm))); // REV16
            Ok(())
        }
        (0x9, 0xa) => {
            cpu.set_reg(rd, cpu.reg(rm).reverse_bits()); // RBIT
            Ok(())
        }
        (0x9, 0xb) => {
            cpu.set_reg(rd, revsh(cpu.reg(rm))); // REVSH
            Ok(())
        }
        (0xb, 0x8) => {
            cpu.set_reg(rd, cpu.reg(rm).leading_zeros()); // CLZ
            Ok(())
        }
        (0xa, 0x8) => {
            // SEL
            let ge = (cpu.cpsr >> 16) & 0xf;
            let a = cpu.reg(rn);
            let b = cpu.reg(rm);
            let mut res = 0u32;
            for i in 0..4 {
                let byte = if ge & (1 << i) != 0 {
                    (a >> (i * 8)) & 0xff
                } else {
                    (b >> (i * 8)) & 0xff
                };
                res |= byte << (i * 8);
            }
            cpu.set_reg(rd, res);
            Ok(())
        }
        _ => Err(unimpl(hw1, hw2)),
    }
}

fn exec_mul(cpu: &mut Cpu, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let op1 = (hw1 >> 4) & 7;
    let rn = (hw1 & 0xf) as usize;
    let ra = ((hw2 >> 12) & 0xf) as usize;
    let rd = ((hw2 >> 8) & 0xf) as usize;
    let op2 = (hw2 >> 4) & 3;
    let rm = (hw2 & 0xf) as usize;

    match (op1, op2) {
        (0, 0) => {
            // MUL (ra == 15) / MLA
            let prod = cpu.reg(rn).wrapping_mul(cpu.reg(rm));
            let res = if ra == 15 {
                prod
            } else {
                prod.wrapping_add(cpu.reg(ra))
            };
            cpu.set_reg(rd, res);
            Ok(())
        }
        (0, 1) => {
            // MLS
            let prod = cpu.reg(rn).wrapping_mul(cpu.reg(rm));
            cpu.set_reg(rd, cpu.reg(ra).wrapping_sub(prod));
            Ok(())
        }
        (7, 0) => {
            // USAD8 (ra == 15) / USADA8
            let (n, m) = (cpu.reg(rn).to_le_bytes(), cpu.reg(rm).to_le_bytes());
            let sum: u32 = n
                .iter()
                .zip(m)
                .map(|(&n, m)| u32::from(n.abs_diff(m)))
                .sum();
            let accumulator = if ra == 15 { 0 } else { cpu.reg(ra) };
            cpu.set_reg(rd, sum.wrapping_add(accumulator));
            Ok(())
        }
        (1..=6, _) => exec_signed_mul(cpu, op1, op2, rd, rn, rm, ra).ok_or(unimpl(hw1, hw2)),
        _ => Err(unimpl(hw1, hw2)),
    }
}

/// The upper or lower signed halfword.
fn half(value: u32, upper: bool) -> i64 {
    i64::from((value >> if upper { 16 } else { 0 }) as i16)
}

/// The signed multiplies of the DSP extension, with an accumulator unless
/// `ra` is 15. `None` if the encoding is not assigned.
fn exec_signed_mul(
    cpu: &mut Cpu,
    op1: u16,
    op2: u16,
    rd: usize,
    rn: usize,
    rm: usize,
    ra: usize,
) -> Option<()> {
    let (n, m) = (cpu.reg(rn), cpu.reg(rm));
    let accumulator = if ra == 15 {
        0
    } else {
        i64::from(cpu.reg(ra) as i32)
    };
    let (first, second) = (op2 & 2 != 0, op2 & 1 != 0);
    let word = |value: u32| i64::from(value as i32);
    let sum = match op1 {
        // SMULxy, SMLAxy
        1 => half(n, first) * half(m, second) + accumulator,
        // SMUAD, SMLAD and SMUSD, SMLSD. Bit 0 swaps the halves of `m`.
        2 | 4 if !first => {
            let low = half(n, false) * half(m, second);
            let high = half(n, true) * half(m, !second);
            low + if op1 == 2 { high } else { -high } + accumulator
        }
        // SMULWy, SMLAWy
        3 if !first => ((word(n) * half(m, second)) >> 16) + accumulator,
        // SMMUL, SMMLA, SMMLS. Bit 0 rounds.
        5 | 6 if !first => {
            let product = word(n) * word(m);
            let total = if op1 == 5 {
                (accumulator << 32).wrapping_add(product)
            } else {
                (accumulator << 32).wrapping_sub(product)
            };
            let rounding = if second { 1 << 31 } else { 0 };
            cpu.set_reg(rd, (total.wrapping_add(rounding) >> 32) as u32);
            return Some(());
        }
        _ => return None,
    };
    let result = sum as i32;
    // The others wrap, but note an overflow in Q.
    if i64::from(result) != sum {
        cpu.cpsr |= CPSR_Q;
    }
    cpu.set_reg(rd, result as u32);
    Some(())
}

fn exec_long_mul_div(cpu: &mut Cpu, hw1: u16, hw2: u16) -> Result<(), Stop> {
    let op1 = (hw1 >> 4) & 7;
    let rn = (hw1 & 0xf) as usize;
    let rd_lo = ((hw2 >> 12) & 0xf) as usize;
    let rd_hi = ((hw2 >> 8) & 0xf) as usize;
    let op2 = (hw2 >> 4) & 0xf;
    let rm = (hw2 & 0xf) as usize;

    match (op1, op2) {
        (0, 0x0) => {
            // SMULL
            let res = (i64::from(cpu.reg(rn) as i32) * i64::from(cpu.reg(rm) as i32)) as u64;
            cpu.set_reg(rd_lo, res as u32);
            cpu.set_reg(rd_hi, (res >> 32) as u32);
            Ok(())
        }
        (1, 0xf) => {
            // SDIV
            let a = cpu.reg(rn) as i32;
            let b = cpu.reg(rm) as i32;
            let res = if b == 0 {
                0
            } else if a == i32::MIN && b == -1 {
                i32::MIN as u32
            } else {
                (a / b) as u32
            };
            cpu.set_reg(rd_hi, res);
            Ok(())
        }
        (2, 0x0) => {
            // UMULL
            let res = u64::from(cpu.reg(rn)) * u64::from(cpu.reg(rm));
            cpu.set_reg(rd_lo, res as u32);
            cpu.set_reg(rd_hi, (res >> 32) as u32);
            Ok(())
        }
        (4 | 5, 0x8..=0xf) => {
            // SMLALxy, SMLALD and SMLSLD
            let (n, m) = (cpu.reg(rn), cpu.reg(rm));
            let swap = op2 & 1 != 0;
            let product = match (op1, op2) {
                (4, 0x8..=0xb) => half(n, op2 & 2 != 0) * half(m, swap),
                (4, 0xc | 0xd) => half(n, false) * half(m, swap) + half(n, true) * half(m, !swap),
                (5, 0xc | 0xd) => half(n, false) * half(m, swap) - half(n, true) * half(m, !swap),
                _ => return Err(unimpl(hw1, hw2)),
            };
            let old = u64::from(cpu.reg(rd_hi)) << 32 | u64::from(cpu.reg(rd_lo));
            let sum = old.wrapping_add(product as u64);
            cpu.set_reg(rd_lo, sum as u32);
            cpu.set_reg(rd_hi, (sum >> 32) as u32);
            Ok(())
        }
        (3, 0xf) => {
            // UDIV
            let res = cpu.reg(rn).checked_div(cpu.reg(rm)).unwrap_or(0);
            cpu.set_reg(rd_hi, res);
            Ok(())
        }
        (4, 0x0) => {
            // SMLAL
            let acc = ((u64::from(cpu.reg(rd_hi)) << 32) | u64::from(cpu.reg(rd_lo))) as i64;
            let res = acc
                .wrapping_add(i64::from(cpu.reg(rn) as i32) * i64::from(cpu.reg(rm) as i32))
                as u64;
            cpu.set_reg(rd_lo, res as u32);
            cpu.set_reg(rd_hi, (res >> 32) as u32);
            Ok(())
        }
        (6, 0x0) => {
            // UMLAL
            let acc = (u64::from(cpu.reg(rd_hi)) << 32) | u64::from(cpu.reg(rd_lo));
            let res = acc.wrapping_add(u64::from(cpu.reg(rn)) * u64::from(cpu.reg(rm)));
            cpu.set_reg(rd_lo, res as u32);
            cpu.set_reg(rd_hi, (res >> 32) as u32);
            Ok(())
        }
        (6, 0x6) => {
            // UMAAL
            let res = u64::from(cpu.reg(rn)) * u64::from(cpu.reg(rm))
                + u64::from(cpu.reg(rd_lo))
                + u64::from(cpu.reg(rd_hi));
            cpu.set_reg(rd_lo, res as u32);
            cpu.set_reg(rd_hi, (res >> 32) as u32);
            Ok(())
        }
        _ => Err(unimpl(hw1, hw2)),
    }
}

fn exec_coproc(cpu: &mut Cpu, env: &mut impl Env, hw1: u16, hw2: u16) -> Result<(), Stop> {
    // Thumb Advanced SIMD / NEON encodings (`0xefxx` / `0xffxx`) are not supported; take Undef
    // instead of falling into ARM's `SVC` decode (`bits[27:24] == 0xf`).
    if (hw1 & 0x0f00) == 0x0f00 {
        return Err(Stop::Undefined);
    }
    // Thumb-2 MRC/MCR/MRRC/MCRR/VFP share the exact lower 28-bit encoding with ARM (cond = 0xe).
    let arm_word = 0xe000_0000 | (u32::from(hw1 & 0x0fff) << 16) | u32::from(hw2);
    arm::exec_coproc_or_svc(cpu, env, arm_word)
}
