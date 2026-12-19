//! ARMv6 Thumb-1 (16-bit) instruction decoder and executor.

use femu_bus::Width;

use crate::cpu::{CPSR_C, CPSR_E, Cpu, Exception};
use crate::{Env, Trap};

fn add_with_carry(a: u32, b: u32, carry_in: bool) -> (u32, bool, bool) {
    let c = u64::from(carry_in);
    let unsigned = u64::from(a) + u64::from(b) + c;
    let res = unsigned as u32;
    let carry = unsigned > 0xffff_ffff;
    let signed = (a as i32 as i64) + (b as i32 as i64) + (carry_in as i64);
    let overflow = signed != (res as i32 as i64);
    (res, carry, overflow)
}

pub fn exec(cpu: &mut Cpu, env: &mut impl Env, instr: u16) -> Result<(), Trap> {
    let top3 = instr >> 13;
    match top3 {
        // Shift by immediate / Add / Sub (000)
        0 => {
            let op = (instr >> 11) & 3;
            let rd = (instr & 7) as usize;
            let rm = ((instr >> 3) & 7) as usize;
            if op == 3 {
                // ADD / SUB register or 3-bit immediate
                let imm_flag = (instr >> 10) & 1 != 0;
                let sub = (instr >> 9) & 1 != 0;
                let rn_or_imm = ((instr >> 6) & 7) as u32;
                let a = cpu.reg(rm);
                let b = if imm_flag {
                    rn_or_imm
                } else {
                    cpu.reg(rn_or_imm as usize)
                };
                let (res, c, v) = if sub {
                    add_with_carry(a, !b, true)
                } else {
                    add_with_carry(a, b, false)
                };
                cpu.set_reg(rd, res);
                cpu.set_nzcv(res, c, v);
            } else {
                let imm5 = ((instr >> 6) & 0x1f) as u32;
                let val = cpu.reg(rm);
                let c_in = cpu.cpsr & CPSR_C != 0;
                let (res, c) = match op {
                    0 => {
                        if imm5 == 0 {
                            (val, c_in)
                        } else {
                            (val << imm5, (val >> (32 - imm5)) & 1 != 0)
                        }
                    }
                    1 => {
                        if imm5 == 0 {
                            (0, val >> 31 != 0)
                        } else {
                            (val >> imm5, (val >> (imm5 - 1)) & 1 != 0)
                        }
                    }
                    2 => {
                        if imm5 == 0 {
                            let s = val >> 31 != 0;
                            (if s { u32::MAX } else { 0 }, s)
                        } else {
                            (((val as i32) >> imm5) as u32, (val >> (imm5 - 1)) & 1 != 0)
                        }
                    }
                    _ => unreachable!(),
                };
                cpu.set_reg(rd, res);
                cpu.set_nzc(res, c);
            }
            Ok(())
        }
        // MOV / CMP / ADD / SUB immediate (001)
        1 => {
            let op = (instr >> 11) & 3;
            let rd = ((instr >> 8) & 7) as usize;
            let imm8 = u32::from(instr & 0xff);
            match op {
                0 => {
                    cpu.set_reg(rd, imm8);
                    cpu.set_nz(imm8);
                }
                1 => {
                    let (res, c, v) = add_with_carry(cpu.reg(rd), !imm8, true);
                    cpu.set_nzcv(res, c, v);
                }
                2 => {
                    let (res, c, v) = add_with_carry(cpu.reg(rd), imm8, false);
                    cpu.set_reg(rd, res);
                    cpu.set_nzcv(res, c, v);
                }
                3 => {
                    let (res, c, v) = add_with_carry(cpu.reg(rd), !imm8, true);
                    cpu.set_reg(rd, res);
                    cpu.set_nzcv(res, c, v);
                }
                _ => unreachable!(),
            }
            Ok(())
        }
        // ALU / Hi-reg / PC-rel LDR / Reg-offset LDR/STR (010)
        2 => {
            if (instr & 0xfc00) == 0x4000 {
                exec_alu(cpu, instr)
            } else if (instr & 0xfc00) == 0x4400 {
                exec_hi_reg(cpu, instr)
            } else if (instr & 0xf800) == 0x4800 {
                // LDR Rd, [PC, #imm8*4]
                let rd = ((instr >> 8) & 7) as usize;
                let off = u32::from(instr & 0xff) << 2;
                let addr = (cpu.reg(15) & !3).wrapping_add(off);
                match cpu.read_mem(env, addr, Width::B4, false) {
                    Ok(v) => cpu.set_reg(rd, v),
                    Err(f) => cpu.data_abort(f),
                }
                Ok(())
            } else {
                // Load/store register offset (0101)
                let op = (instr >> 9) & 7;
                let rm = ((instr >> 6) & 7) as usize;
                let rn = ((instr >> 3) & 7) as usize;
                let rd = (instr & 7) as usize;
                let addr = cpu.reg(rn).wrapping_add(cpu.reg(rm));
                match op {
                    0 => {
                        if let Err(f) = cpu.write_mem(env, addr, Width::B4, cpu.reg(rd), false) {
                            cpu.data_abort(f);
                        }
                    }
                    1 => {
                        if let Err(f) = cpu.write_mem(env, addr, Width::B2, cpu.reg(rd), false) {
                            cpu.data_abort(f);
                        }
                    }
                    2 => {
                        if let Err(f) = cpu.write_mem(env, addr, Width::B1, cpu.reg(rd), false) {
                            cpu.data_abort(f);
                        }
                    }
                    3 => match cpu.read_mem(env, addr, Width::B1, false) {
                        Ok(v) => cpu.set_reg(rd, (v as i8) as i32 as u32),
                        Err(f) => cpu.data_abort(f),
                    },
                    4 => match cpu.read_mem(env, addr, Width::B4, false) {
                        Ok(v) => cpu.set_reg(rd, v),
                        Err(f) => cpu.data_abort(f),
                    },
                    5 => match cpu.read_mem(env, addr, Width::B2, false) {
                        Ok(v) => cpu.set_reg(rd, v & 0xffff),
                        Err(f) => cpu.data_abort(f),
                    },
                    6 => match cpu.read_mem(env, addr, Width::B1, false) {
                        Ok(v) => cpu.set_reg(rd, v & 0xff),
                        Err(f) => cpu.data_abort(f),
                    },
                    7 => match cpu.read_mem(env, addr, Width::B2, false) {
                        Ok(v) => cpu.set_reg(rd, (v as i16) as i32 as u32),
                        Err(f) => cpu.data_abort(f),
                    },
                    _ => unreachable!(),
                }
                Ok(())
            }
        }
        // Load/store word/byte immediate offset (011)
        3 => {
            let b = (instr >> 12) & 1 != 0;
            let l = (instr >> 11) & 1 != 0;
            let imm5 = u32::from((instr >> 6) & 0x1f);
            let rn = ((instr >> 3) & 7) as usize;
            let rd = (instr & 7) as usize;
            let (width, off) = if b {
                (Width::B1, imm5)
            } else {
                (Width::B4, imm5 << 2)
            };
            let addr = cpu.reg(rn).wrapping_add(off);
            if l {
                match cpu.read_mem(env, addr, width, false) {
                    Ok(v) => cpu.set_reg(rd, v),
                    Err(f) => cpu.data_abort(f),
                }
            } else if let Err(f) = cpu.write_mem(env, addr, width, cpu.reg(rd), false) {
                cpu.data_abort(f);
            }
            Ok(())
        }
        // Halfword imm / SP-relative load/store (100)
        4 => {
            if (instr & 0xf000) == 0x8000 {
                let l = (instr >> 11) & 1 != 0;
                let off = u32::from((instr >> 6) & 0x1f) << 1;
                let rn = ((instr >> 3) & 7) as usize;
                let rd = (instr & 7) as usize;
                let addr = cpu.reg(rn).wrapping_add(off);
                if l {
                    match cpu.read_mem(env, addr, Width::B2, false) {
                        Ok(v) => cpu.set_reg(rd, v & 0xffff),
                        Err(f) => cpu.data_abort(f),
                    }
                } else if let Err(f) = cpu.write_mem(env, addr, Width::B2, cpu.reg(rd), false) {
                    cpu.data_abort(f);
                }
            } else {
                let l = (instr >> 11) & 1 != 0;
                let rd = ((instr >> 8) & 7) as usize;
                let off = u32::from(instr & 0xff) << 2;
                let addr = cpu.reg(13).wrapping_add(off);
                if l {
                    match cpu.read_mem(env, addr, Width::B4, false) {
                        Ok(v) => cpu.set_reg(rd, v),
                        Err(f) => cpu.data_abort(f),
                    }
                } else if let Err(f) = cpu.write_mem(env, addr, Width::B4, cpu.reg(rd), false) {
                    cpu.data_abort(f);
                }
            }
            Ok(())
        }
        // ADD PC/SP, Misc (PUSH/POP/SXTH/UXTH/REV/CPS/BKPT) (101)
        5 => {
            if (instr & 0xf000) == 0xa000 {
                let sp = (instr >> 11) & 1 != 0;
                let rd = ((instr >> 8) & 7) as usize;
                let off = u32::from(instr & 0xff) << 2;
                let base = if sp { cpu.reg(13) } else { cpu.reg(15) & !3 };
                cpu.set_reg(rd, base.wrapping_add(off));
                Ok(())
            } else {
                exec_misc(cpu, env, instr)
            }
        }
        // LDMIA/STMIA, Conditional B, SVC (110)
        6 => {
            if (instr & 0xf000) == 0xc000 {
                let l = (instr >> 11) & 1 != 0;
                let rn = ((instr >> 8) & 7) as usize;
                let list = instr & 0xff;
                let mut addr = cpu.reg(rn);
                if l {
                    let mut loaded = [0u32; 8];
                    for (i, slot) in loaded.iter_mut().enumerate() {
                        if list & (1 << i) != 0 {
                            match cpu.read_mem(env, addr, Width::B4, false) {
                                Ok(v) => *slot = v,
                                Err(f) => {
                                    cpu.data_abort(f);
                                    return Ok(());
                                }
                            }
                            addr = addr.wrapping_add(4);
                        }
                    }
                    for (i, &val) in loaded.iter().enumerate() {
                        if list & (1 << i) != 0 {
                            cpu.set_reg(i, val);
                        }
                    }
                    if list & (1 << rn) == 0 {
                        cpu.set_reg(rn, addr);
                    }
                } else {
                    for i in 0..8 {
                        if list & (1 << i) != 0 {
                            if let Err(f) = cpu.write_mem(env, addr, Width::B4, cpu.reg(i), false) {
                                cpu.data_abort(f);
                                return Ok(());
                            }
                            addr = addr.wrapping_add(4);
                        }
                    }
                    cpu.set_reg(rn, addr);
                }
                Ok(())
            } else {
                let cond = u32::from((instr >> 8) & 0xf);
                if cond == 0xf {
                    cpu.take_exception(Exception::Svc);
                } else if cond == 0xe {
                    cpu.take_exception(Exception::Undef);
                } else if cpu.cond_passed(cond) {
                    let off = ((instr & 0xff) as i8 as i32) << 1;
                    let target = cpu.reg(15).wrapping_add(off as u32);
                    cpu.set_reg(15, target);
                }
                Ok(())
            }
        }
        // Unconditional B, BL/BLX prefix & suffix (111)
        7 => {
            let op = (instr >> 11) & 3;
            match op {
                0 => {
                    // B imm11
                    let off = (((instr & 0x7ff) as i32) << 21) >> 20;
                    let target = cpu.reg(15).wrapping_add(off as u32);
                    cpu.set_reg(15, target);
                }
                2 => {
                    // BL/BLX prefix: LR = PC + sign_extend(imm11 << 12)
                    let off = (((instr & 0x7ff) as i32) << 21) >> 9;
                    cpu.r[14] = cpu.reg(15).wrapping_add(off as u32);
                }
                3 => {
                    // BL suffix
                    let next = cpu.r[15].wrapping_add(2) | 1;
                    let target = cpu.r[14].wrapping_add(u32::from(instr & 0x7ff) << 1);
                    cpu.r[14] = next;
                    cpu.set_reg(15, target);
                }
                1 => {
                    // BLX suffix (switch to ARM)
                    let next = cpu.r[15].wrapping_add(2) | 1;
                    let target = cpu.r[14].wrapping_add(u32::from(instr & 0x7ff) << 1) & !3;
                    cpu.r[14] = next;
                    cpu.branch_exchange(target);
                }
                _ => unreachable!(),
            }
            Ok(())
        }
        _ => unreachable!(),
    }
}

fn exec_alu(cpu: &mut Cpu, instr: u16) -> Result<(), Trap> {
    let op = (instr >> 6) & 0xf;
    let rm = ((instr >> 3) & 7) as usize;
    let rd = (instr & 7) as usize;
    let a = cpu.reg(rd);
    let b = cpu.reg(rm);
    let c_in = cpu.cpsr & CPSR_C != 0;

    match op {
        0 => {
            let r = a & b;
            cpu.set_reg(rd, r);
            cpu.set_nz(r);
        }
        1 => {
            let r = a ^ b;
            cpu.set_reg(rd, r);
            cpu.set_nz(r);
        }
        2 => {
            let s = b & 0xff;
            let (r, c) = if s == 0 {
                (a, c_in)
            } else if s < 32 {
                (a << s, (a >> (32 - s)) & 1 != 0)
            } else if s == 32 {
                (0, a & 1 != 0)
            } else {
                (0, false)
            };
            cpu.set_reg(rd, r);
            cpu.set_nzc(r, c);
        }
        3 => {
            let s = b & 0xff;
            let (r, c) = if s == 0 {
                (a, c_in)
            } else if s < 32 {
                (a >> s, (a >> (s - 1)) & 1 != 0)
            } else if s == 32 {
                (0, a >> 31 != 0)
            } else {
                (0, false)
            };
            cpu.set_reg(rd, r);
            cpu.set_nzc(r, c);
        }
        4 => {
            let s = b & 0xff;
            let (r, c) = if s == 0 {
                (a, c_in)
            } else if s < 32 {
                (((a as i32) >> s) as u32, (a >> (s - 1)) & 1 != 0)
            } else {
                let sign = a >> 31 != 0;
                (if sign { u32::MAX } else { 0 }, sign)
            };
            cpu.set_reg(rd, r);
            cpu.set_nzc(r, c);
        }
        5 => {
            let (r, c, v) = add_with_carry(a, b, c_in);
            cpu.set_reg(rd, r);
            cpu.set_nzcv(r, c, v);
        }
        6 => {
            let (r, c, v) = add_with_carry(a, !b, c_in);
            cpu.set_reg(rd, r);
            cpu.set_nzcv(r, c, v);
        }
        7 => {
            let s = b & 0xff;
            let (r, c) = if s == 0 {
                (a, c_in)
            } else if (s & 31) == 0 {
                (a, a >> 31 != 0)
            } else {
                (a.rotate_right(s & 31), (a >> ((s & 31) - 1)) & 1 != 0)
            };
            cpu.set_reg(rd, r);
            cpu.set_nzc(r, c);
        }
        8 => cpu.set_nz(a & b),
        9 => {
            let (r, c, v) = add_with_carry(0, !b, true);
            cpu.set_reg(rd, r);
            cpu.set_nzcv(r, c, v);
        }
        10 => {
            let (r, c, v) = add_with_carry(a, !b, true);
            cpu.set_nzcv(r, c, v);
        }
        11 => {
            let (r, c, v) = add_with_carry(a, b, false);
            cpu.set_nzcv(r, c, v);
        }
        12 => {
            let r = a | b;
            cpu.set_reg(rd, r);
            cpu.set_nz(r);
        }
        13 => {
            let r = a.wrapping_mul(b);
            cpu.set_reg(rd, r);
            cpu.set_nz(r);
        }
        14 => {
            let r = a & !b;
            cpu.set_reg(rd, r);
            cpu.set_nz(r);
        }
        15 => {
            let r = !b;
            cpu.set_reg(rd, r);
            cpu.set_nz(r);
        }
        _ => unreachable!(),
    }
    Ok(())
}

fn exec_hi_reg(cpu: &mut Cpu, instr: u16) -> Result<(), Trap> {
    let op = (instr >> 8) & 3;
    let rd = (((instr >> 4) & 8) | (instr & 7)) as usize;
    let rm = ((instr >> 3) & 0xf) as usize;
    match op {
        0 => {
            let r = cpu.reg(rd).wrapping_add(cpu.reg(rm));
            cpu.set_reg(rd, r);
        }
        1 => {
            let (r, c, v) = add_with_carry(cpu.reg(rd), !cpu.reg(rm), true);
            cpu.set_nzcv(r, c, v);
        }
        2 => {
            let r = cpu.reg(rm);
            cpu.set_reg(rd, r);
        }
        3 => {
            let target = cpu.reg(rm);
            if instr & (1 << 7) != 0 {
                // BLX Rm
                cpu.r[14] = cpu.r[15].wrapping_add(2) | 1;
            }
            cpu.branch_exchange(target);
        }
        _ => unreachable!(),
    }
    Ok(())
}

fn exec_misc(cpu: &mut Cpu, env: &mut impl Env, instr: u16) -> Result<(), Trap> {
    if (instr & 0xff00) == 0xb000 {
        let imm = u32::from(instr & 0x7f) << 2;
        let sp = cpu.reg(13);
        let new_sp = if instr & 0x80 != 0 {
            sp.wrapping_sub(imm)
        } else {
            sp.wrapping_add(imm)
        };
        cpu.set_reg(13, new_sp);
        return Ok(());
    }
    // SXTH / SXTB / UXTH / UXTB
    if (instr & 0xff00) == 0xb200 {
        let op = (instr >> 6) & 3;
        let rm = ((instr >> 3) & 7) as usize;
        let rd = (instr & 7) as usize;
        let v = cpu.reg(rm);
        let res = match op {
            0 => (v as i16) as i32 as u32,
            1 => (v as i8) as i32 as u32,
            2 => v & 0xffff,
            3 => v & 0xff,
            _ => unreachable!(),
        };
        cpu.set_reg(rd, res);
        return Ok(());
    }
    // REV / REV16 / REVSH
    if (instr & 0xff00) == 0xba00 {
        let op = (instr >> 6) & 3;
        let rm = ((instr >> 3) & 7) as usize;
        let rd = (instr & 7) as usize;
        let v = cpu.reg(rm);
        let res = match op {
            0 => v.swap_bytes(),
            1 => {
                let lo = (v as u16).swap_bytes();
                let hi = ((v >> 16) as u16).swap_bytes();
                u32::from(lo) | (u32::from(hi) << 16)
            }
            3 => (v as u16).swap_bytes() as i16 as i32 as u32,
            _ => return Err(Trap::Unimplemented(format!("Thumb rev {instr:#06x}"))),
        };
        cpu.set_reg(rd, res);
        return Ok(());
    }
    // PUSH / POP
    if (instr & 0xf600) == 0xb400 {
        let pop = (instr >> 11) & 1 != 0;
        let pc_lr = (instr >> 8) & 1 != 0;
        let list = instr & 0xff;
        if pop {
            let mut sp = cpu.reg(13);
            let mut loaded = [0u32; 8];
            for (i, slot) in loaded.iter_mut().enumerate() {
                if list & (1 << i) != 0 {
                    match cpu.read_mem(env, sp, Width::B4, false) {
                        Ok(v) => *slot = v,
                        Err(f) => {
                            cpu.data_abort(f);
                            return Ok(());
                        }
                    }
                    sp = sp.wrapping_add(4);
                }
            }
            let pc_val = if pc_lr {
                match cpu.read_mem(env, sp, Width::B4, false) {
                    Ok(v) => {
                        sp = sp.wrapping_add(4);
                        Some(v)
                    }
                    Err(f) => {
                        cpu.data_abort(f);
                        return Ok(());
                    }
                }
            } else {
                None
            };
            for (i, &val) in loaded.iter().enumerate() {
                if list & (1 << i) != 0 {
                    cpu.set_reg(i, val);
                }
            }
            cpu.set_reg(13, sp);
            if let Some(v) = pc_val {
                cpu.branch_exchange(v);
            }
        } else {
            let count = list.count_ones() + u32::from(pc_lr);
            let new_sp = cpu.reg(13).wrapping_sub(count * 4);
            let mut addr = new_sp;
            for i in 0..8 {
                if list & (1 << i) != 0 {
                    if let Err(f) = cpu.write_mem(env, addr, Width::B4, cpu.reg(i), false) {
                        cpu.data_abort(f);
                        return Ok(());
                    }
                    addr = addr.wrapping_add(4);
                }
            }
            if pc_lr && let Err(f) = cpu.write_mem(env, addr, Width::B4, cpu.reg(14), false) {
                cpu.data_abort(f);
                return Ok(());
            }
            cpu.set_reg(13, new_sp);
        }
        return Ok(());
    }
    // SETEND
    if (instr & 0xfff7) == 0xb650 {
        if instr & 8 != 0 {
            cpu.cpsr |= CPSR_E;
        } else {
            cpu.cpsr &= !CPSR_E;
        }
        return Ok(());
    }
    // CPSIE / CPSID
    if (instr & 0xffe0) == 0xb660 {
        if cpu.privileged() {
            let disable = (instr >> 4) & 1 != 0;
            let bits = u32::from(instr & 7) << 6;
            if disable {
                cpu.cpsr |= bits;
            } else {
                cpu.cpsr &= !bits;
            }
        }
        return Ok(());
    }
    // BKPT
    if (instr & 0xff00) == 0xbe00 {
        cpu.take_exception(Exception::PrefetchAbort);
        return Ok(());
    }
    Err(Trap::Unimplemented(format!("Thumb misc {instr:#06x}")))
}
