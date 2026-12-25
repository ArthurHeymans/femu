//! ARMv7-A VFPv3/VFPv4-D16 floating-point unit (CP10/CP11).
//!
//! Models 32 double-precision registers (`D0..D31`, with `S0..S31` aliasing
//! `D0..D15`), `FPSCR`, `FPEXC`, `FPSID`, and `MVFR0`/`MVFR1`. Honors
//! `CPACR` CP10/CP11 access controls and `FPEXC.EN` so Linux's lazy VFP
//! context switching works as on real Cortex-A7 silicon.

use femu_bus::Width;

use crate::Env;
use crate::cpu::{CPSR_C, CPSR_N, CPSR_V, CPSR_Z, Cpu, Exception, Stop};

/// Cortex-A7 VFPv4 FPSID (ARM implementer 0x41, VFPv3/v4 subarch 3, part 0x7, rev 5).
const FPSID_CORTEX_A7: u32 = 0x4102_3075;
/// MVFR0: VFPv4-D16 (SP+DP, divide, sqrt, rounding modes, 16 D-regs).
const MVFR0_VFP_D16: u32 = 0x1011_0221;
/// MVFR1: FMA, HPFP, D_NaN, FtZ (no Advanced SIMD / NEON).
const MVFR1_VFP_D16: u32 = 0x1100_0011;

const FPEXC_EN: u32 = 1 << 30;

/// VFP register bank and control registers.
#[derive(Clone, Default)]
pub struct Vfp {
    pub d: [u64; 32],
    pub fpscr: u32,
    pub fpexc: u32,
}

impl Vfp {
    #[inline]
    pub fn s(&self, idx: usize) -> u32 {
        let d = self.d[idx >> 1];
        if idx & 1 == 0 {
            d as u32
        } else {
            (d >> 32) as u32
        }
    }

    #[inline]
    pub fn set_s(&mut self, idx: usize, val: u32) {
        let slot = &mut self.d[idx >> 1];
        if idx & 1 == 0 {
            *slot = (*slot & 0xffff_ffff_0000_0000) | u64::from(val);
        } else {
            *slot = (*slot & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
        }
    }

    #[inline]
    pub fn f32(&self, idx: usize) -> f32 {
        f32::from_bits(self.s(idx))
    }

    #[inline]
    pub fn set_f32(&mut self, idx: usize, val: f32) {
        self.set_s(idx, val.to_bits());
    }

    #[inline]
    pub fn f64(&self, idx: usize) -> f64 {
        f64::from_bits(self.d[idx])
    }

    #[inline]
    pub fn set_f64(&mut self, idx: usize, val: f64) {
        self.d[idx] = val.to_bits();
    }

    fn set_cmp_flags(&mut self, ord: Option<std::cmp::Ordering>) {
        // ARM VFP NZCV: LT=N, EQ=Z|C, GT=C, Unordered=C|V
        let flags = match ord {
            Some(std::cmp::Ordering::Less) => CPSR_N,
            Some(std::cmp::Ordering::Equal) => CPSR_Z | CPSR_C,
            Some(std::cmp::Ordering::Greater) => CPSR_C,
            None => CPSR_C | CPSR_V,
        };
        self.fpscr = (self.fpscr & !(CPSR_N | CPSR_Z | CPSR_C | CPSR_V)) | flags;
    }
}

/// Checks CPACR CP10/CP11 access permission for the current privilege level.
fn cpacr_allows_vfp(cpu: &Cpu) -> bool {
    let cp10 = (cpu.cp15.cpacr >> 20) & 3;
    let cp11 = (cpu.cp15.cpacr >> 22) & 3;
    let access = cp10.min(cp11);
    match access {
        0 => false,
        1 => cpu.privileged(),
        3 => true,
        _ => false,
    }
}

/// Decodes a VFP 8-bit modified immediate into f32 or f64.
fn vfp_expand_imm_f32(imm8: u32) -> f32 {
    let sign = (imm8 >> 7) & 1;
    let exp_top = (imm8 >> 6) & 1;
    let exp_rest = (imm8 >> 4) & 3;
    let frac = imm8 & 0xf;
    let exp = if exp_top == 0 {
        0x80 | exp_rest
    } else {
        0x7c | exp_rest
    };
    let bits = (sign << 31) | (exp << 23) | (frac << 19);
    f32::from_bits(bits)
}

fn vfp_expand_imm_f64(imm8: u32) -> f64 {
    let sign = u64::from((imm8 >> 7) & 1);
    let exp_top = (imm8 >> 6) & 1;
    let exp_rest = u64::from((imm8 >> 4) & 3);
    let frac = u64::from(imm8 & 0xf);
    let exp = if exp_top == 0 {
        0x400 | exp_rest
    } else {
        0x3fc | exp_rest
    };
    let bits = (sign << 63) | (exp << 52) | (frac << 48);
    f64::from_bits(bits)
}

/// Executes a VFP (CP10/CP11) instruction from ARM or 32-bit Thumb-2.
pub(crate) fn exec(cpu: &mut Cpu, env: &mut impl Env, instr: u32) -> Result<(), Stop> {
    if !cpu.cp15.is_v7() || !cpacr_allows_vfp(cpu) {
        cpu.take_exception(Exception::Undef);
        return Ok(());
    }

    let cp = (instr >> 8) & 0xf; // 10 = SP / sysreg, 11 = DP
    let is_dp = cp == 11;
    let top = (instr >> 24) & 0xf;

    // 1. VMRS / VMSR (cp == 10, top == 0xe, bit 4 == 1, opc1 == 7)
    if top == 0xe && (instr & (1 << 4)) != 0 && cp == 10 && ((instr >> 21) & 7) == 7 {
        let is_read = (instr >> 20) & 1 != 0;
        let reg = (instr >> 16) & 0xf;
        let rt = ((instr >> 12) & 0xf) as usize;
        // FPSID(0), MVFR1(6), MVFR0(7), FPEXC(8) are privileged-only, and allowed even when FPEXC.EN==0.
        if reg != 1 {
            if !cpu.privileged() {
                cpu.take_exception(Exception::Undef);
                return Ok(());
            }
            if is_read {
                let val = match reg {
                    0 => FPSID_CORTEX_A7,
                    6 => MVFR1_VFP_D16,
                    7 => MVFR0_VFP_D16,
                    8 => cpu.vfp.fpexc,
                    _ => 0,
                };
                if rt != 15 {
                    cpu.set_reg(rt, val);
                }
            } else if reg == 8 {
                cpu.vfp.fpexc = cpu.reg(rt) & 0xc000_0000;
            }
            return Ok(());
        }
        // FPSCR (reg == 1) requires FPEXC.EN == 1.
        if (cpu.vfp.fpexc & FPEXC_EN) == 0 {
            cpu.take_exception(Exception::Undef);
            return Ok(());
        }
        if is_read {
            let val = cpu.vfp.fpscr;
            if rt == 15 {
                let flags = val & (CPSR_N | CPSR_Z | CPSR_C | CPSR_V);
                cpu.cpsr = (cpu.cpsr & !(CPSR_N | CPSR_Z | CPSR_C | CPSR_V)) | flags;
            } else {
                cpu.set_reg(rt, val);
            }
        } else {
            cpu.vfp.fpscr = cpu.reg(rt);
        }
        return Ok(());
    }

    // All remaining VFP instructions require FPEXC.EN == 1 (triggers Linux lazy VFP trap when 0).
    if (cpu.vfp.fpexc & FPEXC_EN) == 0 {
        cpu.take_exception(Exception::Undef);
        return Ok(());
    }

    // 2. 64-bit transfer: VMOV between two core regs and one D or two S regs (top == 0xc, bits[23:21] == 0b010)
    if (instr & 0x0fe0_0000) == 0x0c40_0000 {
        let to_arm = (instr >> 20) & 1 != 0;
        let rt2 = ((instr >> 16) & 0xf) as usize;
        let rt = ((instr >> 12) & 0xf) as usize;
        let m = ((instr >> 5) & 1) as usize;
        let vm = (instr & 0xf) as usize;
        if is_dp {
            let d = (m << 4) | vm;
            if to_arm {
                let v = cpu.vfp.d[d];
                cpu.set_reg(rt, v as u32);
                cpu.set_reg(rt2, (v >> 32) as u32);
            } else {
                let v = (u64::from(cpu.reg(rt2)) << 32) | u64::from(cpu.reg(rt));
                cpu.vfp.d[d] = v;
            }
        } else {
            let s = (vm << 1) | m;
            if to_arm {
                cpu.set_reg(rt, cpu.vfp.s(s));
                cpu.set_reg(rt2, cpu.vfp.s((s + 1) & 31));
            } else {
                cpu.vfp.set_s(s, cpu.reg(rt));
                cpu.vfp.set_s((s + 1) & 31, cpu.reg(rt2));
            }
        }
        return Ok(());
    }

    // 3. Load/store: VLDR, VSTR, VLDM, VSTM, VPUSH, VPOP (bits[27:25] == 0b110)
    if (instr & 0x0e00_0000) == 0x0c00_0000 {
        let p = (instr >> 24) & 1 != 0;
        let u = (instr >> 23) & 1 != 0;
        let d_bit = ((instr >> 22) & 1) as usize;
        let w = (instr >> 21) & 1 != 0;
        let l = (instr >> 20) & 1 != 0;
        let rn = ((instr >> 16) & 0xf) as usize;
        let vd = ((instr >> 12) & 0xf) as usize;
        let imm8 = instr & 0xff;
        let base = if rn == 15 {
            if cpu.is_thumb() {
                cpu.r[15].wrapping_add(4) & !3
            } else {
                cpu.r[15].wrapping_add(8)
            }
        } else {
            cpu.reg(rn)
        };

        if p && !w {
            // VLDR / VSTR
            let off = imm8 << 2;
            let addr = if u {
                base.wrapping_add(off)
            } else {
                base.wrapping_sub(off)
            };
            if is_dp {
                let reg = (d_bit << 4) | vd;
                if l {
                    let lo = cpu.read_mem(env, addr, Width::B4, false)?;
                    let hi = cpu.read_mem(env, addr.wrapping_add(4), Width::B4, false)?;
                    cpu.vfp.d[reg] = (u64::from(hi) << 32) | u64::from(lo);
                } else {
                    let v = cpu.vfp.d[reg];
                    cpu.write_mem(env, addr, Width::B4, v as u32, false)?;
                    cpu.write_mem(
                        env,
                        addr.wrapping_add(4),
                        Width::B4,
                        (v >> 32) as u32,
                        false,
                    )?;
                }
            } else {
                let reg = (vd << 1) | d_bit;
                if l {
                    let v = cpu.read_mem(env, addr, Width::B4, false)?;
                    cpu.vfp.set_s(reg, v);
                } else {
                    cpu.write_mem(env, addr, Width::B4, cpu.vfp.s(reg), false)?;
                }
            }
            return Ok(());
        }

        // VLDM / VSTM / VPUSH / VPOP
        let words = imm8 as usize;
        let bytes = (words as u32) * 4;
        let start = if u { base } else { base.wrapping_sub(bytes) };
        let mut addr = start;
        if is_dp {
            let first = (d_bit << 4) | vd;
            let count = words / 2;
            for i in 0..count {
                let r = (first + i) & 31;
                if l {
                    let lo = cpu.read_mem(env, addr, Width::B4, false)?;
                    let hi = cpu.read_mem(env, addr.wrapping_add(4), Width::B4, false)?;
                    cpu.vfp.d[r] = (u64::from(hi) << 32) | u64::from(lo);
                } else {
                    let v = cpu.vfp.d[r];
                    cpu.write_mem(env, addr, Width::B4, v as u32, false)?;
                    cpu.write_mem(
                        env,
                        addr.wrapping_add(4),
                        Width::B4,
                        (v >> 32) as u32,
                        false,
                    )?;
                }
                addr = addr.wrapping_add(8);
            }
        } else {
            let first = (vd << 1) | d_bit;
            for i in 0..words {
                let r = (first + i) & 31;
                if l {
                    let v = cpu.read_mem(env, addr, Width::B4, false)?;
                    cpu.vfp.set_s(r, v);
                } else {
                    cpu.write_mem(env, addr, Width::B4, cpu.vfp.s(r), false)?;
                }
                addr = addr.wrapping_add(4);
            }
        }
        if w {
            let new_base = if u {
                base.wrapping_add(bytes)
            } else {
                base.wrapping_sub(bytes)
            };
            cpu.set_reg(rn, new_base);
        }
        return Ok(());
    }

    // 4. 32-bit core <-> VFP transfer (top == 0xe, bit 4 == 1)
    if top == 0xe && (instr & (1 << 4)) != 0 {
        let opc1 = (instr >> 21) & 7;
        let to_arm = (instr >> 20) & 1 != 0;
        let vn = ((instr >> 16) & 0xf) as usize;
        let rt = ((instr >> 12) & 0xf) as usize;
        let n = ((instr >> 7) & 1) as usize;
        if !is_dp && opc1 == 0 {
            // VMOV Sn, Rt / VMOV Rt, Sn
            let s = (vn << 1) | n;
            if to_arm {
                cpu.set_reg(rt, cpu.vfp.s(s));
            } else {
                cpu.vfp.set_s(s, cpu.reg(rt));
            }
            return Ok(());
        }
        if is_dp && (opc1 == 0 || opc1 == 2) {
            // VMOV Dn[0/1], Rt / VMOV Rt, Dn[0/1]
            let d = (n << 4) | vn;
            let hi = opc1 == 2;
            if to_arm {
                let v = if hi {
                    (cpu.vfp.d[d] >> 32) as u32
                } else {
                    cpu.vfp.d[d] as u32
                };
                cpu.set_reg(rt, v);
            } else {
                let v = u64::from(cpu.reg(rt));
                if hi {
                    cpu.vfp.d[d] = (cpu.vfp.d[d] & 0x0000_0000_ffff_ffff) | (v << 32);
                } else {
                    cpu.vfp.d[d] = (cpu.vfp.d[d] & 0xffff_ffff_0000_0000) | v;
                }
            }
            return Ok(());
        }
        return Err(crate::unimplemented_trap!("VFP xfer {instr:#010x}").into());
    }

    // 5. VFP data-processing (top == 0xe, bit 4 == 0)
    if top == 0xe && (instr & (1 << 4)) == 0 {
        let opc1 = ((instr >> 20) & 0x0b) as u8; // bits 23, 21, 20 (bit 22 is D)
        let d_bit = ((instr >> 22) & 1) as usize;
        let vn = ((instr >> 16) & 0xf) as usize;
        let vd = ((instr >> 12) & 0xf) as usize;
        let n_bit = ((instr >> 7) & 1) as usize;
        let opc3 = ((instr >> 6) & 1) as u8;
        let m_bit = ((instr >> 5) & 1) as usize;
        let vm = (instr & 0xf) as usize;

        let rd = if is_dp {
            (d_bit << 4) | vd
        } else {
            (vd << 1) | d_bit
        };
        let rn = if is_dp {
            (n_bit << 4) | vn
        } else {
            (vn << 1) | n_bit
        };
        let rm = if is_dp {
            (m_bit << 4) | vm
        } else {
            (vm << 1) | m_bit
        };

        // Three-register arithmetic & FMA (opc1 != 0xb)
        match (opc1, opc3) {
            (0x0, 0) => {
                // VMLA
                if is_dp {
                    cpu.vfp
                        .set_f64(rd, cpu.vfp.f64(rd) + cpu.vfp.f64(rn) * cpu.vfp.f64(rm));
                } else {
                    cpu.vfp
                        .set_f32(rd, cpu.vfp.f32(rd) + cpu.vfp.f32(rn) * cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x0, 1) => {
                // VMLS
                if is_dp {
                    cpu.vfp
                        .set_f64(rd, cpu.vfp.f64(rd) - cpu.vfp.f64(rn) * cpu.vfp.f64(rm));
                } else {
                    cpu.vfp
                        .set_f32(rd, cpu.vfp.f32(rd) - cpu.vfp.f32(rn) * cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x1, 0) => {
                // VNMLS
                if is_dp {
                    cpu.vfp
                        .set_f64(rd, -cpu.vfp.f64(rd) + cpu.vfp.f64(rn) * cpu.vfp.f64(rm));
                } else {
                    cpu.vfp
                        .set_f32(rd, -cpu.vfp.f32(rd) + cpu.vfp.f32(rn) * cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x1, 1) => {
                // VNMLA
                if is_dp {
                    cpu.vfp
                        .set_f64(rd, -cpu.vfp.f64(rd) - cpu.vfp.f64(rn) * cpu.vfp.f64(rm));
                } else {
                    cpu.vfp
                        .set_f32(rd, -cpu.vfp.f32(rd) - cpu.vfp.f32(rn) * cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x2, 0) => {
                // VMUL
                if is_dp {
                    cpu.vfp.set_f64(rd, cpu.vfp.f64(rn) * cpu.vfp.f64(rm));
                } else {
                    cpu.vfp.set_f32(rd, cpu.vfp.f32(rn) * cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x2, 1) => {
                // VNMUL
                if is_dp {
                    cpu.vfp.set_f64(rd, -(cpu.vfp.f64(rn) * cpu.vfp.f64(rm)));
                } else {
                    cpu.vfp.set_f32(rd, -(cpu.vfp.f32(rn) * cpu.vfp.f32(rm)));
                }
                return Ok(());
            }
            (0x3, 0) => {
                // VADD
                if is_dp {
                    cpu.vfp.set_f64(rd, cpu.vfp.f64(rn) + cpu.vfp.f64(rm));
                } else {
                    cpu.vfp.set_f32(rd, cpu.vfp.f32(rn) + cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x3, 1) => {
                // VSUB
                if is_dp {
                    cpu.vfp.set_f64(rd, cpu.vfp.f64(rn) - cpu.vfp.f64(rm));
                } else {
                    cpu.vfp.set_f32(rd, cpu.vfp.f32(rn) - cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x8, 0) => {
                // VDIV
                if is_dp {
                    cpu.vfp.set_f64(rd, cpu.vfp.f64(rn) / cpu.vfp.f64(rm));
                } else {
                    cpu.vfp.set_f32(rd, cpu.vfp.f32(rn) / cpu.vfp.f32(rm));
                }
                return Ok(());
            }
            (0x9, 0) => {
                // VFNMS (op=0): (-rd) + (rn * rm)
                if is_dp {
                    cpu.vfp.set_f64(
                        rd,
                        cpu.vfp.f64(rn).mul_add(cpu.vfp.f64(rm), -cpu.vfp.f64(rd)),
                    );
                } else {
                    cpu.vfp.set_f32(
                        rd,
                        cpu.vfp.f32(rn).mul_add(cpu.vfp.f32(rm), -cpu.vfp.f32(rd)),
                    );
                }
                return Ok(());
            }
            (0x9, 1) => {
                // VFNMA (op=1): (-rd) + (-rn * rm)
                if is_dp {
                    cpu.vfp.set_f64(
                        rd,
                        (-cpu.vfp.f64(rn)).mul_add(cpu.vfp.f64(rm), -cpu.vfp.f64(rd)),
                    );
                } else {
                    cpu.vfp.set_f32(
                        rd,
                        (-cpu.vfp.f32(rn)).mul_add(cpu.vfp.f32(rm), -cpu.vfp.f32(rd)),
                    );
                }
                return Ok(());
            }
            (0xa, 0) => {
                // VFMA
                if is_dp {
                    cpu.vfp.set_f64(
                        rd,
                        cpu.vfp.f64(rn).mul_add(cpu.vfp.f64(rm), cpu.vfp.f64(rd)),
                    );
                } else {
                    cpu.vfp.set_f32(
                        rd,
                        cpu.vfp.f32(rn).mul_add(cpu.vfp.f32(rm), cpu.vfp.f32(rd)),
                    );
                }
                return Ok(());
            }
            (0xa, 1) => {
                // VFMS
                if is_dp {
                    cpu.vfp.set_f64(
                        rd,
                        (-cpu.vfp.f64(rn)).mul_add(cpu.vfp.f64(rm), cpu.vfp.f64(rd)),
                    );
                } else {
                    cpu.vfp.set_f32(
                        rd,
                        (-cpu.vfp.f32(rn)).mul_add(cpu.vfp.f32(rm), cpu.vfp.f32(rd)),
                    );
                }
                return Ok(());
            }
            (0xb, 0) => {
                // VMOV (immediate)
                let imm8 = ((instr >> 12) & 0xf0) | (instr & 0x0f);
                if is_dp {
                    cpu.vfp.set_f64(rd, vfp_expand_imm_f64(imm8));
                } else {
                    cpu.vfp.set_f32(rd, vfp_expand_imm_f32(imm8));
                }
                return Ok(());
            }
            (0xb, 1) => {
                // Other VFP data-processing (vn selects op, n_bit = opc3_hi)
                let op = (vn << 1) | n_bit;
                match op {
                    0x00 => {
                        // VMOV (register)
                        if is_dp {
                            cpu.vfp.d[rd] = cpu.vfp.d[rm];
                        } else {
                            cpu.vfp.set_s(rd, cpu.vfp.s(rm));
                        }
                        return Ok(());
                    }
                    0x01 => {
                        // VABS
                        if is_dp {
                            cpu.vfp.d[rd] = cpu.vfp.d[rm] & !(1u64 << 63);
                        } else {
                            cpu.vfp.set_s(rd, cpu.vfp.s(rm) & !(1u32 << 31));
                        }
                        return Ok(());
                    }
                    0x02 => {
                        // VNEG
                        if is_dp {
                            cpu.vfp.d[rd] = cpu.vfp.d[rm] ^ (1u64 << 63);
                        } else {
                            cpu.vfp.set_s(rd, cpu.vfp.s(rm) ^ (1u32 << 31));
                        }
                        return Ok(());
                    }
                    0x03 => {
                        // VSQRT
                        if is_dp {
                            cpu.vfp.set_f64(rd, cpu.vfp.f64(rm).sqrt());
                        } else {
                            cpu.vfp.set_f32(rd, cpu.vfp.f32(rm).sqrt());
                        }
                        return Ok(());
                    }
                    0x08 | 0x09 => {
                        // VCMP / VCMPE (register)
                        let ord = if is_dp {
                            cpu.vfp.f64(rd).partial_cmp(&cpu.vfp.f64(rm))
                        } else {
                            cpu.vfp.f32(rd).partial_cmp(&cpu.vfp.f32(rm))
                        };
                        cpu.vfp.set_cmp_flags(ord);
                        return Ok(());
                    }
                    0x0a | 0x0b => {
                        // VCMP / VCMPE (#0.0)
                        let ord = if is_dp {
                            cpu.vfp.f64(rd).partial_cmp(&0.0)
                        } else {
                            cpu.vfp.f32(rd).partial_cmp(&0.0)
                        };
                        cpu.vfp.set_cmp_flags(ord);
                        return Ok(());
                    }
                    0x0f => {
                        // VCVT between double and single precision
                        if is_dp {
                            // DP -> SP: dest is Sd = (vd << 1) | d_bit
                            let sd = (vd << 1) | d_bit;
                            cpu.vfp.set_f32(sd, cpu.vfp.f64(rm) as f32);
                        } else {
                            // SP -> DP: dest is Dd = (d_bit << 4) | vd
                            let dd = (d_bit << 4) | vd;
                            cpu.vfp.set_f64(dd, f64::from(cpu.vfp.f32(rm)));
                        }
                        return Ok(());
                    }
                    0x10 => {
                        // VCVT from unsigned 32-bit int (Sm) -> f32/f64
                        let sm = (vm << 1) | m_bit;
                        let u = cpu.vfp.s(sm);
                        if is_dp {
                            cpu.vfp.set_f64(rd, f64::from(u));
                        } else {
                            cpu.vfp.set_f32(rd, u as f32);
                        }
                        return Ok(());
                    }
                    0x11 => {
                        // VCVT from signed 32-bit int (Sm) -> f32/f64
                        let sm = (vm << 1) | m_bit;
                        let i = cpu.vfp.s(sm) as i32;
                        if is_dp {
                            cpu.vfp.set_f64(rd, f64::from(i));
                        } else {
                            cpu.vfp.set_f32(rd, i as f32);
                        }
                        return Ok(());
                    }
                    0x18 | 0x19 => {
                        // VCVT(R) f32/f64 -> unsigned 32-bit int (Sd)
                        let sd = (vd << 1) | d_bit;
                        let val = if is_dp {
                            let f = cpu.vfp.f64(rm);
                            if op == 0x19 {
                                f.trunc()
                            } else {
                                f.round_ties_even()
                            }
                        } else {
                            let f = f64::from(cpu.vfp.f32(rm));
                            if op == 0x19 {
                                f.trunc()
                            } else {
                                f.round_ties_even()
                            }
                        };
                        let u = if val.is_nan() || val <= 0.0 {
                            0u32
                        } else if val >= f64::from(u32::MAX) {
                            u32::MAX
                        } else {
                            val as u32
                        };
                        cpu.vfp.set_s(sd, u);
                        return Ok(());
                    }
                    0x1a | 0x1b => {
                        // VCVT(R) f32/f64 -> signed 32-bit int (Sd)
                        let sd = (vd << 1) | d_bit;
                        let val = if is_dp {
                            let f = cpu.vfp.f64(rm);
                            if op == 0x1b {
                                f.trunc()
                            } else {
                                f.round_ties_even()
                            }
                        } else {
                            let f = f64::from(cpu.vfp.f32(rm));
                            if op == 0x1b {
                                f.trunc()
                            } else {
                                f.round_ties_even()
                            }
                        };
                        let i = if val.is_nan() {
                            0i32
                        } else if val <= f64::from(i32::MIN) {
                            i32::MIN
                        } else if val >= f64::from(i32::MAX) {
                            i32::MAX
                        } else {
                            val as i32
                        };
                        cpu.vfp.set_s(sd, i as u32);
                        return Ok(());
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    Err(crate::unimplemented_trap!("VFP {instr:#010x}").into())
}
