//! AVX and AVX2 moves, permutes and integer operations. Both 128-bit lanes go
//! through the same [`simd`] helpers as SSE.
//!
//! AES-NI and PCLMULQDQ in VEX form are in [`super::vector`].

use femu_bus::Width;
use iced_x86::{EncodingKind, Instruction, Mnemonic, OpKind};

use crate::alu::{AF, CF, OF, PF, SF, ZF};
use crate::cpu::{Cpu, Env, Exec, unimplemented};
use crate::simd;

impl Cpu {
    fn ensure_vex(instr: &Instruction) -> Exec {
        if instr.encoding() != EncodingKind::VEX {
            return unimplemented(format!(
                "{:?} with {:?} encoding",
                instr.mnemonic(),
                instr.encoding()
            ));
        }
        Ok(())
    }

    fn is_ymm_op(instr: &Instruction, op: u32) -> bool {
        match instr.op_kind(op) {
            OpKind::Register => instr.op_register(op).is_ymm(),
            OpKind::Memory => instr.memory_size().size() == 32,
            _ => false,
        }
    }

    fn read_ymm(&self, env: &mut impl Env, instr: &Instruction, op: u32) -> Exec<(u128, u128)> {
        match instr.op_kind(op) {
            OpKind::Register => {
                let r = instr.op_register(op);
                let idx = r.number();
                if (!r.is_xmm() && !r.is_ymm()) || idx >= 16 {
                    return unimplemented(format!("vector register {r:?}"));
                }
                let hi = if r.is_ymm() { self.ymm_hi[idx] } else { 0 };
                Ok((self.xmm[idx], hi))
            }
            OpKind::Memory => {
                let (segment, offset) = self.effective_address(instr)?;
                let read128 = |off: u64, env: &mut _| -> Exec<u128> {
                    let lo = self.read_linear(env, self.linear(segment, off), Width::B8)?;
                    let hi = self.read_linear(
                        env,
                        self.linear(segment, off.wrapping_add(8)),
                        Width::B8,
                    )?;
                    Ok(u128::from(lo) | (u128::from(hi) << 64))
                };
                let lo = read128(offset, env)?;
                let hi = if instr.memory_size().size() == 32 {
                    read128(offset.wrapping_add(16), env)?
                } else {
                    0
                };
                Ok((lo, hi))
            }
            kind => unimplemented(format!("ymm read of operand kind {kind:?}")),
        }
    }

    fn write_ymm(
        &mut self,
        env: &mut impl Env,
        instr: &Instruction,
        op: u32,
        (lo, hi): (u128, u128),
    ) -> Exec {
        match instr.op_kind(op) {
            OpKind::Register => {
                let r = instr.op_register(op);
                let idx = r.number();
                if (!r.is_xmm() && !r.is_ymm()) || idx >= 16 {
                    return unimplemented(format!("vector register {r:?}"));
                }
                self.xmm[idx] = lo;
                self.ymm_hi[idx] = if r.is_ymm() { hi } else { 0 };
                Ok(())
            }
            OpKind::Memory => {
                let (segment, offset) = self.effective_address(instr)?;
                let write128 = |off: u64, val: u128, env: &mut _| -> Exec {
                    self.write_linear(env, self.linear(segment, off), Width::B8, val as u64)?;
                    self.write_linear(
                        env,
                        self.linear(segment, off.wrapping_add(8)),
                        Width::B8,
                        (val >> 64) as u64,
                    )
                };
                write128(offset, lo, env)?;
                if instr.memory_size().size() == 32 {
                    write128(offset.wrapping_add(16), hi, env)?;
                }
                Ok(())
            }
            kind => unimplemented(format!("ymm write of operand kind {kind:?}")),
        }
    }

    /// Runs `instr` if it is one of the VEX instructions of this module.
    pub(super) fn execute_avx(&mut self, env: &mut impl Env, instr: &Instruction) -> Exec {
        use Mnemonic as M;
        match instr.mnemonic() {
            // State management and moves (VEX only; reject EVEX cleanly)
            M::Vzeroupper => {
                Self::ensure_vex(instr)?;
                self.ymm_hi = [0; 16];
            }
            M::Vzeroall => {
                Self::ensure_vex(instr)?;
                self.xmm = [0; 16];
                self.ymm_hi = [0; 16];
            }
            M::Vmovdqu
            | M::Vmovdqa
            | M::Vmovups
            | M::Vmovupd
            | M::Vmovaps
            | M::Vmovapd
            | M::Vmovntdq
            | M::Vmovntdqa => {
                Self::ensure_vex(instr)?;
                let val = self.read_ymm(env, instr, 1)?;
                self.write_ymm(env, instr, 0, val)?;
            }
            M::Vmovd | M::Vmovq => {
                Self::ensure_vex(instr)?;
                if instr.op_kind(0) == OpKind::Register && instr.op_register(0).is_xmm() {
                    let val =
                        if instr.op_kind(1) == OpKind::Register && instr.op_register(1).is_xmm() {
                            self.xmm[instr.op_register(1).number()] as u64
                        } else {
                            self.read(env, instr, 1)?
                        };
                    let masked = if instr.mnemonic() == M::Vmovd {
                        val & 0xffff_ffff
                    } else {
                        val
                    };
                    let idx = instr.op_register(0).number();
                    self.xmm[idx] = u128::from(masked);
                    self.ymm_hi[idx] = 0;
                } else {
                    let src = self.xmm[instr.op_register(1).number()] as u64;
                    let masked = if instr.mnemonic() == M::Vmovd {
                        src & 0xffff_ffff
                    } else {
                        src
                    };
                    self.write(env, instr, 0, masked)?;
                }
            }
            M::Vpbroadcastb
            | M::Vpbroadcastw
            | M::Vpbroadcastd
            | M::Vpbroadcastq
            | M::Vbroadcastss
            | M::Vbroadcastsd => {
                Self::ensure_vex(instr)?;
                let raw = if instr.op_kind(1) == OpKind::Register && instr.op_register(1).is_xmm() {
                    self.xmm[instr.op_register(1).number()] as u64
                } else {
                    self.read(env, instr, 1)?
                };
                let lane = match instr.mnemonic() {
                    M::Vpbroadcastb => u128::from_le_bytes([raw as u8; 16]),
                    M::Vpbroadcastw => {
                        let w = (raw as u16).to_le_bytes();
                        let mut b = [0u8; 16];
                        for i in (0..16).step_by(2) {
                            b[i..i + 2].copy_from_slice(&w);
                        }
                        u128::from_le_bytes(b)
                    }
                    M::Vpbroadcastd | M::Vbroadcastss => {
                        let d = u128::from(raw as u32);
                        d | (d << 32) | (d << 64) | (d << 96)
                    }
                    M::Vpbroadcastq | M::Vbroadcastsd => u128::from(raw) | (u128::from(raw) << 64),
                    _ => unreachable!(),
                };
                self.write_ymm(env, instr, 0, (lane, lane))?;
            }
            M::Vbroadcasti128 | M::Vbroadcastf128 => {
                Self::ensure_vex(instr)?;
                let v = self.read_xmm(env, instr, 1)?;
                self.write_ymm(env, instr, 0, (v, v))?;
            }
            M::Vinserti128 | M::Vinsertf128 => {
                Self::ensure_vex(instr)?;
                let (mut lo, mut hi) = self.read_ymm(env, instr, 1)?;
                let src = self.read_xmm(env, instr, 2)?;
                if instr.immediate8() & 1 == 0 {
                    lo = src;
                } else {
                    hi = src;
                }
                self.write_ymm(env, instr, 0, (lo, hi))?;
            }
            M::Vextracti128 | M::Vextractf128 => {
                Self::ensure_vex(instr)?;
                let (lo, hi) = self.read_ymm(env, instr, 1)?;
                let v = if instr.immediate8() & 1 == 0 { lo } else { hi };
                self.write_ymm(env, instr, 0, (v, 0))?;
            }
            M::Vperm2i128 | M::Vperm2f128 => {
                Self::ensure_vex(instr)?;
                let (a_lo, a_hi) = self.read_ymm(env, instr, 1)?;
                let (b_lo, b_hi) = self.read_ymm(env, instr, 2)?;
                let imm = instr.immediate8();
                let pick = |sel: u8| -> u128 {
                    if sel & 0x08 != 0 {
                        0
                    } else {
                        match sel & 3 {
                            0 => a_lo,
                            1 => a_hi,
                            2 => b_lo,
                            _ => b_hi,
                        }
                    }
                };
                self.write_ymm(env, instr, 0, (pick(imm & 0xf), pick(imm >> 4)))?;
            }
            M::Vpermq | M::Vpermpd => {
                Self::ensure_vex(instr)?;
                let (lo, hi) = self.read_ymm(env, instr, 1)?;
                let imm = instr.immediate8();
                let q = [lo as u64, (lo >> 64) as u64, hi as u64, (hi >> 64) as u64];
                let r_lo = u128::from(q[(imm & 3) as usize])
                    | (u128::from(q[((imm >> 2) & 3) as usize]) << 64);
                let r_hi = u128::from(q[((imm >> 4) & 3) as usize])
                    | (u128::from(q[((imm >> 6) & 3) as usize]) << 64);
                self.write_ymm(env, instr, 0, (r_lo, r_hi))?;
            }
            M::Vpermd | M::Vpermps => {
                Self::ensure_vex(instr)?;
                let (idx_lo, idx_hi) = self.read_ymm(env, instr, 1)?;
                let (src_lo, src_hi) = self.read_ymm(env, instr, 2)?;
                let src: [u32; 8] = [
                    src_lo as u32,
                    (src_lo >> 32) as u32,
                    (src_lo >> 64) as u32,
                    (src_lo >> 96) as u32,
                    src_hi as u32,
                    (src_hi >> 32) as u32,
                    (src_hi >> 64) as u32,
                    (src_hi >> 96) as u32,
                ];
                let map_lane = |idx_v: u128| -> u128 {
                    let mut out = 0u128;
                    for i in 0..4 {
                        let sel = ((idx_v >> (i * 32)) & 7) as usize;
                        out |= u128::from(src[sel]) << (i * 32);
                    }
                    out
                };
                self.write_ymm(env, instr, 0, (map_lane(idx_lo), map_lane(idx_hi)))?;
            }
            // AVX / AVX2 bitwise & integer ALU (128-bit and 256-bit)
            M::Vpxor
            | M::Vxorps
            | M::Vxorpd
            | M::Vpor
            | M::Vorps
            | M::Vorpd
            | M::Vpand
            | M::Vandps
            | M::Vandpd
            | M::Vpandn
            | M::Vandnps
            | M::Vandnpd
            | M::Vpaddb
            | M::Vpaddw
            | M::Vpaddd
            | M::Vpaddq
            | M::Vpsubb
            | M::Vpsubw
            | M::Vpsubd
            | M::Vpsubq
            | M::Vpmuludq
            | M::Vpmulld
            | M::Vpshufb
            | M::Vpunpcklbw
            | M::Vpunpckhbw
            | M::Vpunpcklwd
            | M::Vpunpckhwd
            | M::Vpunpckldq
            | M::Vpunpckhdq
            | M::Vpunpcklqdq
            | M::Vpunpckhqdq
            | M::Vpcmpeqb
            | M::Vpcmpeqw
            | M::Vpcmpeqd
            | M::Vpcmpeqq
            | M::Vpcmpgtb
            | M::Vpcmpgtw
            | M::Vpcmpgtd => {
                Self::ensure_vex(instr)?;
                let (a_lo, a_hi) = self.read_ymm(env, instr, 1)?;
                let (b_lo, b_hi) = self.read_ymm(env, instr, 2)?;
                let apply = |a: u128, b: u128| match instr.mnemonic() {
                    M::Vpxor | M::Vxorps | M::Vxorpd => a ^ b,
                    M::Vpor | M::Vorps | M::Vorpd => a | b,
                    M::Vpand | M::Vandps | M::Vandpd => a & b,
                    M::Vpandn | M::Vandnps | M::Vandnpd => !a & b,
                    M::Vpaddb => simd::padd_b(a, b),
                    M::Vpaddw => simd::padd_w(a, b),
                    M::Vpaddd => simd::padd_d(a, b),
                    M::Vpaddq => simd::padd_q(a, b),
                    M::Vpsubb => simd::psub_b(a, b),
                    M::Vpsubw => simd::psub_w(a, b),
                    M::Vpsubd => simd::psub_d(a, b),
                    M::Vpsubq => simd::psub_q(a, b),
                    M::Vpmuludq => simd::pmuludq(a, b),
                    M::Vpmulld => simd::pmulld(a, b),
                    M::Vpshufb => simd::pshufb(a, b, 16),
                    M::Vpunpcklbw => simd::punpck(a, b, 1, 16, false),
                    M::Vpunpckhbw => simd::punpck(a, b, 1, 16, true),
                    M::Vpunpcklwd => simd::punpck(a, b, 2, 16, false),
                    M::Vpunpckhwd => simd::punpck(a, b, 2, 16, true),
                    M::Vpunpckldq => simd::punpck(a, b, 4, 16, false),
                    M::Vpunpckhdq => simd::punpck(a, b, 4, 16, true),
                    M::Vpunpcklqdq => simd::punpck(a, b, 8, 16, false),
                    M::Vpunpckhqdq => simd::punpck(a, b, 8, 16, true),
                    M::Vpcmpeqb => simd::packed_cmp_128(a, b, 1, false),
                    M::Vpcmpeqw => simd::packed_cmp_128(a, b, 2, false),
                    M::Vpcmpeqd => simd::packed_cmp_128(a, b, 4, false),
                    M::Vpcmpeqq => simd::packed_cmp_128(a, b, 8, false),
                    M::Vpcmpgtb => simd::packed_cmp_128(a, b, 1, true),
                    M::Vpcmpgtw => simd::packed_cmp_128(a, b, 2, true),
                    M::Vpcmpgtd => simd::packed_cmp_128(a, b, 4, true),
                    _ => unreachable!(),
                };
                self.write_ymm(env, instr, 0, (apply(a_lo, b_lo), apply(a_hi, b_hi)))?;
            }
            M::Vpshufd => {
                Self::ensure_vex(instr)?;
                let (a_lo, a_hi) = self.read_ymm(env, instr, 1)?;
                let imm = instr.immediate8();
                self.write_ymm(
                    env,
                    instr,
                    0,
                    (simd::pshufd(a_lo, imm), simd::pshufd(a_hi, imm)),
                )?;
            }
            M::Vpalignr => {
                Self::ensure_vex(instr)?;
                let (a_lo, a_hi) = self.read_ymm(env, instr, 1)?;
                let (b_lo, b_hi) = self.read_ymm(env, instr, 2)?;
                let imm = instr.immediate8();
                self.write_ymm(
                    env,
                    instr,
                    0,
                    (
                        simd::palignr(a_lo, b_lo, imm),
                        simd::palignr(a_hi, b_hi, imm),
                    ),
                )?;
            }
            M::Vpsllw
            | M::Vpsrlw
            | M::Vpsraw
            | M::Vpslld
            | M::Vpsrld
            | M::Vpsrad
            | M::Vpsllq
            | M::Vpsrlq => {
                Self::ensure_vex(instr)?;
                let (a_lo, a_hi) = self.read_ymm(env, instr, 1)?;
                let count = match instr.op_kind(2) {
                    OpKind::Immediate8 => u64::from(instr.immediate8()),
                    _ => self.read_xmm(env, instr, 2)? as u64,
                };
                let shift = |v: u128| match instr.mnemonic() {
                    M::Vpsllw => simd::pshift_w(v, count, 0),
                    M::Vpsrlw => simd::pshift_w(v, count, 1),
                    M::Vpsraw => simd::pshift_w(v, count, 2),
                    M::Vpslld => simd::pshift_d(v, count, 0),
                    M::Vpsrld => simd::pshift_d(v, count, 1),
                    M::Vpsrad => simd::pshift_d(v, count, 2),
                    M::Vpsllq => simd::pshift_q(v, count, true),
                    M::Vpsrlq => simd::pshift_q(v, count, false),
                    _ => unreachable!(),
                };
                self.write_ymm(env, instr, 0, (shift(a_lo), shift(a_hi)))?;
            }
            M::Vpslldq | M::Vpsrldq => {
                Self::ensure_vex(instr)?;
                let (a_lo, a_hi) = self.read_ymm(env, instr, 1)?;
                let imm = instr.immediate8();
                let left = instr.mnemonic() == M::Vpslldq;
                self.write_ymm(
                    env,
                    instr,
                    0,
                    (
                        simd::pshift_dq(a_lo, imm, left),
                        simd::pshift_dq(a_hi, imm, left),
                    ),
                )?;
            }
            M::Vpmovmskb => {
                Self::ensure_vex(instr)?;
                let (lo, hi) = self.read_ymm(env, instr, 1)?;
                let mut mask = simd::pmovmskb(lo);
                if Self::is_ymm_op(instr, 1) {
                    mask |= simd::pmovmskb(hi) << 16;
                }
                self.write(env, instr, 0, u64::from(mask))?;
            }
            M::Vptest => {
                Self::ensure_vex(instr)?;
                let (a_lo, a_hi) = self.read_ymm(env, instr, 0)?;
                let (b_lo, b_hi) = self.read_ymm(env, instr, 1)?;
                let is_256 = Self::is_ymm_op(instr, 0);
                let zf = (a_lo & b_lo) == 0 && (!is_256 || (a_hi & b_hi) == 0);
                let cf = (!a_lo & b_lo) == 0 && (!is_256 || (!a_hi & b_hi) == 0);
                self.flags &= !(OF | SF | AF | PF | ZF | CF);
                self.set_flag(ZF, zf);
                self.set_flag(CF, cf);
            }
            _ => return unimplemented("no semantics"),
        }
        Ok(())
    }
}
