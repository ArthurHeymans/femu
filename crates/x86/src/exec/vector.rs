//! AES-NI and PCLMULQDQ, and the MMX forms of PSHUFB and PUNPCK.
//!
//! The legacy forms write their first operand. The VEX forms exist here only
//! at 128 bits; they zero the upper half of the YMM register.

use femu_bus::Width;
use iced_x86::{EncodingKind, Instruction, Mnemonic, OpKind};

use crate::cpu::{Cpu, Env, Exec, unimplemented};
use crate::{crypto, simd};

/// The register a two-operand MMX or SSE packed-integer instruction writes.
#[derive(Clone, Copy)]
enum Packed {
    Mm(usize),
    Xmm(usize),
}

impl Packed {
    /// Operand width in bytes.
    fn bytes(self) -> usize {
        match self {
            Self::Mm(_) => 8,
            Self::Xmm(_) => 16,
        }
    }
}

impl Cpu {
    /// The destination and both operands of an MMX or SSE `op0, op1`
    /// instruction. MMX values occupy the low 64 bits.
    fn packed(&mut self, env: &mut impl Env, instr: &Instruction) -> Exec<(Packed, u128, u128)> {
        let reg = instr.op_register(0);
        let n = reg.number();
        if reg.is_mm() {
            let src = self.read(env, instr, 1)?;
            Ok((Packed::Mm(n), u128::from(self.mm[n]), u128::from(src)))
        } else {
            let src = self.read_vector(env, instr, 1)?;
            Ok((Packed::Xmm(n), self.xmm[n], src))
        }
    }

    fn set_packed(&mut self, dst: Packed, value: u128) {
        match dst {
            Packed::Mm(n) => self.mm[n] = value as u64,
            Packed::Xmm(n) => self.xmm[n] = value,
        }
    }

    /// An XMM register, or as many bytes of memory as the operand has,
    /// zero-extended.
    fn read_vector(&mut self, env: &mut impl Env, instr: &Instruction, op: u32) -> Exec<u128> {
        if instr.op_kind(op) != OpKind::Memory {
            return self.read_xmm(env, instr, op);
        }
        let (segment, offset) = self.effective_address(instr)?;
        let size = instr.memory_size().size() as u64;
        let mut value = 0u128;
        let mut at = 0;
        while at < size {
            let width = match size - at {
                8.. => Width::B8,
                4.. => Width::B4,
                2.. => Width::B2,
                _ => Width::B1,
            };
            let part =
                self.read_linear(env, self.linear(segment, offset.wrapping_add(at)), width)?;
            value |= u128::from(part) << (8 * at);
            at += width.bytes();
        }
        Ok(value)
    }

    /// Rejects the 256-bit VEX forms, which belong to AVX2 and VAES.
    fn vex128(instr: &Instruction) -> Exec {
        let ymm = (0..instr.op_count()).any(|op| match instr.op_kind(op) {
            OpKind::Register => instr.op_register(op).is_ymm(),
            OpKind::Memory => instr.memory_size().size() == 32,
            _ => false,
        });
        if ymm {
            return unimplemented(format!("{:?} on YMM registers", instr.mnemonic()));
        }
        Ok(())
    }

    /// The two sources of `dst, src` (legacy) or `dst, src1, src2` (VEX).
    fn sources(&mut self, env: &mut impl Env, instr: &Instruction) -> Exec<(u128, u128)> {
        if instr.encoding() == EncodingKind::VEX {
            Self::vex128(instr)?;
            Ok((
                self.read_vector(env, instr, 1)?,
                self.read_vector(env, instr, 2)?,
            ))
        } else {
            Ok((
                self.read_vector(env, instr, 0)?,
                self.read_vector(env, instr, 1)?,
            ))
        }
    }

    /// Writes the destination XMM register; a VEX form clears bits 255:128.
    fn set_result(&mut self, instr: &Instruction, value: u128) {
        let n = instr.op_register(0).number();
        self.xmm[n] = value;
        if instr.encoding() == EncodingKind::VEX {
            self.ymm_hi[n] = 0;
        }
    }

    /// Runs `instr` if it belongs to this module's extensions.
    pub(super) fn execute_vector(&mut self, env: &mut impl Env, instr: &Instruction) -> Exec {
        use Mnemonic as M;
        let imm = instr.immediate8();
        match instr.mnemonic() {
            // AES-NI and PCLMULQDQ.
            M::Aesenc | M::Vaesenc => self.binary(env, instr, crypto::aesenc)?,
            M::Aesenclast | M::Vaesenclast => self.binary(env, instr, crypto::aesenclast)?,
            M::Aesdec | M::Vaesdec => self.binary(env, instr, crypto::aesdec)?,
            M::Aesdeclast | M::Vaesdeclast => self.binary(env, instr, crypto::aesdeclast)?,
            M::Aesimc | M::Vaesimc => self.unary(env, instr, crypto::aesimc)?,
            M::Aeskeygenassist | M::Vaeskeygenassist => {
                self.unary(env, instr, |v| crypto::aeskeygenassist(v, imm))?;
            }
            M::Pclmulqdq | M::Vpclmulqdq => {
                self.binary(env, instr, |a, b| crypto::pclmulqdq(a, b, imm))?;
            }

            M::Pshufb => {
                let (dst, a, b) = self.packed(env, instr)?;
                self.set_packed(dst, simd::pshufb_n(a, b, dst.bytes()));
            }
            // MMX and SSE2.
            M::Punpcklbw
            | M::Punpcklwd
            | M::Punpckldq
            | M::Punpcklqdq
            | M::Punpckhbw
            | M::Punpckhwd
            | M::Punpckhdq
            | M::Punpckhqdq => {
                let mnemonic = instr.mnemonic();
                let high = matches!(
                    mnemonic,
                    M::Punpckhbw | M::Punpckhwd | M::Punpckhdq | M::Punpckhqdq
                );
                let (dst, a, b) = self.packed(env, instr)?;
                self.set_packed(
                    dst,
                    simd::punpck(a, b, lane_size(mnemonic), dst.bytes(), high),
                );
            }

            _ => return unimplemented("no semantics"),
        }
        Ok(())
    }

    /// `dst = f(src1, src2)` for a two-source SSE instruction.
    fn binary(
        &mut self,
        env: &mut impl Env,
        instr: &Instruction,
        f: impl Fn(u128, u128) -> u128,
    ) -> Exec {
        let (a, b) = self.sources(env, instr)?;
        self.set_result(instr, f(a, b));
        Ok(())
    }

    /// `dst = f(src)` for a one-source SSE instruction.
    fn unary(&mut self, env: &mut impl Env, instr: &Instruction, f: impl Fn(u128) -> u128) -> Exec {
        if instr.encoding() == EncodingKind::VEX {
            Self::vex128(instr)?;
        }
        let src = self.read_vector(env, instr, 1)?;
        self.set_result(instr, f(src));
        Ok(())
    }
}

/// Lane size in bytes from the mnemonic's B/W/D/Q suffix.
fn lane_size(mnemonic: Mnemonic) -> usize {
    use Mnemonic as M;
    match mnemonic {
        M::Punpcklbw | M::Punpckhbw => 1,
        M::Punpcklwd | M::Punpckhwd => 2,
        M::Punpckldq | M::Punpckhdq => 4,
        _ => 8,
    }
}
