//! Packed-integer instructions with both MMX and SSE forms. An MMX form
//! works on the low 8 bytes.

use femu_bus::Width;
use iced_x86::{Instruction, Mnemonic, OpKind};

use crate::cpu::{Cpu, Env, Exec, unimplemented};
use crate::simd;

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

    /// Runs `instr` if it belongs to this module's extensions.
    pub(super) fn execute_vector(&mut self, env: &mut impl Env, instr: &Instruction) -> Exec {
        use Mnemonic as M;
        match instr.mnemonic() {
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
