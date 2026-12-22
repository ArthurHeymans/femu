//! Decoded instructions, kept with what decoding already settles about them.

use iced_x86::{
    ConditionCode, Decoder, DecoderOptions, EncodingKind, Instruction, Mnemonic, OpKind,
};

use crate::isa::FeatureSet;

/// What an instruction can change, which decides how it is run and undone.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Effect {
    /// Any processor state. Whether it is legal is checked when it runs.
    #[default]
    Any,
    /// General registers, the status and direction flags, IP and memory. It
    /// is legal in every mode, so running it needs no check.
    Integer,
}

impl Effect {
    fn of(instr: &Instruction, features: FeatureSet) -> Self {
        use Mnemonic as M;

        let near = !(instr.is_jmp_far()
            || instr.is_jmp_far_indirect()
            || instr.is_call_far()
            || instr.is_call_far_indirect());
        // MOV, PUSH and POP also name segment, control and debug registers.
        let general_registers = (0..instr.op_count())
            .all(|op| instr.op_kind(op) != OpKind::Register || instr.op_register(op).is_gpr());
        let integer = // Jcc, SETcc, CMOVcc, LOOPE and LOOPNE.
            instr.condition_code() != ConditionCode::None
            || matches!(
                instr.mnemonic(),
                M::Mov
                    | M::Movzx
                    | M::Movsx
                    | M::Movsxd
                    | M::Lea
                    | M::Xchg
                    | M::Push
                    | M::Pop
                    | M::Leave
                    | M::Add
                    | M::Adc
                    | M::Sub
                    | M::Sbb
                    | M::Cmp
                    | M::Test
                    | M::And
                    | M::Or
                    | M::Xor
                    | M::Not
                    | M::Neg
                    | M::Inc
                    | M::Dec
                    | M::Shl
                    | M::Sal
                    | M::Shr
                    | M::Sar
                    | M::Rol
                    | M::Ror
                    | M::Rcl
                    | M::Rcr
                    | M::Shld
                    | M::Shrd
                    | M::Mul
                    | M::Imul
                    | M::Div
                    | M::Idiv
                    | M::Cbw
                    | M::Cwde
                    | M::Cdqe
                    | M::Cwd
                    | M::Cdq
                    | M::Cqo
                    | M::Bt
                    | M::Bts
                    | M::Btr
                    | M::Btc
                    | M::Bsf
                    | M::Bsr
                    | M::Bswap
                    | M::Xadd
                    | M::Cmpxchg
                    | M::Jmp
                    | M::Call
                    | M::Ret
                    | M::Loop
                    | M::Loope
                    | M::Loopne
                    | M::Clc
                    | M::Stc
                    | M::Cmc
                    | M::Cld
                    | M::Std
                    | M::Nop
            );
        if integer
            && near
            && general_registers
            && instr.encoding() == EncodingKind::Legacy
            && features.supports_instruction(instr)
        {
            Self::Integer
        } else {
            Self::Any
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct Decoded {
    pub instr: Instruction,
    pub effect: Effect,
}

/// Direct-mapped decoded instruction cache. Verifies fetched bytes on every
/// hit so self-modifying code and relocated modules never execute stale decodes.
pub struct DecodeCache {
    entries: Vec<CacheEntry>,
    pub(crate) features: FeatureSet,
}

#[derive(Clone, Copy, Default)]
struct CacheEntry {
    paddr: u64,
    ip: u64,
    bitness: u32,
    len: u8,
    bytes: [u8; 15],
    decoded: Decoded,
}

impl DecodeCache {
    const MASK: usize = 4095;

    /// `features` are those of every processor that runs from this cache.
    pub fn new(features: FeatureSet) -> Self {
        Self {
            entries: vec![CacheEntry::default(); Self::MASK + 1],
            features,
        }
    }

    pub(crate) fn decode(&mut self, paddr: u64, ip: u64, bitness: u32, code: &[u8; 15]) -> Decoded {
        let slot = &mut self.entries[(paddr as usize) & Self::MASK];
        let len = usize::from(slot.len);
        if len != 0
            && slot.paddr == paddr
            && slot.ip == ip
            && slot.bitness == bitness
            && slot.bytes[..len] == code[..len]
        {
            return slot.decoded;
        }
        let instr = Decoder::with_ip(bitness, code, ip, DecoderOptions::NONE).decode();
        let decoded = Decoded {
            instr,
            effect: Effect::of(&instr, self.features),
        };
        *slot = CacheEntry {
            paddr,
            ip,
            bitness,
            len: instr.len() as u8,
            bytes: *code,
            decoded,
        };
        decoded
    }
}
