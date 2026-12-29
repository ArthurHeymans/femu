//! Decoded instructions, kept with what decoding already settles about them.

use femu_bus::Width;
use iced_x86::{
    ConditionCode, Decoder, DecoderOptions, EncodingKind, Instruction, Mnemonic, OpKind,
};

use crate::isa::FeatureSet;
use crate::operand::{Address, Operand};

/// What an instruction can change, which decides how it is run and undone.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Effect {
    /// Any processor state. Whether it is legal is checked when it runs.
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
                    // Hints and fences. One instruction at a time and no
                    // store buffer: there is nothing for them to do.
                    | M::Pause
                    | M::Lfence
                    | M::Mfence
                    | M::Sfence
                    | M::Prefetcht0
                    | M::Prefetcht1
                    | M::Prefetcht2
                    | M::Prefetchnta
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

/// An instruction, which it dereferences to, and what follows from it and the
/// mode it was decoded in.
#[derive(Clone, Copy)]
pub(crate) struct Decoded {
    instr: Instruction,
    pub effect: Effect,
    /// The operand size, for an instruction whose operands do not spell it
    /// out (PUSH, RET, IRET, far pointers).
    pub operand_width: Width,
    /// `None` if the instruction has a vector of addresses.
    pub address: Option<Address>,
    /// The first two, which are all that most instructions have.
    operands: [Operand; 2],
}

impl Decoded {
    pub fn new(instr: Instruction, effect: Effect, bitness: u32) -> Self {
        Self {
            effect,
            operand_width: match (instr.op_code().operand_size(), bitness) {
                (16, _) => Width::B2,
                (32, _) => Width::B4,
                (64, _) | (_, 64) => Width::B8,
                (_, 32) => Width::B4,
                _ => Width::B2,
            },
            address: Address::new(&instr, bitness),
            operands: [Operand::new(&instr, 0), Operand::new(&instr, 1)],
            instr,
        }
    }

    #[inline]
    pub fn operand(&self, op: u32) -> Operand {
        match self.operands.get(op as usize) {
            Some(operand) => *operand,
            None => Operand::new(&self.instr, op),
        }
    }
}

impl std::ops::Deref for Decoded {
    type Target = Instruction;

    #[inline]
    fn deref(&self) -> &Instruction {
        &self.instr
    }
}

/// Direct-mapped decoded instruction cache. Verifies fetched bytes on every
/// hit so self-modifying code and relocated modules never execute stale decodes.
pub struct DecodeCache {
    entries: Vec<Option<CacheEntry>>,
    pub(crate) features: FeatureSet,
}

#[derive(Clone, Copy)]
struct CacheEntry {
    paddr: u64,
    ip: u64,
    bitness: u32,
    /// The code bytes, with those past the instruction masked out.
    bytes: u128,
    mask: u128,
    decoded: Decoded,
}

impl DecodeCache {
    const MASK: usize = 65535;

    /// `features` are those of every processor that runs from this cache.
    pub fn new(features: FeatureSet) -> Self {
        Self {
            entries: vec![None; Self::MASK + 1],
            features,
        }
    }

    pub(crate) fn decode(&mut self, paddr: u64, ip: u64, bitness: u32, code: &[u8; 15]) -> Decoded {
        let mut bytes = [0; 16];
        bytes[..15].copy_from_slice(code);
        if let Some(decoded) = self.get(paddr, ip, bitness, bytes) {
            return *decoded;
        }
        let instr = Decoder::with_ip(bitness, code, ip, DecoderOptions::NONE).decode();
        let decoded = Decoded::new(instr, Effect::of(&instr, self.features), bitness);
        let mask = u128::MAX >> (128 - 8 * instr.len() as u32);
        self.entries[Self::index(paddr)] = Some(CacheEntry {
            paddr,
            ip,
            bitness,
            bytes: u128::from_le_bytes(bytes) & mask,
            mask,
            decoded,
        });
        decoded
    }

    /// Code at the same offset in different pages goes to different entries.
    #[inline]
    fn index(paddr: u64) -> usize {
        ((paddr ^ (paddr >> 12) ^ (paddr >> 24)) as usize) & Self::MASK
    }

    /// The instruction at `paddr`, if it was decoded there from the same
    /// bytes and in the same mode.
    #[inline]
    pub(crate) fn get(
        &self,
        paddr: u64,
        ip: u64,
        bitness: u32,
        code: [u8; 16],
    ) -> Option<&Decoded> {
        let entry = self.entries[Self::index(paddr)].as_ref()?;
        (entry.paddr == paddr
            && entry.ip == ip
            && entry.bitness == bitness
            && u128::from_le_bytes(code) & entry.mask == entry.bytes)
            .then_some(&entry.decoded)
    }
}
