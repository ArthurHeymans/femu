//! Decoded instructions.
//!
//! Register numbers index [`crate::Cpu::x`]: 31 is the zero register and
//! [`SP`] the stack pointer, so that executing an instruction does not need
//! to know which one its encoding meant.

use femu_bus::Width;

use crate::Cpu;

/// Index of the current stack pointer.
pub const SP: u8 = 32;
/// Index of the zero register.
pub const ZR: u8 = 31;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shift {
    Lsl,
    Lsr,
    Asr,
    Ror,
}

impl Shift {
    pub fn from_bits(bits: u32) -> Self {
        match bits & 3 {
            0 => Self::Lsl,
            1 => Self::Lsr,
            2 => Self::Asr,
            _ => Self::Ror,
        }
    }
}

/// How a register operand is widened: from which size, and signed or not.
#[derive(Clone, Copy, Debug)]
pub struct Extend {
    pub from: Width,
    pub signed: bool,
}

impl Extend {
    pub fn from_bits(bits: u32) -> Self {
        let from = match bits & 3 {
            0 => Width::B1,
            1 => Width::B2,
            2 => Width::B4,
            _ => Width::B8,
        };
        Self {
            from,
            signed: bits & 4 != 0,
        }
    }

    #[inline]
    pub fn apply(self, value: u64) -> u64 {
        if self.signed {
            self.from.sign_extend(value & self.from.mask())
        } else {
            value & self.from.mask()
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Logic {
    And,
    Orr,
    Eor,
    Ands,
}

impl Logic {
    pub fn from_bits(bits: u32) -> Self {
        match bits & 3 {
            0 => Self::And,
            1 => Self::Orr,
            2 => Self::Eor,
            _ => Self::Ands,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bitfield {
    Signed,
    Insert,
    Unsigned,
}

#[derive(Clone, Copy, Debug)]
pub enum Unary {
    ReverseBits,
    ReverseBytes16,
    ReverseBytes32,
    ReverseBytes,
    LeadingZeros,
    LeadingSigns,
}

#[derive(Clone, Copy, Debug)]
pub enum Binary {
    UnsignedDivide,
    SignedDivide,
    Shift(Shift),
    /// CRC-32 of this many bytes, with the Castagnoli polynomial or the usual.
    Crc32 {
        width: Width,
        castagnoli: bool,
    },
}

#[derive(Clone, Copy, Debug)]
pub enum MulAdd {
    Low,
    /// 32 by 32 to 64 bits.
    Long {
        signed: bool,
    },
    High {
        signed: bool,
    },
}

/// The offset of a load or store and what happens to its base register.
#[derive(Clone, Copy, Debug)]
pub enum Offset {
    Immediate(i32),
    PreIndex(i32),
    PostIndex(i32),
    Register {
        rm: u8,
        extend: Extend,
        shift: u8,
    },
    /// Like `Immediate`, with the permissions of EL0.
    Unprivileged(i32),
}

/// What a load does with the bytes it gets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Store,
    Load,
    /// Sign-extends to 32 bits, or to 64 with `wide`.
    LoadSigned {
        wide: bool,
    },
}

/// Exclusive and ordered accesses. Cores take turns and see each other's
/// stores in order, so the ordering itself needs nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exclusive {
    Load,
    Store { status: u8 },
}

#[derive(Clone, Copy, Debug)]
pub enum Branch {
    Jump,
    Call,
}

/// Exceptions that an instruction asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Call {
    Svc,
    Hvc,
    Smc,
    Brk,
}

/// A handler for floating-point and SIMD instructions, which decodes the
/// rest of the instruction word itself.
pub type VectorFn = fn(&mut Cpu, u32) -> bool;

///
/// Copied for every instruction that runs, so it has to stay small.
#[derive(Clone, Copy)]
pub enum Op {
    /// Not an instruction this core has.
    Undefined,
    Nop,
    AddImm {
        wide: bool,
        rd: u8,
        rn: u8,
        /// Added with a carry in; subtraction inverts the operand.
        operand: u64,
        carry: bool,
        flags: bool,
    },
    AddShifted {
        wide: bool,
        sub: bool,
        flags: bool,
        rd: u8,
        rn: u8,
        rm: u8,
        shift: Shift,
        amount: u8,
    },
    AddExtended {
        wide: bool,
        sub: bool,
        flags: bool,
        rd: u8,
        rn: u8,
        rm: u8,
        extend: Extend,
        shift: u8,
    },
    AddCarry {
        wide: bool,
        sub: bool,
        flags: bool,
        rd: u8,
        rn: u8,
        rm: u8,
    },
    LogicImm {
        wide: bool,
        op: Logic,
        rd: u8,
        rn: u8,
        mask: u64,
    },
    LogicShifted {
        wide: bool,
        op: Logic,
        invert: bool,
        rd: u8,
        rn: u8,
        rm: u8,
        shift: Shift,
        amount: u8,
    },
    MovImm {
        rd: u8,
        value: u64,
    },
    MovKeep {
        wide: bool,
        rd: u8,
        shift: u8,
        value: u16,
    },
    Adr {
        rd: u8,
        /// The offset counts pages.
        page: bool,
        offset: i32,
    },
    Bitfield {
        kind: Bitfield,
        wide: bool,
        rd: u8,
        rn: u8,
        rotate: u8,
        top: u8,
    },
    Extract {
        wide: bool,
        rd: u8,
        rn: u8,
        rm: u8,
        lsb: u8,
    },
    Select {
        wide: bool,
        rd: u8,
        rn: u8,
        rm: u8,
        cond: u8,
        invert: bool,
        increment: bool,
    },
    CompareIf {
        wide: bool,
        sub: bool,
        rn: u8,
        /// A register, or the immediate itself.
        operand: Result<u8, u8>,
        cond: u8,
        nzcv: u8,
    },
    Unary {
        op: Unary,
        wide: bool,
        rd: u8,
        rn: u8,
    },
    Binary {
        op: Binary,
        wide: bool,
        rd: u8,
        rn: u8,
        rm: u8,
    },
    MulAdd {
        op: MulAdd,
        wide: bool,
        sub: bool,
        rd: u8,
        rn: u8,
        rm: u8,
        ra: u8,
    },
    Branch {
        kind: Branch,
        offset: i32,
    },
    BranchReg {
        kind: Branch,
        rn: u8,
    },
    BranchIf {
        cond: u8,
        offset: i32,
    },
    CompareBranch {
        wide: bool,
        nonzero: bool,
        rt: u8,
        offset: i32,
    },
    TestBranch {
        bit: u8,
        nonzero: bool,
        rt: u8,
        offset: i32,
    },
    ExceptionReturn,
    Call {
        kind: Call,
        imm: u16,
    },
    LoadLiteral {
        access: Access,
        width: Width,
        rt: u8,
        offset: i32,
    },
    LoadStore {
        access: Access,
        width: Width,
        rt: u8,
        rn: u8,
        offset: Offset,
    },
    Pair {
        access: Access,
        width: Width,
        rt: u8,
        rt2: u8,
        rn: u8,
        offset: Offset,
    },
    Exclusive {
        kind: Exclusive,
        width: Width,
        rt: u8,
        rt2: Option<u8>,
        rn: u8,
    },
    VectorLiteral {
        size: u8,
        rt: u8,
        offset: i32,
    },
    VectorLoadStore {
        load: bool,
        /// log2 of the bytes, up to 4.
        size: u8,
        rt: u8,
        rn: u8,
        offset: Offset,
    },
    VectorPair {
        load: bool,
        size: u8,
        rt: u8,
        rt2: u8,
        rn: u8,
        offset: Offset,
    },
    /// `LD1` to `ST4` in all forms.
    VectorStructure(u32),
    Vector {
        run: VectorFn,
        word: u32,
    },
    MoveFromSystem {
        rt: u8,
        reg: u16,
    },
    MoveToSystem {
        rt: u8,
        reg: u16,
    },
    /// `MSR` to a field of PSTATE.
    SetPstate {
        field: u8,
        imm: u8,
    },
    /// `SYS`: cache and TLB maintenance, address translation.
    System {
        rt: u8,
        reg: u16,
    },
    WaitForInterrupt,
    WaitForEvent,
    SendEvent,
    ClearExclusive,
}

const _: () = assert!(size_of::<Op>() <= 16);
