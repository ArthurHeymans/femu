//! Operands, with everything worked out that does not depend on registers.

use femu_bus::Width;
use iced_x86::{Instruction, OpKind, Register};

/// A general register, or part of one.
#[derive(Clone, Copy)]
pub(crate) struct Gpr {
    pub index: u8,
    pub part: Part,
}

#[derive(Clone, Copy)]
pub(crate) enum Part {
    Low(Width),
    /// AH, CH, DH or BH: bits 15:8.
    HighByte,
}

impl Gpr {
    pub fn new(reg: Register) -> Option<Self> {
        if !reg.is_gpr() {
            return None;
        }
        Some(Self {
            index: reg.full_register().number() as u8,
            part: match reg {
                Register::AH | Register::CH | Register::DH | Register::BH => Part::HighByte,
                _ => Part::Low(Width::from_bytes(reg.size())?),
            },
        })
    }

    pub fn width(self) -> Width {
        match self.part {
            Part::Low(width) => width,
            Part::HighByte => Width::B1,
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) enum Operand {
    Gpr(Gpr),
    /// Memory at the [`Address`] of the instruction.
    Memory(Width),
    Immediate(u64),
    /// Anything else. The instruction says what.
    Other,
}

impl Operand {
    pub fn new(instr: &Instruction, op: u32) -> Self {
        if op >= instr.op_count() {
            return Self::Other;
        }
        match instr.op_kind(op) {
            OpKind::Register => Gpr::new(instr.op_register(op)).map_or(Self::Other, Self::Gpr),
            OpKind::Memory => {
                Width::from_bytes(instr.memory_size().size()).map_or(Self::Other, Self::Memory)
            }
            OpKind::Immediate8
            | OpKind::Immediate8_2nd
            | OpKind::Immediate16
            | OpKind::Immediate32
            | OpKind::Immediate64
            | OpKind::Immediate8to16
            | OpKind::Immediate8to32
            | OpKind::Immediate8to64
            | OpKind::Immediate32to64 => Self::Immediate(instr.immediate(op)),
            _ => Self::Other,
        }
    }
}

/// `segment:[base + index * scale + displacement]`, modulo the address size.
#[derive(Clone, Copy)]
pub(crate) struct Address {
    pub segment: u8,
    pub base: Option<Gpr>,
    pub index: Option<Gpr>,
    pub scale: u8,
    pub displacement: u64,
    pub mask: u64,
}

impl Address {
    /// `None` if the index is a vector register.
    pub fn new(instr: &Instruction, bitness: u32) -> Option<Self> {
        let (base, index) = (instr.memory_base(), instr.memory_index());
        if index != Register::None && !index.is_gpr() {
            return None;
        }
        // iced-x86 has already added RIP or EIP to the displacement.
        let size = match (base, index) {
            // [disp32] is already sign-extended, or zero-extended after a
            // 67h prefix.
            (Register::None, Register::None) if bitness == 64 => 8,
            (Register::None, Register::None) => match instr.memory_displ_size() {
                size @ 2.. => size as usize,
                _ => bitness as usize / 8,
            },
            (Register::None, index) => index.size(),
            (base, _) => base.size(),
        };
        Some(Self {
            segment: instr.memory_segment().number() as u8,
            base: Gpr::new(base),
            index: Gpr::new(index),
            scale: instr.memory_index_scale() as u8,
            displacement: instr.memory_displacement64(),
            mask: Width::from_bytes(size)?.mask(),
        })
    }
}
