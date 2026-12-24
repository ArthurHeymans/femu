//! Fields of a 32-bit instruction.

/// The major opcodes of RV32IM (`inst[6:2]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Major {
    Load,
    MiscMem,
    OpImm,
    Auipc,
    Store,
    Op,
    Lui,
    Branch,
    Jalr,
    Jal,
    System,
}

#[derive(Clone, Copy)]
pub struct Insn(pub u32);

impl Insn {
    pub fn major(self) -> Option<Major> {
        Some(match self.0 & 0x7f {
            0x03 => Major::Load,
            0x0f => Major::MiscMem,
            0x13 => Major::OpImm,
            0x17 => Major::Auipc,
            0x23 => Major::Store,
            0x33 => Major::Op,
            0x37 => Major::Lui,
            0x63 => Major::Branch,
            0x67 => Major::Jalr,
            0x6f => Major::Jal,
            0x73 => Major::System,
            _ => return None,
        })
    }

    pub fn rd(self) -> usize {
        (self.0 >> 7 & 0x1f) as usize
    }

    pub fn rs1(self) -> usize {
        (self.0 >> 15 & 0x1f) as usize
    }

    pub fn rs2(self) -> usize {
        (self.0 >> 20 & 0x1f) as usize
    }

    pub fn funct3(self) -> u32 {
        self.0 >> 12 & 7
    }

    pub fn funct7(self) -> u32 {
        self.0 >> 25
    }

    pub fn csr(self) -> u16 {
        (self.0 >> 20) as u16
    }

    pub fn imm_i(self) -> u32 {
        (self.0 as i32 >> 20) as u32
    }

    pub fn imm_s(self) -> u32 {
        (self.0 as i32 >> 25 << 5) as u32 | self.0 >> 7 & 0x1f
    }

    pub fn imm_b(self) -> u32 {
        (self.0 as i32 >> 31 << 12) as u32
            | (self.0 >> 7 & 1) << 11
            | (self.0 >> 25 & 0x3f) << 5
            | (self.0 >> 8 & 0xf) << 1
    }

    pub fn imm_u(self) -> u32 {
        self.0 & 0xffff_f000
    }

    pub fn imm_j(self) -> u32 {
        (self.0 as i32 >> 31 << 20) as u32
            | self.0 & 0x000f_f000
            | (self.0 >> 20 & 1) << 11
            | (self.0 >> 21 & 0x3ff) << 1
    }
}
