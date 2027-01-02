//! Expansion of the 16-bit instructions of the C extension, for RV32 and RV64.

/// `value[hi:lo]` moved to bit `at`.
fn bits(value: u16, hi: u32, lo: u32, at: u32) -> u32 {
    (u32::from(value) >> lo & ((1 << (hi - lo + 1)) - 1)) << at
}

fn sign_extend(value: u32, bits: u32) -> u32 {
    let shift = 32 - bits;
    ((value << shift) as i32 >> shift) as u32
}

fn i_type(imm: u32, rs1: u32, funct3: u32, rd: u32, opcode: u32) -> u32 {
    imm << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode
}

fn s_type(imm: u32, rs2: u32, rs1: u32, funct3: u32) -> u32 {
    (imm >> 5 & 0x7f) << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | (imm & 0x1f) << 7 | 0x23
}

fn r_type(funct7: u32, rs2: u32, rs1: u32, funct3: u32, rd: u32) -> u32 {
    funct7 << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | 0x33
}

fn jal(offset: u32, rd: u32) -> u32 {
    (offset >> 20 & 1) << 31
        | (offset >> 1 & 0x3ff) << 21
        | (offset >> 11 & 1) << 20
        | offset & 0x000f_f000
        | rd << 7
        | 0x6f
}

fn branch(offset: u32, rs1: u32, funct3: u32) -> u32 {
    (offset >> 12 & 1) << 31
        | (offset >> 5 & 0x3f) << 25
        | rs1 << 15
        | funct3 << 12
        | (offset >> 1 & 0xf) << 8
        | (offset >> 11 & 1) << 7
        | 0x63
}

/// The 32-bit instruction that `c` stands for on RV64 with the D extension, or
/// `None` if it is reserved. Most are as on RV32.
pub fn expand64(c: u16) -> Option<u32> {
    let rd_low = bits(c, 4, 2, 0) + 8;
    let rs1_low = bits(c, 9, 7, 0) + 8;
    let rd = bits(c, 11, 7, 0);
    let rs2 = bits(c, 6, 2, 0);
    let imm6 = sign_extend(bits(c, 12, 12, 5) | bits(c, 6, 2, 0), 6) & 0xfff;
    let shift = bits(c, 12, 12, 5) | bits(c, 6, 2, 0);
    let offset = bits(c, 12, 10, 3) | bits(c, 6, 5, 6);
    let from_stack = bits(c, 12, 12, 5) | bits(c, 6, 5, 3) | bits(c, 4, 2, 6);
    let to_stack = bits(c, 12, 10, 3) | bits(c, 9, 7, 6);
    // The opcodes of the floating-point loads and stores.
    const LOAD_FP: u32 = 0x07;
    const STORE_FP: u32 = 0x27 ^ 0x23;

    Some(match (c & 3, c >> 13) {
        // c.fld, c.ld, c.fsd, c.sd
        (0, 1) => i_type(offset, rs1_low, 3, rd_low, LOAD_FP),
        (0, 3) => i_type(offset, rs1_low, 3, rd_low, 0x03),
        (0, 5) => s_type(offset, rd_low, rs1_low, 3) | STORE_FP,
        (0, 7) => s_type(offset, rd_low, rs1_low, 3),
        // c.addiw
        (1, 1) if rd == 0 => return None,
        (1, 1) => i_type(imm6, rd, 0, rd, 0x1b),
        // c.srli, c.srai, c.subw, c.addw
        (1, 4) => match (bits(c, 11, 10, 0), bits(c, 12, 12, 0), bits(c, 6, 5, 0)) {
            (0, ..) => i_type(shift, rs1_low, 5, rs1_low, 0x13),
            (1, ..) => i_type(shift | 0x400, rs1_low, 5, rs1_low, 0x13),
            (3, 1, 0) => r_type(0x20, rd_low, rs1_low, 0, rs1_low) | 8,
            (3, 1, 1) => r_type(0, rd_low, rs1_low, 0, rs1_low) | 8,
            _ => return expand(c),
        },
        // c.slli, c.fldsp, c.ldsp, c.fsdsp, c.sdsp
        (2, 0) => i_type(shift, rd, 1, rd, 0x13),
        (2, 1) => i_type(from_stack, 2, 3, rd, LOAD_FP),
        (2, 3) if rd == 0 => return None,
        (2, 3) => i_type(from_stack, 2, 3, rd, 0x03),
        (2, 5) => s_type(to_stack, rs2, 2, 3) | STORE_FP,
        (2, 7) => s_type(to_stack, rs2, 2, 3),
        _ => return expand(c),
    })
}

/// The 32-bit instruction that `c` stands for on RV32, or `None` if it is
/// reserved or belongs to an extension the core lacks.
pub fn expand(c: u16) -> Option<u32> {
    // Registers in the three-bit fields are x8 to x15.
    let rd_low = bits(c, 4, 2, 0) + 8;
    let rs1_low = bits(c, 9, 7, 0) + 8;
    let rd = bits(c, 11, 7, 0);
    let rs2 = bits(c, 6, 2, 0);
    let imm6 = sign_extend(bits(c, 12, 12, 5) | bits(c, 6, 2, 0), 6);
    let imm_ci = imm6 & 0xfff;
    let word_offset = bits(c, 12, 10, 3) | bits(c, 6, 6, 2) | bits(c, 5, 5, 6);
    let jump = || {
        let offset = bits(c, 12, 12, 11)
            | bits(c, 11, 11, 4)
            | bits(c, 10, 9, 8)
            | bits(c, 8, 8, 10)
            | bits(c, 7, 7, 6)
            | bits(c, 6, 6, 7)
            | bits(c, 5, 3, 1)
            | bits(c, 2, 2, 5);
        sign_extend(offset, 12)
    };
    let near = || {
        let offset = bits(c, 12, 12, 8)
            | bits(c, 11, 10, 3)
            | bits(c, 6, 5, 6)
            | bits(c, 4, 3, 1)
            | bits(c, 2, 2, 5);
        sign_extend(offset, 9)
    };

    Some(match (c & 3, c >> 13) {
        // c.addi4spn
        (0, 0) => {
            let imm = bits(c, 12, 11, 4) | bits(c, 10, 7, 6) | bits(c, 6, 6, 2) | bits(c, 5, 5, 3);
            if imm == 0 {
                return None;
            }
            i_type(imm, 2, 0, rd_low, 0x13)
        }
        // c.lw, c.sw
        (0, 2) => i_type(word_offset, rs1_low, 2, rd_low, 0x03),
        (0, 6) => s_type(word_offset, rd_low, rs1_low, 2),
        // c.addi, c.jal, c.li
        (1, 0) => i_type(imm_ci, rd, 0, rd, 0x13),
        (1, 1) => jal(jump(), 1),
        (1, 2) => i_type(imm_ci, 0, 0, rd, 0x13),
        // c.addi16sp, c.lui
        (1, 3) if imm6 == 0 => return None,
        (1, 3) if rd == 2 => {
            let imm = bits(c, 12, 12, 9)
                | bits(c, 6, 6, 4)
                | bits(c, 5, 5, 6)
                | bits(c, 4, 3, 7)
                | bits(c, 2, 2, 5);
            i_type(sign_extend(imm, 10) & 0xfff, 2, 0, 2, 0x13)
        }
        (1, 3) => imm6 << 12 | rd << 7 | 0x37,
        (1, 4) => match (bits(c, 11, 10, 0), bits(c, 12, 12, 0)) {
            // c.srli, c.srai, c.andi
            (0, 0) => i_type(rs2, rs1_low, 5, rs1_low, 0x13),
            (1, 0) => i_type(rs2 | 0x400, rs1_low, 5, rs1_low, 0x13),
            (2, _) => i_type(imm_ci, rs1_low, 7, rs1_low, 0x13),
            // c.sub, c.xor, c.or, c.and
            (3, 0) => match bits(c, 6, 5, 0) {
                0 => r_type(0x20, rd_low, rs1_low, 0, rs1_low),
                1 => r_type(0, rd_low, rs1_low, 4, rs1_low),
                2 => r_type(0, rd_low, rs1_low, 6, rs1_low),
                _ => r_type(0, rd_low, rs1_low, 7, rs1_low),
            },
            _ => return None,
        },
        // c.j, c.beqz, c.bnez
        (1, 5) => jal(jump(), 0),
        (1, 6) => branch(near(), rs1_low, 0),
        (1, 7) => branch(near(), rs1_low, 1),
        // c.slli
        (2, 0) if c & 1 << 12 == 0 => i_type(rs2, rd, 1, rd, 0x13),
        // c.lwsp
        (2, 2) if rd != 0 => {
            let offset = bits(c, 12, 12, 5) | bits(c, 6, 4, 2) | bits(c, 3, 2, 6);
            i_type(offset, 2, 2, rd, 0x03)
        }
        (2, 4) => match (c >> 12 & 1, rd, rs2) {
            (0, 0, 0) => return None,
            (0, _, 0) => i_type(0, rd, 0, 0, 0x67),
            (0, _, _) => r_type(0, rs2, 0, 0, rd),
            (_, 0, 0) => 0x0010_0073,
            (_, _, 0) => i_type(0, rd, 0, 1, 0x67),
            _ => r_type(0, rs2, rd, 0, rd),
        },
        // c.swsp
        (2, 6) => {
            let offset = bits(c, 12, 9, 2) | bits(c, 8, 7, 6);
            s_type(offset, rs2, 2, 2)
        }
        _ => return None,
    })
}
