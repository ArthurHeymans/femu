//! ARCompact (ARCv1) 32-bit and 16-bit little-endian mixed-halfword decoder.

use crate::Bus;
use crate::regs::{CondCode, CoreReg, IrqLevel};

/// Resolved source operand: either a core register (including `PCL`) or an immediate/LIMM value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SrcOperand {
    Reg(CoreReg),
    Imm(u32),
}

/// Memory access width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MemSize {
    Byte,
    Half,
    Word,
}

impl MemSize {
    #[inline]
    pub(crate) const fn bytes(self) -> u8 {
        match self {
            Self::Byte => 1,
            Self::Half => 2,
            Self::Word => 4,
        }
    }
}

/// Load/store address write-back / scaling mode (`aa` field, PRM Table 52).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum AddrMode {
    Normal,
    PreInc,
    PostInc,
    Scaled,
}

/// Dual-operand ALU operations (major `0x04` and `0x05`, plus 16-bit equivalents).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum AluOp {
    Add,
    Adc,
    Sub,
    Sbc,
    And,
    Or,
    Bic,
    Xor,
    Max,
    Min,
    Rsub,
    Bset,
    Bclr,
    Bxor,
    Bmsk,
    Add1,
    Add2,
    Add3,
    Sub1,
    Sub2,
    Sub3,
    Asl,
    Lsr,
    Asr,
    Ror,
    Mul64,
    Mulu64,
    Adds,
    Subs,
    Divaw,
    Asls,
    Asrs,
    Addsdw,
    Subsdw,
}

/// Compare/test operations that always update flags and write no destination register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FlagCompareOp {
    Tst,
    Cmp,
    Rcmp,
    Btst,
}

/// Single-operand operations (`MOV`, major `0x04`/`0x05` SOPs, and 16-bit equivalents).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SingleOp {
    Mov,
    Asl1,
    Asr1,
    Lsr1,
    Ror1,
    Rrc1,
    Rlc1,
    Sexb,
    Sexw,
    Extb,
    Extw,
    Abs,
    Not,
    Neg,
    Swap,
    Norm,
    Normw,
    Sat16,
    Rnd16,
    Abssw,
    Abss,
    Negsw,
    Negs,
}

/// Compare-and-branch / bit-test-and-branch operations (major `0x01` and `0x1D`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BranchCmpOp {
    Eq,
    Ne,
    Lt,
    Ge,
    Lo,
    Hs,
    Bit0,
    Bit1,
}

/// Decoded ARCompact instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum InsnKind {
    Alu {
        op: AluOp,
        dst: Option<CoreReg>,
        lhs: SrcOperand,
        rhs: SrcOperand,
        cond: CondCode,
        set_flags: bool,
    },
    FlagCompare {
        op: FlagCompareOp,
        lhs: SrcOperand,
        rhs: SrcOperand,
        cond: CondCode,
    },
    Single {
        op: SingleOp,
        dst: Option<CoreReg>,
        src: SrcOperand,
        cond: CondCode,
        set_flags: bool,
    },
    Load {
        dst: Option<CoreReg>,
        base: SrcOperand,
        writeback_base: Option<CoreReg>,
        offset: SrcOperand,
        size: MemSize,
        sign_extend: bool,
        addr_mode: AddrMode,
    },
    Store {
        value: SrcOperand,
        base: SrcOperand,
        writeback_base: Option<CoreReg>,
        offset: SrcOperand,
        size: MemSize,
        addr_mode: AddrMode,
    },
    Ex {
        reg: CoreReg,
        addr: SrcOperand,
    },
    Branch {
        offset: i32,
        cond: CondCode,
        delay: bool,
        link: bool,
    },
    BranchCmp {
        op: BranchCmpOp,
        lhs: SrcOperand,
        rhs: SrcOperand,
        offset: i32,
        delay: bool,
    },
    Jump {
        target: SrcOperand,
        restore_status: Option<IrqLevel>,
        cond: CondCode,
        delay: bool,
        link: bool,
    },
    Loop {
        offset: i32,
        cond: CondCode,
    },
    Flag {
        src: SrcOperand,
        cond: CondCode,
    },
    Lr {
        dst: Option<CoreReg>,
        aux: SrcOperand,
    },
    Sr {
        value: SrcOperand,
        aux: SrcOperand,
    },
    Nop,
    Sync,
    Sleep {
        src: SrcOperand,
    },
    Swi,
    Trap {
        param: u8,
    },
    Rtie,
    Brk,
}

impl InsnKind {
    /// True if this instruction is forbidden inside an executed delay slot (PRM p.210/239).
    #[inline]
    pub(crate) const fn is_illegal_in_delay_slot(&self) -> bool {
        matches!(
            self,
            Self::Branch { .. }
                | Self::BranchCmp { .. }
                | Self::Jump { .. }
                | Self::Loop { .. }
                | Self::Rtie
                | Self::Swi
                | Self::Sleep { .. }
                | Self::Trap { .. }
                | Self::Brk
        )
    }
}

/// Complete fetched & decoded instruction with its byte length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct DecodedInsn {
    pub(crate) kind: InsnKind,
    pub(crate) len: u32,
    pub(crate) has_limm: bool,
}

#[inline]
pub(crate) fn fetch_half(bus: &mut impl Bus, addr: u32) -> Result<u16, String> {
    Ok((bus.read(addr, 2)? & 0xffff) as u16)
}

#[inline]
fn fetch_word_mixed(bus: &mut impl Bus, addr: u32) -> Result<u32, String> {
    let hi = fetch_half(bus, addr)? as u32;
    let lo = fetch_half(bus, addr.wrapping_add(2))? as u32;
    Ok((hi << 16) | lo)
}

/// Peek the base length (2 or 4 bytes) of an instruction at `addr` (used for `BL.D`/`JL.D` `dPC`).
#[inline]
pub(crate) fn peek_delay_slot_len(bus: &mut impl Bus, addr: u32) -> Result<u32, String> {
    let hw0 = fetch_half(bus, addr)?;
    let major = (hw0 >> 11) as u8;
    Ok(if major >= 0x0c { 2 } else { 4 })
}

struct LimmLoader<'a, B: Bus> {
    bus: &'a mut B,
    limm_addr: u32,
    loaded: Option<u32>,
}

impl<'a, B: Bus> LimmLoader<'a, B> {
    fn new(bus: &'a mut B, limm_addr: u32) -> Self {
        Self {
            bus,
            limm_addr,
            loaded: None,
        }
    }

    fn load(&mut self) -> Result<u32, String> {
        if let Some(v) = self.loaded {
            return Ok(v);
        }
        let v = fetch_word_mixed(self.bus, self.limm_addr)?;
        self.loaded = Some(v);
        Ok(v)
    }

    fn resolve_reg(&mut self, reg: CoreReg) -> Result<SrcOperand, String> {
        if reg.is_limm() {
            Ok(SrcOperand::Imm(self.load()?))
        } else if reg.is_reserved() || (32..=56).contains(&reg.index()) {
            Err(format!("unsupported core register r{}", reg.index()))
        } else {
            Ok(SrcOperand::Reg(reg))
        }
    }

    #[inline]
    fn extra_len(&self) -> u32 {
        if self.loaded.is_some() { 4 } else { 0 }
    }

    #[inline]
    fn has_limm(&self) -> bool {
        self.loaded.is_some()
    }
}

#[inline]
const fn sign_extend(val: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    ((val << shift) as i32) >> shift
}

#[inline]
const fn reg_a(w: u32) -> CoreReg {
    CoreReg::from_u6((w & 0x3f) as u8)
}

#[inline]
const fn reg_b(w: u32) -> CoreReg {
    let lo = ((w >> 24) & 0x7) as u8;
    let hi = ((w >> 12) & 0x7) as u8;
    CoreReg::from_u6((hi << 3) | lo)
}

#[inline]
const fn reg_c(w: u32) -> CoreReg {
    CoreReg::from_u6(((w >> 6) & 0x3f) as u8)
}

#[inline]
const fn u6_field(w: u32) -> u32 {
    (w >> 6) & 0x3f
}

#[inline]
const fn s12_field(w: u32) -> i32 {
    let raw = ((w & 0x3f) << 6) | ((w >> 6) & 0x3f);
    sign_extend(raw, 12)
}

fn decode_mem_size(zz: u8, pc: u32) -> Result<MemSize, String> {
    match zz {
        0b00 => Ok(MemSize::Word),
        0b01 => Ok(MemSize::Byte),
        0b10 => Ok(MemSize::Half),
        _ => Err(format!(
            "illegal load/store data size 0b{zz:02b} at PC 0x{pc:08x}"
        )),
    }
}

const fn decode_addr_mode(aa: u8) -> AddrMode {
    match aa & 0x3 {
        0b00 => AddrMode::Normal,
        0b01 => AddrMode::PreInc,
        0b10 => AddrMode::PostInc,
        _ => AddrMode::Scaled,
    }
}

fn decode_general_dst(reg: CoreReg, pc: u32) -> Result<Option<CoreReg>, String> {
    if reg.is_limm() {
        Ok(None)
    } else if !reg.is_writable_general() {
        Err(format!(
            "illegal destination register r{} at PC 0x{pc:08x}",
            reg.index()
        ))
    } else {
        Ok(Some(reg))
    }
}

fn decode_load_dst(reg: CoreReg, pc: u32) -> Result<Option<CoreReg>, String> {
    if reg.is_limm() {
        Ok(None)
    } else if reg.is_writable_load() {
        Ok(Some(reg))
    } else {
        Err(format!(
            "illegal load destination register r{} at PC 0x{pc:08x}",
            reg.index()
        ))
    }
}

/// Decode `src2` and `cond` for 2-operand / special 0x04/0x05 instructions using `P[1:0]` and `M`.
fn decode_src2_and_cond<B: Bus>(
    w: u32,
    p: u8,
    limm: &mut LimmLoader<'_, B>,
) -> Result<(SrcOperand, CondCode, Option<CoreReg>), String> {
    match p {
        0b00 => {
            let c = reg_c(w);
            let src = limm.resolve_reg(c)?;
            let raw = if c.is_limm() { None } else { Some(c) };
            Ok((src, CondCode::Al, raw))
        }
        0b01 => Ok((SrcOperand::Imm(u6_field(w)), CondCode::Al, None)),
        0b10 => Ok((SrcOperand::Imm(s12_field(w) as u32), CondCode::Al, None)),
        _ => {
            let m = ((w >> 5) & 1) != 0;
            let cond = CondCode::try_from_bits((w & 0x1f) as u8)?;
            if m {
                Ok((SrcOperand::Imm(u6_field(w)), cond, None))
            } else {
                let c = reg_c(w);
                let src = limm.resolve_reg(c)?;
                let raw = if c.is_limm() { None } else { Some(c) };
                Ok((src, cond, raw))
            }
        }
    }
}

/// Decode `(dst, lhs, rhs, cond)` for standard 3-operand ALU instructions (`0x04` and `0x05`).
fn decode_alu3_operands<B: Bus>(
    w: u32,
    p: u8,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<(Option<CoreReg>, SrcOperand, SrcOperand, CondCode), String> {
    let b = reg_b(w);
    match p {
        0b00 => {
            let dst = decode_general_dst(reg_a(w), pc)?;
            let lhs = limm.resolve_reg(b)?;
            let rhs = limm.resolve_reg(reg_c(w))?;
            Ok((dst, lhs, rhs, CondCode::Al))
        }
        0b01 => {
            let dst = decode_general_dst(reg_a(w), pc)?;
            let lhs = limm.resolve_reg(b)?;
            Ok((dst, lhs, SrcOperand::Imm(u6_field(w)), CondCode::Al))
        }
        0b10 => {
            let dst = decode_general_dst(b, pc)?;
            let lhs = limm.resolve_reg(b)?;
            Ok((dst, lhs, SrcOperand::Imm(s12_field(w) as u32), CondCode::Al))
        }
        _ => {
            let m = ((w >> 5) & 1) != 0;
            let cond = CondCode::try_from_bits((w & 0x1f) as u8)?;
            let dst = decode_general_dst(b, pc)?;
            let lhs = limm.resolve_reg(b)?;
            let rhs = if m {
                SrcOperand::Imm(u6_field(w))
            } else {
                limm.resolve_reg(reg_c(w))?
            };
            Ok((dst, lhs, rhs, cond))
        }
    }
}

/// Fetch and decode one ARCompact instruction at `pc`.
pub(crate) fn fetch_and_decode(bus: &mut impl Bus, pc: u32) -> Result<DecodedInsn, String> {
    if (pc & 1) != 0 {
        return Err(format!("unaligned instruction fetch at PC 0x{pc:08x}"));
    }
    let hw0 = fetch_half(bus, pc)?;
    let major = (hw0 >> 11) as u8;

    if major <= 0x0b {
        let hw1 = fetch_half(bus, pc.wrapping_add(2))?;
        let word = ((hw0 as u32) << 16) | (hw1 as u32);
        let mut limm = LimmLoader::new(bus, pc.wrapping_add(4));
        let kind = decode_32(word, major, pc, &mut limm)?;
        Ok(DecodedInsn {
            kind,
            len: 4 + limm.extra_len(),
            has_limm: limm.has_limm(),
        })
    } else {
        let mut limm = LimmLoader::new(bus, pc.wrapping_add(2));
        let kind = decode_16(hw0, major, pc, &mut limm)?;
        Ok(DecodedInsn {
            kind,
            len: 2 + limm.extra_len(),
            has_limm: limm.has_limm(),
        })
    }
}

fn decode_32<B: Bus>(
    w: u32,
    major: u8,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    match major {
        0x00 => decode_branch_00(w, pc),
        0x01 => decode_bl_br_01(w, pc, limm),
        0x02 => decode_load_imm_02(w, pc, limm),
        0x03 => decode_store_imm_03(w, pc, limm),
        0x04 => decode_general_04(w, pc, limm),
        0x05 => decode_ext_05(w, pc, limm),
        _ => Err(format!(
            "unknown 32-bit major opcode 0x{major:02x} (word 0x{w:08x}) at PC 0x{pc:08x}"
        )),
    }
}

fn decode_branch_00(w: u32, pc: u32) -> Result<InsnKind, String> {
    let far = ((w >> 16) & 1) != 0;
    let delay = ((w >> 5) & 1) != 0;
    let s10_1 = (w >> 17) & 0x3ff;
    let s20_11 = (w >> 6) & 0x3ff;
    if !far {
        let cond = CondCode::try_from_bits((w & 0x1f) as u8)?;
        let offset = sign_extend(((s20_11 << 10) | s10_1) << 1, 21);
        Ok(InsnKind::Branch {
            offset,
            cond,
            delay,
            link: false,
        })
    } else {
        if ((w >> 4) & 1) != 0 {
            return Err(format!(
                "illegal reserved bit set in B s25 (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
        let s24_21 = w & 0xf;
        let offset = sign_extend(((s24_21 << 20) | (s20_11 << 10) | s10_1) << 1, 25);
        Ok(InsnKind::Branch {
            offset,
            cond: CondCode::Al,
            delay,
            link: false,
        })
    }
}

fn decode_bl_br_01<B: Bus>(
    w: u32,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    let is_br = ((w >> 16) & 1) != 0;
    let delay = ((w >> 5) & 1) != 0;
    if !is_br {
        let far = ((w >> 17) & 1) != 0;
        let s10_2 = (w >> 18) & 0x1ff;
        let s20_11 = (w >> 6) & 0x3ff;
        if !far {
            let cond = CondCode::try_from_bits((w & 0x1f) as u8)?;
            let offset = sign_extend(((s20_11 << 9) | s10_2) << 2, 21);
            Ok(InsnKind::Branch {
                offset,
                cond,
                delay,
                link: true,
            })
        } else {
            let s24_21 = w & 0xf;
            let offset = sign_extend(((s24_21 << 19) | (s20_11 << 9) | s10_2) << 2, 25);
            Ok(InsnKind::Branch {
                offset,
                cond: CondCode::Al,
                delay,
                link: true,
            })
        }
    } else {
        let sub = (w & 0xf) as u8;
        let op = match sub {
            0x0 => BranchCmpOp::Eq,
            0x1 => BranchCmpOp::Ne,
            0x2 => BranchCmpOp::Lt,
            0x3 => BranchCmpOp::Ge,
            0x4 => BranchCmpOp::Lo,
            0x5 => BranchCmpOp::Hs,
            0xe => BranchCmpOp::Bit0,
            0xf => BranchCmpOp::Bit1,
            _ => {
                return Err(format!(
                    "unknown BRcc sub-opcode 0x{sub:x} (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
        };
        let imm_mode = ((w >> 4) & 1) != 0;
        let s7_1 = (w >> 17) & 0x7f;
        let s8 = (w >> 15) & 1;
        let offset = sign_extend(((s8 << 7) | s7_1) << 1, 9);
        let lhs = limm.resolve_reg(reg_b(w))?;
        let rhs = if imm_mode {
            SrcOperand::Imm(u6_field(w))
        } else {
            limm.resolve_reg(reg_c(w))?
        };
        Ok(InsnKind::BranchCmp {
            op,
            lhs,
            rhs,
            offset,
            delay,
        })
    }
}

fn decode_load_imm_02<B: Bus>(
    w: u32,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    let b = reg_b(w);
    let a = reg_a(w);
    let s9 = sign_extend((((w >> 15) & 1) << 8) | ((w >> 16) & 0xff), 9);
    let addr_mode = decode_addr_mode(((w >> 9) & 0x3) as u8);
    let size = decode_mem_size(((w >> 7) & 0x3) as u8, pc)?;
    let sign_extend = ((w >> 6) & 1) != 0;

    if size == MemSize::Word && sign_extend {
        return Err(format!(
            "illegal sign-extended 32-bit LD (word 0x{w:08x}) at PC 0x{pc:08x}"
        ));
    }
    if addr_mode == AddrMode::Scaled && size == MemSize::Byte {
        return Err(format!(
            "illegal scaled byte LDB.AS (word 0x{w:08x}) at PC 0x{pc:08x}"
        ));
    }
    let writeback_base = match addr_mode {
        AddrMode::PreInc | AddrMode::PostInc => {
            if b.is_limm() || !b.is_writable_general() {
                return Err(format!(
                    "illegal LD address writeback base r{} at PC 0x{pc:08x}",
                    b.index()
                ));
            }
            Some(b)
        }
        AddrMode::Normal | AddrMode::Scaled => None,
    };
    let dst = decode_load_dst(a, pc)?;
    let base = limm.resolve_reg(b)?;
    Ok(InsnKind::Load {
        dst,
        base,
        writeback_base,
        offset: SrcOperand::Imm(s9 as u32),
        size,
        sign_extend,
        addr_mode,
    })
}

fn decode_store_imm_03<B: Bus>(
    w: u32,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    let b = reg_b(w);
    let c = reg_c(w);
    let s9 = sign_extend((((w >> 15) & 1) << 8) | ((w >> 16) & 0xff), 9);
    let addr_mode = decode_addr_mode(((w >> 3) & 0x3) as u8);
    let size = decode_mem_size(((w >> 1) & 0x3) as u8, pc)?;

    if addr_mode == AddrMode::Scaled && size == MemSize::Byte {
        return Err(format!(
            "illegal scaled byte STB.AS (word 0x{w:08x}) at PC 0x{pc:08x}"
        ));
    }
    let writeback_base = match addr_mode {
        AddrMode::PreInc | AddrMode::PostInc => {
            if b.is_limm() || !b.is_writable_general() {
                return Err(format!(
                    "illegal ST address writeback base r{} at PC 0x{pc:08x}",
                    b.index()
                ));
            }
            Some(b)
        }
        AddrMode::Normal | AddrMode::Scaled => None,
    };
    let value = limm.resolve_reg(c)?;
    let base = limm.resolve_reg(b)?;
    Ok(InsnKind::Store {
        value,
        base,
        writeback_base,
        offset: SrcOperand::Imm(s9 as u32),
        size,
        addr_mode,
    })
}

fn decode_general_04<B: Bus>(
    w: u32,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    let sub = ((w >> 16) & 0x3f) as u8;
    let p = ((w >> 22) & 0x3) as u8;
    let set_flags = ((w >> 15) & 1) != 0;

    // Load register-register: sub-opcode 0x30..=0x37 (`110 Z Z X`).
    if (0x30..=0x37).contains(&sub) {
        let addr_mode = decode_addr_mode(p);
        let size = decode_mem_size((sub >> 1) & 0x3, pc)?;
        let sign_extend = (sub & 1) != 0;
        if size == MemSize::Word && sign_extend {
            return Err(format!(
                "illegal sign-extended 32-bit LD reg-reg (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
        if addr_mode == AddrMode::Scaled && size == MemSize::Byte {
            return Err(format!(
                "illegal scaled byte LDB.AS reg-reg (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
        let b = reg_b(w);
        let writeback_base = match addr_mode {
            AddrMode::PreInc | AddrMode::PostInc => {
                if b.is_limm() || !b.is_writable_general() {
                    return Err(format!(
                        "illegal LD reg-reg writeback base r{} at PC 0x{pc:08x}",
                        b.index()
                    ));
                }
                Some(b)
            }
            AddrMode::Normal | AddrMode::Scaled => None,
        };
        let dst = decode_load_dst(reg_a(w), pc)?;
        let base = limm.resolve_reg(b)?;
        let offset = limm.resolve_reg(reg_c(w))?;
        return Ok(InsnKind::Load {
            dst,
            base,
            writeback_base,
            offset,
            size,
            sign_extend,
            addr_mode,
        });
    }

    match sub {
        // MULTIPLY_BUILD=1: MUL64 result registers, not the ARC700 MPY family.
        0x00..=0x09 | 0x0e..=0x10 | 0x12..=0x19 => {
            let op = match sub {
                0x00 => AluOp::Add,
                0x01 => AluOp::Adc,
                0x02 => AluOp::Sub,
                0x03 => AluOp::Sbc,
                0x04 => AluOp::And,
                0x05 => AluOp::Or,
                0x06 => AluOp::Bic,
                0x07 => AluOp::Xor,
                0x08 => AluOp::Max,
                0x09 => AluOp::Min,
                0x0e => AluOp::Rsub,
                0x0f => AluOp::Bset,
                0x10 => AluOp::Bclr,
                0x12 => AluOp::Bxor,
                0x13 => AluOp::Bmsk,
                0x14 => AluOp::Add1,
                0x15 => AluOp::Add2,
                0x16 => AluOp::Add3,
                0x17 => AluOp::Sub1,
                0x18 => AluOp::Sub2,
                0x19 => AluOp::Sub3,
                _ => unreachable!(),
            };
            let (dst, lhs, rhs, cond) = decode_alu3_operands(w, p, pc, limm)?;
            Ok(InsnKind::Alu {
                op,
                dst,
                lhs,
                rhs,
                cond,
                set_flags,
            })
        }
        0x0a => {
            // MOV: destination is `b`, source is `c`/`u6`/`s12`.
            let dst = decode_general_dst(reg_b(w), pc)?;
            let (src, cond, _) = decode_src2_and_cond(w, p, limm)?;
            Ok(InsnKind::Single {
                op: SingleOp::Mov,
                dst,
                src,
                cond,
                set_flags,
            })
        }
        0x0b | 0x0c | 0x0d | 0x11 => {
            if !set_flags {
                return Err(format!(
                    "compare/test sub-opcode 0x{sub:02x} requires F=1 (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
            let op = match sub {
                0x0b => FlagCompareOp::Tst,
                0x0c => FlagCompareOp::Cmp,
                0x0d => FlagCompareOp::Rcmp,
                _ => FlagCompareOp::Btst,
            };
            let lhs = limm.resolve_reg(reg_b(w))?;
            let (rhs, cond, _) = decode_src2_and_cond(w, p, limm)?;
            Ok(InsnKind::FlagCompare { op, lhs, rhs, cond })
        }
        0x20..=0x23 => {
            let delay = (sub & 1) != 0;
            let link = (sub & 2) != 0;
            let (target, cond, raw_reg) = decode_src2_and_cond(w, p, limm)?;
            let restore_status = if set_flags {
                if link {
                    return Err(format!("illegal JL.F (word 0x{w:08x}) at PC 0x{pc:08x}"));
                }
                match raw_reg.and_then(CoreReg::irq_link_level) {
                    Some(level) => Some(level),
                    None => {
                        return Err(format!(
                            "illegal J.F without ILINK1/ILINK2 (word 0x{w:08x}) at PC 0x{pc:08x}"
                        ));
                    }
                }
            } else {
                None
            };
            Ok(InsnKind::Jump {
                target,
                restore_status,
                cond,
                delay,
                link,
            })
        }
        0x28 => {
            if set_flags {
                return Err(format!(
                    "illegal LP with F=1 (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
            match p {
                0b10 => Ok(InsnKind::Loop {
                    offset: s12_field(w) << 1,
                    cond: CondCode::Al,
                }),
                0b11 if ((w >> 5) & 1) != 0 => Ok(InsnKind::Loop {
                    offset: (u6_field(w) as i32) << 1,
                    cond: CondCode::try_from_bits((w & 0x1f) as u8)?,
                }),
                _ => Err(format!(
                    "illegal LP operand mode P={p} (word 0x{w:08x}) at PC 0x{pc:08x}"
                )),
            }
        }
        0x29 => {
            if set_flags {
                return Err(format!(
                    "illegal FLAG with F=1 (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
            let (src, cond, _) = decode_src2_and_cond(w, p, limm)?;
            Ok(InsnKind::Flag { src, cond })
        }
        0x2a => {
            if set_flags || p == 0b11 {
                return Err(format!(
                    "illegal LR encoding (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
            let dst = decode_general_dst(reg_b(w), pc)?;
            let (aux, _, _) = decode_src2_and_cond(w, p, limm)?;
            Ok(InsnKind::Lr { dst, aux })
        }
        0x2b => {
            if set_flags || p == 0b11 {
                return Err(format!(
                    "illegal SR encoding (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
            let value = limm.resolve_reg(reg_b(w))?;
            let (aux, _, _) = decode_src2_and_cond(w, p, limm)?;
            Ok(InsnKind::Sr { value, aux })
        }
        0x2f => decode_sop_04(w, p, set_flags, pc, limm),
        _ => Err(format!(
            "unknown 0x04 sub-opcode 0x{sub:02x} (word 0x{w:08x}) at PC 0x{pc:08x}"
        )),
    }
}

fn decode_sop_04<B: Bus>(
    w: u32,
    p: u8,
    set_flags: bool,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    if p > 0b01 {
        return Err(format!(
            "illegal 0x04 SOP operand mode P={p} (word 0x{w:08x}) at PC 0x{pc:08x}"
        ));
    }
    let sub2 = (w & 0x3f) as u8;
    if sub2 == 0x3f {
        // ZOP: `b` field is sub-opcode3.
        if set_flags {
            return Err(format!(
                "illegal 0x04 ZOP with F=1 (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
        let sub3 = reg_b(w).index() as u8;
        return match sub3 {
            0x01 => {
                let src = if p == 0 {
                    limm.resolve_reg(reg_c(w))?
                } else {
                    SrcOperand::Imm(u6_field(w))
                };
                Ok(InsnKind::Sleep { src })
            }
            0x02 => Ok(InsnKind::Swi),
            0x03 => Ok(InsnKind::Sync),
            0x04 => Ok(InsnKind::Rtie),
            0x05 => Ok(InsnKind::Brk),
            _ => Err(format!(
                "unknown 0x04 ZOP sub-opcode 0x{sub3:02x} (word 0x{w:08x}) at PC 0x{pc:08x}"
            )),
        };
    }

    if sub2 == 0x0c {
        // EX<.di> b, [c] / b, [u6] / b, [limm] (F bit is Di).
        let b = reg_b(w);
        if !b.is_writable_load() {
            return Err(format!(
                "illegal EX register r{} (word 0x{w:08x}) at PC 0x{pc:08x}",
                b.index()
            ));
        }
        let addr = if p == 0 {
            limm.resolve_reg(reg_c(w))?
        } else {
            SrcOperand::Imm(u6_field(w))
        };
        return Ok(InsnKind::Ex { reg: b, addr });
    }

    let op = match sub2 {
        0x00 => SingleOp::Asl1,
        0x01 => SingleOp::Asr1,
        0x02 => SingleOp::Lsr1,
        0x03 => SingleOp::Ror1,
        0x04 => SingleOp::Rrc1,
        0x05 => SingleOp::Sexb,
        0x06 => SingleOp::Sexw,
        0x07 => SingleOp::Extb,
        0x08 => SingleOp::Extw,
        0x09 => SingleOp::Abs,
        0x0a => SingleOp::Not,
        0x0b => SingleOp::Rlc1,
        _ => {
            return Err(format!(
                "unknown 0x04 SOP sub-opcode 0x{sub2:02x} (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
    };
    let dst = decode_general_dst(reg_b(w), pc)?;
    let src = if p == 0 {
        limm.resolve_reg(reg_c(w))?
    } else {
        SrcOperand::Imm(u6_field(w))
    };
    Ok(InsnKind::Single {
        op,
        dst,
        src,
        cond: CondCode::Al,
        set_flags,
    })
}

fn decode_ext_05<B: Bus>(
    w: u32,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    let sub = ((w >> 16) & 0x3f) as u8;
    let p = ((w >> 22) & 0x3) as u8;
    let set_flags = ((w >> 15) & 1) != 0;

    if sub == 0x2f {
        if p > 0b01 {
            return Err(format!(
                "illegal 0x05 SOP operand mode P={p} (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
        let sub2 = (w & 0x3f) as u8;
        let op = match sub2 {
            0x00 => SingleOp::Swap,
            0x01 => SingleOp::Norm,
            0x02 => SingleOp::Sat16,
            0x03 => SingleOp::Rnd16,
            0x04 => SingleOp::Abssw,
            0x05 => SingleOp::Abss,
            0x06 => SingleOp::Negsw,
            0x07 => SingleOp::Negs,
            0x08 => SingleOp::Normw,
            _ => {
                return Err(format!(
                    "unknown 0x05 SOP sub-opcode 0x{sub2:02x} (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
        };
        let dst = decode_general_dst(reg_b(w), pc)?;
        let src = if p == 0 {
            limm.resolve_reg(reg_c(w))?
        } else {
            SrcOperand::Imm(u6_field(w))
        };
        return Ok(InsnKind::Single {
            op,
            dst,
            src,
            cond: CondCode::Al,
            set_flags,
        });
    }

    if sub == 0x04 || sub == 0x05 {
        // MUL64 / MULU64 write MLO/MMID/MHI, never `a` or `b`.
        if set_flags {
            return Err(format!(
                "illegal MUL64/MULU64 with F=1 (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
        let op = if sub == 0x04 {
            AluOp::Mul64
        } else {
            AluOp::Mulu64
        };
        let lhs = limm.resolve_reg(reg_b(w))?;
        let (rhs, cond, _) = decode_src2_and_cond(w, p, limm)?;
        return Ok(InsnKind::Alu {
            op,
            dst: None,
            lhs,
            rhs,
            cond,
            set_flags: false,
        });
    }

    let op = match sub {
        0x00 => AluOp::Asl,
        0x01 => AluOp::Lsr,
        0x02 => AluOp::Asr,
        0x03 => AluOp::Ror,
        0x06 => AluOp::Adds,
        0x07 => AluOp::Subs,
        0x08 => {
            if set_flags {
                return Err(format!(
                    "illegal DIVAW with F=1 (word 0x{w:08x}) at PC 0x{pc:08x}"
                ));
            }
            AluOp::Divaw
        }
        0x0a => AluOp::Asls,
        0x0b => AluOp::Asrs,
        0x28 => AluOp::Addsdw,
        0x29 => AluOp::Subsdw,
        _ => {
            return Err(format!(
                "unknown 0x05 extension sub-opcode 0x{sub:02x} (word 0x{w:08x}) at PC 0x{pc:08x}"
            ));
        }
    };
    let (dst, lhs, rhs, cond) = decode_alu3_operands(w, p, pc, limm)?;
    Ok(InsnKind::Alu {
        op,
        dst,
        lhs,
        rhs,
        cond,
        set_flags,
    })
}

fn decode_16<B: Bus>(
    h: u16,
    major: u8,
    pc: u32,
    limm: &mut LimmLoader<'_, B>,
) -> Result<InsnKind, String> {
    let b = CoreReg::from_short(((h >> 8) & 0x7) as u8);
    let c = CoreReg::from_short(((h >> 5) & 0x7) as u8);
    let a = CoreReg::from_short((h & 0x7) as u8);

    match major {
        // 0x0C: LD_S / LDB_S / LDW_S / ADD_S a, b, c
        0x0c => match (h >> 3) & 0x3 {
            0b00 => Ok(InsnKind::Load {
                dst: Some(a),
                base: SrcOperand::Reg(b),
                writeback_base: None,
                offset: SrcOperand::Reg(c),
                size: MemSize::Word,
                sign_extend: false,
                addr_mode: AddrMode::Normal,
            }),
            0b01 => Ok(InsnKind::Load {
                dst: Some(a),
                base: SrcOperand::Reg(b),
                writeback_base: None,
                offset: SrcOperand::Reg(c),
                size: MemSize::Byte,
                sign_extend: false,
                addr_mode: AddrMode::Normal,
            }),
            0b10 => Ok(InsnKind::Load {
                dst: Some(a),
                base: SrcOperand::Reg(b),
                writeback_base: None,
                offset: SrcOperand::Reg(c),
                size: MemSize::Half,
                sign_extend: false,
                addr_mode: AddrMode::Normal,
            }),
            _ => Ok(InsnKind::Alu {
                op: AluOp::Add,
                dst: Some(a),
                lhs: SrcOperand::Reg(b),
                rhs: SrcOperand::Reg(c),
                cond: CondCode::Al,
                set_flags: false,
            }),
        },

        // 0x0D: ADD_S / SUB_S / ASL_S / ASR_S c, b, u3
        0x0d => {
            let op = match (h >> 3) & 0x3 {
                0b00 => AluOp::Add,
                0b01 => AluOp::Sub,
                0b10 => AluOp::Asl,
                _ => AluOp::Asr,
            };
            Ok(InsnKind::Alu {
                op,
                dst: Some(c),
                lhs: SrcOperand::Reg(b),
                rhs: SrcOperand::Imm((h & 0x7) as u32),
                cond: CondCode::Al,
                set_flags: false,
            })
        }

        // 0x0E: ADD_S / MOV_S / CMP_S with 6-bit high register `h`
        0x0e => {
            let h_reg = CoreReg::from_u6((((h & 0x7) << 3) | ((h >> 5) & 0x7)) as u8);
            match (h >> 3) & 0x3 {
                0b00 => Ok(InsnKind::Alu {
                    op: AluOp::Add,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: limm.resolve_reg(h_reg)?,
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0b01 => Ok(InsnKind::Single {
                    op: SingleOp::Mov,
                    dst: Some(b),
                    src: limm.resolve_reg(h_reg)?,
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0b10 => Ok(InsnKind::FlagCompare {
                    op: FlagCompareOp::Cmp,
                    lhs: SrcOperand::Reg(b),
                    rhs: limm.resolve_reg(h_reg)?,
                    cond: CondCode::Al,
                }),
                _ => {
                    let dst = decode_general_dst(h_reg, pc)?;
                    Ok(InsnKind::Single {
                        op: SingleOp::Mov,
                        dst,
                        src: SrcOperand::Reg(b),
                        cond: CondCode::Al,
                        set_flags: false,
                    })
                }
            }
        }

        // 0x0F: General 16-bit operations / SOPs / ZOPs
        0x0f => decode_general_16_0f(h, b, c, pc),

        // 0x10..=0x13: Load with offset
        0x10 => Ok(InsnKind::Load {
            dst: Some(c),
            base: SrcOperand::Reg(b),
            writeback_base: None,
            offset: SrcOperand::Imm(((h & 0x1f) as u32) << 2),
            size: MemSize::Word,
            sign_extend: false,
            addr_mode: AddrMode::Normal,
        }),
        0x11 => Ok(InsnKind::Load {
            dst: Some(c),
            base: SrcOperand::Reg(b),
            writeback_base: None,
            offset: SrcOperand::Imm((h & 0x1f) as u32),
            size: MemSize::Byte,
            sign_extend: false,
            addr_mode: AddrMode::Normal,
        }),
        0x12 => Ok(InsnKind::Load {
            dst: Some(c),
            base: SrcOperand::Reg(b),
            writeback_base: None,
            offset: SrcOperand::Imm(((h & 0x1f) as u32) << 1),
            size: MemSize::Half,
            sign_extend: false,
            addr_mode: AddrMode::Normal,
        }),
        0x13 => Ok(InsnKind::Load {
            dst: Some(c),
            base: SrcOperand::Reg(b),
            writeback_base: None,
            offset: SrcOperand::Imm(((h & 0x1f) as u32) << 1),
            size: MemSize::Half,
            sign_extend: true,
            addr_mode: AddrMode::Normal,
        }),

        // 0x14..=0x16: Store with offset
        0x14 => Ok(InsnKind::Store {
            value: SrcOperand::Reg(c),
            base: SrcOperand::Reg(b),
            writeback_base: None,
            offset: SrcOperand::Imm(((h & 0x1f) as u32) << 2),
            size: MemSize::Word,
            addr_mode: AddrMode::Normal,
        }),
        0x15 => Ok(InsnKind::Store {
            value: SrcOperand::Reg(c),
            base: SrcOperand::Reg(b),
            writeback_base: None,
            offset: SrcOperand::Imm((h & 0x1f) as u32),
            size: MemSize::Byte,
            addr_mode: AddrMode::Normal,
        }),
        0x16 => Ok(InsnKind::Store {
            value: SrcOperand::Reg(c),
            base: SrcOperand::Reg(b),
            writeback_base: None,
            offset: SrcOperand::Imm(((h & 0x1f) as u32) << 1),
            size: MemSize::Half,
            addr_mode: AddrMode::Normal,
        }),

        // 0x17: Shift / SUB / Bit immediate u5
        0x17 => {
            let u5 = (h & 0x1f) as u32;
            match (h >> 5) & 0x7 {
                0x0 => Ok(InsnKind::Alu {
                    op: AluOp::Asl,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0x1 => Ok(InsnKind::Alu {
                    op: AluOp::Lsr,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0x2 => Ok(InsnKind::Alu {
                    op: AluOp::Asr,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0x3 => Ok(InsnKind::Alu {
                    op: AluOp::Sub,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0x4 => Ok(InsnKind::Alu {
                    op: AluOp::Bset,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0x5 => Ok(InsnKind::Alu {
                    op: AluOp::Bclr,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                0x6 => Ok(InsnKind::Alu {
                    op: AluOp::Bmsk,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
                _ => Ok(InsnKind::FlagCompare {
                    op: FlagCompareOp::Btst,
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u5),
                    cond: CondCode::Al,
                }),
            }
        }

        // 0x18: SP-based instructions
        0x18 => decode_sp_16_18(h, b, pc),

        // 0x19: GP-relative load / add
        0x19 => {
            let s9 = (h & 0x1ff) as u32;
            match (h >> 9) & 0x3 {
                0b00 => Ok(InsnKind::Load {
                    dst: Some(CoreReg::R0),
                    base: SrcOperand::Reg(CoreReg::GP),
                    writeback_base: None,
                    offset: SrcOperand::Imm(sign_extend(s9 << 2, 11) as u32),
                    size: MemSize::Word,
                    sign_extend: false,
                    addr_mode: AddrMode::Normal,
                }),
                0b01 => Ok(InsnKind::Load {
                    dst: Some(CoreReg::R0),
                    base: SrcOperand::Reg(CoreReg::GP),
                    writeback_base: None,
                    offset: SrcOperand::Imm(sign_extend(s9, 9) as u32),
                    size: MemSize::Byte,
                    sign_extend: false,
                    addr_mode: AddrMode::Normal,
                }),
                0b10 => Ok(InsnKind::Load {
                    dst: Some(CoreReg::R0),
                    base: SrcOperand::Reg(CoreReg::GP),
                    writeback_base: None,
                    offset: SrcOperand::Imm(sign_extend(s9 << 1, 10) as u32),
                    size: MemSize::Half,
                    sign_extend: false,
                    addr_mode: AddrMode::Normal,
                }),
                _ => Ok(InsnKind::Alu {
                    op: AluOp::Add,
                    dst: Some(CoreReg::R0),
                    lhs: SrcOperand::Reg(CoreReg::GP),
                    rhs: SrcOperand::Imm(sign_extend(s9 << 2, 11) as u32),
                    cond: CondCode::Al,
                    set_flags: false,
                }),
            }
        }

        // 0x1A: LD_S b, [PCL, u10]
        0x1a => Ok(InsnKind::Load {
            dst: Some(b),
            base: SrcOperand::Reg(CoreReg::PCL),
            writeback_base: None,
            offset: SrcOperand::Imm(((h & 0xff) as u32) << 2),
            size: MemSize::Word,
            sign_extend: false,
            addr_mode: AddrMode::Normal,
        }),

        // 0x1B: MOV_S b, u8
        0x1b => Ok(InsnKind::Single {
            op: SingleOp::Mov,
            dst: Some(b),
            src: SrcOperand::Imm((h & 0xff) as u32),
            cond: CondCode::Al,
            set_flags: false,
        }),

        // 0x1C: ADD_S / CMP_S b, u7
        0x1c => {
            let u7 = (h & 0x7f) as u32;
            if ((h >> 7) & 1) == 0 {
                Ok(InsnKind::Alu {
                    op: AluOp::Add,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u7),
                    cond: CondCode::Al,
                    set_flags: false,
                })
            } else {
                Ok(InsnKind::FlagCompare {
                    op: FlagCompareOp::Cmp,
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Imm(u7),
                    cond: CondCode::Al,
                })
            }
        }

        // 0x1D: BREQ_S / BRNE_S b, 0, s8
        0x1d => {
            let op = if ((h >> 7) & 1) == 0 {
                BranchCmpOp::Eq
            } else {
                BranchCmpOp::Ne
            };
            let offset = sign_extend(((h & 0x7f) as u32) << 1, 8);
            Ok(InsnKind::BranchCmp {
                op,
                lhs: SrcOperand::Reg(b),
                rhs: SrcOperand::Imm(0),
                offset,
                delay: false,
            })
        }

        // 0x1E: Bcc_S s10 / s7
        0x1e => match (h >> 9) & 0x3 {
            0b00 => Ok(InsnKind::Branch {
                offset: sign_extend(((h & 0x1ff) as u32) << 1, 10),
                cond: CondCode::Al,
                delay: false,
                link: false,
            }),
            0b01 => Ok(InsnKind::Branch {
                offset: sign_extend(((h & 0x1ff) as u32) << 1, 10),
                cond: CondCode::Eq,
                delay: false,
                link: false,
            }),
            0b10 => Ok(InsnKind::Branch {
                offset: sign_extend(((h & 0x1ff) as u32) << 1, 10),
                cond: CondCode::Ne,
                delay: false,
                link: false,
            }),
            _ => {
                let cond = match (h >> 6) & 0x7 {
                    0x0 => CondCode::Gt,
                    0x1 => CondCode::Ge,
                    0x2 => CondCode::Lt,
                    0x3 => CondCode::Le,
                    0x4 => CondCode::Hi,
                    0x5 => CondCode::Cc, // BHS_S
                    0x6 => CondCode::Cs, // BLO_S
                    _ => CondCode::Ls,
                };
                Ok(InsnKind::Branch {
                    offset: sign_extend(((h & 0x3f) as u32) << 1, 7),
                    cond,
                    delay: false,
                    link: false,
                })
            }
        },

        // 0x1F: BL_S s13
        0x1f => Ok(InsnKind::Branch {
            offset: sign_extend(((h & 0x7ff) as u32) << 2, 13),
            cond: CondCode::Al,
            delay: false,
            link: true,
        }),

        _ => unreachable!(),
    }
}

fn decode_general_16_0f(h: u16, b: CoreReg, c: CoreReg, pc: u32) -> Result<InsnKind, String> {
    let sub = (h & 0x1f) as u8;
    match sub {
        0x00 => {
            let sub2 = ((h >> 5) & 0x7) as u8;
            match sub2 {
                0x0 => Ok(InsnKind::Jump {
                    target: SrcOperand::Reg(b),
                    restore_status: None,
                    cond: CondCode::Al,
                    delay: false,
                    link: false,
                }),
                0x1 => Ok(InsnKind::Jump {
                    target: SrcOperand::Reg(b),
                    restore_status: None,
                    cond: CondCode::Al,
                    delay: true,
                    link: false,
                }),
                0x2 => Ok(InsnKind::Jump {
                    target: SrcOperand::Reg(b),
                    restore_status: None,
                    cond: CondCode::Al,
                    delay: false,
                    link: true,
                }),
                0x3 => Ok(InsnKind::Jump {
                    target: SrcOperand::Reg(b),
                    restore_status: None,
                    cond: CondCode::Al,
                    delay: true,
                    link: true,
                }),
                0x6 => Ok(InsnKind::Alu {
                    op: AluOp::Sub,
                    dst: Some(b),
                    lhs: SrcOperand::Reg(b),
                    rhs: SrcOperand::Reg(b),
                    cond: CondCode::Ne,
                    set_flags: false,
                }),
                0x7 => {
                    let sub3 = ((h >> 8) & 0x7) as u8;
                    match sub3 {
                        0x0 => Ok(InsnKind::Nop),
                        0x1 => Err(format!(
                            "unimplemented instruction UNIMP_S (0x{h:04x}) at PC 0x{pc:08x}"
                        )),
                        0x4 => Ok(InsnKind::Jump {
                            target: SrcOperand::Reg(CoreReg::BLINK),
                            restore_status: None,
                            cond: CondCode::Eq,
                            delay: false,
                            link: false,
                        }),
                        0x5 => Ok(InsnKind::Jump {
                            target: SrcOperand::Reg(CoreReg::BLINK),
                            restore_status: None,
                            cond: CondCode::Ne,
                            delay: false,
                            link: false,
                        }),
                        0x6 => Ok(InsnKind::Jump {
                            target: SrcOperand::Reg(CoreReg::BLINK),
                            restore_status: None,
                            cond: CondCode::Al,
                            delay: false,
                            link: false,
                        }),
                        0x7 => Ok(InsnKind::Jump {
                            target: SrcOperand::Reg(CoreReg::BLINK),
                            restore_status: None,
                            cond: CondCode::Al,
                            delay: true,
                            link: false,
                        }),
                        _ => Err(format!(
                            "unknown 0x0F ZOP sub-opcode 0x{sub3:x} (0x{h:04x}) at PC 0x{pc:08x}"
                        )),
                    }
                }
                _ => Err(format!(
                    "unknown 0x0F SOP sub-opcode 0x{sub2:x} (0x{h:04x}) at PC 0x{pc:08x}"
                )),
            }
        }
        0x02 => Ok(InsnKind::Alu {
            op: AluOp::Sub,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x04 => Ok(InsnKind::Alu {
            op: AluOp::And,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x05 => Ok(InsnKind::Alu {
            op: AluOp::Or,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x06 => Ok(InsnKind::Alu {
            op: AluOp::Bic,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x07 => Ok(InsnKind::Alu {
            op: AluOp::Xor,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x0b => Ok(InsnKind::FlagCompare {
            op: FlagCompareOp::Tst,
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
        }),
        0x0c => Ok(InsnKind::Alu {
            op: AluOp::Mul64,
            dst: None,
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x0d => Ok(InsnKind::Single {
            op: SingleOp::Sexb,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x0e => Ok(InsnKind::Single {
            op: SingleOp::Sexw,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x0f => Ok(InsnKind::Single {
            op: SingleOp::Extb,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x10 => Ok(InsnKind::Single {
            op: SingleOp::Extw,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x11 => Ok(InsnKind::Single {
            op: SingleOp::Abs,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x12 => Ok(InsnKind::Single {
            op: SingleOp::Not,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x13 => Ok(InsnKind::Single {
            op: SingleOp::Neg,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x14 => Ok(InsnKind::Alu {
            op: AluOp::Add1,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x15 => Ok(InsnKind::Alu {
            op: AluOp::Add2,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x16 => Ok(InsnKind::Alu {
            op: AluOp::Add3,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x18 => Ok(InsnKind::Alu {
            op: AluOp::Asl,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x19 => Ok(InsnKind::Alu {
            op: AluOp::Lsr,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x1a => Ok(InsnKind::Alu {
            op: AluOp::Asr,
            dst: Some(b),
            lhs: SrcOperand::Reg(b),
            rhs: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x1b => Ok(InsnKind::Single {
            op: SingleOp::Asl1,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x1c => Ok(InsnKind::Single {
            op: SingleOp::Asr1,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x1d => Ok(InsnKind::Single {
            op: SingleOp::Lsr1,
            dst: Some(b),
            src: SrcOperand::Reg(c),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x1e => Ok(InsnKind::Trap {
            param: ((h >> 5) & 0x3f) as u8,
        }),
        0x1f if h == 0x7fff => Ok(InsnKind::Brk),
        _ => Err(format!(
            "unknown 16-bit 0x0F sub-opcode 0x{sub:02x} (0x{h:04x}) at PC 0x{pc:08x}"
        )),
    }
}

fn decode_sp_16_18(h: u16, b: CoreReg, pc: u32) -> Result<InsnKind, String> {
    let sub = ((h >> 5) & 0x7) as u8;
    let u5 = (h & 0x1f) as u8;
    let u7 = (u5 as u32) << 2;

    match sub {
        0x0 => Ok(InsnKind::Load {
            dst: Some(b),
            base: SrcOperand::Reg(CoreReg::SP),
            writeback_base: None,
            offset: SrcOperand::Imm(u7),
            size: MemSize::Word,
            sign_extend: false,
            addr_mode: AddrMode::Normal,
        }),
        0x1 => Ok(InsnKind::Load {
            dst: Some(b),
            base: SrcOperand::Reg(CoreReg::SP),
            writeback_base: None,
            offset: SrcOperand::Imm(u7),
            size: MemSize::Byte,
            sign_extend: false,
            addr_mode: AddrMode::Normal,
        }),
        0x2 => Ok(InsnKind::Store {
            value: SrcOperand::Reg(b),
            base: SrcOperand::Reg(CoreReg::SP),
            writeback_base: None,
            offset: SrcOperand::Imm(u7),
            size: MemSize::Word,
            addr_mode: AddrMode::Normal,
        }),
        0x3 => Ok(InsnKind::Store {
            value: SrcOperand::Reg(b),
            base: SrcOperand::Reg(CoreReg::SP),
            writeback_base: None,
            offset: SrcOperand::Imm(u7),
            size: MemSize::Byte,
            addr_mode: AddrMode::Normal,
        }),
        0x4 => Ok(InsnKind::Alu {
            op: AluOp::Add,
            dst: Some(b),
            lhs: SrcOperand::Reg(CoreReg::SP),
            rhs: SrcOperand::Imm(u7),
            cond: CondCode::Al,
            set_flags: false,
        }),
        0x5 => match (h >> 8) & 0x7 {
            0x0 => Ok(InsnKind::Alu {
                op: AluOp::Add,
                dst: Some(CoreReg::SP),
                lhs: SrcOperand::Reg(CoreReg::SP),
                rhs: SrcOperand::Imm(u7),
                cond: CondCode::Al,
                set_flags: false,
            }),
            0x1 => Ok(InsnKind::Alu {
                op: AluOp::Sub,
                dst: Some(CoreReg::SP),
                lhs: SrcOperand::Reg(CoreReg::SP),
                rhs: SrcOperand::Imm(u7),
                cond: CondCode::Al,
                set_flags: false,
            }),
            raw_b => Err(format!(
                "unknown 0x18 SP add/sub sub-opcode 0x{raw_b:x} (0x{h:04x}) at PC 0x{pc:08x}"
            )),
        },
        0x6 => match u5 {
            0x01 => Ok(InsnKind::Load {
                dst: Some(b),
                base: SrcOperand::Reg(CoreReg::SP),
                writeback_base: Some(CoreReg::SP),
                offset: SrcOperand::Imm(4),
                size: MemSize::Word,
                sign_extend: false,
                addr_mode: AddrMode::PostInc,
            }),
            0x11 => Ok(InsnKind::Load {
                dst: Some(CoreReg::BLINK),
                base: SrcOperand::Reg(CoreReg::SP),
                writeback_base: Some(CoreReg::SP),
                offset: SrcOperand::Imm(4),
                size: MemSize::Word,
                sign_extend: false,
                addr_mode: AddrMode::PostInc,
            }),
            _ => Err(format!(
                "unknown 0x18 POP_S sub-opcode 0x{u5:02x} (0x{h:04x}) at PC 0x{pc:08x}"
            )),
        },
        _ => match u5 {
            0x01 => Ok(InsnKind::Store {
                value: SrcOperand::Reg(b),
                base: SrcOperand::Reg(CoreReg::SP),
                writeback_base: Some(CoreReg::SP),
                offset: SrcOperand::Imm((-4i32) as u32),
                size: MemSize::Word,
                addr_mode: AddrMode::PreInc,
            }),
            0x11 => Ok(InsnKind::Store {
                value: SrcOperand::Reg(CoreReg::BLINK),
                base: SrcOperand::Reg(CoreReg::SP),
                writeback_base: Some(CoreReg::SP),
                offset: SrcOperand::Imm((-4i32) as u32),
                size: MemSize::Word,
                addr_mode: AddrMode::PreInc,
            }),
            _ => Err(format!(
                "unknown 0x18 PUSH_S sub-opcode 0x{u5:02x} (0x{h:04x}) at PC 0x{pc:08x}"
            )),
        },
    }
}
