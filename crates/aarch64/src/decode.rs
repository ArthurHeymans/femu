//! The A64 decoder.

use femu_bus::Width;

use crate::op::{
    Access, Binary, Bitfield, Branch, Call, Exclusive, Extend, Logic, MulAdd, Offset, Op, SP,
    Shift, Unary, ZR,
};
use crate::{fp, simd};

/// Instructions in a 4 KiB page.
pub(crate) const PAGE_WORDS: usize = 1024;

/// A page of decoded instructions.
pub(crate) type Code = [Op; PAGE_WORDS];

/// The instruction cache: decoded pages by physical address.
///
/// Like the real one it does not notice stores. Software that writes code has
/// to invalidate it with `IC`. A core whose `SCTLR.I` is off fetches around it.
///
/// It is coarser than the real one: the cores share it, and it drops whole
/// pages. Code that forgets some of the lines, or the other cores, may
/// therefore work here and fail on hardware.
pub struct CodeCache {
    pages: Vec<Option<(u64, Box<Code>)>>,
}

const PAGES: usize = 1 << 12;

impl Default for CodeCache {
    fn default() -> Self {
        Self {
            pages: (0..PAGES).map(|_| None).collect(),
        }
    }
}

impl CodeCache {
    fn slot(page: u64) -> usize {
        (page ^ page >> 12) as usize & (PAGES - 1)
    }

    /// The page at `address`, which `fetch` reads if it is not here yet.
    #[inline]
    pub(crate) fn page(
        &mut self,
        address: u64,
        mut fetch: impl FnMut(u64) -> Option<u32>,
    ) -> Option<&Code> {
        let page = address >> 12;
        let slot = &mut self.pages[Self::slot(page)];
        if slot.as_ref().is_none_or(|(at, _)| *at != page) {
            fetch(address)?;
            let mut code = Box::new([Op::Undefined; PAGE_WORDS]);
            for (i, op) in code.iter_mut().enumerate() {
                *op = fetch((page << 12) + 4 * i as u64).map_or(Op::Undefined, decode);
            }
            *slot = Some((page, code));
        }
        slot.as_ref().map(|(_, code)| &**code)
    }

    pub(crate) fn invalidate(&mut self, what: Invalidate) {
        match what {
            Invalidate::All => self.pages.fill_with(|| None),
            Invalidate::Page(address) => {
                let page = address >> 12;
                let slot = &mut self.pages[Self::slot(page)];
                if slot.as_ref().is_some_and(|(at, _)| *at == page) {
                    *slot = None;
                }
            }
        }
    }
}

/// What an `IC` instruction invalidates.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Invalidate {
    All,
    /// The page around a physical address.
    Page(u64),
}

/// Fields of an instruction word.
#[derive(Clone, Copy)]
pub(crate) struct Word(pub u32);

impl Word {
    /// Bits `hi` down to `lo`.
    #[inline]
    pub fn field(self, hi: u32, lo: u32) -> u32 {
        self.0 >> lo & (u32::MAX >> (31 - (hi - lo)))
    }

    #[inline]
    pub fn bit(self, n: u32) -> bool {
        self.0 >> n & 1 != 0
    }

    pub fn signed(self, hi: u32, lo: u32) -> i32 {
        (self.0 << (31 - hi)) as i32 >> (31 - hi + lo)
    }

    /// The registers at their usual places. 31 is the zero register.
    #[inline]
    pub fn rd(self) -> u8 {
        self.field(4, 0) as u8
    }

    #[inline]
    pub fn rn(self) -> u8 {
        self.field(9, 5) as u8
    }

    #[inline]
    pub fn rm(self) -> u8 {
        self.field(20, 16) as u8
    }

    #[inline]
    pub fn ra(self) -> u8 {
        self.field(14, 10) as u8
    }

    fn matches(self, mask: u32, value: u32) -> bool {
        self.0 & mask == value
    }
}

/// Register 31 where the encoding means the stack pointer.
fn or_sp(register: u8) -> u8 {
    if register == ZR { SP } else { register }
}

pub(crate) fn decode(word: u32) -> Op {
    let w = Word(word);
    let op = match w.field(28, 25) {
        0b1000 | 0b1001 => immediate(w),
        0b1010 | 0b1011 => branch_or_system(w),
        0b0100 | 0b0110 | 0b1100 | 0b1110 => load_store(w),
        0b0101 | 0b1101 => register(w),
        0b0111 | 0b1111 => vector(w),
        _ => None,
    };
    op.unwrap_or(Op::Undefined)
}

fn vector(w: Word) -> Option<Op> {
    let run = simd::select(w).or_else(|| fp::select(w))?;
    Some(Op::Vector { run, word: w.0 })
}

/// The replicated bit pattern of a logical immediate.
pub(crate) fn logical_immediate(wide: bool, n: u32, immr: u32, imms: u32) -> Option<u64> {
    let len = 31 - (n << 6 | !imms & 0x3f).leading_zeros().min(31);
    if len < 1 || (n << 6 | !imms & 0x3f) < 2 || (!wide && n != 0) {
        return None;
    }
    let size = 1u32 << len;
    let levels = size - 1;
    let (s, r) = (imms & levels, immr & levels);
    if s == levels {
        return None;
    }
    let ones = u64::MAX >> (63 - s);
    let element_mask = u64::MAX >> (64 - size);
    let element = if r == 0 {
        ones
    } else {
        (ones >> r | ones << (size - r)) & element_mask
    };
    let mut value = element;
    let mut width = size;
    while width < 64 {
        value |= value << width;
        width *= 2;
    }
    Some(if wide { value } else { value & 0xffff_ffff })
}

fn immediate(w: Word) -> Option<Op> {
    let wide = w.bit(31);
    let (rd, rn) = (w.rd(), w.rn());
    Some(match w.field(25, 23) {
        0b000 | 0b001 => Op::Adr {
            rd,
            page: w.bit(31),
            offset: w.signed(23, 5) << 2 | w.field(30, 29) as i32,
        },
        0b010 | 0b011 => {
            if w.bit(23) {
                return None;
            }
            let imm = u64::from(w.field(21, 10)) << if w.bit(22) { 12 } else { 0 };
            let (sub, flags) = (w.bit(30), w.bit(29));
            Op::AddImm {
                wide,
                rd: if flags { rd } else { or_sp(rd) },
                rn: or_sp(rn),
                operand: if sub { !imm } else { imm },
                carry: sub,
                flags,
            }
        }
        0b100 => {
            let mask = logical_immediate(wide, w.field(22, 22), w.field(21, 16), w.field(15, 10))?;
            let op = Logic::from_bits(w.field(30, 29));
            Op::LogicImm {
                wide,
                op,
                rd: if op == Logic::Ands { rd } else { or_sp(rd) },
                rn,
                mask,
            }
        }
        0b101 => {
            let shift = 16 * w.field(22, 21) as u8;
            if !wide && shift >= 32 {
                return None;
            }
            let imm = w.field(20, 5) as u16;
            let value = u64::from(imm) << shift;
            let mask = if wide { u64::MAX } else { 0xffff_ffff };
            match w.field(30, 29) {
                0b00 => Op::MovImm {
                    rd,
                    value: !value & mask,
                },
                0b10 => Op::MovImm { rd, value },
                0b11 => Op::MovKeep {
                    wide,
                    rd,
                    shift,
                    value: imm,
                },
                _ => return None,
            }
        }
        0b110 => {
            let (rotate, top) = (w.field(21, 16) as u8, w.field(15, 10) as u8);
            if w.bit(22) != wide || !wide && (rotate | top) & 0x20 != 0 {
                return None;
            }
            Op::Bitfield {
                kind: match w.field(30, 29) {
                    0b00 => Bitfield::Signed,
                    0b01 => Bitfield::Insert,
                    0b10 => Bitfield::Unsigned,
                    _ => return None,
                },
                wide,
                rd,
                rn,
                rotate,
                top,
            }
        }
        _ => {
            let lsb = w.field(15, 10) as u8;
            if w.field(30, 29) != 0 || w.bit(22) != wide || w.bit(21) || !wide && lsb >= 32 {
                return None;
            }
            Op::Extract {
                wide,
                rd,
                rn,
                rm: w.rm(),
                lsb,
            }
        }
    })
}

fn branch_or_system(w: Word) -> Option<Op> {
    if w.matches(0x7c00_0000, 0x1400_0000) {
        return Some(Op::Branch {
            kind: if w.bit(31) {
                Branch::Call
            } else {
                Branch::Jump
            },
            offset: w.signed(25, 0) << 2,
        });
    }
    if w.matches(0x7e00_0000, 0x3400_0000) {
        return Some(Op::CompareBranch {
            wide: w.bit(31),
            nonzero: w.bit(24),
            rt: w.rd(),
            offset: w.signed(23, 5) << 2,
        });
    }
    if w.matches(0x7e00_0000, 0x3600_0000) {
        return Some(Op::TestBranch {
            bit: (w.field(31, 31) << 5 | w.field(23, 19)) as u8,
            nonzero: w.bit(24),
            rt: w.rd(),
            offset: w.signed(18, 5) << 2,
        });
    }
    if w.matches(0xff00_0010, 0x5400_0000) {
        return Some(Op::BranchIf {
            cond: w.field(3, 0) as u8,
            offset: w.signed(23, 5) << 2,
        });
    }
    if w.matches(0xff00_0000, 0xd400_0000) {
        let kind = match (w.field(23, 21), w.field(4, 0)) {
            (0, 1) => Call::Svc,
            (0, 2) => Call::Hvc,
            (0, 3) => Call::Smc,
            (1, 0) => Call::Brk,
            _ => return None,
        };
        return Some(Op::Call {
            kind,
            imm: w.field(20, 5) as u16,
        });
    }
    if w.matches(0xfe1f_fc1f, 0xd61f_0000) {
        return Some(match w.field(24, 21) {
            0b0000 | 0b0010 => Op::BranchReg {
                kind: Branch::Jump,
                rn: w.rn(),
            },
            0b0001 => Op::BranchReg {
                kind: Branch::Call,
                rn: w.rn(),
            },
            0b0100 if w.rn() == ZR => Op::ExceptionReturn,
            _ => return None,
        });
    }
    w.matches(0xffc0_0000, 0xd500_0000).then(|| system(w))?
}

fn system(w: Word) -> Option<Op> {
    let reg = w.field(20, 5) as u16;
    let rt = w.rd();
    let (op1, crn, crm, op2) = (
        w.field(18, 16),
        w.field(15, 12),
        w.field(11, 8),
        w.field(7, 5),
    );
    Some(match (w.bit(21), w.field(20, 19)) {
        (true, 2 | 3) => Op::MoveFromSystem { rt, reg },
        (false, 2 | 3) => Op::MoveToSystem { rt, reg },
        (false, 1) => Op::System { rt, reg },
        (false, 0) if rt == ZR => match (op1, crn) {
            (3, 2) => match (crm, op2) {
                (0, 2) => Op::WaitForEvent,
                (0, 3) => Op::WaitForInterrupt,
                (0, 4 | 5) => Op::SendEvent,
                _ => Op::Nop,
            },
            (3, 3) => match op2 {
                2 => Op::ClearExclusive,
                // DSB, DMB, ISB: cores see all stores in order.
                4..=6 => Op::Nop,
                _ => return None,
            },
            (_, 4) => Op::SetPstate {
                field: (op1 << 3 | op2) as u8,
                imm: crm as u8,
            },
            _ => return None,
        },
        _ => return None,
    })
}

/// How a load or store of integer registers treats the value, from its size
/// and `opc` fields. `None` in the inner option is a prefetch.
fn integer_access(size: u32, opc: u32) -> Option<Option<Access>> {
    Some(match (size, opc) {
        (_, 0) => Some(Access::Store),
        (_, 1) => Some(Access::Load),
        (0..=2, 2) => Some(Access::LoadSigned { wide: true }),
        (0 | 1, 3) => Some(Access::LoadSigned { wide: false }),
        (3, 2) => None,
        _ => return None,
    })
}

fn width(size: u32) -> Width {
    match size {
        0 => Width::B1,
        1 => Width::B2,
        2 => Width::B4,
        _ => Width::B8,
    }
}

fn load_store(w: Word) -> Option<Op> {
    let vector = w.bit(26);
    match (w.field(29, 28), w.field(25, 23)) {
        (0b00, _) if !vector => exclusive(w),
        (0b00, 0b000..=0b011) => Some(Op::VectorStructure(w.0)),
        (0b01, 0b000 | 0b001) => literal(w),
        (0b10, 0b000..=0b011) => pair(w),
        (0b11, _) => single(w),
        _ => None,
    }
}

fn exclusive(w: Word) -> Option<Op> {
    let load = w.bit(22);
    let (rt, rt2, rn, status) = (w.rd(), w.ra(), or_sp(w.rn()), w.rm());
    if w.field(25, 24) != 0 {
        return None;
    }
    let access = if load { Access::Load } else { Access::Store };
    Some(match (w.bit(23), w.bit(21)) {
        // LDAR, STLR and their LORegion forms.
        (true, false) => Op::LoadStore {
            access,
            width: width(w.field(31, 30)),
            rt,
            rn,
            offset: Offset::Immediate(0),
        },
        (false, pair) => {
            if pair && !w.bit(31) {
                return None;
            }
            Op::Exclusive {
                kind: if load {
                    Exclusive::Load
                } else {
                    Exclusive::Store { status }
                },
                width: width(w.field(31, 30)),
                rt,
                rt2: pair.then_some(rt2),
                rn,
            }
        }
        // CAS came with ARMv8.1.
        _ => return None,
    })
}

fn literal(w: Word) -> Option<Op> {
    let (rt, offset) = (w.rd(), w.signed(23, 5) << 2);
    if w.bit(26) {
        let size = w.field(31, 30) as u8 + 2;
        return (size < 5).then_some(Op::VectorLiteral { size, rt, offset });
    }
    let (width, access) = match w.field(31, 30) {
        0 => (Width::B4, Access::Load),
        1 => (Width::B8, Access::Load),
        2 => (Width::B4, Access::LoadSigned { wide: true }),
        _ => return Some(Op::Nop),
    };
    Some(Op::LoadLiteral {
        access,
        width,
        rt,
        offset,
    })
}

fn pair(w: Word) -> Option<Op> {
    let load = w.bit(22);
    let (rt, rt2, rn) = (w.rd(), w.ra(), or_sp(w.rn()));
    let opc = w.field(31, 30);
    let index = |scale: u32| {
        let imm = w.signed(21, 15) << scale;
        match w.field(24, 23) {
            1 => Offset::PostIndex(imm),
            3 => Offset::PreIndex(imm),
            _ => Offset::Immediate(imm),
        }
    };
    if w.bit(26) {
        let size = opc + 2;
        return (size < 5).then(|| Op::VectorPair {
            load,
            size: size as u8,
            rt,
            rt2,
            rn,
            offset: index(size),
        });
    }
    let (width, access) = match (opc, load) {
        (0, true) => (Width::B4, Access::Load),
        (0, false) => (Width::B4, Access::Store),
        (1, true) => (Width::B4, Access::LoadSigned { wide: true }),
        (2, true) => (Width::B8, Access::Load),
        (2, false) => (Width::B8, Access::Store),
        _ => return None,
    };
    Some(Op::Pair {
        access,
        width,
        rt,
        rt2,
        rn,
        offset: index(width.bytes().ilog2()),
    })
}

fn single(w: Word) -> Option<Op> {
    let (size, opc) = (w.field(31, 30), w.field(23, 22));
    let (rt, rn) = (w.rd(), or_sp(w.rn()));
    // SIMD registers go up to 16 bytes, which borrows a bit of `opc`.
    let scale = if w.bit(26) && opc & 2 != 0 {
        if size != 0 {
            return None;
        }
        4
    } else {
        size
    };
    let imm9 = w.signed(20, 12);
    let offset = if w.bit(24) {
        Offset::Immediate((w.field(21, 10) << scale) as i32)
    } else {
        match (w.bit(21), w.field(11, 10)) {
            (false, 0) => Offset::Immediate(imm9),
            (false, 1) => Offset::PostIndex(imm9),
            (false, 2) => Offset::Unprivileged(imm9),
            (false, _) => Offset::PreIndex(imm9),
            (true, 2) => {
                if !w.bit(14) {
                    return None;
                }
                Offset::Register {
                    rm: w.rm(),
                    extend: Extend::from_bits(w.field(15, 13)),
                    shift: if w.bit(12) { scale as u8 } else { 0 },
                }
            }
            // Atomics came with ARMv8.1.
            _ => return None,
        }
    };
    if w.bit(26) {
        return Some(Op::VectorLoadStore {
            load: opc & 1 != 0,
            size: scale as u8,
            rt,
            rn,
            offset,
        });
    }
    Some(match integer_access(size, opc)? {
        None => Op::Nop,
        Some(access) => Op::LoadStore {
            access,
            width: width(size),
            rt,
            rn,
            offset,
        },
    })
}

fn register(w: Word) -> Option<Op> {
    let wide = w.bit(31);
    let (rd, rn, rm) = (w.rd(), w.rn(), w.rm());
    let (sub, flags) = (w.bit(30), w.bit(29));
    let amount = w.field(15, 10) as u8;
    Some(match (w.bit(28), w.field(24, 21)) {
        (false, 0b0000..=0b0111) => {
            if !wide && amount >= 32 {
                return None;
            }
            Op::LogicShifted {
                wide,
                op: Logic::from_bits(w.field(30, 29)),
                invert: w.bit(21),
                rd,
                rn,
                rm,
                shift: Shift::from_bits(w.field(23, 22)),
                amount,
            }
        }
        (false, 0b1000 | 0b1010 | 0b1100) => {
            if !wide && amount >= 32 {
                return None;
            }
            Op::AddShifted {
                wide,
                sub,
                flags,
                rd,
                rn,
                rm,
                shift: Shift::from_bits(w.field(23, 22)),
                amount,
            }
        }
        (false, 0b1001) if w.field(12, 10) <= 4 => Op::AddExtended {
            wide,
            sub,
            flags,
            rd: if flags { rd } else { or_sp(rd) },
            rn: or_sp(rn),
            rm,
            extend: Extend::from_bits(w.field(15, 13)),
            shift: w.field(12, 10) as u8,
        },
        (true, 0b0000) if amount == 0 => Op::AddCarry {
            wide,
            sub,
            flags,
            rd,
            rn,
            rm,
        },
        (true, 0b0010) if flags && !w.bit(10) && !w.bit(4) => Op::CompareIf {
            wide,
            sub,
            rn,
            operand: if w.bit(11) { Err(rm) } else { Ok(rm) },
            cond: w.field(15, 12) as u8,
            nzcv: w.field(3, 0) as u8,
        },
        (true, 0b0100) if !flags && !w.bit(11) => Op::Select {
            wide,
            rd,
            rn,
            rm,
            cond: w.field(15, 12) as u8,
            invert: w.bit(30),
            increment: w.bit(10),
        },
        (true, 0b0110) if !flags => {
            if w.bit(30) {
                unary(w, wide)?
            } else {
                binary(w, wide)?
            }
        }
        (true, 0b1000..=0b1111) => mul_add(w, wide)?,
        _ => return None,
    })
}

fn unary(w: Word, wide: bool) -> Option<Op> {
    if w.rm() != 0 {
        return None;
    }
    let op = match (w.field(15, 10), wide) {
        (0, _) => Unary::ReverseBits,
        (1, _) => Unary::ReverseBytes16,
        (2, true) => Unary::ReverseBytes32,
        (2, false) | (3, true) => Unary::ReverseBytes,
        (4, _) => Unary::LeadingZeros,
        (5, _) => Unary::LeadingSigns,
        _ => return None,
    };
    Some(Op::Unary {
        op,
        wide,
        rd: w.rd(),
        rn: w.rn(),
    })
}

fn binary(w: Word, wide: bool) -> Option<Op> {
    let opcode = w.field(15, 10);
    let op = match opcode {
        2 => Binary::UnsignedDivide,
        3 => Binary::SignedDivide,
        8..=11 => Binary::Shift(Shift::from_bits(opcode)),
        16..=23 if (opcode & 3 == 3) == wide => Binary::Crc32 {
            width: width(opcode & 3),
            castagnoli: opcode & 4 != 0,
        },
        _ => return None,
    };
    Some(Op::Binary {
        op,
        wide,
        rd: w.rd(),
        rn: w.rn(),
        rm: w.rm(),
    })
}

fn mul_add(w: Word, wide: bool) -> Option<Op> {
    if w.field(30, 29) != 0 {
        return None;
    }
    let sub = w.bit(15);
    let op = match (w.field(23, 21), wide) {
        (0b000, _) => MulAdd::Low,
        (0b001, true) => MulAdd::Long { signed: true },
        (0b101, true) => MulAdd::Long { signed: false },
        (0b010, true) if !sub && w.ra() == ZR => MulAdd::High { signed: true },
        (0b110, true) if !sub && w.ra() == ZR => MulAdd::High { signed: false },
        _ => return None,
    };
    Some(Op::MulAdd {
        op,
        wide,
        sub,
        rd: w.rd(),
        rn: w.rn(),
        rm: w.rm(),
        ra: w.ra(),
    })
}
