use std::fmt;

use femu_bus::Width;
use iced_x86::{Decoder, DecoderOptions, Formatter, Instruction, NasmFormatter};

use crate::alu::{DF, IF};
use crate::{gpr, seg};

/// Everything outside the processor that an instruction can reach.
pub trait Env {
    fn mem_read(&mut self, addr: u64, width: Width) -> u64;

    fn mem_write(&mut self, addr: u64, width: Width, value: u64);

    /// Fills `buf` with code bytes. Override to skip per-byte dispatch.
    fn fetch(&mut self, addr: u64, buf: &mut [u8]) {
        for (i, byte) in buf.iter_mut().enumerate() {
            *byte = self.mem_read(addr.wrapping_add(i as u64), Width::B1) as u8;
        }
    }

    fn io_read(&mut self, port: u16, width: Width) -> u64;

    fn io_write(&mut self, port: u16, width: Width, value: u64);

    /// EAX, EBX, ECX and EDX for a CPUID leaf.
    fn cpuid(&mut self, leaf: u32, subleaf: u32) -> [u32; 4];

    /// `None` makes the instruction raise a general protection fault.
    fn rdmsr(&mut self, index: u32) -> Option<u64>;

    /// `None` makes the instruction raise a general protection fault.
    fn wrmsr(&mut self, index: u32, value: u64) -> Option<()>;

    fn rdtsc(&mut self) -> u64;

    /// CR0 changed. The cache-disable bit matters to a machine that models
    /// what the cache holds.
    fn cr0_written(&mut self, _cr0: u64) {}
}

/// A segment register with its hidden descriptor cache.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Segment {
    pub selector: u16,
    pub base: u64,
    /// Kept as loaded; accesses are not checked against it.
    pub limit: u32,
    /// The D/B bit: 32-bit default operand size for code, 32-bit stack
    /// pointer for a stack segment.
    pub big: bool,
    /// The L bit: 64-bit code segment in long mode.
    pub long: bool,
}

/// GDTR or IDTR.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Table {
    pub base: u64,
    pub limit: u16,
}

/// An exception raised by the instruction being executed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    DivideError,
    InvalidOpcode,
    NotPresent(u16),
    StackSegment(u16),
    GeneralProtection(u16),
}

impl Fault {
    pub const fn vector(self) -> u8 {
        match self {
            Self::DivideError => 0,
            Self::InvalidOpcode => 6,
            Self::NotPresent(_) => 11,
            Self::StackSegment(_) => 12,
            Self::GeneralProtection(_) => 13,
        }
    }

    pub const fn error_code(self) -> Option<u16> {
        match self {
            Self::DivideError | Self::InvalidOpcode => None,
            Self::NotPresent(code) | Self::StackSegment(code) | Self::GeneralProtection(code) => {
                Some(code)
            }
        }
    }
}

/// Why an instruction did not complete. Register state is what it was before
/// the instruction started.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Trap {
    /// Hardware would now enter the handler; [`Cpu::deliver`] does that.
    Fault(Fault),
    /// The interpreter has no semantics for this instruction or feature.
    Unimplemented(String),
}

impl From<Fault> for Trap {
    fn from(fault: Fault) -> Self {
        Self::Fault(fault)
    }
}

pub(crate) type Exec<T = ()> = Result<T, Trap>;

pub(crate) fn unimplemented<T>(what: impl Into<String>) -> Exec<T> {
    Err(Trap::Unimplemented(what.into()))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// One instruction ran, or one batch of a repeated string instruction.
    Retired,
    /// HLT. The processor stays halted until [`Cpu::interrupt`].
    Halted,
}

pub(crate) const CR0_PE: u64 = 1 << 0;
pub(crate) const CR0_PG: u64 = 1 << 31;
pub(crate) const EFER_LME: u64 = 1 << 8;
pub(crate) const EFER_LMA: u64 = 1 << 10;
pub(crate) const IA32_EFER: u32 = 0xc000_0080;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cpu {
    pub gpr: [u64; 16],
    pub ip: u64,
    pub flags: u32,
    pub seg: [Segment; 6],
    pub gdtr: Table,
    pub idtr: Table,
    pub ldtr: Segment,
    pub tr: Segment,
    pub cr0: u64,
    pub cr2: u64,
    pub cr3: u64,
    pub cr4: u64,
    pub efer: u64,
    pub dr: [u64; 8],
    /// The MMX registers. Early firmware keeps values in them while there is
    /// no memory to keep them in.
    pub mm: [u64; 8],
    /// The XMM registers, also used by pre-RAM firmware as a register stack.
    pub xmm: [u128; 16],
    /// x87 FPU control and status words (for POST FPU detection).
    pub fpu_cw: u16,
    pub fpu_sw: u16,
    /// In system management mode, between an SMI and RSM.
    pub smm: bool,
    /// Where an SMI saves state and starts the handler. RESET sets it; INIT
    /// does not.
    pub smbase: u64,
    pub halted: bool,
    /// Set by an instruction that holds off interrupts until the next one has
    /// run (MOV SS, POP SS, STI).
    pub interrupt_shadow: bool,
    /// Pre-instruction state of the last retired I/O instruction, for the SMM
    /// I/O instruction restart save-state fields (`SMBASE + FF04h..FF10h`).
    pub(crate) last_io: Option<IoState>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct IoState {
    pub ip: u64,
    pub edi: u64,
    pub ecx: u64,
    pub esi: u64,
}

impl Cpu {
    /// State after RESET#. `signature` is the family/model/stepping value the
    /// processor leaves in EDX.
    pub fn reset(signature: u32) -> Self {
        let real = Segment {
            limit: 0xffff,
            ..Segment::default()
        };
        let mut cpu = Self {
            gpr: [0; 16],
            ip: 0xfff0,
            flags: 2,
            seg: [real; 6],
            gdtr: Table {
                base: 0,
                limit: 0xffff,
            },
            idtr: Table {
                base: 0,
                limit: 0xffff,
            },
            ldtr: real,
            tr: real,
            cr0: 0x6000_0010,
            cr2: 0,
            cr3: 0,
            cr4: 0,
            efer: 0,
            dr: [0, 0, 0, 0, 0, 0, 0xffff_0ff0, 0x400],
            mm: [0; 8],
            xmm: [0; 16],
            fpu_cw: 0x037f,
            fpu_sw: 0,
            smm: false,
            smbase: 0x3_0000,
            halted: false,
            interrupt_shadow: false,
            last_io: None,
        };
        cpu.gpr[gpr::DX] = u64::from(signature);
        cpu.seg[seg::CS] = Segment {
            selector: 0xf000,
            base: 0xffff_0000,
            ..real
        };
        cpu
    }

    pub fn protected(&self) -> bool {
        self.cr0 & CR0_PE != 0
    }

    /// True when IA-32e 64-bit mode is active (`EFER.LMA && CS.L`).
    pub fn long_mode(&self) -> bool {
        self.efer & EFER_LMA != 0 && self.seg[seg::CS].long
    }

    /// Default operand and address size of the running code, in bits.
    pub fn bitness(&self) -> u32 {
        if self.long_mode() {
            64
        } else if self.seg[seg::CS].big {
            32
        } else {
            16
        }
    }

    /// Linear address of the next instruction.
    pub fn pc(&self) -> u64 {
        self.linear(seg::CS, self.ip)
    }

    pub(crate) fn linear(&self, segment: usize, offset: u64) -> u64 {
        if self.long_mode() {
            match segment {
                seg::FS | seg::GS => self.seg[segment].base.wrapping_add(offset),
                _ => offset,
            }
        } else {
            self.seg[segment].base.wrapping_add(offset) & 0xffff_ffff
        }
    }

    /// Translates a linear address to a physical address through 4-level
    /// IA-32e page tables when paging is enabled in long mode.
    pub(crate) fn translate(&self, env: &mut impl Env, vaddr: u64) -> u64 {
        if self.cr0 & CR0_PG == 0 || self.efer & EFER_LMA == 0 {
            return vaddr;
        }
        const ADDR_MASK: u64 = 0x000f_ffff_ffff_f000;
        const PRESENT: u64 = 1 << 0;
        const PAGE_SIZE: u64 = 1 << 7;

        let pml4 = self.cr3 & ADDR_MASK;
        let pml4e = env.mem_read(pml4 + ((vaddr >> 39) & 0x1ff) * 8, Width::B8);
        if pml4e & PRESENT == 0 {
            return vaddr;
        }
        let pdpt = pml4e & ADDR_MASK;
        let pdpte = env.mem_read(pdpt + ((vaddr >> 30) & 0x1ff) * 8, Width::B8);
        if pdpte & PRESENT == 0 {
            return vaddr;
        }
        if pdpte & PAGE_SIZE != 0 {
            return (pdpte & 0x000f_ffff_c000_0000) | (vaddr & 0x3fff_ffff);
        }
        let pd = pdpte & ADDR_MASK;
        let pde = env.mem_read(pd + ((vaddr >> 21) & 0x1ff) * 8, Width::B8);
        if pde & PRESENT == 0 {
            return vaddr;
        }
        if pde & PAGE_SIZE != 0 {
            return (pde & 0x000f_ffff_ffe0_0000) | (vaddr & 0x1f_ffff);
        }
        let pt = pde & ADDR_MASK;
        let pte = env.mem_read(pt + ((vaddr >> 12) & 0x1ff) * 8, Width::B8);
        if pte & PRESENT == 0 {
            return vaddr;
        }
        (pte & ADDR_MASK) | (vaddr & 0xfff)
    }

    pub(crate) fn read_linear(&self, env: &mut impl Env, vaddr: u64, width: Width) -> u64 {
        let paddr = self.translate(env, vaddr);
        env.mem_read(paddr, width)
    }

    pub(crate) fn write_linear(&self, env: &mut impl Env, vaddr: u64, width: Width, value: u64) {
        let paddr = self.translate(env, vaddr);
        env.mem_write(paddr, width, value);
    }

    pub(crate) fn decode(&self, env: &mut impl Env) -> Instruction {
        let mut code = [0u8; 15];
        let paddr = self.translate(env, self.pc());
        env.fetch(paddr, &mut code);
        Decoder::with_ip(self.bitness(), &code, self.ip, DecoderOptions::NONE).decode()
    }

    /// The next instruction as text, for traces and diagnostics.
    pub fn disassemble(&self, env: &mut impl Env) -> String {
        let instr = self.decode(env);
        let mut text = String::new();
        NasmFormatter::new().format(&instr, &mut text);
        text
    }

    /// Runs one instruction.
    pub fn step(&mut self, env: &mut impl Env) -> Result<Outcome, Trap> {
        if self.halted {
            return Ok(Outcome::Halted);
        }
        let instr = self.decode(env);
        let before = self.clone();
        self.interrupt_shadow = false;
        self.last_io = None;
        self.ip = if self.long_mode() {
            self.ip.wrapping_add(instr.len() as u64)
        } else {
            (self.ip + instr.len() as u64) & 0xffff_ffff
        };
        match self.execute(env, &instr) {
            Ok(()) if self.halted => Ok(Outcome::Halted),
            Ok(()) => {
                use iced_x86::Mnemonic;
                if matches!(
                    instr.mnemonic(),
                    Mnemonic::In
                        | Mnemonic::Out
                        | Mnemonic::Insb
                        | Mnemonic::Insw
                        | Mnemonic::Insd
                        | Mnemonic::Outsb
                        | Mnemonic::Outsw
                        | Mnemonic::Outsd
                ) {
                    self.last_io = Some(IoState {
                        ip: before.ip,
                        edi: before.gpr[gpr::DI],
                        ecx: before.gpr[gpr::CX],
                        esi: before.gpr[gpr::SI],
                    });
                }
                Ok(Outcome::Retired)
            }
            Err(trap) => {
                *self = before;
                Err(match trap {
                    Trap::Unimplemented(what) => {
                        let mut text = String::new();
                        NasmFormatter::new().format(&instr, &mut text);
                        Trap::Unimplemented(format!("{what}: {text}"))
                    }
                    fault => fault,
                })
            }
        }
    }

    /// Enters the handler for a fault that [`Cpu::step`] reported.
    pub fn deliver(&mut self, env: &mut impl Env, fault: Fault) -> Result<(), Trap> {
        let before = self.clone();
        self.enter_handler(env, fault.vector(), fault.error_code(), false)
            .inspect_err(|_| *self = before)
    }

    /// Whether [`Cpu::interrupt`] would be accepted now.
    pub fn interruptible(&self) -> bool {
        self.flags & IF != 0 && !self.interrupt_shadow
    }

    /// Takes a maskable external interrupt and leaves the halted state.
    pub fn interrupt(&mut self, env: &mut impl Env, vector: u8) -> Result<(), Trap> {
        let before = self.clone();
        self.halted = false;
        self.enter_handler(env, vector, None, false)
            .inspect_err(|_| *self = before)
    }

    pub(crate) fn stack_width(&self) -> Width {
        if self.long_mode() {
            Width::B8
        } else if self.seg[seg::SS].big {
            Width::B4
        } else {
            Width::B2
        }
    }

    pub(crate) fn reg(&self, index: usize, width: Width) -> u64 {
        self.gpr[index] & width.mask()
    }

    /// Writes the low `width` bits. As on hardware, a 32-bit write clears the
    /// rest of the register and narrower writes keep it.
    pub(crate) fn set_reg(&mut self, index: usize, width: Width, value: u64) {
        let keep = match width {
            Width::B1 | Width::B2 => !width.mask(),
            Width::B4 | Width::B8 => 0,
        };
        self.gpr[index] = self.gpr[index] & keep | value & width.mask();
    }

    pub(crate) fn push(&mut self, env: &mut impl Env, width: Width, value: u64) {
        let sw = self.stack_width();
        let sp = self.reg(gpr::SP, sw).wrapping_sub(width.bytes()) & sw.mask();
        self.write_linear(env, self.linear(seg::SS, sp), width, value & width.mask());
        self.set_stack_pointer(sp);
    }

    pub(crate) fn pop(&mut self, env: &mut impl Env, width: Width) -> u64 {
        let sw = self.stack_width();
        let sp = self.reg(gpr::SP, sw);
        let value = self.read_linear(env, self.linear(seg::SS, sp), width);
        self.set_stack_pointer(sp.wrapping_add(width.bytes()));
        value
    }

    /// A 16-bit stack leaves the upper half of ESP alone.
    pub(crate) fn set_stack_pointer(&mut self, sp: u64) {
        let sw = self.stack_width();
        self.gpr[gpr::SP] = self.gpr[gpr::SP] & !sw.mask() | sp & sw.mask();
    }

    pub(crate) fn direction(&self, width: Width) -> u64 {
        if self.flags & DF != 0 {
            width.bytes().wrapping_neg()
        } else {
            width.bytes()
        }
    }
}

impl fmt::Display for Cpu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let g = |i: usize| self.gpr[i] as u32;
        writeln!(
            f,
            "eax={:08x} ebx={:08x} ecx={:08x} edx={:08x}",
            g(gpr::AX),
            g(gpr::BX),
            g(gpr::CX),
            g(gpr::DX)
        )?;
        writeln!(
            f,
            "esi={:08x} edi={:08x} ebp={:08x} esp={:08x}",
            g(gpr::SI),
            g(gpr::DI),
            g(gpr::BP),
            g(gpr::SP)
        )?;
        writeln!(
            f,
            "eip={:08x} eflags={:08x} cr0={:08x} cr4={:08x}",
            self.ip, self.flags, self.cr0, self.cr4
        )?;
        for (name, s) in ["es", "cs", "ss", "ds", "fs", "gs"].iter().zip(&self.seg) {
            writeln!(
                f,
                "{name}={:04x} base={:08x} limit={:08x} {}",
                s.selector,
                s.base,
                s.limit,
                if s.big { "32" } else { "16" }
            )?;
        }
        write!(
            f,
            "gdtr={:08x}+{:04x} idtr={:08x}+{:04x}",
            self.gdtr.base, self.gdtr.limit, self.idtr.base, self.idtr.limit
        )
    }
}
