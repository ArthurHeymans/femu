use std::fmt;

use femu_bus::Width;
use iced_x86::{Decoder, DecoderOptions, Formatter, Instruction, Mnemonic, NasmFormatter};

use crate::alu::{DF, IF};
use crate::decode::{DecodeCache, Decoded, Effect};
use crate::isa::{FeatureSet, PerfCounters, XsaveLayout};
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

    /// Called before a page walk and before an access that crosses a page,
    /// which take several accesses that must all happen or none. `true`
    /// gives the instruction up. Only the environment of a burst says so.
    fn refuse_compound(&mut self) -> bool {
        false
    }

    /// Reads memory without side effects or logging, for a processor asleep in
    /// MWAIT. False when the machine cannot watch `addr`; MWAIT then returns at
    /// once, which software has to expect anyway.
    fn peek(&mut self, _addr: u64, _buf: &mut [u8]) -> bool {
        false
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

    /// INVD or WBINVD ran: the cache drops what it holds.
    fn cache_invalidated(&mut self) {}
}

/// The cache line MONITOR armed, and a digest of what it held.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct MonitoredLine {
    addr: u64,
    digest: u64,
}

impl MonitoredLine {
    const LEN: usize = 64;

    pub(crate) fn arm(env: &mut impl Env, addr: u64) -> Option<Self> {
        let addr = addr & !(Self::LEN as u64 - 1);
        let mut line = [0u8; Self::LEN];
        env.peek(addr, &mut line).then(|| Self {
            addr,
            // FNV-1a over quadwords. Each step is a bijection, so a change to
            // any single quadword always shows.
            digest: line
                .as_chunks::<8>()
                .0
                .iter()
                .fold(0xcbf2_9ce4_8422_2325, |hash, quad| {
                    (hash ^ u64::from_le_bytes(*quad)).wrapping_mul(0x0100_0000_01b3)
                }),
        })
    }

    pub(crate) fn unchanged(self, env: &mut impl Env) -> bool {
        Self::arm(env, self.addr) == Some(self)
    }
}

pub(crate) fn is_canonical(addr: u64) -> bool {
    // In 48-bit linear addressing, bits 63..=47 must all match bit 47.
    const CANONICAL_SIGN_MASK: u64 = 0xffff_8000_0000_0000;
    let top = addr & CANONICAL_SIGN_MASK;
    top == 0 || top == CANONICAL_SIGN_MASK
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

impl Segment {
    /// The code segment that SYSCALL, SYSENTER and their returns load without
    /// reading a descriptor.
    pub(crate) const fn flat_code(selector: u16, long: bool) -> Self {
        Self {
            selector,
            base: 0,
            limit: 0xffff_ffff,
            big: !long,
            long,
        }
    }

    /// The stack segment that goes with [`Segment::flat_code`].
    pub(crate) const fn flat_stack(selector: u16) -> Self {
        Self {
            selector,
            base: 0,
            limit: 0xffff_ffff,
            big: true,
            long: false,
        }
    }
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
    InvalidTss(u16),
    NotPresent(u16),
    StackSegment(u16),
    GeneralProtection(u16),
    PageFault { addr: u64, error: u16 },
}

impl Fault {
    pub const fn vector(self) -> u8 {
        match self {
            Self::DivideError => 0,
            Self::InvalidOpcode => 6,
            Self::InvalidTss(_) => 10,
            Self::NotPresent(_) => 11,
            Self::StackSegment(_) => 12,
            Self::GeneralProtection(_) => 13,
            Self::PageFault { .. } => 14,
        }
    }

    pub const fn error_code(self) -> Option<u16> {
        match self {
            Self::DivideError | Self::InvalidOpcode => None,
            Self::InvalidTss(code)
            | Self::NotPresent(code)
            | Self::StackSegment(code)
            | Self::GeneralProtection(code)
            | Self::PageFault { error: code, .. } => Some(code),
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

impl Trap {
    /// Adds the instruction to the report of one without semantics.
    fn named(self, instr: &Instruction) -> Self {
        match self {
            Self::Unimplemented(what) => {
                let mut text = String::new();
                NasmFormatter::new().format(instr, &mut text);
                Self::Unimplemented(format!("{what}: {text}"))
            }
            fault => fault,
        }
    }
}

impl From<Fault> for Trap {
    fn from(fault: Fault) -> Self {
        Self::Fault(fault)
    }
}

/// Why an instruction was given up part way.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Abort {
    Trap(Trap),
    /// [`Env::refuse_compound`] refused. Only a burst sees this.
    Refused,
}

impl From<Fault> for Abort {
    fn from(fault: Fault) -> Self {
        Self::Trap(fault.into())
    }
}

impl From<Abort> for Trap {
    fn from(abort: Abort) -> Self {
        match abort {
            Abort::Trap(trap) => trap,
            Abort::Refused => unreachable!("only the environment of a burst refuses"),
        }
    }
}

pub(crate) type Exec<T = ()> = Result<T, Abort>;

pub(crate) fn unimplemented<T>(what: impl Into<String>) -> Exec<T> {
    Err(Abort::Trap(Trap::Unimplemented(what.into())))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// One instruction ran, or one batch of a repeated string instruction.
    Retired,
    /// HLT or MWAIT ran. The processor stays halted until
    /// [`Cpu::interrupt`] or the end of MWAIT.
    Halted,
    /// Nothing ran, as the processor was halted before.
    Asleep,
}

pub(crate) const CR0_PE: u64 = 1 << 0;
pub(crate) const CR0_EM: u64 = 1 << 2;
pub(crate) const CR0_WP: u64 = 1 << 16;
pub(crate) const CR0_PG: u64 = 1 << 31;
pub(crate) const CR4_PSE: u64 = 1 << 4;
pub(crate) const CR4_PAE: u64 = 1 << 5;
pub(crate) const CR4_PCE: u64 = 1 << 8;
pub(crate) const CR4_OSFXSR: u64 = 1 << 9;
pub(crate) const CR4_FSGSBASE: u64 = 1 << 16;
pub(crate) const CR4_OSXSAVE: u64 = 1 << 18;
pub(crate) const CR4_SMEP: u64 = 1 << 20;
pub(crate) const CR4_SMAP: u64 = 1 << 21;
pub(crate) const EFER_SCE: u64 = 1 << 0;
pub(crate) const EFER_LME: u64 = 1 << 8;
pub(crate) const EFER_LMA: u64 = 1 << 10;
pub(crate) const EFER_NXE: u64 = 1 << 11;
pub(crate) const IA32_SYSENTER_CS: u32 = 0x174;
pub(crate) const IA32_SYSENTER_ESP: u32 = 0x175;
pub(crate) const IA32_SYSENTER_EIP: u32 = 0x176;
pub(crate) const IA32_EFER: u32 = 0xc000_0080;
pub(crate) const IA32_STAR: u32 = 0xc000_0081;
pub(crate) const IA32_LSTAR: u32 = 0xc000_0082;
pub(crate) const IA32_CSTAR: u32 = 0xc000_0083;
pub(crate) const IA32_FMASK: u32 = 0xc000_0084;
pub(crate) const IA32_FS_BASE: u32 = 0xc000_0100;
pub(crate) const IA32_GS_BASE: u32 = 0xc000_0101;
pub(crate) const IA32_KERNEL_GS_BASE: u32 = 0xc000_0102;

/// Whose architecture the processor follows where Intel and AMD differ.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum CpuVendor {
    #[default]
    Intel,
    Amd,
}

/// SMM state-save area layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SmmFormat {
    #[default]
    Intel,
    /// Sandy Bridge and later Intel models with an IEDBASE save slot.
    IntelEm64t101,
    Amd64,
}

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
    pub cr8: u64,
    pub efer: u64,
    pub star: u64,
    pub lstar: u64,
    pub cstar: u64,
    pub fmask: u64,
    /// IA32_SYSENTER_CS, IA32_SYSENTER_ESP and IA32_SYSENTER_EIP.
    pub sysenter_cs: u64,
    pub sysenter_esp: u64,
    pub sysenter_eip: u64,
    pub kernel_gs_base: u64,
    pub dr: [u64; 8],
    /// The MMX registers. Early firmware keeps values in them while there is
    /// no memory to keep them in.
    pub mm: [u64; 8],
    /// The XMM registers, also used by pre-RAM firmware as a register stack.
    pub xmm: [u128; 16],
    /// Upper 128-bit halves of YMM0..YMM15 (bits 255:128) for AVX/AVX2.
    pub ymm_hi: [u128; 16],
    /// x87 FPU control and status words (for POST FPU detection) and SSE MXCSR.
    pub fpu_cw: u16,
    pub fpu_sw: u16,
    pub fpu_st: [u64; 8],
    pub mxcsr: u32,
    /// Extended Control Register 0 (XCR0, bit 0 = x87 always set).
    pub xcr0: u64,
    /// In system management mode, between an SMI and RSM.
    pub smm: bool,
    /// Where an SMI saves state and starts the handler. RESET sets it; INIT
    /// does not.
    pub smbase: u64,
    /// Intel debug region base, relocated by RSM on EM64T101.
    pub iedbase: u32,
    /// Layout of the SMM state-save area.
    pub smm_format: SmmFormat,
    /// Decides the instructions whose behavior differs between vendors.
    pub vendor: CpuVendor,
    /// The XSAVE state the processor supports; `None` without XSAVE.
    pub xsave: Option<XsaveLayout>,
    /// CPUID-backed ISA feature mask enforced by [`Cpu::step`].
    pub features: FeatureSet,
    /// The counters RDPMC reads. None by default.
    pub counters: PerfCounters,
    pub halted: bool,
    /// Armed by MONITOR. While `halted`, the processor sleeps in MWAIT.
    pub(crate) monitor: Option<MonitoredLine>,
    /// Set by an instruction that holds off interrupts until the next one has
    /// run (MOV SS, POP SS, STI).
    pub interrupt_shadow: bool,
    /// The last instruction, if it was an I/O instruction, for an SMI handler
    /// to restart.
    pub(crate) last_io: Option<IoState>,
    /// Set between an SMI and RSM.
    pub(crate) smm_hidden: Option<SmmHidden>,
    /// Microarchitectural TLB caching translated 4 KiB pages until explicitly
    /// invalidated by CR0/CR3/CR4/EFER writes, INVLPG/INVPCID, or SMM entry/exit.
    pub(crate) tlb: Tlb,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct TlbEntry {
    vpn: u64,
    pfn: u64,
    valid: bool,
    writable: bool,
    user: bool,
    dirty: bool,
    nx: bool,
}

/// As many as the second-level TLB of Sandy Bridge has for 4 KiB pages.
#[cfg(not(kani))]
const TLB_SIZE: usize = 512;
// Direct-mapped proof properties are independent of table size; 4 keeps CBMC fast.
#[cfg(kani)]
const TLB_SIZE: usize = 4;

/// The translations a processor caches. They are not part of the state an
/// instruction puts back when it faults (see [`Cpu::snapshot`]).
#[derive(Clone)]
pub(crate) struct Tlb(Box<[std::cell::Cell<TlbEntry>]>);

impl Default for Tlb {
    fn default() -> Self {
        Self((0..TLB_SIZE).map(|_| std::cell::Cell::default()).collect())
    }
}

impl std::fmt::Debug for Tlb {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Tlb(..)")
    }
}

/// Microarchitectural TLB contents are not part of architectural CPU equality.
impl PartialEq for Tlb {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl Eq for Tlb {}

impl Tlb {
    /// None at all, to stand in while the real one is taken out.
    fn detached() -> Self {
        Self(Box::default())
    }

    fn lookup(&self, vpn: u64) -> Option<TlbEntry> {
        let entry = self.0[(vpn as usize) & (TLB_SIZE - 1)].get();
        (entry.valid && entry.vpn == vpn).then_some(entry)
    }

    fn insert(&self, vpn: u64, pfn: u64, writable: bool, user: bool, dirty: bool, nx: bool) {
        self.0[(vpn as usize) & (TLB_SIZE - 1)].set(TlbEntry {
            vpn,
            pfn: pfn & !0xfff,
            valid: true,
            writable,
            user,
            dirty,
            nx,
        });
    }

    fn flush(&self) {
        for slot in &self.0 {
            slot.set(TlbEntry::default());
        }
    }
}

/// State an Intel SMI saves inside the processor, because the state save area
/// has no slot for it or only one for its low half. The reserved parts of the
/// save area stay untouched.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SmmHidden {
    pub seg: [Segment; 6],
    pub gdtr: Table,
    pub idtr: Table,
    pub ldtr: Segment,
    pub tr: Segment,
    pub cr3: u64,
}

/// SMM I/O instruction type encoding for `IO_MISC_INFO` bits 7:4
/// (Intel SDM Vol 3 Table 34-8 / EDK2 `SmramSaveStateMap.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub(crate) enum SmmIoType {
    Out = 0x0,
    In = 0x1,
    Outs = 0x2,
    Ins = 0x3,
    RepOuts = 0x6,
    RepIns = 0x7,
    OutImm = 0x8,
    InImm = 0x9,
}

/// The registers before an I/O instruction, or before the last iteration of a
/// repeated one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct IoState {
    pub rip: u64,
    pub rdi: u64,
    pub rcx: u64,
    pub rsi: u64,
    pub mem_addr: u64,
    pub misc_info: u32,
}

impl IoState {
    pub(crate) fn record(
        &self,
        port: u16,
        width: Width,
        io_type: SmmIoType,
        mem_addr: u64,
    ) -> Self {
        let len = match width {
            Width::B1 => 0x01,
            Width::B2 => 0x02,
            Width::B4 | Width::B8 => 0x04,
        };
        Self {
            mem_addr,
            // Intel SDM Vol 3 Table 34-8 / EDK2 SmramSaveStateMap.h:
            // bit 0 = synchronous I/O SMI, bits 3:1 = length, bits 7:4 = type,
            // bits 31:16 = I/O port address.
            misc_info: 1 | (len << 1) | ((io_type as u32) << 4) | (u32::from(port) << 16),
            ..*self
        }
    }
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
            cr8: 0,
            efer: 0,
            star: 0,
            lstar: 0,
            cstar: 0,
            fmask: 0,
            sysenter_cs: 0,
            sysenter_esp: 0,
            sysenter_eip: 0,
            kernel_gs_base: 0,
            dr: [0, 0, 0, 0, 0, 0, 0xffff_0ff0, 0x400],
            mm: [0; 8],
            xmm: [0; 16],
            ymm_hi: [0; 16],
            fpu_cw: 0x037f,
            fpu_sw: 0,
            fpu_st: [0; 8],
            mxcsr: 0x1f80,
            xcr0: 1,
            smm: false,
            smbase: 0x3_0000,
            iedbase: 0,
            smm_format: SmmFormat::Intel,
            vendor: CpuVendor::Intel,
            xsave: None,
            features: FeatureSet::all(),
            counters: PerfCounters::default(),
            halted: false,
            monitor: None,
            interrupt_shadow: false,
            last_io: None,
            smm_hidden: None,
            tlb: Tlb::default(),
        };
        cpu.gpr[gpr::DX] = u64::from(signature);
        cpu.seg[seg::CS] = Segment {
            selector: 0xf000,
            base: 0xffff_0000,
            ..real
        };
        cpu
    }

    pub fn paging(&self) -> bool {
        self.cr0 & CR0_PG != 0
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

    /// Current privilege level (0 = kernel, 3 = user).
    pub fn cpl(&self) -> u8 {
        (self.seg[seg::CS].selector & 3) as u8
    }

    /// Translates a linear address to a physical address through 4-level
    /// IA-32e page tables when paging is enabled in long mode.
    pub(crate) fn translate(
        &self,
        env: &mut impl Env,
        vaddr: u64,
        write: bool,
        fetch: bool,
    ) -> Exec<u64> {
        self.translate_as(env, vaddr, write, fetch, self.cpl() == 3)
    }

    pub(crate) fn flush_tlb(&self) {
        self.tlb.flush();
    }

    pub(crate) fn translate_as(
        &self,
        env: &mut impl Env,
        vaddr: u64,
        write: bool,
        fetch: bool,
        user: bool,
    ) -> Exec<u64> {
        if self.efer & EFER_LMA != 0 && !is_canonical(vaddr) {
            return Err(Fault::GeneralProtection(0).into());
        }
        if self.cr0 & CR0_PG == 0 {
            return Ok(vaddr);
        }
        const ADDR_MASK: u64 = 0x000f_ffff_ffff_f000;
        const PRESENT: u64 = 1 << 0;
        const WRITABLE: u64 = 1 << 1;
        const USER: u64 = 1 << 2;
        const ACCESSED: u64 = 1 << 5;
        const DIRTY: u64 = 1 << 6;
        const PAGE_SIZE: u64 = 1 << 7;
        const NX: u64 = 1 << 63;
        const AC_FLAG: u32 = 1 << 18;

        let check_write = write && (user || self.cr0 & CR0_WP != 0);
        let check_nx = fetch && self.efer & EFER_NXE != 0;
        let smep = !user && fetch && self.cr4 & CR4_SMEP != 0;
        let smap = !user && !fetch && self.cr4 & CR4_SMAP != 0 && self.flags & AC_FLAG == 0;
        let vpn = vaddr >> 12;
        if let Some(entry) = self.tlb.lookup(vpn) {
            let ok_user = !user || entry.user;
            let ok_write = !check_write || entry.writable;
            let ok_dirty = !write || entry.dirty;
            let ok_nx = !check_nx || !entry.nx;
            let ok_sup = !entry.user || !(smep || smap);
            if ok_user && ok_write && ok_dirty && ok_nx && ok_sup {
                return Ok(entry.pfn | (vaddr & 0xfff));
            }
        }
        if env.refuse_compound() {
            return Err(Abort::Refused);
        }
        let base_err = (u16::from(write) << 1) | (u16::from(user) << 2) | (u16::from(fetch) << 4);
        let pf = |present: bool| {
            Err(Fault::PageFault {
                addr: vaddr,
                error: u16::from(present) | base_err,
            }
            .into())
        };

        let check = |entry: u64| -> Exec<()> {
            if entry & PRESENT == 0 {
                return pf(false);
            }
            if (user && entry & USER == 0)
                || (check_write && entry & WRITABLE == 0)
                || (check_nx && entry & NX != 0)
            {
                return pf(true);
            }
            Ok(())
        };

        let check_supervisor_access = |all_user: bool| -> Exec<()> {
            if all_user && (smep || smap) {
                return pf(true);
            }
            Ok(())
        };

        // 32-bit paging (non-PAE or PAE, EFER.LMA=0)
        if self.efer & EFER_LMA == 0 {
            let v32 = vaddr & 0xffff_ffff;
            if self.cr4 & CR4_PAE == 0 {
                let pd_addr = (self.cr3 & 0xffff_f000) + ((v32 >> 22) & 0x3ff) * 4;
                let pde = env.mem_read(pd_addr, Width::B4);
                check(pde & !NX)?;
                let pde_user = pde & USER != 0;
                if pde & PAGE_SIZE != 0 && self.cr4 & CR4_PSE != 0 {
                    check_supervisor_access(pde_user)?;
                    let bits = ACCESSED | if write { DIRTY } else { 0 };
                    if pde & bits != bits {
                        env.mem_write(pd_addr, Width::B4, pde | bits);
                    }
                    let base = (pde & 0xffc0_0000) | (((pde >> 13) & 0xff) << 32);
                    let paddr = base | (v32 & 0x3f_ffff);
                    self.tlb.insert(
                        vpn,
                        paddr,
                        pde & WRITABLE != 0,
                        pde_user,
                        (pde | bits) & DIRTY != 0,
                        false,
                    );
                    return Ok(paddr);
                }
                if pde & ACCESSED == 0 {
                    env.mem_write(pd_addr, Width::B4, pde | ACCESSED);
                }
                let pt_addr = (pde & 0xffff_f000) + ((v32 >> 12) & 0x3ff) * 4;
                let pte = env.mem_read(pt_addr, Width::B4);
                check(pte & !NX)?;
                let eff_user = pde_user && pte & USER != 0;
                check_supervisor_access(eff_user)?;
                let bits = ACCESSED | if write { DIRTY } else { 0 };
                let pte_new = pte | bits;
                if pte_new != pte {
                    env.mem_write(pt_addr, Width::B4, pte_new);
                }
                let paddr = (pte & 0xffff_f000) | (v32 & 0xfff);
                self.tlb.insert(
                    vpn,
                    paddr,
                    (pde & pte) & WRITABLE != 0,
                    eff_user,
                    pte_new & DIRTY != 0,
                    false,
                );
                return Ok(paddr);
            }
            let pdpt_addr = (self.cr3 & 0xffff_ffe0) + ((v32 >> 30) & 3) * 8;
            let pdpte = env.mem_read(pdpt_addr, Width::B8);
            if pdpte & PRESENT == 0 {
                pf(false)?;
            }
            let pd_addr = (pdpte & ADDR_MASK) + ((v32 >> 21) & 0x1ff) * 8;
            let pde = env.mem_read(pd_addr, Width::B8);
            check(pde)?;
            let pde_user = pde & USER != 0;
            if pde & PAGE_SIZE != 0 {
                check_supervisor_access(pde_user)?;
                let bits = ACCESSED | if write { DIRTY } else { 0 };
                let pde_new = pde | bits;
                if pde_new != pde {
                    env.mem_write(pd_addr, Width::B8, pde_new);
                }
                let paddr = (pde & 0x000f_ffff_ffe0_0000) | (v32 & 0x1f_ffff);
                self.tlb.insert(
                    vpn,
                    paddr,
                    pde & WRITABLE != 0,
                    pde & USER != 0,
                    pde_new & DIRTY != 0,
                    pde & NX != 0,
                );
                return Ok(paddr);
            }
            if pde & ACCESSED == 0 {
                env.mem_write(pd_addr, Width::B8, pde | ACCESSED);
            }
            let pt_addr = (pde & ADDR_MASK) + ((v32 >> 12) & 0x1ff) * 8;
            let pte = env.mem_read(pt_addr, Width::B8);
            check(pte)?;
            check_supervisor_access(pde_user && pte & USER != 0)?;
            let bits = ACCESSED | if write { DIRTY } else { 0 };
            let pte_new = pte | bits;
            if pte_new != pte {
                env.mem_write(pt_addr, Width::B8, pte_new);
            }
            let paddr = (pte & ADDR_MASK) | (v32 & 0xfff);
            self.tlb.insert(
                vpn,
                paddr,
                (pde & pte) & WRITABLE != 0,
                (pde & pte) & USER != 0,
                pte_new & DIRTY != 0,
                (pde | pte) & NX != 0,
            );
            return Ok(paddr);
        }

        let pml4_addr = (self.cr3 & ADDR_MASK) + ((vaddr >> 39) & 0x1ff) * 8;
        let pml4e = env.mem_read(pml4_addr, Width::B8);
        check(pml4e)?;
        let mut all_user = pml4e & USER != 0;
        if pml4e & ACCESSED == 0 {
            env.mem_write(pml4_addr, Width::B8, pml4e | ACCESSED);
        }

        let pdpt_addr = (pml4e & ADDR_MASK) + ((vaddr >> 30) & 0x1ff) * 8;
        let pdpte = env.mem_read(pdpt_addr, Width::B8);
        check(pdpte)?;
        all_user &= pdpte & USER != 0;
        if pdpte & PAGE_SIZE != 0 {
            check_supervisor_access(all_user)?;
            let bits = ACCESSED | if write { DIRTY } else { 0 };
            let pdpte_new = pdpte | bits;
            if pdpte_new != pdpte {
                env.mem_write(pdpt_addr, Width::B8, pdpte_new);
            }
            let paddr = (pdpte & 0x000f_ffff_c000_0000) | (vaddr & 0x3fff_ffff);
            let eff = pml4e & pdpte;
            self.tlb.insert(
                vpn,
                paddr,
                eff & WRITABLE != 0,
                eff & USER != 0,
                pdpte_new & DIRTY != 0,
                (pml4e | pdpte) & NX != 0,
            );
            return Ok(paddr);
        }
        if pdpte & ACCESSED == 0 {
            env.mem_write(pdpt_addr, Width::B8, pdpte | ACCESSED);
        }

        let pd_addr = (pdpte & ADDR_MASK) + ((vaddr >> 21) & 0x1ff) * 8;
        let pde = env.mem_read(pd_addr, Width::B8);
        check(pde)?;
        all_user &= pde & USER != 0;
        if pde & PAGE_SIZE != 0 {
            check_supervisor_access(all_user)?;
            let bits = ACCESSED | if write { DIRTY } else { 0 };
            let pde_new = pde | bits;
            if pde_new != pde {
                env.mem_write(pd_addr, Width::B8, pde_new);
            }
            let paddr = (pde & 0x000f_ffff_ffe0_0000) | (vaddr & 0x1f_ffff);
            let eff = pml4e & pdpte & pde;
            self.tlb.insert(
                vpn,
                paddr,
                eff & WRITABLE != 0,
                eff & USER != 0,
                pde_new & DIRTY != 0,
                (pml4e | pdpte | pde) & NX != 0,
            );
            return Ok(paddr);
        }
        if pde & ACCESSED == 0 {
            env.mem_write(pd_addr, Width::B8, pde | ACCESSED);
        }

        let pt_addr = (pde & ADDR_MASK) + ((vaddr >> 12) & 0x1ff) * 8;
        let pte = env.mem_read(pt_addr, Width::B8);
        check(pte)?;
        all_user &= pte & USER != 0;
        check_supervisor_access(all_user)?;
        let bits = ACCESSED | if write { DIRTY } else { 0 };
        let pte_new = pte | bits;
        if pte_new != pte {
            env.mem_write(pt_addr, Width::B8, pte_new);
        }
        let paddr = (pte & ADDR_MASK) | (vaddr & 0xfff);
        let eff = pml4e & pdpte & pde & pte;
        self.tlb.insert(
            vpn,
            paddr,
            eff & WRITABLE != 0,
            eff & USER != 0,
            pte_new & DIRTY != 0,
            (pml4e | pdpte | pde | pte) & NX != 0,
        );
        Ok(paddr)
    }

    /// Reads linear memory with supervisor privilege (for GDT/LDT/IDT/TSS).
    pub(crate) fn read_supervisor_linear(
        &self,
        env: &mut impl Env,
        vaddr: u64,
        width: Width,
    ) -> Exec<u64> {
        let len = width.bytes();
        if (vaddr & 0xfff) + len <= 0x1000 {
            let paddr = self.translate_as(env, vaddr, false, false, false)?;
            return Ok(env.mem_read(paddr, width));
        }
        let mut bytes = [0u8; 8];
        for (i, slot) in bytes[..len as usize].iter_mut().enumerate() {
            let paddr =
                self.translate_as(env, vaddr.wrapping_add(i as u64), false, false, false)?;
            *slot = env.mem_read(paddr, Width::B1) as u8;
        }
        Ok(u64::from_le_bytes(bytes))
    }

    /// Writes linear memory with supervisor privilege (for TSS busy bits).
    pub(crate) fn write_supervisor_linear(
        &self,
        env: &mut impl Env,
        vaddr: u64,
        width: Width,
        value: u64,
    ) -> Exec {
        let len = width.bytes();
        if (vaddr & 0xfff) + len <= 0x1000 {
            let paddr = self.translate_as(env, vaddr, true, false, false)?;
            env.mem_write(paddr, width, value);
            return Ok(());
        }
        let mut paddrs = [0u64; 8];
        for (i, slot) in paddrs[..len as usize].iter_mut().enumerate() {
            *slot = self.translate_as(env, vaddr.wrapping_add(i as u64), true, false, false)?;
        }
        let raw = value.to_le_bytes();
        for i in 0..len as usize {
            env.mem_write(paddrs[i], Width::B1, u64::from(raw[i]));
        }
        Ok(())
    }

    pub(crate) fn read_linear(&self, env: &mut impl Env, vaddr: u64, width: Width) -> Exec<u64> {
        let len = width.bytes();
        if (vaddr & 0xfff) + len <= 0x1000 {
            let paddr = self.translate(env, vaddr, false, false)?;
            return Ok(env.mem_read(paddr, width));
        }
        if env.refuse_compound() {
            return Err(Abort::Refused);
        }
        let mut bytes = [0u8; 8];
        for (i, slot) in bytes[..len as usize].iter_mut().enumerate() {
            let paddr = self.translate(env, vaddr.wrapping_add(i as u64), false, false)?;
            *slot = env.mem_read(paddr, Width::B1) as u8;
        }
        Ok(u64::from_le_bytes(bytes))
    }

    pub(crate) fn write_linear(
        &self,
        env: &mut impl Env,
        vaddr: u64,
        width: Width,
        value: u64,
    ) -> Exec {
        let len = width.bytes();
        if (vaddr & 0xfff) + len <= 0x1000 {
            let paddr = self.translate(env, vaddr, true, false)?;
            env.mem_write(paddr, width, value);
            return Ok(());
        }
        if env.refuse_compound() {
            return Err(Abort::Refused);
        }
        let mut paddrs = [0u64; 8];
        for (i, slot) in paddrs[..len as usize].iter_mut().enumerate() {
            *slot = self.translate(env, vaddr.wrapping_add(i as u64), true, false)?;
        }
        let raw = value.to_le_bytes();
        for i in 0..len as usize {
            env.mem_write(paddrs[i], Width::B1, u64::from(raw[i]));
        }
        Ok(())
    }

    pub(crate) fn decode(&self, env: &mut impl Env) -> Exec<Instruction> {
        let pc = self.pc();
        let mut code = [0u8; 15];
        if self.cr0 & CR0_PG == 0 {
            env.fetch(pc, &mut code);
            return Ok(
                Decoder::with_ip(self.bitness(), &code, self.ip, DecoderOptions::NONE).decode(),
            );
        }
        let paddr0 = self.translate(env, pc, false, true)?;
        let first_len = (0x1000 - (pc & 0xfff)).min(15) as usize;
        env.fetch(paddr0, &mut code[..first_len]);
        if first_len == 15 {
            return Ok(
                Decoder::with_ip(self.bitness(), &code, self.ip, DecoderOptions::NONE).decode(),
            );
        }
        match self.translate(env, (pc & !0xfff).wrapping_add(0x1000), false, true) {
            Ok(paddr1) => {
                env.fetch(paddr1, &mut code[first_len..]);
                Ok(Decoder::with_ip(self.bitness(), &code, self.ip, DecoderOptions::NONE).decode())
            }
            Err(pf) => {
                let instr = Decoder::with_ip(
                    self.bitness(),
                    &code[..first_len],
                    self.ip,
                    DecoderOptions::NONE,
                )
                .decode();
                if instr.is_invalid() || instr.len() > first_len {
                    Err(pf)
                } else {
                    Ok(instr)
                }
            }
        }
    }

    fn decode_cached(&self, env: &mut impl Env, cache: &mut DecodeCache) -> Exec<Decoded> {
        debug_assert_eq!(self.features, cache.features);
        let pc = self.pc();
        if self.cr0 & CR0_PG != 0 && (pc & 0xfff) > (0x1000 - 15) {
            let instr = self.decode(env)?;
            return Ok(Decoded::new(instr, Effect::Any, self.bitness()));
        }
        let mut code = [0u8; 15];
        let paddr = self.translate(env, pc, false, true)?;
        env.fetch(paddr, &mut code);
        Ok(cache.decode(paddr, self.ip, self.bitness(), &code))
    }

    /// The next instruction as text, for traces and diagnostics.
    pub fn disassemble(&self, env: &mut impl Env) -> String {
        let mut text = String::new();
        match self.decode(env) {
            Ok(instr) => NasmFormatter::new().format(&instr, &mut text),
            Err(_) => text.push_str("<unmapped>"),
        }
        text
    }

    /// Runs one instruction.
    pub fn step(&mut self, env: &mut impl Env) -> Result<Outcome, Trap> {
        if self.halted {
            return Ok(Outcome::Asleep);
        }
        let instr = Decoded::new(self.decode(env)?, Effect::Any, self.bitness());
        self.step_instr(env, &instr)
    }

    /// Runs one instruction using a caller-owned decode cache.
    pub fn step_cached(
        &mut self,
        env: &mut impl Env,
        cache: &mut DecodeCache,
    ) -> Result<Outcome, Trap> {
        if self.halted {
            return Ok(Outcome::Asleep);
        }
        let instr = self.decode_cached(env, cache)?;
        match instr.effect {
            Effect::Any => self.step_instr(env, &instr),
            Effect::Integer => self.step_integer(env, &instr),
        }
    }

    pub(crate) fn next_ip(&self, instr: &Instruction) -> u64 {
        let next = self.ip.wrapping_add(instr.len() as u64);
        if self.long_mode() {
            next
        } else {
            next & 0xffff_ffff
        }
    }

    /// The processor as it is, for [`restore`](Self::restore) to put back if
    /// what comes next faults. The TLB stays out of it: a processor may keep
    /// a translation it walked for an instruction that faulted later (SDM
    /// Vol. 3A 4.10.2.3), and the walk set the accessed and dirty bits in
    /// memory, which stay set anyway.
    fn snapshot(&mut self) -> Self {
        let tlb = std::mem::replace(&mut self.tlb, Tlb::detached());
        let before = self.clone();
        self.tlb = tlb;
        before
    }

    /// Goes back to `before` from [`snapshot`](Self::snapshot), keeping the
    /// TLB unless the paging registers changed in between, whose
    /// translations it may then hold.
    fn restore(&mut self, before: Self) {
        let paging = |cpu: &Self| (cpu.cr0, cpu.cr3, cpu.cr4, cpu.efer);
        let changed = paging(self) != paging(&before);
        let tlb = std::mem::replace(&mut self.tlb, Tlb::detached());
        *self = before;
        self.tlb = tlb;
        if changed {
            self.tlb.flush();
        }
    }

    /// Runs an [`Effect::Integer`] instruction, which needs only the state it
    /// can change put back if it faults. The TLB keeps what it walked, as
    /// with [`snapshot`](Self::snapshot).
    fn step_integer(&mut self, env: &mut impl Env, instr: &Decoded) -> Result<Outcome, Trap> {
        let before = (self.gpr, self.flags, self.ip);
        self.ip = self.next_ip(instr);
        if let Err(abort) = self.perform(env, instr) {
            (self.gpr, self.flags, self.ip) = before;
            return Err(Trap::from(abort).named(instr));
        }
        self.interrupt_shadow = false;
        self.last_io = None;
        Ok(Outcome::Retired)
    }

    /// Clears recorded I/O instruction state before entering an SMI that this
    /// CPU did not originate.
    pub fn clear_last_io(&mut self) {
        self.last_io = None;
    }

    /// What an SMI handler needs to restart the I/O instruction at `rip`.
    pub(crate) fn io_state(&self, rip: u64) -> IoState {
        IoState {
            rip,
            rdi: self.gpr[gpr::DI],
            rcx: self.gpr[gpr::CX],
            rsi: self.gpr[gpr::SI],
            mem_addr: 0,
            misc_info: 0,
        }
    }

    fn step_instr(&mut self, env: &mut impl Env, instr: &Decoded) -> Result<Outcome, Trap> {
        let before = self.snapshot();
        self.interrupt_shadow = false;
        self.last_io = None;
        self.ip = self.next_ip(instr);
        match self.execute(env, instr) {
            Ok(()) if self.halted => Ok(Outcome::Halted),
            Ok(()) => {
                if matches!(instr.mnemonic(), Mnemonic::In | Mnemonic::Out) {
                    let prev = before.io_state(before.ip);
                    self.last_io = Some(match self.last_io {
                        Some(io) => IoState {
                            mem_addr: io.mem_addr,
                            misc_info: io.misc_info,
                            ..prev
                        },
                        None => prev,
                    });
                }
                Ok(Outcome::Retired)
            }
            Err(trap) => {
                // Repeated string instructions commit completed iterations before
                // faulting so SI/DI/CX/AX and status flags match memory writes.
                if instr.is_string_instruction()
                    && (instr.has_rep_prefix() || instr.has_repne_prefix())
                {
                    let (si, di, cx, ax) = (
                        self.gpr[gpr::SI],
                        self.gpr[gpr::DI],
                        self.gpr[gpr::CX],
                        self.gpr[gpr::AX],
                    );
                    let status = self.flags & crate::alu::STATUS;
                    self.restore(before);
                    self.gpr[gpr::SI] = si;
                    self.gpr[gpr::DI] = di;
                    self.gpr[gpr::CX] = cx;
                    self.gpr[gpr::AX] = ax;
                    self.flags = (self.flags & !crate::alu::STATUS) | status;
                } else {
                    self.restore(before);
                }
                Err(Trap::from(trap).named(instr))
            }
        }
    }

    /// Enters the handler for a fault that [`Cpu::step`] reported.
    pub fn deliver(&mut self, env: &mut impl Env, fault: Fault) -> Result<(), Trap> {
        let before = self.snapshot();
        if let Fault::PageFault { addr, .. } = fault {
            self.cr2 = addr;
        }
        self.enter_handler(env, fault.vector(), fault.error_code(), false)
            .inspect_err(|_| self.restore(before))
            .map_err(Trap::from)
    }

    /// Whether [`Cpu::interrupt`] would be accepted now.
    pub fn interruptible(&self) -> bool {
        self.flags & IF != 0 && !self.interrupt_shadow
    }

    /// Asleep in MWAIT, which a store by another processor or a device ends.
    pub fn in_mwait(&self) -> bool {
        self.halted && self.monitor.is_some()
    }

    /// Asleep in HLT. RSM returns into an interrupted HLT, but behind an MWAIT.
    pub(crate) fn in_hlt(&self) -> bool {
        self.halted && self.monitor.is_none()
    }

    /// Ends MWAIT for no particular reason, which the architecture allows.
    pub fn end_mwait(&mut self) {
        if self.in_mwait() {
            self.halted = false;
            self.monitor = None;
        }
    }

    /// Ends MWAIT if the monitored line changed.
    pub fn poll_monitor(&mut self, env: &mut impl Env) {
        if self.halted
            && let Some(line) = self.monitor
            && !line.unchanged(env)
        {
            self.end_mwait();
        }
    }

    /// Takes a maskable external interrupt and leaves the halted state.
    pub fn interrupt(&mut self, env: &mut impl Env, vector: u8) -> Result<(), Trap> {
        let before = self.snapshot();
        self.halted = false;
        self.monitor = None;
        self.enter_handler(env, vector, None, false)
            .inspect_err(|_| self.restore(before))
            .map_err(Trap::from)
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

    pub(crate) fn push(&mut self, env: &mut impl Env, width: Width, value: u64) -> Exec {
        let sw = self.stack_width();
        let sp = self.reg(gpr::SP, sw).wrapping_sub(width.bytes()) & sw.mask();
        self.write_linear(env, self.linear(seg::SS, sp), width, value & width.mask())?;
        self.set_stack_pointer(sp);
        Ok(())
    }

    pub(crate) fn pop(&mut self, env: &mut impl Env, width: Width) -> Exec<u64> {
        let sw = self.stack_width();
        let sp = self.reg(gpr::SP, sw);
        let value = self.read_linear(env, self.linear(seg::SS, sp), width)?;
        self.set_stack_pointer(sp.wrapping_add(width.bytes()));
        Ok(value)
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
