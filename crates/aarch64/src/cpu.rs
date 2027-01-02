//! The state of a core, exceptions, and the run loop.

use std::fmt;

use crate::decode::{CodeCache, Invalidate, PAGE_WORDS, decode};
use crate::mmu::{Fault, Kind, Place, Tlb};
use crate::op::{Op, SP};
use crate::sysreg::{SysReg, SysRegs};
use crate::{Context, Env, Trap};

/// An exception taken to an exception level that software handles.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Exception {
    class: u8,
    syndrome: u32,
    /// Goes to `FAR_ELx` for aborts and misaligned addresses.
    address: Option<u64>,
    /// Where to return to: the instruction itself, or the next one.
    after: bool,
    /// The level it has to go to at least.
    target: u8,
}

/// Why an instruction ended early.
#[derive(Debug)]
pub(crate) enum Stop {
    Exception(Exception),
    Trap(Trap),
}

impl From<Trap> for Box<Stop> {
    fn from(trap: Trap) -> Self {
        Self::new(Stop::Trap(trap))
    }
}

/// Exception classes in `ESR_ELx`.
mod class {
    pub const UNKNOWN: u8 = 0x00;
    pub const FP_ACCESS: u8 = 0x07;
    pub const SVC: u8 = 0x15;
    pub const HVC: u8 = 0x16;
    pub const SMC: u8 = 0x17;
    pub const SYSTEM_REGISTER: u8 = 0x18;
    /// From a lower level; one more from the same.
    pub const INSTRUCTION_ABORT: u8 = 0x20;
    pub const PC_ALIGNMENT: u8 = 0x22;
    pub const DATA_ABORT: u8 = 0x24;
    pub const BRK: u8 = 0x3c;
}

impl Stop {
    fn exception(class: u8, syndrome: u32) -> Exception {
        Exception {
            class,
            syndrome,
            address: None,
            after: false,
            target: 1,
        }
    }

    #[cold]
    pub fn undefined() -> Box<Self> {
        Box::new(Self::Exception(Self::exception(class::UNKNOWN, 0)))
    }

    #[cold]
    pub fn data_abort(fault: Fault, address: u64, write: bool) -> Box<Self> {
        let syndrome = u32::from(fault.0) | u32::from(write) << 6;
        Box::new(Self::Exception(Exception {
            address: Some(address),
            ..Self::exception(class::DATA_ABORT, syndrome)
        }))
    }

    /// An `SMC` that EL2 keeps from EL3.
    pub fn trapped_smc(imm: u16) -> Box<Self> {
        Box::new(Self::Exception(Exception {
            target: 2,
            ..Self::exception(class::SMC, imm.into())
        }))
    }

    /// An access to `reg` that software at level `target` wants to see.
    #[cold]
    pub fn trapped(reg: SysReg, rt: u8, read: bool, target: u8) -> Box<Self> {
        let (op0, op1, crn, crm, op2) = reg.parts();
        let [op0, op1, crn, crm, op2] = [op0, op1, crn, crm, op2].map(u32::from);
        let syndrome = op0 << 20
            | op2 << 17
            | op1 << 14
            | crn << 10
            | u32::from(rt) << 5
            | crm << 1
            | u32::from(read);
        Box::new(Self::Exception(Exception {
            target,
            ..Self::exception(class::SYSTEM_REGISTER, syndrome)
        }))
    }

    pub fn call(call: crate::op::Call, imm: u16) -> Box<Self> {
        use crate::op::Call;
        let (class, target, after) = match call {
            Call::Svc => (class::SVC, 1, true),
            Call::Hvc => (class::HVC, 2, true),
            Call::Smc => (class::SMC, 3, true),
            Call::Brk => (class::BRK, 1, false),
        };
        Box::new(Self::Exception(Exception {
            target,
            after,
            ..Self::exception(class, imm.into())
        }))
    }
}

/// Why [`Cpu::run`] came back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exit {
    /// The instructions it was given are used up.
    Budget,
    /// The environment asked for it.
    Paused,
    /// Asleep until an interrupt.
    Sleeping,
    /// Waits for what another core does.
    Yielded,
}

/// Which core it is. They differ here in how they identify themselves, and in
/// whether the GIC has system registers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Model {
    /// r0p2 with a GICv3 CPU interface.
    #[default]
    CortexA35,
    /// r0p4 with the CPU interface of a GIC-400 in memory.
    CortexA53,
}

/// What a core is built with.
#[derive(Clone, Copy, Debug)]
pub struct Features {
    pub model: Model,
    /// The number of the core in its cluster.
    pub core: u8,
    pub reset_vector: u64,
}

pub struct Cpu {
    /// Registers 0 to 30, the zero register at 31 and the current stack
    /// pointer at 32. The size saves the bounds check of a 6-bit index.
    pub x: [u64; 64],
    pub v: [u128; 32],
    pub pc: u64,
    pub(crate) nzcv: u8,
    /// The interrupt masks D, A, I and F, from bit 3 down.
    pub(crate) daif: u8,
    pub(crate) el: u8,
    pub(crate) sp_select: bool,
    /// The stack pointers that are not in use.
    sp: [u64; 4],
    pub(crate) fpcr: u32,
    pub(crate) fpsr: u32,
    pub(crate) sys: SysRegs,
    pub(crate) tlb: Tlb,
    /// The address of the last load-exclusive of this turn.
    pub(crate) exclusive: Option<u64>,
    /// The level that FP and SIMD instructions trap to.
    pub(crate) fp_trap: Option<u8>,
    /// Something happened that the run loop has to look at: interrupts,
    /// translation, or a reason to end the turn.
    pub(crate) recheck: bool,
    pub(crate) event: bool,
    pub(crate) sleeping: bool,
    pub(crate) yielded: bool,
    /// What `IC` instructions asked for since the run loop looked.
    pub(crate) invalidate: Vec<Invalidate>,
}

const MASK_ALL: u8 = 0xf;
const MASK_IRQ: u8 = 1 << 1;
const MASK_FIQ: u8 = 1 << 0;

impl Cpu {
    /// A core out of reset: EL3 with everything masked.
    pub fn new(features: Features) -> Self {
        let mut cpu = Self {
            x: [0; 64],
            v: [0; 32],
            pc: features.reset_vector,
            nzcv: 0,
            daif: MASK_ALL,
            el: 3,
            sp_select: true,
            sp: [0; 4],
            fpcr: 0,
            fpsr: 0,
            sys: SysRegs::new(features),
            tlb: Tlb::default(),
            exclusive: None,
            fp_trap: None,
            recheck: true,
            event: false,
            sleeping: false,
            yielded: false,
            invalidate: Vec::new(),
        };
        cpu.context_changed();
        cpu
    }

    pub fn exception_level(&self) -> u8 {
        self.el
    }

    pub(crate) fn secure(&self) -> bool {
        self.el == 3 || self.sys.scr & 1 == 0
    }

    pub(crate) fn context(&self) -> Context {
        Context {
            el: self.el,
            secure: self.secure(),
            ns: self.sys.scr & 1 != 0,
        }
    }

    /// Which of the stack pointers is in [`Self::x`].
    fn stack_bank(&self) -> usize {
        if self.sp_select { self.el.into() } else { 0 }
    }

    pub(crate) fn stack_pointer(&self, bank: usize) -> u64 {
        if bank == self.stack_bank() {
            self.x[usize::from(SP)]
        } else {
            self.sp[bank]
        }
    }

    pub(crate) fn set_stack_pointer(&mut self, bank: usize, value: u64) {
        if bank == self.stack_bank() {
            self.x[usize::from(SP)] = value;
        } else {
            self.sp[bank] = value;
        }
    }

    pub(crate) fn select_stack(&mut self, select: bool) {
        self.set_level(self.el, select);
    }

    fn set_level(&mut self, el: u8, sp_select: bool) {
        self.sp[self.stack_bank()] = self.x[usize::from(SP)];
        self.el = el;
        self.sp_select = sp_select;
        self.x[usize::from(SP)] = self.sp[self.stack_bank()];
    }

    /// Recomputes what depends on the level and the control registers.
    pub(crate) fn context_changed(&mut self) {
        self.update_translation();
        let enabled = self.sys.cpacr >> 20 & 3;
        let trapped = |cptr: u64| cptr >> 10 & 1 != 0;
        self.fp_trap = if self.el <= 1 && (enabled & 1 == 0 || self.el == 0 && enabled == 1) {
            Some(1)
        } else if self.el <= 2 && !self.secure() && trapped(self.sys.cptr[2]) {
            Some(2)
        } else if trapped(self.sys.cptr[3]) {
            Some(3)
        } else {
            None
        };
        self.recheck = true;
    }

    fn pstate(&self) -> u64 {
        u64::from(self.nzcv) << 28
            | u64::from(self.daif) << 6
            | u64::from(self.el) << 2
            | u64::from(self.sp_select)
    }

    fn enter(&mut self, target: u8, vector: u64, return_to: u64) {
        let to = usize::from(target);
        self.sys.spsr[to] = self.pstate();
        self.sys.elr[to] = return_to;
        let origin = match (self.el == target, self.sp_select) {
            (true, false) => 0x000,
            (true, true) => 0x200,
            (false, _) => 0x400,
        };
        self.pc = (self.sys.vbar[to] & !0x7ff) + origin + vector;
        self.daif = MASK_ALL;
        self.set_level(target, true);
        self.exclusive = None;
        self.sleeping = false;
        self.context_changed();
    }

    /// Hands an exception of the instruction at `pc` to software.
    fn take(&mut self, exception: Exception) {
        // With HCR_EL2.TGE, what EL0 does goes to EL2.
        let to_hypervisor = self.el == 0 && !self.secure() && self.sys.hcr >> 27 & 1 != 0;
        let target = exception
            .target
            .max(self.el)
            .max(if to_hypervisor { 2 } else { 1 });
        let same_level = matches!(
            exception.class,
            class::INSTRUCTION_ABORT | class::DATA_ABORT
        ) && self.el == target;
        let class = exception.class + u8::from(same_level);
        let to = usize::from(target);
        self.sys.esr[to] =
            u64::from(class) << 26 | 1 << 25 | u64::from(exception.syndrome & 0x1ff_ffff);
        if let Some(address) = exception.address {
            self.sys.far[to] = address;
        }
        let return_to = self.pc + if exception.after { 4 } else { 0 };
        self.enter(target, 0x000, return_to);
    }

    /// The level that takes a physical interrupt, if it is not masked.
    fn interrupt_target(&self, route: u32, mask: u8) -> Option<u8> {
        let to_el3 = self.sys.scr >> route & 1 != 0;
        // IMO and FMO are the HCR_EL2 bits after those of SCR_EL3; TGE
        // implies both.
        let hypervisor = 1 << (if route == 1 { 4 } else { 3 }) | 1 << 27;
        let to_el2 = !self.secure_below_el3() && self.sys.hcr & hypervisor != 0;
        let target = match (to_el3, to_el2) {
            (true, _) => 3,
            (_, true) => 2,
            _ => 1,
        };
        let masked = self.daif & mask != 0;
        let taken = match target {
            1 => self.el <= 1 && !masked,
            _ => self.el < target || self.el == target && !masked,
        };
        taken.then_some(target)
    }

    fn secure_below_el3(&self) -> bool {
        self.sys.scr & 1 == 0
    }

    /// Takes a pending interrupt, or finds out that the core may sleep on.
    fn poll_interrupts(&mut self, env: &mut impl Env) {
        self.recheck = false;
        self.update_timers(env);
        self.recheck = false;
        let lines = env.interrupts(self.context());
        if lines.any() {
            self.sleeping = false;
        }
        if lines.fiq
            && let Some(target) = self.interrupt_target(2, MASK_FIQ)
        {
            self.enter(target, 0x100, self.pc);
        } else if lines.irq
            && let Some(target) = self.interrupt_target(1, MASK_IRQ)
        {
            self.enter(target, 0x080, self.pc);
        }
        self.recheck = false;
    }

    /// `ERET`
    pub(crate) fn exception_return(&mut self) -> Result<(), Box<Stop>> {
        if self.el == 0 {
            return Err(Stop::undefined());
        }
        let from = usize::from(self.el);
        let spsr = self.sys.spsr[from];
        if spsr >> 4 & 1 != 0 {
            return Err(Trap::Unimplemented("a return to AArch32 state".into()).into());
        }
        let el = (spsr >> 2 & 3) as u8;
        let illegal = el > self.el
            || spsr >> 1 & 1 != 0
            || el == 0 && spsr & 1 != 0
            || el == 2 && self.secure_below_el3()
            || el == 1 && !self.secure_below_el3() && self.sys.hcr >> 27 & 1 != 0;
        if illegal {
            let what = format!(
                "an illegal exception return from EL{}, SPSR {spsr:#x}",
                self.el
            );
            return Err(Trap::Unimplemented(what).into());
        }
        self.pc = self.sys.elr[from];
        self.nzcv = (spsr >> 28) as u8 & 0xf;
        self.daif = (spsr >> 6) as u8 & 0xf;
        self.set_level(el, spsr & 1 != 0);
        self.exclusive = None;
        // An exception return is an event for WFE.
        self.event = true;
        self.context_changed();
        Ok(())
    }

    /// Whether fetches go through the instruction cache: `SCTLR_ELx.I`.
    fn fetches_cached(&self) -> bool {
        self.sys.sctlr[usize::from(self.el.max(1))] >> 12 & 1 != 0
    }

    #[cold]
    pub(crate) fn fp_disabled(&self, target: u8) -> Box<Stop> {
        Box::new(Stop::Exception(Exception {
            target,
            // Any condition, which is how AArch64 reports it.
            ..Stop::exception(class::FP_ACCESS, 0x01e0_0000)
        }))
    }

    fn stopped(&mut self, stop: Stop) -> Result<(), Trap> {
        match stop {
            Stop::Exception(exception) => {
                self.take(exception);
                Ok(())
            }
            Stop::Trap(trap) => Err(trap),
        }
    }

    /// Finds the memory that holds the instruction at the program counter.
    fn fetch_place(&mut self, env: &mut impl Env) -> Result<Place, Box<Stop>> {
        let pc = self.pc;
        if !pc.is_multiple_of(4) {
            return Err(Box::new(Stop::Exception(Exception {
                address: Some(pc),
                ..Stop::exception(class::PC_ALIGNMENT, 0)
            })));
        }
        self.translate(env, pc, Kind::Fetch, self.el == 0)
            .map_err(|fault| {
                Box::new(Stop::Exception(Exception {
                    address: Some(pc),
                    ..Stop::exception(class::INSTRUCTION_ABORT, fault.0.into())
                }))
            })
    }

    /// Runs up to `budget` instructions, which it counts down.
    pub fn run(
        &mut self,
        env: &mut impl Env,
        cache: &mut CodeCache,
        budget: &mut u64,
    ) -> Result<Exit, Trap> {
        self.yielded = false;
        self.recheck = true;
        // Others had their turn and may have written the memory, so the
        // reservation is lost. No one else writes during this turn.
        self.exclusive = None;
        while *budget > 0 {
            if self.recheck {
                for what in self.invalidate.drain(..) {
                    cache.invalidate(what);
                }
                if std::mem::take(&mut self.yielded) {
                    return Ok(Exit::Yielded);
                }
                if env.paused() {
                    return Ok(Exit::Paused);
                }
                self.poll_interrupts(env);
                if self.sleeping {
                    return Ok(Exit::Sleeping);
                }
            }
            let place = match self.fetch_place(env) {
                Ok(place) => place,
                Err(stop) => {
                    self.stopped(*stop)?;
                    *budget -= 1;
                    continue;
                }
            };
            let address = place.physical(env);
            if !self.fetches_cached() {
                let word = fetch(env, address).ok_or(Trap::FetchedUnmapped(self.pc))?;
                env.begin(self.pc);
                *budget -= 1;
                if let Err(stop) = self.execute(env, decode(word)) {
                    self.stopped(*stop)?;
                }
                continue;
            }
            let code = cache
                .page(address, |address| fetch(env, address))
                .ok_or(Trap::FetchedUnmapped(self.pc))?;
            // The rest of the page needs neither translation nor decoding.
            let page = self.pc & !0xfff;
            while *budget > 0 {
                let op = code[(self.pc >> 2) as usize % PAGE_WORDS];
                env.begin(self.pc);
                *budget -= 1;
                if let Err(stop) = self.execute(env, op) {
                    self.stopped(*stop)?;
                }
                if self.recheck || (self.pc ^ page) & !0xffc != 0 {
                    break;
                }
            }
        }
        Ok(Exit::Budget)
    }
}

fn fetch(env: &mut impl Env, address: u64) -> Option<u32> {
    let (base, ram) = env.ram();
    let offset = address.checked_sub(base).map(|offset| offset as usize);
    match offset.and_then(|at| ram.get(at..)?.first_chunk()) {
        Some(bytes) => Some(u32::from_le_bytes(*bytes)),
        None => env.fetch(address),
    }
}

/// Handlers find out about reserved encodings only when they run, which a
/// throwaway core is enough for.
pub(crate) fn is_defined(word: u32) -> bool {
    match decode(word) {
        Op::Undefined => false,
        Op::Vector { run, word } => run(
            &mut Cpu::new(Features {
                model: Model::CortexA35,
                core: 0,
                reset_vector: 0,
            }),
            word,
        ),
        _ => true,
    }
}

impl fmt::Display for Cpu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, row) in self.x[..32].chunks(4).enumerate() {
            write!(f, "x{:<2}", 4 * i)?;
            for value in row {
                write!(f, " {value:016x}")?;
            }
            writeln!(f)?;
        }
        write!(
            f,
            "pc={:016x} sp={:016x} EL{} {} nzcv={:04b} daif={:04b} esr={:08x?} far={:x?} elr={:x?}",
            self.pc,
            self.x[usize::from(SP)],
            self.el,
            if self.secure() {
                "secure"
            } else {
                "non-secure"
            },
            self.nzcv,
            self.daif,
            &self.sys.esr[1..],
            &self.sys.far[1..],
            &self.sys.elr[1..],
        )
    }
}
