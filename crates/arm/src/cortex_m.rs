//! ARMv7E-M: the Cortex-M4F around the shared Thumb-2 interpreter.
//!
//! The instructions are those of [`Cpu`] in Thumb state. This adds what the
//! M profile does differently: two stack pointers, exceptions that stack
//! registers and return by a magic address, and the system registers in the
//! private peripheral bus (NVIC, SysTick, SCB, MPU, FPU control).

use std::fmt;

use femu_bus::Width;

use crate::cpu::Stop;
use crate::cpu::{CPSR_C, CPSR_N, CPSR_Q, CPSR_T, CPSR_V, CPSR_Z};
use crate::{Cpu, Env, Trap};

/// Interrupt inputs of the controller.
pub const INTERRUPTS: usize = 240;
const WORDS: usize = INTERRUPTS.div_ceil(32);
/// Exceptions, of which the first 16 belong to the processor.
const EXCEPTIONS: usize = 16 + INTERRUPTS;

const HARD_FAULT: usize = 3;
const BUS_FAULT: usize = 5;
const USAGE_FAULT: usize = 6;
const SVCALL: usize = 11;
const PENDSV: usize = 14;
const SYSTICK: usize = 15;

/// Private peripheral bus.
const PPB: std::ops::Range<u32> = 0xe000_0000..0xe010_0000;
/// Branching to one of these from a handler returns from the exception.
const EXC_RETURN: u32 = 0xffff_ffe0;

const FLAGS: u32 = CPSR_N | CPSR_Z | CPSR_C | CPSR_V | CPSR_Q;
/// The greater-than-or-equal flags of the DSP extension.
const GE: u32 = 0xf << 16;
/// `CONTROL`: unprivileged thread mode, process stack, floating-point context.
const CONTROL_NPRIV: u32 = 1 << 0;
const CONTROL_SPSEL: u32 = 1 << 1;
const CONTROL_FPCA: u32 = 1 << 2;

/// Priority bits that the controller implements, from the top.
const PRIORITY_MASK: u8 = 0xe0;
/// Lower than any exception.
const THREAD_PRIORITY: i32 = 256;

/// Why an instruction could not run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fault {
    /// `IBUSERR`: there is no memory to fetch from.
    Fetch,
    /// `UNDEFINSTR`
    Undefined,
    /// `INVSTATE`: a branch to an even address.
    ArmState,
    /// `NOCP`: the floating-point unit is off or lacks the operation.
    Coprocessor,
    /// `BKPT` without a debugger, which `HFSR` reports instead.
    Breakpoint,
    /// `SVC` while its priority is masked.
    MaskedCall,
}

impl Fault {
    /// The exception for it and the bit in `SHCSR` that enables that.
    fn exception(self) -> Option<(usize, u32)> {
        match self {
            Self::Fetch => Some((BUS_FAULT, 1 << 17)),
            Self::Undefined | Self::ArmState | Self::Coprocessor => Some((USAGE_FAULT, 1 << 18)),
            Self::Breakpoint | Self::MaskedCall => None,
        }
    }

    /// Its bit in `CFSR`.
    fn status(self) -> u32 {
        match self {
            Self::Fetch => 1 << 8,
            Self::Undefined => 1 << 16,
            Self::ArmState => 1 << 17,
            Self::Coprocessor => 1 << 19,
            Self::Breakpoint | Self::MaskedCall => 0,
        }
    }
}

/// `HFSR`: a fault that had no handler of its own, and a debug event.
const HFSR_FORCED: u32 = 1 << 30;
const HFSR_DEBUG: u32 = 1 << 31;
const SHCSR: u32 = 0xe000_ed24;

struct SysTick {
    enabled: bool,
    interrupt: bool,
    fired: bool,
    reload: u32,
    /// When the counter was last at the reload value.
    started_ns: u64,
    period_ns_per_tick: u64,
}

impl SysTick {
    fn period(&self) -> u64 {
        u64::from(self.reload + 1) * self.period_ns_per_tick
    }

    /// Counts the periods that ended. Returns whether one did.
    fn advance(&mut self, now: u64) -> bool {
        if !self.enabled || self.reload == 0 {
            return false;
        }
        let periods = (now - self.started_ns) / self.period();
        self.started_ns += periods * self.period();
        self.fired |= periods > 0;
        periods > 0
    }

    fn current(&self, now: u64) -> u32 {
        if !self.enabled {
            return 0;
        }
        let ticks = (now - self.started_ns) / self.period_ns_per_tick;
        self.reload - (ticks % u64::from(self.reload + 1)) as u32
    }
}

/// The system control space.
struct System {
    vectors: u32,
    enabled: [u32; WORDS],
    /// Pending exceptions, one bit each.
    pending: [bool; EXCEPTIONS],
    active: [bool; EXCEPTIONS],
    priority: [u8; EXCEPTIONS],
    levels: [u32; WORDS],
    systick: SysTick,
    cpacr: u32,
    fpccr: u32,
    /// `CFSR` and `HFSR`, cleared by ones.
    faults: u32,
    hard_faults: u32,
    /// Registers without an effect here, such as the MPU's.
    rest: std::collections::BTreeMap<u32, u32>,
    reset_requested: bool,
    now: u64,
}

impl System {
    fn new(vectors: u32, tick_ns: u64) -> Self {
        Self {
            vectors,
            enabled: [0; WORDS],
            pending: [false; EXCEPTIONS],
            active: [false; EXCEPTIONS],
            priority: [0; EXCEPTIONS],
            levels: [0; WORDS],
            systick: SysTick {
                enabled: false,
                interrupt: false,
                fired: false,
                reload: 0,
                started_ns: 0,
                period_ns_per_tick: tick_ns,
            },
            cpacr: 0,
            // Automatic and lazy stacking of the floating-point context. Here
            // it is never lazy: the registers are in the frame at once.
            fpccr: 0xc000_0000,
            faults: 0,
            hard_faults: 0,
            rest: std::collections::BTreeMap::new(),
            reset_requested: false,
            now: 0,
        }
    }

    fn priority_of(&self, exception: usize) -> i32 {
        match exception {
            1 => -3,
            2 => -2,
            3 => -1,
            _ => self.priority[exception].into(),
        }
    }

    fn active_priority(&self) -> i32 {
        let active = (1..EXCEPTIONS).filter(|&n| self.active[n]);
        active
            .map(|n| self.priority_of(n))
            .min()
            .unwrap_or(THREAD_PRIORITY)
    }

    fn can_run(&self, exception: usize) -> bool {
        match exception.checked_sub(16) {
            Some(n) => self.enabled[n / 32] >> (n % 32) & 1 != 0,
            None => true,
        }
    }

    /// The most urgent exception that waits.
    fn next(&self) -> Option<usize> {
        (1..EXCEPTIONS)
            .filter(|&n| self.pending[n] && !self.active[n] && self.can_run(n))
            .min_by_key(|&n| (self.priority_of(n), n))
    }

    /// Takes the state of the interrupt inputs. A high level keeps pending.
    fn sample(&mut self, levels: [u32; WORDS]) {
        for (word, level) in levels.into_iter().enumerate() {
            let mut high = level;
            while high != 0 {
                let n = 32 * word + high.trailing_zeros() as usize;
                high &= high - 1;
                let rose = self.levels[word] >> (n % 32) & 1 == 0;
                if n < INTERRUPTS && (rose || !self.active[16 + n]) {
                    self.pending[16 + n] = true;
                }
            }
        }
        self.levels = levels;
    }

    fn bits(&self, word: usize, of: &[bool; EXCEPTIONS]) -> u32 {
        (0..32)
            .filter(|bit| of.get(16 + 32 * word + bit).copied().unwrap_or(false))
            .fold(0, |bits, bit| bits | 1 << bit)
    }

    fn read(&mut self, addr: u32) -> u32 {
        let now = self.now;
        match addr & 0xffff_fffc {
            // DWT_CTRL and CYCCNT
            0xe000_1004 => (now / self.systick.period_ns_per_tick) as u32,
            0xe000_e004 => (WORDS as u32) - 1,
            0xe000_e010 => {
                let fired = std::mem::take(&mut self.systick.fired);
                u32::from(self.systick.enabled)
                    | u32::from(self.systick.interrupt) << 1
                    | 1 << 2
                    | u32::from(fired) << 16
            }
            0xe000_e014 => self.systick.reload,
            0xe000_e018 => self.systick.current(now),
            addr @ (0xe000_e100..0xe000_e120 | 0xe000_e180..0xe000_e1a0) => self
                .enabled
                .get((addr % 0x80 / 4) as usize)
                .copied()
                .unwrap_or(0),
            addr @ (0xe000_e200..0xe000_e220 | 0xe000_e280..0xe000_e2a0) => {
                self.bits((addr % 0x80 / 4) as usize, &self.pending)
            }
            addr @ 0xe000_e300..0xe000_e320 => self.bits((addr % 0x80 / 4) as usize, &self.active),
            addr @ 0xe000_e400..0xe000_e4f0 => self.priorities(16 + (addr - 0xe000_e400) as usize),
            // CPUID of a Cortex-M4 r0p1
            0xe000_ed00 => 0x410f_c241,
            0xe000_ed04 => {
                let active = (1..EXCEPTIONS).filter(|&n| self.active[n]);
                let current = active.min_by_key(|&n| self.priority_of(n)).unwrap_or(0);
                let next = self.next().unwrap_or(0);
                current as u32
                    | (next as u32) << 12
                    | u32::from(next >= 16) << 22
                    | u32::from(self.pending[SYSTICK]) << 26
                    | u32::from(self.pending[PENDSV]) << 28
            }
            0xe000_ed08 => self.vectors,
            0xe000_ed0c => 0xfa05_0000,
            0xe000_ed14 => 0x200,
            addr @ 0xe000_ed18..0xe000_ed24 => self.priorities(4 + (addr - 0xe000_ed18) as usize),
            0xe000_ed28 => self.faults,
            0xe000_ed2c => self.hard_faults,
            // MVFR0 and MVFR1: single precision with fused multiply-add
            0xe000_ef40 => 0x1011_0021,
            0xe000_ef44 => 0x1100_0011,
            // MPU_TYPE: eight regions
            0xe000_ed90 => 8 << 8,
            0xe000_ed88 => self.cpacr,
            0xe000_ef34 => self.fpccr,
            addr => self.rest.get(&addr).copied().unwrap_or(0),
        }
    }

    fn priorities(&self, first: usize) -> u32 {
        (0..4).fold(0, |word, i| {
            word | u32::from(self.priority[first + i]) << (8 * i)
        })
    }

    fn write(&mut self, addr: u32, width: Width, value: u32) {
        let each = |mut value: u32| {
            std::iter::from_fn(move || {
                let bit = (value != 0).then(|| value.trailing_zeros())?;
                value &= value - 1;
                Some(bit as usize)
            })
        };
        let exception = |bit: usize| 16 + 32 * (addr % 0x80 / 4) as usize + bit;
        match addr {
            0xe000_e010 => {
                let enable = value & 1 != 0;
                if enable && !self.systick.enabled {
                    self.systick.started_ns = self.now;
                }
                self.systick.enabled = enable;
                self.systick.interrupt = value & 2 != 0;
            }
            0xe000_e014 => self.systick.reload = value & 0xff_ffff,
            0xe000_e018 => {
                self.systick.started_ns = self.now;
                self.systick.fired = false;
            }
            0xe000_e100..0xe000_e120 => {
                if let Some(word) = self.enabled.get_mut((addr % 0x80 / 4) as usize) {
                    *word |= value;
                }
            }
            0xe000_e180..0xe000_e1a0 => {
                if let Some(word) = self.enabled.get_mut((addr % 0x80 / 4) as usize) {
                    *word &= !value;
                }
            }
            0xe000_e200..0xe000_e220 | 0xe000_e280..0xe000_e2a0 => {
                let set = addr < 0xe000_e280;
                for n in each(value).map(exception).filter(|&n| n < EXCEPTIONS) {
                    self.pending[n] = set;
                }
            }
            0xe000_e400..0xe000_e4f0 | 0xe000_ed18..0xe000_ed24 => {
                let first = if addr < 0xe000_ed00 {
                    16 + (addr - 0xe000_e400)
                } else {
                    4 + (addr - 0xe000_ed18)
                };
                for (i, byte) in value.to_le_bytes().into_iter().enumerate() {
                    if i < width.bytes() as usize {
                        self.priority[first as usize + i] = byte & PRIORITY_MASK;
                    }
                }
            }
            0xe000_ed04 => {
                for (bit, exception, set) in [
                    (28, PENDSV, true),
                    (27, PENDSV, false),
                    (26, SYSTICK, true),
                    (25, SYSTICK, false),
                ] {
                    if value >> bit & 1 != 0 {
                        self.pending[exception] = set;
                    }
                }
            }
            0xe000_ed08 => self.vectors = value & !0x7f,
            // AIRCR: a reset needs the key.
            0xe000_ed0c => self.reset_requested |= value >> 16 == 0x05fa && value & 4 != 0,
            0xe000_ed28..0xe000_ed2c => self.faults &= !(value << (8 * (addr & 3))),
            0xe000_ed2c => self.hard_faults &= !value,
            0xe000_ed88 => self.cpacr = value,
            0xe000_ef00 => {
                if let Some(pending) = self.pending.get_mut(16 + (value & 0x1ff) as usize) {
                    *pending = true;
                }
            }
            0xe000_ef34 => self.fpccr = value,
            _ => {
                self.rest.insert(addr, value);
            }
        }
    }
}

/// Puts the private peripheral bus in front of the memory of the SoC.
struct Bus<'a, E: Env> {
    env: &'a mut E,
    system: &'a mut System,
}

impl<E: Env> Env for Bus<'_, E> {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        if PPB.contains(&addr) {
            let word = self.system.read(addr) >> (8 * (addr & 3));
            return word & width.mask() as u32;
        }
        self.env.read_phys(addr, width)
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        if PPB.contains(&addr) {
            self.system.write(addr, width, value);
        } else {
            self.env.write_phys(addr, width, value);
        }
    }

    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        self.env.fetch_phys(addr, width)
    }
}

/// The inputs of the interrupt controller, one bit each.
pub type InterruptLevels = [u32; WORDS];

pub struct CortexM {
    /// General and floating-point registers. The stack pointer is the one in
    /// use.
    pub cpu: Cpu,
    system: System,
    /// The stack pointer that is not in use.
    other_sp: u32,
    control: u32,
    primask: bool,
    faultmask: bool,
    basepri: u8,
    /// The number of the exception being handled, or zero in thread mode.
    ipsr: usize,
    /// A fault in the handler for faults stopped the processor until reset.
    locked_up: bool,
    /// Faults for the log.
    reports: Vec<String>,
}

/// `FPCCR.ASPEN`: exceptions save the floating-point registers in use.
const AUTOMATIC_STACKING: u32 = 1 << 31;

/// Coprocessor access to the floating-point unit, in `CPACR`.
const FPU_ENABLED: u32 = 0xf << 20;

impl CortexM {
    /// A processor out of reset, whose vector table is at address zero.
    /// `cycle_ns` is the time of one tick of its SysTick.
    pub fn reset(env: &mut impl Env, cycle_ns: u64) -> Self {
        let mut cpu = Cpu::reset_cortex_a7(0);
        let start = env.read_phys(4, Width::B4);
        cpu.cpsr = cpu.cpsr & !CPSR_T | if start & 1 != 0 { CPSR_T } else { 0 };
        // The M profile has no enable besides CPACR.
        cpu.vfp.fpexc = 1 << 30;
        cpu.r[13] = env.read_phys(0, Width::B4) & !3;
        cpu.r[14] = u32::MAX;
        cpu.r[15] = start & !1;
        Self {
            cpu,
            system: System::new(0, cycle_ns),
            other_sp: 0,
            control: 0,
            primask: false,
            faultmask: false,
            basepri: 0,
            ipsr: 0,
            locked_up: false,
            reports: Vec::new(),
        }
    }

    pub fn sleeping(&self) -> bool {
        self.cpu.halted || self.locked_up
    }

    /// The faults since the last call.
    pub fn take_reports(&mut self) -> Vec<String> {
        std::mem::take(&mut self.reports)
    }

    /// Whether software asked for a reset through `AIRCR`.
    pub fn reset_requested(&self) -> bool {
        self.system.reset_requested
    }

    /// When SysTick fires next.
    pub fn next_event_ns(&self) -> Option<u64> {
        let tick = &self.system.systick;
        (tick.enabled && tick.interrupt && tick.reload != 0 && !self.locked_up)
            .then(|| tick.started_ns + tick.period())
    }

    /// Brings the clock and the interrupt inputs up to date.
    pub fn update(&mut self, now_ns: u64, levels: InterruptLevels) {
        self.system.now = now_ns;
        self.system.sample(levels);
        if self.system.systick.advance(now_ns) && self.system.systick.interrupt {
            self.system.pending[SYSTICK] = true;
        }
    }

    fn on_process_stack(&self) -> bool {
        self.ipsr == 0 && self.control & CONTROL_SPSEL != 0
    }

    /// Changes mode or `CONTROL` and exchanges the stack pointers if needed.
    fn switch(&mut self, ipsr: usize, control: u32) {
        let before = self.on_process_stack();
        self.ipsr = ipsr;
        self.control = control;
        if before != self.on_process_stack() {
            std::mem::swap(&mut self.cpu.r[13], &mut self.other_sp);
        }
    }

    /// Exceptions of this priority or a lower one have to wait.
    fn execution_priority(&self) -> i32 {
        let masks = [
            self.faultmask.then_some(-1),
            self.primask.then_some(0),
            (self.basepri != 0).then_some(self.basepri.into()),
        ];
        let masked = masks.into_iter().flatten().min().unwrap_or(THREAD_PRIORITY);
        masked.min(self.system.active_priority())
    }

    /// Takes the exception that waits, if it is urgent enough.
    fn poll(&mut self, env: &mut impl Env) {
        let Some(next) = self.system.next() else {
            return;
        };
        let priority = self.system.priority_of(next);
        // PRIMASK does not keep the processor asleep.
        if priority < self.system.active_priority() {
            self.cpu.halted = false;
        }
        if priority < self.execution_priority() {
            self.enter(env, next, self.cpu.r[15]);
        }
    }

    fn xpsr(&self) -> u32 {
        self.cpu.cpsr & (FLAGS | GE)
            | u32::from(self.cpu.is_thumb()) << 24
            | u32::from(self.cpu.it_state() & 3) << 25
            | u32::from(self.cpu.it_state() >> 2) << 10
            | self.ipsr as u32
    }

    fn enter(&mut self, env: &mut impl Env, exception: usize, return_to: u32) {
        let floating = self.control & CONTROL_FPCA != 0;
        let frame = if floating { 0x68 } else { 0x20 };
        let unaligned = self.cpu.r[13] & 4;
        let sp = self.cpu.r[13].wrapping_sub(frame) & !7;
        let xpsr = self.xpsr() | unaligned << 7;
        let [r0, r1, r2, r3] = [0, 1, 2, 3].map(|n| self.cpu.r[n]);
        let words = [
            r0,
            r1,
            r2,
            r3,
            self.cpu.r[12],
            self.cpu.r[14],
            return_to,
            xpsr,
        ];
        for (i, word) in words.into_iter().enumerate() {
            env.write_phys(sp + 4 * i as u32, Width::B4, word);
        }
        if floating {
            for i in 0..16 {
                env.write_phys(sp + 0x20 + 4 * i, Width::B4, self.cpu.vfp.s(i as usize));
            }
            env.write_phys(sp + 0x60, Width::B4, self.cpu.vfp.fpscr);
        }
        self.cpu.r[13] = sp;
        let link = match (self.ipsr != 0, self.on_process_stack()) {
            (true, _) => 0x1,
            (false, false) => 0x9,
            (false, true) => 0xd,
        };
        let basic = if floating { 0 } else { 0x10 };
        self.system.pending[exception] = false;
        self.system.active[exception] = true;
        self.switch(exception, self.control & !(CONTROL_FPCA | CONTROL_SPSEL));
        self.cpu.r[14] = 0xffff_ffe0 | basic | link;
        self.cpu.set_it_state(0);
        self.cpu.exclusive_addr = None;
        self.cpu.halted = false;
        let vector = self.system.vectors + 4 * exception as u32;
        let handler = env.read_phys(vector, Width::B4);
        self.set_thumb(handler & 1 != 0);
        self.cpu.r[15] = handler & !1;
    }

    fn set_thumb(&mut self, thumb: bool) {
        self.cpu.cpsr = self.cpu.cpsr & !CPSR_T | if thumb { CPSR_T } else { 0 };
    }

    /// Hands a fault of the instruction at `pc` to its handler, or to that for
    /// hard faults. If those are what failed, the processor locks up.
    fn fault(&mut self, env: &mut impl Env, pc: u32, fault: Fault) {
        self.system.faults |= fault.status();
        let priority = self.execution_priority();
        let enabled = self.system.rest.get(&SHCSR).copied().unwrap_or(0);
        let own = fault.exception().filter(|&(exception, enable)| {
            enabled & enable != 0 && self.system.priority_of(exception) < priority
        });
        let exception = match own {
            Some((exception, _)) => exception,
            None if self.system.priority_of(HARD_FAULT) < priority => {
                self.system.hard_faults |= match fault {
                    Fault::Breakpoint => HFSR_DEBUG,
                    _ => HFSR_FORCED,
                };
                HARD_FAULT
            }
            None => {
                self.locked_up = true;
                self.reports
                    .push(format!("LOCKUP: {fault:?} fault at {pc:08x} in a handler"));
                return;
            }
        };
        self.reports.push(format!(
            "FAULT {fault:?} at {pc:08x}: exception {exception}"
        ));
        self.enter(env, exception, pc);
    }

    /// Returns from an exception by the value that was branched to.
    fn leave(&mut self, env: &mut impl Env, how: u32) -> Result<(), Trap> {
        // To a handler, or to thread mode on either stack, each with and
        // without a floating-point frame.
        if !matches!(how | 0x10, 0xffff_fff1 | 0xffff_fff9 | 0xffff_fffd) {
            let what = format!("an exception return through {how:#010x}");
            return Err(Trap::Unimplemented(what));
        }
        self.system.active[self.ipsr] = false;
        // A level that is still high interrupts again.
        if let Some(n) = self.ipsr.checked_sub(16)
            && self.system.levels[n / 32] >> (n % 32) & 1 != 0
        {
            self.system.pending[self.ipsr] = true;
        }
        self.faultmask = false;
        let process_stack = how & 4 != 0;
        let to_thread = how & 8 != 0;
        let control = self.control & CONTROL_NPRIV | if process_stack { CONTROL_SPSEL } else { 0 };
        // Any handler number selects the main stack.
        let provisional = usize::from(!to_thread);
        self.switch(provisional, control);
        let sp = self.cpu.r[13];
        let word = |env: &mut _, i: u32| Env::read_phys(env, sp + 4 * i, Width::B4);
        for (n, i) in [(0, 0), (1, 1), (2, 2), (3, 3), (12, 4), (14, 5)] {
            self.cpu.r[n] = word(env, i);
        }
        let (pc, xpsr) = (word(env, 6), word(env, 7));
        let floating = how & 0x10 == 0;
        if floating {
            for i in 0..16 {
                let value = word(env, 8 + i);
                self.cpu.vfp.set_s(i as usize, value);
            }
            self.cpu.vfp.fpscr = word(env, 24);
            self.control |= CONTROL_FPCA;
        }
        let frame = if floating { 0x68 } else { 0x20 };
        self.cpu.r[13] = sp.wrapping_add(frame) | xpsr >> 7 & 4;
        self.cpu.r[15] = pc & !1;
        let saved = FLAGS | GE;
        self.cpu.cpsr = self.cpu.cpsr & !saved | xpsr & saved;
        self.set_thumb(xpsr >> 24 & 1 != 0);
        self.cpu
            .set_it_state((xpsr >> 25 & 3 | (xpsr >> 10 & 0x3f) << 2) as u8);
        // Only the number changes: the stack was chosen above.
        let number = (xpsr & 0x1ff) as usize;
        let resumed = self.system.active.get(number).is_some_and(|active| *active);
        let nested = self.system.active.contains(&true);
        // CCR.NONBASETHRDENA would allow thread mode below a handler.
        if if to_thread {
            number != 0 || nested
        } else {
            !resumed
        } {
            let what = format!("an exception return to {pc:08x} with xPSR {xpsr:#010x}");
            return Err(Trap::Unimplemented(what));
        }
        self.ipsr = number;
        self.cpu.exclusive_addr = None;
        Ok(())
    }

    fn privileged(&self) -> bool {
        self.ipsr != 0 || self.control & CONTROL_NPRIV == 0
    }

    /// Runs one instruction, or takes an exception.
    pub fn step(&mut self, env: &mut impl Env) -> Result<(), Trap> {
        if self.locked_up {
            return Ok(());
        }
        self.poll(env);
        if self.cpu.halted {
            return Ok(());
        }
        let pc = self.cpu.r[15];
        env.begin(pc);
        if !self.cpu.is_thumb() {
            self.fault(env, pc, Fault::ArmState);
            return Ok(());
        }
        let Some(first) = env.fetch_phys(pc, Width::B2) else {
            self.fault(env, pc, Fault::Fetch);
            return Ok(());
        };
        let first = first as u16;
        let second = if first >= 0xe800 {
            let Some(second) = env.fetch_phys(pc.wrapping_add(2), Width::B2) else {
                self.fault(env, pc, Fault::Fetch);
                return Ok(());
            };
            second as u16
        } else {
            0
        };
        let skipped =
            self.cpu.in_it_block() && !self.cpu.cond_passed(u32::from(self.cpu.it_state() >> 4));
        if !skipped && self.special(env, first, second) {
            return Ok(());
        }
        let kind = if skipped {
            Kind::Common
        } else {
            Kind::of(first, second)
        };
        if kind == Kind::Foreign {
            self.fault(env, pc, Fault::Undefined);
            return Ok(());
        }
        if matches!(kind, Kind::Float | Kind::NoCoprocessor) {
            // CPACR gives access to nobody, privileged software or everybody.
            let enabled = match self.system.cpacr >> 20 & 3 {
                3 => true,
                1 => self.privileged(),
                _ => false,
            };
            if !enabled || kind == Kind::NoCoprocessor {
                self.fault(env, pc, Fault::Coprocessor);
                return Ok(());
            }
            if self.system.fpccr & AUTOMATIC_STACKING != 0 {
                self.control |= CONTROL_FPCA;
            }
        }
        // The access is checked above.
        self.cpu.cp15.cpacr = FPU_ENABLED;
        let mut bus = Bus {
            env,
            system: &mut self.system,
        };
        match self.cpu.execute_thumb(&mut bus, first, second) {
            Ok(()) => {}
            Err(Stop::Undefined) => {
                self.fault(env, pc, Fault::Undefined);
                return Ok(());
            }
            Err(Stop::Trap(trap)) => return Err(*trap),
            Err(Stop::DataAbort(_)) => {
                let what = format!("a data abort at {pc:08x} without an MMU");
                return Err(Trap::Unimplemented(what));
            }
        }
        // The branch moved bit 0 into the Thumb state.
        let target = self.cpu.r[15] | u32::from(self.cpu.is_thumb());
        if target >= EXC_RETURN && self.ipsr != 0 {
            self.leave(env, target)?;
        }
        Ok(())
    }

    /// Runs the instructions that differ from the A profile.
    fn special(&mut self, env: &mut impl Env, first: u16, second: u16) -> bool {
        let pc = self.cpu.r[15];
        let length = match (first, second) {
            // SVC
            (0xdf00..=0xdfff, _) => {
                if self.system.priority_of(SVCALL) >= self.execution_priority() {
                    self.fault(env, pc, Fault::MaskedCall);
                    return true;
                }
                self.cpu.advance_it();
                self.enter(env, SVCALL, pc.wrapping_add(2));
                return true;
            }
            (0xbe00..=0xbeff, _) => {
                self.fault(env, pc, Fault::Breakpoint);
                return true;
            }
            // CPSIE, CPSID
            (0xb660..=0xb67f, _) => {
                let disable = first & 0x10 != 0;
                // Without privilege it does nothing.
                let first = if self.privileged() { first } else { 0 };
                if first & 2 != 0 {
                    self.primask = disable;
                }
                if first & 1 != 0 {
                    self.faultmask = disable;
                }
                2
            }
            // MRS, MSR
            (0xf3ef, 0x8000..=0x8fff) => {
                let value = self.read_special(second & 0xff);
                self.cpu.r[usize::from(second >> 8 & 0xf)] = value;
                4
            }
            (0xf380..=0xf38f, 0x8000..=0x8fff) => {
                let value = self.cpu.r[usize::from(first & 0xf)];
                self.write_special(second, value);
                4
            }
            _ => return false,
        };
        self.cpu.r[15] = pc.wrapping_add(length);
        self.cpu.advance_it();
        true
    }

    fn read_special(&self, register: u16) -> u32 {
        let process = self.on_process_stack();
        match register {
            0..=3 => {
                let flags = self.cpu.cpsr & (FLAGS | GE);
                let number = self.ipsr as u32;
                flags | (number * u32::from(register & 1 != 0))
            }
            5..=7 => self.ipsr as u32 * u32::from(register & 1 != 0),
            20 => self.control,
            _ if !self.privileged() => 0,
            8 if process => self.other_sp,
            9 if !process => self.other_sp,
            8 | 9 => self.cpu.r[13],
            16 => self.primask.into(),
            17 | 18 => self.basepri.into(),
            19 => self.faultmask.into(),
            _ => 0,
        }
    }

    /// `MSR`, with the register and mask fields of its second halfword.
    fn write_special(&mut self, fields: u16, value: u32) {
        let process = self.on_process_stack();
        match fields & 0xff {
            0..=3 => {
                let flags = if fields & 1 << 11 != 0 { FLAGS } else { 0 };
                let greater = if fields & 1 << 10 != 0 { GE } else { 0 };
                let mask = flags | greater;
                self.cpu.cpsr = self.cpu.cpsr & !mask | value & mask;
            }
            _ if !self.privileged() => {}
            8 | 9 => {
                let sp = if (fields & 0xff == 9) == process {
                    &mut self.cpu.r[13]
                } else {
                    &mut self.other_sp
                };
                *sp = value & !3;
            }
            16 => self.primask = value & 1 != 0,
            17 => self.basepri = value as u8 & PRIORITY_MASK,
            // BASEPRI_MAX only raises the level.
            18 => {
                let value = value as u8 & PRIORITY_MASK;
                if value != 0 && (self.basepri == 0 || value < self.basepri) {
                    self.basepri = value;
                }
            }
            19 => self.faultmask = value & 1 != 0,
            // A handler cannot leave the main stack.
            20 if self.ipsr != 0 => {
                let kept = self.control & CONTROL_SPSEL;
                self.control = value & (CONTROL_NPRIV | CONTROL_FPCA) | kept;
            }
            20 => self.switch(self.ipsr, value & 7),
            _ => {}
        }
    }
}

/// What an instruction is to a Cortex-M4. The interpreter also knows those that
/// only the A profile has.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Common,
    /// Single precision, and moves of doubles.
    Float,
    /// For a coprocessor that is not there, or an FPU with doubles.
    NoCoprocessor,
    /// Advanced SIMD and what is undefined for good.
    Foreign,
}

impl Kind {
    fn of(first: u16, second: u16) -> Self {
        match first >> 8 {
            0xef | 0xff => Self::Foreign,
            // Of the control instructions, MSR and MRS of the SPSR, CPS.W and
            // SUBS PC, LR belong to the A profile.
            0xf3 if second & 0xd000 == 0x8000
                && (matches!(first & 0xff, 0x90..=0x9f | 0xde | 0xff)
                    || matches!(first & 0xff, 0x80..=0x8f | 0xef) && second & 0x2000 != 0
                    || first == 0xf3af && second & 0x0700 != 0) =>
            {
                Self::Foreign
            }
            // BLX to a label, which would enter ARM state
            0xf0..=0xf7 if second & 0xd000 == 0xc000 => Self::Foreign,
            // SETEND
            0xb6 if first & 0xf0 == 0x50 => Self::Foreign,
            // UDF.W. Other unknown instructions stop the run, as they may be
            // ones that the interpreter lacks.
            0xf7 if first & 0xf0 == 0xf0 && second & 0xf000 == 0xa000 => Self::Foreign,
            // Loads have bit 4 set.
            0xf9 if first & 0x10 == 0 => Self::Foreign,
            0xec..=0xee | 0xfc..=0xfe => {
                let coprocessor = second >> 8 & 0xf;
                let calculates = first >> 8 == 0xee && second & 0x10 == 0;
                // VCVT.F64.F32, which is encoded with the single ones.
                let widens = first & 0xffbf == 0xeeb7 && second & 0x0fd0 == 0x0ac0;
                match coprocessor {
                    10 if !widens => Self::Float,
                    11 if !calculates => Self::Float,
                    _ => Self::NoCoprocessor,
                }
            }
            _ => Self::Common,
        }
    }
}

impl fmt::Display for CortexM {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, row) in self.cpu.r.chunks(8).enumerate() {
            write!(f, "r{:<2}", 8 * i)?;
            for value in row {
                write!(f, " {value:08x}")?;
            }
            writeln!(f)?;
        }
        write!(
            f,
            "xpsr={:08x} control={} primask={} basepri={:02x} exception={}{}",
            self.xpsr(),
            self.control,
            self.primask,
            self.basepri,
            self.ipsr,
            if self.cpu.halted { " (wfi)" } else { "" }
        )
    }
}
