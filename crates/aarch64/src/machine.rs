//! The machine loop of a SoC with one Cortex-A53, which comes out of reset in
//! AArch32 state.

use femu_arm::ResetState;
use femu_bus::{Clock, Line, Width};
use femu_core::fabric::{Port, ticks, time_of};
use femu_core::{Coverage, Fabric, Pc, Recent, Runnable, StopReason, Trace};

use crate::{CodeCache, Context, Cpu, Env, Exit, Features, Interrupts, Model, SysReg, Timer, Trap};

/// Machine time of an instruction.
const INSTRUCTION_NS: u64 = 1;
/// The devices get a look at least once per this many instructions.
const QUANTUM: u64 = 2_000;
/// How long a core sleeps in `WFE`, where the event stream or another core would
/// wake it.
const YIELD_NS: u64 = 1_000;

/// What the chip around the core gives it.
pub trait Soc: Fabric {
    /// The next access is a secure one, or not.
    fn set_secure_access(&mut self, secure: bool);
    fn interrupts(&mut self) -> Interrupts;
    fn timer_output(&mut self, timer: Timer, level: bool);
    /// What the system counter counts per second.
    fn counter_hz(&self) -> u64;
    /// Where the boot ROM leaves the core, in AArch32 state.
    fn entry(&self) -> u32;
    /// Where the core starts after a warm reset (`RVBAR`).
    fn reset_vector(&self) -> u64;
}

struct Aarch32 {
    cpu: femu_arm::Cpu,
    /// The outputs of its timers. The physical one is that of secure state.
    physical: Line,
    virt: Line,
}

/// The core in one of its two execution states. Only a warm reset switches.
enum Core {
    Aarch32(Box<Aarch32>),
    Aarch64(Box<Cpu>),
}

impl Core {
    fn aarch32(entry: u32, counter_hz: u64) -> Self {
        let mut cpu = femu_arm::Cpu::reset_cortex_a53(0);
        cpu.r[15] = entry;
        cpu.cp15.timer_hz = counter_hz as u32;
        cpu.cp15.cntfrq = 0;
        let (physical, virt) = (Line::new(), Line::new());
        cpu.cp15.attach_timer_irqs(physical.clone(), virt.clone());
        Self::Aarch32(Box::new(Aarch32 {
            cpu,
            physical,
            virt,
        }))
    }

    fn aarch64(reset_vector: u64) -> Self {
        Self::Aarch64(Box::new(Cpu::new(Features {
            model: Model::CortexA53,
            core: 0,
            reset_vector,
        })))
    }

    fn pc(&self) -> u64 {
        match self {
            Self::Aarch32(core) => core.cpu.r[15].into(),
            Self::Aarch64(cpu) => cpu.pc,
        }
    }
}

pub struct Machine<S: Soc> {
    core: Core,
    code: CodeCache,
    pub soc: S,
    clock: Clock,
    pub trace: Trace,
    instructions: u64,
    /// Reads of the time since anything else reached the bus.
    idle_reads: u32,
}

impl<S: Soc> Machine<S> {
    pub fn new(soc: S, clock: Clock, trace: Trace) -> Self {
        Self {
            core: Core::aarch32(soc.entry(), soc.counter_hz()),
            code: CodeCache::default(),
            soc,
            clock,
            trace,
            instructions: 0,
            idle_reads: 0,
        }
    }

    fn look_at_devices(&mut self) -> Result<(), StopReason> {
        self.soc.tick();
        for event in self.soc.take_trace_events() {
            self.trace
                .firmware_event(format_args!("{event}"))
                .map_err(StopReason::Trace)?;
        }
        if self.soc.take_reset() {
            self.soc.reset();
            self.core = Core::aarch32(self.soc.entry(), self.soc.counter_hz());
            self.code = CodeCache::default();
            self.trace
                .event(format_args!("RESET"))
                .map_err(StopReason::Trace)?;
        }
        Ok(())
    }

    /// Passes on the timers in AArch32 state. In AArch64 state, the core does.
    fn update_aarch32_timers(&mut self) {
        if let Core::Aarch32(core) = &mut self.core {
            core.cpu.cp15.tick_timers(self.clock.now());
            self.soc.timer_output(Timer::Secure, core.physical.level());
            self.soc.timer_output(Timer::Virtual, core.virt.level());
        }
    }

    /// Runs until the next look at the devices, for `limit` instructions at
    /// most.
    fn turn(&mut self, limit: u64, recent: Option<&mut Recent>) -> Result<(), StopReason> {
        self.look_at_devices()?;
        self.update_aarch32_timers();
        let mut port = Bus {
            counter_hz: self.soc.counter_hz(),
            port: Port::new(
                &mut self.soc,
                &self.clock,
                &mut self.trace,
                recent,
                &mut self.idle_reads,
                INSTRUCTION_NS,
            ),
        };
        let mut left = limit.min(QUANTUM);
        let exit = match &mut self.core {
            Core::Aarch32(core) => {
                let cpu = &mut core.cpu;
                cpu.run(&mut port, left).map_err(|trap| match trap {
                    femu_arm::Trap::Unimplemented(what) => StopReason::Unimplemented(what),
                    femu_arm::Trap::FetchedUnmapped(at) => StopReason::FetchedUnmapped(at.into()),
                })?;
                if cpu.halted {
                    Exit::Sleeping
                } else {
                    Exit::Budget
                }
            }
            Core::Aarch64(cpu) => {
                cpu.run(&mut port, &mut self.code, &mut left)
                    .map_err(|trap| match trap {
                        Trap::Unimplemented(what) => StopReason::Unimplemented(what),
                        Trap::FetchedUnmapped(at) => StopReason::FetchedUnmapped(at),
                    })?
            }
        };
        let turn = port.port.finish().map_err(StopReason::Trace)?;
        // A turn without an instruction counts too, so that a run ends.
        self.instructions += turn.instructions.max(1);
        if turn.ram_changed {
            // What is cached says if an address is in the DRAM.
            if let Core::Aarch64(cpu) = &mut self.core {
                cpu.flush_tlb();
            }
            self.code = CodeCache::default();
        }
        if let Some(done) = turn.awaited_ns {
            let now = self.clock.now();
            let until = self.next_event_ns().map_or(done, |at| at.min(done));
            self.clock.advance(until.saturating_sub(now));
        }
        match exit {
            Exit::Sleeping => self.sleep(),
            Exit::Yielded => {
                self.clock.advance(YIELD_NS);
                Ok(())
            }
            Exit::Budget | Exit::Paused => Ok(()),
        }
    }

    /// When a device or a timer of the core next does something.
    fn next_event_ns(&self) -> Option<u64> {
        let timer = match &self.core {
            Core::Aarch32(core) => core.cpu.cp15.next_timer_ns(self.clock.now()),
            Core::Aarch64(cpu) => {
                let count = cpu.next_timer();
                count.map(|count| time_of(count, self.soc.counter_hz()))
            }
        };
        self.soc.next_event_ns().into_iter().chain(timer).min()
    }

    /// Lets time pass until something wakes the core, or resets it if that is
    /// what it sleeps for.
    fn sleep(&mut self) -> Result<(), StopReason> {
        if let Core::Aarch32(core) = &self.core
            && let Some(state) = core.cpu.warm_reset()
        {
            let vector = self.soc.reset_vector();
            self.core = match state {
                ResetState::Aarch64 => Core::aarch64(vector),
                ResetState::Aarch32 => Core::aarch32(vector as u32, self.soc.counter_hz()),
            };
            let event = format_args!("warm reset to {state:?} state at {vector:#x}");
            return self.trace.firmware_event(event).map_err(StopReason::Trace);
        }
        // An interrupt wakes it even if it is masked.
        self.update_aarch32_timers();
        if self.soc.interrupts().any() {
            return Ok(());
        }
        let next = self.next_event_ns().ok_or(StopReason::Halted)?;
        let now = self.clock.now();
        self.clock.advance(next.saturating_sub(now).max(1));
        Ok(())
    }
}

/// The bus as the core sees it for a turn.
struct Bus<'a, S> {
    port: Port<'a, S>,
    counter_hz: u64,
}

impl<S: Soc> Bus<'_, S> {
    fn unmodelled_register(&mut self, domain: &str, key: u32, name: &str, write: bool, value: u64) {
        self.port.catch_up();
        if let Some(audit) = &mut self.port.trace.audit {
            audit.sysreg(domain, key, write, value, Coverage::Unmodelled);
        }
        let line = format_args!("{name} = {value:#x} (unmodelled)");
        let logged = self.port.trace.event(line);
        self.port.note(logged);
    }
}

impl<S: Soc> Env for Bus<'_, S> {
    #[inline]
    fn ram(&mut self) -> (u64, &mut [u8]) {
        self.port.fabric.ram()
    }

    fn read(&mut self, addr: u64, width: Width, context: Context) -> u64 {
        self.port.fabric.set_secure_access(context.secure);
        self.port.read(addr, width)
    }

    fn write(&mut self, addr: u64, width: Width, value: u64, context: Context) {
        self.port.fabric.set_secure_access(context.secure);
        self.port.write(addr, width, value);
    }

    fn fetch(&mut self, addr: u64) -> Option<u32> {
        self.port.fetch(addr).map(u32::from_le_bytes)
    }

    fn interrupts(&mut self, _context: Context) -> Interrupts {
        self.port.fabric.interrupts()
    }

    fn counter(&self) -> u64 {
        ticks(self.port.now_ns(), self.counter_hz)
    }

    fn counter_polled(&mut self) {
        self.port.time_read();
    }

    fn paused(&self) -> bool {
        self.port.touched_device()
    }

    fn timer_output(&mut self, timer: Timer, level: bool) {
        self.port.fabric.timer_output(timer, level);
    }

    /// The GIC of a Cortex-A53 here is a GIC-400, which has none.
    fn read_gic(&mut self, _reg: SysReg, _context: Context) -> Option<u64> {
        None
    }

    fn write_gic(&mut self, _reg: SysReg, _value: u64, _context: Context) -> Option<()> {
        None
    }

    fn unmodelled(&mut self, reg: SysReg, write: bool, value: u64) {
        let op = if write { "msr" } else { "mrs" };
        let name = format!("{op} {reg}");
        self.unmodelled_register("ca53", reg.0.into(), &name, write, value);
    }

    #[inline]
    fn begin(&mut self, pc: u64) {
        self.port.begin(pc);
    }
}

/// The core before its warm reset. It is secure then.
impl<S: Soc> femu_arm::Env for Bus<'_, S> {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        self.port.fabric.set_secure_access(true);
        self.port.read(addr.into(), width) as u32
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        self.port.fabric.set_secure_access(true);
        self.port.write(addr.into(), width, value.into());
    }

    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        match width {
            Width::B2 => {
                let half = self.port.fetch(addr.into())?;
                Some(u16::from_le_bytes(half).into())
            }
            _ => self.port.fetch(addr.into()).map(u32::from_le_bytes),
        }
    }

    fn begin(&mut self, pc: u32) {
        self.port.begin(pc.into());
    }

    fn irq_pending(&mut self) -> bool {
        self.port.fabric.interrupts().irq
    }

    fn fiq_pending(&mut self) -> bool {
        self.port.fabric.interrupts().fiq
    }

    fn clock_now_ns(&self) -> u64 {
        self.port.now_ns()
    }

    fn poll_timer(&mut self) {
        self.port.time_read();
    }

    fn cp15_unmodelled(&mut self, crn: u8, opc1: u8, crm: u8, opc2: u8, write: bool, val: u32) {
        let op = if write { "mcr" } else { "mrc" };
        let name = format!("{op} p15, {opc1}, c{crn}, c{crm}, {opc2}");
        let key = [crn, opc1, crm, opc2]
            .iter()
            .fold(0, |key, &part| key << 4 | u32::from(part));
        self.unmodelled_register("ca53.cp15", key, &name, write, val.into());
    }

    fn paused(&self) -> bool {
        self.port.touched_device()
    }
}

impl<S: Soc> Runnable for Machine<S> {
    fn step(&mut self) -> Result<(), StopReason> {
        self.turn(1, None)
    }

    fn burst(&mut self, limit: u64, recent: &mut Recent) -> Result<(), StopReason> {
        let left = limit.saturating_sub(self.instructions);
        if left == 0 {
            return Ok(());
        }
        self.turn(left, Some(recent))
    }

    fn pc(&self) -> Pc {
        Pc::Flat(self.core.pc())
    }

    fn disassemble(&mut self) -> String {
        format!("pc={:08x}", self.core.pc())
    }

    fn instructions(&self) -> u64 {
        self.instructions
    }

    fn trace(&self) -> &Trace {
        &self.trace
    }

    fn trace_mut(&mut self) -> &mut Trace {
        &mut self.trace
    }

    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        self.soc.peek(addr, buf)
    }

    fn report_gaps(&mut self) {
        if let Some(audit) = &mut self.trace.audit {
            self.soc.report_gaps(audit);
        }
    }

    fn dump_state(&self) {
        match &self.core {
            Core::Aarch32(core) => eprintln!("{}", core.cpu),
            Core::Aarch64(cpu) => eprintln!("{cpu}"),
        }
    }
}
