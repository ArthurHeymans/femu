//! What a processor with 64-bit addresses needs from the chip around it, and
//! the bus between the two for a while.

use std::io;

use femu_bus::{Clock, Hit, HitKind, Width};

use crate::{Access, Audit, Pc, Recent, StopReason, Trace};

/// How often in a row software reads the time before it only waits, and how far
/// time then moves with each more.
const IDLE_READS: u32 = 32;
const IDLE_READ_NS: u64 = 100;

/// The memory and devices of a chip.
pub trait Fabric {
    /// What the bus says about who makes an access, for devices that look at it.
    type Origin: Copy;
    /// The device or memory at `addr` for an access by `origin`. Registers are
    /// 32 bits wide.
    fn memory(&mut self, addr: u64, origin: Self::Origin) -> Option<Hit<'_>>;
    /// Copies memory, without side effects, and returns how much of it there is.
    fn peek(&mut self, addr: u64, buf: &mut [u8]) -> usize;
    /// The DRAM and its address. It is empty until its addresses are in order.
    fn ram(&mut self) -> (u64, &mut [u8]);
    fn tick(&mut self);
    fn next_event_ns(&self) -> Option<u64>;
    /// When a device will be done that software keeps polling. Asked after every
    /// read, so that it is about that read.
    fn take_poll(&mut self) -> Option<u64>;
    /// Whether the chip has to start over.
    fn take_reset(&mut self) -> bool;
    fn reset(&mut self);
    fn report_gaps(&self, audit: &mut Audit);
    fn take_trace_events(&mut self) -> Vec<String>;
}

/// All of a machine but the processor: the chip on its clock, and the log. The
/// machine loop is that of the processor, which runs it in turns.
pub struct System<F> {
    pub soc: F,
    pub trace: Trace,
    clock: Clock,
    instructions: u64,
    /// Reads of the time since anything else reached the bus.
    idle_reads: u32,
}

impl<F: Fabric> System<F> {
    pub fn new(soc: F, clock: Clock, trace: Trace) -> Self {
        Self {
            soc,
            trace,
            clock,
            instructions: 0,
            idle_reads: 0,
        }
    }

    pub fn now_ns(&self) -> u64 {
        self.clock.now()
    }

    pub fn instructions(&self) -> u64 {
        self.instructions
    }

    /// Lets the devices catch up before a turn. Returns whether the chip started
    /// over, which the processor then has to do too.
    pub fn look_at_devices(&mut self) -> Result<bool, StopReason> {
        self.soc.tick();
        for event in self.soc.take_trace_events() {
            self.trace
                .firmware_event(format_args!("{event}"))
                .map_err(StopReason::Trace)?;
        }
        let reset = self.soc.take_reset();
        if reset {
            self.soc.reset();
            self.trace
                .event(format_args!("RESET"))
                .map_err(StopReason::Trace)?;
        }
        Ok(reset)
    }

    /// The bus for a turn, in which every instruction takes `instruction_ns`.
    pub fn port<'a>(
        &'a mut self,
        recent: Option<&'a mut Recent>,
        instruction_ns: u64,
    ) -> Port<'a, F> {
        let had_ram = !self.soc.ram().1.is_empty();
        Port {
            fabric: &mut self.soc,
            trace: &mut self.trace,
            clock: &self.clock,
            recent,
            idle_reads: &mut self.idle_reads,
            instruction_ns,
            pc: 0,
            began: 0,
            passed: 0,
            had_ram,
            touched_device: false,
            ram_changed: false,
            awaited_ns: None,
            error: None,
        }
    }

    /// Counts a turn, and skips the time that software would only poll away.
    /// The processor itself does something next at `timer`.
    pub fn end_turn(&mut self, turn: &Turn, timer: Option<u64>) {
        // A turn without an instruction counts too, so that a run ends.
        self.instructions += turn.instructions.max(1);
        if let Some(done) = turn.awaited_ns {
            let until = self.next_event_ns(timer).map_or(done, |at| at.min(done));
            self.pass(until.saturating_sub(self.now_ns()));
        }
    }

    /// Lets time pass until a device or the processor does something, which
    /// next does so at `timer`.
    pub fn sleep(&mut self, timer: Option<u64>) -> Result<(), StopReason> {
        let next = self.next_event_ns(timer).ok_or(StopReason::Halted)?;
        self.pass(next.saturating_sub(self.now_ns()).max(1));
        Ok(())
    }

    pub fn pass(&mut self, ns: u64) {
        self.clock.advance(ns);
    }

    fn next_event_ns(&self, timer: Option<u64>) -> Option<u64> {
        self.soc.next_event_ns().into_iter().chain(timer).min()
    }

    pub fn report_gaps(&mut self) {
        if let Some(audit) = &mut self.trace.audit {
            self.soc.report_gaps(audit);
        }
    }
}

/// The chip as its processor sees it for a turn, in which time passes with the
/// instructions.
pub struct Port<'a, F> {
    pub fabric: &'a mut F,
    pub trace: &'a mut Trace,
    clock: &'a Clock,
    recent: Option<&'a mut Recent>,
    /// Reads of the time since anything else reached the bus.
    idle_reads: &'a mut u32,
    instruction_ns: u64,
    pc: u64,
    /// Instructions that began, and how many of them the clock shows.
    began: u64,
    passed: u64,
    had_ram: bool,
    touched_device: bool,
    ram_changed: bool,
    awaited_ns: Option<u64>,
    error: Option<io::Error>,
}

/// What a turn came to.
pub struct Turn {
    pub instructions: u64,
    /// The DRAM appeared or went away, so what the processor remembers about
    /// addresses may be wrong.
    pub ram_changed: bool,
    /// Software polls a device that will have something new at this time. Time
    /// may go on until then, or until anything else happens.
    pub awaited_ns: Option<u64>,
}

impl<F: Fabric> Port<'_, F> {
    /// The instruction at `pc` starts.
    #[inline]
    pub fn begin(&mut self, pc: u64) {
        self.pc = pc;
        self.began += 1;
        if let Some(recent) = &mut self.recent {
            recent.push(Pc::Flat(pc));
        }
    }

    /// Brings the clock and the trace to the running instruction. Only what
    /// looks at them needs that, not every instruction.
    pub fn catch_up(&mut self) {
        let behind = self.began - self.passed;
        self.clock.advance(behind * self.instruction_ns);
        self.passed = self.began;
        self.trace.at = Pc::Flat(self.pc);
    }

    pub fn now_ns(&self) -> u64 {
        self.clock.now() + (self.began - self.passed) * self.instruction_ns
    }

    /// Software read the time, perhaps to wait.
    pub fn time_read(&mut self) {
        *self.idle_reads += 1;
        if *self.idle_reads > IDLE_READS {
            self.catch_up();
            self.clock.advance(IDLE_READ_NS);
        }
    }

    /// Whether the turn has to end, because the runner may be waiting for what
    /// a device did.
    pub fn touched_device(&self) -> bool {
        self.touched_device
    }

    /// Keeps the first error of the log for the end of the turn.
    pub fn note(&mut self, result: io::Result<()>) {
        if let Err(error) = result {
            self.error.get_or_insert(error);
        }
    }

    pub fn finish(mut self) -> io::Result<Turn> {
        self.catch_up();
        match self.error {
            Some(error) => Err(error),
            None => Ok(Turn {
                instructions: self.began,
                ram_changed: self.ram_changed,
                awaited_ns: self.awaited_ns,
            }),
        }
    }

    pub fn fetch<const N: usize>(&mut self, addr: u64) -> Option<[u8; N]> {
        let mut bytes = [0; N];
        (self.fabric.peek(addr, &mut bytes) == N).then_some(bytes)
    }

    pub fn read(&mut self, addr: u64, width: Width, origin: F::Origin) -> u64 {
        let (value, done) = self.access(addr, width, None, origin);
        if done == width {
            return value;
        }
        value | self.access(addr + 4, done, None, origin).0 << 32
    }

    pub fn write(&mut self, addr: u64, width: Width, value: u64, origin: F::Origin) {
        let (_, done) = self.access(addr, width, Some(value), origin);
        if done != width {
            self.access(addr + 4, done, Some(value >> 32), origin);
        }
    }

    /// Returns what was read and how wide the access was. That is less than
    /// `width` for the first half of two registers.
    fn access(
        &mut self,
        addr: u64,
        width: Width,
        write: Option<u64>,
        origin: F::Origin,
    ) -> (u64, Width) {
        self.catch_up();
        *self.idle_reads = 0;
        let mut hit = self.fabric.memory(addr, origin);
        let registers = hit.as_ref().is_none_or(|hit| hit.kind == HitKind::Register);
        let width = match width {
            Width::B8 if registers => Width::B4,
            _ => width,
        };
        let write = write.map(|value| value & width.mask());
        let value = match (&mut hit, write) {
            (Some(hit), None) => hit.device.read(hit.offset, width) & width.mask(),
            (Some(hit), Some(value)) => {
                hit.device.write(hit.offset, width, value);
                value
            }
            (None, write) => write.unwrap_or(width.mask()),
        };
        let access = Access {
            addr,
            width,
            write: write.is_some(),
            value,
        };
        let logged = self.trace.access(hit.as_ref(), access);
        self.note(logged);
        if registers {
            self.touched_device = true;
            self.ram_changed |= self.fabric.ram().1.is_empty() == self.had_ram;
            if write.is_none() {
                self.awaited_ns = self.fabric.take_poll();
            }
        }
        (value, width)
    }
}

/// Counts of a counter at `hz` that have passed at `now_ns`.
pub fn ticks(now_ns: u64, hz: u64) -> u64 {
    (u128::from(now_ns) * u128::from(hz) / 1_000_000_000) as u64
}

/// The machine time at which a counter at `hz` reaches `count`.
pub fn time_of(count: u64, hz: u64) -> u64 {
    let ns = (u128::from(count) * 1_000_000_000).div_ceil(u128::from(hz.max(1)));
    u64::try_from(ns).unwrap_or(u64::MAX)
}
