//! The machine loop of a SoC with one C906.

use femu_bus::{Clock, Width};
use femu_core::fabric::{Port, ticks};
use femu_core::{Coverage, Fabric, Pc, Recent, Runnable, StopReason, Trace};

use super::{Cpu, Env, Exit, Privilege};
use crate::Trap;

/// Machine time of an instruction, at 1 GHz.
const INSTRUCTION_NS: u64 = 1;
/// The devices get a look at least once per this many instructions.
const QUANTUM: u64 = 2_000;

/// What the chip around the hart gives it.
pub trait Soc: Fabric {
    /// The interrupt inputs, in the bit positions of `mip`.
    fn interrupts(&mut self) -> u64;
    /// The next accesses have this privilege, which the interrupt controller
    /// of T-Head looks at.
    fn set_privilege(&mut self, privilege: Privilege);
    /// What the `time` register counts per second.
    fn time_hz(&self) -> u64;
    /// Where the PLIC and the CLINT are.
    fn interrupt_base(&self) -> u64;
    /// Where the boot ROM leaves the hart, in machine mode.
    fn entry(&self) -> u64;
}

pub struct Machine<S: Soc> {
    cpu: Cpu,
    pub soc: S,
    clock: Clock,
    pub trace: Trace,
    instructions: u64,
    idle_reads: u32,
}

impl<S: Soc> Machine<S> {
    pub fn new(soc: S, clock: Clock, trace: Trace) -> Self {
        Self {
            cpu: Cpu::new(soc.entry(), soc.interrupt_base()),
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
            self.cpu = Cpu::new(self.soc.entry(), self.soc.interrupt_base());
            self.trace
                .event(format_args!("RESET"))
                .map_err(StopReason::Trace)?;
        }
        Ok(())
    }

    /// Runs until the next look at the devices, for `limit` instructions at
    /// most.
    fn turn(&mut self, limit: u64, recent: Option<&mut Recent>) -> Result<(), StopReason> {
        self.look_at_devices()?;
        let mut bus = Bus {
            time_hz: self.soc.time_hz(),
            port: Port::new(
                &mut self.soc,
                &self.clock,
                &mut self.trace,
                recent,
                &mut self.idle_reads,
                INSTRUCTION_NS,
            ),
        };
        let exit = self.cpu.run(&mut bus, limit.min(QUANTUM));
        let turn = bus.port.finish().map_err(StopReason::Trace)?;
        let exit = exit.map_err(|trap| match trap {
            Trap::Unimplemented(what) => StopReason::Unimplemented(what),
            Trap::FetchedUnmapped(addr) => StopReason::FetchedUnmapped(addr),
        })?;
        // A turn without an instruction counts too, so that a run ends.
        self.instructions += turn.instructions.max(1);
        if turn.ram_changed {
            self.cpu.flush_tlb();
        }
        if let Some(done) = turn.awaited_ns {
            let now = self.clock.now();
            let until = self.soc.next_event_ns().map_or(done, |at| at.min(done));
            self.clock.advance(until.saturating_sub(now));
        }
        if exit == Exit::Sleeping {
            // The timers of the hart are devices here.
            let next = self.soc.next_event_ns().ok_or(StopReason::Halted)?;
            let now = self.clock.now();
            self.clock.advance(next.saturating_sub(now).max(1));
        }
        Ok(())
    }
}

/// The bus as the hart sees it for a turn.
struct Bus<'a, S> {
    port: Port<'a, S>,
    time_hz: u64,
}

impl<S: Soc> Env for Bus<'_, S> {
    #[inline]
    fn ram(&mut self) -> (u64, &mut [u8]) {
        self.port.fabric.ram()
    }

    fn read(&mut self, addr: u64, width: Width) -> u64 {
        self.port.read(addr, width)
    }

    fn write(&mut self, addr: u64, width: Width, value: u64) {
        self.port.write(addr, width, value);
    }

    fn set_privilege(&mut self, privilege: Privilege) {
        self.port.fabric.set_privilege(privilege);
    }

    fn fetch(&mut self, addr: u64) -> Option<u16> {
        self.port.fetch(addr).map(u16::from_le_bytes)
    }

    fn read_table(&mut self, addr: u64) -> Option<u64> {
        self.port.fetch(addr).map(u64::from_le_bytes)
    }

    fn interrupts(&mut self) -> u64 {
        // The timers of the hart are on the bus and follow the clock.
        self.port.catch_up();
        self.port.fabric.interrupts()
    }

    fn time(&self) -> u64 {
        ticks(self.port.now_ns(), self.time_hz)
    }

    fn time_read(&mut self) {
        self.port.time_read();
    }

    fn paused(&self) -> bool {
        self.port.touched_device()
    }

    #[inline]
    fn begin(&mut self, pc: u64) {
        self.port.begin(pc);
    }

    fn missing_csr(&mut self, csr: u16, write: bool, value: u64) {
        self.port.catch_up();
        if let Some(audit) = &mut self.port.trace.audit {
            audit.sysreg("c906", csr.into(), write, value, Coverage::Unmodelled);
        }
        let op = if write { "write" } else { "read" };
        let line = format_args!("CSR {op} {csr:#05x} (does not exist)");
        let logged = self.port.trace.event(line);
        self.port.note(logged);
    }

    fn weak_device_access(&mut self, va: u64) {
        self.port.catch_up();
        let line = format_args!("device access at {va:#x} through a page without strong order");
        let logged = self.port.trace.firmware_event(line);
        self.port.note(logged);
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
        Pc::Flat(self.cpu.pc)
    }

    fn disassemble(&mut self) -> String {
        format!("pc={:08x}", self.cpu.pc)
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
        eprintln!("{}", self.cpu);
    }
}
