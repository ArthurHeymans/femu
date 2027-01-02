//! The machine loop of a SoC with one C906.

use femu_bus::{Clock, Width};
use femu_core::fabric::{Port, System, ticks};
use femu_core::{Coverage, Fabric, Pc, Recent, Runnable, StopReason, Trace};

use super::{Cpu, Env, Exit, Privilege};
use crate::Trap;

/// Machine time of an instruction, at 1 GHz.
const INSTRUCTION_NS: u64 = 1;
/// The devices get a look at least once per this many instructions.
const QUANTUM: u64 = 2_000;

/// What the chip around the hart gives it.
/// The interrupt controller of T-Head looks at the privilege of an access.
pub trait Soc: Fabric<Origin = Privilege> {
    /// The interrupt inputs, in the bit positions of `mip`.
    fn interrupts(&mut self) -> u64;
    /// What the `time` register counts per second.
    fn time_hz(&self) -> u64;
    /// Where the PLIC and the CLINT are.
    fn interrupt_base(&self) -> u64;
    /// Where the boot ROM leaves the hart, in machine mode.
    fn entry(&self) -> u64;
}

pub struct Machine<S: Soc> {
    cpu: Cpu,
    pub system: System<S>,
}

impl<S: Soc> Machine<S> {
    pub fn new(soc: S, clock: Clock, trace: Trace) -> Self {
        Self {
            cpu: Cpu::new(soc.entry(), soc.interrupt_base()),
            system: System::new(soc, clock, trace),
        }
    }

    /// Runs until the next look at the devices, for `limit` instructions at
    /// most.
    fn turn(&mut self, limit: u64, recent: Option<&mut Recent>) -> Result<(), StopReason> {
        if self.system.look_at_devices()? {
            let soc = &self.system.soc;
            self.cpu = Cpu::new(soc.entry(), soc.interrupt_base());
        }
        let mut bus = Bus {
            time_hz: self.system.soc.time_hz(),
            port: self.system.port(recent, INSTRUCTION_NS),
        };
        let exit = self.cpu.run(&mut bus, limit.min(QUANTUM));
        let turn = bus.port.finish().map_err(StopReason::Trace)?;
        let exit = exit.map_err(|trap| match trap {
            Trap::Unimplemented(what) => StopReason::Unimplemented(what),
            Trap::FetchedUnmapped(addr) => StopReason::FetchedUnmapped(addr),
        })?;
        if turn.ram_changed {
            self.cpu.flush_tlb();
        }
        // The timers of the hart are devices here.
        self.system.end_turn(&turn, None);
        match exit {
            Exit::Sleeping => self.system.sleep(None),
            Exit::Ready => Ok(()),
        }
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

    fn read(&mut self, addr: u64, width: Width, privilege: Privilege) -> u64 {
        self.port.read(addr, width, privilege)
    }

    fn write(&mut self, addr: u64, width: Width, value: u64, privilege: Privilege) {
        self.port.write(addr, width, value, privilege);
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
        let left = limit.saturating_sub(self.instructions());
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
        self.system.instructions()
    }

    fn trace(&self) -> &Trace {
        &self.system.trace
    }

    fn trace_mut(&mut self) -> &mut Trace {
        &mut self.system.trace
    }

    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        self.system.soc.peek(addr, buf)
    }

    fn report_gaps(&mut self) {
        self.system.report_gaps();
    }

    fn dump_state(&self) {
        eprintln!("{}", self.cpu);
    }
}
