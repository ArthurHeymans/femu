//! The GIC-400 as the chips with Cortex-A cores have it, and those chips as
//! the 32-bit processors see them.

use femu_arm::{Cpu, MemAccess, Soc};
use femu_bus::{Clock, Device, Hit, Line};
use femu_core::{Audit, Fabric};
use femu_gic::{Gic400, Gicc, Gicd, PPI_PHYS_TIMER, PPI_VIRT_TIMER, SPI_BASE};

use crate::OSC24M;
use crate::chip::{Chip, Interrupts, Variant};

/// What the `CBAR` of the processors says.
pub const GIC_BASE: u32 = 0x01c8_0000;

#[derive(Clone, Copy, Debug)]
pub enum Part {
    Distributor,
    CpuInterface,
}

/// The registers, as some software sees them.
pub struct Registers {
    pub distributor: Gicd,
    pub cpu_interface: Gicc,
}

impl Registers {
    pub fn part(&mut self, part: Part) -> &mut dyn Device {
        match part {
            Part::Distributor => &mut self.distributor,
            Part::CpuInterface => &mut self.cpu_interface,
        }
    }
}

pub struct Gic {
    pub gic: Gic400,
    registers: Registers,
}

impl Interrupts for Gic {
    type Part = Part;
    type Origin = ();

    fn new(_clock: &Clock) -> Self {
        let gic = Gic400::new();
        let registers = Registers {
            distributor: gic.distributor(),
            cpu_interface: gic.cpu_interface(),
        };
        Self { gic, registers }
    }

    fn line(&self, number: u32) -> Line {
        self.gic.line(SPI_BASE + number)
    }

    fn part(&mut self, part: Part, (): ()) -> &mut dyn Device {
        self.registers.part(part)
    }

    fn reset(&mut self) {
        self.gic.reset();
    }
}

impl<V: Variant<Interrupts = Gic>> Chip<V> {
    /// Connects the timers of the processor, which count the crystal.
    pub fn attach_cpu_timers(&self, cpu: &mut Cpu) {
        let gic = &self.interrupts.gic;
        cpu.cp15.timer_hz = OSC24M;
        cpu.cp15.cntfrq = 0;
        cpu.cp15
            .attach_timer_irqs(gic.line(PPI_PHYS_TIMER), gic.line(PPI_VIRT_TIMER));
    }
}

impl<V: Variant<Interrupts = Gic>> Soc for Chip<V> {
    fn memory(&mut self, addr: u32, _access: MemAccess) -> Option<Hit<'_>> {
        Fabric::memory(self, addr.into(), ())
    }

    fn peek(&mut self, addr: u32, buf: &mut [u8]) -> usize {
        Fabric::peek(self, addr.into(), buf)
    }

    fn ram_window(&mut self) -> Option<(u32, &mut [u8])> {
        let (base, ram) = self.ram();
        (!ram.is_empty()).then_some((base as u32, ram))
    }

    fn tick(&mut self) {
        Fabric::tick(self);
    }

    fn next_event_ns(&self) -> Option<u64> {
        Fabric::next_event_ns(self)
    }

    fn take_poll(&mut self) -> Option<u64> {
        Fabric::take_poll(self)
    }

    fn irq_pending(&mut self) -> bool {
        self.interrupts.gic.irq_pending()
    }

    fn take_reset(&mut self) -> bool {
        Fabric::take_reset(self)
    }

    fn reset(&mut self) {
        Fabric::reset(self);
    }

    fn report_gaps(&self, audit: &mut Audit) {
        Fabric::report_gaps(self, audit);
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        Fabric::take_trace_events(self)
    }
}
