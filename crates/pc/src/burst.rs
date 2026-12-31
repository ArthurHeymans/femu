//! Running ordinary instructions between two looks at the devices.

use femu_bus::Width;
use femu_core::{Pc, Recent};
use femu_x86::{Env, MemoryEnv, seg};

use crate::machine::{Machine, QUANTUM, System};
use crate::{Access, Chipset, NANOSECONDS_PER_INSTRUCTION};

/// The memory of a [`System`] that is known without a decode.
struct KnownMemory<'a, C: Chipset> {
    system: &'a mut System<C>,
    refused: bool,
}

impl<C: Chipset> KnownMemory<'_, C> {
    fn access(&self, write: bool) -> Access {
        Access {
            write,
            fetch: false,
            smm: self.system.smm,
        }
    }

    fn refuse<T: Default>(&mut self) -> T {
        self.refused = true;
        T::default()
    }
}

impl<C: Chipset> MemoryEnv for KnownMemory<'_, C> {
    #[inline]
    fn code(&mut self, addr: u64) -> Option<[u8; 16]> {
        let mut code = [0; 16];
        self.system.known_code(addr, &mut code).then_some(code)
    }

    #[inline]
    fn refused(&self) -> bool {
        self.refused
    }
}

impl<C: Chipset> Env for KnownMemory<'_, C> {
    #[inline]
    fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
        match self.system.read_known(addr, width, self.access(false)) {
            Some(value) => value,
            None => self.refuse(),
        }
    }

    #[inline]
    fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
        let access = self.access(true);
        if self.refused || !self.system.write_known(addr, width, value, access) {
            self.refused = true;
        }
    }

    fn refuse_compound(&mut self) -> bool {
        true
    }

    fn io_read(&mut self, _port: u16, _width: Width) -> u64 {
        self.refuse()
    }

    fn io_write(&mut self, _port: u16, _width: Width, _value: u64) {
        self.refuse()
    }

    fn cpuid(&mut self, _leaf: u32, _subleaf: u32) -> [u32; 4] {
        self.refuse()
    }

    fn rdmsr(&mut self, _index: u32) -> Option<u64> {
        self.refuse()
    }

    fn wrmsr(&mut self, _index: u32, _value: u64) -> Option<()> {
        self.refuse()
    }

    fn rdtsc(&mut self) -> u64 {
        self.refuse()
    }
}

impl<C: Chipset> Machine<C> {
    /// Runs the boot processor up to the next tick, for as long as it does
    /// nothing a device or another processor could notice.
    ///
    /// Interrupts, SMIs, resets and interprocessor interrupts come from a
    /// tick, from a device access or from an instruction that is not
    /// ordinary. None of those happen in here, so one look at the start will
    /// do. The exception is an interrupt held back by a table in RAM, which
    /// any store could release: there is no burst while one waits.
    pub(crate) fn run_burst(&mut self, limit: u64, recent: &mut Recent) {
        self.idle_limit = limit;
        let now = self.system.instructions;
        let to_tick = QUANTUM - now % QUANTUM;
        // A multiple of the quantum is where `step` ticks.
        if to_tick == QUANTUM
            || self.cpus[0].halted
            || self.cpus[0].interrupt_shadow
            || !self.undisturbed(0)
            || !(1..self.cpus.len()).all(|index| self.stays_idle(index))
        {
            return;
        }
        self.system.current = 0;
        self.system.set_smm(self.cpus[0].smm);
        let mut memory = KnownMemory {
            system: &mut self.system,
            refused: false,
        };
        let budget = to_tick.min(limit.saturating_sub(now));
        // Kept as two plain scalars: building a `Pc` in memory here and
        // reading it back whole stalls store forwarding on every instruction.
        let (mut last_cs, mut last_ip) = (0, 0);
        let ran = self.cpus[0].burst(&mut memory, &self.decode_cache, budget, |cs, ip| {
            (last_cs, last_ip) = (cs, ip);
            recent.push(Pc::Segmented(cs, ip));
        });
        if ran > 0 {
            let last = Pc::Segmented(last_cs, last_ip);
            // `step` ends with the last processor that was started, halted
            // or not, and the next tick logs what it does under its name.
            let started = self.waiting.iter().rposition(|waiting| !waiting);
            let halted = started.filter(|&index| index != 0);
            self.system.trace.cpu = halted.unwrap_or(0);
            self.system.trace.at = halted.map_or(last, |index| {
                let cpu = &self.cpus[index];
                Pc::Segmented(cpu.seg[seg::CS].selector, cpu.ip)
            });
        }
        self.system.instructions += ran;
        self.system.clock.advance(ran * NANOSECONDS_PER_INSTRUCTION);
    }

    /// Whether `step` would run nothing on this processor.
    fn stays_idle(&mut self, index: usize) -> bool {
        self.waiting[index] || self.cpus[index].halted && self.undisturbed(index)
    }

    /// Whether nothing asks this processor to stop what it is doing.
    fn undisturbed(&mut self, index: usize) -> bool {
        let core = &self.system.cores[index];
        if self.waiting[index] || self.smi[index] || core.cc6 {
            return false;
        }
        !self.cpus[index].interruptible()
            || core.lapic.pending_vector().is_none()
                && !self
                    .system
                    .chipset
                    .interrupt_pending_for(core.topology.apic_id)
                && !self.system.chipset.interrupt_held_back()
    }
}
