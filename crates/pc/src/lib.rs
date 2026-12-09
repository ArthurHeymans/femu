//! The x86 PC around a chipset: the processor-side machine and the devices
//! every PC has, whoever made the chipset.
//!
//! A platform implements [`Chipset`]; [`Machine`] supplies the rest: the
//! access log, cache-as-RAM, the local APIC page, model-specific registers
//! and interrupt delivery to the processor.

#![forbid(unsafe_code)]

mod car;
pub mod ioapic;
pub mod lapic;
mod machine;
pub mod pic;
pub mod pit;
mod trace;
pub mod uart;

use std::collections::BTreeMap;

use femu_bus::{Hit, Width};

pub use machine::{Machine, Stop, System};
pub use trace::Trace;

/// Nanoseconds of machine time per instruction executed. Time only moves
/// with instructions, which keeps a run reproducible.
pub const NANOSECONDS_PER_INSTRUCTION: u64 = 10;

/// What is outside the processor: the address decoder and the devices
/// behind it.
pub trait Chipset {
    /// The device a memory access reaches. `write` matters where reads and
    /// writes are decoded differently, as in a shadowed ROM area.
    fn memory(&mut self, addr: u64, write: bool) -> Option<Hit<'_>>;

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>>;

    /// Copies plain memory at `addr` for an instruction fetch and returns
    /// how many bytes it had.
    fn peek(&mut self, addr: u64, buf: &mut [u8]) -> usize;

    /// Lets devices catch up with the clock. Called every few instructions.
    fn tick(&mut self) {}

    /// Whether the interrupt controller is requesting the processor.
    fn interrupt_pending(&mut self) -> bool {
        false
    }

    /// Whether the chipset asserted SMI# since the last call. The pin goes
    /// to every processor.
    fn take_smi(&mut self) -> bool {
        false
    }

    /// The interrupt acknowledge cycle: the vector to deliver.
    fn acknowledge_interrupt(&mut self) -> u8 {
        unreachable!("no interrupt controller requested an interrupt")
    }
}

/// The processor a board is fitted with.
pub struct CpuModel {
    /// Family, model and stepping, left in EDX at reset.
    pub signature: u32,
    pub cpuid: fn(leaf: u32, subleaf: u32) -> [u32; 4],
    /// The model-specific registers that exist, with their reset values.
    pub msrs: BTreeMap<u32, u64>,
    /// Processors, each with its own local APIC. All share one set of
    /// model-specific registers.
    pub cores: usize,
    /// Time-stamp counter ticks per microsecond.
    pub tsc_mhz: u64,
}
