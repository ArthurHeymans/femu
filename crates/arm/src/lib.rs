//! ARMv6 (ARM1176JZF-S) instruction interpreter, CP15, v6 MMU, and SoC machine loop.

#![forbid(unsafe_code)]

mod arm;
pub mod cp15;
pub mod cpu;
pub mod machine;
pub mod mmu;
mod thumb;

use femu_bus::{Hit, Width};
use femu_core::Audit;

pub use cpu::{Cpu, Mode};
pub use machine::{Machine, NANOSECONDS_PER_INSTRUCTION};

/// Traps that stop the ARM CPU interpreter when not handled as an architectural exception.
#[derive(Debug)]
pub enum Trap {
    Unimplemented(String),
    FetchedUnmapped(u32),
}

/// Physical memory and interrupt environment provided to [`Cpu`].
pub trait Env {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32;
    fn write_phys(&mut self, addr: u32, width: Width, value: u32);
    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32>;
    fn irq_pending(&mut self) -> bool {
        false
    }
    fn fiq_pending(&mut self) -> bool {
        false
    }
    fn on_wfi(&mut self) {}
    fn cp15_unmodelled(&mut self, _crn: u8, _opc1: u8, _crm: u8, _opc2: u8, _write: bool, _val: u32) {}
}

/// Attributes of an ARM SoC memory transaction.
#[derive(Clone, Copy, Debug, Default)]
pub struct MemAccess {
    pub write: bool,
    pub fetch: bool,
}

/// MMIO-native SoC interface for ARM platforms (e.g. ASPEED AST2500).
pub trait Soc {
    fn memory(&mut self, addr: u32, access: MemAccess) -> Option<Hit<'_>>;
    fn peek(&mut self, addr: u32, buf: &mut [u8]) -> usize;
    fn tick(&mut self) {}
    fn next_event_ns(&self) -> Option<u64> {
        None
    }
    fn irq_pending(&self) -> bool {
        false
    }
    fn fiq_pending(&self) -> bool {
        false
    }
    fn take_reset(&mut self) -> bool {
        false
    }
    fn report_gaps(&self, _audit: &mut Audit) {}
    fn take_trace_events(&mut self) -> Vec<String> {
        Vec::new()
    }
}
