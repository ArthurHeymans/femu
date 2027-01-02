//! AArch64 interpreter modelled on the Cortex-A35 and Cortex-A53, with the
//! machine loop of a SoC that has one core.
//!
//! Covers ARMv8.0-A in AArch64 state at EL0 to EL3 with both security states,
//! the stage 1 MMU, the generic timers, floating point, Advanced SIMD and the
//! CRC32 and cryptographic extensions. AArch32 state and stage 2 translation
//! are not modelled and stop the run. The cumulative floating-point exception
//! flags of `FPSR` stay clear, except for saturation.
//!
//! The core reaches everything outside itself through [`Env`].

#![forbid(unsafe_code)]

mod cpu;
mod crypto;
mod decode;
mod exec;
mod fp;
mod machine;
mod mem;
mod mmu;
mod op;
mod simd;
mod sysreg;

use femu_bus::Width;

pub use cpu::{Cpu, Exit, Features, Model};
pub use decode::CodeCache;
pub use machine::{Machine, Soc};
pub use sysreg::{SysReg, Timer};

/// Whether the core has the instruction `word`.
pub fn is_defined(word: u32) -> bool {
    cpu::is_defined(word)
}

/// Why the interpreter stopped instead of raising an architectural exception.
#[derive(Debug)]
pub enum Trap {
    Unimplemented(String),
    FetchedUnmapped(u64),
}

/// The interrupt inputs of a core.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Interrupts {
    pub irq: bool,
    pub fiq: bool,
}

impl Interrupts {
    pub fn any(self) -> bool {
        self.irq || self.fiq
    }
}

/// The security state and exception level that a system register access or an
/// interrupt is seen from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context {
    pub el: u8,
    /// The core is in secure state, which EL3 always is.
    pub secure: bool,
    /// `SCR_EL3.NS`: which bank of a register EL3 accesses.
    pub ns: bool,
}

/// What surrounds a core: memory, the interrupt controller and time.
pub trait Env {
    /// The main memory, which most accesses go to, and its physical address.
    /// Its size is a multiple of the page size. While there is none, such as
    /// before firmware has set up the DRAM, it is empty and accesses go to
    /// [`Self::read`] and [`Self::write`]. Flush the translations if it changes.
    fn ram(&mut self) -> (u64, &mut [u8]);
    /// Reads outside of the main memory. Some devices show each security
    /// state something else.
    fn read(&mut self, addr: u64, width: Width, context: Context) -> u64;
    fn write(&mut self, addr: u64, width: Width, value: u64, context: Context);
    /// The instruction at `addr` outside of the main memory.
    fn fetch(&mut self, addr: u64) -> Option<u32>;
    /// The interrupt inputs for a core that is in `context`.
    fn interrupts(&mut self, context: Context) -> Interrupts;
    /// The system counter.
    fn counter(&self) -> u64;
    /// Software read the system counter, perhaps to wait.
    fn counter_polled(&mut self) {}
    /// Whether the core should end its turn early.
    fn paused(&self) -> bool {
        false
    }
    /// The level of a timer interrupt may have changed.
    fn timer_output(&mut self, timer: Timer, level: bool);
    /// A GIC CPU interface register, or `None` if it does not exist.
    fn read_gic(&mut self, reg: SysReg, context: Context) -> Option<u64>;
    fn write_gic(&mut self, reg: SysReg, value: u64, context: Context) -> Option<()>;
    /// Software used a register that this model only stores or ignores.
    fn unmodelled(&mut self, _reg: SysReg, _write: bool, _value: u64) {}
    /// The core is about to run the instruction at `pc`.
    fn begin(&mut self, _pc: u64) {}
    /// Translations were invalidated for all cores that share them.
    fn broadcast_tlbi(&mut self) {}
}
