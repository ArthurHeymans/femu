//! Architecture-agnostic emulator runtime primitives: access tracing,
//! coverage auditing, generic runnable machine interface, 16550A UART,
//! and host-BMC hardware links.

#![forbid(unsafe_code)]

pub mod audit;
pub mod fabric;
pub mod kcs_link;
pub mod trace;
pub mod uart;

use std::io;

pub use audit::{AccessEvent, Audit, Coverage};
pub use fabric::Fabric;
pub use kcs_link::{KcsBmcSide, KcsChannel, KcsHostSide};
pub use trace::{Access, Pc, Trace};

/// Why a runnable machine stopped executing.
#[derive(Debug)]
pub enum StopReason {
    /// Processor halted with no wake source (e.g. x86 `HLT` with IF=0, ARM `WFI` with IRQs masked).
    Halted,
    /// Processor fault / exception not handled by the guest.
    Fault(String),
    /// Unimplemented instruction or system operation.
    Unimplemented(String),
    /// Instruction fetch from an unmapped physical address.
    FetchedUnmapped(u64),
    /// I/O error while writing the trace log.
    Trace(io::Error),
}

/// The last program counters of a run.
pub struct Recent {
    ring: [Pc; Self::LEN],
    seen: u64,
}

impl Default for Recent {
    fn default() -> Self {
        Self {
            ring: [Pc::default(); Self::LEN],
            seen: 0,
        }
    }
}

impl Recent {
    const LEN: usize = 64;

    #[inline]
    pub fn push(&mut self, pc: Pc) {
        self.ring[(self.seen % Self::LEN as u64) as usize] = pc;
        self.seen += 1;
    }

    /// Oldest first.
    pub fn iter(&self) -> impl Iterator<Item = &Pc> {
        let first = self.seen.saturating_sub(Self::LEN as u64);
        (first..self.seen).map(|at| &self.ring[(at % Self::LEN as u64) as usize])
    }
}

/// Architecture-agnostic execution interface used by the `femu` runner.
pub trait Runnable {
    /// Executes one step (one instruction per active core) and advances the clock.
    fn step(&mut self) -> Result<(), StopReason>;

    /// May run some ordinary instructions at once, as [`step`](Self::step)
    /// would one by one, and adds the program counter of each to `recent`.
    /// So it may for steps in which every processor sleeps. Those have no
    /// entry.
    /// It stops at `limit` total instructions, and no later than right after
    /// one that did something the caller could observe: a device access or a
    /// trace event.
    fn burst(&mut self, _limit: u64, _recent: &mut Recent) -> Result<(), StopReason> {
        Ok(())
    }

    /// Current program counter of the primary processor (for tracing and history).
    fn pc(&self) -> Pc;

    /// Disassembles the next instruction at the primary processor's PC.
    fn disassemble(&mut self) -> String;

    /// Total instructions executed so far.
    fn instructions(&self) -> u64;

    /// Read-only access to the machine's access trace.
    fn trace(&self) -> &Trace;

    /// Mutable access to the machine's access trace.
    fn trace_mut(&mut self) -> &mut Trace;

    /// Copies plain memory at `addr` for `--dump`.
    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize;

    /// Reports any deferred device-level gaps into the machine's audit log.
    fn report_gaps(&mut self);

    /// Prints end-of-run processor state to stderr.
    fn dump_state(&self);
}
