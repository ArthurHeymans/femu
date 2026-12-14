//! Architecture-agnostic emulator runtime primitives: access tracing,
//! coverage auditing, generic runnable machine interface, 16550A UART,
//! and host-BMC hardware links.

#![forbid(unsafe_code)]

pub mod audit;
pub mod kcs_link;
pub mod trace;
pub mod uart;

use std::io;

pub use audit::{AccessEvent, Audit, Coverage};
pub use kcs_link::{KcsBmcSide, KcsChannel, KcsHostSide};
pub use trace::{Pc, Trace};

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

/// Architecture-agnostic execution interface used by the `femu` runner.
pub trait Runnable {
    /// Executes one step (one instruction per active core) and advances the clock.
    fn step(&mut self) -> Result<(), StopReason>;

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
