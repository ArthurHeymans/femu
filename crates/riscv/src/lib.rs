//! RISC-V interpreters: RV32IMC with the machine mode of the lowRISC Ibex, and
//! the 64-bit T-Head C906 in [`c906`].
//!
//! The Ibex reaches memory and interrupts only through [`Env`]. Ibex differs
//! from a generic RISC-V core in ways firmware notices: `mtvec` is always
//! vectored, and it has fifteen fast local interrupts above the standard ones.

#![forbid(unsafe_code)]

pub mod c906;
mod compressed;
mod cpu;
mod csr;
mod insn;

use femu_bus::Width;

pub use cpu::Cpu;
pub use csr::{Csrs, Interrupt};

/// Why the interpreter stopped instead of raising an architectural exception.
#[derive(Debug)]
pub enum Trap {
    Unimplemented(String),
    FetchedUnmapped(u64),
}

/// The bus and the interrupt inputs of a hart.
pub trait Env {
    fn read(&mut self, addr: u32, width: Width) -> u32;
    fn write(&mut self, addr: u32, width: Width, value: u32);
    /// The 16-bit parcel at `addr`, or `None` if no memory answers.
    fn fetch(&mut self, addr: u32) -> Option<u16>;
    /// The interrupt inputs, in the bit positions of `mip`.
    fn interrupts(&mut self) -> u32;
    /// The instruction at `pc` starts.
    fn begin(&mut self, _pc: u32) {}
}
