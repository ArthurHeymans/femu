//! Native Rust ARC600 ARCompact (ARCv1, little-endian mixed halfwords) CPU interpreter.

#![forbid(unsafe_code)]

mod decode;
mod exec;
mod regs;

pub use exec::Cpu;

/// Memory and MMIO bus interface for instruction fetches and data accesses.
///
/// `size` is the access width in bytes (`1`, `2`, or `4`).
/// Instruction fetches use `read` with `size = 2` in little-endian halfword order.
pub trait Bus {
    fn read(&mut self, addr: u32, size: u8) -> Result<u32, String>;
    fn write(&mut self, addr: u32, size: u8, value: u32) -> Result<(), String>;
}
