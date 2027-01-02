//! Allwinner SoCs and the devices they share.
//!
//! A chip here is an address decoder with its devices as typed fields. The
//! processor crates own the machine loops that run on it.

#![forbid(unsafe_code)]

pub mod a20;
mod brom;
pub mod chip;
mod clock;
pub mod d1;
mod dram;
pub mod gic;
pub mod h3;
pub mod h5;
mod mmc;
mod pio;
mod plic;
mod syscon;
mod timer;
mod uart;

/// The crystal that everything is clocked from after reset.
const OSC24M: u32 = 24_000_000;
