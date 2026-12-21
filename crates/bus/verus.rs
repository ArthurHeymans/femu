//! Verus verification entry point for `femu-bus::Width`.

#![feature(proc_macro_hygiene)]

#[path = "src/width.rs"]
pub mod width;

pub use width::Width;
