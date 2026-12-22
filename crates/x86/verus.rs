//! Verus verification entry point for panic and overflow safety of `femu-x86`'s
//! pure integer ALU.
//!
//! Run after exporting `femu_bus`:
//! `verus --crate-type=lib --edition=2024 --no-external-by-default --no-cheating --cfg verus_only --import femu_bus=... --extern femu_bus=... crates/x86/verus.rs`

#![feature(proc_macro_hygiene)]

#[path = "src/alu.rs"]
pub mod alu;
