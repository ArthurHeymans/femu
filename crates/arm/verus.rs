//! Verus verification entry point for `femu-arm`'s arithmetic, CP15, and
//! VMSAv6 MMU modules.
//!
//! Run after exporting `femu_bus`:
//! `verus --crate-type=lib --edition=2024 --no-external-by-default --no-cheating --cfg verus_only --import femu_bus=... --extern femu_bus=... crates/arm/verus.rs`

#![feature(proc_macro_hygiene)]

use vstd::prelude::*;

// Mirrors `crate::Env` because Verus cannot import `lib.rs` (`format!`/`String`); keep in sync.
pub trait Env {
    fn read_phys(&mut self, addr: u32, width: femu_bus::Width) -> u32;
    fn cp15_unmodelled(&mut self, crn: u8, opc1: u8, crm: u8, opc2: u8, write: bool, val: u32);
    fn clock_now_ns(&self) -> u64 {
        0
    }
    fn poll_timer(&mut self) {}
}

#[path = "src/arith.rs"]
pub mod arith;
#[path = "src/cp15.rs"]
pub mod cp15;
#[path = "src/mmu.rs"]
pub mod mmu;

verus! {

pub fn prove_ap_to_perms_contracts(ap: u32, apx: u32, xn: bool, priv_mode: bool) {
    let perms = mmu::ap_to_perms(ap, apx, xn);
    assert(
        (xn ==> (perms & 0x10u8) != 0u8)
            && ((perms & 0x02u8) != 0u8 ==> (perms & 0x01u8) != 0u8)
            && ((perms & 0x08u8) != 0u8 ==> (perms & 0x04u8) != 0u8)
            && ((perms & 0x04u8) != 0u8 ==> (perms & 0x01u8) != 0u8)
            && ((perms & 0x08u8) != 0u8 ==> (perms & 0x02u8) != 0u8)
            && (((apx & 1u32) == 1u32 && (ap & 3u32) == 0u32) ==> (perms & 0x0fu8) == 0u8)
    ) by (bit_vector)
        requires
            perms == (match (apx & 1u32, ap & 3u32) {
                (0u32, 0u32) => 0x00u8,
                (0u32, 1u32) => 0x03u8,
                (0u32, 2u32) => 0x07u8,
                (0u32, 3u32) => 0x0fu8,
                (1u32, 1u32) => 0x01u8,
                (1u32, 2u32) | (1u32, 3u32) => 0x05u8,
                _ => 0x00u8,
            } | if xn { 0x10u8 } else { 0x00u8 });
    let priv_r = mmu::check_perms(perms, mmu::AccessKind::Read, true);
    let priv_w = mmu::check_perms(perms, mmu::AccessKind::Write, true);
    let priv_x = mmu::check_perms(perms, mmu::AccessKind::Fetch, true);
    let user_r = mmu::check_perms(perms, mmu::AccessKind::Read, false);
    let user_w = mmu::check_perms(perms, mmu::AccessKind::Write, false);
    let user_x = mmu::check_perms(perms, mmu::AccessKind::Fetch, false);
    let mode_r = mmu::check_perms(perms, mmu::AccessKind::Read, priv_mode);
    let mode_w = mmu::check_perms(perms, mmu::AccessKind::Write, priv_mode);
    let mode_x = mmu::check_perms(perms, mmu::AccessKind::Fetch, priv_mode);
    if xn {
        assert(!priv_x);
        assert(!user_x);
    }
    if (apx & 1u32) == 1u32 && (ap & 3u32) == 0u32 {
        assert(
            (perms & 0x01u8) == 0u8
                && (perms & 0x02u8) == 0u8
                && (perms & 0x04u8) == 0u8
                && (perms & 0x08u8) == 0u8
        ) by (bit_vector)
            requires (perms & 0x0fu8) == 0u8;
        assert(!priv_r && !priv_w && !priv_x);
        assert(!user_r && !user_w && !user_x);
    }
    if mode_w {
        assert(mode_r);
    }
    if mode_x {
        assert(mode_r);
    }
    if user_r {
        assert(priv_r);
    }
    if user_w {
        assert(priv_w);
    }
    if user_x {
        assert(priv_x);
    }
}

pub fn prove_make_fsr_roundtrip(status: u32, domain: u32, write: bool)
    requires
        status < 0x10,
        domain < 0x10,
{
    let fsr = mmu::make_fsr(status, domain, write);
    assert((fsr & 0xfu32) == status) by (bit_vector)
        requires
            status < 0x10u32,
            domain < 0x10u32,
            fsr == (status | (domain << 4u32) | if write { 1u32 << 11u32 } else { 0u32 });
    assert(((fsr >> 4u32) & 0xfu32) == domain) by (bit_vector)
        requires
            status < 0x10u32,
            domain < 0x10u32,
            fsr == (status | (domain << 4u32) | if write { 1u32 << 11u32 } else { 0u32 });
    assert((((fsr >> 11u32) & 1u32) != 0u32) == write) by (bit_vector)
        requires
            status < 0x10u32,
            domain < 0x10u32,
            fsr == (status | (domain << 4u32) | if write { 1u32 << 11u32 } else { 0u32 });
}

} // verus!
