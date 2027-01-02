//! Execute raw, unmodified EC images. No guest instrumentation, emulator
//! process, debugger, MMIO replay, or host clock. A frontier is not a boot.
//!
//! Profiles (`verify <profile> <raw EC image>`):
//! - `stock`, `stock-pd`: Lenovo N24HT37W, pinned by hash.
//! - `peripherals`: either image; stock passing it checks the expectations.
//! - `release`, `random`, `charge`, `charge-long`: a `T480RS01` build of the
//!   Rust firmware that charges BT0 first.

/// `assert!` that returns the failure, so the caller adds the scenario.
macro_rules! ensure {
    ($cond:expr, $($arg:tt)+) => {
        if !$cond {
            return Err(format!($($arg)+));
        }
    };
    ($cond:expr $(,)?) => {
        if !$cond {
            return Err(concat!("failed: ", stringify!($cond)).to_string());
        }
    };
}

/// `assert_eq!` that returns the failure.
macro_rules! ensure_eq {
    ($left:expr, $right:expr, $($arg:tt)+) => {{
        let (left, right) = (&$left, &$right);
        if left != right {
            return Err(format!(
                "{}: {left:x?}, want {right:x?}",
                format!($($arg)+)
            ));
        }
    }};
    ($left:expr, $right:expr $(,)?) => {
        ensure_eq!($left, $right, "{}", stringify!($left))
    };
}

mod charge;
mod ec0;
mod peripherals;
mod random;
mod release;
mod stock;

use femu_core::Runnable;
use femu_mec1653::{Fill, Machine};
use sha2::{Digest, Sha256};
use std::env;
use std::fs;

const MS: u64 = 1_000_000;
/// `Power::rails()` with all three rail groups up or down.
const HIGH: (bool, bool, bool) = (true, true, true);
const LOW: (bool, bool, bool) = (false, false, false);
/// ThinkEngine register holding the power path (which pack is routed).
const TE_PATH: u16 = 0x101;
/// `TE_PATH` values: no pack, BT0 (internal) or BT1 (removable) routed.
const PATH_NONE: u8 = 0x90;
const PATH_BT0: u8 = 0x99;
const PATH_BT1: u8 = 0x96;

/// ThinkEngine wake latch (0x4a) bit that powers stock on. Stock takes bits
/// 2 to 5 alike; bit 1 alone is its lid-open wake.
const BUTTON: u8 = 1 << 2;

const USAGE: &str =
    "usage: verify stock|stock-pd|release|random|charge|charge-long|peripherals <raw EC image>";

fn advance(m: &mut Machine, deadline: u64) -> Result<(), String> {
    m.advance_to(deadline).map_err(|e| {
        m.dump_state();
        format!("{}: {e}", m.pc())
    })
}

/// A machine that fills undriven input bits instead of rejecting them.
fn exploring(flash: &[u8], fill: Fill) -> Result<Machine, String> {
    let mut m = Machine::new(flash.to_owned())?;
    m.explore_undetermined(fill);
    m.enable_history();
    Ok(m)
}

fn run_for(m: &mut Machine, ns: u64) -> Result<(), String> {
    let end = m.now_ns() + ns;
    advance(m, end)
}

/// Advance until `done` holds or `within_ns` passes.
fn settle(
    m: &mut Machine,
    within_ns: u64,
    mut done: impl FnMut(&mut Machine) -> bool,
) -> Result<bool, String> {
    let end = m.now_ns() + within_ns;
    while m.now_ns() < end {
        if done(m) {
            return Ok(true);
        }
        let (now, next) = (m.now_ns(), (m.now_ns() + 100_000).min(end));
        advance(m, next)?;
        // `advance` stops at the last instruction boundary before `next`.
        if m.now_ns() == now {
            break;
        }
    }
    Ok(done(m))
}

/// `settle`, failing with `what` when `done` never holds.
fn settle_or(
    m: &mut Machine,
    within_ns: u64,
    done: impl FnMut(&mut Machine) -> bool,
    what: &str,
) -> Result<(), String> {
    ensure!(settle(m, within_ns, done)?, "{what}");
    Ok(())
}

/// The host is in S0: all rails up and the board's power good.
fn in_s0(m: &mut Machine) -> bool {
    m.power().bpwrg() && m.power().rails() == HIGH
}

fn main() -> Result<(), String> {
    let args: Vec<_> = env::args().skip(1).collect();
    let [profile, path] = args.as_slice() else {
        return Err(USAGE.into());
    };
    let flash = fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    println!("{profile} sha256={:x}", Sha256::digest(&flash));
    match profile.as_str() {
        "stock" => stock::run(&flash),
        "stock-pd" => stock::pd(&flash),
        "release" => release::run(&flash),
        "random" => random::run(&flash),
        "charge" => charge::run(&flash),
        "charge-long" => charge::run_long(&flash),
        "peripherals" => peripherals::run(&flash),
        _ => Err(USAGE.into()),
    }
}
