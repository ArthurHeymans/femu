//! ThinkPad T480 embedded controller (MEC1653), running its flash on its own.

use std::error::Error;

use femu_pc::Trace;

use crate::cli::Options;
use crate::runner;

pub fn run(options: &Options, flash: Vec<u8>, trace: Trace) -> Result<(), Box<dyn Error>> {
    let mut ec = femu_mec1653::Machine::with_trace(flash, trace)?;
    let mut button = options.ec_button_ms.map(|ms| u64::from(ms) * 1_000_000);
    let outcome = runner::execute(&mut ec, options, options.max_instructions, |ec| {
        if button.is_some_and(|at| ec.now_ns() >= at) {
            ec.power().wake(0, 2);
            button = None;
        }
        false
    })?;
    outcome.check(options, femu_core::Runnable::trace(&ec))
}
