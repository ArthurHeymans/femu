//! ASPEED's AST2700 DC-SCM reference card, running its flash on its own.

use std::error::Error;

use femu_aspeed::ast2700::{Ast2700, Config, Machine, rom};
use femu_bus::Clock;
use femu_core::Trace;

use crate::cli::Options;
use crate::runner;

pub fn run(options: &Options, flash: Vec<u8>, trace: Trace) -> Result<(), Box<dyn Error>> {
    let revision = rom::revision_of(&flash)
        .ok_or("no AST2700 boot image: expected an A2 container or an A1 firmware header")?;
    let clock = Clock::new();
    let soc = Ast2700::new(
        Config::dcscm(revision),
        flash,
        clock.clone(),
        options.console.writer(),
    );
    let mut machine = Machine::new(soc, clock, trace)?;
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |m| {
        if m.soc.uart12.rx_empty()
            && let Some(byte) = options.console.next_input()
        {
            m.soc.uart12.receive(&[byte]);
        }
        false
    })?;
    if let Some(path) = &options.save_flash {
        machine.soc.fmc.power_off();
        std::fs::write(path, machine.soc.fmc.image())
            .map_err(|e| format!("{}: {e}", path.display()))?;
    }
    outcome.check(options, &machine.trace)
}
