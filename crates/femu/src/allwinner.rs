//! Boards with an Allwinner SoC. Their image is that of the SD card they boot
//! from.

use std::error::Error;

use femu_allwinner::chip::{self, Chip, Variant};
use femu_allwinner::d1::{D1, LICHEERV_DOCK};
use femu_allwinner::gic::{GIC_BASE, Gic};
use femu_allwinner::h5::{H5, ORANGEPI_PC2};
use femu_bus::Clock;
use femu_core::Trace;
use femu_sdhci::{Card, SdCard};

use crate::cli::Options;
use crate::runner;

/// Runs a board with a chip that has Cortex-A7 cores.
pub fn run_cortex_a7<V: Variant<Interrupts = Gic>>(
    options: &Options,
    card: Vec<u8>,
    trace: Trace,
    board: chip::Board,
) -> Result<(), Box<dyn Error>> {
    let clock = Clock::new();
    let card = Card::Sd(SdCard::sdhc(card));
    let soc = Chip::<V>::new(board, card, &clock, options.console.writer())?;
    let mut machine = femu_arm::Machine::new_cortex_a7(soc, clock, trace, GIC_BASE);
    machine.soc.attach_cpu_timers(&mut machine.cpu);
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |m| {
        options.console.type_on(m.soc.console());
        None
    })?;
    outcome.check(options, &machine.trace)
}

/// Runs the Xunlong Orange Pi PC2.
pub fn run_h5(options: &Options, card: Vec<u8>, trace: Trace) -> Result<(), Box<dyn Error>> {
    let clock = Clock::new();
    let card = Card::Sd(SdCard::sdhc(card));
    let soc = H5::new(ORANGEPI_PC2, card, &clock, options.console.writer())?;
    let mut machine = femu_aarch64::Machine::new(soc, clock, trace);
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |m| {
        options.console.type_on(m.system.soc.console());
        None
    })?;
    outcome.check(options, &machine.system.trace)
}

/// Runs the Sipeed Lichee RV Dock.
pub fn run_d1(options: &Options, card: Vec<u8>, trace: Trace) -> Result<(), Box<dyn Error>> {
    let clock = Clock::new();
    let card = Card::Sd(SdCard::sdhc(card));
    let soc = D1::new(LICHEERV_DOCK, card, &clock, options.console.writer())?;
    let mut machine = femu_riscv::c906::Machine::new(soc, clock, trace);
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |m| {
        options.console.type_on(m.system.soc.console());
        None
    })?;
    outcome.check(options, &machine.system.trace)
}
