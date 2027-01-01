//! AST2500 BMC of the Gigabyte MJ11 and AST2400 BMC of the OCP Leopard, running their flash on
//! their own.

use std::cell::RefCell;
use std::error::Error;
use std::io::Write;
use std::rc::Rc;

use femu_aspeed::fmc::Fmc;
use femu_aspeed::{Ast2500, Ast2500Config};
use femu_bus::Clock;
use femu_pc::Trace;

use femu::mj11_sensors::Sensors;

use crate::cli::{Board, Options};
use crate::runner;

/// Cables the network and fits the `--bmc-eeprom` parts.
pub fn attach_devices(
    soc: &mut Ast2500,
    options: &Options,
    clock: Clock,
) -> Result<(), Box<dyn Error>> {
    crate::attach_bmc_net(soc, options, clock)?;
    for (bus, addr, path) in &options.bmc.eeproms {
        let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        soc.i2c.attach_eeprom(*bus, *addr, data);
    }
    Ok(())
}

/// The console of the BMC, which puts the text of `--bmc-com1-send` in `due`.
fn com1_writer(options: &Options, due: &Rc<RefCell<Vec<u8>>>) -> Box<dyn Write> {
    let due = due.clone();
    runner::on_serial_bytes(
        options.console.writer(),
        options
            .bmc
            .com1_sends
            .iter()
            .map(|s| (s.send.clone(), s.after.clone())),
        || true,
        move |text: Vec<u8>| due.borrow_mut().extend(text),
    )
}

pub fn run(options: &Options, flash: Vec<u8>, trace: Trace) -> Result<(), Box<dyn Error>> {
    let clock = Clock::new();
    let leopard = options.board == Board::Ast2400;
    let com1_due = Rc::default();
    let config = if leopard {
        Ast2500Config::leopard()
    } else {
        Ast2500Config::mj11()
    };
    let mut soc = Ast2500::new(
        config,
        flash,
        None,
        clock.clone(),
        com1_writer(options, &com1_due),
        None,
        None,
    );
    if let Some(path) = &options.bmc.com1 {
        let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
        soc.com1.attach(Box::new(file));
    }
    let mut sensors = (!leopard).then(|| Sensors::attach(&mut soc, clock.clone()));
    // After the board's parts, which an option may replace.
    attach_devices(&mut soc, options, clock.clone())?;
    if let Some((n, fraction)) = options.bmc.flash_cut {
        soc.fmc.plan_power_cut(n, fraction);
    }
    let fmc = soc.fmc.clone();
    let mut machine = if leopard {
        femu_arm::Machine::new_arm926(soc, clock, trace)
    } else {
        femu_arm::Machine::new(soc, clock, trace)
    };
    if let Some(path) = &options.bmc.load {
        femu_aspeed::snapshot::load(&mut machine, path)?;
    }
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |m| {
        if let Some(sensors) = &mut sensors {
            sensors.tick(&mut m.soc);
        }
        options.console.type_on(&mut m.soc.uart5);
        m.soc
            .com1
            .send(&std::mem::take(&mut *com1_due.borrow_mut()));
        fmc.cut_happened().then_some(runner::Outcome::PowerCut)
    })?;
    let cut = fmc.cut_happened();
    if cut {
        fmc.power_off();
    }
    if let Some(path) = &options.bmc.save
        && !cut
    {
        femu_aspeed::snapshot::save(&machine, path)?;
        eprintln!("[bmc] saved snapshot to {}", path.display());
    }
    end_flash(&fmc, options, &machine.trace)?;
    if cut {
        options.report.finish(&machine.trace, true)?;
        eprintln!("[bmc] power cut during the planned flash write");
        return Ok(());
    }
    outcome.check(options, &machine.trace)
}

/// Takes the power from the flash, as the end of the run does, saves it if asked
/// to and fails if firmware broke the rules of the chip.
pub(crate) fn end_flash(fmc: &Fmc, options: &Options, trace: &Trace) -> Result<(), Box<dyn Error>> {
    fmc.power_off();
    if let Some(path) = &options.save_flash {
        std::fs::write(path, fmc.image()).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    let violations = fmc.take_violations();
    for v in &violations {
        eprintln!("[bmc] flash violation: {v}");
    }
    if violations.is_empty() {
        return Ok(());
    }
    if let Err(why) = options.report.finish(trace, false) {
        eprintln!("{why}");
    }
    Err("flash violations".into())
}

/// Runs an ASPEED AST2600 BMC image (Cortex-A7 + GIC-400) on its own.
pub fn run_ast2600(options: &Options, flash: Vec<u8>, trace: Trace) -> Result<(), Box<dyn Error>> {
    use femu::ast2600_sensors::Ast2600Sensors;
    use femu::board::BoardSurroundings;
    use femu::s4056::S4056Board;
    use femu_aspeed::ast2600::{Ast2600, Ast2600Config, GIC_BASE};
    let clock = Clock::new();
    enum Ast2600Board {
        Kommando,
        S4056,
        S8040,
    }
    let board = if options.board == Board::Kommando {
        Ast2600Board::Kommando
    } else if flash.len() > 64 * 1024 * 1024 {
        Ast2600Board::S4056
    } else {
        Ast2600Board::S8040
    };
    let cfg = match board {
        Ast2600Board::Kommando => Ast2600Config::kommando(),
        Ast2600Board::S4056 => Ast2600Config::s4056(),
        Ast2600Board::S8040 => Ast2600Config::s8040(),
    };
    let mut soc = Ast2600::new(
        cfg,
        flash,
        None,
        clock.clone(),
        options.console.writer(),
        None,
        None,
    );
    let mut sensors: Option<Box<dyn BoardSurroundings<Ast2600>>> = match board {
        Ast2600Board::Kommando => None,
        Ast2600Board::S4056 => Some(Box::new(S4056Board::attach(&mut soc, clock.clone()))),
        Ast2600Board::S8040 => Some(Box::new(Ast2600Sensors::attach_s8040(
            &mut soc,
            clock.clone(),
        ))),
    };
    for (bus, addr, path) in &options.bmc.eeproms {
        let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        soc.i2c.attach_eeprom(*bus, *addr, data);
    }
    let wire = crate::bmc_wire(options, clock.clone())?;
    soc.management_mac().attach_wire(wire);
    let fmc = soc.fmc.clone();
    let mut machine = femu_arm::Machine::new_cortex_a7(soc, clock, trace, GIC_BASE);
    machine.soc.attach_cpu_timers(&mut machine.cpu);
    if let Some(path) = &options.bmc.load {
        femu_aspeed::snapshot::load_ast2600(&mut machine, path)?;
    }
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |m| {
        if let Some(sensors) = &mut sensors {
            sensors.tick(&mut m.soc);
        }
        options.console.type_on(&mut m.soc.uart5);
        None
    })?;
    if let Some(path) = &options.bmc.save {
        femu_aspeed::snapshot::save_ast2600(&machine, path)?;
        eprintln!("[bmc] saved AST2600 snapshot to {}", path.display());
    }
    end_flash(&fmc, options, &machine.trace)?;
    outcome.check(options, &machine.trace)
}
