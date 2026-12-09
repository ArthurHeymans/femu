//! Runs a firmware image from the reset vector and logs what it touches.

mod board;
mod trace;
mod yonah;

use std::collections::VecDeque;
use std::error::Error;
use std::fs::File;
use std::io;
use std::path::PathBuf;
use std::process::ExitCode;

use femu_x86::{Cpu, Outcome, Trap};

use crate::board::Board;
use crate::trace::Trace;

const USAGE: &str = "\
usage: femu [options] <flash image>

The image is mapped so that it ends at 4 GiB, as the flash part is on a PC.

options:
  --max-instructions <n>   stop after n instructions (default 100000000)
  --trace <file>           write the access log to a file instead of stdout
  --instructions           also log every instruction executed";

struct Options {
    image: PathBuf,
    max_instructions: u64,
    trace: Option<PathBuf>,
    instructions: bool,
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Options, String> {
    let mut image = None;
    let mut max_instructions = 100_000_000;
    let mut trace = None;
    let mut instructions = false;
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or(format!("{arg} needs a value"));
        match arg.as_str() {
            "--max-instructions" => {
                max_instructions = value()?.parse().map_err(|e| format!("{arg}: {e}"))?;
            }
            "--trace" => trace = Some(PathBuf::from(value()?)),
            "--instructions" => instructions = true,
            _ if arg.starts_with('-') => return Err(format!("unknown option {arg}")),
            _ if image.is_some() => return Err("more than one image".into()),
            _ => image = Some(PathBuf::from(arg)),
        }
    }
    Ok(Options {
        image: image.ok_or("no image given")?,
        max_instructions,
        trace,
        instructions,
    })
}

/// Why the run ended.
enum Stop {
    Limit,
    Halted,
    Trap(Trap),
    FetchedUnmapped(u64),
}

fn run(options: &Options) -> Result<(), Box<dyn Error>> {
    let flash = std::fs::read(&options.image)?;
    let out: Box<dyn io::Write> = match &options.trace {
        Some(path) => Box::new(File::create(path)?),
        None => Box::new(io::stdout()),
    };
    let mut board = Board::new(flash, Trace::new(out))?;
    let mut cpu = Cpu::reset(yonah::SIGNATURE);
    let mut recent = VecDeque::with_capacity(16);

    let stop = loop {
        if board.instructions >= options.max_instructions {
            break Stop::Limit;
        }
        let at = (cpu.seg[femu_x86::seg::CS].selector, cpu.ip);
        board.trace.at = at;
        if recent.len() == recent.capacity() {
            recent.pop_front();
        }
        recent.push_back(at);
        if options.instructions {
            let text = cpu.disassemble(&mut board);
            board
                .trace
                .note(format_args!("[{:04x}:{:08x}] {text}", at.0, at.1))?;
        }
        match cpu.step(&mut board) {
            Ok(Outcome::Retired) => board.instructions += 1,
            Ok(Outcome::Halted) => break Stop::Halted,
            Err(trap) => break Stop::Trap(trap),
        }
        if let Some(addr) = board.fetched_unmapped.take() {
            break Stop::FetchedUnmapped(addr);
        }
        if let Some(error) = board.trace_error.take() {
            return Err(error.into());
        }
    };
    board.trace.flush()?;

    let reason = match stop {
        Stop::Limit => "instruction limit reached".into(),
        Stop::Halted => "processor halted with no interrupt source".into(),
        Stop::Trap(Trap::Fault(fault)) => format!("fault {fault:?}"),
        Stop::Trap(Trap::Unimplemented(what)) => format!("unimplemented: {what}"),
        Stop::FetchedUnmapped(addr) => format!("executed unmapped memory at {addr:#010x}"),
    };
    eprintln!("stopped: {reason}");
    eprintln!(
        "{} instructions, {} logged accesses",
        board.instructions, board.trace.events
    );
    let path: Vec<_> = recent
        .iter()
        .map(|(cs, ip)| format!("{cs:04x}:{ip:x}"))
        .collect();
    eprintln!("last instructions: {}", path.join(" "));
    eprintln!("next: {}", cpu.disassemble(&mut board));
    eprintln!("{cpu}");
    Ok(())
}

fn main() -> ExitCode {
    let options = match parse(std::env::args().skip(1)) {
        Ok(options) => options,
        Err(message) => {
            eprintln!("femu: {message}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    match run(&options) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("femu: {error}");
            ExitCode::FAILURE
        }
    }
}
