//! Runs the processors of an [`Ast2700`] in turns.

use std::io;

use femu_bus::{Clock, HitKind, Width};
use femu_core::{AccessEvent, Coverage, Pc, Recent, Runnable, StopReason, Trace};

use super::{Ast2700, Master};

/// Machine time of one turn. Every awake processor runs for this long.
const TURN_NS: u64 = 2_000;
/// Machine time per instruction of the 200 MHz Ibex, which has no data cache.
const BOOTMCU_NS: u64 = 10;
/// How far time moves when every processor only waits for it.
const WAIT_NS: u64 = 1_000;
/// Device reads in a row, all of the same few registers, that make a loop
/// that waits.
const POLLS: u32 = 16;

/// Notices a processor that does nothing but look at the same registers.
#[derive(Default)]
struct PollWatch {
    recent: [u64; 4],
    next: usize,
    streak: u32,
}

impl PollWatch {
    fn read(&mut self, addr: u64) {
        if self.recent.contains(&addr) {
            self.streak += 1;
        } else {
            self.recent[self.next] = addr;
            self.next = (self.next + 1) % self.recent.len();
            self.streak = 0;
        }
    }

    fn write(&mut self) {
        self.streak = 0;
    }

    fn waiting(&self) -> bool {
        self.streak >= POLLS
    }
}

/// What a processor did with its turn.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Turn {
    Worked,
    /// Asleep, in reset, or looping until something else happens.
    Waited,
}

/// The bus as one processor sees it for a turn.
struct Port<'a> {
    soc: &'a mut Ast2700,
    clock: &'a Clock,
    trace: &'a mut Trace,
    trace_error: &'a mut Option<io::Error>,
    polls: &'a mut PollWatch,
    master: Master,
    pc: u64,
}

impl Port<'_> {
    fn read(&mut self, addr: u64, width: Width) -> u64 {
        if let Some((ram, at)) = self.soc.memory(addr) {
            return load(ram, at, width);
        }
        self.polls.read(addr);
        self.access(addr, width, None)
    }

    fn write(&mut self, addr: u64, width: Width, value: u64) {
        if let Some((ram, at)) = self.soc.memory(addr) {
            return store(ram, at, width, value);
        }
        self.polls.write();
        self.access(addr, width, Some(value));
        // DMA and other work that the write started is done at once.
        self.soc.tick();
    }

    fn access(&mut self, addr: u64, width: Width, write: Option<u64>) -> u64 {
        let _ = self.clock;
        self.trace.at = Pc::Flat(self.pc);
        let is_write = write.is_some();
        let Some(hit) = self.soc.device(addr) else {
            let value = write.unwrap_or(width.mask());
            self.log(
                "BUS",
                addr,
                width,
                is_write,
                value,
                Coverage::Unmapped,
                None,
            );
            return value;
        };
        let value = match write {
            Some(value) => {
                hit.device.write(hit.offset, width, value);
                value
            }
            None => hit.device.read(hit.offset, width) & width.mask(),
        };
        if hit.kind != HitKind::Register {
            return value;
        }
        let coverage = if hit.device.storage_only(hit.offset) {
            Coverage::StorageOnly
        } else {
            Coverage::Decoded
        };
        let name = (self.trace.text_enabled())
            .then(|| hit.device.name(hit.offset))
            .flatten();
        let (label, offset) = (hit.label, hit.offset);
        let register = name.unwrap_or_else(|| format!("{label}+{offset:#x}"));
        if let Some(audit) = &mut self.trace.audit {
            audit.record(AccessEvent {
                target: &label,
                offset,
                width,
                write: is_write,
                value,
                coverage,
            });
        }
        self.print(addr, width, is_write, value, coverage, &register);
        value
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "one argument for each column of the access log"
    )]
    fn log(
        &mut self,
        target: &str,
        addr: u64,
        width: Width,
        write: bool,
        value: u64,
        coverage: Coverage,
        register: Option<&str>,
    ) {
        if let Some(audit) = &mut self.trace.audit {
            audit.record(AccessEvent {
                target,
                offset: addr,
                width,
                write,
                value,
                coverage,
            });
        }
        self.print(addr, width, write, value, coverage, register.unwrap_or(""));
    }

    fn print(
        &mut self,
        addr: u64,
        width: Width,
        write: bool,
        value: u64,
        coverage: Coverage,
        register: &str,
    ) {
        if !self.trace.text_enabled() || self.trace_error.is_some() {
            return;
        }
        let (op, arrow) = if write {
            ("write", "<=")
        } else {
            ("read", "=>")
        };
        let note = match coverage {
            Coverage::Unmapped => "(unmapped)",
            Coverage::StorageOnly => " (storage)",
            _ => "",
        };
        let digits = 2 * width.bytes() as usize;
        let line = format_args!(
            "{} {op}{} {addr:09x} {arrow} {value:0digits$x}  {register}{note}",
            self.master.name(),
            width.bits(),
        );
        if let Err(error) = self.trace.event(line) {
            *self.trace_error = Some(error);
        }
    }
}

fn load(ram: &[u8], at: usize, width: Width) -> u64 {
    let len = width.bytes() as usize;
    let mut bytes = [0xff; 8];
    if let Some(source) = ram.get(at..at + len) {
        bytes[..len].copy_from_slice(source);
    }
    u64::from_le_bytes(bytes) & width.mask()
}

fn store(ram: &mut [u8], at: usize, width: Width, value: u64) {
    let len = width.bytes() as usize;
    if let Some(target) = ram.get_mut(at..at + len) {
        target.copy_from_slice(&value.to_le_bytes()[..len]);
    }
}

impl femu_riscv::Env for Port<'_> {
    fn read(&mut self, addr: u32, width: Width) -> u32 {
        let addr = self.soc.map(self.master, addr);
        Port::read(self, addr, width) as u32
    }

    fn write(&mut self, addr: u32, width: Width, value: u32) {
        let addr = self.soc.map(self.master, addr);
        Port::write(self, addr, width, value.into());
    }

    fn fetch(&mut self, addr: u32) -> Option<u16> {
        let addr = self.soc.map(self.master, addr);
        let (ram, at) = self.soc.memory(addr)?;
        Some(load(ram, at, Width::B2) as u16)
    }

    fn interrupts(&mut self) -> u32 {
        let timer = femu_riscv::Interrupt::Timer.code();
        u32::from(self.soc.mcu_timer_irq.level()) << timer
    }

    fn begin(&mut self, pc: u32) {
        self.pc = pc.into();
    }
}

pub struct Machine {
    pub soc: Ast2700,
    pub bootmcu: femu_riscv::Cpu,
    bootmcu_polls: PollWatch,
    pub clock: Clock,
    pub trace: Trace,
    trace_error: Option<io::Error>,
    instructions: u64,
}

impl Machine {
    /// Powers the chip on, up to the first instruction from flash.
    pub fn new(mut soc: Ast2700, clock: Clock, trace: Trace) -> Result<Self, String> {
        let entry = soc.boot_rom()?;
        Ok(Self {
            soc,
            bootmcu: femu_riscv::Cpu::new(entry),
            bootmcu_polls: PollWatch::default(),
            clock,
            trace,
            trace_error: None,
            instructions: 0,
        })
    }

    fn run_bootmcu(&mut self) -> Result<Turn, StopReason> {
        self.bootmcu_polls.streak = 0;
        let mut port = Port {
            soc: &mut self.soc,
            clock: &self.clock,
            trace: &mut self.trace,
            trace_error: &mut self.trace_error,
            polls: &mut self.bootmcu_polls,
            master: Master::BootMcu,
            pc: 0,
        };
        for _ in 0..TURN_NS / BOOTMCU_NS {
            self.bootmcu.step(&mut port).map_err(|trap| match trap {
                femu_riscv::Trap::Unimplemented(what) => {
                    StopReason::Unimplemented(format!("bootmcu: {what}"))
                }
                femu_riscv::Trap::FetchedUnmapped(addr) => StopReason::FetchedUnmapped(addr.into()),
            })?;
            if self.bootmcu.halted || port.polls.waiting() {
                return Ok(Turn::Waited);
            }
            self.instructions += 1;
        }
        Ok(Turn::Worked)
    }

    /// Gives every processor a turn, then lets the time of it pass.
    fn turn(&mut self) -> Result<(), StopReason> {
        self.soc.tick();
        for event in self.soc.caliptra.take_events() {
            self.trace
                .firmware_event(format_args!("{event}"))
                .map_err(StopReason::Trace)?;
        }
        let turns = [self.run_bootmcu()?];
        if let Some(error) = self.trace_error.take() {
            return Err(StopReason::Trace(error));
        }
        let elapsed = if turns.contains(&Turn::Worked) {
            TURN_NS
        } else if self.bootmcu.halted {
            let now = self.clock.now();
            let next = self.soc.next_event_ns().ok_or(StopReason::Halted)?;
            next.saturating_sub(now).max(1)
        } else {
            WAIT_NS
        };
        self.instructions += 1;
        self.clock.advance(elapsed);
        Ok(())
    }
}

impl Runnable for Machine {
    fn step(&mut self) -> Result<(), StopReason> {
        self.turn()
    }

    fn burst(&mut self, limit: u64, recent: &mut Recent) -> Result<(), StopReason> {
        for _ in 0..64 {
            if self.instructions >= limit {
                break;
            }
            recent.push(self.pc());
            self.turn()?;
        }
        Ok(())
    }

    fn pc(&self) -> Pc {
        Pc::Flat(self.bootmcu.pc.into())
    }

    fn disassemble(&mut self) -> String {
        format!("bootmcu at {:08x}", self.bootmcu.pc)
    }

    fn instructions(&self) -> u64 {
        self.instructions
    }

    fn trace(&self) -> &Trace {
        &self.trace
    }

    fn trace_mut(&mut self) -> &mut Trace {
        &mut self.trace
    }

    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        let Some((ram, at)) = self.soc.memory(addr) else {
            return 0;
        };
        let len = buf.len().min(ram.len().saturating_sub(at));
        buf[..len].copy_from_slice(&ram[at..at + len]);
        len
    }

    fn report_gaps(&mut self) {}

    fn dump_state(&self) {
        eprintln!("bootmcu:\n{}", self.bootmcu);
    }
}
