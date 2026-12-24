//! Runs the processors of an [`Ast2700`] in turns.

use std::io;

use femu_bus::{Clock, HitKind, Width};
use femu_core::{AccessEvent, Coverage, Pc, Recent, Runnable, StopReason, Trace};

use super::{Ast2700, DRAM_BASE, Master};
use femu_aarch64::{CodeCache, Context, Exit, Features, Interrupts, SysReg, Timer};

/// Machine time of one turn. Every awake processor runs for this long.
const TURN_NS: u64 = 2_000;
/// Machine time per instruction of the 200 MHz Ibex, which has no data cache.
const BOOTMCU_NS: u64 = 10;
/// Machine time per instruction of a 1.6 GHz Cortex-A35, which runs little
/// more than one instruction in two cycles from DRAM.
const CA35_NS: u64 = 1;
const CA35_CORES: usize = 4;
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
    /// A core invalidated translations for the whole cluster.
    shootdown: &'a mut bool,
    master: Master,
    pc: u64,
    counter_hz: u64,
}

/// The private interrupts of the timers of a core.
fn timer_interrupt(timer: Timer) -> u32 {
    match timer {
        Timer::Hypervisor => 26,
        Timer::Virtual => 27,
        Timer::Secure => 29,
        Timer::Physical => 30,
    }
}

impl Port<'_> {
    fn core(&self) -> usize {
        match self.master {
            Master::Ca35(core) => core,
            _ => 0,
        }
    }

    fn read(&mut self, addr: u64, width: Width) -> u64 {
        if let Some((ram, at)) = self.soc.memory(addr) {
            return load(ram, at, width);
        }
        self.polls.read(addr);
        if width == Width::B8 && !Ast2700::is_flash(addr) {
            // The register buses are 32 bits wide.
            let low = self.access(addr, Width::B4, None);
            return low | self.access(addr + 4, Width::B4, None) << 32;
        }
        self.access(addr, width, None)
    }

    fn write(&mut self, addr: u64, width: Width, value: u64) {
        if let Some((ram, at)) = self.soc.memory(addr) {
            return store(ram, at, width, value);
        }
        self.polls.write();
        if width == Width::B8 && !Ast2700::is_flash(addr) {
            self.access(addr, Width::B4, Some(value & 0xffff_ffff));
            self.access(addr + 4, Width::B4, Some(value >> 32));
        } else {
            self.access(addr, width, Some(value));
        }
        // DMA and other work that the write started is done at once.
        self.soc.tick();
    }

    fn access(&mut self, addr: u64, width: Width, write: Option<u64>) -> u64 {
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
        if self.trace.text_enabled() {
            let register = name.unwrap_or_else(|| format!("{label}+{offset:#x}"));
            self.print(addr, width, is_write, value, coverage, &register);
        }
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

impl femu_aarch64::Env for Port<'_> {
    #[inline]
    fn ram(&mut self) -> (u64, &mut [u8]) {
        (DRAM_BASE, self.soc.dram())
    }

    fn read(&mut self, addr: u64, width: Width, context: Context) -> u64 {
        if Ast2700::is_gic(addr) {
            return self.soc.gic.read(addr, width, context.secure);
        }
        Port::read(self, addr, width)
    }

    fn write(&mut self, addr: u64, width: Width, value: u64, context: Context) {
        if Ast2700::is_gic(addr) {
            return self.soc.gic.write(addr, width, value, context.secure);
        }
        Port::write(self, addr, width, value);
    }

    fn fetch(&mut self, addr: u64) -> Option<u32> {
        let (ram, at) = self.soc.memory(addr)?;
        Some(load(ram, at, Width::B4) as u32)
    }

    fn interrupts(&mut self, context: Context) -> Interrupts {
        let core = self.core();
        self.soc.gic.interrupts(core, context)
    }

    fn counter(&self) -> u64 {
        ticks(self.clock.now(), self.counter_hz)
    }

    fn counter_polled(&mut self) {
        self.polls.read(u64::MAX);
    }

    fn paused(&self) -> bool {
        self.polls.waiting()
    }

    fn timer_output(&mut self, timer: Timer, level: bool) {
        let core = self.core();
        self.soc
            .gic
            .set_private(core, timer_interrupt(timer), level);
    }

    fn read_gic(&mut self, reg: SysReg, context: Context) -> Option<u64> {
        let core = self.core();
        self.soc.gic.read_register(core, reg, context)
    }

    fn write_gic(&mut self, reg: SysReg, value: u64, context: Context) -> Option<()> {
        let core = self.core();
        self.soc.gic.write_register(core, reg, value, context)
    }

    fn unmodelled(&mut self, reg: SysReg, write: bool, value: u64) {
        self.trace.at = Pc::Flat(self.pc);
        if let Some(audit) = &mut self.trace.audit {
            let key = u32::from(reg.0);
            audit.sysreg("ca35", key, write, value, Coverage::Unmodelled);
        }
        let op = if write { "msr" } else { "mrs" };
        let line = format_args!(
            "{} {op} {reg} = {value:#x} (unmodelled)",
            self.master.name()
        );
        if let Err(error) = self.trace.event(line) {
            *self.trace_error = Some(error);
        }
    }

    #[inline]
    fn begin(&mut self, pc: u64) {
        self.pc = pc;
    }

    fn broadcast_tlbi(&mut self) {
        *self.shootdown = true;
    }
}

fn ticks(now_ns: u64, hz: u64) -> u64 {
    (u128::from(now_ns) * u128::from(hz) / 1_000_000_000) as u64
}

/// The machine time at which the counter reaches `count`.
fn time_of(count: u64, hz: u64) -> u64 {
    let ns = (u128::from(count) * 1_000_000_000).div_ceil(u128::from(hz.max(1)));
    u64::try_from(ns).unwrap_or(u64::MAX)
}

/// One Cortex-A35.
struct Ca35 {
    cpu: femu_aarch64::Cpu,
    polls: PollWatch,
    asleep: bool,
}

pub struct Machine {
    pub soc: Ast2700,
    /// Empty until the BootMCU releases the cluster.
    ca35: Vec<Ca35>,
    code: CodeCache,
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
            ca35: Vec::new(),
            code: CodeCache::default(),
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
            shootdown: &mut false,
            master: Master::BootMcu,
            pc: 0,
            counter_hz: 0,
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

    fn run_ca35(&mut self, n: usize) -> Result<Turn, StopReason> {
        let core = &mut self.ca35[n];
        core.polls.streak = 0;
        let counter_hz = self.soc.scu0.counter_hz();
        let mut shootdown = false;
        let mut port = Port {
            soc: &mut self.soc,
            clock: &self.clock,
            trace: &mut self.trace,
            trace_error: &mut self.trace_error,
            polls: &mut core.polls,
            shootdown: &mut shootdown,
            master: Master::Ca35(n),
            pc: 0,
            counter_hz,
        };
        let budget = TURN_NS / CA35_NS;
        let mut left = budget;
        let exit =
            core.cpu
                .run(&mut port, &mut self.code, &mut left)
                .map_err(|trap| match trap {
                    femu_aarch64::Trap::Unimplemented(what) => {
                        StopReason::Unimplemented(format!("ca35.{n}: {what}"))
                    }
                    femu_aarch64::Trap::FetchedUnmapped(addr) => StopReason::FetchedUnmapped(addr),
                })?;
        core.asleep = exit == Exit::Sleeping;
        self.instructions += budget - left;
        if shootdown {
            for (_, other) in self.ca35.iter_mut().enumerate().filter(|(i, _)| *i != n) {
                other.cpu.flush_tlb();
            }
        }
        Ok(match exit {
            Exit::Budget => Turn::Worked,
            Exit::Paused | Exit::Sleeping | Exit::Yielded => Turn::Waited,
        })
    }

    /// Starts the cores that firmware released since the last turn.
    fn release_cores(&mut self) {
        if self.ca35.is_empty() && self.soc.scu0.ca35_released() {
            self.ca35 = (0..CA35_CORES)
                .map(|n| Ca35 {
                    cpu: femu_aarch64::Cpu::new(Features {
                        core: n as u8,
                        reset_vector: self.soc.scu0.reset_vector(n),
                    }),
                    polls: PollWatch::default(),
                    asleep: false,
                })
                .collect();
        }
    }

    /// Gives every processor a turn, then lets the time of it pass.
    fn turn(&mut self) -> Result<(), StopReason> {
        self.soc.tick();
        for event in self.soc.caliptra.take_events() {
            self.trace
                .firmware_event(format_args!("{event}"))
                .map_err(StopReason::Trace)?;
        }
        self.release_cores();
        let mut worked = self.run_bootmcu()? == Turn::Worked;
        for n in 0..self.ca35.len() {
            worked |= self.run_ca35(n)? == Turn::Worked;
        }
        if let Some(error) = self.trace_error.take() {
            return Err(StopReason::Trace(error));
        }
        let all_asleep = self.bootmcu.halted && self.ca35.iter().all(|core| core.asleep);
        let elapsed = if worked {
            TURN_NS
        } else if all_asleep {
            let now = self.clock.now();
            let next = self.next_event_ns().ok_or(StopReason::Halted)?;
            next.saturating_sub(now).max(1)
        } else {
            WAIT_NS
        };
        self.instructions += 1;
        self.clock.advance(elapsed);
        Ok(())
    }

    fn next_event_ns(&self) -> Option<u64> {
        let hz = self.soc.scu0.counter_hz();
        let timers = self.ca35.iter().filter_map(|core| core.cpu.next_timer());
        let timers = timers.map(|count| time_of(count, hz));
        timers.chain(self.soc.next_event_ns()).min()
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
            self.turn()?;
            recent.push(self.pc());
        }
        Ok(())
    }

    fn pc(&self) -> Pc {
        let main = self.ca35.first().map(|core| core.cpu.pc);
        Pc::Flat(main.unwrap_or(self.bootmcu.pc.into()))
    }

    fn disassemble(&mut self) -> String {
        format!(
            "{} at {}",
            if self.ca35.is_empty() {
                "bootmcu"
            } else {
                "ca35.0"
            },
            self.pc()
        )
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
        for (n, core) in self.ca35.iter().enumerate() {
            eprintln!("ca35.{n}:\n{}", core.cpu);
        }
    }
}
