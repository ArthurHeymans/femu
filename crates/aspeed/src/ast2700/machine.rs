//! Runs the processors of an [`Ast2700`] in turns.

use std::cell::Cell;
use std::io;

use femu_bus::{Clock, HitKind, Width};
use femu_core::{AccessEvent, Coverage, Pc, Recent, Runnable, StopReason, Trace};

use super::scu::Coprocessor;
use super::{Ast2700, DRAM_BASE, Master};
use femu_aarch64::{CodeCache, Context, Exit, Features, Interrupts, Model, SysReg, Timer};
use femu_arm::CortexM;

/// Machine time of one turn. Every awake processor runs for this long.
const TURN_NS: u64 = 2_000;
/// Machine time per instruction of the 200 MHz Ibex, which has no data cache.
const BOOTMCU_NS: u64 = 10;
/// Machine time per instruction of a 1.6 GHz Cortex-A35, which runs little
/// more than one instruction in two cycles from DRAM.
const CA35_NS: u64 = 1;
const CA35_CORES: usize = 4;
/// Machine time per instruction and SysTick count of a 333 MHz Cortex-M4.
const M4_NS: u64 = 3;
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
    /// Looping until something changes that nobody can foretell.
    Polled,
    /// Looping until a device is done, which it will be at this time.
    AwaitsDevice(u64),
    /// Only an interrupt goes on from here.
    Asleep,
}

/// The bus as one processor sees it for a turn.
struct Port<'a> {
    soc: &'a mut Ast2700,
    clock: &'a Clock,
    trace: &'a mut Trace,
    trace_error: &'a mut Option<io::Error>,
    polls: &'a mut PollWatch,
    /// The latest time that a core has read from the system counter.
    latest_ns: &'a Cell<u64>,
    /// The core invalidated translations for the whole cluster.
    shootdown: bool,
    /// The processor wrote to a device, whose interrupt may have changed.
    wrote_device: bool,
    master: Master,
    pc: u64,
    counter_hz: u64,
    /// How far into its turn the processor is.
    elapsed_ns: u64,
    /// When the device that software keeps asking will be done.
    device_done_ns: Option<u64>,
}

/// What the processors have in common.
struct Shared {
    pub soc: Ast2700,
    pub clock: Clock,
    pub trace: Trace,
    trace_error: Option<io::Error>,
    latest_ns: Cell<u64>,
}

impl Shared {
    /// The bus for a turn of `master`.
    fn port<'a>(&'a mut self, polls: &'a mut PollWatch, master: Master) -> Port<'a> {
        Port {
            soc: &mut self.soc,
            clock: &self.clock,
            trace: &mut self.trace,
            trace_error: &mut self.trace_error,
            polls,
            latest_ns: &self.latest_ns,
            shootdown: false,
            wrote_device: false,
            master,
            pc: 0,
            counter_hz: 0,
            elapsed_ns: 0,
            device_done_ns: None,
        }
    }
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
        if Ast2700::is_flash(addr) {
            let value = self.access(addr, width, None);
            self.device_done_ns = self.soc.flash_awaited().or(self.device_done_ns);
            return value;
        }
        if width == Width::B8 {
            // The register buses are 32 bits wide.
            let low = self.access(addr, Width::B4, None);
            return low | self.access(addr + 4, Width::B4, None) << 32;
        }
        self.access(addr, width, None)
    }

    /// Why the processor may as well end its turn, if it only waits.
    fn waiting(&self) -> Option<Turn> {
        match self.device_done_ns {
            Some(done) => Some(Turn::AwaitsDevice(done)),
            None => self.polls.waiting().then_some(Turn::Polled),
        }
    }

    fn write(&mut self, addr: u64, width: Width, value: u64) {
        if let Some((ram, at)) = self.soc.memory(addr) {
            return store(ram, at, width, value);
        }
        self.polls.write();
        if Ast2700::is_flash(addr) {
            self.access(addr, width, Some(value));
            return;
        }
        if width == Width::B8 {
            self.access(addr, Width::B4, Some(value & 0xffff_ffff));
            self.access(addr + 4, Width::B4, Some(value >> 32));
        } else {
            self.access(addr, width, Some(value));
        }
        self.wrote_device = true;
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
                // By word, so that a scan by bytes does not fill the report.
                offset: addr & !3,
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

impl femu_arm::Env for Port<'_> {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        let addr = self.soc.map(self.master, addr);
        Port::read(self, addr, width) as u32
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        let addr = self.soc.map(self.master, addr);
        Port::write(self, addr, width, value.into());
    }

    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        let addr = self.soc.map(self.master, addr);
        let (ram, at) = self.soc.memory(addr)?;
        Some(load(ram, at, width) as u32)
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
        // The clock stands still for the turn, but the counter must not. Nor
        // may it be behind what another core read earlier in the same turn.
        let now = self.clock.now() + self.elapsed_ns;
        let now = now.max(self.latest_ns.get());
        self.latest_ns.set(now);
        ticks(now, self.counter_hz)
    }

    fn counter_polled(&mut self) {
        self.polls.read(u64::MAX);
    }

    fn paused(&self) -> bool {
        self.waiting().is_some()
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
        self.elapsed_ns += CA35_NS;
    }

    fn broadcast_tlbi(&mut self) {
        self.shootdown = true;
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
}

/// A Cortex-M4 that is out of reset.
struct M4 {
    which: Coprocessor,
    cpu: CortexM,
    polls: PollWatch,
}

pub struct Machine {
    shared: Shared,
    m4: Vec<M4>,
    /// Empty until the BootMCU releases the cluster.
    ca35: Vec<Ca35>,
    code: CodeCache,
    pub bootmcu: femu_riscv::Cpu,
    bootmcu_polls: PollWatch,
    instructions: u64,
}

impl Machine {
    pub fn soc(&mut self) -> &mut Ast2700 {
        &mut self.shared.soc
    }

    /// Powers the chip on, up to the first instruction from flash.
    pub fn new(mut soc: Ast2700, clock: Clock, trace: Trace) -> Result<Self, String> {
        let entry = soc.boot_rom()?;
        Ok(Self {
            shared: Shared {
                latest_ns: Cell::new(0),
                soc,
                clock,
                trace,
                trace_error: None,
            },
            m4: Vec::new(),
            ca35: Vec::new(),
            code: CodeCache::default(),
            bootmcu: femu_riscv::Cpu::new(entry),
            bootmcu_polls: PollWatch::default(),
            instructions: 0,
        })
    }

    fn run_bootmcu(&mut self) -> Result<Turn, StopReason> {
        self.bootmcu_polls.streak = 0;
        let mut port = self.shared.port(&mut self.bootmcu_polls, Master::BootMcu);
        for _ in 0..TURN_NS / BOOTMCU_NS {
            self.bootmcu.step(&mut port).map_err(|trap| match trap {
                femu_riscv::Trap::Unimplemented(what) => {
                    StopReason::Unimplemented(format!("bootmcu: {what}"))
                }
                femu_riscv::Trap::FetchedUnmapped(addr) => StopReason::FetchedUnmapped(addr.into()),
            })?;
            if self.bootmcu.halted {
                return Ok(Turn::Asleep);
            }
            if let Some(waiting) = port.waiting() {
                return Ok(waiting);
            }
            self.instructions += 1;
        }
        Ok(Turn::Worked)
    }

    fn run_ca35(&mut self, n: usize) -> Result<Turn, StopReason> {
        let core = &mut self.ca35[n];
        core.polls.streak = 0;
        let counter_hz = self.shared.soc.scu0.counter_hz();
        let mut port = self.shared.port(&mut core.polls, Master::Ca35(n));
        port.counter_hz = counter_hz;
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
        let waiting = port.waiting();
        let shootdown = port.shootdown;
        self.instructions += budget - left;
        if shootdown {
            for (_, other) in self.ca35.iter_mut().enumerate().filter(|(i, _)| *i != n) {
                other.cpu.flush_tlb();
            }
        }
        Ok(match exit {
            Exit::Budget => Turn::Worked,
            Exit::Sleeping => Turn::Asleep,
            Exit::Paused | Exit::Yielded => waiting.unwrap_or(Turn::Polled),
        })
    }

    fn run_m4(&mut self, n: usize) -> Result<Turn, StopReason> {
        let core = &mut self.m4[n];
        core.polls.streak = 0;
        let now = self.shared.clock.now();
        core.cpu
            .update(now, self.shared.soc.nvic_levels(core.which));
        let master = Master::Coprocessor(core.which);
        let mut port = self.shared.port(&mut core.polls, master);
        for _ in 0..TURN_NS / M4_NS {
            core.cpu.step(&mut port).map_err(|trap| match trap {
                femu_arm::Trap::Unimplemented(what) => {
                    StopReason::Unimplemented(format!("{}: {what}", master.name()))
                }
                femu_arm::Trap::FetchedUnmapped(addr) => StopReason::FetchedUnmapped(addr.into()),
            })?;
            // A handler that quiets its device must not run again.
            if std::mem::take(&mut port.wrote_device) {
                core.cpu.update(now, port.soc.nvic_levels(core.which));
            }
            if core.cpu.reset_requested() {
                let what = format!("{}: a reset through AIRCR", master.name());
                return Err(StopReason::Unimplemented(what));
            }
            for report in core.cpu.take_reports() {
                port.trace.at = Pc::Flat(port.pc);
                port.trace
                    .firmware_event(format_args!("{} {report}", master.name()))
                    .map_err(StopReason::Trace)?;
            }
            if core.cpu.sleeping() {
                return Ok(Turn::Asleep);
            }
            if let Some(waiting) = port.waiting() {
                return Ok(waiting);
            }
            self.instructions += 1;
        }
        Ok(Turn::Worked)
    }

    fn release_coprocessors(&mut self) {
        for which in [Coprocessor::Ssp, Coprocessor::Tsp] {
            let started = self.m4.iter().any(|core| core.which == which);
            if self.shared.soc.scu0.coprocessor_running(which) == started {
                continue;
            }
            if started {
                self.m4.retain(|core| core.which != which);
                continue;
            }
            let mut polls = PollWatch::default();
            let mut port = self.shared.port(&mut polls, Master::Coprocessor(which));
            let cpu = CortexM::reset(&mut port, M4_NS);
            self.m4.push(M4 { which, cpu, polls });
        }
    }

    /// Starts the cores that firmware released since the last turn.
    fn release_cores(&mut self) {
        self.release_coprocessors();
        if self.ca35.is_empty() && self.shared.soc.scu0.ca35_released() {
            self.ca35 = (0..CA35_CORES)
                .map(|n| Ca35 {
                    cpu: femu_aarch64::Cpu::new(Features {
                        model: Model::CortexA35,
                        core: n as u8,
                        reset_vector: self.shared.soc.scu0.reset_vector(n),
                    }),
                    polls: PollWatch::default(),
                })
                .collect();
        }
    }

    /// Starts over from the mask ROMs if a watchdog ran out.
    fn reset_if_asked(&mut self) -> Result<(), StopReason> {
        let Some(cause) = self.shared.soc.take_reset() else {
            return Ok(());
        };
        let extent = if cause.full { "chip" } else { "SoC" };
        self.shared
            .trace
            .firmware_event(format_args!("RESET of the {extent} by WDT{}", cause.number))
            .map_err(StopReason::Trace)?;
        self.shared.soc.reset(cause);
        let entry = self.shared.soc.boot_rom().map_err(StopReason::Fault)?;
        self.bootmcu = femu_riscv::Cpu::new(entry);
        self.bootmcu_polls = PollWatch::default();
        self.ca35.clear();
        self.m4.clear();
        self.code = CodeCache::default();
        Ok(())
    }

    /// Gives every processor a turn, then lets the time of it pass.
    fn turn(&mut self) -> Result<(), StopReason> {
        self.shared.soc.tick();
        self.reset_if_asked()?;
        for event in self.shared.soc.caliptra.take_events() {
            self.shared
                .trace
                .firmware_event(format_args!("{event}"))
                .map_err(StopReason::Trace)?;
        }
        self.release_cores();
        let mut turns = vec![self.run_bootmcu()?];
        for n in 0..self.m4.len() {
            turns.push(self.run_m4(n)?);
        }
        for n in 0..self.ca35.len() {
            turns.push(self.run_ca35(n)?);
        }
        if let Some(error) = self.shared.trace_error.take() {
            return Err(StopReason::Trace(error));
        }
        let elapsed = self.time_to_pass(&turns)?;
        self.instructions += 1;
        // No core may see the counter go back.
        let latest = self.shared.latest_ns.get();
        let seen = latest.saturating_sub(self.shared.clock.now());
        self.shared.clock.advance(elapsed.max(seen));
        Ok(())
    }

    /// How long to let pass after everyone had a turn. If all processors only
    /// wait, that is until the first of them can go on.
    fn time_to_pass(&self, turns: &[Turn]) -> Result<u64, StopReason> {
        if turns.contains(&Turn::Worked) {
            return Ok(TURN_NS);
        }
        if turns.contains(&Turn::Polled) {
            return Ok(WAIT_NS);
        }
        let devices = turns.iter().filter_map(|turn| match turn {
            Turn::AwaitsDevice(done) => Some(*done),
            _ => None,
        });
        let next = devices.chain(self.next_event_ns()).min();
        let next = next.ok_or(StopReason::Halted)?;
        Ok(next.saturating_sub(self.shared.clock.now()).max(1))
    }

    fn next_event_ns(&self) -> Option<u64> {
        let hz = self.shared.soc.scu0.counter_hz();
        let timers = self.ca35.iter().filter_map(|core| core.cpu.next_timer());
        let timers = timers.map(|count| time_of(count, hz));
        let ticks = self.m4.iter().filter_map(|core| core.cpu.next_event_ns());
        timers
            .chain(ticks)
            .chain(self.shared.soc.next_event_ns())
            .min()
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
        &self.shared.trace
    }

    fn trace_mut(&mut self) -> &mut Trace {
        &mut self.shared.trace
    }

    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        let Some((ram, at)) = self.shared.soc.memory(addr) else {
            return 0;
        };
        let len = buf.len().min(ram.len().saturating_sub(at));
        buf[..len].copy_from_slice(&ram[at..at + len]);
        len
    }

    fn report_gaps(&mut self) {
        if let Some(audit) = &mut self.shared.trace.audit {
            self.shared.soc.report_gaps(audit);
        }
    }

    fn dump_state(&self) {
        eprintln!("bootmcu:\n{}", self.bootmcu);
        for core in &self.m4 {
            eprintln!("{}:\n{}", Master::Coprocessor(core.which).name(), core.cpu);
        }
        for (n, core) in self.ca35.iter().enumerate() {
            eprintln!("ca35.{n}:\n{}", core.cpu);
        }
    }
}
