//! Lockstep host + BMC co-simulation (`DualMachine`) sharing one virtual [`femu_bus::Clock`]
//! and live hardware links (LPC/eSPI KCS, GPIOs, shared host SPI flash).

use std::cell::Cell;
use std::rc::Rc;

use femu_arm::{Machine as ArmMachine, Soc};
use femu_bus::Ram;
use femu_core::{KcsChannel, Pc, Recent, Runnable, StopReason, Trace};
use femu_pc::Machine as PcMachine;

use crate::board::{BoardSurroundings, ServerHost};

/// How often the board looks at its sensors and switches, in machine time.
const BOARD_NS: u64 = 50_000;

/// Builds a host that is about to leave reset, in the memory of the last one.
/// `None` if the flash holds nothing it can start.
pub type PowerOn<H> = Box<dyn FnMut(Ram) -> Option<PcMachine<H>>>;

/// What is around the BMC: the sensors it reads, and the host's power supply,
/// which it switches.
pub struct Board<H: femu_pc::Chipset, B> {
    pub sensors: B,
    power_on: PowerOn<H>,
    next_look_ns: u64,
    /// How often the host left reset.
    pub host_starts: u32,
    /// Why the host stopped since, if it did. Its BMC runs on.
    pub host_stopped: Option<StopReason>,
}

/// Optional callback run once when a timed/serial release frees the host.
pub type OnRelease<H> = Box<dyn FnMut(&mut PcMachine<H>)>;

/// What decides when the host leaves reset.
enum HostRelease<H: femu_pc::Chipset, B> {
    /// Host is released immediately from instruction 0.
    Immediate,
    /// Host waits for a BMC instruction count and/or a serial trigger flag.
    Wait {
        headstart: u64,
        serial_ready: Option<Rc<Cell<bool>>>,
        on_release: Option<OnRelease<H>>,
        released: bool,
    },
    /// Board power/reset GPIOs control the host across power cycles.
    Board { board: Board<H, B>, running: bool },
}

/// Co-simulated server system: x86 host + ARM BMC on one shared clock.
pub struct DualMachine<H: ServerHost, S: Soc, B: BoardSurroundings<S>> {
    pub host: PcMachine<H>,
    pub bmc: ArmMachine<S>,
    release: HostRelease<H, B>,
    /// Live KCS channels polled to boost BMC stepping while IPMI is in flight.
    kcs: Vec<KcsChannel>,
    /// Holds the host still, for a host that only waits for a key.
    pub host_paused: bool,
    /// Number of BMC steps per host step during active co-simulation.
    pub bmc_steps_per_host: u32,
    total_steps: u64,
    /// What the BMC ran while the host ran. Nobody reads it.
    bmc_recent: Recent,
}

impl<H: ServerHost, S: Soc, B: BoardSurroundings<S>> DualMachine<H, S, B> {
    pub fn new(
        mut host: PcMachine<H>,
        mut bmc: ArmMachine<S>,
        headstart: u64,
        bmc_serial_ready: Option<Rc<Cell<bool>>>,
    ) -> Self {
        host.system.trace.prefix = "host ";
        bmc.trace.prefix = "bmc  ";
        bmc.drain_soc_events = false;
        let release = if headstart == 0 && bmc_serial_ready.is_none() {
            bmc.fast_forward = false;
            HostRelease::Immediate
        } else {
            HostRelease::Wait {
                headstart,
                serial_ready: bmc_serial_ready,
                on_release: None,
                released: false,
            }
        };
        Self {
            host,
            bmc,
            release,
            kcs: Vec::new(),
            host_paused: false,
            bmc_steps_per_host: 2,
            total_steps: 0,
            bmc_recent: Recent::default(),
        }
    }

    /// Registers a live KCS channel so active IPMI transactions boost BMC stepping.
    pub fn watch_kcs(&mut self, kcs: KcsChannel) {
        self.kcs.push(kcs);
    }

    /// Sets a callback run once when a headstart/serial wait releases the host.
    pub fn on_release(&mut self, callback: OnRelease<H>) {
        if let HostRelease::Wait { on_release, .. } = &mut self.release {
            *on_release = Some(callback);
        }
    }

    /// Fits the board. The host then stays off until the board powers it on.
    pub fn fit_board(&mut self, sensors: B, power_on: PowerOn<H>) {
        self.release = HostRelease::Board {
            board: Board {
                sensors,
                power_on,
                next_look_ns: 0,
                host_starts: 0,
                host_stopped: None,
            },
            running: false,
        };
    }

    pub fn board(&self) -> Option<&Board<H, B>> {
        match &self.release {
            HostRelease::Board { board, .. } => Some(board),
            _ => None,
        }
    }

    pub fn board_mut(&mut self) -> Option<&mut Board<H, B>> {
        match &mut self.release {
            HostRelease::Board { board, .. } => Some(board),
            _ => None,
        }
    }

    /// Switches host power via the board's power-good pin (for front-panel button).
    pub fn set_power(&mut self, on: bool) {
        if let HostRelease::Board { board, .. } = &mut self.release {
            board.sensors.set_power(&mut self.bmc.soc, on);
        }
    }

    /// Blocks or unblocks a fan rotor on the board.
    pub fn block_fan(&mut self, fan: usize, blocked: bool) {
        if let HostRelease::Board { board, .. } = &mut self.release {
            board.sensors.block_fan(&mut self.bmc.soc, fan, blocked);
        }
    }

    /// Reads current temperature and fan gauges from the board.
    pub fn gauges(&mut self) -> Option<crate::board::Gauges> {
        if let HostRelease::Board { board, .. } = &mut self.release {
            Some(board.sensors.gauges(&mut self.bmc.soc))
        } else {
            None
        }
    }

    fn host_released(&self) -> bool {
        match &self.release {
            HostRelease::Immediate => true,
            HostRelease::Wait { released, .. } => *released,
            HostRelease::Board { running, .. } => *running,
        }
    }

    fn host_runs(&self) -> bool {
        self.host_released() && !self.host_paused
    }

    fn kcs_active(&self) -> bool {
        self.kcs.iter().any(KcsChannel::is_active)
    }

    /// Lets the board follow the BMC's pins and the host's power. Every step
    /// and burst starts here, so that no host runs without power.
    fn look_at_board(&mut self) {
        match &mut self.release {
            HostRelease::Immediate => {}
            HostRelease::Wait {
                headstart,
                serial_ready,
                on_release,
                released,
            } => {
                if *released {
                    return;
                }
                let by_count = *headstart > 0 && self.bmc.instructions >= *headstart;
                let by_serial = serial_ready.as_ref().is_some_and(|flag| flag.get());
                if by_count || by_serial {
                    *released = true;
                    self.bmc.fast_forward = false;
                    if let Some(cb) = on_release.as_mut() {
                        cb(&mut self.host);
                    }
                    eprintln!(
                        "\n[dual] BMC standby ready at {} BMC instructions -> releasing host from reset",
                        self.bmc.instructions
                    );
                }
            }
            HostRelease::Board { board, running } => {
                let now = self.bmc.clock.now();
                if now >= board.next_look_ns {
                    board.next_look_ns = now + BOARD_NS;
                    board.sensors.tick(&mut self.bmc.soc);
                }
                let resets = *running && self.host.system.chipset.reset_pending();
                let starts = board.sensors.take_host_start() || resets;
                let powered = board.sensors.power_is_on();
                if !powered {
                    *running = false;
                    board.host_stopped = None;
                }
                if starts && powered {
                    let ram = self.host.system.chipset.take_ram();
                    let host = (board.power_on)(ram);
                    *running = host.is_some();
                    if let Some(host) = host {
                        self.host = host;
                        self.host.system.trace.prefix = "host ";
                        board.host_starts += 1;
                        board.host_stopped = None;
                    }
                }
            }
        }
    }

    /// A host that stops takes only a machine without a board down with it.
    fn after_host(&mut self, ran: Result<(), StopReason>) -> Result<(), StopReason> {
        match (ran, &mut self.release) {
            (Err(stop), HostRelease::Board { board, running }) => {
                board.host_stopped = Some(stop);
                *running = false;
                Ok(())
            }
            (ran, _) => ran,
        }
    }

    fn forward_bmc_events(&mut self) -> Result<(), StopReason> {
        let events = self.bmc.soc.take_trace_events();
        if events.is_empty() {
            return Ok(());
        }
        let saved_prefix = self.host.system.trace.prefix;
        let saved_at = self.host.system.trace.at;
        self.host.system.trace.prefix = "bmc  ";
        self.host.system.trace.at = Pc::Flat(u64::from(self.bmc.cpu.r[15]));
        for ev in events {
            if let Err(err) = self.host.system.trace.firmware_event(format_args!("{ev}")) {
                self.host.system.trace.prefix = saved_prefix;
                self.host.system.trace.at = saved_at;
                return Err(StopReason::Trace(err));
            }
        }
        self.host.system.trace.prefix = saved_prefix;
        self.host.system.trace.at = saved_at;
        Ok(())
    }
}

impl<H: ServerHost, S: Soc, B: BoardSurroundings<S>> Runnable for DualMachine<H, S, B> {
    fn burst(&mut self, limit: u64, recent: &mut Recent) -> Result<(), StopReason> {
        self.look_at_board();
        let mut room = limit.saturating_sub(self.total_steps);
        if let HostRelease::Wait {
            headstart,
            released: false,
            ..
        } = &self.release
            && let Some(left) = headstart.checked_sub(self.bmc.instructions)
            && left > 0
        {
            room = room.min(left);
        }
        if room == 0 {
            return Ok(());
        }
        // The BMC may skip its idle time only while nobody shares its clock.
        self.bmc.fast_forward = !self.host_runs();
        if self.bmc.fast_forward {
            let before = self.bmc.instructions;
            let result = self.bmc.burst(before.saturating_add(room), recent);
            self.total_steps += self.bmc.instructions - before;
            return result.and_then(|()| self.forward_bmc_events());
        }
        if self.kcs_active() {
            self.host.limit_fast_forward(0);
            return Ok(());
        }
        // The host may skip its waits while the BMC sleeps.
        self.host
            .limit_fast_forward(self.bmc.sleeps_until_ns().unwrap_or(0));
        let before = self.host.instructions();
        let ran = self.host.burst(before.saturating_add(room), recent);
        self.after_host(ran)?;
        let ran = self.host.instructions() - before;
        self.total_steps += ran;
        let until = self.bmc.instructions + ran * u64::from(self.bmc_steps_per_host);
        while self.bmc.instructions < until {
            let before = self.bmc.instructions;
            self.bmc.burst(until, &mut self.bmc_recent)?;
            if self.bmc.instructions == before {
                self.bmc.step_once()?;
            }
        }
        self.forward_bmc_events()
    }

    fn step(&mut self) -> Result<(), StopReason> {
        self.look_at_board();
        let host_runs = self.host_runs();
        self.bmc.fast_forward = !host_runs;
        if !host_runs {
            self.bmc.step_once()?;
            self.forward_bmc_events()?;
            self.total_steps += 1;
            return Ok(());
        }
        let bmc_steps = if self.kcs_active() {
            64
        } else {
            self.bmc_steps_per_host
        };
        for _ in 0..bmc_steps {
            match self.bmc.step_once() {
                Ok(()) | Err(StopReason::Halted) => {}
                Err(e) => return Err(e),
            }
        }
        self.forward_bmc_events()?;
        self.host.limit_fast_forward(if self.kcs_active() {
            0
        } else {
            self.bmc.sleeps_until_ns().unwrap_or(0)
        });
        let ran = Runnable::step(&mut self.host);
        self.after_host(ran)?;
        self.total_steps += 1;
        Ok(())
    }

    fn pc(&self) -> Pc {
        if self.host_released() {
            self.host.pc()
        } else {
            self.bmc.pc()
        }
    }

    fn disassemble(&mut self) -> String {
        if self.host_released() {
            format!("host: {}", self.host.disassemble())
        } else {
            format!("bmc:  {}", self.bmc.disassemble())
        }
    }

    fn instructions(&self) -> u64 {
        self.total_steps
    }

    fn trace(&self) -> &Trace {
        &self.host.system.trace
    }

    fn trace_mut(&mut self) -> &mut Trace {
        &mut self.host.system.trace
    }

    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        self.host.peek_memory(addr, buf)
    }

    fn report_gaps(&mut self) {
        self.host.report_gaps();
        self.bmc.report_gaps();
    }

    fn dump_state(&self) {
        eprintln!("--- HOST ({} instrs) ---", self.host.instructions());
        self.host.dump_state();
        eprintln!("--- BMC ({} instrs) ---", self.bmc.instructions());
        self.bmc.dump_state();
    }
}
