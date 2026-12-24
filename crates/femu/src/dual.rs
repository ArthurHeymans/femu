//! Lockstep host + BMC co-simulation (`DualMachine`) sharing one virtual [`femu_bus::Clock`]
//! and live hardware links (LPC KCS, GPIO `BMC_READY`, host SPI flash).

use std::cell::Cell;
use std::rc::Rc;

use femu_amd::zeppelin::Zeppelin;
use femu_arm::{Machine as ArmMachine, Soc};
use femu_aspeed::Ast2500;
use femu_bus::Ram;
use femu_core::{Pc, Recent, Runnable, StopReason, Trace};
use femu_pc::Machine as PcMachine;

use crate::mj11_sensors::Sensors;

/// How often the board looks at its sensors and switches, in machine time.
const BOARD_NS: u64 = 50_000;

/// Builds a host that is about to leave reset, in the memory of the last one.
/// `None` if the flash holds nothing it can start.
pub type PowerOn = Box<dyn FnMut(Ram) -> Option<PcMachine<Zeppelin>>>;

/// What is around the BMC: the sensors it reads, and the host's power supply,
/// which it switches.
pub struct Board {
    pub sensors: Sensors,
    power_on: PowerOn,
    next_look_ns: u64,
    /// How often the host left reset.
    pub host_starts: u32,
    /// Why the host stopped since, if it did. Its BMC runs on.
    pub host_stopped: Option<StopReason>,
}

/// Co-simulated MJ11 system: Zeppelin x86 host + AST2500 ARM BMC on one shared clock.
pub struct DualMachine {
    pub host: PcMachine<Zeppelin>,
    pub bmc: ArmMachine<Ast2500>,
    /// The board, if it is modelled. Its power supply then decides when the
    /// host runs.
    pub board: Option<Board>,
    /// Holds the host still, for a host that only waits for a key.
    pub host_paused: bool,
    /// Minimum BMC standby instructions before releasing the host from reset.
    headstart: u64,
    /// Optional BMC serial trigger flag; when set, host releases once `true`.
    bmc_serial_ready: Option<Rc<Cell<bool>>>,
    /// Whether the host has been released from standby reset.
    host_released: bool,
    /// Number of BMC steps per host step during active co-simulation.
    bmc_steps_per_host: u32,
    total_steps: u64,
    /// What the BMC ran while the host ran. Nobody reads it.
    bmc_recent: Recent,
}

impl DualMachine {
    pub fn new(
        mut host: PcMachine<Zeppelin>,
        mut bmc: ArmMachine<Ast2500>,
        headstart: u64,
        bmc_serial_ready: Option<Rc<Cell<bool>>>,
    ) -> Self {
        host.system.trace.prefix = "host ";
        bmc.trace.prefix = "bmc  ";
        bmc.drain_soc_events = false;
        let host_released = headstart == 0 && bmc_serial_ready.is_none();
        if host_released {
            // Host active immediately; don't let BMC WFI jump clock past host instructions.
            bmc.fast_forward = false;
        }
        Self {
            host,
            bmc,
            board: None,
            host_paused: false,
            headstart,
            bmc_serial_ready,
            host_released,
            bmc_steps_per_host: 2,
            total_steps: 0,
            bmc_recent: Recent::default(),
        }
    }

    /// Fits the board. The host then stays off until the board powers it on.
    pub fn fit_board(&mut self, sensors: Sensors, power_on: PowerOn) {
        self.board = Some(Board {
            sensors,
            power_on,
            next_look_ns: 0,
            host_starts: 0,
            host_stopped: None,
        });
        self.host_released = false;
    }

    /// Lets the board follow the BMC's pins and the host's power. Every step
    /// and burst starts here, so that no host runs without power.
    fn look_at_board(&mut self) {
        let Some(board) = &mut self.board else {
            return self.check_release();
        };
        let now = self.bmc.clock.now();
        if now >= board.next_look_ns {
            board.next_look_ns = now + BOARD_NS;
            board.sensors.tick(&mut self.bmc.soc);
        }
        let power = &mut board.sensors.power;
        let resets = self.host_released && self.host.system.chipset.reset_pending();
        let starts = power.take_start() || resets;
        if !power.is_on() {
            self.host_released = false;
            board.host_stopped = None;
        }
        if starts && power.is_on() {
            let ram = std::mem::replace(&mut self.host.system.chipset.ram, Ram::new(0));
            let host = (board.power_on)(ram);
            self.host_released = host.is_some();
            if let Some(host) = host {
                self.host = host;
                self.host.system.trace.prefix = "host ";
                board.host_starts += 1;
                board.host_stopped = None;
            }
        }
    }

    /// A host that stops takes only a machine without a board down with it.
    fn after_host(&mut self, ran: Result<(), StopReason>) -> Result<(), StopReason> {
        match (ran, &mut self.board) {
            (Err(stop), Some(board)) => {
                board.host_stopped = Some(stop);
                self.host_released = false;
                Ok(())
            }
            (ran, _) => ran,
        }
    }

    fn host_runs(&self) -> bool {
        self.host_released && !self.host_paused
    }

    fn check_release(&mut self) {
        if self.host_released {
            return;
        }
        let by_count = self.headstart > 0 && self.bmc.instructions >= self.headstart;
        let by_serial = self
            .bmc_serial_ready
            .as_ref()
            .is_some_and(|flag| flag.get());
        if by_count || by_serial {
            self.host_released = true;
            // Once host is powered on, disable BMC WFI clock jumps so host+BMC stay in lockstep.
            self.bmc.fast_forward = false;
            // Drive MJ11 BMC_READY (GPIO149) high upon BMC standby readiness.
            self.host.system.chipset.gpio.set_line(149, true);
            eprintln!(
                "\n[dual] BMC standby ready at {} BMC instructions -> releasing MJ11 host from reset",
                self.bmc.instructions
            );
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

impl Runnable for DualMachine {
    fn burst(&mut self, limit: u64, recent: &mut Recent) -> Result<(), StopReason> {
        self.look_at_board();
        let mut room = limit.saturating_sub(self.total_steps);
        if !self.host_released
            && let Some(left) = self.headstart.checked_sub(self.bmc.instructions)
            && left > 0
        {
            // The host starts at an exact count of BMC instructions.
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
        if self.bmc.soc.lpc.kcs3_active() {
            return Ok(());
        }
        let before = self.host.instructions();
        let ran = self.host.burst(before.saturating_add(room), recent);
        self.after_host(ran)?;
        let ran = self.host.instructions() - before;
        self.total_steps += ran;
        // The BMC catches up. It does not stop at its device accesses, as none
        // of them is news to the host before its own next access.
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
            // Standby power, or a host that waits: only the BMC runs.
            self.bmc.step_once()?;
            self.forward_bmc_events()?;
            self.total_steps += 1;
            return Ok(());
        }
        // Active co-simulation: step BMC and host on the shared clock.
        // Boost BMC ratio while a KCS transaction is in flight so Linux IPMIMain responds
        // before host BIOS polling loops time out.
        let bmc_steps = if self.bmc.soc.lpc.kcs3_active() {
            64
        } else {
            self.bmc_steps_per_host
        };
        for _ in 0..bmc_steps {
            // Ignore Halted on BMC WFI while host is running; host KCS/IRQ will wake it.
            match self.bmc.step_once() {
                Ok(()) | Err(StopReason::Halted) => {}
                Err(e) => return Err(e),
            }
        }
        self.forward_bmc_events()?;
        let ran = Runnable::step(&mut self.host);
        self.after_host(ran)?;
        self.total_steps += 1;
        Ok(())
    }

    fn pc(&self) -> Pc {
        if self.host_released {
            self.host.pc()
        } else {
            self.bmc.pc()
        }
    }

    fn disassemble(&mut self) -> String {
        if self.host_released {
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
        eprintln!(
            "--- HOST (Zeppelin, {} instrs) ---",
            self.host.instructions()
        );
        self.host.dump_state();
        eprintln!("--- BMC (AST2500, {} instrs) ---", self.bmc.instructions());
        self.bmc.dump_state();
    }
}
