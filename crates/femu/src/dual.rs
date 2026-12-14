//! Lockstep host + BMC co-simulation (`DualMachine`) sharing one virtual [`femu_bus::Clock`]
//! and live hardware links (LPC KCS, GPIO `BMC_READY`, host SPI flash).

use std::cell::Cell;
use std::collections::VecDeque;
use std::io::{self, Write};
use std::rc::Rc;

use femu_amd::zeppelin::Zeppelin;
use femu_arm::{Machine as ArmMachine, Soc};
use femu_aspeed::Ast2500;
use femu_core::{Pc, Runnable, StopReason, Trace};
use femu_pc::Machine as PcMachine;

/// Watches BMC UART output for a readiness substring (e.g. `"kcs"` or `"login:"`)
/// while forwarding all bytes to the underlying sink.
pub struct ReadyWatcher {
    inner: Box<dyn Write>,
    needle: Vec<u8>,
    tail: VecDeque<u8>,
    ready: Rc<Cell<bool>>,
}

impl ReadyWatcher {
    pub fn new(inner: Box<dyn Write>, needle: String, ready: Rc<Cell<bool>>) -> Self {
        Self {
            inner,
            needle: needle.into_bytes(),
            tail: VecDeque::new(),
            ready,
        }
    }
}

impl Write for ReadyWatcher {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = self.inner.write(buf)?;
        if !self.needle.is_empty() && !self.ready.get() {
            for &b in &buf[..n] {
                if self.tail.len() == self.needle.len() {
                    self.tail.pop_front();
                }
                self.tail.push_back(b);
                if self.tail == self.needle {
                    self.ready.set(true);
                }
            }
        }
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }
}

/// Co-simulated MJ11 system: Zeppelin x86 host + AST2500 ARM BMC on one shared clock.
pub struct DualMachine {
    pub host: PcMachine<Zeppelin>,
    pub bmc: ArmMachine<Ast2500>,
    /// Minimum BMC standby instructions before releasing the host from reset.
    headstart: u64,
    /// Optional BMC serial trigger flag; when set, host releases once `true`.
    bmc_serial_ready: Option<Rc<Cell<bool>>>,
    /// Whether the host has been released from standby reset.
    host_released: bool,
    /// Number of BMC steps per host step during active co-simulation.
    bmc_steps_per_host: u32,
    total_steps: u64,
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
            headstart,
            bmc_serial_ready,
            host_released,
            bmc_steps_per_host: 2,
            total_steps: 0,
        }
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
    fn step(&mut self) -> Result<(), StopReason> {
        self.check_release();
        if !self.host_released {
            // Standby power phase: only BMC runs.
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
        self.host.step()?;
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
