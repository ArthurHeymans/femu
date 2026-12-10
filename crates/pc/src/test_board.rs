//! Composable direct-boot test board (`TestBoard`) implementing [`Chipset`].
//!
//! Combines guest [`Ram`], [`Clock`], COM1 [`Uart`] + [`SerialCapture`],
//! QEMU-compatible `isa-debug-exit` (`0xf4`), [`PciFabric`], fixed MMIO and
//! PIO peripherals, [`Line`] interrupt wiring, a typed violation sink, and a
//! bounded post-handoff virtual-time DMA audit.

use std::any::Any;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt;
use std::io::{self, Write};
use std::ops::Range;
use std::rc::Rc;

use femu_bus::{Clock, Device, DmaBus, DmaViolation, Hit, Line, Ram, Width};
use femu_pci::{DeviceViolation, EndpointViolation, PciDma, PciFabric, QuiesceIssue};

use crate::uart::Uart;
use crate::{Access, Chipset};

/// Shared in-memory UART sink so tests can inspect serial output live.
#[derive(Clone, Default)]
pub struct SerialCapture(Rc<RefCell<Vec<u8>>>);

impl SerialCapture {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.borrow()).into_owned()
    }

    pub fn bytes(&self) -> Vec<u8> {
        self.0.borrow().clone()
    }
}

impl Write for SerialCapture {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// QEMU-compatible `isa-debug-exit` sink on I/O port `0xf4`.
#[derive(Default)]
pub struct DebugExit {
    code: Option<u32>,
}

impl DebugExit {
    pub fn code(&self) -> Option<u32> {
        self.code
    }
}

impl Device for DebugExit {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        0
    }

    fn write(&mut self, _offset: u64, _width: Width, value: u64) {
        self.code = Some(value as u32);
    }
}

/// Fixed-range MMIO peripheral mounted on [`TestBoard`].
pub trait MmioPeripheral: Device + Any {
    fn label(&self) -> &'static str;

    fn tick(&mut self, _dma: &mut PciDma<'_>) {}

    fn next_event_ns(&self) -> Option<u64> {
        None
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        Vec::new()
    }

    fn arm_handoff(&mut self) {}

    fn check_quiesced(&mut self) -> Vec<String> {
        Vec::new()
    }
}

/// Fixed-range PIO peripheral mounted on [`TestBoard`].
pub trait IoPeripheral: Device + Any {
    fn label(&self) -> &'static str;

    fn tick(&mut self, _dma: &mut PciDma<'_>) {}

    fn next_event_ns(&self) -> Option<u64> {
        None
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        Vec::new()
    }

    fn arm_handoff(&mut self) {}

    fn check_quiesced(&mut self) -> Vec<String> {
        Vec::new()
    }
}

/// Typed violation collected from any subsystem on [`TestBoard`].
#[derive(Debug)]
pub enum BoardViolation {
    Pci(EndpointViolation),
    PeripheralDma {
        label: &'static str,
        violation: DmaViolation,
    },
    Peripheral {
        label: &'static str,
        detail: Box<dyn DeviceViolation>,
    },
}

impl fmt::Display for BoardViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Pci(v) => write!(f, "{v}"),
            Self::PeripheralDma { label, violation } => write!(f, "{label}: {violation}"),
            Self::Peripheral { label, detail } => write!(f, "{label}: {detail}"),
        }
    }
}

/// Typed quiesce issue from either a PCI endpoint or a fixed peripheral.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BoardQuiesceIssue {
    Pci(QuiesceIssue),
    Peripheral { label: &'static str, detail: String },
}

impl fmt::Display for BoardQuiesceIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Pci(i) => write!(f, "{i}"),
            Self::Peripheral { label, detail } => write!(f, "{label}: {detail}"),
        }
    }
}

/// Result of [`TestBoard::audit_post_handoff`].
#[derive(Debug, Default)]
pub struct PostHandoffReport {
    pub quiesce_issues: Vec<BoardQuiesceIssue>,
    pub violations: Vec<BoardViolation>,
    pub ticks_executed: usize,
    pub elapsed_ns: u64,
}

impl PostHandoffReport {
    pub fn is_clean(&self) -> bool {
        self.quiesce_issues.is_empty() && self.violations.is_empty()
    }
}

struct MmioEntry {
    range: Range<u64>,
    dev: Box<dyn MmioPeripheral>,
}

struct IoEntry {
    range: Range<u16>,
    dev: Box<dyn IoPeripheral>,
}

/// Composable x86 test [`Chipset`] for direct-boot firmware and driver validation.
pub struct TestBoard {
    pub ram: Ram,
    pub clock: Clock,
    pub uart: Uart,
    pub serial: SerialCapture,
    pub pci: PciFabric,
    debug_exit: DebugExit,
    mmio: Vec<MmioEntry>,
    pio: Vec<IoEntry>,
    irqs: BTreeMap<u8, Line>,
    dma: DmaBus,
    violations: Vec<BoardViolation>,
    handoff_armed: bool,
}

impl TestBoard {
    pub fn new(ram_bytes: usize, clock: Clock) -> Self {
        let serial = SerialCapture::new();
        let uart = Uart::new(Box::new(serial.clone()));
        Self {
            ram: Ram::new(ram_bytes),
            clock: clock.clone(),
            uart,
            serial,
            pci: PciFabric::with_clock(0, clock),
            debug_exit: DebugExit::default(),
            mmio: Vec::new(),
            pio: Vec::new(),
            irqs: BTreeMap::new(),
            dma: DmaBus::default(),
            violations: Vec::new(),
            handoff_armed: false,
        }
    }

    /// Exit code written to QEMU-compatible `isa-debug-exit` port `0xf4`, if any.
    pub fn debug_exit_code(&self) -> Option<u32> {
        self.debug_exit.code()
    }

    /// Registers a fixed MMIO peripheral range, rejecting overlaps with existing ranges.
    pub fn add_mmio(
        &mut self,
        range: Range<u64>,
        dev: Box<dyn MmioPeripheral>,
    ) -> Result<(), Range<u64>> {
        assert!(range.start < range.end, "MMIO range must be non-empty");
        if let Some(existing) = self
            .mmio
            .iter()
            .find(|e| e.range.start < range.end && range.start < e.range.end)
        {
            return Err(existing.range.clone());
        }
        self.mmio.push(MmioEntry { range, dev });
        Ok(())
    }

    /// Registers a fixed PIO peripheral range, rejecting overlaps with existing ranges.
    pub fn add_io(
        &mut self,
        range: Range<u16>,
        dev: Box<dyn IoPeripheral>,
    ) -> Result<(), Range<u16>> {
        assert!(range.start < range.end, "PIO range must be non-empty");
        if let Some(existing) = self
            .pio
            .iter()
            .find(|e| e.range.start < range.end && range.start < e.range.end)
        {
            return Err(existing.range.clone());
        }
        self.pio.push(IoEntry { range, dev });
        Ok(())
    }

    /// Returns (or creates) a shared [`Line`] for the given IRQ / GSI number.
    pub fn irq_line(&mut self, gsi: u8) -> Line {
        self.irqs.entry(gsi).or_default().clone()
    }

    /// Lists all IRQ / GSI numbers whose [`Line`] is currently asserted high.
    pub fn asserted_irqs(&self) -> Vec<u8> {
        self.irqs
            .iter()
            .filter_map(|(&gsi, line)| line.level().then_some(gsi))
            .collect()
    }

    /// Arms post-`ExitBootServices` handoff traps on PCI fabric and all fixed peripherals.
    pub fn arm_handoff(&mut self) {
        self.handoff_armed = true;
        self.dma.set_quiesced(true);
        self.pci.arm_handoff();
        for entry in &mut self.mmio {
            entry.dev.arm_handoff();
        }
        for entry in &mut self.pio {
            entry.dev.arm_handoff();
        }
    }

    /// Audits static post-handoff quiesce invariants across PCI and fixed peripherals.
    pub fn check_quiesced(&mut self) -> Vec<BoardQuiesceIssue> {
        let mut issues: Vec<BoardQuiesceIssue> = self
            .pci
            .check_quiesced()
            .into_iter()
            .map(BoardQuiesceIssue::Pci)
            .collect();
        for entry in &mut self.mmio {
            let label = entry.dev.label();
            for detail in entry.dev.check_quiesced() {
                issues.push(BoardQuiesceIssue::Peripheral { label, detail });
            }
        }
        for entry in &mut self.pio {
            let label = entry.dev.label();
            for detail in entry.dev.check_quiesced() {
                issues.push(BoardQuiesceIssue::Peripheral { label, detail });
            }
        }
        issues
    }

    /// Drains all typed violations recorded across PCI and fixed peripherals.
    pub fn take_violations(&mut self) -> Vec<BoardViolation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(
            self.pci
                .take_violations()
                .into_iter()
                .map(BoardViolation::Pci),
        );
        for entry in &mut self.mmio {
            let label = entry.dev.label();
            for detail in entry.dev.take_violations() {
                out.push(BoardViolation::Peripheral { label, detail });
            }
        }
        for entry in &mut self.pio {
            let label = entry.dev.label();
            for detail in entry.dev.take_violations() {
                out.push(BoardViolation::Peripheral { label, detail });
            }
        }
        out
    }

    /// Arms the post-handoff trap, checks static quiesce invariants, and advances
    /// virtual time through pending device deadlines within `window_ns` (bounded by
    /// `max_steps` ticks) to catch delayed DMA after `ExitBootServices`.
    pub fn audit_post_handoff(&mut self, window_ns: u64, max_steps: usize) -> PostHandoffReport {
        self.arm_handoff();
        let quiesce_issues = self.check_quiesced();

        let start_ns = self.clock.now();
        let deadline = start_ns.saturating_add(window_ns);
        let mut ticks_executed = 0usize;

        // Initial tick at t + 0.
        self.tick();
        ticks_executed += 1;

        while ticks_executed < max_steps {
            let now = self.clock.now();
            match self.next_event_ns() {
                Some(next) if next <= deadline => {
                    if next > now {
                        self.clock.advance(next - now);
                    } else if now < deadline {
                        // Avoid spinning at an unchanged timestamp.
                        self.clock.advance(1);
                    } else {
                        break;
                    }
                    self.tick();
                    ticks_executed += 1;
                }
                _ => {
                    if now < deadline {
                        self.clock.advance(deadline - now);
                        self.tick();
                        ticks_executed += 1;
                    }
                    break;
                }
            }
        }

        let violations = self.take_violations();
        let elapsed_ns = self.clock.now().saturating_sub(start_ns);
        PostHandoffReport {
            quiesce_issues,
            violations,
            ticks_executed,
            elapsed_ns,
        }
    }
}

impl Chipset for TestBoard {
    fn memory(&mut self, addr: u64, _access: Access) -> Option<Hit<'_>> {
        if addr < self.ram.len() as u64 {
            return Some(Hit::new(&mut self.ram, addr, "ram").quiet());
        }
        if let Some(hit) = self.pci.memory_hit(addr) {
            return Some(hit);
        }
        for entry in &mut self.mmio {
            if entry.range.contains(&addr) {
                let off = addr - entry.range.start;
                let label = entry.dev.label();
                return Some(Hit::new(entry.dev.as_mut(), off, label));
            }
        }
        None
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if port == 0xf4 {
            return Some(Hit::new(&mut self.debug_exit, 0, "debug_exit").quiet());
        }
        for entry in &mut self.pio {
            if entry.range.contains(&port) {
                let off = u64::from(port - entry.range.start);
                let label = entry.dev.label();
                return Some(Hit::new(entry.dev.as_mut(), off, label));
            }
        }
        if (0x3f8..0x400).contains(&port) {
            return Some(Hit::new(&mut self.uart, u64::from(port - 0x3f8), "uart").quiet());
        }
        self.pci.port_hit(port, width)
    }

    fn peek(&mut self, addr: u64, _access: Access, buf: &mut [u8]) -> usize {
        let Some(bytes) = self.ram.bytes() else {
            return 0;
        };
        let Ok(start) = usize::try_from(addr) else {
            return 0;
        };
        if start >= bytes.len() {
            return 0;
        }
        let len = (bytes.len() - start).min(buf.len());
        buf[..len].copy_from_slice(&bytes[start..start + len]);
        len
    }

    fn tick(&mut self) {
        self.pci.tick_all(&mut self.ram);
        for entry in &mut self.mmio {
            self.dma.set_quiesced(self.handoff_armed);
            let mut dma = PciDma::new(&mut self.ram, &mut self.dma, true);
            entry.dev.tick(&mut dma);
            let label = entry.dev.label();
            for violation in self.dma.take_violations() {
                self.violations
                    .push(BoardViolation::PeripheralDma { label, violation });
            }
        }
        for entry in &mut self.pio {
            self.dma.set_quiesced(self.handoff_armed);
            let mut dma = PciDma::new(&mut self.ram, &mut self.dma, true);
            entry.dev.tick(&mut dma);
            let label = entry.dev.label();
            for violation in self.dma.take_violations() {
                self.violations
                    .push(BoardViolation::PeripheralDma { label, violation });
            }
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        let pci_min = self.pci.next_event_ns();
        let mmio_min = self.mmio.iter().filter_map(|e| e.dev.next_event_ns()).min();
        let pio_min = self.pio.iter().filter_map(|e| e.dev.next_event_ns()).min();
        [pci_min, mmio_min, pio_min].into_iter().flatten().min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_pci::{
        Bdf, CMD_BUS_MASTER, CMD_MEM_ENABLE, Header, Identity, PciEndpoint, PcieFunction,
    };

    struct DelayedDmaEndpoint {
        pci: PcieFunction,
        clock: Clock,
        fire_at_ns: u64,
        fired: bool,
    }

    impl DelayedDmaEndpoint {
        fn new(clock: Clock, fire_at_ns: u64) -> Self {
            let mut pci = PcieFunction::new(Identity {
                vendor: 0x1234,
                device: 0x9999,
                class: 0x0c_03_30,
                ..Identity::default()
            });
            pci.header.command.set(CMD_MEM_ENABLE | CMD_BUS_MASTER);
            Self {
                pci,
                clock,
                fire_at_ns,
                fired: false,
            }
        }
    }

    impl PciEndpoint for DelayedDmaEndpoint {
        fn label(&self) -> &'static str {
            "delayed_dma"
        }
        fn config(&self) -> &Header {
            &self.pci.header
        }
        fn config_mut(&mut self) -> &mut dyn Device {
            &mut self.pci
        }
        fn tick(&mut self, dma: &mut PciDma<'_>) {
            if !self.fired && self.clock.now() >= self.fire_at_ns {
                self.fired = true;
                dma.write_u32("delayed_ring", 0x200, 4, 0xdead_beef);
            }
        }
        fn next_event_ns(&self) -> Option<u64> {
            (!self.fired).then_some(self.fire_at_ns)
        }
        fn as_any(&self) -> &dyn Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }
    }

    #[test]
    fn post_handoff_audit_advances_clock_and_catches_delayed_dma() {
        let clock = Clock::new();
        let mut board = TestBoard::new(4096, clock.clone());
        let bdf = Bdf::new(0, 4, 0);
        board
            .pci
            .insert_endpoint(bdf, Box::new(DelayedDmaEndpoint::new(clock, 5_000_000)));

        let report = board.audit_post_handoff(10_000_000, 16);
        assert!(!report.is_clean());
        assert_eq!(report.elapsed_ns, 10_000_000);
        assert!(report.ticks_executed >= 2);
        assert!(report.violations.iter().any(|v| matches!(
            v,
            BoardViolation::Pci(EndpointViolation::Dma {
                violation: DmaViolation::AccessAfterHandoff { .. },
                ..
            })
        )));
    }
}
