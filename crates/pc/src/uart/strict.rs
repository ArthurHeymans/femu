//! Strict 16550A / Synopsys DesignWare APB 8250 UART model with deterministic
//! virtual-time TX/RX FIFO dynamics, Linux `UART_BUG_*` quirks, and typed
//! violation tracking.

use std::any::Any;
use std::collections::VecDeque;
use std::fmt;
use std::io::Write;

use femu_bus::{Clock, Device, Line, Width};
use femu_pci::{DeviceViolation, PciDma};

pub use crate::test_board::SerialCapture;
use crate::test_board::{IoPeripheral, MmioPeripheral};

/// LSR bit 0: Data Ready.
pub const LSR_DR: u8 = 1 << 0;
/// LSR bit 1: Overrun Error (sticky until LSR read).
pub const LSR_OE: u8 = 1 << 1;
/// LSR bit 2: Parity Error (for byte at top of RX FIFO; read-to-clear on LSR read).
pub const LSR_PE: u8 = 1 << 2;
/// LSR bit 3: Framing Error (for byte at top of RX FIFO; read-to-clear on LSR read).
pub const LSR_FE: u8 = 1 << 3;
/// LSR bit 4: Break Interrupt (for byte at top of RX FIFO; read-to-clear on LSR read).
pub const LSR_BI: u8 = 1 << 4;
/// LSR bit 5: Transmitter Holding Register / TX FIFO Empty.
pub const LSR_THRE: u8 = 1 << 5;
/// LSR bit 6: Transmitter Empty (TX FIFO + Shift Register empty).
pub const LSR_TEMT: u8 = 1 << 6;
/// LSR bit 7: Error in Receiver FIFO (any queued byte has un-cleared PE/FE/BI).
pub const LSR_ERFIFO: u8 = 1 << 7;

const LCR_DLAB: u8 = 0x80;
const IER_ERBFI: u8 = 1 << 0;
const IER_ETBEI: u8 = 1 << 1;
const IER_ELSI: u8 = 1 << 2;

const IIR_NO_INT: u8 = 0x01;
const IIR_THRE: u8 = 0x02;
const IIR_RDI: u8 = 0x04;
const IIR_RLSI: u8 = 0x06;
const IIR_DW_BUSY: u8 = 0x07;

/// DesignWare APB UART Status Register (`USR`) index (offset `0x7c` at stride 4).
const DW_USR_REG_INDEX: u64 = 31;
const DW_USR_BUSY: u8 = 1 << 0;
const DW_USR_TFNF: u8 = 1 << 1;
const DW_USR_TFE: u8 = 1 << 2;
const DW_USR_RFNE: u8 = 1 << 3;
const DW_USR_RFF: u8 = 1 << 4;

/// 10 bits (8N1) at 115200 baud in nanoseconds (~86.8 µs).
pub const CHAR_TIME_115200_NS: u64 = 86_805;

/// Bus access geometry enforced by [`StrictUart`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UartBusKind {
    /// Legacy x86 8-bit I/O port 16550 (stride 1, 8-bit accesses).
    IoPort8,
    /// Memory-mapped 16550 with configurable register stride (e.g. 4 for AMD FCH).
    Mmio { stride: u64 },
}

impl UartBusKind {
    pub const fn stride(self) -> u64 {
        match self {
            Self::IoPort8 => 1,
            Self::Mmio { stride } => {
                if stride == 0 {
                    1
                } else {
                    stride
                }
            }
        }
    }

    pub const fn expected_width(self) -> Width {
        match self {
            Self::IoPort8 => Width::B1,
            Self::Mmio { stride } if stride >= 4 => Width::B4,
            Self::Mmio { stride: 2 } => Width::B2,
            Self::Mmio { .. } => Width::B1,
        }
    }
}

/// Real-world Linux `8250_port.c` / `8250_dw.c` hardware quirks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UartQuirks {
    /// Linux `UART_BUG_THRE`: enabling `IER.ETBEI` while TX is empty does not
    /// re-assert a THRE interrupt.
    pub bug_thre: bool,
    /// Linux `UART_BUG_TXEN`: IIR does not report THRE until after a byte has
    /// been transmitted.
    pub bug_txen: bool,
    /// Linux `UART_BUG_NOMSR`: Modem Status Register always reads 0.
    pub bug_nomsr: bool,
    /// Synopsys DesignWare APB UART (`8250_dw.c`) USR busy-LCR quirk:
    /// writing `LCR` while `USR.BUSY` is set is ignored and latches `IIR = 0x07`
    /// (Busy Detect) until `USR` (reg 31) is read.
    pub dw_busy_lcr: bool,
    /// Strict check for firmware handoff: if coreboot pre-configured this UART,
    /// writing `LCR` (setting DLAB or changing line format) or `DLL`/`DLM`
    /// records a [`UartViolation::ClobberedPreconfigured`] violation.
    pub forbid_clobber_preconfigured: bool,
}

/// Register state already configured by earlier firmware (e.g. coreboot).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PreconfiguredState {
    pub divisor: u16,
    pub lcr: u8,
    pub fcr: u8,
    pub mcr: u8,
    /// Bytes still draining out of the TX shift register / FIFO at handoff.
    pub in_flight_tx_bytes: usize,
}

/// Configuration for [`StrictUart`].
#[derive(Clone, Debug)]
pub struct StrictUartConfig {
    pub bus: UartBusKind,
    /// TX FIFO depth when FIFOs are enabled (16 for 16550A).
    pub tx_fifo_depth: usize,
    /// RX FIFO depth when FIFOs are enabled (16 for 16550A).
    pub rx_fifo_depth: usize,
    /// Nanoseconds to shift one character on the wire.
    pub char_time_ns: u64,
    /// Optional state pre-configured by coreboot before payload entry.
    pub preconfigured: Option<PreconfiguredState>,
    /// Hardware / Linux `UART_BUG_*` quirks to emulate.
    pub quirks: UartQuirks,
    /// UART input clock frequency in Hz.
    pub input_hertz: u32,
}

impl StrictUartConfig {
    /// Standard x86 COM1 16550A I/O UART (`0x3f8`, 16-byte FIFOs, 115200 baud).
    pub fn com1_16550a() -> Self {
        Self {
            bus: UartBusKind::IoPort8,
            tx_fifo_depth: 16,
            rx_fifo_depth: 16,
            char_time_ns: CHAR_TIME_115200_NS,
            preconfigured: None,
            quirks: UartQuirks::default(),
            input_hertz: 1_843_200,
        }
    }

    /// AMD FCH MMIO DesignWare 8250 UART (32-bit stride, 48 MHz clock, pre-configured
    /// by coreboot for 115200 8N1 with divisor 26 and DW busy-LCR protection).
    pub fn amd_fch_dw8250() -> Self {
        Self {
            bus: UartBusKind::Mmio { stride: 4 },
            tx_fifo_depth: 16,
            rx_fifo_depth: 16,
            char_time_ns: CHAR_TIME_115200_NS,
            preconfigured: Some(PreconfiguredState {
                divisor: 26, // 48_000_000 / (16 * 115_200)
                lcr: 0x03,   // 8N1
                fcr: 0xc7,   // FIFO enable + clear + 14-byte trigger
                mcr: 0x0b,   // DTR | RTS | OUT2
                in_flight_tx_bytes: 2,
            }),
            quirks: UartQuirks {
                dw_busy_lcr: true,
                forbid_clobber_preconfigured: true,
                ..UartQuirks::default()
            },
            input_hertz: 48_000_000,
        }
    }
}

/// Protocol or hardware-contract violation recorded by [`StrictUart`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum UartViolation {
    InvalidAccessWidth {
        offset: u64,
        expected: Width,
        actual: Width,
    },
    UnalignedAccess {
        offset: u64,
        stride: u64,
    },
    TxFifoOverflow {
        byte: u8,
        fifo_depth: usize,
    },
    ClobberedPreconfigured {
        reg: &'static str,
        old: u8,
        new: u8,
    },
    DwBusyLcrWrite {
        lcr: u8,
    },
    ZeroDivisorConfigured,
}

impl fmt::Display for UartViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidAccessWidth {
                offset,
                expected,
                actual,
            } => write!(
                f,
                "invalid access width at offset {offset:#x}: expected {expected:?}, got {actual:?}"
            ),
            Self::UnalignedAccess { offset, stride } => {
                write!(
                    f,
                    "unaligned access at offset {offset:#x} (stride {stride})"
                )
            }
            Self::TxFifoOverflow { byte, fifo_depth } => {
                write!(
                    f,
                    "TX FIFO overflow writing {byte:#04x} (depth {fifo_depth})"
                )
            }
            Self::ClobberedPreconfigured { reg, old, new } => write!(
                f,
                "clobbered coreboot-configured {reg}: was {old:#04x}, wrote {new:#04x}"
            ),
            Self::DwBusyLcrWrite { lcr } => write!(
                f,
                "DesignWare LCR write ({lcr:#04x}) while USR.BUSY was set"
            ),
            Self::ZeroDivisorConfigured => {
                write!(f, "configured zero baud rate divisor (DLL=DLM=0)")
            }
        }
    }
}

impl DeviceViolation for UartViolation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// Scheduled virtual-time RX event.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RxEvent {
    /// Normal received byte.
    Byte(u8),
    /// Corrupted byte with `LSR_FE`, `LSR_PE`, and/or `LSR_BI` flags set.
    ErrorByte { byte: u8, lsr_errors: u8 },
    /// Immediate burst of bytes (overflows RX FIFO if larger than depth, setting `LSR_OE`).
    Burst(Vec<u8>),
}

/// Runtime telemetry counters exposed by [`StrictUart`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UartStats {
    pub tx_bytes: u64,
    pub tx_backpressure_polls: u64,
    pub rx_bytes_delivered: u64,
    pub rx_overruns: u64,
    pub rx_error_bytes_injected: u64,
    pub rx_error_bytes_popped: u64,
    pub lcr_writes: u64,
    pub divisor_writes: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FifoMode {
    Disabled,
    Enabled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TxByte {
    /// Pre-configured in-flight byte draining at handoff (silent on wire sink).
    PreconfiguredDrain,
    /// Real byte written to THR by the guest.
    Guest(u8),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TxShifter {
    Idle,
    Shifting { byte: TxByte, finishes_at_ns: u64 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TxHistory {
    Unused,
    Transmitted,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ThreEnableHistory {
    Never,
    EnabledOnce,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxOverrun {
    Clear,
    Latched,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum InterruptLatch {
    Clear,
    Pending,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxQuality {
    Clean,
    /// Byte arrived with `PE`/`FE`/`BI`; `pending_lsr` is cleared on `LSR` read
    /// while the entry still records that it was corrupted for telemetry.
    Corrupted {
        pending_lsr: u8,
    },
}

#[derive(Clone, Copy, Debug)]
struct RxEntry {
    byte: u8,
    quality: RxQuality,
}

impl RxEntry {
    fn clean(byte: u8) -> Self {
        Self {
            byte,
            quality: RxQuality::Clean,
        }
    }

    fn corrupted(byte: u8, lsr_errors: u8) -> Self {
        let pending_lsr = lsr_errors & (LSR_PE | LSR_FE | LSR_BI);
        let quality = if pending_lsr != 0 {
            RxQuality::Corrupted { pending_lsr }
        } else {
            RxQuality::Clean
        };
        Self { byte, quality }
    }

    fn pending_lsr_errors(&self) -> u8 {
        match self.quality {
            RxQuality::Clean => 0,
            RxQuality::Corrupted { pending_lsr } => pending_lsr,
        }
    }

    fn take_lsr_errors(&mut self) -> u8 {
        match &mut self.quality {
            RxQuality::Clean => 0,
            RxQuality::Corrupted { pending_lsr } => std::mem::take(pending_lsr),
        }
    }

    fn was_corrupted(&self) -> bool {
        matches!(self.quality, RxQuality::Corrupted { .. })
    }
}

/// Strict, virtual-time 16550A / DesignWare 8250 UART model.
pub struct StrictUart {
    config: StrictUartConfig,
    clock: Clock,
    output: Box<dyn Write>,
    interrupt: Line,

    // Registers
    ier: u8,
    lcr: u8,
    mcr: u8,
    scr: u8,
    dll: u8,
    dlm: u8,
    fcr: u8,
    fifo_mode: FifoMode,

    // TX state: shift register + FIFO
    tx_shifter: TxShifter,
    tx_fifo: VecDeque<TxByte>,
    tx_history: TxHistory,
    thre_enable_history: ThreEnableHistory,

    // RX state: FIFO + sticky OE + timed script
    rx_fifo: VecDeque<RxEntry>,
    rx_overrun: RxOverrun,
    rx_script: VecDeque<(u64, RxEvent)>,
    rx_busy_until_ns: Option<u64>,

    // Interrupt latches
    thre_latch: InterruptLatch,
    dw_busy_latch: InterruptLatch,

    // Telemetry and violations
    stats: UartStats,
    violations: Vec<UartViolation>,
}

impl StrictUart {
    pub fn new(config: StrictUartConfig, clock: Clock, output: Box<dyn Write>) -> Self {
        let mut uart = Self {
            config,
            clock,
            output,
            interrupt: Line::new(),
            ier: 0,
            lcr: 0,
            mcr: 0,
            scr: 0,
            dll: 1,
            dlm: 0,
            fcr: 0,
            fifo_mode: FifoMode::Disabled,
            tx_shifter: TxShifter::Idle,
            tx_fifo: VecDeque::new(),
            tx_history: TxHistory::Unused,
            thre_enable_history: ThreEnableHistory::Never,
            rx_fifo: VecDeque::new(),
            rx_overrun: RxOverrun::Clear,
            rx_script: VecDeque::new(),
            rx_busy_until_ns: None,
            thre_latch: InterruptLatch::Clear,
            dw_busy_latch: InterruptLatch::Clear,
            stats: UartStats::default(),
            violations: Vec::new(),
        };
        if let Some(pre) = uart.config.preconfigured {
            uart.lcr = pre.lcr;
            uart.dll = (pre.divisor & 0xff) as u8;
            uart.dlm = (pre.divisor >> 8) as u8;
            uart.fcr = pre.fcr;
            uart.fifo_mode = if pre.fcr & 0x01 != 0 {
                FifoMode::Enabled
            } else {
                FifoMode::Disabled
            };
            uart.mcr = pre.mcr & 0x1f;
            if pre.in_flight_tx_bytes > 0 {
                let now = uart.clock.now();
                let char_ns = uart.config.char_time_ns.max(1);
                uart.tx_shifter = TxShifter::Shifting {
                    byte: TxByte::PreconfiguredDrain,
                    finishes_at_ns: now.saturating_add(char_ns),
                };
                for _ in 1..pre.in_flight_tx_bytes {
                    uart.tx_fifo.push_back(TxByte::PreconfiguredDrain);
                }
            }
        }
        uart
    }

    pub fn with_interrupt(mut self, interrupt: Line) -> Self {
        self.interrupt = interrupt;
        self
    }

    pub fn stats(&self) -> UartStats {
        self.stats
    }

    pub fn divisor(&self) -> u16 {
        u16::from(self.dll) | (u16::from(self.dlm) << 8)
    }

    pub fn lcr(&self) -> u8 {
        self.lcr
    }

    pub fn take_violations(&mut self) -> Vec<UartViolation> {
        std::mem::take(&mut self.violations)
    }

    pub fn violations(&self) -> &[UartViolation] {
        &self.violations
    }

    /// Schedules an [`RxEvent`] at absolute virtual timestamp `at_ns`.
    pub fn schedule_rx(&mut self, at_ns: u64, event: RxEvent) {
        let pos = self
            .rx_script
            .iter()
            .position(|(t, _)| *t > at_ns)
            .unwrap_or(self.rx_script.len());
        self.rx_script.insert(pos, (at_ns, event));
    }

    /// Schedules a single RX byte at absolute virtual timestamp `at_ns`.
    pub fn schedule_rx_byte(&mut self, at_ns: u64, byte: u8) {
        self.schedule_rx(at_ns, RxEvent::Byte(byte));
    }

    /// Schedules a sequence of RX bytes starting at `start_ns` spaced by `spacing_ns`.
    pub fn schedule_rx_bytes_spaced(&mut self, start_ns: u64, spacing_ns: u64, bytes: &[u8]) {
        for (i, &b) in bytes.iter().enumerate() {
            let at = start_ns.saturating_add((i as u64).saturating_mul(spacing_ns));
            self.schedule_rx_byte(at, b);
        }
    }

    /// Schedules a corrupted RX byte with `LSR_FE` / `LSR_PE` / `LSR_BI`.
    pub fn schedule_rx_error(&mut self, at_ns: u64, byte: u8, lsr_errors: u8) {
        self.schedule_rx(at_ns, RxEvent::ErrorByte { byte, lsr_errors });
    }

    /// Marks RX as actively receiving on the wire until `until_ns` (distinct from TX).
    pub fn set_rx_busy_until(&mut self, until_ns: u64) {
        self.rx_busy_until_ns = Some(until_ns);
    }

    /// Advances TX draining and delivers any scheduled RX events due by `clock.now()`.
    pub fn tick(&mut self) {
        self.drain_tx();
        self.deliver_rx();
    }

    /// Earliest virtual timestamp at which a TX shift finishes or an RX event arrives.
    pub fn next_event_ns(&self) -> Option<u64> {
        let now = self.clock.now();
        let tx = match self.tx_shifter {
            TxShifter::Idle => None,
            TxShifter::Shifting { finishes_at_ns, .. } => Some(finishes_at_ns),
        };
        let rx = self.rx_script.front().map(|(at, _)| *at);
        let rx_busy = self.rx_busy_until_ns.filter(|&until| until > now);
        [tx, rx, rx_busy].into_iter().flatten().min()
    }

    fn effective_tx_depth(&self) -> usize {
        match self.fifo_mode {
            FifoMode::Enabled => self.config.tx_fifo_depth.max(1),
            FifoMode::Disabled => 1,
        }
    }

    fn effective_rx_depth(&self) -> usize {
        match self.fifo_mode {
            FifoMode::Enabled => self.config.rx_fifo_depth.max(1),
            FifoMode::Disabled => 1,
        }
    }

    fn rx_trigger_level(&self) -> usize {
        if self.fifo_mode == FifoMode::Disabled {
            return 1;
        }
        let trigger = match (self.fcr >> 6) & 0x03 {
            0 => 1,
            1 => 4,
            2 => 8,
            _ => 14,
        };
        trigger.min(self.effective_rx_depth())
    }

    fn is_tx_busy(&self) -> bool {
        !matches!(self.tx_shifter, TxShifter::Idle) || !self.tx_fifo.is_empty()
    }

    fn is_rx_busy(&self) -> bool {
        let now = self.clock.now();
        if self.rx_busy_until_ns.is_some_and(|until| now < until) {
            return true;
        }
        let char_ns = self.config.char_time_ns.max(1);
        self.rx_script
            .front()
            .is_some_and(|(at, _)| now < *at && now >= at.saturating_sub(char_ns))
    }

    fn is_busy(&self) -> bool {
        self.is_tx_busy() || self.is_rx_busy()
    }

    fn drain_tx(&mut self) {
        let now = self.clock.now();
        let char_ns = self.config.char_time_ns.max(1);
        while let TxShifter::Shifting {
            byte,
            finishes_at_ns,
        } = self.tx_shifter
        {
            if now < finishes_at_ns {
                break;
            }
            if let TxByte::Guest(b) = byte {
                self.tx_history = TxHistory::Transmitted;
                let _ = self.output.write_all(&[b]);
                if b == b'\n' {
                    let _ = self.output.flush();
                }
            }
            if let Some(next_byte) = self.tx_fifo.pop_front() {
                self.tx_shifter = TxShifter::Shifting {
                    byte: next_byte,
                    finishes_at_ns: finishes_at_ns.saturating_add(char_ns),
                };
                if self.tx_fifo.is_empty() {
                    self.raise_thre_if_enabled();
                }
            } else {
                self.tx_shifter = TxShifter::Idle;
                self.raise_thre_if_enabled();
            }
        }
    }

    fn deliver_rx(&mut self) {
        let now = self.clock.now();
        if self.rx_busy_until_ns.is_some_and(|until| now >= until) {
            self.rx_busy_until_ns = None;
        }
        while let Some((at, _)) = self.rx_script.front() {
            if *at > now {
                break;
            }
            let (_, event) = self.rx_script.pop_front().unwrap();
            match event {
                RxEvent::Byte(byte) => self.push_rx_entry(RxEntry::clean(byte)),
                RxEvent::ErrorByte { byte, lsr_errors } => {
                    self.stats.rx_error_bytes_injected += 1;
                    self.push_rx_entry(RxEntry::corrupted(byte, lsr_errors));
                }
                RxEvent::Burst(bytes) => {
                    for byte in bytes {
                        self.push_rx_entry(RxEntry::clean(byte));
                    }
                }
            }
        }
    }

    fn push_rx_entry(&mut self, entry: RxEntry) {
        let has_err = entry.pending_lsr_errors() != 0;
        if self.rx_fifo.len() >= self.effective_rx_depth() {
            self.rx_overrun = RxOverrun::Latched;
            self.stats.rx_overruns += 1;
            if self.fifo_mode == FifoMode::Disabled {
                // Non-FIFO 16550 overwrites the unread RBR on overrun.
                self.rx_fifo.clear();
                self.rx_fifo.push_back(entry);
                self.stats.rx_bytes_delivered += 1;
                if self.ier & (IER_ERBFI | IER_ELSI) != 0 {
                    self.interrupt.pulse();
                }
            } else if self.ier & IER_ELSI != 0 {
                self.interrupt.pulse();
            }
            return;
        }
        self.rx_fifo.push_back(entry);
        self.stats.rx_bytes_delivered += 1;
        if (self.ier & IER_ERBFI != 0 && self.rx_fifo.len() >= self.rx_trigger_level())
            || (has_err && self.ier & IER_ELSI != 0)
        {
            self.interrupt.pulse();
        }
    }

    fn raise_thre_if_enabled(&mut self) {
        if self.ier & IER_ETBEI == 0 {
            return;
        }
        if self.config.quirks.bug_txen && self.tx_history == TxHistory::Unused {
            return;
        }
        self.thre_latch = InterruptLatch::Pending;
        self.interrupt.pulse();
    }

    fn validate_access(&mut self, offset: u64, width: Width) -> Option<u64> {
        let stride = self.config.bus.stride();
        let expected = self.config.bus.expected_width();
        if width != expected {
            self.violations.push(UartViolation::InvalidAccessWidth {
                offset,
                expected,
                actual: width,
            });
        }
        if !offset.is_multiple_of(stride) {
            self.violations
                .push(UartViolation::UnalignedAccess { offset, stride });
            return None;
        }
        Some(offset / stride)
    }

    fn read_lsr(&mut self) -> u8 {
        self.drain_tx();
        self.deliver_rx();

        let mut lsr = 0u8;
        let any_fifo_err = self.fifo_mode == FifoMode::Enabled
            && self.rx_fifo.iter().any(|e| e.pending_lsr_errors() != 0);
        if any_fifo_err {
            lsr |= LSR_ERFIFO;
        }
        if let Some(front) = self.rx_fifo.front_mut() {
            // 16550A LSR PE/FE/BI bits are read-to-clear on LSR reads.
            lsr |= LSR_DR | front.take_lsr_errors();
        }
        if self.rx_overrun == RxOverrun::Latched {
            lsr |= LSR_OE;
            self.rx_overrun = RxOverrun::Clear;
        }
        if self.tx_fifo.is_empty() {
            lsr |= LSR_THRE;
            if self.tx_shifter == TxShifter::Idle {
                lsr |= LSR_TEMT;
            }
        } else {
            self.stats.tx_backpressure_polls += 1;
        }
        lsr
    }

    fn read_iir(&mut self) -> u8 {
        self.drain_tx();
        self.deliver_rx();

        let fifo_bits = match self.fifo_mode {
            FifoMode::Enabled => 0xc0,
            FifoMode::Disabled => 0x00,
        };
        if self.dw_busy_latch == InterruptLatch::Pending {
            return fifo_bits | IIR_DW_BUSY;
        }
        if self.ier & IER_ELSI != 0
            && (self.rx_overrun == RxOverrun::Latched
                || self
                    .rx_fifo
                    .front()
                    .is_some_and(|e| e.pending_lsr_errors() != 0))
        {
            return fifo_bits | IIR_RLSI;
        }
        if self.ier & IER_ERBFI != 0 && self.rx_fifo.len() >= self.rx_trigger_level() {
            return fifo_bits | IIR_RDI;
        }
        if self.thre_latch == InterruptLatch::Pending {
            self.thre_latch = InterruptLatch::Clear;
            return fifo_bits | IIR_THRE;
        }
        fifo_bits | IIR_NO_INT
    }

    fn read_usr(&mut self) -> u8 {
        self.drain_tx();
        self.deliver_rx();
        self.dw_busy_latch = InterruptLatch::Clear;
        let mut usr = 0u8;
        if self.is_busy() {
            usr |= DW_USR_BUSY;
        }
        if self.tx_fifo.len() < self.effective_tx_depth() {
            usr |= DW_USR_TFNF;
        }
        if self.tx_fifo.is_empty() {
            usr |= DW_USR_TFE;
        }
        if !self.rx_fifo.is_empty() {
            usr |= DW_USR_RFNE;
        }
        if self.rx_fifo.len() >= self.effective_rx_depth() {
            usr |= DW_USR_RFF;
        }
        usr
    }

    fn write_thr(&mut self, byte: u8) {
        self.drain_tx();
        self.stats.tx_bytes += 1;
        self.thre_latch = InterruptLatch::Clear;

        // Loopback mode (MCR bit 4): route directly into RX FIFO.
        if self.mcr & 0x10 != 0 {
            self.tx_history = TxHistory::Transmitted;
            self.push_rx_entry(RxEntry::clean(byte));
            self.raise_thre_if_enabled();
            return;
        }

        let char_ns = self.config.char_time_ns.max(1);
        if self.tx_shifter == TxShifter::Idle && self.tx_fifo.is_empty() {
            // Shift register is idle: byte enters TSR immediately, THR/FIFO stays empty.
            self.tx_shifter = TxShifter::Shifting {
                byte: TxByte::Guest(byte),
                finishes_at_ns: self.clock.now().saturating_add(char_ns),
            };
            self.raise_thre_if_enabled();
        } else if self.tx_fifo.len() < self.effective_tx_depth() {
            self.tx_fifo.push_back(TxByte::Guest(byte));
        } else {
            self.violations.push(UartViolation::TxFifoOverflow {
                byte,
                fifo_depth: self.effective_tx_depth(),
            });
        }
    }

    fn write_lcr(&mut self, value: u8) {
        self.drain_tx();
        self.deliver_rx();
        self.stats.lcr_writes += 1;
        if self.config.quirks.dw_busy_lcr && self.is_busy() {
            self.dw_busy_latch = InterruptLatch::Pending;
            self.violations
                .push(UartViolation::DwBusyLcrWrite { lcr: value });
            return;
        }
        if self.config.quirks.forbid_clobber_preconfigured
            && let Some(pre) = self.config.preconfigured
            && (value & LCR_DLAB != 0 || value != pre.lcr)
        {
            self.violations.push(UartViolation::ClobberedPreconfigured {
                reg: "LCR",
                old: pre.lcr,
                new: value,
            });
        }
        let was_dlab = self.lcr & LCR_DLAB != 0;
        self.lcr = value;
        if was_dlab && (value & LCR_DLAB == 0) && self.divisor() == 0 {
            self.violations.push(UartViolation::ZeroDivisorConfigured);
        }
    }
}

impl Device for StrictUart {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let Some(reg) = self.validate_access(offset, width) else {
            return 0;
        };
        let val = match reg {
            0 => {
                if self.lcr & LCR_DLAB != 0 {
                    self.dll
                } else {
                    self.deliver_rx();
                    if let Some(entry) = self.rx_fifo.pop_front() {
                        if entry.was_corrupted() {
                            self.stats.rx_error_bytes_popped += 1;
                        }
                        entry.byte
                    } else {
                        0
                    }
                }
            }
            1 => {
                if self.lcr & LCR_DLAB != 0 {
                    self.dlm
                } else {
                    self.ier
                }
            }
            2 => self.read_iir(),
            3 => self.lcr,
            4 => self.mcr,
            5 => self.read_lsr(),
            6 => {
                if self.config.quirks.bug_nomsr {
                    0
                } else if self.mcr & 0x10 != 0 {
                    // Loopback MSR reflects MCR[3:0] in MSR[7:4].
                    ((self.mcr & 0x01) << 5)
                        | ((self.mcr & 0x02) << 3)
                        | ((self.mcr & 0x04) << 4)
                        | ((self.mcr & 0x08) << 4)
                } else {
                    0xb0 // DCD | DSR | CTS
                }
            }
            7 => self.scr,
            DW_USR_REG_INDEX if matches!(self.config.bus, UartBusKind::Mmio { .. }) => {
                self.read_usr()
            }
            _ => 0,
        };
        u64::from(val)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let Some(reg) = self.validate_access(offset, width) else {
            return;
        };
        let byte = value as u8;
        match reg {
            0 => {
                if self.lcr & LCR_DLAB != 0 {
                    self.stats.divisor_writes += 1;
                    if self.config.quirks.forbid_clobber_preconfigured
                        && let Some(pre) = self.config.preconfigured
                        && byte != (pre.divisor & 0xff) as u8
                    {
                        self.violations.push(UartViolation::ClobberedPreconfigured {
                            reg: "DLL",
                            old: (pre.divisor & 0xff) as u8,
                            new: byte,
                        });
                    }
                    self.dll = byte;
                } else {
                    self.write_thr(byte);
                }
            }
            1 => {
                if self.lcr & LCR_DLAB != 0 {
                    self.stats.divisor_writes += 1;
                    if self.config.quirks.forbid_clobber_preconfigured
                        && let Some(pre) = self.config.preconfigured
                        && byte != (pre.divisor >> 8) as u8
                    {
                        self.violations.push(UartViolation::ClobberedPreconfigured {
                            reg: "DLM",
                            old: (pre.divisor >> 8) as u8,
                            new: byte,
                        });
                    }
                    self.dlm = byte;
                } else {
                    self.drain_tx();
                    self.ier = byte & 0x0f;
                    if self.ier & IER_ETBEI != 0 {
                        let allow_thre = !self.config.quirks.bug_thre
                            || self.thre_enable_history == ThreEnableHistory::Never;
                        self.thre_enable_history = ThreEnableHistory::EnabledOnce;
                        if allow_thre && self.tx_fifo.is_empty() {
                            self.raise_thre_if_enabled();
                        }
                    } else {
                        self.thre_latch = InterruptLatch::Clear;
                    }
                }
            }
            2 => {
                let prev_mode = self.fifo_mode;
                self.fcr = byte;
                self.fifo_mode = if byte & 0x01 != 0 {
                    FifoMode::Enabled
                } else {
                    FifoMode::Disabled
                };
                if prev_mode != self.fifo_mode {
                    self.rx_fifo.clear();
                    self.rx_overrun = RxOverrun::Clear;
                    self.tx_fifo.clear();
                }
                if byte & 0x02 != 0 {
                    self.rx_fifo.clear();
                    self.rx_overrun = RxOverrun::Clear;
                }
                if byte & 0x04 != 0 {
                    self.tx_fifo.clear();
                }
            }
            3 => self.write_lcr(byte),
            4 => self.mcr = byte & 0x1f,
            7 => self.scr = byte,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("strict_uart[{offset:#x}]"))
    }
}

impl IoPeripheral for StrictUart {
    fn label(&self) -> &'static str {
        "strict_uart"
    }

    fn tick(&mut self, _dma: &mut PciDma<'_>) {
        StrictUart::tick(self);
    }

    fn next_event_ns(&self) -> Option<u64> {
        StrictUart::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        self.take_violations()
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}

impl MmioPeripheral for StrictUart {
    fn label(&self) -> &'static str {
        "strict_uart"
    }

    fn tick(&mut self, _dma: &mut PciDma<'_>) {
        StrictUart::tick(self);
    }

    fn next_event_ns(&self) -> Option<u64> {
        StrictUart::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        self.take_violations()
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}

/// Absent/floating bus UART: reads return all-ones (`0xFF` / `0xFFFF_FFFF`),
/// writes are silently dropped.
#[derive(Default)]
pub struct FloatingUart {
    pub reads: u64,
    pub writes: u64,
}

impl Device for FloatingUart {
    fn read(&mut self, _offset: u64, width: Width) -> u64 {
        self.reads += 1;
        width.mask()
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {
        self.writes += 1;
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("floating_uart[{offset:#x}]"))
    }
}

impl IoPeripheral for FloatingUart {
    fn label(&self) -> &'static str {
        "floating_uart"
    }
}

impl MmioPeripheral for FloatingUart {
    fn label(&self) -> &'static str {
        "floating_uart"
    }
}
