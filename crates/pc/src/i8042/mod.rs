//! The 8042 keyboard controller at ports 60h (data) and 64h (status/command),
//! with PS/2 keyboard, standard/IntelliMouse AUX mice, and Synaptics absolute
//! touchpad + TrackPoint pass-through emulation.

pub mod aux;
pub mod scancode;

use std::any::Any;
use std::collections::VecDeque;
use std::fmt;

use femu_bus::{Clock, Device, Line, Width};
use femu_pci::{DeviceViolation, PciDma};

pub use aux::{AuxDevice, AuxDeviceKind, AuxFaults, SynapticsConfig};
pub use scancode::{ScancodeTranslator, set2};

use crate::test_board::IoPeripheral;

/// Status register bits (port 64h read).
const OBF: u8 = 1 << 0;
const IBF: u8 = 1 << 1;
const SYS: u8 = 1 << 2;
/// Keyboard not inhibited (keylock unlocked).
const INH: u8 = 1 << 4;
const AUX_OBF: u8 = 1 << 5;

/// Controller command byte bits (`0x20` read / `0x60` write).
const CMD_KB_INT: u8 = 1 << 0;
const CMD_AUX_INT: u8 = 1 << 1;
const CMD_KB_DISABLE: u8 = 1 << 4;
const CMD_AUX_DISABLE: u8 = 1 << 5;
const CMD_TRANSLATION: u8 = 1 << 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum OutputSource {
    Controller,
    Keyboard,
    Aux,
}

#[derive(Clone, Copy, Debug)]
struct OutputEntry {
    source: OutputSource,
    byte: u8,
}

#[derive(Clone, Copy, Debug)]
struct TimedEntry {
    deliver_at_ns: u64,
    source: OutputSource,
    byte: u8,
}

/// Strict i8042 protocol violations recorded when [`I8042Config::strict_violations`] is set.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum I8042Violation {
    /// Software wrote port `0x60` or `0x64` while status bit 1 (`IBF`) was still set.
    WriteWhileIbfFull { port: u16, value: u8 },
    /// Software read port `0x60` while status bit 0 (`OBF`) was clear.
    ReadWhileObfEmpty,
    /// Software issued an untagged controller command (`0x20`, `0xA9`, `0xAA`, `0xAB`)
    /// while keyboard or AUX clock was not inhibited.
    UntaggedCmdWhilePortEnabled { command: u8, config_byte: u8 },
}

impl fmt::Display for I8042Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::WriteWhileIbfFull { port, value } => {
                write!(f, "write {value:#04x} to port {port:#04x} while IBF=1")
            }
            Self::ReadWhileObfEmpty => write!(f, "read from port 0x60 while OBF=0"),
            Self::UntaggedCmdWhilePortEnabled {
                command,
                config_byte,
            } => write!(
                f,
                "untagged controller command {command:#04x} issued with config={config_byte:#04x}"
            ),
        }
    }
}

impl DeviceViolation for I8042Violation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// Configuration and Linux/hardware quirk knobs for [`I8042`].
#[derive(Clone, Debug)]
pub struct I8042Config {
    /// Simulated time (ns) that `IBF` stays set after a write to port `0x60`/`0x64`.
    pub ibf_drain_ns: u64,
    /// Result byte returned by controller self-test (`0xAA`). Default `0x55`.
    pub self_test_result: u8,
    /// Real i8042 controllers reset the configuration byte to `0` on `0xAA`.
    pub self_test_resets_config: bool,
    /// Result byte returned by keyboard port test (`0xAB`). Default `0x00`.
    pub kbd_port_test_result: u8,
    /// Result byte returned by AUX port test (`0xA9`). `None` simulates timeout;
    /// `Some(0x01)` clock stuck low; `Some(0x02)` clock stuck high.
    pub aux_port_test_result: Option<u8>,
    /// Delay (ns) from keyboard `0xFF` RESET to BAT result byte (`None` = BAT never arrives).
    pub bat_delay_ns: Option<u64>,
    /// Keyboard BAT result byte (default `0xAA`; `0xFC` = BAT failure).
    pub bat_result: u8,
    /// Number of `0xFE` (RESEND) responses before accepting keyboard `0xFF` (RESET).
    pub kbd_resend_reset: u32,
    /// Number of `0xFE` (RESEND) responses before accepting keyboard `0xF0` (SCAN_SET).
    pub kbd_resend_scan_set: u32,
    /// Number of `0xFE` (RESEND) responses before accepting keyboard `0xF4` (ENABLE).
    pub kbd_resend_enable: u32,
    /// Number of `0xFE` (RESEND) responses before accepting keyboard `0xED` (SET_LEDS).
    pub kbd_resend_led: u32,
    /// ChromeEC (Peppy) quirk: inhibiting the keyboard clock (`0xAD`) clears internal
    /// keystroke scanning so `0xAE` alone does not restore keystrokes until `0xF4` is sent.
    pub chromeec_inhibit_clears_scanning: bool,
    /// Spurious bytes pre-loaded in the output buffer at cold boot: `(is_aux, byte)`.
    pub spurious_init_bytes: Vec<(bool, u8)>,
    /// Extra AUX bytes leaked when AUX is first enabled or during init.
    pub aux_leak_bytes_on_enable: Vec<u8>,
    /// Attached PS/2 AUX pointing device.
    pub aux_device: AuxDeviceKind,
    /// Fault injection for the AUX device.
    pub aux_faults: AuxFaults,
    /// Enable strict protocol violation recording.
    pub strict_violations: bool,
}

impl Default for I8042Config {
    fn default() -> Self {
        Self {
            ibf_drain_ns: 0,
            self_test_result: 0x55,
            self_test_resets_config: false,
            kbd_port_test_result: 0x00,
            aux_port_test_result: Some(0x00),
            bat_delay_ns: Some(0),
            bat_result: 0xaa,
            kbd_resend_reset: 0,
            kbd_resend_scan_set: 0,
            kbd_resend_enable: 0,
            kbd_resend_led: 0,
            chromeec_inhibit_clears_scanning: false,
            spurious_init_bytes: Vec::new(),
            aux_leak_bytes_on_enable: Vec::new(),
            aux_device: AuxDeviceKind::None,
            aux_faults: AuxFaults::default(),
            strict_violations: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PendingKbdArg {
    ScanSet,
    SetLeds,
    SetTypematic,
}

struct KbdState {
    scanning_enabled: bool,
    scancode_set: u8,
    led_state: u8,
    pending_arg: Option<PendingKbdArg>,
    resend_reset_left: u32,
    resend_scan_set_left: u32,
    resend_enable_left: u32,
    resend_led_left: u32,
    resets_received: u64,
    resends_sent: u64,
}

impl KbdState {
    fn from_config(cfg: &I8042Config) -> Self {
        Self {
            scanning_enabled: true,
            scancode_set: 2,
            led_state: 0,
            pending_arg: None,
            resend_reset_left: cfg.kbd_resend_reset,
            resend_scan_set_left: cfg.kbd_resend_scan_set,
            resend_enable_left: cfg.kbd_resend_enable,
            resend_led_left: cfg.kbd_resend_led,
            resets_received: 0,
            resends_sent: 0,
        }
    }
}

pub struct I8042 {
    config: I8042Config,
    clock: Clock,
    sys_flag: bool,
    command_byte: u8,
    output_port: u8,
    ibf_busy_until: u64,
    ready_output: VecDeque<OutputEntry>,
    timed_output: Vec<TimedEntry>,
    pending_write: Option<u8>,
    irq1: Line,
    irq12: Line,
    reset_requested: bool,
    translator: ScancodeTranslator,
    kbd: KbdState,
    aux: AuxDevice,
    aux_leak_pending: Vec<u8>,
    violations: Vec<I8042Violation>,
    kbd_bytes_delivered: u64,
    aux_bytes_delivered: u64,
}

impl Default for I8042 {
    fn default() -> Self {
        Self::new(Line::new())
    }
}

impl I8042 {
    pub fn new(interrupt: Line) -> Self {
        Self::with_config(interrupt, Line::new(), Clock::new(), I8042Config::default())
    }

    pub fn with_config(irq1: Line, irq12: Line, clock: Clock, config: I8042Config) -> Self {
        let kbd = KbdState::from_config(&config);
        let aux = AuxDevice::new(config.aux_device.clone(), config.aux_faults.clone());
        let aux_leak_pending = config.aux_leak_bytes_on_enable.clone();
        let mut dev = Self {
            config,
            clock,
            sys_flag: false,
            command_byte: 0,
            output_port: 0x03, // A20 enabled, not in reset
            ibf_busy_until: 0,
            ready_output: VecDeque::new(),
            timed_output: Vec::new(),
            pending_write: None,
            irq1,
            irq12,
            reset_requested: false,
            translator: ScancodeTranslator::new(),
            kbd,
            aux,
            aux_leak_pending,
            violations: Vec::new(),
            kbd_bytes_delivered: 0,
            aux_bytes_delivered: 0,
        };
        for &(is_aux, byte) in &dev.config.spurious_init_bytes.clone() {
            let source = if is_aux {
                OutputSource::Aux
            } else {
                OutputSource::Keyboard
            };
            dev.ready_output.push_back(OutputEntry { source, byte });
        }
        dev
    }

    fn pulse_irq_for(&self, source: OutputSource) {
        match source {
            OutputSource::Keyboard if self.command_byte & CMD_KB_INT != 0 => self.irq1.pulse(),
            OutputSource::Aux if self.command_byte & CMD_AUX_INT != 0 => self.irq12.pulse(),
            _ => {}
        }
    }

    fn enqueue_ready(&mut self, source: OutputSource, byte: u8) {
        let was_empty = self.ready_output.is_empty();
        self.ready_output.push_back(OutputEntry { source, byte });
        if was_empty {
            self.pulse_irq_for(source);
        }
    }

    fn enqueue_timed(&mut self, delay_ns: u64, source: OutputSource, byte: u8) {
        if delay_ns == 0 {
            self.enqueue_ready(source, byte);
            return;
        }
        let deliver_at_ns = self.clock.now().saturating_add(delay_ns);
        let pos = self
            .timed_output
            .partition_point(|e| e.deliver_at_ns <= deliver_at_ns);
        self.timed_output.insert(
            pos,
            TimedEntry {
                deliver_at_ns,
                source,
                byte,
            },
        );
    }

    /// Queues a byte coming from the keyboard port, applying Set 2 -> Set 1
    /// translation when `CMD_TRANSLATION` (bit 6) is enabled.
    fn queue_kbd_raw(&mut self, byte: u8, delay_ns: u64) {
        let out = if self.command_byte & CMD_TRANSLATION != 0 {
            match self.translator.translate(byte) {
                Some(translated) => translated,
                None => return,
            }
        } else {
            byte
        };
        self.enqueue_timed(delay_ns, OutputSource::Keyboard, out);
    }

    fn queue_kbd_slice(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.queue_kbd_raw(b, 0);
        }
    }

    /// Promotes due timed entries and staged AUX packets into the output buffer.
    pub fn tick(&mut self) {
        let now = self.clock.now();
        let mut idx = 0;
        while idx < self.timed_output.len() {
            let entry = self.timed_output[idx];
            if entry.deliver_at_ns > now {
                break;
            }
            if entry.source == OutputSource::Keyboard && (self.command_byte & CMD_KB_DISABLE) != 0 {
                idx += 1;
                continue;
            }
            if entry.source == OutputSource::Aux && (self.command_byte & CMD_AUX_DISABLE) != 0 {
                idx += 1;
                continue;
            }
            self.timed_output.remove(idx);
            self.enqueue_ready(entry.source, entry.byte);
        }

        if self.command_byte & CMD_AUX_DISABLE == 0 {
            for b in self.aux.take_pending_bytes() {
                self.enqueue_ready(OutputSource::Aux, b);
            }
        }
    }

    /// Earliest virtual timestamp (ns) when IBF clears or a timed byte arrives.
    pub fn next_event_ns(&self) -> Option<u64> {
        let now = self.clock.now();
        let ibf_ev = (self.ibf_busy_until > now).then_some(self.ibf_busy_until);
        let timed_ev = self
            .timed_output
            .iter()
            .find(|e| {
                !(e.source == OutputSource::Keyboard && (self.command_byte & CMD_KB_DISABLE) != 0)
                    && !(e.source == OutputSource::Aux
                        && (self.command_byte & CMD_AUX_DISABLE) != 0)
            })
            .map(|e| e.deliver_at_ns);
        match (ibf_ev, timed_ev) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    /// Injects a raw PS/2 set-1 scancode and pulses IRQ1 (legacy helper).
    pub fn push_scancode(&mut self, scancode: u8) {
        self.ready_output.push_back(OutputEntry {
            source: OutputSource::Keyboard,
            byte: scancode,
        });
        self.irq1.pulse();
    }

    /// Injects PS/2 Scancode Set 2 bytes from the keyboard device.
    /// Returns `false` if keyboard scanning is disabled or the keyboard clock is inhibited.
    pub fn inject_kbd_set2(&mut self, bytes: &[u8]) -> bool {
        if !self.kbd.scanning_enabled || (self.command_byte & CMD_KB_DISABLE) != 0 {
            return false;
        }
        self.queue_kbd_slice(bytes);
        true
    }

    /// Injects a Set 2 make+break key press (`[make, 0xF0, make]`).
    pub fn inject_kbd_key(&mut self, set2_make: u8) -> bool {
        self.inject_kbd_set2(&[set2_make, 0xf0, set2_make])
    }

    /// Injects an extended Set 2 make+break key (`[0xE0, make, 0xE0, 0xF0, make]`).
    pub fn inject_kbd_extended_key(&mut self, set2_make: u8) -> bool {
        self.inject_kbd_set2(&[0xe0, set2_make, 0xe0, 0xf0, set2_make])
    }

    /// Injects the Set 2 Pause/Break sequence (`E1 14 77 E1 F0 14 F0 77`).
    pub fn inject_pause_break(&mut self) -> bool {
        self.inject_kbd_set2(set2::PAUSE_BREAK)
    }

    /// Injects a raw AUX byte directly into the output buffer (e.g., to simulate
    /// noisy AUX hardware leaking bytes while keyboard BAT is still pending).
    pub fn inject_raw_aux_byte(&mut self, byte: u8) {
        self.enqueue_ready(OutputSource::Aux, byte);
    }

    /// Consumes a pending CPU reset request issued via command `0xFE`.
    pub fn take_reset(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    pub fn take_violations(&mut self) -> Vec<I8042Violation> {
        std::mem::take(&mut self.violations)
    }

    pub fn aux(&self) -> &AuxDevice {
        &self.aux
    }

    pub fn aux_mut(&mut self) -> &mut AuxDevice {
        &mut self.aux
    }

    pub fn command_byte(&self) -> u8 {
        self.command_byte
    }

    pub fn kbd_scanning_enabled(&self) -> bool {
        self.kbd.scanning_enabled
    }

    pub fn kbd_scancode_set(&self) -> u8 {
        self.kbd.scancode_set
    }

    pub fn kbd_led_state(&self) -> u8 {
        self.kbd.led_state
    }

    pub fn kbd_resets_received(&self) -> u64 {
        self.kbd.resets_received
    }

    pub fn kbd_resends_sent(&self) -> u64 {
        self.kbd.resends_sent
    }

    pub fn kbd_bytes_delivered(&self) -> u64 {
        self.kbd_bytes_delivered
    }

    pub fn aux_bytes_delivered(&self) -> u64 {
        self.aux_bytes_delivered
    }

    fn status_byte(&self) -> u8 {
        let mut st = INH;
        if self.sys_flag {
            st |= SYS;
        }
        if self.clock.now() < self.ibf_busy_until {
            st |= IBF;
        }
        if let Some(front) = self.ready_output.front() {
            st |= OBF;
            if front.source == OutputSource::Aux {
                st |= AUX_OBF;
            }
        }
        st
    }

    fn maybe_leak_aux_bytes(&mut self) {
        if !self.aux_leak_pending.is_empty() && (self.command_byte & CMD_AUX_DISABLE) == 0 {
            let leaked = std::mem::take(&mut self.aux_leak_pending);
            for b in leaked {
                self.enqueue_ready(OutputSource::Aux, b);
            }
        }
    }

    fn handle_kbd_byte(&mut self, byte: u8) {
        if let Some(arg_kind) = self.kbd.pending_arg.take() {
            match arg_kind {
                PendingKbdArg::ScanSet => {
                    if self.kbd.resend_scan_set_left > 0 {
                        self.kbd.resend_scan_set_left -= 1;
                        self.kbd.resends_sent += 1;
                        self.kbd.pending_arg = Some(PendingKbdArg::ScanSet);
                        self.queue_kbd_raw(0xfe, 0);
                        return;
                    }
                    if byte == 0x00 {
                        let set = self.kbd.scancode_set;
                        self.queue_kbd_slice(&[0xfa, set]);
                    } else if (1..=3).contains(&byte) {
                        self.kbd.scancode_set = byte;
                        self.queue_kbd_raw(0xfa, 0);
                    } else {
                        self.queue_kbd_raw(0xfe, 0);
                    }
                }
                PendingKbdArg::SetLeds => {
                    if self.kbd.resend_led_left > 0 {
                        self.kbd.resend_led_left -= 1;
                        self.kbd.resends_sent += 1;
                        self.kbd.pending_arg = Some(PendingKbdArg::SetLeds);
                        self.queue_kbd_raw(0xfe, 0);
                        return;
                    }
                    self.kbd.led_state = byte & 0x07;
                    self.queue_kbd_raw(0xfa, 0);
                }
                PendingKbdArg::SetTypematic => {
                    self.queue_kbd_raw(0xfa, 0);
                }
            }
            return;
        }

        match byte {
            0xee => self.queue_kbd_raw(0xee, 0), // Echo
            0xed => {
                if self.kbd.resend_led_left > 0 {
                    self.kbd.resend_led_left -= 1;
                    self.kbd.resends_sent += 1;
                    self.queue_kbd_raw(0xfe, 0);
                } else {
                    self.kbd.pending_arg = Some(PendingKbdArg::SetLeds);
                    self.queue_kbd_raw(0xfa, 0);
                }
            }
            0xf0 => {
                if self.kbd.resend_scan_set_left > 0 {
                    self.kbd.resend_scan_set_left -= 1;
                    self.kbd.resends_sent += 1;
                    self.queue_kbd_raw(0xfe, 0);
                } else {
                    self.kbd.pending_arg = Some(PendingKbdArg::ScanSet);
                    self.queue_kbd_raw(0xfa, 0);
                }
            }
            0xf2 => {
                // Identify MF2: 0xFA, 0xAB, 0x83 (0x83 -> 0x41 when translation enabled)
                self.queue_kbd_slice(&[0xfa, 0xab, 0x83]);
            }
            0xf3 => {
                self.kbd.pending_arg = Some(PendingKbdArg::SetTypematic);
                self.queue_kbd_raw(0xfa, 0);
            }
            0xf4 => {
                if self.kbd.resend_enable_left > 0 {
                    self.kbd.resend_enable_left -= 1;
                    self.kbd.resends_sent += 1;
                    self.queue_kbd_raw(0xfe, 0);
                } else {
                    self.kbd.scanning_enabled = true;
                    self.queue_kbd_raw(0xfa, 0);
                }
            }
            0xf5 => {
                self.kbd.scanning_enabled = false;
                self.queue_kbd_raw(0xfa, 0);
            }
            0xf6 => {
                self.kbd.scancode_set = 2;
                self.kbd.scanning_enabled = true;
                self.queue_kbd_raw(0xfa, 0);
            }
            0xff => {
                self.kbd.resets_received += 1;
                if self.kbd.resend_reset_left > 0 {
                    self.kbd.resend_reset_left -= 1;
                    self.kbd.resends_sent += 1;
                    self.queue_kbd_raw(0xfe, 0);
                    return;
                }
                self.kbd.scancode_set = 2;
                self.kbd.scanning_enabled = true;
                self.translator.reset();
                self.queue_kbd_raw(0xfa, 0);
                if let Some(delay_ns) = self.config.bat_delay_ns {
                    let bat = self.config.bat_result;
                    self.queue_kbd_raw(bat, delay_ns);
                }
            }
            _ => self.queue_kbd_raw(0xfa, 0),
        }
    }
}

impl Device for I8042 {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        self.tick();
        match offset {
            0 => {
                let Some(entry) = self.ready_output.pop_front() else {
                    if self.config.strict_violations {
                        self.violations.push(I8042Violation::ReadWhileObfEmpty);
                    }
                    return 0;
                };
                match entry.source {
                    OutputSource::Keyboard => self.kbd_bytes_delivered += 1,
                    OutputSource::Aux => self.aux_bytes_delivered += 1,
                    OutputSource::Controller => {}
                }
                if let Some(next) = self.ready_output.front() {
                    self.pulse_irq_for(next.source);
                }
                u64::from(entry.byte)
            }
            4 => u64::from(self.status_byte()),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        self.tick();
        let byte = value as u8;
        if self.config.strict_violations && self.clock.now() < self.ibf_busy_until {
            self.violations.push(I8042Violation::WriteWhileIbfFull {
                port: 0x60 + offset as u16,
                value: byte,
            });
        }
        if self.config.ibf_drain_ns > 0 {
            self.ibf_busy_until = self.clock.now().saturating_add(self.config.ibf_drain_ns);
        }

        match offset {
            0 => match self.pending_write.take() {
                Some(0x60) => {
                    self.command_byte = byte;
                    self.sys_flag = (byte & SYS) != 0;
                    self.maybe_leak_aux_bytes();
                }
                Some(0xd1) => self.output_port = byte,
                Some(0xd4) => {
                    let replies = self.aux.handle_byte(byte);
                    for r in replies {
                        self.enqueue_ready(OutputSource::Aux, r);
                    }
                }
                _ => self.handle_kbd_byte(byte),
            },
            4 => {
                if self.config.strict_violations
                    && matches!(byte, 0x20 | 0xa9 | 0xaa | 0xab)
                    && self
                        .ready_output
                        .iter()
                        .any(|e| e.source != OutputSource::Controller)
                {
                    self.violations
                        .push(I8042Violation::UntaggedCmdWhilePortEnabled {
                            command: byte,
                            config_byte: self.command_byte,
                        });
                }
                match byte {
                    0x20 => self.enqueue_ready(OutputSource::Controller, self.command_byte),
                    0x60 | 0xd1 | 0xd4 => self.pending_write = Some(byte),
                    0xa7 => self.command_byte |= CMD_AUX_DISABLE,
                    0xa8 => {
                        self.command_byte &= !CMD_AUX_DISABLE;
                        self.maybe_leak_aux_bytes();
                    }
                    0xa9 => {
                        if let Some(res) = self.config.aux_port_test_result {
                            self.enqueue_ready(OutputSource::Controller, res);
                        }
                    }
                    0xaa => {
                        self.sys_flag = true;
                        if self.config.self_test_resets_config {
                            self.command_byte = 0;
                        }
                        self.enqueue_ready(OutputSource::Controller, self.config.self_test_result);
                    }
                    0xab => {
                        self.enqueue_ready(
                            OutputSource::Controller,
                            self.config.kbd_port_test_result,
                        );
                    }
                    0xad => {
                        self.command_byte |= CMD_KB_DISABLE;
                        if self.config.chromeec_inhibit_clears_scanning {
                            self.kbd.scanning_enabled = false;
                        }
                    }
                    0xae => self.command_byte &= !CMD_KB_DISABLE,
                    0xd0 => self.enqueue_ready(OutputSource::Controller, self.output_port),
                    0xfe => self.reset_requested = true,
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.sys_flag = false;
        self.command_byte = 0;
        self.output_port = 0x03;
        self.ibf_busy_until = 0;
        self.ready_output.clear();
        self.timed_output.clear();
        self.pending_write = None;
        self.irq1.set(false);
        self.irq12.set(false);
        self.reset_requested = false;
        self.translator.reset();
        self.kbd = KbdState::from_config(&self.config);
        self.aux.reset();
        self.aux_leak_pending = self.config.aux_leak_bytes_on_enable.clone();
        self.violations.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("data".into()),
            4 => Some("status".into()),
            _ => None,
        }
    }
}

impl IoPeripheral for I8042 {
    fn label(&self) -> &'static str {
        "i8042"
    }

    fn tick(&mut self, _dma: &mut PciDma<'_>) {
        I8042::tick(self);
    }

    fn next_event_ns(&self) -> Option<u64> {
        I8042::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        self.take_violations()
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Chipset;
    use crate::test_board::{BoardViolation, TestBoard};

    #[test]
    fn cold_reset_clears_sys_flag_and_self_test_sets_it() {
        let mut kbc = I8042::default();
        assert_eq!(kbc.read(4, Width::B1) & u64::from(SYS), 0);

        kbc.write(4, Width::B1, 0xaa);
        assert_eq!(
            kbc.read(4, Width::B1) & u64::from(SYS | OBF),
            u64::from(SYS | OBF)
        );
        assert_eq!(kbc.read(0, Width::B1), 0x55);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), 0);
    }

    #[test]
    fn push_scancode_queues_byte_and_pulses_irq1() {
        let irq1 = Line::new();
        let mut kbc = I8042::new(irq1.clone());
        kbc.push_scancode(0x01);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), u64::from(OBF));
        assert_eq!(kbc.read(0, Width::B1), 0x01);
    }

    #[test]
    fn keyboard_commands_irq1_gating_aux_and_reset() {
        let irq1 = Line::new();
        let mut kbc = I8042::new(irq1.clone());

        kbc.write(0, Width::B1, 0xff);
        assert!(!irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0xfa);
        assert_eq!(kbc.read(0, Width::B1), 0xaa);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), 0);

        kbc.write(4, Width::B1, 0x60);
        kbc.write(0, Width::B1, 0x41);
        kbc.write(0, Width::B1, 0xf2);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0xfa);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0xab);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0x41);
        assert!(!irq1.take_edge());

        kbc.write(4, Width::B1, 0xd4);
        kbc.write(0, Width::B1, 0xff);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), 0);

        assert!(!kbc.take_reset());
        kbc.write(4, Width::B1, 0xfe);
        assert!(kbc.take_reset());
        assert!(!kbc.take_reset());
    }

    #[test]
    fn delayed_bat_and_slow_ibf_use_virtual_clock() {
        let clock = Clock::new();
        let cfg = I8042Config {
            ibf_drain_ns: 50_000,
            bat_delay_ns: Some(350_000_000),
            strict_violations: true,
            ..Default::default()
        };
        let mut kbc = I8042::with_config(Line::new(), Line::new(), clock.clone(), cfg);
        kbc.write(0, Width::B1, 0xff);
        assert_ne!(kbc.read(4, Width::B1) & u64::from(IBF), 0);
        assert_eq!(kbc.next_event_ns(), Some(50_000));
        assert_eq!(kbc.read(0, Width::B1), 0xfa);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), 0);

        clock.advance(50_000);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(IBF), 0);
        assert_eq!(kbc.next_event_ns(), Some(350_000_000));

        clock.advance(349_950_000);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), u64::from(OBF));
        assert_eq!(kbc.read(0, Width::B1), 0xaa);
        assert!(kbc.take_violations().is_empty());
    }

    #[test]
    fn set2_to_set1_translation_handles_extended_and_pause_break() {
        let mut kbc = I8042::default();
        kbc.write(4, Width::B1, 0x60);
        kbc.write(0, Width::B1, u64::from(CMD_TRANSLATION));

        assert!(kbc.inject_kbd_key(set2::KEY_S));
        assert_eq!(kbc.read(0, Width::B1), 0x1f);
        assert_eq!(kbc.read(0, Width::B1), 0x9f);

        assert!(kbc.inject_kbd_extended_key(set2::DOWN));
        assert_eq!(kbc.read(0, Width::B1), 0xe0);
        assert_eq!(kbc.read(0, Width::B1), 0x50);
        assert_eq!(kbc.read(0, Width::B1), 0xe0);
        assert_eq!(kbc.read(0, Width::B1), 0xd0);

        assert!(kbc.inject_pause_break());
        let mut pause = Vec::new();
        while kbc.read(4, Width::B1) & u64::from(OBF) != 0 {
            pause.push(kbc.read(0, Width::B1) as u8);
        }
        assert_eq!(pause, vec![0xe1, 0x1d, 0x45, 0xe1, 0x9d, 0xc5]);
    }

    #[test]
    fn resend_retries_and_chromeec_inhibit_quirk() {
        let cfg = I8042Config {
            kbd_resend_reset: 2,
            kbd_resend_enable: 1,
            chromeec_inhibit_clears_scanning: true,
            ..Default::default()
        };
        let mut kbc = I8042::with_config(Line::new(), Line::new(), Clock::new(), cfg);

        for _ in 0..2 {
            kbc.write(0, Width::B1, 0xff);
            assert_eq!(kbc.read(0, Width::B1), 0xfe);
        }
        kbc.write(0, Width::B1, 0xff);
        assert_eq!(kbc.read(0, Width::B1), 0xfa);
        assert_eq!(kbc.read(0, Width::B1), 0xaa);

        kbc.write(4, Width::B1, 0xad);
        kbc.write(4, Width::B1, 0xae);
        assert!(!kbc.inject_kbd_key(set2::KEY_S));

        kbc.write(0, Width::B1, 0xf4);
        assert_eq!(kbc.read(0, Width::B1), 0xfe);
        kbc.write(0, Width::B1, 0xf4);
        assert_eq!(kbc.read(0, Width::B1), 0xfa);
        assert!(kbc.inject_kbd_key(set2::KEY_S));
    }

    #[test]
    fn synaptics_sliced_query_absolute_mode_and_passthrough() {
        let cfg = I8042Config {
            aux_device: AuxDeviceKind::Synaptics(SynapticsConfig {
                ext_cap_requests: 4,
                has_passthrough: true,
                clickpad: true,
                ..Default::default()
            }),
            ..Default::default()
        };
        let mut kbc = I8042::with_config(Line::new(), Line::new(), Clock::new(), cfg);

        let send_aux = |kbc: &mut I8042, byte: u8| {
            kbc.write(4, Width::B1, 0xd4);
            kbc.write(0, Width::B1, u64::from(byte));
            assert_ne!(kbc.read(4, Width::B1) & u64::from(AUX_OBF), 0);
            assert_eq!(kbc.read(0, Width::B1), 0xfa);
        };
        let sliced = |kbc: &mut I8042, val: u8| {
            for shift in [6, 4, 2, 0] {
                send_aux(kbc, 0xe8);
                send_aux(kbc, (val >> shift) & 3);
            }
        };

        sliced(&mut kbc, 0x00);
        send_aux(&mut kbc, 0xe9);
        let id = [
            kbc.read(0, Width::B1) as u8,
            kbc.read(0, Width::B1) as u8,
            kbc.read(0, Width::B1) as u8,
        ];
        assert_eq!(id[1], 0x47);

        sliced(&mut kbc, 0x02);
        send_aux(&mut kbc, 0xe9);
        let cap = [
            kbc.read(0, Width::B1) as u8,
            kbc.read(0, Width::B1) as u8,
            kbc.read(0, Width::B1) as u8,
        ];
        assert_eq!(cap[0], 0xc0);
        assert_eq!(cap[2] & 0x80, 0x80);

        sliced(&mut kbc, 0x0c);
        send_aux(&mut kbc, 0xe9);
        let ext0 = kbc.read(0, Width::B1) as u8;
        let _ = kbc.read(0, Width::B1);
        let _ = kbc.read(0, Width::B1);
        assert_ne!(ext0 & 0x10, 0);

        sliced(&mut kbc, 0x85);
        send_aux(&mut kbc, 0xf3);
        send_aux(&mut kbc, 0x14);
        assert!(kbc.aux().is_synaptics_absolute());

        send_aux(&mut kbc, 0xf4);
        sliced(&mut kbc, 0xf4);
        send_aux(&mut kbc, 0xf3);
        send_aux(&mut kbc, 0xc8);
        assert!(kbc.aux().is_passthrough_enabled());

        kbc.aux_mut()
            .push_synaptics_abs(2000, 1500, 60, false, false, true);
        kbc.aux_mut().push_synaptics_passthrough(1, 5, -3);
        kbc.tick();
        let mut bytes = Vec::new();
        while kbc.read(4, Width::B1) & u64::from(OBF) != 0 {
            bytes.push(kbc.read(0, Width::B1) as u8);
        }
        assert_eq!(bytes.len(), 12);
        assert_eq!(bytes[6] & 0xfc, 0x84);
        assert_eq!(bytes[9] & 0xcc, 0xc4);
    }

    #[test]
    fn intellimouse_wheel_knock_set_defaults_preserves_id_and_reset_clears_it() {
        let cfg = I8042Config {
            aux_device: AuxDeviceKind::IntelliMouse {
                start_in_wheel_mode: false,
            },
            ..Default::default()
        };
        let mut kbc = I8042::with_config(Line::new(), Line::new(), Clock::new(), cfg);
        let send_aux = |kbc: &mut I8042, byte: u8| {
            kbc.write(4, Width::B1, 0xd4);
            kbc.write(0, Width::B1, u64::from(byte));
            assert_eq!(kbc.read(0, Width::B1), 0xfa);
        };

        send_aux(&mut kbc, 0xf2);
        assert_eq!(kbc.read(0, Width::B1), 0x00);

        for rate in [200, 100, 80] {
            send_aux(&mut kbc, 0xf3);
            send_aux(&mut kbc, rate);
        }
        send_aux(&mut kbc, 0xf2);
        assert_eq!(kbc.read(0, Width::B1), 0x03);

        send_aux(&mut kbc, 0xf4);
        kbc.aux_mut().push_relative_packet(0x01, 4, -2, -1);
        kbc.tick();
        let pkt: Vec<u8> = (0..4).map(|_| kbc.read(0, Width::B1) as u8).collect();
        assert_eq!(pkt, vec![0x29, 0x04, 0xfe, 0xff]);

        // SET_DEFAULTS (0xF6) disables reporting but preserves IntelliMouse device_id (0x03).
        send_aux(&mut kbc, 0xf6);
        assert!(!kbc.aux().reporting_enabled());
        send_aux(&mut kbc, 0xf2);
        assert_eq!(kbc.read(0, Width::B1), 0x03);

        // Only RESET (0xFF) resets device_id back to 0x00.
        send_aux(&mut kbc, 0xff);
        assert_eq!(kbc.read(0, Width::B1), 0xaa);
        assert_eq!(kbc.read(0, Width::B1), 0x00);
        send_aux(&mut kbc, 0xf2);
        assert_eq!(kbc.read(0, Width::B1), 0x00);
    }

    #[test]
    fn strict_mode_violations_flow_through_test_board() {
        let clock = Clock::new();
        let mut board = TestBoard::new(4096, clock.clone());
        let irq1 = board.irq_line(1);
        let irq12 = board.irq_line(12);
        let cfg = I8042Config {
            ibf_drain_ns: 10_000,
            strict_violations: true,
            ..Default::default()
        };
        let mut kbc = I8042::with_config(irq1, irq12, clock.clone(), cfg);
        kbc.push_scancode(0x1e);
        board.add_io(0x60..0x65, Box::new(kbc)).unwrap();

        // Drain the queued device byte, then read while OBF is empty.
        let hit = board.port(0x60, Width::B1).unwrap();
        assert_eq!(hit.device.read(hit.offset, Width::B1), 0x1e);
        let _ = hit.device.read(hit.offset, Width::B1);
        // Legal 0x20 on an idle enabled port must NOT trigger a violation.
        let hit = board.port(0x64, Width::B1).unwrap();
        hit.device.write(hit.offset, Width::B1, 0x20);
        // Writing immediately while IBF is still full triggers WriteWhileIbfFull.
        let hit = board.port(0x64, Width::B1).unwrap();
        hit.device.write(hit.offset, Width::B1, 0xad);

        let violations = board.take_violations();
        assert_eq!(violations.len(), 2);
        assert!(matches!(
            &violations[0],
            BoardViolation::Peripheral { label: "i8042", detail }
                if detail.as_any().downcast_ref::<I8042Violation>()
                    == Some(&I8042Violation::ReadWhileObfEmpty)
        ));
        assert!(matches!(
            &violations[1],
            BoardViolation::Peripheral { label: "i8042", detail }
                if detail.as_any().downcast_ref::<I8042Violation>()
                    == Some(&I8042Violation::WriteWhileIbfFull {
                        port: 0x64,
                        value: 0xad,
                    })
        ));
    }
}
