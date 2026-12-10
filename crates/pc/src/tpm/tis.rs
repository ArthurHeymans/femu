//! Strict TPM 2.0 TIS (TPM Interface Specification) MMIO device at `0xFED4_0000`.
//!
//! Models real-world PC Client PTP / Linux `tpm_tis_core.c` quirks:
//! - 5 localities (4 KiB each) with request/relinquish, initial contention,
//!   delayed locality grant, and optional settle delay after relinquish.
//! - Floating `0xFF` status/FIFO reads when accessed without active locality.
//! - Delayed `STS.COMMAND_READY` transition over virtual time (`Clock`).
//! - Burst-count throttling (e.g., `1..=8`) and transient `burstCount == 0` polls,
//!   recording a violation if software exceeds the last advertised burst count.
//! - Strict `STS.VALID` / `STS.EXPECT` / `STS.DATA_AVAIL` state machine.
//! - Delayed command execution and `STS_CANCEL` cancellation recovery.

use std::any::Any;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

use femu_bus::{Clock, Device, DeviceViolation, DmaContext, MmioPeripheral, Width};

use super::engine::{TPM_RC_CANCELED, Tpm2Engine};

const ACCESS_ESTABLISHMENT: u8 = 1 << 0;
const ACCESS_REQUEST_USE: u8 = 1 << 1;
const ACCESS_PENDING_REQUEST: u8 = 1 << 2;
const ACCESS_SEIZE: u8 = 1 << 3;
const ACCESS_BEEN_SEIZED: u8 = 1 << 4;
const ACCESS_ACTIVE_LOCALITY: u8 = 1 << 5;
const ACCESS_VALID: u8 = 1 << 7;

const STS_EXPECT: u32 = 1 << 3;
const STS_DATA_AVAIL: u32 = 1 << 4;
const STS_TPM_GO: u32 = 1 << 5;
const STS_COMMAND_READY: u32 = 1 << 6;
const STS_VALID: u32 = 1 << 7;
const STS_CANCEL: u32 = 1 << 24;

/// Protocol violation recorded by a strict TPM 2.0 transport.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TpmViolation {
    AccessWithoutLocality {
        transport: &'static str,
        reg: u64,
    },
    BurstCountExceeded {
        transport: &'static str,
        written: usize,
        advertised: usize,
    },
    GoBeforeCommandComplete {
        transport: &'static str,
        have: usize,
        expected: Option<usize>,
    },
    FifoOverflow {
        transport: &'static str,
        len: usize,
    },
    StartWhileIdle {
        transport: &'static str,
    },
    StartWhileBusy {
        transport: &'static str,
    },
    UnexpectedLocalityOrIdleInAcpiMode {
        reg: u64,
    },
    CommandTooLarge {
        transport: &'static str,
        size: usize,
        max: usize,
    },
    GscBurstExceeded {
        written: usize,
        max_allowed: usize,
    },
}

impl DeviceViolation for TpmViolation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl std::fmt::Display for TpmViolation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

/// Configuration for [`Tpm2Tis`].
#[derive(Debug, Clone)]
pub struct Tpm2TisConfig {
    pub did_vid: u32,
    pub rid: u8,
    /// Virtual delay before `ACCESS.activeLocality` asserts after `requestUse`.
    pub locality_grant_delay_ns: u64,
    /// Optional locality initially held by another agent (e.g., `Some(1)` for contention).
    /// Another locality cannot be granted via `requestUse` until this owner explicitly
    /// relinquishes (or a higher-priority locality seizes).
    pub initial_active_locality: Option<u8>,
    /// Virtual delay after relinquishing a locality before another grant completes.
    pub settle_after_relinquish_ns: u64,
    /// Virtual delay before `STS.commandReady` asserts.
    pub command_ready_delay_ns: u64,
    /// Virtual delay before command execution finishes and `STS.dataAvail` asserts.
    pub exec_delay_ns: u64,
    /// Cyclic burst counts advertised in `TPM_STS[23:8]`, e.g. `[1, 2, 4, 8]`.
    pub burst_pattern: Vec<u16>,
    /// Number of consecutive `burstCount == 0` reads before advertising a non-zero burst.
    pub burst_zero_polls: u32,
    /// If true, the next `TPM_GO` hangs until `STS_CANCEL` is written.
    pub hang_next_command: bool,
}

impl Default for Tpm2TisConfig {
    fn default() -> Self {
        Self {
            did_vid: 0x001B_15D1, // Infineon SLB9670-like TPM 2.0
            rid: 0x10,
            locality_grant_delay_ns: 20_000, // 20 us
            initial_active_locality: None,
            settle_after_relinquish_ns: 0,
            command_ready_delay_ns: 50_000, // 50 us
            exec_delay_ns: 200_000,         // 200 us
            burst_pattern: vec![4, 8, 2, 1],
            burst_zero_polls: 1,
            hang_next_command: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TisState {
    Idle,
    BecomingReady { ready_at_ns: u64 },
    Ready,
    Executing { done_at_ns: u64, hung: bool },
    ResponseReady,
}

/// Strict TPM 2.0 TIS MMIO device implementing [`MmioPeripheral`].
pub struct Tpm2Tis {
    pub config: Tpm2TisConfig,
    pub engine: Rc<RefCell<Tpm2Engine>>,
    clock: Clock,
    active_locality: Option<u8>,
    pending_locality: Option<(u8, u64)>,
    settle_until_ns: u64,
    been_seized: [bool; 5],
    state: TisState,
    tx: Vec<u8>,
    rx: VecDeque<u8>,
    burst_idx: usize,
    zero_polls_left: u32,
    /// Remaining bytes allowed in the current FIFO burst window.
    burst_credit: usize,
    /// Last non-zero burst count advertised to software (for violation reporting).
    last_burst_advertised: usize,
    /// Whether software has read the burst count since the last credit exhaustion.
    burst_read_since_write: bool,
    pub violations: Vec<TpmViolation>,
    pub cancel_count: u32,
}

impl Tpm2Tis {
    pub const BASE: u64 = 0xfed4_0000;
    pub const LEN: u64 = 0x5000;

    pub fn new(config: Tpm2TisConfig, engine: Rc<RefCell<Tpm2Engine>>, clock: Clock) -> Self {
        let active_locality = config.initial_active_locality;
        let zero_polls_left = config.burst_zero_polls;
        Self {
            config,
            engine,
            clock,
            active_locality,
            pending_locality: None,
            settle_until_ns: 0,
            been_seized: [false; 5],
            state: TisState::Idle,
            tx: Vec::new(),
            rx: VecDeque::new(),
            burst_idx: 0,
            zero_polls_left,
            burst_credit: 0,
            last_burst_advertised: 0,
            burst_read_since_write: false,
            violations: Vec::new(),
            cancel_count: 0,
        }
    }

    pub fn take_violations(&mut self) -> Vec<TpmViolation> {
        std::mem::take(&mut self.violations)
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let mut earliest: Option<u64> = None;
        let mut consider = |t: u64| {
            earliest = Some(earliest.map_or(t, |e| e.min(t)));
        };
        if self.active_locality.is_none()
            && let Some((_, grant_at)) = self.pending_locality
        {
            consider(grant_at.max(self.settle_until_ns));
        }
        match self.state {
            TisState::BecomingReady { ready_at_ns } => consider(ready_at_ns),
            TisState::Executing {
                done_at_ns,
                hung: false,
            } => consider(done_at_ns),
            _ => {}
        }
        earliest
    }

    pub fn tick(&mut self) {
        let now = self.clock.now();
        if self.active_locality.is_none()
            && let Some((loc, grant_at)) = self.pending_locality
            && now >= grant_at
            && now >= self.settle_until_ns
        {
            self.active_locality = Some(loc);
            self.pending_locality = None;
        }
        match self.state {
            TisState::BecomingReady { ready_at_ns } if now >= ready_at_ns => {
                self.state = TisState::Ready;
                self.tx.clear();
                self.rx.clear();
                self.reset_burst_window();
            }
            TisState::Executing {
                done_at_ns,
                hung: false,
            } if now >= done_at_ns => {
                let resp = self.engine.borrow_mut().execute(&self.tx);
                self.tx.clear();
                self.rx = VecDeque::from(resp);
                self.state = TisState::ResponseReady;
                self.reset_burst_window();
            }
            _ => {}
        }
    }

    fn reset_burst_window(&mut self) {
        self.zero_polls_left = self.config.burst_zero_polls;
        self.burst_credit = 0;
        self.last_burst_advertised = 0;
        self.burst_read_since_write = false;
    }

    fn expected_cmd_len(&self) -> Option<usize> {
        if self.tx.len() >= 6 {
            Some(u32::from_be_bytes([self.tx[2], self.tx[3], self.tx[4], self.tx[5]]) as usize)
        } else {
            None
        }
    }

    fn next_burst_count(&mut self) -> u16 {
        if self.burst_credit > 0 {
            return self.burst_credit as u16;
        }
        if self.zero_polls_left > 0 {
            self.zero_polls_left -= 1;
            return 0;
        }
        let pat = if self.config.burst_pattern.is_empty() {
            64u16
        } else {
            let v = self.config.burst_pattern[self.burst_idx % self.config.burst_pattern.len()];
            self.burst_idx = self.burst_idx.wrapping_add(1);
            v.max(1)
        };
        let cap = match self.state {
            TisState::ResponseReady => self.rx.len().min(usize::from(pat)),
            _ => usize::from(pat),
        };
        self.burst_credit = cap;
        self.last_burst_advertised = cap;
        self.burst_read_since_write = true;
        self.zero_polls_left = self.config.burst_zero_polls;
        cap as u16
    }

    fn peek_burst_count(&self) -> u16 {
        self.burst_credit as u16
    }

    fn status_byte(&self) -> u8 {
        match self.state {
            TisState::Idle | TisState::BecomingReady { .. } => STS_VALID as u8,
            TisState::Ready => {
                let mut s = STS_VALID as u8;
                // PTP §5.5.2.5: commandReady clears on the first command FIFO write.
                if self.tx.is_empty() {
                    s |= STS_COMMAND_READY as u8;
                }
                let expect = match self.expected_cmd_len() {
                    None => true,
                    Some(exp) => self.tx.len() < exp,
                };
                if expect {
                    s |= STS_EXPECT as u8;
                }
                s
            }
            TisState::Executing { .. } => STS_VALID as u8,
            TisState::ResponseReady => {
                let mut s = STS_VALID as u8;
                if !self.rx.is_empty() {
                    s |= STS_DATA_AVAIL as u8;
                }
                s
            }
        }
    }

    fn access_byte(&self, loc: u8) -> u8 {
        let mut val = ACCESS_VALID | ACCESS_ESTABLISHMENT;
        if self.active_locality == Some(loc) {
            val |= ACCESS_ACTIVE_LOCALITY;
        }
        if self.pending_locality.is_some() {
            val |= ACCESS_PENDING_REQUEST;
        }
        if self.been_seized[usize::from(loc)] {
            val |= ACCESS_BEEN_SEIZED;
        }
        val
    }

    fn has_locality(&self, loc: u8) -> bool {
        self.active_locality == Some(loc)
    }
}

impl Device for Tpm2Tis {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.tick();
        let loc = (offset >> 12) as u8;
        if loc >= 5 {
            return width.mask();
        }
        let reg = offset & 0xfff;

        match reg {
            0x000 => u64::from(self.access_byte(loc)) & width.mask(),
            0x014 => {
                // TPM_INTF_CAPABILITY: TIS 1.3 / PTP 2.0 FIFO, 32-bit transfers supported.
                0x3000_0000u64 & width.mask()
            }
            0x030 => {
                // TPM_INTERFACE_ID: FIFO interface as defined by PTP for TPM 2.0 (bits 3:0 = 0).
                0u64
            }
            0xf00..=0xf03 => {
                let shift = (reg - 0xf00) * 8;
                (u64::from(self.config.did_vid) >> shift) & width.mask()
            }
            0xf04 => u64::from(self.config.rid) & width.mask(),
            0x018..=0x01b => {
                if !self.has_locality(loc) {
                    self.violations.push(TpmViolation::AccessWithoutLocality {
                        transport: "tis",
                        reg,
                    });
                    return width.mask(); // Hardware floats 0xFF without locality
                }
                let covers_burst_lo = reg <= 0x019 && reg + width.bytes() > 0x019;
                let burst = if covers_burst_lo {
                    self.next_burst_count()
                } else {
                    self.peek_burst_count()
                };
                let full_sts = u32::from(self.status_byte()) | (u32::from(burst) << 8);
                let shift = (reg - 0x018) * 8;
                (u64::from(full_sts) >> shift) & width.mask()
            }
            0x024 => {
                if !self.has_locality(loc) {
                    self.violations.push(TpmViolation::AccessWithoutLocality {
                        transport: "tis",
                        reg,
                    });
                    return width.mask();
                }
                let n = width.bytes() as usize;
                if self.burst_credit < n && self.burst_read_since_write {
                    self.violations.push(TpmViolation::BurstCountExceeded {
                        transport: "tis",
                        written: n,
                        advertised: self.last_burst_advertised,
                    });
                }
                let mut out = 0u64;
                for i in 0..n {
                    let b = self.rx.pop_front().unwrap_or(0xff);
                    out |= u64::from(b) << (i * 8);
                }
                self.burst_credit = self.burst_credit.saturating_sub(n);
                out & width.mask()
            }
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.tick();
        let loc = (offset >> 12) as u8;
        if loc >= 5 {
            return;
        }
        let reg = offset & 0xfff;
        let now = self.clock.now();

        match reg {
            0x000 => {
                let b = value as u8;
                if b & ACCESS_BEEN_SEIZED != 0 {
                    self.been_seized[usize::from(loc)] = false;
                }
                if b & ACCESS_ACTIVE_LOCALITY != 0 && self.active_locality == Some(loc) {
                    self.active_locality = None;
                    self.settle_until_ns = now + self.config.settle_after_relinquish_ns;
                    self.state = TisState::Idle;
                    self.tx.clear();
                    self.rx.clear();
                    if let Some((pending_loc, _)) = self.pending_locality {
                        let grant_at =
                            (now + self.config.locality_grant_delay_ns).max(self.settle_until_ns);
                        if grant_at <= now {
                            self.active_locality = Some(pending_loc);
                            self.pending_locality = None;
                        } else {
                            self.pending_locality = Some((pending_loc, grant_at));
                        }
                    }
                }
                if b & ACCESS_SEIZE != 0 && self.active_locality.is_none_or(|cur| loc > cur) {
                    if let Some(prev) = self.active_locality {
                        self.been_seized[usize::from(prev)] = true;
                    }
                    self.active_locality = Some(loc);
                    self.pending_locality = None;
                    self.state = TisState::Idle;
                    self.tx.clear();
                    self.rx.clear();
                } else if b & ACCESS_REQUEST_USE != 0 && self.active_locality != Some(loc) {
                    let grant_at =
                        (now + self.config.locality_grant_delay_ns).max(self.settle_until_ns);
                    if self.active_locality.is_none() && grant_at <= now {
                        self.active_locality = Some(loc);
                        self.pending_locality = None;
                    } else {
                        self.pending_locality = Some((loc, grant_at));
                    }
                }
            }
            0x018..=0x01b => {
                if !self.has_locality(loc) {
                    self.violations.push(TpmViolation::AccessWithoutLocality {
                        transport: "tis",
                        reg,
                    });
                    return;
                }
                let shift = (reg - 0x018) * 8;
                let v = ((value & width.mask()) as u32) << shift;
                if v & STS_CANCEL != 0 && matches!(self.state, TisState::Executing { .. }) {
                    self.cancel_count += 1;
                    self.tx.clear();
                    self.rx = VecDeque::from(Tpm2Engine::error_response(TPM_RC_CANCELED));
                    self.state = TisState::ResponseReady;
                    self.reset_burst_window();
                    return;
                }
                if v & STS_COMMAND_READY != 0 {
                    self.tx.clear();
                    self.rx.clear();
                    self.reset_burst_window();
                    if self.config.command_ready_delay_ns == 0 {
                        self.state = TisState::Ready;
                    } else {
                        self.state = TisState::BecomingReady {
                            ready_at_ns: now + self.config.command_ready_delay_ns,
                        };
                    }
                }
                if v & STS_TPM_GO != 0 {
                    let expected = self.expected_cmd_len();
                    if self.state != TisState::Ready
                        || expected.is_none_or(|exp| exp < 10 || self.tx.len() != exp)
                    {
                        self.violations.push(TpmViolation::GoBeforeCommandComplete {
                            transport: "tis",
                            have: self.tx.len(),
                            expected,
                        });
                        return;
                    }
                    let hung = self.config.hang_next_command;
                    if hung {
                        self.config.hang_next_command = false;
                    }
                    if self.config.exec_delay_ns == 0 && !hung {
                        let resp = self.engine.borrow_mut().execute(&self.tx);
                        self.tx.clear();
                        self.rx = VecDeque::from(resp);
                        self.state = TisState::ResponseReady;
                        self.reset_burst_window();
                    } else {
                        self.state = TisState::Executing {
                            done_at_ns: now + self.config.exec_delay_ns,
                            hung,
                        };
                    }
                }
            }
            0x024 => {
                if !self.has_locality(loc) {
                    self.violations.push(TpmViolation::AccessWithoutLocality {
                        transport: "tis",
                        reg,
                    });
                    return;
                }
                if self.state != TisState::Ready {
                    return;
                }
                let n = width.bytes() as usize;
                if self.burst_credit < n {
                    self.violations.push(TpmViolation::BurstCountExceeded {
                        transport: "tis",
                        written: n,
                        advertised: self.last_burst_advertised,
                    });
                }
                let accept = if let Some(exp) = self.expected_cmd_len() {
                    if self.tx.len() + n > exp {
                        self.violations.push(TpmViolation::FifoOverflow {
                            transport: "tis",
                            len: self.tx.len() + n,
                        });
                        exp.saturating_sub(self.tx.len())
                    } else {
                        n
                    }
                } else {
                    n
                };
                for i in 0..accept {
                    self.tx.push(((value >> (i * 8)) & 0xff) as u8);
                }
                self.burst_credit = self.burst_credit.saturating_sub(n);
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let loc = offset >> 12;
        let reg = match offset & 0xfff {
            0x000 => "access",
            0x014 => "intf_cap",
            0x018..=0x01b => "sts",
            0x024 => "fifo",
            0x030 => "interface_id",
            0xf00..=0xf03 => "did_vid",
            0xf04 => "rid",
            _ => return None,
        };
        Some(format!("loc{loc}.{reg}"))
    }
}

impl MmioPeripheral for Tpm2Tis {
    fn label(&self) -> &'static str {
        "tpm2_tis"
    }

    fn tick(&mut self, _dma: &mut DmaContext<'_>) {
        Tpm2Tis::tick(self);
    }

    fn next_event_ns(&self) -> Option<u64> {
        Tpm2Tis::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        Tpm2Tis::take_violations(self)
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tpm::engine::{TPM_ST_NO_SESSIONS, TPM2_CC_STARTUP, Tpm2Config};

    #[test]
    fn tis_locality_delay_burst_throttling_and_cancel() {
        let clock = Clock::new();
        let engine = Rc::new(RefCell::new(Tpm2Engine::new(Tpm2Config::default())));
        let mut tis = Tpm2Tis::new(
            Tpm2TisConfig {
                initial_active_locality: Some(1),
                locality_grant_delay_ns: 10_000,
                command_ready_delay_ns: 20_000,
                exec_delay_ns: 50_000,
                burst_pattern: vec![2, 3],
                burst_zero_polls: 1,
                ..Tpm2TisConfig::default()
            },
            engine.clone(),
            clock.clone(),
        );

        // Request locality 0 while locality 1 is active: must stay pending until
        // locality 1 explicitly relinquishes (timer alone must not steal ownership).
        assert_eq!(
            tis.read(0x000, Width::B1) & ACCESS_ACTIVE_LOCALITY as u64,
            0
        );
        tis.write(0x000, Width::B1, u64::from(ACCESS_REQUEST_USE));
        assert_eq!(tis.next_event_ns(), None);
        clock.advance(50_000);
        assert_eq!(
            tis.read(0x000, Width::B1) & ACCESS_ACTIVE_LOCALITY as u64,
            0
        );
        assert_ne!(
            tis.read(0x1000, Width::B1) & ACCESS_PENDING_REQUEST as u64,
            0
        );

        // Locality 1 relinquishes; locality 0 is granted after locality_grant_delay_ns.
        tis.write(0x1000, Width::B1, u64::from(ACCESS_ACTIVE_LOCALITY));
        assert_eq!(tis.next_event_ns(), Some(60_000));
        clock.advance(10_000);
        assert_ne!(
            tis.read(0x000, Width::B1) & ACCESS_ACTIVE_LOCALITY as u64,
            0
        );

        // Request commandReady and wait for delay.
        tis.write(0x018, Width::B1, u64::from(STS_COMMAND_READY));
        assert_eq!(tis.read(0x018, Width::B1) & STS_COMMAND_READY as u64, 0);
        clock.advance(20_000);
        assert_ne!(tis.read(0x018, Width::B1) & STS_COMMAND_READY as u64, 0);

        // Send TPM2_Startup respecting burst count (including initial 0 poll).
        let mut cmd = [0u8; 12];
        cmd[0..2].copy_from_slice(&TPM_ST_NO_SESSIONS.to_be_bytes());
        cmd[2..6].copy_from_slice(&12u32.to_be_bytes());
        cmd[6..10].copy_from_slice(&TPM2_CC_STARTUP.to_be_bytes());

        let mut sent = 0;
        while sent < cmd.len() {
            let burst = (tis.read(0x019, Width::B1) as usize)
                | ((tis.read(0x01a, Width::B1) as usize) << 8);
            if burst == 0 {
                continue;
            }
            let chunk = burst.min(cmd.len() - sent);
            for &b in &cmd[sent..sent + chunk] {
                tis.write(0x024, Width::B1, u64::from(b));
                // First FIFO write clears commandReady.
                assert_eq!(tis.read(0x018, Width::B1) & STS_COMMAND_READY as u64, 0);
            }
            sent += chunk;
        }
        assert_eq!(tis.read(0x018, Width::B1) & STS_EXPECT as u64, 0);

        // Trigger TPM_GO and advance virtual time.
        tis.write(0x018, Width::B1, u64::from(STS_TPM_GO));
        assert_eq!(tis.read(0x018, Width::B1) & STS_DATA_AVAIL as u64, 0);
        clock.advance(50_000);
        assert_ne!(tis.read(0x018, Width::B1) & STS_DATA_AVAIL as u64, 0);

        let mut resp = [0u8; 10];
        let mut got = 0;
        while got < 10 {
            let burst = (tis.read(0x019, Width::B1) as usize)
                | ((tis.read(0x01a, Width::B1) as usize) << 8);
            if burst == 0 {
                continue;
            }
            let chunk = burst.min(10 - got);
            for byte in &mut resp[got..got + chunk] {
                *byte = tis.read(0x024, Width::B1) as u8;
            }
            got += chunk;
        }
        assert_eq!(u32::from_be_bytes([resp[6], resp[7], resp[8], resp[9]]), 0);
        assert!(tis.take_violations().is_empty());
        assert!(engine.borrow().started);
    }

    #[test]
    fn tis_excess_fifo_bytes_rejected_after_expect_clears() {
        let clock = Clock::new();
        let engine = Rc::new(RefCell::new(Tpm2Engine::new(Tpm2Config::default())));
        let mut tis = Tpm2Tis::new(
            Tpm2TisConfig {
                locality_grant_delay_ns: 0,
                command_ready_delay_ns: 0,
                exec_delay_ns: 0,
                burst_pattern: vec![32],
                burst_zero_polls: 0,
                ..Tpm2TisConfig::default()
            },
            engine.clone(),
            clock,
        );

        tis.write(0x000, Width::B1, u64::from(ACCESS_REQUEST_USE));
        tis.write(0x018, Width::B1, u64::from(STS_COMMAND_READY));
        let _ = tis.read(0x019, Width::B2); // populate burst credit

        let mut cmd = [0u8; 12];
        cmd[0..2].copy_from_slice(&TPM_ST_NO_SESSIONS.to_be_bytes());
        cmd[2..6].copy_from_slice(&12u32.to_be_bytes());
        cmd[6..10].copy_from_slice(&TPM2_CC_STARTUP.to_be_bytes());
        for &b in &cmd {
            tis.write(0x024, Width::B1, u64::from(b));
        }
        assert_eq!(tis.read(0x018, Width::B1) & STS_EXPECT as u64, 0);

        // Excess byte after Expect clears is rejected and recorded as FifoOverflow.
        tis.write(0x024, Width::B1, 0xaa);
        assert!(matches!(
            tis.take_violations().as_slice(),
            [TpmViolation::FifoOverflow {
                transport: "tis",
                len: 13
            }]
        ));
        // Command buffer remained exact length 12, so TPM_GO still executes cleanly.
        tis.write(0x018, Width::B1, u64::from(STS_TPM_GO));
        assert!(engine.borrow().started);
    }
}
