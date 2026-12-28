//! Google Security Chip (Cr50 / Ti50, `GOOG0005`) TPM 2.0 slave over [`femu_i2c::I2cSlave`].
//!
//! Attaches directly to [`femu_i2c::I2cBus`] (driven by [`femu_i2c::DesignWareI2c`])
//! and signals ready interrupts via [`femu_i2c::I2cSlave::irq_asserted`] /
//! [`femu_i2c::I2cBus::attach_irq_line`] (e.g. wired to `femu_amd::gpio::AmdGpio`).
//!
//! Models real-world Linux `tpm_tis_i2c_cr50.c` quirks:
//! - Wake-up NACK on initial I2C transactions (`wake_nack_count`).
//! - Inter-transaction guard time (`2.5 ms` default when polling without IRQ)
//!   returning `I2cAbort::AddressNack` if violated.
//! - TIS-over-I2C register framing (`ACCESS=0x00`, `STS=0x01`, `DATA_FIFO=0x05`,
//!   `DID_VID=0x06`), 4-byte `STS` with burst count in bytes 1..2 capped at 63.
//! - Register-address byte accounting (`write <= burst - 1`) and whole-burst FIFO reads.
//! - Optional ready interrupt latched after each transfer via [`femu_i2c::I2cSlave::irq_asserted`].

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

use femu_i2c::{I2cAbort, I2cSlave};

use super::engine::{Tpm2Engine, command_len};
use super::tis::TpmViolation;

const GSC_REG_ACCESS: u8 = 0x00;
const GSC_REG_STS: u8 = 0x01;
const GSC_REG_DATA_FIFO: u8 = 0x05;
const GSC_REG_DID_VID: u8 = 0x06;

const GSC_ACCESS_VALID: u8 = 1 << 7;
const GSC_ACCESS_ACTIVE_LOCALITY: u8 = 1 << 5;
const GSC_ACCESS_REQUEST_USE: u8 = 1 << 1;

const GSC_STS_VALID: u8 = 1 << 7;
const GSC_STS_COMMAND_READY: u8 = 1 << 6;
const GSC_STS_GO: u8 = 1 << 5;
const GSC_STS_DATA_AVAIL: u8 = 1 << 4;
const GSC_STS_EXPECT: u8 = 1 << 3;

const GSC_MAX_BURST: usize = 63;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Locality {
    Inactive,
    /// Not granted for this many more reads of `ACCESS`.
    Requested {
        reads: u32,
    },
    Active,
}

/// Configuration for [`GscI2cTpm`].
#[derive(Debug, Clone)]
pub struct GscI2cConfig {
    /// 7-bit I2C slave address (default `0x50`).
    pub address: u8,
    /// Optional GPIO pin number wired to the GSC ready interrupt line.
    pub irq_pin: Option<u16>,
    /// Cr50 (`0x0028_1ae0`), Ti50 DT (`0x504a_6666`), or Ti50 OT (`0x5066_6666`).
    pub did_vid: u32,
    /// How many reads of `ACCESS` after a request still show no active locality.
    pub locality_grant_reads: u32,
    /// Number of initial I2C writes that return `I2cAbort::AddressNack` (wake-from-sleep quirk).
    pub wake_nack_count: u32,
    /// Minimum guard time in nanoseconds between consecutive I2C transfers when
    /// no GPIO ready interrupt is wired (real Cr50 uses 2.5 ms).
    pub guard_time_ns: u64,
    /// Burst count advertised in `STS[23:8]` (2..=63; e.g. 16, 32, or 63).
    pub burst_size: u16,
    /// Virtual delay before command execution finishes.
    pub exec_delay_ns: u64,
    /// Virtual delay before ready interrupt asserts after each write.
    pub irq_delay_ns: u64,
}

impl Default for GscI2cConfig {
    fn default() -> Self {
        Self {
            address: GscI2cTpm::DEFAULT_ADDR,
            irq_pin: None,
            did_vid: 0x0028_1ae0, // Cr50
            locality_grant_reads: 0,
            wake_nack_count: 2,
            guard_time_ns: 2_500_000, // 2.5 ms
            burst_size: 32,
            exec_delay_ns: 200_000,
            irq_delay_ns: 50_000,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GscState {
    Idle,
    Ready,
    Executing { done_at_ns: u64 },
    ResponseReady,
}

/// Google Security Chip (Cr50 / Ti50) I2C TPM 2.0 slave implementing [`I2cSlave`].
pub struct GscI2cTpm {
    pub config: GscI2cConfig,
    pub engine: Rc<RefCell<Tpm2Engine>>,
    pending_irq_at: Option<u64>,
    irq_asserted: bool,
    last_transfer_ns: Option<u64>,
    wake_nacks_left: u32,
    pub wake_nacks_injected: u32,
    in_write: bool,
    write_buf: Vec<u8>,
    selected_reg: u8,
    read_buf: VecDeque<u8>,
    locality: Locality,
    state: GscState,
    tx: Vec<u8>,
    rx: VecDeque<u8>,
    pub violations: Vec<TpmViolation>,
}

impl GscI2cTpm {
    pub const DEFAULT_ADDR: u8 = 0x50;

    pub fn new(config: GscI2cConfig, engine: Rc<RefCell<Tpm2Engine>>) -> Self {
        let wake_nacks_left = config.wake_nack_count;
        Self {
            config,
            engine,
            pending_irq_at: None,
            irq_asserted: false,
            last_transfer_ns: None,
            wake_nacks_left,
            wake_nacks_injected: 0,
            in_write: false,
            write_buf: Vec::new(),
            selected_reg: 0,
            read_buf: VecDeque::new(),
            locality: Locality::Inactive,
            state: GscState::Idle,
            tx: Vec::new(),
            rx: VecDeque::new(),
            violations: Vec::new(),
        }
    }

    pub fn take_violations(&mut self) -> Vec<TpmViolation> {
        std::mem::take(&mut self.violations)
    }

    fn schedule_ready_irq(&mut self, now_ns: u64) {
        if self.config.irq_pin.is_some() {
            if self.config.irq_delay_ns == 0 {
                self.irq_asserted = true;
                self.pending_irq_at = None;
            } else {
                self.irq_asserted = false;
                self.pending_irq_at = Some(now_ns + self.config.irq_delay_ns);
            }
        }
    }

    fn check_wake_and_guard(&mut self, is_read: bool, now_ns: u64) -> Result<(), I2cAbort> {
        if self.wake_nacks_left > 0 {
            self.wake_nacks_left -= 1;
            self.wake_nacks_injected += 1;
            self.last_transfer_ns = Some(now_ns);
            return Err(I2cAbort::AddressNack);
        }
        // Enforce post-write guard time when running without a ready IRQ line
        // (matching Linux tpm_tis_i2c_cr50: write -> wait -> read).
        if self.config.irq_pin.is_none()
            && self.config.guard_time_ns > 0
            && let Some(prev) = self.last_transfer_ns
            && now_ns.saturating_sub(prev) < self.config.guard_time_ns
        {
            return Err(I2cAbort::AddressNack);
        }
        if !is_read {
            self.last_transfer_ns = Some(now_ns);
        }
        Ok(())
    }

    fn prepare_read_register(&mut self, reg: u8) {
        self.selected_reg = reg;
        self.read_buf.clear();
        match reg {
            GSC_REG_ACCESS => {
                self.locality = match self.locality {
                    Locality::Requested { reads: 0 } => Locality::Active,
                    Locality::Requested { reads } => Locality::Requested { reads: reads - 1 },
                    state => state,
                };
                let mut v = GSC_ACCESS_VALID;
                if self.locality == Locality::Active {
                    v |= GSC_ACCESS_ACTIVE_LOCALITY;
                }
                self.read_buf.push_back(v);
            }
            GSC_REG_STS => {
                let burst = self.current_burst();
                let sts0 = match self.state {
                    GscState::Idle => GSC_STS_VALID,
                    GscState::Ready => {
                        let mut s = GSC_STS_VALID | GSC_STS_COMMAND_READY;
                        let expect = match command_len(&self.tx) {
                            None => true,
                            Some(exp) => self.tx.len() < exp,
                        };
                        if expect {
                            s |= GSC_STS_EXPECT;
                        }
                        s
                    }
                    GscState::Executing { .. } => GSC_STS_VALID,
                    GscState::ResponseReady => {
                        let mut s = GSC_STS_VALID;
                        if !self.rx.is_empty() {
                            s |= GSC_STS_DATA_AVAIL;
                        }
                        s
                    }
                };
                self.read_buf.push_back(sts0);
                self.read_buf.push_back((burst & 0xff) as u8);
                self.read_buf.push_back((burst >> 8) as u8);
                self.read_buf.push_back(0);
            }
            GSC_REG_DATA_FIFO => {
                // Drain bytes directly from `self.rx` during read_byte().
            }
            GSC_REG_DID_VID => {
                self.read_buf.extend(self.config.did_vid.to_le_bytes());
            }
            _ => {}
        }
    }

    fn current_burst(&self) -> u16 {
        let cap = self.config.burst_size.clamp(2, GSC_MAX_BURST as u16);
        match self.state {
            GscState::ResponseReady if !self.rx.is_empty() => {
                let min_hdr = cap.max(10);
                (self.rx.len().min(usize::from(min_hdr))) as u16
            }
            _ => cap,
        }
    }

    fn commit_write(&mut self, now_ns: u64) {
        self.in_write = false;
        let data = std::mem::take(&mut self.write_buf);
        if data.is_empty() {
            return;
        }
        let reg = data[0];
        let payload = &data[1..];
        if payload.is_empty() {
            self.prepare_read_register(reg);
            self.schedule_ready_irq(now_ns);
            return;
        }

        match reg {
            GSC_REG_ACCESS => {
                let b = payload[0];
                if b & GSC_ACCESS_REQUEST_USE != 0 && self.locality == Locality::Inactive {
                    self.locality = Locality::Requested {
                        reads: self.config.locality_grant_reads,
                    };
                }
                if b & GSC_ACCESS_ACTIVE_LOCALITY != 0 {
                    self.locality = Locality::Inactive;
                    self.state = GscState::Idle;
                    self.tx.clear();
                    self.rx.clear();
                }
            }
            GSC_REG_STS => {
                let b = payload[0];
                if b & GSC_STS_COMMAND_READY != 0 {
                    self.state = GscState::Ready;
                    self.tx.clear();
                    self.rx.clear();
                }
                if b & GSC_STS_GO != 0 {
                    if self.config.exec_delay_ns == 0 {
                        let resp = self.engine.borrow_mut().execute(&self.tx);
                        self.tx.clear();
                        self.rx = VecDeque::from(resp);
                        self.state = GscState::ResponseReady;
                    } else {
                        self.state = GscState::Executing {
                            done_at_ns: now_ns + self.config.exec_delay_ns,
                        };
                    }
                }
            }
            GSC_REG_DATA_FIFO => {
                let max_allowed = usize::from(self.current_burst().saturating_sub(1));
                if payload.len() > max_allowed {
                    self.violations.push(TpmViolation::GscBurstExceeded {
                        written: payload.len(),
                        max_allowed,
                    });
                }
                self.tx.extend_from_slice(payload);
            }
            _ => {}
        }
        self.schedule_ready_irq(now_ns);
    }
}

impl I2cSlave for GscI2cTpm {
    fn address(&self) -> u8 {
        self.config.address
    }

    fn start(&mut self, is_read: bool, now_ns: u64) -> Result<u64, I2cAbort> {
        self.tick(now_ns);
        if self.in_write {
            self.commit_write(now_ns);
        }
        self.check_wake_and_guard(is_read, now_ns)?;
        if !is_read {
            self.in_write = true;
            self.write_buf.clear();
            self.irq_asserted = false;
            self.pending_irq_at = None;
        }
        Ok(0)
    }

    fn write_byte(&mut self, byte: u8, _now_ns: u64) -> Result<u64, I2cAbort> {
        self.write_buf.push(byte);
        Ok(0)
    }

    fn read_byte(&mut self, now_ns: u64) -> Result<(u8, u64), I2cAbort> {
        self.tick(now_ns);
        let b = if self.selected_reg == GSC_REG_DATA_FIFO {
            self.rx.pop_front().unwrap_or(0xff)
        } else {
            self.read_buf.pop_front().unwrap_or(0xff)
        };
        Ok((b, 0))
    }

    fn stop(&mut self, now_ns: u64) {
        self.tick(now_ns);
        if self.in_write {
            self.commit_write(now_ns);
        }
    }

    fn tick(&mut self, now_ns: u64) {
        if let Some(t) = self.pending_irq_at
            && now_ns >= t
        {
            self.irq_asserted = true;
            self.pending_irq_at = None;
        }
        if let GscState::Executing { done_at_ns } = self.state
            && now_ns >= done_at_ns
        {
            let resp = self.engine.borrow_mut().execute(&self.tx);
            self.tx.clear();
            self.rx = VecDeque::from(resp);
            self.state = GscState::ResponseReady;
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        let mut earliest = self.pending_irq_at;
        if let GscState::Executing { done_at_ns } = self.state {
            earliest = Some(earliest.map_or(done_at_ns, |e| e.min(done_at_ns)));
        }
        earliest
    }

    fn irq_asserted(&self) -> bool {
        self.irq_asserted
    }

    fn irq_pin(&self) -> Option<u16> {
        self.config.irq_pin
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tpm::engine::Tpm2Config;
    use femu_i2c::I2cBus;

    #[test]
    fn gsc_wake_nack_guard_time_and_did_vid_over_i2c_bus() {
        let engine = Rc::new(RefCell::new(Tpm2Engine::new(Tpm2Config::default())));
        let gsc = Rc::new(RefCell::new(GscI2cTpm::new(
            GscI2cConfig {
                wake_nack_count: 1,
                guard_time_ns: 2_500_000,
                ..GscI2cConfig::default()
            },
            engine,
        )));

        let mut bus = I2cBus::new();
        bus.attach_shared(gsc.clone());
        let addr = GscI2cTpm::DEFAULT_ADDR;

        // First write NACKs (waking from sleep).
        assert_eq!(bus.start(addr, false, 0), Err(I2cAbort::AddressNack));
        // Immediate retry violates 2.5 ms guard time.
        assert_eq!(
            bus.start(addr, false, 1_000_000),
            Err(I2cAbort::AddressNack)
        );
        // After 2.5 ms guard time, register-select write succeeds.
        let t = 3_000_000;
        assert_eq!(bus.start(addr, false, t), Ok(0));
        assert_eq!(bus.write_byte(addr, GSC_REG_DID_VID, t), Ok(0));
        bus.stop(addr, t);

        // Immediate read after write violates 2.5 ms guard time.
        assert_eq!(bus.start(addr, true, t), Err(I2cAbort::AddressNack));

        // After 2.5 ms guard time, read succeeds.
        let t_read = t + 2_500_000;
        assert_eq!(bus.start(addr, true, t_read), Ok(0));
        let mut buf = [0u8; 4];
        for b in &mut buf {
            *b = bus.read_byte(addr, t_read).unwrap().0;
        }
        bus.stop(addr, t_read);
        assert_eq!(u32::from_le_bytes(buf), 0x0028_1ae0);
        assert_eq!(gsc.borrow().wake_nacks_injected, 1);
    }
}
