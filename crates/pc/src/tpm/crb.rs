//! Strict TPM 2.0 CRB (Command Response Buffer) MMIO device.
//!
//! Models both:
//! - Standard PTP CRB (ACPI `TPM2` start method 7, e.g. Intel PTT / QEMU `tpm-crb`):
//!   `LOC_STATE`/`LOC_CTRL` handshake, `CTRL_REQ.cmdReady`/`goIdle`, optional
//!   Intel PTT quirk where buffer registers read 0 while idle, `CTRL_START`
//!   execution delay, and `CTRL_CANCEL` timeout recovery.
//! - ACPI-start firmware TPM (ACPI `TPM2` start method 8, e.g. AMD fTPM):
//!   no locality/idle handshakes, command/response buffers in DRAM (`Ram`),
//!   and the AMD fTPM quirk where `CTRL_RSP_SIZE` is overwritten with the last
//!   response length after each command.

use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Clock, Device, DeviceViolation, DmaContext, MmioPeripheral, Ram, Width};

use super::engine::{TPM_RC_CANCELED, Tpm2Engine};
use super::tis::TpmViolation;

const LOC_STATE: u64 = 0x00;
const LOC_CTRL: u64 = 0x08;
const LOC_STS: u64 = 0x0c;
const INTF_ID_LO: u64 = 0x30;
const INTF_ID_HI: u64 = 0x34;
const CTRL_REQ: u64 = 0x40;
const CTRL_STS: u64 = 0x44;
const CTRL_CANCEL: u64 = 0x48;
const CTRL_START: u64 = 0x4c;
const CTRL_CMD_SIZE: u64 = 0x58;
const CTRL_CMD_LADDR: u64 = 0x5c;
const CTRL_CMD_HADDR: u64 = 0x60;
const CTRL_RSP_SIZE: u64 = 0x64;
const CTRL_RSP_LADDR: u64 = 0x68;
const CTRL_RSP_HADDR: u64 = 0x6c;
const DATA_BUFFER_OFFSET: u64 = 0x80;
const INTERNAL_BUF_LEN: usize = 0x1000 - DATA_BUFFER_OFFSET as usize;

const LOC_STATE_ESTABLISHMENT: u32 = 1 << 0;
const LOC_STATE_ASSIGNED: u32 = 1 << 1;
const LOC_STATE_REG_VALID: u32 = 1 << 7;
const LOC_CTRL_REQUEST_ACCESS: u32 = 1 << 0;
const LOC_CTRL_RELINQUISH: u32 = 1 << 1;
const LOC_STS_GRANTED: u32 = 1 << 0;

const CTRL_REQ_CMD_READY: u32 = 1 << 0;
const CTRL_REQ_GO_IDLE: u32 = 1 << 1;
const CTRL_STS_ERROR: u32 = 1 << 0;
const CTRL_STS_IDLE: u32 = 1 << 1;
const CTRL_START_INVOKE: u32 = 1 << 0;
const CTRL_CANCEL_INVOKE: u32 = 1 << 0;

/// CRB operating mode matching ACPI `TPM2` table `start_method`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrbMode {
    /// Standard CRB (`start_method = 7`): uses locality & `cmdReady`/`goIdle`.
    Crb,
    /// AMD fTPM style (`start_method = 8`): no locality/idle, overwrites `CTRL_RSP_SIZE`.
    AcpiFftpm,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LocalityState {
    Released,
    Requesting { granted_at_ns: u64 },
    Granted,
}

/// Explicit CRB control-area state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrbState {
    Idle,
    BecomingReady { ready_at_ns: u64 },
    Ready,
    Executing { done_at_ns: u64, hung: bool },
    Cancelling,
    Error,
}

/// Configuration for [`Tpm2Crb`].
#[derive(Debug, Clone)]
pub struct Tpm2CrbConfig {
    pub base: u64,
    pub mode: CrbMode,
    /// Command buffer physical address (`None` = internal MMIO at `base + 0x80`).
    pub dram_cmd_addr: Option<u64>,
    /// Response buffer physical address (`None` = internal MMIO at `base + 0x80`).
    pub dram_rsp_addr: Option<u64>,
    /// Buffer size in bytes (capped at 3968 when internal).
    pub buffer_size: u32,
    pub locality_delay_ns: u64,
    pub cmd_ready_delay_ns: u64,
    pub exec_delay_ns: u64,
    /// Intel PTT quirk: buffer address/size registers read 0 while `tpmIdle == 1`.
    pub zero_buffers_when_idle: bool,
    /// AMD fTPM quirk: pre-populate `CTRL_RSP_SIZE` with a prior 10-byte response length
    /// (and write the 10-byte response header to the response buffer).
    pub preseed_last_response: bool,
    /// If true, the next `CTRL_START` hangs until `CTRL_CANCEL` is written.
    pub hang_next_command: bool,
    /// `TPM_INTERFACE_ID[63:32]` (`DID[31:16] | VID[15:0]`, TCG PTP §5.5.2.5).
    pub did_vid: u32,
}

impl Default for Tpm2CrbConfig {
    fn default() -> Self {
        Self {
            base: Tpm2Crb::DEFAULT_BASE,
            mode: CrbMode::Crb,
            dram_cmd_addr: None,
            dram_rsp_addr: None,
            buffer_size: INTERNAL_BUF_LEN as u32,
            locality_delay_ns: 20_000,
            cmd_ready_delay_ns: 40_000,
            exec_delay_ns: 150_000,
            zero_buffers_when_idle: true,
            preseed_last_response: false,
            hang_next_command: false,
            did_vid: 0x001b_15d1,
        }
    }
}

/// Strict TPM 2.0 CRB MMIO device implementing [`MmioPeripheral`].
pub struct Tpm2Crb {
    pub config: Tpm2CrbConfig,
    pub engine: Rc<RefCell<Tpm2Engine>>,
    clock: Clock,
    locality: LocalityState,
    state: CrbState,
    ctrl_cancel: u32,
    cmd_addr: u64,
    cmd_size: u32,
    rsp_addr: u64,
    rsp_size: u32,
    internal_buf: Vec<u8>,
    pub violations: Vec<TpmViolation>,
    pub cancel_count: u32,
}

impl Tpm2Crb {
    pub const DEFAULT_BASE: u64 = 0xfed4_0000;
    pub const LEN: u64 = 0x1000;

    pub fn new(config: Tpm2CrbConfig, engine: Rc<RefCell<Tpm2Engine>>, clock: Clock) -> Self {
        let cmd_addr = config
            .dram_cmd_addr
            .unwrap_or(config.base + DATA_BUFFER_OFFSET);
        let rsp_addr = config
            .dram_rsp_addr
            .unwrap_or(config.base + DATA_BUFFER_OFFSET);
        let buf_size = if config.dram_cmd_addr.is_none() {
            config.buffer_size.min(INTERNAL_BUF_LEN as u32)
        } else {
            config.buffer_size
        };
        let is_acpi = config.mode == CrbMode::AcpiFftpm;
        let rsp_size = if is_acpi && config.preseed_last_response {
            10
        } else {
            buf_size
        };
        let mut internal_buf = vec![0u8; INTERNAL_BUF_LEN];
        if config.dram_rsp_addr.is_none() && is_acpi && config.preseed_last_response {
            let prior = Tpm2Engine::error_response(0);
            internal_buf[..prior.len()].copy_from_slice(&prior);
        }
        let (locality, state) = if is_acpi {
            (LocalityState::Granted, CrbState::Ready)
        } else {
            (LocalityState::Released, CrbState::Idle)
        };
        Self {
            config,
            engine,
            clock,
            locality,
            state,
            ctrl_cancel: 0,
            cmd_addr,
            cmd_size: buf_size,
            rsp_addr,
            rsp_size,
            internal_buf,
            violations: Vec::new(),
            cancel_count: 0,
        }
    }

    pub fn state(&self) -> CrbState {
        self.state
    }

    pub fn control_area(&self) -> u64 {
        self.config.base + CTRL_REQ
    }

    /// Seed the DRAM response buffer with a prior 10-byte TPM response when
    /// `preseed_last_response` is enabled for a DRAM-backed AMD fTPM.
    pub fn seed_dram_if_needed(&self, ram: &mut Ram) {
        if self.config.mode == CrbMode::AcpiFftpm
            && self.config.preseed_last_response
            && let Some(addr) = self.config.dram_rsp_addr
        {
            let prior = Tpm2Engine::error_response(0);
            for (i, &b) in prior.iter().enumerate() {
                ram.write(addr + i as u64, Width::B1, u64::from(b));
            }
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
        if let LocalityState::Requesting { granted_at_ns } = self.locality {
            consider(granted_at_ns);
        }
        match self.state {
            CrbState::BecomingReady { ready_at_ns } => consider(ready_at_ns),
            CrbState::Executing {
                done_at_ns,
                hung: false,
            } => consider(done_at_ns),
            CrbState::Cancelling => consider(self.clock.now()),
            _ => {}
        }
        earliest
    }

    fn advance_timers(&mut self) {
        let now = self.clock.now();
        if let LocalityState::Requesting { granted_at_ns } = self.locality
            && now >= granted_at_ns
        {
            self.locality = LocalityState::Granted;
        }
        if let CrbState::BecomingReady { ready_at_ns } = self.state
            && now >= ready_at_ns
        {
            self.state = CrbState::Ready;
        }
    }

    /// Complete pending CRB command execution (reading/writing DRAM buffers if configured).
    pub fn tick(&mut self, ram: &mut Ram) {
        self.advance_timers();
        let now = self.clock.now();
        match self.state {
            CrbState::Cancelling => {
                self.finish_execution(ram, true);
            }
            CrbState::Executing {
                done_at_ns,
                hung: false,
            } if now >= done_at_ns => {
                self.finish_execution(ram, false);
            }
            _ => {}
        }
    }

    fn finish_execution(&mut self, ram: &mut Ram, cancelled: bool) {
        let resp = if cancelled {
            Tpm2Engine::error_response(TPM_RC_CANCELED)
        } else {
            let cmd = self.read_command_buffer(ram);
            match cmd {
                Some(bytes) => self.engine.borrow_mut().execute(&bytes),
                None => {
                    self.state = CrbState::Error;
                    return;
                }
            }
        };

        let max_rsp = self.rsp_size as usize;
        let write_len = resp.len().min(max_rsp);
        if let Some(dram_rsp) = self.config.dram_rsp_addr {
            for (i, &b) in resp[..write_len].iter().enumerate() {
                ram.write(dram_rsp + i as u64, Width::B1, u64::from(b));
            }
        } else {
            let cap = write_len.min(self.internal_buf.len());
            self.internal_buf[..cap].copy_from_slice(&resp[..cap]);
        }

        if self.config.mode == CrbMode::AcpiFftpm {
            // AMD fTPM overwrites CTRL_RSP_SIZE with the response length.
            self.rsp_size = resp.len() as u32;
        }
        self.state = CrbState::Ready;
    }

    fn read_command_buffer(&mut self, ram: &mut Ram) -> Option<Vec<u8>> {
        let mut hdr = [0u8; 6];
        if let Some(dram_cmd) = self.config.dram_cmd_addr {
            for (i, b) in hdr.iter_mut().enumerate() {
                *b = ram.read(dram_cmd + i as u64, Width::B1) as u8;
            }
        } else {
            hdr.copy_from_slice(&self.internal_buf[..6]);
        }
        let size = u32::from_be_bytes([hdr[2], hdr[3], hdr[4], hdr[5]]) as usize;
        if size < 10 || size > self.cmd_size as usize {
            self.violations.push(TpmViolation::CommandTooLarge {
                transport: "crb",
                size,
                max: self.cmd_size as usize,
            });
            return None;
        }
        let mut cmd = vec![0u8; size];
        if let Some(dram_cmd) = self.config.dram_cmd_addr {
            for (i, b) in cmd.iter_mut().enumerate() {
                *b = ram.read(dram_cmd + i as u64, Width::B1) as u8;
            }
        } else {
            cmd.copy_from_slice(&self.internal_buf[..size]);
        }
        Some(cmd)
    }

    fn is_locality_granted(&self) -> bool {
        self.locality == LocalityState::Granted
    }

    fn is_idle(&self) -> bool {
        matches!(self.state, CrbState::Idle | CrbState::BecomingReady { .. })
    }

    fn is_running(&self) -> bool {
        matches!(
            self.state,
            CrbState::Executing { .. } | CrbState::Cancelling
        )
    }

    fn read_reg32(&self, aligned: u64) -> u32 {
        let hide_bufs = self.config.mode == CrbMode::Crb
            && self.config.zero_buffers_when_idle
            && self.is_idle();
        match aligned {
            LOC_STATE => {
                let mut v = LOC_STATE_REG_VALID | LOC_STATE_ESTABLISHMENT;
                if self.is_locality_granted() {
                    v |= LOC_STATE_ASSIGNED;
                }
                v
            }
            LOC_CTRL => 0,
            LOC_STS => {
                if self.is_locality_granted() {
                    LOC_STS_GRANTED
                } else {
                    0
                }
            }
            INTF_ID_LO => 0x0000_0001, // CRB interface (bits 3:0 = 1)
            // TCG PTP §5.5.2.5: INTF_ID[63:32] holds DID (bits 63:48) and VID (bits 47:32).
            INTF_ID_HI => self.config.did_vid,
            CTRL_REQ => {
                if matches!(self.state, CrbState::BecomingReady { .. }) {
                    CTRL_REQ_CMD_READY
                } else {
                    0
                }
            }
            CTRL_STS => {
                let mut v = 0u32;
                if self.state == CrbState::Error {
                    v |= CTRL_STS_ERROR;
                }
                if self.is_idle() {
                    v |= CTRL_STS_IDLE;
                }
                v
            }
            CTRL_CANCEL => self.ctrl_cancel,
            CTRL_START => u32::from(self.is_running()),
            CTRL_CMD_SIZE => {
                if hide_bufs {
                    0
                } else {
                    self.cmd_size
                }
            }
            CTRL_CMD_LADDR => {
                if hide_bufs {
                    0
                } else {
                    self.cmd_addr as u32
                }
            }
            CTRL_CMD_HADDR => {
                if hide_bufs {
                    0
                } else {
                    (self.cmd_addr >> 32) as u32
                }
            }
            CTRL_RSP_SIZE => {
                if hide_bufs {
                    0
                } else {
                    self.rsp_size
                }
            }
            CTRL_RSP_LADDR => {
                if hide_bufs {
                    0
                } else {
                    self.rsp_addr as u32
                }
            }
            CTRL_RSP_HADDR => {
                if hide_bufs {
                    0
                } else {
                    (self.rsp_addr >> 32) as u32
                }
            }
            _ => 0,
        }
    }
}

impl Device for Tpm2Crb {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.advance_timers();
        if offset >= DATA_BUFFER_OFFSET {
            let start = (offset - DATA_BUFFER_OFFSET) as usize;
            let mut out = 0u64;
            for i in 0..width.bytes() as usize {
                let b = self.internal_buf.get(start + i).copied().unwrap_or(0xff);
                out |= u64::from(b) << (i * 8);
            }
            return out & width.mask();
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let val = self.read_reg32(aligned);
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.advance_timers();
        if offset >= DATA_BUFFER_OFFSET {
            let start = (offset - DATA_BUFFER_OFFSET) as usize;
            for i in 0..width.bytes() as usize {
                if let Some(slot) = self.internal_buf.get_mut(start + i) {
                    *slot = ((value >> (i * 8)) & 0xff) as u8;
                }
            }
            return;
        }
        let aligned = offset & !3;
        let v = (value & width.mask()) as u32;
        let now = self.clock.now();

        match aligned {
            LOC_CTRL => {
                if self.config.mode == CrbMode::AcpiFftpm {
                    self.violations
                        .push(TpmViolation::UnexpectedLocalityOrIdleInAcpiMode { reg: aligned });
                    return;
                }
                if v & LOC_CTRL_REQUEST_ACCESS != 0 {
                    if self.config.locality_delay_ns == 0 {
                        self.locality = LocalityState::Granted;
                    } else {
                        self.locality = LocalityState::Requesting {
                            granted_at_ns: now + self.config.locality_delay_ns,
                        };
                    }
                }
                if v & LOC_CTRL_RELINQUISH != 0 {
                    self.locality = LocalityState::Released;
                }
            }
            CTRL_REQ => {
                if self.config.mode == CrbMode::AcpiFftpm {
                    self.violations
                        .push(TpmViolation::UnexpectedLocalityOrIdleInAcpiMode { reg: aligned });
                    return;
                }
                if !self.is_locality_granted() {
                    self.violations.push(TpmViolation::AccessWithoutLocality {
                        transport: "crb",
                        reg: aligned,
                    });
                    return;
                }
                if self.is_running() {
                    // PTP §6.5.3.6: ignore cmdReady/goIdle writes while a command is executing.
                    return;
                }
                if v & CTRL_REQ_CMD_READY != 0 {
                    if self.config.cmd_ready_delay_ns == 0 {
                        self.state = CrbState::Ready;
                    } else {
                        self.state = CrbState::BecomingReady {
                            ready_at_ns: now + self.config.cmd_ready_delay_ns,
                        };
                    }
                }
                if v & CTRL_REQ_GO_IDLE != 0 {
                    self.state = CrbState::Idle;
                }
            }
            CTRL_CANCEL => {
                self.ctrl_cancel = v;
                if v & CTRL_CANCEL_INVOKE != 0 && matches!(self.state, CrbState::Executing { .. }) {
                    self.cancel_count += 1;
                    if self.config.dram_rsp_addr.is_none() {
                        let resp = Tpm2Engine::error_response(TPM_RC_CANCELED);
                        self.internal_buf[..resp.len()].copy_from_slice(&resp);
                        self.state = CrbState::Ready;
                    } else {
                        self.state = CrbState::Cancelling;
                    }
                }
            }
            CTRL_START => {
                if v & CTRL_START_INVOKE == 0 {
                    return;
                }
                if self.config.mode == CrbMode::Crb {
                    if !self.is_locality_granted() {
                        self.violations.push(TpmViolation::AccessWithoutLocality {
                            transport: "crb",
                            reg: aligned,
                        });
                        return;
                    }
                    if self.is_idle() {
                        self.violations
                            .push(TpmViolation::StartWhileIdle { transport: "crb" });
                        return;
                    }
                }
                if self.is_running() {
                    self.violations
                        .push(TpmViolation::StartWhileBusy { transport: "crb" });
                    return;
                }
                let hung = self.config.hang_next_command;
                if hung {
                    self.config.hang_next_command = false;
                }
                let done_at_ns = now + self.config.exec_delay_ns.max(1);
                self.state = CrbState::Executing { done_at_ns, hung };
            }
            CTRL_RSP_SIZE => {
                self.rsp_size = v;
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let label = match offset {
            LOC_STATE => "loc_state",
            LOC_CTRL => "loc_ctrl",
            LOC_STS => "loc_sts",
            CTRL_REQ => "ctrl_req",
            CTRL_STS => "ctrl_sts",
            CTRL_CANCEL => "ctrl_cancel",
            CTRL_START => "ctrl_start",
            CTRL_CMD_SIZE => "ctrl_cmd_size",
            CTRL_CMD_LADDR => "ctrl_cmd_laddr",
            CTRL_CMD_HADDR => "ctrl_cmd_haddr",
            CTRL_RSP_SIZE => "ctrl_rsp_size",
            CTRL_RSP_LADDR => "ctrl_rsp_laddr",
            CTRL_RSP_HADDR => "ctrl_rsp_haddr",
            o if o >= DATA_BUFFER_OFFSET => "data_buf",
            _ => return None,
        };
        Some(label.into())
    }
}

impl MmioPeripheral for Tpm2Crb {
    fn label(&self) -> &'static str {
        "tpm2_crb"
    }

    fn tick(&mut self, dma: &mut DmaContext<'_>) {
        Tpm2Crb::tick(self, dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        Tpm2Crb::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        Tpm2Crb::take_violations(self)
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
    fn crb_locality_idle_zero_buffers_and_execution() {
        let clock = Clock::new();
        let mut ram = Ram::new(64 * 1024);
        let engine = Rc::new(RefCell::new(Tpm2Engine::new(Tpm2Config::default())));
        let mut crb = Tpm2Crb::new(Tpm2CrbConfig::default(), engine.clone(), clock.clone());

        // While idle, Intel PTT hides buffer addresses.
        assert_eq!(crb.state(), CrbState::Idle);
        assert_eq!(crb.read(CTRL_CMD_SIZE, Width::B4), 0);

        // Request locality.
        crb.write(LOC_CTRL, Width::B4, u64::from(LOC_CTRL_REQUEST_ACCESS));
        clock.advance(20_000);
        assert_ne!(
            crb.read(LOC_STATE, Width::B4) & u64::from(LOC_STATE_ASSIGNED),
            0
        );

        // cmdReady wakes from idle and exposes buffer addresses.
        crb.write(CTRL_REQ, Width::B4, u64::from(CTRL_REQ_CMD_READY));
        assert!(matches!(crb.state(), CrbState::BecomingReady { .. }));
        clock.advance(40_000);
        assert_eq!(
            crb.read(CTRL_REQ, Width::B4) & u64::from(CTRL_REQ_CMD_READY),
            0
        );
        assert_eq!(crb.state(), CrbState::Ready);
        assert_eq!(crb.read(CTRL_CMD_SIZE, Width::B4), INTERNAL_BUF_LEN as u64);

        // Write TPM2_Startup to internal buffer and invoke CTRL_START.
        let mut cmd = [0u8; 12];
        cmd[0..2].copy_from_slice(&TPM_ST_NO_SESSIONS.to_be_bytes());
        cmd[2..6].copy_from_slice(&12u32.to_be_bytes());
        cmd[6..10].copy_from_slice(&TPM2_CC_STARTUP.to_be_bytes());
        for (i, &b) in cmd.iter().enumerate() {
            crb.write(DATA_BUFFER_OFFSET + i as u64, Width::B1, u64::from(b));
        }
        crb.write(CTRL_START, Width::B4, u64::from(CTRL_START_INVOKE));
        assert_eq!(crb.read(CTRL_START, Width::B4), 1);
        // PTP §6.5.3.6: cmdReady / goIdle writes while executing must be ignored.
        crb.write(CTRL_REQ, Width::B4, u64::from(CTRL_REQ_GO_IDLE));
        crb.write(CTRL_REQ, Width::B4, u64::from(CTRL_REQ_CMD_READY));
        assert!(matches!(crb.state(), CrbState::Executing { .. }));
        clock.advance(150_000);
        crb.tick(&mut ram);
        assert_eq!(crb.read(CTRL_START, Width::B4), 0);
        assert_eq!(crb.state(), CrbState::Ready);

        let rc = u32::from_be_bytes([
            crb.read(DATA_BUFFER_OFFSET + 6, Width::B1) as u8,
            crb.read(DATA_BUFFER_OFFSET + 7, Width::B1) as u8,
            crb.read(DATA_BUFFER_OFFSET + 8, Width::B1) as u8,
            crb.read(DATA_BUFFER_OFFSET + 9, Width::B1) as u8,
        ]);
        assert_eq!(rc, 0);
        assert!(engine.borrow().started);
        assert!(crb.take_violations().is_empty());
    }
}
