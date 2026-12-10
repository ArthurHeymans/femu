//! TPM 1.2 legacy TIS device and strict TPM 2.0 (TIS, CRB, I2C GSC) models.

pub mod crb;
pub mod engine;
pub mod event_log;
pub mod i2c;
pub mod tis;

use std::collections::VecDeque;

use femu_bus::{Device, Width};

pub use crb::{CrbMode, CrbState, Tpm2Crb, Tpm2CrbConfig};
pub use engine::{
    PCR_COUNT, PcrExtendRecord, TPM_ALG_SHA1, TPM_ALG_SHA256, TPM_RC_CANCELED, TPM_RC_COMMAND_CODE,
    TPM_RC_FAILURE, TPM_RC_INITIALIZE, TPM_RC_RETRY, TPM_RC_SIZE, TPM_RC_SUCCESS, TPM_RC_TESTING,
    TPM_RC_VALUE, TPM_ST_NO_SESSIONS, TPM_ST_SESSIONS, TPM2_CC_GET_CAPABILITY, TPM2_CC_GET_RANDOM,
    TPM2_CC_PCR_EXTEND, TPM2_CC_PCR_READ, TPM2_CC_SELF_TEST, TPM2_CC_STARTUP, Tpm2Config,
    Tpm2Engine, Tpm2Faults, sha1, sha256,
};
pub use event_log::{
    ReplayedEventLog, build_prepopulated_tpm2_log, parse_tpm2_log_area, replay_tcg2_event_log,
};
pub use i2c::{GscI2cConfig, GscI2cTpm};
pub use tis::{Tpm2Tis, Tpm2TisConfig, TpmViolation};

// ============================================================================
// Legacy TPM 1.2 TIS MMIO device (preserved for x61 / existing callers)
// ============================================================================

const ACCESS_ESTABLISHMENT: u8 = 1 << 0;
const ACCESS_REQUEST_USE: u8 = 1 << 1;
const ACCESS_ACTIVE_LOCALITY: u8 = 1 << 5;
const ACCESS_VALID: u8 = 1 << 7;

const STS_EXPECT: u32 = 1 << 3;
const STS_DATA_AVAIL: u32 = 1 << 4;
const STS_TPM_GO: u32 = 1 << 5;
const STS_COMMAND_READY: u32 = 1 << 6;
const STS_VALID: u32 = 1 << 7;

/// Minimal TPM 1.2 TIS MMIO device at `0xFED4_0000`.
pub struct TpmTis {
    did_vid: u32,
    access: u8,
    command_ready: bool,
    tx: Vec<u8>,
    rx: VecDeque<u8>,
}

impl TpmTis {
    pub const BASE: u64 = 0xfed4_0000;
    pub const LEN: u64 = 0x5000;

    pub fn new(did_vid: u32) -> Self {
        Self {
            did_vid,
            access: ACCESS_VALID | ACCESS_ESTABLISHMENT,
            command_ready: false,
            tx: Vec::new(),
            rx: VecDeque::new(),
        }
    }

    fn status(&self) -> u32 {
        let mut sts = STS_VALID | (0x0040 << 8); // burstCount = 64
        if self.command_ready {
            sts |= STS_COMMAND_READY;
            if self.rx.is_empty() {
                sts |= STS_EXPECT;
            }
        }
        if !self.rx.is_empty() {
            sts |= STS_DATA_AVAIL;
        }
        sts
    }

    fn execute_command(&mut self) {
        // Parse TPM 1.2 ordinal (big-endian u32 at offset 6) if present.
        let ordinal = self
            .tx
            .get(6..10)
            .and_then(|s| s.try_into().ok())
            .map(u32::from_be_bytes)
            .unwrap_or(0);
        self.tx.clear();
        self.rx.clear();

        // Standard 10-byte TPM 1.2 header: tag=0x00c4, size, returnCode=0 (TPM_SUCCESS).
        let extra: usize = match ordinal {
            0x0000_0014 => 20, // TPM_ORD_Extend returns 20-byte SHA-1 digest
            _ => 0,
        };
        let total = (10 + extra) as u32;
        self.rx.extend([0x00, 0xc4]);
        self.rx.extend(total.to_be_bytes());
        self.rx.extend(0u32.to_be_bytes());
        self.rx.extend(std::iter::repeat_n(0u8, extra));
    }
}

impl Device for TpmTis {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let reg = offset & 0xfff;
        let val = match reg {
            0x000 => u64::from(self.access),
            0x018 => u64::from(self.status()),
            0x019 => u64::from(self.status() >> 8),
            0x01a => u64::from(self.status() >> 16),
            0x01b => u64::from(self.status() >> 24),
            0x024 => {
                let mut out = 0u64;
                for i in 0..width.bytes() {
                    let b = self.rx.pop_front().unwrap_or(0xff);
                    out |= u64::from(b) << (i * 8);
                }
                return out & width.mask();
            }
            0xf00 => u64::from(self.did_vid),
            0xf04 => 0,
            _ => 0,
        };
        val & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let reg = offset & 0xfff;
        match reg {
            0x000 => {
                let b = value as u8;
                if b & ACCESS_REQUEST_USE != 0 {
                    self.access |= ACCESS_ACTIVE_LOCALITY;
                }
                if b & ACCESS_ACTIVE_LOCALITY != 0 {
                    self.access &= !ACCESS_ACTIVE_LOCALITY;
                }
            }
            0x018 => {
                let v = value as u32;
                if v & STS_COMMAND_READY != 0 {
                    self.command_ready = true;
                    self.tx.clear();
                    self.rx.clear();
                }
                if v & STS_TPM_GO != 0 {
                    self.execute_command();
                }
            }
            0x024 => {
                for i in 0..width.bytes() {
                    self.tx.push(((value >> (i * 8)) & 0xff) as u8);
                }
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & 0xfff {
            0x000 => Some("access".into()),
            0x018..=0x01b => Some("sts".into()),
            0x024 => Some("fifo".into()),
            0xf00..=0xf03 => Some("did_vid".into()),
            0xf04 => Some("rid".into()),
            _ => None,
        }
    }
}
