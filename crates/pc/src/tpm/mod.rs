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

const TPM_ORD_EXTEND: u32 = 0x14;
const TPM_ORD_PCR_READ: u32 = 0x15;
const TPM_ORD_STARTUP: u32 = 0x99;
const BAD_INDEX: u32 = 2;
const BAD_PARAMETER: u32 = 3;
const BAD_ORDINAL: u32 = 10;
const BAD_PARAM_SIZE: u32 = 25;
const BAD_TAG: u32 = 30;
const INVALID_POSTINIT: u32 = 38;
const TPM_ORD_GET_CAPABILITY: u32 = 0x65;
const TPM_CAP_FLAG: u32 = 4;
const TPM_CAP_FLAG_PERMANENT: u32 = 0x108;
const TPM_CAP_FLAG_VOLATILE: u32 = 0x109;

/// Minimal TPM 1.2 TIS MMIO device at `0xFED4_0000`.
pub struct TpmTis {
    did_vid: u32,
    // Static PCR bank only. Dynamic launch and locality policy are not modelled.
    pcrs: Option<[[u8; 20]; 16]>,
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
            pcrs: None,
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
            if self.rx.is_empty() && !self.command_complete() {
                sts |= STS_EXPECT;
            }
        }
        if !self.rx.is_empty() {
            sts |= STS_DATA_AVAIL;
        }
        sts
    }

    /// Whether the whole command, as sized by its header, has arrived.
    fn command_complete(&self) -> bool {
        let size = self
            .tx
            .get(2..6)
            .and_then(|s| s.try_into().ok())
            .map(u32::from_be_bytes);
        size.is_some_and(|size| self.tx.len() >= size as usize)
    }

    fn execute_command(&mut self) {
        let (status, body) = match self.dispatch() {
            Ok(body) => (0, body),
            Err(status) => (status, Vec::new()),
        };
        self.rx.clear();
        self.tx.clear();
        let total = (10 + body.len()) as u32;
        self.rx.extend([0x00, 0xc4]);
        self.rx.extend(total.to_be_bytes());
        self.rx.extend(status.to_be_bytes());
        self.rx.extend(body);
    }

    fn dispatch(&mut self) -> Result<Vec<u8>, u32> {
        let command = self.tx.as_slice();
        if command.len() < 10
            || u32::from_be_bytes(command[2..6].try_into().unwrap()) as usize != command.len()
        {
            return Err(BAD_PARAM_SIZE);
        }
        if command[..2] != [0, 0xc1] {
            return Err(BAD_TAG);
        }
        let ordinal = u32::from_be_bytes(command[6..10].try_into().unwrap());
        match ordinal {
            TPM_ORD_STARTUP if command[10..] == [0, 1] => {
                if self.pcrs.is_some() {
                    return Err(INVALID_POSTINIT);
                }
                self.pcrs = Some([[0; 20]; 16]);
                Ok(Vec::new())
            }
            TPM_ORD_STARTUP => Err(BAD_PARAMETER),
            TPM_ORD_EXTEND | TPM_ORD_PCR_READ => {
                if command.len() != if ordinal == TPM_ORD_EXTEND { 34 } else { 14 } {
                    return Err(BAD_PARAM_SIZE);
                }
                let index = u32::from_be_bytes(command[10..14].try_into().unwrap());
                let bank = self.pcrs.as_mut().ok_or(INVALID_POSTINIT)?;
                let pcr = bank.get_mut(index as usize).ok_or(BAD_INDEX)?;
                if ordinal == TPM_ORD_EXTEND {
                    *pcr = sha1(&[pcr.as_slice(), &command[14..]].concat());
                }
                Ok(pcr.to_vec())
            }
            TPM_ORD_GET_CAPABILITY
                if command.len() == 22 && command[14..18] == 4u32.to_be_bytes() =>
            {
                Self::capability(command)
            }
            TPM_ORD_GET_CAPABILITY => Err(BAD_PARAM_SIZE),
            _ => Err(BAD_ORDINAL),
        }
    }

    /// Permanent and volatile flags of an enabled, activated, unowned TPM.
    fn capability(command: &[u8]) -> Result<Vec<u8>, u32> {
        let word = |at: usize| {
            command
                .get(at..at + 4)
                .and_then(|s| s.try_into().ok())
                .map(u32::from_be_bytes)
        };
        // TPM_STRUCTURE_TAG then the flags, all clear.
        let flags: Vec<u8> = match (word(10), word(18)) {
            (Some(TPM_CAP_FLAG), Some(TPM_CAP_FLAG_PERMANENT)) => {
                [&[0x00, 0x1f][..], &[0; 20]].concat()
            }
            (Some(TPM_CAP_FLAG), Some(TPM_CAP_FLAG_VOLATILE)) => {
                [&[0x00, 0x20][..], &[0; 5]].concat()
            }
            _ => return Err(BAD_PARAMETER),
        };
        Ok([&(flags.len() as u32).to_be_bytes()[..], &flags].concat())
    }
}

impl Device for TpmTis {
    fn reset(&mut self) {
        *self = Self::new(self.did_vid);
    }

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
            // TIS 1.3 interface capability: interface version 1.3 (TPM 1.2).
            0x014 => 2 << 28 | 0xff,
            // Interface type 0xf: a TIS 1.2 FIFO; the capability says which.
            0x030 => 0xffff_ffff,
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
            0x014..=0x017 => Some("intf_capability".into()),
            0x024 => Some("fifo".into()),
            0x030..=0x033 => Some("interface_id".into()),
            0xf00..=0xf03 => Some("did_vid".into()),
            0xf04 => Some("rid".into()),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(tpm: &mut TpmTis, command: &[u8]) -> Vec<u8> {
        tpm.write(0x18, Width::B1, u64::from(STS_COMMAND_READY));
        for (i, byte) in command.iter().enumerate() {
            assert_ne!(tpm.read(0x18, Width::B1) as u32 & STS_EXPECT, 0, "byte {i}");
            tpm.write(0x24, Width::B1, u64::from(*byte));
        }
        // The whole command is in: the TPM expects no more.
        assert_eq!(tpm.read(0x18, Width::B1) as u32 & STS_EXPECT, 0);
        tpm.write(0x18, Width::B1, u64::from(STS_TPM_GO));
        let mut response = Vec::new();
        while tpm.read(0x18, Width::B1) as u32 & STS_DATA_AVAIL != 0 {
            response.push(tpm.read(0x24, Width::B1) as u8);
        }
        response
    }

    #[test]
    fn get_capability_returns_permanent_flags() {
        let mut tpm = TpmTis::new(0x0000_104a);
        // TIS 1.2 interface reporting TPM 1.2.
        assert_eq!(tpm.read(0x30, Width::B4) & 0xf, 0xf);
        assert_eq!(tpm.read(0x14, Width::B4) >> 28 & 7, 2);
        let command = [
            0x00, 0xc1, 0x00, 0x00, 0x00, 0x16, 0x00, 0x00, 0x00, 0x65, // header
            0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x01, 0x08,
        ];
        let response = send(&mut tpm, &command);
        assert_eq!(response.len(), 10 + 4 + 22);
        assert_eq!(&response[6..10], &[0; 4]);
        assert_eq!(&response[10..16], &[0, 0, 0, 22, 0x00, 0x1f]);
    }
}
