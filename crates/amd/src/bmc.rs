//! Shared BMC / IPMI KCS device model for AMD server SoCs (Zeppelin, Venice).

use femu_bus::{Device, Width};

/// IPMI KCS state machine phase (IPMI 2.0 §9.6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KcsPhase {
    Idle { obf: bool },
    Write,
    WriteLast,
    Read { obf: bool },
    AbortWaitZero,
}

impl Default for KcsPhase {
    fn default() -> Self {
        Self::Idle { obf: false }
    }
}

/// IPMI KCS interface (`0xca2` data, `0xca3` cmd/status).
#[derive(Default)]
pub struct IpmiKcs {
    phase: KcsPhase,
    rx_buf: Vec<u8>,
    tx_buf: Vec<u8>,
    tx_idx: usize,
    trace_events: Vec<String>,
}

impl IpmiKcs {
    fn process_request(&mut self) {
        if self.rx_buf.len() < 2 {
            self.tx_buf = vec![0x00, 0x00, 0xc7];
            self.tx_idx = 0;
            self.phase = KcsPhase::Read { obf: true };
            return;
        }
        let netfn = self.rx_buf[0] >> 2;
        let lun = self.rx_buf[0] & 3;
        let cmd = self.rx_buf[1];
        let payload = &self.rx_buf[2..];
        self.trace_events.push(format!(
            "IPMI KCS req netfn={netfn:#04x} cmd={cmd:#04x} len={}",
            payload.len()
        ));
        let resp_netfn = ((netfn | 1) << 2) | lun;
        self.tx_buf = match (netfn, cmd) {
            // App / Get Device ID
            (0x06, 0x01) => vec![
                resp_netfn, cmd, 0x00, 0x20, 0x01, 0x01, 0x00, 0x02, 0xbf, 0x0a, 0x3c, 0x00, 0x01,
                0x00,
            ],
            // Chassis / Get Chassis Status: power on, restore policy = previous (0x20)
            (0x00, 0x01) => vec![resp_netfn, cmd, 0x00, 0x21, 0x00, 0x00],
            // Storage / Add SEL Entry: return record ID 1
            (0x0a, 0x44) => vec![resp_netfn, cmd, 0x00, 0x01, 0x00],
            // Unmodelled command: generic success with no payload
            _ => vec![resp_netfn, cmd, 0x00],
        };
        self.tx_idx = 0;
        self.phase = KcsPhase::Read { obf: true };
    }

    fn status_byte(&self) -> u8 {
        match self.phase {
            KcsPhase::Idle { obf } => u8::from(obf),
            KcsPhase::Write | KcsPhase::WriteLast | KcsPhase::AbortWaitZero => 2 << 6,
            KcsPhase::Read { obf } => (1 << 6) | u8::from(obf),
        }
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }
}

impl Device for IpmiKcs {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            // Data out (`0xca2`)
            0 => match self.phase {
                KcsPhase::Read { obf: true } if self.tx_idx < self.tx_buf.len() => {
                    let b = self.tx_buf[self.tx_idx];
                    self.tx_idx += 1;
                    // Clear OBF until host acknowledges with READ_BYTE (0x68).
                    self.phase = KcsPhase::Read { obf: false };
                    u64::from(b)
                }
                KcsPhase::Idle { obf: true } => {
                    self.phase = KcsPhase::Idle { obf: false };
                    0x00
                }
                _ => 0x00,
            },
            // Status (`0xca3`): bits 7:6 = state, bit 1 = IBF (0), bit 0 = OBF
            1 => u64::from(self.status_byte()),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let b = value as u8;
        match offset {
            // Data in (`0xca2`)
            0 => match self.phase {
                KcsPhase::AbortWaitZero => {
                    // Abort phase: host writes 0x00 -> BMC enters READ and returns status byte.
                    self.tx_buf = vec![0x00];
                    self.tx_idx = 0;
                    self.phase = KcsPhase::Read { obf: true };
                }
                KcsPhase::Write => {
                    self.rx_buf.push(b);
                }
                KcsPhase::WriteLast => {
                    self.rx_buf.push(b);
                    self.process_request();
                }
                KcsPhase::Read { .. } => {
                    // Host READ_BYTE (0x68) handshake: expose next byte or enter IDLE with dummy.
                    if self.tx_idx < self.tx_buf.len() {
                        self.phase = KcsPhase::Read { obf: true };
                    } else {
                        self.phase = KcsPhase::Idle { obf: true };
                    }
                }
                KcsPhase::Idle { .. } => {}
            },
            // Command (`0xca3`)
            1 => match b {
                0x61 => {
                    // WRITE_START
                    self.rx_buf.clear();
                    self.phase = KcsPhase::Write;
                }
                0x62 => {
                    // WRITE_END: remain in WRITE_STATE until the last data byte arrives.
                    self.phase = KcsPhase::WriteLast;
                }
                0x60 => {
                    // GET_STATUS / ABORT: wait for host to write 0x00 to data port.
                    self.phase = KcsPhase::AbortWaitZero;
                }
                _ => {
                    self.phase = KcsPhase::Idle { obf: false };
                }
            },
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(if offset == 0 {
            "ipmi_kcs_data".into()
        } else {
            "ipmi_kcs_cmd_sts".into()
        })
    }
}
