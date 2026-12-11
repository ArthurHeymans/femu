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

/// How [`IpmiKcs`] responds to unmodelled IPMI commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum KcsUnknownPolicy {
    /// Return completion code `0x00` with no payload (legacy Zeppelin default).
    #[default]
    AcceptEmpty,
    /// Return completion code `0xC1` (Invalid Command) and enable standard App
    /// self-test / global-enables replies (Venice AST2700 BMC).
    RejectInvalid,
}

/// IPMI KCS interface (`0xca2` data, `0xca3` cmd/status).
pub struct IpmiKcs {
    phase: KcsPhase,
    rx_buf: Vec<u8>,
    tx_buf: Vec<u8>,
    tx_idx: usize,
    product_id: u16,
    unknown_policy: KcsUnknownPolicy,
    trace_events: Vec<String>,
}

impl Default for IpmiKcs {
    fn default() -> Self {
        Self {
            phase: KcsPhase::default(),
            rx_buf: Vec::new(),
            tx_buf: Vec::new(),
            tx_idx: 0,
            product_id: 0x0001,
            unknown_policy: KcsUnknownPolicy::AcceptEmpty,
            trace_events: Vec::new(),
        }
    }
}

impl IpmiKcs {
    /// Creates an IPMI KCS controller with the given BMC product ID and unknown-command policy.
    pub fn with_product_id(product_id: u16, unknown_policy: KcsUnknownPolicy) -> Self {
        Self {
            product_id,
            unknown_policy,
            ..Self::default()
        }
    }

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
        let [prod_lo, prod_hi] = self.product_id.to_le_bytes();
        let strict = self.unknown_policy == KcsUnknownPolicy::RejectInvalid;
        self.tx_buf = match (netfn, cmd) {
            // App / Get Device ID
            (0x06, 0x01) => vec![
                resp_netfn, cmd, 0x00, 0x20, 0x01, 0x01, 0x00, 0x02, 0xbf, 0x0a, 0x3c, 0x00,
                prod_lo, prod_hi,
            ],
            // App / Get Self Test Results (0x55 0x00 = no error)
            (0x06, 0x04) if strict => vec![resp_netfn, cmd, 0x00, 0x55, 0x00],
            // App / Get BMC Global Enables
            (0x06, 0x2f) if strict => vec![resp_netfn, cmd, 0x00, 0x09],
            // Chassis / Get Chassis Status: power on, restore policy = previous (0x20)
            (0x00, 0x01) => vec![resp_netfn, cmd, 0x00, 0x21, 0x00, 0x00],
            // Storage / Add SEL Entry: return record ID 1
            (0x0a, 0x44) => vec![resp_netfn, cmd, 0x00, 0x01, 0x00],
            // Unmodelled command
            _ if strict => vec![resp_netfn, cmd, 0xc1],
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

/// ASPEED AST2700 Super I/O configuration port (`0x2E`/`0x2F` or `0x4E`/`0x4F`).
///
/// Unlock sequence: write `0xA5` twice to the index port; lock with `0xAA`.
pub struct Ast2700Sio {
    unlocked: bool,
    unlock_step: u8,
    index: u8,
    ldn: u8,
    global: [u8; 0x30],
    ldn_regs: [[u8; 0x100]; 0x20],
}

impl Default for Ast2700Sio {
    fn default() -> Self {
        let mut global = [0u8; 0x30];
        global[0x20] = 0x27;
        global[0x21] = 0x00;

        let mut ldn_regs = [[0u8; 0x100]; 0x20];
        // LDN 0x02: SUART1 (COM1 0x3F8, IRQ 4)
        ldn_regs[0x02][0x30] = 0x01;
        ldn_regs[0x02][0x60] = 0x03;
        ldn_regs[0x02][0x61] = 0xf8;
        ldn_regs[0x02][0x70] = 0x04;
        // LDN 0x03: SUART2 (COM2 0x2F8, IRQ 3)
        ldn_regs[0x03][0x30] = 0x01;
        ldn_regs[0x03][0x60] = 0x02;
        ldn_regs[0x03][0x61] = 0xf8;
        ldn_regs[0x03][0x70] = 0x03;
        // LDN 0x11: KCS3 (0xCA2 / 0xCA3)
        ldn_regs[0x11][0x30] = 0x01;
        ldn_regs[0x11][0x60] = 0x0c;
        ldn_regs[0x11][0x61] = 0xa2;
        ldn_regs[0x11][0x62] = 0x0c;
        ldn_regs[0x11][0x63] = 0xa3;

        Self {
            unlocked: false,
            unlock_step: 0,
            index: 0,
            ldn: 0,
            global,
            ldn_regs,
        }
    }
}

impl Device for Ast2700Sio {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0 => u64::from(self.index),
            1 => {
                if !self.unlocked {
                    return 0xff;
                }
                let reg = self.index as usize;
                let val = if reg == 0x07 {
                    self.ldn
                } else if reg < 0x30 {
                    self.global[reg]
                } else {
                    let ldn = (self.ldn as usize).min(0x1f);
                    self.ldn_regs[ldn][reg]
                };
                u64::from(val)
            }
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            0 => {
                if !self.unlocked {
                    if byte == 0xa5 {
                        self.unlock_step += 1;
                        if self.unlock_step >= 2 {
                            self.unlocked = true;
                            self.unlock_step = 0;
                        }
                    } else {
                        self.unlock_step = 0;
                    }
                } else if byte == 0xaa {
                    self.unlocked = false;
                    self.unlock_step = 0;
                } else {
                    self.index = byte;
                }
            }
            1 => {
                if !self.unlocked {
                    return;
                }
                let reg = self.index as usize;
                if reg == 0x07 {
                    self.ldn = byte;
                } else if reg < 0x30 {
                    if reg != 0x20 && reg != 0x21 {
                        self.global[reg] = byte;
                    }
                } else {
                    let ldn = (self.ldn as usize).min(0x1f);
                    self.ldn_regs[ldn][reg] = byte;
                }
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0 => "ast2700_sio_idx".into(),
            1 => format!("ast2700_sio_ldn{:#04x}[{:#04x}]", self.ldn, self.index),
            _ => return None,
        })
    }
}
