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
    events: Rc<RefCell<Vec<String>>>,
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
            events: Rc::default(),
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

    /// Logs decoded requests to `events` instead of a list of its own, for a
    /// board whose chipset cannot reach the interface to drain it.
    pub fn with_events(mut self, events: Rc<RefCell<Vec<String>>>) -> Self {
        self.events = events;
        self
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
        self.events.borrow_mut().push(format!(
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
        self.events.take()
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

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum SioLock {
    #[default]
    Locked,
    /// The first `0xa5` of two has arrived.
    HalfOpen,
    Unlocked,
}

/// The index port of an ASPEED Super I/O and its password lock: `0xa5` twice
/// unlocks, `0xaa` locks.
#[derive(Default)]
struct SioPort {
    lock: SioLock,
    index: u8,
    ldn: u8,
}

/// What the data port of an unlocked Super I/O reaches.
enum SioReg {
    /// The logical device number, index 7.
    Ldn,
    /// Below index 0x30, shared by all logical devices.
    Global(u8),
    Device {
        ldn: u8,
        index: u8,
    },
}

impl SioPort {
    fn write_index(&mut self, byte: u8) {
        self.lock = match (self.lock, byte) {
            (SioLock::Locked, 0xa5) => SioLock::HalfOpen,
            (SioLock::HalfOpen, 0xa5) => SioLock::Unlocked,
            (SioLock::Locked | SioLock::HalfOpen, _) | (SioLock::Unlocked, 0xaa) => SioLock::Locked,
            (SioLock::Unlocked, index) => {
                self.index = index;
                SioLock::Unlocked
            }
        };
    }

    /// The selected register, or `None` while locked.
    fn selected(&self) -> Option<SioReg> {
        (self.lock == SioLock::Unlocked).then_some(match self.index {
            0x07 => SioReg::Ldn,
            index @ ..0x30 => SioReg::Global(index),
            index => SioReg::Device {
                ldn: self.ldn,
                index,
            },
        })
    }
}

/// ASPEED AST2700 Super I/O configuration port (`0x2E`/`0x2F` or `0x4E`/`0x4F`).
///
/// Unlock sequence: write `0xA5` twice to the index port; lock with `0xAA`.
pub struct Ast2700Sio {
    port: SioPort,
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
            port: SioPort::default(),
            global,
            ldn_regs,
        }
    }
}

impl Device for Ast2700Sio {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let value = match offset {
            0 => self.port.index,
            1 => match self.port.selected() {
                Some(SioReg::Ldn) => self.port.ldn,
                Some(SioReg::Global(index)) => self.global[usize::from(index)],
                Some(SioReg::Device { ldn, index }) => self
                    .ldn_regs
                    .get(usize::from(ldn))
                    .map_or(0xff, |regs| regs[usize::from(index)]),
                None => 0xff,
            },
            _ => 0xff,
        };
        u64::from(value)
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            0 => self.port.write_index(byte),
            1 => match self.port.selected() {
                Some(SioReg::Ldn) => self.port.ldn = byte,
                // The chip ID is read-only.
                Some(SioReg::Global(0x20 | 0x21)) | None => {}
                Some(SioReg::Global(index)) => self.global[usize::from(index)] = byte,
                Some(SioReg::Device { ldn, index }) => {
                    if let Some(regs) = self.ldn_regs.get_mut(usize::from(ldn)) {
                        regs[usize::from(index)] = byte;
                    }
                }
            },
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0 => "ast2700_sio_idx".into(),
            1 => format!(
                "ast2700_sio_ldn{:#04x}[{:#04x}]",
                self.port.ldn, self.port.index
            ),
            _ => return None,
        })
    }
}

use std::cell::RefCell;
use std::collections::{BTreeMap, VecDeque};
use std::rc::Rc;

use crate::Ilpc2Ahb;
use femu_bus::Latch;
use femu_pci::{CMD_MEM_ENABLE, Header, Identity, PciEndpoint, PcieFunction};

/// KCS status register bits (IPMI 2.0 §9.2).
const KCS_OBF: u8 = 1 << 0;
const KCS_STATE_IDLE: u8 = 0 << 6;
const KCS_STATE_READ: u8 = 1 << 6;
const KCS_STATE_WRITE: u8 = 2 << 6;
const KCS_STATE_ERROR: u8 = 3 << 6;
const MSI_OEM_SKU_SELECTOR: u8 = 0x10;
const AST_SCU_REV_LOW: u16 = 0x0303;

/// Converts an AST2500/AST2600 PCI revision byte (e.g. `0x41` = A1, `0x51` = A1)
/// into the `SCU7C` silicon revision word (`0x0401_0303`, `0x0501_0303`).
const fn ast_scu_rev(revision: u8) -> u32 {
    let [hi, lo] = AST_SCU_REV_LOW.to_be_bytes();
    u32::from_be_bytes([revision / 0x10, revision % 0x10, hi, lo])
}

/// KCS control codes written to the command port.
const KCS_CMD_GET_STATUS_ABORT: u8 = 0x60;
const KCS_CMD_WRITE_START: u8 = 0x61;
const KCS_CMD_WRITE_END: u8 = 0x62;
const KCS_CMD_READ: u8 = 0x68;

/// Static identity exposed by an emulated ASPEED BMC over IPMI KCS.
#[derive(Debug, Clone)]
pub struct BmcIdentity {
    pub manufacturer: String,
    pub product: String,
    pub part_number: String,
    pub serial: String,
    /// Device revision byte returned by Get Device ID (bit 7 = provides SDR).
    pub device_rev: u8,
    /// Firmware revision `[major, minor]` returned by Get Device ID.
    pub fw_rev: [u8; 2],
    /// 3-byte IANA manufacturer ID returned by Get Device ID (little-endian).
    pub manufacturer_id: [u8; 3],
    /// 2-byte product ID returned by Get Device ID (little-endian).
    pub product_id: [u8; 2],
    /// Optional OEM SKU reply (NetFn `0x28`, Cmd `0x23`, selector `0x10`).
    pub msi_sku: Option<String>,
    /// Optional OEM NetFn `0x2e` reply payload (e.g. Tyan OEM queries).
    pub oem_netfn_2e: Option<Vec<u8>>,
    /// 16-byte system GUID returned by Get System GUID (`NetFn 0x06, Cmd 0x37`).
    pub guid: [u8; 16],
}

/// Builds a minimal valid IPMI FRU 1.0 binary (common header + board + product info areas).
fn build_fru_image(id: &BmcIdentity) -> Vec<u8> {
    fn push_type_len_ascii(buf: &mut Vec<u8>, s: &str) {
        let bytes = s.as_bytes();
        let n = bytes.len().min(63);
        buf.push(0xc0 | (n as u8)); // 8-bit ASCII + Latin 1
        buf.extend_from_slice(&bytes[..n]);
    }

    fn finalize_area(mut area: Vec<u8>) -> Vec<u8> {
        area.push(0xc1); // end-of-fields sentinel
        // Pad so total length (including trailing checksum byte) is a multiple of 8.
        while !(area.len() + 1).is_multiple_of(8) {
            area.push(0);
        }
        let len_8 = ((area.len() + 1) / 8) as u8;
        area[1] = len_8;
        let sum: u8 = area.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        area.push(sum.wrapping_neg());
        area
    }

    // Board Info Area
    let mut board = vec![
        0x01, // format version 1
        0x00, // length in 8-byte multiples (patched)
        0x19, // language code: English
        0x00, 0x00, 0x00, // mfg date/time (unspecified)
    ];
    push_type_len_ascii(&mut board, &id.manufacturer);
    push_type_len_ascii(&mut board, &id.product);
    push_type_len_ascii(&mut board, &id.serial);
    push_type_len_ascii(&mut board, &id.part_number);
    push_type_len_ascii(&mut board, "FRU1");
    let board = finalize_area(board);

    // Product Info Area
    let mut product = vec![
        0x01, // format version 1
        0x00, // length (patched)
        0x19, // language code: English
    ];
    push_type_len_ascii(&mut product, &id.manufacturer);
    push_type_len_ascii(&mut product, &id.product);
    push_type_len_ascii(&mut product, &id.part_number);
    push_type_len_ascii(&mut product, "1.0");
    push_type_len_ascii(&mut product, &id.serial);
    push_type_len_ascii(&mut product, "ASSET001");
    push_type_len_ascii(&mut product, "FRU1");
    let product = finalize_area(product);

    let board_off_8 = 1u8; // offset 8
    let prod_off_8 = board_off_8 + (board.len() / 8) as u8;
    let mut header = [0x01u8, 0, 0, board_off_8, prod_off_8, 0, 0, 0];
    let hsum: u8 = header[..7].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    header[7] = hsum.wrapping_neg();

    let mut fru = Vec::with_capacity(8 + board.len() + product.len());
    fru.extend_from_slice(&header);
    fru.extend_from_slice(&board);
    fru.extend_from_slice(&product);
    fru
}

fn ipmi_cmd_name(netfn: u8, cmd: u8) -> &'static str {
    match (netfn, cmd) {
        (0x00, 0x01) => "GetChassisStatus",
        (0x00, 0x06) => "SetPowerRestorePolicy",
        (0x00, 0x08) => "SetSystemBootOptions",
        (0x00, 0x09) => "GetSystemBootOptions",
        (0x04, 0x02) => "PlatformEventMessage",
        (0x06, 0x01) => "GetDeviceId",
        (0x06, 0x04) => "GetSelfTestResults",
        (0x06, 0x06) => "SetAcpiPowerState",
        (0x06, 0x22) => "ResetWatchdogTimer",
        (0x06, 0x24) => "SetWatchdogTimer",
        (0x06, 0x25) => "GetWatchdogTimer",
        (0x06, 0x2e) => "SetBmcGlobalEnables",
        (0x06, 0x2f) => "GetBmcGlobalEnables",
        (0x06, 0x30) => "ClearMessageFlags",
        (0x06, 0x31) => "GetMessageFlags",
        (0x06, 0x35) => "ReadEventMessageBuffer",
        (0x06, 0x37) => "GetSystemGuid",
        (0x0a, 0x10) => "GetFruInventoryAreaInfo",
        (0x0a, 0x11) => "ReadFruData",
        (0x0a, 0x40) => "GetSelInfo",
        (0x0a, 0x44) => "AddSelEntry",
        (0x28, 0x23) => "MsiOemGetSku",
        _ => "Unknown",
    }
}

/// The BMC firmware behind a KCS channel: its state and its IPMI commands.
struct BmcCommands {
    identity: BmcIdentity,
    fru: Vec<u8>,
    watchdog: [u8; 8],
    power_restore_policy: u8,
    sel_record_id: u16,
}

impl BmcCommands {
    fn new(identity: BmcIdentity) -> Self {
        Self {
            fru: build_fru_image(&identity),
            identity,
            watchdog: [0; 8],
            power_restore_policy: 0x02, // always on
            sel_record_id: 1,
        }
    }

    /// Returns the completion code and the response data.
    fn execute(&mut self, netfn: u8, cmd: u8, req: &[u8]) -> (u8, Vec<u8>) {
        let mut resp_data = Vec::new();
        let cc: u8 = match (netfn, cmd) {
            // Get Device ID
            (0x06, 0x01) => {
                resp_data.extend_from_slice(&[
                    0x20, // Device ID
                    self.identity.device_rev,
                    self.identity.fw_rev[0],
                    self.identity.fw_rev[1],
                    0x02, // IPMI v2.0
                    0xbf, // Additional device support
                ]);
                resp_data.extend_from_slice(&self.identity.manufacturer_id);
                resp_data.extend_from_slice(&self.identity.product_id);
                0x00
            }
            // Get Self Test Results
            (0x06, 0x04) => {
                resp_data.extend_from_slice(&[0x55, 0x00]);
                0x00
            }
            // Set ACPI Power State
            (0x06, 0x06) => 0x00,
            // Reset Watchdog Timer
            (0x06, 0x22) => 0x00,
            // Set Watchdog Timer
            (0x06, 0x24) => {
                for (dst, &src) in self.watchdog.iter_mut().zip(req.iter()) {
                    *dst = src;
                }
                0x00
            }
            // Get Watchdog Timer
            (0x06, 0x25) => {
                resp_data.extend_from_slice(&self.watchdog);
                0x00
            }
            // Set / Get BMC Global Enables (SEL enabled, no IRQ)
            (0x06, 0x2e) => 0x00,
            (0x06, 0x2f) => {
                resp_data.push(0x08); // System Event Logging enabled
                0x00
            }
            // Clear / Get Message Flags
            (0x06, 0x30) => 0x00,
            (0x06, 0x31) => {
                resp_data.push(0x00);
                0x00
            }
            // Get System GUID
            (0x06, 0x37) => {
                resp_data.extend_from_slice(&self.identity.guid);
                0x00
            }
            // Set Power Restore Policy
            (0x00, 0x06) => {
                if let Some(&pol) = req.first()
                    && pol <= 2
                {
                    self.power_restore_policy = pol;
                }
                resp_data.push(1 << self.power_restore_policy.min(2));
                0x00
            }
            // Get Chassis Status
            (0x00, 0x01) => {
                resp_data.extend_from_slice(&[0x01 | ((self.power_restore_policy & 3) << 5), 0, 0]);
                0x00
            }
            // Get System Boot Options (IPMI 2.0 §28.13)
            (0x00, 0x09) => {
                let param = req.first().copied().unwrap_or(0) & 0x7f;
                match param {
                    0 => resp_data.extend_from_slice(&[0x01, 0x00, 0x00]),
                    _ => resp_data.extend_from_slice(&[0x01, param, 0x00, 0x00, 0x00, 0x00, 0x00]),
                }
                0x00
            }
            // Get FRU Inventory Area Info (FRU ID 0 present)
            (0x0a, 0x10) => {
                let fru_id = req.first().copied().unwrap_or(0);
                if fru_id == 0 {
                    let len = self.fru.len() as u16;
                    resp_data.extend_from_slice(&[len as u8, (len >> 8) as u8, 0x00]);
                    0x00
                } else {
                    0xcb // requested sensor/data/record not present
                }
            }
            // Read FRU Data
            (0x0a, 0x11) => {
                let fru_id = req.first().copied().unwrap_or(0);
                if fru_id != 0 || req.len() < 4 {
                    0xcb
                } else {
                    let off = u16::from_le_bytes([req[1], req[2]]) as usize;
                    let cnt = usize::from(req[3]);
                    if off >= self.fru.len() {
                        0xc9
                    } else {
                        let end = (off + cnt).min(self.fru.len());
                        let slice = &self.fru[off..end];
                        resp_data.push(slice.len() as u8);
                        resp_data.extend_from_slice(slice);
                        0x00
                    }
                }
            }
            // Get SEL Info
            (0x0a, 0x40) => {
                resp_data.extend_from_slice(&[
                    0x51, // SEL v1.5
                    0x00, 0x00, // entries
                    0x00, 0x10, // free space
                    0, 0, 0, 0, // add ts
                    0, 0, 0, 0,    // erase ts
                    0x02, // op support
                ]);
                0x00
            }
            // Add SEL Entry
            (0x0a, 0x44) => {
                let id = self.sel_record_id;
                self.sel_record_id = self.sel_record_id.wrapping_add(1).max(1);
                resp_data.extend_from_slice(&id.to_le_bytes());
                0x00
            }
            // Platform Event Message
            (0x04, 0x02) => 0x00,
            // MSI OEM SKU query (NetFn 0x28, Cmd 0x23, selector 0x10)
            (0x28, 0x23) => {
                if req.first().copied() == Some(MSI_OEM_SKU_SELECTOR)
                    && let Some(sku) = &self.identity.msi_sku
                {
                    resp_data.extend_from_slice(sku.as_bytes());
                    resp_data.push(0);
                    0x00
                } else {
                    0xc1 // invalid command
                }
            }
            // OEM NetFn 0x2e (e.g. Tyan M.2 Gen3 query)
            (0x2e, _) => {
                if let Some(reply) = &self.identity.oem_netfn_2e {
                    resp_data.extend_from_slice(reply);
                    0x00
                } else {
                    0xc1
                }
            }
            _ => 0xc1, // invalid command
        };
        (cc, resp_data)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ast2600KcsPhase {
    Idle,
    WriteData,
    WriteEnd,
    Read,
    Error,
}

/// IPMI 2.0 KCS I/O channel (maps `[base .. base + spacing + 1]`).
///
/// Data register is at offset `0`; status/command register is at offset `spacing`.
pub struct Ast2600Kcs {
    base_port: u16,
    spacing: u64,
    bmc: BmcCommands,
    phase: Ast2600KcsPhase,
    obf: bool,
    data_out: u8,
    rx_buf: Vec<u8>,
    tx_queue: VecDeque<u8>,
    events: Rc<RefCell<Vec<String>>>,
}

impl Ast2600Kcs {
    pub fn new(
        base_port: u16,
        spacing: u16,
        identity: BmcIdentity,
        events: Rc<RefCell<Vec<String>>>,
    ) -> Self {
        Self {
            base_port,
            spacing: u64::from(spacing),
            bmc: BmcCommands::new(identity),
            phase: Ast2600KcsPhase::Idle,
            obf: false,
            data_out: 0,
            rx_buf: Vec::new(),
            tx_queue: VecDeque::new(),
            events,
        }
    }

    fn status(&self) -> u8 {
        let state = match self.phase {
            Ast2600KcsPhase::Idle => KCS_STATE_IDLE,
            Ast2600KcsPhase::WriteData | Ast2600KcsPhase::WriteEnd => KCS_STATE_WRITE,
            Ast2600KcsPhase::Read => KCS_STATE_READ,
            Ast2600KcsPhase::Error => KCS_STATE_ERROR,
        };
        let obf = if self.obf { KCS_OBF } else { 0 };
        state | obf
    }

    fn dispatch_request(&mut self) {
        if self.rx_buf.len() < 2 {
            self.phase = Ast2600KcsPhase::Error;
            return;
        }
        let netfn_lun = self.rx_buf[0];
        let netfn = netfn_lun >> 2;
        let lun = netfn_lun & 3;
        let cmd = self.rx_buf[1];
        let req = &self.rx_buf[2..];

        let (cc, resp_data) = self.bmc.execute(netfn, cmd, req);

        let name = ipmi_cmd_name(netfn, cmd);
        self.events.borrow_mut().push(format!(
            "IPMI kcs={:#x} netfn={netfn:#04x} cmd={cmd:#04x}({name}) req={req:02x?} => cc={cc:#04x} resp_len={}",
            self.base_port,
            resp_data.len()
        ));

        self.tx_queue.clear();
        self.tx_queue.push_back(((netfn | 1) << 2) | lun);
        self.tx_queue.push_back(cmd);
        self.tx_queue.push_back(cc);
        self.tx_queue.extend(resp_data);

        self.phase = Ast2600KcsPhase::Read;
        if let Some(first) = self.tx_queue.pop_front() {
            self.data_out = first;
            self.obf = true;
        }
    }
}

impl Device for Ast2600Kcs {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        if offset == self.spacing {
            return u64::from(self.status());
        }
        if offset == 0 {
            let b = self.data_out;
            self.obf = false;
            return u64::from(b);
        }
        0xff
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let b = value as u8;
        if offset == self.spacing {
            // Command write
            match b {
                KCS_CMD_GET_STATUS_ABORT => {
                    self.rx_buf.clear();
                    self.tx_queue.clear();
                    self.phase = Ast2600KcsPhase::Idle;
                    self.data_out = 0x00;
                    self.obf = true;
                }
                KCS_CMD_WRITE_START => {
                    self.rx_buf.clear();
                    self.tx_queue.clear();
                    self.phase = Ast2600KcsPhase::WriteData;
                    self.obf = false;
                }
                KCS_CMD_WRITE_END => {
                    self.phase = Ast2600KcsPhase::WriteEnd;
                    self.obf = false;
                }
                _ => {
                    self.phase = Ast2600KcsPhase::Error;
                }
            }
        } else if offset == 0 {
            // Data write
            match self.phase {
                Ast2600KcsPhase::WriteData => {
                    self.rx_buf.push(b);
                    self.obf = false;
                }
                Ast2600KcsPhase::WriteEnd => {
                    self.rx_buf.push(b);
                    self.dispatch_request();
                }
                Ast2600KcsPhase::Read => {
                    if b == KCS_CMD_READ {
                        if let Some(next) = self.tx_queue.pop_front() {
                            self.data_out = next;
                            self.obf = true;
                        } else {
                            self.phase = Ast2600KcsPhase::Idle;
                            self.data_out = 0x00; // dummy end byte
                            self.obf = true;
                        }
                    } else {
                        self.phase = Ast2600KcsPhase::Error;
                    }
                }
                _ => {}
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        if offset == self.spacing {
            Some(format!("kcs[{:#x}].sts", self.base_port))
        } else if offset == 0 {
            Some(format!("kcs[{:#x}].data", self.base_port))
        } else {
            None
        }
    }
}

fn scu_offset(addr: u32) -> Option<u64> {
    addr.checked_sub(0x1e6e_2000)
        .filter(|&offset| offset < 0x200)
        .map(u64::from)
}

/// ASPEED AST2500 Super I/O (`0x2e`/`0x2f`) supporting unlock (`0xa5, 0xa5`),
/// lock (`0xaa`), LDN 2 (SUART1), and LDN `0x0d` (iLPC2AHB).
pub struct Ast2500SuperIo {
    port: SioPort,
    regs: BTreeMap<(u8, u8), u8>,
    /// What was written through iLPC2AHB where no register is behind it.
    ahb: BTreeMap<u32, u32>,
    bmc: Option<Ilpc2Ahb>,
}

impl Default for Ast2500SuperIo {
    fn default() -> Self {
        let mut regs = BTreeMap::new();
        // Global chip ID (AST2500)
        regs.insert((0, 0x20), 0x25);
        regs.insert((0, 0x21), 0x00);
        // LDN 2 (SUART1): active, base 0x3f8, IRQ 4
        regs.insert((2, 0x30), 0x01);
        regs.insert((2, 0x60), 0x03);
        regs.insert((2, 0x61), 0xf8);
        regs.insert((2, 0x70), 0x04);
        let mut ahb = BTreeMap::new();
        // SCU00 unlocked status & AST2500 A1 silicon rev
        ahb.insert(0x1e6e_2000, 0x0000_0001);
        ahb.insert(0x1e6e_207c, 0x0401_0303);
        Self {
            port: SioPort::default(),
            regs,
            ahb,
            bmc: None,
        }
    }
}

impl Ast2500SuperIo {
    /// The Super I/O of a BMC that runs next to the host. iLPC2AHB reaches its
    /// registers, and writes stop when the BMC locks it.
    pub fn wired(bmc: Ilpc2Ahb) -> Self {
        Self {
            ahb: BTreeMap::new(),
            bmc: Some(bmc),
            ..Self::default()
        }
    }

    /// HICRB bit 6 stops writes through the bridge, not reads.
    fn ilpc2ahb_disabled(&self) -> bool {
        self.bmc.as_ref().is_some_and(|bmc| bmc.disabled.get())
    }

    fn ilpc2ahb_reg(&self, index: u8) -> u8 {
        self.regs.get(&(0x0d, index)).copied().unwrap_or(0)
    }

    /// The width of an access, from the length in `0xf8` (3 is reserved), or
    /// none while the host has the bridge disabled.
    fn ilpc2ahb_width(&self) -> Option<Width> {
        if self.ilpc2ahb_reg(0x30) & 1 == 0 {
            return None;
        }
        match self.ilpc2ahb_reg(0xf8) & 3 {
            0 => Some(Width::B1),
            1 => Some(Width::B2),
            2 => Some(Width::B4),
            _ => None,
        }
    }

    fn ahb_word(&self, addr: u32) -> u32 {
        match (&self.bmc, scu_offset(addr)) {
            (Some(bmc), Some(offset)) => bmc.scu.borrow_mut().read(offset, Width::B4) as u32,
            _ => self.ahb.get(&(addr & !3)).copied().unwrap_or(0),
        }
    }

    /// Reads `width` bytes at naturally aligned `addr`, into the low bytes of the result.
    fn ahb_read(&self, addr: u32, width: Width) -> u32 {
        let bytes = width.bytes() as u32;
        self.ahb_word(addr) >> (8 * (addr & 3)) & u32::MAX >> (32 - 8 * bytes)
    }

    /// Writes the low `width` bytes of `val` to naturally aligned `addr`.
    fn ahb_write(&mut self, addr: u32, width: Width, val: u32) {
        if let (Some(bmc), Some(offset)) = (&self.bmc, scu_offset(addr)) {
            bmc.scu.borrow_mut().write(offset, width, u64::from(val));
            return;
        }
        let bytes = width.bytes() as u32;
        let shift = 8 * (addr & 3);
        let lanes = u32::MAX >> (32 - 8 * bytes) << shift;
        let word = if lanes == u32::MAX {
            val
        } else {
            self.ahb_word(addr) & !lanes | val << shift & lanes
        };
        self.ahb.insert(addr & !3, word);
    }

    fn ilpc2ahb_addr(&self) -> u32 {
        let b3 = u32::from(*self.regs.get(&(0x0d, 0xf0)).unwrap_or(&0));
        let b2 = u32::from(*self.regs.get(&(0x0d, 0xf1)).unwrap_or(&0));
        let b1 = u32::from(*self.regs.get(&(0x0d, 0xf2)).unwrap_or(&0));
        let b0 = u32::from(*self.regs.get(&(0x0d, 0xf3)).unwrap_or(&0));
        (b3 << 24) | (b2 << 16) | (b1 << 8) | b0
    }

    fn ilpc2ahb_data(&self) -> u32 {
        let b3 = u32::from(*self.regs.get(&(0x0d, 0xf4)).unwrap_or(&0));
        let b2 = u32::from(*self.regs.get(&(0x0d, 0xf5)).unwrap_or(&0));
        let b1 = u32::from(*self.regs.get(&(0x0d, 0xf6)).unwrap_or(&0));
        let b0 = u32::from(*self.regs.get(&(0x0d, 0xf7)).unwrap_or(&0));
        (b3 << 24) | (b2 << 16) | (b1 << 8) | b0
    }

    fn set_ilpc2ahb_data(&mut self, val: u32) {
        self.regs.insert((0x0d, 0xf4), (val >> 24) as u8);
        self.regs.insert((0x0d, 0xf5), (val >> 16) as u8);
        self.regs.insert((0x0d, 0xf6), (val >> 8) as u8);
        self.regs.insert((0x0d, 0xf7), val as u8);
    }
}

impl Device for Ast2500SuperIo {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        if offset == 0 {
            return u64::from(self.port.index);
        }
        let key = match self.port.selected() {
            None => return 0xff,
            Some(SioReg::Ldn) => return u64::from(self.port.ldn),
            Some(SioReg::Global(0x20)) => return 0x25,
            Some(SioReg::Device {
                ldn: 0x0d,
                index: 0xfe,
            }) => {
                if let Some(width) = self.ilpc2ahb_width() {
                    let addr = self.ilpc2ahb_addr();
                    if addr.is_multiple_of(width.bytes() as u32) {
                        self.set_ilpc2ahb_data(self.ahb_read(addr, width));
                    }
                }
                return 0;
            }
            // Bit 7 tells whether the address fits the length, bit 6 whether
            // the BMC disabled the bridge.
            Some(SioReg::Device {
                ldn: 0x0d,
                index: 0xf8,
            }) => {
                let aligned = self
                    .ilpc2ahb_width()
                    .is_some_and(|width| self.ilpc2ahb_addr().is_multiple_of(width.bytes() as u32));
                return u64::from(
                    self.ilpc2ahb_reg(0xf8) & 0x3f
                        | u8::from(self.ilpc2ahb_disabled()) << 6
                        | u8::from(aligned) << 7,
                );
            }
            Some(SioReg::Global(index)) => (0, index),
            Some(SioReg::Device { ldn, index }) => (ldn, index),
        };
        u64::from(self.regs.get(&key).copied().unwrap_or(0))
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let b = value as u8;
        if offset == 0 {
            self.port.write_index(b);
            return;
        }
        let key = match self.port.selected() {
            None => return,
            Some(SioReg::Ldn) => {
                self.port.ldn = b;
                return;
            }
            Some(SioReg::Global(index)) => (0, index),
            Some(SioReg::Device { ldn, index }) => (ldn, index),
        };
        self.regs.insert(key, b);
        if key == (0x0d, 0xfe)
            && b == 0xcf
            && !self.ilpc2ahb_disabled()
            && let Some(width) = self.ilpc2ahb_width()
        {
            let addr = self.ilpc2ahb_addr();
            if addr.is_multiple_of(width.bytes() as u32) {
                self.ahb_write(addr, width, self.ilpc2ahb_data());
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(if offset == 0 {
            "ast2500_sio_idx".into()
        } else {
            format!(
                "ast2500_sio[ldn={:#x},reg={:#04x}]",
                self.port.ldn, self.port.index
            )
        })
    }
}

/// ASPEED AST2600 Super I/O (`0x2E`/`0x2F`) for COM1/KCS decode configuration.
pub struct Ast2600SuperIo {
    port: SioPort,
    global: [u8; 256],
    ldns: [[u8; 256]; 32],
}

impl Default for Ast2600SuperIo {
    fn default() -> Self {
        let mut sio = Self {
            port: SioPort::default(),
            global: [0; 256],
            ldns: [[0; 256]; 32],
        };
        // AST2600 Super I/O chip ID at 0x20/0x21 (0x2600).
        sio.global[0x20] = 0x26;
        sio.global[0x21] = 0x00;
        // LDN 2 (SUART1 / COM1): active, base 0x3f8, IRQ 4.
        sio.ldns[2][0x30] = 0x01;
        sio.ldns[2][0x60] = 0x03;
        sio.ldns[2][0x61] = 0xf8;
        sio.ldns[2][0x70] = 0x04;
        sio
    }
}

impl Device for Ast2600SuperIo {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        if offset == 0 {
            return u64::from(self.port.index);
        }
        u64::from(match self.port.selected() {
            Some(SioReg::Ldn) => self.port.ldn,
            Some(SioReg::Global(index)) => self.global[usize::from(index)],
            Some(SioReg::Device { ldn, index }) => self
                .ldns
                .get(usize::from(ldn))
                .map_or(0xff, |regs| regs[usize::from(index)]),
            None => 0xff,
        })
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let b = value as u8;
        if offset == 0 {
            self.port.write_index(b);
            return;
        }
        match self.port.selected() {
            Some(SioReg::Ldn) => self.port.ldn = b,
            Some(SioReg::Global(index)) => self.global[usize::from(index)] = b,
            Some(SioReg::Device { ldn, index }) => {
                if let Some(regs) = self.ldns.get_mut(usize::from(ldn)) {
                    regs[usize::from(index)] = b;
                }
            }
            None => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(if offset == 0 {
            "ast2600_sio.idx".into()
        } else {
            "ast2600_sio.data".into()
        })
    }
}

/// ASPEED AST2500/AST2600 PCIe VGA controller (`1a03:2000`) implementing [`PciEndpoint`].
///
/// Board code attaches this behind a root port (or AST1150 bridge) without leaking
/// BMC-specific VGA state into SoC code.
pub struct AstVga {
    pci: AstVgaConfig,
    mmio: AstVgaMmio,
    fb: AstVgaFb,
}

struct AstVgaConfig {
    func: PcieFunction,
    ssid_unlocked: bool,
}

impl Device for AstVgaConfig {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.func.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset == 0x80 {
            self.ssid_unlocked = value as u32 == 0xaa1a_03aa;
        }
        if offset == 0x2c && self.ssid_unlocked {
            self.func.header.subsystem.set(value as u32);
            return;
        }
        self.func.write(offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("ast_vga_cfg[{offset:#x}]"))
    }
}

struct AstVgaMmio {
    regs: Latch<0x2_0000>,
    scu_rev: u32,
    crtc_idx: u8,
    crtc: [u8; 256],
    seq_idx: u8,
    seq: [u8; 256],
    vsync_toggle: bool,
}

impl Device for AstVgaMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        match offset {
            0x44 | 0x3c4 => u64::from(self.seq_idx),
            0x45 | 0x3c5 => u64::from(self.seq[self.seq_idx as usize]),
            0x54 | 0x3d4 => u64::from(self.crtc_idx),
            0x55 | 0x3d5 => u64::from(self.crtc[self.crtc_idx as usize]),
            0x5a | 0x3da => {
                self.vsync_toggle = !self.vsync_toggle;
                if self.vsync_toggle { 0x09 } else { 0x00 }
            }
            0xf004 => u64::from(self.scu_rev),
            _ => self.regs.read(offset, width),
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match offset {
            0x44 | 0x3c4 => self.seq_idx = value as u8,
            0x45 | 0x3c5 => self.seq[self.seq_idx as usize] = value as u8,
            0x54 | 0x3d4 => self.crtc_idx = value as u8,
            0x55 | 0x3d5 => self.crtc[self.crtc_idx as usize] = value as u8,
            _ => self.regs.write(offset, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("ast_vga_mmio[{offset:#x}]"))
    }
}

/// Sparse 4 KiB page-backed framebuffer covering the full 16 MiB BAR0 window.
struct AstVgaFb {
    len: u64,
    pages: BTreeMap<u64, Box<[u8; 4096]>>,
}

impl AstVgaFb {
    fn new(len: u64) -> Self {
        Self {
            len,
            pages: BTreeMap::new(),
        }
    }
}

impl Device for AstVgaFb {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut out = 0u64;
        for i in 0..width.bytes() {
            let addr = offset + i;
            if addr >= self.len {
                continue;
            }
            let b = self
                .pages
                .get(&(addr >> 12))
                .map_or(0, |page| page[(addr & 0xfff) as usize]);
            out |= u64::from(b) << (8 * i);
        }
        out
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        for i in 0..width.bytes() {
            let addr = offset + i;
            if addr >= self.len {
                continue;
            }
            let page = self
                .pages
                .entry(addr >> 12)
                .or_insert_with(|| Box::new([0u8; 4096]));
            page[(addr & 0xfff) as usize] = (value >> (8 * i)) as u8;
        }
    }

    fn name(&self, _offset: u64) -> Option<String> {
        Some("ast_vga_fb".into())
    }
}

impl AstVga {
    const FB_BAR_LEN: u64 = 16 * 1024 * 1024;
    const MMIO_BAR_LEN: u64 = 128 * 1024;

    pub fn new(revision: u8) -> Self {
        let mut func = PcieFunction::new(Identity {
            vendor: 0x1a03,
            device: 0x2000,
            revision,
            class: 0x03_00_00,
            header_type: 0x00,
        });
        func.header.set_mmio_bar(0, Self::FB_BAR_LEN as u32);
        func.header.set_mmio_bar(1, Self::MMIO_BAR_LEN as u32);
        func.header.interrupt_pin.set(1);

        let mut crtc = [0u8; 256];
        crtc[0x80] = 0xa8; // unlocked
        crtc[0xaa] = 0x01; // 16 MiB VRAM window
        crtc[0xd0] = 0xc0; // BMC + READY
        crtc[0xd1] = 0x01; // DRAM init done

        Self {
            pci: AstVgaConfig {
                func,
                ssid_unlocked: false,
            },
            mmio: AstVgaMmio {
                regs: Latch::default(),
                scu_rev: ast_scu_rev(revision),
                crtc_idx: 0,
                crtc,
                seq_idx: 0,
                seq: [0; 256],
                vsync_toggle: false,
            },
            fb: AstVgaFb::new(Self::FB_BAR_LEN),
        }
    }

    pub fn ast2600() -> Self {
        Self::new(0x51)
    }

    /// The picture of a 32-bpp graphics mode, as width, height and RGBA.
    pub fn screen(&self) -> Option<(u32, u32, Vec<u8>)> {
        let crtc = |index: usize| u32::from(self.mmio.crtc[index]);
        // Standard VGA CRTC fields with the ASPEED extension bits.
        let width = ((crtc(0x01) | (crtc(0xac) & 0x04) << 6) + 1) * 8;
        let height = (crtc(0x12)
            | (crtc(0x07) & 0x02) << 7
            | (crtc(0x07) & 0x40) << 3
            | (crtc(0xae) & 0x02) << 9)
            + 1;
        let pitch = (crtc(0x13) | (crtc(0xb0) & 0x3f) << 8) * 8;
        let start = (crtc(0x0d) | crtc(0x0c) << 8 | (crtc(0xaf) & 0x7f) << 16) * 4;
        if width < 640 || height < 400 || pitch < width * 4 {
            return None;
        }
        let mut rgba = vec![0; width as usize * height as usize * 4];
        for (y, row) in rgba.chunks_exact_mut(width as usize * 4).enumerate() {
            let line = u64::from(start) + y as u64 * u64::from(pitch);
            for (x, pixel) in row.as_chunks_mut::<4>().0.iter_mut().enumerate() {
                let at = line + x as u64 * 4;
                *pixel = match self.fb.pages.get(&(at >> 12)) {
                    Some(page) => {
                        let at = (at & 0xfff) as usize;
                        [page[at + 2], page[at + 1], page[at], 0xff]
                    }
                    None => [0, 0, 0, 0xff],
                };
            }
        }
        Some((width, height, rgba))
    }

    /// Creates an AST1150 PCIe-to-PCI bridge (`1a03:1150`) suitable as an upstream bridge for [`AstVga`].
    pub fn ast1150_bridge() -> PcieFunction {
        let mut br = PcieFunction::new(Identity {
            vendor: 0x1a03,
            device: 0x1150,
            revision: 0x05,
            class: 0x06_04_00,
            header_type: 0x01,
        });
        br.header.configure_type1_bridge();
        br
    }
}

impl PciEndpoint for AstVga {
    fn label(&self) -> &'static str {
        "ast_vga"
    }

    fn config(&self) -> &Header {
        &self.pci.func.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        if self.pci.func.header.command.get() & CMD_MEM_ENABLE == 0 {
            return Vec::new();
        }
        let mut out = Vec::new();
        let b0 = u64::from(self.pci.func.header.bar[0].get() & !0xf);
        if b0 != 0 {
            out.push((0, b0, Self::FB_BAR_LEN));
        }
        let b1 = u64::from(self.pci.func.header.bar[1].get() & !0xf);
        if b1 != 0 {
            out.push((1, b1, Self::MMIO_BAR_LEN));
        }
        out
    }

    fn bar_device_for(&mut self, bar: u8) -> Option<&mut dyn Device> {
        match bar {
            0 => Some(&mut self.fb),
            1 => Some(&mut self.mmio),
            _ => None,
        }
    }

    fn as_any(&self) -> &(dyn std::any::Any + 'static) {
        self
    }

    fn as_any_mut(&mut self) -> &mut (dyn std::any::Any + 'static) {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kcs_roundtrip(kcs: &mut Ast2600Kcs, spacing: u64, msg: &[u8]) -> Vec<u8> {
        kcs.write(spacing, Width::B1, u64::from(KCS_CMD_WRITE_START));
        for &b in &msg[..msg.len() - 1] {
            kcs.write(0, Width::B1, u64::from(b));
        }
        kcs.write(spacing, Width::B1, u64::from(KCS_CMD_WRITE_END));
        kcs.write(0, Width::B1, u64::from(*msg.last().unwrap()));

        let mut out = Vec::new();
        loop {
            let sts = kcs.read(spacing, Width::B1) as u8;
            if (sts & 0xc0) == KCS_STATE_READ {
                assert_ne!(sts & KCS_OBF, 0);
                out.push(kcs.read(0, Width::B1) as u8);
                kcs.write(0, Width::B1, u64::from(KCS_CMD_READ));
            } else {
                assert_eq!(sts & 0xc0, KCS_STATE_IDLE);
                let _ = kcs.read(0, Width::B1);
                break;
            }
        }
        out
    }

    #[test]
    fn kcs_handles_device_id_fru_and_msi_sku() {
        let events = Rc::new(RefCell::new(Vec::new()));
        let id = BmcIdentity {
            manufacturer: "MSI".into(),
            product: "MS-S378".into(),
            part_number: "S4056X171RAU12".into(),
            serial: "FEMU-S4056-0001".into(),
            device_rev: 0x81,
            fw_rev: [0x02, 0x01],
            manufacturer_id: [0x7e, 0x00, 0x00],
            product_id: [0x00, 0x26],
            msi_sku: Some("S4056X171RAU12".into()),
            oem_netfn_2e: None,
            guid: [
                0x53, 0x34, 0x30, 0x35, 0x36, 0x00, 0x40, 0x00, 0x80, 0x00, 0xfe, 0xed, 0xfa, 0xce,
                0x40, 0x56,
            ],
        };
        let mut kcs = Ast2600Kcs::new(0xca2, 1, id, Rc::clone(&events));

        // Get Device ID (NetFn 0x06, Cmd 0x01)
        let resp = kcs_roundtrip(&mut kcs, 1, &[0x06 << 2, 0x01]);
        assert_eq!(resp[0], 0x07 << 2);
        assert_eq!(resp[1], 0x01);
        assert_eq!(resp[2], 0x00); // CC = OK

        // MSI OEM SKU (NetFn 0x28, Cmd 0x23, selector 0x10)
        let sku = kcs_roundtrip(&mut kcs, 1, &[0x28 << 2, 0x23, 0x10]);
        assert_eq!(sku[2], 0x00);
        assert!(sku[3..].starts_with(b"S4056X171RAU12"));

        // FRU Inventory Area Info + Read
        let info = kcs_roundtrip(&mut kcs, 1, &[0x0a << 2, 0x10, 0x00]);
        assert_eq!(info[2], 0x00);
        let size = u16::from_le_bytes([info[3], info[4]]);
        assert!(size >= 16);

        assert_eq!(events.borrow().len(), 3);
    }

    #[test]
    fn ast_vga_backs_full_16mib_framebuffer_sparsely() {
        let mut vga = AstVga::ast2600();
        let fb = vga.bar_device_for(0).unwrap();
        // Write across a 4 KiB boundary above the old 4 MiB truncation limit.
        let off = 15 * 1024 * 1024 + 0xffc;
        fb.write(off, Width::B8, 0x1122_3344_5566_7788);
        assert_eq!(fb.read(off, Width::B8), 0x1122_3344_5566_7788);
        // Out-of-range reads return 0 without panicking.
        assert_eq!(fb.read(16 * 1024 * 1024, Width::B4), 0);
    }
}
