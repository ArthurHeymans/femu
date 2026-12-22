//! Strict HID-over-I2C slave device (`PNP0C50` / `ACPI0C50`) matching Microsoft
//! HID-over-I2C 1.0 and Linux `drivers/hid/i2c-hid/i2c-hid-core.c` quirks.

use std::cell::Cell;
use std::collections::{BTreeMap, VecDeque};
use std::rc::Rc;

use crate::bus::{I2cAbort, I2cSlave};

const OPCODE_RESET: u8 = 0x01;
const OPCODE_GET_REPORT: u8 = 0x02;
const OPCODE_SET_REPORT: u8 = 0x03;
const OPCODE_SET_POWER: u8 = 0x08;
const POWER_ON: u8 = 0x00;
const POWER_SLEEP: u8 = 0x01;

const REPORT_DESC_REG: u16 = 0x0002;
const INPUT_REG: u16 = 0x0003;
const OUTPUT_REG: u16 = 0x0004;
const COMMAND_REG: u16 = 0x0005;
const DATA_REG: u16 = 0x0006;

/// Fault injection knobs for HID-over-I2C slave testing.
#[derive(Debug, Clone, Default)]
pub struct HidI2cFaults {
    /// NACK the 7-bit address on the first N `start()` calls (probe fault).
    pub nack_probe_count: u32,
    /// NACK the next data byte during a command write.
    pub nack_next_command_data: bool,
    /// Never assert the `0x0000` reset-complete sentinel (causes `ResetAcknowledgement` timeout).
    pub skip_reset_sentinel: bool,
    /// Return a non-zero sentinel `[0x05, 0x00]` instead of `[0x00, 0x00]` after RESET.
    pub bad_reset_sentinel: bool,
    /// Send a malformed/oversized length header (`> max_input_length`) on the next report read.
    pub oversized_next_report: bool,
    /// Require at least this much delay (ns) between `SET_POWER(ON)` and `RESET`,
    /// otherwise NACK `RESET` (models real HID controllers that fail without the 60 ms settle).
    pub require_power_on_delay_ns: u64,
}

/// Configuration for a virtual HID-over-I2C slave device.
#[derive(Debug, Clone)]
pub struct HidI2cConfig {
    pub address: u8,
    pub irq_pin: Option<u16>,
    pub hid_desc_reg: u16,
    pub vendor_id: u16,
    pub product_id: u16,
    pub version_id: u16,
    pub max_input_length: u16,
    pub report_descriptor: Vec<u8>,
    /// Delay (ns) between `RESET` command and asserting the `0x0000` reset-complete sentinel.
    pub reset_delay_ns: u64,
    /// Optional clock-stretching delay (ns) on register reads.
    pub clock_stretch_ns: u64,
    pub faults: HidI2cFaults,
}

/// Combined three-button wheel mouse (Report ID 1) + boot keyboard (Report ID 2).
pub const REPORT_DESC_COMBO_MOUSE_KBD: &[u8] = &[
    // Report ID 1: 3-button wheel mouse (1 byte buttons + dx + dy + wheel = 5 bytes w/ ID)
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05,
    0x81, 0x03, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08,
    0x95, 0x03, 0x81, 0x06, 0xc0, 0xc0, //
    // Report ID 2: standard keyboard (1 byte mod + 1 reserved + 6 keys = 9 bytes w/ ID)
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x02, 0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x03, 0x95, 0x06,
    0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xc0,
];

/// Quirky absolute mouse / touchpad with Report ID 7 and unsigned 16-bit logical range `0..65535`
/// (`LogicalMaximum` encoded as `0x26 0xff 0xff`, requiring unsigned range handling).
pub const REPORT_DESC_QUIRKY_UNSIGNED_ABS_MOUSE: &[u8] = &[
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x07, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05,
    0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x00, 0x00, 0x26, 0xff, 0xff, 0x75, 0x10,
    0x95, 0x02, 0x81, 0x22, 0x05, 0x01, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01,
    0x81, 0x06, 0xc0, 0xc0,
];

impl HidI2cConfig {
    /// Combo Report-ID wheel mouse (ID 1) + keyboard (ID 2) at `address` with `irq_pin`.
    pub fn combo_mouse_keyboard(address: u8, irq_pin: u16, hid_desc_reg: u16) -> Self {
        Self {
            address,
            irq_pin: Some(irq_pin),
            hid_desc_reg,
            vendor_id: 0x04f3,
            product_id: 0x1234,
            version_id: 0x0001,
            max_input_length: 16,
            report_descriptor: REPORT_DESC_COMBO_MOUSE_KBD.to_vec(),
            reset_delay_ns: 5_000_000, // 5 ms delayed reset sentinel
            clock_stretch_ns: 50_000,  // 50 us clock stretching
            faults: HidI2cFaults {
                require_power_on_delay_ns: 50_000_000, // Require >= 50 ms after SET_POWER(ON)
                ..HidI2cFaults::default()
            },
        }
    }

    /// Quirky unsigned 16-bit absolute mouse/touchpad (Report ID 7, 0..65535).
    pub fn quirky_abs_mouse(address: u8, irq_pin: u16, hid_desc_reg: u16) -> Self {
        Self {
            address,
            irq_pin: Some(irq_pin),
            hid_desc_reg,
            vendor_id: 0x06cb,
            product_id: 0xce44,
            version_id: 0x0002,
            max_input_length: 16,
            report_descriptor: REPORT_DESC_QUIRKY_UNSIGNED_ABS_MOUSE.to_vec(),
            reset_delay_ns: 15_000_000, // 15 ms slow reset sentinel
            clock_stretch_ns: 20_000,
            faults: HidI2cFaults::default(),
        }
    }
}

/// Feature payloads exclude both the transport length and the report ID.
pub enum Feature {
    Constant(&'static [u8]),
    Writable(Vec<u8>),
}

/// Virtual HID-over-I2C slave device.
pub struct HidI2cDevice {
    pub config: HidI2cConfig,
    powered_on: bool,
    power_on_at_ns: Option<u64>,
    reset_complete_at_ns: Option<u64>,
    reset_sentinel_pending: bool,
    input_queue: VecDeque<Vec<u8>>,
    features: BTreeMap<u8, Feature>,

    // Per-transaction state
    write_buf: Vec<u8>,
    read_buf: Vec<u8>,
    read_pos: usize,

    // Observable counters for tests
    reports_delivered: Rc<Cell<u64>>,
    reset_count: Rc<Cell<u64>>,
    sleep_count: Rc<Cell<u64>>,
}

impl HidI2cDevice {
    pub fn new(config: HidI2cConfig) -> Self {
        Self {
            config,
            powered_on: false,
            power_on_at_ns: None,
            reset_complete_at_ns: None,
            reset_sentinel_pending: false,
            input_queue: VecDeque::new(),
            features: BTreeMap::new(),
            write_buf: Vec::new(),
            read_buf: Vec::new(),
            read_pos: 0,
            reports_delivered: Rc::new(Cell::new(0)),
            reset_count: Rc::new(Cell::new(0)),
            sleep_count: Rc::new(Cell::new(0)),
        }
    }

    pub fn reports_delivered_counter(&self) -> Rc<Cell<u64>> {
        self.reports_delivered.clone()
    }

    pub fn reset_count_counter(&self) -> Rc<Cell<u64>> {
        self.reset_count.clone()
    }

    pub fn sleep_count_counter(&self) -> Rc<Cell<u64>> {
        self.sleep_count.clone()
    }

    pub fn add_feature(&mut self, id: u8, value: Feature) {
        self.features.insert(id, value);
    }

    pub fn feature(&self, id: u8) -> Option<&[u8]> {
        match self.features.get(&id)? {
            Feature::Constant(bytes) => Some(bytes),
            Feature::Writable(bytes) => Some(bytes),
        }
    }

    pub fn powered_on(&self) -> bool {
        self.powered_on
    }

    /// Queue a raw HID input report payload (excluding the 2-byte I2C-HID length header).
    pub fn push_report(&mut self, payload: Vec<u8>) {
        self.input_queue.push_back(payload);
    }

    /// Queue a key press + release pair for `REPORT_DESC_COMBO_MOUSE_KBD` (Report ID 2).
    pub fn push_combo_key(&mut self, modifiers: u8, keycode: u8) {
        self.input_queue
            .push_back(vec![2, modifiers, 0, keycode, 0, 0, 0, 0, 0]);
        self.input_queue.push_back(vec![2, 0, 0, 0, 0, 0, 0, 0, 0]);
    }

    /// Queue a relative mouse report for `REPORT_DESC_COMBO_MOUSE_KBD` (Report ID 1).
    pub fn push_combo_mouse(&mut self, buttons: u8, dx: i8, dy: i8, wheel: i8) {
        self.input_queue
            .push_back(vec![1, buttons, dx as u8, dy as u8, wheel as u8]);
    }

    /// Queue an absolute mouse report for `REPORT_DESC_QUIRKY_UNSIGNED_ABS_MOUSE` (Report ID 7).
    pub fn push_quirky_abs_mouse(&mut self, buttons: u8, x: u16, y: u16, wheel: i8) {
        let [xl, xh] = x.to_le_bytes();
        let [yl, yh] = y.to_le_bytes();
        self.input_queue
            .push_back(vec![7, buttons, xl, xh, yl, yh, wheel as u8]);
    }

    fn build_hid_descriptor(&self) -> Vec<u8> {
        HidDescriptor {
            report_desc_len: u16::try_from(self.config.report_descriptor.len()).unwrap_or(u16::MAX),
            report_desc_reg: REPORT_DESC_REG,
            input_reg: INPUT_REG,
            max_input_len: self.config.max_input_length,
            output_reg: OUTPUT_REG,
            command_reg: COMMAND_REG,
            data_reg: DATA_REG,
            vendor_id: self.config.vendor_id,
            product_id: self.config.product_id,
            version_id: self.config.version_id,
        }
        .to_bytes()
    }

    fn handle_command(&mut self, arg: u8, opcode: u8, now_ns: u64) -> Result<(), I2cAbort> {
        match opcode {
            OPCODE_SET_POWER => {
                if arg == POWER_ON {
                    self.powered_on = true;
                    self.power_on_at_ns = Some(now_ns);
                } else if arg == POWER_SLEEP {
                    self.powered_on = false;
                    self.reset_sentinel_pending = false;
                    self.reset_complete_at_ns = None;
                    self.sleep_count.set(self.sleep_count.get() + 1);
                }
                Ok(())
            }
            OPCODE_RESET => {
                if self.config.faults.require_power_on_delay_ns > 0 {
                    let elapsed = self.power_on_at_ns.map_or(0, |t| now_ns.saturating_sub(t));
                    if elapsed < self.config.faults.require_power_on_delay_ns {
                        return Err(I2cAbort::DataNack);
                    }
                }
                self.reset_count.set(self.reset_count.get() + 1);
                self.input_queue.clear();
                self.reset_sentinel_pending = false;
                if !self.config.faults.skip_reset_sentinel {
                    if self.config.reset_delay_ns == 0 {
                        self.reset_sentinel_pending = true;
                    } else {
                        self.reset_complete_at_ns =
                            Some(now_ns.saturating_add(self.config.reset_delay_ns));
                    }
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    fn feature_command(buf: &[u8], opcode: u8) -> Option<(u8, &[u8])> {
        let &[lo, hi, arg, op, ref rest @ ..] = buf else {
            return None;
        };
        if u16::from_le_bytes([lo, hi]) != COMMAND_REG || op != opcode || arg >> 4 != 3 {
            return None;
        }
        let (id, rest) = match arg & 0x0f {
            15 => {
                let (&id, tail) = rest.split_first()?;
                (id, tail)
            }
            id => (id, rest),
        };
        let (&[lo, hi], data) = rest.split_first_chunk()?;
        (u16::from_le_bytes([lo, hi]) == DATA_REG).then_some((id, data))
    }

    fn prepare_read_buffer(&mut self) {
        self.read_pos = 0;
        self.read_buf.clear();

        if let Some((id, [])) = Self::feature_command(&self.write_buf, OPCODE_GET_REPORT) {
            if let Some(payload) = self.feature(id) {
                let mut reply = Vec::with_capacity(payload.len() + 3);
                reply.extend_from_slice(&((payload.len() + 3) as u16).to_le_bytes());
                reply.push(id);
                reply.extend_from_slice(payload);
                self.read_buf = reply;
            }
            return;
        }

        if self.write_buf.len() == 2 {
            let reg = u16::from_le_bytes([self.write_buf[0], self.write_buf[1]]);
            if reg == self.config.hid_desc_reg {
                self.read_buf = self.build_hid_descriptor();
                return;
            }
            if reg == REPORT_DESC_REG {
                self.read_buf = self.config.report_descriptor.clone();
                return;
            }
        }

        // Plain input read (no register prefix or INPUT_REG).
        let max_len = usize::from(self.config.max_input_length);
        self.read_buf.resize(max_len, 0);

        if self.reset_sentinel_pending {
            self.reset_sentinel_pending = false;
            if self.config.faults.bad_reset_sentinel {
                self.read_buf[0] = 0x05;
                self.read_buf[1] = 0x00;
            }
            return;
        }

        if let Some(report) = self.input_queue.pop_front() {
            if self.config.faults.oversized_next_report {
                self.config.faults.oversized_next_report = false;
                let bad_len = self.config.max_input_length.saturating_add(32);
                self.read_buf[0..2].copy_from_slice(&bad_len.to_le_bytes());
            } else {
                let copy_len = report.len().min(max_len.saturating_sub(2));
                let total_len = u16::try_from(copy_len.saturating_add(2)).unwrap_or(u16::MAX);
                self.read_buf[0..2].copy_from_slice(&total_len.to_le_bytes());
                self.read_buf[2..2 + copy_len].copy_from_slice(&report[..copy_len]);
                self.reports_delivered.set(self.reports_delivered.get() + 1);
            }
        }
    }
}

const HID_DESCRIPTOR_LEN: u16 = 30;
const HID_I2C_VERSION: u16 = 0x0100;
const HID_DESCRIPTOR_TRAILING_RESERVED: [u8; 4] = [0; 4];

/// Fields of the standard 30-byte HID-over-I2C 1.0 device descriptor.
pub(crate) struct HidDescriptor {
    pub report_desc_len: u16,
    pub report_desc_reg: u16,
    pub input_reg: u16,
    pub max_input_len: u16,
    pub output_reg: u16,
    pub command_reg: u16,
    pub data_reg: u16,
    pub vendor_id: u16,
    pub product_id: u16,
    pub version_id: u16,
}

impl HidDescriptor {
    pub(crate) fn to_bytes(&self) -> Vec<u8> {
        let words = [
            HID_DESCRIPTOR_LEN,
            HID_I2C_VERSION,
            self.report_desc_len,
            self.report_desc_reg,
            self.input_reg,
            self.max_input_len,
            self.output_reg,
            0,
            self.command_reg,
            self.data_reg,
            self.vendor_id,
            self.product_id,
            self.version_id,
        ];
        words
            .into_iter()
            .flat_map(u16::to_le_bytes)
            .chain(HID_DESCRIPTOR_TRAILING_RESERVED)
            .collect()
    }
}

impl I2cSlave for HidI2cDevice {
    fn address(&self) -> u8 {
        self.config.address
    }

    fn start(&mut self, is_read: bool, now_ns: u64) -> Result<u64, I2cAbort> {
        self.tick(now_ns);
        if self.config.faults.nack_probe_count > 0 {
            self.config.faults.nack_probe_count -= 1;
            return Err(I2cAbort::AddressNack);
        }
        if is_read {
            self.prepare_read_buffer();
            Ok(self.config.clock_stretch_ns)
        } else {
            self.write_buf.clear();
            Ok(0)
        }
    }

    fn write_byte(&mut self, byte: u8, now_ns: u64) -> Result<u64, I2cAbort> {
        self.write_buf.push(byte);
        if self.write_buf.len() == 4 {
            let reg = u16::from_le_bytes([self.write_buf[0], self.write_buf[1]]);
            if reg == COMMAND_REG {
                if self.config.faults.nack_next_command_data {
                    self.config.faults.nack_next_command_data = false;
                    return Err(I2cAbort::DataNack);
                }
                let arg = self.write_buf[2];
                let opcode = self.write_buf[3];
                self.handle_command(arg, opcode, now_ns)?;
            }
        }
        Ok(0)
    }

    fn read_byte(&mut self, _now_ns: u64) -> Result<(u8, u64), I2cAbort> {
        let byte = self.read_buf.get(self.read_pos).copied().unwrap_or(0);
        self.read_pos += 1;
        Ok((byte, 0))
    }

    fn stop(&mut self, _now_ns: u64) {
        if let Some((id, [lo, hi, report, data @ ..])) =
            Self::feature_command(&self.write_buf, OPCODE_SET_REPORT)
            && id == *report
            && usize::from(u16::from_le_bytes([*lo, *hi])) == data.len() + 3
            && let Some(Feature::Writable(value)) = self.features.get_mut(&id)
            && value.len() == data.len()
        {
            value.copy_from_slice(data);
        }
        self.write_buf.clear();
        self.read_buf.clear();
        self.read_pos = 0;
    }

    fn tick(&mut self, now_ns: u64) {
        if let Some(deadline) = self.reset_complete_at_ns
            && now_ns >= deadline
        {
            self.reset_complete_at_ns = None;
            self.reset_sentinel_pending = true;
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.reset_complete_at_ns
    }

    fn irq_asserted(&self) -> bool {
        self.reset_sentinel_pending || !self.input_queue.is_empty()
    }

    fn irq_pin(&self) -> Option<u16> {
        self.config.irq_pin
    }
}
