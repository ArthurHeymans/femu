//! Strict native ELAN I2C touchpad slave (`ELAN0000`) matching Linux
//! `drivers/input/mouse/elan_i2c_core.c` and `crabefi-core/src/drivers/elan.rs`.

use std::cell::Cell;
use std::collections::VecDeque;
use std::rc::Rc;

use crate::bus::{I2cAbort, I2cSlave};

const REG_DESCRIPTOR: u16 = 0x0001;
const REG_REPORT_DESC: u16 = 0x0002;
const REG_INPUT: u16 = 0x0003;
const REG_OUTPUT: u16 = 0x0004;
const REG_COMMAND: u16 = 0x0005;
const REG_DATA: u16 = 0x0006;
const ELAN_VENDOR_ID: u16 = 0x04f3;
const ELAN_REPORT_DESC_LEN: u16 = 158;
const ELAN_HOVER_FLAG_VILBOZ: u8 = 0xdb;
const REG_PATTERN: u16 = 0x0100;
const REG_IC_TYPE: u16 = 0x0101;
const REG_FW_VERSION: u16 = 0x0102;
const REG_TRACE_NUM: u16 = 0x0105;
const REG_MAX_X: u16 = 0x0106;
const REG_MAX_Y: u16 = 0x0107;
const REG_SET_MODE: u16 = 0x0300;

const CMD_RESET: u16 = 0x0100;
const CMD_WAKE: u16 = 0x0800;
const CMD_SLEEP: u16 = 0x0801;

/// Configuration for a native ELAN I2C touchpad.
#[derive(Debug, Clone)]
pub struct ElanConfig {
    pub address: u8,
    pub irq_pin: Option<u16>,
    pub product_id: u16,
    pub ic_type: u8,
    pub fw_version: u16,
    /// `0xffff` or `0x0100` -> 34-byte standard (`0x5d`) reports;
    /// `0x0200` -> 39-byte high-precision (`0x60`) reports.
    pub pattern: u16,
    pub max_x: u16,
    pub max_y: u16,
    pub trace_x: u8,
    pub trace_y: u8,
    pub clock_stretch_ns: u64,
    pub nack_probe_count: u32,
}

impl ElanConfig {
    /// Standard 34-byte ELAN touchpad (e.g. Vilboz-class, `pattern = 0xffff`).
    pub fn standard_34(address: u8, irq_pin: u16) -> Self {
        Self {
            address,
            irq_pin: Some(irq_pin),
            product_id: 0x0001,
            ic_type: 0x0e,
            fw_version: 0x0105,
            pattern: 0xffff,
            max_x: 3282,
            max_y: 1793,
            trace_x: 24,
            trace_y: 14,
            clock_stretch_ns: 30_000,
            nack_probe_count: 0,
        }
    }

    /// High-precision 39-byte ELAN touchpad (`pattern = 0x0200`, report ID `0x60`).
    pub fn high_precision_39(address: u8, irq_pin: u16) -> Self {
        Self {
            address,
            irq_pin: Some(irq_pin),
            product_id: 0x0042,
            ic_type: 0x10,
            fw_version: 0x0208,
            pattern: 0x0200,
            max_x: 4095,
            max_y: 4095,
            trace_x: 32,
            trace_y: 20,
            clock_stretch_ns: 30_000,
            nack_probe_count: 0,
        }
    }

    pub fn is_high_precision(&self) -> bool {
        let p = if self.pattern == 0xffff {
            0
        } else {
            self.pattern >> 8
        };
        p > 1
    }

    pub fn report_len(&self) -> usize {
        if self.is_high_precision() { 39 } else { 34 }
    }
}

/// Virtual native ELAN I2C touchpad slave (`ELAN0000`).
pub struct ElanTouchpadDevice {
    pub config: ElanConfig,
    reset_ack_pending: bool,
    absolute_mode: bool,
    awake: bool,
    input_queue: VecDeque<Vec<u8>>,

    // Per-transaction state
    write_buf: Vec<u8>,
    read_buf: Vec<u8>,
    read_pos: usize,

    // Observable counters
    reports_delivered: Rc<Cell<u64>>,
    sleep_count: Rc<Cell<u64>>,
}

impl ElanTouchpadDevice {
    pub fn new(config: ElanConfig) -> Self {
        Self {
            config,
            reset_ack_pending: false,
            absolute_mode: false,
            awake: false,
            input_queue: VecDeque::new(),
            write_buf: Vec::new(),
            read_buf: Vec::new(),
            read_pos: 0,
            reports_delivered: Rc::new(Cell::new(0)),
            sleep_count: Rc::new(Cell::new(0)),
        }
    }

    pub fn reports_delivered_counter(&self) -> Rc<Cell<u64>> {
        self.reports_delivered.clone()
    }

    pub fn sleep_count_counter(&self) -> Rc<Cell<u64>> {
        self.sleep_count.clone()
    }

    pub fn is_absolute_mode(&self) -> bool {
        self.absolute_mode
    }

    pub fn is_awake(&self) -> bool {
        self.awake
    }

    /// Queue a raw ELAN report packet.
    pub fn push_raw_report(&mut self, report: Vec<u8>) {
        self.input_queue.push_back(report);
    }

    /// Queue a single-contact or clickpad report in either 34-byte (`0x5d`) or 39-byte (`0x60`) format.
    pub fn push_contact(&mut self, slot: Option<u8>, x: u16, y: u16, buttons: u8, hover: bool) {
        let precise = self.config.is_high_precision();
        let len = self.config.report_len();
        let mut data = vec![0u8; len];
        data[0..2].copy_from_slice(&(len as u16).to_le_bytes());
        data[2] = if precise { 0x60 } else { 0x5d };
        data[3] = (buttons & 7) | slot.map_or(0, |s| 1u8 << (3 + (s & 7)));
        if slot.is_some() {
            if precise {
                data[4..6].copy_from_slice(&x.to_be_bytes());
                data[6..8].copy_from_slice(&y.to_be_bytes());
                data[8] = 30; // pressure
            } else {
                data[4] = (((x >> 4) & 0xf0) as u8) | (((y >> 8) & 0x0f) as u8);
                data[5] = x as u8;
                data[6] = y as u8;
                data[7] = 0x34; // area
                data[8] = 30; // pressure
            }
        }
        if hover && !precise && len > 30 {
            data[30] = ELAN_HOVER_FLAG_VILBOZ; // Vilboz hover flag quirk (standard 34-byte format only)
        }
        self.input_queue.push_back(data);
    }

    /// Queue a TrackPoint (`0x5e`) packet which ELAN touchpad driver should ignore cleanly.
    pub fn push_trackpoint_packet(&mut self) {
        let len = self.config.report_len();
        let mut data = vec![0u8; len];
        data[0..2].copy_from_slice(&(len as u16).to_le_bytes());
        data[2] = 0x5e;
        self.input_queue.push_back(data);
    }

    fn build_descriptor(&self) -> Vec<u8> {
        crate::hid_i2c::HidDescriptor {
            report_desc_len: ELAN_REPORT_DESC_LEN,
            report_desc_reg: REG_REPORT_DESC,
            input_reg: REG_INPUT,
            max_input_len: u16::try_from(self.config.report_len()).unwrap_or(u16::MAX),
            output_reg: REG_OUTPUT,
            command_reg: REG_COMMAND,
            data_reg: REG_DATA,
            vendor_id: ELAN_VENDOR_ID,
            product_id: self.config.product_id,
            version_id: self.config.fw_version,
        }
        .to_bytes()
    }

    fn prepare_read_buffer(&mut self) {
        self.read_pos = 0;
        self.read_buf.clear();

        if self.write_buf.len() == 2 {
            let reg = u16::from_le_bytes([self.write_buf[0], self.write_buf[1]]);
            self.read_buf = match reg {
                REG_DESCRIPTOR => self.build_descriptor(),
                REG_REPORT_DESC => vec![0u8; 158],
                REG_PATTERN => self.config.pattern.to_le_bytes().to_vec(),
                REG_IC_TYPE => u16::from(self.config.ic_type).to_le_bytes().to_vec(),
                REG_FW_VERSION => self.config.fw_version.to_le_bytes().to_vec(),
                REG_TRACE_NUM => vec![self.config.trace_x, self.config.trace_y],
                REG_MAX_X => self.config.max_x.to_le_bytes().to_vec(),
                REG_MAX_Y => self.config.max_y.to_le_bytes().to_vec(),
                _ => vec![0u8; 2],
            };
            return;
        }

        if self.reset_ack_pending {
            self.reset_ack_pending = false;
            self.read_buf = vec![0u8, 0u8];
            return;
        }

        if let Some(report) = self.input_queue.pop_front() {
            self.read_buf = report;
            self.reports_delivered.set(self.reports_delivered.get() + 1);
        } else {
            self.read_buf = vec![0u8; self.config.report_len()];
        }
    }
}

impl I2cSlave for ElanTouchpadDevice {
    fn address(&self) -> u8 {
        self.config.address
    }

    fn start(&mut self, is_read: bool, _now_ns: u64) -> Result<u64, I2cAbort> {
        if self.config.nack_probe_count > 0 {
            self.config.nack_probe_count -= 1;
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

    fn write_byte(&mut self, byte: u8, _now_ns: u64) -> Result<u64, I2cAbort> {
        self.write_buf.push(byte);
        if self.write_buf.len() == 4 {
            let reg = u16::from_le_bytes([self.write_buf[0], self.write_buf[1]]);
            let val = u16::from_le_bytes([self.write_buf[2], self.write_buf[3]]);
            match (reg, val) {
                (REG_COMMAND, CMD_RESET) => {
                    self.reset_ack_pending = true;
                    self.absolute_mode = false;
                    self.awake = false;
                    self.input_queue.clear();
                }
                (REG_COMMAND, CMD_WAKE) => {
                    self.awake = true;
                }
                (REG_COMMAND, CMD_SLEEP) => {
                    self.awake = false;
                    self.sleep_count.set(self.sleep_count.get() + 1);
                }
                (REG_SET_MODE, val) => {
                    self.absolute_mode = (val & 1) != 0;
                }
                _ => {}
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
        self.write_buf.clear();
        self.read_buf.clear();
        self.read_pos = 0;
    }

    fn irq_asserted(&self) -> bool {
        self.reset_ack_pending || !self.input_queue.is_empty()
    }

    fn irq_pin(&self) -> Option<u16> {
        self.config.irq_pin
    }
}
