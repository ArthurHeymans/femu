//! Virtual USB HID keyboard (Boot/Report protocol and composite quirks).

use std::cell::Cell;
use std::collections::VecDeque;
use std::rc::Rc;

use crate::bus::{SetupPacket, TransferResult, UsbDevice, UsbSpeed};

/// Standard 8-byte boot keyboard HID report descriptor (with 5-bit LED output report).
const BOOT_KBD_REPORT_DESC: &[u8] = &[
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x06, // Usage (Keyboard)
    0xa1, 0x01, // Collection (Application)
    0x05, 0x07, //   Usage Page (Keyboard/Keypad)
    0x19, 0xe0, //   Usage Minimum (224)
    0x29, 0xe7, //   Usage Maximum (231)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x01, //   Logical Maximum (1)
    0x75, 0x01, //   Report Size (1)
    0x95, 0x08, //   Report Count (8)
    0x81, 0x02, //   Input (Data, Variable, Absolute)
    0x95, 0x01, //   Report Count (1)
    0x75, 0x08, //   Report Size (8)
    0x81, 0x01, //   Input (Constant)
    0x95, 0x05, //   Report Count (5)
    0x75, 0x01, //   Report Size (1)
    0x05, 0x08, //   Usage Page (LEDs)
    0x19, 0x01, //   Usage Minimum (1)
    0x29, 0x05, //   Usage Maximum (5)
    0x91, 0x02, //   Output (Data, Variable, Absolute)
    0x95, 0x01, //   Report Count (1)
    0x75, 0x03, //   Report Size (3)
    0x91, 0x01, //   Output (Constant)
    0x95, 0x06, //   Report Count (6)
    0x75, 0x08, //   Report Size (8)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x65, //   Logical Maximum (101)
    0x05, 0x07, //   Usage Page (Keyboard/Keypad)
    0x19, 0x00, //   Usage Minimum (0)
    0x29, 0x65, //   Usage Maximum (101)
    0x81, 0x00, //   Input (Data, Array)
    0xc0, // End Collection
];

/// Configuration options for [`HidKeyboard`].
#[derive(Debug, Clone, Copy)]
pub struct KeyboardProfile {
    pub speed: UsbSpeed,
    /// Advertise a second HID interface that stalls SET_PROTOCOL.
    pub failing_extra_interface: bool,
    /// Stall SET_PROTOCOL(Boot) so firmware must fall back to Report protocol.
    pub stall_boot_protocol: bool,
    /// Stall HID SET_IDLE (common on real keyboards; Linux ignores SET_IDLE STALL).
    pub stall_set_idle: bool,
    /// Override `bMaxPacketSize0` (e.g. `Some(8)` on Full-Speed, Linux `hub_port_init`).
    pub ep0_mps_override: Option<u8>,
}

impl Default for KeyboardProfile {
    fn default() -> Self {
        Self {
            speed: UsbSpeed::Low,
            failing_extra_interface: false,
            stall_boot_protocol: false,
            stall_set_idle: false,
            ep0_mps_override: None,
        }
    }
}

/// Virtual USB HID keyboard with observable report delivery counter.
pub struct HidKeyboard {
    profile: KeyboardProfile,
    address: u8,
    configured: bool,
    protocol: u8,
    reports: VecDeque<[u8; 8]>,
    delivered: Rc<Cell<u64>>,
}

impl HidKeyboard {
    pub fn new(profile: KeyboardProfile) -> Self {
        Self {
            profile,
            address: 0,
            configured: false,
            protocol: 1,
            reports: VecDeque::new(),
            delivered: Rc::new(Cell::new(0)),
        }
    }

    /// Returns a shared handle to the count of HID reports delivered to the host.
    pub fn delivered_counter(&self) -> Rc<Cell<u64>> {
        Rc::clone(&self.delivered)
    }

    /// Queues a key press followed by an all-keys-released report.
    pub fn push_key(&mut self, modifiers: u8, usage: u8) {
        self.reports.push_back([modifiers, 0, usage, 0, 0, 0, 0, 0]);
        self.reports.push_back([0; 8]);
    }

    fn device_descriptor(&self) -> [u8; 18] {
        let ep0_mps = self
            .profile
            .ep0_mps_override
            .unwrap_or_else(|| self.profile.speed.default_ep0_mps().min(64) as u8);
        [
            18, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, ep0_mps, 0x27, 0x06, 0x01, 0x00, 0x00, 0x01, 0,
            0, 0, 1,
        ]
    }

    fn config_descriptor(&self) -> Vec<u8> {
        let rlen = BOOT_KBD_REPORT_DESC.len() as u16;
        let num_if: u8 = if self.profile.failing_extra_interface {
            2
        } else {
            1
        };
        let total_len: u16 = 9 + u16::from(num_if) * (9 + 9 + 7);
        let mut out = vec![
            9,
            0x02,
            (total_len & 0xff) as u8,
            (total_len >> 8) as u8,
            num_if,
            1,
            0,
            0xa0,
            50,
            9,
            0x04,
            0,
            0,
            1,
            0x03,
            0x01,
            0x01,
            0,
            9,
            0x21,
            0x11,
            0x01,
            0,
            1,
            0x22,
            (rlen & 0xff) as u8,
            (rlen >> 8) as u8,
            7,
            0x05,
            0x81,
            0x03,
            8,
            0,
            10,
        ];
        if self.profile.failing_extra_interface {
            out.extend_from_slice(&[
                9,
                0x04,
                1,
                0,
                1,
                0x03,
                0x00,
                0x00,
                0,
                9,
                0x21,
                0x11,
                0x01,
                0,
                1,
                0x22,
                (rlen & 0xff) as u8,
                (rlen >> 8) as u8,
                7,
                0x05,
                0x82,
                0x03,
                8,
                0,
                10,
            ]);
        }
        out
    }
}

impl UsbDevice for HidKeyboard {
    fn speed(&self) -> UsbSpeed {
        self.profile.speed
    }

    fn address(&self) -> u8 {
        self.address
    }

    fn set_address(&mut self, addr: u8) {
        self.address = addr;
    }

    fn reset(&mut self) {
        self.address = 0;
        self.configured = false;
        self.protocol = 1;
    }

    fn control(&mut self, setup: SetupPacket, _out_data: &[u8]) -> TransferResult {
        let req_len = usize::from(setup.length);
        match (setup.request_type, setup.request) {
            (0x80, 0x06) => {
                let desc_type = (setup.value >> 8) as u8;
                let data = match desc_type {
                    0x01 => self.device_descriptor().to_vec(),
                    0x02 => self.config_descriptor(),
                    _ => return TransferResult::Stall,
                };
                TransferResult::Done(data[..data.len().min(req_len)].to_vec())
            }
            (0x81, 0x06) if (setup.value >> 8) == 0x22 => TransferResult::Done(
                BOOT_KBD_REPORT_DESC[..BOOT_KBD_REPORT_DESC.len().min(req_len)].to_vec(),
            ),
            (0x00, 0x05) => {
                self.address = (setup.value & 0x7f) as u8;
                TransferResult::ack()
            }
            (0x00, 0x09) => {
                self.configured = (setup.value & 0xff) != 0;
                TransferResult::ack()
            }
            // HID SET_REPORT (LED output report)
            (0x21, 0x09) => TransferResult::ack(),
            // HID SET_IDLE
            (0x21, 0x0a) => {
                if self.profile.stall_set_idle {
                    TransferResult::Stall
                } else {
                    TransferResult::ack()
                }
            }
            // HID SET_PROTOCOL
            (0x21, 0x0b) => {
                if setup.index == 1 && self.profile.failing_extra_interface {
                    return TransferResult::Stall;
                }
                if setup.value == 0 && self.profile.stall_boot_protocol {
                    return TransferResult::Stall;
                }
                self.protocol = (setup.value & 0xff) as u8;
                TransferResult::ack()
            }
            // HID GET_REPORT
            (0xa1, 0x01) => {
                let report = self.reports.pop_front().unwrap_or([0; 8]);
                self.delivered.set(self.delivered.get() + 1);
                TransferResult::Done(report[..report.len().min(req_len)].to_vec())
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        if endpoint != 1 || !self.configured {
            return TransferResult::Stall;
        }
        let Some(report) = self.reports.pop_front() else {
            return TransferResult::Nak;
        };
        self.delivered.set(self.delivered.get() + 1);
        TransferResult::Done(report[..report.len().min(max_len)].to_vec())
    }

    fn inject_key(&mut self, modifiers: u8, usage: u8) -> bool {
        self.push_key(modifiers, usage);
        true
    }
}
