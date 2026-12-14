//! Virtual USB HID keyboards (Boot, Report-ID, NKRO bitmap, composite, faults)
//! and HID mice (Boot relative, Report-ID wheel, absolute pointer).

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

/// Standard 3-byte relative boot mouse HID report descriptor.
const BOOT_MOUSE_REPORT_DESC: &[u8] = &[
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x02, // Usage (Mouse)
    0xa1, 0x01, // Collection (Application)
    0x09, 0x01, //   Usage (Pointer)
    0xa1, 0x00, //   Collection (Physical)
    0x05, 0x09, //     Usage Page (Button)
    0x19, 0x01, //     Usage Minimum (1)
    0x29, 0x03, //     Usage Maximum (3)
    0x15, 0x00, //     Logical Minimum (0)
    0x25, 0x01, //     Logical Maximum (1)
    0x95, 0x03, //     Report Count (3)
    0x75, 0x01, //     Report Size (1)
    0x81, 0x02, //     Input (Data, Variable, Absolute)
    0x95, 0x01, //     Report Count (1)
    0x75, 0x05, //     Report Size (5)
    0x81, 0x01, //     Input (Constant)
    0x05, 0x01, //     Usage Page (Generic Desktop)
    0x09, 0x30, //     Usage (X)
    0x09, 0x31, //     Usage (Y)
    0x15, 0x81, //     Logical Minimum (-127)
    0x25, 0x7f, //     Logical Maximum (127)
    0x75, 0x08, //     Report Size (8)
    0x95, 0x02, //     Report Count (2)
    0x81, 0x06, //     Input (Data, Variable, Relative)
    0xc0, //   End Collection
    0xc0, // End Collection
];

fn report_id_kbd_desc(id: u8) -> Vec<u8> {
    vec![
        0x05,
        0x01, // Usage Page (Generic Desktop)
        0x09,
        0x06, // Usage (Keyboard)
        0xa1,
        0x01, // Collection (Application)
        0x85,
        id, //   Report ID (id)
        0x05,
        0x07, //   Usage Page (Keyboard/Keypad)
        0x19,
        0xe0,
        0x29,
        0xe7,
        0x15,
        0x00,
        0x25,
        0x01,
        0x75,
        0x01,
        0x95,
        0x08,
        0x81,
        0x02,
        0x95,
        0x01,
        0x75,
        0x08,
        0x81,
        0x01,
        0x95,
        0x05,
        0x75,
        0x01,
        0x05,
        0x08,
        0x19,
        0x01,
        0x29,
        0x05,
        0x91,
        0x02,
        0x95,
        0x01,
        0x75,
        0x03,
        0x91,
        0x01,
        0x95,
        0x06,
        0x75,
        0x08,
        0x15,
        0x00,
        0x25,
        0x65,
        0x05,
        0x07,
        0x19,
        0x00,
        0x29,
        0x65,
        0x81,
        0x00,
        0xc0, // End Collection
        // Secondary Consumer Control collection on the same interface (Report ID = id + 1).
        0x05,
        0x0c,
        0x09,
        0x01,
        0xa1,
        0x01,
        0x85,
        id.wrapping_add(1),
        0x15,
        0x00,
        0x26,
        0xff,
        0x03,
        0x19,
        0x00,
        0x2a,
        0xff,
        0x03,
        0x75,
        0x10,
        0x95,
        0x01,
        0x81,
        0x00,
        0xc0,
    ]
}

fn nkro_kbd_desc(id: u8) -> Vec<u8> {
    vec![
        0x05, 0x01, // Usage Page (Generic Desktop)
        0x09, 0x06, // Usage (Keyboard)
        0xa1, 0x01, // Collection (Application)
        0x85, id, //   Report ID (id)
        0x05, 0x07, //   Usage Page (Keyboard/Keypad)
        0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95,
        0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03,
        0x91, 0x01, // 120-bit (15-byte) NKRO key bitmap covering usages 0x00..=0x77.
        0x05, 0x07, 0x19, 0x00, 0x29, 0x77, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x78, 0x81,
        0x02, 0xc0, // End Collection
    ]
}

fn report_id_wheel_mouse_desc(id: u8) -> Vec<u8> {
    vec![
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x85, id, 0x05, 0x09, 0x19,
        0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01,
        0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25,
        0x7f, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06, 0xc0, 0xc0,
    ]
}

fn absolute_mouse_desc(id: u8) -> Vec<u8> {
    vec![
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x85, id, 0x05, 0x09, 0x19,
        0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01,
        0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x00, 0x26, 0xff, 0x7f,
        0x75, 0x10, 0x95, 0x02, 0x81, 0x02, 0xc0, 0xc0,
    ]
}

/// Report format exposed by [`HidKeyboard`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KeyboardReportMode {
    /// Standard 8-byte HID boot keyboard report.
    Boot,
    /// Report-protocol 9-byte keyboard with leading Report ID + Consumer Control collection.
    ReportId { id: u8 },
    /// Report-protocol 17-byte NKRO bitmap keyboard (QMK / gaming keyboard style).
    NkroBitmap { id: u8 },
}

/// Translates a PS/2 set-1 make scancode (bit 7 clear) to a USB HID Keyboard
/// Usage ID (Usage Page 0x07), returning `None` for break codes or unmapped keys.
pub fn ps2_set1_to_hid_usage(scancode: u8) -> Option<u8> {
    if scancode & 0x80 != 0 {
        return None;
    }
    let usage = match scancode {
        0x01 => 0x29,                          // Escape
        0x02..=0x0a => scancode - 0x02 + 0x1e, // 1..=9
        0x0b => 0x27,                          // 0
        0x0c => 0x2d,                          // -
        0x0d => 0x2e,                          // =
        0x0e => 0x2a,                          // Backspace
        0x0f => 0x2b,                          // Tab
        0x10 => 0x14,                          // Q
        0x11 => 0x1a,                          // W
        0x12 => 0x08,                          // E
        0x13 => 0x15,                          // R
        0x14 => 0x17,                          // T
        0x15 => 0x1c,                          // Y
        0x16 => 0x18,                          // U
        0x17 => 0x0c,                          // I
        0x18 => 0x12,                          // O
        0x19 => 0x13,                          // P
        0x1a => 0x2f,                          // [
        0x1b => 0x30,                          // ]
        0x1c => 0x28,                          // Enter
        0x1e => 0x04,                          // A
        0x1f => 0x16,                          // S
        0x20 => 0x07,                          // D
        0x21 => 0x09,                          // F
        0x22 => 0x0a,                          // G
        0x23 => 0x0b,                          // H
        0x24 => 0x0d,                          // J
        0x25 => 0x0e,                          // K
        0x26 => 0x0f,                          // L
        0x27 => 0x33,                          // ;
        0x28 => 0x34,                          // '
        0x29 => 0x35,                          // `
        0x2b => 0x31,                          // \
        0x2c => 0x1d,                          // Z
        0x2d => 0x1b,                          // X
        0x2e => 0x06,                          // C
        0x2f => 0x19,                          // V
        0x30 => 0x05,                          // B
        0x31 => 0x11,                          // N
        0x32 => 0x10,                          // M
        0x33 => 0x36,                          // ,
        0x34 => 0x37,                          // .
        0x35 => 0x38,                          // /
        0x39 => 0x2c,                          // Space
        0x3b..=0x44 => scancode - 0x3b + 0x3a, // F1..=F10
        0x57 => 0x44,                          // F11
        0x58 => 0x45,                          // F12
        _ => return None,
    };
    Some(usage)
}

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
    /// HID report format (Boot, Report-ID, or NKRO bitmap).
    pub report_mode: KeyboardReportMode,
    /// Place Keyboard on interface 1 with interrupt-IN endpoint `0x83`.
    pub non_zero_interface: bool,
    /// Next N interrupt-IN transfers return STALL.
    pub stall_interrupt_in_count: u32,
}

impl Default for KeyboardProfile {
    fn default() -> Self {
        Self {
            speed: UsbSpeed::Low,
            failing_extra_interface: false,
            stall_boot_protocol: false,
            stall_set_idle: false,
            ep0_mps_override: None,
            report_mode: KeyboardReportMode::Boot,
            non_zero_interface: false,
            stall_interrupt_in_count: 0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum KbdEvent {
    Key(u8, u8),
    Rollover,
}

/// Virtual USB HID keyboard with observable report and LED delivery counters.
pub struct HidKeyboard {
    profile: KeyboardProfile,
    address: u8,
    configured: bool,
    protocol: u8,
    stall_interrupt_in_left: u32,
    int_in_halted: bool,
    reports: VecDeque<KbdEvent>,
    delivered: Rc<Cell<u64>>,
    led_reports: Rc<Cell<u64>>,
    last_led_mask: Rc<Cell<u8>>,
}

impl HidKeyboard {
    pub fn new(profile: KeyboardProfile) -> Self {
        Self {
            stall_interrupt_in_left: profile.stall_interrupt_in_count,
            int_in_halted: false,
            profile,
            address: 0,
            configured: false,
            protocol: 1,
            reports: VecDeque::new(),
            delivered: Rc::new(Cell::new(0)),
            led_reports: Rc::new(Cell::new(0)),
            last_led_mask: Rc::new(Cell::new(0)),
        }
    }

    /// Returns a shared handle to the count of HID reports delivered to the host.
    pub fn delivered_counter(&self) -> Rc<Cell<u64>> {
        Rc::clone(&self.delivered)
    }

    /// Returns a shared handle to the count of LED `SET_REPORT` requests received.
    pub fn led_reports_counter(&self) -> Rc<Cell<u64>> {
        Rc::clone(&self.led_reports)
    }

    /// Returns a shared handle to the last LED bitmask written by `SET_REPORT`.
    pub fn last_led_mask(&self) -> Rc<Cell<u8>> {
        Rc::clone(&self.last_led_mask)
    }

    fn int_in_ep(&self) -> u8 {
        if self.profile.non_zero_interface {
            3
        } else {
            1
        }
    }

    fn kbd_interface(&self) -> u8 {
        if self.profile.non_zero_interface {
            1
        } else {
            0
        }
    }

    fn report_descriptor(&self) -> Vec<u8> {
        match self.profile.report_mode {
            KeyboardReportMode::Boot => BOOT_KBD_REPORT_DESC.to_vec(),
            KeyboardReportMode::ReportId { id } => report_id_kbd_desc(id),
            KeyboardReportMode::NkroBitmap { id } => nkro_kbd_desc(id),
        }
    }

    fn format_event(&self, event: KbdEvent) -> Vec<u8> {
        if self.protocol == 0 {
            return match event {
                KbdEvent::Key(modifiers, usage) => vec![modifiers, 0, usage, 0, 0, 0, 0, 0],
                KbdEvent::Rollover => vec![0, 0, 1, 1, 1, 1, 1, 1],
            };
        }
        match (self.profile.report_mode, event) {
            (KeyboardReportMode::Boot, KbdEvent::Key(modifiers, usage)) => {
                vec![modifiers, 0, usage, 0, 0, 0, 0, 0]
            }
            (KeyboardReportMode::Boot, KbdEvent::Rollover) => vec![0, 0, 1, 1, 1, 1, 1, 1],
            (KeyboardReportMode::ReportId { id }, KbdEvent::Key(modifiers, usage)) => {
                vec![id, modifiers, 0, usage, 0, 0, 0, 0, 0]
            }
            (KeyboardReportMode::ReportId { id }, KbdEvent::Rollover) => {
                vec![id, 0, 0, 1, 1, 1, 1, 1, 1]
            }
            (KeyboardReportMode::NkroBitmap { id }, KbdEvent::Key(modifiers, usage)) => {
                let mut pkt = vec![0u8; 17];
                pkt[0] = id;
                pkt[1] = modifiers;
                if usage != 0 && usize::from(usage) < 120 {
                    pkt[2 + usize::from(usage / 8)] |= 1u8 << (usage % 8);
                }
                pkt
            }
            (KeyboardReportMode::NkroBitmap { id }, KbdEvent::Rollover) => {
                let mut pkt = vec![0u8; 17];
                pkt[0] = id;
                pkt
            }
        }
    }

    /// Queues a key press followed by an all-keys-released report.
    pub fn push_key(&mut self, modifiers: u8, usage: u8) {
        self.reports.push_back(KbdEvent::Key(modifiers, usage));
        self.reports.push_back(KbdEvent::Key(0, 0));
    }

    /// Queues a Phantom State rollover error report (`0x01` in all 6 key slots).
    pub fn push_rollover(&mut self) {
        self.reports.push_back(KbdEvent::Rollover);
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
        let rdesc = self.report_descriptor();
        let rlen = rdesc.len() as u16;
        let ep_mps: u16 = match self.profile.report_mode {
            KeyboardReportMode::Boot => 8,
            KeyboardReportMode::ReportId { .. } => 16,
            KeyboardReportMode::NkroBitmap { .. } => 32,
        };
        let (subclass, proto): (u8, u8) = (0x01, 0x01); // Boot Interface Subclass, Keyboard
        let extra_vendor = self.profile.non_zero_interface;
        let extra_hid = self.profile.failing_extra_interface;
        let num_if: u8 = 1 + u8::from(extra_vendor) + u8::from(extra_hid);
        let total_len: u16 = 9
            + (if extra_vendor { 9 } else { 0 })
            + (9 + 9 + 7)
            + (if extra_hid { 9 + 9 + 7 } else { 0 });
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
        ];
        if extra_vendor {
            out.extend_from_slice(&[9, 0x04, 0, 0, 0, 0xff, 0x00, 0x00, 0]);
        }
        let kbd_if = self.kbd_interface();
        out.extend_from_slice(&[
            9,
            0x04,
            kbd_if,
            0,
            1,
            0x03,
            subclass,
            proto,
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
            0x80 | self.int_in_ep(),
            0x03,
            (ep_mps & 0xff) as u8,
            (ep_mps >> 8) as u8,
            10,
        ]);
        if extra_hid {
            out.extend_from_slice(&[
                9,
                0x04,
                kbd_if + 1,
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
                0x80 | (self.int_in_ep() + 1),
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
        self.stall_interrupt_in_left = self.profile.stall_interrupt_in_count;
        self.int_in_halted = false;
    }

    fn control(&mut self, setup: SetupPacket, out_data: &[u8]) -> TransferResult {
        let req_len = usize::from(setup.length);
        let kbd_if = u16::from(self.kbd_interface());
        let valid_hid_if = setup.index == kbd_if
            || (self.profile.failing_extra_interface && setup.index == kbd_if + 1);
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
            (0x81, 0x06) if (setup.value >> 8) == 0x22 => {
                if !valid_hid_if {
                    return TransferResult::Stall;
                }
                let rdesc = self.report_descriptor();
                TransferResult::Done(rdesc[..rdesc.len().min(req_len)].to_vec())
            }
            (0x00, 0x05) => {
                self.address = (setup.value & 0x7f) as u8;
                TransferResult::ack()
            }
            (0x00, 0x09) => {
                self.configured = (setup.value & 0xff) != 0;
                TransferResult::ack()
            }
            // CLEAR_FEATURE(ENDPOINT_HALT) must match the interrupt-IN endpoint address.
            (0x02, 0x01) if setup.value == 0 => {
                if setup.index != u16::from(0x80 | self.int_in_ep()) {
                    return TransferResult::Stall;
                }
                self.int_in_halted = false;
                TransferResult::ack()
            }
            // HID SET_REPORT (LED output report): validate interface and Report ID per HID 1.11 §7.2.2.
            (0x21, 0x09) => {
                if setup.index != kbd_if {
                    return TransferResult::Stall;
                }
                let expected_id = if self.protocol == 0 {
                    None
                } else {
                    match self.profile.report_mode {
                        KeyboardReportMode::Boot => None,
                        KeyboardReportMode::ReportId { id }
                        | KeyboardReportMode::NkroBitmap { id } => Some(id),
                    }
                };
                let mask = match expected_id {
                    Some(id) => {
                        if setup.value != (0x0200 | u16::from(id))
                            || out_data.len() != 2
                            || out_data[0] != id
                        {
                            return TransferResult::Stall;
                        }
                        out_data[1]
                    }
                    None => {
                        if setup.value != 0x0200 || out_data.len() != 1 {
                            return TransferResult::Stall;
                        }
                        out_data[0]
                    }
                };
                self.led_reports.set(self.led_reports.get() + 1);
                self.last_led_mask.set(mask);
                TransferResult::ack()
            }
            // HID SET_IDLE
            (0x21, 0x0a) => {
                if !valid_hid_if || self.profile.stall_set_idle {
                    TransferResult::Stall
                } else {
                    TransferResult::ack()
                }
            }
            // HID SET_PROTOCOL
            (0x21, 0x0b) => {
                if !valid_hid_if {
                    return TransferResult::Stall;
                }
                if setup.index == kbd_if + 1 && self.profile.failing_extra_interface {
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
                if setup.index != kbd_if {
                    return TransferResult::Stall;
                }
                let ev = self.reports.pop_front().unwrap_or(KbdEvent::Key(0, 0));
                let report = self.format_event(ev);
                self.delivered.set(self.delivered.get() + 1);
                TransferResult::Done(report[..report.len().min(req_len)].to_vec())
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        if endpoint != self.int_in_ep() || !self.configured {
            return TransferResult::Stall;
        }
        if self.int_in_halted {
            return TransferResult::Stall;
        }
        if self.stall_interrupt_in_left > 0 {
            self.stall_interrupt_in_left -= 1;
            self.int_in_halted = true;
            return TransferResult::Stall;
        }
        let Some(ev) = self.reports.pop_front() else {
            return TransferResult::Nak;
        };
        let report = self.format_event(ev);
        self.delivered.set(self.delivered.get() + 1);
        TransferResult::Done(report[..report.len().min(max_len)].to_vec())
    }

    fn inject_key(&mut self, modifiers: u8, usage: u8) -> bool {
        self.push_key(modifiers, usage);
        true
    }
}

/// Report format exposed by [`HidMouse`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MouseReportMode {
    /// Standard 3-byte relative boot mouse (`[buttons, dx, dy]`).
    Boot,
    /// 5-byte relative mouse with Report ID + wheel (`[id, buttons, dx, dy, wheel]`).
    ReportIdWheel { id: u8 },
    /// 6-byte absolute pointer with Report ID (`[id, buttons, x_lo, x_hi, y_lo, y_hi]`).
    Absolute { id: u8 },
}

/// Configuration options for [`HidMouse`].
#[derive(Debug, Clone, Copy)]
pub struct MouseProfile {
    pub speed: UsbSpeed,
    pub report_mode: MouseReportMode,
    pub stall_boot_protocol: bool,
    pub stall_set_idle: bool,
    pub non_zero_interface: bool,
    pub stall_interrupt_in_count: u32,
}

impl Default for MouseProfile {
    fn default() -> Self {
        Self {
            speed: UsbSpeed::Low,
            report_mode: MouseReportMode::Boot,
            stall_boot_protocol: false,
            stall_set_idle: false,
            non_zero_interface: false,
            stall_interrupt_in_count: 0,
        }
    }
}

/// Virtual USB HID mouse / absolute pointer with observable report delivery counter.
pub struct HidMouse {
    profile: MouseProfile,
    address: u8,
    configured: bool,
    protocol: u8,
    stall_interrupt_in_left: u32,
    int_in_halted: bool,
    reports: VecDeque<(u8, i16, i16, i8)>,
    delivered: Rc<Cell<u64>>,
}

impl HidMouse {
    pub fn new(profile: MouseProfile) -> Self {
        Self {
            stall_interrupt_in_left: profile.stall_interrupt_in_count,
            int_in_halted: false,
            profile,
            address: 0,
            configured: false,
            protocol: 1,
            reports: VecDeque::new(),
            delivered: Rc::new(Cell::new(0)),
        }
    }

    pub fn delivered_counter(&self) -> Rc<Cell<u64>> {
        Rc::clone(&self.delivered)
    }

    fn int_in_ep(&self) -> u8 {
        if self.profile.non_zero_interface {
            2
        } else {
            1
        }
    }

    fn mouse_interface(&self) -> u8 {
        if self.profile.non_zero_interface {
            1
        } else {
            0
        }
    }

    fn report_descriptor(&self) -> Vec<u8> {
        match self.profile.report_mode {
            MouseReportMode::Boot => BOOT_MOUSE_REPORT_DESC.to_vec(),
            MouseReportMode::ReportIdWheel { id } => report_id_wheel_mouse_desc(id),
            MouseReportMode::Absolute { id } => absolute_mouse_desc(id),
        }
    }

    fn format_move(&self, buttons: u8, x: i16, y: i16, wheel: i8) -> Vec<u8> {
        if self.protocol == 0 {
            return vec![buttons & 7, x as i8 as u8, y as i8 as u8];
        }
        match self.profile.report_mode {
            MouseReportMode::Boot => vec![buttons & 7, x as i8 as u8, y as i8 as u8],
            MouseReportMode::ReportIdWheel { id } => {
                vec![id, buttons & 7, x as i8 as u8, y as i8 as u8, wheel as u8]
            }
            MouseReportMode::Absolute { id } => {
                let [xl, xh] = (x.max(0) as u16).to_le_bytes();
                let [yl, yh] = (y.max(0) as u16).to_le_bytes();
                vec![id, buttons & 7, xl, xh, yl, yh]
            }
        }
    }

    /// Queues a relative or absolute pointer report.
    pub fn push_move(&mut self, buttons: u8, x: i16, y: i16, wheel: i8) {
        self.reports.push_back((buttons, x, y, wheel));
    }

    fn device_descriptor(&self) -> [u8; 18] {
        let ep0_mps = self.profile.speed.default_ep0_mps().min(64) as u8;
        [
            18, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, ep0_mps, 0x27, 0x06, 0x02, 0x00, 0x00, 0x01, 0,
            0, 0, 1,
        ]
    }

    fn config_descriptor(&self) -> Vec<u8> {
        let rdesc = self.report_descriptor();
        let rlen = rdesc.len() as u16;
        let ep_mps: u16 = 8;
        let (subclass, proto): (u8, u8) = match self.profile.report_mode {
            MouseReportMode::Absolute { .. } => (0x00, 0x00),
            _ => (0x01, 0x02), // Boot Interface Subclass, Mouse
        };
        let extra_vendor = self.profile.non_zero_interface;
        let num_if: u8 = 1 + u8::from(extra_vendor);
        let total_len: u16 = 9 + (if extra_vendor { 9 } else { 0 }) + (9 + 9 + 7);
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
        ];
        if extra_vendor {
            out.extend_from_slice(&[9, 0x04, 0, 0, 0, 0xff, 0x00, 0x00, 0]);
        }
        out.extend_from_slice(&[
            9,
            0x04,
            self.mouse_interface(),
            0,
            1,
            0x03,
            subclass,
            proto,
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
            0x80 | self.int_in_ep(),
            0x03,
            (ep_mps & 0xff) as u8,
            (ep_mps >> 8) as u8,
            10,
        ]);
        out
    }
}

impl UsbDevice for HidMouse {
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
        self.stall_interrupt_in_left = self.profile.stall_interrupt_in_count;
        self.int_in_halted = false;
    }

    fn control(&mut self, setup: SetupPacket, _out_data: &[u8]) -> TransferResult {
        let req_len = usize::from(setup.length);
        let mouse_if = u16::from(self.mouse_interface());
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
            (0x81, 0x06) if (setup.value >> 8) == 0x22 => {
                if setup.index != mouse_if {
                    return TransferResult::Stall;
                }
                let rdesc = self.report_descriptor();
                TransferResult::Done(rdesc[..rdesc.len().min(req_len)].to_vec())
            }
            (0x00, 0x05) => {
                self.address = (setup.value & 0x7f) as u8;
                TransferResult::ack()
            }
            (0x00, 0x09) => {
                self.configured = (setup.value & 0xff) != 0;
                TransferResult::ack()
            }
            (0x02, 0x01) if setup.value == 0 => {
                if setup.index != u16::from(0x80 | self.int_in_ep()) {
                    return TransferResult::Stall;
                }
                self.int_in_halted = false;
                TransferResult::ack()
            }
            (0x21, 0x0a) => {
                if setup.index != mouse_if || self.profile.stall_set_idle {
                    TransferResult::Stall
                } else {
                    TransferResult::ack()
                }
            }
            (0x21, 0x0b) => {
                if setup.index != mouse_if {
                    return TransferResult::Stall;
                }
                if setup.value == 0 && self.profile.stall_boot_protocol {
                    return TransferResult::Stall;
                }
                self.protocol = (setup.value & 0xff) as u8;
                TransferResult::ack()
            }
            (0xa1, 0x01) => {
                if setup.index != mouse_if {
                    return TransferResult::Stall;
                }
                let (b, x, y, w) = self.reports.pop_front().unwrap_or((0, 0, 0, 0));
                let report = self.format_move(b, x, y, w);
                self.delivered.set(self.delivered.get() + 1);
                TransferResult::Done(report[..report.len().min(req_len)].to_vec())
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        if endpoint != self.int_in_ep() || !self.configured {
            return TransferResult::Stall;
        }
        if self.int_in_halted {
            return TransferResult::Stall;
        }
        if self.stall_interrupt_in_left > 0 {
            self.stall_interrupt_in_left -= 1;
            self.int_in_halted = true;
            return TransferResult::Stall;
        }
        let Some((b, x, y, w)) = self.reports.pop_front() else {
            return TransferResult::Nak;
        };
        let report = self.format_move(b, x, y, w);
        self.delivered.set(self.delivered.get() + 1);
        TransferResult::Done(report[..report.len().min(max_len)].to_vec())
    }
}
