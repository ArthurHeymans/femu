//! ChromeOS EC (NPCX/Zephyr) LPC/eSPI Host Command v3 and memory map device.
//!
//! Exposes the three standard LPC/eSPI I/O regions:
//! - Command/status ports (`0x200` data, `0x204` status)
//! - Host Command v3 256-byte packet buffer (`0x800..0x900`)
//! - 256-byte EC memory map (`0xe00..0xf00` on Framework, `0x900..0xa00` on Chromebooks)

use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Clock, Device, Latch, Width};

const EC_LPC_STATUS_FROM_HOST: u8 = 0x02;
const EC_CMD_V3_TRIGGER: u8 = 0xda;

const EC_CMD_PROTO_VERSION: u16 = 0x0000;
const EC_CMD_HELLO: u16 = 0x0001;
const EC_CMD_GET_VERSION: u16 = 0x0002;
const EC_CMD_GET_PROTOCOL_INFO: u16 = 0x000b;
const EC_CMD_GET_FEATURES: u16 = 0x000d;

const EC_CMD_HOST_EVENT_GET_SCI_MASK: u16 = 0x89;
const EC_CMD_HOST_EVENT_SET_SCI_MASK: u16 = 0x8b;
const EC_CMD_NON_ACPI_NOTIFY: u16 = 0x3e07;
const EC_CMD_ACPI_NOTIFY: u16 = 0x3e10;
const READY_POLL_NS: u64 = 250_000_000;
const SCI_HALF_PERIOD_NS: u64 = 65_000;

// Lotus board_host_command.h SCI_HOST_EVENT_MASK. EC host events are
// numbered from one, unlike the zero-based GPE bits on the host.
const LOTUS_SCI_EVENTS: &[u8] = &[
    1, 2, 3, 4, 5, 6, 7, 8, // lid, power button, AC, battery
    17, 20, 21, // battery shutdown, hang detect/reboot
    57, 58, 59, 60, // STT, dGPU Type-C, UCSI, battery trip point
];

fn event_mask(code: u8) -> u64 {
    1 << (code - 1)
}

/// The two lid host events are also the ACPI query codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Lid {
    Closed = 1,
    Open = 2,
}

/// Lotus drives EC_SCI_L high for debounce, then low for one pulse.
#[derive(Default)]
enum Pulse {
    #[default]
    Idle,
    Debounce(u64),
    Low(u64),
}

/// Shared ChromeOS EC state backing the ACPI, host command and memmap ports.
pub struct ChromeEcState {
    packet: [u8; 256],
    memmap: [u8; 256],
    pub extended: Latch<256>,
    clock: Clock,
    lid: Lid,
    pending: u64,
    sci_mask: u64,
    check_ready: Option<u64>,
    pulse: Pulse,
    status: u8,
    pub commands: u64,
}

impl Default for ChromeEcState {
    fn default() -> Self {
        Self::new(Clock::new())
    }
}

impl ChromeEcState {
    pub fn new(clock: Clock) -> Self {
        let mut memmap = [0u8; 256];
        // EC_MEMMAP_ID ("EC"), version 1, Host Command v2+v3 flags, BATT_FLAG AC present.
        memmap[0x20] = b'E';
        memmap[0x21] = b'C';
        memmap[0x22] = 1;
        memmap[0x25] = 1; // EC_MEMMAP_SWITCHES_VERSION
        memmap[0x27] = 0x03;
        memmap[0x48] = 0x01;
        Self {
            packet: [0u8; 256],
            memmap,
            extended: Latch::default(),
            clock,
            lid: Lid::Open,
            pending: 0,
            sci_mask: 0,
            check_ready: None,
            pulse: Pulse::Idle,
            status: 0,
            commands: 0,
        }
    }

    pub fn set_lid(&mut self, lid: Lid) {
        if self.lid != lid {
            self.lid = lid;
            self.pending |= event_mask(lid as u8);
            self.signal_pending();
        }
    }

    pub(crate) fn mapped_byte(&self, offset: u8) -> u8 {
        match offset {
            0x30 => u8::from(self.lid == Lid::Open),
            0x34..=0x3b => self.pending.to_le_bytes()[usize::from(offset - 0x34)],
            _ => self.memmap[usize::from(offset)],
        }
    }

    pub(crate) fn sci_pending(&self) -> bool {
        self.pending & self.sci_mask != 0
    }

    fn signal_pending(&mut self) {
        if self.sci_pending() {
            self.pulse = Pulse::Debounce(self.clock.now() + SCI_HALF_PERIOD_NS);
        }
    }

    pub(crate) fn query(&mut self) -> u8 {
        if self.pending == 0 {
            return 0;
        }
        let event = self.pending.trailing_zeros() as u8 + 1;
        self.pending &= self.pending - 1;
        self.signal_pending();
        event
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        match self.pulse {
            Pulse::Idle => self.check_ready,
            Pulse::Debounce(at) | Pulse::Low(at) => {
                Some(self.check_ready.map_or(at, |t| t.min(at)))
            }
        }
    }

    /// Return the logical level of the active-low SCI pin, not SCI_EVT.
    pub fn tick(&mut self) -> bool {
        let now = self.clock.now();
        if let Some(at) = self.check_ready
            && now >= at
        {
            // Framework's deferred ACPI_NOTIFY handler waits for the OS to
            // set ACPI_DRIVER_READY at 0x100 before installing the SCI mask.
            if self.extended.read(0, Width::B1) & 1 != 0 {
                self.check_ready = None;
                self.sci_mask = LOTUS_SCI_EVENTS
                    .iter()
                    .fold(0, |mask, &code| mask | event_mask(code));
                self.signal_pending();
            } else {
                self.check_ready = Some(now + READY_POLL_NS);
            }
        }
        match self.pulse {
            Pulse::Debounce(at) if now >= at => self.pulse = Pulse::Low(now + SCI_HALF_PERIOD_NS),
            Pulse::Low(at) if now >= at => self.pulse = Pulse::Idle,
            _ => {}
        }
        matches!(self.pulse, Pulse::Low(_))
    }

    fn handle_v3_command(&mut self) {
        self.commands += 1;
        let version = self.packet[0];
        let cmd = u16::from_le_bytes([self.packet[2], self.packet[3]]);
        let data_len = u16::from_le_bytes([self.packet[6], self.packet[7]]) as usize;
        if version != 3 || data_len > 248 {
            self.write_v3_response(3, &[]); // EC_RES_INVALID_PARAM
            return;
        }
        match cmd {
            EC_CMD_PROTO_VERSION => self.write_v3_response(0, &3u32.to_le_bytes()),
            EC_CMD_HELLO => {
                let in_val = u32::from_le_bytes([
                    self.packet[8],
                    self.packet[9],
                    self.packet[10],
                    self.packet[11],
                ]);
                self.write_v3_response(0, &in_val.wrapping_add(0x0102_0304).to_le_bytes());
            }
            EC_CMD_GET_VERSION => {
                let mut resp = [0u8; 100];
                resp[..10].copy_from_slice(b"lotus_v3.0");
                resp[32..42].copy_from_slice(b"lotus_v3.0");
                resp[96..100].copy_from_slice(&1u32.to_le_bytes()); // EC_IMAGE_RO
                self.write_v3_response(0, &resp);
            }
            EC_CMD_GET_PROTOCOL_INFO => {
                let mut resp = [0u8; 12];
                resp[0..4].copy_from_slice(&(1u32 << 3).to_le_bytes()); // v3
                resp[4..6].copy_from_slice(&256u16.to_le_bytes()); // max_req
                resp[6..8].copy_from_slice(&256u16.to_le_bytes()); // max_resp
                self.write_v3_response(0, &resp);
            }
            EC_CMD_GET_FEATURES => self.write_v3_response(0, &[0u8; 8]),
            EC_CMD_HOST_EVENT_GET_SCI_MASK => {
                self.write_v3_response(0, &(self.sci_mask as u32).to_le_bytes())
            }
            EC_CMD_HOST_EVENT_SET_SCI_MASK => {
                if data_len != 4 {
                    self.write_v3_response(3, &[]);
                    return;
                }
                self.sci_mask = u32::from_le_bytes(self.packet[8..12].try_into().unwrap()).into();
                self.signal_pending();
                self.write_v3_response(0, &[]);
            }
            EC_CMD_NON_ACPI_NOTIFY => {
                self.check_ready = None;
                let flags = self.extended.read(0, Width::B1);
                self.extended.write(0, Width::B1, flags & !1);
                self.write_v3_response(0, &[]);
            }
            EC_CMD_ACPI_NOTIFY => {
                self.check_ready = Some(self.clock.now() + READY_POLL_NS);
                self.write_v3_response(0, &[]);
            }
            _ => self.write_v3_response(0, &[]),
        }
    }

    fn write_v3_response(&mut self, result: u16, payload: &[u8]) {
        let len = payload.len().min(248);
        self.packet.fill(0);
        self.packet[0] = 3; // struct_version = 3
        self.packet[1] = 0; // checksum placeholder
        self.packet[2..4].copy_from_slice(&result.to_le_bytes());
        self.packet[4..6].copy_from_slice(&(len as u16).to_le_bytes());
        self.packet[8..8 + len].copy_from_slice(&payload[..len]);
        let sum = self.packet[..8 + len]
            .iter()
            .fold(0u8, |acc, &b| acc.wrapping_add(b));
        self.packet[1] = sum.wrapping_neg();
        self.status &= !EC_LPC_STATUS_FROM_HOST;
    }
}

/// Command/status window (`0x200..0x208`: `+0` host data, `+4` host cmd/status).
pub struct ChromeEcCmdPort(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcCmdPort {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let st = self.0.borrow();
        match offset {
            0 => 0,
            4 => u64::from(st.status),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        if offset == 4 && (value as u8) == EC_CMD_V3_TRIGGER {
            let mut st = self.0.borrow_mut();
            st.status |= EC_LPC_STATUS_FROM_HOST;
            st.handle_v3_command();
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("ec_data".into()),
            4 => Some("ec_cmd_sts".into()),
            _ => None,
        }
    }
}

/// 256-byte Host Command v3 packet buffer (`0x800..0x900`).
pub struct ChromeEcPacket(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcPacket {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let st = self.0.borrow();
        let mut out = 0u64;
        for i in 0..width.bytes() {
            let idx = (offset + i) as usize;
            if idx < st.packet.len() {
                out |= u64::from(st.packet[idx]) << (i * 8);
            }
        }
        out
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut st = self.0.borrow_mut();
        for i in 0..width.bytes() {
            let idx = (offset + i) as usize;
            if idx < st.packet.len() {
                st.packet[idx] = ((value >> (i * 8)) & 0xff) as u8;
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("ec_pkt[{offset:#04x}]"))
    }
}

/// 256-byte EC memory map (`0xe00..0xf00`).
pub struct ChromeEcMemmap(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcMemmap {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let st = self.0.borrow();
        let mut out = 0u64;
        for i in 0..width.bytes() {
            let idx = (offset + i) as usize;
            if idx < st.memmap.len() {
                out |= u64::from(st.mapped_byte(idx as u8)) << (i * 8);
            }
        }
        out
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("ec_mem[{offset:#04x}]"))
    }
}

/// Framework's second, host-writable page of the eSPI shared memory.
pub struct ChromeEcExtended(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcExtended {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.0.borrow_mut().extended.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.0.borrow_mut().extended.write(offset, width, value);
    }

    fn storage_only(&self, offset: u64) -> bool {
        offset != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lid_events_survive_the_sci_pulse_until_queried() {
        let clock = Clock::new();
        let ec = Rc::new(RefCell::new(ChromeEcState::new(clock.clone())));
        let mut acpi = crate::ec::AcpiEc::chrome(ec.clone());
        let mut mem = ChromeEcMemmap(ec.clone());
        ec.borrow_mut().sci_mask = event_mask(1) | event_mask(2);
        ec.borrow_mut().set_lid(Lid::Closed);
        assert_eq!(mem.read(0x30, Width::B1), 0);
        assert!(!ec.borrow_mut().tick());
        clock.advance(65_000);
        assert!(ec.borrow_mut().tick());
        clock.advance(65_000);
        assert!(!ec.borrow_mut().tick());
        // Reopening before Linux queries the close must preserve both events.
        ec.borrow_mut().set_lid(Lid::Open);
        assert_eq!(mem.read(0x30, Width::B1), 1);
        assert_eq!(mem.read(0x34, Width::B4), 3);
        for event in [1, 2] {
            assert_eq!(acpi.read(4, Width::B1), 0x20);
            acpi.write(4, Width::B1, 0x84);
            assert_eq!(acpi.read(0, Width::B1), event);
        }
        assert_eq!(acpi.read(4, Width::B1), 0);
        assert_eq!(mem.read(0x34, Width::B4), 0);
    }

    #[test]
    fn v3_hello_and_memmap_id() {
        let state = Rc::new(RefCell::new(ChromeEcState::default()));
        let mut cmd = ChromeEcCmdPort(Rc::clone(&state));
        let mut pkt = ChromeEcPacket(Rc::clone(&state));
        let mut mem = ChromeEcMemmap(Rc::clone(&state));

        assert_eq!(mem.read(0x20, Width::B1), u64::from(b'E'));
        assert_eq!(mem.read(0x21, Width::B1), u64::from(b'C'));
        assert_eq!(cmd.read(4, Width::B1), 0);

        // Build v3 HELLO request (cmd=1, len=4, payload=0x1020_3040).
        let mut req = [0u8; 12];
        req[0] = 3;
        req[2..4].copy_from_slice(&EC_CMD_HELLO.to_le_bytes());
        req[6..8].copy_from_slice(&4u16.to_le_bytes());
        req[8..12].copy_from_slice(&0x1020_3040u32.to_le_bytes());
        let sum = req.iter().fold(0u8, |a, &b| a.wrapping_add(b));
        req[1] = sum.wrapping_neg();
        for (i, &b) in req.iter().enumerate() {
            pkt.write(i as u64, Width::B1, u64::from(b));
        }
        cmd.write(4, Width::B1, u64::from(EC_CMD_V3_TRIGGER));

        assert_eq!(pkt.read(0, Width::B1), 3);
        assert_eq!(pkt.read(2, Width::B2), 0); // EC_RES_SUCCESS
        assert_eq!(pkt.read(4, Width::B2), 4);
        assert_eq!(pkt.read(8, Width::B4), 0x1122_3344);
        // Verify checksum sums to 0.
        let csum: u8 = (0..12)
            .map(|i| pkt.read(i, Width::B1) as u8)
            .fold(0u8, |a, b| a.wrapping_add(b));
        assert_eq!(csum, 0);
    }
}
