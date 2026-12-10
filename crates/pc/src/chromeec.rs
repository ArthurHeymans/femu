//! ChromeOS EC (NPCX/Zephyr) LPC/eSPI Host Command v3 and memory map device.
//!
//! Exposes the three standard LPC/eSPI I/O regions:
//! - Command/status ports (`0x200` data, `0x204` status)
//! - Host Command v3 256-byte packet buffer (`0x800..0x900`)
//! - 256-byte EC memory map (`0xe00..0xf00` on Framework, `0x900..0xa00` on Chromebooks)

use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Device, Width};

const EC_LPC_STATUS_FROM_HOST: u8 = 0x02;
const EC_CMD_V3_TRIGGER: u8 = 0xda;

const EC_CMD_PROTO_VERSION: u16 = 0x0000;
const EC_CMD_HELLO: u16 = 0x0001;
const EC_CMD_GET_VERSION: u16 = 0x0002;
const EC_CMD_GET_PROTOCOL_INFO: u16 = 0x000b;
const EC_CMD_GET_FEATURES: u16 = 0x000d;

/// Shared ChromeOS EC state backing its three I/O windows.
pub struct ChromeEcState {
    packet: [u8; 256],
    memmap: [u8; 256],
    status: u8,
    pub commands: u64,
}

impl Default for ChromeEcState {
    fn default() -> Self {
        let mut memmap = [0u8; 256];
        // EC_MEMMAP_ID ("EC"), version 1, Host Command v2+v3 flags, BATT_FLAG AC present.
        memmap[0x20] = b'E';
        memmap[0x21] = b'C';
        memmap[0x22] = 1;
        memmap[0x27] = 0x03;
        memmap[0x48] = 0x01;
        Self {
            packet: [0u8; 256],
            memmap,
            status: 0,
            commands: 0,
        }
    }
}

impl ChromeEcState {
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
                out |= u64::from(st.memmap[idx]) << (i * 8);
            }
        }
        out
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("ec_mem[{offset:#04x}]"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
