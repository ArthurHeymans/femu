//! SMBus at the level of its protocols: the devices on a segment and what
//! each answers to a transaction. A host controller model drives it.

#![forbid(unsafe_code)]

use std::collections::BTreeMap;

/// A device on the bus. Every method is one SMBus protocol; a device
/// implements the ones it supports and does not acknowledge the rest.
pub trait Slave {
    /// Quick command: just the address and the read/write bit.
    fn quick(&mut self, _read: bool) -> bool {
        true
    }

    fn receive_byte(&mut self) -> Option<u8> {
        None
    }

    fn send_byte(&mut self, _value: u8) -> bool {
        false
    }

    fn read_byte_data(&mut self, _command: u8) -> Option<u8> {
        None
    }

    fn write_byte_data(&mut self, _command: u8, _value: u8) -> bool {
        false
    }

    fn read_word_data(&mut self, _command: u8) -> Option<u16> {
        None
    }

    fn write_word_data(&mut self, _command: u8, _value: u16) -> bool {
        false
    }

    fn read_block_data(&mut self, _command: u8) -> Option<Vec<u8>> {
        None
    }

    fn write_block_data(&mut self, _command: u8, _data: &[u8]) -> bool {
        false
    }
}

/// One bus segment, by 7-bit address.
#[derive(Default)]
pub struct Bus(BTreeMap<u8, Box<dyn Slave>>);

impl Bus {
    pub fn attach(&mut self, address: u8, slave: impl Slave + 'static) {
        assert!(address < 0x80, "SMBus addresses have 7 bits");
        self.0.insert(address, Box::new(slave));
    }

    /// The device that acknowledges `address`.
    pub fn slave(&mut self, address: u8) -> Option<&mut (dyn Slave + 'static)> {
        self.0.get_mut(&address).map(Box::as_mut)
    }
}

/// A serial EEPROM with one address byte, such as the 256-byte part that
/// holds a memory module's SPD.
pub struct Eeprom {
    data: Vec<u8>,
    pointer: usize,
}

impl Eeprom {
    pub fn new(data: Vec<u8>) -> Self {
        assert!(!data.is_empty(), "an EEPROM has contents");
        Self { data, pointer: 0 }
    }

    fn advance(&mut self) {
        self.pointer = (self.pointer + 1) % self.data.len();
    }
}

impl Slave for Eeprom {
    /// Reads at the address pointer, which then moves on.
    fn receive_byte(&mut self) -> Option<u8> {
        let value = self.data[self.pointer];
        self.advance();
        Some(value)
    }

    /// Sets the address pointer.
    fn send_byte(&mut self, value: u8) -> bool {
        self.pointer = usize::from(value) % self.data.len();
        true
    }

    fn read_byte_data(&mut self, command: u8) -> Option<u8> {
        self.send_byte(command);
        self.receive_byte()
    }

    fn write_byte_data(&mut self, command: u8, value: u8) -> bool {
        self.send_byte(command);
        self.data[self.pointer] = value;
        self.advance();
        true
    }

    fn read_block_data(&mut self, command: u8) -> Option<Vec<u8>> {
        let start = usize::from(command);
        if start >= self.data.len() {
            return None;
        }
        let len = (self.data.len() - start).min(32);
        Some(self.data[start..start + len].to_vec())
    }

    fn write_block_data(&mut self, command: u8, data: &[u8]) -> bool {
        let start = usize::from(command);
        for (i, &byte) in data.iter().enumerate() {
            let idx = (start + i) % self.data.len();
            self.data[idx] = byte;
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eeprom_pointer_wraps_on_sequential_and_command_reads() {
        let mut eeprom = Eeprom::new(vec![0x10, 0x20, 0x30, 0x40]);
        assert_eq!(eeprom.receive_byte(), Some(0x10));
        assert_eq!(eeprom.receive_byte(), Some(0x20));
        assert!(eeprom.send_byte(3));
        assert_eq!(eeprom.receive_byte(), Some(0x40));
        assert_eq!(eeprom.receive_byte(), Some(0x10));
        // Command modulo length wraps cleanly.
        assert_eq!(eeprom.read_byte_data(5), Some(0x20));
        assert_eq!(eeprom.receive_byte(), Some(0x30));
    }

    #[test]
    fn eeprom_write_and_block_operations() {
        let mut data: Vec<u8> = (0u8..64).collect();
        let mut eeprom = Eeprom::new(data.clone());
        assert!(eeprom.write_byte_data(2, 0xaa));
        assert_eq!(eeprom.read_byte_data(2), Some(0xaa));

        // Block read caps at 32 bytes and clamps at end of EEPROM.
        assert_eq!(eeprom.read_block_data(0).unwrap().len(), 32);
        assert_eq!(eeprom.read_block_data(60), Some(vec![60, 61, 62, 63]));
        assert_eq!(eeprom.read_block_data(64), None);

        // Block write wraps around the end of the EEPROM.
        assert!(eeprom.write_block_data(62, &[0xd1, 0xd2, 0xd3, 0xd4]));
        assert_eq!(eeprom.read_byte_data(62), Some(0xd1));
        assert_eq!(eeprom.read_byte_data(63), Some(0xd2));
        assert_eq!(eeprom.read_byte_data(0), Some(0xd3));
        assert_eq!(eeprom.read_byte_data(1), Some(0xd4));

        // Bus routes by 7-bit address and returns None for empty slots.
        data[0] = 0x55;
        let mut bus = Bus::default();
        bus.attach(0x50, Eeprom::new(data));
        assert_eq!(bus.slave(0x50).unwrap().read_byte_data(0), Some(0x55));
        assert!(bus.slave(0x51).is_none());
    }
}
