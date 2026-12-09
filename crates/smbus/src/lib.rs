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
