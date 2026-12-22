//! SMBus at the level of its protocols: the devices on a segment and what
//! each answers to a transaction. A host controller model drives it.

#![forbid(unsafe_code)]

use std::cell::Cell;
use std::collections::BTreeMap;
use std::rc::Rc;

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

/// The page that every EE1004 on a segment has selected.
type SpdPage = Rc<Cell<usize>>;

/// The 512-byte EEPROM on a DDR4 module (JEDEC EE1004-v): two 256-byte pages,
/// of which commands address the selected one. The contents are write
/// protected, as on a module that left the factory.
pub struct Ee1004 {
    pages: Vec<Eeprom>,
    page: SpdPage,
}

impl Ee1004 {
    /// Puts modules on `bus`, with the page select commands they share.
    /// Without modules nothing answers those either.
    pub fn attach_all(bus: &mut Bus, modules: impl IntoIterator<Item = (u8, Vec<u8>)>) {
        let page = SpdPage::default();
        for (address, data) in modules {
            let pages = data.chunks(256).map(|page| Eeprom::new(page.to_vec()));
            let module = Self {
                pages: pages.collect(),
                page: page.clone(),
            };
            bus.attach(address, module);
            for select in 0..2 {
                let page = page.clone();
                bus.attach(0x36 + select, PageSelect { select, page });
            }
        }
    }

    fn selected(&mut self) -> Option<&mut Eeprom> {
        self.pages.get_mut(self.page.get())
    }
}

impl Slave for Ee1004 {
    fn receive_byte(&mut self) -> Option<u8> {
        self.selected()?.receive_byte()
    }

    fn read_byte_data(&mut self, command: u8) -> Option<u8> {
        self.selected()?.read_byte_data(command)
    }

    /// The second byte wraps within the page.
    fn read_word_data(&mut self, command: u8) -> Option<u16> {
        let page = self.selected()?;
        let low = page.read_byte_data(command)?;
        Some(u16::from_le_bytes([low, page.receive_byte()?]))
    }
}

/// The set page address commands: SPA0 at 36h and SPA1 at 37h.
struct PageSelect {
    select: u8,
    page: SpdPage,
}

impl Slave for PageSelect {
    /// Masters send one or two bytes, which mean nothing.
    fn send_byte(&mut self, _value: u8) -> bool {
        self.page.set(self.select.into());
        true
    }

    fn write_byte_data(&mut self, _command: u8, value: u8) -> bool {
        self.send_byte(value)
    }

    /// Read page address: at 36h, modules acknowledge while on page 0.
    fn receive_byte(&mut self) -> Option<u8> {
        (self.select == 0 && self.page.get() == 0).then_some(0)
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

    /// An SK hynix HMA42GR7MFR4N-TF. Cleared: the manufacturing location and
    /// date, serial number, lot and end user bytes.
    const DDR4_SPD: &[u8] = include_bytes!("../testdata/hma42gr7mfr4n-tf.spd");

    #[test]
    fn ee1004_modules_share_the_selected_page() {
        let mut bus = Bus::default();
        Ee1004::attach_all(&mut bus, [0x50, 0x51].map(|at| (at, DDR4_SPD.to_vec())));
        // The manufacturer: SK hynix, in page 1.
        let read =
            |bus: &mut Bus| [0x50, 0x51].map(|at| bus.slave(at).unwrap().read_word_data(0x40));
        assert_eq!(read(&mut bus), [Some(0x0b0b); 2]);
        assert_eq!(bus.slave(0x36).unwrap().receive_byte(), Some(0));

        // A word at the end of the page wraps to its start, and the address
        // pointer follows.
        let module = bus.slave(0x50).unwrap();
        assert_eq!(module.read_word_data(0xff), Some(0x23ed));
        assert_eq!(module.receive_byte(), Some(0x10));
        assert!(!module.write_byte_data(0, 0xaa));

        assert!(bus.slave(0x37).unwrap().write_byte_data(0, 0));
        assert_eq!(read(&mut bus), [Some(0xad80); 2]);
        // Only 36h reports the page.
        assert_eq!(bus.slave(0x36).unwrap().receive_byte(), None);
        assert_eq!(bus.slave(0x37).unwrap().receive_byte(), None);
    }
}
