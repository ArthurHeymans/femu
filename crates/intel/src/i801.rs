//! The SMBus host controller of the ICH southbridges.
//!
//! A transaction runs to completion the moment it is started, so software
//! never sees the controller busy. Block transfers and process calls are not
//! modelled and end with FAILED set.

use femu_bus::{Device, Reg};
use femu_smbus::Bus;
use tock_registers::register_bitfields;

register_bitfields![u8,
    pub HST_STS [
        HOST_BUSY OFFSET(0) NUMBITS(1) [],
        INTR OFFSET(1) NUMBITS(1) [],
        DEV_ERR OFFSET(2) NUMBITS(1) [],
        BUS_ERR OFFSET(3) NUMBITS(1) [],
        FAILED OFFSET(4) NUMBITS(1) [],
        SMBALERT OFFSET(5) NUMBITS(1) [],
        INUSE OFFSET(6) NUMBITS(1) [],
        BYTE_DONE OFFSET(7) NUMBITS(1) []
    ],
    pub HST_CNT [
        INTREN OFFSET(0) NUMBITS(1) [],
        KILL OFFSET(1) NUMBITS(1) [],
        SMB_CMD OFFSET(2) NUMBITS(3) [
            Quick = 0,
            Byte = 1,
            ByteData = 2,
            WordData = 3,
            ProcessCall = 4,
            Block = 5,
            I2cRead = 6,
            BlockProcess = 7
        ],
        LAST_BYTE OFFSET(5) NUMBITS(1) [],
        START OFFSET(6) NUMBITS(1) [],
        PEC_EN OFFSET(7) NUMBITS(1) []
    ],
    pub XMIT_SLVA [
        READ OFFSET(0) NUMBITS(1) [],
        ADDRESS OFFSET(1) NUMBITS(7) []
    ]
];

/// The I/O register block, 32 bytes long.
#[derive(Device, Default)]
pub struct Smbus {
    /// HOST_BUSY is read-only; the other bits clear when written with a one.
    #[reg(0x00, mask = 0, w1c = 0xfe, read = Self::read_status)]
    pub status: Reg<u8, HST_STS::Register>,
    #[reg(0x02, write = Self::control_written)]
    pub control: Reg<u8, HST_CNT::Register>,
    #[reg(0x03)]
    pub command: Reg<u8>,
    #[reg(0x04)]
    pub slave_address: Reg<u8, XMIT_SLVA::Register>,
    #[reg(0x05)]
    pub data0: Reg<u8>,
    #[reg(0x06)]
    pub data1: Reg<u8>,

    pub bus: Bus,
}

impl Smbus {
    pub const LEN: u64 = 0x20;

    /// INUSE is a semaphore for software: it reads clear once, then set
    /// until written with a one.
    fn read_status(&mut self) -> u8 {
        let value = self.status.get();
        self.status.modify(HST_STS::INUSE::SET);
        value
    }

    fn control_written(&mut self, _old: u8) {
        if self.control.is_set(HST_CNT::KILL) {
            self.status.modify(HST_STS::FAILED::SET);
        } else if self.control.is_set(HST_CNT::START) {
            let outcome = match self.transfer() {
                Some(true) => HST_STS::INTR::SET,
                Some(false) => HST_STS::DEV_ERR::SET,
                None => HST_STS::FAILED::SET,
            };
            self.status.modify(outcome);
        }
        // START always reads as zero.
        self.control.modify(HST_CNT::START::CLEAR);
    }

    /// Runs the programmed transaction. `Some(false)` is a device that did
    /// not acknowledge; `None` is a protocol this model does not have.
    fn transfer(&mut self) -> Option<bool> {
        use HST_CNT::SMB_CMD::Value as Protocol;

        let read = self.slave_address.is_set(XMIT_SLVA::READ);
        let address = self.slave_address.read(XMIT_SLVA::ADDRESS);
        let protocol = self.control.read_as_enum(HST_CNT::SMB_CMD)?;
        if !matches!(
            protocol,
            Protocol::Quick | Protocol::Byte | Protocol::ByteData | Protocol::WordData
        ) {
            return None;
        }
        let Some(slave) = self.bus.slave(address) else {
            return Some(false);
        };
        let (command, data0, data1) = (self.command.get(), self.data0.get(), self.data1.get());
        let received = match (protocol, read) {
            (Protocol::Quick, _) => return Some(slave.quick(read)),
            (Protocol::Byte, false) => return Some(slave.send_byte(command)),
            (Protocol::ByteData, false) => return Some(slave.write_byte_data(command, data0)),
            (Protocol::WordData, false) => {
                let word = u16::from_le_bytes([data0, data1]);
                return Some(slave.write_word_data(command, word));
            }
            (Protocol::Byte, true) => slave.receive_byte().map(u16::from),
            (Protocol::ByteData, true) => slave.read_byte_data(command).map(u16::from),
            _ => slave.read_word_data(command),
        };
        let Some(word) = received else {
            return Some(false);
        };
        let [low, high] = word.to_le_bytes();
        self.data0.set(low);
        if protocol == Protocol::WordData {
            self.data1.set(high);
        }
        Some(true)
    }
}

#[cfg(test)]
mod tests {
    use femu_bus::Width;
    use femu_smbus::Eeprom;

    use super::*;

    /// Reads one byte the way firmware does and returns status and data.
    fn read_byte(smbus: &mut Smbus, address: u8, command: u8) -> (u8, u8) {
        smbus.write(0x00, Width::B1, 0xff);
        smbus.write(0x04, Width::B1, u64::from(address << 1 | 1));
        smbus.write(0x03, Width::B1, command.into());
        smbus.write(0x02, Width::B1, 0x48); // START, byte data
        (
            smbus.read(0x00, Width::B1) as u8,
            smbus.read(0x05, Width::B1) as u8,
        )
    }

    #[test]
    fn reads_an_eeprom_and_reports_an_empty_address() {
        let mut smbus = Smbus::default();
        smbus.bus.attach(0x50, Eeprom::new((0..=255).collect()));

        assert_eq!(read_byte(&mut smbus, 0x50, 0x02), (0x02, 0x02)); // INTR
        assert_eq!(smbus.read(0x02, Width::B1), 0x08, "START reads as zero");
        assert_eq!(read_byte(&mut smbus, 0x51, 0x02).0 & 0x1e, 0x04); // DEV_ERR

        // Status bits stay until written with a one; INUSE sets on a read.
        assert_eq!(smbus.read(0x00, Width::B1), 0x44);
        smbus.write(0x00, Width::B1, 0x04);
        assert_eq!(smbus.read(0x00, Width::B1), 0x40);

        // A block transfer is not modelled.
        smbus.write(0x00, Width::B1, 0xff);
        smbus.write(0x02, Width::B1, 0x54);
        assert_eq!(smbus.read(0x00, Width::B1), 0x10); // FAILED
    }
}
