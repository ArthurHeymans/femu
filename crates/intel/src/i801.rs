//! The SMBus host controller of the ICH southbridges.
//!
//! Single-datum transactions run to completion the moment they are started.
//! Block and I2C block transfers advance one byte at a time through `BLOCK_DB`
//! as software clears `BYTE_DONE`.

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

/// Active multi-byte transaction driven by `BYTE_DONE` acknowledgements.
#[derive(Default)]
enum BlockTransfer {
    #[default]
    Idle,
    BlockRead {
        data: Vec<u8>,
        index: usize,
    },
    BlockWrite {
        address: u8,
        command: u8,
        data: Vec<u8>,
        total: usize,
    },
    I2cRead {
        address: u8,
        final_byte: bool,
    },
}

/// The I/O register block, 32 bytes long.
#[derive(Device, Default)]
#[device(reset = Self::drop_transfer)]
pub struct Smbus {
    /// HOST_BUSY is read-only; the other bits clear when written with a one.
    #[reg(0x00, mask = 0, w1c = 0xfe, read = Self::read_status, write = Self::status_written)]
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
    #[reg(0x07)]
    pub block_data: Reg<u8>,

    pub bus: Bus,
    transfer: BlockTransfer,
}

impl Smbus {
    pub const LEN: u64 = 0x20;

    fn drop_transfer(&mut self) {
        self.transfer = BlockTransfer::Idle;
    }

    /// INUSE is a semaphore for software: it reads clear once, then set
    /// until written with a one.
    fn read_status(&mut self) -> u8 {
        let value = self.status.get();
        self.status.modify(HST_STS::INUSE::SET);
        value
    }

    fn status_written(&mut self, old: u8) {
        let cleared = old & !self.status.get();
        if cleared & HST_STS::BYTE_DONE::SET.value == 0 {
            return;
        }
        match std::mem::take(&mut self.transfer) {
            BlockTransfer::Idle => {}
            BlockTransfer::BlockRead { data, index } => {
                let next = index + 1;
                if next < data.len() {
                    self.block_data.set(data[next]);
                    self.status.modify(HST_STS::BYTE_DONE::SET);
                    self.transfer = BlockTransfer::BlockRead { data, index: next };
                } else {
                    self.status
                        .modify(HST_STS::HOST_BUSY::CLEAR + HST_STS::INTR::SET);
                }
            }
            BlockTransfer::BlockWrite {
                address,
                command,
                mut data,
                total,
            } => {
                if data.len() < total {
                    data.push(self.block_data.get());
                    self.status.modify(HST_STS::BYTE_DONE::SET);
                    self.transfer = BlockTransfer::BlockWrite {
                        address,
                        command,
                        data,
                        total,
                    };
                } else {
                    let ok = self
                        .bus
                        .slave(address)
                        .is_some_and(|s| s.write_block_data(command, &data));
                    self.status.modify(HST_STS::HOST_BUSY::CLEAR);
                    self.status.modify(if ok {
                        HST_STS::INTR::SET
                    } else {
                        HST_STS::DEV_ERR::SET
                    });
                }
            }
            BlockTransfer::I2cRead {
                address,
                final_byte,
            } => {
                if final_byte {
                    self.control.modify(HST_CNT::LAST_BYTE::CLEAR);
                    self.status
                        .modify(HST_STS::HOST_BUSY::CLEAR + HST_STS::INTR::SET);
                } else if let Some(byte) = self.bus.slave(address).and_then(|s| s.receive_byte()) {
                    let next_final = self.control.is_set(HST_CNT::LAST_BYTE);
                    self.block_data.set(byte);
                    self.status.modify(HST_STS::BYTE_DONE::SET);
                    self.transfer = BlockTransfer::I2cRead {
                        address,
                        final_byte: next_final,
                    };
                } else {
                    self.status
                        .modify(HST_STS::HOST_BUSY::CLEAR + HST_STS::DEV_ERR::SET);
                }
            }
        }
    }

    fn control_written(&mut self, _old: u8) {
        if self.control.is_set(HST_CNT::KILL) {
            self.transfer = BlockTransfer::Idle;
            self.status
                .modify(HST_STS::HOST_BUSY::CLEAR + HST_STS::FAILED::SET);
        } else if self.control.is_set(HST_CNT::START) {
            self.start_transfer();
        }
        // START always reads as zero.
        self.control.modify(HST_CNT::START::CLEAR);
    }

    fn start_transfer(&mut self) {
        use HST_CNT::SMB_CMD::Value as Protocol;

        let read = self.slave_address.is_set(XMIT_SLVA::READ);
        let address = self.slave_address.read(XMIT_SLVA::ADDRESS);
        let Some(protocol) = self.control.read_as_enum(HST_CNT::SMB_CMD) else {
            self.status.modify(HST_STS::FAILED::SET);
            return;
        };

        match protocol {
            Protocol::Block => {
                let command = self.command.get();
                if read {
                    let Some(data) = self
                        .bus
                        .slave(address)
                        .and_then(|s| s.read_block_data(command))
                    else {
                        self.status.modify(HST_STS::DEV_ERR::SET);
                        return;
                    };
                    if data.is_empty() {
                        self.data0.set(0);
                        self.status.modify(HST_STS::INTR::SET);
                        return;
                    }
                    self.data0.set(data.len() as u8);
                    self.block_data.set(data[0]);
                    self.status
                        .modify(HST_STS::HOST_BUSY::SET + HST_STS::BYTE_DONE::SET);
                    self.transfer = BlockTransfer::BlockRead { data, index: 0 };
                } else {
                    if self.bus.slave(address).is_none() {
                        self.status.modify(HST_STS::DEV_ERR::SET);
                        return;
                    }
                    let total = usize::from(self.data0.get());
                    if total == 0 {
                        self.status.modify(HST_STS::INTR::SET);
                        return;
                    }
                    let first = self.block_data.get();
                    self.status
                        .modify(HST_STS::HOST_BUSY::SET + HST_STS::BYTE_DONE::SET);
                    self.transfer = BlockTransfer::BlockWrite {
                        address,
                        command,
                        data: vec![first],
                        total,
                    };
                }
                return;
            }
            Protocol::I2cRead => {
                let offset = self.data1.get();
                let byte = self
                    .bus
                    .slave(address)
                    .and_then(|s| s.send_byte(offset).then(|| s.receive_byte()).flatten());
                let Some(byte) = byte else {
                    self.status.modify(HST_STS::DEV_ERR::SET);
                    return;
                };
                let final_byte = self.control.is_set(HST_CNT::LAST_BYTE);
                self.block_data.set(byte);
                self.status
                    .modify(HST_STS::HOST_BUSY::SET + HST_STS::BYTE_DONE::SET);
                self.transfer = BlockTransfer::I2cRead {
                    address,
                    final_byte,
                };
                return;
            }
            Protocol::ProcessCall | Protocol::BlockProcess => {
                self.status.modify(HST_STS::FAILED::SET);
                return;
            }
            Protocol::Quick | Protocol::Byte | Protocol::ByteData | Protocol::WordData => {}
        }

        let Some(slave) = self.bus.slave(address) else {
            self.status.modify(HST_STS::DEV_ERR::SET);
            return;
        };
        let (command, data0, data1) = (self.command.get(), self.data0.get(), self.data1.get());
        let received = match (protocol, read) {
            (Protocol::Quick, _) => {
                let ok = slave.quick(read);
                self.status.modify(if ok {
                    HST_STS::INTR::SET
                } else {
                    HST_STS::DEV_ERR::SET
                });
                return;
            }
            (Protocol::Byte, false) => {
                let ok = slave.send_byte(command);
                self.status.modify(if ok {
                    HST_STS::INTR::SET
                } else {
                    HST_STS::DEV_ERR::SET
                });
                return;
            }
            (Protocol::ByteData, false) => {
                let ok = slave.write_byte_data(command, data0);
                self.status.modify(if ok {
                    HST_STS::INTR::SET
                } else {
                    HST_STS::DEV_ERR::SET
                });
                return;
            }
            (Protocol::WordData, false) => {
                let word = u16::from_le_bytes([data0, data1]);
                let ok = slave.write_word_data(command, word);
                self.status.modify(if ok {
                    HST_STS::INTR::SET
                } else {
                    HST_STS::DEV_ERR::SET
                });
                return;
            }
            (Protocol::Byte, true) => slave.receive_byte().map(u16::from),
            (Protocol::ByteData, true) => slave.read_byte_data(command).map(u16::from),
            _ => slave.read_word_data(command),
        };
        let Some(word) = received else {
            self.status.modify(HST_STS::DEV_ERR::SET);
            return;
        };
        let [low, high] = word.to_le_bytes();
        self.data0.set(low);
        if protocol == Protocol::WordData {
            self.data1.set(high);
        }
        self.status.modify(HST_STS::INTR::SET);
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

        // Process call is not modelled.
        smbus.write(0x00, Width::B1, 0xff);
        smbus.write(0x02, Width::B1, 0x50); // START + ProcessCall
        assert_eq!(smbus.read(0x00, Width::B1), 0x10); // FAILED
    }

    #[test]
    fn block_write_read_and_i2c_read_round_trip() {
        let mut smbus = Smbus::default();
        smbus.bus.attach(0x69, Eeprom::new(vec![0u8; 16]));

        // Block write 3 bytes starting at offset 2.
        smbus.write(0x00, Width::B1, 0xff);
        smbus.write(0x04, Width::B1, u64::from(0x69u8 << 1));
        smbus.write(0x03, Width::B1, 2);
        smbus.write(0x05, Width::B1, 3);
        smbus.write(0x07, Width::B1, 0xaa);
        smbus.write(0x02, Width::B1, 0x54); // START + Block
        for next in [Some(0xbb), Some(0xcc), None] {
            assert_eq!(smbus.read(0x00, Width::B1) & 0x81, 0x81); // BYTE_DONE | HOST_BUSY
            if let Some(b) = next {
                smbus.write(0x07, Width::B1, b);
            }
            smbus.write(0x00, Width::B1, 0x80); // W1C BYTE_DONE
        }
        assert_eq!(smbus.read(0x00, Width::B1) & 0x03, 0x02); // INTR, !HOST_BUSY

        // I2C block read 3 bytes starting at offset 2.
        smbus.write(0x00, Width::B1, 0xff);
        smbus.write(0x04, Width::B1, u64::from(0x69u8 << 1));
        smbus.write(0x06, Width::B1, 2); // DATA1 = offset
        smbus.write(0x02, Width::B1, 0x58); // START + I2cRead
        let mut got = Vec::new();
        for i in 0..3 {
            assert_eq!(smbus.read(0x00, Width::B1) & 0x81, 0x81);
            got.push(smbus.read(0x07, Width::B1) as u8);
            if i == 1 {
                smbus.write(0x02, Width::B1, 0x38); // LAST_BYTE before fetching final byte
            }
            smbus.write(0x00, Width::B1, 0x80); // W1C BYTE_DONE
        }
        assert_eq!(smbus.read(0x00, Width::B1) & 0x03, 0x02);
        assert_eq!(got, [0xaa, 0xbb, 0xcc]);
    }
}
