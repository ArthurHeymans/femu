//! Virtual USB Mass Storage (Bulk-Only Transport + SCSI) with fault injection.

use crate::bus::{SetupPacket, TransferResult, UsbDevice, UsbSpeed};

const SECTOR_SIZE: usize = 512;
const CBW_SIGNATURE: u32 = 0x4342_5355;
const CSW_SIGNATURE: u32 = 0x5342_5355;

#[derive(Debug, Default, Clone)]
pub struct StorageFaults {
    /// Next N `TEST UNIT READY` commands fail with UNIT ATTENTION.
    pub unit_attention_count: u32,
    /// Next N bulk IN transfers return STALL.
    pub stall_bulk_in_count: u32,
    /// Next N bulk IN transfers return BABBLE.
    pub babble_bulk_in_count: u32,
}

enum BotPhase {
    Command,
    DataIn {
        tag: u32,
        buf: Vec<u8>,
        offset: usize,
        status: u8,
    },
    DataOut {
        tag: u32,
        lba: u64,
        remaining_bytes: usize,
        buf: Vec<u8>,
    },
    Status {
        csw: [u8; 13],
    },
}

/// Virtual USB Mass Storage device backed by an in-memory raw disk image.
pub struct MassStorage {
    speed: UsbSpeed,
    address: u8,
    configured: bool,
    disk: Vec<u8>,
    phase: BotPhase,
    sense: (u8, u8, u8), // (sense_key, asc, ascq)
    pub faults: StorageFaults,
    pub reads: u64,
    pub writes: u64,
}

impl MassStorage {
    pub fn new(speed: UsbSpeed, mut disk: Vec<u8>) -> Self {
        if disk.is_empty() {
            disk.resize(SECTOR_SIZE * 256, 0);
        } else if !disk.len().is_multiple_of(SECTOR_SIZE) {
            let padded = disk.len().div_ceil(SECTOR_SIZE) * SECTOR_SIZE;
            disk.resize(padded, 0);
        }
        Self {
            speed,
            address: 0,
            configured: false,
            disk,
            phase: BotPhase::Command,
            sense: (0, 0, 0),
            faults: StorageFaults::default(),
            reads: 0,
            writes: 0,
        }
    }

    fn sector_count(&self) -> u32 {
        (self.disk.len() / SECTOR_SIZE) as u32
    }

    fn make_csw(tag: u32, residue: u32, status: u8) -> [u8; 13] {
        let mut csw = [0u8; 13];
        csw[0..4].copy_from_slice(&CSW_SIGNATURE.to_le_bytes());
        csw[4..8].copy_from_slice(&tag.to_le_bytes());
        csw[8..12].copy_from_slice(&residue.to_le_bytes());
        csw[12] = status;
        csw
    }

    fn device_descriptor(&self) -> [u8; 18] {
        let (bcd_lo, bcd_hi, ep0_mps) = match self.speed {
            UsbSpeed::Super => (0x00, 0x03, 9),
            _ => (0x00, 0x02, 64),
        };
        [
            18, 0x01, bcd_lo, bcd_hi, 0x00, 0x00, 0x00, ep0_mps, 0xf4, 0x46, 0x01, 0x00, 0x00,
            0x01, 0, 0, 0, 1,
        ]
    }

    fn config_descriptor(&self) -> Vec<u8> {
        let bulk_mps: u16 = match self.speed {
            UsbSpeed::High => 512,
            UsbSpeed::Super => 1024,
            _ => 64,
        };
        let total_len: u16 = 9 + 9 + 7 + 7;
        vec![
            9,
            0x02,
            (total_len & 0xff) as u8,
            (total_len >> 8) as u8,
            1,
            1,
            0,
            0x80,
            50,
            // Interface 0: Mass Storage / SCSI / BOT
            9,
            0x04,
            0,
            0,
            2,
            0x08, // Mass Storage
            0x06, // SCSI transparent command set
            0x50, // Bulk-Only Transport
            0,
            // Endpoint 1 IN (Bulk)
            7,
            0x05,
            0x81,
            0x02,
            (bulk_mps & 0xff) as u8,
            (bulk_mps >> 8) as u8,
            0,
            // Endpoint 2 OUT (Bulk)
            7,
            0x05,
            0x02,
            0x02,
            (bulk_mps & 0xff) as u8,
            (bulk_mps >> 8) as u8,
            0,
        ]
    }

    fn handle_cbw(&mut self, data: &[u8]) -> TransferResult {
        if data.len() < 31 {
            return TransferResult::Stall;
        }
        let sig = u32::from_le_bytes(data[0..4].try_into().unwrap());
        if sig != CBW_SIGNATURE {
            return TransferResult::Stall;
        }
        let tag = u32::from_le_bytes(data[4..8].try_into().unwrap());
        let transfer_len = u32::from_le_bytes(data[8..12].try_into().unwrap()) as usize;
        let cb = &data[15..31];

        match cb[0] {
            // TEST UNIT READY
            0x00 => {
                if self.faults.unit_attention_count > 0 {
                    self.faults.unit_attention_count -= 1;
                    self.sense = (0x06, 0x28, 0x00); // UNIT ATTENTION / media changed
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, 0, 1),
                    };
                } else {
                    self.sense = (0, 0, 0);
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, 0, 0),
                    };
                }
                TransferResult::Ack
            }
            // REQUEST SENSE
            0x03 => {
                let mut buf = vec![0u8; transfer_len.clamp(18, 252)];
                buf[0] = 0x70;
                buf[2] = self.sense.0;
                buf[7] = 10;
                buf[12] = self.sense.1;
                buf[13] = self.sense.2;
                self.sense = (0, 0, 0);
                buf.truncate(transfer_len);
                self.phase = BotPhase::DataIn {
                    tag,
                    buf,
                    offset: 0,
                    status: 0,
                };
                TransferResult::Ack
            }
            // INQUIRY
            0x12 => {
                let mut buf = vec![0u8; 36];
                buf[0] = 0x00; // Direct-access block device
                buf[1] = 0x80; // Removable
                buf[2] = 0x04; // SPC-2
                buf[3] = 0x02;
                buf[4] = 31;
                buf[8..16].copy_from_slice(b"FEMU    ");
                buf[16..32].copy_from_slice(b"VIRTUAL USB DISK");
                buf[32..36].copy_from_slice(b"0001");
                buf.truncate(transfer_len);
                self.phase = BotPhase::DataIn {
                    tag,
                    buf,
                    offset: 0,
                    status: 0,
                };
                TransferResult::Ack
            }
            // MODE SENSE (6)
            0x1a => {
                let mut buf = vec![3, 0, 0, 0];
                buf.truncate(transfer_len);
                self.phase = BotPhase::DataIn {
                    tag,
                    buf,
                    offset: 0,
                    status: 0,
                };
                TransferResult::Ack
            }
            // READ CAPACITY (10)
            0x25 => {
                let last_lba = self.sector_count().saturating_sub(1);
                let mut buf = [0u8; 8];
                buf[0..4].copy_from_slice(&last_lba.to_be_bytes());
                buf[4..8].copy_from_slice(&(SECTOR_SIZE as u32).to_be_bytes());
                self.phase = BotPhase::DataIn {
                    tag,
                    buf: buf[..buf.len().min(transfer_len)].to_vec(),
                    offset: 0,
                    status: 0,
                };
                TransferResult::Ack
            }
            // READ (10)
            0x28 => {
                let lba = u32::from_be_bytes(cb[2..6].try_into().unwrap()) as usize;
                let blocks = u16::from_be_bytes(cb[7..9].try_into().unwrap()) as usize;
                let start = lba.saturating_mul(SECTOR_SIZE);
                let len = blocks.saturating_mul(SECTOR_SIZE);
                if start.saturating_add(len) > self.disk.len() {
                    self.sense = (0x05, 0x21, 0x00); // ILLEGAL REQUEST / LBA out of range
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, transfer_len as u32, 1),
                    };
                } else {
                    self.reads += 1;
                    self.phase = BotPhase::DataIn {
                        tag,
                        buf: self.disk[start..start + len].to_vec(),
                        offset: 0,
                        status: 0,
                    };
                }
                TransferResult::Ack
            }
            // WRITE (10)
            0x2a => {
                let lba = u32::from_be_bytes(cb[2..6].try_into().unwrap()) as u64;
                let blocks = u16::from_be_bytes(cb[7..9].try_into().unwrap()) as usize;
                let len = blocks.saturating_mul(SECTOR_SIZE);
                self.phase = BotPhase::DataOut {
                    tag,
                    lba,
                    remaining_bytes: len,
                    buf: Vec::with_capacity(len),
                };
                TransferResult::Ack
            }
            _ => {
                self.sense = (0x05, 0x20, 0x00); // ILLEGAL REQUEST / invalid opcode
                self.phase = BotPhase::Status {
                    csw: Self::make_csw(tag, transfer_len as u32, 1),
                };
                TransferResult::Ack
            }
        }
    }
}

impl UsbDevice for MassStorage {
    fn speed(&self) -> UsbSpeed {
        self.speed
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
        self.phase = BotPhase::Command;
        self.sense = (0, 0, 0);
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
                TransferResult::Data(data[..data.len().min(req_len)].to_vec())
            }
            (0x00, 0x05) => {
                self.address = (setup.value & 0x7f) as u8;
                TransferResult::Ack
            }
            (0x00, 0x09) => {
                self.configured = (setup.value & 0xff) != 0;
                TransferResult::Ack
            }
            // CLEAR_FEATURE(ENDPOINT_HALT)
            (0x02, 0x01) if setup.value == 0 => TransferResult::Ack,
            // BOT GET_MAX_LUN
            (0xa1, 0xfe) => TransferResult::Data(vec![0u8; req_len.min(1)]),
            // BOT BULK_ONLY_RESET
            (0x21, 0xff) => {
                self.phase = BotPhase::Command;
                TransferResult::Ack
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_out(&mut self, endpoint: u8, data: &[u8]) -> TransferResult {
        if endpoint != 2 {
            return TransferResult::Stall;
        }
        match &mut self.phase {
            BotPhase::Command => self.handle_cbw(data),
            BotPhase::DataOut {
                tag,
                lba,
                remaining_bytes,
                buf,
            } => {
                let take = data.len().min(*remaining_bytes);
                buf.extend_from_slice(&data[..take]);
                *remaining_bytes -= take;
                if *remaining_bytes == 0 {
                    let start = (*lba as usize).saturating_mul(SECTOR_SIZE);
                    let status = if start.saturating_add(buf.len()) <= self.disk.len() {
                        self.disk[start..start + buf.len()].copy_from_slice(buf);
                        self.writes += 1;
                        0
                    } else {
                        1
                    };
                    let tag = *tag;
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, 0, status),
                    };
                }
                TransferResult::Ack
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        if endpoint != 1 {
            return TransferResult::Stall;
        }
        if self.faults.babble_bulk_in_count > 0 {
            self.faults.babble_bulk_in_count -= 1;
            return TransferResult::Babble;
        }
        if self.faults.stall_bulk_in_count > 0 {
            self.faults.stall_bulk_in_count -= 1;
            return TransferResult::Stall;
        }
        match &mut self.phase {
            BotPhase::DataIn {
                tag,
                buf,
                offset,
                status,
            } => {
                let remaining = buf.len() - *offset;
                let take = remaining.min(max_len);
                let out = buf[*offset..*offset + take].to_vec();
                *offset += take;
                if *offset >= buf.len() {
                    let tag = *tag;
                    let status = *status;
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, 0, status),
                    };
                }
                TransferResult::Data(out)
            }
            BotPhase::Status { csw } => {
                let out = csw[..csw.len().min(max_len)].to_vec();
                self.phase = BotPhase::Command;
                TransferResult::Data(out)
            }
            _ => TransferResult::Stall,
        }
    }
}
