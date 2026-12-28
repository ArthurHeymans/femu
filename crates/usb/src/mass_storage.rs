//! Virtual USB Mass Storage (Bulk-Only Transport + SCSI) with fault injection.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use femu_storage::scsi;
use femu_storage::tcg::{Direction, SecuritySubsystem};
use zerocopy::{
    FromBytes, Immutable, IntoBytes, KnownLayout, big_endian as be, little_endian::U32,
};

use crate::bus::{SetupPacket, TransferResult, UsbDevice, UsbSpeed};
use crate::descriptor::{Configuration, Device};

const SECTOR_SIZE: usize = 512;
const CBW_SIGNATURE: u32 = 0x4342_5355;
const CSW_SIGNATURE: u32 = 0x5342_5355;
const BOT_DIR_IN: u8 = 0x80;
const CSW_STATUS_FAILED: u8 = 1;
const SENSE_ILLEGAL_REQUEST: (u8, u8, u8) = (0x05, 0x20, 0x00);
const SENSE_INVALID_FIELD_IN_CDB: (u8, u8, u8) = (0x05, 0x24, 0x00);
const CDB10_LEN_RANGE: std::ops::RangeInclusive<u8> = 10..=16;

#[derive(Debug, Default, Clone)]
pub struct StorageFaults {
    /// Next N `TEST UNIT READY` commands fail with UNIT ATTENTION (0x06).
    pub unit_attention_count: u32,
    /// Next N `TEST UNIT READY` commands fail with NOT READY (0x02, becoming ready).
    pub not_ready_count: u32,
    /// Next N bulk IN transfers return STALL.
    pub stall_bulk_in_count: u32,
    /// Next N bulk IN transfers return BABBLE.
    pub babble_bulk_in_count: u32,
    /// Next N `READ(10)` commands return CSW PHASE_ERROR (status=2).
    pub phase_error_on_read_count: u32,
    /// Next N `READ(10)` commands send an empty packet and report success with
    /// no residue, as a bridge with Linux `US_FL_IGNORE_RESIDUE` may.
    pub empty_read_count: u32,
    /// Next N `READ(10)` commands never send data: bulk IN is NAKed until a
    /// Bulk-Only Mass Storage Reset.
    pub hung_read_count: u32,
    /// Linux `US_FL_NO_WP_DETECT`: fail MODE SENSE(6) and MODE SENSE(10) with CHECK CONDITION.
    pub fail_mode_sense: bool,
    /// Report WP in MODE SENSE and reject WRITE(10) with DATA PROTECT.
    pub write_protected: bool,
    /// Linux `US_FL_MAX_SECTORS_64`: cap `READ(10)` data phase to N sectors with accurate residue.
    pub max_read_sectors: Option<u16>,
    /// BOT §6.7.2 case 5: end data that is shorter than the host asked for with
    /// an empty packet, not with a STALL.
    pub short_read_ends_with_zlp: bool,
    /// BOT §3.2: STALL `GET_MAX_LUN` on single-LUN devices.
    pub stall_get_max_lun: bool,
    /// Override `bMaxPacketSize0` (e.g. `Some(8)` on Full-Speed, Linux `hub_port_init`).
    pub ep0_mps_override: Option<u8>,
    /// Place Mass Storage on interface 1 with non-1 bulk endpoints (`0x83`/`0x04`).
    pub non_zero_interface: bool,
}

/// USB bulk-only transport wrappers use little endian. SCSI fields use big endian.
#[derive(FromBytes, Immutable, KnownLayout)]
#[repr(C)]
struct CommandBlockWrapper {
    signature: U32,
    tag: U32,
    transfer_length: U32,
    flags: u8,
    lun: u8,
    command_length: u8,
    command: [u8; 16],
}

/// READ, WRITE and SYNCHRONIZE CACHE share this ten-byte command format.
#[derive(FromBytes, Immutable)]
#[repr(C)]
struct BlockCommand10 {
    opcode: u8,
    flags: u8,
    lba: be::U32,
    group: u8,
    blocks: be::U16,
    control: u8,
    _padding: [u8; 6],
}

/// SECURITY PROTOCOL IN and OUT (SPC-4).
#[derive(FromBytes, Immutable)]
#[repr(C)]
struct SecurityCommand12 {
    opcode: u8,
    protocol: u8,
    sp_specific: be::U16,
    /// Bit 7 is INC_512: `length` counts 512-byte blocks instead of bytes.
    flags: u8,
    _reserved5: u8,
    length: be::U32,
    _reserved10: u8,
    control: u8,
    _padding: [u8; 4],
}

impl SecurityCommand12 {
    fn counts_blocks(&self) -> bool {
        self.flags & 0x80 != 0
    }

    fn byte_length(&self) -> u64 {
        let unit = if self.counts_blocks() { 512 } else { 1 };
        u64::from(self.length.get()) * unit
    }

    /// SIIS tables 7 and 8: the TCG protocols need a length in blocks, not zero.
    fn valid_for_tcg(&self) -> bool {
        !matches!(self.protocol, 1 | 2) || (self.counts_blocks() && self.length.get() != 0)
    }
}

#[derive(Clone, Copy, IntoBytes, Immutable)]
#[repr(C)]
struct CommandStatusWrapper {
    signature: U32,
    tag: U32,
    residue: U32,
    status: u8,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct Inquiry {
    peripheral: u8,
    removable: u8,
    version: u8,
    response_format: u8,
    additional_length: u8,
    flags: [u8; 3],
    vendor: [u8; 8],
    product: [u8; 16],
    revision: [u8; 4],
}

const DISK_INQUIRY: Inquiry = Inquiry {
    peripheral: 0,
    removable: 0x80,
    version: 4,
    response_format: 2,
    additional_length: 31,
    flags: [0; 3],
    vendor: *b"FEMU    ",
    product: *b"VIRTUAL USB DISK",
    revision: *b"0001",
};

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct ModeHeader6 {
    length: u8,
    medium: u8,
    device_specific: u8,
    descriptor_length: u8,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct ModeHeader10 {
    length: be::U16,
    medium: u8,
    device_specific: u8,
    long_lba: u8,
    reserved: u8,
    descriptor_length: be::U16,
}

enum BotPhase {
    Command,
    /// The command hangs until a reset.
    Hung,
    DataIn {
        tag: u32,
        buf: Vec<u8>,
        offset: usize,
        expected: usize,
        status: u8,
    },
    DataOut {
        tag: u32,
        lba: u64,
        remaining_bytes: usize,
        buf: Vec<u8>,
    },
    SecurityOut {
        tag: u32,
        protocol: u8,
        sp_specific: u16,
        /// Bytes the command takes; the host may announce and send more.
        length: usize,
        remaining_bytes: usize,
        buf: Vec<u8>,
    },
    /// BOT §6.7.2: STALL bulk-in on data-in error before returning CSW.
    StallThenStatus {
        csw: CommandStatusWrapper,
    },
    /// The empty packet after short data that filled the last request, or
    /// instead of any data.
    EmptyPacketThenStatus {
        csw: CommandStatusWrapper,
    },
    Status {
        csw: CommandStatusWrapper,
    },
}

/// Virtual USB Mass Storage device backed by an in-memory raw disk image.
pub struct MassStorage {
    speed: UsbSpeed,
    address: u8,
    configured: bool,
    bulk_in_halted: bool,
    disk: Rc<RefCell<Vec<u8>>>,
    phase: BotPhase,
    sense: (u8, u8, u8),
    pub faults: StorageFaults,
    /// Opal security subsystem behind SECURITY PROTOCOL IN/OUT.
    pub security: Option<SecuritySubsystem>,
    reads: Rc<Cell<u64>>,
    writes: Rc<Cell<u64>>,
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
            bulk_in_halted: false,
            disk: Rc::new(RefCell::new(disk)),
            phase: BotPhase::Command,
            sense: (0, 0, 0),
            faults: StorageFaults::default(),
            security: None,
            reads: Rc::new(Cell::new(0)),
            writes: Rc::new(Cell::new(0)),
        }
    }

    fn bulk_mps(&self) -> usize {
        match self.speed {
            UsbSpeed::High => 512,
            UsbSpeed::Super => 1024,
            _ => 64,
        }
    }

    pub fn reads_counter(&self) -> Rc<Cell<u64>> {
        Rc::clone(&self.reads)
    }

    pub fn writes_counter(&self) -> Rc<Cell<u64>> {
        Rc::clone(&self.writes)
    }

    /// Retain a readback handle before attaching the device to a USB bus.
    /// Each call returns an independent image suitable for a new machine.
    pub fn snapshot_reader(&self) -> impl Fn() -> Vec<u8> + use<> {
        let disk = Rc::clone(&self.disk);
        move || disk.borrow().clone()
    }

    fn sector_count(&self) -> u32 {
        (self.disk.borrow().len() / SECTOR_SIZE) as u32
    }

    fn make_csw(tag: u32, residue: u32, status: u8) -> CommandStatusWrapper {
        CommandStatusWrapper {
            signature: CSW_SIGNATURE.into(),
            tag: tag.into(),
            residue: residue.into(),
            status,
        }
    }

    fn msc_interface(&self) -> u8 {
        if self.faults.non_zero_interface { 1 } else { 0 }
    }

    fn bulk_in_ep(&self) -> u8 {
        if self.faults.non_zero_interface { 3 } else { 1 }
    }

    fn bulk_out_ep(&self) -> u8 {
        if self.faults.non_zero_interface { 4 } else { 2 }
    }

    fn device_descriptor(&self) -> Vec<u8> {
        let (usb, default_mps) = match self.speed {
            UsbSpeed::Super => (0x0300, 9),
            _ => (0x0200, 64),
        };
        Device {
            usb,
            class: [0; 3],
            ep0_mps: self.faults.ep0_mps_override.unwrap_or(default_mps),
            vendor: 0x46f4,
            product: 0x0001,
        }
        .descriptor()
    }

    fn config_descriptor(&self) -> Vec<u8> {
        /// Mass storage, SCSI commands, bulk-only transport.
        const BULK_ONLY: [u8; 3] = [0x08, 0x06, 0x50];
        let max_packet = match self.speed {
            UsbSpeed::High => 512,
            UsbSpeed::Super => 1024,
            UsbSpeed::Low | UsbSpeed::Full => 64,
        };
        let bulk = |config: Configuration, address| {
            let config = config.bulk(address, max_packet);
            match self.speed {
                UsbSpeed::Super => config.companion(0),
                _ => config,
            }
        };
        let mut config = Configuration::new(0x80, 50);
        if self.faults.non_zero_interface {
            config = config.vendor_interface();
        }
        config = config.interface(2, BULK_ONLY);
        config = bulk(config, 0x80 | self.bulk_in_ep());
        bulk(config, self.bulk_out_ep()).descriptor()
    }

    fn handle_cbw(&mut self, data: &[u8]) -> TransferResult {
        let Ok(cbw) = CommandBlockWrapper::ref_from_bytes(data) else {
            return TransferResult::Stall;
        };
        if cbw.signature.get() != CBW_SIGNATURE {
            return TransferResult::Stall;
        }
        let tag = cbw.tag.get();
        let transfer_len = cbw.transfer_length.get() as usize;
        let flags = cbw.flags;
        let cb = &cbw.command;
        let cb_len = cbw.command_length;
        let invalid_cmd = |this: &mut Self| {
            this.sense = SENSE_ILLEGAL_REQUEST;
            let residue = u32::try_from(transfer_len).unwrap_or(u32::MAX);
            let csw = Self::make_csw(tag, residue, CSW_STATUS_FAILED);
            this.phase = if transfer_len > 0 && (flags & BOT_DIR_IN) != 0 {
                BotPhase::StallThenStatus { csw }
            } else {
                BotPhase::Status { csw }
            };
            TransferResult::ack()
        };
        let reply = |mut buf: Vec<u8>| {
            buf.truncate(transfer_len);
            BotPhase::DataIn {
                tag,
                buf,
                offset: 0,
                expected: transfer_len,
                status: 0,
            }
        };

        match cb[0] {
            0x00 => {
                if self.faults.not_ready_count > 0 {
                    self.faults.not_ready_count -= 1;
                    self.sense = (0x02, 0x04, 0x01);
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, 0, 1),
                    };
                } else if self.faults.unit_attention_count > 0 {
                    self.faults.unit_attention_count -= 1;
                    self.sense = (0x06, 0x28, 0x00);
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, 0, 1),
                    };
                } else {
                    self.sense = (0, 0, 0);
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, 0, 0),
                    };
                }
                TransferResult::ack()
            }
            0x03 => {
                self.phase = reply(scsi::request_sense(std::mem::take(&mut self.sense)));
                TransferResult::ack()
            }
            0x12 => {
                self.phase = reply(DISK_INQUIRY.as_bytes().to_vec());
                TransferResult::ack()
            }
            0x1a | 0x5a => {
                if self.faults.fail_mode_sense {
                    self.sense = (0x05, 0x20, 0x00);
                    let csw = Self::make_csw(tag, transfer_len as u32, 1);
                    self.phase = if transfer_len > 0 {
                        BotPhase::StallThenStatus { csw }
                    } else {
                        BotPhase::Status { csw }
                    };
                } else {
                    let wp = if self.faults.write_protected { 0x80 } else { 0 };
                    let (mut buf, allocation) = if cb[0] == 0x1a {
                        let header = ModeHeader6 {
                            length: 3,
                            medium: 0,
                            device_specific: wp,
                            descriptor_length: 0,
                        };
                        (header.as_bytes().to_vec(), usize::from(cb[4]))
                    } else {
                        let header = ModeHeader10 {
                            length: 6.into(),
                            medium: 0,
                            device_specific: wp,
                            long_lba: 0,
                            reserved: 0,
                            descriptor_length: be::U16::ZERO,
                        };
                        (
                            header.as_bytes().to_vec(),
                            usize::from(u16::from_be_bytes([cb[7], cb[8]])),
                        )
                    };
                    buf.truncate(allocation);
                    self.phase = reply(buf);
                }
                TransferResult::ack()
            }
            0x25 => {
                let last_lba = self.sector_count().saturating_sub(1);
                self.phase = reply(scsi::read_capacity_10(last_lba, SECTOR_SIZE as u32));
                TransferResult::ack()
            }
            0x28 => {
                if !CDB10_LEN_RANGE.contains(&cb_len) {
                    return invalid_cmd(self);
                }
                let block: &BlockCommand10 = zerocopy::transmute_ref!(cb);
                let lba = block.lba.get() as usize;
                let blocks = usize::from(block.blocks.get());
                let start = lba.saturating_mul(SECTOR_SIZE);
                let len = blocks.saturating_mul(SECTOR_SIZE);
                if self.faults.phase_error_on_read_count > 0 {
                    self.faults.phase_error_on_read_count -= 1;
                    self.phase = BotPhase::StallThenStatus {
                        csw: Self::make_csw(tag, transfer_len as u32, 2),
                    };
                } else if len == 0 {
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, transfer_len as u32, 0),
                    };
                } else if self.faults.hung_read_count > 0 {
                    self.faults.hung_read_count -= 1;
                    self.phase = BotPhase::Hung;
                } else if self.faults.empty_read_count > 0 {
                    self.faults.empty_read_count -= 1;
                    self.phase = BotPhase::EmptyPacketThenStatus {
                        csw: Self::make_csw(tag, 0, 0),
                    };
                } else if (flags & 0x80) == 0 || transfer_len < len {
                    // BOT §6.7.2 Case 7 / direction mismatch -> Phase Error.
                    self.phase = BotPhase::StallThenStatus {
                        csw: Self::make_csw(tag, transfer_len as u32, 2),
                    };
                } else if start.saturating_add(len) > self.disk.borrow().len() {
                    self.sense = (0x05, 0x21, 0x00);
                    self.phase = BotPhase::StallThenStatus {
                        csw: Self::make_csw(tag, transfer_len as u32, 1),
                    };
                } else {
                    let capped_len = self
                        .faults
                        .max_read_sectors
                        .map_or(len, |max_s| len.min(usize::from(max_s) * SECTOR_SIZE));
                    self.reads.set(self.reads.get() + 1);
                    self.phase = BotPhase::DataIn {
                        tag,
                        buf: self.disk.borrow()[start..start + capped_len].to_vec(),
                        offset: 0,
                        expected: transfer_len,
                        status: 0,
                    };
                }
                TransferResult::ack()
            }
            // SYNCHRONIZE CACHE(10). WRITE(10) commits to the backing image
            // before returning its CSW, so there is no volatile cache to drain.
            0x35 if CDB10_LEN_RANGE.contains(&cb_len) && transfer_len == 0 => {
                let block: &BlockCommand10 = zerocopy::transmute_ref!(cb);
                let lba = block.lba.get();
                let blocks = u32::from(block.blocks.get());
                let sectors = self.sector_count();
                let invalid = lba >= sectors || blocks > sectors - lba;
                if invalid {
                    self.sense = (0x05, 0x21, 0x00);
                }
                self.phase = BotPhase::Status {
                    csw: Self::make_csw(tag, 0, u8::from(invalid)),
                };
                TransferResult::ack()
            }
            0x2a => {
                if !CDB10_LEN_RANGE.contains(&cb_len) {
                    return invalid_cmd(self);
                }
                let block: &BlockCommand10 = zerocopy::transmute_ref!(cb);
                let lba = u64::from(block.lba.get());
                let blocks = usize::from(block.blocks.get());
                let len = blocks.saturating_mul(SECTOR_SIZE);
                if len == 0 {
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, transfer_len as u32, 0),
                    };
                } else if (flags & 0x80) != 0 || transfer_len != len {
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, transfer_len as u32, 2),
                    };
                } else {
                    self.phase = BotPhase::DataOut {
                        tag,
                        lba,
                        remaining_bytes: len,
                        buf: Vec::with_capacity(len),
                    };
                }
                TransferResult::ack()
            }
            0xa2 | 0xb5 => {
                let Some(security) = self.security.clone() else {
                    return invalid_cmd(self);
                };
                let command: &SecurityCommand12 = zerocopy::transmute_ref!(cb);
                let (protocol, sp_specific) = (command.protocol, command.sp_specific.get());
                let to_host = cb[0] == 0xa2;
                let direction = if to_host {
                    Direction::Receive
                } else {
                    Direction::Send
                };
                let length = command.byte_length();
                let log_length = usize::try_from(length).unwrap_or(usize::MAX);
                if cb_len != 12 || !command.valid_for_tcg() || (!to_host && length == 0) {
                    security.refuse(direction, protocol, sp_specific, log_length);
                    let result = invalid_cmd(self);
                    self.sense = SENSE_INVALID_FIELD_IN_CDB;
                    return result;
                }
                // BOT §6.7: the CBW must provide for the length the command asks
                // for. Its direction bit counts only when there is data.
                let wrong_direction = transfer_len > 0 && to_host != (flags & BOT_DIR_IN != 0);
                if length > transfer_len as u64 || wrong_direction {
                    security.refuse(direction, protocol, sp_specific, log_length);
                    let residue = u32::try_from(transfer_len).unwrap_or(u32::MAX);
                    let csw = Self::make_csw(tag, residue, 2);
                    self.phase = if flags & BOT_DIR_IN != 0 {
                        BotPhase::StallThenStatus { csw }
                    } else {
                        BotPhase::Status { csw }
                    };
                    return TransferResult::ack();
                }
                let length = log_length;
                if to_host {
                    let Ok(data) = security.receive(protocol, sp_specific, length) else {
                        let result = invalid_cmd(self);
                        self.sense = SENSE_INVALID_FIELD_IN_CDB;
                        return result;
                    };
                    self.phase = reply(data);
                } else {
                    self.phase = BotPhase::SecurityOut {
                        tag,
                        protocol,
                        sp_specific,
                        length,
                        remaining_bytes: transfer_len,
                        buf: Vec::with_capacity(transfer_len),
                    };
                }
                TransferResult::ack()
            }
            _ => invalid_cmd(self),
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
        self.bulk_in_halted = false;
        self.phase = BotPhase::Command;
        self.sense = (0, 0, 0);
    }

    fn control(&mut self, setup: SetupPacket, _out_data: &[u8]) -> TransferResult {
        let req_len = usize::from(setup.length);
        match (setup.request_type, setup.request) {
            (0x80, 0x06) => {
                let desc_type = (setup.value >> 8) as u8;
                let data = match desc_type {
                    0x01 => self.device_descriptor(),
                    0x02 => self.config_descriptor(),
                    _ => return TransferResult::Stall,
                };
                TransferResult::Done(data[..data.len().min(req_len)].to_vec())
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
                let ep_in = u16::from(0x80 | self.bulk_in_ep());
                let ep_out = u16::from(self.bulk_out_ep());
                if setup.index == ep_in {
                    self.bulk_in_halted = false;
                    if let BotPhase::StallThenStatus { csw } = self.phase {
                        self.phase = BotPhase::Status { csw };
                    }
                    TransferResult::ack()
                } else if setup.index == ep_out {
                    TransferResult::ack()
                } else {
                    TransferResult::Stall
                }
            }
            (0xa1, 0xfe) => {
                if setup.index != u16::from(self.msc_interface()) || self.faults.stall_get_max_lun {
                    TransferResult::Stall
                } else {
                    TransferResult::Done(vec![0u8; req_len.min(1)])
                }
            }
            (0x21, 0xff) => {
                if setup.index != u16::from(self.msc_interface()) {
                    return TransferResult::Stall;
                }
                // BOT §5.3.4: Reset Recovery clears protocol phase but leaves bulk halts
                // latched until the host issues CLEAR_FEATURE(ENDPOINT_HALT).
                self.phase = BotPhase::Command;
                TransferResult::ack()
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_out(&mut self, endpoint: u8, data: &[u8]) -> TransferResult {
        if endpoint != self.bulk_out_ep() || !self.configured {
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
                    let mut disk = self.disk.borrow_mut();
                    let status = if self.faults.write_protected {
                        self.sense = (0x07, 0x27, 0x00);
                        1
                    } else if start.saturating_add(buf.len()) <= disk.len() {
                        disk[start..start + buf.len()].copy_from_slice(buf);
                        self.writes.set(self.writes.get() + 1);
                        0
                    } else {
                        self.sense = (0x05, 0x21, 0x00);
                        1
                    };
                    let tag = *tag;
                    let residue = if status == 0 { 0 } else { buf.len() as u32 };
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(tag, residue, status),
                    };
                }
                TransferResult::ack()
            }
            BotPhase::SecurityOut {
                tag,
                protocol,
                sp_specific,
                length,
                remaining_bytes,
                buf,
            } => {
                let take = data.len().min(*remaining_bytes);
                buf.extend_from_slice(&data[..take]);
                *remaining_bytes -= take;
                if *remaining_bytes == 0 {
                    let accepted = self
                        .security
                        .as_ref()
                        .is_some_and(|s| s.send(*protocol, *sp_specific, &buf[..*length]).is_ok());
                    if !accepted {
                        self.sense = SENSE_INVALID_FIELD_IN_CDB;
                    }
                    self.phase = BotPhase::Status {
                        csw: Self::make_csw(
                            *tag,
                            (buf.len() - *length) as u32,
                            u8::from(!accepted),
                        ),
                    };
                }
                TransferResult::ack()
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        if endpoint != self.bulk_in_ep() || !self.configured {
            return TransferResult::Stall;
        }
        if self.bulk_in_halted {
            return TransferResult::Stall;
        }
        if self.faults.babble_bulk_in_count > 0 {
            self.faults.babble_bulk_in_count -= 1;
            return TransferResult::Babble;
        }
        if self.faults.stall_bulk_in_count > 0 {
            self.faults.stall_bulk_in_count -= 1;
            self.bulk_in_halted = true;
            return TransferResult::Stall;
        }
        let bulk_mps = self.bulk_mps();
        match &mut self.phase {
            BotPhase::DataIn {
                tag,
                buf,
                offset,
                expected,
                status,
            } => {
                let remaining = buf.len() - *offset;
                let take = remaining.min(max_len);
                let out = buf[*offset..*offset + take].to_vec();
                *offset += take;
                if *offset >= buf.len() {
                    let residue = expected.saturating_sub(buf.len()) as u32;
                    let csw = Self::make_csw(*tag, residue, *status);
                    // BOT §6.7.2 Case 5: when device sends less than host expected and ends on
                    // a max-packet boundary, stall Bulk-IN before returning CSW.
                    let needs_stall =
                        residue > 0 && !buf.is_empty() && buf.len().is_multiple_of(bulk_mps);
                    self.phase = if needs_stall && self.faults.short_read_ends_with_zlp {
                        // A request that got less than it asked for has already
                        // seen the empty packet.
                        if take < max_len {
                            BotPhase::Status { csw }
                        } else {
                            BotPhase::EmptyPacketThenStatus { csw }
                        }
                    } else if needs_stall {
                        BotPhase::StallThenStatus { csw }
                    } else {
                        BotPhase::Status { csw }
                    };
                }
                TransferResult::Done(out)
            }
            BotPhase::StallThenStatus { .. } => {
                self.bulk_in_halted = true;
                TransferResult::Stall
            }
            BotPhase::Hung => TransferResult::Nak,
            BotPhase::EmptyPacketThenStatus { csw } => {
                self.phase = BotPhase::Status { csw: *csw };
                TransferResult::ack()
            }
            BotPhase::Status { csw } => {
                let csw = csw.as_bytes();
                let out = csw[..csw.len().min(max_len)].to_vec();
                self.phase = BotPhase::Command;
                TransferResult::Done(out)
            }
            _ => TransferResult::Stall,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Send a command and its data, and return the CSW residue and status.
    fn send(disk: &mut MassStorage, cdb: [u8; 12], cbw_length: u32, data: &[u8]) -> (u32, u8) {
        let mut cbw = vec![];
        cbw.extend(CBW_SIGNATURE.to_le_bytes());
        cbw.extend(7u32.to_le_bytes());
        cbw.extend(cbw_length.to_le_bytes());
        cbw.extend([0, 0, 12]);
        cbw.extend(cdb);
        cbw.extend([0; 4]);
        disk.transfer_out(2, &cbw);
        disk.transfer_out(2, data);
        let TransferResult::Done(csw) = disk.transfer_in(1, 13) else {
            panic!("no CSW");
        };
        (u32::from_le_bytes(csw[8..12].try_into().unwrap()), csw[12])
    }

    #[test]
    fn security_out_counts_blocks_and_reports_unused_data() {
        let security = SecuritySubsystem::with_tper_reset();
        let mut disk = MassStorage::new(UsbSpeed::High, vec![]);
        disk.security = Some(security.clone());
        disk.configured = true;
        let cdb = |com_id: [u8; 2], inc_512, length| {
            [
                0xb5, 2, com_id[0], com_id[1], inc_512, 0, 0, 0, 0, length, 0, 0,
            ]
        };
        assert_eq!(
            send(&mut disk, cdb([0, 4], 0x80, 1), 512, &[0; 512]),
            (0, 0)
        );
        // The host announces and sends more than the command takes.
        let twice = [0; 1024];
        assert_eq!(
            send(&mut disk, cdb([0, 4], 0x80, 1), 1024, &twice),
            (512, 0)
        );
        // Byte-swapped ComID.
        assert_eq!(
            send(&mut disk, cdb([4, 0], 0x80, 1), 512, &[0; 512]),
            (0, 1)
        );
        assert_eq!(disk.sense, SENSE_INVALID_FIELD_IN_CDB);
        // INC_512 clear: refused before any data moves.
        let (_, status) = send(&mut disk, cdb([0, 4], 0, 200), 200, &[]);
        assert_eq!((status, disk.sense), (1, SENSE_INVALID_FIELD_IN_CDB));
        let seen: Vec<_> = security
            .commands()
            .iter()
            .map(|c| (c.sp_specific, c.length, c.accepted))
            .collect();
        assert_eq!(
            seen,
            [
                (4, 512, true),
                (4, 512, true),
                (0x400, 512, false),
                (4, 200, false),
            ]
        );
    }
}
