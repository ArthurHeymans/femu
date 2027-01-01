//! Virtual SATA disk and SATAPI optical drive models with fault injection.

use std::cell::Cell;
use std::rc::Rc;

use femu_storage::medium::Medium;
use femu_storage::tcg::{Direction, SecuritySubsystem};
use femu_storage::{ata, scsi};

use crate::wire::RegisterH2d;

/// SATA device signatures (AHCI 1.3.1 §3.3.9).
pub const SATA_SIG_ATA: u32 = 0x0000_0101;
pub const SATA_SIG_ATAPI: u32 = 0xeb14_0101;

// ATA command opcodes
pub const ATA_CMD_READ_SECTORS: u8 = 0x20;
pub const ATA_CMD_READ_SECTORS_EXT: u8 = 0x24;
pub const ATA_CMD_READ_DMA_EXT: u8 = 0x25;
pub const ATA_CMD_WRITE_SECTORS: u8 = 0x30;
pub const ATA_CMD_WRITE_SECTORS_EXT: u8 = 0x34;
pub const ATA_CMD_WRITE_DMA_EXT: u8 = 0x35;
pub const ATA_CMD_TRUSTED_NON_DATA: u8 = 0x5b;
pub const ATA_CMD_TRUSTED_RECEIVE: u8 = 0x5c;
pub const ATA_CMD_TRUSTED_RECEIVE_DMA: u8 = 0x5d;
pub const ATA_CMD_TRUSTED_SEND: u8 = 0x5e;
pub const ATA_CMD_TRUSTED_SEND_DMA: u8 = 0x5f;
pub const ATA_CMD_INIT_DEV_PARAMS: u8 = 0x91;
pub const ATA_CMD_PACKET: u8 = 0xa0;
pub const ATA_CMD_IDENTIFY_PACKET: u8 = 0xa1;
pub const ATA_CMD_SET_MULTIPLE_MODE: u8 = 0xc6;
pub const ATA_CMD_READ_DMA: u8 = 0xc8;
pub const ATA_CMD_WRITE_DMA: u8 = 0xca;
pub const ATA_CMD_CHECK_POWER_MODE: u8 = 0xe5;
pub const ATA_CMD_FLUSH_CACHE: u8 = 0xe7;
pub const ATA_CMD_FLUSH_CACHE_EXT: u8 = 0xea;
pub const ATA_CMD_IDENTIFY: u8 = 0xec;
pub const ATA_CMD_SET_FEATURES: u8 = 0xef;
pub const ATA_CMD_SECURITY_FREEZE_LOCK: u8 = 0xf5;

// SCSI command opcodes (ATAPI PACKET)
pub const SCSI_CMD_TEST_UNIT_READY: u8 = 0x00;
pub const SCSI_CMD_REQUEST_SENSE: u8 = 0x03;
pub const SCSI_CMD_READ_CAPACITY_10: u8 = 0x25;
pub const SCSI_CMD_READ_10: u8 = 0x28;
pub const SCSI_CMD_READ_12: u8 = 0xa8;

// ATA Status bits
pub const ATA_STS_ERR: u8 = 0x01;
pub const ATA_STS_DRQ: u8 = 0x08;
pub const ATA_STS_DRDY: u8 = 0x40;
pub const ATA_STS_BSY: u8 = 0x80;

// ATA Error bits
pub const ATA_ERR_ABRT: u8 = 0x04;
pub const ATA_ERR_UNC: u8 = 0x40;

/// Link training / flapping behavior for a port's PHY.
#[derive(Debug, Clone)]
pub enum LinkProfile {
    /// Link reaches `DET=3, SPD=Gen3, IPM=1` immediately when powered/enabled.
    Immediate,
    /// Link stays at `initial_det` until COMRESET, then steps through `post_comreset_phases`
    /// where each entry is `(duration_ns, det)` before settling at `DET=3`.
    FlappingAfterComreset {
        /// Initial `PxSSTS.DET` before COMRESET (e.g. `1` = PresentNoComm).
        initial_det: u32,
        /// Sequence of `(duration_ns, det)` phases after COMRESET de-asserts.
        post_comreset_phases: Vec<(u64, u32)>,
    },
    /// Link steps through `phases` after spin-up (without requiring COMRESET),
    /// then settles at `DET=3`.
    DelayedPhases(Vec<(u64, u32)>),
}

/// Fault injection parameters for a SATA or ATAPI device.
#[derive(Debug, Clone, Default)]
pub struct DriveFaults {
    /// Device keeps `PxTFD.BSY = 1` for this duration after link establishment.
    pub initial_bsy_delay_ns: u64,
    /// Device stays permanently `BSY = 1` until a COMRESET is issued (one-shot).
    pub stuck_bsy_until_comreset: bool,
    /// Number of initial READ DMA / READ(10) commands that fail with `PxTFD.ERR` + `PxIS.TFES`.
    pub transient_read_error_count: u32,
    /// Number of initial ATAPI `READ CAPACITY(10)` commands that fail with `UNIT ATTENTION`.
    pub atapi_unit_attention_on_capacity: u32,
    /// Number of initial ATAPI `READ(10)`/`READ(12)` commands that fail with `UNIT ATTENTION`.
    pub atapi_unit_attention_on_read: u32,
    /// One-shot command hang: leaves `PxTFD.BSY = 1` and `PxCI` set on the first read command.
    pub busy_hang_once: bool,
    /// Permanent hang: device never completes any command.
    pub permanent_hang: bool,
    /// Command completion latency in virtual nanoseconds (0 = immediate on tick).
    pub command_latency_ns: u64,
}

/// ATA/ATAPI transfer protocol for a completed command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferKind {
    NonData,
    PioIn,
    PioOut,
    Dma,
}

/// Outcome of executing an ATA or ATAPI command on a virtual drive.
#[derive(Debug)]
pub enum CommandOutcome {
    /// Command completed successfully; optionally returns data to DMA into guest PRDT.
    Success {
        /// Data to copy into guest RAM (for device-to-host reads).
        read_data: Vec<u8>,
        /// D2H status byte (typically `0x40` = DRDY).
        status: u8,
        /// Transfer protocol (controls PIO Setup vs D2H Register FIS emission).
        transfer: TransferKind,
        /// D2H Sector Count byte (e.g. `0xff` for `CHECK POWER MODE` active/idle).
        sector_count: u8,
    },
    /// Command failed with task-file error (`PxTFD.STS_ERR = 1`, `PxIS.TFES = 1`).
    TaskFileError { status: u8, error: u8 },
    /// Device hung with `PxTFD.BSY = 1`, leaving `PxCI` set until driver recovery/timeout.
    HangBusy,
}

/// Virtual SATA hard disk / SSD.
pub struct SataDisk {
    pub model: String,
    pub sector_size: u32,
    pub lba48: bool,
    pub data: Medium,
    pub faults: DriveFaults,
    pub link: LinkProfile,
    reads: Rc<Cell<u64>>,
    writes: Rc<Cell<u64>>,
    udma_mode: Option<u8>,
    /// Opal security subsystem behind TRUSTED SEND/RECEIVE.
    pub security: Option<SecuritySubsystem>,
    /// External SATA (eSATA) port flag (`PxCMD.ESP`).
    pub esata: bool,
    /// Hot-plug capable port flag (`PxCMD.HPCP`).
    pub hot_plug: bool,
}

impl SataDisk {
    pub fn new(model: impl Into<String>, data: impl Into<Medium>) -> Self {
        Self {
            model: model.into(),
            sector_size: 512,
            lba48: true,
            data: data.into(),
            faults: DriveFaults::default(),
            link: LinkProfile::Immediate,
            reads: Rc::new(Cell::new(0)),
            writes: Rc::new(Cell::new(0)),
            udma_mode: None,
            security: None,
            esata: false,
            hot_plug: false,
        }
    }

    pub fn reads_counter(&self) -> Rc<Cell<u64>> {
        self.reads.clone()
    }

    pub fn writes_counter(&self) -> Rc<Cell<u64>> {
        self.writes.clone()
    }

    pub fn sector_count(&self) -> u64 {
        (self.data.len() as u64) / u64::from(self.sector_size)
    }

    fn build_identify(&self) -> Vec<u8> {
        ata::sata(
            &self.model,
            self.sector_count(),
            self.lba48,
            self.sector_size,
            self.udma_mode,
            self.security.is_some(),
        )
    }

    pub fn execute_ata(&mut self, fis: &[u8; 20], write_data: Option<&[u8]>) -> CommandOutcome {
        self.execute_fis(zerocopy::transmute_ref!(fis), write_data)
    }

    pub(crate) fn execute_fis(
        &mut self,
        fis: &RegisterH2d,
        write_data: Option<&[u8]>,
    ) -> CommandOutcome {
        if self.faults.permanent_hang {
            return CommandOutcome::HangBusy;
        }
        let cmd = fis.command;
        match cmd {
            ATA_CMD_IDENTIFY => CommandOutcome::Success {
                read_data: self.build_identify(),
                status: ATA_STS_DRDY,
                transfer: TransferKind::PioIn,
                sector_count: 0,
            },
            ATA_CMD_READ_DMA_EXT
            | ATA_CMD_READ_DMA
            | ATA_CMD_READ_SECTORS_EXT
            | ATA_CMD_READ_SECTORS => {
                if self.faults.busy_hang_once {
                    self.faults.busy_hang_once = false;
                    return CommandOutcome::HangBusy;
                }
                if self.faults.transient_read_error_count > 0 {
                    self.faults.transient_read_error_count -= 1;
                    return CommandOutcome::TaskFileError {
                        status: ATA_STS_DRDY | ATA_STS_ERR,
                        error: ATA_ERR_UNC,
                    };
                }
                let (lba, count) = decode_ata_lba_count(fis);
                let Some((byte_off, byte_len)) = self.byte_range(lba, count) else {
                    return CommandOutcome::TaskFileError {
                        status: ATA_STS_DRDY | ATA_STS_ERR,
                        error: ATA_ERR_ABRT,
                    };
                };
                self.reads.set(self.reads.get() + 1);
                let transfer = if matches!(cmd, ATA_CMD_READ_SECTORS | ATA_CMD_READ_SECTORS_EXT) {
                    TransferKind::PioIn
                } else {
                    TransferKind::Dma
                };
                let mut read_data = vec![0; byte_len];
                self.data.read(byte_off, &mut read_data);
                CommandOutcome::Success {
                    read_data,
                    status: ATA_STS_DRDY,
                    transfer,
                    sector_count: 0,
                }
            }
            ATA_CMD_WRITE_DMA_EXT
            | ATA_CMD_WRITE_DMA
            | ATA_CMD_WRITE_SECTORS_EXT
            | ATA_CMD_WRITE_SECTORS => {
                let (lba, count) = decode_ata_lba_count(fis);
                let Some((byte_off, byte_len)) = self.byte_range(lba, count) else {
                    return CommandOutcome::TaskFileError {
                        status: ATA_STS_DRDY | ATA_STS_ERR,
                        error: ATA_ERR_ABRT,
                    };
                };
                let Some(src) = write_data.filter(|d| d.len() >= byte_len) else {
                    return CommandOutcome::TaskFileError {
                        status: ATA_STS_DRDY | ATA_STS_ERR,
                        error: ATA_ERR_ABRT,
                    };
                };
                self.data.write(byte_off, &src[..byte_len]);
                self.writes.set(self.writes.get() + 1);
                let transfer = if matches!(cmd, ATA_CMD_WRITE_SECTORS | ATA_CMD_WRITE_SECTORS_EXT) {
                    TransferKind::PioOut
                } else {
                    TransferKind::Dma
                };
                CommandOutcome::Success {
                    read_data: Vec::new(),
                    status: ATA_STS_DRDY,
                    transfer,
                    sector_count: 0,
                }
            }
            ATA_CMD_TRUSTED_NON_DATA => {
                if let Some(security) = &self.security {
                    // No TCG command goes without data. LBA bit 24, bit 0 of
                    // the device register, selects the direction.
                    let direction = if fis.device & 1 == 0 {
                        Direction::Send
                    } else {
                        Direction::Receive
                    };
                    security.refuse(direction, fis.features, decode_trusted(fis).0, 0);
                }
                trusted_outcome(None, TransferKind::NonData)
            }
            ATA_CMD_TRUSTED_RECEIVE | ATA_CMD_TRUSTED_RECEIVE_DMA => {
                let (sp_specific, length) = decode_trusted(fis);
                let reply = self
                    .security
                    .as_ref()
                    .and_then(|security| security.receive(fis.features, sp_specific, length).ok());
                let transfer = if cmd == ATA_CMD_TRUSTED_RECEIVE {
                    TransferKind::PioIn
                } else {
                    TransferKind::Dma
                };
                trusted_outcome(reply, transfer)
            }
            ATA_CMD_TRUSTED_SEND | ATA_CMD_TRUSTED_SEND_DMA => {
                let (sp_specific, length) = decode_trusted(fis);
                let accepted = self.security.as_ref().and_then(|security| {
                    let Some(data) = write_data.and_then(|data| data.get(..length)) else {
                        security.refuse(Direction::Send, fis.features, sp_specific, length);
                        return None;
                    };
                    security.send(fis.features, sp_specific, data).ok()
                });
                let transfer = if cmd == ATA_CMD_TRUSTED_SEND {
                    TransferKind::PioOut
                } else {
                    TransferKind::Dma
                };
                trusted_outcome(accepted.map(|()| Vec::new()), transfer)
            }
            ATA_CMD_CHECK_POWER_MODE => CommandOutcome::Success {
                read_data: Vec::new(),
                status: ATA_STS_DRDY,
                transfer: TransferKind::NonData,
                sector_count: 0xff, // active/idle mode
            },
            ATA_CMD_SET_FEATURES
                if fis.features == 3 && (0x40..=0x46).contains(&(fis.count.get() as u8)) =>
            {
                self.udma_mode = Some(fis.count.get() as u8 - 0x40);
                CommandOutcome::Success {
                    read_data: Vec::new(),
                    status: ATA_STS_DRDY,
                    transfer: TransferKind::NonData,
                    sector_count: 0,
                }
            }
            ATA_CMD_SET_FEATURES
            | ATA_CMD_SECURITY_FREEZE_LOCK
            | ATA_CMD_FLUSH_CACHE
            | ATA_CMD_FLUSH_CACHE_EXT
            | ATA_CMD_SET_MULTIPLE_MODE
            | ATA_CMD_INIT_DEV_PARAMS => CommandOutcome::Success {
                read_data: Vec::new(),
                status: ATA_STS_DRDY,
                transfer: TransferKind::NonData,
                sector_count: 0,
            },
            _ => CommandOutcome::TaskFileError {
                status: ATA_STS_DRDY | ATA_STS_ERR,
                error: ATA_ERR_ABRT,
            },
        }
    }

    pub(crate) fn write_byte_len(&self, fis: &RegisterH2d) -> usize {
        if matches!(
            fis.command,
            ATA_CMD_WRITE_DMA_EXT
                | ATA_CMD_WRITE_DMA
                | ATA_CMD_WRITE_SECTORS_EXT
                | ATA_CMD_WRITE_SECTORS
        ) {
            let (lba, count) = decode_ata_lba_count(fis);
            self.byte_range(lba, count).map_or(0, |(_, len)| len)
        } else if matches!(fis.command, ATA_CMD_TRUSTED_SEND | ATA_CMD_TRUSTED_SEND_DMA) {
            decode_trusted(fis).1
        } else {
            0
        }
    }

    /// How many bytes a command moves in either direction.
    pub(crate) fn transfer_len(&self, fis: &RegisterH2d) -> usize {
        match fis.command {
            ATA_CMD_IDENTIFY => 512,
            ATA_CMD_READ_DMA_EXT
            | ATA_CMD_READ_DMA
            | ATA_CMD_READ_SECTORS_EXT
            | ATA_CMD_READ_SECTORS => {
                let (lba, count) = decode_ata_lba_count(fis);
                self.byte_range(lba, count).map_or(0, |(_, len)| len)
            }
            ATA_CMD_TRUSTED_RECEIVE | ATA_CMD_TRUSTED_RECEIVE_DMA => decode_trusted(fis).1,
            _ => self.write_byte_len(fis),
        }
    }

    fn byte_range(&self, lba: u64, count: u32) -> Option<(usize, usize)> {
        let end_lba = lba.checked_add(u64::from(count))?;
        if end_lba > self.sector_count() {
            return None;
        }
        let byte_off = usize::try_from(lba.checked_mul(u64::from(self.sector_size))?).ok()?;
        let byte_len =
            usize::try_from(u64::from(count).checked_mul(u64::from(self.sector_size))?).ok()?;
        if byte_off.checked_add(byte_len)? > self.data.len() {
            return None;
        }
        Some((byte_off, byte_len))
    }
}

/// SP Specific and transfer length in bytes of TRUSTED SEND/RECEIVE (ACS-3).
/// COUNT holds bits 7:0 of the length in 512-byte blocks and LBA 7:0 bits 15:8.
/// The SP Specific field is LBA 23:8.
fn decode_trusted(fis: &RegisterH2d) -> (u16, usize) {
    let [length_high, sp_low, sp_high] = fis.lba;
    let blocks = u16::from_le_bytes([fis.count.get() as u8, length_high]);
    (
        u16::from_le_bytes([sp_low, sp_high]),
        usize::from(blocks) * 512,
    )
}

fn trusted_outcome(reply: Option<Vec<u8>>, transfer: TransferKind) -> CommandOutcome {
    match reply {
        Some(read_data) => CommandOutcome::Success {
            read_data,
            status: ATA_STS_DRDY,
            transfer,
            sector_count: 0,
        },
        None => CommandOutcome::TaskFileError {
            status: ATA_STS_DRDY | ATA_STS_ERR,
            error: ATA_ERR_ABRT,
        },
    }
}

fn decode_ata_lba_count(fis: &RegisterH2d) -> (u64, u32) {
    let [a, b, c] = fis.lba;
    if matches!(
        fis.command,
        ATA_CMD_READ_DMA_EXT
            | ATA_CMD_WRITE_DMA_EXT
            | ATA_CMD_READ_SECTORS_EXT
            | ATA_CMD_WRITE_SECTORS_EXT
    ) {
        let [d, e, f] = fis.lba_exp;
        let lba = u64::from_le_bytes([a, b, c, d, e, f, 0, 0]);
        let raw_count = u32::from(fis.count.get());
        let count = if raw_count == 0 { 65536 } else { raw_count };
        (lba, count)
    } else {
        let lba = u64::from(u32::from_le_bytes([a, b, c, fis.device & 0x0f]));
        let raw_count = u32::from(fis.count.get() as u8);
        let count = if raw_count == 0 { 256 } else { raw_count };
        (lba, count)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PendingUnitAttention {
    Capacity,
    Read,
}

/// Virtual SATAPI CD/DVD-ROM optical drive (2048-byte sectors).
pub struct AtapiDrive {
    pub model: String,
    pub sector_size: u32,
    pub data: Vec<u8>,
    pub faults: DriveFaults,
    pub link: LinkProfile,
    /// Last SCSI sense triple `(sense_key, asc, ascq)`.
    sense: (u8, u8, u8),
    /// Pending UNIT ATTENTION source consumed when `REQUEST SENSE` (`0x03`) runs.
    pending_ua: Option<PendingUnitAttention>,
    reads: Rc<Cell<u64>>,
    capacity_reads: Rc<Cell<u64>>,
}

impl AtapiDrive {
    pub fn new(model: impl Into<String>, data: Vec<u8>) -> Self {
        Self {
            model: model.into(),
            sector_size: 2048,
            data,
            faults: DriveFaults::default(),
            link: LinkProfile::Immediate,
            sense: (0, 0, 0),
            pending_ua: None,
            reads: Rc::new(Cell::new(0)),
            capacity_reads: Rc::new(Cell::new(0)),
        }
    }

    pub fn reads_counter(&self) -> Rc<Cell<u64>> {
        self.reads.clone()
    }

    pub fn capacity_reads_counter(&self) -> Rc<Cell<u64>> {
        self.capacity_reads.clone()
    }

    pub fn sector_count(&self) -> u64 {
        (self.data.len() as u64) / u64::from(self.sector_size)
    }

    fn build_identify_packet(&self) -> Vec<u8> {
        ata::atapi(&self.model)
    }

    fn check_condition(&mut self, sense_key: u8, asc: u8, ascq: u8) -> CommandOutcome {
        self.sense = (sense_key, asc, ascq);
        CommandOutcome::TaskFileError {
            status: ATA_STS_DRDY | ATA_STS_ERR,
            error: (sense_key << 4) | ATA_ERR_ABRT,
        }
    }

    pub fn execute_identify_packet(&mut self) -> CommandOutcome {
        if self.faults.permanent_hang {
            return CommandOutcome::HangBusy;
        }
        CommandOutcome::Success {
            read_data: self.build_identify_packet(),
            status: ATA_STS_DRDY,
            transfer: TransferKind::PioIn,
            sector_count: 0,
        }
    }

    pub fn execute_packet(&mut self, cdb: &[u8; 16]) -> CommandOutcome {
        if self.faults.permanent_hang {
            return CommandOutcome::HangBusy;
        }
        match cdb[0] {
            SCSI_CMD_TEST_UNIT_READY => {
                if self.sector_count() == 0 {
                    return self.check_condition(0x02, 0x3a, 0x00);
                }
                self.sense = (0, 0, 0);
                CommandOutcome::Success {
                    read_data: Vec::new(),
                    status: ATA_STS_DRDY,
                    transfer: TransferKind::NonData,
                    sector_count: 0,
                }
            }
            SCSI_CMD_REQUEST_SENSE => {
                let (sk, asc, ascq) = self.sense;
                self.sense = (0, 0, 0);
                match self.pending_ua.take() {
                    Some(PendingUnitAttention::Capacity) => {
                        self.faults.atapi_unit_attention_on_capacity = self
                            .faults
                            .atapi_unit_attention_on_capacity
                            .saturating_sub(1);
                    }
                    Some(PendingUnitAttention::Read) => {
                        self.faults.atapi_unit_attention_on_read =
                            self.faults.atapi_unit_attention_on_read.saturating_sub(1);
                    }
                    None => {}
                }
                CommandOutcome::Success {
                    read_data: scsi::request_sense((sk & 0x0f, asc, ascq)),
                    status: ATA_STS_DRDY,
                    transfer: TransferKind::Dma,
                    sector_count: 0,
                }
            }
            SCSI_CMD_READ_CAPACITY_10 => {
                if self.faults.atapi_unit_attention_on_capacity > 0 {
                    self.pending_ua = Some(PendingUnitAttention::Capacity);
                    return self.check_condition(0x06, 0x28, 0x00);
                }
                let sectors = self.sector_count();
                if sectors == 0 {
                    return self.check_condition(0x02, 0x3a, 0x00);
                }
                self.capacity_reads.set(self.capacity_reads.get() + 1);
                let last_lba = (sectors - 1).min(u64::from(u32::MAX)) as u32;
                self.sense = (0, 0, 0);
                CommandOutcome::Success {
                    read_data: scsi::read_capacity_10(last_lba, self.sector_size),
                    status: ATA_STS_DRDY,
                    transfer: TransferKind::Dma,
                    sector_count: 0,
                }
            }
            SCSI_CMD_READ_10 | SCSI_CMD_READ_12 => {
                if self.faults.busy_hang_once {
                    self.faults.busy_hang_once = false;
                    return CommandOutcome::HangBusy;
                }
                if self.faults.atapi_unit_attention_on_read > 0 {
                    self.pending_ua = Some(PendingUnitAttention::Read);
                    return self.check_condition(0x06, 0x28, 0x00);
                }
                if self.faults.transient_read_error_count > 0 {
                    self.faults.transient_read_error_count -= 1;
                    return self.check_condition(0x03, 0x11, 0x00);
                }
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]) as u64;
                let count = if cdb[0] == SCSI_CMD_READ_10 {
                    u32::from(u16::from_be_bytes([cdb[7], cdb[8]]))
                } else {
                    u32::from_be_bytes([cdb[6], cdb[7], cdb[8], cdb[9]])
                };
                if count == 0 {
                    return CommandOutcome::Success {
                        read_data: Vec::new(),
                        status: ATA_STS_DRDY,
                        transfer: TransferKind::NonData,
                        sector_count: 0,
                    };
                }
                let Some(end_lba) = lba.checked_add(u64::from(count)) else {
                    return self.check_condition(0x05, 0x21, 0x00);
                };
                if end_lba > self.sector_count() {
                    return self.check_condition(0x05, 0x21, 0x00);
                }
                let Some(byte_off) = lba
                    .checked_mul(u64::from(self.sector_size))
                    .and_then(|v| usize::try_from(v).ok())
                else {
                    return self.check_condition(0x05, 0x21, 0x00);
                };
                let Some(byte_len) = u64::from(count)
                    .checked_mul(u64::from(self.sector_size))
                    .and_then(|v| usize::try_from(v).ok())
                else {
                    return self.check_condition(0x05, 0x21, 0x00);
                };
                if byte_off
                    .checked_add(byte_len)
                    .is_none_or(|end| end > self.data.len())
                {
                    return self.check_condition(0x05, 0x21, 0x00);
                }
                self.reads.set(self.reads.get() + 1);
                self.sense = (0, 0, 0);
                CommandOutcome::Success {
                    read_data: self.data[byte_off..byte_off + byte_len].to_vec(),
                    status: ATA_STS_DRDY,
                    transfer: TransferKind::Dma,
                    sector_count: 0,
                }
            }
            _ => self.check_condition(0x05, 0x20, 0x00),
        }
    }
}

/// Any device attached to an AHCI port.
pub enum AhciDevice {
    Sata(SataDisk),
    Atapi(AtapiDrive),
}

impl AhciDevice {
    pub fn signature(&self) -> u32 {
        match self {
            Self::Sata(_) => SATA_SIG_ATA,
            Self::Atapi(_) => SATA_SIG_ATAPI,
        }
    }

    pub fn link_profile(&self) -> &LinkProfile {
        match self {
            Self::Sata(d) => &d.link,
            Self::Atapi(d) => &d.link,
        }
    }

    pub fn faults(&self) -> &DriveFaults {
        match self {
            Self::Sata(d) => &d.faults,
            Self::Atapi(d) => &d.faults,
        }
    }

    pub fn faults_mut(&mut self) -> &mut DriveFaults {
        match self {
            Self::Sata(d) => &mut d.faults,
            Self::Atapi(d) => &mut d.faults,
        }
    }

    pub fn esata(&self) -> bool {
        match self {
            Self::Sata(d) => d.esata,
            Self::Atapi(_) => false,
        }
    }

    pub fn hot_plug(&self) -> bool {
        match self {
            Self::Sata(d) => d.hot_plug,
            Self::Atapi(_) => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A READ or WRITE DMA EXT of `count` sectors at `lba`.
    fn dma_ext(command: u8, lba: u64, count: u16) -> [u8; 20] {
        let mut fis = [0; 20];
        let lba = lba.to_le_bytes();
        fis[..8].copy_from_slice(&[0x27, 0x80, command, 0, lba[0], lba[1], lba[2], 0x40]);
        fis[8..11].copy_from_slice(&lba[3..6]);
        fis[12..14].copy_from_slice(&count.to_le_bytes());
        fis
    }

    #[test]
    fn writes_to_a_mapped_image_are_read_back_but_leave_the_file() {
        let dir = std::env::temp_dir().join(format!("femu-sata-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("disk.img");
        std::fs::write(&path, vec![0u8; 64 * 512]).unwrap();
        let mut disk = SataDisk::new("MAPPED", Medium::open(&path).unwrap());
        assert_eq!(disk.sector_count(), 64);

        let data: Vec<u8> = (0..2 * 512).map(|i| i as u8).collect();
        let write = dma_ext(ATA_CMD_WRITE_DMA_EXT, 7, 2);
        assert!(matches!(
            disk.execute_ata(&write, Some(&data)),
            CommandOutcome::Success { .. }
        ));
        // The image file is left as it was.
        assert_eq!(std::fs::read(&path).unwrap(), vec![0u8; 64 * 512]);

        let CommandOutcome::Success { read_data, .. } =
            disk.execute_ata(&dma_ext(ATA_CMD_READ_DMA_EXT, 7, 2), None)
        else {
            panic!("read failed");
        };
        assert_eq!(read_data, data);
        // Past the end of the image the command aborts.
        assert!(matches!(
            disk.execute_ata(&dma_ext(ATA_CMD_READ_DMA_EXT, 63, 2), None),
            CommandOutcome::TaskFileError { .. }
        ));
        drop(disk);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn trusted_commands_take_length_and_com_id_from_the_acs3_registers() {
        let security = SecuritySubsystem::with_tper_reset();
        let mut disk = SataDisk::new("OPAL", vec![0; 4096]);
        disk.security = Some(security.clone());
        let mut run = |command, lba: [u8; 3], device, count, data: Option<&[u8]>| {
            let mut fis = [0; 20];
            fis[..8].copy_from_slice(&[0x27, 0x80, command, 1, lba[0], lba[1], lba[2], device]);
            if data.is_some() {
                fis[3] = 2;
            }
            fis[12] = count;
            matches!(disk.execute_ata(&fis, data), CommandOutcome::Success { .. })
        };
        assert!(run(ATA_CMD_TRUSTED_RECEIVE, [0, 0x34, 0x12], 0x40, 1, None));
        // Length bits 15:8 are in LBA 7:0.
        assert!(run(
            ATA_CMD_TRUSTED_RECEIVE_DMA,
            [1, 0x34, 0x12],
            0x40,
            0,
            None
        ));
        // Byte-swapped ComID, a send with too little data, and non-data
        // commands in both directions.
        assert!(!run(
            ATA_CMD_TRUSTED_RECEIVE,
            [0, 0x12, 0x34],
            0x40,
            1,
            None
        ));
        assert!(run(
            ATA_CMD_TRUSTED_SEND,
            [0, 4, 0],
            0x40,
            1,
            Some(&[0; 512])
        ));
        assert!(!run(
            ATA_CMD_TRUSTED_SEND,
            [0, 4, 0],
            0x40,
            2,
            Some(&[0; 512])
        ));
        assert!(!run(ATA_CMD_TRUSTED_NON_DATA, [0, 4, 0], 0x40, 0, None));
        assert!(!run(ATA_CMD_TRUSTED_NON_DATA, [0, 4, 0], 0x41, 0, None));
        let seen: Vec<_> = security
            .commands()
            .iter()
            .map(|c| (c.direction, c.sp_specific, c.length, c.accepted))
            .collect();
        use Direction::{Receive, Send};
        assert_eq!(
            seen,
            [
                (Receive, 0x1234, 512, true),
                (Receive, 0x1234, 131072, true),
                (Receive, 0x3412, 512, false),
                (Send, 4, 512, true),
                (Send, 4, 1024, false),
                (Send, 4, 0, false),
                (Receive, 4, 0, false),
            ]
        );
    }
}
