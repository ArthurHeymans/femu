//! Virtual SATA disk and SATAPI optical drive models with fault injection.

use std::cell::Cell;
use std::rc::Rc;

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

fn encode_ata_string(words: &mut [u16], start: usize, count: usize, s: &str) {
    let mut bytes = vec![b' '; count * 2];
    let src = s.as_bytes();
    let n = src.len().min(bytes.len());
    bytes[..n].copy_from_slice(&src[..n]);
    for i in 0..count {
        words[start + i] = u16::from_be_bytes([bytes[i * 2], bytes[i * 2 + 1]]);
    }
}

/// Virtual SATA hard disk / SSD.
pub struct SataDisk {
    pub model: String,
    pub sector_size: u32,
    pub lba48: bool,
    pub data: Vec<u8>,
    pub faults: DriveFaults,
    pub link: LinkProfile,
    reads: Rc<Cell<u64>>,
    writes: Rc<Cell<u64>>,
    udma_mode: Option<u8>,
    /// External SATA (eSATA) port flag (`PxCMD.ESP`).
    pub esata: bool,
    /// Hot-plug capable port flag (`PxCMD.HPCP`).
    pub hot_plug: bool,
}

impl SataDisk {
    pub fn new(model: impl Into<String>, data: Vec<u8>) -> Self {
        Self {
            model: model.into(),
            sector_size: 512,
            lba48: true,
            data,
            faults: DriveFaults::default(),
            link: LinkProfile::Immediate,
            reads: Rc::new(Cell::new(0)),
            writes: Rc::new(Cell::new(0)),
            udma_mode: None,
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
        let mut words = [0u16; 256];
        words[0] = 0x0040;
        encode_ata_string(&mut words, 10, 10, "FEMUSATA0001");
        encode_ata_string(&mut words, 23, 4, "1.0");
        encode_ata_string(&mut words, 27, 20, &self.model);
        words[49] = (1 << 8) | (1 << 9);
        words[53] = 0x06; // valid PIO and UDMA mode fields
        words[63] = 7;
        words[64] = 3;
        words[76] = 6; // SATA Gen1 and Gen2, no NCQ
        words[88] = 0x7f | self.udma_mode.map_or(0, |mode| 1 << (mode + 8));
        let sectors = self.sector_count();
        let lba28 = sectors.min((1u64 << 28) - 1) as u32;
        words[60] = lba28 as u16;
        words[61] = (lba28 >> 16) as u16;
        words[80] = 0x01fe;
        // Both DMA command families implement FLUSH CACHE. The extended
        // variant is available on disks that support 48-bit LBA commands.
        words[83] = 0x5000;
        words[86] = 0x1000;
        if self.lba48 {
            words[83] |= 0x2400;
            words[86] |= 0x2400;
            words[100] = sectors as u16;
            words[101] = (sectors >> 16) as u16;
            words[102] = (sectors >> 32) as u16;
            words[103] = (sectors >> 48) as u16;
        }
        if self.sector_size > 512 {
            words[106] = 0x5000;
            let words_per_sector = self.sector_size / 2;
            words[117] = words_per_sector as u16;
            words[118] = (words_per_sector >> 16) as u16;
        }
        let mut out = Vec::with_capacity(512);
        for w in words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        out
    }

    pub fn execute_ata(&mut self, fis: &[u8; 20], write_data: Option<&[u8]>) -> CommandOutcome {
        if self.faults.permanent_hang {
            return CommandOutcome::HangBusy;
        }
        let cmd = fis[2];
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
                let (lba, count) = decode_ata_lba_count(cmd, fis);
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
                CommandOutcome::Success {
                    read_data: self.data[byte_off..byte_off + byte_len].to_vec(),
                    status: ATA_STS_DRDY,
                    transfer,
                    sector_count: 0,
                }
            }
            ATA_CMD_WRITE_DMA_EXT
            | ATA_CMD_WRITE_DMA
            | ATA_CMD_WRITE_SECTORS_EXT
            | ATA_CMD_WRITE_SECTORS => {
                let (lba, count) = decode_ata_lba_count(cmd, fis);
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
                self.data[byte_off..byte_off + byte_len].copy_from_slice(&src[..byte_len]);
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
            ATA_CMD_CHECK_POWER_MODE => CommandOutcome::Success {
                read_data: Vec::new(),
                status: ATA_STS_DRDY,
                transfer: TransferKind::NonData,
                sector_count: 0xff, // active/idle mode
            },
            ATA_CMD_SET_FEATURES if fis[3] == 3 && (0x40..=0x46).contains(&fis[12]) => {
                self.udma_mode = Some(fis[12] - 0x40);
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

fn decode_ata_lba_count(cmd: u8, fis: &[u8; 20]) -> (u64, u32) {
    if matches!(
        cmd,
        ATA_CMD_READ_DMA_EXT
            | ATA_CMD_WRITE_DMA_EXT
            | ATA_CMD_READ_SECTORS_EXT
            | ATA_CMD_WRITE_SECTORS_EXT
    ) {
        let lba = u64::from(fis[4])
            | (u64::from(fis[5]) << 8)
            | (u64::from(fis[6]) << 16)
            | (u64::from(fis[8]) << 24)
            | (u64::from(fis[9]) << 32)
            | (u64::from(fis[10]) << 40);
        let raw_count = u32::from(fis[12]) | (u32::from(fis[13]) << 8);
        let count = if raw_count == 0 { 65536 } else { raw_count };
        (lba, count)
    } else {
        let lba = u64::from(fis[4])
            | (u64::from(fis[5]) << 8)
            | (u64::from(fis[6]) << 16)
            | (u64::from(fis[7] & 0x0f) << 24);
        let raw_count = u32::from(fis[12]);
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
        let mut words = [0u16; 256];
        words[0] = 0x8580;
        encode_ata_string(&mut words, 10, 10, "FEMUATAPI001");
        encode_ata_string(&mut words, 23, 4, "1.0");
        encode_ata_string(&mut words, 27, 20, &self.model);
        words[49] = 1 << 8;
        let mut out = Vec::with_capacity(512);
        for w in words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        out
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
                let mut buf = vec![0u8; 18];
                buf[0] = 0x70;
                buf[2] = sk & 0x0f;
                buf[7] = 10;
                buf[12] = asc;
                buf[13] = ascq;
                CommandOutcome::Success {
                    read_data: buf,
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
                let mut buf = Vec::with_capacity(8);
                buf.extend_from_slice(&last_lba.to_be_bytes());
                buf.extend_from_slice(&self.sector_size.to_be_bytes());
                self.sense = (0, 0, 0);
                CommandOutcome::Success {
                    read_data: buf,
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
                let byte_off = (lba * u64::from(self.sector_size)) as usize;
                let byte_len = (u64::from(count) * u64::from(self.sector_size)) as usize;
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
