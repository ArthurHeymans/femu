//! ATA/IDE disk channel (legacy ports 1F0h..1F7h and 3F6h, or 170h..177h and 376h).
//!
//! Models PIO data transfers (16- and 32-bit), 28-bit/48-bit LBA and CHS
//! addressing, IDENTIFY DEVICE, READ/WRITE SECTORS (and EXT), READ/WRITE
//! MULTIPLE, READ VERIFY, SET FEATURES, INITIALIZE DEVICE PARAMETERS, EXECUTE
//! DEVICE DIAGNOSTIC, FLUSH CACHE, and software reset (SRST).

use std::collections::VecDeque;

use femu_bus::{Device, Line, Width};

/// Bytes per ATA sector.
pub const SECTOR_SIZE: usize = 512;

/// Status register bits (offset 7 read, offset 8 alternate status read).
const ST_ERR: u8 = 1 << 0;
const ST_DRQ: u8 = 1 << 3;
const ST_DSC: u8 = 1 << 4;
const ST_DRDY: u8 = 1 << 6;

/// Error register bits (offset 1 read).
const ERR_ABRT: u8 = 1 << 2;

/// Device control register bits (offset 8 write, port 3F6h/376h).
const CTRL_NIEN: u8 = 1 << 1;
const CTRL_SRST: u8 = 1 << 2;

/// Offset of the alternate status / device control register (3F6h / 376h).
pub const CONTROL_OFFSET: u64 = 8;

/// One ATA disk attached as master or slave on a channel.
pub struct AtaDrive {
    data: Vec<u8>,
    model: String,
    heads: u16,
    sectors_per_track: u16,
}

impl AtaDrive {
    /// Creates an ATA drive backed by `data`, padded up to a whole number of
    /// 512-byte sectors (at least one).
    pub fn new(mut data: Vec<u8>, model: impl Into<String>) -> Self {
        let rem = data.len() % SECTOR_SIZE;
        if rem != 0 {
            data.resize(data.len() + (SECTOR_SIZE - rem), 0);
        }
        if data.is_empty() {
            data.resize(SECTOR_SIZE, 0);
        }
        Self {
            data,
            model: model.into(),
            heads: 16,
            sectors_per_track: 63,
        }
    }

    pub fn sectors(&self) -> u64 {
        (self.data.len() / SECTOR_SIZE) as u64
    }

    pub fn data(&self) -> &[u8] {
        &self.data
    }

    fn cylinders(&self) -> u16 {
        let cyls = self.sectors() / (u64::from(self.heads) * u64::from(self.sectors_per_track));
        cyls.clamp(1, 16_383) as u16
    }

    /// Builds the 512-byte IDENTIFY DEVICE (0xEC) response block.
    fn identify_block(&self) -> [u8; SECTOR_SIZE] {
        let mut buf = [0u8; SECTOR_SIZE];
        let put = |buf: &mut [u8; SECTOR_SIZE], word: usize, val: u16| {
            let [lo, hi] = val.to_le_bytes();
            buf[word * 2] = lo;
            buf[word * 2 + 1] = hi;
        };
        let put_str = |buf: &mut [u8; SECTOR_SIZE], start_word: usize, words: usize, text: &str| {
            let bytes = text.as_bytes();
            for i in 0..words {
                let hi = bytes.get(i * 2).copied().unwrap_or(b' ');
                let lo = bytes.get(i * 2 + 1).copied().unwrap_or(b' ');
                put(buf, start_word + i, u16::from_be_bytes([hi, lo]));
            }
        };

        let sectors = self.sectors();
        let lba28 = sectors.min(0x0fff_ffff) as u32;

        put(&mut buf, 0, 0x0040); // fixed non-removable ATA disk
        put(&mut buf, 1, self.cylinders());
        put(&mut buf, 3, self.heads);
        put(&mut buf, 6, self.sectors_per_track);
        put_str(&mut buf, 10, 10, "FEMU0000000000000001"); // serial
        put_str(&mut buf, 23, 4, "1.0"); // firmware revision
        put_str(&mut buf, 27, 20, &self.model);
        put(&mut buf, 47, 0x8001); // max 1 sector per DRQ in multiple mode
        put(&mut buf, 48, 0x0001); // 32-bit I/O supported
        put(&mut buf, 49, 0x0a00); // IORDY and LBA supported (PIO only; no DMA)
        put(&mut buf, 51, 0x0200); // PIO data transfer cycle timing mode 2
        put(&mut buf, 53, 0x0003); // words 54-58 and 64-70 valid (no UDMA word 88)
        put(&mut buf, 54, self.cylinders());
        put(&mut buf, 55, self.heads);
        put(&mut buf, 56, self.sectors_per_track);
        let chs_cap = (u32::from(self.cylinders())
            * u32::from(self.heads)
            * u32::from(self.sectors_per_track))
        .min(lba28);
        put(&mut buf, 57, chs_cap as u16);
        put(&mut buf, 58, (chs_cap >> 16) as u16);
        put(&mut buf, 59, 0x0101); // multiple sector setting valid, 1 sector
        put(&mut buf, 60, lba28 as u16);
        put(&mut buf, 61, (lba28 >> 16) as u16);
        put(&mut buf, 64, 0x0003); // PIO modes 3 & 4
        put(&mut buf, 67, 120); // min PIO cycle time without IORDY (ns)
        put(&mut buf, 68, 120); // min PIO cycle time with IORDY (ns)
        put(&mut buf, 80, 0x007e); // ATA-1 through ATA-6
        put(&mut buf, 82, 0x0000);
        put(&mut buf, 83, 0x4400); // LBA48 supported (bit 10) + bit 14 required
        put(&mut buf, 84, 0x4000);
        put(&mut buf, 86, 0x0400); // LBA48 enabled
        put(&mut buf, 87, 0x4000);
        put(&mut buf, 100, sectors as u16);
        put(&mut buf, 101, (sectors >> 16) as u16);
        put(&mut buf, 102, (sectors >> 32) as u16);
        put(&mut buf, 103, (sectors >> 48) as u16);

        // Word 255: signature 0xA5 in low byte, checksum in high byte so sum == 0.
        buf[510] = 0xa5;
        let sum = buf[..511].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        buf[511] = sum.wrapping_neg();
        buf
    }

    fn read_sector(&self, lba: u64) -> Option<&[u8]> {
        let start = (lba as usize).checked_mul(SECTOR_SIZE)?;
        self.data.get(start..start + SECTOR_SIZE)
    }

    fn write_sector(&mut self, lba: u64, sector: &[u8]) -> bool {
        let Some(start) = (lba as usize).checked_mul(SECTOR_SIZE) else {
            return false;
        };
        let Some(dst) = self.data.get_mut(start..start + SECTOR_SIZE) else {
            return false;
        };
        dst.copy_from_slice(sector);
        true
    }
}

enum Transfer {
    None,
    /// Bytes waiting to be read from the data port.
    Read(VecDeque<u8>),
    /// Active PIO write: target LBA, remaining sectors, and bytes accumulated
    /// for the current 512-byte sector.
    Write {
        lba: u64,
        remaining: u64,
        buf: Vec<u8>,
    },
}

/// One IDE/ATA channel with master (`0`) and optional slave (`1`) slots.
pub struct AtaChannel {
    drives: [Option<AtaDrive>; 2],
    interrupt: Line,
    error: u8,
    features: u8,
    /// Current and previous register writes (for 48-bit LBA HOB).
    sector_count: u8,
    sector_count_prev: u8,
    lba_low: u8,
    lba_low_prev: u8,
    lba_mid: u8,
    lba_mid_prev: u8,
    lba_high: u8,
    lba_high_prev: u8,
    drive_head: u8,
    status: u8,
    control: u8,
    transfer: Transfer,
}

impl AtaChannel {
    pub fn new(interrupt: Line) -> Self {
        Self {
            drives: [None, None],
            interrupt,
            error: 0x01,
            features: 0,
            sector_count: 1,
            sector_count_prev: 0,
            lba_low: 1,
            lba_low_prev: 0,
            lba_mid: 0,
            lba_mid_prev: 0,
            lba_high: 0,
            lba_high_prev: 0,
            drive_head: 0xa0,
            status: 0,
            control: 0,
            transfer: Transfer::None,
        }
    }

    /// Attaches a drive to slot `0` (master) or `1` (slave).
    pub fn attach(&mut self, slot: usize, drive: AtaDrive) {
        assert!(slot < 2, "ATA channel has master (0) and slave (1)");
        self.drives[slot] = Some(drive);
        if self.selected_index() == slot {
            self.status = ST_DRDY | ST_DSC;
        }
    }

    pub fn has_drive(&self, slot: usize) -> bool {
        self.drives.get(slot).is_some_and(Option::is_some)
    }

    pub fn drive(&self, slot: usize) -> Option<&AtaDrive> {
        self.drives.get(slot)?.as_ref()
    }

    fn selected_index(&self) -> usize {
        usize::from((self.drive_head >> 4) & 1)
    }

    fn selected(&self) -> Option<&AtaDrive> {
        self.drives[self.selected_index()].as_ref()
    }

    fn selected_mut(&mut self) -> Option<&mut AtaDrive> {
        let idx = self.selected_index();
        self.drives[idx].as_mut()
    }

    fn raise_irq(&self) {
        if self.control & CTRL_NIEN == 0 {
            self.interrupt.pulse();
        }
    }

    fn soft_reset(&mut self) {
        self.error = 0x01;
        self.sector_count = 1;
        self.lba_low = 1;
        self.lba_mid = 0;
        self.lba_high = 0;
        self.drive_head = 0xa0;
        self.transfer = Transfer::None;
        self.status = if self.drives[0].is_some() {
            ST_DRDY | ST_DSC
        } else {
            0
        };
    }

    fn lba28_or_chs(&self, drive: &AtaDrive) -> u64 {
        if self.drive_head & 0x40 != 0 {
            u64::from(self.lba_low)
                | (u64::from(self.lba_mid) << 8)
                | (u64::from(self.lba_high) << 16)
                | (u64::from(self.drive_head & 0x0f) << 24)
        } else {
            let cyl = u64::from(self.lba_mid) | (u64::from(self.lba_high) << 8);
            let head = u64::from(self.drive_head & 0x0f);
            let sec = u64::from(self.lba_low).saturating_sub(1);
            (cyl * u64::from(drive.heads) + head) * u64::from(drive.sectors_per_track) + sec
        }
    }

    fn lba48(&self) -> u64 {
        u64::from(self.lba_low)
            | (u64::from(self.lba_mid) << 8)
            | (u64::from(self.lba_high) << 16)
            | (u64::from(self.lba_low_prev) << 24)
            | (u64::from(self.lba_mid_prev) << 32)
            | (u64::from(self.lba_high_prev) << 40)
    }

    fn count28(&self) -> u64 {
        if self.sector_count == 0 {
            256
        } else {
            u64::from(self.sector_count)
        }
    }

    fn count48(&self) -> u64 {
        let n = u64::from(self.sector_count) | (u64::from(self.sector_count_prev) << 8);
        if n == 0 { 65_536 } else { n }
    }

    fn start_read(&mut self, lba: u64, count: u64) {
        let Some(drive) = self.selected() else {
            self.abort();
            return;
        };
        let mut buf = VecDeque::with_capacity((count as usize) * SECTOR_SIZE);
        for i in 0..count {
            let Some(sec) = drive.read_sector(lba + i) else {
                self.abort();
                return;
            };
            buf.extend(sec);
        }
        self.transfer = Transfer::Read(buf);
        self.error = 0;
        self.status = ST_DRDY | ST_DSC | ST_DRQ;
        self.raise_irq();
    }

    fn start_write(&mut self, lba: u64, count: u64) {
        let Some(drive) = self.selected() else {
            self.abort();
            return;
        };
        if lba.saturating_add(count) > drive.sectors() {
            self.abort();
            return;
        }
        self.transfer = Transfer::Write {
            lba,
            remaining: count,
            buf: Vec::with_capacity(SECTOR_SIZE),
        };
        self.error = 0;
        self.status = ST_DRDY | ST_DSC | ST_DRQ;
    }

    fn abort(&mut self) {
        self.error = ERR_ABRT;
        self.status = ST_DRDY | ST_DSC | ST_ERR;
        self.transfer = Transfer::None;
        self.raise_irq();
    }

    fn execute(&mut self, cmd: u8) {
        if self.selected().is_none() {
            if cmd == 0x90 {
                self.error = 0x01;
                self.status = 0;
                self.raise_irq();
            }
            return;
        }
        match cmd {
            // IDENTIFY DEVICE
            0xec => {
                let id = self.selected().expect("checked").identify_block();
                self.transfer = Transfer::Read(id.into_iter().collect());
                self.error = 0;
                self.status = ST_DRDY | ST_DSC | ST_DRQ;
                self.raise_irq();
            }
            // READ SECTORS (28-bit) / READ MULTIPLE
            0x20 | 0x21 | 0xc4 => {
                let lba = self.lba28_or_chs(self.selected().expect("checked"));
                let count = self.count28();
                self.start_read(lba, count);
            }
            // READ SECTORS EXT (48-bit) / READ MULTIPLE EXT
            0x24 | 0x29 => {
                let lba = self.lba48();
                let count = self.count48();
                self.start_read(lba, count);
            }
            // WRITE SECTORS (28-bit) / WRITE MULTIPLE
            0x30 | 0x31 | 0xc5 => {
                let lba = self.lba28_or_chs(self.selected().expect("checked"));
                let count = self.count28();
                self.start_write(lba, count);
            }
            // WRITE SECTORS EXT (48-bit) / WRITE MULTIPLE EXT
            0x34 | 0x39 => {
                let lba = self.lba48();
                let count = self.count48();
                self.start_write(lba, count);
            }
            // EXECUTE DEVICE DIAGNOSTIC
            0x90 => {
                self.error = 0x01; // master passed
                self.lba_mid = 0;
                self.lba_high = 0;
                self.status = ST_DRDY | ST_DSC;
                self.raise_irq();
            }
            // INITIALIZE DEVICE PARAMETERS
            0x91 => {
                let spt = u16::from(self.sector_count).max(1);
                let heads = u16::from(self.drive_head & 0x0f) + 1;
                if let Some(drive) = self.selected_mut() {
                    drive.sectors_per_track = spt;
                    drive.heads = heads;
                }
                self.error = 0;
                self.status = ST_DRDY | ST_DSC;
                self.raise_irq();
            }
            // DEVICE RESET
            0x08 => {
                self.soft_reset();
                self.raise_irq();
            }
            // SET MULTIPLE MODE (IDENTIFY word 47 advertises max 1 sector/DRQ)
            0xc6 => {
                if self.sector_count <= 1 {
                    self.error = 0;
                    self.status = ST_DRDY | ST_DSC;
                    self.raise_irq();
                } else {
                    self.abort();
                }
            }
            // READ VERIFY / SET FEATURES / FLUSH / STANDBY / IDLE / RECALIBRATE / SECURITY FREEZE LOCK
            0x10..=0x1f | 0x40..=0x42 | 0xe0..=0xe3 | 0xe5 | 0xe7 | 0xea | 0xef | 0xf5 => {
                self.error = 0;
                self.status = ST_DRDY | ST_DSC;
                self.raise_irq();
            }
            // IDENTIFY PACKET DEVICE (0xA1) and unknown commands: abort so BIOS
            // recognizes this as an ATA HDD rather than ATAPI.
            _ => self.abort(),
        }
    }

    fn read_data(&mut self, width: Width) -> u64 {
        let n = width.bytes() as usize;
        let mut bytes = [0u8; 8];
        let mut next_sector = false;
        if let Transfer::Read(ref mut buf) = self.transfer {
            let before = buf.len();
            for slot in &mut bytes[..n] {
                *slot = buf.pop_front().unwrap_or(0);
            }
            if buf.is_empty() {
                self.transfer = Transfer::None;
                self.status = ST_DRDY | ST_DSC;
            } else if before > buf.len() && buf.len().is_multiple_of(SECTOR_SIZE) {
                next_sector = true;
            }
        }
        if next_sector {
            self.raise_irq();
        }
        u64::from_le_bytes(bytes)
    }

    fn write_data(&mut self, width: Width, value: u64) {
        let n = width.bytes() as usize;
        let raw = value.to_le_bytes();
        let mut done = false;
        let mut flush: Option<(u64, Vec<u8>)> = None;
        if let Transfer::Write {
            ref mut lba,
            ref mut remaining,
            ref mut buf,
        } = self.transfer
        {
            buf.extend_from_slice(&raw[..n]);
            if buf.len() >= SECTOR_SIZE {
                let sector: Vec<u8> = buf.drain(..SECTOR_SIZE).collect();
                let target_lba = *lba;
                *lba += 1;
                *remaining = remaining.saturating_sub(1);
                flush = Some((target_lba, sector));
                done = *remaining == 0;
            }
        }
        if let Some((target_lba, sector)) = flush {
            if let Some(drive) = self.selected_mut() {
                drive.write_sector(target_lba, &sector);
            }
            if done {
                self.transfer = Transfer::None;
                self.status = ST_DRDY | ST_DSC;
            }
            self.raise_irq();
        }
    }
}

impl Device for AtaChannel {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if self.selected().is_none() && offset != 6 {
            // Floating bus / absent drive: status 0x00 (or 0xFF) so BIOS
            // immediately skips an empty slave or channel.
            return 0x00;
        }
        match offset {
            0 => self.read_data(width),
            1 => u64::from(self.error),
            2 => u64::from(self.sector_count),
            3 => u64::from(self.lba_low),
            4 => u64::from(self.lba_mid),
            5 => u64::from(self.lba_high),
            6 => u64::from(self.drive_head),
            7 => u64::from(self.status),
            CONTROL_OFFSET => u64::from(self.status),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            0 => self.write_data(width, value),
            1 => self.features = byte,
            2 => {
                self.sector_count_prev = self.sector_count;
                self.sector_count = byte;
            }
            3 => {
                self.lba_low_prev = self.lba_low;
                self.lba_low = byte;
            }
            4 => {
                self.lba_mid_prev = self.lba_mid;
                self.lba_mid = byte;
            }
            5 => {
                self.lba_high_prev = self.lba_high;
                self.lba_high = byte;
            }
            6 => {
                self.drive_head = byte | 0xa0;
                self.transfer = Transfer::None;
                self.status = if self.selected().is_some() {
                    ST_DRDY | ST_DSC
                } else {
                    0
                };
            }
            7 => self.execute(byte),
            CONTROL_OFFSET => {
                let was_reset = self.control & CTRL_SRST != 0;
                self.control = byte;
                if was_reset && (byte & CTRL_SRST == 0) {
                    self.soft_reset();
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.control = 0;
        self.soft_reset();
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset {
            0 => "data",
            1 => "err/feat",
            2 => "count",
            3 => "lba_lo",
            4 => "lba_mid",
            5 => "lba_hi",
            6 => "drive_head",
            7 => "status/cmd",
            CONTROL_OFFSET => "alt_sts/ctrl",
            _ => return None,
        };
        Some(name.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identify_and_pio_read_write_round_trip() {
        let irq = Line::new();
        let mut chan = AtaChannel::new(irq.clone());
        let mut disk = vec![0u8; SECTOR_SIZE * 4];
        disk[0..4].copy_from_slice(&[0xeb, 0x3c, 0x90, 0x55]);
        disk[510..512].copy_from_slice(&[0x55, 0xaa]);
        chan.attach(0, AtaDrive::new(disk, "FEMU TEST HDD"));

        // IDENTIFY DEVICE (0xEC)
        chan.write(6, Width::B1, 0xa0);
        chan.write(7, Width::B1, 0xec);
        assert!(irq.take_edge());
        assert_eq!(chan.read(7, Width::B1) as u8, ST_DRDY | ST_DSC | ST_DRQ);
        let mut id = [0u8; SECTOR_SIZE];
        for i in 0..256 {
            let w = chan.read(0, Width::B2) as u16;
            id[i * 2..i * 2 + 2].copy_from_slice(&w.to_le_bytes());
        }
        assert_eq!(chan.read(7, Width::B1) as u8, ST_DRDY | ST_DSC);
        assert_eq!(id[510], 0xa5);
        assert_eq!(id.iter().fold(0u8, |a, &b| a.wrapping_add(b)), 0);
        assert_eq!(u16::from_le_bytes([id[120], id[121]]), 4); // 4 sectors

        // READ SECTORS (0x20) LBA 0, count 1
        chan.write(2, Width::B1, 1);
        chan.write(3, Width::B1, 0);
        chan.write(4, Width::B1, 0);
        chan.write(5, Width::B1, 0);
        chan.write(6, Width::B1, 0xe0); // LBA master
        chan.write(7, Width::B1, 0x20);
        assert!(irq.take_edge());
        let mut sec = [0u8; SECTOR_SIZE];
        for i in 0..256 {
            let w = chan.read(0, Width::B2) as u16;
            sec[i * 2..i * 2 + 2].copy_from_slice(&w.to_le_bytes());
        }
        assert_eq!(&sec[0..4], &[0xeb, 0x3c, 0x90, 0x55]);
        assert_eq!(&sec[510..512], &[0x55, 0xaa]);

        // WRITE SECTORS (0x30) LBA 2, then read back
        chan.write(2, Width::B1, 1);
        chan.write(3, Width::B1, 2);
        chan.write(4, Width::B1, 0);
        chan.write(5, Width::B1, 0);
        chan.write(6, Width::B1, 0xe0);
        chan.write(7, Width::B1, 0x30);
        for i in 0..256u16 {
            chan.write(0, Width::B2, u64::from(i.wrapping_mul(0x0101)));
        }
        assert!(irq.take_edge());
        assert_eq!(chan.read(7, Width::B1) as u8, ST_DRDY | ST_DSC);

        chan.write(2, Width::B1, 1);
        chan.write(3, Width::B1, 2);
        chan.write(6, Width::B1, 0xe0);
        chan.write(7, Width::B1, 0x20);
        assert_eq!(chan.read(0, Width::B2), 0x0000);
        assert_eq!(chan.read(0, Width::B2), 0x0101);
        assert_eq!(chan.read(0, Width::B2), 0x0202);
    }
}
