//! Minimal PCIe NVMe 1.4 controller model for UEFI boot firmware.
//!
//! Supports Admin queues (Identify Controller/Namespace/NSList, Create/Delete
//! I/O SQ/CQ, Set/Get Features, Get Log Page) and NVM I/O queues (Read, Write,
//! Flush) with PRP1, PRP2, and single-level PRP lists.
//!
//! Doorbell writes set a pending flag; the chipset calls [`Nvme::process`]
//! with mutable access to guest [`Ram`] to perform DMA and post completions.

use std::collections::BTreeMap;

use femu_bus::{Device, Ram, Width};
use femu_pci::{Identity, PcieFunction};

/// NVMe controller MMIO BAR0 size (16 KiB).
pub const BAR0_SIZE: u32 = 0x4000;

/// Sector size in bytes (512 bytes, `2^9`).
const SECTOR_SIZE: usize = 512;

// NVMe controller register offsets.
const REG_CAP_LO: u64 = 0x00;
const REG_CAP_HI: u64 = 0x04;
const REG_VS: u64 = 0x08;
const REG_INTMS: u64 = 0x0c;
const REG_INTMC: u64 = 0x10;
const REG_CC: u64 = 0x14;
const REG_CSTS: u64 = 0x1c;
const REG_AQA: u64 = 0x24;
const REG_ASQ_LO: u64 = 0x28;
const REG_ASQ_HI: u64 = 0x2c;
const REG_ACQ_LO: u64 = 0x30;
const REG_ACQ_HI: u64 = 0x34;

// Admin opcodes.
const ADMIN_DELETE_SQ: u8 = 0x00;
const ADMIN_CREATE_SQ: u8 = 0x01;
const ADMIN_GET_LOG_PAGE: u8 = 0x02;
const ADMIN_DELETE_CQ: u8 = 0x04;
const ADMIN_CREATE_CQ: u8 = 0x05;
const ADMIN_IDENTIFY: u8 = 0x06;
const ADMIN_ABORT: u8 = 0x08;
const ADMIN_SET_FEATURES: u8 = 0x09;
const ADMIN_GET_FEATURES: u8 = 0x0a;
const ADMIN_ASYNC_EVENT: u8 = 0x0c;

// NVM I/O opcodes.
const NVM_FLUSH: u8 = 0x00;
const NVM_WRITE: u8 = 0x01;
const NVM_READ: u8 = 0x02;

#[derive(Clone, Debug)]
struct SubQueue {
    base: u64,
    size: u16, // number of entries (1-based)
    head: u16,
    tail: u16,
    cqid: u16,
}

#[derive(Clone, Debug)]
struct CompQueue {
    base: u64,
    size: u16, // number of entries (1-based)
    head: u16,
    tail: u16,
    phase: bool,
}

struct Cqe {
    cqid: u16,
    sqid: u16,
    sq_head: u16,
    cid: u16,
    dw0: u32,
    status: u16,
}

/// NVMe controller state + PCIe configuration space + backing disk image.
pub struct Nvme {
    pub pci: PcieFunction,
    disk: Vec<u8>,
    intms: u32,
    cc: u32,
    csts: u32,
    aqa: u32,
    asq: u64,
    acq: u64,
    sqs: BTreeMap<u16, SubQueue>,
    cqs: BTreeMap<u16, CompQueue>,
    pending: bool,
    pub reads: u64,
    pub writes: u64,
}

impl Nvme {
    /// Creates a new NVMe controller backed by `disk` (padded to a 512-byte multiple).
    pub fn new(mut disk: Vec<u8>) -> Self {
        if disk.is_empty() {
            disk.resize(SECTOR_SIZE * 2048, 0);
        } else if !disk.len().is_multiple_of(SECTOR_SIZE) {
            let rem = SECTOR_SIZE - (disk.len() % SECTOR_SIZE);
            disk.resize(disk.len() + rem, 0);
        }
        let mut pci = PcieFunction::new(Identity {
            vendor: 0x144d, // Samsung
            device: 0xa808, // NVMe SSD Controller
            revision: 0x00,
            class: 0x01_08_02, // Mass Storage / Non-Volatile Memory / NVM Express
            header_type: 0x00,
        });
        // BAR0/BAR1: 16 KiB 64-bit non-prefetchable MMIO; BAR2..BAR5 unimplemented.
        pci.header.set_mmio64_bar(0, BAR0_SIZE, false);
        for i in 2..6 {
            pci.header.set_unused_bar(i);
        }
        // Subsystem vendor/device ID.
        pci.header.write(0x2c, Width::B4, 0xa808_144d);
        Self {
            pci,
            disk,
            intms: 0,
            cc: 0,
            csts: 0,
            aqa: 0,
            asq: 0,
            acq: 0,
            sqs: BTreeMap::new(),
            cqs: BTreeMap::new(),
            pending: false,
            reads: 0,
            writes: 0,
        }
    }

    /// Returns the enabled BAR0 MMIO base address, if Memory Space Enable (bit 1) is set.
    pub fn bar0(&self) -> Option<u64> {
        let cmd = self.pci.header.command.get();
        if cmd & 0x2 == 0 {
            return None;
        }
        let lo = u64::from(self.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.pci.header.bar[1].get());
        let addr = lo | (hi << 32);
        if addr == 0 || addr == 0xffff_c000 || addr == 0xffff_ffff_ffff_c000 {
            return None;
        }
        Some(addr)
    }

    pub fn has_pending(&self) -> bool {
        self.pending
    }

    pub fn disk_bytes(&self) -> Vec<u8> {
        self.disk.clone()
    }

    const MAX_QUEUE_ENTRIES: u16 = 256;
    const MAX_COMMANDS_PER_TICK: usize = 64;

    fn cap(&self) -> u64 {
        // MQES=255 (256 entries), CQR=1, TO=20 (10s), DSTRD=0, CSS=1 (NVM), MPSMIN=0, MPSMAX=0
        0x00ff | (1u64 << 16) | (0x14u64 << 24) | (1u64 << 37)
    }

    fn reset_queues(&mut self) {
        self.sqs.clear();
        self.cqs.clear();
        self.pending = false;
    }

    fn enable_controller(&mut self) {
        let asqs = (((self.aqa & 0x0fff) as u16) + 1).max(2);
        let acqs = ((((self.aqa >> 16) & 0x0fff) as u16) + 1).max(2);
        self.sqs.insert(
            0,
            SubQueue {
                base: self.asq & !0xfff,
                size: asqs,
                head: 0,
                tail: 0,
                cqid: 0,
            },
        );
        self.cqs.insert(
            0,
            CompQueue {
                base: self.acq & !0xfff,
                size: acqs,
                head: 0,
                tail: 0,
                phase: true,
            },
        );
        self.csts = 1; // RDY = 1
    }

    /// Processes pending submission queue entries using DMA against `ram`
    /// with identity address translation.
    pub fn process(&mut self, ram: &mut Ram) {
        self.process_dma(ram, |_, addr| Some(addr));
    }

    /// Processes up to [`Self::MAX_COMMANDS_PER_TICK`] pending submission queue
    /// entries using DMA against `ram`, translating device IOVAs to physical RAM
    /// addresses via `translate`. Returns early if PCI Bus Master Enable is off.
    pub fn process_dma(&mut self, ram: &mut Ram, translate: impl Fn(&mut Ram, u64) -> Option<u64>) {
        if !self.pending || self.csts & 1 == 0 {
            return;
        }
        // PCI Command bit 2 = Bus Master Enable.
        if self.pci.header.command.get() & 0x4 == 0 {
            return;
        }
        self.pending = false;
        let mut dma = Dma { ram, translate };
        let qids: Vec<u16> = self.sqs.keys().copied().collect();
        let mut budget = Self::MAX_COMMANDS_PER_TICK;
        for qid in qids {
            while budget > 0 {
                let (sq_base, sq_head, sq_size, cqid) = match self.sqs.get(&qid) {
                    Some(sq) if sq.size > 0 && sq.head != sq.tail && sq.tail < sq.size => {
                        (sq.base, sq.head, sq.size, sq.cqid)
                    }
                    _ => break,
                };
                budget -= 1;
                let sqe_addr = sq_base.wrapping_add(u64::from(sq_head) * 64);
                let mut sqe = [0u32; 16];
                let mut ok = true;
                for (i, w) in sqe.iter_mut().enumerate() {
                    let Some(val) = dma.read(sqe_addr.wrapping_add((i as u64) * 4), Width::B4)
                    else {
                        ok = false;
                        break;
                    };
                    *w = val as u32;
                }
                let next_head = (sq_head + 1) % sq_size;
                if let Some(sq) = self.sqs.get_mut(&qid) {
                    sq.head = next_head;
                }
                if !ok {
                    continue;
                }

                let cid = (sqe[0] >> 16) as u16;
                let (status, dw0) = if qid == 0 {
                    self.exec_admin(&sqe, &mut dma)
                } else {
                    self.exec_nvm(&sqe, &mut dma)
                };
                if let Some(status) = status {
                    self.post_cqe(
                        &mut dma,
                        Cqe {
                            cqid,
                            sqid: qid,
                            sq_head: next_head,
                            cid,
                            dw0,
                            status,
                        },
                    );
                }
            }
        }
        if self
            .sqs
            .values()
            .any(|sq| sq.size > 0 && sq.head != sq.tail && sq.tail < sq.size)
        {
            self.pending = true;
        }
    }

    fn post_cqe<F: Fn(&mut Ram, u64) -> Option<u64>>(&mut self, dma: &mut Dma<'_, F>, cqe: Cqe) {
        let Some(cq) = self.cqs.get_mut(&cqe.cqid) else {
            return;
        };
        if cq.size == 0 {
            return;
        }
        let cqe_addr = cq.base.wrapping_add(u64::from(cq.tail) * 16);
        let phase_bit = u32::from(cq.phase);
        let dw2 = u32::from(cqe.sq_head) | (u32::from(cqe.sqid) << 16);
        let dw3 = u32::from(cqe.cid) | (phase_bit << 16) | (u32::from(cqe.status) << 17);
        dma.write(cqe_addr, Width::B4, u64::from(cqe.dw0));
        dma.write(cqe_addr.wrapping_add(4), Width::B4, 0);
        dma.write(cqe_addr.wrapping_add(8), Width::B4, u64::from(dw2));
        dma.write(cqe_addr.wrapping_add(12), Width::B4, u64::from(dw3));
        cq.tail += 1;
        if cq.tail >= cq.size {
            cq.tail = 0;
            cq.phase = !cq.phase;
        }
    }

    fn exec_admin<F: Fn(&mut Ram, u64) -> Option<u64>>(
        &mut self,
        sqe: &[u32; 16],
        dma: &mut Dma<'_, F>,
    ) -> (Option<u16>, u32) {
        let opcode = (sqe[0] & 0xff) as u8;
        let nsid = sqe[1];
        let prp1 = u64::from(sqe[6]) | (u64::from(sqe[7]) << 32);
        let prp2 = u64::from(sqe[8]) | (u64::from(sqe[9]) << 32);
        let cdw10 = sqe[10];
        let cdw11 = sqe[11];

        match opcode {
            ADMIN_IDENTIFY => {
                let cns = cdw10 & 0xff;
                let mut buf = [0u8; 4096];
                match cns {
                    0x01 => {
                        // Identify Controller
                        buf[0..2].copy_from_slice(&0x144du16.to_le_bytes()); // VID
                        buf[2..4].copy_from_slice(&0x144du16.to_le_bytes()); // SSVID
                        write_ascii(&mut buf[4..24], b"FEMU-NVME-0001"); // SN
                        write_ascii(&mut buf[24..64], b"FEMU NVMe SSD"); // MN
                        write_ascii(&mut buf[64..72], b"1.0"); // FR
                        buf[77] = 5; // MDTS = 2^5 * 4 KiB = 128 KiB
                        buf[80..84].copy_from_slice(&0x0001_0400u32.to_le_bytes()); // VER 1.4
                        buf[512] = 0x66; // SQES (64 bytes min/max)
                        buf[513] = 0x44; // CQES (16 bytes min/max)
                        buf[516..520].copy_from_slice(&1u32.to_le_bytes()); // NN = 1 namespace
                    }
                    0x00 => {
                        // Identify Namespace
                        if nsid == 1 {
                            let sectors = (self.disk.len() / SECTOR_SIZE) as u64;
                            buf[0..8].copy_from_slice(&sectors.to_le_bytes()); // NSZE
                            buf[8..16].copy_from_slice(&sectors.to_le_bytes()); // NCAP
                            buf[16..24].copy_from_slice(&sectors.to_le_bytes()); // NUSE
                            buf[25] = 0; // NLBAF = 0 (1 format)
                            buf[26] = 0; // FLBAS = format 0
                            // LBAF0 at offset 128: LBADS = 9 (512 bytes) in bits 23:16
                            buf[128..132].copy_from_slice(&(9u32 << 16).to_le_bytes());
                        }
                    }
                    0x02 => {
                        // Active Namespace ID List
                        buf[0..4].copy_from_slice(&1u32.to_le_bytes());
                    }
                    _ => {}
                }
                dma_write_prp(dma, prp1, prp2, &buf);
                (Some(0), 0)
            }
            ADMIN_CREATE_CQ => {
                let qid = (cdw10 & 0xffff) as u16;
                let size = ((cdw10 >> 16) & 0xffff) + 1;
                if qid == 0 || size < 2 || size > u32::from(Self::MAX_QUEUE_ENTRIES) {
                    return (Some(0x0102), 0); // Invalid Queue Size / Identifier
                }
                self.cqs.insert(
                    qid,
                    CompQueue {
                        base: prp1 & !0xfff,
                        size: size as u16,
                        head: 0,
                        tail: 0,
                        phase: true,
                    },
                );
                (Some(0), 0)
            }
            ADMIN_CREATE_SQ => {
                let qid = (cdw10 & 0xffff) as u16;
                let size = ((cdw10 >> 16) & 0xffff) + 1;
                let cqid = (cdw11 >> 16) as u16;
                if qid == 0
                    || size < 2
                    || size > u32::from(Self::MAX_QUEUE_ENTRIES)
                    || !self.cqs.contains_key(&cqid)
                {
                    return (Some(0x0102), 0);
                }
                self.sqs.insert(
                    qid,
                    SubQueue {
                        base: prp1 & !0xfff,
                        size: size as u16,
                        head: 0,
                        tail: 0,
                        cqid,
                    },
                );
                (Some(0), 0)
            }
            ADMIN_DELETE_SQ => {
                let qid = (cdw10 & 0xffff) as u16;
                self.sqs.remove(&qid);
                (Some(0), 0)
            }
            ADMIN_DELETE_CQ => {
                let qid = (cdw10 & 0xffff) as u16;
                self.cqs.remove(&qid);
                (Some(0), 0)
            }
            ADMIN_SET_FEATURES => {
                let fid = cdw10 & 0xff;
                let dw0 = if fid == 0x07 {
                    // Number of Queues: report 15 (16 queues) for both SQ and CQ.
                    0x000f_000f
                } else {
                    0
                };
                (Some(0), dw0)
            }
            ADMIN_GET_FEATURES => {
                let fid = cdw10 & 0xff;
                let dw0 = if fid == 0x07 { 0x000f_000f } else { 0 };
                (Some(0), dw0)
            }
            ADMIN_GET_LOG_PAGE => {
                let numdl = (cdw10 >> 16) as usize;
                let len = ((numdl + 1) * 4).min(4096);
                let zeros = vec![0u8; len];
                dma_write_prp(dma, prp1, prp2, &zeros);
                (Some(0), 0)
            }
            ADMIN_ASYNC_EVENT => {
                // Leave asynchronous event request outstanding (no immediate CQE).
                (None, 0)
            }
            ADMIN_ABORT => (Some(0), 0),
            _ => (Some(0), 0),
        }
    }

    fn exec_nvm<F: Fn(&mut Ram, u64) -> Option<u64>>(
        &mut self,
        sqe: &[u32; 16],
        dma: &mut Dma<'_, F>,
    ) -> (Option<u16>, u32) {
        let opcode = (sqe[0] & 0xff) as u8;
        let prp1 = u64::from(sqe[6]) | (u64::from(sqe[7]) << 32);
        let prp2 = u64::from(sqe[8]) | (u64::from(sqe[9]) << 32);
        let slba = u64::from(sqe[10]) | (u64::from(sqe[11]) << 32);
        let nlb = u64::from(sqe[12] & 0xffff) + 1;

        match opcode {
            NVM_READ => {
                let Some(byte_off) = slba.checked_mul(SECTOR_SIZE as u64) else {
                    return (Some(0x0080), 0); // LBA Out of Range
                };
                let Some(byte_len) = nlb.checked_mul(SECTOR_SIZE as u64) else {
                    return (Some(0x0080), 0);
                };
                let Some(end) = byte_off.checked_add(byte_len) else {
                    return (Some(0x0080), 0);
                };
                if end > self.disk.len() as u64 {
                    return (Some(0x0080), 0);
                }
                self.reads += 1;
                let data = &self.disk[byte_off as usize..end as usize];
                dma_write_prp(dma, prp1, prp2, data);
                (Some(0), 0)
            }
            NVM_WRITE => {
                let Some(byte_off) = slba.checked_mul(SECTOR_SIZE as u64) else {
                    return (Some(0x0080), 0);
                };
                let Some(byte_len) = nlb.checked_mul(SECTOR_SIZE as u64) else {
                    return (Some(0x0080), 0);
                };
                let Some(end) = byte_off.checked_add(byte_len) else {
                    return (Some(0x0080), 0);
                };
                if end > self.disk.len() as u64 {
                    return (Some(0x0080), 0);
                }
                self.writes += 1;
                let mut data = vec![0u8; byte_len as usize];
                dma_read_prp(dma, prp1, prp2, &mut data);
                self.disk[byte_off as usize..end as usize].copy_from_slice(&data);
                (Some(0), 0)
            }
            NVM_FLUSH => (Some(0), 0),
            _ => (Some(0), 0),
        }
    }
}

struct Dma<'a, F> {
    ram: &'a mut Ram,
    translate: F,
}

impl<F: Fn(&mut Ram, u64) -> Option<u64>> Dma<'_, F> {
    fn read(&mut self, addr: u64, width: Width) -> Option<u64> {
        let pa = (self.translate)(self.ram, addr)?;
        Some(self.ram.read(pa, width))
    }

    fn write(&mut self, addr: u64, width: Width, val: u64) -> bool {
        let Some(pa) = (self.translate)(self.ram, addr) else {
            return false;
        };
        self.ram.write(pa, width, val);
        true
    }

    fn write_bytes(&mut self, mut addr: u64, mut bytes: &[u8]) {
        while !bytes.is_empty() {
            let page_rem = 0x1000 - (addr as usize & 0xfff);
            let chunk = page_rem.min(bytes.len());
            if let Some(pa) = (self.translate)(self.ram, addr) {
                for (i, &b) in bytes[..chunk].iter().enumerate() {
                    self.ram.write(pa + i as u64, Width::B1, u64::from(b));
                }
            }
            addr = addr.wrapping_add(chunk as u64);
            bytes = &bytes[chunk..];
        }
    }

    fn read_bytes(&mut self, mut addr: u64, mut bytes: &mut [u8]) {
        while !bytes.is_empty() {
            let page_rem = 0x1000 - (addr as usize & 0xfff);
            let chunk = page_rem.min(bytes.len());
            if let Some(pa) = (self.translate)(self.ram, addr) {
                for (i, b) in bytes[..chunk].iter_mut().enumerate() {
                    *b = self.ram.read(pa + i as u64, Width::B1) as u8;
                }
            }
            addr = addr.wrapping_add(chunk as u64);
            bytes = &mut bytes[chunk..];
        }
    }
}

fn write_ascii(dst: &mut [u8], s: &[u8]) {
    dst.fill(b' ');
    let n = s.len().min(dst.len());
    dst[..n].copy_from_slice(&s[..n]);
}

/// Transfers `data` into guest `ram` following NVMe PRP1 / PRP2 / PRP list rules (4 KiB pages).
fn dma_write_prp<F: Fn(&mut Ram, u64) -> Option<u64>>(
    dma: &mut Dma<'_, F>,
    prp1: u64,
    prp2: u64,
    data: &[u8],
) {
    let mut done = 0usize;
    let first_chunk = (0x1000 - (prp1 as usize & 0xfff)).min(data.len());
    dma.write_bytes(prp1, &data[..first_chunk]);
    done += first_chunk;
    if done >= data.len() {
        return;
    }
    let remaining = data.len() - done;
    if remaining <= 0x1000 {
        // PRP2 is a direct second page address.
        dma.write_bytes(prp2, &data[done..]);
        return;
    }
    // PRP2 points to a PRP list of 64-bit page addresses.
    let mut list_addr = prp2;
    while done < data.len() {
        let Some(entry) = dma.read(list_addr, Width::B8) else {
            return;
        };
        list_addr = list_addr.wrapping_add(8);
        let chunk = 0x1000.min(data.len() - done);
        dma.write_bytes(entry, &data[done..done + chunk]);
        done += chunk;
    }
}

/// Transfers `data.len()` bytes from guest `ram` following NVMe PRP1 / PRP2 / PRP list rules.
fn dma_read_prp<F: Fn(&mut Ram, u64) -> Option<u64>>(
    dma: &mut Dma<'_, F>,
    prp1: u64,
    prp2: u64,
    data: &mut [u8],
) {
    let mut done = 0usize;
    let first_chunk = (0x1000 - (prp1 as usize & 0xfff)).min(data.len());
    dma.read_bytes(prp1, &mut data[..first_chunk]);
    done += first_chunk;
    if done >= data.len() {
        return;
    }
    let remaining = data.len() - done;
    if remaining <= 0x1000 {
        dma.read_bytes(prp2, &mut data[done..]);
        return;
    }
    let mut list_addr = prp2;
    while done < data.len() {
        let Some(entry) = dma.read(list_addr, Width::B8) else {
            return;
        };
        list_addr = list_addr.wrapping_add(8);
        let chunk = 0x1000.min(data.len() - done);
        dma.read_bytes(entry, &mut data[done..done + chunk]);
        done += chunk;
    }
}

impl Device for Nvme {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if width == Width::B8 && offset == REG_CAP_LO {
            return self.cap();
        }
        if width == Width::B8 && offset == REG_ASQ_LO {
            return self.asq;
        }
        if width == Width::B8 && offset == REG_ACQ_LO {
            return self.acq;
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let val = match aligned {
            REG_CAP_LO => self.cap() as u32,
            REG_CAP_HI => (self.cap() >> 32) as u32,
            REG_VS => 0x0001_0400,
            REG_INTMS | REG_INTMC => self.intms,
            REG_CC => self.cc,
            REG_CSTS => self.csts,
            REG_AQA => self.aqa,
            REG_ASQ_LO => self.asq as u32,
            REG_ASQ_HI => (self.asq >> 32) as u32,
            REG_ACQ_LO => self.acq as u32,
            REG_ACQ_HI => (self.acq >> 32) as u32,
            _ => 0,
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if width == Width::B8 {
            match offset {
                REG_ASQ_LO => {
                    self.asq = value;
                    return;
                }
                REG_ACQ_LO => {
                    self.acq = value;
                    return;
                }
                _ => {}
            }
        }
        let aligned = offset & !3;
        let val32 = value as u32;
        if aligned >= 0x1000 {
            let db_index = ((aligned - 0x1000) / 4) as u16;
            let qid = db_index / 2;
            let is_cq = db_index % 2 == 1;
            if is_cq {
                let head = (val32 & 0xffff) as u16;
                if let Some(cq) = self.cqs.get_mut(&qid)
                    && head < cq.size
                {
                    cq.head = head;
                }
            } else {
                let tail = (val32 & 0xffff) as u16;
                if let Some(sq) = self.sqs.get_mut(&qid)
                    && tail < sq.size
                {
                    sq.tail = tail;
                    self.pending = true;
                }
            }
            return;
        }
        match aligned {
            REG_INTMS => self.intms |= val32,
            REG_INTMC => self.intms &= !val32,
            REG_CC => {
                let was_en = self.cc & 1 != 0;
                self.cc = val32;
                let now_en = self.cc & 1 != 0;
                if !was_en && now_en {
                    self.enable_controller();
                } else if was_en && !now_en {
                    self.csts = 0;
                    self.reset_queues();
                }
            }
            REG_AQA => self.aqa = val32,
            REG_ASQ_LO => self.asq = (self.asq & 0xffff_ffff_0000_0000) | u64::from(val32),
            REG_ASQ_HI => self.asq = (self.asq & 0x0000_0000_ffff_ffff) | (u64::from(val32) << 32),
            REG_ACQ_LO => self.acq = (self.acq & 0xffff_ffff_0000_0000) | u64::from(val32),
            REG_ACQ_HI => self.acq = (self.acq & 0x0000_0000_ffff_ffff) | (u64::from(val32) << 32),
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & !3 {
            REG_CAP_LO => Some("cap_lo".into()),
            REG_CAP_HI => Some("cap_hi".into()),
            REG_VS => Some("vs".into()),
            REG_CC => Some("cc".into()),
            REG_CSTS => Some("csts".into()),
            REG_AQA => Some("aqa".into()),
            REG_ASQ_LO => Some("asq_lo".into()),
            REG_ASQ_HI => Some("asq_hi".into()),
            REG_ACQ_LO => Some("acq_lo".into()),
            REG_ACQ_HI => Some("acq_hi".into()),
            off if off >= 0x1000 => Some(format!("doorbell[{:#x}]", (off - 0x1000) / 4)),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write_sqe(ram: &mut Ram, base: u64, slot: u64, dwords: &[u32; 16]) {
        for (i, &dw) in dwords.iter().enumerate() {
            ram.write(base + slot * 64 + (i as u64) * 4, Width::B4, u64::from(dw));
        }
    }

    #[test]
    fn admin_identify_and_nvm_read_round_trip() {
        let mut disk = vec![0u8; 4096];
        disk[512..520].copy_from_slice(b"EFI PART");
        let mut nvme = Nvme::new(disk);
        nvme.pci.header.command.set(0x6); // Memory Space + Bus Master Enable
        let mut ram = Ram::new(0x2_0000);

        let asq = 0x1000u64;
        let acq = 0x2000u64;
        let iosq = 0x3000u64;
        let iocq = 0x4000u64;
        let id_buf = 0x5000u64;
        let io_buf = 0x6000u64;

        // Configure Admin Queues (size 8 each) and enable controller.
        nvme.write(REG_AQA, Width::B4, (7 << 16) | 7);
        nvme.write(REG_ASQ_LO, Width::B4, asq);
        nvme.write(REG_ACQ_LO, Width::B4, acq);
        nvme.write(REG_CC, Width::B4, (4 << 20) | (6 << 16) | 1);
        assert_eq!(nvme.read(REG_CSTS, Width::B4) & 1, 1);

        // Admin Identify Controller (CNS=1), Create I/O CQ (qid=1), Create I/O SQ (qid=1).
        let mut id = [0u32; 16];
        id[0] = u32::from(ADMIN_IDENTIFY) | (1 << 16);
        id[6] = id_buf as u32;
        id[10] = 1;
        write_sqe(&mut ram, asq, 0, &id);

        let mut ccq = [0u32; 16];
        ccq[0] = u32::from(ADMIN_CREATE_CQ) | (2 << 16);
        ccq[6] = iocq as u32;
        ccq[10] = (7 << 16) | 1;
        ccq[11] = 1;
        write_sqe(&mut ram, asq, 1, &ccq);

        let mut csq = [0u32; 16];
        csq[0] = u32::from(ADMIN_CREATE_SQ) | (3 << 16);
        csq[6] = iosq as u32;
        csq[10] = (7 << 16) | 1;
        csq[11] = (1 << 16) | 1;
        write_sqe(&mut ram, asq, 2, &csq);

        // Ring Admin SQ tail doorbell = 3 and process.
        nvme.write(0x1000, Width::B4, 3);
        assert!(nvme.has_pending());
        nvme.process(&mut ram);

        // Verify Identify Controller VID=0x144d and 3 Admin CQEs with phase=1, status=0.
        assert_eq!(ram.read(id_buf, Width::B2), 0x144d);
        for slot in 0..3u64 {
            let dw3 = ram.read(acq + slot * 16 + 12, Width::B4) as u32;
            assert_eq!(dw3 & 0xffff, (slot as u32) + 1);
            assert_eq!(dw3 >> 16, 1, "phase=1, status=0");
        }

        // Issue NVM Read for LBA 1 (1 sector = 512 bytes) -> io_buf.
        let mut rd = [0u32; 16];
        rd[0] = u32::from(NVM_READ) | (0x42 << 16);
        rd[1] = 1;
        rd[6] = io_buf as u32;
        rd[10] = 1;
        rd[12] = 0; // 0-based => 1 sector
        write_sqe(&mut ram, iosq, 0, &rd);

        nvme.write(0x1008, Width::B4, 1);
        nvme.process(&mut ram);

        assert_eq!(nvme.reads, 1);
        let mut got = [0u8; 8];
        for (i, b) in got.iter_mut().enumerate() {
            *b = ram.read(io_buf + i as u64, Width::B1) as u8;
        }
        assert_eq!(&got, b"EFI PART");

        // Out-of-range doorbell tail must be ignored (no infinite loop).
        nvme.write(0x1008, Width::B4, 999);
        assert!(!nvme.has_pending());
        nvme.process(&mut ram);
        assert_eq!(nvme.reads, 1);

        // Out-of-range LBA read returns status 0x0080 (LBA Out of Range).
        let mut bad_rd = [0u32; 16];
        bad_rd[0] = u32::from(NVM_READ) | (0x43 << 16);
        bad_rd[1] = 1;
        bad_rd[6] = io_buf as u32;
        bad_rd[10] = 999_999;
        write_sqe(&mut ram, iosq, 1, &bad_rd);
        nvme.write(0x1008, Width::B4, 2);
        nvme.process(&mut ram);
        let dw3 = ram.read(iocq + 16 + 12, Width::B4) as u32;
        assert_eq!(dw3 & 0xffff, 0x43);
        assert_eq!(dw3 >> 17, 0x0080);
    }
}
