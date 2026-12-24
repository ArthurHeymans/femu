//! Minimal Gen9 Intel graphics (UHD Graphics 620, `8086:5917`) implementing
//! GTTMMADR force-wake, GT PCODE mailbox, display power-well, and CDCLK PLL
//! handshakes on top of [`femu_bus::SparseRegs`].

use std::collections::BTreeMap;

use femu_bus::{Device, SparseRegs, Width};
use femu_pci::{Function, Header, Identity, PciEndpoint};

use crate::snb_igd::{read_indirect_io, write_indirect_io};

const PAGE_SHIFT: u32 = 12;
const PAGE_SIZE: usize = 1 << PAGE_SHIFT;

const FUSE_STATUS: u32 = 0x04_2000;
const FUSE_PG0_DIST_STATUS: u32 = 1 << 27;
const FUSE_PG1_DIST_STATUS: u32 = 1 << 26;
const FUSE_PG2_DIST_STATUS: u32 = 1 << 25;

const PWR_WELL_CTLS: [u32; 4] = [0x04_5400, 0x04_5404, 0x04_5408, 0x04_540c];
const PWR_WELL_MISC_REQ: u32 = 1 << 1;
const PWR_WELL_PG1_REQ: u32 = 1 << 29;
const PWR_WELL_PG2_REQ: u32 = 1 << 31;

const DBUF_CTL: u32 = 0x04_5008;
const DPLL_STATUS: u32 = 0x06_c060;
const GT_MAILBOX: u32 = 0x13_8124;
const GT_MAILBOX_DATA0: u32 = 0x13_8128;
const SKL_PCODE_CDCLK_CONTROL: u32 = 0x07;
const SKL_CDCLK_READY_FOR_CHANGE: u32 = 1;

const PIPE_CONFS: [u32; 4] = [0x07_0008, 0x07_1008, 0x07_2008, 0x07_f008];
const PCH_PP_STATUS: u32 = 0x0c_7200;
const PCH_PP_CONTROL: u32 = 0x0c_7204;
const PP_CONTROL_TARGET_ON: u32 = 1 << 0;
const PP_STATUS_ON: u32 = 0x8000_0008;

/// Lazily paged backing store for the 256 MiB prefetchable `GMADR` aperture.
/// Uses 4 KiB pages instead of `SparseRegs` (byte-keyed `BTreeMap`) to stay
/// compact and fast for full-resolution GOP framebuffer writes.
#[derive(Default)]
pub struct GmadrAperture {
    pages: BTreeMap<u32, Box<[u8; PAGE_SIZE]>>,
}

impl GmadrAperture {
    pub const LEN: u64 = 256 << 20;

    /// Side-effect-free read for `--dump` inspection.
    pub fn peek(&self, offset: u64, buf: &mut [u8]) -> usize {
        if offset >= Self::LEN {
            return 0;
        }
        let max_len = (Self::LEN - offset).min(buf.len() as u64) as usize;
        let mut done = 0;
        while done < max_len {
            let pos = offset + done as u64;
            let page_idx = (pos >> PAGE_SHIFT) as u32;
            let page_off = (pos as usize) & (PAGE_SIZE - 1);
            let chunk = (PAGE_SIZE - page_off).min(max_len - done);
            match self.pages.get(&page_idx) {
                Some(page) => {
                    buf[done..done + chunk].copy_from_slice(&page[page_off..page_off + chunk])
                }
                None => buf[done..done + chunk].fill(0),
            }
            done += chunk;
        }
        max_len
    }
}

impl Device for GmadrAperture {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut bytes = [0u8; 8];
        let n = width.bytes() as usize;
        self.peek(offset, &mut bytes[..n]);
        u64::from_le_bytes(bytes) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset >= Self::LEN {
            return;
        }
        let bytes = value.to_le_bytes();
        let max_len = (Self::LEN - offset).min(width.bytes()) as usize;
        let mut done = 0;
        while done < max_len {
            let pos = offset + done as u64;
            let page_idx = (pos >> PAGE_SHIFT) as u32;
            let page_off = (pos as usize) & (PAGE_SIZE - 1);
            let chunk = (PAGE_SIZE - page_off).min(max_len - done);
            let page = self
                .pages
                .entry(page_idx)
                .or_insert_with(|| Box::new([0u8; PAGE_SIZE]));
            page[page_off..page_off + chunk].copy_from_slice(&bytes[done..done + chunk]);
            done += chunk;
        }
    }

    fn reset(&mut self) {
        self.pages.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("gmadr+{offset:#x}"))
    }
}

/// Gen9 graphics MMIO register block (`GTTMMADR`, 16 MiB BAR0) with indirect
/// `IOBASE` index/data access (`BAR4`, 64 bytes) mapped at `IO_INDEX`.
#[derive(Default)]
pub struct Gen9Mmio {
    regs: SparseRegs,
    io_index: u32,
}

impl Gen9Mmio {
    pub const MMIO_LEN: u64 = 16 << 20;
    pub const IO_INDEX: u64 = Self::MMIO_LEN;
    pub const IO_BAR_LEN: u16 = 0x40;

    fn update_forcewake(&mut self, req_reg: u32, ack_reg: u32) {
        let val = self.regs.get_u32(req_reg);
        let mask = val >> 16;
        let cur = self.regs.get_u32(ack_reg);
        self.regs
            .set_u32(ack_reg, (cur & !mask) | (val & mask & 0xffff));
    }

    fn fuse_status(&self) -> u32 {
        let reqs = PWR_WELL_CTLS
            .iter()
            .fold(0u32, |acc, &reg| acc | self.regs.get_u32(reg));
        // PG0 (bit 27) tracks MISC/PG0 power well (always available in D0);
        // PG1 (bit 26) and PG2 (bit 25) track ORed PWR_WELL_CTL1..4 requests.
        let mut status = FUSE_PG0_DIST_STATUS;
        if reqs & PWR_WELL_PG1_REQ != 0 {
            status |= FUSE_PG1_DIST_STATUS;
        }
        if reqs & PWR_WELL_PG2_REQ != 0 {
            status |= FUSE_PG2_DIST_STATUS;
        }
        if reqs & PWR_WELL_MISC_REQ != 0 {
            status |= FUSE_PG0_DIST_STATUS;
        }
        status
    }
}

impl Device for Gen9Mmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset >= Self::IO_INDEX {
            return read_indirect_io(
                self,
                self.io_index,
                offset - Self::IO_INDEX,
                Self::MMIO_LEN,
                width,
                0,
            );
        }
        let fuse = self.fuse_status();
        self.regs.read_with(offset, width, |addr| {
            if (FUSE_STATUS..FUSE_STATUS + 4).contains(&addr) {
                fuse.to_le_bytes()[(addr - FUSE_STATUS) as usize]
            } else {
                0
            }
        })
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset >= Self::IO_INDEX {
            let mut idx = self.io_index;
            write_indirect_io(
                self,
                &mut idx,
                offset - Self::IO_INDEX,
                Self::MMIO_LEN,
                width,
                value,
            );
            self.io_index = idx;
            return;
        }
        let base = offset as u32;
        let end = base.saturating_add(width.bytes() as u32);
        self.regs.write(offset, width, value);
        let touched = |reg: u32| base < reg + 4 && end > reg;
        // Multi-threaded masked wake requests: upper 16 bits are write-enable mask.
        for (req, ack) in [
            (0x0a188, 0x13_0044),
            (0x0a270, 0x00_0d88),
            (0x0a278, 0x00_0d84),
        ] {
            if touched(req) {
                self.update_forcewake(req, ack);
            }
        }
        // GT PCODE mailbox: handle SKL_PCODE_CDCLK_CONTROL (0x07), clear BUSY (bit 31).
        if touched(GT_MAILBOX) {
            let v = self.regs.get_u32(GT_MAILBOX);
            if v & 0xff == SKL_PCODE_CDCLK_CONTROL {
                self.regs
                    .set_u32(GT_MAILBOX_DATA0, SKL_CDCLK_READY_FOR_CHANGE);
            }
            self.regs.set_u32(GT_MAILBOX, v & !(1 << 31));
        }
        // HSW_PWR_WELL_CTL1..4 (BIOS/Driver/KVMR/Debug): mirror PG2(31)->(30),
        // PG1(29)->(28), MISC(1)->(0).
        for reg in PWR_WELL_CTLS {
            if touched(reg) {
                let v = self.regs.get_u32(reg);
                let ack = (v & !0x5000_0001) | ((v >> 1) & 0x5000_0001);
                self.regs.set_u32(reg, ack);
            }
        }
        // DBUF_CTL(31)->(30).
        if touched(DBUF_CTL) {
            let v = self.regs.get_u32(DBUF_CTL);
            let ack = (v & !(1 << 30)) | ((v >> 1) & (1 << 30));
            self.regs.set_u32(DBUF_CTL, ack);
        }
        // DPLL0..3 (LCPLL1/2, WRPLL1/2) ENABLE(31) -> LOCK in DPLL_STATUS (0x6c060)
        // at shifts 0/8/16/24; LCPLL1/2 also mirror bit 31 -> bit 30.
        for (reg, lock_shift, ack_self) in [
            (0x04_6010u32, 0u32, true),
            (0x04_6014u32, 8u32, true),
            (0x04_6040u32, 16u32, false),
            (0x04_6060u32, 24u32, false),
        ] {
            if touched(reg) {
                let v = self.regs.get_u32(reg);
                let enabled = v & (1 << 31) != 0;
                if ack_self {
                    let ack = (v & !(1 << 30)) | ((v >> 1) & (1 << 30));
                    self.regs.set_u32(reg, ack);
                }
                let mut status = self.regs.get_u32(DPLL_STATUS) & !(1 << lock_shift);
                if enabled {
                    status |= 1 << lock_shift;
                }
                self.regs.set_u32(DPLL_STATUS, status);
            }
        }
        // PIPECONF A/B/C and EDP_CONF: mirror ENABLE (bit 31) -> STATE (bit 30).
        for reg in PIPE_CONFS {
            if touched(reg) {
                let v = self.regs.get_u32(reg);
                let ack = (v & !(1 << 30)) | ((v >> 1) & (1 << 30));
                self.regs.set_u32(reg, ack);
            }
        }
        // PCH_PP_CONTROL -> PCH_PP_STATUS.
        if touched(PCH_PP_CONTROL) {
            let on = if self.regs.get_u32(PCH_PP_CONTROL) & PP_CONTROL_TARGET_ON != 0 {
                PP_STATUS_ON
            } else {
                0
            };
            self.regs.set_u32(PCH_PP_STATUS, on);
        }
    }

    fn reset(&mut self) {
        self.regs.clear();
        self.io_index = 0;
    }

    fn name(&self, offset: u64) -> Option<String> {
        if offset >= Self::IO_INDEX {
            Some(format!("igd_io+{:#x}", offset - Self::IO_INDEX))
        } else {
            Some(format!("igd+{offset:#x}"))
        }
    }
}

/// Gen9 Intel UHD Graphics 620 (`8086:5917`) PCI endpoint.
pub struct Uhd620 {
    func: Function,
    mmio: Gen9Mmio,
    gmadr: GmadrAperture,
}

impl Uhd620 {
    pub fn new() -> Self {
        let mut func = Function::new(Identity::intel(0x5917, 0x07, 0x03_00_00, 0x00));
        func.header
            .set_mmio64_bar(0, Gen9Mmio::MMIO_LEN as u32, false); // GTTMMADR (16 MiB)
        func.header
            .set_mmio64_bar(2, GmadrAperture::LEN as u32, true); // GMADR (256 MiB prefetchable)
        func.header.set_io_bar(4, u32::from(Gen9Mmio::IO_BAR_LEN)); // IOBASE (64 bytes)
        Self {
            func,
            mmio: Gen9Mmio::default(),
            gmadr: GmadrAperture::default(),
        }
    }

    fn gmadr_base(&self) -> Option<u64> {
        self.func.header.mmio64_base(2)
    }

    /// Reads bytes from the active `GMADR` aperture without device side effects.
    pub fn peek_gmadr(&self, addr: u64, buf: &mut [u8]) -> Option<usize> {
        if self.func.header.command.get() & 2 == 0 {
            return None;
        }
        let base = self.gmadr_base()?;
        let off = addr.checked_sub(base).filter(|o| *o < GmadrAperture::LEN)?;
        Some(self.gmadr.peek(off, buf))
    }
}

impl Default for Uhd620 {
    fn default() -> Self {
        Self::new()
    }
}

impl PciEndpoint for Uhd620 {
    fn label(&self) -> &'static str {
        "igd"
    }

    fn config(&self) -> &Header {
        &self.func.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.func
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        Some((self.func.header.mmio64_base(0)?, Gen9Mmio::MMIO_LEN))
    }

    fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        if self.func.header.command.get() & 2 == 0 {
            return Vec::new();
        }
        let mut out = Vec::new();
        if let Some((base, len)) = self.mmio_window() {
            out.push((0, base, len));
        }
        if let Some(base) = self.gmadr_base() {
            out.push((2, base, GmadrAperture::LEN));
        }
        out
    }

    fn io_windows(&self) -> Vec<(u8, u16, u16)> {
        let raw = self.func.header.bar[4].get();
        if raw & 1 == 0 {
            return Vec::new();
        }
        let base = (raw & 0xffc0) as u16;
        if base == 0 {
            Vec::new()
        } else {
            vec![(4, base, Gen9Mmio::IO_BAR_LEN)]
        }
    }

    fn io_bar_offset(&self, bar: u8) -> u64 {
        if bar == 4 { Gen9Mmio::IO_INDEX } else { 0 }
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(&mut self.mmio)
    }

    fn bar_device_for(&mut self, bar: u8) -> Option<&mut dyn Device> {
        match bar {
            0 | 4 => Some(&mut self.mmio),
            2 => Some(&mut self.gmadr),
            _ => None,
        }
    }

    fn reset_endpoint(&mut self) {
        self.func.reset();
        self.mmio.reset();
        self.gmadr.reset();
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}
