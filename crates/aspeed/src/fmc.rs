//! ASPEED AST2500 FMC / SPI Flash Controller (`0x1e62_0000` / `0x1e63_0000`)
//! and SPI NOR flash chip (supporting both memory-mapped direct reads and SPI User Mode).

use std::cell::RefCell;
use std::collections::BTreeSet;
use std::rc::Rc;

use femu_bus::{Device, Width};
use femu_spi::{NorFlash, NorFlashConfig};

/// SPI NOR User Mode transaction phase (prevents impossible flag combinations).
enum SpiPhase {
    Idle,
    /// Collecting big-endian address bytes for an erase, read, or program opcode.
    Addr {
        opcode: u8,
        addr: usize,
        remaining: u8,
    },
    /// Streaming JEDEC ID bytes (`0x9f`).
    ReadId {
        pos: usize,
    },
    /// Streaming status/config register (`0x05`, `0x15`, `0x35`).
    ReadStatus {
        opcode: u8,
    },
    /// Streaming flash bytes after optional dummy cycles.
    Read {
        addr: usize,
        dummy: u8,
    },
    /// Programming flash bytes while CS# remains asserted.
    Program {
        addr: usize,
    },
    /// Completed or unknown opcode; ignore remaining bytes until CS# deasserts.
    Done,
}

/// Shared backing state between FMC control registers (`0x1e62_0000`) and
/// the CE0 memory-mapped flash window (`0x2000_0000` / `0x0000_0000`).
struct FmcInner {
    flash: NorFlash,
    dirty_pages: BTreeSet<usize>,
    /// JEDEC ID (default MX25L51245G 64 MiB: 0xc2, 0x20, 0x1a).
    jedec_id: [u8; 3],
    /// `0x00`: CE Type setting (bit 0..1 = CE0 type, 0b10 = SPI).
    ce_type: u32,
    /// `0x04`: CE Control (bit 0 = CE0 4-byte addressing mode).
    ce_ctrl: u32,
    /// `0x10`: CE0 Control (bits 1:0 = 0b11 for User Mode, bit 2 = CS# inactive/stop).
    ce0_ctrl: u32,
    /// `0x30`: CE0 Segment Address (default 0x2000_0000..0x2400_0000).
    ce0_seg: u32,
    /// `0x08`: Interrupt Control & Status (bit 11 = DMA done).
    intr_status: u32,
    /// `0x80..0x90`: FMC DMA control, flash addr, DRAM addr, length, checksum.
    dma_ctrl: u32,
    dma_flash_addr: u32,
    dma_dram_addr: u32,
    dma_len: u32,
    dma_checksum: u32,
    /// SPI NOR state machine for User Mode transactions.
    four_byte: bool,
    wel: bool,
    phase: SpiPhase,
}

impl FmcInner {
    fn user_mode(&self) -> bool {
        (self.ce0_ctrl & 0x3) == 0x3
    }

    fn cs_inactive(&self) -> bool {
        (self.ce0_ctrl & (1 << 2)) != 0
    }

    fn reset_tx(&mut self) {
        if matches!(self.phase, SpiPhase::Program { .. }) {
            self.wel = false;
        }
        self.phase = SpiPhase::Idle;
    }

    fn spi_write_byte(&mut self, byte: u8) {
        if self.cs_inactive() {
            return;
        }
        match self.phase {
            SpiPhase::Idle => {
                let addr_len =
                    |explicit_4b: bool| if self.four_byte || explicit_4b { 4 } else { 3 };
                self.phase = match byte {
                    0x06 => {
                        self.wel = true;
                        SpiPhase::Done
                    }
                    0x04 => {
                        self.wel = false;
                        SpiPhase::Done
                    }
                    0xb7 => {
                        self.four_byte = true;
                        SpiPhase::Done
                    }
                    0xe9 => {
                        self.four_byte = false;
                        SpiPhase::Done
                    }
                    0x60 | 0xc7 => {
                        if self.wel && !self.flash.is_empty() {
                            self.flash.erase_chip();
                            for page in 0..self.flash.len().div_ceil(4096) {
                                self.dirty_pages.insert(page);
                            }
                            self.wel = false;
                        }
                        SpiPhase::Done
                    }
                    0x9f => SpiPhase::ReadId { pos: 0 },
                    0x05 | 0x15 | 0x35 => SpiPhase::ReadStatus { opcode: byte },
                    0x20 | 0x21 | 0x52 | 0xd8 | 0xdc => SpiPhase::Addr {
                        opcode: byte,
                        addr: 0,
                        remaining: addr_len(matches!(byte, 0x21 | 0xdc)),
                    },
                    0x02 | 0x12 => SpiPhase::Addr {
                        opcode: byte,
                        addr: 0,
                        remaining: addr_len(byte == 0x12),
                    },
                    0x03 | 0x0b | 0x13 | 0x0c | 0x3b | 0x3c | 0xbb | 0xbc | 0x6b | 0x6c | 0xeb
                    | 0xec => SpiPhase::Addr {
                        opcode: byte,
                        addr: 0,
                        remaining: addr_len(matches!(
                            byte,
                            0x13 | 0x0c | 0x3c | 0xbc | 0x6c | 0xec
                        )),
                    },
                    _ => SpiPhase::Done,
                };
            }
            SpiPhase::Addr {
                opcode,
                addr,
                remaining,
            } => {
                let next_addr = (addr << 8) | (byte as usize);
                let next_rem = remaining - 1;
                if next_rem > 0 {
                    self.phase = SpiPhase::Addr {
                        opcode,
                        addr: next_addr,
                        remaining: next_rem,
                    };
                    return;
                }
                self.phase = match opcode {
                    0x20 | 0x21 | 0x52 | 0xd8 | 0xdc => {
                        if self.wel && !self.flash.is_empty() {
                            let size = match opcode {
                                0x20 | 0x21 => 4096,
                                0x52 => 32768,
                                _ => 65536,
                            };
                            self.flash.erase_raw(next_addr as u32, size);
                            let start = (next_addr & !(size - 1)) % self.flash.len();
                            let end = (start + size).min(self.flash.len());
                            for page in (start / 4096)..end.div_ceil(4096) {
                                self.dirty_pages.insert(page);
                            }
                            self.wel = false;
                        }
                        SpiPhase::Done
                    }
                    0x02 | 0x12 => {
                        if self.wel {
                            SpiPhase::Program { addr: next_addr }
                        } else {
                            SpiPhase::Done
                        }
                    }
                    _ => {
                        let dummy = if matches!(opcode, 0x03 | 0x13) { 0 } else { 1 };
                        SpiPhase::Read {
                            addr: next_addr,
                            dummy,
                        }
                    }
                };
            }
            SpiPhase::Read { ref mut dummy, .. } => {
                if *dummy > 0 {
                    *dummy -= 1;
                }
            }
            SpiPhase::Program { ref mut addr } => {
                if !self.flash.is_empty() {
                    let idx = *addr % self.flash.len();
                    self.flash.program_raw(idx as u32, &[byte]);
                    self.dirty_pages.insert(idx / 4096);
                    *addr = addr.wrapping_add(1);
                }
            }
            SpiPhase::ReadId { .. } | SpiPhase::ReadStatus { .. } | SpiPhase::Done => {}
        }
    }

    fn spi_read_byte(&mut self) -> u8 {
        if self.cs_inactive() {
            return 0xff;
        }
        match self.phase {
            SpiPhase::ReadId { ref mut pos } => {
                let idx = *pos;
                *pos += 1;
                *self.jedec_id.get(idx).unwrap_or(&0x00)
            }
            SpiPhase::ReadStatus { opcode } => match opcode {
                0x05 => u8::from(self.wel) << 1,
                _ => 0x00,
            },
            SpiPhase::Read {
                ref mut addr,
                ref mut dummy,
            } => {
                if *dummy > 0 {
                    *dummy -= 1;
                    return 0xff;
                }
                let mut val = [0xffu8];
                if !self.flash.is_empty() {
                    let off = *addr % self.flash.len();
                    self.flash.read_raw(off as u32, &mut val);
                }
                *addr = addr.wrapping_add(1);
                val[0]
            }
            _ => 0xff,
        }
    }
}

/// Pair of FMC control-register device and CE0 memory-mapped flash window.
#[derive(Clone)]
pub struct Fmc {
    inner: Rc<RefCell<FmcInner>>,
}

impl Fmc {
    pub fn new(flash: Vec<u8>, jedec_id: [u8; 3]) -> Self {
        let mut cfg = NorFlashConfig::w25q128jv();
        cfg.jedec_id = jedec_id;
        Self::from_nor_flash(NorFlash::from_bytes(flash, cfg))
    }

    pub fn from_nor_flash(flash: NorFlash) -> Self {
        let jedec_id = flash.jedec_id();
        Self {
            inner: Rc::new(RefCell::new(FmcInner {
                flash,
                dirty_pages: BTreeSet::new(),
                jedec_id,
                ce_type: 0x0000_0002, // CE0 = SPI flash
                ce_ctrl: 0,
                ce0_ctrl: 0x0000_0004,
                ce0_seg: 0x0048_0040, // 0x2000_0000 .. 0x2400_0000 (64 MiB)
                intr_status: 0,
                dma_ctrl: 0,
                dma_flash_addr: 0,
                dma_dram_addr: 0,
                dma_len: 0,
                dma_checksum: 0,
                four_byte: false,
                wel: false,
                phase: SpiPhase::Idle,
            })),
        }
    }

    pub fn ctrl_device(&self) -> FmcCtrl {
        FmcCtrl {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn flash_window(&self) -> FmcFlashWindow {
        FmcFlashWindow {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn peek(&self, offset: u32, buf: &mut [u8]) -> usize {
        let s = self.inner.borrow();
        let off = offset as usize;
        s.flash.peek_range(off, s.flash.len(), buf)
    }

    pub fn len(&self) -> usize {
        self.inner.borrow().flash.len()
    }

    pub fn is_empty(&self) -> bool {
        self.inner.borrow().flash.is_empty()
    }

    pub(crate) fn save_regs(&self, out: &mut Vec<u8>) {
        let s = self.inner.borrow();
        for v in [s.ce_type, s.ce_ctrl, s.ce0_ctrl, s.ce0_seg] {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.push(u8::from(s.four_byte));
    }

    pub(crate) fn load_regs(&self, data: &mut &[u8]) -> Result<(), String> {
        let r32 = |d: &mut &[u8]| -> Result<u32, String> {
            if d.len() < 4 {
                return Err("truncated fmc snapshot".into());
            }
            let v = u32::from_le_bytes(d[..4].try_into().unwrap());
            *d = &d[4..];
            Ok(v)
        };
        let mut s = self.inner.borrow_mut();
        s.ce_type = r32(data)?;
        s.ce_ctrl = r32(data)?;
        s.ce0_ctrl = r32(data)?;
        s.ce0_seg = r32(data)?;
        if data.is_empty() {
            return Err("truncated fmc four_byte".into());
        }
        s.four_byte = data[0] != 0;
        *data = &data[1..];
        s.reset_tx();
        Ok(())
    }

    pub(crate) fn save_dirty_flash(&self, out: &mut Vec<u8>) {
        let s = self.inner.borrow();
        let pages: Vec<usize> = s
            .dirty_pages
            .iter()
            .copied()
            .filter(|&p| (p + 1) * 4096 <= s.flash.len())
            .collect();
        out.extend_from_slice(&(pages.len() as u32).to_le_bytes());
        let mut buf = [0u8; 4096];
        for p in pages {
            out.extend_from_slice(&(p as u32).to_le_bytes());
            s.flash.peek_range(p * 4096, (p + 1) * 4096, &mut buf);
            out.extend_from_slice(&buf);
        }
    }

    pub(crate) fn load_dirty_flash(&self, data: &mut &[u8]) -> Result<(), String> {
        if data.len() < 4 {
            return Err("truncated dirty flash count".into());
        }
        let count = u32::from_le_bytes(data[..4].try_into().unwrap()) as usize;
        *data = &data[4..];
        let mut s = self.inner.borrow_mut();
        s.dirty_pages.clear();
        for _ in 0..count {
            if data.len() < 4 + 4096 {
                return Err("truncated dirty flash page".into());
            }
            let page = u32::from_le_bytes(data[..4].try_into().unwrap()) as usize;
            *data = &data[4..];
            let off = page * 4096;
            if off + 4096 <= s.flash.len() {
                s.flash.load_slice(off, &data[..4096]);
                s.dirty_pages.insert(page);
            }
            *data = &data[4096..];
        }
        Ok(())
    }
}

pub struct FmcCtrl {
    inner: Rc<RefCell<FmcInner>>,
}

impl Device for FmcCtrl {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let s = self.inner.borrow();
        let v = match offset {
            0x00 => s.ce_type,
            0x04 => s.ce_ctrl,
            0x08 => s.intr_status,
            0x10 => s.ce0_ctrl,
            0x30 => s.ce0_seg,
            0x80 => s.dma_ctrl,
            0x84 => s.dma_flash_addr,
            0x88 => s.dma_dram_addr,
            0x8c => s.dma_len,
            0x90 => s.dma_checksum,
            _ => 0,
        };
        u64::from(v)
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let mut s = self.inner.borrow_mut();
        let v = value as u32;
        match offset {
            0x00 => s.ce_type = v,
            0x04 => {
                s.ce_ctrl = v;
                s.four_byte = (v & 1) != 0;
            }
            0x08 => s.intr_status &= !(v & (1 << 11)),
            0x10 => {
                let was_inactive = s.cs_inactive();
                s.ce0_ctrl = v;
                if s.cs_inactive() || (!was_inactive && !s.user_mode()) {
                    s.reset_tx();
                }
            }
            0x30 => s.ce0_seg = v,
            0x80 => {
                s.dma_ctrl = v;
                if v & 1 != 0 {
                    // Compute deterministic checksum over flash range for SPI calibration.
                    let start = (s.dma_flash_addr & 0x03ff_ffff) as usize;
                    let len = ((s.dma_len & 0x01ff_ffff) as usize).saturating_add(1);
                    let mut sum = 0u32;
                    if !s.flash.is_empty() {
                        let mut word = [0u8; 4];
                        for off in (0..len).step_by(4) {
                            let idx = (start + off) % s.flash.len();
                            s.flash.read_raw(idx as u32, &mut word);
                            sum = sum.wrapping_add(u32::from_le_bytes(word));
                        }
                    }
                    s.dma_checksum = sum;
                    s.intr_status |= 1 << 11;
                } else {
                    s.intr_status &= !(1 << 11);
                }
            }
            0x84 => s.dma_flash_addr = v,
            0x88 => s.dma_dram_addr = v,
            0x8c => s.dma_len = v,
            0x90 => s.dma_checksum = v,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset {
            0x00 => "ce_type",
            0x04 => "ce_ctrl",
            0x10 => "ce0_ctrl",
            0x30 => "ce0_seg",
            _ => return None,
        };
        Some(name.into())
    }

    fn reset(&mut self) {
        let mut s = self.inner.borrow_mut();
        s.ce_type = 0x0000_0002;
        s.ce_ctrl = 0;
        s.ce0_ctrl = 0x0000_0004;
        s.four_byte = false;
        s.reset_tx();
    }
}

pub struct FmcFlashWindow {
    inner: Rc<RefCell<FmcInner>>,
}

impl Device for FmcFlashWindow {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut s = self.inner.borrow_mut();
        if s.user_mode() {
            let mut val = 0u64;
            for i in 0..width.bytes() {
                val |= u64::from(s.spi_read_byte()) << (i * 8);
            }
            return val;
        }
        let off = offset as usize;
        if s.flash.is_empty() || off >= s.flash.len() {
            return width.mask();
        }
        let mut buf = [0xffu8; 8];
        let n = width.bytes() as usize;
        s.flash.peek_range(off, s.flash.len(), &mut buf[..n]);
        let mut val = 0u64;
        for (i, &b) in buf[..n].iter().enumerate() {
            val |= u64::from(b) << (i * 8);
        }
        val
    }

    fn write(&mut self, _offset: u64, width: Width, value: u64) {
        let mut s = self.inner.borrow_mut();
        if s.user_mode() {
            for i in 0..width.bytes() {
                s.spi_write_byte((value >> (i * 8)) as u8);
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("flash+{offset:#x}"))
    }

    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shared_nor_flash_erase_and_program_is_visible_to_host() {
        let shared = NorFlash::from_bytes(vec![0xaa; 8192], NorFlashConfig::w25q128jv());
        let fmc = Fmc::from_nor_flash(shared.clone());
        let mut ctrl = fmc.ctrl_device();
        let mut win = fmc.flash_window();

        // Enter User Mode + assert CS# (ce0_ctrl = 0x03)
        let cs_low = |c: &mut FmcCtrl| c.write(0x10, Width::B4, 0x03);
        let cs_high = |c: &mut FmcCtrl| c.write(0x10, Width::B4, 0x07);

        // WREN + 4K Sector Erase at 0x1000
        cs_low(&mut ctrl);
        win.write(0, Width::B1, 0x06);
        cs_high(&mut ctrl);
        cs_low(&mut ctrl);
        for b in [0x20u8, 0x00, 0x10, 0x00] {
            win.write(0, Width::B1, u64::from(b));
        }
        cs_high(&mut ctrl);
        assert_eq!(shared.snapshot(0x1000, 4), vec![0xff; 4]);

        // WREN + Page Program at 0x1000
        cs_low(&mut ctrl);
        win.write(0, Width::B1, 0x06);
        cs_high(&mut ctrl);
        cs_low(&mut ctrl);
        for b in [0x02u8, 0x00, 0x10, 0x00, 0xde, 0xad, 0xbe, 0xef] {
            win.write(0, Width::B1, u64::from(b));
        }
        cs_high(&mut ctrl);
        assert_eq!(shared.snapshot(0x1000, 4), vec![0xde, 0xad, 0xbe, 0xef]);

        // WEL must be cleared after Page Program finishes: subsequent program without WREN is ignored.
        cs_low(&mut ctrl);
        for b in [0x02u8, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00] {
            win.write(0, Width::B1, u64::from(b));
        }
        cs_high(&mut ctrl);
        assert_eq!(shared.snapshot(0x1000, 4), vec![0xde, 0xad, 0xbe, 0xef]);
    }
}
