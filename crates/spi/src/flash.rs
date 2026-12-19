//! Strict SPI NOR flash chip model with 1->0 programming, 4BA/SFDP, and 16 MiB mmap aliasing.

use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Device, Width};

use crate::violation::SpiViolation;

/// Maximum x86 legacy top-of-4GiB memory-mapped SPI window size (16 MiB).
pub const MAX_SPI_MMAP_WINDOW: usize = 16 * 1024 * 1024;

/// Flag status register (opcode `0x70`) ready bit on Micron NOR flash parts.
pub const FLAG_READY: u8 = 1 << 7;

/// Busy durations for program and erase commands (in nanoseconds).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NorTiming {
    pub page_program_ns: u64,
    pub erase_4k_ns: u64,
    pub erase_32k_ns: u64,
    pub erase_64k_ns: u64,
    pub chip_erase_ns: u64,
}

impl NorTiming {
    /// Typical values from the Micron MT25QL512ABB datasheet.
    pub const fn mt25ql512abb() -> Self {
        Self {
            page_program_ns: 120_000,
            erase_4k_ns: 50_000_000,
            erase_32k_ns: 100_000_000,
            erase_64k_ns: 150_000_000,
            chip_erase_ns: 153_000_000_000,
        }
    }

    pub fn erase_duration(&self, block_size: usize) -> u64 {
        match block_size {
            0..=4096 => self.erase_4k_ns,
            4097..=32768 => self.erase_32k_ns,
            _ => self.erase_64k_ns,
        }
    }
}

/// Planned or fired power cut during the Nth program or erase.
#[derive(Debug, Clone, Copy)]
pub enum CutState {
    None,
    Armed { remaining: u32, fraction: f64 },
    Fired,
}

/// Active program or erase operation whose pre-write bytes are retained to
/// simulate partial completion on power loss.
enum InFlight {
    Program {
        page: usize,
        first_off: usize,
        len: usize,
        old: Vec<u8>,
        start: u64,
        end: u64,
    },
    Erase {
        addr: usize,
        old: Vec<u8>,
        start: u64,
        end: u64,
    },
}

/// Configuration for the backing SPI NOR flash chip.
#[derive(Debug, Clone)]
pub struct NorFlashConfig {
    /// 3-byte JEDEC ID (`[manufacturer, memory_type, capacity]`).
    pub jedec_id: [u8; 3],
    /// Program page size in bytes (writes wrap within this page boundary).
    pub page_size: usize,
    /// Optional busy durations for timed program/erase modeling.
    pub timing: Option<NorTiming>,
    /// Whether attempting to program a 0-bit back to 1 records a violation.
    pub strict_program_without_erase: bool,
    /// Whether writes to the CPU-visible MMIO window record an `AliasedMmapWrite` violation.
    pub strict_mmap_writes: bool,
}

impl NorFlashConfig {
    /// Winbond W25Q128JV (16 MiB) defaults.
    pub fn w25q128jv() -> Self {
        Self {
            jedec_id: [0xef, 0x40, 0x18],
            page_size: 256,
            timing: None,
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }

    /// Winbond W25Q256JV (32 MiB, 4-byte addressing capable) defaults.
    pub fn w25q256jv() -> Self {
        Self {
            jedec_id: [0xef, 0x40, 0x19],
            page_size: 256,
            timing: None,
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }

    /// Winbond W25Q512JV (64 MiB, 4-byte addressing capable) defaults.
    pub fn w25q512jv() -> Self {
        Self {
            jedec_id: [0xef, 0x40, 0x20],
            page_size: 256,
            timing: None,
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }

    /// Micron MT25QL512ABB (64 MiB, 4-byte addressing capable) defaults with datasheet timing.
    pub fn mt25ql512abb() -> Self {
        Self {
            jedec_id: [0x20, 0xba, 0x20],
            page_size: 256,
            timing: Some(NorTiming::mt25ql512abb()),
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }

    /// Macronix MX25L25635F (32 MiB) defaults.
    pub fn mx25l256() -> Self {
        Self {
            jedec_id: [0xc2, 0x20, 0x19],
            page_size: 256,
            timing: None,
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }
}

/// Internal mutable state of a shared SPI NOR flash chip.
struct NorFlashInner {
    data: Vec<u8>,
    config: NorFlashConfig,
    status: u8,
    flag_status: u8,
    four_byte_mode: bool,
    ext_addr: u8,
    busy_until: u64,
    inflight: Option<InFlight>,
    cut: CutState,
    sfdp: [u8; 96],
    reads: u64,
    programs: u64,
    erases: u64,
    violations: Vec<SpiViolation>,
}

/// Shared SPI NOR flash chip backing both controller transactions and the CPU MMIO window.
#[derive(Clone)]
pub struct NorFlash {
    inner: Rc<RefCell<NorFlashInner>>,
}

impl NorFlash {
    /// Creates a new erased (`0xFF`) flash of `size` bytes.
    pub fn new_erased(size: usize, config: NorFlashConfig) -> Self {
        Self::from_bytes(vec![0xff; size], config)
    }

    /// Creates a flash initialized with `data`.
    pub fn from_bytes(data: Vec<u8>, config: NorFlashConfig) -> Self {
        let sfdp = build_basic_sfdp(data.len());
        Self {
            inner: Rc::new(RefCell::new(NorFlashInner {
                data,
                config,
                status: 0,
                flag_status: 0,
                four_byte_mode: false,
                ext_addr: 0,
                busy_until: 0,
                inflight: None,
                cut: CutState::None,
                sfdp,
                reads: 0,
                programs: 0,
                erases: 0,
                violations: Vec::new(),
            })),
        }
    }

    pub fn len(&self) -> usize {
        self.inner.borrow().data.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn jedec_id(&self) -> [u8; 3] {
        self.inner.borrow().config.jedec_id
    }

    pub fn four_byte_mode(&self) -> bool {
        self.inner.borrow().four_byte_mode
    }

    pub fn set_four_byte_mode(&self, enabled: bool) {
        self.inner.borrow_mut().four_byte_mode = enabled;
    }

    pub fn wel(&self) -> bool {
        self.inner.borrow().status & 0x02 != 0
    }

    pub fn set_wel(&self, enabled: bool) {
        let mut inner = self.inner.borrow_mut();
        if enabled {
            inner.status |= 0x02;
        } else {
            inner.status &= !0x02;
        }
    }

    pub fn status(&self) -> u8 {
        self.inner.borrow().status
    }

    pub fn write_status(&self, value: u8) {
        self.inner.borrow_mut().status = value & !0x03;
    }

    pub fn ext_addr(&self) -> u8 {
        self.inner.borrow().ext_addr
    }

    pub fn set_ext_addr(&self, bank: u8) {
        self.inner.borrow_mut().ext_addr = bank;
    }

    pub fn read_count(&self) -> u64 {
        self.inner.borrow().reads
    }

    pub fn program_count(&self) -> u64 {
        self.inner.borrow().programs
    }

    pub fn erase_count(&self) -> u64 {
        self.inner.borrow().erases
    }

    /// Whether a timed program or erase is still running at `now_ns`.
    pub fn busy(&self, now_ns: u64) -> bool {
        now_ns < self.inner.borrow().busy_until
    }

    /// Micron flag status register (opcode `0x70`) at `now_ns`.
    pub fn flag_status(&self, now_ns: u64) -> u8 {
        let inner = self.inner.borrow();
        inner.flag_status
            | if now_ns < inner.busy_until {
                0
            } else {
                FLAG_READY
            }
    }

    pub fn clear_flag_status(&self) {
        self.inner.borrow_mut().flag_status = 0;
    }

    /// Arms a power cut during the `n`th subsequent timed program or erase,
    /// leaving `fraction` (`0.0..=1.0`) completed.
    pub fn plan_power_cut(&self, n: u32, fraction: f64) {
        self.inner.borrow_mut().cut = if n > 0 {
            CutState::Armed {
                remaining: n,
                fraction,
            }
        } else {
            CutState::None
        };
    }

    pub fn cut_happened(&self) -> bool {
        matches!(self.inner.borrow().cut, CutState::Fired)
    }

    /// Ends any in-flight timed program or erase at `now_ns`, tearing
    /// bytes that had not yet completed.
    pub fn power_off(&self, now_ns: u64) {
        let mut inner = self.inner.borrow_mut();
        let Some(cur) = &inner.inflight else {
            return;
        };
        let (start, end) = match *cur {
            InFlight::Program { start, end, .. } | InFlight::Erase { start, end, .. } => {
                (start, end)
            }
        };
        if now_ns >= end {
            inner.inflight = None;
            return;
        }
        let fraction = (now_ns - start) as f64 / (end - start) as f64;
        tear_inner(&mut inner, fraction);
    }

    /// Starts a page program wrapping within `config.page_size`, recording
    /// full-page undo data and busy duration when `config.timing` is set.
    /// Returns `false` if ignored (empty, busy, or after a fired power cut).
    pub fn start_program(&self, addr: u32, data: &[u8], now_ns: u64) -> bool {
        let mut inner = self.inner.borrow_mut();
        let len = inner.data.len();
        if data.is_empty()
            || len == 0
            || now_ns < inner.busy_until
            || matches!(inner.cut, CutState::Fired)
        {
            return false;
        }
        let page_size = inner.config.page_size.max(1);
        let first = addr as usize % len;
        let page = first & !(page_size - 1);
        let page_len = page_size.min(len - page);
        let duration = inner.config.timing.map_or(0, |t| t.page_program_ns);
        inner.inflight = Some(InFlight::Program {
            page,
            first_off: first - page,
            len: data.len().min(page_len),
            old: inner.data[page..page + page_len].to_vec(),
            start: now_ns,
            end: now_ns + duration,
        });
        inner.busy_until = now_ns + duration;
        inner.programs += 1;
        let strict = inner.config.strict_program_without_erase;
        let mut new_violations = Vec::new();
        // Per SPI NOR semantics, if more than one page is clocked in, keep the
        // last `page_len` bytes wrapping within the page rather than ANDing repeats.
        let skip = data.len().saturating_sub(page_len);
        for (i, &b) in data.iter().enumerate().skip(skip) {
            let idx = page + (first - page + i) % page_len;
            let old = inner.data[idx];
            if strict && (b & !old) != 0 {
                new_violations.push(SpiViolation::ProgramWithoutErase {
                    addr: idx as u32,
                    old,
                    new: b,
                });
            }
            inner.data[idx] = old & b;
        }
        inner.violations.extend(new_violations);
        maybe_cut_inner(&mut inner);
        true
    }

    /// Starts an aligned block erase with optional busy duration and power-cut undo.
    pub fn start_erase(&self, addr: u32, block_size: usize, now_ns: u64) -> bool {
        let mut inner = self.inner.borrow_mut();
        let len = inner.data.len();
        if len == 0
            || block_size == 0
            || now_ns < inner.busy_until
            || matches!(inner.cut, CutState::Fired)
        {
            return false;
        }
        let base = ((addr as usize) & !(block_size - 1)) % len;
        let end = (base + block_size).min(len);
        let duration = inner
            .config
            .timing
            .map_or(0, |t| t.erase_duration(block_size));
        inner.inflight = Some(InFlight::Erase {
            addr: base,
            old: inner.data[base..end].to_vec(),
            start: now_ns,
            end: now_ns + duration,
        });
        inner.busy_until = now_ns + duration;
        inner.erases += 1;
        inner.data[base..end].fill(0xff);
        maybe_cut_inner(&mut inner);
        true
    }

    /// Direct host-side image load (bypasses NOR 1->0 semantics, for fixture setup).
    pub fn load_slice(&self, offset: usize, bytes: &[u8]) {
        let mut inner = self.inner.borrow_mut();
        let end = offset + bytes.len();
        assert!(
            end <= inner.data.len(),
            "load_slice {offset:#x}..{end:#x} exceeds flash size {:#x}",
            inner.data.len()
        );
        inner.data[offset..end].copy_from_slice(bytes);
    }

    /// Direct host-side snapshot read (does not increment guest read counter).
    pub fn snapshot(&self, offset: usize, len: usize) -> Vec<u8> {
        let inner = self.inner.borrow();
        let end = (offset + len).min(inner.data.len());
        if offset >= end {
            return Vec::new();
        }
        inner.data[offset..end].to_vec()
    }

    /// Copies bytes from `start..end` (clamped to flash length) into `buf` without
    /// incrementing the guest read counter.
    pub fn peek_range(&self, start: usize, end: usize, buf: &mut [u8]) -> usize {
        let inner = self.inner.borrow();
        let limit = end.min(inner.data.len());
        if start >= limit {
            return 0;
        }
        let n = (limit - start).min(buf.len());
        buf[..n].copy_from_slice(&inner.data[start..start + n]);
        n
    }

    pub fn read_raw(&self, addr: u32, out: &mut [u8]) {
        let mut inner = self.inner.borrow_mut();
        inner.reads += 1;
        let len = inner.data.len();
        if len == 0 {
            out.fill(0xff);
            return;
        }
        for (i, slot) in out.iter_mut().enumerate() {
            let idx = (addr as usize + i) % len;
            *slot = inner.data[idx];
        }
    }

    pub fn read_sfdp(&self, addr: u32, out: &mut [u8]) {
        let inner = self.inner.borrow();
        for (i, slot) in out.iter_mut().enumerate() {
            let idx = (addr as usize) + i;
            *slot = inner.sfdp.get(idx).copied().unwrap_or(0xff);
        }
    }

    /// Programs `bytes` at `addr` using NOR flash 1->0 bit clearing semantics.
    pub fn program_raw(&self, addr: u32, bytes: &[u8]) {
        let mut inner = self.inner.borrow_mut();
        inner.programs += 1;
        let len = inner.data.len();
        if len == 0 {
            return;
        }
        let strict = inner.config.strict_program_without_erase;
        let mut new_violations = Vec::new();
        for (i, &b) in bytes.iter().enumerate() {
            let idx = (addr as usize + i) % len;
            let old = inner.data[idx];
            if strict && (b & !old) != 0 {
                new_violations.push(SpiViolation::ProgramWithoutErase {
                    addr: idx as u32,
                    old,
                    new: b,
                });
            }
            inner.data[idx] = old & b;
        }
        inner.violations.extend(new_violations);
    }

    /// Erases `block_size` bytes aligned down to `block_size` at `addr` to `0xFF`.
    pub fn erase_raw(&self, addr: u32, block_size: usize) {
        let mut inner = self.inner.borrow_mut();
        inner.erases += 1;
        let len = inner.data.len();
        if len == 0 || block_size == 0 {
            return;
        }
        let base = ((addr as usize) & !(block_size - 1)) % len;
        let end = (base + block_size).min(len);
        inner.data[base..end].fill(0xff);
    }

    /// Erases the entire flash chip to `0xFF`.
    pub fn erase_chip(&self) {
        let mut inner = self.inner.borrow_mut();
        inner.erases += 1;
        inner.data.fill(0xff);
    }

    pub fn record_violation(&self, v: SpiViolation) {
        self.inner.borrow_mut().violations.push(v);
    }

    pub fn take_violations(&self) -> Vec<SpiViolation> {
        std::mem::take(&mut self.inner.borrow_mut().violations)
    }

    /// Creates a CPU-visible read-only memory-mapped window into `flash_offset..flash_offset+window_len`.
    ///
    /// On x86 platforms with 32 MiB or 64 MiB flash parts, `window_len` is capped at
    /// [`MAX_SPI_MMAP_WINDOW`] (16 MiB), modeling the real top-of-4GiB decode alias.
    pub fn mmap_window(
        &self,
        host_base: u64,
        flash_offset: usize,
        window_len: usize,
    ) -> SpiMmapWindow {
        let capped = window_len
            .min(MAX_SPI_MMAP_WINDOW)
            .min(self.len().saturating_sub(flash_offset));
        SpiMmapWindow {
            flash: self.clone(),
            host_base,
            flash_offset,
            window_len: capped,
        }
    }
}

/// CPU-visible read-only SPI flash memory-mapped window (capped at 16 MiB).
#[derive(Clone)]
pub struct SpiMmapWindow {
    flash: NorFlash,
    pub host_base: u64,
    pub flash_offset: usize,
    pub window_len: usize,
}

impl SpiMmapWindow {
    pub fn contains(&self, addr: u64) -> Option<u64> {
        let off = addr.checked_sub(self.host_base)?;
        (off < self.window_len as u64).then_some(off)
    }

    pub fn peek(&self, offset: u64, buf: &mut [u8]) -> usize {
        self.flash.peek_range(
            self.flash_offset.saturating_add(offset as usize),
            self.flash_offset + self.window_len,
            buf,
        )
    }
}

impl Device for SpiMmapWindow {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut buf = [0xffu8; 8];
        let n = width.bytes() as usize;
        self.peek(offset, &mut buf[..n]);
        u64::from_le_bytes(buf) & width.mask()
    }

    fn write(&mut self, offset: u64, _width: Width, _value: u64) {
        let strict = self.flash.inner.borrow().config.strict_mmap_writes;
        if strict {
            self.flash.record_violation(SpiViolation::AliasedMmapWrite {
                addr: self.host_base + offset,
            });
        }
    }
}

/// Builds a minimal JEDEC JESD216B SFDP table (header + 1 parameter header + 9-dword BFPT)
/// so `rflasher` / `spi-nor` probes can discover flash density, 4 KiB / 64 KiB erases, and 4BA.
fn build_basic_sfdp(flash_size: usize) -> [u8; 96] {
    let mut sfdp = [0xffu8; 96];
    // SFDP Header (8 bytes at 0x00): "SFDP", minor=0x06, major=0x01, nph=0 (1 table), access=0xff
    sfdp[0..4].copy_from_slice(b"SFDP");
    sfdp[4] = 0x06;
    sfdp[5] = 0x01;
    sfdp[6] = 0x00;
    sfdp[7] = 0xff;

    // Parameter Header 0 (8 bytes at 0x08): ID=0x00, minor=0x06, major=0x01, len=9 dwords, ptr=0x20
    sfdp[8] = 0x00;
    sfdp[9] = 0x06;
    sfdp[10] = 0x01;
    sfdp[11] = 0x09;
    sfdp[12] = 0x20;
    sfdp[13] = 0x00;
    sfdp[14] = 0x00;
    sfdp[15] = 0xff;

    // Basic Flash Parameter Table at 0x20 (9 dwords = 36 bytes)
    let addr_bytes_bits: u32 = if flash_size > 16 * 1024 * 1024 {
        0b01 << 17 // 3- or 4-byte addressing
    } else {
        0b00 << 17 // 3-byte only
    };
    // DWORD 1: 4KiB erase supported (0b01), write gran >=64B (bit 2), 4KiB erase opcode 0x20 (bits 15:8)
    let dw1: u32 = 0x0000_2005 | addr_bytes_bits;
    // DWORD 2: Flash memory density in bits minus 1
    let bits_minus_1 = (flash_size as u64).saturating_mul(8).saturating_sub(1) as u32;
    // DWORD 8: Erase type 1 = 4KiB (2^12 -> 0x0c, opcode 0x20), Erase type 2 = 64KiB (2^16 -> 0x10, opcode 0xd8)
    let dw8: u32 = 0x0c | (0x20 << 8) | (0x10 << 16) | (0xd8 << 24);
    let dwords: [u32; 9] = [dw1, bits_minus_1, 0, 0, 0, 0, 0, dw8, 0];
    for (i, dw) in dwords.iter().enumerate() {
        let off = 0x20 + i * 4;
        sfdp[off..off + 4].copy_from_slice(&dw.to_le_bytes());
    }
    sfdp
}

fn maybe_cut_inner(inner: &mut NorFlashInner) {
    if let CutState::Armed {
        ref mut remaining,
        fraction,
    } = inner.cut
    {
        *remaining -= 1;
        if *remaining == 0 {
            inner.cut = CutState::Fired;
            tear_inner(inner, fraction);
        }
    }
}

fn tear_inner(inner: &mut NorFlashInner, fraction: f64) {
    let Some(cur) = inner.inflight.take() else {
        return;
    };
    let fraction = fraction.clamp(0.0, 1.0);
    match cur {
        InFlight::Program {
            page,
            first_off,
            len,
            old,
            ..
        } => {
            let done = (len as f64 * fraction) as usize;
            let page_len = old.len();
            for i in done..len {
                let off = (first_off + i) % page_len;
                inner.data[page + off] = old[off];
            }
        }
        InFlight::Erase { addr, old, .. } => {
            let done = (old.len() as f64 * fraction) as usize;
            for (i, &b) in old[done..].iter().enumerate() {
                inner.data[addr + done + i] = b | 0xa5;
            }
        }
    }
    inner.busy_until = 0;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mt25ql512_timing_and_wrapped_program_power_cut() {
        let flash = NorFlash::new_erased(4096, NorFlashConfig::mt25ql512abb());
        assert_eq!(flash.flag_status(0), FLAG_READY);
        assert!(flash.start_program(0x10, &[0xaa, 0x55], 0));
        assert!(flash.busy(1));
        assert_eq!(flash.flag_status(1), 0);
        assert!(!flash.start_program(0x20, &[0x00], 1));
        let done_at = NorTiming::mt25ql512abb().page_program_ns;
        assert!(!flash.busy(done_at));
        assert_eq!(flash.flag_status(done_at), FLAG_READY);

        flash.plan_power_cut(1, 0.0);
        assert!(flash.start_program(0xfc, &[0x00; 8], done_at));
        assert!(flash.cut_happened());
        assert_eq!(flash.snapshot(0xfc, 4), [0xff; 4]);
        assert_eq!(flash.snapshot(0x00, 4), [0xff; 4]);
    }

    #[test]
    fn erase_power_off_tears_unfinished_tail() {
        let flash = NorFlash::from_bytes(vec![0x00; 4096], NorFlashConfig::mt25ql512abb());
        assert!(flash.start_erase(0, 4096, 0));
        flash.power_off(NorTiming::mt25ql512abb().erase_4k_ns / 2);
        assert!(flash.snapshot(0, 2048).iter().all(|&b| b == 0xff));
        assert!(flash.snapshot(2048, 2048).iter().all(|&b| b == 0xa5));
    }
}
