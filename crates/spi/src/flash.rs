//! Strict SPI NOR flash chip model with 1->0 programming, 4BA/SFDP, and 16 MiB mmap aliasing.

use std::cell::RefCell;
use std::ops::Range;
use std::rc::Rc;

use femu_bus::{Device, Width};
use zerocopy::IntoBytes;
use zerocopy::little_endian::U32;

use crate::chip::{Operation, Progress};
use crate::violation::SpiViolation;

/// Maximum x86 legacy top-of-4GiB memory-mapped SPI window size (16 MiB).
pub const MAX_SPI_MMAP_WINDOW: usize = 16 * 1024 * 1024;

/// What one page program command can reach.
pub(crate) const PAGE: usize = 256;

/// Configuration for the backing SPI NOR flash chip.
#[derive(Debug, Clone)]
pub struct NorFlashConfig {
    /// 3-byte JEDEC ID (`[manufacturer, memory_type, capacity]`).
    pub jedec_id: [u8; 3],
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
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }

    /// Winbond W25Q256JV (32 MiB, 4-byte addressing capable) defaults.
    pub fn w25q256jv() -> Self {
        Self {
            jedec_id: [0xef, 0x40, 0x19],
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }

    /// Winbond W25Q512JV (64 MiB, 4-byte addressing capable) defaults.
    pub fn w25q512jv() -> Self {
        Self {
            jedec_id: [0xef, 0x40, 0x20],
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }

    /// Macronix MX25L25635F (32 MiB) defaults.
    pub fn mx25l256() -> Self {
        Self {
            jedec_id: [0xc2, 0x20, 0x19],
            strict_program_without_erase: false,
            strict_mmap_writes: false,
        }
    }
}

/// Internal mutable state of a shared SPI NOR flash chip.
pub(crate) struct NorFlashInner {
    pub(crate) data: Vec<u8>,
    /// Counts the times `data` changed.
    pub(crate) revision: u64,
    config: NorFlashConfig,
    status: u8,
    four_byte_mode: bool,
    ext_addr: u8,
    sfdp: [u8; 96],
    reads: u64,
    programs: u64,
    pub(crate) erases: u64,
    violations: Vec<SpiViolation>,
    pub(crate) progress: Progress,
}

/// Shared SPI NOR flash chip backing both controller transactions and the CPU MMIO window.
#[derive(Clone)]
pub struct NorFlash {
    pub(crate) inner: Rc<RefCell<NorFlashInner>>,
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
                revision: 0,
                config,
                status: 0,
                four_byte_mode: false,
                ext_addr: 0,
                sfdp,
                reads: 0,
                programs: 0,
                erases: 0,
                violations: Vec::new(),
                progress: Progress::default(),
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

    /// Changes the part the chip identifies as (`RDID`).
    pub fn set_jedec_id(&self, id: [u8; 3]) {
        self.inner.borrow_mut().config.jedec_id = id;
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

    pub(crate) fn write_status(&self, value: u8) {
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

    /// Direct host-side image load (bypasses NOR 1->0 semantics, for fixture setup).
    pub fn load_slice(&self, offset: usize, bytes: &[u8]) {
        let mut inner = self.inner.borrow_mut();
        let end = offset + bytes.len();
        assert!(
            end <= inner.data.len(),
            "load_slice {offset:#x}..{end:#x} exceeds flash size {:#x}",
            inner.data.len()
        );
        inner.revision += 1;
        inner.data[offset..end].copy_from_slice(bytes);
    }

    /// Differs from an earlier value if the contents changed since.
    pub fn revision(&self) -> u64 {
        self.inner.borrow().revision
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

    /// The little-endian dword at `offset`, without counting as a flash read.
    pub(crate) fn read_u32(&self, offset: usize) -> Option<u32> {
        let bytes: [u8; 4] = self.snapshot(offset, 4).try_into().ok()?;
        Some(u32::from_le_bytes(bytes))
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

    /// Programs `bytes` at `addr` at once, with as many commands as that takes.
    pub fn program_raw(&self, addr: u32, bytes: &[u8]) {
        let (mut addr, mut bytes) = (addr as usize, bytes);
        while let Some((page, first)) = self.page(addr as u32).filter(|_| !bytes.is_empty()) {
            let (now, later) = bytes.split_at(bytes.len().min(page.len() - first));
            let len = now.len();
            let at = page.start + first;
            self.at_once(Operation::Program { first, len }, page, || {
                self.program_at(now, |i| at + i);
            });
            addr += len;
            bytes = later;
        }
    }

    /// The page around `addr`, and where in it `addr` is. The last page of an
    /// odd size is shorter.
    pub(crate) fn page(&self, addr: u32) -> Option<(Range<usize>, usize)> {
        let len = self.len();
        let first = (addr as usize).checked_rem(len)?;
        let start = first - first % PAGE;
        Some((start..(start + PAGE).min(len), first - start))
    }

    /// One page program command. The chip goes on at the start of the page
    /// when it reaches the end.
    pub fn program_page(&self, addr: u32, bytes: &[u8]) {
        let Some((page, first)) = self.page(addr) else {
            return;
        };
        if first + bytes.len() > page.len() {
            self.record_violation(SpiViolation::ProgramCrossesPage {
                addr,
                len: bytes.len(),
            });
        }
        self.program_at(bytes, |i| page.start + (first + i) % page.len());
    }

    /// Programs byte `i` of `bytes` at `place(i)`. That can only clear bits.
    fn program_at(&self, bytes: &[u8], place: impl Fn(usize) -> usize) {
        let mut inner = self.inner.borrow_mut();
        inner.programs += 1;
        let len = inner.data.len();
        if len == 0 {
            return;
        }
        inner.revision += 1;
        let strict = inner.config.strict_program_without_erase;
        let mut new_violations = Vec::new();
        for (i, &b) in bytes.iter().enumerate() {
            let idx = place(i) % len;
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

    /// Erases `block_size` bytes aligned down to `block_size` at `addr` to `0xFF`, at once.
    pub fn erase_raw(&self, addr: u32, block_size: usize) {
        let len = self.len();
        if len == 0 || block_size == 0 {
            return;
        }
        let base = ((addr as usize) & !(block_size - 1)) % len;
        let range = base..(base + block_size).min(len);
        self.at_once(Operation::Erase, range.clone(), || {
            let mut inner = self.inner.borrow_mut();
            inner.erases += 1;
            inner.revision += 1;
            inner.data[range].fill(0xff);
        });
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

/// JESD216B parameter header.
#[derive(IntoBytes)]
#[repr(C)]
struct SfdpParameterHeader {
    id_low: u8,
    minor: u8,
    major: u8,
    dwords: u8,
    /// Little endian.
    pointer: [u8; 3],
    id_high: u8,
}

/// The SFDP header, one parameter header and the table it points to.
#[derive(IntoBytes)]
#[repr(C)]
struct Sfdp {
    signature: [u8; 4],
    minor: u8,
    major: u8,
    last_parameter_header: u8,
    access_protocol: u8,
    basic: SfdpParameterHeader,
    _unused: [u8; 0x10],
    basic_table: [U32; 9],
    _tail: [u8; 28],
}

/// Builds a minimal JEDEC JESD216B SFDP table (header + 1 parameter header + 9-dword BFPT)
/// so `rflasher` / `spi-nor` probes can discover flash density, 4 KiB / 64 KiB erases, and 4BA.
fn build_basic_sfdp(flash_size: usize) -> [u8; 96] {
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
    zerocopy::transmute!(Sfdp {
        signature: *b"SFDP",
        minor: 6,
        major: 1,
        last_parameter_header: 0,
        access_protocol: 0xff,
        basic: SfdpParameterHeader {
            id_low: 0x00,
            minor: 6,
            major: 1,
            dwords: 9,
            pointer: [0x20, 0, 0],
            id_high: 0xff,
        },
        _unused: [0xff; 0x10],
        basic_table: [dw1, bits_minus_1, 0, 0, 0, 0, 0, dw8, 0].map(U32::new),
        _tail: [0xff; 28],
    })
}
