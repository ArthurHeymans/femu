//! Direct coreboot-entry x86 payload loader (`LBIO` table + flat 32-bit GDT).

use std::fmt;
use std::ops::Range;

use femu_bus::{Clock, Device, Ram, Width};
use femu_x86::{Segment, Table, seg};
use zerocopy::little_endian::{U16, U32, U64};
use zerocopy::{Immutable, IntoBytes};

use crate::{Chipset, CpuModel, Machine, Trace};

/// One loadable ELF `PT_LOAD` segment.
pub struct LoadSegment<'a> {
    pub paddr: u64,
    pub data: &'a [u8],
    pub memsz: usize,
}

/// Coreboot `CB_TAG_MEMORY` region type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum MemoryKind {
    Ram = 1,
    Reserved = 2,
    Table = 16,
}

/// One validated range in the guest physical memory map.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MemoryRegion {
    pub range: Range<u64>,
    pub kind: MemoryKind,
}

/// Error returned when a coreboot guest memory layout is invalid.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LayoutError {
    /// A reserved range has `start >= end`.
    EmptyRange(Range<u64>),
    /// Two reserved ranges (or a reserved range and the coreboot table) overlap.
    Overlap {
        first: Range<u64>,
        second: Range<u64>,
    },
    /// The coreboot table does not fit inside guest RAM.
    TableOutOfRam { table: Range<u64>, ram_bytes: u64 },
    /// The encoded coreboot table exceeds the reserved table window.
    TableTooLarge { actual: usize, max: usize },
}

impl fmt::Display for LayoutError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyRange(r) => write!(
                f,
                "empty or inverted memory range {:#x}..{:#x}",
                r.start, r.end
            ),
            Self::Overlap { first, second } => write!(
                f,
                "overlapping memory ranges {:#x}..{:#x} and {:#x}..{:#x}",
                first.start, first.end, second.start, second.end
            ),
            Self::TableOutOfRam { table, ram_bytes } => write!(
                f,
                "coreboot table {:#x}..{:#x} exceeds guest RAM ({:#x} bytes)",
                table.start, table.end, ram_bytes
            ),
            Self::TableTooLarge { actual, max } => write!(
                f,
                "coreboot table ({actual} bytes) exceeds reserved window ({max} bytes)"
            ),
        }
    }
}

impl std::error::Error for LayoutError {}

/// Serial port descriptor written into `CB_TAG_SERIAL` (`0x000f`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CbSerial {
    /// Standard x86 I/O port 16550 (`type = 1`, 1.8432 MHz crystal).
    Io { port: u32, baud: u32 },
    /// Memory-mapped 16550 (`type = 2`), e.g. AMD FCH 32-bit-stride UART.
    Mmio {
        base: u32,
        stride: u32,
        baud: u32,
        clock_hz: u32,
    },
}

impl CbSerial {
    /// Standard COM1 I/O UART (`0x3f8`, 115200 baud).
    pub const fn com1() -> Self {
        Self::Io {
            port: 0x3f8,
            baud: 115_200,
        }
    }

    /// AMD FCH MMIO DesignWare 8250 UART (`stride = 4`, 48 MHz clock).
    pub const fn amd_fch_mmio(base: u32) -> Self {
        Self::Mmio {
            base,
            stride: 4,
            baud: 115_200,
            clock_hz: 48_000_000,
        }
    }
}

/// Optional linear framebuffer advertised via `CB_TAG_FRAMEBUFFER` (`0x0012`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CbFramebuffer {
    pub physical_address: u64,
    pub x_resolution: u32,
    pub y_resolution: u32,
    pub bytes_per_line: u32,
    pub bits_per_pixel: u8,
}

impl CbFramebuffer {
    /// 32-bpp XRGB framebuffer placed at `physical_address`.
    pub const fn xrgb32(physical_address: u64, width: u32, height: u32) -> Self {
        Self {
            physical_address,
            x_resolution: width,
            y_resolution: height,
            bytes_per_line: width * 4,
            bits_per_pixel: 32,
        }
    }

    pub const fn size_bytes(self) -> u64 {
        (self.bytes_per_line as u64) * (self.y_resolution as u64)
    }

    pub const fn range(self) -> Range<u64> {
        self.physical_address..self.physical_address.saturating_add(self.size_bytes())
    }
}

/// One CBMEM entry advertised via `CB_TAG_CBMEM_ENTRY` (`0x0031`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CbmemEntry {
    pub address: u64,
    pub size: u32,
    pub id: u32,
}

/// One memory-mapped SPI flash decode window in `CB_TAG_SPI_FLASH` (`0x0029`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpiFlashWindow {
    pub flash_base: u32,
    pub host_base: u32,
    pub size: u32,
}

/// Typed coreboot `lb_record` entry.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LbRecord {
    /// `CB_TAG_SERIAL` (`0x000f`).
    Serial(CbSerial),
    /// `CB_TAG_FRAMEBUFFER` (`0x0012`).
    Framebuffer(CbFramebuffer),
    /// `CB_TAG_ACPI_RSDP` (`0x0043`).
    AcpiRsdp(u64),
    /// `CB_TAG_CBMEM_ENTRY` (`0x0031`).
    CbmemEntry(CbmemEntry),
    /// `CB_TAG_BOOT_MEDIA_PARAMS` (`0x0030`).
    BootMedia {
        fmap_offset: u64,
        cbfs_offset: u64,
        cbfs_size: u64,
        boot_media_size: u64,
    },
    /// `CB_TAG_SPI_FLASH` (`0x0029`).
    SpiFlash {
        flash_size: u32,
        sector_size: u32,
        erase_cmd: u8,
        four_byte_mode: bool,
        windows: Vec<SpiFlashWindow>,
    },
    /// `CB_TAG_SMMSTOREV2` (`0x0039`).
    SmmStoreV2 {
        num_blocks: u32,
        block_size: u32,
        mmap_addr: u64,
        com_buffer: u32,
        com_buffer_size: u32,
        apm_cmd: u8,
    },
    /// Arbitrary `lb_record` with explicit `tag` and `payload` (excluding the 8-byte header).
    Raw { tag: u32, payload: Vec<u8> },
}

/// `struct lb_header`, the start of the table.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct TableHeader {
    signature: [u8; 4],
    header_bytes: U32,
    header_checksum: U32,
    table_bytes: U32,
    table_checksum: U32,
    table_entries: U32,
}

/// `struct lb_record`, the start of every record.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct RecordHeader {
    tag: U32,
    size: U32,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct MemoryRange {
    start: U64,
    size: U64,
    kind: U32,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct Serial {
    kind: U32,
    base: U32,
    baud: U32,
    register_width: U32,
    input_hz: U32,
}

/// Position and width of one colour in a pixel.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct ColorMask {
    position: u8,
    size: u8,
}

impl ColorMask {
    const fn byte_at(position: u8) -> Self {
        Self { position, size: 8 }
    }
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct Framebuffer {
    physical_address: U64,
    x_resolution: U32,
    y_resolution: U32,
    bytes_per_line: U32,
    bits_per_pixel: u8,
    red: ColorMask,
    green: ColorMask,
    blue: ColorMask,
    reserved: ColorMask,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct Cbmem {
    address: U64,
    size: U32,
    id: U32,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct BootMedia {
    fmap_offset: U64,
    cbfs_offset: U64,
    cbfs_size: U64,
    boot_media_size: U64,
}

/// Followed by `window_count` [`FlashWindow`]s.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct SpiFlash {
    flash_size: U32,
    sector_size: U32,
    erase_cmd: u8,
    /// Bit 0: the flash is in 4-byte address mode.
    flags: u8,
    _reserved: U16,
    window_count: U32,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct FlashWindow {
    flash_base: U32,
    host_base: U32,
    size: U32,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct SmmStoreV2 {
    num_blocks: U32,
    block_size: U32,
    /// The low half of `mmap_addr`, for old payloads.
    mmap_addr_low: U32,
    com_buffer: U32,
    com_buffer_size: U32,
    apm_cmd: u8,
    _reserved: [u8; 3],
    mmap_addr: U64,
}

/// Encodes a record, padded to the 4 bytes that records are aligned to.
fn record(tag: u32, payload: &[u8]) -> Vec<u8> {
    let size = (size_of::<RecordHeader>() + payload.len()).next_multiple_of(4);
    let header = RecordHeader {
        tag: tag.into(),
        size: (size as u32).into(),
    };
    let mut out = [header.as_bytes(), payload].concat();
    out.resize(size, 0);
    out
}

impl LbRecord {
    /// Encodes this record as a 4-byte-aligned coreboot `lb_record` (`tag`, `size`, payload).
    pub fn encode(&self) -> Vec<u8> {
        match self {
            Self::Serial(serial) => {
                let payload = match *serial {
                    CbSerial::Io { port, baud } => Serial {
                        kind: 1.into(),
                        base: port.into(),
                        baud: baud.into(),
                        register_width: 1.into(),
                        input_hz: 1_843_200.into(),
                    },
                    CbSerial::Mmio {
                        base,
                        stride,
                        baud,
                        clock_hz,
                    } => Serial {
                        kind: 2.into(),
                        base: base.into(),
                        baud: baud.into(),
                        register_width: stride.into(),
                        input_hz: clock_hz.into(),
                    },
                };
                record(0x000f, payload.as_bytes())
            }
            Self::Framebuffer(fb) => {
                let payload = Framebuffer {
                    physical_address: fb.physical_address.into(),
                    x_resolution: fb.x_resolution.into(),
                    y_resolution: fb.y_resolution.into(),
                    bytes_per_line: fb.bytes_per_line.into(),
                    bits_per_pixel: fb.bits_per_pixel,
                    red: ColorMask::byte_at(16),
                    green: ColorMask::byte_at(8),
                    blue: ColorMask::byte_at(0),
                    reserved: ColorMask::byte_at(24),
                };
                record(0x0012, payload.as_bytes())
            }
            Self::AcpiRsdp(rsdp) => record(0x0043, U64::new(*rsdp).as_bytes()),
            Self::CbmemEntry(entry) => {
                let payload = Cbmem {
                    address: entry.address.into(),
                    size: entry.size.into(),
                    id: entry.id.into(),
                };
                record(0x0031, payload.as_bytes())
            }
            &Self::BootMedia {
                fmap_offset,
                cbfs_offset,
                cbfs_size,
                boot_media_size,
            } => {
                let payload = BootMedia {
                    fmap_offset: fmap_offset.into(),
                    cbfs_offset: cbfs_offset.into(),
                    cbfs_size: cbfs_size.into(),
                    boot_media_size: boot_media_size.into(),
                };
                record(0x0030, payload.as_bytes())
            }
            Self::SpiFlash {
                flash_size,
                sector_size,
                erase_cmd,
                four_byte_mode,
                windows,
            } => {
                let header = SpiFlash {
                    flash_size: (*flash_size).into(),
                    sector_size: (*sector_size).into(),
                    erase_cmd: *erase_cmd,
                    flags: u8::from(*four_byte_mode),
                    _reserved: U16::ZERO,
                    window_count: (windows.len() as u32).into(),
                };
                let windows: Vec<_> = windows
                    .iter()
                    .map(|window| FlashWindow {
                        flash_base: window.flash_base.into(),
                        host_base: window.host_base.into(),
                        size: window.size.into(),
                    })
                    .collect();
                record(0x0029, &[header.as_bytes(), windows.as_bytes()].concat())
            }
            &Self::SmmStoreV2 {
                num_blocks,
                block_size,
                mmap_addr,
                com_buffer,
                com_buffer_size,
                apm_cmd,
            } => {
                let payload = SmmStoreV2 {
                    num_blocks: num_blocks.into(),
                    block_size: block_size.into(),
                    mmap_addr_low: (mmap_addr as u32).into(),
                    com_buffer: com_buffer.into(),
                    com_buffer_size: com_buffer_size.into(),
                    apm_cmd,
                    _reserved: [0; 3],
                    mmap_addr: mmap_addr.into(),
                };
                record(0x0039, payload.as_bytes())
            }
            Self::Raw { tag, payload } => record(*tag, payload),
        }
    }
}

/// Configuration for building a coreboot `LBIO` table and guest memory map.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CorebootConfig {
    /// Optional serial console descriptor (`CB_TAG_SERIAL`). Defaults to COM1.
    pub serial: Option<CbSerial>,
    /// Optional linear framebuffer (`CB_TAG_FRAMEBUFFER`); its range is automatically reserved.
    pub framebuffer: Option<CbFramebuffer>,
    /// Optional ACPI RSDP physical address (`CB_TAG_ACPI_RSDP`).
    pub acpi_rsdp: Option<u64>,
    /// Optional CBMEM entries (`CB_TAG_CBMEM_ENTRY`).
    pub cbmem: Vec<CbmemEntry>,
    /// Additional reserved physical memory ranges carved out of usable RAM.
    pub reserved: Vec<Range<u64>>,
    /// Additional typed coreboot records.
    pub records: Vec<LbRecord>,
    /// Constant TSC frequency in kHz (`CB_TAG_TSC_INFO`). Defaults to 1 GHz.
    pub tsc_khz: u32,
}

impl Default for CorebootConfig {
    fn default() -> Self {
        Self {
            serial: Some(CbSerial::com1()),
            framebuffer: None,
            acpi_rsdp: None,
            cbmem: Vec::new(),
            reserved: Vec::new(),
            records: Vec::new(),
            tsc_khz: 1_000_000,
        }
    }
}

/// Default x86-64 CPU model for direct-boot payload tests (1 GHz constant TSC).
pub fn test_cpu_model() -> CpuModel {
    fn cpuid(leaf: u32, _subleaf: u32, _topology: crate::CpuTopology) -> [u32; 4] {
        match leaf {
            0 => [1, 0x756e_6547, 0x6c65_746e, 0x4965_6e69], // GenuineIntel
            1 => [0x0002_06a7, 0, 0x0000_0001, 0x0780_fbff], // SSE2 + TSC + APIC + PAE
            0x8000_0000 => [0x8000_0008, 0, 0, 0],
            0x8000_0001 => [0, 0, 0, 0x2010_0800], // LM + NX + SYSCALL
            0x8000_0007 => [0, 0, 0, 1 << 8],      // Invariant TSC
            0x8000_0008 => [0x0000_3028, 0, 0, 0], // 40-bit phys, 48-bit virt
            _ => [0; 4],
        }
    }

    CpuModel {
        vendor: crate::CpuVendor::Intel,
        signature: 0x0002_06a7,
        cpuid,
        msrs: Vec::new(),
        cores: 1,
        topology: Vec::new(),
        tsc_mhz: 1000,
        smm_format: femu_x86::SmmFormat::Intel,
    }
}

/// RFC 1071 one's-complement checksum matching coreboot's `ipchksum`.
fn ip_checksum(data: &[u8]) -> u16 {
    let mut sum: u64 = 0;
    let (chunks, remainder) = data.as_chunks::<2>();
    for pair in chunks {
        sum += u64::from(u16::from_le_bytes(*pair));
    }
    if let [last] = remainder {
        sum += u64::from(*last);
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}

/// Validates and constructs a sorted, non-overlapping guest physical memory map.
///
/// Carves `table_range` and every entry in `reserved` out of low usable RAM
/// (`0..0x9_fc00`) and high usable RAM (`0x10_0000..ram_bytes`). Returns an error
/// if any range is empty/inverted or if any two reserved ranges overlap.
pub fn build_memory_map(
    table_range: Range<u64>,
    ram_bytes: u64,
    reserved: &[(Range<u64>, MemoryKind)],
) -> Result<Vec<MemoryRegion>, LayoutError> {
    if table_range.start >= table_range.end {
        return Err(LayoutError::EmptyRange(table_range));
    }
    if table_range.end > ram_bytes {
        return Err(LayoutError::TableOutOfRam {
            table: table_range,
            ram_bytes,
        });
    }

    let mut fixed = Vec::with_capacity(reserved.len() + 1);
    fixed.push(MemoryRegion {
        range: table_range,
        kind: MemoryKind::Table,
    });
    for (range, kind) in reserved {
        if range.start >= range.end {
            return Err(LayoutError::EmptyRange(range.clone()));
        }
        fixed.push(MemoryRegion {
            range: range.clone(),
            kind: *kind,
        });
    }

    fixed.sort_by_key(|r| (r.range.start, r.range.end));
    for pair in fixed.windows(2) {
        if pair[0].range.end > pair[1].range.start {
            return Err(LayoutError::Overlap {
                first: pair[0].range.clone(),
                second: pair[1].range.clone(),
            });
        }
    }

    let mut usable_pools = Vec::new();
    let low_end = ram_bytes.min(0x9_fc00);
    if low_end > 0 {
        usable_pools.push(0..low_end);
    }
    if ram_bytes > 0x0010_0000 {
        usable_pools.push(0x0010_0000..ram_bytes);
    }

    let mut regions = Vec::new();
    for pool in usable_pools {
        let mut cursor = pool.start;
        for res in &fixed {
            if res.range.end <= cursor {
                continue;
            }
            if res.range.start >= pool.end {
                break;
            }
            if res.range.start > cursor {
                regions.push(MemoryRegion {
                    range: cursor..res.range.start,
                    kind: MemoryKind::Ram,
                });
            }
            cursor = res.range.end.min(pool.end);
        }
        if cursor < pool.end {
            regions.push(MemoryRegion {
                range: cursor..pool.end,
                kind: MemoryKind::Ram,
            });
        }
    }

    regions.extend(fixed);
    regions.sort_by_key(|r| r.range.start);
    Ok(regions)
}

fn encode_memory_record(regions: &[MemoryRegion]) -> Vec<u8> {
    let ranges: Vec<_> = regions
        .iter()
        .map(|MemoryRegion { range, kind }| MemoryRange {
            start: range.start.into(),
            size: (range.end - range.start).into(),
            kind: (*kind as u32).into(),
        })
        .collect();
    record(0x0001, ranges.as_bytes())
}

/// Builds a valid coreboot table (`LBIO` + checked Memory map + configured records).
pub fn build_coreboot_table_with_config(
    table_addr: u64,
    ram_bytes: u64,
    config: &CorebootConfig,
) -> Result<Vec<u8>, LayoutError> {
    let table_len = 0x4000u64;
    let table_range = table_addr..table_addr.saturating_add(table_len);

    let mut reserved: Vec<(Range<u64>, MemoryKind)> = config
        .reserved
        .iter()
        .cloned()
        .map(|r| (r, MemoryKind::Reserved))
        .collect();
    if let Some(fb) = config.framebuffer {
        reserved.push((fb.range(), MemoryKind::Reserved));
    }
    for rec in &config.records {
        if let LbRecord::Framebuffer(fb) = rec {
            reserved.push((fb.range(), MemoryKind::Reserved));
        }
    }

    let regions = build_memory_map(table_range, ram_bytes, &reserved)?;

    let mut encoded_records: Vec<Vec<u8>> = Vec::new();
    encoded_records.push(encode_memory_record(&regions));
    if let Some(serial) = config.serial {
        encoded_records.push(LbRecord::Serial(serial).encode());
    }
    encoded_records.push(record(0x0032, U32::new(config.tsc_khz).as_bytes()));
    if let Some(fb) = config.framebuffer {
        encoded_records.push(LbRecord::Framebuffer(fb).encode());
    }
    if let Some(rsdp) = config.acpi_rsdp {
        encoded_records.push(LbRecord::AcpiRsdp(rsdp).encode());
    }
    for &entry in &config.cbmem {
        encoded_records.push(LbRecord::CbmemEntry(entry).encode());
    }
    for rec in &config.records {
        encoded_records.push(rec.encode());
    }

    let records = encoded_records.concat();
    let mut header = TableHeader {
        signature: *b"LBIO",
        header_bytes: (size_of::<TableHeader>() as u32).into(),
        header_checksum: U32::ZERO,
        table_bytes: (records.len() as u32).into(),
        table_checksum: u32::from(ip_checksum(&records)).into(),
        table_entries: (encoded_records.len() as u32).into(),
    };
    header.header_checksum = u32::from(ip_checksum(header.as_bytes())).into();

    let out = [header.as_bytes(), &records].concat();
    if out.len() > table_len as usize {
        return Err(LayoutError::TableTooLarge {
            actual: out.len(),
            max: table_len as usize,
        });
    }
    Ok(out)
}

/// Builds a valid coreboot table (`LBIO` + non-overlapping Memory + COM1 Serial + TSC Info).
pub fn build_coreboot_table(table_addr: u64, ram_bytes: u64, tsc_khz: u32) -> Vec<u8> {
    let config = CorebootConfig {
        tsc_khz,
        ..CorebootConfig::default()
    };
    build_coreboot_table_with_config(table_addr, ram_bytes, &config)
        .expect("default coreboot table layout is valid")
}

/// Loads a coreboot-entry x86 payload into `ram` with the given [`CorebootConfig`]
/// and builds a [`Machine`] ready to execute from `entry` in flat 32-bit protected mode.
pub fn build_coreboot_machine_with_config<C: Chipset>(
    mut chipset: C,
    ram_mut: impl FnOnce(&mut C) -> &mut Ram,
    clock: Clock,
    segments: &[LoadSegment<'_>],
    entry: u64,
    config: &CorebootConfig,
) -> Result<Machine<C>, LayoutError> {
    let cbtable_addr = 0x0001_0000u64;
    let gdt_addr = 0x0000_0500u64;
    let stack_top = 0x0008_0000u64;

    {
        let ram = ram_mut(&mut chipset);
        let ram_bytes = ram.len() as u64;
        let cbtable = build_coreboot_table_with_config(cbtable_addr, ram_bytes, config)?;
        for seg_info in segments {
            for (i, &b) in seg_info.data.iter().enumerate() {
                ram.write(seg_info.paddr + i as u64, Width::B1, u64::from(b));
            }
            for i in seg_info.data.len()..seg_info.memsz {
                ram.write(seg_info.paddr + i as u64, Width::B1, 0);
            }
        }
        for (i, &b) in cbtable.iter().enumerate() {
            ram.write(cbtable_addr + i as u64, Width::B1, u64::from(b));
        }
        let gdt: [u64; 3] = [0, 0x00cf_9a00_0000_ffff, 0x00cf_9200_0000_ffff];
        for (i, &desc) in gdt.iter().enumerate() {
            ram.write(gdt_addr + (i as u64) * 8, Width::B8, desc);
        }
        ram.write(stack_top, Width::B4, 0);
        ram.write(stack_top + 4, Width::B4, cbtable_addr);
    }

    let mut machine = Machine::new(chipset, test_cpu_model(), clock, Trace::discard());
    machine.set_fast_forward(true);

    let flat = |selector: u16| Segment {
        selector,
        base: 0,
        limit: 0xffff_ffff,
        big: true,
        long: false,
    };
    let bsp = &mut machine.cpus[0];
    bsp.cr0 = 0x0000_0011; // PE | ET
    bsp.gdtr = Table {
        base: gdt_addr,
        limit: 23,
    };
    bsp.seg[seg::CS] = flat(0x08);
    bsp.seg[seg::DS] = flat(0x10);
    bsp.seg[seg::ES] = flat(0x10);
    bsp.seg[seg::FS] = flat(0x10);
    bsp.seg[seg::GS] = flat(0x10);
    bsp.seg[seg::SS] = flat(0x10);
    bsp.gpr[4] = stack_top;
    bsp.ip = entry;

    Ok(machine)
}

/// Loads a coreboot-entry x86 payload into `ram` and builds a [`Machine`] ready
/// to execute from `entry` in flat 32-bit protected mode with fast-forwarding enabled.
pub fn build_coreboot_machine<C: Chipset>(
    chipset: C,
    ram_mut: impl FnOnce(&mut C) -> &mut Ram,
    clock: Clock,
    segments: &[LoadSegment<'_>],
    entry: u64,
) -> Machine<C> {
    build_coreboot_machine_with_config(
        chipset,
        ram_mut,
        clock,
        segments,
        entry,
        &CorebootConfig::default(),
    )
    .expect("default coreboot machine layout is valid")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn memory_map_rejects_overlapping_reserved_ranges() {
        let err = build_memory_map(
            0x1_0000..0x1_4000,
            64 * 1024 * 1024,
            &[
                (0x0200_0000..0x0210_0000, MemoryKind::Reserved),
                (0x0208_0000..0x0218_0000, MemoryKind::Reserved),
            ],
        )
        .unwrap_err();
        assert_eq!(
            err,
            LayoutError::Overlap {
                first: 0x0200_0000..0x0210_0000,
                second: 0x0208_0000..0x0218_0000,
            }
        );
    }

    #[test]
    fn memory_map_rejects_overlap_with_coreboot_table() {
        let err = build_memory_map(
            0x1_0000..0x1_4000,
            64 * 1024 * 1024,
            &[(0x1_2000..0x1_6000, MemoryKind::Reserved)],
        )
        .unwrap_err();
        assert_eq!(
            err,
            LayoutError::Overlap {
                first: 0x1_0000..0x1_4000,
                second: 0x1_2000..0x1_6000,
            }
        );
    }

    #[test]
    fn table_derives_record_count_and_carves_framebuffer() {
        let fb = CbFramebuffer::xrgb32(0x0200_0000, 640, 480);
        let config = CorebootConfig {
            serial: Some(CbSerial::amd_fch_mmio(0xfedc_9000)),
            framebuffer: Some(fb),
            acpi_rsdp: Some(0x000e_0000),
            cbmem: vec![CbmemEntry {
                address: 0x0300_0000,
                size: 0x1000,
                id: 0x5450_4d32,
            }],
            reserved: vec![0x000e_0000..0x000e_1000, 0x0300_0000..0x0300_1000],
            records: vec![LbRecord::BootMedia {
                fmap_offset: 0,
                cbfs_offset: 0x1000,
                cbfs_size: 0x10_0000,
                boot_media_size: 0x100_0000,
            }],
            tsc_khz: 1_000_000,
        };

        let table = build_coreboot_table_with_config(0x1_0000, 64 * 1024 * 1024, &config).unwrap();
        assert_eq!(&table[0..4], b"LBIO");
        // Records: MEMORY + SERIAL + TSC + FRAMEBUFFER + ACPI_RSDP + CBMEM + BOOT_MEDIA = 7
        let entry_count = u32::from_le_bytes(table[20..24].try_into().unwrap());
        assert_eq!(entry_count, 7);
        assert_eq!(ip_checksum(&table[0..24]), 0);
        let table_bytes = u32::from_le_bytes(table[12..16].try_into().unwrap()) as usize;
        assert_eq!(table.len(), 24 + table_bytes);
    }
}
