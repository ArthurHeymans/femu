//! Direct coreboot-entry x86 payload loader (`LBIO` table + flat 32-bit GDT).

use std::fmt;
use std::ops::Range;

use femu_bus::{Clock, Device, Ram, Width};
use femu_x86::{Segment, Table, seg};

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

impl LbRecord {
    /// Encodes this record as a 4-byte-aligned coreboot `lb_record` (`tag`, `size`, payload).
    pub fn encode(&self) -> Vec<u8> {
        match self {
            Self::Serial(CbSerial::Io { port, baud }) => {
                let mut out = Vec::with_capacity(28);
                out.extend_from_slice(&0x000fu32.to_le_bytes());
                out.extend_from_slice(&28u32.to_le_bytes());
                out.extend_from_slice(&1u32.to_le_bytes());
                out.extend_from_slice(&port.to_le_bytes());
                out.extend_from_slice(&baud.to_le_bytes());
                out.extend_from_slice(&1u32.to_le_bytes());
                out.extend_from_slice(&1_843_200u32.to_le_bytes());
                out
            }
            Self::Serial(CbSerial::Mmio {
                base,
                stride,
                baud,
                clock_hz,
            }) => {
                let mut out = Vec::with_capacity(28);
                out.extend_from_slice(&0x000fu32.to_le_bytes());
                out.extend_from_slice(&28u32.to_le_bytes());
                out.extend_from_slice(&2u32.to_le_bytes());
                out.extend_from_slice(&base.to_le_bytes());
                out.extend_from_slice(&baud.to_le_bytes());
                out.extend_from_slice(&stride.to_le_bytes());
                out.extend_from_slice(&clock_hz.to_le_bytes());
                out
            }
            Self::Framebuffer(fb) => {
                let mut out = Vec::with_capacity(40);
                out.extend_from_slice(&0x0012u32.to_le_bytes());
                out.extend_from_slice(&40u32.to_le_bytes());
                out.extend_from_slice(&fb.physical_address.to_le_bytes());
                out.extend_from_slice(&fb.x_resolution.to_le_bytes());
                out.extend_from_slice(&fb.y_resolution.to_le_bytes());
                out.extend_from_slice(&fb.bytes_per_line.to_le_bytes());
                out.push(fb.bits_per_pixel);
                out.push(16); // red_mask_pos
                out.push(8); // red_mask_size
                out.push(8); // green_mask_pos
                out.push(8); // green_mask_size
                out.push(0); // blue_mask_pos
                out.push(8); // blue_mask_size
                out.push(24); // reserved_mask_pos
                out.push(8); // reserved_mask_size
                out.extend_from_slice(&[0u8; 3]); // 4-byte alignment padding
                out
            }
            Self::AcpiRsdp(rsdp) => {
                let mut out = Vec::with_capacity(16);
                out.extend_from_slice(&0x0043u32.to_le_bytes());
                out.extend_from_slice(&16u32.to_le_bytes());
                out.extend_from_slice(&rsdp.to_le_bytes());
                out
            }
            Self::CbmemEntry(entry) => {
                let mut out = Vec::with_capacity(24);
                out.extend_from_slice(&0x0031u32.to_le_bytes());
                out.extend_from_slice(&24u32.to_le_bytes());
                out.extend_from_slice(&entry.address.to_le_bytes());
                out.extend_from_slice(&entry.size.to_le_bytes());
                out.extend_from_slice(&entry.id.to_le_bytes());
                out
            }
            Self::BootMedia {
                fmap_offset,
                cbfs_offset,
                cbfs_size,
                boot_media_size,
            } => {
                let mut out = Vec::with_capacity(40);
                out.extend_from_slice(&0x0030u32.to_le_bytes());
                out.extend_from_slice(&40u32.to_le_bytes());
                out.extend_from_slice(&fmap_offset.to_le_bytes());
                out.extend_from_slice(&cbfs_offset.to_le_bytes());
                out.extend_from_slice(&cbfs_size.to_le_bytes());
                out.extend_from_slice(&boot_media_size.to_le_bytes());
                out
            }
            Self::SpiFlash {
                flash_size,
                sector_size,
                erase_cmd,
                four_byte_mode,
                windows,
            } => {
                let size = 24 + windows.len() * 12;
                let mut out = Vec::with_capacity(size);
                out.extend_from_slice(&0x0029u32.to_le_bytes());
                out.extend_from_slice(&(size as u32).to_le_bytes());
                out.extend_from_slice(&flash_size.to_le_bytes());
                out.extend_from_slice(&sector_size.to_le_bytes());
                out.push(*erase_cmd);
                out.push(u8::from(*four_byte_mode));
                out.extend_from_slice(&0u16.to_le_bytes());
                out.extend_from_slice(&(windows.len() as u32).to_le_bytes());
                for win in windows {
                    out.extend_from_slice(&win.flash_base.to_le_bytes());
                    out.extend_from_slice(&win.host_base.to_le_bytes());
                    out.extend_from_slice(&win.size.to_le_bytes());
                }
                out
            }
            Self::SmmStoreV2 {
                num_blocks,
                block_size,
                mmap_addr,
                com_buffer,
                com_buffer_size,
                apm_cmd,
            } => {
                let mut out = Vec::with_capacity(40);
                out.extend_from_slice(&0x0039u32.to_le_bytes());
                out.extend_from_slice(&40u32.to_le_bytes());
                out.extend_from_slice(&num_blocks.to_le_bytes());
                out.extend_from_slice(&block_size.to_le_bytes());
                out.extend_from_slice(&(*mmap_addr as u32).to_le_bytes());
                out.extend_from_slice(&com_buffer.to_le_bytes());
                out.extend_from_slice(&com_buffer_size.to_le_bytes());
                out.push(*apm_cmd);
                out.extend_from_slice(&[0u8; 3]);
                out.extend_from_slice(&mmap_addr.to_le_bytes());
                out
            }
            Self::Raw { tag, payload } => {
                let padded_payload = (payload.len() + 3) & !3;
                let size = 8 + padded_payload;
                let mut out = Vec::with_capacity(size);
                out.extend_from_slice(&tag.to_le_bytes());
                out.extend_from_slice(&(size as u32).to_le_bytes());
                out.extend_from_slice(payload);
                out.resize(size, 0);
                out
            }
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
    let mut mem = Vec::with_capacity(8 + regions.len() * 20);
    mem.extend_from_slice(&1u32.to_le_bytes());
    mem.extend_from_slice(&(8u32 + (regions.len() as u32) * 20).to_le_bytes());
    for region in regions {
        let size = region.range.end - region.range.start;
        mem.extend_from_slice(&region.range.start.to_le_bytes());
        mem.extend_from_slice(&size.to_le_bytes());
        mem.extend_from_slice(&(region.kind as u32).to_le_bytes());
    }
    mem
}

fn encode_tsc_record(tsc_khz: u32) -> Vec<u8> {
    let mut out = Vec::with_capacity(12);
    out.extend_from_slice(&0x0032u32.to_le_bytes());
    out.extend_from_slice(&12u32.to_le_bytes());
    out.extend_from_slice(&tsc_khz.to_le_bytes());
    out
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
    encoded_records.push(encode_tsc_record(config.tsc_khz));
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

    let record_count = encoded_records.len() as u32;
    let total_records_len: usize = encoded_records.iter().map(Vec::len).sum();
    let mut records_bytes = Vec::with_capacity(total_records_len);
    for rec in &encoded_records {
        records_bytes.extend_from_slice(rec);
    }

    let table_checksum = u32::from(ip_checksum(&records_bytes));
    let mut header = [0u8; 24];
    header[0..4].copy_from_slice(b"LBIO");
    header[4..8].copy_from_slice(&24u32.to_le_bytes());
    header[12..16].copy_from_slice(&(records_bytes.len() as u32).to_le_bytes());
    header[16..20].copy_from_slice(&table_checksum.to_le_bytes());
    header[20..24].copy_from_slice(&record_count.to_le_bytes());
    let header_checksum = u32::from(ip_checksum(&header));
    header[8..12].copy_from_slice(&header_checksum.to_le_bytes());

    let mut out = Vec::with_capacity(24 + records_bytes.len());
    out.extend_from_slice(&header);
    out.extend_from_slice(&records_bytes);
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
