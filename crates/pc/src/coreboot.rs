//! Direct coreboot-entry x86 payload loader (`LBIO` table + flat 32-bit GDT).

use femu_bus::{Clock, Device, Ram, Width};
use femu_x86::{Segment, Table, seg};

use crate::{Chipset, CpuModel, Machine, Trace};

/// One loadable ELF `PT_LOAD` segment.
pub struct LoadSegment<'a> {
    pub paddr: u64,
    pub data: &'a [u8],
    pub memsz: usize,
}

/// Default x86-64 CPU model for direct-boot payload tests (1 GHz constant TSC).
pub fn test_cpu_model() -> CpuModel {
    fn cpuid(leaf: u32, _subleaf: u32) -> [u32; 4] {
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
        signature: 0x0002_06a7,
        cpuid,
        msrs: Vec::new(),
        cores: 1,
        tsc_mhz: 1000,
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

/// Builds a valid coreboot table (`LBIO` + non-overlapping Memory + COM1 Serial + TSC Info).
pub fn build_coreboot_table(table_addr: u64, ram_bytes: u64, tsc_khz: u32) -> Vec<u8> {
    let mut records = Vec::new();
    let table_len = 0x4000u64;

    // 1) CB_TAG_MEMORY (0x0001): non-overlapping low RAM, TABLE, low RAM tail, high RAM.
    let mut mem = Vec::new();
    mem.extend_from_slice(&1u32.to_le_bytes());
    mem.extend_from_slice(&(8u32 + 4 * 20).to_le_bytes());
    let ranges = [
        (0u64, table_addr, 1u32),
        (table_addr, table_len, 16u32),
        (
            table_addr + table_len,
            0x9_fc00u64.saturating_sub(table_addr + table_len),
            1u32,
        ),
        (0x0010_0000u64, ram_bytes.saturating_sub(0x0010_0000), 1u32),
    ];
    for (start, size, ty) in ranges {
        mem.extend_from_slice(&start.to_le_bytes());
        mem.extend_from_slice(&size.to_le_bytes());
        mem.extend_from_slice(&ty.to_le_bytes());
    }
    records.extend_from_slice(&mem);

    // 2) CB_TAG_SERIAL (0x000f): COM1 I/O 0x3f8
    records.extend_from_slice(&0x000fu32.to_le_bytes());
    records.extend_from_slice(&28u32.to_le_bytes());
    records.extend_from_slice(&1u32.to_le_bytes());
    records.extend_from_slice(&0x3f8u32.to_le_bytes());
    records.extend_from_slice(&115_200u32.to_le_bytes());
    records.extend_from_slice(&1u32.to_le_bytes());
    records.extend_from_slice(&1_843_200u32.to_le_bytes());

    // 3) CB_TAG_TSC_INFO (0x0032): constant TSC frequency in kHz
    records.extend_from_slice(&0x0032u32.to_le_bytes());
    records.extend_from_slice(&12u32.to_le_bytes());
    records.extend_from_slice(&tsc_khz.to_le_bytes());

    let table_checksum = u32::from(ip_checksum(&records));
    let mut header = [0u8; 24];
    header[0..4].copy_from_slice(b"LBIO");
    header[4..8].copy_from_slice(&24u32.to_le_bytes());
    header[12..16].copy_from_slice(&(records.len() as u32).to_le_bytes());
    header[16..20].copy_from_slice(&table_checksum.to_le_bytes());
    header[20..24].copy_from_slice(&3u32.to_le_bytes());
    let header_checksum = u32::from(ip_checksum(&header));
    header[8..12].copy_from_slice(&header_checksum.to_le_bytes());

    let mut out = Vec::with_capacity(24 + records.len());
    out.extend_from_slice(&header);
    out.extend_from_slice(&records);
    out
}

/// Loads a coreboot-entry x86 payload into `ram` and builds a [`Machine`] ready
/// to execute from `entry` in flat 32-bit protected mode with fast-forwarding enabled.
pub fn build_coreboot_machine<C: Chipset>(
    mut chipset: C,
    ram_mut: impl FnOnce(&mut C) -> &mut Ram,
    clock: Clock,
    segments: &[LoadSegment<'_>],
    entry: u64,
) -> Machine<C> {
    let cbtable_addr = 0x0001_0000u64;
    let gdt_addr = 0x0000_0500u64;
    let stack_top = 0x0008_0000u64;

    {
        let ram = ram_mut(&mut chipset);
        let ram_bytes = ram.len() as u64;
        for seg_info in segments {
            for (i, &b) in seg_info.data.iter().enumerate() {
                ram.write(seg_info.paddr + i as u64, Width::B1, u64::from(b));
            }
            for i in seg_info.data.len()..seg_info.memsz {
                ram.write(seg_info.paddr + i as u64, Width::B1, 0);
            }
        }
        let cbtable = build_coreboot_table(cbtable_addr, ram_bytes, 1_000_000);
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

    machine
}
