//! Direct Linux x86 `bzImage` boot loader (32-bit protected-mode entry protocol).
//!
//! Populates `struct boot_params` (zero page), E820 memory map, kernel command
//! line, optional initrd, and a minimal flat 32-bit GDT, then starts the BSP
//! at `startup_32` (`0x0010_0000`) with `ESI = boot_params`.

use femu_bus::{Device, Ram, Width};
use femu_pc::{Chipset, Machine};
use femu_x86::{Segment, Table, seg};
use zerocopy::little_endian::{U16, U32, U64};
use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes, KnownLayout};

const GDT_ADDR: u64 = 0x0000_0500;
const BOOT_PARAMS_ADDR: u64 = 0x0001_0000;
const CMDLINE_ADDR: u64 = 0x0002_0000;
const KERNEL_ADDR: u64 = 0x0010_0000;

fn write_ram(ram: &mut Ram, addr: u64, data: &[u8]) {
    let end = (addr as usize) + data.len();
    ram.grow(end);
    for (i, &b) in data.iter().enumerate() {
        ram.write(addr + i as u64, Width::B1, u64::from(b));
    }
}

/// Where `struct setup_header` starts, in the image and in [`BootParams`].
const SETUP_HEADER: usize = 0x1f1;
const TYPE_OF_LOADER_UNDEFINED: u8 = 0xff;
const LOADED_HIGH: u8 = 1 << 0;
const CAN_USE_HEAP: u8 = 1 << 7;
const E820_RAM: u32 = 1;

/// `struct setup_header` of the Linux x86 boot protocol.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct SetupHeader {
    setup_sects: u8,
    root_flags: U16,
    syssize: U32,
    ram_size: U16,
    vid_mode: U16,
    root_dev: U16,
    boot_flag: U16,
    jump: U16,
    header: [u8; 4],
    version: U16,
    realmode_swtch: U32,
    start_sys_seg: U16,
    kernel_version: U16,
    type_of_loader: u8,
    loadflags: u8,
    setup_move_size: U16,
    code32_start: U32,
    ramdisk_image: U32,
    ramdisk_size: U32,
    bootsect_kludge: U32,
    heap_end_ptr: U16,
    ext_loader_ver: u8,
    ext_loader_type: u8,
    cmd_line_ptr: U32,
    initrd_addr_max: U32,
    /// Fields that the loader passes on unchanged.
    _rest: [u8; 0x60],
}

/// `struct boot_e820_entry`.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct E820Entry {
    addr: U64,
    size: U64,
    kind: U32,
}

impl E820Entry {
    fn ram(addr: u64, size: u64) -> Self {
        Self {
            addr: addr.into(),
            size: size.into(),
            kind: E820_RAM.into(),
        }
    }
}

/// `struct boot_params`, the zero page.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct BootParams {
    _screen_to_efi: [u8; 0x1e8],
    e820_entries: u8,
    _eddbuf_to_sentinel: [u8; 8],
    hdr: SetupHeader,
    _edd_mbr_sig: [u8; 0x40],
    e820_table: [E820Entry; 128],
    _tail: [u8; 0x330],
}

/// Loads `bzimage` (and optional `initrd` + `cmdline`) into `machine`'s RAM and
/// puts the BSP into 32-bit flat protected mode at `0x0010_0000` (`startup_32`).
/// Loads `bzimage` (and optional `initrd` + `cmdline`) into `machine`'s RAM and
/// puts the BSP into 32-bit flat protected mode at `0x0010_0000` (`startup_32`).
pub fn load_bzimage<C: Chipset>(
    machine: &mut Machine<C>,
    bzimage: &[u8],
    initrd: Option<&[u8]>,
    cmdline: &str,
    ram_bytes: u64,
) -> Result<(), String> {
    let hdr = bzimage
        .get(SETUP_HEADER..)
        .and_then(|image| SetupHeader::read_from_prefix(image).ok())
        .map(|(hdr, _)| hdr)
        .filter(|hdr| hdr.header == *b"HdrS")
        .ok_or("not a valid Linux bzImage (missing HdrS signature)")?;
    let setup_sects = match hdr.setup_sects {
        0 => 4,
        sectors => usize::from(sectors),
    };
    let setup_size = (setup_sects + 1) * 512;
    if bzimage.len() <= setup_size {
        return Err("bzImage truncated before protected-mode payload".into());
    }
    if ram_bytes <= KERNEL_ADDR {
        return Err(format!(
            "configured RAM ({ram_bytes} bytes) is smaller than kernel load address ({KERNEL_ADDR:#x})"
        ));
    }
    let payload = &bzimage[setup_size..];
    let kernel_end = KERNEL_ADDR
        .checked_add(payload.len() as u64)
        .ok_or_else(|| "kernel payload overflows address space".to_string())?;
    if kernel_end > ram_bytes {
        return Err("kernel payload does not fit in configured RAM".into());
    }

    let ram = machine.system.chipset.ram();
    ram.grow(ram_bytes as usize);

    // Protected-mode kernel payload at 1 MiB.
    write_ram(ram, KERNEL_ADDR, payload);

    // Command line at 0x0002_0000 (NUL-terminated).
    let mut cmd = cmdline.as_bytes().to_vec();
    cmd.push(0);
    write_ram(ram, CMDLINE_ADDR, &cmd);

    // Zero page (boot_params) at 0x0001_0000.
    let mut params = BootParams::new_zeroed();
    params.hdr = hdr;
    params.hdr.type_of_loader = TYPE_OF_LOADER_UNDEFINED;
    params.hdr.loadflags |= LOADED_HIGH | CAN_USE_HEAP;
    params.hdr.heap_end_ptr = 0xfe00.into();
    params.hdr.cmd_line_ptr = (CMDLINE_ADDR as u32).into();

    if let Some(rd) = initrd {
        let rd_len = rd.len() as u64;
        // Respect header initrd_addr_max (default 0x37ff_ffff for older kernels)
        // and place the initrd page-aligned at the top of RAM to avoid overlapping
        // the kernel or artificially shrinking capacity on smaller machines.
        let header_max = u64::from(params.hdr.initrd_addr_max.get());
        let max_end = if header_max != 0 {
            ram_bytes.min(header_max.saturating_add(1))
        } else {
            ram_bytes.min(0x3800_0000)
        };
        let initrd_addr = max_end
            .checked_sub(rd_len)
            .map(|addr| addr & !0xfff)
            .ok_or_else(|| "initrd does not fit in configured RAM".to_string())?;
        if initrd_addr < kernel_end {
            return Err("initrd overlaps kernel payload in configured RAM".into());
        }
        write_ram(ram, initrd_addr, rd);
        params.hdr.ramdisk_image = (initrd_addr as u32).into();
        params.hdr.ramdisk_size = (rd.len() as u32).into();
    }

    // E820 memory map: conventional low RAM + high RAM starting at 1 MiB.
    let ranges = [
        E820Entry::ram(0, 0x0009_fc00),
        E820Entry::ram(KERNEL_ADDR, ram_bytes - KERNEL_ADDR),
    ];
    params.e820_entries = ranges.len() as u8;
    params.e820_table[..ranges.len()].copy_from_slice(&ranges);
    write_ram(ram, BOOT_PARAMS_ADDR, params.as_bytes());

    // Minimal flat 32-bit GDT: 0x00 null, 0x08 unused, 0x10 code, 0x18 data.
    let gdt = [0, 0, 0x00cf_9a00_0000_ffff, 0x00cf_9200_0000_ffff].map(U64::new);
    write_ram(ram, GDT_ADDR, gdt.as_bytes());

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
        base: GDT_ADDR,
        limit: (size_of_val(&gdt) - 1) as u16,
    };
    bsp.seg[seg::CS] = flat(0x10);
    bsp.seg[seg::DS] = flat(0x18);
    bsp.seg[seg::ES] = flat(0x18);
    bsp.seg[seg::FS] = flat(0x18);
    bsp.seg[seg::GS] = flat(0x18);
    bsp.seg[seg::SS] = flat(0x18);
    bsp.ip = KERNEL_ADDR;
    bsp.gpr[6] = BOOT_PARAMS_ADDR; // ESI = boot_params
    bsp.flags = 2;
    Ok(())
}
