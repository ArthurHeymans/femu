//! Direct Linux x86 `bzImage` boot loader (32-bit protected-mode entry protocol).
//!
//! Populates `struct boot_params` (zero page), E820 memory map, kernel command
//! line, optional initrd, and a minimal flat 32-bit GDT, then starts the BSP
//! at `startup_32` (`0x0010_0000`) with `ESI = boot_params`.

use std::ops::DerefMut;

use femu_bus::{Device, Width};
use femu_intel::ich::IchSouthbridge;
use femu_pc::{Chipset, Machine};
use femu_x86::{Segment, Table, seg};

const GDT_ADDR: u64 = 0x0000_0500;
const BOOT_PARAMS_ADDR: u64 = 0x0001_0000;
const CMDLINE_ADDR: u64 = 0x0002_0000;
const KERNEL_ADDR: u64 = 0x0010_0000;
const INITRD_ADDR: u64 = 0x0200_0000;

fn write_ram(ich: &mut IchSouthbridge, addr: u64, data: &[u8]) {
    let end = (addr as usize) + data.len();
    ich.ram.grow(end);
    for (i, &b) in data.iter().enumerate() {
        ich.ram.write(addr + i as u64, Width::B1, u64::from(b));
    }
}

fn put_u16(buf: &mut [u8], off: usize, val: u16) {
    buf[off..off + 2].copy_from_slice(&val.to_le_bytes());
}

fn put_u32(buf: &mut [u8], off: usize, val: u32) {
    buf[off..off + 4].copy_from_slice(&val.to_le_bytes());
}

fn put_e820(buf: &mut [u8], index: usize, addr: u64, size: u64, kind: u32) {
    let off = 0x2d0 + index * 20;
    buf[off..off + 8].copy_from_slice(&addr.to_le_bytes());
    buf[off + 8..off + 16].copy_from_slice(&size.to_le_bytes());
    buf[off + 16..off + 20].copy_from_slice(&kind.to_le_bytes());
}

/// Loads `bzimage` (and optional `initrd` + `cmdline`) into `machine`'s RAM and
/// puts the BSP into 32-bit flat protected mode at `0x0010_0000` (`startup_32`).
pub fn load_bzimage<C>(
    machine: &mut Machine<C>,
    bzimage: &[u8],
    initrd: Option<&[u8]>,
    cmdline: &str,
    ram_bytes: u64,
) -> Result<(), String>
where
    C: Chipset + DerefMut<Target = IchSouthbridge>,
{
    if bzimage.len() < 0x260 || &bzimage[0x202..0x206] != b"HdrS" {
        return Err("not a valid Linux bzImage (missing HdrS signature)".into());
    }
    let setup_sects = if bzimage[0x1f1] == 0 {
        4
    } else {
        usize::from(bzimage[0x1f1])
    };
    let setup_size = (setup_sects + 1) * 512;
    if bzimage.len() <= setup_size {
        return Err("bzImage truncated before protected-mode payload".into());
    }
    if ram_bytes < KERNEL_ADDR {
        return Err(format!(
            "configured RAM ({ram_bytes} bytes) is smaller than kernel load address ({KERNEL_ADDR:#x})"
        ));
    }

    let ich: &mut IchSouthbridge = &mut machine.system.chipset;
    ich.ram.grow(ram_bytes as usize);

    // Protected-mode kernel payload at 1 MiB.
    write_ram(ich, KERNEL_ADDR, &bzimage[setup_size..]);

    // Command line at 0x0002_0000 (NUL-terminated).
    let mut cmd = cmdline.as_bytes().to_vec();
    cmd.push(0);
    write_ram(ich, CMDLINE_ADDR, &cmd);

    // Zero page (boot_params) at 0x0001_0000.
    let mut params = [0u8; 4096];
    let hdr_end = setup_size.min(0x290);
    params[0x1f1..hdr_end].copy_from_slice(&bzimage[0x1f1..hdr_end]);
    params[0x210] = 0xff; // type_of_loader: custom
    params[0x211] |= 0x81; // LOADED_HIGH | CAN_USE_HEAP
    put_u16(&mut params, 0x224, 0xfe00); // heap_end_ptr
    put_u32(&mut params, 0x228, CMDLINE_ADDR as u32);

    if let Some(rd) = initrd {
        if INITRD_ADDR + rd.len() as u64 > ram_bytes {
            return Err("initrd does not fit in configured RAM".into());
        }
        write_ram(ich, INITRD_ADDR, rd);
        put_u32(&mut params, 0x218, INITRD_ADDR as u32);
        put_u32(&mut params, 0x21c, rd.len() as u32);
    }

    // E820 memory map: conventional low RAM + high RAM starting at 1 MiB.
    params[0x1e8] = 2;
    put_e820(&mut params, 0, 0x0000_0000, 0x0009_fc00, 1);
    put_e820(&mut params, 1, KERNEL_ADDR, ram_bytes - KERNEL_ADDR, 1);
    write_ram(ich, BOOT_PARAMS_ADDR, &params);

    // Minimal flat 32-bit GDT: 0x00 null, 0x08 unused, 0x10 code, 0x18 data.
    let gdt: [u64; 4] = [0, 0, 0x00cf_9a00_0000_ffff, 0x00cf_9200_0000_ffff];
    let mut gdt_bytes = [0u8; 32];
    for (i, &desc) in gdt.iter().enumerate() {
        gdt_bytes[i * 8..(i + 1) * 8].copy_from_slice(&desc.to_le_bytes());
    }
    write_ram(ich, GDT_ADDR, &gdt_bytes);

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
        limit: (gdt_bytes.len() - 1) as u16,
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
