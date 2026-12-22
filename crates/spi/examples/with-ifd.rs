//! Give a padded BIOS-only image an emulation-only descriptor. No vendor
//! firmware, ME or network identity is needed. Never flash the result.
use std::io::{self, Write};

use femu_spi::{NorFlash, NorFlashConfig, write_intel_ifd};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let (Some(image), Some(offset), None) = (args.next(), args.next(), args.next()) else {
        return Err("usage: with-ifd <padded image> <BIOS offset in hex> > test.rom".into());
    };
    let base = u32::from_str_radix(offset.to_str().ok_or("invalid offset")?, 16)?;
    let bytes = std::fs::read(image)?;
    let size = u32::try_from(bytes.len())?;
    if !(0x80000..=0x2000000).contains(&size) || !size.is_power_of_two() {
        return Err("expected a power-of-two flash of 512 KiB to 32 MiB".into());
    }
    if base == 0 || !base.is_multiple_of(4096) || base >= size {
        return Err("expected a page-aligned BIOS offset inside the flash".into());
    }
    if !bytes[..base as usize].iter().all(|&b| b == 0xff) {
        return Err("non-erased data before BIOS region".into());
    }
    let flash = NorFlash::from_bytes(bytes, NorFlashConfig::w25q128jv());
    write_intel_ifd(&flash, base, size - 1);
    io::stdout()
        .lock()
        .write_all(&flash.snapshot(0, flash.len()))?;
    Ok(())
}
