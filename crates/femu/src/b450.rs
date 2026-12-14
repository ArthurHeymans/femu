//! ASRock B450 Pro4: AMD AM4 desktop platform (Summit/Pinnacle, Raven/Picasso,
//! Matisse, Renoir, Vermeer, Cezanne) + Promontory B450 + NCT6791D Super I/O.

use std::error::Error;
use std::io::Write;
use std::ops::Range;

use femu_amd::am4::{Am4, Am4Config};
use femu_amd::phoenix::CoreCount;
use femu_amd::psp_boot::{self, Am4Cpu};
use femu_bus::Clock;

pub struct B450Options {
    pub cpu: Am4Cpu,
    pub cores: CoreCount,
    pub spi_locked: bool,
    pub spi_protected_ranges: Vec<(String, Range<u32>)>,
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    opts: &B450Options,
) -> Result<Am4, Box<dyn Error>> {
    let boot = psp_boot::load_am4_boot_image(&flash, opts.cpu)?;
    eprintln!(
        "b450 ({:?}): EFS@{:#x} loaded 0x62 ({:#x} bytes) at {:#010x}, CS.base={:#010x}, $BL2 at {:#010x} (flash {:#x}), APOB at {:?}, cores={}",
        opts.cpu,
        boot.efs_off,
        boot.reset_image.len(),
        boot.reset_dst,
        boot.reset_cs_base,
        boot.bl2_ram_addr,
        boot.bios_dir_off,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        opts.cores.get(),
    );

    let mut cfg = Am4Config::b450(opts.cpu, opts.cores);
    cfg.spi.write_protected = opts.spi_locked;
    cfg.spi.protected_ranges = opts.spi_protected_ranges.clone();
    Ok(Am4::new(flash, boot, clock, console, cfg))
}
