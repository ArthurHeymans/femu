//! GMKtec NucBox K11: AMD Ryzen 9 8945HS (Phoenix / Hawk Point).

use std::error::Error;
use std::io::Write;

use femu_amd::dram::Dram;
use femu_amd::fabric::CoreCount;
use femu_amd::phoenix::{Phoenix, PhoenixConfig};
use femu_amd::psp_boot;
use femu_amd::smn::AmdSoc;
use femu_bus::Clock;
use femu_pc::Trace;

use crate::cli::Options;
use crate::phoenix;
use crate::setup::SpdEntry;

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    cores: CoreCount,
    dram: Dram,
) -> Result<Phoenix, Box<dyn Error>> {
    let boot = psp_boot::load_psp_boot_image(&flash)?.with_dram(dram)?;
    eprintln!(
        "k11: PSP loaded 0x62 ({:#x} bytes) at {:#010x}, CS.base={:#010x}, $BL2 at {:#010x}, APOB at {:?}, cores={}",
        boot.reset_image.len(),
        boot.reset_dst,
        boot.reset_cs_base,
        boot.bl2_ram_addr,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        cores.get(),
    );
    Ok(Phoenix::with_config(
        flash,
        boot,
        clock,
        console,
        PhoenixConfig {
            cores,
            ..PhoenixConfig::default()
        },
    ))
}

pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    spds: &[SpdEntry],
) -> Result<(), Box<dyn Error>> {
    phoenix::run(
        options,
        flash,
        trace,
        spds,
        AmdSoc::Phoenix,
        |flash, clock, cores| chipset(flash, clock, options.console.writer(), cores, options.dram),
    )
}
