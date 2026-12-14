//! GIGABYTE MD25-CG0 (1P AMD Venice SP7, 2 IODs, AST2700 BMC over eSPI0) board definition.

use std::io::Write;

use femu_amd::fabric::SocketCount;
use femu_amd::psp_boot::{
    IshFormat, PspBootOptions, PspBootSlot, load_psp_boot_image_with_options,
};
use femu_amd::venice::{Venice, VeniceConfig};
use femu_bus::Clock;
use femu_net::LinkMode;

/// Board-level options for GIGABYTE MD25-CG0.
pub struct Md25Cg0Options {
    pub sockets: SocketCount,
    pub cores: usize,
    pub slot: Option<PspBootSlot>,
    pub spi_locked: bool,
    pub nic_link: LinkMode,
    pub pxe_payload: Option<(String, Vec<u8>)>,
    pub cxl: bool,
}

/// Builds the [`Venice`] chipset configured for GIGABYTE MD25-CG0.
pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    opts: &Md25Cg0Options,
) -> Result<Venice, String> {
    let boot = load_psp_boot_image_with_options(
        &flash,
        PspBootOptions {
            preferred_slot: opts.slot,
            strict_slot: opts.slot.is_some(),
            ish_format: IshFormat::Sp7,
            efs_gen_word: None,
        },
    )
    .map_err(|e| format!("md25-cg0 PSP boot parse failed: {e}"))?;

    eprintln!(
        "md25-cg0: PSP slot={:?} bl2={:#x} 0x62={:#x}@{:#010x} CS.base={:#010x} APOB={:?} cores={}",
        boot.boot_slot,
        boot.bios_dir_off,
        boot.reset_image.len(),
        boot.reset_dst,
        boot.reset_cs_base,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        opts.cores,
    );

    let (pxe_filename, pxe_bootfile) = match &opts.pxe_payload {
        Some((name, data)) => (name.clone(), data.clone()),
        None => ("boot.efi".into(), b"FEMU-MD25-CG0-PXE".to_vec()),
    };
    let cfg = VeniceConfig {
        sockets: opts.sockets.get(),
        dies_per_socket: 2,
        cores: opts.cores,
        spi_lockdown: opts.spi_locked,
        // Active-low Clear-CMOS jumper on MD25-CG0 reads high when open.
        gpio_default_high: true,
        // Qilian eSPI0 ranges decoded by MD25-CG0 ABL: IPMI KCS (0xCA2), COM2 (0x2F8), COM1 (0x3F8).
        espi_io_ranges: vec![(0x0ca2, 4), (0x02f8, 8), (0x03f8, 8)],
        enable_nic: true,
        nic_link: opts.nic_link,
        pxe_filename,
        pxe_bootfile,
        enable_cxl: opts.cxl,
        cxl_capacity: 4 * 1024 * 1024 * 1024,
    };

    Ok(Venice::new(flash, boot, clock, console, cfg))
}
