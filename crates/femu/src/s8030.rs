//! Tyan S8030GM2NE: AMD EPYC 7002 (Rome) / 7003 (Milan) SP3 + AST2500 BMC + Intel GbE.

use std::error::Error;
use std::io::Write;
use std::ops::Range;

use femu_amd::fabric::SocketCount;
use femu_amd::phoenix::CoreCount;
use femu_amd::psp_boot::{self, Sp3Gen};
use femu_amd::sp3::{Sp3, Sp3Config};
use femu_bus::Clock;
use femu_net::{
    IntelGbE, IntelGbEConfig, LinkMode, LoopbackWire, MacFamily, PxeConfig, PxeWire, WireBackend,
};

pub struct S8030Options {
    pub generation: Sp3Gen,
    pub sockets: SocketCount,
    pub cores: CoreCount,
    pub spi_locked: bool,
    pub spi_protected_ranges: Vec<(String, Range<u32>)>,
    pub nic: Option<(MacFamily, Option<u16>)>,
    pub nic_link: LinkMode,
    pub pxe_payload: Option<(String, Vec<u8>)>,
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    opts: &S8030Options,
) -> Result<Sp3, Box<dyn Error>> {
    let boot = psp_boot::load_sp3_boot_image(&flash, opts.generation)?;
    eprintln!(
        "s8030 ({:?}): EFS@{:#x} rom_page={} loaded 0x62 ({:#x} bytes) at {:#010x}, CS.base={:#010x}, $BL2 at {:#010x}, APOB at {:?}, cores={}",
        opts.generation,
        boot.efs_off,
        boot.rom_page,
        boot.reset_image.len(),
        boot.reset_dst,
        boot.reset_cs_base,
        boot.bl2_ram_addr,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        opts.cores.get(),
    );

    let mut cfg = Sp3Config::s8030(opts.generation, opts.cores);
    cfg.sockets = opts.sockets;
    let mut sp3 = Sp3::new(flash, boot, clock, console, cfg);
    if opts.spi_locked {
        sp3.spi.set_write_protected(true);
    }
    for (name, range) in &opts.spi_protected_ranges {
        sp3.spi.add_protected_range(name.clone(), range.clone());
    }

    if opts.nic.is_some() || opts.pxe_payload.is_some() {
        let (family, dev_id) = opts.nic.unwrap_or((MacFamily::Discrete82574L, None));
        let mut nic_cfg = IntelGbEConfig::new(family)
            .with_mac([0x00, 0x16, 0x3e, 0x80, 0x30, 0x01])
            .with_link(opts.nic_link)
            .with_interrupt_line(11);
        if let Some(id) = dev_id {
            nic_cfg = nic_cfg.with_device_id(id);
        }
        let wire: Box<dyn WireBackend> = match &opts.pxe_payload {
            Some((name, data)) => {
                Box::new(PxeWire::new(PxeConfig::new(name.clone(), data.clone())))
            }
            None => Box::new(LoopbackWire::new()),
        };
        sp3.attach_nic(IntelGbE::new(nic_cfg, wire));
    }
    Ok(sp3)
}
