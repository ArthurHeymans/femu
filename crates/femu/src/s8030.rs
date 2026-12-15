//! Tyan S8030GM2NE: AMD EPYC 7002 (Rome) / 7003 (Milan) SP3 + AST2500 BMC + Intel GbE.

use std::error::Error;
use std::io::Write;
use std::ops::Range;
use std::rc::Rc;

use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::psp_boot::{self, Sp3Gen};
use femu_amd::sp3::{Sp3, Sp3Config};
use femu_aspeed::host::{Ast2500SuperIo, Ast2600Kcs, BmcIdentity};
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
    // AST2500 Super I/O + Tyan S8030 IPMI KCS channels (KCS3 @ 0xca2/0xca3, KCS2 @ 0xca8/0xcac).
    sp3.io
        .map(0x2e, 2, "ast2500_sio", Ast2500SuperIo::default())?;
    let bmc_id = BmcIdentity {
        manufacturer: "TYAN".into(),
        product: "S8030GM2NE".into(),
        part_number: "S8030GM2NE".into(),
        serial: "FEMU-S8030-0001".into(),
        device_rev: 0x01,
        fw_rev: [0x02, 0x00],
        manufacturer_id: [0xfd, 0x19, 0x00], // Tyan 0x0019FD
        product_id: [0x30, 0x80],            // S8030
        msi_sku: None,
        oem_netfn_2e: Some(vec![0xfd, 0x19, 0x00, 0x00]),
        guid: [
            0x53, 0x38, 0x30, 0x33, 0x30, 0x00, 0x40, 0x00, 0x80, 0x00, 0xfe, 0xed, 0xfa, 0xce,
            0x80, 0x30,
        ],
    };
    sp3.io.map(
        0xca2,
        2,
        "ipmi_kcs3",
        Ast2600Kcs::new(0xca2, 1, bmc_id.clone(), Rc::clone(&sp3.extra_events)),
    )?;
    sp3.io.map(
        0xca8,
        5,
        "ipmi_kcs2",
        Ast2600Kcs::new(0xca8, 4, bmc_id, Rc::clone(&sp3.extra_events)),
    )?;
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
