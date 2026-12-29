//! Gigabyte MJ11-EC0 / MJ11-EC1: AMD EPYC Embedded 3151 (Zeppelin SP4r2) + AST2500 BMC + Intel GbE.

use std::error::Error;
use std::io::Write;
use std::ops::Range;

use femu_amd::dram::Dram;
use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::psp_boot::{self, PspBootSlot};
use femu_amd::zeppelin::{Zeppelin, ZeppelinConfig};
use femu_aspeed::host::Ast2500SuperIo;
use femu_bus::{Clock, Ram};
use femu_net::{IntelGbE, IntelGbEConfig, LinkMode, MacFamily, WireBackend};
use femu_spi::amd::AmdSpi100Config;
use femu_spi::flash::NorFlash;

pub struct Mj11Options {
    pub dram: Dram,
    pub cores: CoreCount,
    pub sockets: SocketCount,
    pub slot: Option<PspBootSlot>,
    pub spi_locked: bool,
    pub spi_protected_ranges: Vec<(String, Range<u32>)>,
    pub nic: Option<(MacFamily, Option<u16>)>,
    pub nic_link: LinkMode,
}

/// `recycled` is the memory of an earlier host, see [`Zeppelin::on_flash`].
/// `super_io` belongs to the BMC, which may run next to the host.
pub fn chipset(
    flash: NorFlash,
    recycled: Option<Ram>,
    clock: Clock,
    console: Box<dyn Write>,
    opts: &Mj11Options,
    wire: Box<dyn WireBackend>,
    super_io: Ast2500SuperIo,
) -> Result<Zeppelin, Box<dyn Error>> {
    let image = flash.snapshot(0, flash.len());
    let boot = psp_boot::load_psp_boot_image_with_slot(&image, opts.slot)?.with_dram(opts.dram)?;
    eprintln!(
        "mj11: PSP loaded 0x62 ({:#x} bytes) at {:#010x}, CS.base={:#010x}, $BL2 at {:#010x} (flash {:#x}, slot={:?}), APOB at {:?}, cores={}",
        boot.reset_image.len(),
        boot.reset_dst,
        boot.reset_cs_base,
        boot.bl2_ram_addr,
        boot.bios_dir_off,
        boot.boot_slot,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        opts.cores.get(),
    );
    let mut spi = AmdSpi100Config::zeppelin();
    spi.write_protected = opts.spi_locked;
    spi.protected_ranges = opts.spi_protected_ranges.clone();

    let mut zp = Zeppelin::on_flash(
        flash,
        recycled,
        boot,
        clock,
        console,
        ZeppelinConfig {
            cores: opts.cores,
            sockets: opts.sockets,
            dies_per_socket: if opts.sockets == SocketCount::Two {
                4
            } else {
                1
            },
            spi,
            ..ZeppelinConfig::default()
        },
    );
    // MJ11 BMC_READY is GPIO149 (fstart polls pin_state == high): drive high so BMC is ready.
    zp.gpio.set_line(149, true);
    // AST2500 Super I/O at 0x2e/0x2f (SUART1 + iLPC2AHB).
    zp.io.map(0x2e, 2, "ast2500_sio", super_io)?;

    // Attach onboard Intel GbE NIC behind 00:01.4 (with PxeWire if --pxe was given).
    let (family, dev_id) = opts.nic.unwrap_or((MacFamily::Discrete82574L, None));
    let mut cfg = IntelGbEConfig::new(family)
        .with_mac([0x00, 0x16, 0x3e, 0x4d, 0x4a, 0x11])
        .with_link(opts.nic_link);
    if let Some(id) = dev_id {
        cfg = cfg.with_device_id(id);
    }
    zp.attach_nic1(IntelGbE::new(cfg, wire));
    Ok(zp)
}
