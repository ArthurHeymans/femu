//! AMD SP5 / SP6 server boards:
//! - Tyan S8040 (SP6, EPYC 8004 Siena + AST2600 BMC)
//! - MSI S4056 / MS-S378 (SP5, paired 32 MiB Genoa + Turin + AST2600 BMC)

use std::error::Error;
use std::io::Write;
use std::rc::Rc;

use femu_amd::bmc::{Ast2600Kcs, Ast2600SuperIo, AstVga, BmcIdentity};
use femu_amd::phoenix::{CoreCount, Phoenix, PhoenixConfig};
use femu_amd::psp_boot::{self, PspBootOptions, PspBootSlot};
use femu_amd::smn::AmdSoc;
use femu_bus::Clock;
use femu_pci::Bdf;

/// Options for building an SP5/SP6 server board.
#[derive(Debug, Clone, Copy)]
pub struct Sp5BoardOptions {
    pub soc: AmdSoc,
    pub cores: CoreCount,
    pub slot: Option<PspBootSlot>,
    pub spi_lock: bool,
}

fn build_sp5_chipset(
    board_name: &str,
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    opts: Sp5BoardOptions,
    bmc_id: BmcIdentity,
    kcs_channels: &[(u16, u16)],
) -> Result<Phoenix, Box<dyn Error>> {
    let boot = psp_boot::load_psp_boot_image_with_options(
        &flash,
        PspBootOptions {
            preferred_slot: opts.slot,
            efs_gen_word: opts.soc.efs_gen_word(),
            ..PspBootOptions::default()
        },
    )?;
    let boot_summary = format!(
        "BOOT board={board_name} soc={} efs={:#x}(gen={:#010x}) window={:#x} slot={:?} bios_dir={:#x} reset_dst={:#010x}({:#x}B) cs_base={:#010x} apob={:?} cores={} spi_lock={}",
        opts.soc.name(),
        boot.efs_off,
        boot.efs_gen_word,
        boot.flash_window_base,
        boot.boot_slot,
        boot.bios_dir_off,
        boot.reset_dst,
        boot.reset_image.len(),
        boot.reset_cs_base,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        opts.cores.get(),
        opts.spi_lock,
    );
    eprintln!("{board_name}: {boot_summary}");

    let mut soc = Phoenix::with_config(
        flash,
        boot,
        clock,
        console,
        PhoenixConfig {
            nvme_bridge: Bdf::new(0, 0x02, 5),
            cores: opts.cores,
            soc: opts.soc,
            spi_lock: opts.spi_lock,
            spi_protected_ranges: Vec::new(),
        },
    );
    soc.extra_events.borrow_mut().push(boot_summary);

    // AST2600 Super I/O at 0x2e/0x2f (COM1/COM2/KCS decode) + BMC SOL UARTs at 0x3f8 & 0x2f8.
    soc.io
        .map(0x2e, 2, "ast2600_sio", Ast2600SuperIo::default())?;
    soc.io.map(
        0x3f8,
        8,
        "bmc_com1",
        femu_pc::uart::Uart::new(Box::new(std::io::stderr())),
    )?;
    soc.io.map(
        0x2f8,
        8,
        "bmc_com2",
        femu_pc::uart::Uart::new(Box::new(std::io::stderr())),
    )?;

    // AST2600 IPMI KCS channels.
    for &(port, spacing) in kcs_channels {
        let len = u64::from(spacing) + 1;
        let kcs = Ast2600Kcs::new(port, spacing, bmc_id.clone(), Rc::clone(&soc.extra_events));
        soc.io.map(u64::from(port), len, "ast2600_kcs", kcs)?;
    }

    Ok(soc)
}

/// Tyan S8040GM2NE: SP6 EPYC 8004 (Siena) + AST2600 BMC (KCS2 at `0xca8` spacing 4, KCS3 at `0xca2` spacing 1).
pub fn tyan_s8040(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    cores: CoreCount,
    slot: Option<PspBootSlot>,
    spi_lock: bool,
) -> Result<Phoenix, Box<dyn Error>> {
    let mut soc = build_sp5_chipset(
        "s8040",
        flash,
        clock,
        console,
        Sp5BoardOptions {
            soc: AmdSoc::Siena,
            cores,
            slot,
            spi_lock,
        },
        BmcIdentity::tyan_s8040(),
        &[(0x0ca8, 4), (0x0ca2, 1)],
    )?;
    // Onboard ASPEED AST1150 -> AST2600 VGA on IOS0 (40:05.3).
    soc.attach_pcie_endpoint(
        Bdf::new(0x40, 0x05, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    Ok(soc)
}

/// MSI S4056 (MS-S378): SP5 EPYC 9004 (Genoa) or EPYC 9005 (Turin) + AST2600 BMC (KCS3 at `0xca2` spacing 1).
pub fn msi_s4056(
    soc: AmdSoc,
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    cores: CoreCount,
    slot: Option<PspBootSlot>,
    spi_lock: bool,
) -> Result<Phoenix, Box<dyn Error>> {
    let name = match soc {
        AmdSoc::Genoa => "s4056-genoa",
        AmdSoc::Turin => "s4056-turin",
        _ => "s4056",
    };
    let mut soc = build_sp5_chipset(
        name,
        flash,
        clock,
        console,
        Sp5BoardOptions {
            soc,
            cores,
            slot,
            spi_lock,
        },
        BmcIdentity::msi_s4056(),
        &[(0x0ca2, 1)],
    )?;
    // Onboard ASPEED AST1150 -> AST2600 VGA on primary RB0 (00:02.3, VGA/ISA decode).
    soc.attach_pcie_endpoint(
        Bdf::new(0x00, 0x02, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    Ok(soc)
}
