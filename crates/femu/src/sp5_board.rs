//! AMD SP5 / SP6 server board assembly (library-side, free of CLI/runner dependencies):
//! - Tyan S8040 (SP6, EPYC 8004 Siena + AST2600 BMC)
//! - Tyan S8047 (SP6, EPYC 8004 Siena + AST2600 BMC)
//! - MSI S4056 / MS-S378 (SP5, Genoa / Turin + AST2600 BMC)
//! - ASRock Rack TURIN2D24TM3-2L+ (dual-socket SP5 Turin + AST2600 BMC)

use std::error::Error;
use std::io::Write;
use std::rc::Rc;

use femu_amd::dram::Dram;
use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::fch::SerialIrq;
use femu_amd::phoenix::{
    Phoenix, PhoenixConfig,
    pcie::{M2Slot, OnboardLink},
};
use femu_amd::psp_boot::{self, PspBootOptions, PspBootSlot};
use femu_amd::smn::AmdSoc;
use femu_aspeed::host::{Ast2600Kcs, Ast2600SuperIo, AstVga, BmcIdentity};
use femu_bus::{Clock, Ram};
use femu_core::KcsHostSide;
use femu_net::{Bcm57502, IntelGbE, IntelGbEConfig, LoopbackWire, MacFamily};
use femu_pci::Bdf;
use femu_spi::NorFlash;

pub const GENOA: &[M2Slot] = &[
    M2Slot::new("m2-1", Bdf::new(0, 5, 1), 128, 129),
    M2Slot::new("m2-2", Bdf::new(0, 5, 2), 130, 131),
];
pub const TURIN: &[M2Slot] = &[
    M2Slot::new("m2-1", Bdf::new(0x20, 3, 1), 128, 129),
    M2Slot::new("m2-2", Bdf::new(0x20, 3, 2), 130, 131),
];
pub const SIENA: &[M2Slot] = &[
    M2Slot::new("m2-1", Bdf::new(0x40, 3, 3), 88, 89),
    M2Slot::new("m2-2", Bdf::new(0x40, 3, 4), 90, 91),
];
/// The x4 ports with a fixed function, and the third link of MCIO5/MCIO6,
/// where the board in the lab has its drive. The PHY of these lanes counts down.
pub const S8047: &[M2Slot] = &[
    M2Slot::new("m2-1", Bdf::new(0xc0, 3, 1), 111, 108),
    M2Slot::new("m2-2", Bdf::new(0xc0, 3, 2), 107, 104),
    M2Slot::new("mcio56-3", Bdf::new(0x40, 1, 3), 23, 20),
];
pub const TURIN2D24TM3: &[M2Slot] = &[M2Slot::new("m2-1", Bdf::new(0x10, 3, 1), 128, 131)];
const TURIN2D24TM3_HIGH_ECAM: &[M2Slot] = &[M2Slot::new("m2-1", Bdf::new(0x20, 3, 1), 128, 131)];

/// Options for building an SP5/SP6 server board.
#[derive(Debug, Clone)]
pub struct Sp5BoardOptions {
    pub dram: Dram,
    pub soc: AmdSoc,
    pub sockets: SocketCount,
    pub cores: CoreCount,
    pub slot: Option<PspBootSlot>,
    pub spi_lock: bool,
    pub spi_protected_ranges: Vec<(String, std::ops::Range<u32>)>,
    pub mmconf_base: Option<u64>,
}

struct Sp5BoardSpec {
    name: &'static str,
    m2: &'static [M2Slot],
    bmc_id: BmcIdentity,
    kcs_channels: &'static [(u16, u16)],
}

fn build_sp5_chipset(
    spec: Sp5BoardSpec,
    flash: NorFlash,
    recycled: Option<Ram>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    opts: Sp5BoardOptions,
    live_kcs: Option<Vec<(u16, u16, KcsHostSide)>>,
) -> Result<Phoenix, Box<dyn Error>> {
    let board_name = spec.name;
    let image = flash.snapshot(0, flash.len());
    let boot = psp_boot::load_psp_boot_image_with_options(
        &image,
        PspBootOptions {
            preferred_slot: opts.slot,
            efs_gen_word: opts.soc.efs_gen_word(),
            ..PspBootOptions::default()
        },
    )?
    .with_dram(opts.dram)?;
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

    let mut soc = Phoenix::on_flash(
        flash,
        recycled,
        boot,
        clock,
        console_writer(),
        PhoenixConfig {
            phoenix_map: Default::default(),
            m2: spec.m2,
            cores: opts.cores,
            sockets: opts.sockets,
            soc: opts.soc,
            spi_lock: opts.spi_lock,
            spi_protected_ranges: opts.spi_protected_ranges,
            mmconf_base: opts.mmconf_base,
        },
    );
    soc.extra_events.borrow_mut().push(boot_summary);

    // AST2600 Super I/O at 0x2e/0x2f (COM1/COM2/KCS decode) + BMC SOL UARTs at 0x3f8 & 0x2f8.
    soc.io
        .map(0x2e, 2, "ast2600_sio", Ast2600SuperIo::default())?;
    let com1_irq = soc.serial_irq_line(SerialIrq::Irq4);
    let com2_irq = soc.serial_irq_line(SerialIrq::Irq3);
    soc.io.map(
        0x3f8,
        8,
        "bmc_com1",
        femu_pc::uart::Uart::new(console_writer()).with_interrupt(com1_irq),
    )?;
    soc.io.map(
        0x2f8,
        8,
        "bmc_com2",
        femu_pc::uart::Uart::new(console_writer()).with_interrupt(com2_irq),
    )?;

    if let Some(channels) = live_kcs {
        for (port, spacing, kcs) in channels {
            let len = u64::from(spacing) + 1;
            soc.io.map(u64::from(port), len, "ast2600_kcs", kcs)?;
        }
    } else {
        for &(port, spacing) in spec.kcs_channels {
            let len = u64::from(spacing) + 1;
            let kcs = Ast2600Kcs::new(
                port,
                spacing,
                spec.bmc_id.clone(),
                Rc::clone(&soc.extra_events),
            );
            soc.io.map(u64::from(port), len, "ast2600_kcs", kcs)?;
        }
    }

    Ok(soc)
}

/// Tyan S8040GM2NE: SP6 EPYC 8004 (Siena) + AST2600 BMC (KCS2 at `0xca8` spacing 4, KCS3 at `0xca2` spacing 1).
pub fn tyan_s8040(
    flash: NorFlash,
    recycled: Option<Ram>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    opts: Sp5BoardOptions,
    live_kcs: Option<Vec<(u16, u16, KcsHostSide)>>,
) -> Result<Phoenix, Box<dyn Error>> {
    let mut soc = build_sp5_chipset(
        Sp5BoardSpec {
            name: "s8040",
            m2: SIENA,
            bmc_id: BmcIdentity {
                manufacturer: "TYAN".into(),
                product: "S8040GM2NE".into(),
                part_number: "S8040GM2NE".into(),
                serial: "FEMU-S8040-0001".into(),
                device_rev: 0x81,
                fw_rev: [0x02, 0x01],
                manufacturer_id: [0x7e, 0x00, 0x00],
                product_id: [0x00, 0x26],
                msi_sku: None,
                oem_netfn_2e: None,
                guid: [
                    0x53, 0x38, 0x30, 0x34, 0x30, 0x00, 0x40, 0x00, 0x80, 0x00, 0xfe, 0xed, 0xfa,
                    0xce, 0x80, 0x40,
                ],
            },
            kcs_channels: &[(0x0ca8, 4), (0x0ca2, 1)],
        },
        flash,
        recycled,
        clock,
        console_writer,
        opts,
        live_kcs,
    )?;
    attach_siena_x1_devices(&mut soc, 0x40);
    Ok(soc)
}

/// The three x1 devices of the Tyan Siena boards: the I210s on lanes 132 and
/// 133 and the BMC's display on 134. `mac` tells the boards' MAC addresses apart.
fn attach_siena_x1_devices(soc: &mut Phoenix, mac: u8) {
    soc.attach_pcie_endpoint(
        Bdf::new(0xc0, 0x05, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    let i210 = |port| {
        let cfg = IntelGbEConfig::new(MacFamily::DiscreteI210)
            .with_mac([0x00, 0x16, 0x3e, 0x80, mac, port]);
        IntelGbE::new(cfg, Box::new(LoopbackWire::new()))
    };
    soc.attach_nic(Box::new(i210(1).with_irq_line(soc.nic_irq_line())));
    soc.attach_pcie_endpoint(Bdf::new(0xc0, 0x05, 2), None, Box::new(i210(2)));
    soc.wire_mpio_x1(132, 1, soc.nic_bridge());
    soc.wire_mpio_x1(133, 1, Bdf::new(0xc0, 5, 2));
    soc.wire_mpio_x1(134, 2, Bdf::new(0xc0, 5, 3));
}

/// Tyan S8047GM4NRE-2V: SP6 EPYC 8004 (Siena) + AST2600 BMC, with the S8040's
/// BMC channels and x1 devices, and a BCM57502 on package lanes 104 to 111,
/// which are 103 down to 96 of the PHY. Lanes and root ports are those of a
/// board running its vendor BIOS V0.07, as are the BMC's firmware revision and
/// manufacturer. The rest of the BMC's identity is made up.
pub fn tyan_s8047(
    flash: NorFlash,
    recycled: Option<Ram>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    opts: Sp5BoardOptions,
    live_kcs: Option<Vec<(u16, u16, KcsHostSide)>>,
) -> Result<Phoenix, Box<dyn Error>> {
    let mut soc = build_sp5_chipset(
        Sp5BoardSpec {
            name: "s8047",
            m2: S8047,
            bmc_id: BmcIdentity {
                manufacturer: "TYAN".into(),
                product: "S8047GM4NRE-2V".into(),
                part_number: "S8047GM4NRE-2V".into(),
                serial: "FEMU-S8047-0001".into(),
                device_rev: 0x81,
                fw_rev: [59, 0x99],
                manufacturer_id: [0xc5, 0x2a, 0x00],
                product_id: [0x00, 0x26],
                msi_sku: None,
                oem_netfn_2e: None,
                guid: [
                    0x53, 0x38, 0x30, 0x34, 0x37, 0x00, 0x40, 0x00, 0x80, 0x00, 0xfe, 0xed, 0xfa,
                    0xce, 0x80, 0x47,
                ],
            },
            kcs_channels: &[(0x0ca8, 4), (0x0ca2, 1)],
        },
        flash,
        recycled,
        clock,
        console_writer,
        opts,
        live_kcs,
    )?;
    attach_siena_x1_devices(&mut soc, 0x47);
    let bcm57502 = Bdf::new(0xc0, 0x03, 3);
    soc.attach_pcie_functions(bcm57502, None, Bcm57502::ports());
    soc.wire_mpio(OnboardLink {
        lane: 96,
        width: 8,
        reversed: true,
        speed: 4,
        root: bcm57502,
    });
    Ok(soc)
}

/// MSI S4056 (MS-S378): SP5 EPYC 9004 (Genoa) or EPYC 9005 (Turin) + AST2600 BMC (KCS3 at `0xca2` spacing 1).
pub fn msi_s4056(
    flash: NorFlash,
    recycled: Option<Ram>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    opts: Sp5BoardOptions,
    live_kcs: Option<Vec<(u16, u16, KcsHostSide)>>,
) -> Result<Phoenix, Box<dyn Error>> {
    let (name, m2) = match opts.soc {
        AmdSoc::Genoa => ("s4056-genoa", GENOA),
        AmdSoc::Turin => {
            if opts.sockets == SocketCount::Two
                && opts.mmconf_base.is_some_and(|b| b < (1u64 << 32))
            {
                return Err(
                    "s4056-turin does not support low 32-bit --mmconf-base with 2 sockets (M.2 bus 0x20 collides with RB2 under 16-bus spacing)"
                        .into(),
                );
            }
            ("s4056-turin", TURIN)
        }
        _ => return Err("client CPU on a server board".into()),
    };
    let mut soc = build_sp5_chipset(
        Sp5BoardSpec {
            name,
            m2,
            bmc_id: BmcIdentity {
                manufacturer: "MSI".into(),
                product: "MS-S378".into(),
                part_number: "S4056X171RAU12".into(),
                serial: "FEMU-S4056-0001".into(),
                device_rev: 0x81,
                fw_rev: [0x02, 0x01],
                manufacturer_id: [0x7e, 0x00, 0x00],
                product_id: [0x00, 0x26],
                msi_sku: Some("S4056X171RAU12".into()),
                oem_netfn_2e: None,
                guid: [
                    0x53, 0x34, 0x30, 0x35, 0x36, 0x00, 0x40, 0x00, 0x80, 0x00, 0xfe, 0xed, 0xfa,
                    0xce, 0x40, 0x56,
                ],
            },
            kcs_channels: &[(0x0ca2, 1)],
        },
        flash,
        recycled,
        clock,
        console_writer,
        opts,
        live_kcs,
    )?;
    soc.attach_pcie_endpoint(
        Bdf::new(0x00, 0x02, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    Ok(soc)
}

/// ASRock Rack TURIN2D24TM3-2L+ (1U12E-TURIN2): dual-socket SP5 EPYC 9005 (Turin) + AST2600 BMC.
pub fn asrock_turin2d24tm3(
    flash: NorFlash,
    recycled: Option<Ram>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    mut opts: Sp5BoardOptions,
    live_kcs: Option<Vec<(u16, u16, KcsHostSide)>>,
) -> Result<Phoenix, Box<dyn Error>> {
    let mmconf_base = opts.mmconf_base.unwrap_or(0xe000_0000);
    opts.mmconf_base = Some(mmconf_base);
    let single_seg = mmconf_base < (1u64 << 32) && opts.sockets == SocketCount::Two;
    let rb1_bus = if single_seg { 0x10 } else { 0x20 };
    let m2 = if single_seg {
        TURIN2D24TM3
    } else {
        TURIN2D24TM3_HIGH_ECAM
    };
    let mut soc = build_sp5_chipset(
        Sp5BoardSpec {
            name: "turin2d24tm3",
            m2,
            bmc_id: BmcIdentity {
                manufacturer: "ASRock Rack".into(),
                product: "TURIN2D24TM3-2L+".into(),
                part_number: "TURIN2D24TM3-2L+".into(),
                serial: "FEMU-TURIN2D24-0001".into(),
                device_rev: 0x81,
                fw_rev: [0x01, 0x00],
                manufacturer_id: [0x7e, 0x00, 0x00],
                product_id: [0x00, 0x26],
                msi_sku: None,
                oem_netfn_2e: None,
                guid: [
                    0x54, 0x32, 0x44, 0x32, 0x34, 0x00, 0x40, 0x00, 0x80, 0x00, 0x9c, 0x6b, 0x00,
                    0x79, 0x87, 0xd3,
                ],
            },
            kcs_channels: &[(0x0ca2, 1)],
        },
        flash,
        recycled,
        clock,
        console_writer,
        opts,
        live_kcs,
    )?;
    soc.set_nic_bridge(Bdf::new(0, 0x01, 1));
    soc.attach_pcie_endpoint(
        Bdf::new(rb1_bus, 0x03, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    Ok(soc)
}
