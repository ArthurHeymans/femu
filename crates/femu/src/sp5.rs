//! AMD SP5 / SP6 server boards:
//! - Tyan S8040 (SP6, EPYC 8004 Siena + AST2600 BMC)
//! - MSI S4056 / MS-S378 (SP5, paired 32 MiB Genoa + Turin + AST2600 BMC)
//! - ASRock Rack TURIN2D24TM3-2L+ (dual-socket SP5 EPYC 9005 Turin + AST2600 BMC)

use std::error::Error;
use std::io::Write;
use std::rc::Rc;

use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::fch::SerialIrq;
use femu_amd::phoenix::{Phoenix, PhoenixConfig, pcie::M2Slot};
use femu_amd::psp_boot::{self, PspBootOptions, PspBootSlot};
use femu_amd::smn::AmdSoc;
use femu_aspeed::host::{Ast2600Kcs, Ast2600SuperIo, AstVga, BmcIdentity};
use femu_bus::Clock;
use femu_net::{IntelGbE, IntelGbEConfig, LoopbackWire, MacFamily};
use femu_pc::Trace;
use femu_pci::Bdf;

use crate::cli::Options;
use crate::phoenix;
use crate::setup::SpdEntry;

// Both S4056 processors wire M.2 to 128..131, but the root complex
// assignments differ. The S8040 routes M.2 to IOS 3.
pub const GENOA: &[M2Slot] = &[
    M2Slot::new("m2-1", Bdf::new(0, 5, 1), 128, 129),
    M2Slot::new("m2-2", Bdf::new(0, 5, 2), 130, 131),
];
pub const TURIN: &[M2Slot] = &[
    M2Slot::new("m2-1", Bdf::new(0x20, 3, 1), 128, 129),
    M2Slot::new("m2-2", Bdf::new(0x20, 3, 2), 130, 131),
];
pub const SIENA: &[M2Slot] = &[
    M2Slot::new("m2-1", Bdf::new(0xc0, 3, 3), 88, 89),
    M2Slot::new("m2-2", Bdf::new(0xc0, 3, 4), 90, 91),
];
// ASRock Rack TURIN2D24TM3-2L+ routes lanes 128..131 (x4) on Socket 0 RB 1 bonus wrapper.
// With the vendor APCB's single-segment ECAM (0xe000_0000, 16 buses/RB), RB 1 is bus 0x10.
pub const TURIN2D24TM3: &[M2Slot] = &[M2Slot::new("m2-1", Bdf::new(0x10, 3, 1), 128, 131)];
// High 2-segment ECAM override (0x3ffb_0000_0000, 32 buses/RB): RB 1 is bus 0x20.
const TURIN2D24TM3_HIGH_ECAM: &[M2Slot] = &[M2Slot::new("m2-1", Bdf::new(0x20, 3, 1), 128, 131)];

/// Options for building an SP5/SP6 server board.
#[derive(Debug, Clone)]
pub struct Sp5BoardOptions {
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
    flash: Vec<u8>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    opts: Sp5BoardOptions,
) -> Result<Phoenix, Box<dyn Error>> {
    let board_name = spec.name;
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
    // COM1 and COM2 interrupt on serial IRQ 4 and 3 over eSPI.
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

    // AST2600 IPMI KCS channels.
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

    Ok(soc)
}

/// Tyan S8040GM2NE: SP6 EPYC 8004 (Siena) + AST2600 BMC (KCS2 at `0xca8` spacing 4, KCS3 at `0xca2` spacing 1).
pub fn tyan_s8040(
    flash: Vec<u8>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    opts: Sp5BoardOptions,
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
        clock,
        console_writer,
        opts,
    )?;
    // Onboard ASPEED AST1150 -> AST2600 VGA on IOS0 (40:05.3).
    soc.attach_pcie_endpoint(
        Bdf::new(0x40, 0x05, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    // Onboard I210 LAN1 (lane 132, 40:05.1, the Siena NIC slot that --nic
    // and --pxe replace) and LAN2 (lane 133, 40:05.2).
    let i210 = |mac| {
        let cfg = IntelGbEConfig::new(MacFamily::DiscreteI210).with_mac(mac);
        Box::new(IntelGbE::new(cfg, Box::new(LoopbackWire::new())))
    };
    soc.attach_nic(i210([0x00, 0x16, 0x3e, 0x80, 0x40, 0x01]));
    soc.attach_pcie_endpoint(
        Bdf::new(0x40, 0x05, 2),
        None,
        i210([0x00, 0x16, 0x3e, 0x80, 0x40, 0x02]),
    );
    soc.wire_mpio_x1(132, soc.nic_bridge());
    soc.wire_mpio_x1(133, Bdf::new(0x40, 5, 2));
    soc.wire_mpio_x1(134, Bdf::new(0x40, 5, 3));
    Ok(soc)
}

/// MSI S4056 (MS-S378): SP5 EPYC 9004 (Genoa) or EPYC 9005 (Turin) + AST2600 BMC (KCS3 at `0xca2` spacing 1).
pub fn msi_s4056(
    flash: Vec<u8>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    opts: Sp5BoardOptions,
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
        clock,
        console_writer,
        opts,
    )?;
    // Onboard ASPEED AST1150 -> AST2600 VGA on primary RB0 (00:02.3, VGA/ISA decode).
    soc.attach_pcie_endpoint(
        Bdf::new(0x00, 0x02, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    Ok(soc)
}
/// ASRock Rack TURIN2D24TM3-2L+ (1U12E-TURIN2): dual-socket SP5 EPYC 9005 (Turin) +
/// AST2600 BMC over eSPI (KCS3 at `0xca2` spacing 1, BMC link on Socket 0 RB1/IOS 5 lane 134).
pub fn asrock_turin2d24tm3(
    flash: Vec<u8>,
    clock: Clock,
    console_writer: &dyn Fn() -> Box<dyn Write>,
    mut opts: Sp5BoardOptions,
) -> Result<Phoenix, Box<dyn Error>> {
    // Match the board's vendor APCB (DfPciMmioBaseLo = 0xe000_0000, 256-bus single segment).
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
                // Placeholder until read from real BMC FRU/Device ID.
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
        clock,
        console_writer,
        opts,
    )?;
    // Route optional --nic / --pxe behind Socket 0 RB0 port 00:01.1 (lanes 4..7).
    soc.set_nic_bridge(Bdf::new(0, 0x01, 1));
    // Onboard ASPEED AST1150 -> AST2600 VGA on Socket 0 RB1 bonus wrapper (03.3, lane 134).
    soc.attach_pcie_endpoint(
        Bdf::new(rb1_bus, 0x03, 3),
        Some(AstVga::ast1150_bridge()),
        Box::new(AstVga::ast2600()),
    );
    Ok(soc)
}

type Board = fn(
    Vec<u8>,
    Clock,
    &dyn Fn() -> Box<dyn Write>,
    Sp5BoardOptions,
) -> Result<Phoenix, Box<dyn Error>>;

/// Runs [`tyan_s8040`], [`msi_s4056`], or [`asrock_turin2d24tm3`] with `soc` in every socket.
pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    spds: &[SpdEntry],
    soc: AmdSoc,
    board: Board,
) -> Result<(), Box<dyn Error>> {
    phoenix::run(options, flash, trace, spds, soc, |flash, clock, cores| {
        board(
            flash,
            clock,
            &|| options.console.writer(),
            Sp5BoardOptions {
                soc,
                sockets: options.sockets,
                cores,
                slot: options.boot_slot,
                spi_lock: options.spi_lock,
                spi_protected_ranges: options.spi_protect.clone(),
                mmconf_base: options.mmconf_base,
            },
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn s4056_turin_rejects_low_ecam_with_two_sockets() {
        let err = msi_s4056(
            Vec::new(),
            Clock::new(),
            &|| Box::new(std::io::sink()),
            Sp5BoardOptions {
                soc: AmdSoc::Turin,
                sockets: SocketCount::Two,
                cores: CoreCount::new(1).unwrap(),
                slot: None,
                spi_lock: false,
                spi_protected_ranges: Vec::new(),
                mmconf_base: Some(0xe000_0000),
            },
        );
        let msg = err.err().expect("expected low-ECAM 2P error").to_string();
        assert!(
            msg.contains("does not support low 32-bit"),
            "unexpected error: {msg}"
        );
    }

    #[test]
    fn cli_defaults_turin2d24tm3_to_two_sockets() {
        let action = crate::cli::parse(
            ["--machine", "turin2d24tm3", "dummy.rom"]
                .into_iter()
                .map(String::from),
        )
        .unwrap();
        let crate::cli::CliAction::Run(opts) = action else {
            panic!("expected CliAction::Run");
        };
        assert_eq!(opts.sockets, SocketCount::Two);
    }
}
