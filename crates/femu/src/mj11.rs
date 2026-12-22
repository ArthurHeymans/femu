//! Gigabyte MJ11-EC0 / MJ11-EC1: AMD EPYC Embedded 3151 (Zeppelin SP4r2) + AST2500 BMC + Intel GbE.

use std::error::Error;
use std::fs::File;
use std::io::{self, Write};
use std::ops::Range;
use std::path::Path;

use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::psp_boot::{self, PspBootSlot};
use femu_amd::zeppelin::{self, Zeppelin, ZeppelinConfig};
use femu_aspeed::host::Ast2500SuperIo;
use femu_bus::Clock;
use femu_net::{IntelGbE, IntelGbEConfig, LinkMode, MacFamily};
use femu_pc::{CpuModel, Machine, Trace};
use femu_spi::amd::AmdSpi100Config;

use crate::cli::Options;
use crate::setup::{self, PxePayload};
use crate::summary::{print_nvme, print_spi100, print_violations};
use crate::{ast2500, dual, runner};

pub struct Mj11Options {
    pub cores: CoreCount,
    pub sockets: SocketCount,
    pub slot: Option<PspBootSlot>,
    pub spi_locked: bool,
    pub spi_protected_ranges: Vec<(String, Range<u32>)>,
    pub nic: Option<(MacFamily, Option<u16>)>,
    pub nic_link: LinkMode,
    pub pxe_payload: Option<PxePayload>,
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    opts: &Mj11Options,
) -> Result<Zeppelin, Box<dyn Error>> {
    let boot = psp_boot::load_psp_boot_image_with_slot(&flash, opts.slot)?;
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

    let mut zp = Zeppelin::with_config(
        flash,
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
    zp.io
        .map(0x2e, 2, "ast2500_sio", Ast2500SuperIo::default())?;

    // Attach onboard Intel GbE NIC behind 00:01.4 (with PxeWire if --pxe was given).
    let (family, dev_id) = opts.nic.unwrap_or((MacFamily::Discrete82574L, None));
    let mut cfg = IntelGbEConfig::new(family)
        .with_mac([0x00, 0x16, 0x3e, 0x4d, 0x4a, 0x11])
        .with_link(opts.nic_link);
    if let Some(id) = dev_id {
        cfg = cfg.with_device_id(id);
    }
    let wire = setup::wire(opts.pxe_payload.as_ref());
    zp.attach_nic1(IntelGbE::new(cfg, wire));
    Ok(zp)
}

pub fn run(options: &Options, flash: Vec<u8>, trace: Trace) -> Result<(), Box<dyn Error>> {
    let pxe_payload = setup::read_pxe(options, "bootx64.efi")?;
    let cores = CoreCount::new(options.cores).expect("validated by cli");
    let cpu = || {
        if options.sockets == SocketCount::Two {
            zeppelin::naples_with_sockets(options.sockets, cores)
        } else {
            zeppelin::epyc_3151_with_cores(cores)
        }
    };
    let opts = Mj11Options {
        cores,
        sockets: options.sockets,
        slot: options.boot_slot,
        spi_locked: options.spi_lock,
        spi_protected_ranges: options.spi_protect.clone(),
        nic: setup::intel_nic(options),
        nic_link: options.nic_link,
        pxe_payload,
    };
    if let Some(bmc_path) = &options.bmc.flash {
        return run_with_bmc(options, flash, trace, bmc_path, &opts, cpu());
    }
    runner::rebooting(
        options,
        flash,
        trace,
        |current_flash, clock| {
            let chipset = chipset(
                current_flash,
                clock.clone(),
                options.console.writer(),
                &opts,
            )?;
            attach_usb(&chipset, options)?;
            Ok((chipset, cpu()))
        },
        |machine| {
            let cs = &mut machine.system.chipset;
            print_spi100("", &cs.spi, false);
            print_violations("spi100 violation", cs.spi.take_violations());
            print_violations("xhci violation", cs.xhci.take_violations());
            if let Some(nic) = &mut cs.nic1 {
                eprintln!(
                    "nic1: {} tx, {} rx, {} resets",
                    nic.tx_frames(),
                    nic.rx_frames(),
                    nic.resets(),
                );
                print_violations("nic1 violation", nic.take_violations());
            }
            if let Some(nvme) = &cs.nvme {
                print_nvme(
                    "",
                    nvme.reads,
                    nvme.writes,
                    nvme.dma_violations().len(),
                    None,
                );
            }
            print_violations("gpio violation", cs.gpio.take_violations());
        },
    )
}

fn attach_usb(chipset: &Zeppelin, options: &Options) -> Result<(), Box<dyn Error>> {
    let disk = setup::read_usb_disk(options)?;
    setup::attach_usb_devices(&chipset.xhci.bus, disk.as_deref(), !options.keys.is_empty())
}

/// Runs the host in lockstep with its AST2500 BMC.
fn run_with_bmc(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    bmc_path: &Path,
    opts: &Mj11Options,
    cpu: CpuModel,
) -> Result<(), Box<dyn Error>> {
    let bmc_flash = std::fs::read(bmc_path).map_err(|e| format!("{}: {e}", bmc_path.display()))?;
    let clock = Clock::new();
    let mut host_chipset = chipset(flash, clock.clone(), options.console.writer(), opts)?;
    let shared_host_flash = host_chipset.flash.clone();
    let bmc_out: Box<dyn std::io::Write> = match &options.bmc.console {
        Some(p) => Box::new(File::create(p).map_err(|e| format!("{}: {e}", p.display()))?),
        None => Box::new(io::stderr()),
    };
    let bmc_ready_flag = options
        .bmc
        .wait_serial
        .as_ref()
        .map(|_| std::rc::Rc::new(std::cell::Cell::new(false)));
    let bmc_writer: Box<dyn std::io::Write> = match (&options.bmc.wait_serial, &bmc_ready_flag) {
        (Some(needle), Some(flag)) if !needle.is_empty() => {
            let ready = flag.clone();
            runner::on_serial(bmc_out, [((), needle.clone())], move |()| {
                ready.set(true);
            })
        }
        _ => bmc_out,
    };
    let mut bmc_soc = femu_aspeed::Ast2500::mj11(
        bmc_flash,
        Some(shared_host_flash),
        clock.clone(),
        bmc_writer,
        None,
        None,
    );
    ast2500::attach_devices(&mut bmc_soc, options, clock.clone())?;
    let kcs = femu_core::KcsChannel::new(bmc_soc.lpc_irq_line());
    bmc_soc.lpc.attach_kcs3(kcs.bmc_side());
    host_chipset.attach_live_kcs(kcs.host_side());
    attach_usb(&host_chipset, options)?;
    if options.bmc.headstart > 0 || bmc_ready_flag.is_some() {
        host_chipset.gpio.set_line(149, false);
    }
    let reset_base = host_chipset.boot.reset_cs_base;
    let mut host_machine = Machine::new(host_chipset, cpu, clock.clone(), trace);
    host_machine.set_reset_cs_base(reset_base);
    let mut bmc_machine = femu_arm::Machine::new(bmc_soc, clock, Trace::discard());
    if let Some(path) = &options.bmc.load {
        femu_aspeed::snapshot::load(&mut bmc_machine, path)?;
        eprintln!(
            "[dual] loaded BMC snapshot {} (at {} BMC instrs)",
            path.display(),
            bmc_machine.instructions,
        );
    }
    let mut dual = dual::DualMachine::new(
        host_machine,
        bmc_machine,
        options.bmc.headstart,
        bmc_ready_flag,
    );
    let outcome = runner::execute(&mut dual, options, options.max_instructions, |d| {
        d.host.system.chipset.reset_pending()
    })?;
    if let Some(path) = &options.bmc.save {
        femu_aspeed::snapshot::save(&dual.bmc, path)?;
        eprintln!("[dual] saved BMC snapshot to {}", path.display());
    }
    outcome.check(options, &dual.host.system.trace)
}
