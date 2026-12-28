//! Tyan S8030GM2NE CLI runner.

use std::error::Error;

use femu::s8030_board::{S8030Options, chipset};
use femu_amd::fabric::CoreCount;
use femu_amd::psp_boot::Sp3Gen;
use femu_amd::sp3::{self, Sp3};
use femu_pc::Trace;

use crate::cli::Options;
use crate::runner;
use crate::setup;
use crate::summary::{print_nvme, print_spi100, print_violations};

pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    generation: Sp3Gen,
) -> Result<(), Box<dyn Error>> {
    let cores = CoreCount::new(options.cores).expect("validated by cli");
    let pxe_payload = setup::read_pxe(options, "bootx64.efi")?;
    let opts = S8030Options {
        dram: options.dram,
        generation,
        sockets: options.sockets,
        cores,
        spi_locked: options.spi_lock,
        spi_protected_ranges: options.spi_protect.clone(),
        nic: setup::intel_nic(options),
        nic_link: options.nic_link,
    };
    let attach_nic = opts.nic.is_some() || pxe_payload.is_some();
    runner::rebooting(
        options,
        flash,
        trace,
        |current_flash, clock| {
            let wire = attach_nic.then(|| setup::wire(pxe_payload.as_ref()));
            let chipset = chipset(
                Sp3::flash_part(current_flash),
                None,
                clock.clone(),
                options.console.writer(),
                &opts,
                wire,
                None,
            )?;
            Ok((
                chipset,
                match generation {
                    Sp3Gen::Rome => sp3::epyc_7502p_with_sockets(options.sockets, cores),
                    Sp3Gen::Milan => sp3::epyc_7543p_with_sockets(options.sockets, cores),
                },
            ))
        },
        |machine| {
            let cs = &mut machine.system.chipset;
            print_spi100("", &cs.spi, true);
            print_violations("spi100 violation", cs.spi.take_violations());
            if let Some(nic) = &mut cs.nic {
                eprintln!(
                    "nic: {} tx, {} rx, {} resets",
                    nic.tx_frames(),
                    nic.rx_frames(),
                    nic.resets(),
                );
                print_violations("nic violation", nic.take_violations());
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
            print_violations("iommu violation", cs.fabric.take_iommu_violations());
            print_violations("gpio violation", cs.gpio.take_violations());
        },
    )
}
