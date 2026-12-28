//! GIGABYTE MD25-CG0 (1P AMD Venice SP7, 2 IODs, AST2700 BMC over eSPI0) board definition.

use std::error::Error;
use std::io::Write;
use std::path::Path;

use femu_amd::dram::Dram;
use femu_amd::fabric::SocketCount;
use femu_amd::psp_boot::{
    IshFormat, PspBootOptions, PspBootSlot, load_psp_boot_image_with_options,
};
use femu_amd::venice::{Venice, VeniceConfig, venice_cpu_with_sockets};
use femu_bus::Clock;
use femu_net::LinkMode;
use femu_pc::Trace;

use crate::cli::Options;
use crate::runner;
use crate::setup::{self, PxePayload, SpdEntry};
use crate::summary::{print_cxl, print_nvme, print_violations};

/// Board-level options for GIGABYTE MD25-CG0.
pub struct Md25Cg0Options {
    pub dram: Dram,
    pub sockets: SocketCount,
    pub cores: usize,
    pub slot: Option<PspBootSlot>,
    pub spi_locked: bool,
    pub nic_link: LinkMode,
    pub pxe_payload: Option<PxePayload>,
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
    .and_then(|boot| boot.with_dram(opts.dram))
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

pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    spds: &[SpdEntry],
) -> Result<(), Box<dyn Error>> {
    let pxe_payload = setup::read_pxe(options, "boot.efi")?;
    let usb_disk = setup::read_usb_disk(options)?;
    let mailbox_log_path = options.mailbox_log.clone();
    runner::rebooting(
        options,
        flash,
        trace,
        |current_flash, clock| {
            let mut chipset = chipset(
                current_flash,
                clock.clone(),
                options.console.writer(),
                &Md25Cg0Options {
                    dram: options.dram,
                    sockets: options.sockets,
                    cores: options.cores,
                    slot: options.boot_slot,
                    spi_locked: options.spi_lock,
                    nic_link: options.nic_link,
                    pxe_payload: pxe_payload.clone(),
                    cxl: options.cxl,
                },
            )?;
            if let Some(kind) = options.tpm {
                chipset.attach_tpm(setup::amd_tpm(kind, clock));
            }
            setup::attach_spds(&mut chipset.smbus, spds);
            setup::attach_usb_devices(
                &chipset.xhci.bus,
                usb_disk.as_deref(),
                !options.keys.is_empty(),
            )?;
            Ok((
                chipset,
                venice_cpu_with_sockets(options.sockets, options.cores),
            ))
        },
        |machine| {
            let cs = &mut machine.system.chipset;
            let spi = cs.spi.stats();
            let mbox = cs.mailbox_log();
            let smu_n = mbox.iter().filter(|e| e.target == "SMU").count();
            let mpio_n = mbox.iter().filter(|e| e.target == "MPIO").count();
            let psp_n = mbox.iter().filter(|e| e.target.starts_with("PSP")).count();
            let (mm_en, mm_base, mm_len) = cs.mmconf();
            eprintln!(
                "venice: slot={:?} mmconf=({mm_en},{mm_base:#x}+{mm_len:#x}) spi(cmds={},rd={},wr={},e4k={},e64k={},illegal={},locked={}) mbox(smu={smu_n},mpio={mpio_n},psp={psp_n})",
                cs.boot.boot_slot,
                spi.commands,
                spi.reads,
                spi.programs,
                spi.erases_4k,
                spi.erases_64k,
                spi.illegal_accesses,
                cs.spi.is_write_protected(),
            );
            print_violations("venice spi100 violation", cs.spi.take_violations());
            if let Some(ref mut nic) = cs.nic {
                eprintln!(
                    "venice nic(82574L): tx_frames={} rx_frames={} resets={}",
                    nic.tx_frames(),
                    nic.rx_frames(),
                    nic.resets(),
                );
                print_violations("venice nic violation", nic.take_violations());
            }
            if let Some(ref nvme) = cs.nvme {
                print_nvme(
                    "venice ",
                    nvme.reads,
                    nvme.writes,
                    nvme.dma_violations().len(),
                    None,
                );
            }
            if let Some((offers, acks, tftp_s, tftp_c)) = cs.pxe_stats()
                && (offers | acks | tftp_s | tftp_c) != 0
            {
                eprintln!(
                    "venice pxe: dhcp_offers={offers} dhcp_acks={acks} tftp_started={tftp_s} tftp_completed={tftp_c}"
                );
            }
            if let Some(cxl) = cs.cxl_state() {
                print_cxl("venice ", cxl);
            }
            if let Some(ref path) = mailbox_log_path
                && let Err(e) = write_mailbox_log(path, cs)
            {
                eprintln!("venice mailbox log error: {e}");
            }
            print_violations("venice iommu violation", cs.fabric.take_iommu_violations());
            print_violations("venice gpio violation", cs.fch_gpio.take_violations());
            print_violations("venice xhci violation", cs.xhci.take_violations());
        },
    )
}

fn write_mailbox_log(path: &Path, cs: &Venice) -> Result<(), String> {
    use std::fmt::Write as _;
    let mut out = String::new();
    for line in cs.boot_log() {
        let _ = writeln!(out, "[boot] {line}");
    }
    let mbox = cs.mailbox_log();
    for e in &mbox {
        let _ = writeln!(
            out,
            "[mbox] iod{} {:<6} op={:#05x} ({}) in=[{:#x},{:#x},{:#x},{:#x},{:#x},{:#x}] => resp={:#x} out0={:#x}",
            e.iod,
            e.target,
            e.opcode,
            e.name,
            e.args_in[0],
            e.args_in[1],
            e.args_in[2],
            e.args_in[3],
            e.args_in[4],
            e.args_in[5],
            e.response,
            e.args_out[0],
        );
    }
    if let Some(cxl) = cs.cxl_state() {
        for line in cxl.borrow().log() {
            let _ = writeln!(out, "[cxl] {line}");
        }
    }
    if let Some((offers, acks, tftp_s, tftp_c)) = cs.pxe_stats() {
        let _ = writeln!(
            out,
            "[pxe] dhcp_offers={offers} dhcp_acks={acks} tftp_started={tftp_s} tftp_completed={tftp_c}"
        );
    }
    std::fs::write(path, &out).map_err(|e| format!("{}: {e}", path.display()))?;
    eprintln!(
        "venice mailbox log: wrote {} entries to {}",
        mbox.len(),
        path.display()
    );
    Ok(())
}
