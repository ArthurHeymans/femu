//! Runs the boards built on the Phoenix chipset model: K11, Framework 16 and
//! the SP5/SP6 servers.

use std::error::Error;

use femu_amd::fabric::CoreCount;
use femu_amd::phoenix::{Phoenix, cpu_model_for_sockets};
use femu_amd::smn::AmdSoc;
use femu_bus::Clock;
use femu_net::{IntelGbE, IntelGbEConfig, MacFamily};
use femu_pc::Trace;

use crate::cli::{NicSpec, Options};
use crate::runner;
use crate::setup::{self, SpdEntry};
use crate::summary::{print_cxl, print_nvme, print_spi100, print_violations};

/// `create` builds the board's chipset from the flash contents, once per boot.
pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    spds: &[SpdEntry],
    soc: AmdSoc,
    create: impl Fn(Vec<u8>, Clock, CoreCount) -> Result<Phoenix, Box<dyn Error>>,
) -> Result<(), Box<dyn Error>> {
    let cores = CoreCount::new(options.cores).expect("validated by cli");
    let pxe_payload = setup::read_pxe(options, "bootx64.efi")?;
    let usb_disk = setup::read_usb_disk(options)?;
    runner::rebooting(
        options,
        flash,
        trace,
        |current_flash, clock| {
            let mut chipset = create(current_flash, clock.clone(), cores)?;
            if options.nic.is_some() || pxe_payload.is_some() {
                let wire = setup::wire(pxe_payload.as_ref());
                let mac = [0x00, 0x16, 0x3E, 0x52, 0x54, 0x01];
                let nic_spec = options.nic.unwrap_or(NicSpec::IntelGbE {
                    family: MacFamily::Discrete82574L,
                    device_id: None,
                });
                let endpoint: Box<dyn femu_pci::PciEndpoint> = match nic_spec {
                    NicSpec::IntelGbE { family, device_id } => {
                        let mut cfg = IntelGbEConfig::new(family)
                            .with_mac(mac)
                            .with_link(options.nic_link)
                            .with_interrupt_line(11);
                        if let Some(id) = device_id {
                            cfg = cfg.with_device_id(id);
                        }
                        Box::new(IntelGbE::new(cfg, wire).with_irq_line(chipset.nic_irq_line()))
                    }
                    NicSpec::I40e => Box::new(femu_i40e::I40e::new(0x1572, mac, wire)),
                };
                chipset.attach_nic(endpoint);
            }
            if options.cxl {
                chipset.attach_cxl(4 * 1024 * 1024 * 1024);
            }
            if let Some(kind) = options.tpm {
                chipset.attach_tpm(setup::amd_tpm(kind, clock));
            }
            setup::attach_spds(&mut chipset.smbus, spds);
            setup::attach_usb_devices(
                &chipset.xhci.bus,
                usb_disk.as_deref(),
                !options.keys.is_empty(),
            )?;
            let mut model = cpu_model_for_sockets(soc, options.sockets, cores);
            let spec = model
                .msrs
                .iter_mut()
                .find(|m| m.index == 0xc001_0058)
                .expect("AMD CPU model defines MSR_MMIO_CONF_BASE (0xc001_0058)");
            spec.reset = chipset.initial_mmconf_msr();
            Ok((chipset, model))
        },
        |machine| {
            let cs = &mut machine.system.chipset;
            let spi_stats = cs.spi.stats();
            if spi_stats.commands != 0 || cs.spi.is_write_protected() {
                print_spi100("", &cs.spi, true);
            }
            print_violations("spi100 violation", cs.spi.take_violations());
            let nic_bdf = cs.nic_bridge();
            if let Some(nic) = &mut cs.nic {
                print_violations("nic violation", nic.take_violations(nic_bdf));
            }
            print_violations("slot violation", cs.take_slot_violations());
            for (slot, nvme) in cs.drives() {
                print_nvme(
                    "",
                    nvme.reads,
                    nvme.writes,
                    nvme.dma_violations().len(),
                    Some(slot),
                );
            }
            print_violations("iommu violation", cs.take_iommu_violations());
            print_violations("gpio violation", cs.gpio.take_violations());
            for (bdf, violation) in cs.take_xhci_violations() {
                eprintln!(
                    "xhci violation {:02x}:{:02x}.{}: {violation}",
                    bdf.bus, bdf.device, bdf.function
                );
            }
            if let Some(cxl) = cs.cxl_state() {
                print_cxl("", cxl);
            }
        },
    )
}
