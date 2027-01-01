//! Command-line inputs that several boards attach in the same way.

use std::error::Error;
use std::path::Path;

use femu_amd::fch::{AmdSmbus, AmdTpm};
use femu_bus::Clock;
use femu_net::{LoopbackWire, MacFamily, PxeConfig, PxeWire, WireBackend};
use femu_smbus::Eeprom;

use crate::cli::{NicSpec, Options, TpmKind};

/// The SMBus address and contents of an SPD EEPROM.
pub type SpdEntry = (u8, Vec<u8>);

/// The boot file name and contents served to a PXE client.
pub type PxePayload = (String, Vec<u8>);

/// Reads the `--pxe` file. `default_name` is served if its path has no file name.
pub fn read_pxe(
    options: &Options,
    default_name: &str,
) -> Result<Option<PxePayload>, Box<dyn Error>> {
    options
        .pxe
        .as_deref()
        .map(|path| read_pxe_file(path, default_name))
        .transpose()
}

fn read_pxe_file(path: &Path, default_name: &str) -> Result<(String, Vec<u8>), Box<dyn Error>> {
    let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let name = path
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| default_name.to_owned());
    Ok((name, data))
}

pub fn read_usb_disk(options: &Options) -> Result<Option<Vec<u8>>, String> {
    options
        .usb_disk
        .as_deref()
        .map(|p| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display())))
        .transpose()
}

/// A wire to the in-process PXE server, or a loopback without a payload.
pub fn wire(pxe: Option<&PxePayload>) -> Box<dyn WireBackend> {
    match pxe {
        Some((name, data)) => Box::new(PxeWire::new(PxeConfig::new(name.clone(), data.clone()))),
        None => Box::new(LoopbackWire::new()),
    }
}

/// The family and device ID of an Intel `--nic`.
pub fn intel_nic(options: &Options) -> Option<(MacFamily, Option<u16>)> {
    match options.nic {
        Some(NicSpec::IntelGbE { family, device_id }) => Some((family, device_id)),
        Some(NicSpec::I40e) | None => None,
    }
}

pub fn amd_tpm(kind: TpmKind, clock: Clock) -> AmdTpm {
    match kind {
        TpmKind::Crb => AmdTpm::crb(clock),
        TpmKind::Tis => AmdTpm::tis(clock),
        TpmKind::Ftpm => unreachable!("cli accepts it on AM4 only"),
    }
}

pub fn attach_spds(smbus: &mut AmdSmbus, spds: &[SpdEntry]) {
    for (addr, data) in spds {
        smbus.bus.attach(*addr, Eeprom::new(data.clone()));
    }
}

pub fn attach_usb_devices(
    bus: &femu_usb::SharedBus,
    usb_disk: Option<&[u8]>,
    attach_kbd: bool,
) -> Result<(), Box<dyn Error>> {
    let mut b = bus.borrow_mut();
    if let Some(data) = usb_disk {
        b.attach(
            &femu_usb::PortPath(vec![1]),
            Box::new(femu_usb::MassStorage::new(
                femu_usb::UsbSpeed::High,
                data.to_vec(),
            )),
        )
        .map_err(|e| format!("usb-disk attach: {e}"))?;
    }
    if attach_kbd {
        b.attach(
            &femu_usb::PortPath(vec![2]),
            Box::new(femu_usb::HidKeyboard::new(
                femu_usb::KeyboardProfile::default(),
            )),
        )
        .map_err(|e| format!("usb-kbd attach: {e}"))?;
    }
    Ok(())
}

/// Maps the `--disk` image read-only for a SATA disk, if one was given.
/// Only the sectors the guest reads are touched. What it writes is held in
/// memory and reaches a file only through `--save-disk`.
pub(crate) fn open_sata_disk(options: &Options) -> Result<Option<femu_ahci::Medium>, String> {
    options
        .disk
        .as_deref()
        .map(|path| femu_ahci::Medium::open(path).map_err(|e| format!("{}: {e}", path.display())))
        .transpose()
}
