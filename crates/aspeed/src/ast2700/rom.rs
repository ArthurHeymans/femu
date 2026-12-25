//! What the mask ROMs do before the first firmware instruction.
//!
//! The ROMs are not in the flash image and are not executed. This does their
//! visible work: find the BootMCU firmware in flash, check it against the
//! digest it was signed with, copy it to SRAM and hand over the manifest.

use sha2::{Digest, Sha384};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, little_endian::U32};

use super::caliptra::{ImageMetadata, parse_manifest};
use super::scu::Revision;

/// The I/O die SRAM, where the BootMCU runs from.
pub const SRAM_BASE: u32 = 0x14b8_0000;
/// Where the A2 ROM leaves the image metadata of the manifest.
const METADATA: usize = 0x3_f400;

/// The A1 image has its firmware header here, after the Caliptra firmware.
const A1_HEADER: usize = 0x2_0000;

/// Header of the container that an A2 flash image starts with.
#[derive(FromBytes, Immutable, KnownLayout)]
#[repr(C)]
struct ContainerHeader {
    magic: [u8; 4],
    version: [u8; 2],
    images: zerocopy::little_endian::U16,
    header_crc: U32,
    payload_crc: U32,
}

#[derive(FromBytes, Immutable, KnownLayout)]
#[repr(C)]
struct ContainerEntry {
    id: U32,
    offset: U32,
    size: U32,
}

/// Images of the container that the ROM itself uses.
const ID_MANIFEST: u32 = 2;
const ID_MCU_FIRMWARE: u32 = 3;

/// The BootMCU firmware in the manifest.
const FW_MCU_FIRMWARE: u32 = 1;

/// Header of the BootMCU firmware on A1.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct FmcHeader {
    magic: [u8; 4],
    version: U32,
    key_indices: [U32; 2],
    signatures: [u8; 96 + 1620],
    reserved: [u8; 60],
    svn: U32,
    size: U32,
    digest: [u8; 48],
    prebuilts: [u8; 712],
}

/// What the ROMs leave for the rest of the machine.
pub struct HandOff {
    pub entry: u32,
    pub manifest: Vec<ImageMetadata>,
}

/// Loads the BootMCU firmware of `flash` into `sram`.
pub fn boot(revision: Revision, flash: &[u8], sram: &mut [u8]) -> Result<HandOff, String> {
    match revision {
        Revision::A1 => boot_a1(flash, sram),
        Revision::A2 => boot_a2(flash, sram),
    }
}

/// The revision that `flash` was built for: each ROM has its own layout.
pub fn revision_of(flash: &[u8]) -> Option<Revision> {
    if flash.starts_with(b"FLSH") {
        Some(Revision::A2)
    } else if flash.get(A1_HEADER..)?.starts_with(b"ASTH") {
        Some(Revision::A1)
    } else {
        None
    }
}

fn boot_a1(flash: &[u8], sram: &mut [u8]) -> Result<HandOff, String> {
    let image = flash.get(A1_HEADER..).unwrap_or_default();
    let (header, rest) =
        FmcHeader::ref_from_prefix(image).map_err(|_| "flash ends in the FMC header")?;
    if &header.magic != b"ASTH" {
        return Err("no FMC header at 0x20000: not an AST2700 A1 image".into());
    }
    let firmware = rest
        .get(..header.size.get() as usize)
        .ok_or("flash ends in the BootMCU firmware")?;
    if Sha384::digest(firmware)[..] != header.digest {
        return Err("the BootMCU firmware does not match the digest in its header".into());
    }
    let start = size_of::<FmcHeader>();
    store(sram, 0, header.as_bytes())?;
    store(sram, start, firmware)?;
    Ok(HandOff {
        entry: SRAM_BASE + start as u32,
        manifest: Vec::new(),
    })
}

fn boot_a2(flash: &[u8], sram: &mut [u8]) -> Result<HandOff, String> {
    let (header, rest) =
        ContainerHeader::ref_from_prefix(flash).map_err(|_| "flash ends in the container")?;
    if &header.magic != b"FLSH" {
        return Err("no flash container at 0: not an AST2700 A2 image".into());
    }
    let count = usize::from(header.images.get());
    let (entries, _) = <[ContainerEntry]>::ref_from_prefix_with_elems(rest, count)
        .map_err(|_| "flash ends in the container")?;
    let image = |id: u32| {
        let entry = entries.iter().find(|entry| entry.id == id)?;
        let start = entry.offset.get() as usize;
        flash.get(start..start.checked_add(entry.size.get() as usize)?)
    };

    let manifest = image(ID_MANIFEST)
        .and_then(parse_manifest)
        .ok_or("no authorization manifest in the flash container")?;
    let firmware = image(ID_MCU_FIRMWARE).ok_or("no BootMCU firmware in the flash container")?;
    let digest = Sha384::digest(firmware);
    let expected = manifest.iter().find(|image| image.fw_id == FW_MCU_FIRMWARE);
    if expected.is_none_or(|image| image.digest != digest[..]) {
        return Err("the manifest does not authorize the BootMCU firmware".into());
    }

    store(sram, 0, firmware)?;
    store(sram, METADATA, &(manifest.len() as u32).to_le_bytes())?;
    store(sram, METADATA + 4, manifest.as_bytes())?;
    Ok(HandOff {
        entry: SRAM_BASE,
        manifest,
    })
}

fn store(sram: &mut [u8], at: usize, bytes: &[u8]) -> Result<(), String> {
    sram.get_mut(at..at + bytes.len())
        .ok_or("the BootMCU firmware does not fit the SRAM")?
        .copy_from_slice(bytes);
    Ok(())
}
