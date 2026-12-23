//! ACPI table layouts, read from guest RAM.

use zerocopy::little_endian::{U32, U64};
use zerocopy::{FromBytes, Immutable, KnownLayout, Unaligned};

/// The ACPI 1.0 part of the Root System Description Pointer.
#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct RsdpV1 {
    signature: [u8; 8],
    checksum: u8,
    oem_id: [u8; 6],
    revision: u8,
    rsdt: U32,
}

#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct RsdpV2 {
    v1: RsdpV1,
    length: U32,
    xsdt: U64,
    extended_checksum: u8,
    _reserved: [u8; 3],
}

#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
pub(crate) struct SdtHeader {
    pub signature: [u8; 4],
    length: U32,
    revision: u8,
    checksum: u8,
    oem_id: [u8; 6],
    oem_table_id: [u8; 8],
    oem_revision: U32,
    creator_id: U32,
    creator_revision: U32,
}

/// The start of the FADT, after its header.
#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct FadtV1 {
    firmware_ctrl: U32,
    dsdt: U32,
}

/// The FADT up to `X_DSDT`, after its header.
#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct FadtV2 {
    v1: FadtV1,
    _int_model_to_minor_version: [u8; 88],
    x_firmware_ctrl: U64,
    x_dsdt: U64,
}

/// A system description table whose length and checksum are valid.
#[derive(Clone, Copy)]
pub(crate) struct Sdt<'a> {
    pub header: &'a SdtHeader,
    pub body: &'a [u8],
}

fn sums_to_zero(bytes: &[u8]) -> bool {
    bytes.iter().fold(0u8, |sum, &byte| sum.wrapping_add(byte)) == 0
}

impl<'a> Sdt<'a> {
    pub fn read(ram: &'a [u8], addr: u64) -> Option<Self> {
        let ram = ram.get(usize::try_from(addr).ok()?..)?;
        let (header, _) = SdtHeader::ref_from_prefix(ram).ok()?;
        let table = ram.get(..header.length.get() as usize)?;
        let body = table.get(size_of::<SdtHeader>()..)?;
        sums_to_zero(table).then_some(Self { header, body })
    }

    /// The DSDT that this FADT points to.
    pub fn dsdt(&self, ram: &'a [u8]) -> Option<Self> {
        let (v1, _) = FadtV1::ref_from_prefix(self.body).ok()?;
        let x_dsdt = FadtV2::ref_from_prefix(self.body)
            .ok()
            .map(|(fadt, _)| fadt.x_dsdt.get())
            .filter(|&addr| addr != 0);
        Self::read(ram, x_dsdt.unwrap_or(v1.dsdt.get().into()))
    }
}

/// Finds the RSDP in legacy BIOS memory and returns the tables that its XSDT
/// or RSDT lists.
pub(crate) fn system_tables(ram: &[u8]) -> Option<Vec<Sdt<'_>>> {
    let bios = &ram[..ram.len().min(0x10_0000)];
    let (rsdp, extended) = (0xe_0000..bios.len()).step_by(16).find_map(|addr| {
        let (rsdp, _) = RsdpV1::ref_from_prefix(&bios[addr..]).ok()?;
        let valid = &rsdp.signature == b"RSD PTR " && checksum_ok::<RsdpV1>(&ram[addr..]);
        valid.then_some((rsdp, &ram[addr..]))
    })?;
    let xsdt = RsdpV2::ref_from_prefix(extended)
        .ok()
        .filter(|_| rsdp.revision >= 2 && checksum_ok::<RsdpV2>(extended))
        .and_then(|(rsdp, _)| Sdt::read(ram, rsdp.xsdt.get()));
    let addresses: Vec<u64> = match xsdt {
        Some(xsdt) => {
            let (entries, _) = xsdt.body.as_chunks::<8>();
            entries
                .iter()
                .map(|&entry| u64::from_le_bytes(entry))
                .collect()
        }
        None => {
            let rsdt = Sdt::read(ram, rsdp.rsdt.get().into());
            let (entries, _) = rsdt.map_or(&[][..], |rsdt| rsdt.body).as_chunks::<4>();
            entries
                .iter()
                .map(|&entry| u32::from_le_bytes(entry).into())
                .collect()
        }
    };
    Some(
        addresses
            .into_iter()
            .filter_map(|addr| Sdt::read(ram, addr))
            .collect(),
    )
}

/// Whether the `T` at the start of `bytes` sums to zero.
fn checksum_ok<T>(bytes: &[u8]) -> bool {
    bytes.get(..size_of::<T>()).is_some_and(sums_to_zero)
}
