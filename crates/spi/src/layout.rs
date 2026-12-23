//! Firmware flash layout builders: Intel IFD, coreboot FMAP, and AMD PSP A/B ISH.

use zerocopy::little_endian::{U16, U32, U64};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

use crate::flash::NorFlash;

/// Intel Flash Descriptor signature (`0x0FF0_A55A`).
pub const IFD_SIGNATURE: u32 = 0x0ff0_a55a;

/// Where an Intel Flash Descriptor keeps its sections, as byte offsets.
#[derive(Clone, Debug)]
pub struct DescriptorMap {
    /// `FLVALSIG`, followed by the map itself.
    signature: usize,
    /// Component section (`FLMAP0[7:0] << 4`).
    components: usize,
    /// Region section (`FLMAP0[23:16] << 4`).
    regions: usize,
    /// Master section (`FLMAP1[7:0] << 4`).
    masters: usize,
    /// PCH strap section (`FLMAP1[23:16] << 4`).
    straps: usize,
}

impl DescriptorMap {
    /// Reads the map if `flash` has the descriptor signature at `signature`.
    pub fn read(flash: &NorFlash, signature: usize) -> Option<Self> {
        if flash.read_u32(signature)? != IFD_SIGNATURE {
            return None;
        }
        let [components, _, regions, _] = flash.read_u32(signature + 4)?.to_le_bytes();
        let [masters, _, straps, _] = flash.read_u32(signature + 8)?.to_le_bytes();
        let section = |base: u8| usize::from(base) << 4;
        Some(Self {
            signature,
            components: section(components),
            regions: section(regions),
            masters: section(masters),
            straps: section(straps),
        })
    }

    /// `FLREGn`, which the controller loads into its `FREGn` register.
    pub fn region(&self, flash: &NorFlash, index: usize) -> Option<u32> {
        flash.read_u32(self.regions + index * 4)
    }

    /// The descriptor dword that `FDOC` selects for `FDOD`.
    pub fn observed(&self, flash: &NorFlash, fdoc: u32) -> Option<u32> {
        let section = match (fdoc >> 12) & 0x7 {
            0 => self.signature,
            1 => self.components,
            2 => self.regions,
            3 => self.masters,
            4 => self.straps,
            _ => return None,
        };
        flash.read_u32(section + ((fdoc >> 2) & 0x3ff) as usize * 4)
    }
}

/// The start of the descriptor that [`write_intel_ifd`] writes.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct IntelDescriptor {
    _reserved: [u8; 0x10],
    signature: U32,
    flmap0: U32,
    flmap1: U32,
    _flmap2_3: [u8; 0x14],
    /// Component section, at `FLMAP0.FCBA`.
    flcomp: U32,
    _component: [u8; 0xc],
    /// Region section, at `FLMAP0.FRBA`.
    flreg: [U32; 5],
}

/// Writes a valid Intel Flash Descriptor (IFD) at offset `0x10` in `flash`.
///
/// `bios_base` and `bios_limit` are byte offsets into the flash (`bios_limit` inclusive,
/// must be 4 KiB-aligned end minus 1, e.g. `flash_size - 1`).
pub fn write_intel_ifd(flash: &NorFlash, bios_base: u32, bios_limit: u32) {
    // PCH100+ density encoding (bits 3:0):
    // 0=512K, 1=1M, 2=2M, 3=4M, 4=8M, 5=16M, 6=32M, 7=64M.
    let density_code: u32 = match flash.len() {
        0..=0x8_0000 => 0,
        0x8_0001..=0x10_0000 => 1,
        0x10_0001..=0x20_0000 => 2,
        0x20_0001..=0x40_0000 => 3,
        0x40_0001..=0x80_0000 => 4,
        0x80_0001..=0x100_0000 => 5,
        0x100_0001..=0x200_0000 => 6,
        _ => 7,
    };
    let descriptor_region = 0;
    let bios_region = (bios_base >> 12) | ((bios_limit >> 12) << 16);
    let unused_region = 0x0000_7fff; // base > limit
    let descriptor = IntelDescriptor {
        _reserved: [0xff; 0x10],
        signature: IFD_SIGNATURE.into(),
        // FCBA=0x30 (3<<4), NC=0 (1 component), FRBA=0x40 (4<<4), NR=4
        flmap0: 0x0404_0003.into(),
        // FMBA=0x80 (8<<4), NM=3, FISBA=0x100 (0x10<<4)
        flmap1: 0x0010_0308.into(),
        _flmap2_3: [0xff; 0x14],
        flcomp: density_code.into(),
        _component: [0xff; 0xc],
        flreg: [
            descriptor_region,
            bios_region,
            unused_region,
            unused_region,
            unused_region,
        ]
        .map(U32::new),
    };
    let mut block = vec![0xff; 0x1000];
    block[..size_of::<IntelDescriptor>()].copy_from_slice(descriptor.as_bytes());
    flash.load_slice(0, &block);
}

/// One FMAP area descriptor.
#[derive(Debug, Clone)]
pub struct FmapAreaSpec<'a> {
    pub name: &'a str,
    pub offset: u32,
    pub size: u32,
    pub flags: u16,
}

#[derive(IntoBytes, Immutable, Unaligned)]
#[repr(C)]
struct FmapHeader {
    signature: [u8; 8],
    version: [u8; 2],
    base: U64,
    size: U32,
    name: [u8; 32],
    areas: U16,
}

#[derive(IntoBytes, Immutable, Unaligned)]
#[repr(C)]
struct FmapArea {
    offset: U32,
    size: U32,
    name: [u8; 32],
    flags: U16,
}

fn fmap_name(name: &str) -> [u8; 32] {
    let mut padded = [0; 32];
    padded
        .iter_mut()
        .zip(name.bytes())
        .for_each(|(to, from)| *to = from);
    padded
}

/// Writes a coreboot `__FMAP__` v1.1 table at `fmap_offset` in `flash`.
pub fn write_fmap(
    flash: &NorFlash,
    fmap_offset: usize,
    base: u64,
    flash_size: u32,
    areas: &[FmapAreaSpec<'_>],
) {
    let header = FmapHeader {
        signature: *b"__FMAP__",
        version: [1, 1],
        base: base.into(),
        size: flash_size.into(),
        name: fmap_name("BIOS"),
        areas: (areas.len() as u16).into(),
    };
    let areas: Vec<_> = areas
        .iter()
        .map(|area| FmapArea {
            offset: area.offset.into(),
            size: area.size.into(),
            name: fmap_name(area.name),
            flags: area.flags.into(),
        })
        .collect();
    flash.load_slice(fmap_offset, &[header.as_bytes(), areas.as_bytes()].concat());
}

/// Fletcher-32 over 16-bit little-endian words, matching `amdfwtool`.
///
/// The end-around carry reduces a non-zero sum congruent to `0 mod 65535` to
/// `0xffff` rather than `0x0000`.
pub fn fletcher32(data: &[u8]) -> u32 {
    // The most words that cannot overflow the sums between two folds.
    const WORDS: usize = 359;
    let fold = |sum: u32| (sum & 0xffff) + (sum >> 16);
    let (words, _) = data.as_chunks::<2>();
    let (low, high) = words
        .chunks(WORDS)
        .fold((0xffff, 0xffff), |(low, high), block| {
            let (low, high) = block.iter().fold((low, high), |(low, high), &word| {
                let low = low + u32::from(u16::from_le_bytes(word));
                (low, high + low)
            });
            (fold(low), fold(high))
        });
    (fold(high) << 16) | fold(low)
}

/// AMD PSP A/B Image Slot Header (ISH) layout parameters.
#[derive(Debug, Clone, Copy)]
pub struct AmdPspAbLayout {
    pub efs_offset: u32,
    pub psp_l1_offset: u32,
    pub ish_a_offset: u32,
    pub ish_b_offset: u32,
    pub slot_a_pl2_offset: u32,
    pub slot_b_pl2_offset: u32,
    pub slot_a_priority: u32,
    pub slot_b_priority: u32,
}

impl Default for AmdPspAbLayout {
    fn default() -> Self {
        Self {
            efs_offset: 0x2_0000,
            psp_l1_offset: 0x2_1000,
            ish_a_offset: 0x2_3000,
            ish_b_offset: 0x2_4000,
            slot_a_pl2_offset: 0x4_1000,
            slot_b_pl2_offset: 0x100_1000,
            slot_a_priority: u32::MAX,
            slot_b_priority: 1,
        }
    }
}

/// AMD Image Slot Header (ISH), which names the `$PL2` directory of an A/B slot.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
pub struct ImageSlotHeader {
    pub checksum: U32,
    /// The slot with the highest priority boots. Zero disables a slot.
    pub priority: U32,
    pub update_retry_count: U32,
    pub glitch_retry_count: u8,
    _reserved: [u8; 3],
    pub pl2_offset: U32,
    pub psp_id: U32,
    _slot_max_size: U32,
    _reserved1: U32,
}

impl ImageSlotHeader {
    pub fn new(priority: u32, pl2_offset: u32) -> Self {
        let mut header = Self {
            checksum: U32::ZERO,
            priority: priority.into(),
            update_retry_count: 2.into(),
            glitch_retry_count: 0,
            _reserved: [0xff; 3],
            pl2_offset: pl2_offset.into(),
            psp_id: 0xbc0e_1000.into(),
            _slot_max_size: u32::MAX.into(),
            _reserved1: u32::MAX.into(),
        };
        header.checksum = header.computed_checksum().into();
        header
    }

    /// The checksum over everything after the `checksum` field.
    pub fn computed_checksum(&self) -> u32 {
        fletcher32(&self.as_bytes()[size_of::<U32>()..])
    }
}

/// Embedded Firmware Structure, up to the PSP directory pointer.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct EmbeddedFirmware {
    signature: U32,
    _gec_to_xhci: [u8; 0x10],
    psp_directory: U32,
    _rest: [u8; 0x28],
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct PspDirectoryHeader {
    cookie: [u8; 4],
    checksum: U32,
    entries: U32,
    info: U32,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct PspDirectoryEntry {
    kind: u8,
    subprogram: u8,
    flags: U16,
    size: U32,
    address: U64,
}

impl PspDirectoryHeader {
    fn new(cookie: &[u8; 4], entries: u32) -> Self {
        Self {
            cookie: *cookie,
            checksum: U32::ZERO,
            entries: entries.into(),
            info: U32::ZERO,
        }
    }
}

/// Writes an AMD EFS + `$PSP` L1 directory + ISH A/B + `$PL2` headers into `flash`.
pub fn write_amd_psp_ab(flash: &NorFlash, layout: AmdPspAbLayout) {
    let efs = EmbeddedFirmware {
        signature: 0x55aa_55aa.into(),
        _gec_to_xhci: [0xff; 0x10],
        psp_directory: layout.psp_l1_offset.into(),
        _rest: [0xff; 0x28],
    };
    flash.load_slice(layout.efs_offset as usize, efs.as_bytes());

    let ish_entry = |kind, offset| {
        const FLASH_RELATIVE: u64 = 1 << 62;
        PspDirectoryEntry {
            kind,
            subprogram: 0,
            flags: U16::ZERO,
            size: U32::ZERO,
            address: (FLASH_RELATIVE | u64::from(offset)).into(),
        }
    };
    let entries = [
        ish_entry(0x48, layout.ish_a_offset),
        ish_entry(0x4a, layout.ish_b_offset),
    ];
    let l1 = PspDirectoryHeader::new(b"$PSP", entries.len() as u32);
    flash.load_slice(
        layout.psp_l1_offset as usize,
        &[l1.as_bytes(), entries.as_bytes()].concat(),
    );

    let slots = [
        (
            layout.ish_a_offset,
            layout.slot_a_priority,
            layout.slot_a_pl2_offset,
        ),
        (
            layout.ish_b_offset,
            layout.slot_b_priority,
            layout.slot_b_pl2_offset,
        ),
    ];
    let pl2 = PspDirectoryHeader::new(b"$PL2", 0);
    for (ish_offset, priority, pl2_offset) in slots {
        let ish = ImageSlotHeader::new(priority, pl2_offset);
        flash.load_slice(ish_offset as usize, ish.as_bytes());
        if pl2_offset as usize + pl2.as_bytes().len() <= flash.len() {
            flash.load_slice(pl2_offset as usize, pl2.as_bytes());
        }
    }
}
