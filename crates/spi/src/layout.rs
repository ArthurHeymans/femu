//! Firmware flash layout builders: Intel IFD, coreboot FMAP, and AMD PSP A/B ISH.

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

/// Writes a valid Intel Flash Descriptor (IFD) at offset `0x10` in `flash`.
///
/// `bios_base` and `bios_limit` are byte offsets into the flash (`bios_limit` inclusive,
/// must be 4 KiB-aligned end minus 1, e.g. `flash_size - 1`).
pub fn write_intel_ifd(flash: &NorFlash, bios_base: u32, bios_limit: u32) {
    let mut ifd = vec![0xffu8; 0x1000];
    // Signature at 0x10
    ifd[0x10..0x14].copy_from_slice(&IFD_SIGNATURE.to_le_bytes());
    // FLMAP0: FCBA=0x30 (3<<4), NC=0 (1 component), FRBA=0x40 (4<<4), NR=4
    let flmap0: u32 = 0x0404_0003;
    ifd[0x14..0x18].copy_from_slice(&flmap0.to_le_bytes());
    // FLMAP1: FMBA=0x80 (8<<4), NM=3, FISBA=0x100 (0x10<<4)
    let flmap1: u32 = 0x0010_0308;
    ifd[0x18..0x1c].copy_from_slice(&flmap1.to_le_bytes());

    // FLCOMP at 0x30: PCH100+ density encoding (bits 3:0):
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
    ifd[0x30..0x34].copy_from_slice(&density_code.to_le_bytes());

    // FREG0 (IFD): 0x0000..0x0fff
    let freg0: u32 = 0x0000_0000;
    // FREG1 (BIOS): base..limit (4 KiB pages)
    let freg1: u32 = (bios_base >> 12) | ((bios_limit >> 12) << 16);
    // FREG2..4: unused (base > limit)
    let unused: u32 = 0x0000_7fff;
    let fregs = [freg0, freg1, unused, unused, unused];
    for (i, reg) in fregs.iter().enumerate() {
        let off = 0x40 + i * 4;
        ifd[off..off + 4].copy_from_slice(&reg.to_le_bytes());
    }

    flash.load_slice(0, &ifd);
}

/// One FMAP area descriptor.
#[derive(Debug, Clone)]
pub struct FmapAreaSpec<'a> {
    pub name: &'a str,
    pub offset: u32,
    pub size: u32,
    pub flags: u16,
}

/// Writes a coreboot `__FMAP__` v1.1 table at `fmap_offset` in `flash`.
pub fn write_fmap(
    flash: &NorFlash,
    fmap_offset: usize,
    base: u64,
    flash_size: u32,
    areas: &[FmapAreaSpec<'_>],
) {
    let mut out = Vec::with_capacity(56 + areas.len() * 42);
    out.extend_from_slice(b"__FMAP__");
    out.push(1); // ver_major
    out.push(1); // ver_minor
    out.extend_from_slice(&base.to_le_bytes());
    out.extend_from_slice(&flash_size.to_le_bytes());
    let mut fw_name = [0u8; 32];
    fw_name[..4].copy_from_slice(b"BIOS");
    out.extend_from_slice(&fw_name);
    out.extend_from_slice(&(areas.len() as u16).to_le_bytes());

    for area in areas {
        out.extend_from_slice(&area.offset.to_le_bytes());
        out.extend_from_slice(&area.size.to_le_bytes());
        let mut name = [0u8; 32];
        let bytes = area.name.as_bytes();
        let n = bytes.len().min(32);
        name[..n].copy_from_slice(&bytes[..n]);
        out.extend_from_slice(&name);
        out.extend_from_slice(&area.flags.to_le_bytes());
    }
    flash.load_slice(fmap_offset, &out);
}

/// Fletcher-32 over 16-bit little-endian words, matching `amdfwtool`.
pub fn fletcher32(data: &[u8]) -> u32 {
    let (mut c0, mut c1) = (0xffffu32, 0xffffu32);
    for block in data.chunks(359 * 2) {
        for word in block.as_chunks::<2>().0 {
            c0 += u32::from(u16::from_le_bytes(*word));
            c1 += c0;
        }
        c0 = (c0 & 0xffff) + (c0 >> 16);
        c1 = (c1 & 0xffff) + (c1 >> 16);
    }
    c0 = (c0 & 0xffff) + (c0 >> 16);
    c1 = (c1 & 0xffff) + (c1 >> 16);
    (c1 << 16) | c0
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

/// Builds a 32-byte Fletcher-32 checksummed AMD Image Slot Header (ISH).
pub fn build_amd_ish(priority: u32, pl2_offset: u32) -> [u8; 32] {
    let mut raw = [0xffu8; 32];
    raw[4..8].copy_from_slice(&priority.to_le_bytes());
    raw[8..12].copy_from_slice(&2u32.to_le_bytes()); // update_retry_count
    raw[12] = 0; // glitch_retry_count
    raw[16..20].copy_from_slice(&pl2_offset.to_le_bytes());
    raw[20..24].copy_from_slice(&0xbc0e_1000u32.to_le_bytes()); // psp_id
    let checksum = fletcher32(&raw[4..]);
    raw[..4].copy_from_slice(&checksum.to_le_bytes());
    raw
}

/// Writes an AMD EFS + `$PSP` L1 directory + ISH A/B + `$PL2` headers into `flash`.
pub fn write_amd_psp_ab(flash: &NorFlash, layout: AmdPspAbLayout) {
    // EFS at layout.efs_offset
    let mut efs = [0xffu8; 0x40];
    efs[0..4].copy_from_slice(&0x55aa_55aau32.to_le_bytes());
    efs[0x14..0x18].copy_from_slice(&layout.psp_l1_offset.to_le_bytes());
    flash.load_slice(layout.efs_offset as usize, &efs);

    // $PSP L1 directory with 2 entries: 0x48 (ISH A) and 0x4A (ISH B), mode 1 (flash-relative)
    let mut l1 = [0u8; 16 + 32];
    l1[0..4].copy_from_slice(b"$PSP");
    l1[8..12].copy_from_slice(&2u32.to_le_bytes());
    for (i, (kind, off)) in [
        (0x48u8, u64::from(layout.ish_a_offset)),
        (0x4au8, u64::from(layout.ish_b_offset)),
    ]
    .iter()
    .enumerate()
    {
        let e = 16 + i * 16;
        l1[e] = *kind;
        l1[e + 8..e + 16].copy_from_slice(&((1u64 << 62) | *off).to_le_bytes());
    }
    flash.load_slice(layout.psp_l1_offset as usize, &l1);

    // ISH A and ISH B
    let ish_a = build_amd_ish(layout.slot_a_priority, layout.slot_a_pl2_offset);
    let ish_b = build_amd_ish(layout.slot_b_priority, layout.slot_b_pl2_offset);
    flash.load_slice(layout.ish_a_offset as usize, &ish_a);
    flash.load_slice(layout.ish_b_offset as usize, &ish_b);

    // Minimal $PL2 cookies in Slot A and Slot B
    let mut pl2 = [0u8; 16];
    pl2[0..4].copy_from_slice(b"$PL2");
    if (layout.slot_a_pl2_offset as usize) + 16 <= flash.len() {
        flash.load_slice(layout.slot_a_pl2_offset as usize, &pl2);
    }
    if (layout.slot_b_pl2_offset as usize) + 16 <= flash.len() {
        flash.load_slice(layout.slot_b_pl2_offset as usize, &pl2);
    }
}
