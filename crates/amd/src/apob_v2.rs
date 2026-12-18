//! Synthetic AMD PSP Output Block V2 (`APOB` major `0x20`) builder for Venice (SP7).

use zerocopy::little_endian::{U32, U64};
use zerocopy::{Immutable, IntoBytes, KnownLayout};

use crate::apob::{CxlApobRegion, MemoryHole};

const APOB_SIGNATURE: [u8; 4] = *b"APOB";
const APOB_V2_MAJOR: u32 = 0x20;
const SECTION_OFFSETS_AT: usize = 0x18;
const SECTION_HEADER_SIZE: usize = 0x28;
const ENTRY_HEADER_SIZE: usize = 0x40;

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct ApobV2Header {
    signature: [u8; 4],
    major: U32,
    section_count: U32,
    dies_per_socket: U32,
    total_size: U32,
    reserved: U32,
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct ApobV2EntryHeader {
    group: U32,
    kind: U32,
    instance: U32,
    stride: U32,
    reserved: [u8; ENTRY_HEADER_SIZE - 0x10],
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct MemHoleDescV2 {
    base: U64,
    size: U64,
    kind: U32,
    pad: U32,
}

/// Configuration for building a synthetic Venice APOB V2 image.
#[derive(Debug, Clone)]
pub struct VeniceApobConfig {
    pub top_of_system_memory: u64,
    pub sockets: u8,
    pub dies_per_socket: u8,
    pub ccds_per_die: u8,
    pub cores_per_ccd: u8,
    pub threads_per_core: u8,
    pub actual_nps: u8,
    pub asp_auth_mode: u8,
    pub cs_bitmap: u64,
    pub sub_program: u8,
    pub board_mask: u16,
    /// Optional CXL memory regions emitted in Group 9 / Type `0x14`.
    pub cxl_regions: Vec<CxlApobRegion>,
}

impl Default for VeniceApobConfig {
    fn default() -> Self {
        Self {
            top_of_system_memory: 0x8000_0000,
            sockets: 1,
            dies_per_socket: 2,
            ccds_per_die: 1,
            cores_per_ccd: 1,
            threads_per_core: 1,
            actual_nps: 1,
            asp_auth_mode: 0,
            cs_bitmap: 0x0000_00ff,
            sub_program: 0,
            board_mask: 0,
            cxl_regions: Vec::new(),
        }
    }
}

struct SectionBuilder {
    buf: Vec<u8>,
}

impl SectionBuilder {
    fn new() -> Self {
        Self {
            buf: vec![0u8; SECTION_HEADER_SIZE],
        }
    }

    fn push_entry(&mut self, group: u32, kind: u32, instance: u32, payload: &[u8]) {
        let padded_payload = (payload.len() + 3) & !3;
        let stride = (ENTRY_HEADER_SIZE + padded_payload) as u32;
        let hdr = ApobV2EntryHeader {
            group: U32::new(group),
            kind: U32::new(kind),
            instance: U32::new(instance),
            stride: U32::new(stride),
            reserved: [0; ENTRY_HEADER_SIZE - 0x10],
        };
        self.buf.extend_from_slice(hdr.as_bytes());
        self.buf.extend_from_slice(payload);
        self.buf
            .resize(self.buf.len() + (padded_payload - payload.len()), 0);
    }

    fn finish(mut self) -> Vec<u8> {
        let len = self.buf.len() as u32;
        self.buf[0..4].copy_from_slice(&len.to_le_bytes());
        self.buf
    }
}

/// Builds a valid APOB V2 container for Venice SP7.
///
/// Section layout:
/// - Section 0: common entries (instance 0: `9/9`, `9/0x13`, `0xC/0x22`, `1/0x10`, `8/8`, `7/1`, `7/3`)
/// - Sections `1..=(sockets * dies_per_socket)`: per-die entries (`3/3`, `1/0x84`, `10/0x78`)
///   indexed by `k = socket * dies_per_socket + die + 1`.
pub fn build_venice_apob_v2(cfg: &VeniceApobConfig, holes: &[MemoryHole]) -> Vec<u8> {
    let sockets = cfg.sockets.max(1);
    let dies = cfg.dies_per_socket.max(1);
    let total_dies = usize::from(sockets) * usize::from(dies);
    let section_count = 1 + total_dies;

    let mut sections: Vec<Vec<u8>> = Vec::with_capacity(section_count);

    // Section 0: common entries (instance 0).
    let mut common = SectionBuilder::new();

    // Group 9 / Type 9 (SYS_MEM_MAP).
    {
        let mut payload = vec![0u8; 0x20 + holes.len() * 0x18];
        payload[0x10..0x18].copy_from_slice(&cfg.top_of_system_memory.to_le_bytes());
        payload[0x18..0x1c].copy_from_slice(&(holes.len() as u32).to_le_bytes());
        for (i, hole) in holes.iter().enumerate() {
            let desc = MemHoleDescV2 {
                base: U64::new(hole.base),
                size: U64::new(hole.size),
                kind: U32::new(hole.kind as u32),
                pad: U32::new(0),
            };
            let off = 0x20 + i * size_of::<MemHoleDescV2>();
            payload[off..off + size_of::<MemHoleDescV2>()].copy_from_slice(desc.as_bytes());
        }
        common.push_entry(9, 9, 0, &payload);
    }

    // Group 9 / Type 0x13 (Actual NPS).
    common.push_entry(9, 0x13, 0, &[0, cfg.actual_nps, 0, 0]);

    // Group 9 / Type 0x18 (Venice CXL address map consumed by ApobV2GetCxlDevice):
    // +0x40 (payload +0x00) = offset from entry start to 64-byte record array,
    // +0x48 (payload +0x08) = record count.
    if !cfg.cxl_regions.is_empty() {
        let count = cfg.cxl_regions.len().min(8);
        let array_off = (ENTRY_HEADER_SIZE + 0x10) as u32;
        let mut payload = vec![0u8; 0x10 + count * 64];
        payload[0x00..0x04].copy_from_slice(&array_off.to_le_bytes());
        payload[0x08..0x0c].copy_from_slice(&(count as u32).to_le_bytes());
        for (i, region) in cfg.cxl_regions.iter().take(count).enumerate() {
            let off = 0x10 + i * 64;
            payload[off..off + 64].copy_from_slice(&region.to_v2_bytes());
        }
        common.push_entry(
            crate::apob::GROUP_FABRIC,
            crate::apob::TYPE_SYS_CXL_INFO_V2,
            0,
            &payload,
        );
    }

    // Group 0x0C / Type 0x22 (Fabric topology counts).
    {
        let mut payload = vec![0u8; 0x20];
        payload[0] = sockets;
        payload[1] = sockets * dies;
        common.push_entry(0x0c, 0x22, 0, &payload);
    }

    // Group 1 / Type 0x10 (Memory general config / ASP auth mode at payload +0x98).
    {
        let mut payload = vec![0u8; 0x400];
        payload[0x98] = cfg.asp_auth_mode;
        common.push_entry(1, 0x10, 0, &payload);
    }

    // Group 8 / Type 8 (SMBIOS physical DIMM table).
    {
        let dimm_count: u8 = 2;
        let table_off: u32 = (ENTRY_HEADER_SIZE + 0x20) as u32;
        let mut payload = vec![0u8; 0x20 + usize::from(dimm_count) * 0x20];
        payload[0..4].copy_from_slice(&table_off.to_le_bytes());
        payload[9] = dimm_count;
        for d in 0..dimm_count {
            let row = 0x20 + usize::from(d) * 0x20;
            payload[row] = 1;
            payload[row + 2] = d;
        }
        common.push_entry(8, 8, 0, &payload);
    }

    // Group 7 / Type 1 (General config).
    common.push_entry(7, 1, 0, &[0u8; 0x200]);

    // Group 7 / Type 3 (General config / boot info: SubProgram at +0x4d, BoardMask at +0x4e,
    // MemoryContextRestore at +0x4c, DramSurvivesWarmReset at +0x50 from entry start).
    {
        let mut payload = vec![0u8; 0x200];
        payload[0x0d] = cfg.sub_program;
        payload[0x0e..0x10].copy_from_slice(&cfg.board_mask.to_le_bytes());
        common.push_entry(7, 3, 0, &payload);
    }

    sections.push(common.finish());

    // Per-die sections (k = socket * dies + die + 1).
    let ccds_per_die = usize::from(cfg.ccds_per_die.max(1));
    let complex_count: usize = 1;
    let core_count = usize::from(cfg.cores_per_ccd.max(1));
    let threads_per_core = cfg.threads_per_core.clamp(1, 2);

    for socket in 0..sockets {
        for die in 0..dies {
            let mut sec = SectionBuilder::new();
            let inst = (u32::from(socket) << 8) | u32::from(die);

            // Group 3 / Type 3 (Core topology V2).
            let ccd_stride = 1 + complex_count * (1 + 3 * core_count);
            let map_slots = ccds_per_die.max(8);
            let map_offset_in_entry: u32 = (ENTRY_HEADER_SIZE + 0x20) as u32;
            let mut payload = vec![0u8; 0x20 + map_slots * ccd_stride];
            payload[0x00..0x04].copy_from_slice(&map_offset_in_entry.to_le_bytes());
            payload[0x0c..0x10].copy_from_slice(&(complex_count as u32).to_le_bytes());
            payload[0x10..0x14].copy_from_slice(&(core_count as u32).to_le_bytes());
            payload[0x20..].fill(0xff);

            let active_ccds = if die == 0 { ccds_per_die } else { 0 };
            for ccd in 0..active_ccds {
                let ccd_base = 0x20 + ccd * ccd_stride;
                payload[ccd_base] = ccd as u8;
                payload[ccd_base + 1] = 0;
                for core in 0..core_count {
                    let core_base = ccd_base + 2 + core * 3;
                    payload[core_base] = core as u8;
                    payload[core_base + 1] = 1;
                    payload[core_base + 2] = u8::from(threads_per_core > 1);
                }
            }
            sec.push_entry(3, 3, inst, &payload);

            // Group 1 / Type 0x84 (RAS CS/UMC harvest bitmap).
            let mut ras_payload = vec![0u8; 0x40];
            ras_payload[0x18..0x20].copy_from_slice(&cfg.cs_bitmap.to_le_bytes());
            sec.push_entry(1, 0x84, inst, &ras_payload);

            // Group 10 / Type 0x78 (APCB token updates, empty list).
            let mut apcb_payload = vec![0u8; 0x10];
            let token_off = (ENTRY_HEADER_SIZE + 0x10) as u32;
            apcb_payload[0..4].copy_from_slice(&token_off.to_le_bytes());
            sec.push_entry(10, 0x78, inst, &apcb_payload);

            sections.push(sec.finish());
        }
    }

    let header_len = (SECTION_OFFSETS_AT + section_count * 4 + 15) & !15;
    let mut out = vec![0u8; header_len];
    let hdr = ApobV2Header {
        signature: APOB_SIGNATURE,
        major: U32::new(APOB_V2_MAJOR),
        section_count: U32::new(section_count as u32),
        dies_per_socket: U32::new(u32::from(dies)),
        total_size: U32::new(0),
        reserved: U32::new(0),
    };
    out[..size_of::<ApobV2Header>()].copy_from_slice(hdr.as_bytes());

    for (i, sec) in sections.iter().enumerate() {
        let off = out.len() as u32;
        out[SECTION_OFFSETS_AT + i * 4..SECTION_OFFSETS_AT + i * 4 + 4]
            .copy_from_slice(&off.to_le_bytes());
        out.extend_from_slice(sec);
    }

    let total_size = out.len() as u32;
    out[0x10..0x14].copy_from_slice(&total_size.to_le_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::apob::HoleType;

    fn read_u32(buf: &[u8], off: usize) -> u32 {
        u32::from_le_bytes(buf[off..off + 4].try_into().unwrap())
    }

    fn read_u16(buf: &[u8], off: usize) -> u16 {
        u16::from_le_bytes(buf[off..off + 2].try_into().unwrap())
    }

    fn find_entry(
        apob: &[u8],
        section_idx: usize,
        group: u32,
        kind: u32,
        instance: u32,
    ) -> Option<&[u8]> {
        let sec_count = read_u32(apob, 0x08) as usize;
        assert!(section_idx < sec_count);
        let sec_off = read_u32(apob, SECTION_OFFSETS_AT + section_idx * 4) as usize;
        let sec_len = read_u32(apob, sec_off) as usize;
        let sec = &apob[sec_off..sec_off + sec_len];
        let mut cur = SECTION_HEADER_SIZE;
        while cur + ENTRY_HEADER_SIZE <= sec.len() {
            let g = read_u32(sec, cur);
            let k = read_u32(sec, cur + 4);
            let inst = read_u32(sec, cur + 8);
            let stride = read_u32(sec, cur + 12) as usize;
            assert!(stride >= ENTRY_HEADER_SIZE && cur + stride <= sec.len());
            if g == group && k == kind && inst == instance {
                return Some(&sec[cur..cur + stride]);
            }
            cur += stride;
        }
        None
    }

    #[test]
    fn includes_general_boot_info_7_3_with_subprogram_and_board_mask() {
        let cfg = VeniceApobConfig {
            sub_program: 2,
            board_mask: 0x1234,
            ..Default::default()
        };
        let holes = [MemoryHole {
            base: 0x8000_0000,
            size: 0x8000_0000,
            kind: HoleType::Mmio,
        }];
        let apob = build_venice_apob_v2(&cfg, &holes);

        assert_eq!(&apob[0..4], b"APOB");
        assert_eq!(read_u32(&apob, 0x04), APOB_V2_MAJOR);
        assert_eq!(read_u32(&apob, 0x08), 3); // common + 2 dies
        assert_eq!(read_u32(&apob, 0x10) as usize, apob.len());

        let entry = find_entry(&apob, 0, 7, 3, 0).expect("APOB 7/3 instance 0 must be present");
        assert!(entry.len() >= 0x54);
        assert_eq!(entry[0x4c], 0, "MemoryContextRestore defaults to 0");
        assert_eq!(entry[0x4d], 2, "SubProgram at entry +0x4d");
        assert_eq!(read_u16(entry, 0x4e), 0x1234, "BoardMask at entry +0x4e");
        assert_eq!(entry[0x50], 0, "DramSurvivesWarmReset defaults to 0");
    }

    #[test]
    fn default_config_emits_required_common_and_per_die_entries() {
        let cfg = VeniceApobConfig::default();
        let holes = [MemoryHole {
            base: 0x8000_0000,
            size: 0x8000_0000,
            kind: HoleType::Mmio,
        }];
        let apob = build_venice_apob_v2(&cfg, &holes);

        for (group, kind) in [
            (9, 9),
            (9, 0x13),
            (0x0c, 0x22),
            (1, 0x10),
            (8, 8),
            (7, 1),
            (7, 3),
        ] {
            assert!(
                find_entry(&apob, 0, group, kind, 0).is_some(),
                "missing common entry {group:#x}/{kind:#x}"
            );
        }
        for die in 0..cfg.dies_per_socket {
            let sec_idx = 1 + usize::from(die);
            let inst = u32::from(die);
            for (group, kind) in [(3, 3), (1, 0x84), (10, 0x78)] {
                assert!(
                    find_entry(&apob, sec_idx, group, kind, inst).is_some(),
                    "missing per-die entry {group:#x}/{kind:#x} inst {inst:#x}"
                );
            }
        }
    }

    #[test]
    fn cxl_regions_emit_group_9_type_18_with_64_byte_records() {
        let cfg = VeniceApobConfig {
            cxl_regions: vec![CxlApobRegion {
                base: 0x40_0000_0000,
                size: 0x4000_0000,
                socket: 0,
                phys_nbio_map: 0x01,
                interleave_ways: 0,
                interleave_granularity: 0,
            }],
            ..VeniceApobConfig::default()
        };
        let apob = build_venice_apob_v2(&cfg, &[]);
        let entry = find_entry(&apob, 0, 9, 0x18, 0).expect("missing APOB V2 9/0x18 CXL entry");
        let array_off = read_u32(entry, 0x40) as usize;
        let count = read_u32(entry, 0x48);
        assert_eq!(count, 1);
        assert!(array_off + 64 <= entry.len());
        let rec = &entry[array_off..array_off + 64];
        assert_eq!(
            u64::from_le_bytes(rec[0x00..0x08].try_into().unwrap()),
            0x40_0000_0000
        );
        assert_eq!(
            u64::from_le_bytes(rec[0x08..0x10].try_into().unwrap()),
            0x4000_0000
        );
        assert_eq!(u16::from_le_bytes(rec[0x10..0x12].try_into().unwrap()), 0);
        assert_eq!(rec[0x14], 0);
        assert_eq!(rec[0x16], 0x01);
    }
}
