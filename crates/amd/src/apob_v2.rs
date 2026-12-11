//! Synthetic AMD PSP Output Block V2 (`APOB` major `0x20`) builder for Venice (SP7).

use crate::apob::MemoryHole;

const APOB_SIGNATURE: &[u8; 4] = b"APOB";
const APOB_V2_MAJOR: u32 = 0x20;
const SECTION_OFFSETS_AT: usize = 0x18;
const SECTION_HEADER_SIZE: usize = 0x28;
const ENTRY_HEADER_SIZE: usize = 0x40;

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
        self.buf.extend_from_slice(&group.to_le_bytes());
        self.buf.extend_from_slice(&kind.to_le_bytes());
        self.buf.extend_from_slice(&instance.to_le_bytes());
        self.buf.extend_from_slice(&stride.to_le_bytes());
        self.buf
            .resize(self.buf.len() + ENTRY_HEADER_SIZE - 0x10, 0);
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
/// - Section 0: common entries (instance 0: `9/9`, `9/0x13`, `0xC/0x22`, `1/0x10`, `8/8`, `7/1`)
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
            let off = 0x20 + i * 0x18;
            payload[off..off + 8].copy_from_slice(&hole.base.to_le_bytes());
            payload[off + 8..off + 16].copy_from_slice(&hole.size.to_le_bytes());
            payload[off + 16..off + 20].copy_from_slice(&(hole.kind as u32).to_le_bytes());
        }
        common.push_entry(9, 9, 0, &payload);
    }

    // Group 9 / Type 0x13 (Actual NPS).
    common.push_entry(9, 0x13, 0, &[0, cfg.actual_nps, 0, 0]);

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

            let active_ccds = if socket == 0 && die == 0 {
                ccds_per_die
            } else {
                0
            };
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
    out[0x00..0x04].copy_from_slice(APOB_SIGNATURE);
    out[0x04..0x08].copy_from_slice(&APOB_V2_MAJOR.to_le_bytes());
    out[0x08..0x0c].copy_from_slice(&(section_count as u32).to_le_bytes());
    out[0x0c..0x10].copy_from_slice(&u32::from(dies).to_le_bytes());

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
