//! Synthetic AMD PSP Output Block (APOB) builder.
//!
//! ABL populates the APOB in DRAM at BIOS directory entry `0x61`'s destination
//! before releasing x86. PEI modules (`ApobPhxPei`, `ApobRsPei`, `ApobBrhPei`,
//! and fabric/memory PEIMs) read the system memory map, CCX topology, and root
//! bridge order from it.

use zerocopy::little_endian::{U16, U32, U64};
use zerocopy::{Immutable, IntoBytes, KnownLayout};

use crate::am4_topology::Am4Topology;
use crate::smn::AmdSoc;

const APOB_SIGNATURE: [u8; 4] = *b"APOB";
const APOB_VERSION: u32 = 0x0018;
const APOB_HEADER_SIZE: usize = 0x10;
const APOB_ENTRY_HEADER_SIZE: usize = 0x30;

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct ApobHeader {
    signature: [u8; 4],
    version: U32,
    size: U32,
    first_entry_offset: U32,
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct ApobEntryHeader {
    group: U32,
    kind: U32,
    instance: U32,
    size: U32,
    hmac: [u8; APOB_ENTRY_HEADER_SIZE - 0x10],
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct SysMemMapHeader {
    top_of_system_memory: U64,
    number_of_holes: U32,
    reserved: U32,
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct MemHoleDesc {
    base: U64,
    size: U64,
    kind: U32,
    pad: U32,
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct CxlApobRegionV2 {
    base: U64,
    size: U64,
    status: U16,
    pad0: [u8; 2],
    socket: u8,
    pad1: u8,
    phys_nbio_map: u8,
    interleave_ways: u8,
    interleave_granularity: u8,
    tail: [u8; 39],
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct ActDbSubHeader {
    ver: U16,
    kind: U16,
    size: U32,
    count: U32,
    reserved: U32,
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct ActDbPayload {
    version: U32,
    u8_table_offset: U32,
    u16_table_offset: U32,
    u32_table_offset: U32,
    tables: [ActDbSubHeader; 3],
}

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable, KnownLayout)]
struct ApcbItem32 {
    token: U32,
    value: U32,
}

pub const GROUP_MEMORY: u32 = 1;
pub const GROUP_CCX: u32 = 3;
pub const GROUP_GENERAL: u32 = 7;
pub const GROUP_SMBIOS: u32 = 8;
pub const GROUP_FABRIC: u32 = 9;
pub const GROUP_APCB: u32 = 10;

pub const TYPE_SYS_MEM_MAP: u32 = 9;
pub const TYPE_SYS_NPS_INFO: u32 = 0x13;
pub const TYPE_SYS_CXL_INFO: u32 = 0x14;
pub const TYPE_SYS_CXL_INFO_V2: u32 = 0x18;
pub const TYPE_SYS_RB_ORDER_INFO: u32 = 0x2c;
pub const TYPE_APCB_UPDATES: u32 = 120;

/// One CXL region reported in Venice APOB V2 Group 9 / Type `0x18` (`ApobV2GetCxlDevice`).
#[derive(Debug, Clone, Copy)]
pub struct CxlApobRegion {
    pub base: u64,
    pub size: u64,
    pub socket: u8,
    pub phys_nbio_map: u8,
    pub interleave_ways: u8,
    pub interleave_granularity: u8,
}

impl CxlApobRegion {
    /// Serializes into the 64-byte Venice APOB V2 Group 9 / Type `0x18` entry
    /// consumed by `ApobV2GetCxlDevice` (`status: u16 = 0` at `+0x10`,
    /// `socket: u8` at `+0x14`, `phys_nbio_map: u8` at `+0x16`).
    pub fn to_v2_bytes(&self) -> [u8; 64] {
        let raw = CxlApobRegionV2 {
            base: U64::new(self.base),
            size: U64::new(self.size),
            status: U16::new(0),
            pad0: [0; 2],
            socket: self.socket,
            pad1: 0,
            phys_nbio_map: self.phys_nbio_map,
            interleave_ways: self.interleave_ways,
            interleave_granularity: self.interleave_granularity,
            tail: [0; 39],
        };
        raw.as_bytes().try_into().unwrap()
    }
}

/// Memory hole types in APOB Group 9 / Type 9 (`MEMORY_HOLE_TYPES`).
#[repr(u32)]
#[derive(Clone, Copy)]
pub enum HoleType {
    Uma = 0,
    Mmio = 1,
    PrivilegedDram = 2,
    Reserved1Tb = 3,
    Reserved1 = 4,
    ReservedSmuFeatures = 8,
    ReservedBios = 11,
    ReservedRasEinj = 15,
}

pub struct MemoryHole {
    pub base: u64,
    pub size: u64,
    pub kind: HoleType,
}

/// Builds a minimal valid APOB image with a Group 9 / Type 9 system memory map
/// and 1 CPU core (Phoenix layout).
pub fn build_apob(top_of_system_memory: u64, holes: &[MemoryHole]) -> Vec<u8> {
    build_apob_for_soc(AmdSoc::Phoenix, top_of_system_memory, holes, 1)
}

/// Builds a minimal valid APOB image with a Group 9 / Type 9 system memory map
/// and `cores` logical cores (Phoenix layout).
pub fn build_apob_with_cores(
    top_of_system_memory: u64,
    holes: &[MemoryHole],
    cores: usize,
) -> Vec<u8> {
    build_apob_for_soc(AmdSoc::Phoenix, top_of_system_memory, holes, cores)
}

/// Builds a SoC-specific APOB image (`Phoenix`, `Siena`/`Genoa` RS, or `Turin` BRH).
pub fn build_apob_for_soc(
    soc: AmdSoc,
    top_of_system_memory: u64,
    holes: &[MemoryHole],
    cores: usize,
) -> Vec<u8> {
    build_apob_for_soc_with_sockets(soc, top_of_system_memory, holes, cores, 1)
}

/// The populated Phoenix topology is always one CCD and one CCX. The
/// dimensions reserved by the ABL in record 3/3 vary independently.
#[derive(Clone, Copy, Debug, Default)]
pub enum PhoenixMap {
    #[default]
    Compact,
    Lotus,
}

impl PhoenixMap {
    fn encode(self, cores: usize) -> Vec<u8> {
        // Unit 516's saved APOB v24, entry 3/3: 0x1c8 bytes including
        // the 0x30-byte header. Inactive IDs are ff, thread enables zero.
        let (ccds, complexes) = match self {
            Self::Compact => (1, 1),
            Self::Lotus => (8, 2),
        };
        let mut map = Vec::new();
        for ccd in 0..ccds {
            map.push(if ccd == 0 { 0 } else { 0xff });
            for ccx in 0..complexes {
                let active = ccd == 0 && ccx == 0;
                map.push(if active { 0 } else { 0xff });
                for core in 0..8 {
                    if active && core < cores {
                        map.extend_from_slice(&[core as u8, 1, 0]);
                    } else {
                        map.extend_from_slice(&[0xff, 0, 0]);
                    }
                }
            }
        }
        map
    }
}

/// Multi-socket variant of [`build_apob_for_soc`] emitting per-socket CCX
/// core maps (`instance = socket << 8`) and Turin RB order entries.
pub fn build_apob_for_soc_with_sockets(
    soc: AmdSoc,
    top_of_system_memory: u64,
    holes: &[MemoryHole],
    cores: usize,
    sockets: u8,
) -> Vec<u8> {
    build_for_board(
        soc,
        top_of_system_memory,
        holes,
        cores,
        sockets,
        PhoenixMap::Compact,
    )
}

pub(crate) fn build_for_board(
    soc: AmdSoc,
    top_of_system_memory: u64,
    holes: &[MemoryHole],
    cores: usize,
    sockets: u8,
    phoenix_map: PhoenixMap,
) -> Vec<u8> {
    let sockets = sockets.max(1);
    let mut out = new_apob(top_of_system_memory, holes);

    // Entry: Group 3 (CCX), Type 3, Instance 0: CCD logical-to-physical map.
    let core_count = cores.clamp(1, 8);
    let map = match soc {
        AmdSoc::Phoenix => phoenix_map.encode(core_count),
        // RS (Siena/Genoa): 12 CCD slots × 0x33 bytes (1 CCD id + 2 complexes × (1 id + 8 cores × 3)).
        AmdSoc::Siena | AmdSoc::Genoa => {
            let mut map = vec![0xffu8; 12 * 0x33];
            map[0] = 0; // CCD 0
            map[1] = 0; // Complex 0
            for core in 0..core_count {
                let off = 2 + core * 3;
                map[off] = core as u8;
                map[off + 1] = 1; // Thread 0 present
                map[off + 2] = 0; // Thread 1 absent
            }
            map
        }
        // BRH (Turin): 16 CCD slots × 0x32 bytes (1 CCD id + 1 complex × (1 id + 16 cores × 3)).
        AmdSoc::Turin => {
            let mut map = vec![0xffu8; 16 * 0x32];
            map[0] = 0; // CCD 0
            map[1] = 0; // Complex 0
            for core in 0..core_count {
                let off = 2 + core * 3;
                map[off] = core as u8;
                map[off + 1] = 1; // Thread 0 present
                map[off + 2] = 0; // Thread 1 absent
            }
            map
        }
    };
    for socket in 0..sockets {
        push_entry(&mut out, GROUP_CCX, 3, u32::from(socket) << 8, &map);
    }

    // Entry: Group 9 (FABRIC), Type 0x13 (APOB_SYS_NPS_INFO_TYPE), Instance 0 (NPS1).
    if soc != AmdSoc::Phoenix {
        let mut nps = vec![0u8; 0x20];
        nps[0] = 1; // RequestedNps = NPS1
        nps[1] = 1; // ActualNps = NPS1
        nps[2] = 1; // MaxAllowableNps = NPS1
        push_entry(&mut out, GROUP_FABRIC, TYPE_SYS_NPS_INFO, 0, &nps);
    }

    // Entry: Group 9 (FABRIC), Type 0x2c (APOB_SYS_RB_ORDER_INFO_TYPE), Instance 0 (Turin BRH).
    // Layout: +0x00 u32 rb_count, +0x04 u32 reserved, +0x08 u8 order[16].
    // Turin programs 512 buses (2 segments) in MMIO_CONF_BASE; reporting all 8 IOSes
    // (starting with PRIMARY_IOS = 4) gives each root bridge 64 buses within one segment.
    if soc == AmdSoc::Turin {
        let mut rb_order = vec![0u8; 0x20];
        rb_order[0..4].copy_from_slice(&8u32.to_le_bytes());
        rb_order[8..16].copy_from_slice(&[4, 0, 1, 2, 3, 5, 6, 7]);
        for socket in 0..sockets {
            push_entry(
                &mut out,
                GROUP_FABRIC,
                TYPE_SYS_RB_ORDER_INFO,
                u32::from(socket) << 8,
                &rb_order,
            );
        }
    }

    // Entry: Group 1 (MEMORY), Type 0x10 (APOB_MEM_GENERAL_CONFIGURATION_INFO_TYPE), Instance 0.
    // Queried by ApobPhxDxe / ApobRsPei / ApobBrhPei / AmdMemRestoreDxeV2.
    push_zero_entry(&mut out, GROUP_MEMORY, 0x10, 0, 0x400);
    // Entry: Group 1 (MEMORY), Type 0x11 (APOB_MEM_DIMM_SPD_DATA_TYPE), Instance 0, and
    // Group 8 (SMBIOS), Type 8 (APOB_SMBIOS_ALL_DATA_TYPE), Instance 0.
    // Required by Turin/Genoa PEI AmdMemDmi to create the 0xA02C DMI heap HOB queried by
    // AmdFabricBrhDxeInit / AmdSmbiosDxe.
    if soc != AmdSoc::Phoenix {
        // 4-byte header (MaxDimmsPerChannel=1, MaxChannelsPerSocket=1) + 1 empty 0x40c SpdRecord.
        let mut spd = vec![0u8; 4 + 0x40c];
        spd[0] = 1;
        spd[1] = 1;
        push_entry(&mut out, GROUP_MEMORY, 17, 0, &spd);

        // APOB_MEM_DMI_HEADER: MemoryType=0x22 (DDR5), TotalPhysicalDimmCount=1, followed by
        // 1 unpopulated 8-byte Position entry (zero-padded to 0x200 bytes).
        let mut dmi = vec![0u8; 0x200];
        dmi[0] = 0x22;
        dmi[1] = 1;
        push_entry(&mut out, GROUP_SMBIOS, 8, 0, &dmi);
    }
    // Entry: Group 7 (GENERAL), Type 1 (APOB_GEN_CONFIGURATION_INFO_TYPE), Instance 0.
    push_zero_entry(&mut out, GROUP_GENERAL, 1, 0, 0x200);
    // Entry: Group 7 (GENERAL), Type 3 (ABL general configuration, byte +0x64 = restore flag).
    if soc != AmdSoc::Phoenix {
        push_zero_entry(&mut out, GROUP_GENERAL, 3, 0, 0x100);
    }
    // Entry: Group 7 (GENERAL), Type 0x1a (APOB_GEN_CONFIG_DATA_TYPE / ActDb), Instance 0.
    // Required by AmdSocSp5RsPei (AgesaInitCfgDb) to initialize the "ACDB" heap buffer
    // before FchSongshanPei/AmdNbioPei/AmdPspPeiV2Rs query ActDb entries.
    if soc != AmdSoc::Phoenix {
        // Payload layout (relative to +0x30):
        //   +0x00: Version (u32 = 1)
        //   +0x04: U8TableOffset (u32 = 0x10)
        //   +0x08: U16TableOffset (u32 = 0x20)
        //   +0x0c: U32TableOffset (u32 = 0x30)
        // Each sub-table header (0x10 bytes): { ver: u16=1, type: u16=(1|2|3), size: u32=0x10, count: u32=0, rsvd: u32=0 }
        let sub = |kind| ActDbSubHeader {
            ver: U16::new(1),
            kind: U16::new(kind),
            size: U32::new(0x10),
            count: U32::new(0),
            reserved: U32::new(0),
        };
        let actdb = ActDbPayload {
            version: U32::new(1),
            u8_table_offset: U32::new(0x10),
            u16_table_offset: U32::new(0x20),
            u32_table_offset: U32::new(0x30),
            tables: [sub(1), sub(2), sub(3)],
        };
        push_entry(&mut out, GROUP_GENERAL, 0x1a, 0, actdb.as_bytes());
    }

    // Entry: Group 10 (APCB), Type 120 (APOB_APCB_UPDATES_STRUCT_TYPE), Instance 0 (Turin BRH).
    // Queried by openSIL/AGESA SmuGetOpnCorePresenceExBrh for CCD presence/down/SMT/core-disable fuses.
    if soc == AmdSoc::Turin {
        let ccd0_dis = 0xffu32 & !((1u32 << cores.min(8)) - 1);
        let items: [(u32, u32); 19] = [
            (0x2690_210c, 0x0000_0001), // CcdPresentFuse1 (CCD 0 present)
            (0x6bf6_4bcd, 0x0000_0000), // CcdDownFuse (none down)
            (0xe56d_9dfd, 0x0000_0000), // CoreFuse / SMT disable
            (0x25bc_2451, ccd0_dis),    // Mp5CoreDisableList[0]
            (0x43af_61e4, 0x0000_00ff),
            (0x9205_ec2c, 0x0000_00ff),
            (0xa810_a5ec, 0x0000_00ff),
            (0x5d41_6f23, 0x0000_00ff),
            (0x9f73_b7b7, 0x0000_00ff),
            (0x9593_40b7, 0x0000_00ff),
            (0xb1dd_628a, 0x0000_00ff),
            (0xd21f_5de9, 0x0000_00ff),
            (0x2188_b4ff, 0x0000_00ff),
            (0x2564_fa4c, 0x0000_00ff),
            (0x2ff3_7bcd, 0x0000_00ff),
            (0xcf8f_3723, 0x0000_00ff),
            (0x21d9_aece, 0x0000_00ff),
            (0x7963_fac0, 0x0000_00ff),
            (0xd926_5ef2, 0x0000_00ff),
        ];
        // Layout: u32 NumItems, [u8; 4] Reserved, [APCB_ITEM32; 32] Item
        let mut apcb = vec![0u8; 8 + 32 * size_of::<ApcbItem32>()];
        apcb[0..4].copy_from_slice(&(items.len() as u32).to_le_bytes());
        for (i, (token, value)) in items.into_iter().enumerate() {
            let item = ApcbItem32 {
                token: U32::new(token),
                value: U32::new(value),
            };
            let off = 8 + i * size_of::<ApcbItem32>();
            apcb[off..off + size_of::<ApcbItem32>()].copy_from_slice(item.as_bytes());
        }
        push_entry(&mut out, GROUP_APCB, TYPE_APCB_UPDATES, 0, &apcb);
    }

    let total_size = out.len() as u32;
    out[8..12].copy_from_slice(&total_size.to_le_bytes());
    out
}

/// Builds a synthetic SP3 (Rome or Milan) APOB image with:
/// - Group 9 / Type 9 (`SYS_MEM_MAP`)
/// - Group 3 / Type 3 (`APOB_CCD_LOGICAL_TO_PHYSICAL_MAP_TYPE`: 8 CCDs × 2 CCXs × N cores,
///   N=4 on Rome / N=8 on Milan)
/// - Group 9 / Type 0x13 (NPS info) and Type 0x14 (SLink/CXL region info)
/// - Group 1 / Type 0x10 (APCB boot info)
/// - Group 7 / Type 1 (general configuration info)
pub fn build_sp3_apob(
    generation: crate::psp_boot::Sp3Gen,
    top_of_system_memory: u64,
    holes: &[MemoryHole],
    cores: usize,
) -> Vec<u8> {
    build_sp3_apob_with_sockets(generation, top_of_system_memory, holes, cores, 1)
}

/// Multi-socket variant of [`build_sp3_apob`] emitting one CCX core-map entry
/// per socket (`instance = socket << 8`).
pub fn build_sp3_apob_with_sockets(
    generation: crate::psp_boot::Sp3Gen,
    top_of_system_memory: u64,
    holes: &[MemoryHole],
    cores_per_socket: usize,
    sockets: u8,
) -> Vec<u8> {
    let sockets = sockets.max(1);
    let mut out = new_apob(top_of_system_memory, holes);

    // Group 3 / Type 3: 8 CCDs × { id; 2 CCXs × { id; N cores × { id, thr[2] } } } per socket
    let per_ccx = match generation {
        crate::psp_boot::Sp3Gen::Rome => 4usize,
        crate::psp_boot::Sp3Gen::Milan => 8usize,
    };
    let core_count = cores_per_socket.clamp(1, per_ccx);
    let mut map = Vec::with_capacity(8 * (1 + 2 * (1 + per_ccx * 3)));
    for ccd in 0..8u8 {
        let on = ccd == 0;
        map.push(if on { 0 } else { 0xff });
        // CCX 0
        map.push(if on { 0 } else { 0xff });
        for c in 0..per_ccx {
            if on && c < core_count {
                map.extend_from_slice(&[c as u8, 1, 0]);
            } else {
                map.extend_from_slice(&[0xff, 0, 0]);
            }
        }
        // CCX 1 (absent)
        map.push(0xff);
        for _ in 0..per_ccx {
            map.extend_from_slice(&[0xff, 0, 0]);
        }
    }
    for socket in 0..sockets {
        push_entry(&mut out, GROUP_CCX, 3, u32::from(socket) << 8, &map);
    }
    // Group 9 / Type 0x13: NPS info (+0x30 RequestedNps=1, +0x31 ActualNps=1 -> 1 domain/socket).
    push_entry(&mut out, GROUP_FABRIC, 0x13, 0, &[1, 1, 0, 0, 0, 0, 0, 0]);
    // Group 9 / Type 0x14: SLink/CXL region info (none present).
    push_zero_entry(&mut out, GROUP_FABRIC, TYPE_SYS_CXL_INFO, 0, 0x100);
    push_zero_entry(&mut out, GROUP_MEMORY, 0x10, 0, 0x400);
    push_zero_entry(&mut out, GROUP_GENERAL, 1, 0, 0x200);

    let total_size = out.len() as u32;
    out[8..12].copy_from_slice(&total_size.to_le_bytes());
    out
}

/// Builds a Zeppelin (Family 17h SP4/SP4r2) APOB image with the groups/types
/// queried by `AmdMemAm4Pei`, `AmdFabricZpPei`, `AmdMemSmbiosV2Pei`,
/// `AmdNbioSmuV9Dxe`, `AmdPspPeiV2/DxeV2`, and `fstart`.
pub fn build_zeppelin_apob(top_of_system_memory: u64, holes: &[MemoryHole]) -> Vec<u8> {
    let mut out = new_apob(top_of_system_memory, holes);

    // Group 1 / Type 2 (Instance 0): Memory general config (memclk = 1333 MHz DDR4-2667).
    let mut mem_cfg = vec![0u8; 0x100];
    mem_cfg[0x04..0x06].copy_from_slice(&1333u16.to_le_bytes());
    mem_cfg[0x06..0x08].copy_from_slice(&1333u16.to_le_bytes());
    push_entry(&mut out, GROUP_MEMORY, 2, 0, &mem_cfg);

    // Group 1 / Type 0x0f (Instance 0): NVDIMM / SMU feature gate info (0x138 bytes).
    push_zero_entry(&mut out, GROUP_MEMORY, 0x0f, 0, 0x138);
    // Group 1 / Type 0x10 (Instance 0): APCB boot info (0x200 bytes).
    push_zero_entry(&mut out, GROUP_MEMORY, 0x10, 0, 0x200);
    // Group 1 / Type 0x11 (Instance 0): SPD/DIMM info (0x884 bytes).
    push_zero_entry(&mut out, GROUP_MEMORY, 0x11, 0, 0x884);
    // Group 1 / Type 0x12 (Instance 0): MBIST results (0x100 bytes).
    push_zero_entry(&mut out, GROUP_MEMORY, 0x12, 0, 0x100);
    // Group 7 / Type 3 (Instance 0): General config info (0x100 bytes).
    push_zero_entry(&mut out, GROUP_GENERAL, 3, 0, 0x100);
    // Group 7 / Type 6 (Instance 0): Event log (count = 0).
    push_zero_entry(&mut out, GROUP_GENERAL, 6, 0, 0x100);
    // Group 8 / Type 8 (Instance 0): SMBIOS memory info.
    push_zero_entry(&mut out, GROUP_SMBIOS, 8, 0, 0x200);

    let total_size = out.len() as u32;
    out[8..12].copy_from_slice(&total_size.to_le_bytes());
    out
}

/// Builds a synthetic AM4 APOB image tailored to `cpu`:
/// - Summit/Pinnacle/Raven/Picasso: Group 9/9 memory map, Group 1/2 memclk,
///   Group 3/1 complex/core topology map, plus Group 1/7/8 records.
/// - Matisse/Vermeer: Group 9/9 memory map, Group 1/2 memclk, Group 3/3 CCD
///   topology map (4 cores/CCX on Matisse, 8 cores/CCX on Vermeer, two CCDs on
///   the 5950X), Group 9/0x13 NPS1.
/// - Renoir/Cezanne: Group 9/9 memory map, Group 1/2 memclk, Group 3/3 1-CCD
///   topology map (4 cores/CCX on Renoir, 8 cores/CCX on Cezanne), Group 9/0x13 NPS1.
pub fn build_am4_apob(
    topology: Am4Topology,
    top_of_system_memory: u64,
    holes: &[MemoryHole],
) -> Vec<u8> {
    use crate::psp_boot::Am4Cpu;

    let cpu = topology.cpu();
    let mut out = new_apob(top_of_system_memory, holes);

    // Group 1 / Type 2 (Instance 0): Memory general config (DDR4 memclk +
    // populated channel row at entry+0xd4 / payload+0xa4 for ApobGetMemGeneralParameterSsp/Rn).
    let memclk: u16 = match cpu {
        Am4Cpu::Summit | Am4Cpu::Pinnacle | Am4Cpu::Raven | Am4Cpu::Picasso => 1333,
        Am4Cpu::Matisse
        | Am4Cpu::Renoir
        | Am4Cpu::Vermeer
        | Am4Cpu::Vermeer5950X
        | Am4Cpu::Cezanne => 1600,
    };
    let mut mem_cfg = vec![0u8; 0x140];
    mem_cfg[0x04..0x06].copy_from_slice(&memclk.to_le_bytes());
    mem_cfg[0x06..0x08].copy_from_slice(&memclk.to_le_bytes());
    mem_cfg[0xa4] = 1; // channel 0 populated (entry+0xd4 != 0)
    push_entry(&mut out, GROUP_MEMORY, 2, 0, &mem_cfg);

    let per_ccx = topology.cores_per_ccx();
    let thread1 = u8::from(topology.threads_per_core() > 1);

    match cpu {
        Am4Cpu::Summit | Am4Cpu::Pinnacle | Am4Cpu::Raven | Am4Cpu::Picasso => {
            // Group 3 / Type 1: ZP/RV complex map (2 complexes × 0x0d bytes:
            // phys_complex + 4 × { phys_core, thread0_en, thread1_en }).
            let mut map = Vec::with_capacity(2 * 0x0d);
            for (ccx, &ccx_cores) in per_ccx.iter().enumerate() {
                if ccx_cores > 0 {
                    map.push(ccx as u8);
                    for c in 0..4u8 {
                        if usize::from(c) < ccx_cores {
                            map.extend_from_slice(&[c, 1, thread1]);
                        } else {
                            map.extend_from_slice(&[0xff, 0, 0]);
                        }
                    }
                } else {
                    map.extend_from_slice(&[0xff; 0x0d]);
                }
            }
            push_entry(&mut out, GROUP_CCX, 1, 0, &map);
        }
        Am4Cpu::Matisse
        | Am4Cpu::Vermeer
        | Am4Cpu::Vermeer5950X
        | Am4Cpu::Renoir
        | Am4Cpu::Cezanne => {
            // Group 3 / Type 3: SSP/RN CCD map (8 CCDs × 2 CCXs × 8 core slots = 0x198 bytes).
            // SmuV11/SmuV12 GetCoreTopologyOnDie always strides by 0x19 bytes/CCX (1 + 8*3).
            const SLOTS_PER_CCX: usize = 8;
            let mut map = Vec::with_capacity(8 * (1 + 2 * (1 + SLOTS_PER_CCX * 3)));
            for ccd in 0..8u8 {
                let on = usize::from(ccd) < topology.ccds();
                map.push(if on { ccd } else { 0xff });
                for (ccx, &ccx_cores) in per_ccx.iter().enumerate() {
                    let ccx_on = on && ccx_cores > 0;
                    map.push(if ccx_on { ccx as u8 } else { 0xff });
                    for slot in 0..SLOTS_PER_CCX {
                        if ccx_on && slot < ccx_cores {
                            map.extend_from_slice(&[slot as u8, 1, thread1]);
                        } else {
                            map.extend_from_slice(&[0xff, 0, 0]);
                        }
                    }
                }
            }
            push_entry(&mut out, GROUP_CCX, 3, 0, &map);
            push_entry(
                &mut out,
                GROUP_FABRIC,
                TYPE_SYS_NPS_INFO,
                0,
                &[1, 1, 1, 0, 0, 0, 0, 0],
            );
        }
    }

    push_zero_entry(&mut out, GROUP_MEMORY, 0x0f, 0, 0x138);
    push_zero_entry(&mut out, GROUP_MEMORY, 0x10, 0, 0x400);
    push_zero_entry(&mut out, GROUP_MEMORY, 0x11, 0, 0x884);
    push_zero_entry(&mut out, GROUP_MEMORY, 0x12, 0, 0x100);
    push_zero_entry(&mut out, GROUP_GENERAL, 1, 0, 0x200);
    push_zero_entry(&mut out, GROUP_GENERAL, 3, 0, 0x100);
    push_zero_entry(&mut out, GROUP_GENERAL, 6, 0, 0x100);
    push_zero_entry(&mut out, GROUP_SMBIOS, 8, 0, 0x200);

    let total_size = out.len() as u32;
    out[8..12].copy_from_slice(&total_size.to_le_bytes());
    out
}

fn new_apob(top_of_system_memory: u64, holes: &[MemoryHole]) -> Vec<u8> {
    let header = ApobHeader {
        signature: APOB_SIGNATURE,
        version: U32::new(APOB_VERSION),
        size: U32::new(0),
        first_entry_offset: U32::new(APOB_HEADER_SIZE as u32),
    };
    let mut out = header.as_bytes().to_vec();
    let mut mem_map = SysMemMapHeader {
        top_of_system_memory: U64::new(top_of_system_memory),
        number_of_holes: U32::new(holes.len() as u32),
        reserved: U32::new(0),
    }
    .as_bytes()
    .to_vec();
    for hole in holes {
        let desc = MemHoleDesc {
            base: U64::new(hole.base),
            size: U64::new(hole.size),
            kind: U32::new(hole.kind as u32),
            pad: U32::new(0),
        };
        mem_map.extend_from_slice(desc.as_bytes());
    }
    push_entry(&mut out, GROUP_FABRIC, TYPE_SYS_MEM_MAP, 0, &mem_map);
    out
}

fn push_entry(out: &mut Vec<u8>, group: u32, kind: u32, instance: u32, data: &[u8]) {
    let total_size = (APOB_ENTRY_HEADER_SIZE + data.len()) as u32;
    let hdr = ApobEntryHeader {
        group: U32::new(group),
        kind: U32::new(kind),
        instance: U32::new(instance),
        size: U32::new(total_size),
        hmac: [0; APOB_ENTRY_HEADER_SIZE - 0x10],
    };
    out.extend_from_slice(hdr.as_bytes());
    out.extend_from_slice(data);
}

fn push_zero_entry(out: &mut Vec<u8>, group: u32, kind: u32, instance: u32, total_size: u32) {
    assert!(total_size as usize >= APOB_ENTRY_HEADER_SIZE);
    let hdr = ApobEntryHeader {
        group: U32::new(group),
        kind: U32::new(kind),
        instance: U32::new(instance),
        size: U32::new(total_size),
        hmac: [0; APOB_ENTRY_HEADER_SIZE - 0x10],
    };
    out.extend_from_slice(hdr.as_bytes());
    out.resize(out.len() + total_size as usize - APOB_ENTRY_HEADER_SIZE, 0);
}
