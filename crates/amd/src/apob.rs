//! Synthetic AMD PSP Output Block (APOB) builder.
//!
//! ABL populates the APOB in DRAM at BIOS directory entry `0x61`'s destination
//! before releasing x86. PEI modules (such as `ApobPhxPei` and fabric/memory
//! PEIMs) read the system memory map and topology entries from it.

const APOB_SIGNATURE: &[u8; 4] = b"APOB";
const APOB_VERSION: u32 = 0x0018;
const APOB_HEADER_SIZE: usize = 0x10;
const APOB_ENTRY_HEADER_SIZE: usize = 0x30;

pub const GROUP_MEMORY: u32 = 1;
pub const GROUP_CCX: u32 = 3;
pub const GROUP_GENERAL: u32 = 7;
pub const GROUP_SMBIOS: u32 = 8;
pub const GROUP_FABRIC: u32 = 9;

pub const TYPE_SYS_MEM_MAP: u32 = 9;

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
}

pub struct MemoryHole {
    pub base: u64,
    pub size: u64,
    pub kind: HoleType,
}

/// Builds a minimal valid APOB image with a Group 9 / Type 9 system memory map
/// and 1 CPU core.
pub fn build_apob(top_of_system_memory: u64, holes: &[MemoryHole]) -> Vec<u8> {
    build_apob_with_cores(top_of_system_memory, holes, 1)
}

/// Builds a minimal valid APOB image with a Group 9 / Type 9 system memory map
/// and `cores` logical cores (1..=8, 1 thread per core) in CCD 0 / Complex 0.
pub fn build_apob_with_cores(
    top_of_system_memory: u64,
    holes: &[MemoryHole],
    cores: usize,
) -> Vec<u8> {
    let mut out = Vec::new();
    // Header placeholder: signature, version, size, first_entry_offset.
    out.extend_from_slice(APOB_SIGNATURE);
    out.extend_from_slice(&APOB_VERSION.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // patched at end
    out.extend_from_slice(&(APOB_HEADER_SIZE as u32).to_le_bytes());

    // Entry: Group 9 (FABRIC), Type 9 (SYS_MEM_MAP), Instance 0.
    // Layout (Phoenix / openSIL):
    //   +0x00..+0x30: APOB_TYPE_HEADER (group, type, instance, size, 32-byte HMAC)
    //   +0x30: TopOfSystemMemory (u64)
    //   +0x38: NumberOfHoles (u32)
    //   +0x3c: reserved (u32)
    //   +0x40 + i*0x18: MEMORY_HOLE_DESCRIPTOR { base: u64, size: u64, type: u32, pad: u32 }
    let entry_size = (0x40 + holes.len() * 0x18) as u32;
    out.extend_from_slice(&GROUP_FABRIC.to_le_bytes());
    out.extend_from_slice(&TYPE_SYS_MEM_MAP.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // instance 0
    out.extend_from_slice(&entry_size.to_le_bytes());
    out.extend_from_slice(&[0u8; APOB_ENTRY_HEADER_SIZE - 0x10]); // HMAC

    out.extend_from_slice(&top_of_system_memory.to_le_bytes());
    out.extend_from_slice(&(holes.len() as u32).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    for hole in holes {
        out.extend_from_slice(&hole.base.to_le_bytes());
        out.extend_from_slice(&hole.size.to_le_bytes());
        out.extend_from_slice(&(hole.kind as u32).to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
    }

    // Entry: Group 3 (CCX), Type 3, Instance 0: the CCD logical-to-physical
    // map of the Phoenix die (openSIL
    // `APOB_CCD_LOGICAL_TO_PHYSICAL_MAP_TYPE_STRUCT_PHX`): eight CCD slots of
    // { id, one complex { id, eight cores { id, thread present[2] } } },
    // 0xff where absent.
    let mut map = vec![0xffu8; 8 * (1 + 1 + 8 * 3)];
    let core_count = cores.clamp(1, 8);
    map[0] = 0; // CCD 0
    map[1] = 0; // Complex 0
    for core in 0..core_count {
        let off = 2 + core * 3;
        map[off] = core as u8;
        map[off + 1] = 1; // Thread 0 present
        map[off + 2] = 0; // Thread 1 absent (no SMT)
    }
    push_entry(&mut out, GROUP_CCX, 3, 0, &map);
    // Entry: Group 1 (MEMORY), Type 0x10 (APOB_MEM_GENERAL_CONFIGURATION_INFO_TYPE), Instance 0.
    // Queried by ApobPhxDxe / AmdMemRestoreDxeV2 (ApcbRecoveryFlag +0xf5, ApcbInstance +0x30, etc.).
    push_zero_entry(&mut out, GROUP_MEMORY, 0x10, 0, 0x400);
    // Entry: Group 7 (GENERAL), Type 1 (APOB_GEN_CONFIGURATION_INFO_TYPE), Instance 0.
    push_zero_entry(&mut out, GROUP_GENERAL, 1, 0, 0x200);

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
    let mut out = Vec::new();
    out.extend_from_slice(APOB_SIGNATURE);
    out.extend_from_slice(&APOB_VERSION.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // patched at end
    out.extend_from_slice(&(APOB_HEADER_SIZE as u32).to_le_bytes());

    // Group 9 / Type 9: System memory map
    let entry_size = (0x40 + holes.len() * 0x18) as u32;
    out.extend_from_slice(&GROUP_FABRIC.to_le_bytes());
    out.extend_from_slice(&TYPE_SYS_MEM_MAP.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&entry_size.to_le_bytes());
    out.extend_from_slice(&[0u8; APOB_ENTRY_HEADER_SIZE - 0x10]);

    out.extend_from_slice(&top_of_system_memory.to_le_bytes());
    out.extend_from_slice(&(holes.len() as u32).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    for hole in holes {
        out.extend_from_slice(&hole.base.to_le_bytes());
        out.extend_from_slice(&hole.size.to_le_bytes());
        out.extend_from_slice(&(hole.kind as u32).to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
    }

    // Group 3 / Type 3: 8 CCDs × { id; 2 CCXs × { id; N cores × { id, thr[2] } } }
    let per_ccx = match generation {
        crate::psp_boot::Sp3Gen::Rome => 4usize,
        crate::psp_boot::Sp3Gen::Milan => 8usize,
    };
    let core_count = cores.clamp(1, per_ccx);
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
    push_entry(&mut out, GROUP_CCX, 3, 0, &map);
    // Group 9 / Type 0x13: NPS info (+0x30 RequestedNps=1, +0x31 ActualNps=1 -> 1 domain/socket).
    push_entry(&mut out, GROUP_FABRIC, 0x13, 0, &[1, 1, 0, 0, 0, 0, 0, 0]);
    // Group 9 / Type 0x14: SLink/CXL region info (none present).
    push_zero_entry(&mut out, GROUP_FABRIC, 0x14, 0, 0x100);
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
    let mut out = Vec::new();
    out.extend_from_slice(APOB_SIGNATURE);
    out.extend_from_slice(&APOB_VERSION.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // patched at end
    out.extend_from_slice(&(APOB_HEADER_SIZE as u32).to_le_bytes());

    // Group 9 / Type 9 (Instance 0): System memory map.
    let mut mem_map = Vec::with_capacity(0x10 + holes.len() * 0x18);
    mem_map.extend_from_slice(&top_of_system_memory.to_le_bytes());
    mem_map.extend_from_slice(&(holes.len() as u32).to_le_bytes());
    mem_map.extend_from_slice(&0u32.to_le_bytes());
    for hole in holes {
        mem_map.extend_from_slice(&hole.base.to_le_bytes());
        mem_map.extend_from_slice(&hole.size.to_le_bytes());
        mem_map.extend_from_slice(&(hole.kind as u32).to_le_bytes());
        mem_map.extend_from_slice(&0u32.to_le_bytes());
    }
    push_entry(&mut out, GROUP_FABRIC, TYPE_SYS_MEM_MAP, 0, &mem_map);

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

fn push_entry(out: &mut Vec<u8>, group: u32, kind: u32, instance: u32, data: &[u8]) {
    let total_size = (APOB_ENTRY_HEADER_SIZE + data.len()) as u32;
    out.extend_from_slice(&group.to_le_bytes());
    out.extend_from_slice(&kind.to_le_bytes());
    out.extend_from_slice(&instance.to_le_bytes());
    out.extend_from_slice(&total_size.to_le_bytes());
    out.resize(out.len() + APOB_ENTRY_HEADER_SIZE - 0x10, 0);
    out.extend_from_slice(data);
}

fn push_zero_entry(out: &mut Vec<u8>, group: u32, kind: u32, instance: u32, total_size: u32) {
    assert!(total_size as usize >= APOB_ENTRY_HEADER_SIZE);
    out.extend_from_slice(&group.to_le_bytes());
    out.extend_from_slice(&kind.to_le_bytes());
    out.extend_from_slice(&instance.to_le_bytes());
    out.extend_from_slice(&total_size.to_le_bytes());
    out.resize(out.len() + total_size as usize - 0x10, 0);
}
