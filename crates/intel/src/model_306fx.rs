//! Intel Haswell-EP (Xeon E5-2600 v3, family 6, model 63, stepping 2).
//!
//! Signature `0x0003_06f2` matches the production microcode entry (rev `0x35`)
//! in the Quanta F06 / OCP Leopard vendor FIT table.

use femu_pc::{CpuModel, CpuTopology, CpuVendor, MsrSpec, SmmFormat};

/// Production Haswell-EP (C0/C1/M0/R2) CPUID signature.
pub const SIGNATURE: u32 = 0x0003_06f2;

const MAX_BASIC: u32 = 0x0d;
const MAX_EXTENDED: u32 = 0x8000_0008;

/// Variable-range MTRR pairs (`IA32_MTRRCAP.VCNT`).
const VARIABLE_MTRRS: u32 = 10;

const CPUID: &[((u32, u32), [u32; 4])] = &[
    ((0x0, 0), [MAX_BASIC, 0x756e_6547, 0x6c65_746e, 0x4965_6e69]),
    // Leaf 1: VMX/SMX/AVX/FMA/F16C cleared to match femu-x86 implemented ISA;
    // MOVBE and RDRAND enabled.
    ((0x1, 0), [SIGNATURE, 0x0010_0800, 0x4ffa_e39f, 0xbfeb_fbff]),
    (
        (0x2, 0),
        [0x7603_6301, 0x00f0_b6ff, 0x0000_0000, 0x00c3_0000],
    ),
    // Deterministic cache parameters: L1D (32 KiB), L1I (32 KiB), L2 (256 KiB), L3 (15 MiB).
    (
        (0x4, 0),
        [0x1c00_4121, 0x01c0_003f, 0x0000_003f, 0x0000_0000],
    ),
    (
        (0x4, 1),
        [0x1c00_4122, 0x01c0_003f, 0x0000_003f, 0x0000_0000],
    ),
    (
        (0x4, 2),
        [0x1c00_4143, 0x01c0_003f, 0x0000_01ff, 0x0000_0000],
    ),
    (
        (0x4, 3),
        [0x1c03_c163, 0x04c0_003f, 0x0000_2fff, 0x0000_0006],
    ),
    (
        (0x5, 0),
        [0x0000_0040, 0x0000_0040, 0x0000_0003, 0x0002_1120],
    ),
    (
        (0x6, 0),
        [0x0000_0077, 0x0000_0002, 0x0000_0009, 0x0000_0000],
    ),
    // Leaf 7.0: Haswell-EP features implemented by femu-x86 (FSGSBASE, BMI1, SMEP,
    // BMI2, ERMS, INVPCID); AVX2/HLE/RTM and unmodeled spec-ctrl MSRs cleared.
    (
        (0x7, 0),
        [0x0000_0000, 0x0000_0789, 0x0000_0000, 0x0000_0000],
    ),
    (
        (0xa, 0),
        [0x0730_0403, 0x0000_0000, 0x0000_0000, 0x0000_0603],
    ),
    // Leaf 0xb is filled dynamically from `CpuTopology` below.
    (
        (0xd, 0),
        [0x0000_0003, 0x0000_0240, 0x0000_0240, 0x0000_0000],
    ),
    (
        (0xd, 1),
        [0x0000_0001, 0x0000_0000, 0x0000_0000, 0x0000_0000],
    ),
    ((0x8000_0000, 0), [MAX_EXTENDED, 0, 0, 0]),
    // LAHF, LZCNT, SYSCALL, NX, PDPE1GB, RDTSCP, Intel 64.
    ((0x8000_0001, 0), [0, 0, 0x0000_0021, 0x2c10_0800]),
    // "Intel(R) Xeon(R) CPU E5-2620 v3 @ 2.40GHz"
    (
        (0x8000_0002, 0),
        [0x6574_6e49, 0x2952_286c, 0x6f65_5820, 0x2952_286e],
    ),
    (
        (0x8000_0003, 0),
        [0x5550_4320, 0x2d35_4520, 0x3032_3632, 0x2033_7620],
    ),
    (
        (0x8000_0004, 0),
        [0x2e32_2040, 0x4847_3034, 0x0000_007a, 0x0000_0000],
    ),
    ((0x8000_0006, 0), [0, 0, 0x0100_6040, 0]),
    ((0x8000_0007, 0), [0, 0, 0, 0x0000_0100]),
    // 46-bit physical (Haswell-EP E5 v3), 48-bit virtual address space.
    ((0x8000_0008, 0), [0x0000_302e, 0, 0, 0]),
];

fn cpuid(leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4] {
    let leaf = match leaf {
        0x8000_0000.. if leaf > MAX_EXTENDED => MAX_BASIC,
        ..0x8000_0000 if leaf > MAX_BASIC => MAX_BASIC,
        _ => leaf,
    };
    if leaf == 0x0b {
        let cores = topology.cores_per_socket();
        let pkg_shift = topology.package_shift();
        return match subleaf {
            0 => [0, 1, 0x0100, topology.apic_id],
            1 => [pkg_shift, cores, 0x0201, topology.apic_id],
            _ => [0, 0, subleaf & 0xff, topology.apic_id],
        };
    }
    let subleaf = if matches!(leaf, 4 | 0xd) { subleaf } else { 0 };
    let entry = CPUID.iter().find(|(key, _)| *key == (leaf, subleaf));
    let mut regs = entry.map_or([0; 4], |(_, regs)| *regs);
    if leaf == 1 {
        regs[1] = (regs[1] & 0x00ff_ffff) | ((topology.apic_id & 0xff) << 24);
    } else if leaf == 4 && subleaf <= 3 {
        let cores_m1 = topology.cores_per_socket().saturating_sub(1);
        regs[0] = (regs[0] & 0x03ff_ffff) | ((cores_m1 & 0x3f) << 26);
        if subleaf == 3 {
            regs[0] = (regs[0] & !0x03ff_c000) | ((cores_m1 & 0xfff) << 14);
        }
    }
    regs
}

fn msrs(cores: usize) -> Vec<MsrSpec> {
    let core_thread = ((cores as u64) << 16) | (cores as u64);
    let mut msrs = vec![
        // IA32_PLATFORM_ID (platform 0).
        MsrSpec::package_ro(0x17, 0x0000_0000_0000_0000),
        // IA32_APIC_BASE: enabled, BSP bit set by Machine for core 0.
        MsrSpec::rw(0x1b, 0x0000_0000_fee0_0800),
        // MSR_CORE_THREAD_COUNT.
        MsrSpec::package_ro(0x35, core_thread),
        // IA32_FEATURE_CONTROL, locked by bit 0.
        MsrSpec::rw(0x3a, 0).with_lock(1),
        // IA32_BIOS_UPDT_TRIG / IA32_BIOS_SIGN_ID.
        MsrSpec::rw(0x79, 0),
        MsrSpec::rw(0x8b, 0),
        // MSR_PLATFORM_INFO: max non-turbo ratio 24 (2.4 GHz), min efficiency 12.
        MsrSpec::package_ro(0xce, 0x0000_0c00_6001_1800),
        // MSR_PKG_CST_CONFIG_CONTROL, locked by bit 15.
        MsrSpec::rw(0xe2, 0x0000_0000_0000_0400).with_lock(1 << 15),
        MsrSpec::rw(0xe4, 0),
        // IA32_MTRRCAP: SMRR (bit 11), WC (bit 10), FIX (bit 8), 10 variable ranges.
        MsrSpec::ro(0xfe, 0x0000_0000_0000_0d00 | u64::from(VARIABLE_MTRRS)),
        MsrSpec::package_rw(0x194, 0x0000_0000_0001_0000), // MSR_FLEX_RATIO
        MsrSpec::package_ro(0x198, 0x0000_2000_0000_1800), // IA32_PERF_STATUS
        MsrSpec::package_rw(0x199, 0x0000_0000_0000_1800), // IA32_PERF_CTL
        MsrSpec::rw(0x1a0, 0x0000_0000_0085_0089),         // IA32_MISC_ENABLE
        MsrSpec::package_rw(0x1a2, 0x0000_0000_0055_0000), // MSR_TEMPERATURE_TARGET (85 C)
        MsrSpec::package_rw(0x1aa, 0x0000_0000_0040_0000), // MSR_MISC_PWR_MGMT
        MsrSpec::package_rw(0x1ad, 0x0000_0000_1e1e_1e20), // MSR_TURBO_RATIO_LIMIT
        MsrSpec::rw(0x1b0, 0x0000_0000_0000_0006),         // IA32_ENERGY_PERF_BIAS
        MsrSpec::package_rw(0x1fc, 0x0000_0000_0004_005d), // MSR_POWER_CTL
        // IA32_MCG_CAP: 22 banks (Haswell-EP has banks 0..=21).
        MsrSpec::ro(0x179, 0x0000_0000_0000_0116),
        MsrSpec::rw(0x17a, 0),                             // IA32_MCG_STATUS
        MsrSpec::rw(0x1f2, 0),                             // IA32_SMRR_PHYSBASE
        MsrSpec::rw(0x1f3, 0),                             // IA32_SMRR_PHYSMASK
        MsrSpec::rw(0x2e0, 0),                             // no-eviction mode
        MsrSpec::rw(0x2ff, 0),                             // IA32_MTRR_DEF_TYPE
        MsrSpec::package_ro(0x606, 0x0000_0000_000a_1003), // MSR_RAPL_POWER_UNIT
        MsrSpec::package_rw(0x610, 0x0000_0000_0000_0000), // MSR_PKG_POWER_LIMIT
        MsrSpec::package_ro(0x614, 0x0000_0000_0000_02a8), // MSR_PKG_POWER_SKU
        MsrSpec::ro(0x619, 0),                             // MSR_DRAM_ENERGY_STATUS
        MsrSpec::rw(0xc000_0080, 0),                       // IA32_EFER
    ];
    // Fixed-range MTRRs and variable-range MTRR pairs.
    msrs.push(MsrSpec::rw(0x250, 0));
    msrs.push(MsrSpec::rw(0x258, 0));
    msrs.push(MsrSpec::rw(0x259, 0));
    msrs.extend((0x268..=0x26f).map(|index| MsrSpec::rw(index, 0)));
    msrs.extend((0x200..0x200 + 2 * VARIABLE_MTRRS).map(|index| MsrSpec::rw(index, 0)));
    msrs
}

/// Xeon E5-2620 v3 (Haswell-EP `0x306f2`) single-socket model.
pub fn e5_2620_v3(cores: usize) -> CpuModel {
    let cores = cores.max(1);
    CpuModel {
        vendor: CpuVendor::Intel,
        signature: SIGNATURE,
        cpuid,
        msrs: msrs(cores),
        cores,
        topology: Vec::new(),
        tsc_mhz: 2400,
        smm_format: SmmFormat::IntelEm64t101,
    }
}
