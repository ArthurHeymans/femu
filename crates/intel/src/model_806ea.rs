//! Intel Kaby Lake-R (8th generation Core U, family 6, model 142, stepping 10),
//! the processor family of the ThinkPad T480.
//!
//! CPUID leaves and MSR reset values follow the Intel SDM for Kaby Lake-U/R
//! (`06-8e-0a`, Core i5-8250U, 4 cores / 8 threads). Features the x86
//! interpreter does not implement (AVX/AVX2, VMX, SMX, SGX, MPX) are masked
//! off so firmware does not execute unsupported instructions.

use femu_pc::{CpuModel, CpuTopology, CpuVendor, MsrSpec};

pub const SIGNATURE: u32 = 0x0008_06ea;

const CPUID: &[((u32, u32), [u32; 4])] = &[
    // Maximum basic leaf 0x16, "GenuineIntel".
    (
        (0x0, 0),
        [0x0000_0016, 0x756e_6547, 0x6c65_746e, 0x4965_6e69],
    ),
    // Leaf 1: SSE4.2/AES/PCLMULQDQ/x2APIC/TSC-deadline/RDRAND masked to what
    // femu-x86 executes (no AVX, FMA, F16C, VMX, SMX).
    ((0x1, 0), [SIGNATURE, 0x0010_0800, 0x4ffa_e38f, 0xbfeb_fbff]),
    (
        (0x2, 0),
        [0x7603_6301, 0x00f0_b5ff, 0x0000_0000, 0x00c3_0000],
    ),
    // Deterministic cache parameters: L1D (32 KiB), L1I (32 KiB), L2 (256 KiB), L3 (6 MiB).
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
        [0x1c00_4143, 0x00c0_003f, 0x0000_03ff, 0x0000_0000],
    ),
    (
        (0x4, 3),
        [0x1c03_c163, 0x02c0_003f, 0x0000_1fff, 0x0000_0006],
    ),
    (
        (0x5, 0),
        [0x0000_0040, 0x0000_0040, 0x0000_0003, 0x0002_1120],
    ),
    (
        (0x6, 0),
        [0x0000_0077, 0x0000_0002, 0x0000_0009, 0x0000_0000],
    ),
    // Leaf 7.0: FSGSBASE, SMEP, ERMS; no AVX2/SGX/MPX or unmodeled speculation MSRs.
    (
        (0x7, 0),
        [0x0000_0000, 0x0000_0281, 0x0000_0000, 0x0000_0000],
    ),
    (
        (0xa, 0),
        [0x0730_0404, 0x0000_0000, 0x0000_0000, 0x0000_0603],
    ),
    // Extended topology: 2 threads/core, 8 logical processors/package.
    (
        (0xb, 0),
        [0x0000_0001, 0x0000_0002, 0x0000_0100, 0x0000_0000],
    ),
    (
        (0xb, 1),
        [0x0000_0004, 0x0000_0008, 0x0000_0201, 0x0000_0000],
    ),
    (
        (0xb, 2),
        [0x0000_0000, 0x0000_0000, 0x0000_0002, 0x0000_0000],
    ),
    // Leaf 0xd.0..1: XSAVE x87 + SSE only (576 bytes).
    (
        (0xd, 0),
        [0x0000_0003, 0x0000_0240, 0x0000_0240, 0x0000_0000],
    ),
    (
        (0xd, 1),
        [0x0000_0001, 0x0000_0000, 0x0000_0000, 0x0000_0000],
    ),
    // Leaf 0x15: TSC/crystal clock ratio (24 MHz crystal * 200 / 3 = 1600 MHz).
    (
        (0x15, 0),
        [0x0000_0003, 0x0000_00c8, 0x016e_3600, 0x0000_0000],
    ),
    // Leaf 0x16: base 1600 MHz, max 3400 MHz, bus 100 MHz.
    (
        (0x16, 0),
        [0x0000_0640, 0x0000_0d48, 0x0000_0064, 0x0000_0000],
    ),
    ((0x8000_0000, 0), [0x8000_0008, 0, 0, 0]),
    // LAHF, SYSCALL, NX, PDPE1GB, RDTSCP, Intel 64.
    ((0x8000_0001, 0), [0, 0, 0x0000_0001, 0x2c10_0800]),
    // "Intel(R) Core(TM) i5-8250U CPU @ 1.60GHz"
    (
        (0x8000_0002, 0),
        [0x6574_6e49, 0x2952_286c, 0x726f_4320, 0x4d54_2865],
    ),
    (
        (0x8000_0003, 0),
        [0x3569_2029, 0x3532_382d, 0x4320_5530, 0x4020_5550],
    ),
    (
        (0x8000_0004, 0),
        [0x362e_3120, 0x7a48_4730, 0x0000_0000, 0x0000_0000],
    ),
    ((0x8000_0006, 0), [0, 0, 0x0100_6040, 0]),
    // Invariant TSC.
    ((0x8000_0007, 0), [0, 0, 0, 0x0000_0100]),
    // 39-bit physical, 48-bit virtual address space.
    ((0x8000_0008, 0), [0x0000_3027, 0, 0, 0]),
];

const MAX_BASIC: u32 = 0x16;
const MAX_EXTENDED: u32 = 0x8000_0008;

fn cpuid(leaf: u32, subleaf: u32, _topology: CpuTopology) -> [u32; 4] {
    let leaf = match leaf {
        0x8000_0000.. if leaf > MAX_EXTENDED => MAX_BASIC,
        ..0x8000_0000 if leaf > MAX_BASIC => MAX_BASIC,
        _ => leaf,
    };
    let subleaf = if matches!(leaf, 4 | 7 | 0xb | 0xd) {
        subleaf
    } else {
        0
    };
    CPUID
        .iter()
        .find(|(key, _)| *key == (leaf, subleaf))
        .map_or([0; 4], |(_, r)| *r)
}

/// Variable-range MTRR pairs (IA32_MTRRCAP.VCNT).
const VARIABLE_MTRRS: u32 = 10;

fn msrs() -> Vec<MsrSpec> {
    let mut msrs = vec![
        MsrSpec::package_ro(0x17, 0x001c_0000_0000_0000), // IA32_PLATFORM_ID (mobile U)
        MsrSpec::rw(0x1b, 0x0000_0000_fee0_0800),         // IA32_APIC_BASE
        // MSR_CORE_THREAD_COUNT: 4 cores, 8 threads.
        MsrSpec::package_ro(0x35, 0x0000_0000_0004_0008),
        MsrSpec::rw(0x3a, 0).with_lock(1), // IA32_FEATURE_CONTROL
        MsrSpec::rw(0x79, 0),              // IA32_BIOS_UPDT_TRIG
        MsrSpec::rw(0x8b, 0),              // IA32_BIOS_SIGN_ID
        // MSR_PLATFORM_INFO: max non-turbo ratio 16 (1.6 GHz), efficiency ratio 4, TDP/ratio programmable.
        MsrSpec::package_ro(0xce, 0x0008_0400_f001_1000),
        MsrSpec::rw(0xe2, 0x0000_0000_0000_0405).with_lock(1 << 15), // MSR_PKG_CST_CONFIG_CONTROL
        MsrSpec::rw(0xe4, 0),                                        // MSR_PMG_IO_CAPTURE_BASE
        // IA32_MTRRCAP: SMRR, write-combining, fixed ranges, 10 variable.
        MsrSpec::ro(0xfe, 0x0000_0000_0000_0d00 | u64::from(VARIABLE_MTRRS)),
        MsrSpec::package_rw(0x194, 0x0000_0000_0001_0000), // MSR_FLEX_RATIO
        MsrSpec::package_ro(0x198, 0x0000_2500_0000_1000), // IA32_PERF_STATUS
        MsrSpec::package_rw(0x199, 0x0000_0000_0000_1000), // IA32_PERF_CTL
        MsrSpec::rw(0x1a0, 0x0000_0000_0085_0089),         // IA32_MISC_ENABLE
        MsrSpec::rw(0x13a, 0),                             // MSR_FEATURE_CONFIG (AES-NI)
        // MSR_OC_MAILBOX (0x150): OC unsupported/locked on U-series.
        // guess: return error status 1 (illegal command) in bits 7:0 instead of 0 (success).
        MsrSpec::package_ro(0x150, 1),
        MsrSpec::rw(0x151, 0).with_lock(1), // MSR_BIOS_DONE (ENABLE_IA_UNTRUSTED)
        MsrSpec::ro(0x179, 0x0000_0000_0000_0c0a), // IA32_MCG_CAP (10 banks, CMCI_P, TES_P)
        MsrSpec::package_rw(0x1a2, 0x0000_0000_0064_0000), // MSR_TEMPERATURE_TARGET (100 C)
        MsrSpec::package_rw(0x1aa, 0x0000_0000_0040_0000), // MSR_MISC_PWR_MGMT
        MsrSpec::package_rw(0x1ad, 0x0000_0000_2222_2222), // MSR_TURBO_RATIO_LIMIT
        MsrSpec::rw(0x1b0, 0x0000_0000_0000_0006), // IA32_ENERGY_PERF_BIAS
        MsrSpec::package_rw(0x1fc, 0x0000_0000_0004_005d), // MSR_POWER_CTL
        MsrSpec::rw(0x2e0, 0),              // MSR_PIC_MSG_CONTROL / NEM
        MsrSpec::rw(0x2e7, 0).with_lock(1), // MSR_LT_LOCK_MEMORY
        MsrSpec::rw(0x2f4, 0),              // MSR_UNCORE_PRMRR_PHYS_BASE
        MsrSpec::rw(0x2f5, 0).with_lock(1 << 10), // MSR_UNCORE_PRMRR_PHYS_MASK (LOCK)
        MsrSpec::rw(0x2ff, 0),              // IA32_MTRR_DEF_TYPE
        MsrSpec::package_rw(0x601, 0),      // MSR_VR_CURRENT_CONFIG
        MsrSpec::package_rw(0x603, 0),      // MSR_VR_MISC_CONFIG (coreboot skylake/soc/msr.h:15)
        MsrSpec::package_ro(0x606, 0x0000_0000_000a_0e03), // MSR_RAPL_POWER_UNIT
        // MSR_PKG_POWER_LIMIT (15 W / 25 W); bit 63 locks both limits.
        MsrSpec::package_rw(0x610, 0x0000_8158_0020_8078).with_lock(1 << 63),
        MsrSpec::package_ro(0x614, 0x0000_0168_0078_0078), // MSR_PKG_POWER_SKU
        MsrSpec::package_rw(0x615, 0),                     // MSR_PL3_CONTROL
        MsrSpec::package_rw(0x636, 0),                     // MSR_VR_MISC_CONFIG2
        MsrSpec::package_rw(0x638, 0),                     // MSR_PP0_POWER_LIMIT
        MsrSpec::package_rw(0x640, 0),                     // MSR_PP1_POWER_LIMIT
        MsrSpec::package_rw(0x65c, 0),                     // MSR_PLATFORM_POWER_LIMIT
        MsrSpec::rw(0x770, 0),                             // IA32_PM_ENABLE (HWP)
        MsrSpec::rw(0xc000_0080, 0),                       // IA32_EFER
    ];
    // Fixed-range MTRRs, SMRR, PRMRR, and variable-range MTRRs.
    msrs.push(MsrSpec::rw(0x1f2, 0)); // IA32_SMRR_PHYSBASE
    msrs.push(MsrSpec::rw(0x1f3, 0)); // IA32_SMRR_PHYSMASK
    msrs.push(MsrSpec::rw(0x1f4, 0)); // MSR_PRMRR_PHYS_BASE
    msrs.push(MsrSpec::rw(0x1f5, 0).with_lock(1 << 10)); // MSR_PRMRR_PHYS_MASK (LOCK)
    msrs.extend(MsrSpec::mtrrs(VARIABLE_MTRRS));
    msrs
}

/// A Core i5-8250U (Kaby Lake-R, 4 cores / 8 threads, 1.6 GHz base).
pub fn i5_8250u() -> CpuModel {
    CpuModel {
        vendor: CpuVendor::Intel,
        signature: SIGNATURE,
        cpuid,
        msrs: msrs(),
        cores: 8,
        topology: Vec::new(),
        tsc_mhz: 1600,
        smm_format: femu_pc::SmmFormat::IntelEm64t101,
    }
}
