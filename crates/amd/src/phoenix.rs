//! AMD Phoenix (Ryzen 7040/8040, Family 19h Model 75h, Zen 4) processor and
//! SoC chipset model.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::io::Write;
use std::ops::Range;
use std::rc::Rc;

use femu_bus::{AddressMap, Clock, Device, Hit, Latch, Line, Ram, Width};
use femu_i2c::{DESIGNWARE_MMIO_LEN, DesignWareConfig, DesignWareI2c, I2cBus, I2cSpeed};
use femu_pc::cmos::Cmos;
use femu_pc::ioapic::IoApic;
use femu_pc::nvme::{self, Nvme};
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pc::{Access, Chipset, CpuModel, CpuTopology, CpuVendor, MsrSpec};
use femu_pci::cxl::{CxlType3, CxlType3State};
use femu_pci::{
    Bdf, CMD_BUS_MASTER, CMD_INTX_DISABLE, CMD_MEM_ENABLE, ConfigAddress, Header, Identity,
    PcieFunction,
};
use femu_usb::{XHCI_MMIO_LEN, XhciConfig, XhciController};

use crate::apob::{self, HoleType, MemoryHole};
use crate::fch::{
    AcpiPmTimer, ApmPort, Cf9Reset, FchSmiStatusMmio, FchUarts, PciIntr, PostPort, SwSmiState,
};
use crate::gpio::{AMD_GPIO_MMIO_LEN, AmdGpio};
use crate::iommu::{AmdIommu, IommuTranslator};
use crate::psp_boot::PspBootImage;
use crate::smn::{
    AmdSoc, IOMMU_CAP_HEADER_DEFAULT, IOMMU_CAP_MISC_DEFAULT, IOMMU_CAP_SMN_BASE, MpioTransferAsk,
    Smn, psp_cmd_name,
};

/// AMD IOMMU MMIO window size (512 KiB, matching AMD PPR 55570 D00F2x044).
const IOMMU_MMIO_LEN: u64 = 0x8_0000;

/// AMD Ryzen 9 8945HS (Phoenix / Hawk Point, Family 19h Model 75h Stepping 2).
pub const SIGNATURE: u32 = 0x00a7_0f52;

const AMD_VENDOR: u16 = 0x1022;

/// Default low RAM size (2 GiB). Linux demand-pages the backing `Vec<u8>`.
pub const DEFAULT_TOM: u64 = 0x8000_0000;

/// Default ECAM (MMCONF) base programmed into `MSR_MMIO_CONF_BASE`.
pub const DEFAULT_MMCONF_BASE: u64 = 0xe000_0000;
const MMCONF_BUS_BITS: u64 = 8; // 256 buses (256 MiB)
const MMCONF_MSR_RESET: u64 = DEFAULT_MMCONF_BASE | (MMCONF_BUS_BITS << 2) | 1;

const MSR_MMIO_CONF_BASE: u32 = 0xc001_0058;

const CPUID: &[((u32, u32), [u32; 4])] = &[
    // Leaf 0: "AuthenticAMD", max basic leaf 0x10
    (
        (0x0, 0),
        [0x0000_0010, 0x6874_7541, 0x444d_4163, 0x6974_6e65],
    ),
    // Leaf 1: signature 00a70f52, SSE3..AVX/RDRAND/OSXSAVE, FPU..SSE2/APIC/MTRR/PGE/PAE/MSR/TSC
    // (AES-NI and PCLMULQDQ cleared so firmware/OS use software crypto instead of unimplemented opcodes;
    // EBX[31:24] APIC ID and EBX[23:16] logical processor count patched dynamically).
    ((0x1, 0), [SIGNATURE, 0x0010_0800, 0x7cd8_3209, 0x178b_fbff]),
    // Leaf 7.0: FSGSBASE, BMI1, AVX2, SMEP, BMI2, RDSEED, ADX, SMAP, CLFLUSHOPT (SHA cleared)
    (
        (0x7, 0),
        [0x0000_0000, 0x019c_91a9, 0x0040_0004, 0x0000_0000],
    ),
    // Leaf 5: MONITOR/MWAIT, 64-byte lines, one C0 and one C1 sub-state
    // (the 8945HS's values).
    (
        (0x5, 0),
        [0x0000_0040, 0x0000_0040, 0x0000_0003, 0x0000_0011],
    ),
    // Leaf 6: the APIC timer runs in every C-state (ARAT).
    (
        (0x6, 0),
        [0x0000_0004, 0x0000_0000, 0x0000_0000, 0x0000_0000],
    ),
    // Leaf 0xb: topology
    (
        (0xb, 0),
        [0x0000_0001, 0x0000_0002, 0x0000_0100, 0x0000_0000],
    ),
    (
        (0xb, 1),
        [0x0000_0004, 0x0000_0010, 0x0000_0201, 0x0000_0000],
    ),
    // Leaf 0xd.0..2: XSAVE (x87 + SSE + AVX YMM_Hi128 at offset 0x240, size 0x100 -> total 0x340)
    (
        (0xd, 0),
        [0x0000_0007, 0x0000_0340, 0x0000_0340, 0x0000_0000],
    ),
    (
        (0xd, 1),
        [0x0000_0001, 0x0000_0340, 0x0000_0000, 0x0000_0000],
    ),
    (
        (0xd, 2),
        [0x0000_0100, 0x0000_0240, 0x0000_0000, 0x0000_0000],
    ),
    // Extended leaf 0x8000_0000: "AuthenticAMD", max extended leaf 0x8000_0021
    (
        (0x8000_0000, 0),
        [0x8000_0021, 0x6874_7541, 0x444d_4163, 0x6974_6e65],
    ),
    // Leaf 0x8000_0001: signature + package nibble 5 in EBX, LM/NX/SYSCALL/RDTSCP/1GB pages in EDX.
    (
        (0x8000_0001, 0),
        [SIGNATURE, 0x5000_0000, 0x75c2_37ff, 0x2fd3_fbff],
    ),
    // Brand string: "AMD Ryzen 9 8945HS w/ Radeon 780M Graphics      "
    (
        (0x8000_0002, 0),
        [0x2044_4d41, 0x657a_7952, 0x2039_206e, 0x3534_3938],
    ),
    (
        (0x8000_0003, 0),
        [0x7720_5348, 0x6152_202f, 0x6e6f_6564, 0x3837_2020],
    ),
    (
        (0x8000_0004, 0),
        [0x4720_4d30, 0x6870_6172, 0x0073_6369, 0x0000_0000],
    ),
    // L1 cache
    (
        (0x8000_0005, 0),
        [0xff40_ff40, 0xff40_ff40, 0x2008_0140, 0x2008_0140],
    ),
    // L2 / L3 cache
    (
        (0x8000_0006, 0),
        [0x6000_6400, 0x6400_6400, 0x0400_6140, 0x0080_9140],
    ),
    // Advanced power management (invariant TSC)
    ((0x8000_0007, 0), [0, 0, 0, 0x0000_6599]),
    // Address sizes: 48-bit physical, 48-bit virtual (NC/ApicIdSize patched per core count)
    ((0x8000_0008, 0), [0x0000_3030, 0x3193_f257, 0x0000_4000, 0]),
    // SVM (0x8000_000a): revision 1, 32768 ASIDs, the 8945HS's features.
    // VMRUN isn't implemented; enabling SVM is (EFER.SVME, VM_HSAVE_PA).
    (
        (0x8000_000a, 0),
        [0x0000_0001, 0x0000_8000, 0x0000_0000, 0x1ebf_9cff],
    ),
    // IBS (0x8000_001b): the 8945HS's features (PPR 57019 IbsIdEax, 0BFFh).
    ((0x8000_001b, 0), [0x0000_0bff, 0, 0, 0]),
    // Extended topology (0x8000_001e): ExtendedApicId/CoreId patched per core
    ((0x8000_001e, 0), [0, 0, 0, 0]),
    // SME/SEV (0x8000_001f): none active
    ((0x8000_001f, 0), [0, 0, 0, 0]),
];

fn cpuid(leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4] {
    let subleaf = match leaf {
        0x4 | 0x7 | 0xb | 0xd | 0x1f | 0x8000_001d | 0x8000_0026 => subleaf,
        _ => 0,
    };
    let entry = CPUID.iter().find(|(key, _)| *key == (leaf, subleaf));
    let mut regs = entry.map_or([0; 4], |(_, regs)| *regs);
    let num_cores = topology.cores.max(1) as u32;
    let apic_id = u32::from(topology.apic_id);
    match leaf {
        0x1 => {
            regs[1] = (regs[1] & !0x00ff_0000) | ((num_cores & 0xff) << 16);
        }
        0xb => {
            match subleaf {
                // Subleaf 0 (SMT level): 1 logical processor per core (no SMT).
                0 => {
                    regs[0] = 0;
                    regs[1] = 1;
                    regs[3] = apic_id;
                }
                // Subleaf 1 (Core level): `num_cores` logical processors in package.
                1 => {
                    regs[0] = num_cores.next_power_of_two().trailing_zeros();
                    regs[1] = num_cores;
                    regs[3] = apic_id;
                }
                // Subleaves >= 2: level type 0, ECX[7:0] = subleaf, EDX = x2APIC ID.
                _ => {
                    regs = [0, 0, subleaf & 0xff, apic_id];
                }
            }
        }
        0x8000_0008 => {
            // ECX[7:0] = NC (logical cores - 1), ECX[15:12] = ApicIdSize.
            let nc = num_cores.saturating_sub(1) & 0xff;
            let apic_id_size = if num_cores <= 1 {
                0
            } else {
                num_cores.next_power_of_two().trailing_zeros().min(0xf)
            };
            regs[2] = (regs[2] & !0x0000_f0ff) | (apic_id_size << 12) | nc;
        }
        0x8000_001e => {
            // AMD Processor Topology Information:
            // EAX = ExtendedApicId, EBX[7:0] = CoreId, EBX[15:8] = ThreadsPerCore - 1 (0 = 1 thread).
            regs[0] = apic_id;
            regs[1] = apic_id;
            regs[2] = 0;
        }
        _ => {}
    }
    regs
}

fn msrs() -> Vec<MsrSpec> {
    let mut msrs = vec![
        MsrSpec::rw(0x1b, 0x0000_0000_fee0_0900), // IA32_APIC_BASE (BSP + EN)
        MsrSpec::ro(0xfe, 0x0000_0000_0000_0508), // IA32_MTRRCAP
        MsrSpec::rw(0x277, 0x0007_0406_0007_0406), // IA32_PAT
        MsrSpec::rw(0x2ff, 0x0000_0000_0000_0c06), // IA32_MTRR_DEF_TYPE (WB + FE + E)
        MsrSpec::rw(0xda0, 0),                    // IA32_XSS
        MsrSpec::rw(0xc000_0080, 0),              // IA32_EFER
        MsrSpec::rw(0xc000_0081, 0),              // STAR
        MsrSpec::rw(0xc000_0082, 0),              // LSTAR
        MsrSpec::rw(0xc000_0083, 0),              // CSTAR
        MsrSpec::rw(0xc000_0084, 0),              // SFMASK
        MsrSpec::rw(0xc000_0100, 0),              // FS_BASE
        MsrSpec::rw(0xc000_0101, 0),              // GS_BASE
        MsrSpec::rw(0xc000_0102, 0),              // KERNEL_GS_BASE
        MsrSpec::rw(0xc000_0103, 0),              // TSC_AUX
        // AMD Family 19h MSRs (PSP leaves DRAM + MTRRs + MMCONF initialized)
        MsrSpec::rw(0xc001_0010, 0x001c_0000), // SYS_CFG (MtrrFixDramEn|ModEn|VarDramEn)
        MsrSpec::rw(0xc001_0015, 0x0000_0000_0100_0000), // HWCR (TscFreqSel)
        MsrSpec::rw(0xc001_001a, DEFAULT_TOM), // TOP_MEM
        MsrSpec::rw(0xc001_001d, 0),           // TOP_MEM2
        MsrSpec::rw(0xc001_0020, 0),           // PATCH_LOADER
        MsrSpec::rw(MSR_MMIO_CONF_BASE, MMCONF_MSR_RESET), // MMIO_CONF_BASE
        MsrSpec::rw(0xc001_0061, 0x0000_0000_0000_0070), // PSTATE_CUR_LIM
        MsrSpec::rw(0xc001_0062, 0),           // PSTATE_CTL
        MsrSpec::ro(0xc001_0063, 0),           // PSTATE_STAT
        MsrSpec::rw(0xc001_0064, 0x8000_0138_0000_08a0), // PSTATE_0 (En=1, DfsId=8, Fid=0xa0 -> 4000 MHz)
        MsrSpec::rw(0xc001_0111, 0x0000_0000_0003_0000), // SMM_BASE
        MsrSpec::rw(0xc001_0112, 0),                     // SMM_TSEG_BASE
        MsrSpec::rw(0xc001_0113, 0),                     // SMM_TSEG_MASK
        MsrSpec::rw(0xc001_0114, 0),                     // VM_CR
        MsrSpec::rw(0xc001_0115, 0),                     // IGNNE
        MsrSpec::rw(0xc001_0116, 0),                     // SMM_CTL
        MsrSpec::rw(0xc001_0117, 0),                     // VM_HSAVE_PA
        MsrSpec::rw(0xc000_0104, 0x0000_0001_0000_0000), // TSC_RATIO (1.0)
        MsrSpec::rw(0xc001_0140, 0),                     // OS_VW_ID_LENGTH
        // IBS. The registers are there; femu takes no samples, so nothing
        // ever sets their valid bits. IBS_CTL is read-only with the IBS
        // interrupt on extended LVT 0 (APIC500, the PPR's convention):
        // firmware doesn't program it (openSIL Phoenix doesn't), and Linux
        // finds it valid on both the vendor firmware and coreboot.
        MsrSpec::rw(0xc001_1030, 0),     // IBS_FETCH_CTL
        MsrSpec::rw(0xc001_1031, 0),     // IBS_FETCH_LINADDR
        MsrSpec::rw(0xc001_1032, 0),     // IBS_FETCH_PHYSADDR
        MsrSpec::rw(0xc001_1033, 0),     // IBS_OP_CTL
        MsrSpec::rw(0xc001_1034, 0),     // IBS_OP_RIP
        MsrSpec::rw(0xc001_1035, 0),     // IBS_OP_DATA
        MsrSpec::rw(0xc001_1036, 0),     // IBS_OP_DATA2
        MsrSpec::rw(0xc001_1037, 0),     // IBS_OP_DATA3
        MsrSpec::rw(0xc001_1038, 0),     // IBS_DC_LINADDR
        MsrSpec::rw(0xc001_1039, 0),     // IBS_DC_PHYSADDR
        MsrSpec::ro(0xc001_103a, 0x100), // IBS_CTL: LvtOffsetVal, LvtOffset 0
        MsrSpec::rw(0xc001_103b, 0),     // BP_IBSTGT_RIP
        MsrSpec::rw(0xc001_103c, 0),     // IC_IBS_EXTD_CTL
    ];
    // Fixed-range MTRRs + 8 variable MTRR pairs.
    msrs.push(MsrSpec::rw(0x250, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.push(MsrSpec::rw(0x258, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.push(MsrSpec::rw(0x259, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.extend((0x268..=0x26f).map(|index| MsrSpec::rw(index, 0x1e1e_1e1e_1e1e_1e1e)));
    msrs.extend((0x200..0x210).map(|index| MsrSpec::rw(index, 0)));
    msrs
}

/// Validated Phoenix core count (`1..=8`, 1 thread per core).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoreCount(usize);

impl CoreCount {
    pub const ONE: Self = Self(1);

    pub const fn new(count: usize) -> Option<Self> {
        if count >= 1 && count <= 8 {
            Some(Self(count))
        } else {
            None
        }
    }

    pub const fn get(self) -> usize {
        self.0
    }
}

impl Default for CoreCount {
    fn default() -> Self {
        Self::ONE
    }
}

/// AMD Ryzen 9 8945HS CPU model (single-core default).
pub fn ryzen_8945hs() -> CpuModel {
    ryzen_8945hs_with_cores(CoreCount::ONE)
}

/// AMD Ryzen 9 8945HS CPU model with `cores` logical cores (`1..=8`).
pub fn ryzen_8945hs_with_cores(cores: CoreCount) -> CpuModel {
    CpuModel {
        vendor: CpuVendor::Amd,
        signature: SIGNATURE,
        cpuid,
        msrs: msrs(),
        cores: cores.get(),
        tsc_mhz: 4000,
        smm_format: femu_pc::SmmFormat::Amd64,
    }
}

/// AMD EPYC 8004 (Siena, SP6, Family 19h Model A0h) CPUID signature.
pub const SIENA_SIGNATURE: u32 = 0x00aa_0f02;
/// AMD EPYC 9004 (Genoa, SP5, Family 19h Model 11h) CPUID signature.
pub const GENOA_SIGNATURE: u32 = 0x00a1_0f11;
/// AMD EPYC 9005 (Turin, SP5, Family 1Ah Model 02h) CPUID signature.
pub const TURIN_SIGNATURE: u32 = 0x00b0_0f21;

fn cpuid_epyc(
    leaf: u32,
    subleaf: u32,
    topology: CpuTopology,
    signature: u32,
    package_nibble: u32,
    brand: [[u32; 4]; 3],
    max_ext: u32,
) -> [u32; 4] {
    let mut regs = cpuid(leaf, subleaf, topology);
    let num_cores = topology.cores.max(1) as u32;
    let apic_id = u32::from(topology.apic_id);
    match leaf {
        0x1 => {
            regs[0] = signature;
            if max_ext >= 0x8000_0026 {
                // Advertise x2APIC (ECX bit 21) on SP5/SP6 server CPUs.
                regs[2] |= 1 << 21;
            }
        }
        0x8000_0000 => {
            regs[0] = max_ext;
        }
        0x8000_0001 => {
            regs[0] = signature;
            regs[1] = (regs[1] & 0x0fff_ffff) | (package_nibble << 28);
        }
        0x8000_0002 => regs = brand[0],
        0x8000_0003 => regs = brand[1],
        0x8000_0004 => regs = brand[2],
        0x8000_0026 => {
            // Extended CPU Topology (Zen 5 / Turin):
            // subleaf 0: Core level, subleaf 1: Complex/CCX, subleaf 2: CCD, subleaf 3: Socket.
            let ccx_shift = num_cores.next_power_of_two().trailing_zeros().max(4);
            let socket_shift = ccx_shift + 4;
            match subleaf {
                0 => regs = [0, 1, 0x0100, apic_id],
                1 => regs = [ccx_shift, num_cores, 0x0201, apic_id],
                2 => regs = [ccx_shift, num_cores, 0x0302, apic_id],
                3 => regs = [socket_shift, num_cores, 0x0403, apic_id],
                _ => regs = [0, 0, subleaf & 0xff, apic_id],
            }
        }
        _ => {}
    }
    regs
}

pub(crate) fn epyc_brand(soc: AmdSoc) -> [[u32; 4]; 3] {
    let s = match soc {
        AmdSoc::Siena => "AMD EPYC 8324P 32-Core Processor",
        AmdSoc::Genoa => "AMD EPYC 9354 32-Core Processor",
        AmdSoc::Turin => "AMD EPYC 9355 32-Core Processor",
        AmdSoc::Phoenix => unreachable!("client CPU uses a different brand interface"),
    };
    let mut buf = [0u8; 48];
    let bytes = s.as_bytes();
    let n = bytes.len().min(48);
    buf[..n].copy_from_slice(&bytes[..n]);
    let mut out = [[0u32; 4]; 3];
    for (leaf, leaf_regs) in out.iter_mut().enumerate() {
        for (reg, slot) in leaf_regs.iter_mut().enumerate() {
            let off = leaf * 16 + reg * 4;
            *slot = u32::from_le_bytes(buf[off..off + 4].try_into().unwrap());
        }
    }
    out
}

fn cpuid_siena(leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4] {
    cpuid_epyc(
        leaf,
        subleaf,
        topology,
        SIENA_SIGNATURE,
        8, // SP6 package nibble
        epyc_brand(AmdSoc::Siena),
        0x8000_0026,
    )
}

fn cpuid_genoa(leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4] {
    cpuid_epyc(
        leaf,
        subleaf,
        topology,
        GENOA_SIGNATURE,
        4, // SP5 package nibble
        epyc_brand(AmdSoc::Genoa),
        0x8000_0026,
    )
}

fn cpuid_turin(leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4] {
    cpuid_epyc(
        leaf,
        subleaf,
        topology,
        TURIN_SIGNATURE,
        4, // SP5 package nibble
        epyc_brand(AmdSoc::Turin),
        0x8000_0026,
    )
}

/// Returns the [`CpuModel`] for an [`AmdSoc`] with `cores` logical cores.
pub fn cpu_model_for(soc: AmdSoc, cores: CoreCount) -> CpuModel {
    let mut cpu_msrs = msrs();
    if soc == AmdSoc::Turin {
        // Turin PSP/ABL initializes MMIO_CONF_BASE to 0x3ffb_0000_0000 with BusRange=9 (512 buses).
        if let Some(spec) = cpu_msrs.iter_mut().find(|m| m.index == MSR_MMIO_CONF_BASE) {
            *spec = MsrSpec::rw(MSR_MMIO_CONF_BASE, 0x0000_3ffb_0000_0025);
        }
        // x2APIC MSRs (0x800..0x83f) used by Turin MP/SMM bring-up.
        cpu_msrs.extend([
            MsrSpec::ro(0x802, 0),           // IA32_X2APIC_APICID (BSP = 0)
            MsrSpec::ro(0x803, 0x0005_0014), // IA32_X2APIC_VERSION
            MsrSpec::rw(0x808, 0),           // IA32_X2APIC_TPR
            MsrSpec::rw(0x80b, 0),           // IA32_X2APIC_EOI
            MsrSpec::rw(0x80f, 0x1ff),       // IA32_X2APIC_SIVR
            MsrSpec::rw(0x828, 0),           // IA32_X2APIC_ESR
            MsrSpec::rw(0x830, 0),           // IA32_X2APIC_ICR
            MsrSpec::rw(0x832, 0x1_0000),    // IA32_X2APIC_LVT_TIMER
            MsrSpec::rw(0x833, 0x1_0000),    // IA32_X2APIC_LVT_THERMAL
            MsrSpec::rw(0x834, 0x1_0000),    // IA32_X2APIC_LVT_PMI
            MsrSpec::rw(0x835, 0x1_0000),    // IA32_X2APIC_LVT_LINT0
            MsrSpec::rw(0x836, 0x1_0000),    // IA32_X2APIC_LVT_LINT1
            MsrSpec::rw(0x837, 0x1_0000),    // IA32_X2APIC_LVT_ERROR
            MsrSpec::rw(0x838, 0),           // IA32_X2APIC_INIT_COUNT
            MsrSpec::ro(0x839, 0),           // IA32_X2APIC_CUR_COUNT
            MsrSpec::rw(0x83e, 0),           // IA32_X2APIC_DIV_CONF
        ]);
    }
    match soc {
        AmdSoc::Phoenix => ryzen_8945hs_with_cores(cores),
        AmdSoc::Siena => CpuModel {
            vendor: CpuVendor::Amd,
            signature: SIENA_SIGNATURE,
            cpuid: cpuid_siena,
            msrs: cpu_msrs,
            cores: cores.get(),
            tsc_mhz: 2650,
            smm_format: femu_pc::SmmFormat::Amd64,
        },
        AmdSoc::Genoa => CpuModel {
            vendor: CpuVendor::Amd,
            signature: GENOA_SIGNATURE,
            cpuid: cpuid_genoa,
            msrs: cpu_msrs,
            cores: cores.get(),
            tsc_mhz: 3250,
            smm_format: femu_pc::SmmFormat::Amd64,
        },
        AmdSoc::Turin => CpuModel {
            vendor: CpuVendor::Amd,
            signature: TURIN_SIGNATURE,
            cpuid: cpuid_turin,
            msrs: cpu_msrs,
            cores: cores.get(),
            tsc_mhz: 3550,
            smm_format: femu_pc::SmmFormat::Amd64,
        },
    }
}

/// Shared DF4 (`00:18.0..7`) PCI config space, aliased into SMN at `0x4900_0000..0x4900_7fff`.
type SharedDf = Rc<RefCell<[PcieFunction; 8]>>;

struct DfView(SharedDf, usize);

impl Device for DfView {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.0.borrow_mut()[self.1].read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.0.borrow_mut()[self.1].write(offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("df_f{}[{offset:#x}]", self.1))
    }
}

fn default_df_functions() -> SharedDf {
    let funcs = std::array::from_fn(|f| {
        let mut func = PcieFunction::new(amd(
            0x14f0 + f as u16,
            0x00,
            0x06_00_00,
            if f == 0 { 0x80 } else { 0x00 },
        ));
        for i in 0..6 {
            func.header.set_unused_bar(i);
        }
        func
    });
    Rc::new(RefCell::new(funcs))
}

/// AMD Phoenix Host Bridge (`00:00.0`, `1022:14e8`) with SMN index/data pairs
/// and DF4 SMN alias (`0x4900_0000..0x4900_7fff` -> `00:18.0..7`).
pub struct HostBridge {
    header: Header,
    extra: Latch<0xc0>,
    smn_idx_60: u32,
    smn_idx_b8: u32,
    smn_idx_c4: u32,
    rb_index: u8,
    pub smn: Rc<RefCell<Smn>>,
    df: SharedDf,
}

impl HostBridge {
    pub fn new(smn: Rc<RefCell<Smn>>) -> Self {
        Self::with_df(smn, default_df_functions())
    }

    fn with_df(smn: Rc<RefCell<Smn>>, df: SharedDf) -> Self {
        Self {
            header: Header::new(Identity {
                vendor: AMD_VENDOR,
                device: 0x14e8,
                revision: 0x00,
                class: 0x06_00_00,
                header_type: 0x80,
            }),
            extra: Latch::default(),
            smn_idx_60: 0,
            smn_idx_b8: 0,
            smn_idx_c4: 0,
            rb_index: 0,
            smn,
            df,
        }
    }

    pub fn set_rb_index(&mut self, rb: u8) {
        self.rb_index = rb;
    }

    fn smn_read(&self, addr: u32) -> u32 {
        if (0x4900_0000..0x4900_8000).contains(&addr) {
            let func = ((addr >> 12) & 7) as usize;
            let reg = u64::from(addr & 0xffc);
            return self.df.borrow_mut()[func].read(reg, Width::B4) as u32;
        }
        self.smn.borrow_mut().read(addr)
    }

    fn smn_write(&self, addr: u32, val: u32) {
        if (0x4900_0000..0x4900_8000).contains(&addr) {
            let func = ((addr >> 12) & 7) as usize;
            let reg = u64::from(addr & 0xffc);
            self.df.borrow_mut()[func].write(reg, Width::B4, u64::from(val));
            return;
        }
        self.smn.borrow_mut().write(addr, val);
    }
}

impl Device for HostBridge {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset < 0x40 {
            return self.header.read(offset, width);
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let val = match aligned {
            0x60 => self.smn_idx_60,
            0x64 => self.smn_read(self.smn_idx_60),
            0x70 => u32::from(self.rb_index),
            0xb8 => self.smn_idx_b8,
            0xbc => self.smn_read(self.smn_idx_b8),
            0xc4 => self.smn_idx_c4,
            0xc8 => self.smn_read(self.smn_idx_c4),
            _ => return self.extra.read(offset - 0x40, width),
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset < 0x40 {
            self.header.write(offset, width, value);
            return;
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let shifted = ((value as u32) << shift) & mask;
        match aligned {
            0x60 => self.smn_idx_60 = (self.smn_idx_60 & !mask) | shifted,
            0x64 => {
                let cur = if width == Width::B4 {
                    0
                } else {
                    self.smn_read(self.smn_idx_60)
                };
                self.smn_write(self.smn_idx_60, (cur & !mask) | shifted);
            }
            0xb8 => self.smn_idx_b8 = (self.smn_idx_b8 & !mask) | shifted,
            0xbc => {
                let cur = if width == Width::B4 {
                    0
                } else {
                    self.smn_read(self.smn_idx_b8)
                };
                self.smn_write(self.smn_idx_b8, (cur & !mask) | shifted);
            }
            0xc4 => self.smn_idx_c4 = (self.smn_idx_c4 & !mask) | shifted,
            0xc8 => {
                let cur = if width == Width::B4 {
                    0
                } else {
                    self.smn_read(self.smn_idx_c4)
                };
                self.smn_write(self.smn_idx_c4, (cur & !mask) | shifted);
            }
            _ => self.extra.write(offset - 0x40, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & !3 {
            0x60 => Some("smn_index_60".into()),
            0x64 => Some(format!("smn[{:#010x}]", self.smn_idx_60)),
            0xb8 => Some("smn_index".into()),
            0xbc => Some(format!("smn[{:#010x}]", self.smn_idx_b8)),
            0xc4 => Some("smn_index_c4".into()),
            0xc8 => Some(format!("smn[{:#010x}]", self.smn_idx_c4)),
            _ if offset < 0x40 => self.header.name(offset),
            _ => None,
        }
    }
}

/// Port 0xcd6/0xcd7 AMD FCH PMIO index/data pair.
struct FchPmioPort {
    index: u8,
    regs: [u8; 256],
}

impl Default for FchPmioPort {
    fn default() -> Self {
        let mut regs = [0u8; 256];
        // AcpiPm1EvtBlk = 0x0800, AcpiPm1CntBlk = 0x0804, AcpiPmTmrBlk = 0x0808
        regs[0x60] = 0x00;
        regs[0x61] = 0x08;
        regs[0x62] = 0x04;
        regs[0x63] = 0x08;
        regs[0x64] = 0x08;
        regs[0x65] = 0x08;
        // AcpiMmioEn: 0xfed8_0000 enabled (bit 0 = 1)
        regs[0x04] = 0x01;
        Self { index: 0, regs }
    }
}

impl Device for FchPmioPort {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        match offset {
            0 => u64::from(self.index),
            1 => {
                let mut val = 0u64;
                for i in 0..width.bytes() {
                    let idx = self.index.wrapping_add(i as u8) as usize;
                    val |= u64::from(self.regs[idx]) << (8 * i);
                }
                val
            }
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match offset {
            0 => self.index = value as u8,
            1 => {
                for i in 0..width.bytes() {
                    let idx = self.index.wrapping_add(i as u8) as usize;
                    self.regs[idx] = (value >> (8 * i)) as u8;
                }
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("pmio_index".into()),
            1 => Some(format!("pmio[{:#04x}]", self.index)),
            _ => None,
        }
    }
}

/// Read-only MMIO view of the shared mutable SPI flash (for ROM2 `0xff00_0000..`).
struct SharedFlash(Rc<RefCell<Vec<u8>>>);

impl SharedFlash {
    fn len(&self) -> usize {
        self.0.borrow().len()
    }
}

impl Device for SharedFlash {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let data = self.0.borrow();
        let mut val = 0u64;
        for i in 0..width.bytes() {
            let off = (offset + i) as usize;
            let b = data.get(off).copied().unwrap_or(0xff);
            val |= u64::from(b) << (8 * i);
        }
        val
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn name(&self, _offset: u64) -> Option<String> {
        Some("flash".into())
    }
}

/// AMD FCH SPI100 controller at `0xfec1_0000` (backed by a Winbond W25Q256JV 32 MiB flash).
///
/// Enforces WREN (`0x06`), `SPI_RestrictedCmd` (`0x04..0x0c`), ROM Armor
/// lockdown (`SPI_CNTRL0.ILLEGAL_ACCESS` bit 21 W1C), and protected flash
/// ranges (e.g. active PSP A/B slot bounds).
struct FchSpi {
    regs: [u8; 0x100],
    flash: Rc<RefCell<Vec<u8>>>,
    wel: bool,
    ext_addr: u8,
    four_byte_mode: bool,
    rom_armor_active: bool,
    protected_ranges: Vec<(String, Range<u32>)>,
    illegal_accesses: u64,
    events: Vec<String>,
}

impl FchSpi {
    #[cfg(test)]
    fn new(flash: Rc<RefCell<Vec<u8>>>) -> Self {
        let len = flash.borrow().len();
        // On 32 MiB AMD platforms, ROM2 (0xff00_0000..) maps the top 16 MiB bank
        // so 3-byte SPI commands default to the top 16 MiB Extended Address bank.
        let ext_addr = (len >> 24).saturating_sub(1) as u8;
        Self::with_options(flash, ext_addr, false, Vec::new())
    }

    fn with_options(
        flash: Rc<RefCell<Vec<u8>>>,
        ext_addr: u8,
        rom_armor_active: bool,
        protected_ranges: Vec<(String, Range<u32>)>,
    ) -> Self {
        let len = flash.borrow().len();
        let mut regs = [0u8; 0x100];
        // SPI_CNTRL0: SpiHostAccessRomEn (bit 23) = 1.
        regs[0x02] = 0x80;
        // On >16 MiB flash parts, PSP enables 32-bit SPI ROM addressing
        // (SPIx50 SPI_ROM_ADDR32_CTRL0 bit 0 = 1) and maps ROM3 at 0xfd_0000_0000
        // (SPIx60/SPIx64). SPIx5C (SPI_ROM_PAGE) is inverted from the top 16 MiB
        // bank (0 = top 16 MiB, 1 = next 16 MiB down, etc.).
        let max_bank = (len >> 24).saturating_sub(1) as u8;
        regs[0x5c] = (3 ^ ext_addr) & max_bank;
        if len > 16 * 1024 * 1024 {
            regs[0x50] = 0x01;
            regs[0x60..0x64].copy_from_slice(&0x0000_0000u32.to_le_bytes());
            regs[0x64..0x68].copy_from_slice(&0x0000_00fdu32.to_le_bytes());
        }
        Self {
            regs,
            flash,
            wel: false,
            ext_addr,
            four_byte_mode: len > 16 * 1024 * 1024,
            rom_armor_active,
            protected_ranges,
            illegal_accesses: 0,
            events: Vec::new(),
        }
    }

    fn enable_rom_armor(&mut self, reason: &str) {
        if !self.rom_armor_active {
            self.rom_armor_active = true;
            self.events.push(format!("SPI LOCKDOWN enabled ({reason})"));
        }
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }

    fn record_illegal(&mut self, detail: String) {
        // SPI_CNTRL0 bit 21 (byte 2 bit 5) = ILLEGAL_ACCESS (W1C).
        self.regs[0x02] |= 1 << 5;
        self.illegal_accesses += 1;
        self.events.push(format!("SPI ILLEGAL_ACCESS {detail}"));
    }

    fn is_restricted_cmd(&self, cmd: u8) -> bool {
        cmd != 0 && self.regs[0x04..0x0c].contains(&cmd)
    }

    fn check_protected_range(&self, addr: usize, len: usize) -> Option<&str> {
        let start = addr as u32;
        let end = start.saturating_add(len as u32);
        for (name, range) in &self.protected_ranges {
            if start < range.end && end > range.start {
                return Some(name.as_str());
            }
        }
        None
    }

    fn addr_from_fifo(&self, force_4b: bool) -> (usize, usize) {
        if force_4b || self.four_byte_mode {
            let a = ((self.regs[0x80] as usize) << 24)
                | ((self.regs[0x81] as usize) << 16)
                | ((self.regs[0x82] as usize) << 8)
                | (self.regs[0x83] as usize);
            (a, 4)
        } else {
            let a = ((self.ext_addr as usize) << 24)
                | ((self.regs[0x80] as usize) << 16)
                | ((self.regs[0x81] as usize) << 8)
                | (self.regs[0x82] as usize);
            (a, 3)
        }
    }

    fn execute(&mut self) {
        let cmd = self.regs[0x45];
        let tx = usize::from(self.regs[0x48]).min(70);
        let rx = usize::from(self.regs[0x4b]).min(70);

        if self.is_restricted_cmd(cmd) {
            self.record_illegal(format!("cmd={cmd:#04x} blocked by SPI_RestrictedCmd"));
            self.regs[0x47] &= !0x80;
            return;
        }

        let len = self.flash.borrow().len();
        let rx_base = 0x80 + tx;
        let write_rx = |regs: &mut [u8], i: usize, b: u8| {
            let dst = rx_base + i;
            if dst < 0xc8 {
                regs[dst] = b;
            }
        };
        match cmd {
            // RDID: Winbond W25Q256JV (32 MiB) or W25Q128JV (16 MiB)
            0x9f => {
                let cap = if len <= 16 * 1024 * 1024 { 0x18 } else { 0x19 };
                let id = [0xefu8, 0x40, cap];
                for (i, &b) in id.iter().enumerate().take(rx) {
                    write_rx(&mut self.regs, i, b);
                }
            }
            // REMS
            0x90 => {
                let id = [0xefu8, 0x18];
                for i in 0..rx {
                    write_rx(&mut self.regs, i, id[i & 1]);
                }
            }
            0x06 => self.wel = true,
            0x04 => self.wel = false,
            0xb7 => self.four_byte_mode = true,
            0xe9 => self.four_byte_mode = false,
            0xc5 if tx >= 1 => self.ext_addr = self.regs[0x80],
            0xc8 => {
                for i in 0..rx {
                    write_rx(&mut self.regs, i, self.ext_addr);
                }
            }
            // RDSR: bit 0 = BUSY(0), bit 1 = WEL
            0x05 => {
                let sr = if self.wel { 0x02 } else { 0x00 };
                for i in 0..rx {
                    write_rx(&mut self.regs, i, sr);
                }
            }
            // RDSR2 / RDSR3
            0x35 | 0x15 => {
                let sr = if cmd == 0x15 && self.four_byte_mode {
                    0x01
                } else {
                    0x00
                };
                for i in 0..rx {
                    write_rx(&mut self.regs, i, sr);
                }
            }
            // READ / FAST_READ (3-byte or 4-byte)
            0x03 | 0x0b | 0x13 | 0x0c if len > 0 => {
                let force_4b = matches!(cmd, 0x13 | 0x0c);
                let (addr, hdr) = self.addr_from_fifo(force_4b);
                if tx >= hdr {
                    let flash = self.flash.borrow();
                    // AMD SPI100 FIFO spans 0x80..0xc8 (72 bytes); stop before control regs.
                    for i in 0..rx {
                        write_rx(&mut self.regs, i, flash[(addr + i) % len]);
                    }
                }
            }
            // Page Program (3-byte or 4-byte)
            0x02 | 0x12 if len > 0 => {
                let (addr, hdr) = self.addr_from_fifo(cmd == 0x12);
                let data_len = tx.saturating_sub(hdr);
                if self.rom_armor_active {
                    self.record_illegal(format!(
                        "PROGRAM cmd={cmd:#04x} addr={addr:#x} len={data_len:#x} blocked by ROM Armor"
                    ));
                } else if !self.wel {
                    self.record_illegal(format!(
                        "PROGRAM cmd={cmd:#04x} addr={addr:#x} len={data_len:#x} without WREN"
                    ));
                } else if let Some(region) = self.check_protected_range(addr, data_len) {
                    self.record_illegal(format!(
                        "PROGRAM cmd={cmd:#04x} addr={addr:#x} len={data_len:#x} overlaps protected {region}"
                    ));
                } else if data_len > 0 {
                    let mut flash = self.flash.borrow_mut();
                    for i in 0..data_len {
                        let off = (addr + i) % len;
                        flash[off] &= self.regs[0x80 + hdr + i];
                    }
                    self.events
                        .push(format!("SPI PROGRAM addr={addr:#x} len={data_len:#x}"));
                }
                self.wel = false;
            }
            // 4K Sector Erase
            0x20 | 0x21 if len > 0 => {
                let (addr, hdr) = self.addr_from_fifo(cmd == 0x21);
                let base = addr & !0xfff;
                if self.rom_armor_active {
                    self.record_illegal(format!(
                        "ERASE_4K cmd={cmd:#04x} addr={base:#x} blocked by ROM Armor"
                    ));
                } else if !self.wel {
                    self.record_illegal(format!(
                        "ERASE_4K cmd={cmd:#04x} addr={base:#x} without WREN"
                    ));
                } else if let Some(region) = self.check_protected_range(base, 0x1000) {
                    self.record_illegal(format!(
                        "ERASE_4K cmd={cmd:#04x} addr={base:#x} overlaps protected {region}"
                    ));
                } else if tx >= hdr {
                    let mut flash = self.flash.borrow_mut();
                    for i in 0..0x1000 {
                        flash[(base + i) % len] = 0xff;
                    }
                    self.events.push(format!("SPI ERASE_4K addr={base:#x}"));
                }
                self.wel = false;
            }
            // 64K Block Erase
            0xd8 | 0xdc if len > 0 => {
                let (addr, hdr) = self.addr_from_fifo(cmd == 0xdc);
                let base = addr & !0xffff;
                if self.rom_armor_active {
                    self.record_illegal(format!(
                        "ERASE_64K cmd={cmd:#04x} addr={base:#x} blocked by ROM Armor"
                    ));
                } else if !self.wel {
                    self.record_illegal(format!(
                        "ERASE_64K cmd={cmd:#04x} addr={base:#x} without WREN"
                    ));
                } else if let Some(region) = self.check_protected_range(base, 0x1_0000) {
                    self.record_illegal(format!(
                        "ERASE_64K cmd={cmd:#04x} addr={base:#x} overlaps protected {region}"
                    ));
                } else if tx >= hdr {
                    let mut flash = self.flash.borrow_mut();
                    for i in 0..0x1_0000 {
                        flash[(base + i) % len] = 0xff;
                    }
                    self.events.push(format!("SPI ERASE_64K addr={base:#x}"));
                }
                self.wel = false;
            }
            _ => {}
        }
        // Clear ExecuteOpCode (bit 7 of 0x47).
        self.regs[0x47] &= !0x80;
    }
}

impl Device for FchSpi {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut val = 0u64;
        for i in 0..width.bytes() {
            let off = (offset + i) as usize;
            let b = if off < self.regs.len() {
                self.regs[off]
            } else {
                0
            };
            val |= u64::from(b) << (8 * i);
        }
        val
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut trigger = false;
        for i in 0..width.bytes() {
            let off = (offset + i) as usize;
            let b = (value >> (8 * i)) as u8;
            if off < self.regs.len() {
                // SPI_CNTRL0 byte 2 bit 5 (ILLEGAL_ACCESS) is W1C.
                if off == 0x02 {
                    let prev_illegal = self.regs[0x02] & (1 << 5);
                    let next_illegal = if (b & (1 << 5)) != 0 { 0 } else { prev_illegal };
                    self.regs[0x02] = (b & !(1 << 5)) | next_illegal;
                } else if (0x04..0x0c).contains(&off) {
                    // SPI_RestrictedCmd registers: log newly configured restricted opcodes.
                    if b != 0 && self.regs[off] != b {
                        self.events
                            .push(format!("SPI RESTRICTED_CMD[{:#x}] <= {b:#04x}", off - 0x04));
                    }
                    self.regs[off] = b;
                } else {
                    self.regs[off] = b;
                }
                if off == 0x47 && (b & 0x80) != 0 {
                    trigger = true;
                }
            }
        }
        if trigger {
            self.execute();
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("fch_spi[{:#x}]", offset))
    }
}

/// HPET timer comparator state.
#[derive(Default)]
struct HpetTimer {
    config: u64,
    comparator: u64,
    period: u64,
    armed: bool,
    /// Set by `VAL_SET_CNF` (bit 6) in periodic mode: the next comparator write
    /// loads the accumulator, and the write after sets the period.
    val_set_next_period: bool,
}

/// HPET at `0xfed0_0000` (14.31818 MHz main counter, 3 timers with IRQ delivery).
pub(crate) struct Hpet {
    clock: Clock,
    config: u64,
    int_status: u64,
    counter_offset: u64,
    timers: [HpetTimer; 3],
    regs: Latch<0x400>,
}

impl Hpet {
    pub(crate) fn new(clock: Clock) -> Self {
        Self {
            clock,
            config: 0,
            int_status: 0,
            counter_offset: 0,
            timers: [
                HpetTimer::default(),
                HpetTimer::default(),
                HpetTimer::default(),
            ],
            regs: Latch::default(),
        }
    }

    fn raw_ticks(&self) -> u64 {
        // 14.31818 MHz ~ ns * 14_318_180 / 1_000_000_000
        ((u128::from(self.clock.now()) * 14_318_180) / 1_000_000_000) as u64
    }

    fn counter(&self) -> u64 {
        self.raw_ticks().wrapping_sub(self.counter_offset)
    }

    pub(crate) fn next_event_ns(&self) -> Option<u64> {
        if self.config & 1 == 0 {
            return None;
        }
        let now_ticks = self.counter();
        let now_ns = self.clock.now();
        self.timers
            .iter()
            .filter(|t| t.armed && (t.config & (1 << 2)) != 0)
            .map(|t| {
                let rem_ticks = t.comparator.saturating_sub(now_ticks);
                // Convert 14.31818 MHz ticks back to nanoseconds (rounding up).
                let rem_ns = (u128::from(rem_ticks) * 1_000_000_000).div_ceil(14_318_180) as u64;
                now_ns.saturating_add(rem_ns)
            })
            .min()
    }

    pub(crate) fn tick(&mut self, ioapic: &mut IoApic) {
        if self.config & 1 == 0 {
            return;
        }
        let now = self.counter();
        let legacy_rt = self.config & 2 != 0;
        for (i, t) in self.timers.iter_mut().enumerate() {
            let level = t.config & (1 << 1) != 0;
            let irq = if legacy_rt && i == 0 {
                2
            } else if legacy_rt && i == 1 {
                8
            } else {
                ((t.config >> 9) & 0x1f) as u8
            };
            if t.armed && (t.config & (1 << 2)) != 0 && now >= t.comparator {
                if level {
                    self.int_status |= 1 << i;
                } else {
                    ioapic.raise(irq);
                }
                let periodic = t.config & (1 << 3) != 0;
                if periodic && t.period > 0 {
                    let next = t.comparator.wrapping_add(t.period);
                    t.comparator = if next <= now {
                        now.wrapping_add(t.period)
                    } else {
                        next
                    };
                } else {
                    t.armed = false;
                }
            }
            if level {
                let asserted = (self.int_status & (1 << i)) != 0 && (t.config & (1 << 2)) != 0;
                ioapic.set_level(irq, asserted);
            }
        }
    }
}

impl Device for Hpet {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = offset & !7;
        let shift = (offset & 7) * 8;
        let val = match aligned {
            // General Capabilities & ID: 69841279 fs period (14.31818 MHz), 64-bit counter, 3 timers, AMD vendor
            0x00 => {
                (69_841_279u64 << 32) | (0x1022u64 << 16) | (1 << 15) | (1 << 13) | (2 << 8) | 1
            }
            0x10 => self.config,
            0x20 => self.int_status,
            0xf0 => self.counter(),
            // Timer 0/1/2 Config & Capabilities: INT_ROUTE_CAP = IRQs 0..23, 64-bit, periodic capable.
            0x100 | 0x120 | 0x140 => {
                let idx = ((aligned - 0x100) / 0x20) as usize;
                let rw = self.timers[idx].config & 0x0000_0000_0000_7fcf;
                rw | (0x00ff_ffffu64 << 32) | (1 << 5) | (1 << 4)
            }
            0x108 | 0x128 | 0x148 => {
                let idx = ((aligned - 0x108) / 0x20) as usize;
                self.timers[idx].comparator
            }
            _ => return self.regs.read(offset, width),
        };
        (val >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = offset & !7;
        let shift = (offset & 7) * 8;
        let mask = width.mask() << shift;
        let shifted = (value << shift) & mask;
        match aligned {
            0x00 => {}
            0x10 => self.config = (self.config & !mask) | shifted,
            0x20 => self.int_status &= !shifted,
            0xf0 => {
                let cur = self.counter();
                let next = (cur & !mask) | shifted;
                self.counter_offset = self.raw_ticks().wrapping_sub(next);
            }
            0x100 | 0x120 | 0x140 => {
                let idx = ((aligned - 0x100) / 0x20) as usize;
                let t = &mut self.timers[idx];
                t.config = (t.config & !mask) | shifted;
                if t.config & (1 << 6) != 0 {
                    t.val_set_next_period = true;
                }
            }
            0x108 | 0x128 | 0x148 => {
                let idx = ((aligned - 0x108) / 0x20) as usize;
                let t = &mut self.timers[idx];
                let periodic = t.config & (1 << 3) != 0;
                if periodic && t.config & (1 << 6) != 0 {
                    // VAL_SET_CNF is set: write loads the comparator, then auto-clears.
                    t.comparator = (t.comparator & !mask) | shifted;
                    t.config &= !(1 << 6);
                    t.armed = true;
                } else if periodic && t.val_set_next_period {
                    // Second write after VAL_SET_CNF loads the period.
                    t.period = (t.period & !mask) | shifted;
                    t.val_set_next_period = false;
                    t.armed = true;
                } else {
                    t.comparator = (t.comparator & !mask) | shifted;
                    if periodic {
                        t.period = t.comparator;
                    }
                    t.armed = true;
                }
            }
            _ => self.regs.write(offset, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & !7 {
            0x00 => Some("hpet_cap".into()),
            0x10 => Some("hpet_cfg".into()),
            0x20 => Some("hpet_sts".into()),
            0xf0 => Some("hpet_cnt".into()),
            _ => None,
        }
    }
}

/// FCH ACPI MMIO block at `0xfed8_0000` (8 KiB) with AOAC `DEVCTRL`/`DEVSTS` handshake.
#[derive(Default)]
struct FchAcpiMmio(Latch<0x2000>);

impl FchAcpiMmio {
    const AOAC_BASE: u64 = 0x1e40;
    const READY: u64 = 0x07;

    fn powered(&mut self, device: u64) -> bool {
        let status = self.read(Self::AOAC_BASE + 2 * device + 1, Width::B1);
        status & Self::READY == Self::READY
    }
}

impl Device for FchAcpiMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.0.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        // PMxC0 S5_RESET_STATUS is write-1-to-clear. A normal power-on leaves
        // no reason (Linux on the vendor firmware prints none).
        const S5_RESET_STATUS: std::ops::Range<u64> = 0x3c0..0x3c4;
        if S5_RESET_STATUS.contains(&offset) {
            let current = self.0.read(offset, width);
            self.0.write(offset, width, current & !value);
            return;
        }
        self.0.write(offset, width, value);
        // AOAC device control/status pairs live at 0x1e40..0x1e80:
        // even byte = DEVCTRL (bit 3 = PWR_ON_DEV), odd byte = DEVSTS (0x07 = powered on).
        let bytes = width.bytes();
        for i in 0..bytes {
            let off = offset + i;
            if (Self::AOAC_BASE..0x1e80).contains(&off) && (off & 1) == 0 {
                let ctrl = ((value >> (i * 8)) & 0xff) as u8;
                let sts = if ctrl & 0x08 != 0 { Self::READY } else { 0 };
                self.0.write(off + 1, Width::B1, sts);
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset {
            0x200..0x300 => format!("fch_smi[{:#x}]", offset - 0x200),
            0x304..0x308 => "fch_pmio[acpi_mmio_en]".into(),
            0x360..0x362 => "fch_pmio[pm1_evt_blk]".into(),
            0x362..0x364 => "fch_pmio[pm1_cnt_blk]".into(),
            0x364..0x366 => "fch_pmio[pm_tmr_blk]".into(),
            0x36a..0x36c => "fch_pmio[smi_cmd]".into(),
            0x3c0..0x3c4 => "fch_pmio[s5_reset_status]".into(),
            0x300..0x400 => format!("fch_pmio[{:#x}]", offset - 0x300),
            0xd00..0xe00 => format!("fch_iomux[{}]", offset - 0xd00),
            0xe00..0xf00 => format!("fch_misc[{:#x}]", offset - 0xe00),
            0x1e40..0x1e80 if offset & 1 == 0 => {
                format!("fch_aoac[dev{}_ctrl]", (offset - 0x1e40) / 2)
            }
            0x1e40..0x1e80 => format!("fch_aoac[dev{}_sts]", (offset - 0x1e40) / 2),
            0x1e00..0x1f00 => format!("fch_aoac[{:#x}]", offset - 0x1e00),
            _ => format!("fch_mmio[{offset:#x}]"),
        };
        Some(name)
    }
}

/// eSPI slave configuration register space (general + four channels).
///
/// Per the eSPI specification, only Channel 0 (Peripheral) is enabled and ready
/// out of reset; VW, OOB, and Flash channels start disabled until firmware
/// enables them via `SET_CONFIGURATION`.
struct EspiSlaveCfg {
    /// General Capabilities (`0x0008`): channel, frequency and I/O support.
    capabilities: u32,
    /// Negotiated mode, reset independently of the slave's capabilities.
    general: u32,
    /// Channel 0 Peripheral (`0x0010`).
    peripheral: u32,
    /// Channel 1 Virtual Wire (`0x0020`).
    vw: u32,
    /// Channel 2 OOB (`0x0030`).
    oob: u32,
    /// Channel 3 Flash (`0x0040`).
    flash: u32,
}

impl Default for EspiSlaveCfg {
    fn default() -> Self {
        Self {
            capabilities: 0x0304_000f,
            general: 0,
            peripheral: 0x0000_0003,
            vw: 0x0000_3f00,
            oob: 0x0000_0000,
            flash: 0x0000_0000,
        }
    }
}

impl EspiSlaveCfg {
    const OPEN_DRAIN_SUPPORTED: u32 = 1 << 19;

    fn read(&self, reg: u16) -> u32 {
        match reg {
            0x0008 => self.capabilities | self.general,
            0x0010 => self.peripheral,
            0x0020 => self.vw,
            0x0030 => self.oob,
            0x0040 => self.flash,
            _ => 0,
        }
    }

    fn write(&mut self, reg: u16, mut value: u32) -> u32 {
        // Enabling a channel (bit 0) makes it immediately ready (bit 1).
        if matches!(reg, 0x0010 | 0x0020 | 0x0030 | 0x0040) && (value & 1) != 0 {
            value |= 1 << 1;
        }
        match reg {
            0x0008 => {
                // Keep the advertised channel, frequency, ALERT# and I/O
                // capabilities independent of the host's selections.
                self.general = value & !0x030f_000f;
                value = self.read(reg);
            }
            0x0010 => self.peripheral = value,
            0x0020 => self.vw = value,
            0x0030 => self.oob = value,
            0x0040 => self.flash = value,
            _ => {}
        }
        value
    }
}

/// FCH eSPI controller MMIO at `0xfec2_0000` (4 KiB).
///
/// Models downstream command framing (`DN_TXHDR_0..2`, `DN_TXDATA`,
/// `SLAVE0_INT_STS`) using AMD FCH `DN_TXHDR_0[2:0]` command types
/// (`0` = `SET_CONFIGURATION`, `1` = `GET_CONFIGURATION`, `2` = `IN_BAND_RESET`,
/// `4` = `PERIPHERAL`, `5` = `VW`, `6` = `OOB`, `7` = `FLASH`).
#[derive(Default)]
struct FchEspiMmio {
    regs: Latch<0x1000>,
    slave_cfg: EspiSlaveCfg,
    trace_events: Vec<String>,
}

impl FchEspiMmio {
    fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }

    fn execute_downstream(&mut self) {
        let hdr0 = self.regs.read(0x00, Width::B4) as u32;
        let hdr1 = self.regs.read(0x04, Width::B4) as u32;
        let cmd_type = (hdr0 & 0x07) as u8;
        let reg_addr = (((hdr0 >> 8) & 0xff) << 8 | ((hdr0 >> 16) & 0xff)) as u16;
        match cmd_type {
            // SET_CONFIGURATION
            0x00 => {
                let val = self.slave_cfg.write(reg_addr, hdr1);
                self.trace_events
                    .push(format!("eSPI SET_CFG reg={reg_addr:#06x} <= {val:#010x}"));
            }
            // GET_CONFIGURATION
            0x01 => {
                let val = self.slave_cfg.read(reg_addr);
                self.regs.write(0x04, Width::B4, u64::from(val));
                self.regs.write(0x0c, Width::B4, u64::from(val));
                self.trace_events
                    .push(format!("eSPI GET_CFG reg={reg_addr:#06x} => {val:#010x}"));
            }
            // IN_BAND_RESET
            0x02 => {
                self.slave_cfg = EspiSlaveCfg {
                    capabilities: self.slave_cfg.capabilities,
                    ..EspiSlaveCfg::default()
                };
                self.trace_events.push("eSPI IN_BAND_RESET".into());
            }
            0x04 => self.trace_events.push(format!(
                "eSPI PERIPHERAL hdr0={hdr0:#010x} hdr1={hdr1:#010x}"
            )),
            0x05 => self
                .trace_events
                .push(format!("eSPI VW hdr0={hdr0:#010x} hdr1={hdr1:#010x}")),
            0x06 => self
                .trace_events
                .push(format!("eSPI OOB hdr0={hdr0:#010x} hdr1={hdr1:#010x}")),
            0x07 => self
                .trace_events
                .push(format!("eSPI FLASH hdr0={hdr0:#010x} hdr1={hdr1:#010x}")),
            other => {
                self.trace_events.push(format!(
                    "eSPI cmd={other:#x} hdr0={hdr0:#010x} hdr1={hdr1:#010x}"
                ));
            }
        }
        // Clear DNCMD_STATUS (bit 3) and assert DNCMD_INT (bit 28) in SLAVE0_INT_STS.
        self.regs
            .write(0x00, Width::B4, u64::from(hdr0 & !(1 << 3)));
        let sts = self.regs.read(0x70, Width::B4);
        self.regs.write(0x70, Width::B4, sts | (1 << 28));
    }
}

#[test]
fn espi_open_drain_capability_survives_configuration_and_reset() {
    let mut espi = FchEspiMmio::default();
    let get = (8 << 16) | 9;
    let set = (8 << 16) | 8;
    espi.write(4, Width::B4, 1 << 19);
    espi.write(0, Width::B4, set);
    espi.write(0, Width::B4, get);
    assert_eq!(espi.read(4, Width::B4) & (1 << 19), 0);
    espi.slave_cfg.capabilities |= EspiSlaveCfg::OPEN_DRAIN_SUPPORTED;
    espi.write(4, Width::B4, 1 << 23);
    espi.write(0, Width::B4, set);
    espi.write(0, Width::B4, get);
    assert_eq!(espi.read(4, Width::B4) & 0x88_0000, 0x88_0000);
    espi.write(0, Width::B4, 0x0a);
    espi.write(0, Width::B4, get);
    assert_eq!(espi.read(4, Width::B4) & 0x88_0000, 0x08_0000);
}

impl Device for FchEspiMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.regs.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset == 0x70 && width == Width::B4 {
            // ESPI_SLAVE0_INT_STS: write-1-to-clear.
            let cur = self.regs.read(0x70, Width::B4);
            self.regs.write(0x70, Width::B4, cur & !value);
            return;
        }
        self.regs.write(offset, width, value);
        if offset == 0x00 && (value & (1 << 3)) != 0 {
            self.execute_downstream();
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset & !3 {
            0x00 => "espi[dn_txhdr_0]".into(),
            0x04 => "espi[dn_txhdr_1]".into(),
            0x08 => "espi[dn_txhdr_2]".into(),
            0x0c => "espi[dn_txdata]".into(),
            0x30 => "espi[global_ctrl0]".into(),
            0x34 => "espi[global_ctrl1]".into(),
            0x40 => "espi[slave0_decode_en]".into(),
            0x44 => "espi[slave0_io_base0]".into(),
            0x48 => "espi[slave0_io_base1]".into(),
            0x4c => "espi[slave0_io_size]".into(),
            0x68 => "espi[slave0_config]".into(),
            0x6c => "espi[slave0_int_en]".into(),
            0x70 => "espi[slave0_int_sts]".into(),
            _ => format!("espi[{offset:#x}]"),
        };
        Some(name)
    }
}

/// AMD Zen SoC chipset (Phoenix / Siena / Genoa / Turin).
pub struct Phoenix {
    pub ram: Ram,
    flash: SharedFlash,
    pub boot: PspBootImage,
    pub host_bridge: HostBridge,
    df_views: [DfView; 8],
    pub pci_functions: BTreeMap<Bdf, PcieFunction>,
    pci_address: ConfigAddress,
    /// Dynamic ECAM (MMCONF) base and size (from `MSR_MMIO_CONF_BASE`).
    mmconf_base: u64,
    mmconf_len: u64,
    mmconf_enabled: bool,
    pub pic: Pic,
    pub pit: Pit,
    pub cmos: Cmos,
    pub ioapic: IoApic,
    /// The NBIO IOAPIC, where IOHC's IOAPIC BAR puts it. Nothing interrupts
    /// through it yet (it serves PCIe INTx).
    pub nbio_ioapic: IoApic,
    nbio_ioapics_extra: [IoApic; 7],
    /// The PIC's inputs, for FCH interrupts routed to it.
    isa_irqs: [Line; 16],
    pub uarts: FchUarts,
    /// FCH GPIO controller (`AMD0030`) at `0xfed8_1500..0xfed8_1900` (256 pins).
    pub gpio: AmdGpio,
    pci_intr: PciIntr,
    post: PostPort,
    pmio_port: FchPmioPort,
    pm1: Latch<8>,
    pm_tmr: AcpiPmTimer,
    hpet: Hpet,
    sw_smi: Rc<RefCell<SwSmiState>>,
    apm_port: ApmPort,
    fch_smi_sts: FchSmiStatusMmio,
    port61: Latch<1>,
    cf9: Cf9Reset,
    /// FCH ACPI MMIO block at `0xfed8_0000` (8 KiB).
    fch_mmio: FchAcpiMmio,
    /// Tacoma I2C0..3, gated by AOAC devices 5..8.
    i2c: Option<[(DesignWareI2c, Line); 4]>,
    /// SPI controller MMIO at `0xfec1_0000` (4 KiB).
    spi_mmio: FchSpi,
    /// FCH eSPI/LPC MMIO at `0xfec2_0000` (4 KiB).
    espi_mmio: FchEspiMmio,
    /// Extra MMIO devices.
    pub mmio: AddressMap,
    /// Extra I/O port devices (board-specific, e.g. ChromeOS EC on Framework 16).
    pub io: AddressMap,
    /// PCIe GPP Root Port BDF that hosts the NVMe SSD (`00:02.5` on K11, `00:02.4` on Framework 16).
    nvme_bridge: Bdf,
    /// Optional PCIe NVMe controller behind `nvme_bridge`.
    pub nvme: Option<Nvme>,
    /// PCIe GPP Root Port BDF that hosts an optional discrete PCIe NIC (`00:02.1`).
    nic_bridge: Bdf,
    /// Optional PCIe NIC endpoint behind `nic_bridge` (e.g. Intel I210 / 82574L).
    pub nic: Option<Box<dyn femu_pci::PciEndpoint>>,
    /// PCIe GPP Root Port BDF that hosts an optional CXL Type-3 expander (`00:02.2`).
    cxl_bridge: Bdf,
    /// Optional CXL 2.0/3.0 Type-3 Memory Expander behind `cxl_bridge`.
    cxl: Option<CxlType3>,
    /// DMA bus used by PCIe endpoints (e.g. NIC).
    dma_bus: femu_bus::DmaBus,
    /// Internal Phoenix Display Controller (`1002:15bf`) behind `00:08.1` (Internal Bus A).
    igpu: PcieFunction,
    /// Board-attached PCIe endpoints (each behind a root port and optional intermediate bridge).
    pcie_slots: Vec<PcieSlot>,
    /// Internal Phoenix USB 3.x xHCI0 controller (`1022:15b9`) at `bus_a:00.3`.
    pub xhci: XhciController,
    /// Per-root-bridge AMD IOMMU MMIO controllers (keyed by RB bus, e.g. `00:00.2`, `20:00.2`).
    iommus: BTreeMap<u8, AmdIommu>,
    /// Primary IOMMU PCI function (`00:00.2`) aliasing capability offsets `0x40..0x54` to SMN.
    iommu0_pci: IommuPci,
    /// Backing wrapper for PSP BAR MMIO (forwarded to `host_bridge.smn` on access).
    psp_mmio_proxy: PspBarProxy,
    /// Shared event queue for board-attached devices (BMC KCS, PXE wire, etc.).
    pub extra_events: Rc<RefCell<Vec<String>>>,
}

/// A generic board-attached PCIe endpoint behind a root port (and optional intermediate bridge).
struct PcieSlot {
    root_port: Bdf,
    upstream_bridge: Option<PcieFunction>,
    endpoint: Box<dyn femu_pci::PciEndpoint>,
}

/// Primary IOMMU PCI function (`00:00.2`, `1022:14e9`) aliasing its capability
/// block (`0x40..0x54`) directly to SMN (`0x13f0_0040..0x13f0_0054`).
struct IommuPci {
    func: PcieFunction,
    smn: Rc<RefCell<Smn>>,
}

impl IommuPci {
    fn new(smn: Rc<RefCell<Smn>>) -> Self {
        let mut func = PcieFunction::new(amd(0x14e9, 0x00, 0x08_06_00, 0x00));
        for i in 0..6 {
            func.header.set_unused_bar(i);
        }
        func.header.status.set(0x0010); // Capabilities List
        func.header.capabilities_ptr.set(0x40);
        Self { func, smn }
    }
}

impl Device for IommuPci {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if (0x40..0x54).contains(&offset) {
            let aligned = (offset as u32) & !3;
            let shift = (offset & 3) * 8;
            let val = self.smn.borrow_mut().read(IOMMU_CAP_SMN_BASE + aligned);
            return (u64::from(val) >> shift) & width.mask();
        }
        self.func.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if (0x40..0x54).contains(&offset) {
            let aligned = (offset as u32) & !3;
            let shift = (offset & 3) * 8;
            let mask = (width.mask() as u32).wrapping_shl(shift as u32);
            let shifted = (value as u32).wrapping_shl(shift as u32) & mask;
            let mut smn = self.smn.borrow_mut();
            let cur = if width == Width::B4 {
                0
            } else {
                smn.read(IOMMU_CAP_SMN_BASE + aligned)
            };
            smn.write(IOMMU_CAP_SMN_BASE + aligned, (cur & !mask) | shifted);
            return;
        }
        self.func.write(offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("iommu_pci[{offset:#x}]"))
    }
}

/// Thin `Device` wrapper that forwards PSP BAR MMIO to `Smn` (`0x0380_0000 + off`).
struct PspBarProxy {
    smn: std::rc::Rc<std::cell::RefCell<Smn>>,
}

impl Device for PspBarProxy {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut smn = self.smn.borrow_mut();
        let aligned = (offset as u32) & !3;
        let shift = (offset & 3) * 8;
        let val = smn.read(0x0380_0000 + aligned);
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut smn = self.smn.borrow_mut();
        let aligned = (offset as u32) & !3;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let shifted = ((value as u32) << shift) & mask;
        let cur = if width == Width::B4 {
            0
        } else {
            smn.read(0x0380_0000 + aligned)
        };
        smn.write(0x0380_0000 + aligned, (cur & !mask) | shifted);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("mp0[{:#010x}]", 0x0380_0000 + (offset & !3)))
    }
}

const fn amd(device: u16, revision: u8, class: u32, header_type: u8) -> Identity {
    Identity {
        vendor: AMD_VENDOR,
        device,
        revision,
        class,
        header_type,
    }
}

const DEFAULT_FUNCTIONS: &[(Bdf, Identity)] = &[
    // PCIe Dummy Host Bridges & Root Ports (matching real K11 lspci topology)
    (Bdf::new(0, 0x01, 0), amd(0x14ea, 0x00, 0x06_00_00, 0x80)),
    (Bdf::new(0, 0x02, 0), amd(0x14ea, 0x00, 0x06_00_00, 0x80)),
    (Bdf::new(0, 0x02, 5), amd(0x14ed, 0x00, 0x06_04_00, 0x01)), // M.2 NVMe GPP bridge
    (Bdf::new(0, 0x04, 0), amd(0x14ea, 0x00, 0x06_00_00, 0x80)),
    (Bdf::new(0, 0x08, 0), amd(0x14ea, 0x00, 0x06_00_00, 0x80)),
    (Bdf::new(0, 0x08, 1), amd(0x14eb, 0x00, 0x06_04_00, 0x01)),
    // FCH SMBus & LPC Bridge
    (Bdf::new(0, 0x14, 0), amd(0x790b, 0x71, 0x0c_05_00, 0x80)),
    (Bdf::new(0, 0x14, 3), amd(0x790e, 0x51, 0x06_01_00, 0x80)),
    // Data Fabric Functions 0..7
    (Bdf::new(0, 0x18, 0), amd(0x14f0, 0x00, 0x06_00_00, 0x80)),
    (Bdf::new(0, 0x18, 1), amd(0x14f1, 0x00, 0x06_00_00, 0x00)),
    (Bdf::new(0, 0x18, 2), amd(0x14f2, 0x00, 0x06_00_00, 0x00)),
    (Bdf::new(0, 0x18, 3), amd(0x14f3, 0x00, 0x06_00_00, 0x00)),
    (Bdf::new(0, 0x18, 4), amd(0x14f4, 0x00, 0x06_00_00, 0x00)),
    (Bdf::new(0, 0x18, 5), amd(0x14f5, 0x00, 0x06_00_00, 0x00)),
    (Bdf::new(0, 0x18, 6), amd(0x14f6, 0x00, 0x06_00_00, 0x00)),
    (Bdf::new(0, 0x18, 7), amd(0x14f7, 0x00, 0x06_00_00, 0x00)),
];

const DEFAULT_NVME_BRIDGE: Bdf = Bdf::new(0, 0x02, 5);

/// Board-level configuration for [`Phoenix`].
#[derive(Debug, Clone)]
pub struct PhoenixConfig {
    /// PCIe GPP Root Port BDF hosting the NVMe SSD (`00:02.5` on K11, `00:02.4` on Framework 16).
    pub nvme_bridge: Bdf,
    /// Number of logical CPU cores (`1..=8`).
    pub cores: CoreCount,
    /// Target AMD Zen SoC generation (Phoenix, Siena, Genoa, or Turin).
    pub soc: AmdSoc,
    /// Start with SPI ROM Armor write lockdown active.
    pub spi_lock: bool,
    /// Additional write-protected SPI flash byte ranges (e.g. active A/B slot).
    pub spi_protected_ranges: Vec<(String, Range<u32>)>,
}

impl Default for PhoenixConfig {
    fn default() -> Self {
        Self {
            nvme_bridge: DEFAULT_NVME_BRIDGE,
            cores: CoreCount::ONE,
            soc: AmdSoc::Phoenix,
            spi_lock: false,
            spi_protected_ranges: Vec::new(),
        }
    }
}

impl Phoenix {
    pub fn new(
        flash_bytes: Vec<u8>,
        boot: PspBootImage,
        clock: Clock,
        console: Box<dyn Write>,
    ) -> Self {
        Self::with_config(flash_bytes, boot, clock, console, PhoenixConfig::default())
    }

    pub fn with_config(
        flash_bytes: Vec<u8>,
        boot: PspBootImage,
        clock: Clock,
        console: Box<dyn Write>,
        config: PhoenixConfig,
    ) -> Self {
        let cores = config.cores.get();
        let nvme_bridge = config.nvme_bridge;
        let mut ram = Ram::new(DEFAULT_TOM as usize);

        // 1. Copy decompressed BIOS entry 0x62 into RAM at reset_dst.
        write_ram(&mut ram, boot.reset_dst, &boot.reset_image);
        // 2. Copy $BL2 directory table immediately after the reset image.
        write_ram(&mut ram, boot.bl2_ram_addr, &boot.bl2_bytes);
        // 3. Populate synthetic APOB at entry 0x61 destination.
        //    Only the TOM..4G MMIO window is an APOB memory hole (reset_dst and
        //    apob_dst live in normal DRAM; reporting them as APOB ReservedBios
        //    holes causes MemDetect's [1M..TOM-TSEG) SystemMemory HOB to overlap
        //    and get dropped by DxeCore GCD init).
        if let Some(apob_dst) = boot.apob_dst {
            let holes = [MemoryHole {
                base: DEFAULT_TOM,
                size: 0x1_0000_0000 - DEFAULT_TOM,
                kind: HoleType::Mmio,
            }];
            let apob_bytes = apob::build_apob_for_soc(config.soc, DEFAULT_TOM, &holes, cores);
            write_ram(&mut ram, apob_dst, &apob_bytes);
        }

        let irq_lines: [Line; 16] = std::array::from_fn(|_| Line::new());
        let pit = Pit::new(clock.clone(), irq_lines[0].clone());
        let isa_irqs = irq_lines.clone();
        let pic = Pic::new(irq_lines);
        let ioapic = IoApic::with_8bit_id();
        let cmos = Cmos::default();
        let uarts = FchUarts::new(console);
        let sw_smi = Rc::new(RefCell::new(SwSmiState::default()));

        let mut pci_functions = BTreeMap::new();
        for &(bdf, id) in DEFAULT_FUNCTIONS {
            let mut func = PcieFunction::new(id);
            if id.header_type & 0x7f == 1 {
                func.header.configure_type1_bridge();
            } else {
                for i in 0..6 {
                    func.header.set_unused_bar(i);
                }
            }
            pci_functions.insert(bdf, func);
        }
        // FCH LPC Bridge (00:14.3): SPI100 fixed MMIO base (0xa0) & ROM3 64-bit base (0xa8/0xac).
        if let Some(lpc) = pci_functions.get_mut(&Bdf::new(0, 0x14, 3)) {
            lpc.write(0xa0, Width::B4, 0xfec1_0002);
            lpc.write(0xa8, Width::B4, 0x0000_0000);
            lpc.write(0xac, Width::B4, 0x0000_00fd);
        }
        // Data Fabric (00:18.0..7), shared with HostBridge SMN 0x4900_0000..0x4900_7fff.
        let df = default_df_functions();
        for f in 0..8u8 {
            pci_functions.remove(&Bdf::new(0, 0x18, f));
        }
        {
            let mut df_ref = df.borrow_mut();
            let df0 = &mut df_ref[0];
            let primary_fabric_id: u64 = match config.soc {
                AmdSoc::Phoenix => 0x13,
                AmdSoc::Siena | AmdSoc::Genoa => 0x22,
                AmdSoc::Turin => 0x24,
            };
            // F0x40 FabricBlockInstanceCount: DF4 MajorRevision=4, BlkInstCount=0x40.
            df0.write(0x40, Width::B4, 0x0400_0040);
            // F0x44 FabricBlockInstanceInformation0: instance enabled (non-zero).
            df0.write(0x44, Width::B4, 0x0000_0001);
            // F0x50 FabricBlockInstanceInformation3: BlockFabricID in bits 15:8.
            df0.write(0x50, Width::B4, primary_fabric_id << 8);
            match config.soc {
                AmdSoc::Phoenix => {
                    df0.write(0xc80, Width::B4, 0x0000_0003);
                    df0.write(0xc84, Width::B4, 0x00ff_0013);
                }
                AmdSoc::Siena | AmdSoc::Genoa => {
                    // 4 IOSes (primary IOS2 = 0x22 at bus 0x00..0x3f) across segment 0.
                    let routes: [(u64, u64, u64); 4] = [
                        (0x00, 0x3f, 0x22),
                        (0x40, 0x7f, 0x20),
                        (0x80, 0xbf, 0x21),
                        (0xc0, 0xff, 0x23),
                    ];
                    for (i, (base, limit, fid)) in routes.into_iter().enumerate() {
                        let off = 0xc80 + (i as u64) * 8;
                        df0.write(off, Width::B4, (base << 16) | 0x3);
                        df0.write(off + 4, Width::B4, (limit << 16) | fid);
                    }
                }
                AmdSoc::Turin => {
                    // 8 IOSes (primary IOS4 = 0x24 at bus 0x00..0x1f) across segment 0 (32 buses each).
                    let fids: [u64; 8] = [0x24, 0x20, 0x21, 0x22, 0x23, 0x25, 0x26, 0x27];
                    for (i, fid) in fids.into_iter().enumerate() {
                        let base = (i as u64) * 0x20;
                        let limit = base + 0x1f;
                        let off = 0xc80 + (i as u64) * 8;
                        df0.write(off, Width::B4, (base << 16) | 0x3);
                        df0.write(off + 4, Width::B4, (limit << 16) | fid);
                    }
                }
            }
            match config.soc {
                AmdSoc::Siena | AmdSoc::Genoa => {
                    // Split legacy I/O (0..0xffff) and MMIO32 (0x8000_0000..0xdfff_ffff)
                    // across the 4 IOS root bridges so vendor PciBusDxe has resources on
                    // every RB (especially bus 0x40 / IOS0 hosting S8040 LAN1/LAN2/VGA).
                    let io_rules: [(u64, u64, u64); 4] = [
                        (0x0, 0x7, 0x22),
                        (0x8, 0x9, 0x20),
                        (0xa, 0xb, 0x21),
                        (0xc, 0xf, 0x23),
                    ];
                    for (i, (base_4k, limit_4k, fid)) in io_rules.into_iter().enumerate() {
                        let off = 0xd00 + (i as u64) * 8;
                        let flags = if i == 0 { 0x23 } else { 0x03 };
                        df0.write(off, Width::B4, (base_4k << 16) | flags);
                        df0.write(off + 4, Width::B4, (limit_4k << 16) | fid);
                    }
                    let mmio_rules: [(u64, u64, u64); 4] = [
                        (0x0000_8000, 0x0000_afff, 0x22),
                        (0x0000_b000, 0x0000_bfff, 0x20),
                        (0x0000_c000, 0x0000_cfff, 0x21),
                        (0x0000_d000, 0x0000_dfff, 0x23),
                    ];
                    for (i, (base, limit, fid)) in mmio_rules.into_iter().enumerate() {
                        let off = 0xd80 + (i as u64) * 0x10;
                        df0.write(off, Width::B4, base);
                        df0.write(off + 4, Width::B4, limit);
                        df0.write(off + 8, Width::B4, (fid << 16) | 0x3);
                    }
                }
                AmdSoc::Turin => {
                    // Split legacy I/O (0..0xffff) and MMIO32 (0x8000_0000..0xdfff_ffff)
                    // across the 8 IOS root bridges (primary IOS4 = 0x24 first).
                    let fids: [u64; 8] = [0x24, 0x20, 0x21, 0x22, 0x23, 0x25, 0x26, 0x27];
                    for (i, fid) in fids.into_iter().enumerate() {
                        let io_off = 0xd00 + (i as u64) * 8;
                        let base_4k = (i as u64) * 2;
                        let limit_4k = base_4k + 1;
                        let flags = if i == 0 { 0x23 } else { 0x03 };
                        df0.write(io_off, Width::B4, (base_4k << 16) | flags);
                        df0.write(io_off + 4, Width::B4, (limit_4k << 16) | fid);

                        let mmio_off = 0xd80 + (i as u64) * 0x10;
                        let m_base = 0x8000 + (i as u64) * 0x0c00;
                        let m_limit = m_base + 0x0bff;
                        df0.write(mmio_off, Width::B4, m_base);
                        df0.write(mmio_off + 4, Width::B4, m_limit);
                        df0.write(mmio_off + 8, Width::B4, (fid << 16) | 0x3);
                    }
                }
                _ => {
                    df0.write(0xd00, Width::B4, 0x0000_0023);
                    df0.write(0xd04, Width::B4, 0x000f_0000 | primary_fabric_id);
                    df0.write(0xd80, Width::B4, 0x0000_8000);
                    df0.write(0xd84, Width::B4, 0x0000_dfff);
                    df0.write(0xd88, Width::B4, (primary_fabric_id << 16) | 0x3);
                }
            }
            // Data Fabric F1 (00:18.1): CCD enable (0x104 bit 0) and Core/Thread enable (0x140).
            let core_mask = (1u32 << cores) - 1;
            df_ref[1].write(0x104, Width::B4, 0x0000_0001);
            df_ref[1].write(0x140, Width::B4, u64::from(core_mask));
            // Data Fabric F7 (00:18.7): DRAM Hole (0x8000_0000) & DRAM Rule 0 (0..2 GiB).
            df_ref[7].write(0x104, Width::B4, 0x8000_0001);
            df_ref[7].write(0xe00, Width::B4, 0x0000_0000);
            df_ref[7].write(0xe04, Width::B4, 0x0000_0007);
            df_ref[7].write(0xe08, Width::B4, 0x0000_0003);
            // Data Fabric F4 (00:18.4):
            //   0x180 SystemCfg: bit 8 = OtherSocketPresent (0 -> 1 socket)
            //   0x184 SystemComponentCnt: bits 15:8 = IomsCount, bits 7:0 = CcmCount (1)
            let ioms_count: u64 = match config.soc {
                AmdSoc::Phoenix => 1,
                AmdSoc::Siena | AmdSoc::Genoa => 4,
                AmdSoc::Turin => 8,
            };
            df_ref[4].write(0x180, Width::B4, 0x0000_0000);
            df_ref[4].write(0x184, Width::B4, (ioms_count << 8) | 0x01);
        }
        // IOMMU (00:00.2 via `iommu0_pci`, and <rb_bus>:00.2 on SP5/SP6): expose the IOMMU
        // (secure device) capability at 0x40 that firmware walks to for the IOMMU BAR (+0x04/+0x08).
        let iommu_buses: &[u8] = match config.soc {
            AmdSoc::Phoenix => &[0x00],
            AmdSoc::Siena | AmdSoc::Genoa => &[0x00, 0x40, 0x80, 0xc0],
            AmdSoc::Turin => &[0x00, 0x20, 0x40, 0x60, 0x80, 0xa0, 0xc0, 0xe0],
        };
        let mut iommus = BTreeMap::new();
        for (idx, &bus) in iommu_buses.iter().enumerate() {
            iommus.insert(bus, AmdIommu::default());
            if bus == 0 {
                continue;
            }
            let iommu = pci_functions
                .entry(Bdf::new(bus, 0x00, 2))
                .or_insert_with(|| {
                    let mut func = PcieFunction::new(amd(0x14e9, 0x00, 0x08_06_00, 0x00));
                    for i in 0..6 {
                        func.header.set_unused_bar(i);
                    }
                    func
                });
            iommu.header.status.set(0x0010); // Capabilities List
            iommu.header.capabilities_ptr.set(0x40);
            iommu.write(0x40, Width::B4, u64::from(IOMMU_CAP_HEADER_DEFAULT));
            iommu.write(0x50, Width::B4, u64::from(IOMMU_CAP_MISC_DEFAULT));
            // Default non-overlapping 512 KiB IOMMU MMIO base (overwritten by firmware that
            // explicitly assigns IOMMU BARs; prevents IVRS from seeing a zero BAR on
            // secondary Turin IOHCs).
            if config.soc == AmdSoc::Turin {
                let default_bar = 0xfe80_0001u64 + (idx as u64) * IOMMU_MMIO_LEN;
                iommu.write(0x44, Width::B4, default_bar);
            }
        }
        // M.2 NVMe GPP Bridge: expose PCIe capability at 0x58 with Link Active (Gen4 x4).
        if nvme_bridge != DEFAULT_NVME_BRIDGE {
            pci_functions.remove(&DEFAULT_NVME_BRIDGE);
        }
        let rp = pci_functions.entry(nvme_bridge).or_insert_with(|| {
            let mut func = PcieFunction::new(amd(0x14ed, 0x00, 0x06_04_00, 0x01));
            func.header.configure_type1_bridge();
            func
        });
        // PCIe Cap at 0x58: Gen4 x4, DLLLA=1 (0x2044), Slot Presence Detect=1 (0x0040).
        // Link Status (0x6a..0x6b) stays read-only across 32-bit writes to Link Control (0x68).
        rp.configure_pcie_root_port(0x58, 0x0010_0044, 0x2044, 0x0040);

        // Internal PCIe GPP Bridge 0 to Bus A (00:08.1): PCIe capability + Link Active.
        if let Some(bus_a_br) = pci_functions.get_mut(&Bdf::new(0, 0x08, 1)) {
            bus_a_br.configure_pcie_root_port(0x58, 0x0010_0104, 0x2104, 0x0000);
        }
        // Minimal Display Controller on Internal Bus A (bus_a:00.0):
        // BAR0 = 16 MiB 64-bit prefetchable, BAR2 = 2 MiB 64-bit prefetchable,
        // BAR5 = 512 KiB 32-bit MMIO. Exposes TypePMem64 BARs (as the Phoenix iGPU
        // does on real hardware) required by AMD/Insyde PciHostBridgeDxe AllocateResources,
        // using an unassigned device ID that matches neither AmdGopDxe nor Linux bochs-drm.
        let igpu = if config.soc == AmdSoc::Phoenix {
            let mut f = PcieFunction::new(Identity {
                vendor: AMD_VENDOR,
                device: 0x0000,
                revision: 0x00,
                class: 0x03_80_00,
                header_type: 0x80,
            });
            f.header.set_mmio64_bar(0, 0x0100_0000, true);
            f.header.set_mmio64_bar(2, 0x0020_0000, true);
            f.header.set_unused_bar(4);
            f.header.set_mmio_bar(5, 0x0008_0000);
            f
        } else {
            // SP5/SP6 server EPYC has no iGPU on Internal Bus A; keep a multifunction
            // NBIF stub at bus_a:00.0 (zero BARs) so bus_a:00.3 (xHCI) is still enumerated.
            PcieFunction::new(Identity {
                vendor: AMD_VENDOR,
                device: 0x14da,
                revision: 0x00,
                class: 0x06_00_00,
                header_type: 0x80,
            })
        };

        // Internal Phoenix USB 3.x xHCI0 controller (1022:15b9) on Internal Bus A (bus_a:00.3).
        // Hardware config byte 0x3d reads 4 (INTD#).
        let mut xhci = XhciController::new(XhciConfig::amd_fch(4, 2), clock.clone());
        xhci.pci.header.interrupt_pin.set(4); // INTD#

        // Pre-initialize FCH MMIO ACPI timer/power defaults.
        let mut fch_mmio = FchAcpiMmio::default();
        // PMIO +0x304 (AcpiMmioEn) = 1
        fch_mmio.write(0x304, Width::B4, 1);
        // PMIO +0x360..0x36b: PM1Evt=0x800, PM1Cnt=0x804, PmTmr=0x808, SmiCmd=0xb2
        fch_mmio.write(0x360, Width::B2, 0x0800);
        fch_mmio.write(0x362, Width::B2, 0x0804);
        fch_mmio.write(0x364, Width::B2, 0x0808);
        fch_mmio.write(0x36a, Width::B2, 0x00b2);
        // FCH::CMOSRAM (0xfed8_0700..0x7ff): valid BCD RTC date/time (2026-08-01 12:00:00)
        // and status A/B/D (VRT=1), matching Cmos::default().
        fch_mmio.write(0x704, Width::B1, 0x12);
        fch_mmio.write(0x706, Width::B1, 0x07);
        fch_mmio.write(0x707, Width::B1, 0x01);
        fch_mmio.write(0x708, Width::B1, 0x08);
        fch_mmio.write(0x709, Width::B1, 0x26);
        fch_mmio.write(0x70a, Width::B1, 0x26);
        fch_mmio.write(0x70b, Width::B1, 0x02);
        fch_mmio.write(0x70d, Width::B1, 0x80);
        fch_mmio.write(0x732, Width::B1, 0x20);
        fch_mmio.write(0x748, Width::B1, 0x20);

        let shared_flash = Rc::new(RefCell::new(flash_bytes));
        let smn = Rc::new(RefCell::new(Smn::with_soc(
            Rc::clone(&shared_flash),
            cores,
            config.soc,
        )));
        let flash_len = shared_flash.borrow().len();
        let ext_addr =
            if config.soc != AmdSoc::Phoenix && flash_len >= 2 * crate::psp_boot::ROM_HALF_SIZE {
                (boot.flash_window_base >> 24) as u8
            } else {
                (flash_len >> 24).saturating_sub(1) as u8
            };
        let mut protected = config.spi_protected_ranges;
        if config.spi_lock
            && let Some(range) = boot.active_slot_range.clone()
        {
            let label = format!("active_slot_{:?}", boot.boot_slot);
            protected.push((label, range));
        }
        let spi_mmio = FchSpi::with_options(
            Rc::clone(&shared_flash),
            ext_addr,
            config.spi_lock,
            protected,
        );

        let (mmconf_base, mmconf_len) = if config.soc == AmdSoc::Turin {
            (0x0000_3ffb_0000_0000u64, 1u64 << (20 + 9))
        } else {
            (DEFAULT_MMCONF_BASE, 1u64 << (20 + MMCONF_BUS_BITS))
        };

        let nic_bridge = if config.soc == AmdSoc::Siena {
            Bdf::new(0x40, 0x05, 1)
        } else {
            Bdf::new(0, 0x02, 1)
        };

        let df_views = std::array::from_fn(|f| DfView(Rc::clone(&df), f));
        let mut iommu0_pci = IommuPci::new(Rc::clone(&smn));
        if config.soc == AmdSoc::Turin {
            iommu0_pci.write(0x44, Width::B4, 0xfe80_0001);
        }

        Self {
            ram,
            flash: SharedFlash(shared_flash),
            boot,
            host_bridge: HostBridge::with_df(Rc::clone(&smn), df),
            df_views,
            pci_functions,
            pci_address: ConfigAddress::default(),
            mmconf_base,
            mmconf_len,
            mmconf_enabled: true,
            pic,
            pit,
            cmos,
            ioapic,
            nbio_ioapic: if config.soc == AmdSoc::Turin {
                IoApic::with_8bit_id_and_pins(32)
            } else {
                IoApic::with_8bit_id()
            },
            nbio_ioapics_extra: std::array::from_fn(|_| {
                if config.soc == AmdSoc::Turin {
                    IoApic::with_8bit_id_and_pins(32)
                } else {
                    IoApic::with_8bit_id()
                }
            }),
            isa_irqs,
            uarts,
            gpio: AmdGpio::new(256),
            pci_intr: PciIntr::default(),
            post: PostPort::default(),
            pmio_port: FchPmioPort::default(),
            pm1: Latch::default(),
            pm_tmr: AcpiPmTimer::new(clock.clone()),
            i2c: (config.soc == AmdSoc::Phoenix).then(|| {
                std::array::from_fn(|_| {
                    let config = DesignWareConfig {
                        preconfigured: false,
                        ..DesignWareConfig::amd_fch(I2cSpeed::Fast400k)
                    };
                    (
                        DesignWareI2c::new(config, clock.clone(), I2cBus::new_shared()),
                        Line::new(),
                    )
                })
            }),
            hpet: Hpet::new(clock),
            apm_port: ApmPort(Rc::clone(&sw_smi)),
            fch_smi_sts: FchSmiStatusMmio(Rc::clone(&sw_smi)),
            sw_smi,
            port61: Latch::default(),
            cf9: Cf9Reset::default(),
            fch_mmio,
            spi_mmio,
            espi_mmio: FchEspiMmio::default(),
            mmio: AddressMap::default(),
            io: AddressMap::default(),
            nvme_bridge,
            nvme: None,
            nic_bridge,
            nic: None,
            cxl_bridge: Bdf::new(0, 0x02, 2),
            cxl: None,
            dma_bus: femu_bus::DmaBus::default(),
            igpu,
            pcie_slots: Vec::new(),
            xhci,
            iommus,
            iommu0_pci,
            psp_mmio_proxy: PspBarProxy { smn },
            extra_events: Rc::new(RefCell::new(Vec::new())),
        }
    }

    /// Attaches a PCIe NVMe SSD controller behind `nvme_bridge`, backed by `disk`.
    pub fn attach_nvme(&mut self, disk: Vec<u8>) {
        self.nvme = Some(Nvme::new(disk));
    }

    /// Attaches a board-specific PCIe endpoint behind `root_port` (creating the
    /// dummy host bridge at `root_port.bus:root_port.device.0` and the GPP Root
    /// Port at `root_port` if not already present), optionally behind an
    /// intermediate PCI-to-PCI bridge such as an AST1150.
    pub fn attach_pcie_endpoint(
        &mut self,
        root_port: Bdf,
        upstream_bridge: Option<PcieFunction>,
        endpoint: Box<dyn femu_pci::PciEndpoint>,
    ) {
        self.pci_functions
            .entry(Bdf::new(root_port.bus, root_port.device, 0))
            .or_insert_with(|| PcieFunction::new(amd(0x14ea, 0x00, 0x06_00_00, 0x80)));
        self.pci_functions.entry(root_port).or_insert_with(|| {
            let mut rp = PcieFunction::new(amd(0x14ed, 0x00, 0x06_04_00, 0x01));
            rp.header.configure_type1_bridge();
            rp.configure_pcie_root_port(0x58, 0x0010_0012, 0x2012, 0x0040);
            rp
        });
        self.pcie_slots.push(PcieSlot {
            root_port,
            upstream_bridge,
            endpoint,
        });
    }

    /// Attaches a PCIe NIC endpoint behind `nic_bridge` (`00:02.1`), ensuring the
    /// GPP Root Port exposes a live Gen2 x1 PCIe link.
    pub fn attach_nic(&mut self, nic: Box<dyn femu_pci::PciEndpoint>) {
        let rp = self
            .pci_functions
            .entry(self.nic_bridge)
            .or_insert_with(|| {
                let mut func = PcieFunction::new(amd(0x14ed, 0x00, 0x06_04_00, 0x01));
                func.header.configure_type1_bridge();
                func
            });
        rp.configure_pcie_root_port(0x58, 0x0010_0012, 0x2012, 0x0040);
        self.nic = Some(nic);
    }

    /// Attaches a CXL 2.0/3.0 Type-3 Memory Expander behind `cxl_bridge` (`00:02.2`),
    /// exposing PCIe DVSEC, Component/HDM BAR0, Device/Mailbox BAR2, and sparse
    /// page-backed CXL.mem storage for committed HDM decoders.
    pub fn attach_cxl(&mut self, capacity: u64) {
        let rp = self
            .pci_functions
            .entry(self.cxl_bridge)
            .or_insert_with(|| {
                let mut func = PcieFunction::new(amd(0x14ed, 0x00, 0x06_04_00, 0x01));
                func.header.configure_type1_bridge();
                func
            });
        // Gen5 x16 active link + slot presence detect.
        rp.configure_pcie_root_port(0x58, 0x0010_0105, 0x2105, 0x0040);
        self.cxl = Some(CxlType3::new(capacity));
    }

    /// Returns the attached CXL Type-3 expander state, if present.
    pub fn cxl_state(&self) -> Option<&Rc<RefCell<CxlType3State>>> {
        self.cxl.as_ref().map(|slot| &slot.state)
    }

    fn bridge_sec_bus(&mut self, bridge: Bdf) -> Option<u8> {
        let rp = self.pci_functions.get_mut(&bridge)?;
        let sec = rp.read(0x19, Width::B1) as u8;
        (sec != 0).then_some(sec)
    }

    fn nic_bus(&mut self) -> Option<u8> {
        self.bridge_sec_bus(self.nic_bridge)
    }

    fn cxl_bus(&mut self) -> Option<u8> {
        self.bridge_sec_bus(self.cxl_bridge)
    }

    /// The board's eSPI slave supports open-drain ALERT# signaling.
    pub fn enable_espi_open_drain_support(&mut self) {
        self.espi_mmio.slave_cfg.capabilities |= EspiSlaveCfg::OPEN_DRAIN_SUPPORTED;
    }

    /// Sets the default FCH ACPI PM1/PM_TMR I/O base (`PMIO +0x360/+0x362/+0x364`).
    pub fn set_acpi_pm_base(&mut self, pm1_base: u16) {
        self.fch_mmio.write(0x360, Width::B2, u64::from(pm1_base));
        self.fch_mmio
            .write(0x362, Width::B2, u64::from(pm1_base.wrapping_add(4)));
        self.fch_mmio
            .write(0x364, Width::B2, u64::from(pm1_base.wrapping_add(8)));
    }

    pub fn nvme_disk_bytes(&self) -> Option<Vec<u8>> {
        self.nvme.as_ref().map(Nvme::disk_bytes)
    }

    pub fn reset_pending(&self) -> bool {
        self.cf9.triggered
    }

    pub fn take_reset(&mut self) -> bool {
        std::mem::take(&mut self.cf9.triggered)
    }

    pub fn flash_bytes(&self) -> Vec<u8> {
        self.flash.0.borrow().clone()
    }

    fn nvme_bus(&mut self) -> Option<u8> {
        let rp = self.pci_functions.get_mut(&self.nvme_bridge)?;
        let sec = rp.read(0x19, Width::B1) as u8;
        (sec != 0).then_some(sec)
    }

    fn internal_bus_a(&mut self) -> Option<u8> {
        let br = self.pci_functions.get_mut(&Bdf::new(0, 0x08, 1))?;
        let sec = br.read(0x19, Width::B1) as u8;
        (sec != 0).then_some(sec)
    }

    fn iommu_mmio_base_for(&mut self, addr: u64) -> Option<(u8, u64)> {
        if let Some(base) = self.host_bridge.smn.borrow().iommu_bar_base()
            && (base..base + IOMMU_MMIO_LEN).contains(&addr)
        {
            return Some((0, base));
        }
        for (bdf, func) in &mut self.pci_functions {
            if bdf.device != 0 || bdf.function != 2 {
                continue;
            }
            let lo = func.read(0x44, Width::B4) as u32;
            if lo & 1 == 0 {
                continue;
            }
            let hi = func.read(0x48, Width::B4) as u32;
            let base = (u64::from(hi) << 32) | u64::from(lo & !0x7_ffff);
            if base != 0 && (base..base + IOMMU_MMIO_LEN).contains(&addr) {
                return Some((bdf.bus, base));
            }
        }
        None
    }

    fn xhci_bar0(&self) -> Option<u64> {
        if self.xhci.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let lo = u64::from(self.xhci.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.xhci.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        (base != 0).then_some(base)
    }

    fn process_psp_cmd(&mut self) {
        const MBOX_PSP_INVALID_PARAMETER: u32 = 1;
        let pending = self.host_bridge.smn.borrow().pending_psp_cmd;
        let Some((cmd, buf)) = pending else {
            return;
        };
        let ram_len = self.ram.len() as u64;
        let valid_buf = buf != 0 && buf.saturating_add(8) <= ram_len;
        let total_size = if valid_buf {
            self.ram.read(buf, Width::B4) as u32
        } else {
            0
        };
        let mut status = if buf != 0 && !valid_buf {
            MBOX_PSP_INVALID_PARAMETER
        } else {
            0
        };
        let detail = if status != 0 {
            "bad_buf".into()
        } else {
            match cmd {
                // MBOX_BIOS_CMD_SMM_INFO: log SMM/PSP region configuration from DRAM buffer.
                0x02 => {
                    if valid_buf && buf + 0x20 <= ram_len {
                        let smm_base = self.ram.read(buf + 8, Width::B8);
                        let smm_mask = self.ram.read(buf + 16, Width::B8);
                        let psp_smm_data = self.ram.read(buf + 24, Width::B8);
                        format!(
                            "smm_base={smm_base:#x} smm_mask={smm_mask:#x} psp_smm_data={psp_smm_data:#x}"
                        )
                    } else {
                        String::new()
                    }
                }
                // MBOX_BIOS_CMD_FTPM_QUERY / BOOT_DONE / LOCK_DF_REG / SMM_LOCK
                0x05 | 0x06 | 0x1b | 0x6c => String::new(),
                // MBOX_BIOS_CMD_HSTI_QUERY
                0x14 => {
                    if valid_buf && buf + 12 <= ram_len {
                        self.ram.write(buf + 8, Width::B4, 0);
                    }
                    "hsti=0".into()
                }
                // MBOX_BIOS_CMD_PSP_CAPS_QUERY: K11 donor AmdPspFtpmPei checks bit 0
                // of buf+8 (NVRAM healthy) before scheduling AmiPspNvramDxe clear + reset.
                0x27 => {
                    if valid_buf && buf + 12 <= ram_len {
                        self.ram.write(buf + 8, Width::B4, 1);
                    }
                    "caps=0x1".into()
                }
                // MBOX_BIOS_CMD_GET_BOOTPARTITION
                0x36 => {
                    if valid_buf && buf + 12 <= ram_len {
                        self.ram.write(buf + 8, Width::B4, 0);
                    }
                    "partition=0".into()
                }
                // MBOX_BIOS_CMD_ROM_ARMOR1_ENFORCE / ARMOR_ENFORCE_LOCK
                0x33 | 0x53 => {
                    self.spi_mmio.enable_rom_armor(psp_cmd_name(cmd));
                    "rom_armor=enforced".into()
                }
                // MBOX_BIOS_CMD_PSB_DISABLE (S8040/S4056: magic 0x50534244 at buf+0x0c)
                0x4a => {
                    if valid_buf && buf + 16 <= ram_len {
                        let magic = self.ram.read(buf + 12, Width::B4) as u32;
                        self.ram.write(buf + 8, Width::B4, 0);
                        format!("magic={magic:#010x}")
                    } else {
                        String::new()
                    }
                }
                // MBOX_BIOS_CMD_ARMOR_ENTER_SMM_MODE: report SPI flash size at buf+0x08
                // and engage SPI MMIO write lockdown.
                0x50 => {
                    let flash_size = self.flash.len() as u32;
                    if valid_buf && buf + 12 <= ram_len {
                        self.ram.write(buf + 8, Width::B4, u64::from(flash_size));
                    }
                    self.spi_mmio
                        .enable_rom_armor("PSP 0x50 ARMOR_ENTER_SMM_MODE");
                    format!("flash_size={flash_size:#x}")
                }
                // MBOX_BIOS_CMD_ARMOR_SPI_TRANSACTION: execute READ(1)/WRITE(2)/ERASE(3) against flash.
                0x51 => {
                    if !valid_buf || buf.saturating_add(28) > ram_len {
                        status = MBOX_PSP_INVALID_PARAMETER;
                        "bad_armor_buf".into()
                    } else {
                        let tx = self.ram.read(buf + 8, Width::B4) as u32;
                        let ptr = self.ram.read(buf + 12, Width::B8);
                        let off = self.ram.read(buf + 20, Width::B4) as usize;
                        let len = self.ram.read(buf + 24, Width::B4) as usize;
                        let protected_hit = if matches!(tx, 2 | 3) {
                            self.spi_mmio
                                .check_protected_range(off, len)
                                .map(str::to_string)
                        } else {
                            None
                        };
                        if let Some(region) = protected_hit {
                            status = MBOX_PSP_INVALID_PARAMETER;
                            format!("BLOCKED tx={tx} off={off:#x} len={len:#x} protected={region}")
                        } else {
                            let mut flash = self.flash.0.borrow_mut();
                            let flash_len = flash.len();
                            let op = match tx {
                                1 => {
                                    for i in 0..len {
                                        let b = if off + i < flash_len {
                                            flash[off + i]
                                        } else {
                                            0xff
                                        };
                                        self.ram.write(ptr + i as u64, Width::B1, u64::from(b));
                                    }
                                    "READ"
                                }
                                2 => {
                                    for i in 0..len {
                                        if off + i < flash_len {
                                            flash[off + i] =
                                                self.ram.read(ptr + i as u64, Width::B1) as u8;
                                        }
                                    }
                                    "WRITE"
                                }
                                3 => {
                                    let end = (off + len).min(flash_len);
                                    if off < end {
                                        flash[off..end].fill(0xff);
                                    }
                                    "ERASE"
                                }
                                _ => {
                                    status = MBOX_PSP_INVALID_PARAMETER;
                                    "INVALID"
                                }
                            };
                            format!("op={op} off={off:#x} len={len:#x} ptr={ptr:#x}")
                        }
                    }
                }
                _ => {
                    if valid_buf && total_size >= 12 {
                        let words = ((total_size.saturating_sub(8) / 4).min(4)) as u64;
                        let mut preview = Vec::with_capacity(words as usize);
                        for i in 0..words {
                            if buf + 8 + i * 4 + 4 <= ram_len {
                                preview.push(format!(
                                    "{:#x}",
                                    self.ram.read(buf + 8 + i * 4, Width::B4) as u32
                                ));
                            }
                        }
                        if preview.is_empty() {
                            String::new()
                        } else {
                            format!("data=[{}]", preview.join(", "))
                        }
                    } else {
                        String::new()
                    }
                }
            }
        };
        if valid_buf {
            self.ram.write(buf + 4, Width::B4, u64::from(status));
        }
        let name = psp_cmd_name(cmd);
        let sep = if detail.is_empty() { "" } else { " " };
        let event = format!(
            "PSP cmd={cmd:#04x}({name}) buf={buf:#x} size={total_size:#x} => status={status:#x}{sep}{detail}"
        );
        let mut smn = self.host_bridge.smn.borrow_mut();
        smn.push_trace(event);
        smn.complete_psp_cmd(status as u16);
    }

    fn pci_device(&mut self, bdf: Bdf, offset: u64) -> Option<Hit<'_>> {
        self.pci_device_inner(bdf, offset)
    }

    fn pci_device_inner(&mut self, bdf: Bdf, offset: u64) -> Option<Hit<'_>> {
        let soc = self.host_bridge.smn.borrow().soc();
        let is_root_host_bridge = bdf == Bdf::new(0, 0, 0)
            || (soc != AmdSoc::Phoenix
                && bdf.device == 0
                && bdf.function == 0
                && (bdf.bus & 0x1f) == 0
                && self.nvme_bus() != Some(bdf.bus)
                && self.nic_bus() != Some(bdf.bus)
                && self.cxl_bus() != Some(bdf.bus)
                && self.internal_bus_a() != Some(bdf.bus));
        if is_root_host_bridge {
            let rb = match soc {
                AmdSoc::Turin => bdf.bus >> 5,
                AmdSoc::Siena | AmdSoc::Genoa => bdf.bus >> 6,
                AmdSoc::Phoenix => 0,
            };
            self.host_bridge.set_rb_index(rb);
            self.host_bridge
                .smn
                .borrow_mut()
                .sync_nbio_ioapic_id(self.nbio_ioapic.id());
            return Some(Hit::new(&mut self.host_bridge, offset, "pci 00:00.0"));
        }
        if bdf == Bdf::new(0, 0, 2) {
            return Some(Hit::new(&mut self.iommu0_pci, offset, "iommu_pci"));
        }
        // AMD DF4 Fabric Indirect Config Access Data (FICAD0..3 at 00:18.4 0xa0..0xc0),
        // addressed by FICAA0..3 at 00:18.4 0x80..0x90 (bits 23:16 = instance,
        // bits 13:11 = func, bits 10:1 = dword reg, bit 0 = instance-targeted).
        if bdf == Bdf::new(0, 0x18, 4)
            && (0xa0..0xc0).contains(&offset)
            && ((offset - 0xa0) & 4) == 0
        {
            let pair = (offset - 0xa0) / 8;
            let ficaa = self.df_views[4].read(0x80 + pair * 4, Width::B4) as u32;
            let inst_en = (ficaa & 1) != 0;
            let inst_id = ((ficaa >> 16) & 0xff) as u8;
            let func = ((ficaa >> 11) & 7) as usize;
            let reg = u64::from(((ficaa >> 1) & 0x3ff) << 2) + (offset & 3);
            let soc = self.host_bridge.smn.borrow().soc();
            let target = &mut self.df_views[func];
            if func == 0 && inst_en && (reg == 0x44 || reg == 0x50) {
                match soc {
                    AmdSoc::Turin if (0x28u8..=0x2f).contains(&inst_id) => {
                        if reg == 0x44 {
                            target.write(0x44, Width::B4, 1);
                        } else {
                            let fid = u64::from(0x20 + (inst_id - 0x28));
                            target.write(0x50, Width::B4, (fid << 8) | u64::from(inst_id));
                        }
                    }
                    AmdSoc::Siena | AmdSoc::Genoa if (0x24u8..=0x27).contains(&inst_id) => {
                        if reg == 0x44 {
                            target.write(0x44, Width::B4, 1);
                        } else {
                            let fid = u64::from(0x20 + (inst_id - 0x24));
                            target.write(0x50, Width::B4, (fid << 8) | u64::from(inst_id));
                        }
                    }
                    _ => {}
                }
            }
            return Some(Hit::new(target, reg, "df_ficad"));
        }
        if bdf.bus == 0 && bdf.device == 0x18 && (bdf.function as usize) < 8 {
            return Some(Hit::new(
                &mut self.df_views[bdf.function as usize],
                offset,
                "pci df",
            ));
        }
        if bdf.bus != 0 && bdf.device == 0 {
            if bdf.function == 0 && self.nvme_bus() == Some(bdf.bus) {
                let nvme = self.nvme.as_mut()?;
                return Some(Hit::new(&mut nvme.pci, offset, "nvme_pci"));
            }
            if bdf.function == 0 && self.nic_bus() == Some(bdf.bus) && self.nic.is_some() {
                return self
                    .nic
                    .as_mut()
                    .map(|nic| Hit::new(nic.config_mut(), offset, "nic_pci"));
            }
            if bdf.function == 0 && self.cxl_bus() == Some(bdf.bus) && self.cxl.is_some() {
                return self
                    .cxl
                    .as_mut()
                    .map(|cxl| Hit::new(&mut cxl.pci, offset, "cxl_pci"));
            }
            if bdf.function == 0 {
                // Check generic board-attached PCIe slots (optional intermediate bridge + endpoint).
                let mut found: Option<(usize, bool)> = None;
                for (idx, slot) in self.pcie_slots.iter_mut().enumerate() {
                    let Some(rp) = self.pci_functions.get_mut(&slot.root_port) else {
                        continue;
                    };
                    let sec = rp.read(0x19, Width::B1) as u8;
                    if sec == 0 {
                        continue;
                    }
                    if let Some(br) = slot.upstream_bridge.as_mut() {
                        if sec == bdf.bus {
                            found = Some((idx, true));
                            break;
                        }
                        let br_sec = br.read(0x19, Width::B1) as u8;
                        if br_sec != 0 && br_sec == bdf.bus {
                            found = Some((idx, false));
                            break;
                        }
                    } else if sec == bdf.bus {
                        found = Some((idx, false));
                        break;
                    }
                }
                if let Some((idx, is_bridge)) = found {
                    let slot = &mut self.pcie_slots[idx];
                    if is_bridge {
                        return slot
                            .upstream_bridge
                            .as_mut()
                            .map(|br| Hit::new(br, offset, "pcie_bridge"));
                    }
                    let label = slot.endpoint.label();
                    return Some(Hit::new(slot.endpoint.config_mut(), offset, label));
                }
            }
            if self.internal_bus_a() == Some(bdf.bus) {
                match bdf.function {
                    0 => return Some(Hit::new(&mut self.igpu, offset, "igpu_pci")),
                    3 => return Some(Hit::new(&mut self.xhci.pci, offset, "xhci_pci")),
                    _ => {}
                }
            }
        }
        let func = self.pci_functions.get_mut(&bdf)?;
        Some(Hit::new(func, offset, "pci"))
    }

    /// Active 16 MiB of flash decoded at `0xff00_0000..0x1_0000_0000` (AMD ROM2 window),
    /// and full 64 MiB linear flash decoded at `0x0000_00fd_0000_0000..0x0000_00fd_0400_0000` (AMD ROM3 window).
    fn flash_offset(&self, addr: u64) -> Option<u64> {
        let len = self.flash.len() as u64;
        if len == 0 {
            return None;
        }
        if (0xff00_0000..0x1_0000_0000).contains(&addr) {
            let from_top = 0x1_0000_0000 - addr;
            let soc = self.host_bridge.smn.borrow().soc();
            if soc != AmdSoc::Phoenix && len >= 2 * crate::psp_boot::ROM_HALF_SIZE as u64 {
                let max_bank = (len >> 24).saturating_sub(1);
                let bank = ((3 ^ u64::from(self.spi_mmio.regs[0x5c] & 0x03)) & max_bank) << 24;
                let half_off = bank + (addr - 0xff00_0000);
                if half_off < len {
                    return Some(half_off);
                }
            }
            if from_top <= len {
                return Some(len - from_top);
            }
        }
        if (0x0000_00fd_0000_0000..0x0000_00fd_0400_0000).contains(&addr) {
            return Some((addr - 0x0000_00fd_0000_0000) % len);
        }
        None
    }
}

/// Decodes and formats the ASK descriptors (`0x34` bytes each) submitted via
/// MPIO `TRANSFER_ASK` (`0x07`) for trace logging.
fn mpio_trace_transfer_ask(ram: &mut Ram, xfer: MpioTransferAsk) -> Vec<String> {
    const ASK: u64 = 0x34;
    let ram_len = ram.len() as u64;
    let count = xfer.count.min(32);
    let mut lines = Vec::new();
    for i in 0..u64::from(count) {
        let ask = xfer.buffer.saturating_add(i * ASK);
        if ask.saturating_add(ASK) > ram_len {
            lines.push(format!("MPIO ASK[{i}] out-of-range addr={ask:#x}"));
            break;
        }
        let dw0 = ram.read(ask, Width::B4) as u32;
        let dw2 = ram.read(ask + 8, Width::B4) as u32;
        let dw3 = ram.read(ask + 12, Width::B4) as u32;
        // openSIL FW3_LINK_STRUCT: the high half contains a width,
        // reversal, status and controller type, not an end lane.
        let start_lane = dw0 & 0xffff;
        let width = (dw0 >> 16) & 0x3f;
        let reversed = dw0 & (1 << 22) != 0;
        let engine_type = dw0 >> 28;
        let dev = (dw2 >> 3) & 0x1f;
        let fun = dw2 & 0x07;
        lines.push(format!(
            "MPIO ASK[{i}] start={start_lane} width={width} reversed={reversed} type={engine_type:#x} requested={dev:02x}.{fun} attr={dw3:#x}"
        ));
    }
    lines
}

/// The MPIO firmware's GET_ASK: every ASK (13 dwords) gets its state for
/// the SETUP_LINK phase (map 1, configure 2, PERST 4, train 6 if the port
/// trained, 8 if its slot is empty) and its wrapper-local port ID at +0x20.
///
/// On Phoenix, wrapper 0 is PHY lanes 0-19 and wrapper 1 is 20+.
/// On SP5/SP6 (Siena/Genoa/Turin), each 16-lane window in `0..128` is its own
/// `(ios, wrapper)` pair, and `128..132` / `132..136` are wrapper 2 on even IOSes.
fn mpio_get_ask(ram: &mut Ram, get_ask: crate::smn::MpioGetAsk, soc: AmdSoc, has_nic: bool) {
    const ASK: u64 = 0x34;
    let mut local = [0u32; 16];
    for i in 0..u64::from(get_ask.count) {
        let ask = get_ask.buffer + i * ASK;
        let lane = ram.read(ask, Width::B4) as u32;
        let start_lane = lane & 0xffff;
        let device = ram.read(ask + 8, Width::B4) as u32;
        let wrapper = match soc {
            AmdSoc::Phoenix => usize::from(start_lane >= 20),
            AmdSoc::Siena | AmdSoc::Genoa | AmdSoc::Turin => {
                if start_lane < 128 {
                    (start_lane / 16) as usize
                } else if start_lane < 132 {
                    8
                } else if start_lane < 136 {
                    9
                } else {
                    10 + (((start_lane - 136) / 16) as usize).min(5)
                }
            }
        };
        let trained = device == (2 << 3 | 5)
            || (has_nic && device == (2 << 3 | 1))
            || (soc == AmdSoc::Siena && start_lane >= 128);
        let state = match get_ask.phase {
            1 => 1,
            6 => 2,
            8 => 4,
            0x30 if trained => 6,
            0x30 => 8,
            _ => 0,
        };
        ram.write(
            ask + 0x20,
            Width::B4,
            u64::from(state | local[wrapper] << 16),
        );
        local[wrapper] += 1;
    }
}

fn write_ram(ram: &mut Ram, addr: u64, bytes: &[u8]) {
    for (i, &b) in bytes.iter().enumerate() {
        ram.write(addr + i as u64, Width::B1, u64::from(b));
    }
}

impl Chipset for Phoenix {
    fn memory(&mut self, addr: u64, _access: Access) -> Option<Hit<'_>> {
        // Low DRAM (0 .. TOM)
        if addr < self.ram.len() as u64 {
            return Some(Hit::new(&mut self.ram, addr, "ram").quiet());
        }
        // ECAM / MMCONF
        if self.mmconf_enabled
            && addr >= self.mmconf_base
            && addr < self.mmconf_base + self.mmconf_len
        {
            let rel = addr - self.mmconf_base;
            let seg = rel >> 28;
            let bus = ((rel >> 20) & 0xff) as u8;
            let dev = ((rel >> 15) & 0x1f) as u8;
            let fun = ((rel >> 12) & 0x07) as u8;
            let reg = rel & 0xfff;
            if seg != 0 {
                // Segment 1+ (Turin RBs 4..7): expose root host bridges at <rb_bus>:00.0
                // and their IOMMUs at <rb_bus>:00.2 (backed by the 0x20/0x60/0xa0/0xe0 slots);
                // never alias Segment 1 onto Segment 0's FCH/DF/NVMe/xHCI devices.
                if dev == 0 && fun == 0 && (bus & 0x3f) == 0 {
                    self.host_bridge.set_rb_index(4 + (bus >> 6));
                    return Some(Hit::new(&mut self.host_bridge, reg, "pci seg1 00:00.0"));
                }
                if seg == 1 && dev == 0 && fun == 2 && (bus & 0x3f) == 0 {
                    return self.pci_device(Bdf::new(bus | 0x20, 0, 2), reg);
                }
                return None;
            }
            return self.pci_device(Bdf::new(bus, dev, fun), reg);
        }
        // IOAPIC
        if (0xfec0_0000..0xfec0_1000).contains(&addr) {
            return Some(Hit::new(&mut self.ioapic, addr - 0xfec0_0000, "ioapic"));
        }
        // NBIO IOAPIC (RB 0 + extra RBs 1..7 on SP5/SP6)
        let nbio_base = self.host_bridge.smn.borrow().ioapic_bar_base();
        if let Some(base) = nbio_base
            && (base..base + 0x100).contains(&addr)
        {
            if let Some(id) = self.host_bridge.smn.borrow_mut().take_nbio_ioapic_id() {
                self.nbio_ioapic.set_id(id);
            }
            return Some(Hit::new(&mut self.nbio_ioapic, addr - base, "nbio_ioapic"));
        }
        if self.host_bridge.smn.borrow().soc() != AmdSoc::Phoenix {
            for rb in 1..8u8 {
                let hit = self.host_bridge.smn.borrow().nbio_ioapic_for_rb(rb);
                if let Some((base, id)) = hit
                    && (base..base + 0x100).contains(&addr)
                {
                    let apic = &mut self.nbio_ioapics_extra[usize::from(rb - 1)];
                    if id != 0 {
                        apic.set_id(id);
                    }
                    return Some(Hit::new(apic, addr - base, "nbio_ioapic"));
                }
            }
        }
        // FCH SPI MMIO
        if (0xfec1_0000..0xfec1_1000).contains(&addr) {
            return Some(Hit::new(&mut self.spi_mmio, addr - 0xfec1_0000, "fch_spi"));
        }
        // FCH eSPI MMIO
        if (0xfec2_0000..0xfec2_1000).contains(&addr) {
            return Some(Hit::new(
                &mut self.espi_mmio,
                addr - 0xfec2_0000,
                "fch_espi",
            ));
        }
        // HPET
        if (0xfed0_0000..0xfed0_0400).contains(&addr) {
            return Some(Hit::new(&mut self.hpet, addr - 0xfed0_0000, "hpet"));
        }
        // FCH SMI EventStatus (0x200) and SmiSciStatus (0x210): W1C, always 0.
        if (0xfed8_0200..0xfed8_0204).contains(&addr) || (0xfed8_0210..0xfed8_0214).contains(&addr)
        {
            return Some(Hit::new(&mut self.fch_smi_sts, 0x20, "fch_smi_sci_sts"));
        }
        // FCH SMI status/pointer (W1C) at 0xfed8_0280..0xfed8_0298
        if (0xfed8_0280..0xfed8_0298).contains(&addr) {
            return Some(Hit::new(
                &mut self.fch_smi_sts,
                addr - 0xfed8_0280,
                "fch_smi",
            ));
        }
        // FCH ACPI MMIO PM Timer at 0xfed8_0808
        if (0xfed8_0808..0xfed8_080c).contains(&addr) {
            return Some(Hit::new(&mut self.pm_tmr, addr - 0xfed8_0808, "fch_pm_tmr"));
        }
        // FCH GPIO (AMD0030) at 0xfed8_1500..0xfed8_1900 (256 pins)
        if (0xfed8_1500..0xfed8_1500 + AMD_GPIO_MMIO_LEN).contains(&addr) {
            return Some(Hit::new(&mut self.gpio, addr - 0xfed8_1500, "fch_gpio"));
        }
        // FCH ACPI MMIO
        if (0xfed8_0000..0xfed8_2000).contains(&addr) {
            return Some(Hit::new(&mut self.fch_mmio, addr - 0xfed8_0000, "fch_mmio"));
        }
        if (0xfedc_2000..0xfedc_6000).contains(&addr) && self.i2c.is_some() {
            let offset = addr - 0xfedc_2000;
            let bus = offset / DESIGNWARE_MMIO_LEN;
            if self.fch_mmio.powered(17) && self.fch_mmio.powered(5 + bus) {
                return Some(Hit::new(
                    &mut self.i2c.as_mut()?.get_mut(bus as usize)?.0,
                    offset % DESIGNWARE_MMIO_LEN,
                    "fch_i2c",
                ));
            }
        }
        // FCH UARTs and their legacy decode
        if FchUarts::decodes(addr) {
            let (uart, offset) = self.uarts.memory(addr)?;
            return Some(Hit::new(uart, offset, "fch_uart"));
        }
        // PSP BAR MMIO (1 MiB window configured via SMN 0x13b1_02e0)
        if let Some(psp_base) = self.host_bridge.smn.borrow().psp_bar_base()
            && addr >= psp_base
            && addr < psp_base + 0x10_0000
        {
            return Some(Hit::new(
                &mut self.psp_mmio_proxy,
                addr - psp_base,
                "psp_bar",
            ));
        }
        // AMD IOMMU MMIO (512 KiB window configured via each RB's `bus:00.2` 0x44/0x48)
        if let Some((bus, iommu_base)) = self.iommu_mmio_base_for(addr) {
            return self
                .iommus
                .get_mut(&bus)
                .map(|iommu| Hit::new(iommu, addr - iommu_base, "iommu"));
        }
        // PCIe NVMe controller BAR0 MMIO
        if let Some(bar0) = self.nvme.as_ref().and_then(Nvme::bar0)
            && addr >= bar0
            && addr < bar0 + u64::from(nvme::BAR0_SIZE)
        {
            return self
                .nvme
                .as_mut()
                .map(|nvme| Hit::new(nvme, addr - bar0, "nvme"));
        }
        // Generic board-attached PCIe endpoint BAR MMIO windows
        let slot_hit = self.pcie_slots.iter().enumerate().find_map(|(idx, slot)| {
            slot.endpoint
                .mmio_windows()
                .into_iter()
                .find(|&(_, base, len)| addr >= base && addr < base + len)
                .map(|(bar, base, _)| (idx, bar, addr - base, slot.endpoint.label()))
        });
        if let Some((idx, bar, off, label)) = slot_hit {
            return self.pcie_slots[idx]
                .endpoint
                .bar_device_for(bar)
                .map(|dev| Hit::new(dev, off, label));
        }
        // PCIe NIC endpoint BAR0 MMIO
        if let Some((base, len)) = self.nic.as_ref().and_then(|n| n.mmio_window())
            && addr >= base
            && addr < base + len
        {
            return self
                .nic
                .as_mut()
                .and_then(|n| n.bar_device())
                .map(|dev| Hit::new(dev, addr - base, "nic"));
        }
        // CXL Type-3 BAR0 (Component/HDM), BAR2 (Device/Mailbox), and committed HPA memory
        if self.cxl.as_ref().is_some_and(|cxl| cxl.decodes(addr)) {
            return self.cxl.as_mut().and_then(|cxl| cxl.memory(addr));
        }
        // Internal Phoenix xHCI0 controller BAR0 MMIO (64 KiB)
        if let Some(bar0) = self.xhci_bar0()
            && addr >= bar0
            && addr < bar0 + XHCI_MMIO_LEN
        {
            return Some(Hit::new(&mut self.xhci, addr - bar0, "xhci"));
        }
        // Top-16 MiB SPI ROM2 window
        if let Some(off) = self.flash_offset(addr) {
            return Some(Hit::new(&mut self.flash, off, "flash").rom());
        }
        // Extra MMIO devices
        if let Some((dev, off, _name)) = self.mmio.lookup(addr) {
            return Some(Hit::new(dev, off, "mmio"));
        }
        None
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        match port {
            0x20..=0x21 => Some(Hit::new(
                &mut self.pic.master,
                u64::from(port - 0x20),
                "pic",
            )),
            0xa0..=0xa1 => Some(Hit::new(&mut self.pic.slave, u64::from(port - 0xa0), "pic")),
            0x40..=0x43 => Some(Hit::new(&mut self.pit, u64::from(port - 0x40), "pit")),
            0x61 => Some(Hit::new(&mut self.port61, 0, "port61")),
            0x70..=0x73 => Some(Hit::new(&mut self.cmos, u64::from(port - 0x70), "cmos")),
            0x80..=0x83 => Some(Hit::new(&mut self.post, u64::from(port - 0x80), "post")),
            _ if self.uarts.decodes_port(port) => {
                let (uart, offset) = self.uarts.port(port)?;
                Some(Hit::new(uart, offset, "fch_uart"))
            }
            0xc00..=0xc01 => Some(Hit::new(
                &mut self.pci_intr,
                u64::from(port - 0xc00),
                "pci_intr",
            )),
            0xcd6..=0xcd7 => Some(Hit::new(
                &mut self.pmio_port,
                u64::from(port - 0xcd6),
                "fch_pmio",
            )),
            0xcf9 if width == Width::B1 => Some(Hit::new(&mut self.cf9, 0, "cf9_reset")),
            0xcf8..=0xcfb => Some(Hit::new(
                &mut self.pci_address,
                u64::from(port - 0xcf8),
                "pci_addr",
            )),
            0xcfc..=0xcff => {
                let (bdf, reg) = self.pci_address.target(port)?;
                self.pci_device(bdf, reg)
            }
            _ => {
                let smi_cmd = self.fch_mmio.read(0x36a, Width::B2) as u16;
                if smi_cmd != 0 && (smi_cmd..smi_cmd.saturating_add(2)).contains(&port) {
                    return Some(Hit::new(
                        &mut self.apm_port,
                        u64::from(port - smi_cmd),
                        "apm_smi",
                    ));
                }
                let pm_tmr_base = self.fch_mmio.read(0x364, Width::B2) as u16;
                if pm_tmr_base != 0 && (pm_tmr_base..pm_tmr_base.saturating_add(4)).contains(&port)
                {
                    return Some(Hit::new(
                        &mut self.pm_tmr,
                        u64::from(port - pm_tmr_base),
                        "pm_tmr",
                    ));
                }
                let pm1_base = self.fch_mmio.read(0x360, Width::B2) as u16;
                if pm1_base != 0 && (pm1_base..pm1_base.saturating_add(8)).contains(&port) {
                    return Some(Hit::new(&mut self.pm1, u64::from(port - pm1_base), "pm1"));
                }
                if let Some((dev, off, _name)) = self.io.lookup(u64::from(port)) {
                    return Some(Hit::new(dev, off, "io"));
                }
                None
            }
        }
    }

    fn peek(&mut self, addr: u64, _access: Access, buf: &mut [u8]) -> usize {
        if let Some(bytes) = self.ram.bytes()
            && (addr as usize) < bytes.len()
        {
            let slice = &bytes[addr as usize..];
            let len = slice.len().min(buf.len());
            buf[..len].copy_from_slice(&slice[..len]);
            return len;
        }
        if let Some(off) = self.flash_offset(addr) {
            let bytes = self.flash.0.borrow();
            if (off as usize) < bytes.len() {
                let slice = &bytes[off as usize..];
                let len = slice.len().min(buf.len());
                buf[..len].copy_from_slice(&slice[..len]);
                return len;
            }
        }
        if let Some(ref cxl) = self.cxl {
            let n = cxl.peek(addr, buf);
            if n > 0 {
                return n;
            }
        }
        0
    }

    fn tick(&mut self) {
        self.pit.tick();
        self.hpet.tick(&mut self.ioapic);
        self.pci_intr
            .deliver_uarts(&self.uarts, &mut self.ioapic, &self.isa_irqs);
        if let Some(buses) = &mut self.i2c {
            let amba = self.fch_mmio.powered(17);
            for (bus, (controller, line)) in buses.iter_mut().enumerate() {
                let powered = amba && self.fch_mmio.powered(5 + bus as u64);
                controller.process();
                line.set(powered && controller.interrupt_pending());
                self.pci_intr.deliver_edge(
                    0x70 + bus as u8,
                    line,
                    &mut self.ioapic,
                    &self.isa_irqs,
                );
            }
        }
        let transfer_ask = self.host_bridge.smn.borrow_mut().take_mpio_transfer_ask();
        if let Some(xfer) = transfer_ask {
            let lines = mpio_trace_transfer_ask(&mut self.ram, xfer);
            let mut smn = self.host_bridge.smn.borrow_mut();
            for line in lines {
                smn.push_trace(line);
            }
        }
        let get_ask = self.host_bridge.smn.borrow_mut().take_mpio_get_ask();
        if let Some(get_ask) = get_ask {
            let soc = self.host_bridge.smn.borrow().soc();
            mpio_get_ask(&mut self.ram, get_ask, soc, self.nic.is_some());
            self.host_bridge.smn.borrow_mut().mpio_done();
        }
        self.process_psp_cmd();
        for iommu in self.iommus.values_mut() {
            iommu.process_commands(&mut self.ram);
        }
        if let Some(nvme_bus) = self.nvme_bus()
            && let Some(nvme) = &mut self.nvme
            && nvme.has_pending()
            && let Some(iommu) = self.iommus.get(&0)
        {
            let xlat = IommuTranslator {
                iommu,
                dev_id: u16::from(nvme_bus) << 8,
            };
            nvme.process_dma(&mut self.ram, &xlat);
        }
        if self.nic_bus().is_some()
            && let Some(nic) = &mut self.nic
        {
            let bme = nic.config().command.get() & CMD_BUS_MASTER != 0;
            let mut dma = femu_pci::PciDma::new(&mut self.ram, &mut self.dma_bus, bme);
            nic.tick(&mut dma);
        }
        let xhci_cmd = self.xhci.pci.header.command.get();
        if self.xhci_bar0().is_some() {
            self.xhci
                .set_dma_bme_enabled(xhci_cmd & CMD_BUS_MASTER != 0);
            self.xhci.process(&mut self.ram);
        }
        let xhci_int_pending = self.xhci.interrupt_pending();
        // Mirror controller interrupt status into PCI Status.IS (bit 3).
        let status = self.xhci.pci.header.status.get();
        self.xhci.pci.header.status.set(if xhci_int_pending {
            status | (1 << 3)
        } else {
            status & !(1 << 3)
        });
        let irq_active = xhci_int_pending && (xhci_cmd & CMD_INTX_DISABLE) == 0;
        let intx_pin = self.xhci.pci.header.interrupt_pin.get().saturating_sub(1);
        if let Some(nbio_pin) = self
            .host_bridge
            .smn
            .borrow()
            .nbio_bridge_irq_pin((8 << 3) | 1, intx_pin)
        {
            self.nbio_ioapic.set_level(nbio_pin, irq_active);
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        [self.hpet.next_event_ns(), self.xhci.next_event_ns()]
            .into_iter()
            .flatten()
            .chain(
                self.i2c
                    .iter()
                    .flatten()
                    .filter_map(|(controller, _)| controller.next_event_ns()),
            )
            .min()
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        let mut events = self.host_bridge.smn.borrow_mut().take_trace_events();
        events.extend(self.espi_mmio.take_trace_events());
        events.extend(self.spi_mmio.take_trace_events());
        events.extend(self.post.take_trace_events());
        events.extend(self.extra_events.borrow_mut().drain(..));
        events
    }

    fn take_released_cores(&mut self) -> u64 {
        self.host_bridge.smn.borrow_mut().take_released_cores()
    }

    fn interrupt_pending(&mut self) -> bool {
        let iommu = self.iommus.get(&0);
        let ram = &mut self.ram;
        let fch = self
            .ioapic
            .highest_pending_vector_with(|rte| {
                iommu.map_or_else(
                    || Some((rte & 0xff) as u8),
                    |i| i.resolve_ioapic_vector(ram, 0x00a0, rte),
                )
            })
            .is_some();
        let nbio = self
            .nbio_ioapic
            .highest_pending_vector_with(|rte| {
                iommu.map_or_else(
                    || Some((rte & 0xff) as u8),
                    |i| i.resolve_ioapic_vector(ram, 0x0001, rte),
                )
            })
            .is_some();
        fch || nbio || self.pic.pending()
    }

    fn take_smi(&mut self) -> bool {
        let mut st = self.sw_smi.borrow_mut();
        std::mem::take(&mut st.pending)
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        let iommu = self.iommus.get(&0);
        let ram = &mut self.ram;
        let resolve = |dev_id: u16, rte: u64, ram: &mut Ram| {
            iommu.map_or_else(
                || Some((rte & 0xff) as u8),
                |i| i.resolve_ioapic_vector(ram, dev_id, rte),
            )
        };
        let fch_vec = self
            .ioapic
            .highest_pending_vector_with(|rte| resolve(0x00a0, rte, ram));
        let nbio_vec = self
            .nbio_ioapic
            .highest_pending_vector_with(|rte| resolve(0x0001, rte, ram));
        match (fch_vec, nbio_vec) {
            (Some(fch), Some(nbio)) if nbio > fch => self
                .nbio_ioapic
                .acknowledge_with(|rte| resolve(0x0001, rte, ram))
                .unwrap(),
            (Some(_), _) => self
                .ioapic
                .acknowledge_with(|rte| resolve(0x00a0, rte, ram))
                .unwrap(),
            (None, Some(_)) => self
                .nbio_ioapic
                .acknowledge_with(|rte| resolve(0x0001, rte, ram))
                .unwrap(),
            (None, None) => self.pic.acknowledge(),
        }
    }

    fn eoi(&mut self, vector: u8) {
        let iommu = self.iommus.get(&0);
        let ram = &mut self.ram;
        self.ioapic.eoi_with(vector, |rte| {
            iommu.map_or_else(
                || Some((rte & 0xff) as u8),
                |i| i.resolve_ioapic_vector(ram, 0x00a0, rte),
            )
        });
        self.nbio_ioapic.eoi_with(vector, |rte| {
            iommu.map_or_else(
                || Some((rte & 0xff) as u8),
                |i| i.resolve_ioapic_vector(ram, 0x0001, rte),
            )
        });
    }

    fn msr_written(&mut self, index: u32, value: u64) {
        if index == MSR_MMIO_CONF_BASE {
            self.mmconf_enabled = value & 1 != 0;
            let bus_bits = ((value >> 2) & 0xf).min(9);
            self.mmconf_len = 1u64 << (20 + bus_bits);
            self.mmconf_base = value & 0x0000_ffff_fff0_0000;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fch_spi_jedec_program_and_erase_share_flash_backing() {
        let backing = Rc::new(RefCell::new(vec![0xffu8; 32 * 1024 * 1024]));
        let mut spi = FchSpi::new(Rc::clone(&backing));

        // RDID (0x9f): Winbond W25Q256JV => ef 40 19.
        spi.write(0x45, Width::B1, 0x9f);
        spi.write(0x48, Width::B1, 0); // tx_cnt = 0
        spi.write(0x4b, Width::B1, 3); // rx_cnt = 3
        spi.write(0x47, Width::B1, 1 << 7); // execute
        assert_eq!(spi.read(0x80, Width::B1), 0xef);
        assert_eq!(spi.read(0x81, Width::B1), 0x40);
        assert_eq!(spi.read(0x82, Width::B1), 0x19);

        // 32 MiB flash starts in 4-byte address mode (SPI_ROM_ADDR32_CTRL0 bit 0 = 1)
        // with SPIx5C=0 (top 16 MiB) and ROM3 base at 0xfd_0000_0000.
        assert_eq!(spi.read(0x50, Width::B1) & 1, 1);
        assert_eq!(spi.read(0x5c, Width::B1), 0);
        assert_eq!(spi.read(0x64, Width::B4), 0xfd);

        // EX4B (0xe9) switches to 3-byte addressing; WREN (0x06) sets WEL in RDSR (0x05).
        spi.write(0x45, Width::B1, 0xe9);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x4b, Width::B1, 0);
        spi.write(0x47, Width::B1, 1 << 7);

        spi.write(0x45, Width::B1, 0x06);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x4b, Width::B1, 0);
        spi.write(0x47, Width::B1, 1 << 7);

        // RDSR (0x05) with tx=1, rx=2 places RX bytes at FIFO[tx..tx+rx] = 0x81..0x82.
        spi.write(0x80, Width::B1, 0x00);
        spi.write(0x81, Width::B1, 0xff);
        spi.write(0x45, Width::B1, 0x05);
        spi.write(0x48, Width::B1, 1);
        spi.write(0x4b, Width::B1, 2);
        spi.write(0x47, Width::B1, 1 << 7);
        assert_eq!(spi.read(0x81, Width::B1), 0x02);
        assert_eq!(spi.read(0x82, Width::B1), 0x02);

        // 3-byte Page Program (0x02) at 0x002000 with default ext_addr=1 => 0x0100_2000.
        spi.write(0x45, Width::B1, 0x02);
        spi.write(0x80, Width::B1, 0x00);
        spi.write(0x81, Width::B1, 0x20);
        spi.write(0x82, Width::B1, 0x00);
        spi.write(0x83, Width::B1, 0x5a);
        spi.write(0x84, Width::B1, 0xa5);
        spi.write(0x48, Width::B1, 5);
        spi.write(0x4b, Width::B1, 0);
        spi.write(0x47, Width::B1, 1 << 7);
        assert_eq!(backing.borrow()[0x0100_2000], 0x5a);
        assert_eq!(backing.borrow()[0x0100_2001], 0xa5);

        // WREN + 4K Sector Erase (0x20) restores 0xff.
        spi.write(0x45, Width::B1, 0x06);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x47, Width::B1, 1 << 7);

        spi.write(0x45, Width::B1, 0x20);
        spi.write(0x80, Width::B1, 0x00);
        spi.write(0x81, Width::B1, 0x20);
        spi.write(0x82, Width::B1, 0x00);
        spi.write(0x48, Width::B1, 3);
        spi.write(0x47, Width::B1, 1 << 7);
        assert_eq!(backing.borrow()[0x0100_2000], 0xff);

        // 32 MiB flash advertises SPI_ROM_ADDR32_CTRL0 (0x50 bit 0).
        assert_eq!(spi.read(0x50, Width::B1) & 1, 1);

        // EN4B (0xb7) + 4-byte Page Program (0x02) in lower half + 4-byte READ (0x03)
        // returns RX bytes at FIFO offset 0x80 + tx.
        spi.write(0x45, Width::B1, 0xb7);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x4b, Width::B1, 0);
        spi.write(0x47, Width::B1, 1 << 7);

        spi.write(0x45, Width::B1, 0x06);
        spi.write(0x47, Width::B1, 1 << 7);

        spi.write(0x45, Width::B1, 0x02);
        spi.write(0x80, Width::B1, 0x00);
        spi.write(0x81, Width::B1, 0x48);
        spi.write(0x82, Width::B1, 0x50);
        spi.write(0x83, Width::B1, 0x00);
        spi.write(0x84, Width::B1, 0x41);
        spi.write(0x85, Width::B1, 0x50);
        spi.write(0x48, Width::B1, 6);
        spi.write(0x4b, Width::B1, 0);
        spi.write(0x47, Width::B1, 1 << 7);
        assert_eq!(&backing.borrow()[0x0048_5000..0x0048_5002], &[0x41, 0x50]);

        spi.write(0x45, Width::B1, 0x03);
        spi.write(0x80, Width::B1, 0x00);
        spi.write(0x81, Width::B1, 0x48);
        spi.write(0x82, Width::B1, 0x50);
        spi.write(0x83, Width::B1, 0x00);
        spi.write(0x48, Width::B1, 4);
        spi.write(0x4b, Width::B1, 2);
        spi.write(0x47, Width::B1, 1 << 7);
        assert_eq!(spi.read(0x84, Width::B1), 0x41);
        assert_eq!(spi.read(0x85, Width::B1), 0x50);
    }

    #[test]
    fn hpet_periodic_timer_delivers_ioapic_interrupt() {
        let clock = Clock::new();
        let mut hpet = Hpet::new(clock.clone());
        let mut ioapic = IoApic::default();

        // Unmask IOAPIC pin 22 with vector 0x50.
        ioapic.write(0x00, Width::B1, 0x10 + 22 * 2);
        ioapic.write(0x10, Width::B4, 0x50);

        // Configure Timer 0: IRQ 22, periodic (bit 3), VAL_SET_CNF (bit 6), INT_ENB (bit 2).
        let cfg = (22u64 << 9) | (1 << 6) | (1 << 3) | (1 << 2);
        hpet.write(0x100, Width::B8, cfg);
        hpet.write(0x108, Width::B8, 100); // comparator
        hpet.write(0x108, Width::B8, 100); // period
        hpet.write(0x10, Width::B8, 1); // ENABLE_CNF

        hpet.tick(&mut ioapic);
        assert!(!ioapic.pending());

        // Advance clock by 10 us (~143 ticks > 100).
        clock.advance(10_000);
        hpet.tick(&mut ioapic);
        assert_eq!(ioapic.acknowledge(), Some(0x50));
        assert!(!ioapic.pending());

        // Next period fires after another 10 us.
        clock.advance(10_000);
        hpet.tick(&mut ioapic);
        assert_eq!(ioapic.acknowledge(), Some(0x50));
    }

    #[test]
    fn hpet_level_periodic_timer_deasserts_on_sts_clear() {
        let clock = Clock::new();
        let mut hpet = Hpet::new(clock.clone());
        let mut ioapic = IoApic::default();

        // Unmask IOAPIC pin 22 as level-triggered (bit 15) with vector 0x51.
        ioapic.write(0x00, Width::B1, 0x10 + 22 * 2);
        ioapic.write(0x10, Width::B4, 0x0000_8051);

        // Configure Timer 0: IRQ 22, level-triggered (bit 1), periodic (bit 3),
        // VAL_SET_CNF (bit 6), INT_ENB (bit 2).
        let cfg = (22u64 << 9) | (1 << 6) | (1 << 3) | (1 << 2) | (1 << 1);
        hpet.write(0x100, Width::B8, cfg);
        hpet.write(0x108, Width::B8, 100);
        hpet.write(0x108, Width::B8, 100);
        hpet.write(0x10, Width::B8, 1);

        clock.advance(10_000);
        hpet.tick(&mut ioapic);
        assert_eq!(ioapic.acknowledge(), Some(0x51));

        // Clear HPET_STS bit 0 (W1C) before EOI: line must deassert (no storm).
        hpet.write(0x20, Width::B8, 1);
        hpet.tick(&mut ioapic);
        ioapic.eoi(0x51);
        assert!(!ioapic.pending());

        // Next period fires cleanly.
        clock.advance(10_000);
        hpet.tick(&mut ioapic);
        assert_eq!(ioapic.acknowledge(), Some(0x51));
    }

    #[test]
    fn fch_aoac_espi_and_cf9_behave_like_hardware() {
        let mut aoac = FchAcpiMmio::default();
        aoac.write(0x1e40, Width::B1, 0x08); // PWR_ON_DEV=1
        assert_eq!(aoac.read(0x1e41, Width::B1), 0x07);
        aoac.write(0x1e40, Width::B1, 0x00);
        assert_eq!(aoac.read(0x1e41, Width::B1), 0x00);

        let mut espi = FchEspiMmio::default();
        // GET_CONFIGURATION (cmd=1) for General Capabilities (0x0008):
        espi.write(0x00, Width::B4, (0x08 << 16) | 0x08 | 0x01);
        assert_eq!(espi.read(0x00, Width::B4) & 0x08, 0);
        assert_eq!(espi.read(0x04, Width::B4), 0x0304_000f);
        assert_ne!(espi.read(0x70, Width::B4) & (1 << 28), 0);

        // Out of reset: Peripheral (0x0010) is enabled+ready (0x3), VW (0x0020) is disabled.
        espi.write(0x00, Width::B4, (0x10 << 16) | 0x08 | 0x01);
        assert_eq!(espi.read(0x04, Width::B4), 0x0000_0003);
        espi.write(0x00, Width::B4, (0x20 << 16) | 0x08 | 0x01);
        assert_eq!(espi.read(0x04, Width::B4) & 0x3, 0);

        // SET_CONFIGURATION (cmd=0) enables VW (0x0020) -> ready bit (bit 1) asserts.
        espi.write(0x04, Width::B4, 0x0000_3f01);
        espi.write(0x00, Width::B4, (0x20 << 16) | 0x08);
        espi.write(0x00, Width::B4, (0x20 << 16) | 0x08 | 0x01);
        assert_eq!(espi.read(0x04, Width::B4), 0x0000_3f03);

        // IN_BAND_RESET (cmd=2) disables VW again while keeping Peripheral enabled.
        espi.write(0x00, Width::B4, 0x08 | 0x02);
        espi.write(0x00, Width::B4, (0x20 << 16) | 0x08 | 0x01);
        assert_eq!(espi.read(0x04, Width::B4) & 0x3, 0);

        let mut cf9 = Cf9Reset::default();
        cf9.write(0, Width::B4, 0x06); // dword write must not trigger reset
        assert!(!cf9.triggered);
        cf9.write(0, Width::B1, 0x06); // byte write with SYS_RST|RST_CPU triggers reset
        assert!(cf9.triggered);
    }

    #[test]
    fn apob_encodes_configured_core_count() {
        let bytes = apob::build_apob_with_cores(DEFAULT_TOM, &[], 4);
        // Header (0x10) + Group 9 Type 9 (0x40 with 0 holes) + Group 3 Type 3 header (0x30).
        let ccx_data = &bytes[0x10 + 0x40 + 0x30..];
        assert_eq!(ccx_data[0], 0); // CCD 0
        assert_eq!(ccx_data[1], 0); // Complex 0
        for core in 0..4 {
            assert_eq!(
                &ccx_data[2 + core * 3..2 + (core + 1) * 3],
                &[core as u8, 1, 0]
            );
        }
        assert_eq!(ccx_data[2 + 4 * 3], 0xff); // Core 4 absent
    }

    fn test_phoenix() -> Phoenix {
        let boot = PspBootImage {
            reset_image: Vec::new(),
            reset_dst: 0x0100_0000,
            reset_cs_base: 0x0100_0000,
            bl2_ram_addr: 0x0100_1000,
            bl2_bytes: Vec::new(),
            apob_dst: None,
            boot_slot: crate::psp_boot::PspBootSlot::Single,
            bios_dir_off: 0,
            rom_page: 0,
            efs_off: 0,
            flash_window_base: 0,
            efs_gen_word: 0,
            active_slot_range: None,
        };
        Phoenix::new(
            vec![0xff; 0x1000],
            boot,
            Clock::new(),
            Box::new(std::io::sink()),
        )
    }

    #[test]
    fn i2c_component_identity_follows_each_aoac_power_switch() {
        let mut phx = test_phoenix();
        phx.fch_mmio.write(0x1e4a, Width::B1, 8);
        assert!(phx.memory(0xfedc_20fc, Access::default()).is_none());
        phx.fch_mmio.write(0x1e62, Width::B1, 8); // AMBA
        for bus in 0..4 {
            let ctrl = 0xfed8_1e4a + 2 * bus;
            let id = 0xfedc_20fc + 0x1000 * bus;
            for on in [true, false] {
                let power = phx.memory(ctrl, Access::default()).unwrap();
                power
                    .device
                    .write(power.offset, Width::B1, if on { 8 } else { 0 });
                let value = phx
                    .memory(id, Access::default())
                    .map(|hit| hit.device.read(hit.offset, Width::B4));
                assert_eq!(value, on.then_some(0x4457_0140));
            }
        }
    }

    #[test]
    fn i2c_tx_empty_reaches_the_programmed_apic_input_once() {
        let mut phx = test_phoenix();
        phx.fch_mmio.write(0x1e62, Width::B1, 8);
        phx.fch_mmio.write(0x1e4a, Width::B1, 8);
        phx.pci_intr.write(0, Width::B1, 0xf0);
        phx.pci_intr.write(1, Width::B1, 10);
        phx.ioapic.write(0, Width::B1, 0x10 + 2 * 10);
        phx.ioapic.write(0x10, Width::B4, 0x51);
        for (addr, value) in [(0xfedc_2030, 1 << 4), (0xfedc_206c, 1)] {
            let hit = phx.memory(addr, Access::default()).unwrap();
            hit.device.write(hit.offset, Width::B4, value);
        }
        phx.tick();
        assert_eq!(phx.ioapic.highest_pending_vector(), Some(0x51));
        phx.ioapic.acknowledge();
        phx.tick();
        assert!(!phx.ioapic.pending());
    }

    #[test]
    fn psp_rejects_bad_buffer_and_nbio_ioapic_id_syncs_both_ways() {
        let mut phx = test_phoenix();

        // PSP ARMOR_SPI_TRANSACTION (0x51) with buf=0 must return status=1 (invalid parameter).
        phx.host_bridge.smn.borrow_mut().write(0x0381_0574, 0);
        phx.host_bridge.smn.borrow_mut().write(0x0381_0578, 0);
        phx.host_bridge
            .smn
            .borrow_mut()
            .write(0x0381_0570, 0x0051_0000);
        phx.tick();
        assert_eq!(
            phx.host_bridge.smn.borrow_mut().read(0x0381_0570) & 0xffff,
            1
        );

        // Enable NBIO IOAPIC BAR at 0xfec0_1000 and verify SMN <-> MMIO ID sync.
        phx.host_bridge
            .smn
            .borrow_mut()
            .write(0x13b1_02f0, 0xfec0_1001);
        phx.host_bridge
            .smn
            .borrow_mut()
            .write(0x0280_1000, 0x2200_0000);
        {
            let hit = phx.memory(0xfec0_1000, Access::default()).unwrap();
            hit.device.write(hit.offset, Width::B4, 0); // index 0 = IOAPIC_ID
        }
        let mmio_id = {
            let hit = phx.memory(0xfec0_1010, Access::default()).unwrap();
            hit.device.read(hit.offset, Width::B4)
        };
        assert_eq!(mmio_id, 0x2200_0000);

        // Writing a new ID via MMIO is reflected when read back through SMN 0x0280_1000.
        {
            let hit = phx.memory(0xfec0_1010, Access::default()).unwrap();
            hit.device.write(hit.offset, Width::B4, 0x2300_0000);
        }
        {
            let hit = phx.pci_device(Bdf::new(0, 0, 0), 0xb8).unwrap();
            hit.device.write(hit.offset, Width::B4, 0x0280_1000);
        }
        let smn_id = {
            let hit = phx.pci_device(Bdf::new(0, 0, 0), 0xbc).unwrap();
            hit.device.read(hit.offset, Width::B4)
        };
        assert_eq!(smn_id, 0x2300_0000);
    }

    #[test]
    fn xsave_cpuid_subleaves_match_advertised_xcr0_size() {
        let model = ryzen_8945hs();
        let topo = CpuTopology {
            apic_id: 0,
            cores: model.cores,
        };
        let [xcr0_lo, cur_size, max_size, _] = (model.cpuid)(0xd, 0, topo);
        assert_eq!(xcr0_lo, 0x7); // x87 + SSE + AVX
        let [avx_size, avx_offset, _, _] = (model.cpuid)(0xd, 2, topo);
        assert_eq!(avx_offset, 576);
        assert_eq!(avx_size, 256);
        assert_eq!(avx_offset + avx_size, cur_size);
        assert_eq!(cur_size, max_size);
    }

    #[test]
    fn phoenix_cpuid_reports_per_core_topology() {
        let model = ryzen_8945hs_with_cores(CoreCount::new(4).unwrap());
        for core in 0..model.cores {
            let topo = CpuTopology {
                apic_id: core as u8,
                cores: model.cores,
            };
            let [_, ebx1, _, _] = (model.cpuid)(0x1, 0, topo);
            assert_eq!((ebx1 >> 16) & 0xff, model.cores as u32);

            let [eax_b1, ebx_b1, _, edx_b1] = (model.cpuid)(0xb, 1, topo);
            assert_eq!(eax_b1, 2); // log2(4)
            assert_eq!(ebx_b1, model.cores as u32);
            assert_eq!(edx_b1, core as u32);

            let [eax_b2, ebx_b2, ecx_b2, edx_b2] = (model.cpuid)(0xb, 2, topo);
            assert_eq!([eax_b2, ebx_b2, ecx_b2, edx_b2], [0, 0, 2, core as u32]);

            let [_, _, ecx_8, _] = (model.cpuid)(0x8000_0008, 0, topo);
            assert_eq!(ecx_8 & 0xff, (model.cores - 1) as u32);
            assert_eq!((ecx_8 >> 12) & 0xf, 2); // ApicIdSize

            let [eax_1e, ebx_1e, ecx_1e, _] = (model.cpuid)(0x8000_001e, 0, topo);
            assert_eq!(eax_1e, core as u32);
            assert_eq!(ebx_1e, core as u32);
            assert_eq!(ecx_1e, 0);
        }
    }

    #[test]
    fn fch_spi_enforces_wren_restricted_cmd_rom_armor_and_ab_slot_bounds() {
        let backing = Rc::new(RefCell::new(vec![0xffu8; 16 * 1024 * 1024]));
        let mut spi = FchSpi::with_options(
            Rc::clone(&backing),
            0,
            false,
            vec![("active_slot_A".into(), 0x10_0000..0x20_0000)],
        );

        // 1. Page Program without WREN must be rejected and set ILLEGAL_ACCESS (bit 21).
        spi.write(0x45, Width::B1, 0x02);
        spi.write(0x80, Width::B1, 0x00);
        spi.write(0x81, Width::B1, 0x10);
        spi.write(0x82, Width::B1, 0x00);
        spi.write(0x83, Width::B1, 0x42);
        spi.write(0x48, Width::B1, 4);
        spi.write(0x47, Width::B1, 0x80);
        assert_eq!(backing.borrow()[0x1000], 0xff);
        assert_ne!(spi.read(0x02, Width::B1) & (1 << 5), 0);
        // W1C clears ILLEGAL_ACCESS.
        spi.write(0x02, Width::B1, 1 << 5);
        assert_eq!(spi.read(0x02, Width::B1) & (1 << 5), 0);

        // 2. Writing inside protected active_slot_A fails even with WREN.
        spi.write(0x45, Width::B1, 0x06);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x47, Width::B1, 0x80);
        spi.write(0x45, Width::B1, 0x02);
        spi.write(0x80, Width::B1, 0x10);
        spi.write(0x81, Width::B1, 0x00);
        spi.write(0x82, Width::B1, 0x00);
        spi.write(0x83, Width::B1, 0xaa);
        spi.write(0x48, Width::B1, 4);
        spi.write(0x47, Width::B1, 0x80);
        assert_eq!(backing.borrow()[0x10_0000], 0xff);
        assert_ne!(spi.read(0x02, Width::B1) & (1 << 5), 0);
        spi.write(0x02, Width::B1, 1 << 5);

        // 3. Writing to inactive slot B (0x30_0000) succeeds with WREN.
        spi.write(0x45, Width::B1, 0x06);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x47, Width::B1, 0x80);
        spi.write(0x45, Width::B1, 0x02);
        spi.write(0x80, Width::B1, 0x30);
        spi.write(0x81, Width::B1, 0x00);
        spi.write(0x82, Width::B1, 0x00);
        spi.write(0x83, Width::B1, 0x55);
        spi.write(0x48, Width::B1, 4);
        spi.write(0x47, Width::B1, 0x80);
        assert_eq!(backing.borrow()[0x30_0000], 0x55);

        // 4. SPI_RestrictedCmd (0x04) blocks matching opcode (0x20 = 4K erase).
        spi.write(0x04, Width::B1, 0x20);
        spi.write(0x45, Width::B1, 0x06);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x47, Width::B1, 0x80);
        spi.write(0x45, Width::B1, 0x20);
        spi.write(0x80, Width::B1, 0x30);
        spi.write(0x81, Width::B1, 0x00);
        spi.write(0x82, Width::B1, 0x00);
        spi.write(0x48, Width::B1, 3);
        spi.write(0x47, Width::B1, 0x80);
        assert_eq!(backing.borrow()[0x30_0000], 0x55);
        assert_ne!(spi.read(0x02, Width::B1) & (1 << 5), 0);
        spi.write(0x02, Width::B1, 1 << 5);

        // 5. ROM Armor lockdown blocks all direct MMIO writes even outside protected ranges.
        spi.enable_rom_armor("test");
        spi.write(0x45, Width::B1, 0x06);
        spi.write(0x48, Width::B1, 0);
        spi.write(0x47, Width::B1, 0x80);
        spi.write(0x45, Width::B1, 0x02);
        spi.write(0x80, Width::B1, 0x30);
        spi.write(0x81, Width::B1, 0x00);
        spi.write(0x82, Width::B1, 0x01);
        spi.write(0x83, Width::B1, 0x77);
        spi.write(0x48, Width::B1, 4);
        spi.write(0x47, Width::B1, 0x80);
        assert_eq!(backing.borrow()[0x30_0001], 0xff);
        assert_ne!(spi.read(0x02, Width::B1) & (1 << 5), 0);
    }

    #[test]
    fn iommu_capability_aliases_smn_and_decodes_512k_mmio() {
        let boot = PspBootImage {
            reset_image: Vec::new(),
            reset_dst: 0x0100_0000,
            reset_cs_base: 0x0100_0000,
            bl2_ram_addr: 0x0100_1000,
            bl2_bytes: Vec::new(),
            apob_dst: None,
            boot_slot: crate::psp_boot::PspBootSlot::Single,
            bios_dir_off: 0,
            rom_page: 0,
            efs_off: 0,
            flash_window_base: 0,
            efs_gen_word: 0,
            active_slot_range: None,
        };
        let mut phx = Phoenix::new(
            vec![0xff; 0x1000],
            boot,
            Clock::new(),
            Box::new(std::io::sink()),
        );
        let d0f2 = Bdf::new(0, 0, 2);

        // Capability header, range, and misc defaults match PPR 55570 via both PCI and SMN.
        let read_pci = |phx: &mut Phoenix, off: u64| {
            let hit = phx.pci_device(d0f2, off).unwrap();
            hit.device.read(hit.offset, Width::B4) as u32
        };
        assert_eq!(read_pci(&mut phx, 0x40), IOMMU_CAP_HEADER_DEFAULT);
        assert_eq!(read_pci(&mut phx, 0x4c), 0);
        assert_eq!(read_pci(&mut phx, 0x50), IOMMU_CAP_MISC_DEFAULT);
        assert_eq!(
            phx.host_bridge.smn.borrow_mut().read(0x13f0_0040),
            IOMMU_CAP_HEADER_DEFAULT
        );
        assert_eq!(
            phx.host_bridge.smn.borrow_mut().read(0x13f0_0050),
            IOMMU_CAP_MISC_DEFAULT
        );

        // Writing D0F2 0x44/0x48 updates SMN 0x13f0_0044/0x13f0_0048 and enables 512 KiB MMIO.
        {
            let hit = phx.pci_device(d0f2, 0x48).unwrap();
            hit.device.write(hit.offset, Width::B4, 0);
        }
        {
            let hit = phx.pci_device(d0f2, 0x44).unwrap();
            hit.device.write(hit.offset, Width::B4, 0xfd30_0001);
        }
        assert_eq!(
            phx.host_bridge.smn.borrow_mut().read(0x13f0_0044),
            0xfd30_0001
        );
        let efr = {
            let hit = phx.memory(0xfd30_0030, Access::default()).unwrap();
            hit.device.read(hit.offset, Width::B8)
        };
        assert_ne!(efr, u64::MAX);
        assert_ne!(efr, 0);
        // Counter configuration register at +0x4000 (past 16 KiB) decodes as 0, not unmapped 0xff.
        let counter_cfg = {
            let hit = phx.memory(0xfd30_4000, Access::default()).unwrap();
            hit.device.read(hit.offset, Width::B8)
        };
        assert_eq!(counter_cfg, 0);
        assert!(phx.memory(0xfd37_fff8, Access::default()).is_some());
        assert!(phx.memory(0xfd38_0000, Access::default()).is_none());

        // Writing via SMN 0x13f0_0044 is reflected through PCI D0F2 0x44 (and disables MMIO).
        phx.host_bridge
            .smn
            .borrow_mut()
            .write(0x13f0_0044, 0xfd30_0000);
        assert_eq!(read_pci(&mut phx, 0x44), 0xfd30_0000);
        assert!(phx.memory(0xfd30_0030, Access::default()).is_none());
    }
}
