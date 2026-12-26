//! AMD AM4 desktop SoC chipset model covering all CPU families supported by
//! 400-series AM4 motherboards (ASRock B450 Pro4):
//! - Summit Ridge / Pinnacle Ridge (ZP, Family 17h Model 01h/08h, SMU V9, DF2, Taishan FCH)
//! - Raven Ridge / Picasso (RV/PCO, Family 17h Model 11h/18h, SMU V10, DF2, Sandstone FCH)
//! - Matisse (MTS/SSP, Family 17h Model 71h, SMU V11, DF3, Huashan FCH)
//! - Renoir (RN, Family 17h Model 60h, SMU V12, DF3, Shasta FCH)
//! - Vermeer (VMR/SSP, Family 19h Model 21h, SMU V11, DF3, Huashan FCH), one or two CCDs
//! - Cezanne (CZN, Family 19h Model 50h, SMU V12, DF3, Shasta FCH)

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::io::Write;
use std::rc::Rc;

use femu_aspeed::host::AstVga;
use femu_bus::{AddressMap, Clock, Device, Hit, Latch, Line, Ram, Width};
use femu_i2c::{DESIGNWARE_MMIO_LEN, DesignWareConfig, DesignWareI2c, I2cBus, I2cSpeed};
use femu_nvme::{self as nvme, Nvme};
use femu_pc::cmos::Cmos;
use femu_pc::hpet::Hpet;
use femu_pc::i8042::I8042;
use femu_pc::ioapic::IoApic;
use femu_pc::pic::Pic;
use femu_pc::pit::Pit;
use femu_pc::uart::Uart;
use femu_pc::{Access, Chipset, CpuModel, CpuTopology, CpuVendor, MsrSpec};
use femu_pci::{
    Bdf, CMD_BUS_MASTER, CMD_INTX_DISABLE, CMD_MEM_ENABLE, ConfigAddress, Identity, PciEndpoint,
    PcieFunction,
};
use femu_spi::amd::{AmdSpi100Config, AmdSpi100Controller, RomProtect};
use femu_spi::flash::{NorFlash, NorFlashConfig};
use femu_usb::{XHCI_MMIO_LEN, XhciConfig, XhciController};

use crate::am4_topology::{Am4Topology, MAX_CCDS};
use crate::apob::{self, HoleType, MemoryHole};
use crate::brand::BrandString;
use crate::dxio::{self, Dxio};
use crate::fabric::{HostBridge, IommuPci, PspBarMmio, SmnNode, acknowledge_fch_or_nbio};
use crate::fch::{
    AbPort, AcpiPmTimer, AmdSmbus, AmdTpm, ApmPort, Cf9Reset, FchEspiMmio, FchSmiStatusMmio,
    FchUarts, FlashMmapView, PciIntr, Port61, PostPort, SerialIrq, SharedFchMmio,
    SharedFchMmioView, SharedPmioPort, SwSmiState,
};
use crate::gpio::{AMD_GPIO_MMIO_LEN, AmdGpio};
use crate::iommu::{AmdIommu, IommuTranslator};
use crate::promontory::{PROMONTORY_GPIO_BASE, PROMONTORY_GPIO_LEN, Promontory};
use crate::psp_boot::{Am4Cpu, PspBootImage};
use crate::psp_ftpm::{self, PspFtpm};
use crate::smn::{CORE_STRIDE, INITPKG7, InitPkg7};

const AMD_VENDOR: u16 = 0x1022;

/// Default low RAM size (2 GiB).
pub const DEFAULT_TOM: u64 = 0x8000_0000;

const FOUR_GIB: u64 = 1 << 32;

/// The DRAM, as the PSP's boot loader maps it.
#[derive(Debug, Clone, Copy)]
pub struct Am4Memory {
    /// All of it, in bytes.
    pub size: u64,
    /// The most of it that is mapped below 4 GiB.
    pub below_4g: u64,
    /// Seed of what the part below 4 GiB holds at power-on. Zeros without.
    pub noise: Option<u64>,
}

impl Default for Am4Memory {
    fn default() -> Self {
        Self {
            size: DEFAULT_TOM,
            below_4g: DEFAULT_TOM,
            noise: None,
        }
    }
}

impl Am4Memory {
    /// DRAM at the top of the memory that the PSP keeps, on a retail board
    /// with more than fits below 4 GiB.
    const PSP_KEEPS: u64 = 0xcc_0000;

    /// TOP_MEM: the end of the DRAM below 4 GiB.
    pub fn tom(self) -> u64 {
        self.size.min(self.below_4g)
    }

    /// TOP_MEM2: the end of the DRAM above 4 GiB, if there is any.
    fn tom2(self) -> Option<u64> {
        let above = self.size - self.tom();
        (above > 0).then_some(FOUR_GIB + above)
    }

    fn top(self) -> u64 {
        self.tom2().unwrap_or(self.tom())
    }

    fn holes(self) -> Vec<MemoryHole> {
        let mmio = MemoryHole {
            base: self.tom(),
            size: FOUR_GIB - self.tom(),
            kind: HoleType::Mmio,
        };
        let kept = self.tom2().map(|top| MemoryHole {
            base: top - Self::PSP_KEEPS,
            size: Self::PSP_KEEPS,
            kind: HoleType::PrivilegedDram,
        });
        std::iter::once(mmio).chain(kept).collect()
    }

    /// The memory at power-on. What is mapped above 4 GiB is there as well;
    /// the part between is not decoded.
    fn power_on(self) -> Ram {
        let mut ram = Ram::new(self.top() as usize);
        if let Some(seed) = self.noise {
            let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
            let low = &mut ram.as_mut_slice()[..self.tom() as usize];
            for word in low.as_chunks_mut::<8>().0 {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                *word = state.to_le_bytes();
            }
        }
        ram
    }

    fn decodes(self, addr: u64) -> bool {
        addr < self.tom()
            || self
                .tom2()
                .is_some_and(|top| (FOUR_GIB..top).contains(&addr))
    }
}

/// Default ECAM (MMCONF) base on ASRock B450 Pro4 (128 buses at `0xf000_0000`).
pub const DEFAULT_MMCONF_BASE: u64 = 0xf000_0000;
const MMCONF_BUS_BITS: u64 = 7; // 128 buses (128 MiB)
const MMCONF_MSR_RESET: u64 = DEFAULT_MMCONF_BASE | (MMCONF_BUS_BITS << 2) | 1;
const MSR_MMIO_CONF_BASE: u32 = 0xc001_0058;

/// PSP / MP0 C2P mailbox SMN addresses (and PSP BAR `+0x10570..78`).
const MP0_FTPM_CMD: u32 = 0x0381_051c;
/// The LPC bridge, and the ROM protect registers in its configuration space.
const LPC: Bdf = Bdf::new(0, 0x14, 3);
const ROM_PROTECT: std::ops::Range<u64> = 0x50..0x60;
const MP0_C2P_CMD: u32 = 0x0381_0570;
const MP0_C2P_BUF_LO: u32 = 0x0381_0574;
const MP0_C2P_BUF_HI: u32 = 0x0381_0578;
const MP0_C2P_READY: u32 = 1 << 31;

/// SMU thread enable / topology configuration registers.
const SMU_THREAD_ENABLE_LEGACY: u32 = 0x0005_a818;
const SMU_THREAD_CONFIG_LEGACY: u32 = 0x0005_a81c;
const SMU_THREAD_ENABLE_SSP: u32 = 0x3008_1018;
const SMU_THREAD_CONFIG_SSP: u32 = 0x3008_101c;
/// SMU down-core request registers.
const SMU_DOWNCORE_LEGACY: u32 = 0x0005_a860;
const SMU_DOWNCORE_SSP: u32 = 0x3008_1020;
/// Distance between the per-CCD SMN blocks on Matisse and Vermeer.
const CCD_SMN_STRIDE: u32 = 0x0200_0000;
/// That between the SMN blocks of their cores: `AmdCcxZen3Dxe` reads `2082_2fec`
/// for core 1 of CCD 1.
const CCD_CORES_STRIDE: u32 = 0x0080_0000;

/// NBIO PSP BAR and IOAPIC BAR SMN addresses (IOHC0 = `13b0_0000`, IOHC3 = `13e0_0000`).
const NBIO_IOHC0_PSP_BAR_LO: u32 = 0x13b1_02e0;
const NBIO_IOHC0_PSP_BAR_HI: u32 = 0x13b1_02e4;
const NBIO_IOHC0_IOAPIC_BAR_LO: u32 = 0x13b1_02f0;
const NBIO_IOHC3_PSP_BAR_LO: u32 = 0x13e1_02e0;
const NBIO_IOHC3_PSP_BAR_HI: u32 = 0x13e1_02e4;
const NBIO_IOHC3_IOAPIC_BAR_LO: u32 = 0x13e1_02f0;
const NBIO_IOAPIC_ID_REG: u32 = 0x0280_1000;
/// The IOMMU's configuration space in SMN, of NBIO quadrant 0.
const IOMMU_CAP_SMN_BASE: u32 = 0x13f0_0000;
/// From one NBIO quadrant's IOMMU to the next one's.
const IOMMU_SMN_STRIDE: u32 = 0x10_0000;
const IOMMU_MMIO_LEN: u64 = 0x8_0000;
const IOHC_DEV_REMAP_BASE: u32 = 0x13b1_00b8;
const NBIO_BR_INT_ROUTING_BASE: u32 = 0x1430_0040;
const NBIO_MAX_BRIDGES: u32 = 20;

const SMU_RESP_OK: u32 = 1;

/// FCH I2C controller MMIO bases (I2C0..I2C3).
const I2C_BASES: [u64; 4] = [0xfedc_2000, 0xfedc_3000, 0xfedc_4000, 0xfedc_5000];

/// SMU mailbox generation for an AM4 CPU family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Am4SmuGen {
    /// Summit / Pinnacle Ridge: MSG `3b10528`, RESP `3b10564`, ARGS `3b10598`.
    V9,
    /// Raven / Picasso: MSG `3b10528`, RESP `3b10564`, ARGS `3b10998`.
    V10,
    /// Matisse / Vermeer: MSG `3b10530`, RESP `3b1057c`, ARGS `3b109c4`.
    V11,
    /// Renoir / Cezanne: MSG `3b10528`, RESP `3b10564`, ARGS `3b10998`.
    V12,
}

/// Data Fabric generation for an AM4 CPU family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Am4DfGen {
    /// DF2 (Summit / Pinnacle: `1022:1460..1467`).
    Df2Zp,
    /// DF2 (Raven / Picasso: `1022:15e8..15ef`).
    Df2Rv,
    /// DF3 (Matisse / Vermeer: `1022:1440..1447`).
    Df3Ssp,
    /// DF3 (Renoir / Cezanne: `1022:1448..144f`).
    Df3Rn,
}

impl Am4Cpu {
    pub const fn signature(self) -> u32 {
        match self {
            Self::Summit => 0x0080_0f11,
            Self::Pinnacle => 0x0080_0f82,
            Self::Raven => 0x0081_0f10,
            Self::Picasso => 0x0081_0f81,
            Self::Matisse => 0x0087_0f10,
            Self::Renoir => 0x0086_0f01,
            Self::Vermeer => 0x00a2_0f12,
            Self::Vermeer5950X => 0x00a2_0f10,
            Self::Cezanne => 0x00a5_0f00,
        }
    }

    const fn brand(self) -> BrandString {
        BrandString::new(match self {
            Self::Summit => b"AMD Ryzen 7 1700X Eight-Core Processor          ",
            Self::Pinnacle => b"AMD Ryzen 7 2700X Eight-Core Processor          ",
            Self::Raven => b"AMD Ryzen 5 2400G with Radeon Vega Graphics     ",
            Self::Picasso => b"AMD Ryzen 5 3400G with Radeon Vega Graphics     ",
            Self::Matisse => b"AMD Ryzen 7 3700X 8-Core Processor              ",
            Self::Renoir => b"AMD Ryzen 7 PRO 4750G with Radeon Graphics      ",
            Self::Vermeer => b"AMD Ryzen 7 5800X 8-Core Processor              ",
            Self::Vermeer5950X => b"AMD Ryzen 9 5950X 16-Core Processor             ",
            Self::Cezanne => b"AMD Ryzen 7 5700G with Radeon Graphics          ",
        })
    }

    pub const fn microcode_patch(self) -> u64 {
        match self {
            Self::Summit => 0x0800_1139,
            Self::Pinnacle => 0x0800_820e,
            Self::Raven => 0x0810_101b,
            Self::Picasso => 0x0810_810e,
            Self::Matisse => 0x0870_1035,
            Self::Renoir => 0x0860_010f,
            Self::Vermeer => 0x0a20_1213,
            Self::Vermeer5950X => 0x0a20_102b,
            Self::Cezanne => 0x0a50_0014,
        }
    }

    pub const fn smu_gen(self) -> Am4SmuGen {
        match self {
            Self::Summit | Self::Pinnacle => Am4SmuGen::V9,
            Self::Raven | Self::Picasso => Am4SmuGen::V10,
            Self::Matisse | Self::Vermeer | Self::Vermeer5950X => Am4SmuGen::V11,
            Self::Renoir | Self::Cezanne => Am4SmuGen::V12,
        }
    }

    pub const fn smu_version(self) -> u32 {
        match self {
            Self::Summit => 0x0019_5600,                       // 25.86
            Self::Pinnacle => 0x002b_1900,                     // 43.25
            Self::Raven => 0x001e_6200,                        // 30.98
            Self::Picasso => 0x041e_5c00,                      // 4.30.92
            Self::Matisse => 0x002e_4900,                      // 46.73
            Self::Renoir => 0x0037_5f00,                       // 55.95
            Self::Vermeer | Self::Vermeer5950X => 0x0038_4c00, // 56.76
            Self::Cezanne => 0x0040_4a00,                      // 64.74
        }
    }

    /// Base clock, which is P-state 0 and the TSC rate.
    pub const fn base_mhz(self) -> u32 {
        match self {
            Self::Vermeer5950X => 3400,
            _ => 3600,
        }
    }

    /// `(TDP in watts, maximum temperature in degrees C)`.
    const fn power_limits(self) -> (u32, u32) {
        match self {
            Self::Vermeer5950X => (105, 90),
            _ => (65, 95),
        }
    }

    const fn is_vermeer(self) -> bool {
        matches!(self, Self::Vermeer | Self::Vermeer5950X)
    }

    pub const fn df_gen(self) -> Am4DfGen {
        match self {
            Self::Summit | Self::Pinnacle => Am4DfGen::Df2Zp,
            Self::Raven | Self::Picasso => Am4DfGen::Df2Rv,
            Self::Matisse | Self::Vermeer | Self::Vermeer5950X => Am4DfGen::Df3Ssp,
            Self::Renoir | Self::Cezanne => Am4DfGen::Df3Rn,
        }
    }

    /// PCI device IDs: `(root_complex, iommu, dummy_host, gpp_bridge, int_bridge, df_f0)`.
    pub const fn pci_ids(self) -> (u16, u16, u16, u16, u16, u16) {
        match self {
            Self::Summit | Self::Pinnacle => (0x1450, 0x1451, 0x1452, 0x1453, 0x1454, 0x1460),
            Self::Raven | Self::Picasso => (0x15d0, 0x15d1, 0x15d2, 0x15d3, 0x15db, 0x15e8),
            Self::Matisse | Self::Vermeer | Self::Vermeer5950X => {
                (0x1480, 0x1481, 0x1482, 0x1483, 0x1484, 0x1440)
            }
            Self::Renoir | Self::Cezanne => (0x1630, 0x1631, 0x1632, 0x1634, 0x1635, 0x1448),
        }
    }

    /// The IOMMU's configuration space in SMN: the client I/O die has NBIO
    /// quadrant 3 of the server one.
    const fn iommu_smn_base(self) -> u32 {
        match self {
            Self::Matisse | Self::Vermeer | Self::Vermeer5950X => {
                IOMMU_CAP_SMN_BASE + 3 * IOMMU_SMN_STRIDE
            }
            _ => IOMMU_CAP_SMN_BASE,
        }
    }

    /// BDF of the B450 Pro4 `sb_link` root port leading to Promontory B450.
    pub const fn sblink_bridge(self) -> Bdf {
        match self {
            Self::Summit | Self::Pinnacle | Self::Raven | Self::Picasso => Bdf::new(0, 1, 2),
            Self::Matisse | Self::Vermeer | Self::Vermeer5950X => Bdf::new(0, 1, 3),
            Self::Renoir | Self::Cezanne => Bdf::new(0, 2, 1),
        }
    }

    /// BDF of the B450 Pro4 M.2 NVMe root port.
    pub const fn nvme_bridge(self) -> Bdf {
        match self {
            Self::Summit | Self::Pinnacle | Self::Matisse | Self::Vermeer | Self::Vermeer5950X => {
                Bdf::new(0, 1, 1)
            }
            Self::Raven | Self::Picasso => Bdf::new(0, 1, 6),
            Self::Renoir | Self::Cezanne => Bdf::new(0, 2, 2),
        }
    }

    /// BDF of the root port the graphics lanes (x16 slot) belong to.
    pub const fn graphics_bridge(self) -> Bdf {
        match self {
            Self::Summit | Self::Pinnacle | Self::Matisse | Self::Vermeer | Self::Vermeer5950X => {
                Bdf::new(0, 3, 1)
            }
            Self::Raven | Self::Picasso | Self::Renoir | Self::Cezanne => Bdf::new(0, 1, 1),
        }
    }

    /// Whether this CPU is an APU with integrated Radeon graphics behind `00:08.1`.
    pub const fn is_apu(self) -> bool {
        matches!(
            self,
            Self::Raven | Self::Picasso | Self::Renoir | Self::Cezanne
        )
    }

    /// PCI `(vendor, device, class)` for Internal Bus A function 0 (`bus_a:00.0`) behind `00:08.1`.
    pub const fn bus_a_fn0_id(self) -> (u16, u16, u32) {
        match self {
            Self::Raven => (0x1002, 0x15dd, 0x03_00_00),
            Self::Picasso => (0x1002, 0x15d8, 0x03_00_00),
            Self::Renoir => (0x1002, 0x1636, 0x03_00_00),
            Self::Cezanne => (0x1002, 0x1638, 0x03_00_00),
            Self::Summit | Self::Pinnacle => (AMD_VENDOR, 0x145a, 0x13_00_00),
            Self::Matisse | Self::Vermeer | Self::Vermeer5950X => (AMD_VENDOR, 0x148a, 0x13_00_00),
        }
    }

    /// PCI device ID for the CPU's internal xHCI controller (`bus_a:00.3`) behind `00:08.1`.
    pub const fn xhci_device_id(self) -> u16 {
        match self {
            Self::Summit | Self::Pinnacle => 0x145c,
            Self::Raven | Self::Picasso => 0x15e0,
            Self::Matisse | Self::Vermeer | Self::Vermeer5950X => 0x149c,
            Self::Renoir | Self::Cezanne => 0x1639,
        }
    }
}

fn cpuid_am4(cpu: Am4Cpu, leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4] {
    let sig = cpu.signature();
    let per_socket = topology.cores_per_socket();
    let pkg_shift = topology.package_shift();
    let apic_id = topology.apic_id;
    let is_zen3 = cpu.is_vermeer() || cpu == Am4Cpu::Cezanne;
    let threads = u32::from(topology.threads_per_core.max(1));

    match leaf {
        0x0 => [0x0000_0010, 0x6874_7541, 0x444d_4163, 0x6974_6e65],
        0x1 => [
            sig,
            (apic_id << 24) | ((per_socket & 0xff) << 16) | 0x0000_0800,
            // Clear AVX/FMA/F16C, which the interpreter does not implement;
            // keep x2APIC clear on AM4 xAPIC mode.
            0x46d8_220b,
            0x178b_fbff,
        ],
        0x5 => [0x0000_0040, 0x0000_0040, 0x0000_0003, 0x0000_0011],
        0x6 => [0x0000_0004, 0, 0, 0],
        0x7 if subleaf == 0 => [0, 0x2094_0189, if is_zen3 { 0x0040_0004 } else { 0 }, 0],
        0xb => match subleaf {
            0 => [threads.trailing_zeros(), threads, 0x0100, apic_id],
            1 => [pkg_shift, per_socket, 0x0201, apic_id],
            _ => [0, 0, subleaf & 0xff, apic_id],
        },
        0xd => match subleaf {
            // Only x87 + SSE (0x3, 576 bytes) since AVX is not advertised in leaf 1 ECX.
            0 => [0x0000_0003, 0x0000_0240, 0x0000_0240, 0],
            1 => [0x0000_0001, 0x0000_0240, 0, 0],
            _ => [0; 4],
        },
        0x8000_0000 => [0x8000_0021, 0x6874_7541, 0x444d_4163, 0x6974_6e65],
        // EBX[31:28] = 2 (Socket AM4)! SVM and SKINIT (ECX bits 2, 12) clear.
        0x8000_0001 => [sig, 0x2000_0000, 0x35c2_23fb, 0x2fd3_fbff],
        0x8000_0002 => cpu.brand().leaves()[0],
        0x8000_0003 => cpu.brand().leaves()[1],
        0x8000_0004 => cpu.brand().leaves()[2],
        0x8000_0005 => [0xff40_ff40, 0xff40_ff40, 0x2008_0140, 0x2008_0140],
        // L3 associativity 9 refers to leaf 0x8000_001d; the size covers all CCDs.
        0x8000_0006 if cpu.is_vermeer() => [
            0x4800_2200,
            0x6800_4200,
            0x0200_6140,
            (u32::from(topology.dies_per_socket) << 24) | 0x9140,
        ],
        0x8000_0006 => [0x6000_6400, 0x6400_6400, 0x0200_6140, 0x0100_8140],
        0x8000_0007 => [0, 0, 0, 0x0000_6599],
        0x8000_0008 => {
            let nc = per_socket.saturating_sub(1) & 0xff;
            let apic_id_size = if per_socket <= 1 {
                0
            } else {
                pkg_shift.min(0xf)
            };
            [
                0x0000_3030,
                0x1000_0000,
                0x0000_4000 | (apic_id_size << 12) | nc,
                0,
            ]
        }
        0x8000_000a => [0x0000_0001, 0x0000_8000, 0, 0x1ebf_9cff],
        0x8000_001b => [0x0000_0bff, 0, 0, 0],
        // Caches of a retail 5950X (InstLatx64 CPUID dump). EAX[25:14] counts the
        // threads sharing the cache, minus one: a core's, or the whole CCD's.
        0x8000_001d if cpu.is_vermeer() => {
            let core = (threads - 1) << 14;
            let ccd = (per_socket / u32::from(topology.dies_per_socket.max(1)) - 1) << 14;
            match subleaf {
                0 => [core | 0x121, 0x01c0_003f, 0x3f, 0],
                1 => [core | 0x122, 0x01c0_003f, 0x3f, 0],
                2 => [core | 0x143, 0x01c0_003f, 0x3ff, 2],
                3 => [ccd | 0x163, 0x03c0_003f, 0x7fff, 1],
                _ => [0; 4],
            }
        }
        0x8000_001e => [
            apic_id,
            ((threads - 1) << 8) | ((topology.local_apic_id() / threads) & 0xff),
            0,
            0,
        ],
        0x8000_001f => [0, 0, 0, 0],
        _ => [0; 4],
    }
}

fn am4_msrs(cpu: Am4Cpu, memory: Am4Memory) -> Vec<MsrSpec> {
    let mut msrs = vec![
        MsrSpec::rw(0x1b, 0x0000_0000_fee0_0900), // IA32_APIC_BASE (BSP + EN)
        MsrSpec::ro(0xfe, 0x0000_0000_0000_0508), // IA32_MTRRCAP
        MsrSpec::ro(0x179, 0x0000_0000_0000_0117), // MCG_CAP
        MsrSpec::rw(0x17a, 0),                    // MCG_STATUS
        MsrSpec::rw(0x17b, 0),                    // MCG_CTL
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
        MsrSpec::rw(0xc000_0104, 0x0000_0001_0000_0000), // TSC_RATIO
        // SYS_CFG. TOP_MEM2 counts with MtrrTom2En (bit 21), which the boot loader
        // sets: the MSI BIOS only looks at it (`CpuPei`, `AmdCcxVhPei`).
        MsrSpec::rw(
            0xc001_0010,
            0x001c_0000 | u64::from(memory.tom2().is_some()) << 21,
        ),
        MsrSpec::rw(0xc001_0015, 0x0000_0000_0100_0000), // HWCR (TscFreqSel)
        MsrSpec::rw(0xc001_001a, memory.tom()),          // TOP_MEM
        MsrSpec::rw(0xc001_001d, memory.tom2().unwrap_or(0)), // TOP_MEM2
        MsrSpec::rw(0xc001_0020, 0),                     // PATCH_LOADER
        MsrSpec::rw(0xc001_0030, 0),                     // CPU_NAME_STRING0..5
        MsrSpec::rw(0xc001_0031, 0),
        MsrSpec::rw(0xc001_0032, 0),
        MsrSpec::rw(0xc001_0033, 0),
        MsrSpec::rw(0xc001_0034, 0),
        MsrSpec::rw(0xc001_0035, 0),
        MsrSpec::rw(MSR_MMIO_CONF_BASE, MMCONF_MSR_RESET),
        MsrSpec::rw(0xc001_0061, 0x0000_0000_0000_0070), // PSTATE_CUR_LIM
        MsrSpec::rw(0xc001_0062, 0),                     // PSTATE_CTL
        MsrSpec::ro(0xc001_0063, 0),                     // PSTATE_STAT
        // PSTATE_0: CpuFid in steps of 25 MHz, CpuDfsId 8 (divide by 1)
        MsrSpec::rw(
            0xc001_0064,
            0x8000_0138_0000_0800 | u64::from(cpu.base_mhz() / 25),
        ),
        MsrSpec::rw(0xc001_0065, 0x8000_0138_0000_0864), // PSTATE_1
        MsrSpec::rw(0xc001_0066, 0x8000_0138_0000_0850), // PSTATE_2
        MsrSpec::rw(0xc001_0073, 0),                     // CSTATE_BASE_ADDR
        MsrSpec::rw(0xc001_0074, 0),                     // CPU_WDT_CFG
        MsrSpec::rw(0xc001_0111, 0x0000_0000_0003_0000), // SMM_BASE
        MsrSpec::rw(0xc001_0112, 0),                     // SMM_TSEG_BASE
        MsrSpec::rw(0xc001_0113, 0),                     // SMM_TSEG_MASK
        MsrSpec::rw(0xc001_0114, 0),                     // VM_CR
        MsrSpec::rw(0xc001_0115, 0),                     // IGNNE
        MsrSpec::rw(0xc001_0116, 0),                     // SMM_CTL
        MsrSpec::rw(0xc001_0117, 0),                     // VM_HSAVE_PA
        MsrSpec::rw(0xc001_0140, 0),                     // OS_VW_ID_LENGTH
        MsrSpec::rw(0xc001_0290, 0),                     // CSTATE_CFG
        MsrSpec::rw(0xc001_0292, 0),                     // PWR_MGMT_MISC
        MsrSpec::rw(0xc001_0293, 0),                     // HW_PSTATE_CTL
        MsrSpec::rw(0xc001_0296, 0),                     // CSTATE_POLICY
        MsrSpec::rw(0xc001_0299, 0),                     // RAPL_PWR_UNIT
        MsrSpec::rw(0xc001_029a, 0),                     // CORE_ENERGY_STAT
        MsrSpec::rw(0xc001_029b, 0),                     // PKG_ENERGY_STAT
        MsrSpec::rw(0xc001_02b0, 0),                     // CPPC_CAP1
        MsrSpec::rw(0xc001_02b1, 0),                     // CPPC_ENABLE
        MsrSpec::rw(0xc001_02b2, 0),                     // CPPC_CAP2
        MsrSpec::rw(0xc001_02b3, 0),                     // CPPC_REQ
        MsrSpec::rw(0xc001_02b4, 0),                     // CPPC_STATUS
        MsrSpec::rw(0xc001_1002, 0),
        MsrSpec::rw(0xc001_1003, 0),
        MsrSpec::rw(0xc001_1004, 0),
        MsrSpec::rw(0xc001_1005, 0),
        MsrSpec::rw(0xc001_1020, 0), // LS_CFG
        MsrSpec::rw(0xc001_1021, 0), // IC_CFG
        MsrSpec::rw(0xc001_1022, 0), // DC_CFG
        MsrSpec::rw(0xc001_1023, 0), // TW_CFG
        MsrSpec::rw(0xc001_1028, 0), // FP_CFG
        MsrSpec::rw(0xc001_1029, 0), // DE_CFG
        MsrSpec::rw(0xc001_102a, 0), // BU_CFG2
        MsrSpec::rw(0xc001_102b, 0), // L2_CFG
        MsrSpec::rw(0xc001_102c, 0), // EX_CFG
        MsrSpec::rw(0xc001_102d, 0), // LS_CFG2
        MsrSpec::rw(0xc001_102e, 0), // DE_CFG2
        MsrSpec::rw(0xc001_10a2, 0), // PSP_ADDR
        MsrSpec::rw(0xc001_10dc, 0), // BP_CFG / Zen2/3 CCX table MSR
        MsrSpec::rw(0xc001_10dd, 0),
        MsrSpec::rw(0xc001_10de, 0),
        MsrSpec::rw(0xc001_10df, 0),
        MsrSpec::rw(0xc001_10e0, 0),
        MsrSpec::rw(0xc001_10e1, 0),
        MsrSpec::rw(0xc001_10e2, 0),
        MsrSpec::rw(0xc001_10e3, 0),
        MsrSpec::rw(0xc001_10e4, 0),
        MsrSpec::rw(0xc001_10e5, 0),
        MsrSpec::rw(0xc001_10e6, 0),
        // IBS
        MsrSpec::rw(0xc001_1030, 0),
        MsrSpec::rw(0xc001_1031, 0),
        MsrSpec::rw(0xc001_1032, 0),
        MsrSpec::rw(0xc001_1033, 0),
        MsrSpec::rw(0xc001_1034, 0),
        MsrSpec::rw(0xc001_1035, 0),
        MsrSpec::rw(0xc001_1036, 0),
        MsrSpec::rw(0xc001_1037, 0),
        MsrSpec::rw(0xc001_1038, 0),
        MsrSpec::rw(0xc001_1039, 0),
        MsrSpec::ro(0xc001_103a, 0x100),
        MsrSpec::rw(0xc001_103b, 0),
        MsrSpec::rw(0xc001_103c, 0),
        MsrSpec::ro(0x8b, cpu.microcode_patch()),
    ];
    // Fixed-range MTRRs + 8 variable MTRR pairs.
    msrs.push(MsrSpec::rw(0x250, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.push(MsrSpec::rw(0x258, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.push(MsrSpec::rw(0x259, 0x1e1e_1e1e_1e1e_1e1e));
    msrs.extend((0x268..=0x26f).map(|index| MsrSpec::rw(index, 0x1e1e_1e1e_1e1e_1e1e)));
    msrs.extend((0x200..0x210).map(|index| MsrSpec::rw(index, 0)));
    msrs
}

/// Builds the [`CpuModel`] of an AM4 processor.
pub fn am4_cpu(topology: Am4Topology, memory: Am4Memory) -> CpuModel {
    let cpu = topology.cpu();
    let cpuid: fn(u32, u32, CpuTopology) -> [u32; 4] = match cpu {
        Am4Cpu::Summit => |l, s, t| cpuid_am4(Am4Cpu::Summit, l, s, t),
        Am4Cpu::Pinnacle => |l, s, t| cpuid_am4(Am4Cpu::Pinnacle, l, s, t),
        Am4Cpu::Raven => |l, s, t| cpuid_am4(Am4Cpu::Raven, l, s, t),
        Am4Cpu::Picasso => |l, s, t| cpuid_am4(Am4Cpu::Picasso, l, s, t),
        Am4Cpu::Matisse => |l, s, t| cpuid_am4(Am4Cpu::Matisse, l, s, t),
        Am4Cpu::Renoir => |l, s, t| cpuid_am4(Am4Cpu::Renoir, l, s, t),
        Am4Cpu::Vermeer => |l, s, t| cpuid_am4(Am4Cpu::Vermeer, l, s, t),
        Am4Cpu::Vermeer5950X => |l, s, t| cpuid_am4(Am4Cpu::Vermeer5950X, l, s, t),
        Am4Cpu::Cezanne => |l, s, t| cpuid_am4(Am4Cpu::Cezanne, l, s, t),
    };
    CpuModel {
        vendor: CpuVendor::Amd,
        signature: cpu.signature(),
        cpuid,
        msrs: am4_msrs(cpu, memory),
        cores: topology.logical_processors(),
        topology: topology.cpu_topologies(),
        tsc_mhz: u64::from(cpu.base_mhz()),
        smm_format: femu_pc::SmmFormat::Amd64,
    }
}

/// What the SMU does with a buffer in DRAM.
#[derive(Clone, Copy, PartialEq, Eq)]
enum TableUse {
    /// Read a table of the SMU's own, or a DXIO heap of no consequence here.
    Read,
    /// Read the DXIO engine list.
    LoadEngines,
    /// Write the DXIO engine list back.
    ReturnEngines,
}

/// A buffer in DRAM the firmware handed the SMU.
struct SmuTable {
    usage: TableUse,
    name: &'static str,
    addr: u64,
    len: usize,
}

impl SmuTable {
    fn describe(&self, ram: &[u8]) -> String {
        let start = usize::try_from(self.addr).unwrap_or(usize::MAX);
        let bytes = ram.get(start..start.saturating_add(self.len));
        let hex = bytes.map_or_else(
            || "outside RAM".into(),
            |bytes| {
                bytes
                    .iter()
                    .map(|byte| format!("{byte:02x}"))
                    .collect::<String>()
            },
        );
        format!("{} {:#x}+{:#x}: {hex}", self.name, self.addr, self.len)
    }
}

/// AM4 SMN fabric: SMU V9/V10/V11/V12 mailbox, DXIO RPC, PSP C2P mailbox,
/// NBIO BARs, IOAPIC IRQ routing, and thread-enable AP release.
pub struct Am4Smn {
    cpu: Am4Cpu,
    topology: Am4Topology,
    regs: BTreeMap<u32, u32>,
    smu_resp: u32,
    smu_args: [u32; 6],
    dxio: Dxio,
    c2p_cmd: u32,
    c2p_buf_lo: u32,
    c2p_buf_hi: u32,
    pending_psp_cmd: Option<(u8, u64)>,
    /// Buffers the last SMU message named, for the event log.
    pending_tables: Vec<SmuTable>,
    /// Where `SetBiosDramAddr` (V11 message 05h) put the next table.
    bios_dram: u64,
    ftpm_cmd: u32,
    /// The PSP's firmware TPM, if it has one.
    ftpm: Option<PspFtpm>,
    psp_bar_lo: u32,
    psp_bar_hi: u32,
    ioapic_bar_lo: u32,
    pending_nbio_ioapic_id: Option<u32>,
    /// Threads released from reset, per CCD.
    thread_enable: [u32; MAX_CCDS],
    pending_aps: Vec<usize>,
    pending_events: Vec<String>,
    assumptions: crate::Assumptions,
}

impl Am4Smn {
    fn new(topology: Am4Topology) -> Self {
        let cpu = topology.cpu();
        let mut regs = BTreeMap::new();
        // SMU::FUSED_CPUID (0x0005_a86c)
        regs.insert(0x0005_a86c, cpu.signature());
        // Core fuses: bits 7:0 = cores fused off, bit 8 = SMT capable (ZP 0x0005_d25c,
        // RV/PCO 0x0005_d254). AGESA resets to turn SMT on when the APOB core map has
        // two threads per core and this bit is clear.
        let smt = u32::from(topology.threads_per_core() > 1);
        let physical = topology.physical_ccds().next().unwrap_or(0);
        let disabled = 0xff & !topology.core_mask(physical);
        regs.insert(0x0005_d25c, disabled | (smt << 8));
        regs.insert(0x0005_d254, (disabled & 0xf) | (smt << 8));
        // SSP/VMR CCD present (bits 29:22 of 0x5d218 / 0x5d228).
        let present: u32 = topology.physical_ccds().map(|ccd| 1 << ccd).sum();
        let ccds_present = present << 22;
        regs.insert(0x0005_d218, ccds_present | 1);
        regs.insert(0x0005_d21c, 0);
        regs.insert(0x0005_d228, ccds_present);
        regs.insert(0x0005_d22c, 0);
        // Renoir (0x5d3e8) and Cezanne (0x5d448) core fuses: bit 10 = SMT capable, bits[18:11] = CoreDis.
        regs.insert(0x0005_d3e8, (disabled << 11) | (smt << 10));
        regs.insert(0x0005_d448, (disabled << 11) | (smt << 10));
        // AGESA derives the APIC ID field widths from these highest indices, which
        // it reads from the first core that works.
        let highest = InitPkg7::CORES.val(topology.last_core() as u32)
            + InitPkg7::CCDS.val(topology.ccds() as u32 - 1);
        for ccd in 0..MAX_CCDS {
            for core in (0..8).filter(|core| topology.core_mask(ccd) & 1 << core != 0) {
                regs.insert(
                    INITPKG7 + ccd as u32 * CCD_CORES_STRIDE + core * CORE_STRIDE,
                    highest.value,
                );
            }
        }
        // SMU_THREAD_CONFIG: bits 3:0 = cores per CCX - 1, 7:4 = CCXs - 1, 8 = NOT_SMT
        // (`SmuV9GetCoreTopologyOnDie`).
        let thread_cfg = |ccd| {
            let complexes: Vec<_> = topology.complexes(ccd).collect();
            let cores = complexes.first().map_or(1, |(_, cores)| cores.len()) as u32;
            (cores - 1) | (complexes.len().max(1) as u32 - 1) << 4 | (smt ^ 1) << 8
        };
        regs.insert(SMU_THREAD_CONFIG_LEGACY, thread_cfg(physical));
        for ccd in 0..MAX_CCDS {
            let block = ccd as u32 * CCD_SMN_STRIDE;
            let present = topology.core_mask(ccd) != 0;
            // Per-CCD core fuses (Matisse 1a38, Vermeer 1d98).
            let fuse = 0xff & !topology.core_mask(ccd) | if present { smt << 8 } else { 0 };
            regs.insert(0x3008_1a38 + block, fuse);
            regs.insert(0x3008_1d98 + block, fuse);
            if present {
                regs.insert(SMU_THREAD_CONFIG_SSP + block, thread_cfg(ccd));
            }
        }
        // NBIO IOMMU capability header (D0F2x40 SMN alias)
        regs.insert(topology.cpu().iommu_smn_base() + 0x40, 0x080b_000f);
        regs.insert(NBIO_IOAPIC_ID_REG, 24);
        // Hardware reset defaults for IOHC_DEV_REMAP (0x13b1_00b8 + idx*4) and
        // NBIO_BR_INT_ROUTING (0x1430_0040 + idx*4) matching AMD NBIO PPR bridge indices
        // so firmware writes to 0x1430_0040 + idx*4 match the intended root port.
        let bridge_remaps: &[(u32, u8, u32)] = &[
            (0, (1 << 3) | 1, 0x0000_0000), // 00:01.1 (GPP0 / NVMe) -> group 0 (GSI 24..27)
            (1, (1 << 3) | 2, 0x0000_0000), // 00:01.2 (GPP1 / ZP-RV sblink) -> group 0
            (2, (1 << 3) | 3, 0x0000_0000), // 00:01.3 (GPP2 / SSP sblink) -> group 0
            (3, (1 << 3) | 4, 0x0000_0001), // 00:01.4 -> group 1
            (4, (1 << 3) | 5, 0x0000_0001), // 00:01.5 -> group 1
            (5, (1 << 3) | 6, 0x0000_0001), // 00:01.6 (RV NVMe) -> group 1
            (6, (1 << 3) | 7, 0x0000_0001), // 00:01.7 -> group 1
            (7, (2 << 3) | 1, 0x0000_0000), // 00:02.1 (RN sblink) -> group 0
            (8, (2 << 3) | 2, 0x0000_0001), // 00:02.2 (RN NVMe) -> group 1
            (9, (3 << 3) | 1, 0x0000_0002), // 00:03.1 (x16 PEG) -> group 2
            (16, (8 << 3) | 1, 0x0000_0023), // 00:08.1 (Internal Bus A) -> group 3, swizzle 2
        ];
        for &(idx, devfn, default_routing) in bridge_remaps {
            regs.insert(IOHC_DEV_REMAP_BASE + idx * 4, u32::from(devfn));
            regs.insert(NBIO_BR_INT_ROUTING_BASE + idx * 4, default_routing);
        }
        // LC_STATE0 = 0x10 (L0 active) for early-trained sb_link polling
        for port in 0..8u32 {
            regs.insert(0x1114_0294 + (port << 12), 0x10);
            regs.insert(0x1124_0294 + (port << 12), 0x10);
        }
        Self {
            cpu,
            topology,
            regs,
            smu_resp: SMU_RESP_OK,
            smu_args: [0; 6],
            dxio: Dxio::default(),
            c2p_cmd: MP0_C2P_READY,
            c2p_buf_lo: 0,
            c2p_buf_hi: 0,
            pending_psp_cmd: None,
            pending_tables: Vec::new(),
            bios_dram: 0,
            ftpm_cmd: 0,
            ftpm: None,
            psp_bar_lo: 0,
            psp_bar_hi: 0,
            ioapic_bar_lo: 0xfec0_1001,
            pending_nbio_ioapic_id: Some(24),
            // The PSP released the boot thread.
            thread_enable: std::array::from_fn(|ccd| u32::from(ccd == physical)),
            pending_aps: Vec::new(),
            pending_events: Vec::new(),
            assumptions: crate::Assumptions::default(),
        }
    }

    fn psp_bar_base(&self) -> Option<u64> {
        (self.psp_bar_lo & 1 != 0)
            .then(|| u64::from(self.psp_bar_lo & !0x000f_ffff) | (u64::from(self.psp_bar_hi) << 32))
    }

    fn ioapic_bar_base(&self) -> Option<u64> {
        (self.ioapic_bar_lo & 1 != 0).then(|| u64::from(self.ioapic_bar_lo & !0xff))
    }

    fn smu_addrs(&self) -> (u32, u32, u32) {
        match self.cpu.smu_gen() {
            Am4SmuGen::V9 => (0x03b1_0528, 0x03b1_0564, 0x03b1_0598),
            Am4SmuGen::V10 | Am4SmuGen::V12 => (0x03b1_0528, 0x03b1_0564, 0x03b1_0998),
            Am4SmuGen::V11 => (0x03b1_0530, 0x03b1_057c, 0x03b1_09c4),
        }
    }

    /// The CCD whose thread-enable register `addr` is. The single-die families
    /// use the legacy address.
    fn thread_enable_ccd(addr: u32) -> Option<usize> {
        if addr == SMU_THREAD_ENABLE_LEGACY {
            return Some(0);
        }
        (0..MAX_CCDS).find(|&ccd| addr == SMU_THREAD_ENABLE_SSP + ccd as u32 * CCD_SMN_STRIDE)
    }

    /// Whether a write asks for fewer cores (down-core mask) or threads (bit 9 of
    /// the thread configuration).
    fn is_downcore_request(addr: u32, val: u32) -> bool {
        const DISABLE_SMT: u32 = 1 << 9;
        let is = |legacy, per_ccd| {
            addr == legacy || (0..MAX_CCDS as u32).any(|ccd| addr == per_ccd + ccd * CCD_SMN_STRIDE)
        };
        is(SMU_DOWNCORE_LEGACY, SMU_DOWNCORE_SSP) && val != 0
            || is(SMU_THREAD_CONFIG_LEGACY, SMU_THREAD_CONFIG_SSP) && val & DISABLE_SMT != 0
    }

    fn read(&self, addr: u32) -> u32 {
        let addr = addr & !3;
        if let Some(ccd) = Self::thread_enable_ccd(addr) {
            return self.thread_enable[ccd];
        }
        let (msg_reg, resp_reg, arg_base) = self.smu_addrs();
        if addr == resp_reg {
            return self.smu_resp;
        }
        if addr == msg_reg {
            return 0;
        }
        if addr >= arg_base && addr < arg_base + 24 {
            return self.smu_args[((addr - arg_base) / 4) as usize];
        }
        if let Some(ftpm) = &self.ftpm
            && psp_ftpm::CONTROL.contains(&addr)
        {
            return ftpm.read(addr);
        }
        match addr {
            MP0_C2P_CMD => self.c2p_cmd,
            MP0_C2P_BUF_LO => self.c2p_buf_lo,
            MP0_C2P_BUF_HI => self.c2p_buf_hi,
            MP0_FTPM_CMD => self.ftpm_cmd,
            NBIO_IOHC0_PSP_BAR_LO | NBIO_IOHC3_PSP_BAR_LO => self.psp_bar_lo,
            NBIO_IOHC0_PSP_BAR_HI | NBIO_IOHC3_PSP_BAR_HI => self.psp_bar_hi,
            NBIO_IOHC0_IOAPIC_BAR_LO | NBIO_IOHC3_IOAPIC_BAR_LO => self.ioapic_bar_lo,
            _ => self.regs.get(&addr).copied().unwrap_or(0),
        }
    }

    fn write(&mut self, addr: u32, val: u32, ram: Option<&mut Ram>) {
        let addr = addr & !3;
        if let Some(ccd) = Self::thread_enable_ccd(addr) {
            let newly_set = val & !std::mem::replace(&mut self.thread_enable[ccd], val);
            for (cpu, thread) in self.topology.threads().into_iter().enumerate().skip(1) {
                if thread.physical_ccd == ccd
                    && newly_set & thread.launch_bit(self.topology) != 0
                    && !self.pending_aps.contains(&cpu)
                {
                    self.pending_aps.push(cpu);
                }
            }
            return;
        }
        let (msg_reg, resp_reg, arg_base) = self.smu_addrs();
        if addr == resp_reg {
            self.smu_resp = val;
            return;
        }
        if addr >= arg_base && addr < arg_base + 24 {
            self.smu_args[((addr - arg_base) / 4) as usize] = val;
            return;
        }
        if addr == msg_reg {
            self.handle_smu_msg(val);
            return;
        }
        if let Some(ftpm) = &mut self.ftpm
            && psp_ftpm::CONTROL.contains(&addr)
        {
            ftpm.write(addr, val);
            return;
        }
        match addr {
            MP0_C2P_BUF_LO => self.c2p_buf_lo = val,
            MP0_C2P_BUF_HI => self.c2p_buf_hi = val,
            MP0_FTPM_CMD => {
                // PSP completes fTPM mailbox command and clears MP0_C2PMSG_7 (0x0381_051c) to 0.
                self.ftpm_cmd = 0;
                self.pending_events.push(format!("PSP fTPM cmd={val:#x}"));
            }
            MP0_C2P_CMD => self.handle_psp_cmd(val, ram),
            NBIO_IOHC0_PSP_BAR_LO | NBIO_IOHC3_PSP_BAR_LO => {
                self.psp_bar_lo = val & (!0x000f_ffff | 1);
            }
            NBIO_IOHC0_PSP_BAR_HI | NBIO_IOHC3_PSP_BAR_HI => {
                self.psp_bar_hi = val;
            }
            NBIO_IOHC0_IOAPIC_BAR_LO | NBIO_IOHC3_IOAPIC_BAR_LO => {
                self.ioapic_bar_lo = val & (!0xff | 1);
            }
            NBIO_IOAPIC_ID_REG => {
                self.regs.insert(addr, val);
                self.pending_nbio_ioapic_id = Some(val);
            }
            // Requests to turn cores or SMT off. The topology is fixed for the run.
            a if Self::is_downcore_request(a, val) => {
                self.assumptions.record("AM4_DOWNCORE", a);
                self.regs.insert(a, val);
            }
            // SGPIO initiator bit 8 clears automatically once transmitted.
            0x0310_1020 | 0x0320_1020 | 0x0330_1020 | 0x0340_1020 => {
                self.regs.insert(addr, val & !(1 << 8));
            }
            // IOHC SMI status registers across the 4 NBIO quadrants (W1C).
            0x13b1_0120 | 0x13c1_0120 | 0x13d1_0120 | 0x13e1_0120 | 0x13b2_0020 | 0x13c2_0020
            | 0x13d2_0020 | 0x13e2_0020 => {
                let cur = self.regs.get(&addr).copied().unwrap_or(0);
                self.regs.insert(addr, cur & !val);
            }
            // IOHC NBIO command/status handshake: AmdNbioPcieSspDxe writes command
            // and polls bit 31 (ready/done).
            0x13b2_0004 | 0x13c2_0004 | 0x13d2_0004 | 0x13e2_0004 => {
                self.regs.insert(addr, (val & !(1 << 30)) | (1 << 31));
            }
            _ => {
                self.regs.insert(addr, val);
            }
        }
    }

    fn handle_dxio(&mut self) {
        let args = self.smu_args;
        let request = args[0];
        // LOAD_DATA and GET_ENGINE_CFG name a buffer in dwords.
        // LOAD_DATA has a flag for no data.
        if let (0x14 | 0x23, [_, hi, lo, dwords, flags, _]) = (request, args)
            && dwords != 0
            && (request == 0x14 || flags & 1 == 0)
        {
            let (name, usage) = match request {
                0x14 => ("DXIO readback", TableUse::ReturnEngines),
                _ if args[5] == dxio::HEAP_ENGINES => ("DXIO data", TableUse::LoadEngines),
                _ => ("DXIO data", TableUse::Read),
            };
            self.pending_tables.push(SmuTable {
                name,
                usage,
                addr: u64::from(hi) << 32 | u64::from(lo),
                len: (dwords as usize).min(0x4000) * 4,
            });
        }
        let (reply, detail) = self.dxio.request(args);
        self.smu_args = reply;
        self.pending_events.push(format!(
            "DXIO req={request:#04x} args={:x?}{detail}",
            &args[1..]
        ));
    }

    fn handle_smu_msg(&mut self, msg: u32) {
        let smu_gen = self.cpu.smu_gen();
        let arg0 = self.smu_args[0];
        match (smu_gen, msg) {
            (_, 0x01) => {
                // TestMessage: echoes arg0 + 1 (or arg0)
                self.smu_args[0] = arg0.wrapping_add(1);
            }
            (_, 0x02) => {
                // GetSmuVersion
                self.smu_args[0] = self.cpu.smu_version();
            }
            // Interface version check
            (Am4SmuGen::V9, 0x03) => {
                // Echoes arg0 (7)
                self.smu_args[0] = arg0;
            }
            (Am4SmuGen::V10 | Am4SmuGen::V12, 0x03) => {
                // BiosIfVersion 0x13
                self.smu_args[0] = 0x13;
            }
            // GetBrandString
            (Am4SmuGen::V9, 0x28)
            | (Am4SmuGen::V10 | Am4SmuGen::V12, 0x04)
            | (Am4SmuGen::V11, 0x0d) => {
                self.smu_args[0] = self.cpu.brand().word(arg0.min(11)).unwrap_or(0);
            }
            // DXIO service request
            (Am4SmuGen::V9, 0x0f)
            | (Am4SmuGen::V10 | Am4SmuGen::V12, 0x09)
            | (Am4SmuGen::V11, 0x08) => {
                self.handle_dxio();
            }
            // SetBiosDramAddr, then TransferTableDram2Smu with the size
            (Am4SmuGen::V11, 0x05) => {
                self.bios_dram = u64::from(self.smu_args[1]) << 32 | u64::from(arg0);
            }
            (Am4SmuGen::V11, 0x10) => self.pending_tables.push(SmuTable {
                usage: TableUse::Read,
                name: "SMU table",
                addr: self.bios_dram,
                len: (arg0 as usize).min(0x4000),
            }),
            // TransferCpuLaneMap: the speeds, then the widths of the links
            (Am4SmuGen::V11, 0x11) if self.cpu == Am4Cpu::Matisse => {
                self.pending_tables.push(SmuTable {
                    usage: TableUse::Read,
                    name: "SMU lane map",
                    addr: self.bios_dram,
                    len: 0x80,
                });
            }
            // GetSustainedPowerAndThmLimit
            (Am4SmuGen::V9, 0x36) | (Am4SmuGen::V11, 0x23) | (Am4SmuGen::V12, 0x5b) => {
                let (watts, celsius) = self.cpu.power_limits();
                self.smu_args[0] = (watts << 16) | celsius;
            }
            // ReadBistInfo (0 = pass)
            (Am4SmuGen::V11, 0x0f) | (Am4SmuGen::V12, 0x45) => {
                self.smu_args[0] = 0;
            }
            // SmuV11 CPPC nominal / lowest frequency queries (MHz)
            (Am4SmuGen::V11, 0x3f) => {
                self.smu_args[0] = self.cpu.base_mhz();
            }
            (Am4SmuGen::V11, 0x40) => {
                self.smu_args[0] = 2200;
            }
            _ => {}
        }
        // The answer follows the access to the buffers.
        self.smu_resp = if self.pending_tables.is_empty() {
            SMU_RESP_OK
        } else {
            0
        };
        self.pending_events.push(format!(
            "SMU({smu_gen:?}) msg={msg:#04x} arg0={arg0:#x} -> {:#x}",
            self.smu_args[0]
        ));
    }

    fn handle_psp_cmd(&mut self, val: u32, _ram: Option<&mut Ram>) {
        let cmd = ((val >> 16) & 0xff) as u8;
        if cmd == 0 {
            self.pending_psp_cmd = None;
            self.c2p_cmd = MP0_C2P_READY;
            return;
        }
        let buf_addr = u64::from(self.c2p_buf_lo) | (u64::from(self.c2p_buf_hi) << 32);
        self.pending_psp_cmd = Some((cmd, buf_addr));
        // Clear READY until `Am4::process_psp_cmd` writes the response buffer.
        self.c2p_cmd = val & !MP0_C2P_READY;
        self.pending_events
            .push(format!("PSP C2P cmd={cmd:#04x} buf={buf_addr:#x}"));
    }

    pub fn take_nbio_ioapic_id(&mut self) -> Option<u32> {
        self.pending_nbio_ioapic_id.take()
    }

    /// Resolves the NBIO IOAPIC input pin for a root port `devfn` and 0-based
    /// PCI INTx pin (`0 = INTA# .. 3 = INTD#`) using `IOHC_DEV_REMAP` and
    /// `NBIO_BR_INT_ROUTING`.
    pub fn nbio_bridge_irq_pin(&self, devfn: u8, intx_pin: u8) -> Option<u8> {
        for idx in 0..NBIO_MAX_BRIDGES {
            let remap = self
                .regs
                .get(&(IOHC_DEV_REMAP_BASE + idx * 4))
                .copied()
                .unwrap_or(0);
            if (remap & 0xff) as u8 == devfn {
                let routing = self
                    .regs
                    .get(&(NBIO_BR_INT_ROUTING_BASE + idx * 4))
                    .copied()
                    .unwrap_or(0);
                let group = (routing & 0x7) as u8;
                let swizzle = ((routing >> 4) & 0x3) as u8;
                return Some(group * 4 + (swizzle + (intx_pin & 3)) % 4);
            }
        }
        None
    }
}

impl SmnNode for Am4Smn {
    fn read(&mut self, addr: u32) -> u32 {
        Am4Smn::read(self, addr)
    }

    fn write(&mut self, addr: u32, value: u32) {
        Am4Smn::write(self, addr, value, None);
    }

    fn psp_bar(&self) -> Option<(u64, u64)> {
        self.psp_bar_base().map(|base| (base, 0x10_0000))
    }

    fn nbio_ioapic_bar(&self, _rb: u8) -> Option<u64> {
        self.ioapic_bar_base()
    }

    fn nbio_ioapic_id(&self, _rb: u8) -> Option<u32> {
        self.pending_nbio_ioapic_id
    }
}

/// AM4 Data Fabric (`00:18.0..7`) supporting both DF2 (ZP/RV) and DF3 (SSP/RN).
struct Am4Df {
    funcs: [PcieFunction; 8],
    ficaa: u32,
    /// Per-instance overrides for targeted (non-broadcast) FICAA accesses:
    /// `(instance_id, target_fn, target_reg) -> value`.
    instance_regs: BTreeMap<(u8, u8, u16), u32>,
}

impl Am4Df {
    fn new(topology: Am4Topology, memory: Am4Memory) -> Self {
        let cpu = topology.cpu();
        let hole = memory.tom() | 1;
        // DramLimitAddr[31:12] = addr[47:28]
        let limit = (memory.top() - 1) >> 28 << 12;
        let (_, _, _, _, _, df_f0) = cpu.pci_ids();
        let mut funcs = std::array::from_fn(|f| {
            let hdr = if f == 0 { 0x80 } else { 0x00 };
            let mut func = PcieFunction::new(Identity {
                vendor: AMD_VENDOR,
                device: df_f0 + f as u16,
                revision: 0x00,
                class: 0x06_00_00,
                header_type: hdr,
            });
            for i in 0..6 {
                func.header.set_unused_bar(i);
            }
            func
        });

        match cpu.df_gen() {
            Am4DfGen::Df2Zp | Am4DfGen::Df2Rv => {
                // DF2: CfgAddressMap0 at F0x080: RE|WE|DstFabricID=4|BusNumBase=0|BusNumLimit=0x7f
                funcs[0].write(0x080, Width::B4, 0x7f00_0043);
                // DF2: SystemCfg at F1x200 (1 node, 1 socket, 1 die)
                funcs[1].write(0x200, Width::B4, 0x0000_0001);
                // DF2: SystemComponentCnt at F1x204 (bits[7:0]=1 die, bits[23:16]=1 root bridge)
                funcs[1].write(0x204, Width::B4, 0x0001_0001);
                // DF2: SystemFabricIdMask at F1x208
                funcs[1].write(0x208, Width::B4, 0x0000_0000);
                // DF2: DramHoleControl (DramHoleBase, DramHoleValid=1)
                funcs[0].write(0x104, Width::B4, hole);
                // DF2: DramBase0/Limit0
                funcs[0].write(0x110, Width::B4, 0x0000_0003);
                funcs[0].write(0x114, Width::B4, limit);
                // DF2: IO space base/limit (0..0xffff -> IOMS 4)
                funcs[0].write(0x0c0, Width::B4, 0x0000_0003);
                funcs[0].write(0x0c4, Width::B4, 0x0000_f004);
                // DF2: MMIO base/limit (0x8000_0000..0xffff_ffff: addr >> 16)
                funcs[0].write(0x200, Width::B4, 0x0000_8000);
                funcs[0].write(0x204, Width::B4, 0x0000_ffff);
                funcs[0].write(0x208, Width::B4, 0x0000_0043);
            }
            Am4DfGen::Df3Ssp | Am4DfGen::Df3Rn => {
                // DF3: CfgAddressMap0 at F0x0a0: RE|WE|DstFabricID=4|BusNumBase=0|BusNumLimit=0x7f
                funcs[0].write(0x0a0, Width::B4, 0x7f00_0043);
                // DF3: FabricBlockInstanceCount at F0x040 (total instances)
                funcs[0].write(0x040, Width::B4, 0x0000_0020);
                // DF3: SystemCfg at F1x200 (1 node, 1 socket, 1 die, 1 RB)
                funcs[1].write(0x200, Width::B4, 0x0000_0001);
                // DF3: ComponentIdMask at F1x204 (1 root bridge)
                funcs[1].write(0x204, Width::B4, 0x0001_0001);
                // DF3: SystemFabricIdMask0 at F1x208
                funcs[1].write(0x208, Width::B4, 0x0000_0000);
                // DF3: PhysicalCoreEnable0 at F1x300, eight cores per CCD. Zen 3 DXE turns
                // the first set bit into the core whose SMN 0x2000_2fec it reads.
                let cores_enabled = topology
                    .physical_ccds()
                    .fold(0, |bits, ccd| bits | (topology.core_mask(ccd) << (8 * ccd)));
                funcs[1].write(0x300, Width::B4, u64::from(cores_enabled));
                // DF3: F1x330 bits 15:8 are the CCDs `SmuV11` walks to down-core or
                // disable SMT.
                let ccds = topology
                    .physical_ccds()
                    .fold(0, |bits, ccd| bits | 1 << ccd);
                funcs[1].write(0x330, Width::B4, ccds << 8);
                // DF3: DramHoleControl (DramHoleBase, DramHoleValid=1)
                funcs[0].write(0x104, Width::B4, hole);
                // DF3: DramBase0/Limit0
                funcs[0].write(0x110, Width::B4, 0x0000_0003);
                funcs[0].write(0x114, Width::B4, limit);
                // DF3: IO space base/limit
                funcs[0].write(0x0c0, Width::B4, 0x0000_0003);
                funcs[0].write(0x0c4, Width::B4, 0x0000_f004);
                // DF3: MMIO base/limit (0x8000_0000..0xffff_ffff: addr >> 16)
                funcs[0].write(0x200, Width::B4, 0x0000_8000);
                funcs[0].write(0x204, Width::B4, 0x0000_ffff);
                funcs[0].write(0x208, Width::B4, 0x0000_0043);
            }
        }
        Self {
            funcs,
            ficaa: 0,
            instance_regs: BTreeMap::new(),
        }
    }

    fn read(&mut self, func: u8, offset: u64, width: Width) -> u64 {
        if func == 4 && (offset & !3) == 0x05c {
            let shift = (offset & 3) * 8;
            return (u64::from(self.ficaa) >> shift) & width.mask();
        }
        if func == 4 && (offset & !3) == 0x098 {
            // FICAD data: route to target DF function/register encoded in FICAA.
            let targeted = (self.ficaa & 1) != 0;
            let inst_id = ((self.ficaa >> 16) & 0xff) as u8;
            let target_fn = ((self.ficaa >> 11) & 0x7) as u8;
            let target_reg = (self.ficaa & 0x7fc) as u16;
            if targeted
                && let Some(&val) = self.instance_regs.get(&(inst_id, target_fn, target_reg))
            {
                let shift = (offset & 3) * 8;
                return (u64::from(val) >> shift) & width.mask();
            }
            return self.funcs[usize::from(target_fn)].read(u64::from(target_reg), width);
        }
        self.funcs[usize::from(func)].read(offset, width)
    }

    fn write(&mut self, func: u8, offset: u64, width: Width, value: u64) {
        if func == 4 && (offset & !3) == 0x05c {
            let shift = (offset & 3) * 8;
            let mask = (width.mask() << shift) as u32;
            self.ficaa = (self.ficaa & !mask) | (((value & width.mask()) as u32) << shift);
            return;
        }
        if func == 4 && (offset & !3) == 0x098 {
            let targeted = (self.ficaa & 1) != 0;
            let inst_id = ((self.ficaa >> 16) & 0xff) as u8;
            let target_fn = ((self.ficaa >> 11) & 0x7) as u8;
            let target_reg = (self.ficaa & 0x7fc) as u16;
            if targeted {
                let shift = (offset & 3) * 8;
                let mask = (width.mask() << shift) as u32;
                let cur = self
                    .instance_regs
                    .get(&(inst_id, target_fn, target_reg))
                    .copied()
                    .unwrap_or_else(|| {
                        self.funcs[usize::from(target_fn)].read(u64::from(target_reg), Width::B4)
                            as u32
                    });
                let next = (cur & !mask) | (((value & width.mask()) as u32) << shift);
                self.instance_regs
                    .insert((inst_id, target_fn, target_reg), next);
            } else {
                self.funcs[usize::from(target_fn)].write(u64::from(target_reg), width, value);
            }
            return;
        }
        self.funcs[usize::from(func)].write(offset, width, value);
    }
}

struct Am4DfView {
    df: Rc<RefCell<Am4Df>>,
    func: u8,
}

impl Device for Am4DfView {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.df.borrow_mut().read(self.func, offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.df.borrow_mut().write(self.func, offset, width, value);
    }
}

/// PC/AT Port `0x61` (NMI Status and Control) with 15.085 us refresh toggle on bit 4.
/// Configuration for [`Am4`].
pub struct Am4Config {
    pub topology: Am4Topology,
    pub memory: Am4Memory,
    pub spi: AmdSpi100Config,
    /// PCIe root port BDF hosting the discrete chipset (`sb_link`).
    pub sblink_bridge: Bdf,
    /// PCIe root port BDF hosting the primary M.2 NVMe slot.
    pub nvme_bridge: Bdf,
}

impl Am4Config {
    pub fn new(topology: Am4Topology) -> Self {
        let cpu = topology.cpu();
        Self {
            topology,
            memory: Am4Memory::default(),
            spi: AmdSpi100Config::zeppelin(),
            sblink_bridge: cpu.sblink_bridge(),
            nvme_bridge: cpu.nvme_bridge(),
        }
    }
}

/// `Am4`'s handle on the SMN state it shares with `HostBridge`, `IommuPci` and
/// `PspBarMmio`. Access goes through closures so no `RefCell` guard outlives
/// one call; an `if let` on a held `borrow()` panicked when its body called
/// `borrow_mut()`.
struct SmnCell(Rc<RefCell<Am4Smn>>);

impl SmnCell {
    fn read<R>(&self, f: impl FnOnce(&Am4Smn) -> R) -> R {
        f(&self.0.borrow())
    }

    fn update<R>(&self, f: impl FnOnce(&mut Am4Smn) -> R) -> R {
        f(&mut self.0.borrow_mut())
    }
}

/// AMD AM4 desktop SoC (CPU, DF, NBIO, FCH, IOMMU, internal Bus A).
/// Board-specific devices (Super I/O, HWM, discrete Promontory chipset, DIMM
/// SPDs, NVMe) are attached by the board layer via `io`, `mmio`,
/// `attach_promontory`, `smbus0.bus`, and `attach_nvme`.
pub struct Am4 {
    pub cpu: Am4Cpu,
    pub ram: Ram,
    memory: Am4Memory,
    pub flash: NorFlash,
    flash_mmap: FlashMmapView,
    pub spi: AmdSpi100Controller,
    rom_protect: RomProtect,
    clock: Clock,
    /// The PSP raised its SMI, and no processor took it yet.
    psp_smi_due: bool,
    /// Whether it was asserted at the last look.
    psp_smi_level: bool,
    pub boot: PspBootImage,
    smn: SmnCell,
    pub host_bridge: HostBridge<Am4Smn>,
    pub iommu_pci: IommuPci<Am4Smn>,
    df_views: [Am4DfView; 8],
    pub pci_functions: BTreeMap<Bdf, PcieFunction>,
    bus_a_fn0: PcieFunction,
    pub xhci: XhciController,
    pci_address: ConfigAddress,
    mmconf_base: u64,
    mmconf_bus_bits: u8,
    mmconf_enabled: bool,
    pub pic: Pic,
    pub pit: Pit,
    pub cmos: Cmos,
    pub ioapic: IoApic,
    pub nbio_ioapic: IoApic,
    pub com1: Uart,
    pub fch_uarts: FchUarts,
    isa_irqs: [Line; 16],
    irq_pit: Line,
    irq_kbc: Line,
    /// COM1's interrupt. [`Chipset::tick`] carries it to ISA IRQ 4.
    irq_com1: Line,
    pub kbc: I8042,
    pub gpio: AmdGpio,
    pci_intr: PciIntr,
    post: PostPort,
    pmio_port: SharedPmioPort,
    pm1: Latch<8>,
    pm_tmr: AcpiPmTimer,
    hpet: Hpet,
    iommu: AmdIommu,
    pub tpm: AmdTpm,
    sw_smi: Rc<RefCell<SwSmiState>>,
    apm_port: ApmPort,
    fch_smi_sts: FchSmiStatusMmio,
    port61: Port61,
    ab: AbPort,
    pub smbus0: AmdSmbus,
    pub smbus1: AmdSmbus,
    cf9: Cf9Reset,
    espi_mmio: FchEspiMmio,
    fch_mmio_view: SharedFchMmioView,
    i2c: [DesignWareI2c; 4],
    sblink_bridge: Bdf,
    nvme_bridge: Bdf,
    pub promontory: Option<Promontory>,
    pub nvme: Option<Nvme>,
    /// Display card in the x16 slot.
    vga: Option<AstVga>,
    psp_mmio_proxy: PspBarMmio<Am4Smn>,
    /// Board-specific I/O port devices (e.g. Super I/O, hardware monitor, EC).
    pub io: AddressMap,
    /// Board-specific MMIO devices.
    pub mmio: AddressMap,
}

use crate::write_ram;

/// Where a root port has its PCI Express capability, and in that the link
/// status with its "data link layer active".
const ROOT_PORT_PCIE_CAP: u64 = 0x58;
const PCIE_LINK_STATUS: u64 = 0x12;
const PCIE_LINK_ACTIVE: u64 = 1 << 13;

fn link_up(port: &mut PcieFunction) -> bool {
    port.read(ROOT_PORT_PCIE_CAP + PCIE_LINK_STATUS, Width::B2) & PCIE_LINK_ACTIVE != 0
}

fn configure_root_port(port: &mut PcieFunction, link_up: bool) {
    port.header.configure_type1_bridge();
    let link_sts = if link_up { 0x2043 } else { 0x0043 };
    port.configure_pcie_root_port(ROOT_PORT_PCIE_CAP, 0x0010_0044, link_sts, 0x0040);
}

impl Am4 {
    pub fn new(
        flash_bytes: Vec<u8>,
        boot: PspBootImage,
        clock: Clock,
        console: Box<dyn Write>,
        config: Am4Config,
    ) -> Self {
        let topology = config.topology;
        let cpu = topology.cpu();
        let mut ram = config.memory.power_on();

        // 1. Copy BIOS reset image (entry 0x62) into DRAM at reset_dst.
        write_ram(&mut ram, boot.reset_dst, &boot.reset_image);
        // 2. Copy $BL2/$BHD directory table right after reset image.
        write_ram(&mut ram, boot.bl2_ram_addr, &boot.bl2_bytes);
        // 3. Populate family-specific synthetic APOB at entry 0x61 destination.
        if let Some(apob_dst) = boot.apob_dst {
            let memory = config.memory;
            let apob_bytes = apob::build_am4_apob(topology, memory.top(), &memory.holes());
            write_ram(&mut ram, apob_dst, &apob_bytes);
        }

        let flash_cfg = if flash_bytes.len() > 16 * 1024 * 1024 {
            NorFlashConfig::w25q256jv()
        } else {
            NorFlashConfig::w25q128jv()
        };
        let flash = NorFlash::from_bytes(flash_bytes, flash_cfg);
        let flash_mmap = FlashMmapView(flash.clone());
        let spi = AmdSpi100Controller::new(config.spi, flash.clone(), clock.clone());

        let smn = Rc::new(RefCell::new(Am4Smn::new(topology)));
        let (rc_did, iommu_did, dummy_did, gpp_did, int_did, _) = cpu.pci_ids();
        let host_bridge = HostBridge::new(rc_did, smn.clone(), 0);
        let iommu_pci =
            IommuPci::new(iommu_did, smn.clone(), cpu.iommu_smn_base(), IOMMU_MMIO_LEN).with_msi();

        let df = Rc::new(RefCell::new(Am4Df::new(topology, config.memory)));
        let df_views = std::array::from_fn(|f| Am4DfView {
            df: df.clone(),
            func: f as u8,
        });

        let mut pci_functions = BTreeMap::new();
        let mut add_fn = |bdf: Bdf, id: Identity, populated_rp: bool| {
            let mut func = PcieFunction::new(id);
            if id.header_type & 0x7f == 1 {
                configure_root_port(&mut func, populated_rp);
            } else {
                for i in 0..6 {
                    func.header.set_unused_bar(i);
                }
            }
            pci_functions.insert(bdf, func);
        };

        let sblink_bridge = config.sblink_bridge;
        let nvme_bridge = config.nvme_bridge;

        // Dummy host bridges on bus 0
        for dev in [0x01, 0x02, 0x03, 0x04, 0x07, 0x08] {
            add_fn(
                Bdf::new(0, dev, 0),
                Identity {
                    vendor: AMD_VENDOR,
                    device: dummy_did,
                    revision: 0,
                    class: 0x06_00_00,
                    header_type: 0x80,
                },
                false,
            );
        }

        // Root ports: sb_link (Promontory B450) and M.2 NVMe slot
        add_fn(
            sblink_bridge,
            Identity {
                vendor: AMD_VENDOR,
                device: gpp_did,
                revision: 0,
                class: 0x06_04_00,
                header_type: 0x01,
            },
            true,
        );
        add_fn(
            nvme_bridge,
            Identity {
                vendor: AMD_VENDOR,
                device: gpp_did,
                revision: 0,
                class: 0x06_04_00,
                header_type: 0x01,
            },
            true,
        );
        // Internal GPP bridge 00:08.1 (Bus A: fn 0 NBIF/APU display, fn 3 CPU xHCI)
        add_fn(
            Bdf::new(0, 8, 1),
            Identity {
                vendor: AMD_VENDOR,
                device: int_did,
                revision: 0,
                class: 0x06_04_00,
                header_type: 0x01,
            },
            true,
        );
        let (fn0_vid, fn0_did, fn0_class) = cpu.bus_a_fn0_id();
        let mut bus_a_fn0 = PcieFunction::new(Identity {
            vendor: fn0_vid,
            device: fn0_did,
            revision: 0x00,
            class: fn0_class,
            header_type: 0x80,
        });
        for i in 0..6 {
            bus_a_fn0.header.set_unused_bar(i);
        }
        let mut xhci_cfg = XhciConfig::amd_fch(4, 2);
        xhci_cfg.pci_identity.device = cpu.xhci_device_id();
        let mut xhci = XhciController::new(xhci_cfg, clock.clone());
        xhci.pci.header.interrupt_pin.set(4); // INTD#

        // 00:14.0 FCH SMBus
        add_fn(
            Bdf::new(0, 0x14, 0),
            Identity {
                vendor: AMD_VENDOR,
                device: 0x790b,
                revision: 0x61,
                class: 0x0c_05_00,
                header_type: 0x80,
            },
            false,
        );
        // 00:14.3 FCH LPC ISA bridge
        let mut lpc = PcieFunction::new(Identity {
            vendor: AMD_VENDOR,
            device: 0x790e,
            revision: 0x51,
            class: 0x06_01_00,
            header_type: 0x80,
        });
        for i in 0..6 {
            lpc.header.set_unused_bar(i);
        }
        // Enable legacy COM1 (0x3f8), KBC (0x60/0x64), and SIO (0x2e/0x2f) decodes;
        // ROM2 = 0xff00_0000..=0xffff_ffff, SPI base = 0xfec1_0002, ROM3 = 0xfd_0000_0000.
        lpc.write(0x44, Width::B4, 0xff03_ffd5);
        lpc.write(0x48, Width::B4, 0x0100_0001);
        lpc.write(0x6c, Width::B4, 0xffff_ff00);
        lpc.write(0xa0, Width::B4, 0xfec1_0002);
        lpc.write(0xa8, Width::B4, 0x0000_0000);
        lpc.write(0xac, Width::B4, 0x0000_00fd);
        pci_functions.insert(Bdf::new(0, 0x14, 3), lpc);

        let isa_irqs: [Line; 16] = std::array::from_fn(|_| Line::new());
        let ioapic = IoApic::with_8bit_id();
        let mut nbio_ioapic = IoApic::with_8bit_id();
        nbio_ioapic.set_id(24);
        let irq_pit = isa_irqs[0].clone();
        let irq_kbc = isa_irqs[1].clone();
        let irq_com1 = Line::new();
        let pit = Pit::new(clock.clone(), irq_pit.clone());
        let com1 = Uart::new(console).with_interrupt(irq_com1.clone());
        let fch_uarts = FchUarts::new(Box::new(std::io::sink()));
        let kbc = I8042::new(irq_kbc.clone());
        let pic = Pic::new(isa_irqs.clone());

        let cmos = Cmos::new(clock.clone());
        let gpio = AmdGpio::new(256);
        let pci_intr = PciIntr::default();
        let post = PostPort::default();
        let fch_mmio = Rc::new(RefCell::new(SharedFchMmio::new()));
        let pmio_port = SharedPmioPort::new(fch_mmio.clone());
        let fch_mmio_view = SharedFchMmioView(fch_mmio);
        let pm_tmr = AcpiPmTimer::new(clock.clone());
        let hpet = Hpet::new(clock.clone());
        let iommu = AmdIommu::default();
        let tpm = AmdTpm::crb(clock.clone());
        let sw_smi = Rc::new(RefCell::new(SwSmiState::default()));
        let apm_port = ApmPort(sw_smi.clone());
        let fch_smi_sts = FchSmiStatusMmio(sw_smi.clone());
        let cf9 = Cf9Reset::default();
        let i2c = std::array::from_fn(|_| {
            DesignWareI2c::new(
                DesignWareConfig::amd_fch(I2cSpeed::Standard100k),
                clock.clone(),
                I2cBus::new_shared(),
            )
        });
        let psp_mmio_proxy = PspBarMmio::new(smn.clone());
        let smbus0 = AmdSmbus::default();

        Self {
            cpu,
            ram,
            memory: config.memory,
            flash,
            flash_mmap,
            rom_protect: spi.rom_protect(),
            psp_smi_due: false,
            psp_smi_level: false,
            spi,
            boot,
            smn: SmnCell(smn),
            host_bridge,
            iommu_pci,
            df_views,
            pci_functions,
            bus_a_fn0,
            xhci,
            pci_address: ConfigAddress::default(),
            mmconf_base: DEFAULT_MMCONF_BASE,
            mmconf_bus_bits: MMCONF_BUS_BITS as u8,
            mmconf_enabled: true,
            pic,
            pit,
            cmos,
            ioapic,
            nbio_ioapic,
            com1,
            fch_uarts,
            isa_irqs,
            irq_pit,
            irq_kbc,
            irq_com1,
            kbc,
            gpio,
            pci_intr,
            post,
            pmio_port,
            pm1: Latch::default(),
            pm_tmr,
            hpet,
            iommu,
            tpm,
            sw_smi,
            apm_port,
            fch_smi_sts,
            port61: Port61::new(clock.clone()),
            clock,
            ab: AbPort::default(),
            smbus0,
            smbus1: AmdSmbus::default(),
            cf9,
            espi_mmio: {
                let mut espi = FchEspiMmio::default();
                espi.write(0x2c, Width::B4, 0x0000_0001);
                espi
            },
            fch_mmio_view,
            i2c,
            sblink_bridge,
            nvme_bridge,
            promontory: None,
            nvme: None,
            vga: None,
            psp_mmio_proxy,
            io: AddressMap::new(),
            mmio: AddressMap::new(),
        }
    }

    pub fn attach_promontory(&mut self, pt: Promontory) {
        self.promontory = Some(pt);
    }

    pub fn attach_nvme(&mut self, data: Vec<u8>) {
        self.nvme = Some(Nvme::new_with_intx(data));
    }

    /// Plugs a display card into the x16 slot and trains its root port.
    pub fn attach_vga(&mut self, card: AstVga) {
        let mut port = PcieFunction::new(Identity {
            vendor: AMD_VENDOR,
            device: self.cpu.pci_ids().3,
            revision: 0,
            class: 0x06_04_00,
            header_type: 0x01,
        });
        configure_root_port(&mut port, true);
        self.pci_functions.insert(self.cpu.graphics_bridge(), port);
        self.vga = Some(card);
    }

    pub fn nvme_disk_bytes(&self) -> Option<Vec<u8>> {
        self.nvme.as_ref().map(|n| n.disk_bytes().to_vec())
    }

    pub fn flash_bytes(&self) -> Vec<u8> {
        self.flash.snapshot(0, self.flash.len())
    }

    pub fn reset_pending(&self) -> bool {
        self.cf9.triggered
    }

    fn bridge_secondary_bus(&mut self, bridge: Bdf) -> Option<u8> {
        let func = self.pci_functions.get_mut(&bridge)?;
        let sec = func.read(0x19, Width::B1) as u8;
        (sec != 0).then_some(sec)
    }

    fn iommu_mmio_base(&self) -> Option<u64> {
        self.iommu_pci.mmio_base()
    }

    fn xhci_bar0(&self) -> Option<u64> {
        if self.xhci.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let lo = u64::from(self.xhci.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.xhci.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        (base != 0 && base != 0xffff_0000 && base != 0xffff_ffff_ffff_0000).then_some(base)
    }

    fn flash_offset(&mut self, addr: u64) -> Option<u64> {
        let flash_len = self.flash.len() as u64;
        if flash_len == 0 {
            return None;
        }
        // 1. ROM2 top-of-4G window (0xff00_0000..=0xffff_ffff), honoring SPIx5C rom_page for >16 MiB flash.
        let rom2_size = flash_len.min(0x0100_0000);
        let rom2_base = 0x1_0000_0000u64 - rom2_size;
        if (rom2_base..0x1_0000_0000).contains(&addr) {
            if flash_len > 0x0100_0000 {
                let max_bank = (flash_len >> 24).saturating_sub(1);
                let bank = (u64::from(self.spi.rom_page()) & max_bank) << 24;
                let off = bank + (addr - 0xff00_0000);
                if off < flash_len {
                    return Some(off);
                }
            }
            return Some(addr - rom2_base);
        }
        // 2. ROM3 64 MiB linear window (LPC 00:14.3 0xa8/0xac).
        let rom3 = self
            .pci_functions
            .get_mut(&Bdf::new(0, 0x14, 3))
            .and_then(|lpc| {
                let lo = lpc.read(0xa8, Width::B4);
                let hi = lpc.read(0xac, Width::B4);
                let base = (hi << 32) | (lo & !0x03ff_ffff);
                (base != 0).then_some(base)
            });
        if let Some(rom3) = rom3
            && (rom3..rom3 + 0x0400_0000).contains(&addr)
        {
            let off = addr - rom3;
            if off < flash_len {
                return Some(off);
            }
        }
        None
    }

    /// The DMA of the SMU's messages.
    fn serve_smu_tables(&mut self) {
        for table in self
            .smn
            .update(|smn| std::mem::take(&mut smn.pending_tables))
        {
            match table.usage {
                TableUse::Read => {}
                TableUse::LoadEngines => {
                    let mut heap = vec![0; table.len];
                    crate::read_ram(&mut self.ram, table.addr, &mut heap);
                    self.smn.update(|smn| smn.dxio.load_engines(heap));
                }
                TableUse::ReturnEngines => {
                    let up: Vec<Bdf> = self
                        .pci_functions
                        .iter_mut()
                        .filter_map(|(&bdf, port)| link_up(port).then_some(bdf))
                        .collect();
                    let heap = self.smn.update(|smn| {
                        smn.assumptions.record("AM4_DXIO_PORTS", 0x14);
                        smn.dxio.engines(table.len, |bdf| up.contains(&bdf))
                    });
                    write_ram(&mut self.ram, table.addr, &heap);
                }
            }
            let line = table.describe(self.ram.as_mut_slice());
            self.smn.update(|smn| {
                smn.pending_events.push(line);
                smn.smu_resp = SMU_RESP_OK;
            });
        }
    }

    /// Give the PSP a firmware TPM.
    pub fn attach_ftpm(&mut self) {
        self.smn.update(|smn| smn.ftpm = Some(PspFtpm::new()));
    }

    /// The firmware TPM, and the SMI it raises for a flash request: SmiTrig0
    /// bit 25 latches SmiStat1 bit 1.
    fn run_ftpm(&mut self) {
        let (ram, now) = (&mut self.ram, self.clock.now());
        let raised = self.smn.update(|smn| {
            let Some(ftpm) = &mut smn.ftpm else {
                return false;
            };
            let raised = ftpm.tick(ram, now);
            smn.pending_events.append(&mut ftpm.events);
            raised
        });
        if raised {
            let trigger = self.fch_mmio_view.read(0x298, Width::B4) | 1 << 25;
            self.fch_mmio_view.write(0x298, Width::B4, trigger);
            self.sw_smi.borrow_mut().smi_status[1] |= 1 << 1;
            self.psp_smi_due = true;
        }
    }

    /// Whether the PSP's source asserts SMI#: pending, routed to SMI and SMIs
    /// not disabled.
    fn psp_smi(&mut self) -> bool {
        self.sw_smi.borrow().smi_status[1] & 1 << 1 != 0
            && self.fch_mmio_view.read(0x2a8, Width::B4) >> 2 & 3 == 1
            && self.fch_mmio_view.read(0x298, Width::B4) & 1 << 31 == 0
    }

    fn process_psp_cmd(&mut self) {
        let pending = self.smn.update(|smn| smn.pending_psp_cmd.take());
        if let Some((cmd, buf_addr)) = pending {
            let ram_len = self.ram.len() as u64;
            let valid_hdr =
                buf_addr != 0 && buf_addr.checked_add(8).is_some_and(|end| end <= ram_len);
            let valid_d2 =
                buf_addr != 0 && buf_addr.checked_add(12).is_some_and(|end| end <= ram_len);
            if valid_hdr {
                self.ram.write(buf_addr + 4, Width::B4, 0);
            }
            match cmd {
                // SmmInfo: the P2C buffer is its third quadword.
                0x02 if buf_addr + 0x28 <= ram_len => {
                    let p2c = self.ram.read(buf_addr + 0x18, Width::B8);
                    self.smn.update(|smn| {
                        if let Some(ftpm) = &mut smn.ftpm {
                            ftpm.smm_info(p2c);
                        }
                    });
                }
                0x06 => {
                    let now = self.clock.now();
                    self.smn.update(|smn| {
                        if let Some(ftpm) = &mut smn.ftpm {
                            ftpm.boot_done(now);
                        }
                    });
                }
                // QueryCaps: bit 0 is a firmware TPM.
                0x05 if valid_d2 => {
                    let caps = self.smn.read(|smn| smn.ftpm.is_some());
                    self.ram.write(buf_addr + 8, Width::B4, caps.into());
                }
                // MBOX_BIOS_CMD_HSTI_QUERY
                0x14 if valid_d2 => {
                    self.ram.write(buf_addr + 8, Width::B4, 0);
                }
                // MBOX_BIOS_CMD_CHECK_FTPM_CAPS: bit 0 = fTPM supported/healthy.
                0x27 if valid_d2 => {
                    self.ram.write(buf_addr + 8, Width::B4, 0x3);
                }
                // MBOX_BIOS_CMD_ROM_ARMOR1_ENFORCE / ARMOR_ENFORCE_LOCK
                0x33 | 0x53 => {
                    self.spi.enable_rom_armor("PSP_ROM_ARMOR");
                }
                // MBOX_BIOS_CMD_GET_BOOTPARTITION
                0x36 if valid_d2 => {
                    self.ram.write(buf_addr + 8, Width::B4, 0);
                }
                _ => {
                    self.smn
                        .update(|smn| smn.assumptions.record("AM4_PSP", cmd.into()));
                }
            }
            self.smn.update(|smn| smn.c2p_cmd = MP0_C2P_READY);
        }
    }

    fn pci_device(&mut self, bdf: Bdf, reg: u64) -> Option<Hit<'_>> {
        if bdf == Bdf::new(0, 0, 0) {
            return Some(Hit::new(&mut self.host_bridge, reg, "am4-host"));
        }
        if bdf == Bdf::new(0, 0, 2) {
            return Some(Hit::new(&mut self.iommu_pci, reg, "am4-iommu"));
        }
        if bdf.bus == 0 && bdf.device == 0x18 && bdf.function < 8 {
            return Some(Hit::new(
                &mut self.df_views[usize::from(bdf.function)],
                reg,
                "am4-df",
            ));
        }
        if let Some(sec) = self.bridge_secondary_bus(self.sblink_bridge)
            && bdf.bus == sec
            && bdf.device == 0
            && let Some(ref mut pt) = self.promontory
        {
            return match bdf.function {
                0 => Some(Hit::new(pt.xhci.config_mut(), reg, "promontory-xhci")),
                1 => Some(Hit::new(pt.sata.config_mut(), reg, "promontory-sata")),
                2 => Some(Hit::new(pt.switch.config_mut(), reg, "promontory-switch")),
                _ => None,
            };
        }
        if let Some(sec) = self.bridge_secondary_bus(self.nvme_bridge)
            && bdf.bus == sec
            && bdf.device == 0
            && bdf.function == 0
            && let Some(ref mut nvme) = self.nvme
        {
            return Some(Hit::new(nvme.config_mut(), reg, "nvme"));
        }
        if self.vga.is_some()
            && self.bridge_secondary_bus(self.cpu.graphics_bridge()) == Some(bdf.bus)
        {
            return self
                .vga
                .as_mut()
                .filter(|_| bdf.device == 0 && bdf.function == 0)
                .map(|vga| Hit::new(vga.config_mut(), reg, "vga"));
        }
        if let Some(sec) = self.bridge_secondary_bus(Bdf::new(0, 8, 1))
            && bdf.bus == sec
            && bdf.device == 0
        {
            return match bdf.function {
                0 => Some(Hit::new(&mut self.bus_a_fn0, reg, "bus-a-fn0")),
                3 => Some(Hit::new(&mut self.xhci.pci, reg, "xhci-pci")),
                _ => None,
            };
        }
        self.pci_functions
            .get_mut(&bdf)
            .map(|f| Hit::new(f as &mut dyn Device, reg, "pci"))
    }

    fn decode_ecam(&self, addr: u64) -> Option<(Bdf, u64)> {
        if !self.mmconf_enabled {
            return None;
        }
        let ecam = crate::fabric::decode_ecam(addr, self.mmconf_base, self.mmconf_bus_bits)?;
        Some((Bdf::new(ecam.bus, ecam.dev, ecam.func), u64::from(ecam.reg)))
    }
}

impl Chipset for Am4 {
    fn ram(&mut self) -> &mut Ram {
        &mut self.ram
    }

    fn rom_revision(&self) -> u64 {
        self.flash.revision()
    }
    fn is_ecam_vendor_id(&self, addr: u64) -> bool {
        matches!(self.decode_ecam(addr), Some((_, 0)))
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        // 1. RAM
        if self.memory.decodes(addr) {
            return Some(Hit::new(&mut self.ram, addr, "ram").ram());
        }

        // 2. ECAM (MMCONF)
        self.spi.set_smm(access.smm);
        if let Some((bdf, reg)) = self.decode_ecam(addr) {
            if bdf == LPC && ROM_PROTECT.contains(&reg) {
                let offset = reg - ROM_PROTECT.start;
                return Some(Hit::new(&mut self.rom_protect, offset, "fch_lpc"));
            }
            return self.pci_device(bdf, reg);
        }

        // 3. Promontory xHCI / SATA BARs, CPU xHCI BAR0, & NVMe BAR0
        if let Some((base, len)) = self
            .promontory
            .as_ref()
            .and_then(|pt| pt.xhci.mmio_window())
            && (base..base + len).contains(&addr)
        {
            return self
                .promontory
                .as_mut()
                .map(|pt| Hit::new(pt.xhci.bar_device(), addr - base, "promontory-xhci-mmio"));
        }
        if let Some((bar, base, _len)) = self.promontory.as_ref().and_then(|pt| {
            pt.sata
                .mmio_windows()
                .into_iter()
                .find(|&(_, base, len)| (base..base + len).contains(&addr))
        }) {
            return self
                .promontory
                .as_mut()
                .and_then(|pt| pt.sata.bar_device_for(bar))
                .map(|dev| Hit::new(dev, addr - base, "promontory-sata-mmio"));
        }
        if let Some(bar0) = self.xhci_bar0()
            && (bar0..bar0 + XHCI_MMIO_LEN).contains(&addr)
        {
            return Some(Hit::new(&mut self.xhci, addr - bar0, "xhci"));
        }
        if let Some(bar0) = self.nvme.as_ref().and_then(Nvme::bar0)
            && (bar0..bar0 + u64::from(nvme::BAR0_SIZE)).contains(&addr)
        {
            return self
                .nvme
                .as_mut()
                .map(|nvme| Hit::new(nvme, addr - bar0, "nvme"));
        }

        if let Some((bar, base, _)) = self.vga.as_ref().and_then(|vga| {
            vga.mmio_windows()
                .into_iter()
                .find(|&(_, base, len)| (base..base + len).contains(&addr))
        }) {
            return self
                .vga
                .as_mut()
                .and_then(|vga| vga.bar_device_for(bar))
                .map(|dev| Hit::new(dev, addr - base, "vga-mmio"));
        }

        // 4. PSP BAR MMIO (if programmed and enabled)
        if let Some(psp_bar) = self.smn.read(Am4Smn::psp_bar_base)
            && (psp_bar..psp_bar + 0x10_0000).contains(&addr)
        {
            return Some(Hit::new(
                &mut self.psp_mmio_proxy,
                addr - psp_bar,
                "psp-bar",
            ));
        }

        // 5. Fixed AMD FCH / NBIO MMIO blocks
        if (0xfec0_0000..0xfec0_1000).contains(&addr) {
            return Some(Hit::new(&mut self.ioapic, addr - 0xfec0_0000, "ioapic"));
        }
        if let Some(nbio_ioapic_base) = self.smn.read(Am4Smn::ioapic_bar_base)
            && (nbio_ioapic_base..nbio_ioapic_base + 0x1000).contains(&addr)
        {
            if let Some(id) = self.smn.update(Am4Smn::take_nbio_ioapic_id) {
                self.nbio_ioapic.set_id(id);
            }
            return Some(Hit::new(
                &mut self.nbio_ioapic,
                addr - nbio_ioapic_base,
                "nbio-ioapic",
            ));
        }
        let (spi_base, spi_len) = self.spi.mmio_window();
        if (spi_base..spi_base + spi_len).contains(&addr) {
            return Some(Hit::new(&mut self.spi, addr - spi_base, "amd_spi100"));
        }
        if (0xfec2_0000..0xfec2_1000).contains(&addr) {
            return Some(Hit::new(
                &mut self.espi_mmio,
                addr - 0xfec2_0000,
                "fch_espi",
            ));
        }
        if (PROMONTORY_GPIO_BASE..PROMONTORY_GPIO_BASE + PROMONTORY_GPIO_LEN).contains(&addr)
            && let Some(ref mut pt) = self.promontory
        {
            return Some(Hit::new(
                &mut pt.gpio,
                addr - PROMONTORY_GPIO_BASE,
                "promontory-gpio",
            ));
        }
        if (0xfed0_0000..0xfed0_0400).contains(&addr) {
            return Some(Hit::new(&mut self.hpet, addr - 0xfed0_0000, "hpet"));
        }
        if (AmdTpm::BASE..AmdTpm::BASE + self.tpm.mmio_len()).contains(&addr) {
            return Some(Hit::new(&mut self.tpm, addr - AmdTpm::BASE, "tpm2"));
        }
        if (0xfed8_0280..0xfed8_0298).contains(&addr) {
            return Some(Hit::new(
                &mut self.fch_smi_sts,
                addr - 0xfed8_0280,
                "fch_smi",
            ));
        }
        if (0xfed8_0700..0xfed8_0800).contains(&addr) {
            return Some(Hit::new(
                &mut self.cmos,
                Cmos::MMIO_OFFSET + (addr - 0xfed8_0700),
                "fch_cmos",
            ));
        }
        if (0xfed8_0808..0xfed8_080c).contains(&addr) {
            return Some(Hit::new(&mut self.pm_tmr, addr - 0xfed8_0808, "fch_pm_tmr"));
        }
        if (AmdSmbus::MMIO_BASE..AmdSmbus::MMIO_BASE + AmdSmbus::LEN).contains(&addr) {
            return Some(Hit::new(
                &mut self.smbus0,
                addr - AmdSmbus::MMIO_BASE,
                "fch_smbus",
            ));
        }
        if (0xfed8_1500..0xfed8_1500 + AMD_GPIO_MMIO_LEN).contains(&addr) {
            return Some(Hit::new(&mut self.gpio, addr - 0xfed8_1500, "fch_gpio"));
        }
        if (0xfed8_0000..0xfed8_2000).contains(&addr) {
            return Some(Hit::new(
                &mut self.fch_mmio_view,
                addr - 0xfed8_0000,
                "fch_mmio",
            ));
        }
        for (i, &base) in I2C_BASES.iter().enumerate() {
            if (base..base + DESIGNWARE_MMIO_LEN).contains(&addr) {
                return Some(Hit::new(&mut self.i2c[i], addr - base, "fch_i2c"));
            }
        }
        if FchUarts::decodes(addr) {
            return self
                .fch_uarts
                .memory(addr)
                .map(|(uart, off)| Hit::new(uart, off, "fch_uart"));
        }
        if let Some(base) = self.iommu_mmio_base()
            && (base..base + 0x8_0000).contains(&addr)
        {
            return Some(Hit::new(&mut self.iommu, addr - base, "iommu"));
        }
        // 6. Top-of-4G memory-mapped SPI ROM2/ROM3 flash windows
        if let Some(off) = self.flash_offset(addr) {
            return Some(Hit::new(&mut self.flash_mmap, off, "flash-rom").quiet());
        }
        // 7. Board-specific MMIO devices
        if let Some((dev, off, name)) = self.mmio.lookup(addr) {
            return Some(Hit::new(dev, off, name.to_owned()));
        }
        None
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        match port {
            0x0020..=0x0021 => Some(Hit::new(
                &mut self.pic.master,
                u64::from(port - 0x20),
                "pic0",
            )),
            0x0040..=0x0043 => Some(Hit::new(&mut self.pit, u64::from(port - 0x40), "pit")),
            0x0060 | 0x0064 => Some(Hit::new(&mut self.kbc, u64::from(port - 0x60), "kbc")),
            0x0061 => Some(Hit::new(&mut self.port61, 0, "port61")),
            0x0070..=0x0073 => Some(Hit::new(&mut self.cmos, u64::from(port - 0x70), "cmos")),
            0x0080 => Some(Hit::new(&mut self.post, 0, "post")),
            0x00a0..=0x00a1 => Some(Hit::new(
                &mut self.pic.slave,
                u64::from(port - 0xa0),
                "pic1",
            )),
            0x00b2..=0x00b3 => Some(Hit::new(&mut self.apm_port, u64::from(port - 0xb2), "apm")),
            0x03f8..=0x03ff => Some(Hit::new(&mut self.com1, u64::from(port - 0x3f8), "com1")),
            0x0800..=0x0807 => Some(Hit::new(&mut self.pm1, u64::from(port - 0x800), "pm1")),
            0x0808..=0x080b => Some(Hit::new(
                &mut self.pm_tmr,
                u64::from(port - 0x808),
                "pm_tmr",
            )),
            0x0b00..=0x0b1f => Some(Hit::new(
                &mut self.smbus0,
                u64::from(port - 0xb00),
                "smbus0",
            )),
            0x0b20..=0x0b3f => Some(Hit::new(
                &mut self.smbus1,
                u64::from(port - 0xb20),
                "smbus1",
            )),
            0x0c00..=0x0c01 => Some(Hit::new(
                &mut self.pci_intr,
                u64::from(port - 0xc00),
                "pci_intr",
            )),
            0x0cd6..=0x0cd7 => Some(Hit::new(
                &mut self.pmio_port,
                u64::from(port - 0xcd6),
                "pmio",
            )),
            0x0cd8..=0x0cdf => Some(Hit::new(&mut self.ab, u64::from(port - 0xcd8), "ab")),
            0x0cf9 if width == Width::B1 => Some(Hit::new(&mut self.cf9, 0, "cf9")),
            0x0cf8..=0x0cfb => Some(Hit::new(
                &mut self.pci_address,
                u64::from(port - 0xcf8),
                "pci_addr",
            )),
            0x0cfc..=0x0cff => {
                let (bdf, reg) = self.pci_address.target(port)?;
                if bdf == LPC && ROM_PROTECT.contains(&reg) {
                    // A port access doesn't say whether it comes from SMM.
                    self.spi.set_smm(false);
                    let offset = reg - ROM_PROTECT.start;
                    return Some(Hit::new(&mut self.rom_protect, offset, "fch_lpc"));
                }
                self.pci_device(bdf, reg)
            }
            _ => {
                let smi_cmd = self.fch_mmio_view.read(0x36a, Width::B2) as u16;
                if smi_cmd != 0 && (smi_cmd..smi_cmd.saturating_add(2)).contains(&port) {
                    return Some(Hit::new(
                        &mut self.apm_port,
                        u64::from(port - smi_cmd),
                        "apm",
                    ));
                }
                let pm_tmr_base = self.fch_mmio_view.read(0x364, Width::B2) as u16;
                if pm_tmr_base != 0 && (pm_tmr_base..pm_tmr_base.saturating_add(4)).contains(&port)
                {
                    return Some(Hit::new(
                        &mut self.pm_tmr,
                        u64::from(port - pm_tmr_base),
                        "pm_tmr",
                    ));
                }
                let pm1_base = self.fch_mmio_view.read(0x360, Width::B2) as u16;
                if pm1_base != 0 && (pm1_base..pm1_base.saturating_add(8)).contains(&port) {
                    return Some(Hit::new(&mut self.pm1, u64::from(port - pm1_base), "pm1"));
                }
                let pm00 = self.fch_mmio_view.read(0x300, Width::B2) as u16;
                let smbus_base = pm00 & 0xff00;
                if smbus_base != 0 && (smbus_base..smbus_base.saturating_add(0x20)).contains(&port)
                {
                    return Some(Hit::new(
                        &mut self.smbus0,
                        u64::from(port - smbus_base),
                        "smbus0",
                    ));
                }
                if let Some((dev, off, name)) = self.io.lookup(u64::from(port)) {
                    return Some(Hit::new(dev, off, name.to_owned()));
                }
                None
            }
        }
    }

    fn peek(&mut self, addr: u64, _access: Access, buf: &mut [u8]) -> usize {
        if self.memory.decodes(addr) {
            return self.ram.load(addr as usize, buf);
        }
        if let Some(off) = self.flash_offset(addr) {
            return self.flash.peek_range(off as usize, self.flash.len(), buf);
        }
        0
    }

    fn tick(&mut self) {
        self.pit.tick();
        self.pci_intr
            .deliver_uarts(&self.fch_uarts, &mut self.ioapic, &self.isa_irqs);
        self.ioapic.set_level(1, self.irq_kbc.level());
        SerialIrq::Irq4.deliver(&self.irq_com1, &mut self.ioapic, &self.isa_irqs);
        self.hpet
            .tick_with_legacy(&mut self.ioapic, Some(&self.irq_pit));
        self.spi.tick();
        for ctrl in &mut self.i2c {
            ctrl.process();
        }
        self.process_psp_cmd();
        self.run_ftpm();
        self.serve_smu_tables();
        self.tpm.tick(&mut self.ram);
        self.iommu.process_commands(&mut self.ram);

        let mut nbio_pins_active = 0u32;
        let sblink_devfn = (self.sblink_bridge.device << 3) | self.sblink_bridge.function;
        let nvme_devfn = (self.nvme_bridge.device << 3) | self.nvme_bridge.function;

        let chipset_bus = self.bridge_secondary_bus(self.sblink_bridge);
        let bus_a = self.bridge_secondary_bus(Bdf::new(0, 8, 1));
        let nvme_bus = self.bridge_secondary_bus(self.nvme_bridge);
        // The requester ID of a function on a bus firmware may not have numbered yet.
        let xlat = |iommu, bus: Option<u8>, function: u16| IommuTranslator {
            iommu,
            dev_id: u16::from(bus.unwrap_or(0)) << 8 | function,
        };
        let smn = &self.smn;

        // Promontory xHCI + SATA behind sblink_bridge (when attached by the board).
        if let Some(ref mut pt) = self.promontory {
            let (pt_xhci_pin, pt_xhci_irq) = pt
                .xhci
                .tick(&mut self.ram, &xlat(&self.iommu, chipset_bus, 0));
            if pt_xhci_irq
                && let Some(pin) = smn.read(|s| s.nbio_bridge_irq_pin(sblink_devfn, pt_xhci_pin))
                && pin < 32
            {
                nbio_pins_active |= 1u32 << pin;
            }
            let (pt_sata_pin, pt_sata_irq) = pt.sata.tick(&mut self.ram);
            if pt_sata_irq
                && let Some(pin) = smn.read(|s| s.nbio_bridge_irq_pin(sblink_devfn, pt_sata_pin))
                && pin < 32
            {
                nbio_pins_active |= 1u32 << pin;
            }
        }

        let update_pci_intx = |header: &mut femu_pci::Header,
                               pending: bool,
                               bridge_devfn: u8,
                               smn: &SmnCell,
                               pins: &mut u32| {
            let cmd = header.command.get();
            let status = header.status.get();
            header.status.set(if pending {
                status | (1 << 3)
            } else {
                status & !(1 << 3)
            });
            if pending && (cmd & CMD_INTX_DISABLE) == 0 {
                let intx_pin = header.interrupt_pin.get().saturating_sub(1);
                if let Some(pin) = smn.read(|s| s.nbio_bridge_irq_pin(bridge_devfn, intx_pin))
                    && pin < 32
                {
                    *pins |= 1u32 << pin;
                }
            }
        };

        // CPU internal xHCI behind 00:08.1 (Bus A:00.3).
        let xhci_cmd = self.xhci.pci.header.command.get();
        if self.xhci_bar0().is_some() {
            self.xhci
                .set_dma_bme_enabled(xhci_cmd & CMD_BUS_MASTER != 0);
            self.xhci
                .process_dma(&mut self.ram, &xlat(&self.iommu, bus_a, 3));
        }
        let xhci_int_pending = self.xhci.interrupt_pending();
        update_pci_intx(
            &mut self.xhci.pci.header,
            xhci_int_pending,
            (8 << 3) | 1,
            smn,
            &mut nbio_pins_active,
        );

        // NVMe behind nvme_bridge (DMA via IOMMU + INTx delivery).
        if let Some(nvme) = &mut self.nvme {
            if nvme.has_pending() {
                nvme.process_dma(&mut self.ram, &xlat(&self.iommu, nvme_bus, 0));
            }
            let nvme_int_pending = nvme.interrupt_pending();
            update_pci_intx(
                &mut nvme.pci.header,
                nvme_int_pending,
                nvme_devfn,
                &self.smn,
                &mut nbio_pins_active,
            );
        }

        for pin in 0..32u8 {
            self.nbio_ioapic
                .set_level(pin, (nbio_pins_active & (1u32 << pin)) != 0);
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        [
            self.pit.next_event_ns(),
            self.hpet.next_event_ns(),
            self.spi.next_event_ns(),
            self.promontory
                .as_ref()
                .and_then(|pt| pt.xhci.next_event_ns()),
            self.promontory
                .as_ref()
                .and_then(|pt| pt.sata.next_event_ns()),
            self.xhci.next_event_ns(),
            self.tpm.next_event_ns(),
        ]
        .into_iter()
        .flatten()
        .chain(self.i2c.iter().filter_map(DesignWareI2c::next_event_ns))
        .min()
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        let mut events = self
            .smn
            .update(|smn| std::mem::take(&mut smn.pending_events));
        events.extend(self.spi.take_trace_events());
        events
    }

    fn report_gaps(&self, audit: &mut femu_pc::Audit) {
        self.smn.0.borrow().assumptions.report(audit);
    }

    fn drain_released_cores(&mut self, out: &mut Vec<usize>) {
        self.smn.update(|smn| out.append(&mut smn.pending_aps));
    }

    fn interrupt_held_back(&self) -> bool {
        self.ioapic.requesting() || self.nbio_ioapic.requesting()
    }

    fn interrupt_pending(&mut self) -> bool {
        self.interrupt_pending_for(0)
    }

    fn interrupt_pending_for(&mut self, apic_id: u32) -> bool {
        let iommu = &self.iommu;
        let ram = &mut self.ram;
        let fch = self
            .ioapic
            .highest_pending_vector_with(|rte| {
                iommu.resolve_ioapic_vector_for(ram, 0x00a0, rte, apic_id)
            })
            .is_some();
        let nbio = self
            .nbio_ioapic
            .highest_pending_vector_with(|rte| {
                iommu.resolve_ioapic_vector_for(ram, 0x0001, rte, apic_id)
            })
            .is_some();
        fch || nbio || (apic_id == 0 && self.pic.pending())
    }

    fn take_smi(&mut self) -> bool {
        // A new request, or one whose route came back on.
        let level = self.psp_smi();
        let psp = level && (self.psp_smi_due || !self.psp_smi_level);
        self.psp_smi_level = level;
        self.psp_smi_due &= !psp;
        std::mem::take(&mut self.sw_smi.borrow_mut().pending) || psp
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.acknowledge_interrupt_for(0)
    }

    fn acknowledge_interrupt_for(&mut self, apic_id: u32) -> u8 {
        let (iommu, ram) = (&self.iommu, &mut self.ram);
        acknowledge_fch_or_nbio(&mut self.ioapic, &mut self.nbio_ioapic, |device, rte| {
            iommu.resolve_ioapic_vector_for(ram, device, rte, apic_id)
        })
        .unwrap_or_else(|| self.pic.acknowledge())
    }

    fn eoi(&mut self, vector: u8) {
        let iommu = &self.iommu;
        let ram = &mut self.ram;
        self.ioapic
            .eoi_with(vector, |rte| iommu.resolve_ioapic_vector(ram, 0x00a0, rte));
        self.nbio_ioapic
            .eoi_with(vector, |rte| iommu.resolve_ioapic_vector(ram, 0x0001, rte));
    }

    fn msr_written(&mut self, index: u32, value: u64) {
        if index == MSR_MMIO_CONF_BASE {
            let cfg = crate::parse_mmio_conf_base(value, crate::MmconfProfile::Am4);
            self.mmconf_enabled = cfg.enabled;
            self.mmconf_bus_bits = cfg.bus_bits;
            self.mmconf_base = cfg.base;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fch_smi_event_status_is_w1c_and_port61_toggles_refresh() {
        let mut fch = SharedFchMmio::new();
        fch.write(0x200, Width::B4, 0xffff_ffff);
        fch.write(0x210, Width::B4, 0xffff_ffff);
        assert_eq!(fch.read(0x200, Width::B4), 0);
        assert_eq!(fch.read(0x210, Width::B4), 0);

        let clock = Clock::new();
        let mut p61 = Port61::new(clock.clone());
        let first = p61.read(0, Width::B1) & 0x10;
        clock.advance(16_000);
        let second = p61.read(0, Width::B1) & 0x10;
        assert_ne!(first, second);
    }

    /// The APOB core map names a thread by CCD, CCX and slot. AGESA launches every
    /// thread it finds there; each launch has to release that same thread, and
    /// all of them together have to cover the package.
    #[test]
    fn launching_the_apob_core_map_releases_every_ap() {
        use Am4Cpu::*;
        for cpu in [
            Summit,
            Pinnacle,
            Raven,
            Picasso,
            Matisse,
            Renoir,
            Vermeer,
            Vermeer5950X,
            Cezanne,
        ] {
            for (cores, smt) in (1..=cpu.max_cores()).flat_map(|n| [(n, false), (n, true)]) {
                let Some(topology) = Am4Topology::new(cpu, cores, smt) else {
                    continue;
                };
                let apob = apob::build_am4_apob(topology, DEFAULT_TOM, &[]);
                let mut off = 0x10;
                let map = loop {
                    let field = |at: usize| {
                        u32::from_le_bytes(apob[off + at..off + at + 4].try_into().unwrap())
                    };
                    let size = field(12) as usize;
                    if field(0) == apob::GROUP_CCX {
                        break &apob[off + 0x30..off + size];
                    }
                    off += size;
                };
                // ZP/RV: 2 x {ccx, 4 x {core, t0, t1}}; SSP/RN: 8 x {ccd, 2 x {ccx, 8 x {..}}}.
                let single_die = matches!(cpu, Summit | Pinnacle | Raven | Picasso);
                let (slots, header) = if single_die { (4, 0) } else { (8, 1) };
                let ccx_len = 1 + slots * 3;
                let mut smn = Am4Smn::new(topology);
                let mut launched = Vec::new();
                for ccd in map.chunks_exact(header + 2 * ccx_len) {
                    if header == 1 && ccd[0] == 0xff {
                        continue;
                    }
                    let register = if single_die || matches!(cpu, Renoir | Cezanne) {
                        SMU_THREAD_ENABLE_LEGACY
                    } else {
                        SMU_THREAD_ENABLE_SSP + u32::from(ccd[0]) * CCD_SMN_STRIDE
                    };
                    for ccx in ccd[header..].chunks_exact(ccx_len).filter(|c| c[0] != 0xff) {
                        for core in ccx[1..].as_chunks::<3>().0.iter().filter(|c| c[0] != 0xff) {
                            for thread in (0..2u8).filter(|&t| core[1 + usize::from(t)] == 1) {
                                let threads = topology.threads_per_core() as u8;
                                let bit = 1u32 << (ccx[0] * 8 + core[0] * threads + thread);
                                let enabled = smn.read(register);
                                smn.write(register, enabled | bit, None);
                                launched.append(&mut smn.pending_aps);
                            }
                        }
                    }
                }
                let aps: Vec<usize> = (1..topology.logical_processors()).collect();
                assert_eq!(launched, aps, "{topology:?}");
            }
        }
    }

    #[test]
    fn iommu_pci_aliases_smn() {
        let base = Am4Cpu::Vermeer.iommu_smn_base();
        assert_eq!(base, 0x1420_0000);
        let smn = Rc::new(RefCell::new(Am4Smn::new(
            Am4Topology::new(Am4Cpu::Vermeer, 4, false).unwrap(),
        )));
        let mut iommu = IommuPci::new(0x1481, smn.clone(), base, IOMMU_MMIO_LEN).with_msi();
        assert_eq!(iommu.read(0x06, Width::B2) & 0x10, 0x10);
        assert_eq!(iommu.read(0x34, Width::B1), 0x40);
        assert_eq!(iommu.read(0x41, Width::B1), 0x64);
        assert_eq!(iommu.read(0x64, Width::B2), 0x05, "MSI ends the list");
        // Writing IOMMU BAR via SMN is visible via PCI config 0x44 and mmio_base().
        smn.borrow_mut().write(base + 0x44, 0xfeb0_0001, None);
        assert_eq!(iommu.read(0x44, Width::B4), 0xfeb0_0001);
        assert_eq!(iommu.mmio_base(), Some(0xfeb0_0000));
    }
}
