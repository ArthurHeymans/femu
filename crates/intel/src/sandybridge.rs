//! Intel Sandy Bridge system agent (2nd generation Core host bridge, DRAM
//! controller and integrated graphics) with a 6-series PCH (Cougar Point).
//!
//! Register layouts follow coreboot's `northbridge/intel/sandybridge`; reset
//! values of read-only capability registers were read from an i5-2540M on a
//! QM67 (ThinkPad X220). The same model serves Ivy Bridge with a 7-series PCH
//! (Panther Point), configured via [`PlatformIds`].

use std::ops::{Deref, DerefMut};

use femu_bus::{
    Clock, Device, DmaTranslator, Hit, HitKind, Latch, Memory, Ram, Refused, Reg, Width,
};
use femu_pc::hpet::Hpet;
use femu_pc::ioapic::IoApic;
use femu_pc::{Access, Chipset, Moved, ResetKind};
use femu_pci::{Bdf, ConfigAddress, Header, Identity};
use tock_registers::register_bitfields;

use crate::bd82x6x::{Heci, MEI, MeFirmware};
use crate::ich::{
    GIB4, HOST_BRIDGE, IGD, IchGeneration, IchSouthbridge, LowDram, MIB, PEG, RequesterDma, SMRAMC,
    decode_pciexbar, within,
};
use crate::snb_dram::Dram;
use crate::snb_igd::{self, SnbIgd};
use crate::vtd::{self, EngineCaps, VtdEngine, VtdSource};

register_bitfields![u32,
    /// DMA protected range: memory right before TSEG that DMA does not reach.
    DPR [
        LOCK OFFSET(0) NUMBITS(1) [],
        ENABLE OFFSET(2) NUMBITS(1) [],
        SIZE_MIB OFFSET(4) NUMBITS(8) []
    ]
];

/// Fused host-bridge capability registers (`CAPID0_A` at 0xE4 and `CAPID0_B`
/// at 0xE8) that tell firmware the supported DRAM frequencies and features.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    pub capid0_a: u32,
    pub capid0_b: u32,
}

impl Capabilities {
    /// Core i5-2540M (Sandy Bridge): ECC disabled, DDR3-1333 max, no 100 MHz refclk ratios.
    pub const SANDY_BRIDGE: Self = Self {
        capid0_a: 0xe200_619e,
        capid0_b: 0x1408_0090,
    };

    /// Core i5-3320M (Ivy Bridge): write Vref training enabled, DDR3-1600 max
    /// (DMFC bits 6:4 = 5), no 100 MHz refclk ratios (bits 23:21 = 0).
    pub const IVY_BRIDGE: Self = Self {
        capid0_a: 0xe200_619e,
        capid0_b: 0x1408_00d0,
    };
}

/// PCI identities and fused capabilities of a Sandy Bridge or Ivy Bridge platform.
#[derive(Clone, Copy, Debug)]
pub struct PlatformIds {
    pub host: Identity,
    pub capabilities: Capabilities,
    pub lpc: Identity,
    pub mei: Identity,
}

/// Host bridge configuration registers (`00:00.0`).
#[derive(Device)]
pub struct HostBridge {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    /// Egress Port BAR (bit 0 = enable, 4 KiB).
    #[reg(0x40)]
    pub epbar: Reg<u64>,
    /// Memory Controller Hub BAR (bit 0 = enable, 32 KiB).
    #[reg(0x48)]
    pub mchbar: Reg<u64>,
    /// GMCH Graphics Control: GMS (bits 7:3, 32 MiB units), GGMS (bits 9:8,
    /// 1 MiB units), IVD (bit 1).
    #[reg(0x50, reset = 0x0028)]
    pub ggc: Reg<u16>,
    #[block(0x52, len = 2)]
    pub specific_52: Latch<2>,
    /// Device Enable: host (0), PEG10..12 (3..1), IGD (4), D4 (7).
    #[reg(0x54, reset = 0x0000_0019)]
    pub deven: Reg<u32>,
    #[reg(0x58)]
    pub pavpc: Reg<u32>,
    /// DMA Protected Range.
    #[reg(0x5c, lock = self.dpr.is_set(DPR::LOCK))]
    pub dpr: Reg<u32, DPR::Register>,
    /// PCI Express Enhanced Config BAR (bit 0 = enable, bits 2:1 = size).
    #[reg(0x60)]
    pub pciexbar: Reg<u64>,
    /// DMI BAR (bit 0 = enable, 4 KiB).
    #[reg(0x68)]
    pub dmibar: Reg<u64>,
    #[reg(0x70)]
    pub meseg_base: Reg<u64>,
    #[reg(0x78)]
    pub meseg_mask: Reg<u64>,
    /// Programmable attribute maps PAM0..PAM6 (`0x80..0x87`).
    #[reg(0x80)]
    pub pam: [Reg<u8>; 7],
    /// Legacy Access Control.
    #[reg(0x87)]
    pub lac: Reg<u8>,
    /// System Management RAM Control.
    #[reg(0x88, mask = 0x78, reset = 0x02, lock = self.smram_locked(), write = Self::smramc_written)]
    pub smramc: Reg<u8, SMRAMC::Register>,
    #[block(0x89, len = 7)]
    pub specific_89: Latch<7>,
    #[reg(0x90, reset = 0x0000_000f_fff0_0000)]
    pub remapbase: Reg<u64>,
    #[reg(0x98)]
    pub remaplimit: Reg<u64>,
    /// Top of Memory (bits 38:20).
    #[reg(0xa0, reset = 0x0000_007f_fff0_0000)]
    pub tom: Reg<u64>,
    /// Top of Upper Usable DRAM (bits 38:20).
    #[reg(0xa8)]
    pub touud: Reg<u64>,
    /// Base of Data Stolen Memory (graphics), bits 31:20.
    #[reg(0xb0, reset = 0x0010_0000)]
    pub bdsm: Reg<u32>,
    /// Base of GTT Stolen Memory, bits 31:20.
    #[reg(0xb4, reset = 0x0010_0000)]
    pub bgsm: Reg<u32>,
    /// TSEG Memory Base, bits 31:20; TSEG runs up to BGSM.
    #[reg(0xb8, reset = 0x0010_0000)]
    pub tsegmb: Reg<u32>,
    /// Top of Low Usable DRAM, bits 31:20.
    #[reg(0xbc, reset = 0x0010_0000)]
    pub tolud: Reg<u32>,
    #[block(0xc0, len = 0x1c)]
    pub specific_c0: Latch<0x1c>,
    /// Scratchpad, kept across warm resets.
    #[reg(0xdc)]
    pub skpad: Reg<u32>,
    /// Vendor-specific capability header (capability ID 09h).
    #[reg(0xe0, ro, reset = 0x010c_0009)]
    pub capability: Reg<u32>,
    /// Capabilities A: ECC disabled (bit 25), DDR3-1333 fused maximum (bits 2:0 = 6).
    #[reg(0xe4, ro, reset = 0xe200_619e)]
    pub capid0_a: Reg<u32>,
    /// Capabilities B: 100 MHz reference clock supported (bits 23:21).
    #[reg(0xe8, ro, reset = 0x1408_0090)]
    pub capid0_b: Reg<u32>,
    #[block(0xec, len = 0x14)]
    pub specific_ec: Latch<0x14>,
    /// CAPID0_A and CAPID0_B as this processor's fuses set them.
    capabilities: Capabilities,
}

impl HostBridge {
    fn new(identity: Identity, capabilities: Capabilities) -> Self {
        let mut host = Self {
            header: Header::new(identity),
            epbar: Reg::default(),
            mchbar: Reg::default(),
            ggc: Reg::default(),
            specific_52: Latch::default(),
            deven: Reg::default(),
            pavpc: Reg::default(),
            dpr: Reg::default(),
            pciexbar: Reg::default(),
            dmibar: Reg::default(),
            meseg_base: Reg::default(),
            meseg_mask: Reg::default(),
            pam: Default::default(),
            lac: Reg::default(),
            smramc: Reg::default(),
            specific_89: Latch::default(),
            remapbase: Reg::default(),
            remaplimit: Reg::default(),
            tom: Reg::default(),
            touud: Reg::default(),
            bdsm: Reg::default(),
            bgsm: Reg::default(),
            tsegmb: Reg::default(),
            tolud: Reg::default(),
            specific_c0: Latch::default(),
            skpad: Reg::default(),
            capability: Reg::default(),
            capid0_a: Reg::default(),
            capid0_b: Reg::default(),
            specific_ec: Latch::default(),
            capabilities,
        };
        host.platform_reset();
        host
    }

    /// Resets the registers; the fused capabilities come back as they were.
    fn platform_reset(&mut self) {
        self.reset();
        self.capid0_a.set(self.capabilities.capid0_a);
        self.capid0_b.set(self.capabilities.capid0_b);
    }

    fn smram_locked(&self) -> bool {
        self.smramc.is_set(SMRAMC::D_LCK)
    }

    fn smramc_written(&mut self, _old: u8) {
        if self.smramc.is_set(SMRAMC::D_LCK) {
            self.smramc.modify(SMRAMC::D_OPEN::CLEAR);
        }
    }

    /// Bits 38:20 of an address.
    const MIB_MASK: u64 = 0x7f_fff0_0000;

    fn tolud_bytes(&self) -> u64 {
        u64::from(self.tolud.get()) & Self::MIB_MASK
    }

    fn touud_bytes(&self) -> u64 {
        self.touud.get() & Self::MIB_MASK
    }

    /// Where the memory below 4 GiB ends for DMA: at TSEG, or at the protected
    /// range before it.
    fn low_dma_end(&self) -> u64 {
        let protected = if self.dpr.is_set(DPR::ENABLE) {
            u64::from(self.dpr.read(DPR::SIZE_MIB)) << 20
        } else {
            0
        };
        (u64::from(self.tsegmb.get()) & Self::MIB_MASK).saturating_sub(protected)
    }

    /// TSEG, from TSEGMB up to the GTT stolen memory.
    fn tseg_range(&self) -> Option<(u64, u64)> {
        let base = u64::from(self.tsegmb.get()) & Self::MIB_MASK;
        let top = u64::from(self.bgsm.get()) & Self::MIB_MASK;
        (base != 0 && base < top).then_some((base, top))
    }

    /// DEVEN.D2EN (bit 4): whether integrated graphics (`00:02.0`) is enabled.
    fn igd_enabled(&self) -> bool {
        self.deven.get() & (1 << 4) != 0
    }
}

/// MCHBAR (32 KiB): DDR3 PHY, memory controller, power management and
/// system agent configuration.
///
/// Registers hold what firmware writes. Behaviour that firmware waits for or
/// reads back is modelled: RCOMP completion, the PCU's MPLL request
/// handshake, and the IOSAV sequencer and training feedback ([`Dram`]).
pub struct Mchbar {
    pub dram: Dram,
}

impl Mchbar {
    pub const LEN: u64 = 0x8000;

    const RCOMP_TIMER: u64 = 0x5084;
    const MC_BIOS_REQ: u64 = 0x5e00;
    const MC_BIOS_DATA: u64 = 0x5e04;
    const MAD_DIMM_CH0: u64 = 0x5004;
    /// VT-d engine BARs: graphics, and everything else.
    pub const GFXVTBAR: u64 = 0x5400;
    pub const VTVC0BAR: u64 = 0x5410;
    /// The 64-bit scratchpad, kept across warm resets.
    const SSKPD: u64 = 0x5d10;

    fn new() -> Self {
        Self { dram: Dram::new() }
    }

    /// DRAM populated as the address decoder (MAD_DIMM) is set up, in bytes.
    pub fn dram_bytes(&self) -> u64 {
        (0..2)
            .map(|channel| {
                let mad = self.dram.load(Self::MAD_DIMM_CH0 + 4 * channel, Width::B4);
                // DIMM A and B sizes in 256 MiB units.
                ((mad & 0xff) + (mad >> 8 & 0xff)) << 28
            })
            .sum()
    }

    fn warm_reset(&mut self) {
        let sskpd = self.dram.load(Self::SSKPD, Width::B8);
        self.dram.reset();
        self.dram.store(Self::SSKPD, Width::B8, sskpd);
    }
}

impl Device for Mchbar {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        match offset {
            // RCOMP has always completed by the time firmware looks.
            Self::RCOMP_TIMER => self.dram.load(offset, width) | 1 << 16,
            _ => self.dram.read(offset, width),
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match offset {
            Self::MC_BIOS_REQ if value & 1 << 31 != 0 => {
                // The PCU locks the MPLL at the requested ratio at once and
                // reports it in MC_BIOS_DATA.
                let ratio = value & 0xf;
                self.dram.store(offset, width, value & !(1 << 31));
                let data = self.dram.load(Self::MC_BIOS_DATA, Width::B4);
                self.dram
                    .store(Self::MC_BIOS_DATA, Width::B4, data & !0xff | ratio);
            }
            _ => self.dram.write(offset, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.dram.name(offset)
    }
}

/// The PCH Reset Control register at port CF9h. A rising edge on RST_CPU
/// (bit 2) triggers a reset: SYS_RST (bit 1) selects a platform reset,
/// otherwise CPU INIT#.
#[derive(Device, Default)]
pub struct ResetControl {
    #[reg(0, mask = 0x0e, write = Self::written)]
    pub value: Reg<u8>,
    requested: Option<ResetKind>,
}

impl ResetControl {
    pub fn take_reset(&mut self) -> Option<ResetKind> {
        self.requested.take()
    }

    fn written(&mut self, old: u8) {
        let new = self.value.get();
        if old & 0x04 == 0 && new & 0x04 != 0 {
            self.requested = Some(if new & 0x02 != 0 {
                ResetKind::Platform
            } else {
                ResetKind::CpuInit
            });
        }
    }
}

/// Sandy Bridge system agent with a Cougar Point PCH.
pub struct SandyBridge {
    pub host: HostBridge,
    pub mchbar: Mchbar,
    pub dmibar: Latch<0x1000>,
    pub epbar: Latch<0x1000>,
    pub hpet: Hpet,
    /// Graphics MMIO and GTT (GTTMMADR, 4 MiB).
    pub igd_mmio: SnbIgd,
    /// VT-d engine for the IGD (GFXVTBAR).
    pub gfxvt: VtdEngine,
    /// VT-d engine for all other devices (VTVC0BAR).
    pub vtvc0: VtdEngine,
    pub reset_control: ResetControl,
    pub ich: IchSouthbridge,
    /// By which the last access was decoded.
    map: MemoryMap,
    /// What moved since the machine last asked.
    moved: Moved,
}

impl Deref for SandyBridge {
    type Target = IchSouthbridge;
    fn deref(&self) -> &Self::Target {
        &self.ich
    }
}

impl DerefMut for SandyBridge {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.ich
    }
}

/// What decides whether a memory address reaches registers of the processor,
/// DRAM, or the PCH. As long as it is the same, so are the answers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct MemoryMap {
    mchbar: Option<u64>,
    dmibar: Option<u64>,
    epbar: Option<u64>,
    pciexbar: u64,
    gttmmadr: Option<u64>,
    hpet: Option<u64>,
    gfxvtbar: Option<u64>,
    vtvc0bar: Option<u64>,
    dram: LowDram,
    /// The end of the DRAM above 4 GiB.
    high_dram: u64,
}

/// What is at an address, and where in it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reached {
    Mchbar(u64),
    Dmibar(u64),
    Epbar(u64),
    Config(Bdf, u64),
    Graphics(u64),
    Hpet(u64),
    Gfxvt(u64),
    Vtvc0(u64),
    Dram,
    Pch,
}

impl MemoryMap {
    fn find(&self, addr: u64, access: Access) -> Reached {
        let window = |base: Option<u64>, len| within(addr, base?, len);
        if let Some(offset) = window(self.mchbar, Mchbar::LEN) {
            Reached::Mchbar(offset)
        } else if let Some(offset) = window(self.dmibar, 0x1000) {
            Reached::Dmibar(offset)
        } else if let Some(offset) = window(self.epbar, 0x1000) {
            Reached::Epbar(offset)
        } else if let Some((bdf, register)) = decode_pciexbar(addr, self.pciexbar, 0x7f_ffff_ffff) {
            Reached::Config(bdf, register)
        } else if let Some(offset) = window(self.gttmmadr, IGD_MMIO_LEN) {
            Reached::Graphics(offset)
        } else if let Some(offset) = window(self.hpet, Hpet::LEN) {
            Reached::Hpet(offset)
        } else if let Some(offset) = window(self.gfxvtbar, vtd::LEN) {
            Reached::Gfxvt(offset)
        } else if let Some(offset) = window(self.vtvc0bar, vtd::LEN) {
            Reached::Vtvc0(offset)
        } else if (GIB4..self.high_dram).contains(&addr) || self.dram.reaches(addr, access) {
            Reached::Dram
        } else {
            Reached::Pch
        }
    }
}

/// Where DMA reaches DRAM, by datasheet 324803 (2.3.2.4 and 2.3.4): up to TSEG
/// or the protected range before it, but not in the legacy video memory, and
/// above 4 GiB. SMRAMC and the PAM registers are for processors only.
#[derive(Clone, Copy)]
struct Dma {
    low_end: u64,
    high_end: u64,
}

impl DmaTranslator for Dma {
    fn translate(&self, _memory: &dyn Memory, addr: u64, _write: bool) -> Option<u64> {
        let low = addr < self.low_end && !(0xa_0000..0xc_0000).contains(&addr);
        (low || (GIB4..self.high_end).contains(&addr)).then_some(addr)
    }

    fn refused(&self, addr: u64, len: usize) -> Refused {
        Refused::NotMemory { addr, len }
    }
}

/// DMA through the VT-d engine in front of the requester, if it does
/// anything, and then the host bridge.
struct Remapped {
    host: Dma,
    gfx: Option<VtdSource>,
    pch: Option<VtdSource>,
}

impl RequesterDma for Remapped {
    fn translate(
        &self,
        requester: Bdf,
        memory: &dyn Memory,
        iova: u64,
        write: bool,
    ) -> Result<u64, Refused> {
        let engine = if requester == IGD {
            &self.gfx
        } else {
            &self.pch
        };
        let addr = match engine {
            Some(engine) => engine
                .translate(requester, memory, iova, write)
                .ok_or(Refused::Untranslated { addr: iova, len: 1 })?,
            None => iova,
        };
        RequesterDma::translate(&self.host, requester, memory, addr, write)
    }
}

const IGD_MMIO_LEN: u64 = snb_igd::MMIO_LEN;
const RESET_CONTROL: u16 = 0xcf9;
/// DMI Link Status (DMIBAR): negotiated width (bits 9:4) and speed (3:0).
const DMILSTS: u64 = 0x8a;

impl SandyBridge {
    pub fn new(
        flash: Vec<u8>,
        ids: PlatformIds,
        panel_edid: [u8; 128],
        functions: impl IntoIterator<Item = (Bdf, Identity)>,
        clock: Clock,
    ) -> Self {
        let mut chipset = Self {
            host: HostBridge::new(ids.host, ids.capabilities),
            mchbar: Mchbar::new(),
            dmibar: Latch::default(),
            epbar: Latch::default(),
            hpet: Hpet::intel_pch(clock.clone()),
            igd_mmio: SnbIgd::new(panel_edid),
            gfxvt: VtdEngine::new(EngineCaps::SANDY_BRIDGE_GFX),
            vtvc0: VtdEngine::new(EngineCaps::SANDY_BRIDGE_PCH),
            reset_control: ResetControl::default(),
            ich: IchSouthbridge::new(flash, ids.lpc, functions, IchGeneration::Pch6, clock),
            map: MemoryMap::default(),
            moved: Moved::Memory,
        };
        let mei = Heci::new("mei mmio", ids.mei, MeFirmware::Me7);
        chipset.ich.attach_pci_endpoint(MEI, Box::new(mei));
        chipset.configure();
        chipset
    }

    fn configure(&mut self) {
        // IGD (00:02.0): 64-bit GTTMMADR (4 MiB), 64-bit prefetchable GMADR
        // (256 MiB), and a 64-byte I/O BAR.
        if let Some(igd) = self.ich.functions.get_mut(&IGD) {
            igd.header.set_mmio64_bar(0, IGD_MMIO_LEN as u32, false);
            igd.header.set_mmio64_bar(2, 256 << 20, true);
            igd.header.set_io_bar(4, 64);
            igd.header.set_unused_bar(5);
        }
        // DMI link status: trained x4 at 5 GT/s, as on the X220.
        self.dmibar.write(DMILSTS, Width::B2, 0x0042);
    }

    /// Pre-programs the memory map for a direct kernel boot without running
    /// firmware raminit: `ram_mb` of DRAM on channel 0, PAM0..6 to DRAM.
    pub fn enable_direct_ram(&mut self, ram_mb: u16) {
        let clamped_mb = ram_mb.min(4095);
        let size = u32::from(clamped_mb);
        self.mchbar
            .dram
            .store(Mchbar::MAD_DIMM_CH0, Width::B4, u64::from(size / 256));
        self.host.tolud.set(size << 20);
        self.host.touud.set(0);
        for reg in [
            &mut self.host.bdsm,
            &mut self.host.bgsm,
            &mut self.host.tsegmb,
        ] {
            reg.set(size << 20);
        }
        for pam in &mut self.host.pam {
            pam.set(0x33);
        }
        self.ich.ram.grow(usize::from(clamped_mb) * MIB);
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        let label = format!("pci {bdf}");
        if register >= 0x100 {
            let label = format!("{label} (extended)");
            return Hit::new(&mut self.ich.absent, register, label);
        }
        match bdf {
            HOST_BRIDGE => Hit::new(&mut self.host, register, label),
            // PEG ports are fused off on this processor.
            PEG => Hit::new(&mut self.ich.absent, register, format!("{label} (absent)")),
            IGD if !self.host.igd_enabled() => Hit::new(
                &mut self.ich.absent,
                register,
                format!("{label} (disabled)"),
            ),
            // The IGD mirrors GGC at 50h.
            IGD if (0x50..0x52).contains(&register) => {
                Hit::new(&mut self.host, register, label).rom()
            }
            _ => self.ich.config_southbridge(bdf, register),
        }
    }

    /// A VT-d engine BAR, while MCHBAR is decoded and the BAR is enabled.
    fn vtd_bar(&self, register: u64) -> Option<u64> {
        let bar = self.mchbar.dram.load(register, Width::B8);
        (self.host.mchbar.get() & 1 != 0 && bar & 1 != 0).then_some(bar & 0x7f_ffff_f000)
    }

    /// Where the DRAM below 4 GiB ends.
    fn low_dram_end(&self) -> u64 {
        self.host.tolud_bytes().min(self.mchbar.dram_bytes())
    }

    /// Where the DRAM above 4 GiB ends, the remap window included. 0 if there
    /// is none.
    fn high_dram_end(&self) -> u64 {
        let installed = self.mchbar.dram_bytes();
        let end = self.host.touud_bytes().min(GIB4 + installed);
        if installed > 0 && end > GIB4 { end } else { 0 }
    }

    fn dma(&self) -> Dma {
        Dma {
            low_end: self.host.low_dma_end().min(self.low_dram_end()),
            high_end: self.high_dram_end(),
        }
    }

    /// Backs all DRAM at once, so that it is not copied as its map grows.
    fn back_dram(&mut self) {
        let end = self.high_dram_end().max(self.low_dram_end());
        self.ich.ram.grow(end as usize);
    }

    /// The map now. Every decode comes through here, so that none can use
    /// another map than the one that [`moved`](Chipset::moved) knows of.
    fn current_map(&mut self) -> MemoryMap {
        let map = self.memory_map();
        if map != self.map {
            self.map = map;
            self.moved = Moved::Memory;
        }
        map
    }

    fn memory_map(&mut self) -> MemoryMap {
        let window =
            |base: u64, len: u64| (base & 1 != 0).then_some(base & 0x7f_ffff_ffff & !(len - 1));
        let host = &self.host;
        MemoryMap {
            mchbar: window(host.mchbar.get(), Mchbar::LEN),
            dmibar: window(host.dmibar.get(), 0x1000),
            epbar: window(host.epbar.get(), 0x1000),
            pciexbar: host.pciexbar.get(),
            gttmmadr: self
                .ich
                .functions
                .get(&IGD)
                .filter(|_| host.igd_enabled())
                .and_then(|igd| igd.header.mmio64_base(0)),
            hpet: self.ich.hpet_base(),
            gfxvtbar: self.vtd_bar(Mchbar::GFXVTBAR),
            vtvc0bar: self.vtd_bar(Mchbar::VTVC0BAR),
            dram: LowDram {
                top: self.low_dram_end(),
                tseg: self.host.tseg_range(),
                smramc: self.host.smramc.get(),
                pam: self.host.pam.each_ref().map(|pam| pam.get()),
            },
            high_dram: self.high_dram_end(),
        }
    }
}

impl Chipset for SandyBridge {
    const TICK_REMAPS_DEVICES: bool = false;

    fn ram(&mut self) -> &mut Ram {
        &mut self.ich.ram
    }

    fn rom_revision(&self) -> u64 {
        self.ich.flash.revision()
    }

    fn moved(&mut self) -> Moved {
        self.current_map();
        std::mem::replace(&mut self.moved, Moved::Nothing)
    }

    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        match self.current_map().find(addr, access) {
            Reached::Dram => {
                self.back_dram();
                self.ich.ram.load(addr as usize, buf)
            }
            Reached::Pch => match self.ich.flash_offset(addr) {
                Some(offset) => self.ich.flash.peek_bios(offset, buf),
                None => 0,
            },
            _ => 0,
        }
    }

    fn tick(&mut self) {
        self.back_dram();
        let legacy_irq0 = self.hpet.legacy_irq0();
        if legacy_irq0.is_none() {
            // Not in legacy replacement mode: the timers interrupt through
            // the IOAPIC pins they are routed to.
            self.hpet.tick(&mut self.ich.ioapic);
        }
        self.gfxvt.service(&mut self.ich.ram);
        self.vtvc0.service(&mut self.ich.ram);
        let dma = Remapped {
            host: self.dma(),
            gfx: self.gfxvt.source(),
            pch: self.vtvc0.source(),
        };
        self.ich.tick_with_hpet(legacy_irq0, Some(&dma));
        self.gfxvt.collect();
        self.vtvc0.collect();
    }

    fn interrupt_pending(&mut self) -> bool {
        self.interrupt_pending_for(0)
    }

    fn interrupt_pending_for(&mut self, apic_id: u32) -> bool {
        // The I/O APIC is in the scope of the PCH engine.
        let Some(remapper) = self.vtvc0.interrupt_remapper() else {
            return self.ich.interrupt_pending_with(apic_id, |_, rte| {
                IoApic::rte_matches_apic(rte, apic_id).then_some(rte as u8)
            });
        };
        let source = self.ich.lpc.ibdf.get();
        self.ich.interrupt_pending_with(apic_id, |ram, rte| {
            remapper.ioapic_vector_for(ram, source, rte, apic_id)
        })
    }

    fn interrupt_held_back(&self) -> bool {
        self.vtvc0.interrupt_remapper().is_some() && self.ich.ioapic.requesting()
    }

    fn take_smi(&mut self) -> bool {
        self.ich.take_smi()
    }

    fn take_reset(&mut self) -> Option<ResetKind> {
        self.reset_control
            .take_reset()
            .or_else(|| self.ich.take_reset())
    }

    fn warm_reset(&mut self) {
        let skpad = self.host.skpad.get();
        self.host.platform_reset();
        self.host.skpad.set(skpad);
        self.mchbar.warm_reset();
        self.dmibar.reset();
        self.epbar.reset();
        self.hpet.reset();
        self.igd_mmio.reset();
        self.gfxvt.reset();
        self.vtvc0.reset();
        self.reset_control.reset();
        self.ich.warm_reset();
        self.configure();
    }

    fn eoi(&mut self, vector: u8) {
        // Also with interrupt remapping, the I/O APIC compares the vector
        // with its redirection entries. Software has to program the vector
        // of the remapping table there too, or use the EOI register (VT-d
        // specification, 5.5.1).
        self.ich.ioapic.eoi(vector);
    }

    fn summary(&self) -> Vec<String> {
        let mut lines = self.gfxvt.summary("gfxvt");
        lines.extend(self.vtvc0.summary("vtvc0"));
        lines
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.acknowledge_interrupt_for(0)
    }

    fn acknowledge_interrupt_for(&mut self, apic_id: u32) -> u8 {
        let Some(remapper) = self.vtvc0.interrupt_remapper() else {
            return self.ich.acknowledge_interrupt_with(|_, rte| {
                IoApic::rte_matches_apic(rte, apic_id).then_some(rte as u8)
            });
        };
        let source = self.ich.lpc.ibdf.get();
        self.ich.acknowledge_interrupt_with(|ram, rte| {
            remapper.ioapic_vector_for(ram, source, rte, apic_id)
        })
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        // SPI checks SMM_BWP when starting a cycle. The previous access
        // may have come from another processor or before an SMI or RSM.
        if let crate::ich::IchSpi::Pch(spi) = &self.ich.spi {
            spi.set_in_smm(access.smm);
        }
        let map = self.current_map();
        Some(match map.find(addr, access) {
            Reached::Mchbar(offset) => Hit::new(&mut self.mchbar, offset, "mchbar"),
            Reached::Dmibar(offset) => Hit::new(&mut self.dmibar, offset, "dmibar"),
            Reached::Epbar(offset) => Hit::new(&mut self.epbar, offset, "epbar"),
            Reached::Config(bdf, register) => {
                if access.write {
                    self.moved = self.moved.max(Moved::Devices);
                }
                self.config(bdf, register)
            }
            Reached::Graphics(offset) => Hit::new(&mut self.igd_mmio, offset, "igd"),
            Reached::Hpet(offset) => Hit::new(&mut self.hpet, offset, "hpet"),
            Reached::Gfxvt(offset) => Hit::new(&mut self.gfxvt, offset, "gfxvt"),
            Reached::Vtvc0(offset) => Hit::new(&mut self.vtvc0, offset, "vtvc0"),
            Reached::Dram => {
                self.back_dram();
                self.ich.ram_hit(addr, addr, [map.hpet])
            }
            // Never the GMA950 that the ICH also decodes: the IGD is above.
            Reached::Pch => {
                let hit = self.ich.decode_mmio_without_igd(addr)?;
                if access.write && hit.kind != HitKind::Rom {
                    self.moved = self.moved.max(Moved::Devices);
                }
                hit
            }
        })
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        // This can be a read too. Few of those come between two writes.
        self.moved = self.moved.max(Moved::Devices);
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.ich.config_address, 0, "pci address").quiet());
        }
        if (ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port) {
            let (bdf, register) = self.ich.config_address.target(port)?;
            return Some(self.config(bdf, register));
        }
        if port == RESET_CONTROL && width == Width::B1 {
            return Some(Hit::new(&mut self.reset_control, 0, "rst_cnt"));
        }
        if self.host.igd_enabled()
            && let Some(igd) = self.ich.functions.get(&IGD)
            && igd.header.command.get() & 1 != 0
        {
            let raw = igd.header.bar[4].get();
            if raw & 1 != 0 {
                let base = u64::from(raw & 0xffc0);
                if base != 0
                    && let Some(offset) = within(u64::from(port), base, 8)
                {
                    return Some(Hit::new(
                        &mut self.igd_mmio,
                        snb_igd::IO_INDEX + offset,
                        "igd io",
                    ));
                }
            }
        }
        self.ich.decode_port_without_igd(port)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(device: u16, class: u32) -> Identity {
        Identity {
            vendor: 0x8086,
            device,
            revision: 0,
            class,
            header_type: 0,
        }
    }

    fn chipset() -> SandyBridge {
        SandyBridge::new(
            vec![0; 0x1000],
            PlatformIds {
                host: id(0x0104, 0x06_00_00),
                capabilities: Capabilities::SANDY_BRIDGE,
                lpc: id(0x1c4f, 0x06_01_00),
                mei: id(0x1c3a, 0x07_80_00),
            },
            [0; 128],
            [(IGD, id(0x0126, 0x03_00_00))],
            Clock::new(),
        )
    }

    /// Writes a counter to 0x200 on every tick its DMA gets through.
    struct DmaEndpoint {
        pci: femu_pci::PcieFunction,
        bus: femu_bus::DmaBus,
        written: u32,
    }

    impl femu_pci::PciEndpoint for DmaEndpoint {
        fn label(&self) -> &'static str {
            "dma"
        }
        fn config(&self) -> &Header {
            &self.pci.header
        }
        fn config_mut(&mut self) -> &mut dyn Device {
            &mut self.pci
        }
        fn tick(&mut self, dma: &mut femu_pci::PciDma<'_>) {
            if self
                .bus
                .view(dma)
                .write_u32("ring", 0x200, 4, self.written + 1)
            {
                self.written += 1;
            }
        }
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
    }

    #[test]
    fn vtd_bars_decode_and_pmrs_block_pch_dma() {
        const SATA: Bdf = Bdf::new(0, 0x1f, 2);
        let access = |write| Access {
            write,
            fetch: false,
            smm: false,
        };
        let mut sb = chipset();
        sb.enable_direct_ram(256);
        let mut pci = femu_pci::PcieFunction::new(id(0x1c03, 0x01_06_01));
        pci.header.command.set(femu_pci::CMD_BUS_MASTER);
        sb.ich.attach_pci_endpoint(
            SATA,
            Box::new(DmaEndpoint {
                pci,
                bus: femu_bus::DmaBus::default(),
                written: 0,
            }),
        );

        assert!(sb.memory(0xfed9_1000, access(false)).is_none());
        sb.host.mchbar.set(0xfed1_0001);
        sb.mchbar.write(Mchbar::GFXVTBAR, Width::B8, 0xfed9_0001);
        sb.mchbar.write(Mchbar::VTVC0BAR, Width::B8, 0xfed9_1001);
        for (base, label) in [(0xfed9_0000, "gfxvt"), (0xfed9_1000, "vtvc0")] {
            let hit = sb.memory(base, access(false)).expect("engine decodes");
            assert_eq!(hit.label, label);
            assert_eq!(hit.device.read(hit.offset, Width::B4), 0x10, "VER");
        }

        let ring = |sb: &SandyBridge| {
            let mut bytes = [0u8; 4];
            sb.ich.ram.load(0x200, &mut bytes);
            u32::from_le_bytes(bytes)
        };
        sb.tick();
        assert_eq!(ring(&sb), 1);

        // Protect 0..2 MiB from the PCH devices.
        let mut write = |offset: u64, value: u64| {
            let hit = sb.memory(0xfed9_1000 + offset, access(true)).unwrap();
            hit.device.write(hit.offset, Width::B4, value);
        };
        write(0x68, 0);
        write(0x6c, 0);
        write(0x64, 1 << 31);
        sb.tick();
        assert_eq!(ring(&sb), 1, "blocked");
        assert!(matches!(
            sb.vtvc0.refused[..],
            [vtd::Refusal::Protected {
                source: 0xfa,
                address: 0x200,
                write: true
            }]
        ));

        sb.warm_reset();
        assert!(!sb.vtvc0.protecting());
    }

    #[test]
    fn ioapic_interrupts_go_to_their_destination() {
        let mut sb = chipset();
        // Pin 10: edge, vector 0x51, physical destination APIC 3.
        let rte: u64 = 3 << 56 | 0x51;
        sb.ich.ioapic.write(0x00, Width::B1, 0x10 + 10 * 2);
        sb.ich.ioapic.write(0x10, Width::B4, rte & 0xffff_ffff);
        sb.ich.ioapic.write(0x00, Width::B1, 0x10 + 10 * 2 + 1);
        sb.ich.ioapic.write(0x10, Width::B4, rte >> 32);
        sb.ich.ioapic.raise(10);
        assert!(!sb.interrupt_pending(), "not for the BSP");
        assert!(sb.interrupt_pending_for(3));
        assert_eq!(sb.acknowledge_interrupt_for(3), 0x51);
        assert!(!sb.interrupt_pending_for(3));
    }

    #[test]
    fn remapped_ioapic_interrupts_follow_the_remapping_table() {
        let access = Access {
            write: true,
            fetch: false,
            smm: false,
        };
        let mut sb = chipset();
        sb.enable_direct_ram(256);
        sb.host.mchbar.set(0xfed1_0001);
        sb.mchbar.write(Mchbar::VTVC0BAR, Width::B8, 0xfed9_1001);
        // As coreboot programs it, and the IRTE checks it.
        sb.ich.lpc.ibdf.set(0xfaf8);
        let put = |sb: &mut SandyBridge, address: usize, value: u64| {
            sb.ich.ram.store(address, &value.to_le_bytes());
        };
        // IRTE 5: vector 0x41, level, from IOAPIC FA:1F.0 only.
        put(&mut sb, 0x10050, 0x41 << 16 | 1 << 4 | 1);
        put(&mut sb, 0x10058, 1 << 18 | 0xfaf8);
        let vtd = |sb: &mut SandyBridge, offset: u64, width: Width, value: u64| {
            let hit = sb.memory(0xfed9_1000 + offset, access).unwrap();
            hit.device.write(hit.offset, width, value);
        };
        vtd(&mut sb, 0xb8, Width::B8, 0x10000 | 3);
        vtd(&mut sb, 0x18, Width::B4, 1 << 24);
        vtd(&mut sb, 0x18, Width::B4, 1 << 25);

        // Pin 9: remappable, index 5, level, vector field = pin.
        let rte: u64 = 1 << 48 | 5 << 49 | 1 << 15 | 9;
        sb.ich.ioapic.write(0x00, Width::B1, 0x10 + 9 * 2);
        sb.ich.ioapic.write(0x10, Width::B4, rte & 0xffff_ffff);
        sb.ich.ioapic.write(0x00, Width::B1, 0x10 + 9 * 2 + 1);
        sb.ich.ioapic.write(0x10, Width::B4, rte >> 32);
        assert_eq!(sb.ich.ioapic.redirection[9], rte, "bits 55:48 are writable");

        sb.ich.ioapic.set_level(9, true);
        assert!(!sb.interrupt_pending_for(1), "for APIC 0 only");
        assert!(sb.interrupt_pending());
        assert!(sb.interrupt_held_back());
        assert_eq!(sb.acknowledge_interrupt(), 0x41);
        assert!(!sb.interrupt_pending(), "in service");
        sb.eoi(0x41);
        assert!(
            !sb.interrupt_pending(),
            "the redirection entry has vector 9"
        );
        sb.ich.ioapic.write(0x40, Width::B4, 9);
        assert!(sb.interrupt_pending(), "the level is still high");

        // Linux spreads its interrupts: the vector is the one of APIC 2.
        put(&mut sb, 0x10050, 2 << 40 | 0x41 << 16 | 1 << 4 | 1);
        assert!(!sb.interrupt_pending());
        assert!(sb.interrupt_pending_for(2));
        assert_eq!(sb.acknowledge_interrupt_for(2), 0x41);
        sb.ich.ioapic.write(0x40, Width::B4, 9);

        // An IRTE for another requester blocks the interrupt.
        put(&mut sb, 0x10058, 1 << 18 | 0xf0f8);
        assert!(!sb.interrupt_pending());
        assert!(sb.interrupt_held_back(), "a RAM write could let it through");
        assert!(sb.summary().iter().any(|l| l.contains("fault reason 0x26")));
    }

    #[test]
    fn lpc_bios_control_gates_pch_flash_cycles() {
        use crate::ich::LPC;
        use femu_spi::{BIOS_CNTL_BWE, BIOS_CNTL_SMM_BWP};

        let mut sb = chipset();
        sb.ich.lpc.rcba.set(0xfed1_c001);
        // HSFC: one-byte program or sector erase with FGO set.
        const PROGRAM: u64 = 5;
        const ERASE: u64 = 7;
        let smm_only = BIOS_CNTL_BWE | BIOS_CNTL_SMM_BWP;
        for (control, smm, cycle, expected) in [
            (0, false, ERASE, 0),
            (BIOS_CNTL_BWE, false, ERASE, 0xff),
            (smm_only, false, PROGRAM, 0xff),
            (smm_only, true, PROGRAM, 0),
            (smm_only, false, ERASE, 0),
        ] {
            let hit = sb.config(LPC, 0xdc);
            hit.device.write(hit.offset, Width::B1, control.into());
            let write = Access {
                write: true,
                fetch: false,
                smm,
            };
            for (addr, width, value) in [
                (0xfed1_f808, Width::B4, 0),
                (0xfed1_f810, Width::B1, 0),
                (0xfed1_f806, Width::B2, cycle),
            ] {
                let hit = sb.memory(addr, write).unwrap();
                hit.device.write(hit.offset, width, value);
            }
            assert_eq!(sb.ich.flash.read(0, Width::B1), expected);
        }
    }

    #[test]
    fn direct_ram_does_not_decode_above_4g() {
        let mut sb = chipset();
        sb.enable_direct_ram(256);
        let read = Access {
            write: false,
            fetch: false,
            smm: false,
        };
        assert!(sb.memory(0x1000, read).is_some());
        assert!(sb.memory(GIB4, read).is_none());
        assert_eq!(sb.ich.ram.len(), 256 << 20);
    }

    #[test]
    fn dma_ends_before_tseg_and_what_protects_it() {
        let mut sb = chipset();
        // 256 MiB, with 8 MiB of TSEG before 8 MiB of stolen memory.
        sb.enable_direct_ram(256);
        sb.host.tsegmb.set(240 << 20);
        sb.host.bgsm.set(248 << 20);
        // For processors, SMRAM is open and the PAM area is not DRAM.
        sb.host
            .smramc
            .modify(SMRAMC::G_SMRAME::SET + SMRAMC::D_OPEN::SET);
        sb.host.pam = Default::default();
        sb.host.touud.set(GIB4 + (1 << 20));
        let reaches = |sb: &SandyBridge, addr| {
            let dma = sb.dma();
            DmaTranslator::translate(&dma, &Ram::new(0), addr, true) == Some(addr)
        };
        for (first, end) in [
            (0, 0xa_0000),
            (0xc_0000, 240 << 20),
            (GIB4, GIB4 + (1 << 20)),
        ] {
            assert!(reaches(&sb, first) && reaches(&sb, end - 1), "{first:#x}");
            assert!(!reaches(&sb, end), "{end:#x}");
        }
        assert!(!reaches(&sb, 0xb_ffff) && !reaches(&sb, GIB4 - 1));
        // 4 MiB of protected range.
        sb.host.dpr.write(DPR::ENABLE::SET + DPR::SIZE_MIB.val(4));
        assert!(reaches(&sb, (236 << 20) - 1) && !reaches(&sb, 236 << 20));
        let locked = DPR::ENABLE::SET + DPR::SIZE_MIB.val(4) + DPR::LOCK::SET;
        sb.host.write(0x5c, Width::B4, locked.value.into());
        sb.host.write(0x5c, Width::B4, 0);
        assert!(!reaches(&sb, 236 << 20));
    }

    #[test]
    fn touud_can_be_past_32_gib() {
        let mut sb = chipset();
        // 32 GiB, of which 1 GiB is remapped to the end.
        sb.mchbar
            .dram
            .store(Mchbar::MAD_DIMM_CH0, Width::B4, 32 * 4);
        sb.host.touud.set(33 << 30);
        assert_eq!(sb.memory_map().high_dram, 33 << 30);
    }

    #[test]
    fn pciexbar_supports_64m_alignment_and_rejects_reserved() {
        let mut sb = chipset();
        let read = Access {
            write: false,
            fetch: false,
            smm: false,
        };
        // 64 MiB window (bits 2:1 = 2) at 0xf400_0000 (not 256 MiB aligned).
        sb.host.pciexbar.set(0xf400_0000 | 2 << 1 | 1);
        let hit = sb.memory(0xf400_0000, read).expect("host bridge via ECAM");
        assert_eq!(hit.device.read(hit.offset, Width::B2), 0x8086);

        // Reserved length encoding 3 must not decode.
        sb.host.pciexbar.set(0xf400_0000 | 3 << 1 | 1);
        assert!(sb.memory(0xf400_0000, read).is_none());
    }

    #[test]
    fn cf9_distinguishes_soft_and_platform_resets() {
        let mut sb = chipset();
        // Soft reset (SYS_RST=0, RST_CPU=1): CPU INIT#.
        sb.reset_control.write(0, Width::B1, 0x04);
        assert_eq!(sb.take_reset(), Some(ResetKind::CpuInit));
        // Writing bit 2 again without a rising edge does not retrigger.
        sb.reset_control.write(0, Width::B1, 0x06);
        assert_eq!(sb.take_reset(), None);
        // Clear bit 2, then rising edge with SYS_RST=1 -> Platform reset.
        sb.reset_control.write(0, Width::B1, 0x02);
        sb.reset_control.write(0, Width::B1, 0x06);
        assert_eq!(sb.take_reset(), Some(ResetKind::Platform));
    }

    #[test]
    fn hptc_selects_hpet_slot_and_deven_gates_igd() {
        let mut sb = chipset();
        let read = Access {
            write: false,
            fetch: false,
            smm: false,
        };
        // HPTC enable + slot 2 -> 0xFED0_2000.
        sb.ich.rcba.write(0x3404, Width::B1, 0x82);
        assert!(sb.memory(Hpet::BASE, read).is_none());
        let hit = sb.memory(Hpet::BASE + 0x2000, read).expect("hpet slot 2");
        assert_eq!(hit.label, "hpet");

        // Clearing DEVEN.D2EN hides IGD from config space.
        let hit = sb.config(IGD, 0);
        assert_eq!(hit.device.read(hit.offset, Width::B2), 0x8086);
        let deven = sb.host.deven.get();
        sb.host.deven.set(deven & !(1 << 4));
        let hit = sb.config(IGD, 0);
        assert_eq!(hit.device.read(hit.offset, Width::B2), 0xffff);
    }

    #[test]
    fn only_registers_that_decode_addresses_move_anything() {
        let mut sb = chipset();
        sb.enable_direct_ram(256);
        sb.host.mchbar.set(0xfed1_0001);
        sb.moved();
        let write = |sb: &mut SandyBridge, addr, value| {
            let access = Access {
                write: true,
                ..Access::default()
            };
            let hit = sb.memory(addr, access).unwrap();
            hit.device.write(hit.offset, Width::B4, value);
            sb.moved()
        };
        assert_eq!(write(&mut sb, 0xfed1_4800, 1), Moved::Nothing);

        // As over a reset: code is fetched under another map, and then a
        // write brings the first one back.
        let fetch = |sb: &mut SandyBridge| sb.peek(0xf_0000, Access::default(), &mut [0; 4]);
        let before = sb.host.pam;
        assert_eq!(fetch(&mut sb), 4);
        sb.host.pam = Default::default();
        assert_eq!(fetch(&mut sb), 0);
        sb.host.pam = before;
        assert_eq!(sb.moved(), Moved::Memory);

        sb.port(0xcf8, Width::B4);
        assert_eq!(sb.moved(), Moved::Devices);

        // MAD_DIMM_CH0: no DRAM.
        assert_eq!(write(&mut sb, 0xfed1_5004, 0), Moved::Memory);
    }
}
