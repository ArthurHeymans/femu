//! Intel Sandy Bridge system agent (2nd generation Core host bridge, DRAM
//! controller and integrated graphics) with a 6-series PCH (Cougar Point).
//!
//! Register layouts follow coreboot's `northbridge/intel/sandybridge`; reset
//! values of read-only capability registers were read from an i5-2540M on a
//! QM67 (ThinkPad X220).

use std::ops::{Deref, DerefMut};

use femu_bus::{Clock, Device, Hit, Latch, Reg, Width};
use femu_pc::{Access, Chipset, ResetKind};
use femu_pci::{Bdf, ConfigAddress, Header, Identity};

use crate::bd82x6x::{Hpet, MEI, Mei};
use crate::ich::{GIB4, HOST_BRIDGE, IGD, IchGeneration, IchSouthbridge, PEG, SMRAMC, within};
use crate::snb_dram::Dram;
use crate::snb_igd::{self, SnbIgd};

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
    #[reg(0x5c)]
    pub dpr: Reg<u32>,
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
    /// Top of Memory (bits 34:20).
    #[reg(0xa0, reset = 0x0000_0007_fff0_0000)]
    pub tom: Reg<u64>,
    /// Top of Upper Usable DRAM (bits 34:20).
    #[reg(0xa8, reset = 0x0000_0007_fff0_0000)]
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
}

impl HostBridge {
    fn new(identity: Identity) -> Self {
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
        };
        host.reset();
        host
    }

    fn smram_locked(&self) -> bool {
        self.smramc.is_set(SMRAMC::D_LCK)
    }

    fn smramc_written(&mut self, _old: u8) {
        if self.smramc.is_set(SMRAMC::D_LCK) {
            self.smramc.modify(SMRAMC::D_OPEN::CLEAR);
        }
    }

    const MIB_MASK: u64 = 0x7_fff0_0000;

    fn tolud_bytes(&self) -> u64 {
        u64::from(self.tolud.get()) & Self::MIB_MASK
    }

    fn touud_bytes(&self) -> u64 {
        self.touud.get() & Self::MIB_MASK
    }

    /// TSEG, from TSEGMB up to the GTT stolen memory.
    fn tseg_range(&self) -> Option<(u64, u64)> {
        let base = u64::from(self.tsegmb.get()) & Self::MIB_MASK;
        let top = u64::from(self.bgsm.get()) & Self::MIB_MASK;
        (base != 0 && base < top).then_some((base, top))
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

/// The PCH Reset Control register at port CF9h. Writing bit 2 resets the
/// platform; bits 1 and 3 choose how hard, which makes no difference here.
#[derive(Device, Default)]
pub struct ResetControl {
    #[reg(0, mask = 0x0e, write = Self::written)]
    pub value: Reg<u8>,
    requested: bool,
}

impl ResetControl {
    fn written(&mut self, _old: u8) {
        // RST_CPU (bit 2) is the trigger; the stored bits stay as written.
        self.requested |= self.value.get() & 0x04 != 0;
    }
}

/// Sandy Bridge system agent with a Cougar Point PCH.
pub struct SandyBridge {
    pub host: HostBridge,
    pub mchbar: Mchbar,
    pub dmibar: Latch<0x1000>,
    pub epbar: Latch<0x1000>,
    pub mei: Mei,
    pub hpet: Hpet,
    /// Graphics MMIO and GTT (GTTMMADR, 4 MiB).
    pub igd_mmio: SnbIgd,
    /// HECI MMIO registers (H_CB_WW, H_CSR, ME_CB_RW, ME_CSR_HA).
    pub mei_mmio: Latch<16>,
    pub reset_control: ResetControl,
    pub ich: IchSouthbridge,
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

const IGD_MMIO_LEN: u64 = snb_igd::MMIO_LEN;
const RESET_CONTROL: u16 = 0xcf9;
/// DMI Link Status (DMIBAR): negotiated width (bits 9:4) and speed (3:0).
const DMILSTS: u64 = 0x8a;

impl SandyBridge {
    pub fn new(
        flash: Vec<u8>,
        host: Identity,
        lpc: Identity,
        mei: Identity,
        panel_edid: [u8; 128],
        functions: impl IntoIterator<Item = (Bdf, Identity)>,
        clock: Clock,
    ) -> Self {
        let mut chipset = Self {
            host: HostBridge::new(host),
            mchbar: Mchbar::new(),
            dmibar: Latch::default(),
            epbar: Latch::default(),
            mei: Mei::new(mei),
            hpet: Hpet::new(clock.clone()),
            igd_mmio: SnbIgd::new(panel_edid),
            mei_mmio: Latch::default(),
            reset_control: ResetControl::default(),
            ich: IchSouthbridge::new(flash, lpc, functions, IchGeneration::Pch6, clock),
        };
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
        let size = u32::from(ram_mb);
        self.mchbar
            .dram
            .store(Mchbar::MAD_DIMM_CH0, Width::B4, u64::from(size / 256));
        self.host.tolud.set(size << 20);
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
        self.ich.ram.grow(usize::from(ram_mb) << 20);
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        let label = format!("pci {bdf}");
        if register >= 0x100 {
            let label = format!("{label} (extended)");
            return Hit::new(&mut self.ich.absent, register, label);
        }
        match bdf {
            HOST_BRIDGE => Hit::new(&mut self.host, register, label),
            MEI => Hit::new(&mut self.mei, register, label),
            // PEG ports are fused off on this processor.
            PEG => Hit::new(&mut self.ich.absent, register, format!("{label} (absent)")),
            // The IGD mirrors GGC at 50h.
            IGD if (0x50..0x52).contains(&register) => {
                Hit::new(&mut self.host, register, label).rom()
            }
            _ => self.ich.config_southbridge(bdf, register),
        }
    }

    fn ram_offset(&mut self, addr: u64, access: Access) -> Option<u64> {
        let dram = self.mchbar.dram_bytes();
        let touud = self.host.touud_bytes();
        let tolud = self.host.tolud_bytes();
        // Size the backing store once for the whole map, so it is not
        // copied as the map grows.
        let span = if touud > GIB4 && dram > 0 {
            touud
        } else {
            tolud.min(dram)
        };
        if dram > 0 {
            self.ich.ram.grow(span as usize);
        }
        if addr >= GIB4 {
            // Above 4 GiB up to TOUUD: plain DRAM (the remap window included).
            return (dram > 0 && addr < touud).then_some(addr);
        }
        let top = tolud.min(dram);
        let tseg = self.host.tseg_range();
        self.ich
            .resolve_ram_offset(addr, access, top, tseg, &self.host.smramc, &self.host.pam)
    }

    fn igd_mmio_base(&self) -> Option<u64> {
        let igd = self.ich.functions.get(&IGD)?;
        if igd.header.command.get() & 2 == 0 {
            return None;
        }
        let low = u64::from(igd.header.bar[0].get() & !0xf);
        let high = u64::from(igd.header.bar[1].get());
        let base = high << 32 | low;
        (base != 0).then_some(base)
    }

    fn mei_mmio_base(&self) -> Option<u64> {
        if self.mei.header.command.get() & 2 == 0 {
            return None;
        }
        let low = u64::from(self.mei.header.bar[0].get() & !0xf);
        let high = u64::from(self.mei.header.bar[1].get());
        let base = high << 32 | low;
        (base != 0).then_some(base)
    }
}

impl Chipset for SandyBridge {
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        if let Some(offset) = self.ram_offset(addr, access) {
            let source = &self.ich.ram.bytes().expect("RAM has bytes")[offset as usize..];
            let len = source.len().min(buf.len());
            buf[..len].copy_from_slice(&source[..len]);
            return len;
        }
        if let Some(offset) = self.ich.flash_offset(addr) {
            return self.ich.flash.peek_bios(offset, buf);
        }
        0
    }

    fn tick(&mut self) {
        self.ich.tick();
    }

    fn interrupt_pending(&mut self) -> bool {
        self.ich.interrupt_pending()
    }

    fn take_smi(&mut self) -> bool {
        self.ich.take_smi()
    }

    fn take_reset(&mut self) -> Option<ResetKind> {
        if std::mem::take(&mut self.reset_control.requested) {
            return Some(ResetKind::Platform);
        }
        self.ich.take_reset()
    }

    fn warm_reset(&mut self) {
        let skpad = self.host.skpad.get();
        self.host.reset();
        self.host.skpad.set(skpad);
        self.mchbar.warm_reset();
        self.dmibar.reset();
        self.epbar.reset();
        self.mei.reset();
        self.hpet.reset();
        self.igd_mmio.reset();
        self.mei_mmio.reset();
        self.reset_control.reset();
        self.ich.warm_reset();
        self.configure();
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.ich.acknowledge_interrupt()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        if let Some(offset) = self.ram_offset(addr, access) {
            return Some(Hit::new(&mut self.ich.ram, offset, "ram").quiet());
        }

        let enabled = |base: u64| base & 1 != 0;
        let window = |base: u64, len: u64| {
            enabled(base).then(|| within(addr, base & 0x7f_ffff_ffff & !(len - 1), len))?
        };
        if let Some(offset) = window(self.host.mchbar.get(), Mchbar::LEN) {
            return Some(Hit::new(&mut self.mchbar, offset, "mchbar"));
        }
        if let Some(offset) = window(self.host.dmibar.get(), 0x1000) {
            return Some(Hit::new(&mut self.dmibar, offset, "dmibar"));
        }
        if let Some(offset) = window(self.host.epbar.get(), 0x1000) {
            return Some(Hit::new(&mut self.epbar, offset, "epbar"));
        }

        let pciexbar = self.host.pciexbar.get();
        let size = 0x1000_0000u64 >> (pciexbar >> 1 & 3);
        let base = pciexbar & !(size - 1) & 0x7f_f000_0000;
        if enabled(pciexbar)
            && let Some(offset) = within(addr, base, size)
        {
            let bdf = Bdf::new(
                (offset >> 20) as u8,
                (offset >> 15 & 0x1f) as u8,
                (offset >> 12 & 7) as u8,
            );
            return Some(self.config(bdf, offset & 0xfff));
        }

        if let Some(base) = self.igd_mmio_base()
            && let Some(offset) = within(addr, base, IGD_MMIO_LEN)
        {
            return Some(Hit::new(&mut self.igd_mmio, offset, "igd"));
        }
        if let Some(base) = self.mei_mmio_base()
            && let Some(offset) = within(addr, base, 16)
        {
            return Some(Hit::new(&mut self.mei_mmio, offset, "mei mmio"));
        }
        // HPTC (RCBA 3404h) bit 7 enables the HPET at its default address.
        if self.ich.rcba.read(0x3404, Width::B1) & 0x80 != 0
            && let Some(offset) = within(addr, Hpet::BASE, Hpet::LEN)
        {
            return Some(Hit::new(&mut self.hpet, offset, "hpet"));
        }

        self.ich.decode_mmio(addr)
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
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
        self.ich.decode_port(port)
    }
}
