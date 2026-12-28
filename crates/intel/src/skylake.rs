//! Intel Skylake / Kaby Lake-U/R system agent (`00:00.0`) paired with a
//! [`SunrisePoint`] PCH.
//!
//! Register layouts follow coreboot's `soc/intel/skylake` and `fstart`'s
//! `driver-intel::skylake` modules.

use std::ops::{Deref, DerefMut};

use femu_bus::{Clock, Device, Hit, Latch, Ram, Reg, Width};
use femu_pc::{Access, Chipset, ResetKind};
use femu_pci::{Bdf, ConfigAddress, Header, Identity};

use crate::ich::{GIB4, HOST_BRIDGE, IGD, LowDram, SMRAMC, decode_pciexbar, within};
use crate::sandybridge::ResetControl;
use crate::skl_dram::Mchbar;
use crate::sunrise_point::SunrisePoint;

const MAX_AUTO_RAM: u64 = 16 << 30;

const RESET_CONTROL: u16 = 0xcf9;
const MCHBAR_LEN: u64 = 0x8000;
const DMIBAR_LEN: u64 = 0x1000;
const EPBAR_LEN: u64 = 0x1000;
const EDRAM_LEN: u64 = 0x4000;
const GDXC_LEN: u64 = 0x1000;
/// DMI Link Status (DMIBAR): negotiated width (bits 9:4) and speed (3:0).
const DMILSTS: u64 = 0x8a;

/// Host bridge configuration registers (`00:00.0`) for Skylake/Kaby Lake.
#[derive(Device)]
pub struct HostBridge {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[reg(0x40)]
    pub epbar: Reg<u64>,
    #[reg(0x48)]
    pub mchbar: Reg<u64>,
    /// GMCH Graphics Control: GMS (bits 15:8, 32 MiB units), GGMS (bits 7:6), LOCK (bit 0).
    #[reg(0x50, reset = 0x02c0, lock = self.ggc.get() & 1 != 0)]
    pub ggc: Reg<u16>,
    #[block(0x52, len = 2)]
    pub specific_52: Latch<2>,
    /// Device Enable (D0, IGD bit 4, D4 thermal bit 7, etc.).
    #[reg(0x54, reset = 0x0000_0091)]
    pub deven: Reg<u32>,
    #[reg(0x58, lock = self.pavpc.get() & (1 << 2) != 0)]
    pub pavpc: Reg<u32>,
    #[reg(0x5c, lock = self.dpr.get() & 1 != 0)]
    pub dpr: Reg<u32>,
    /// PCIe ECAM BAR (bit 0 = enable, bits 3:1 = length encoding).
    #[reg(0x60)]
    pub pciexbar: Reg<u64>,
    #[reg(0x68)]
    pub dmibar: Reg<u64>,
    #[reg(0x70, reset = 0x0000_007f_fff0_0000)]
    pub meseg_base: Reg<u64>,
    #[reg(0x78, lock = self.meseg_mask.get() & (1 << 10) != 0)]
    pub meseg_mask: Reg<u64>,
    #[reg(0x80)]
    pub pam: [Reg<u8>; 7],
    #[reg(0x87)]
    pub lac: Reg<u8>,
    #[reg(0x88, mask = 0x78, reset = 0x02, lock = self.smram_locked(), write = Self::smramc_written)]
    pub smramc: Reg<u8, SMRAMC::Register>,
    #[block(0x89, len = 7)]
    pub specific_89: Latch<7>,
    /// REMAP_BASE reset value (`ADDRESS` = 39-bit Skylake/KBL physical mask).
    #[reg(0x90, reset = 0x0000_007f_fff0_0000, lock = self.remapbase.get() & 1 != 0)]
    pub remapbase: Reg<u64>,
    #[reg(0x98, lock = self.remaplimit.get() & 1 != 0)]
    pub remaplimit: Reg<u64>,
    /// Top of Memory reset value (`ADDRESS` = 39-bit Skylake/KBL physical mask).
    #[reg(0xa0, reset = 0x0000_007f_fff0_0000, lock = self.tom.get() & 1 != 0)]
    pub tom: Reg<u64>,
    #[reg(0xa8, lock = self.touud.get() & 1 != 0)]
    pub touud: Reg<u64>,
    #[reg(0xb0, lock = self.bdsm.get() & 1 != 0)]
    pub bdsm: Reg<u32>,
    #[reg(0xb4, reset = 0x0010_0000, lock = self.bgsm.get() & 1 != 0)]
    pub bgsm: Reg<u32>,
    #[reg(0xb8, reset = 0x0010_0000, lock = self.tsegmb.get() & 1 != 0)]
    pub tsegmb: Reg<u32>,
    #[reg(0xbc, reset = 0x0010_0000, lock = self.tolud.get() & 1 != 0)]
    pub tolud: Reg<u32>,
    #[block(0xc0, len = 0x1c)]
    pub specific_c0: Latch<0x1c>,
    #[reg(0xdc)]
    pub skpad: Reg<u32>,
    #[reg(0xe0, ro, reset = 0x0110_0009)]
    pub capability: Reg<u32>,
    /// CAPID0_A: DDR4 supported, non-ECC.
    #[reg(0xe4, ro, reset = 0x2200_0106)]
    pub capid0_a: Reg<u32>,
    /// CAPID0_B: bit 3 enables DDR4 memory support.
    #[reg(0xe8, ro, reset = 0x0000_0008)]
    pub capid0_b: Reg<u32>,
    #[block(0xec, len = 0x14)]
    pub specific_ec: Latch<0x14>,
}

impl HostBridge {
    pub fn new(identity: Identity) -> Self {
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
        if self.smram_locked() {
            self.smramc.modify(SMRAMC::D_OPEN::CLEAR);
        }
    }

    fn igd_enabled(&self) -> bool {
        self.deven.get() & (1 << 4) != 0
    }

    fn d4_enabled(&self) -> bool {
        self.deven.get() & (1 << 7) != 0
    }
}

/// Device 4 (DPTF / SA thermal) BDF (`00:04.0`).
const SA_THERMAL: Bdf = Bdf::new(0, 0x04, 0);

/// Skylake/Kaby Lake host bridge paired with a Sunrise Point-LP PCH.
pub struct Skylake {
    pub host: HostBridge,
    pub mchbar: Mchbar,
    pub dmibar: Latch<0x1000>,
    pub epbar: Latch<0x1000>,
    pub edram: Latch<0x4000>,
    pub gdxc: Latch<0x1000>,
    pub pch: SunrisePoint,
    reset_control: ResetControl,
    last_reset_from_cf9: bool,
}

impl Deref for Skylake {
    type Target = SunrisePoint;
    fn deref(&self) -> &Self::Target {
        &self.pch
    }
}

impl DerefMut for Skylake {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.pch
    }
}

impl Skylake {
    #[expect(
        clippy::too_many_arguments,
        reason = "mirrors SandyBridge::new identity parameters"
    )]
    pub fn new(
        flash: Vec<u8>,
        host_id: Identity,
        lpc_id: Identity,
        pmc_id: Identity,
        smbus_id: Identity,
        spi_id: Identity,
        mei_id: Identity,
        extra_functions: impl IntoIterator<Item = (Bdf, Identity)>,
        clock: Clock,
    ) -> Self {
        let mut skylake = Self {
            host: HostBridge::new(host_id),
            mchbar: Mchbar::new(),
            dmibar: Latch::default(),
            epbar: Latch::default(),
            edram: Latch::default(),
            gdxc: Latch::default(),
            pch: SunrisePoint::new(
                flash,
                lpc_id,
                pmc_id,
                smbus_id,
                spi_id,
                mei_id,
                extra_functions,
                clock,
            ),
            reset_control: ResetControl::default(),
            last_reset_from_cf9: false,
        };
        // DMI link status: trained x4 at 8 GT/s (Gen3 OPI on SKL/KBL-U).
        skylake.dmibar.write(DMILSTS, Width::B2, 0x0043);
        skylake
    }

    /// Pre-programs the memory map for a direct kernel boot without running
    /// firmware raminit (mirrors `SandyBridge::enable_direct_ram`).
    pub fn enable_direct_ram(&mut self, mib: usize) {
        let clamped_mib = mib.min(4095);
        let size_gib = clamped_mib.div_ceil(1024).max(1) as u32;
        self.mchbar.set_mad_dimm_ch0(size_gib);
        let bytes = (clamped_mib as u32) << 20;
        self.host.tolud.set(bytes);
        self.host.touud.set(0);
        for reg in [
            &mut self.host.bdsm,
            &mut self.host.bgsm,
            &mut self.host.tsegmb,
        ] {
            reg.set(bytes);
        }
        for pam in &mut self.host.pam {
            pam.set(0x33);
        }
        self.pch.preprogram_boot_decodes();
        self.pch.ram.grow(clamped_mib << 20);
    }

    fn ram_offset(&mut self, addr: u64, access: Access) -> Option<u64> {
        let dram = self.mchbar.dram_bytes();
        if dram == 0 {
            return None;
        }
        let tolud = u64::from(self.host.tolud.get() & 0xfff0_0000);
        let touud = (self.host.touud.get() & 0x0000_007f_fff0_0000).min(GIB4.saturating_add(dram));
        if self.mchbar.mrc_done() {
            let span = if touud > GIB4 { touud } else { tolud.min(dram) }.min(MAX_AUTO_RAM);
            if span > 0 {
                self.pch.ram.grow(span as usize);
            }
        }
        let ram_len = self.pch.ram.len() as u64;
        if ram_len == 0 {
            return None;
        }
        if addr >= GIB4 {
            return (addr < touud && addr < ram_len).then_some(addr);
        }
        let top = tolud.min(dram).min(ram_len);
        if addr < top {
            let tseg = u64::from(self.host.tsegmb.get() & 0xfff0_0000);
            let bgsm = u64::from(self.host.bgsm.get() & 0xfff0_0000);
            let tseg_range = (tseg < bgsm).then_some((tseg, bgsm));
            let dram = LowDram {
                top,
                tseg: tseg_range,
                smramc: self.host.smramc.get(),
                pam: self.host.pam.each_ref().map(|pam| pam.get()),
            };
            return dram.reaches(addr, access).then_some(addr);
        }
        None
    }

    fn config(&mut self, bdf: Bdf, reg: u64) -> Hit<'_> {
        if bdf == HOST_BRIDGE {
            return Hit::new(&mut self.host, reg, "host_bridge");
        }
        if bdf == IGD && !self.host.igd_enabled() {
            return Hit::new(&mut self.pch.absent, reg, "igd_disabled").quiet();
        }
        if bdf == SA_THERMAL && !self.host.d4_enabled() {
            return Hit::new(&mut self.pch.absent, reg, "sa_thermal_disabled").quiet();
        }
        self.pch.config(bdf, reg)
    }

    fn ecam_decode(&self, addr: u64) -> Option<(Bdf, u64)> {
        decode_pciexbar(addr, self.host.pciexbar.get(), 0x0000_007f_ffff_ffff)
    }
}

impl Chipset for Skylake {
    fn ram(&mut self) -> &mut Ram {
        &mut self.pch.ram
    }

    fn rom_revision(&self) -> u64 {
        self.pch.spi_flash.revision()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        if let Some(off) = self.ram_offset(addr, access) {
            return Some(Hit::new(&mut self.pch.ram, off, "ram").ram());
        }
        let window = |base: u64, len: u64| {
            (base & 1 != 0).then(|| within(addr, base & 0x7f_ffff_ffff & !(len - 1), len))?
        };
        if let Some(off) = window(self.host.mchbar.get(), MCHBAR_LEN) {
            return Some(Hit::new(&mut self.mchbar, off, "mchbar"));
        }
        if let Some(off) = window(self.host.dmibar.get(), DMIBAR_LEN) {
            return Some(Hit::new(&mut self.dmibar, off, "dmibar"));
        }
        if let Some(off) = window(self.host.epbar.get(), EPBAR_LEN) {
            return Some(Hit::new(&mut self.epbar, off, "epbar"));
        }
        if let Some(base) = self.mchbar.edram_bar(EDRAM_LEN)
            && let Some(off) = within(addr, base, EDRAM_LEN)
        {
            return Some(Hit::new(&mut self.edram, off, "edram"));
        }
        if let Some(base) = self.mchbar.gdxc_bar(GDXC_LEN)
            && let Some(off) = within(addr, base, GDXC_LEN)
        {
            return Some(Hit::new(&mut self.gdxc, off, "gdxc"));
        }
        if let Some((bdf, reg)) = self.ecam_decode(addr) {
            return Some(self.config(bdf, reg));
        }
        self.pch.decode_mmio(addr, access, self.host.igd_enabled())
    }

    fn is_ecam_vendor_id(&self, addr: u64) -> bool {
        self.ecam_decode(addr).is_some_and(|(_, reg)| reg == 0)
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.pch.config_address, 0, "pci_address").quiet());
        }
        if (ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port) {
            let (bdf, reg) = self.pch.config_address.target(port)?;
            return Some(self.config(bdf, reg));
        }
        if port == RESET_CONTROL && width == Width::B1 {
            return Some(Hit::new(&mut self.reset_control, 0, "rst_cnt"));
        }
        self.pch.decode_port(port, self.host.igd_enabled())
    }

    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        if let Some(off) = self.ram_offset(addr, access)
            && let Some(bytes) = self.pch.ram.bytes()
            && let Some(src) = bytes.get(off as usize..)
        {
            let n = buf.len().min(src.len());
            buf[..n].copy_from_slice(&src[..n]);
            return n;
        }
        if let Some(off) = self.pch.flash_offset(addr) {
            return self.pch.peek_bios(off, buf);
        }
        if self.host.igd_enabled()
            && let Some(n) = self.pch.peek_igd_gmadr(addr, buf)
        {
            return n;
        }
        0
    }

    fn tick(&mut self) {
        self.pch.tick();
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.pch.next_event_ns()
    }

    fn interrupt_pending(&mut self) -> bool {
        self.pch.interrupt_pending()
    }

    fn interrupt_pending_for(&mut self, apic_id: u32) -> bool {
        self.pch.interrupt_pending_for(apic_id)
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.pch.acknowledge_interrupt()
    }

    fn acknowledge_interrupt_for(&mut self, apic_id: u32) -> u8 {
        self.pch.acknowledge_interrupt_for(apic_id)
    }

    fn eoi(&mut self, vector: u8) {
        self.pch.ioapic.eoi(vector);
    }

    fn take_reset(&mut self) -> Option<ResetKind> {
        // CF9LOCK (ETR3 bit 31) locks global-reset selection (CF9GR), not ordinary
        // CF9 reboot (`coreboot/src/soc/intel/common/block/cse/cse.c:1130-1135`).
        if let Some(cf9) = self.reset_control.take_reset() {
            self.last_reset_from_cf9 = true;
            return Some(cf9);
        }
        let kbc = self.pch.take_kbc_reset();
        if kbc.is_some() {
            self.last_reset_from_cf9 = false;
        }
        kbc
    }

    fn take_smi(&mut self) -> bool {
        self.pch.take_smi()
    }

    fn warm_reset(&mut self) {
        let skpad = self.host.skpad.get();
        self.host.reset();
        self.host.skpad.set(skpad);
        self.mchbar.reset();
        self.dmibar.reset();
        self.dmibar.write(DMILSTS, Width::B2, 0x0043);
        self.epbar.reset();
        self.edram.reset();
        self.gdxc.reset();
        self.reset_control.reset();
        let from_cf9 = std::mem::take(&mut self.last_reset_from_cf9);
        self.pch.warm_reset(from_cf9);
    }
}
