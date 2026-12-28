//! Intel GM965 (Crestline) northbridge with an ICH8-M southbridge.

use std::ops::{Deref, DerefMut};

use femu_bus::{Clock, Device, Hit, Latch, Ram, Reg, Width};
use femu_pc::{Access, Chipset};
use femu_pci::{Bdf, ConfigAddress, Header, Identity};

use tock_registers::register_bitfields;

use crate::ich::{
    ESMRAMC, HOST_BRIDGE, IchGeneration, IchSouthbridge, LowDram, MIB, MIB_U64, PEG, SMRAMC,
    decode_pciexbar, within,
};

register_bitfields![u16,
    /// GM965 TOLUD (0xb0): top of low usable DRAM in 1 MiB units (bits 15:4).
    pub GM965_TOLUD [
        LIMIT OFFSET(4) NUMBITS(12) []
    ]
];

/// GM965 direct-boot RAM cap keeping TOLUD below 4 GiB.
const DIRECT_RAM_MAX_MIB: u16 = 4095;
const GM965_PCIEXBAR_ADDR_MASK: u64 = 0x000f_ffff_f000_0000;

/// GM965 rank boundary registers count in 32 MiB units.
const RANK_BOUNDARY_UNIT: u64 = 32 << 20;

/// GM965 host bridge, device 0 function 0.
#[derive(Device)]
pub struct HostBridge {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    /// Egress Port BAR (64-bit, bit 0 = enable).
    #[reg(0x40)]
    pub epbar: Reg<u64>,
    /// Memory Controller Hub BAR (64-bit, bit 0 = enable).
    #[reg(0x48)]
    pub mchbar: Reg<u64>,
    /// Graphics Control, DEVEN, and other northbridge config (`0x50..0x60`).
    #[block(0x50, len = 0x10)]
    pub specific_50: Latch<0x10>,
    /// PCI Express Enhanced Config BAR (64-bit, bit 0 = enable, bits 2:1 = size).
    #[reg(0x60)]
    pub pciexbar: Reg<u64>,
    /// DMI BAR (64-bit, bit 0 = enable).
    #[reg(0x68)]
    pub dmibar: Reg<u64>,
    #[block(0x70, len = 0x20)]
    pub specific_70: Latch<0x20>,
    /// Programmable attribute maps (`0x90..0x97`).
    #[reg(0x90)]
    pub pam: [Reg<u8>; 7],
    #[block(0x97, len = 6)]
    pub specific_97: Latch<6>,
    /// System management RAM control (`0x9d`).
    #[reg(0x9d, mask = 0x78, reset = 0x02, lock = self.smram_locked(), write = Self::smramc_written)]
    pub smramc: Reg<u8, SMRAMC::Register>,
    /// Extended system management RAM control (`0x9e`).
    #[reg(0x9e, mask = 0x87, w1c = 0x40, reset = 0x38, lock = self.smram_locked())]
    pub esmramc: Reg<u8, ESMRAMC::Register>,
    #[block(0x9f, len = 3)]
    pub specific_9f: Latch<3>,
    /// Top of Upper Usable DRAM (`0xa2`, 1 MiB units in bits 15:0).
    #[reg(0xa2)]
    pub touud: Reg<u16>,
    #[block(0xa4, len = 0x0c)]
    pub specific_a4: Latch<0x0c>,
    /// Top of Low Usable DRAM (`0xb0`, bits 15:4 = address bits 31:20, i.e. 1 MiB units).
    #[reg(0xb0, mask = 0xfff0, reset = 0x0800)]
    pub tolud: Reg<u16, GM965_TOLUD::Register>,
    #[block(0xb2, len = 0x4e)]
    pub specific_b2: Latch<0x4e>,
}

impl HostBridge {
    fn smram_locked(&self) -> bool {
        self.smramc.is_set(SMRAMC::D_LCK)
    }

    fn smramc_written(&mut self, _old: u8) {
        if self.smramc.is_set(SMRAMC::D_LCK) {
            self.smramc.modify(SMRAMC::D_OPEN::CLEAR);
        }
    }

    fn tolud_bytes(&self) -> u64 {
        u64::from(self.tolud.read(GM965_TOLUD::LIMIT)) * MIB_U64
    }

    fn tseg_size(&self) -> u64 {
        if !self.esmramc.is_set(ESMRAMC::T_EN) {
            return 0;
        }
        match self.esmramc.read_as_enum(ESMRAMC::TSEG_SZ) {
            Some(ESMRAMC::TSEG_SZ::Value::OneMiB) => 1 << 20,
            Some(ESMRAMC::TSEG_SZ::Value::TwoMiB) => 2 << 20,
            Some(ESMRAMC::TSEG_SZ::Value::EightMiB) => 8 << 20,
            _ => 0,
        }
    }
}

/// GM965 MCHBAR (16 KiB).
#[derive(Device)]
pub struct Mchbar {
    #[block(0x000, len = 0x200)]
    pub low: Latch<0x200>,
    /// DRAM Channel Control (`0x200`). Bit 1 = interleaved.
    #[reg(0x200)]
    pub dcc: Reg<u32>,
    #[block(0x204, len = 0x1fc)]
    pub mid_lo: Latch<0x1fc>,
    /// RCOMP Control (`0x400`): bit 0 is self-clearing (hardware clears when RCOMP completes).
    #[reg(0x400, mask = 0xffff_fffe)]
    pub rcomp_ctrl: Reg<u32>,
    #[block(0x404, len = 0x7fc)]
    pub mid: Latch<0x7fc>,
    /// Clock Configuration (`0xc00`): bits 2:0 = FSB strap (2 = 800 MHz),
    /// bits 6:4 = memory clock (2 = DDR2-667).
    #[reg(0xc00, reset = 0x22)]
    pub clkcfg: Reg<u32>,
    #[block(0xc04, len = 0x5fc)]
    pub mid_hi: Latch<0x5fc>,
    /// Channel 0 rank boundaries (`0x1200..0x1208`, 4 x 16-bit, 32 MiB units).
    #[reg(0x1200)]
    pub c0drb: [Reg<u16>; 4],
    #[block(0x1208, len = 0xf8)]
    pub channel0: Latch<0xf8>,
    /// Channel 1 rank boundaries (`0x1300..0x1308`, 4 x 16-bit, 32 MiB units).
    #[reg(0x1300)]
    pub c1drb: [Reg<u16>; 4],
    #[block(0x1308, len = 0xf8)]
    pub channel1: Latch<0xf8>,
    #[block(0x1400, len = 0xac)]
    pub ch0_rec_lo: Latch<0xac>,
    /// Channel 0 receive-enable DQS sample status (`0x14ac`, bit 30 = high).
    #[reg(0x14ac, read = Self::read_ch0_dqs)]
    pub ch0_dqs: Reg<u32>,
    /// Channel 0 receive-enable coarse low delay (`0x14b0`, bits 3:2).
    #[reg(0x14b0)]
    pub ch0_rec_coarse: Reg<u32>,
    #[block(0x14b4, len = 0xf8)]
    pub ch1_rec_lo: Latch<0xf8>,
    /// Channel 1 receive-enable DQS sample status (`0x15ac`, bit 30 = high).
    #[reg(0x15ac, read = Self::read_ch1_dqs)]
    pub ch1_dqs: Reg<u32>,
    /// Channel 1 receive-enable coarse low delay (`0x15b0`, bits 3:2).
    #[reg(0x15b0)]
    pub ch1_rec_coarse: Reg<u32>,
    #[block(0x15b4, len = 0x2a4c)]
    pub high: Latch<0x2a4c>,
}

impl Mchbar {
    fn synthesize_dqs(drt3: u32, rec_coarse: u32, base: u32) -> u32 {
        let coarse_high = (drt3 >> 7) & 0x0f;
        let coarse_low = (rec_coarse >> 2) & 0x03;
        let combined = coarse_high * 4 + coarse_low;
        let high = u32::from(combined >= 24) << 30;
        (base & !(1 << 30)) | high
    }

    fn read_ch0_dqs(&mut self) -> u32 {
        let drt3 = self.channel0.read(0x121c - 0x1208, Width::B4) as u32;
        Self::synthesize_dqs(drt3, self.ch0_rec_coarse.get(), self.ch0_dqs.get())
    }

    fn read_ch1_dqs(&mut self) -> u32 {
        let drt3 = self.channel1.read(0x131c - 0x1308, Width::B4) as u32;
        Self::synthesize_dqs(drt3, self.ch1_rec_coarse.get(), self.ch1_dqs.get())
    }
}

pub struct Gm965Ich8 {
    pub host: HostBridge,
    pub mchbar: Mchbar,
    epbar: Latch<0x1000>,
    dmibar: Latch<0x1000>,
    peg_ext: Latch<0x400>,
    pub ich: IchSouthbridge,
}

impl Deref for Gm965Ich8 {
    type Target = IchSouthbridge;
    fn deref(&self) -> &Self::Target {
        &self.ich
    }
}

impl DerefMut for Gm965Ich8 {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.ich
    }
}

impl Gm965Ich8 {
    pub fn new(
        flash: Vec<u8>,
        host: Identity,
        lpc: Identity,
        functions: impl IntoIterator<Item = (Bdf, Identity)>,
        clock: Clock,
    ) -> Self {
        let mut chipset = Self {
            host: HostBridge {
                header: Header::new(host),
                epbar: Reg::default(),
                mchbar: Reg::default(),
                specific_50: Latch::default(),
                pciexbar: Reg::default(),
                dmibar: Reg::default(),
                specific_70: Latch::default(),
                pam: Default::default(),
                specific_97: Latch::default(),
                smramc: Reg::default(),
                esmramc: Reg::default(),
                specific_9f: Latch::default(),
                touud: Reg::default(),
                specific_a4: Latch::default(),
                tolud: Reg::default(),
                specific_b2: Latch::default(),
            },
            mchbar: Mchbar {
                low: Latch::default(),
                dcc: Reg::default(),
                mid_lo: Latch::default(),
                rcomp_ctrl: Reg::default(),
                mid: Latch::default(),
                clkcfg: Reg::default(),
                mid_hi: Latch::default(),
                c0drb: Default::default(),
                channel0: Latch::default(),
                c1drb: Default::default(),
                channel1: Latch::default(),
                ch0_rec_lo: Latch::default(),
                ch0_dqs: Reg::default(),
                ch0_rec_coarse: Reg::default(),
                ch1_rec_lo: Latch::default(),
                ch1_dqs: Reg::default(),
                ch1_rec_coarse: Reg::default(),
                high: Latch::default(),
            },
            epbar: Latch::default(),
            dmibar: Latch::default(),
            peg_ext: Latch::default(),
            ich: IchSouthbridge::new(flash, lpc, functions, IchGeneration::Ich8, clock),
        };
        chipset.host.reset();
        chipset.mchbar.reset();
        chipset.configure_gm965();
        chipset
    }

    /// Pre-programs DRAM rank boundaries, TOLUD, and PAM0..6 for direct kernel
    /// boot without running firmware raminit.
    pub fn enable_direct_ram(&mut self, ram_mb: u16) {
        let clamped_mb = ram_mb.min(DIRECT_RAM_MAX_MIB);
        let ranks = (clamped_mb / 32).max(1);
        self.mchbar.c0drb[0].set(ranks);
        self.host.tolud.write(GM965_TOLUD::LIMIT.val(clamped_mb));
        for p in &mut self.host.pam {
            p.set(0x33);
        }
        self.ich.ram.grow(usize::from(clamped_mb) * MIB);
    }

    fn configure_gm965(&mut self) {
        // GM965 IGD (00:02.0) uses 64-bit BAR0 (GTTMMADR, 1 MiB), 64-bit BAR2
        // (GMADR, 256 MiB prefetchable), BAR4 (IOBAR, 8 B), and unused BAR5.
        if let Some(igd) = self.ich.functions.get_mut(&crate::ich::IGD) {
            igd.header.set_mmio64_bar(0, 1024 * 1024, false);
            igd.header.set_mmio64_bar(2, 256 * 1024 * 1024, true);
            igd.header.set_io_bar(4, 8);
            igd.header.set_unused_bar(5);
        }
        // Observed in the X61 vendor BIOS (`bioscode_7.rom`): it tests bit 3 of
        // ICH8-M LPC `00:1f.0 +0xe4` to disable AHCI/RAID and configure 00:1f.2
        // in native IDE mode (`MAP = 0x00`), matching our PIO `AtaChannel`.
        self.ich.lpc.write(0xe4, Width::B4, 0x08);
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        let label = format!("pci {bdf}");
        if bdf == PEG && self.host.specific_50.read(0x04, Width::B1) & 2 != 0 && register < 0x400 {
            return Hit::new(&mut self.peg_ext, register, label);
        }
        if bdf == HOST_BRIDGE {
            return if register < 0x100 {
                Hit::new(&mut self.host, register, label)
            } else {
                Hit::new(
                    &mut self.ich.absent,
                    register,
                    format!("{label} (extended)"),
                )
            };
        }
        if bdf == crate::ich::IGD && (0x52..0x56).contains(&register) {
            return Hit::new(&mut self.host, register, label).rom();
        }
        if bdf == crate::ich::IGD && (0x5c..0x60).contains(&register) {
            // The hardware derives BSM from TOLUD and GGC.
            let stolen = self.gms_bytes();
            let bsm = match stolen {
                0 => 0,
                _ => self.host.tolud_bytes().saturating_sub(stolen),
            };
            return match self.ich.functions.get_mut(&bdf) {
                Some(igd) => {
                    igd.specific.write(0x1c, Width::B4, bsm);
                    Hit::new(&mut igd.specific, register - 0x40, label).rom()
                }
                None => Hit::new(&mut self.ich.absent, register, label),
            };
        }
        self.ich.config_southbridge(bdf, register)
    }

    fn ram_top(&self) -> u64 {
        let top = |ranks: &[Reg<u16>; 4]| {
            ranks
                .iter()
                .map(|r| u64::from(r.get() & 0x1ff))
                .max()
                .unwrap_or(0)
        };
        let channel0 = top(&self.mchbar.c0drb);
        let channel1 = top(&self.mchbar.c1drb);
        let ranks = if self.mchbar.dcc.get() & 2 != 0 {
            channel0 + channel1
        } else {
            channel0.max(channel1)
        };
        let tolud = self.host.tolud_bytes();
        (ranks * RANK_BOUNDARY_UNIT).min(tolud)
    }

    /// Total IGD stolen memory (UMA + GTT) from `GGC` (`00:00.0 +0x52`),
    /// following `coreboot/src/northbridge/intel/gm45/memmap.c`.
    fn gms_bytes(&mut self) -> u64 {
        let ggc = self.host.specific_50.read(2, Width::B2);
        // GGC.IVD (bit 1) disables internal graphics and its stolen memory.
        if ggc & 2 != 0 {
            return 0;
        }
        let gms_mb = match (ggc >> 4) & 0x7 {
            1 => 1,
            2 => 4,
            3 => 8,
            4 => 16,
            5 => 32,
            6 => 48,
            7 => 64,
            _ => 0,
        };
        let gtt_mb = match (ggc >> 8) & 0xf {
            1 => 1,
            3 | 9 => 2,
            10 => 3,
            11 => 4,
            _ => 0,
        };
        (gms_mb + gtt_mb) << 20
    }

    fn tseg_range(&mut self) -> Option<(u64, u64)> {
        let size = self.host.tseg_size();
        if size == 0 {
            return None;
        }
        let tolud = self.host.tolud_bytes();
        let bsm = self.ich.igd_bsm();
        let top = if bsm != 0 && bsm < tolud {
            bsm
        } else {
            tolud.saturating_sub(self.gms_bytes())
        };
        let base = top.checked_sub(size)?;
        Some((base, top))
    }

    fn ram_offset(&mut self, addr: u64, access: Access) -> Option<u64> {
        let top = self.ram_top();
        let tseg = self.tseg_range();
        let dram = LowDram {
            top,
            tseg,
            smramc: self.host.smramc.get(),
            pam: self.host.pam.each_ref().map(|pam| pam.get()),
        };
        self.ich.low_dram(addr, access, &dram)
    }
}

impl Chipset for Gm965Ich8 {
    const TICK_REMAPS_DEVICES: bool = false;

    fn ram(&mut self) -> &mut Ram {
        &mut self.ich.ram
    }

    fn rom_revision(&self) -> u64 {
        self.ich.flash.revision()
    }
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        if let Some(offset) = self.ram_offset(addr, access) {
            return self.ich.ram.load(offset as usize, buf);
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

    fn take_reset(&mut self) -> Option<femu_pc::ResetKind> {
        self.ich.take_reset()
    }

    fn warm_reset(&mut self) {
        self.host.reset();
        self.mchbar.reset();
        self.epbar.reset();
        self.dmibar.reset();
        self.peg_ext.reset();
        self.ich.warm_reset();
        self.configure_gm965();
    }

    fn eoi(&mut self, vector: u8) {
        self.ich.ioapic.eoi(vector);
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.ich.acknowledge_interrupt()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        let enabled = |base: u64| base & 1 != 0;
        let window = |base: u64, align: u64, len: u64| {
            enabled(base).then(|| within(addr, base & !(align - 1), len))?
        };
        if let Some(offset) = window(self.host.mchbar.get(), 0x4000, 0x4000) {
            return Some(Hit::new(&mut self.mchbar, offset, "mchbar"));
        }
        if let Some(offset) = window(self.host.epbar.get(), 0x1000, 0x1000) {
            return Some(Hit::new(&mut self.epbar, offset, "epbar"));
        }
        if let Some(offset) = window(self.host.dmibar.get(), 0x1000, 0x1000) {
            return Some(Hit::new(&mut self.dmibar, offset, "dmibar"));
        }

        if let Some((bdf, register)) =
            decode_pciexbar(addr, self.host.pciexbar.get(), GM965_PCIEXBAR_ADDR_MASK)
        {
            return Some(self.config(bdf, register));
        }

        if let Some(offset) = self.ram_offset(addr, access) {
            return Some(Hit::new(&mut self.ich.ram, offset, "ram").ram());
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
        self.ich.decode_port(port)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(device: u16) -> Identity {
        Identity {
            vendor: 0x8086,
            device,
            revision: 0,
            class: 0,
            header_type: 0,
        }
    }

    /// fstart maps its framebuffer through the aperture to the address BSM
    /// reports. A base of zero would put the pixels over low memory.
    #[test]
    fn aperture_reaches_the_stolen_memory_ggc_reserves() {
        let mut chipset = Gm965Ich8::new(
            vec![0; 0x1000],
            id(0x2a00),
            id(0x2815),
            [(crate::ich::IGD, id(0x2a02))],
            Clock::new(),
        );
        chipset.enable_direct_ram(256);
        chipset.host.specific_50.write(2, Width::B2, 0x50); // GGC: 32 MiB
        let igd = crate::ich::IGD;
        let bsm = chipset.config(igd, 0x5c);
        assert_eq!(bsm.device.read(bsm.offset, Width::B4), 224 << 20);

        chipset
            .config(igd, 0x10)
            .device
            .write(0x10, Width::B4, 0xd000_0000);
        chipset
            .config(igd, 0x18)
            .device
            .write(0x18, Width::B4, 0xe000_0000);
        chipset.config(igd, 0x04).device.write(0x04, Width::B2, 2);
        let access = Access {
            write: true,
            fetch: false,
            smm: false,
        };
        let pte = chipset.memory(0xd008_0004, access).unwrap();
        pte.device.write(pte.offset, Width::B4, (224 << 20) | 1);
        let pixel = chipset.memory(0xe000_1010, access).unwrap();
        assert_eq!(pixel.offset, (224 << 20) + 0x10);
    }

    #[test]
    fn gm965_decodes_64bit_mchbar_tolud_and_tseg() {
        let mut chipset = Gm965Ich8::new(vec![0; 0x1000], id(0x2a00), id(0x2815), [], Clock::new());
        // Enable MCHBAR at 0xfed1_4000 via 64-bit register at 0x48.
        chipset.host.write(0x48, Width::B4, 0xfed1_4001);
        chipset.host.write(0x4c, Width::B4, 0);
        // Program 128 MiB rank 0 (4 * 32 MiB) via MCHBAR + 0x1200 and TOLUD = 128 MiB (0x0800).
        let hit = chipset
            .memory(0xfed1_4000 + 0x1200, Access::default())
            .expect("MCHBAR decoded");
        hit.device.write(hit.offset, Width::B2, 4);
        chipset.host.write(0xb0, Width::B2, 128 << 4);
        assert_eq!(chipset.ram_top(), 128 << 20);

        // RCOMP_CTRL bit 0 self-clears.
        chipset.mchbar.write(0x400, Width::B4, 0x11);
        assert_eq!(chipset.mchbar.read(0x400, Width::B4), 0x10);

        // Lock 2 MiB TSEG and verify non-SMM vs SMM access.
        let tseg = (128 << 20) - (2 << 20);
        chipset.host.write(0x9e, Width::B1, 0x03);
        chipset.host.write(0x9d, Width::B1, 0x1a); // D_LCK | G_SMRAME | Legacy
        assert!(chipset.memory(tseg, Access::default()).is_none());
        assert!(
            chipset
                .memory(
                    tseg,
                    Access {
                        smm: true,
                        ..Access::default()
                    }
                )
                .is_some()
        );
    }
}
