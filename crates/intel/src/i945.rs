//! Intel 945GM northbridge with an ICH7-M southbridge.

use std::ops::{Deref, DerefMut};

use femu_bus::{Clock, Device, Hit, Latch, Ram, Reg, Width};
use femu_pc::hpet::Hpet;
use femu_pc::{Access, Chipset};
use femu_pci::{Bdf, ConfigAddress, Header, Identity};

use tock_registers::register_bitfields;

pub use crate::ich::{ESMRAMC, HOST_BRIDGE, IGD, LPC, PEG, SATA, SMBUS, SMRAMC};
use crate::ich::{IchGeneration, IchSouthbridge, LowDram, MIB, MIB_U64, decode_pciexbar, within};

register_bitfields![u8,
    /// 945GM TOLUD (0x9c): top of low usable DRAM in 128 MiB units (bits 7:3).
    pub I945_TOLUD [
        LIMIT OFFSET(3) NUMBITS(5) []
    ]
];

/// Maximum direct-boot RAM that fits in 945GM's 5-bit 128 MiB TOLUD field (31 * 128 MiB).
const DIRECT_RAM_MAX_MIB: u16 = 31 * 128;
const I945_TOLUD_UNIT_MIB: u16 = 128;
const I945_RANK_UNIT_MIB: u16 = 32;
const I945_TOLUD_MAX_UNITS: u8 = 0x1f;
const I945_PCIEXBAR_ADDR_MASK: u64 = 0xf000_0000;

/// What one count of a rank boundary register stands for. The datasheet says
/// 128 MiB; firmware that boots the real machine programs 32 MiB units.
const RANK_BOUNDARY_UNIT: u64 = 32 << 20;

/// 945GM host bridge, device 0 function 0.
#[derive(Device)]
pub struct HostBridge {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[reg(0x40)]
    pub epbar: Reg<u32>,
    #[reg(0x44)]
    pub mchbar: Reg<u32>,
    #[reg(0x48)]
    pub pciexbar: Reg<u32>,
    #[reg(0x4c)]
    pub dmibar: Reg<u32>,
    #[block(0x50, len = 0x40)]
    pub specific: Latch<0x40>,
    /// Programmable attribute maps: which of the segments from C0000h to
    /// FFFFFh read from and write to RAM.
    #[reg(0x90)]
    pub pam: [Reg<u8>; 7],
    #[block(0x97, len = 5)]
    pub specific_97: Latch<5>,
    /// Top of low usable RAM, in bits 7:3 as address bits 31:27.
    #[reg(0x9c, mask = 0xf8, reset = 0x08)]
    pub tolud: Reg<u8, I945_TOLUD::Register>,
    /// System management RAM control. D_LCK freezes this register and ESMRAMC
    /// until reset and clears D_OPEN.
    #[reg(0x9d, mask = 0x78, reset = 0x02, lock = self.smram_locked(), write = Self::smramc_written)]
    pub smramc: Reg<u8, SMRAMC::Register>,
    /// Extended system management RAM control (TSEG size and enable).
    #[reg(0x9e, mask = 0x87, w1c = 0x40, reset = 0x38, lock = self.smram_locked())]
    pub esmramc: Reg<u8, ESMRAMC::Register>,
    #[block(0x9f, len = 0x61)]
    pub specific_9f: Latch<0x61>,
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
        u64::from(self.tolud.read(I945_TOLUD::LIMIT)) * u64::from(I945_TOLUD_UNIT_MIB) * MIB_U64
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

/// One populated channel. Edges are in quarter-coarse delay steps.
#[derive(Clone, Copy)]
pub struct Ddr2Channel {
    pub bytes: u64,
    pub preamble: u8,
    pub burst: u8,
}

/// The 945GM memory controller registers at MCHBAR.
#[derive(Device)]
pub struct Mchbar {
    pub channels: [Option<Ddr2Channel>; 2],
    #[block(0x000, len = 0x100)]
    pub low: Latch<0x100>,
    /// Channel 0 rank boundaries: the top of each rank, cumulative.
    #[reg(0x100)]
    pub c0drb: [Reg<u8>; 4],
    #[block(0x104, len = 0x7c)]
    pub channel0: Latch<0x7c>,
    #[reg(0x180)]
    pub c1drb: [Reg<u8>; 4],
    #[block(0x184, len = 0x7c)]
    pub channel1: Latch<0x7c>,
    /// DRAM channel control. Bits 1:0 select how the channels are combined.
    #[reg(0x200)]
    pub dcc: Reg<u32>,
    #[block(0x204, len = 0xf4)]
    pub mid_lo: Latch<0xf4>,
    /// Receive-enable mode and strobe sampling status (bits 16/17 ch0, 18/19 ch1).
    #[reg(0x2f8, read = Self::read_rcvenmt)]
    pub rcvenmt: Reg<u32>,
    #[block(0x2fc, len = 0x904)]
    pub mid_hi: Latch<0x904>,
    /// Clock configuration: bits 2:0 = FSB strap (3 = 667 MHz on mobile 945GM),
    /// bits 6:4 = memory clock (4 = DDR2-667).
    #[reg(0xc00, reset = 0x43)]
    pub clkcfg: Reg<u32>,
    #[block(0xc04, len = 0x33fc)]
    pub high: Latch<0x33fc>,
}

impl Mchbar {
    /// Synthesizes DQS preamble/burst strobe sampling bits from the programmed
    /// coarse (`C0DRT1`/`C1DRT1` byte +3) and medium (`RCVENMT` bits 3:0) delays.
    fn read_rcvenmt(&mut self) -> u32 {
        let base = self.rcvenmt.get() & !0x000f_0000;
        let ch0_coarse = (self.channel0.read(0x117 - 0x104, Width::B1) & 0x0f) as u8;
        let ch1_coarse = (self.channel1.read(0x197 - 0x184, Width::B1) & 0x0f) as u8;
        let ch0_mc = (ch0_coarse << 2) | ((base >> 2) & 3) as u8;
        let ch1_mc = (ch1_coarse << 2) | (base & 3) as u8;
        let sample = |channel: Option<Ddr2Channel>, mc: u8| match channel {
            Some(c) if mc >= c.burst => 2,
            Some(c) if mc >= c.preamble => 1,
            _ => 0u32,
        };
        base | sample(self.channels[0], ch0_mc) << 16 | sample(self.channels[1], ch1_mc) << 18
    }
}

pub struct I945Ich7 {
    pub host: HostBridge,
    pub mchbar: Mchbar,
    hpet: Hpet,
    epbar: Latch<0x1000>,
    dmibar: Latch<0x1000>,
    /// PCIe graphics port (00:01.0) extended config when enabled via DEVEN.D1EN.
    peg_ext: Latch<0x400>,
    pub ich: IchSouthbridge,
}

impl Deref for I945Ich7 {
    type Target = IchSouthbridge;
    fn deref(&self) -> &Self::Target {
        &self.ich
    }
}

impl DerefMut for I945Ich7 {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.ich
    }
}

impl I945Ich7 {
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
                pciexbar: Reg::default(),
                dmibar: Reg::default(),
                specific: Latch::default(),
                pam: Default::default(),
                specific_97: Latch::default(),
                tolud: Reg::default(),
                smramc: Reg::default(),
                esmramc: Reg::default(),
                specific_9f: Latch::default(),
            },
            mchbar: Mchbar {
                // Library callers without a board profile retain the old window.
                channels: [Some(Ddr2Channel {
                    bytes: u64::MAX,
                    preamble: 8,
                    burst: 20,
                }); 2],
                low: Latch::default(),
                c0drb: Default::default(),
                channel0: Latch::default(),
                c1drb: Default::default(),
                channel1: Latch::default(),
                dcc: Reg::default(),
                mid_lo: Latch::default(),
                rcvenmt: Reg::default(),
                mid_hi: Latch::default(),
                clkcfg: Reg::default(),
                high: Latch::default(),
            },
            epbar: Latch::default(),
            dmibar: Latch::default(),
            peg_ext: Latch::default(),
            hpet: Hpet::ich7(clock.clone()),
            ich: IchSouthbridge::new(flash, lpc, functions, IchGeneration::Ich7, clock),
        };
        chipset.host.reset();
        chipset.mchbar.reset();
        chipset
    }

    /// Pre-programs DRAM rank boundaries, TOLUD, and PAM0..6 for direct kernel
    /// boot without running firmware raminit.
    pub fn enable_direct_ram(&mut self, ram_mb: u16) {
        let clamped_mb = ram_mb.min(DIRECT_RAM_MAX_MIB);
        let ranks = u8::try_from((clamped_mb / I945_RANK_UNIT_MIB).max(1)).unwrap_or(u8::MAX);
        // 945GM TOLUD (0x9c) holds address bits 31:27 in bits 7:3 (128 MiB units).
        let tolud_units = u8::try_from(
            (clamped_mb / I945_TOLUD_UNIT_MIB).clamp(1, u16::from(I945_TOLUD_MAX_UNITS)),
        )
        .unwrap_or(I945_TOLUD_MAX_UNITS);
        self.mchbar.c0drb[0].set(ranks);
        self.host.tolud.write(I945_TOLUD::LIMIT.val(tolud_units));
        for p in &mut self.host.pam {
            p.set(0x33);
        }
        self.ich.ram.grow(usize::from(clamped_mb) * MIB);
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        let label = format!("pci {bdf}");
        if bdf == PEG && self.host.specific.read(0x04, Width::B1) & 2 != 0 && register < 0x400 {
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
        self.ich.config_southbridge(bdf, register)
    }

    fn ram_top(&self) -> u64 {
        let top = |ranks: &[Reg<u8>; 4]| ranks.iter().map(|r| u64::from(r.get())).max();
        let channel0 = top(&self.mchbar.c0drb).unwrap_or(0);
        let channel1 = top(&self.mchbar.c1drb).unwrap_or(0);
        let ranks = if self.mchbar.dcc.get() & 3 == 2 {
            channel0 + channel1
        } else {
            channel0.max(channel1)
        };
        let tolud = self.host.tolud_bytes();
        let installed = self
            .mchbar
            .channels
            .iter()
            .flatten()
            .fold(0u64, |sum, c| sum.saturating_add(c.bytes));
        (ranks * RANK_BOUNDARY_UNIT).min(tolud).min(installed)
    }

    fn tseg_range(&mut self) -> Option<(u64, u64)> {
        let size = self.host.tseg_size();
        if size == 0 {
            return None;
        }
        let tolud = self.host.tolud_bytes();
        let bsm = self.ich.igd_bsm();
        let top = if bsm != 0 && bsm < tolud { bsm } else { tolud };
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

impl Chipset for I945Ich7 {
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
        self.ich.tick_with_hpet(self.hpet.legacy_irq0(), None);
    }

    fn take_msi(&mut self, apic_id: u32) -> Option<u8> {
        self.ich.take_msi(apic_id)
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
        self.hpet.reset();
        self.ich.warm_reset();
    }

    fn eoi(&mut self, vector: u8) {
        self.ich.ioapic.eoi(vector);
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.ich.acknowledge_interrupt()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        let enabled = |base: u32| base & 1 != 0;
        let window = |base: u32, align: u32, len: u64| {
            enabled(base).then(|| within(addr, u64::from(base & !(align - 1)), len))?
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

        if let Some((bdf, register)) = decode_pciexbar(
            addr,
            u64::from(self.host.pciexbar.get()),
            I945_PCIEXBAR_ADDR_MASK,
        ) {
            return Some(self.config(bdf, register));
        }

        if let Some(offset) = self.ich.hpet_offset(addr) {
            return Some(Hit::new(&mut self.hpet, offset, "hpet"));
        }

        if let Some(offset) = self.ram_offset(addr, access) {
            let windows = [self.ich.hpet_base()];
            return Some(self.ich.ram_hit(addr, offset, windows));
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

    fn test_chipset() -> I945Ich7 {
        let mut chipset = I945Ich7::new(vec![0; 0x1000], id(0x27a0), id(0x27b9), [], Clock::new());
        chipset.mchbar.c0drb[0].set(4);
        chipset.host.tolud.set(0x08);
        chipset
    }

    #[test]
    fn programmed_ranks_cannot_create_memory_or_strobes_on_empty_sockets() {
        let mut pc = test_chipset();
        pc.mchbar.channels = [None, None];
        assert_eq!(pc.ram_top(), 0);
        pc.mchbar.channels[0] = Some(Ddr2Channel {
            bytes: 64 << 20,
            preamble: 8,
            burst: 20,
        });
        assert_eq!(pc.ram_top(), 64 << 20);
        pc.mchbar.write(0x117, Width::B1, 3);
        pc.mchbar.write(0x197, Width::B1, 3);
        assert_eq!(pc.mchbar.read(0x2f8, Width::B4) >> 16, 1);
    }

    #[test]
    fn ich7_hpet_follows_hptc() {
        let mut pc = test_chipset();
        let read = Access {
            write: false,
            fetch: false,
            smm: false,
        };
        assert!(pc.memory(Hpet::BASE, read).is_none());
        pc.ich.rcba.write(0x3404, Width::B1, 0x82);
        assert!(pc.memory(Hpet::BASE, read).is_none());
        let hit = pc.memory(Hpet::BASE + 0x2000, read).unwrap();
        assert_eq!(hit.device.read(0, Width::B4), 0x8086_a201);
        pc.ich.rcba.write(0x3404, Width::B1, 0x80);
        assert!(pc.memory(Hpet::BASE + 0x2000, read).is_none());
        assert_eq!(pc.memory(Hpet::BASE + 0x10, read).unwrap().offset, 0x10);
    }

    #[test]
    fn smram_lock_clears_open_and_freezes_smramc_and_esmramc() {
        let mut chipset = test_chipset();
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x02);
        assert_eq!(chipset.host.read(0x9e, Width::B1), 0x38);

        chipset.host.write(0x9e, Width::B1, 0x03);
        assert_eq!(chipset.host.read(0x9e, Width::B1) & 0x07, 0x03);
        chipset.host.write(0x9d, Width::B1, 0x4a);
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x4a);

        chipset.host.write(0x9d, Width::B1, 0x5a);
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x1a);

        chipset.host.write(0x9d, Width::B1, 0x4a);
        chipset.host.write(0x9e, Width::B1, 0x00);
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x1a);
        assert_eq!(chipset.host.read(0x9e, Width::B1) & 0x07, 0x03);

        chipset.host.reset();
        assert_eq!(chipset.host.read(0x9d, Width::B1), 0x02);
        assert_eq!(chipset.host.read(0x9e, Width::B1), 0x38);
    }

    #[test]
    fn smram_enforcement_gates_abseg_and_tseg_by_smm_mode() {
        let mut chipset = test_chipset();
        let abseg = 0xa_0000;
        let tseg = (128 << 20) - (2 << 20);
        let normal = Access::default();
        let smm = Access {
            smm: true,
            ..Access::default()
        };

        chipset.host.write(0x9e, Width::B1, 0x03);
        assert!(chipset.memory(abseg, normal).is_none());
        assert!(chipset.memory(tseg, normal).is_some());

        chipset.host.write(0x9d, Width::B1, 0x4a);
        chipset
            .memory(
                tseg,
                Access {
                    write: true,
                    ..normal
                },
            )
            .expect("open TSEG writable")
            .device
            .write(tseg, Width::B4, 0xdead_beef);
        assert!(chipset.memory(abseg, normal).is_some());

        chipset.host.write(0x9d, Width::B1, 0x1a);
        assert!(chipset.memory(abseg, normal).is_none());
        assert!(chipset.memory(tseg, normal).is_none());
        let mut buf = [0u8; 4];
        assert_eq!(chipset.peek(tseg, normal, &mut buf), 0);
        assert_eq!(chipset.peek(tseg, smm, &mut buf), 4);
        assert_eq!(u32::from_le_bytes(buf), 0xdead_beef);
        assert!(chipset.memory(abseg, smm).is_some());
    }
}
