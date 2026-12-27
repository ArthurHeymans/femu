//! The DRAM as the PSP's boot loader maps it for the x86 cores.
//!
//! What it says of it in the APOB, the MSRs and the data fabric has to agree.
//! It all derives from one [`Dram`].

use femu_bus::Ram;
use femu_pc::{CpuModel, MsrSpec};

use crate::apob::{HoleType, MemoryHole};

const FOUR_GIB: u64 = 1 << 32;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dram {
    /// All of it, in bytes.
    size: u64,
    /// The most of it that is mapped below 4 GiB.
    below_4g: u64,
    /// Seed of what the part below 4 GiB holds at power-on. Zeros without.
    noise: Option<u64>,
}

impl Default for Dram {
    /// 2 GiB, all of it below 4 GiB.
    fn default() -> Self {
        Self {
            size: 0x8000_0000,
            below_4g: 0x8000_0000,
            noise: None,
        }
    }
}

impl Dram {
    /// What `size` and `below_4g` count in: DramHoleBase has no more bits.
    pub const UNIT: u64 = 16 << 20;
    /// The PCI MMIO and the ECAM need the space from here to 4 GiB.
    pub const MAX_BELOW_4G: u64 = 0xd000_0000;

    /// `size` bytes, at most `below_4g` of them below 4 GiB. `None` if the
    /// fabric's registers can't describe that.
    pub fn new(size: u64, below_4g: u64) -> Option<Self> {
        let fits = |bytes: u64, most| {
            (Self::UNIT..=most).contains(&bytes) && bytes.is_multiple_of(Self::UNIT)
        };
        // DF2 and DF3 have address bits 47:28 of the end of the DRAM.
        (fits(size, 1 << 40) && fits(below_4g, Self::MAX_BELOW_4G)).then_some(Self {
            size,
            below_4g,
            noise: None,
        })
    }

    /// The same memory with noise from `seed` in it at power-on.
    pub fn with_noise(self, noise: Option<u64>) -> Self {
        Self { noise, ..self }
    }

    /// TOP_MEM: the end of the DRAM below 4 GiB.
    pub fn tom(self) -> u64 {
        self.size.min(self.below_4g)
    }

    /// TOP_MEM2: the end of the DRAM above 4 GiB, if there is any.
    pub fn tom2(self) -> Option<u64> {
        let above = self.size - self.tom();
        (above > 0).then_some(FOUR_GIB + above)
    }

    /// The end of all DRAM.
    pub fn top(self) -> u64 {
        self.tom2().unwrap_or(self.tom())
    }

    pub fn decodes(self, addr: u64) -> bool {
        addr < self.tom()
            || self
                .tom2()
                .is_some_and(|top| (FOUR_GIB..top).contains(&addr))
    }

    /// The APOB's holes: the MMIO below 4 GiB, and the last `kept` bytes above
    /// it, which the PSP doesn't give away.
    pub fn holes(self, kept: u64) -> Vec<MemoryHole> {
        let mmio = MemoryHole {
            base: self.tom(),
            size: FOUR_GIB - self.tom(),
            kind: HoleType::Mmio,
        };
        let kept = self.tom2().filter(|_| kept != 0).map(|top| MemoryHole {
            base: top - kept,
            size: kept,
            kind: HoleType::PrivilegedDram,
        });
        std::iter::once(mmio).chain(kept).collect()
    }

    /// The memory at power-on. An address is its own offset there; what isn't
    /// decoded below 4 GiB is a gap. `recycled` is the memory of an earlier
    /// machine, which saves allocating it again.
    pub fn power_on(self, recycled: Option<Ram>) -> Ram {
        let mut ram = match recycled {
            Some(mut ram) if ram.len() as u64 == self.top() => {
                ram.clear();
                ram
            }
            _ => Ram::new(self.top() as usize),
        };
        if let Some(seed) = self.noise {
            let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
            for offset in (0..self.tom() as usize).step_by(8) {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                ram.store(offset, &state.to_le_bytes());
            }
        }
        ram
    }

    /// SYS_CFG, TOP_MEM and TOP_MEM2.
    pub fn msrs(self) -> [MsrSpec; 3] {
        // MtrrFixDramEn, MtrrFixDramModEn and MtrrVarDramEn. TOP_MEM2 counts
        // with MtrrTom2En (bit 21), which the boot loader sets: the MSI AM4 BIOS
        // only looks at it (`CpuPei`, `AmdCcxVhPei`).
        let sys_cfg = 0x001c_0000 | u64::from(self.tom2().is_some()) << 21;
        [
            MsrSpec::rw(0xc001_0010, sys_cfg),
            MsrSpec::rw(0xc001_001a, self.tom()),
            MsrSpec::rw(0xc001_001d, self.tom2().unwrap_or(0)),
        ]
    }

    /// Gives the processors of `model` this memory's [`Self::msrs`].
    pub fn set_msrs(self, model: &mut CpuModel) {
        for msr in self.msrs() {
            for known in model.msrs.iter_mut().filter(|m| m.index == msr.index) {
                known.reset = msr.reset;
            }
        }
    }

    /// DramHoleControl of the data fabric: DramHoleBase and DramHoleValid.
    pub fn df_hole(self) -> u32 {
        self.tom() as u32 | 1
    }

    /// The low bits of a DF4 DRAM rule's control: valid, and with the hole if
    /// DRAM goes on behind it.
    pub fn df4_valid(self) -> u32 {
        1 | u32::from(self.tom2().is_some()) << 1
    }

    /// The last address in the fabric's units of 256 MiB.
    pub fn df_limit(self) -> u32 {
        ((self.top() - 1) >> 28) as u32
    }

    /// Where the fabric's MMIO below 4 GiB begins, in its units of 64 KiB.
    pub fn df_mmio_base(self) -> u32 {
        (self.tom() >> 16) as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 16 GiB of which 3328 MiB are below 4 GiB: the rest begins at 4 GiB, not
    /// where the first part ended.
    #[test]
    fn sixteen_gib_leave_the_mmio_out() {
        let dram = Dram::new(16 << 30, 3328 << 20).unwrap();
        assert_eq!(
            (dram.tom(), dram.tom2()),
            (0xd000_0000, Some(0x4_3000_0000))
        );
        let holes = dram.holes(0xcc_0000);
        assert_eq!((holes[1].base, holes[1].size), (0x4_2f34_0000, 0xcc_0000));
        assert!(dram.decodes(0xcfff_ffff) && !dram.decodes(0xd000_0000));
        assert!(dram.decodes(0x1_0000_0000) && !dram.decodes(0x4_3000_0000));
    }
}
