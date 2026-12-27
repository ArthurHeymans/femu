//! Enabled CCDs, cores and threads of an AM4 processor.
//!
//! Fuses, APOB core map, SMU thread launch, APIC IDs and CPUID all have to name
//! the same threads. They derive from one [`Am4Topology`].

use femu_pc::CpuTopology;

use crate::psp_boot::Am4Cpu;

/// Thread bits a core complex takes in the SMU thread-enable register.
const LAUNCH_BITS_PER_CCX: usize = 8;
/// Core dies on the largest AM4 package.
pub const MAX_CCDS: usize = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Am4Topology {
    cpu: Am4Cpu,
    /// The physical cores of each physical CCD that work, one bit per core.
    /// A CCD without any is not there.
    cores: [u8; MAX_CCDS],
    smt: bool,
}

/// One logical processor. AGESA and the SMU number what is enabled; the
/// `physical` numbers name the silicon, for fuses and register blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Am4Thread {
    pub physical_ccd: usize,
    pub ccd: usize,
    pub ccx: usize,
    /// Core within the CCX.
    pub core: usize,
    /// SMT sibling, 0 or 1.
    pub thread: usize,
    pub apic_id: u32,
}

impl Am4Topology {
    /// `cores` physical cores, filled from core 0 of every CCD. A dual-CCD part
    /// has the same count in both, or a single core in the first alone.
    pub fn new(cpu: Am4Cpu, cores: usize, smt: bool) -> Option<Self> {
        if !(1..=cpu.max_cores()).contains(&cores) {
            return None;
        }
        let ccds = cpu.ccds().min(cores);
        if !cores.is_multiple_of(ccds) {
            return None;
        }
        let mask = u8::MAX >> (8 - cores / ccds);
        Some(Self {
            cpu,
            cores: [mask, if ccds > 1 { mask } else { 0 }],
            smt,
        })
    }

    /// A part with these physical cores left, by physical CCD. All CCDs, and
    /// all complexes with any, have the same number of cores, as on all retail
    /// parts: the SMU's thread configuration has one number for them.
    pub fn with_cores(cpu: Am4Cpu, cores: [u8; MAX_CCDS], smt: bool) -> Option<Self> {
        let one_die = !cpu.has_ccds() && cores[1] != 0;
        let mut counts = cores.iter().map(|c| c.count_ones()).filter(|&n| n != 0);
        let first = counts.next()?;
        let part = Self { cpu, cores, smt };
        let mut complexes = (0..MAX_CCDS).flat_map(|ccd| part.complexes(ccd));
        let per_complex = complexes.next()?.1.len();
        (!one_die && counts.all(|n| n == first) && complexes.all(|(_, c)| c.len() == per_complex))
            .then_some(part)
    }

    pub const fn cpu(self) -> Am4Cpu {
        self.cpu
    }

    /// The physical numbers of the CCDs that are there.
    pub fn physical_ccds(self) -> impl Iterator<Item = usize> {
        (0..MAX_CCDS).filter(move |&ccd| self.cores[ccd] != 0)
    }

    /// [`Self::physical_ccds`], one bit each.
    pub fn ccd_mask(self) -> u32 {
        self.physical_ccds().map(|ccd| 1 << ccd).sum()
    }

    pub fn ccds(self) -> usize {
        self.physical_ccds().count()
    }

    pub fn cores_per_ccd(self) -> usize {
        self.cores.iter().map(|c| c.count_ones()).max().unwrap_or(0) as usize
    }

    /// The highest number a core has in its CCD, with the gap a complex
    /// leaves whose cores are fused off.
    pub fn last_core(self) -> usize {
        let slots = self.cpu.cores_per_ccx();
        self.physical_ccds()
            .flat_map(|ccd| self.complexes(ccd).enumerate())
            .map(|(ccx, (_, cores))| ccx * slots + cores.len() - 1)
            .max()
            .unwrap_or(0)
    }

    pub const fn threads_per_core(self) -> usize {
        1 + self.smt as usize
    }

    pub fn logical_processors(self) -> usize {
        self.ccds() * self.cores_per_ccd() * self.threads_per_core()
    }

    /// Enabled physical cores of one physical CCD, one bit per core.
    pub fn core_mask(self, ccd: usize) -> u32 {
        self.cores.get(ccd).copied().unwrap_or(0).into()
    }

    /// The complexes of a physical CCD with cores left: the physical number
    /// and those of the cores within.
    pub fn complexes(self, ccd: usize) -> impl Iterator<Item = (usize, Vec<usize>)> {
        let slots = self.cpu.cores_per_ccx();
        let mask = self.core_mask(ccd);
        (0..8 / slots)
            .map(move |ccx| {
                let core = |slot: &usize| mask & 1 << (ccx * slots + slot) != 0;
                (ccx, (0..slots).filter(core).collect::<Vec<_>>())
            })
            .filter(|(_, cores)| !cores.is_empty())
    }

    /// Logical processors in APIC ID order, the BSP first. The ID has the field
    /// widths AGESA derives from the core count (`AmdCcxZen3Dxe`, SMN
    /// `2000_2fec`), so a 6+6 core part leaves a gap between its CCDs, and a
    /// 3+3 core CCD one between its complexes.
    pub fn threads(self) -> Vec<Am4Thread> {
        let threads = self.threads_per_core();
        let slots = self.cpu.cores_per_ccx();
        let ccd_shift = ((self.last_core() + 1).next_power_of_two() * threads).trailing_zeros();
        let mut all = Vec::new();
        for (ccd, physical_ccd) in self.physical_ccds().enumerate() {
            for (ccx, (_, cores)) in self.complexes(physical_ccd).enumerate() {
                for core in 0..cores.len() {
                    all.extend((0..threads).map(|thread| Am4Thread {
                        physical_ccd,
                        ccd,
                        ccx,
                        core,
                        thread,
                        apic_id: ((ccd as u32) << ccd_shift)
                            | ((ccx * slots + core) * threads + thread) as u32,
                    }));
                }
            }
        }
        all
    }

    /// CPUID view of every logical processor.
    pub fn cpu_topologies(self) -> Vec<CpuTopology> {
        let threads = self.threads();
        let cores = threads.len();
        let highest = threads.iter().map(|t| t.apic_id).max().unwrap_or(0);
        let shift = (highest + 1).next_power_of_two().trailing_zeros() as u8;
        threads
            .into_iter()
            .map(|t| CpuTopology {
                apic_id: t.apic_id,
                cores,
                threads_per_core: self.threads_per_core() as u8,
                socket: 0,
                die: t.ccd as u8,
                sockets: 1,
                dies_per_socket: self.ccds() as u8,
                apic_socket_shift: shift.max(4),
            })
            .collect()
    }
}

impl Am4Thread {
    /// The thread's bit in its CCD's SMU thread-enable register
    /// (`SmuV11LaunchThread`: `complex * 8 + core * threads + thread`).
    pub const fn launch_bit(self, topology: Am4Topology) -> u32 {
        1 << (self.ccx * LAUNCH_BITS_PER_CCX
            + self.core * topology.threads_per_core()
            + self.thread)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn apic_ids(topology: Option<Am4Topology>) -> Vec<u32> {
        let threads = topology.unwrap().threads();
        threads.into_iter().map(|t| t.apic_id).collect()
    }

    /// InstLatx64 CPUID dumps of retail parts: a 5950X numbers its 32 threads
    /// 0..=31, a 5900X skips 12..=15, a 3600 with its 3+3 cores 6 and 7.
    #[test]
    fn apic_ids_match_retail_parts() {
        let ids = apic_ids(Am4Topology::new(Am4Cpu::Vermeer5950X, 16, true));
        assert_eq!(ids, (0..32).collect::<Vec<_>>());
        let ids = apic_ids(Am4Topology::new(Am4Cpu::Vermeer5950X, 12, true));
        assert_eq!(ids, (0..12).chain(16..28).collect::<Vec<_>>());
        let fused = |cores| apic_ids(Am4Topology::with_cores(Am4Cpu::Matisse, cores, true));
        let ids = (0..6).chain(8..14).collect::<Vec<_>>();
        assert_eq!(fused([0b1101_0111, 0]), ids);
        assert_eq!(fused([0, 0b1110_1011]), ids);
    }

    #[test]
    fn rejects_core_counts_the_ccds_cannot_share() {
        assert!(Am4Topology::new(Am4Cpu::Vermeer5950X, 1, false).is_some());
        assert!(Am4Topology::new(Am4Cpu::Vermeer5950X, 7, false).is_none());
        assert!(Am4Topology::new(Am4Cpu::Vermeer5950X, 18, false).is_none());
        assert!(Am4Topology::new(Am4Cpu::Vermeer, 7, false).is_some());
        assert!(Am4Topology::new(Am4Cpu::Vermeer, 9, false).is_none());
        assert!(Am4Topology::with_cores(Am4Cpu::Vermeer, [0x3f, 0x1f], false).is_none());
        assert!(Am4Topology::with_cores(Am4Cpu::Vermeer, [0, 0], false).is_none());
        assert!(Am4Topology::with_cores(Am4Cpu::Raven, [0, 0xf], false).is_none());
        assert!(Am4Topology::with_cores(Am4Cpu::Matisse, [0x13, 0], false).is_none());
    }
}
