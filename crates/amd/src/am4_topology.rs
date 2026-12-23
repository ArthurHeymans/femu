//! Enabled CCDs, cores and threads of an AM4 processor.
//!
//! Fuses, APOB core map, SMU thread launch, APIC IDs and CPUID all have to name
//! the same threads. They derive from one [`Am4Topology`].

use femu_pc::CpuTopology;

use crate::psp_boot::Am4Cpu;

/// Thread bits a core complex takes in the SMU thread-enable register.
const LAUNCH_BITS_PER_CCX: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Am4Topology {
    cpu: Am4Cpu,
    ccds: usize,
    cores_per_ccd: usize,
    smt: bool,
}

/// One logical processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Am4Thread {
    pub ccd: usize,
    pub ccx: usize,
    /// Physical core slot within the CCX.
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
        cores.is_multiple_of(ccds).then_some(Self {
            cpu,
            ccds,
            cores_per_ccd: cores / ccds,
            smt,
        })
    }

    pub const fn cpu(self) -> Am4Cpu {
        self.cpu
    }

    pub const fn ccds(self) -> usize {
        self.ccds
    }

    pub const fn cores_per_ccd(self) -> usize {
        self.cores_per_ccd
    }

    pub const fn threads_per_core(self) -> usize {
        1 + self.smt as usize
    }

    pub const fn logical_processors(self) -> usize {
        self.ccds * self.cores_per_ccd * self.threads_per_core()
    }

    /// Enabled physical cores of one CCD, one bit per core.
    pub const fn core_mask(self) -> u32 {
        (1 << self.cores_per_ccd) - 1
    }

    /// Enabled cores in each of the two complexes of a CCD.
    pub fn cores_per_ccx(self) -> [usize; 2] {
        let first = self.cores_per_ccd.min(self.cpu.cores_per_ccx());
        [first, self.cores_per_ccd - first]
    }

    /// Logical processors in APIC ID order, the BSP first. The ID has the field
    /// widths AGESA derives from the core count (`AmdCcxZen3Dxe`, SMN
    /// `2000_2fec`), so a 6+6 core part leaves a gap between its CCDs.
    pub fn threads(self) -> impl Iterator<Item = Am4Thread> {
        let threads = self.threads_per_core();
        let ccd_shift = (self.cores_per_ccd.next_power_of_two() * threads).trailing_zeros();
        let slots = self.cpu.cores_per_ccx();
        (0..self.ccds).flat_map(move |ccd| {
            (0..self.cores_per_ccd).flat_map(move |core| {
                (0..threads).map(move |thread| Am4Thread {
                    ccd,
                    ccx: core / slots,
                    core: core % slots,
                    thread,
                    apic_id: ((ccd as u32) << ccd_shift) | (core * threads + thread) as u32,
                })
            })
        })
    }

    /// CPUID view of every logical processor.
    pub fn cpu_topologies(self) -> Vec<CpuTopology> {
        let cores = self.logical_processors();
        self.threads()
            .map(|t| CpuTopology {
                apic_id: t.apic_id,
                cores,
                threads_per_core: self.threads_per_core() as u8,
                socket: 0,
                die: t.ccd as u8,
                sockets: 1,
                dies_per_socket: self.ccds as u8,
                apic_socket_shift: (cores.next_power_of_two().trailing_zeros() as u8).max(4),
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

    fn apic_ids(cpu: Am4Cpu, cores: usize, smt: bool) -> Vec<u32> {
        Am4Topology::new(cpu, cores, smt)
            .unwrap()
            .threads()
            .map(|t| t.apic_id)
            .collect()
    }

    /// InstLatx64 CPUID dumps of retail parts: a 5950X numbers its 32 threads
    /// 0..=31, a 5900X skips 12..=15.
    #[test]
    fn dual_ccd_apic_ids_match_retail_parts() {
        let ids = apic_ids(Am4Cpu::Vermeer5950X, 16, true);
        assert_eq!(ids, (0..32).collect::<Vec<_>>());
        let ids = apic_ids(Am4Cpu::Vermeer5950X, 12, true);
        assert_eq!(ids, (0..12).chain(16..28).collect::<Vec<_>>());
    }

    #[test]
    fn rejects_core_counts_the_ccds_cannot_share() {
        assert!(Am4Topology::new(Am4Cpu::Vermeer5950X, 1, false).is_some());
        assert!(Am4Topology::new(Am4Cpu::Vermeer5950X, 7, false).is_none());
        assert!(Am4Topology::new(Am4Cpu::Vermeer5950X, 18, false).is_none());
        assert!(Am4Topology::new(Am4Cpu::Vermeer, 7, false).is_some());
        assert!(Am4Topology::new(Am4Cpu::Vermeer, 9, false).is_none());
    }
}
