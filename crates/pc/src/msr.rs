//! Model-specific registers with per-core or package scope, write masks,
//! and lock bits.

use std::collections::BTreeMap;

/// Whether an MSR is private to each core or shared across the package.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MsrScope {
    Core,
    Package,
}

/// Static specification of one model-specific register.
#[derive(Clone, Copy, Debug)]
pub struct MsrSpec {
    pub index: u32,
    pub reset: u64,
    /// Bits software may modify. Zero means read-only.
    pub writable: u64,
    /// If non-zero, once any bit in this mask is set in the register,
    /// subsequent writes are ignored until reset.
    pub lock_mask: u64,
    pub scope: MsrScope,
}

impl MsrSpec {
    /// Core-scoped read/write MSR.
    pub const fn rw(index: u32, reset: u64) -> Self {
        Self {
            index,
            reset,
            writable: u64::MAX,
            lock_mask: 0,
            scope: MsrScope::Core,
        }
    }

    /// Core-scoped read-only MSR.
    pub const fn ro(index: u32, reset: u64) -> Self {
        Self {
            index,
            reset,
            writable: 0,
            lock_mask: 0,
            scope: MsrScope::Core,
        }
    }

    /// Package-shared read/write MSR.
    pub const fn package_rw(index: u32, reset: u64) -> Self {
        Self {
            scope: MsrScope::Package,
            ..Self::rw(index, reset)
        }
    }

    /// Package-shared read-only MSR.
    pub const fn package_ro(index: u32, reset: u64) -> Self {
        Self {
            scope: MsrScope::Package,
            ..Self::ro(index, reset)
        }
    }

    /// The fixed-range MTRRs and `variable` base and mask pairs, all zero after
    /// reset.
    pub fn mtrrs(variable: u32) -> impl Iterator<Item = Self> {
        [0x250, 0x258, 0x259]
            .into_iter()
            .chain(0x268..=0x26f)
            .chain(0x200..0x200 + 2 * variable)
            .map(|index| Self::rw(index, 0))
    }

    pub const fn with_mask(mut self, writable: u64) -> Self {
        self.writable = writable;
        self
    }

    pub const fn with_lock(mut self, lock_mask: u64) -> Self {
        self.lock_mask = lock_mask;
        self
    }

    pub const fn with_scope(mut self, scope: MsrScope) -> Self {
        self.scope = scope;
        self
    }
}

/// Outcome of a software `WRMSR`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MsrWrite {
    Written,
    Locked,
    ReadOnly,
    Unmodelled,
}

#[derive(Clone, Copy, Debug)]
struct Entry {
    value: u64,
    writable: u64,
    lock_mask: u64,
}

impl Entry {
    fn write(&mut self, value: u64) -> MsrWrite {
        if self.lock_mask != 0 && self.value & self.lock_mask != 0 {
            return MsrWrite::Locked;
        }
        if self.writable == 0 {
            return MsrWrite::ReadOnly;
        }
        self.value = self.value & !self.writable | value & self.writable;
        MsrWrite::Written
    }
}

/// All model-specific registers of a multi-core, multi-socket processor.
#[derive(Clone)]
pub struct MsrBank {
    packages: Vec<BTreeMap<u32, Entry>>,
    core_sockets: Vec<u8>,
    cores: Vec<BTreeMap<u32, Entry>>,
}

impl MsrBank {
    pub fn new(specs: &[MsrSpec], core_count: usize) -> Self {
        Self::new_with_sockets(specs, &vec![0u8; core_count])
    }

    pub fn new_with_sockets(specs: &[MsrSpec], core_sockets: &[u8]) -> Self {
        let socket_count = core_sockets
            .iter()
            .copied()
            .max()
            .map_or(1, |max| usize::from(max) + 1);
        let mut packages = vec![BTreeMap::new(); socket_count];
        let mut cores = vec![BTreeMap::new(); core_sockets.len()];
        for spec in specs {
            let entry = Entry {
                value: spec.reset,
                writable: spec.writable,
                lock_mask: spec.lock_mask,
            };
            match spec.scope {
                MsrScope::Package => {
                    for pkg in &mut packages {
                        pkg.insert(spec.index, entry);
                    }
                }
                MsrScope::Core => {
                    for bank in &mut cores {
                        bank.insert(spec.index, entry);
                    }
                }
            }
        }
        Self {
            packages,
            core_sockets: core_sockets.to_vec(),
            cores,
        }
    }

    pub fn read(&self, core: usize, index: u32) -> Option<u64> {
        let pkg = usize::from(self.core_sockets[core]);
        self.cores[core]
            .get(&index)
            .or_else(|| self.packages[pkg].get(&index))
            .map(|entry| entry.value)
    }

    pub fn write(&mut self, core: usize, index: u32, value: u64) -> MsrWrite {
        if let Some(entry) = self.cores[core].get_mut(&index) {
            return entry.write(value);
        }
        let pkg = usize::from(self.core_sockets[core]);
        if let Some(entry) = self.packages[pkg].get_mut(&index) {
            return entry.write(value);
        }
        // Keep unmodelled writes per core so firmware reads back what it wrote.
        self.cores[core].insert(
            index,
            Entry {
                value,
                writable: u64::MAX,
                lock_mask: 0,
            },
        );
        MsrWrite::Unmodelled
    }

    /// Sets a register directly from hardware (bypassing write masks and locks),
    /// e.g. reset-time BSP flag or CPUID microcode signature load.
    pub fn set_raw(&mut self, core: usize, index: u32, value: u64) {
        if let Some(entry) = self.cores[core].get_mut(&index) {
            entry.value = value;
            return;
        }
        let pkg = usize::from(self.core_sockets[core]);
        if let Some(entry) = self.packages[pkg].get_mut(&index) {
            entry.value = value;
            return;
        }
        self.cores[core].insert(
            index,
            Entry {
                value,
                writable: u64::MAX,
                lock_mask: 0,
            },
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn core_package_mask_and_lock_semantics() {
        let specs = [
            MsrSpec::rw(0x1b, 0xfee0_0800),
            MsrSpec::rw(0x3a, 0).with_mask(0x7).with_lock(1),
            MsrSpec::package_rw(0x199, 0x100),
            MsrSpec::ro(0xfe, 0x508),
        ];
        let mut bank = MsrBank::new(&specs, 2);

        // Per-core isolation.
        assert_eq!(bank.write(0, 0x1b, 0xfee0_0900), MsrWrite::Written);
        assert_eq!(bank.read(0, 0x1b), Some(0xfee0_0900));
        assert_eq!(bank.read(1, 0x1b), Some(0xfee0_0800));

        // Package-shared MSR.
        assert_eq!(bank.write(0, 0x199, 0x200), MsrWrite::Written);
        assert_eq!(bank.read(1, 0x199), Some(0x200));

        // Read-only MSR.
        assert_eq!(bank.write(0, 0xfe, 0), MsrWrite::ReadOnly);
        assert_eq!(bank.read(0, 0xfe), Some(0x508));

        // Lockable MSR on core 0 only; core 1 remains unlocked.
        assert_eq!(bank.write(0, 0x3a, 0xff), MsrWrite::Written);
        assert_eq!(bank.read(0, 0x3a), Some(0x7));
        assert_eq!(bank.write(0, 0x3a, 0x0), MsrWrite::Locked);
        assert_eq!(bank.read(0, 0x3a), Some(0x7));
        assert_eq!(bank.write(1, 0x3a, 0x4), MsrWrite::Written);
        assert_eq!(bank.read(1, 0x3a), Some(0x4));
    }
}
