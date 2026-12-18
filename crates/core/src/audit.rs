//! Optional access accounting before the text trace folds repeated polls.

use std::collections::BTreeMap;

use femu_bus::Width;

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum Coverage {
    Decoded,
    Unmapped,
    StorageOnly,
    Unmodelled,
    ReadOnly,
    Locked,
    AssumedSuccess,
}

/// The target is relative to the device, not the BAR chosen by firmware.
/// For an undriven bus use the physical address and the address space instead.
pub struct AccessEvent<'a> {
    pub target: &'a str,
    pub offset: u64,
    pub width: Width,
    pub write: bool,
    pub value: u64,
    pub coverage: Coverage,
}

#[derive(Default)]
pub struct Audit {
    pub gaps: BTreeMap<String, u64>,
    /// Vendor ID reads that found no PCI function, not gaps in MMIO decode.
    pub absent_pci_probes: u64,
    /// Last attempted writes, not register contents. Width is part of the key.
    pub writes: BTreeMap<String, u64>,
    pub truncated: bool,
    checkpoint: Option<(String, u64)>,
    reached: bool,
    omit_snapshot: bool,
}

impl Audit {
    pub fn new(checkpoint: Option<(String, u64)>) -> Self {
        Self {
            checkpoint,
            ..Self::default()
        }
    }

    /// Count gaps and match the checkpoint without retaining attempted writes.
    pub fn without_snapshot(checkpoint: Option<(String, u64)>) -> Self {
        Self {
            omit_snapshot: true,
            ..Self::new(checkpoint)
        }
    }

    pub fn reached(&self) -> bool {
        self.reached
    }

    pub fn record(&mut self, e: AccessEvent<'_>) {
        let track_write = e.write && (!self.omit_snapshot || self.checkpoint.is_some());
        if e.coverage == Coverage::Decoded && !track_write {
            return;
        }
        // Bound memory if a guest scans an unmapped range. Never let a
        // truncated report pass strict validation or become a baseline.
        if self.gaps.len() + self.writes.len() >= 65536 {
            self.truncated = true;
            return;
        }
        let key = format!("{}+{:08x}/{}", e.target, e.offset, e.width.bytes());
        if e.coverage != Coverage::Decoded {
            let op = if e.write { "write" } else { "read" };
            *self
                .gaps
                .entry(format!("{:?} {op} {key}", e.coverage))
                .or_default() += 1;
        }
        if e.write {
            if let Some((target, value)) = &self.checkpoint {
                self.reached |= target == &key && *value == e.value;
            }
            if !self.omit_snapshot {
                self.writes.insert(key, e.value);
            }
        }
    }

    pub fn msr(&mut self, cpu: usize, index: u32, write: bool, value: u64, coverage: Coverage) {
        self.record(AccessEvent {
            target: &format!("cpu{cpu}.msr"),
            offset: index.into(),
            width: Width::B8,
            write,
            value,
            coverage,
        });
    }

    pub fn sysreg(
        &mut self,
        domain: &str,
        index: u32,
        write: bool,
        value: u64,
        coverage: Coverage,
    ) {
        self.record(AccessEvent {
            target: domain,
            offset: index.into(),
            width: Width::B4,
            write,
            value,
            coverage,
        });
    }
}
