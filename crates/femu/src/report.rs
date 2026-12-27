//! Stable, sorted device-relative write sets. Never read a register to
//! construct a snapshot: even a read can acknowledge a pending interrupt.
use crate::gaps;
use femu_core::{Audit, Trace};
use std::{
    collections::{BTreeMap, BTreeSet},
    error::Error,
    fmt::Write,
    fs,
    path::PathBuf,
};

#[derive(Default)]
pub(super) struct Report {
    pub checkpoint: Option<(String, u64)>,
    pub coverage: bool,
    pub strict: bool,
    pub allow: Option<PathBuf>,
    pub save_gaps: Option<PathBuf>,
    pub snapshot: Option<PathBuf>,
    pub compare: Option<PathBuf>,
}

impl Report {
    pub fn audit(&self) -> Option<Audit> {
        if self.snapshot.is_some() || self.compare.is_some() {
            Some(Audit::new(self.checkpoint.clone()))
        } else if self.coverage
            || self.strict
            || self.save_gaps.is_some()
            || self.checkpoint.is_some()
        {
            Some(Audit::without_snapshot(self.checkpoint.clone()))
        } else {
            None
        }
    }

    /// `passed` is whether the run did what it was to do. The gaps of one
    /// that did not are no reference.
    pub fn finish(&self, trace: &Trace, passed: bool) -> Result<(), Box<dyn Error>> {
        let Some(audit) = &trace.audit else {
            return Ok(());
        };
        if audit.truncated {
            return Err("too many distinct accesses for a complete report".into());
        }
        let mut unexpected = 0;
        let mut gone = 0;
        if self.coverage || self.strict {
            if audit.absent_pci_probes != 0 {
                eprintln!("absent PCI function probes: {}", audit.absent_pci_probes);
            }
            let allowed = self
                .allow
                .as_ref()
                .map(|path| {
                    fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
                })
                .transpose()?
                .unwrap_or_default();
            let lines = allowed
                .lines()
                .map(str::trim)
                .filter(|line| !line.is_empty());
            let keys: Vec<_> = lines.map(gaps::from_line).collect::<Result<_, _>>()?;
            let mut allowed: BTreeSet<_> = keys.into_iter().flatten().collect();
            eprintln!("model gaps (count, classification, target+offset/bytes):");
            for (key, n) in &audit.gaps {
                let known = allowed.remove(key);
                if !known {
                    unexpected += 1;
                }
                eprintln!("{n:9} {key}{}", if known { " [allowed]" } else { "" });
            }
            // An entry for a gap that was closed would hide its return.
            gone = allowed.len();
            for line in gaps::to_lines(allowed.iter().map(String::as_str)) {
                eprintln!("allowed gap did not occur: {line}");
            }
        }
        if let Some(path) = &self.compare {
            let text = fs::read_to_string(path)?;
            let mut reference = BTreeMap::new();
            for line in text.lines() {
                let (key, value) = line.split_once('\t').ok_or("invalid snapshot row")?;
                if reference
                    .insert(key, u64::from_str_radix(value, 16)?)
                    .is_some()
                {
                    return Err("duplicate snapshot key".into());
                }
            }
            for (key, value) in &audit.writes {
                match reference.remove(key.as_str()) {
                    Some(old) if old == *value => {}
                    Some(old) => eprintln!("changed {key} {old:x} -> {value:x}"),
                    None => eprintln!("added {key} {value:x}"),
                }
            }
            for (key, old) in reference {
                eprintln!("missing {key} {old:x}");
            }
        }
        if let Some(path) = &self.snapshot {
            let mut text = String::new();
            for (key, value) in &audit.writes {
                writeln!(text, "{key}\t{value:x}")?;
            }
            fs::write(path, text)?;
        }
        if self.strict && unexpected + gone > 0 {
            let gone = match gone {
                0 => String::new(),
                n => format!(", {n} allowed ones did not occur"),
            };
            return Err(format!("{unexpected} unexpected model gaps{gone}").into());
        }
        if let Some(path) = &self.save_gaps
            && passed
        {
            let lines = gaps::to_lines(audit.gaps.keys().map(String::as_str));
            let text: String = lines.into_iter().map(|line| line + "\n").collect();
            fs::write(path, text)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::Width;
    use femu_core::{AccessEvent, Coverage};

    #[test]
    fn coverage_does_not_spend_its_budget_on_framebuffer_writes() {
        let report = Report {
            coverage: true,
            checkpoint: Some(("ast_vga+00040000/4".into(), 1)),
            ..Report::default()
        };
        let mut audit = report.audit().unwrap();
        for offset in (0..=0x40000).step_by(4) {
            audit.record(AccessEvent {
                target: "ast_vga",
                offset,
                width: Width::B4,
                write: true,
                value: 1,
                coverage: Coverage::Decoded,
            });
        }
        audit.msr(0, 0x1234, true, 1, Coverage::Unmodelled);
        assert!(audit.reached());
        assert!(audit.writes.is_empty());
        assert!(!audit.truncated);
        assert_eq!(audit.gaps.len(), 1);
    }
}
