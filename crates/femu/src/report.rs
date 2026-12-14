//! Stable, sorted device-relative write sets. Never read a register to
//! construct a snapshot: even a read can acknowledge a pending interrupt.
use femu_core::Trace;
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
    pub snapshot: Option<PathBuf>,
    pub compare: Option<PathBuf>,
}

impl Report {
    pub fn enabled(&self) -> bool {
        self.checkpoint.is_some()
            || self.coverage
            || self.strict
            || self.snapshot.is_some()
            || self.compare.is_some()
    }

    pub fn finish(&self, trace: &Trace) -> Result<(), Box<dyn Error>> {
        let Some(audit) = &trace.audit else {
            return Ok(());
        };
        if audit.truncated {
            return Err("too many distinct accesses for a complete report".into());
        }
        let mut unexpected = 0;
        if self.coverage || self.strict {
            let allowed = self
                .allow
                .as_ref()
                .map(fs::read_to_string)
                .transpose()?
                .unwrap_or_default();
            let allowed: BTreeSet<_> = allowed.lines().map(str::trim).collect();
            eprintln!("model gaps (count, classification, target+offset/bytes):");
            for (key, n) in &audit.gaps {
                let known = allowed.contains(key.as_str());
                if !known {
                    unexpected += 1;
                }
                eprintln!("{n:9} {key}{}", if known { " [allowed]" } else { "" });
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
        if self.strict && unexpected > 0 {
            return Err(format!("{unexpected} unexpected model gaps").into());
        }
        Ok(())
    }
}
