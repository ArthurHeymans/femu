//! The access log: one line per access that reached a device or nothing.

use std::fmt::{self, Arguments};
use std::io::{self, BufWriter, Write};

use femu_bus::{Hit, HitKind, Width};

use crate::{AccessEvent, Coverage};

/// An access of a processor outside of its main memory.
#[derive(Clone, Copy, Debug)]
pub struct Access {
    pub addr: u64,
    pub width: Width,
    pub write: bool,
    pub value: u64,
}

/// Program counter representation for trace formatting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pc {
    /// Segmented x86 `cs:ip`.
    Segmented(u16, u64),
    /// Flat address (ARM, RISC-V, etc.).
    Flat(u64),
}

impl Default for Pc {
    fn default() -> Self {
        Self::Segmented(0, 0)
    }
}

impl fmt::Display for Pc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Segmented(cs, ip) => write!(f, "{cs:04x}:{ip:08x}"),
            Self::Flat(addr) => write!(f, "{addr:08x}"),
        }
    }
}

impl Pc {
    /// Compact format used in the recent-instruction history summary.
    pub fn short(self) -> String {
        match self {
            Self::Segmented(cs, ip) => format!("{cs:04x}:{ip:x}"),
            Self::Flat(addr) => format!("{addr:x}"),
        }
    }
}

pub struct Trace {
    pub audit: Option<crate::Audit>,
    out: Option<BufWriter<Box<dyn Write>>>,
    /// Optional dedicated high-level firmware event log (SMU/PSP/MPIO/SPI/IPMI/POST/PXE).
    /// Written independently of `out` so `--no-trace --event-log <file>` works at full speed.
    event_log: Option<BufWriter<Box<dyn Write>>>,
    /// Optional domain prefix (e.g. `"host "` or `"bmc "`) for multi-machine runs.
    pub prefix: &'static str,
    /// Program counter of the instruction being executed.
    pub at: Pc,
    /// Which processor is executing it.
    pub cpu: usize,
    last: String,
    repeats: u64,
    pub events: u64,
}

impl Trace {
    pub fn new(out: Box<dyn Write>) -> Self {
        Self {
            audit: None,
            out: Some(BufWriter::new(out)),
            event_log: None,
            prefix: "",
            at: Pc::default(),
            cpu: 0,
            last: String::new(),
            repeats: 0,
            events: 0,
        }
    }

    /// Notes in the audit and the log that `access` reached `hit`, or nothing.
    /// Plumbing and memory stay out of both.
    pub fn access(&mut self, hit: Option<&Hit<'_>>, access: Access) -> io::Result<()> {
        let Access {
            addr,
            width,
            write,
            value,
        } = access;
        if hit.is_some_and(|hit| hit.kind != HitKind::Register) {
            return Ok(());
        }
        let (target, offset, coverage) = match hit {
            Some(hit) if hit.device.storage_only(hit.offset) => {
                (hit.label.as_ref(), hit.offset, Coverage::StorageOnly)
            }
            Some(hit) => (hit.label.as_ref(), hit.offset, Coverage::Decoded),
            None => ("MEM", addr, Coverage::Unmapped),
        };
        if let Some(audit) = &mut self.audit {
            audit.record(AccessEvent {
                target,
                offset,
                width,
                write,
                value,
                coverage,
            });
        }
        if !self.text_enabled() {
            return Ok(());
        }
        let (op, arrow) = if write {
            ("write", "<=")
        } else {
            ("read", "=>")
        };
        let size = match width {
            Width::B1 => 'b',
            Width::B2 => 'w',
            Width::B4 => 'l',
            Width::B8 => 'q',
        };
        let Some(hit) = hit else {
            return self.event(format_args!(
                "MEM {op}{size} {addr:08x} {arrow} {value:08x}  (unmapped)"
            ));
        };
        let name = hit.device.name(offset);
        let name = name.unwrap_or_else(|| format!("+{offset:#x}"));
        let note = if coverage == Coverage::StorageOnly {
            " (storage)"
        } else {
            ""
        };
        self.event(format_args!(
            "MEM {op}{size} {addr:08x} {arrow} {value:08x}  {target} {name}{note}"
        ))
    }

    /// Counts events without formatting or writing them.
    pub fn discard() -> Self {
        Self {
            audit: None,
            out: None,
            event_log: None,
            prefix: "",
            at: Pc::default(),
            cpu: 0,
            last: String::new(),
            repeats: 0,
            events: 0,
        }
    }

    pub fn text_enabled(&self) -> bool {
        self.out.is_some()
    }

    /// Attaches a dedicated high-level firmware event log writer.
    pub fn set_event_log(&mut self, out: Box<dyn Write>) {
        self.event_log = Some(BufWriter::new(out));
    }

    /// Writes a high-level firmware event (SMU/PSP/MPIO/SPI/IPMI/POST/PXE) to
    /// both the main trace (if enabled) and the dedicated event log (if attached).
    pub fn firmware_event(&mut self, what: Arguments<'_>) -> io::Result<()> {
        if let Some(log) = &mut self.event_log {
            let cpu = match self.cpu {
                0 => String::new(),
                cpu => format!("cpu{cpu} "),
            };
            writeln!(log, "{}{cpu}[{}] {what}", self.prefix, self.at)?;
            log.flush()?;
        }
        self.event(what)
    }

    /// Logs one event. A line identical to the previous one, address
    /// included, is counted instead of printed, which keeps polling loops
    /// readable.
    pub fn event(&mut self, what: Arguments<'_>) -> io::Result<()> {
        self.events += 1;
        if self.out.is_none() {
            return Ok(());
        }
        // The boot processor's lines carry no prefix.
        let cpu = match self.cpu {
            0 => String::new(),
            cpu => format!("cpu{cpu} "),
        };
        let line = format!("{}{cpu}[{}] {what}", self.prefix, self.at);
        if line == self.last {
            self.repeats += 1;
            return Ok(());
        }
        self.flush_repeats()?;
        if let Some(out) = &mut self.out {
            writeln!(out, "{line}")?;
        }
        self.last = line;
        Ok(())
    }

    fn flush_repeats(&mut self) -> io::Result<()> {
        if self.repeats > 0 {
            if let Some(out) = &mut self.out {
                writeln!(out, "    ... {} more", self.repeats)?;
            }
            self.repeats = 0;
        }
        Ok(())
    }

    /// Writes a line that is not an access, such as a disassembled
    /// instruction.
    pub fn note(&mut self, what: Arguments<'_>) -> io::Result<()> {
        if self.out.is_none() {
            return Ok(());
        }
        self.flush_repeats()?;
        self.last.clear();
        if let Some(out) = &mut self.out {
            writeln!(out, "{what}")?;
        }
        Ok(())
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.flush_repeats()?;
        if let Some(out) = &mut self.out {
            out.flush()?;
        }
        if let Some(log) = &mut self.event_log {
            log.flush()?;
        }
        Ok(())
    }
}
