//! The access log: one line per access that reached a device or nothing.

use std::fmt::Arguments;
use std::io::{self, BufWriter, Write};

pub struct Trace {
    pub audit: Option<crate::Audit>,
    out: Option<BufWriter<Box<dyn Write>>>,
    /// Optional dedicated high-level firmware event log (SMU/PSP/MPIO/SPI/IPMI/POST/PXE).
    /// Written independently of `out` so `--no-trace --event-log <file>` works at full speed.
    event_log: Option<BufWriter<Box<dyn Write>>>,
    /// `cs:ip` of the instruction being executed.
    pub at: (u16, u64),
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
            at: (0, 0),
            cpu: 0,
            last: String::new(),
            repeats: 0,
            events: 0,
        }
    }

    /// Counts events without formatting or writing them.
    pub fn discard() -> Self {
        Self {
            audit: None,
            out: None,
            event_log: None,
            at: (0, 0),
            cpu: 0,
            last: String::new(),
            repeats: 0,
            events: 0,
        }
    }

    pub(crate) fn text_enabled(&self) -> bool {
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
            writeln!(log, "{cpu}[{:04x}:{:08x}] {what}", self.at.0, self.at.1)?;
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
        let line = format!("{cpu}[{:04x}:{:08x}] {what}", self.at.0, self.at.1);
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
