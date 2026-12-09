//! The access log: one line per access that reached a device or nothing.

use std::fmt::Arguments;
use std::io::{self, BufWriter, Write};

pub struct Trace {
    out: Option<BufWriter<Box<dyn Write>>>,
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
            out: Some(BufWriter::new(out)),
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
            out: None,
            at: (0, 0),
            cpu: 0,
            last: String::new(),
            repeats: 0,
            events: 0,
        }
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
        Ok(())
    }
}
