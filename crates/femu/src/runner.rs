//! Execution policy is independent of board construction and diagnostics.
use crate::cli::Options;
use femu_bus::Clock;
use femu_core::{Audit, Runnable, StopReason, Trace};
use femu_pc::{Chipset, CpuModel, Machine};
use std::{
    cell::{Cell, RefCell},
    collections::VecDeque,
    error::Error,
    io::{self, Write},
    path::Path,
    rc::Rc,
};

pub(super) fn read_cmos_file(path: &Path) -> Result<[u8; 256], Box<dyn Error>> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    bytes.try_into().map_err(|v: Vec<u8>| {
        format!(
            "{}: CMOS image must be 256 bytes, got {}",
            path.display(),
            v.len()
        )
        .into()
    })
}

pub(super) struct Console {
    expected: Option<String>,
    seen: Rc<Cell<bool>>,
    scripted: bool,
    script: Rc<RefCell<Script>>,
}

struct ScriptStep {
    after: Vec<u8>,
    send: Vec<u8>,
}

/// Console input sent in order: each step's bytes go out once its trigger
/// text has been printed after the previous step finished draining.
/// `--expect-serial` only counts output printed after the last step went out.
#[derive(Default)]
struct Script {
    steps: VecDeque<ScriptStep>,
    input: VecDeque<u8>,
}

impl Console {
    pub fn new(expected: Option<String>, sends: Vec<(Vec<u8>, Vec<u8>)>) -> Result<Self, String> {
        if expected.as_deref() == Some("") {
            return Err("--expect-serial needs nonempty text".into());
        }
        if sends.iter().any(|(after, _)| after.is_empty()) {
            return Err("--serial-send needs nonempty trigger text".into());
        }
        let scripted = !sends.is_empty();
        let steps = sends
            .into_iter()
            .map(|(after, send)| ScriptStep { after, send })
            .collect();
        Ok(Self {
            expected,
            seen: Rc::default(),
            scripted,
            script: Rc::new(RefCell::new(Script {
                steps,
                input: VecDeque::new(),
            })),
        })
    }
    pub fn writer(&self) -> Box<dyn Write> {
        if self.expected.is_none() && !self.scripted {
            return Box::new(io::stderr());
        }
        Box::new(Matcher {
            needle: self.expected.clone().unwrap_or_default().into_bytes(),
            seen: self.seen.clone(),
            script: self.script.clone(),
            tail: VecDeque::new(),
        })
    }
    /// Whether `--serial-send` steps were given.
    pub fn scripted(&self) -> bool {
        self.scripted
    }
    /// The next byte of console input that is due, if any.
    pub fn next_input(&self) -> Option<u8> {
        self.script.borrow_mut().input.pop_front()
    }
}
struct Matcher {
    needle: Vec<u8>,
    seen: Rc<Cell<bool>>,
    script: Rc<RefCell<Script>>,
    tail: VecDeque<u8>,
}
impl Matcher {
    fn observe(&mut self, byte: u8) {
        let mut script = self.script.borrow_mut();
        // Wait until the previous step's bytes have drained before arming the
        // next trigger or `--expect-serial`.
        if !script.input.is_empty() {
            return;
        }
        let needle = match script.steps.front() {
            Some(step) => step.after.as_slice(),
            None => self.needle.as_slice(),
        };
        if needle.is_empty() {
            return;
        }
        self.tail.push_back(byte);
        while self.tail.len() > needle.len() {
            self.tail.pop_front();
        }
        if self.tail != needle {
            return;
        }
        self.tail.clear();
        match script.steps.pop_front() {
            Some(step) => script.input.extend(step.send),
            None => self.seen.set(true),
        }
    }
}
impl Write for Matcher {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = io::stderr().write(buf)?;
        for &byte in &buf[..n] {
            self.observe(byte);
        }
        Ok(n)
    }
    fn flush(&mut self) -> io::Result<()> {
        io::stderr().flush()
    }
}

pub(super) enum Outcome {
    Limit,
    Reset,
    Serial,
    Write,
    Stopped(StopReason),
}
impl Outcome {
    pub fn check(self, options: &Options, trace: &Trace) -> Result<(), Box<dyn Error>> {
        options.report.finish(trace)?;
        match self {
            Self::Serial | Self::Write => Ok(()),
            _ if options.report.checkpoint.is_some() => Err("missing write milestone".into()),
            Self::Reset => Err("platform reset limit reached".into()),
            _ if options.console.expected.is_some() => Err(format!(
                "missing serial milestone: {:?}",
                options.console.expected.as_deref().unwrap()
            )
            .into()),
            Self::Stopped(StopReason::Halted) | Self::Limit => Ok(()),
            Self::Stopped(_) => Err("emulation stopped abnormally".into()),
        }
    }
}

pub(super) fn execute<M: Runnable>(
    machine: &mut M,
    options: &Options,
    max_instructions: u64,
    mut reset: impl FnMut(&mut M) -> bool,
) -> Result<Outcome, Box<dyn Error>> {
    let mut recent = VecDeque::with_capacity(64);
    let stop = loop {
        if machine.trace().audit.as_ref().is_some_and(Audit::reached) {
            break Outcome::Write;
        }
        if options.console.seen.get() {
            break Outcome::Serial;
        }
        if reset(machine) {
            break Outcome::Reset;
        }
        if machine.instructions() >= max_instructions {
            break Outcome::Limit;
        }
        let at = machine.pc();
        if recent.len() == recent.capacity() {
            recent.pop_front();
        }
        recent.push_back(at);
        if options.instructions {
            let text = machine.disassemble();
            let note = format_args!("[{at}] {text}");
            machine.trace_mut().note(note)?;
        }
        if let Err(stop) = machine.step() {
            break Outcome::Stopped(stop);
        }
    };
    machine.trace_mut().flush()?;
    machine.report_gaps();
    for (addr, len, path) in &options.dumps {
        let mut bytes = vec![0u8; *len];
        let got = machine.peek_memory(*addr, &mut bytes);
        std::fs::write(path, &bytes[..got]).map_err(|e| format!("{}: {e}", path.display()))?;
    }

    let reason = match &stop {
        Outcome::Limit => "instruction limit reached".into(),
        Outcome::Reset => "platform reset requested".into(),
        Outcome::Write => "write milestone reached".into(),
        Outcome::Serial => "serial milestone reached".into(),
        Outcome::Stopped(StopReason::Halted) => "processor halted with interrupts disabled".into(),
        Outcome::Stopped(StopReason::Fault(fault)) => format!("fault {fault}"),
        Outcome::Stopped(StopReason::Unimplemented(what)) => format!("unimplemented: {what}"),
        Outcome::Stopped(StopReason::FetchedUnmapped(addr)) => {
            format!("executed unmapped memory at {addr:#010x}")
        }
        Outcome::Stopped(StopReason::Trace(error)) => {
            return Err(io::Error::new(error.kind(), error.to_string()).into());
        }
    };
    eprintln!("stopped: {reason}");
    eprintln!(
        "{} instructions, {} logged accesses",
        machine.instructions(),
        machine.trace().events
    );
    let path: Vec<_> = recent.iter().map(|pc| pc.short()).collect();
    eprintln!("last instructions: {}", path.join(" "));
    eprintln!("next: {}", machine.disassemble());
    machine.dump_state();
    Ok(stop)
}

/// These boards restart via the PSP boot path. Only flash, battery-backed CMOS
/// and NVMe survive. CPU-only resets remain inside Machine.
pub(super) trait Reboot: Chipset {
    fn pending(&self) -> bool;
    fn reset_base(&self) -> u64;
    fn restore(&mut self, cmos: Option<&[u8; 256]>, disk: Option<Vec<u8>>);
    fn cmos_image(&self) -> [u8; 256];
    fn disk_image(&self) -> Option<Vec<u8>>;
    fn flash_image(&self) -> Vec<u8>;
    fn inject_usb_key(&mut self, _usage: u8) {}
}
macro_rules! reboot {
    ($ty:ty $(, $usb:ident)?) => {
        impl Reboot for $ty {
            fn pending(&self) -> bool {
                self.reset_pending()
            }
            fn reset_base(&self) -> u64 {
                self.boot.reset_cs_base
            }
            fn restore(&mut self, cmos: Option<&[u8; 256]>, disk: Option<Vec<u8>>) {
                if let Some(data) = cmos {
                    self.cmos.load(data);
                }
                if let Some(data) = disk {
                    self.attach_nvme(data);
                }
            }
            fn cmos_image(&self) -> [u8; 256] {
                *self.cmos.dump()
            }
            fn disk_image(&self) -> Option<Vec<u8>> {
                self.nvme_disk_bytes()
            }
            fn flash_image(&self) -> Vec<u8> {
                self.flash_bytes()
            }
            $(
                fn inject_usb_key(&mut self, usage: u8) {
                    self.$usb
                        .bus
                        .borrow_mut()
                        .inject_key(&femu_usb::PortPath(vec![2]), 0, usage);
                }
            )?
        }
    };
}
reboot!(femu_amd::phoenix::Phoenix, xhci);
reboot!(femu_amd::zeppelin::Zeppelin);
reboot!(femu_amd::sp3::Sp3);
reboot!(femu_amd::venice::Venice, xhci);
reboot!(femu_amd::am4::Am4, xhci);

pub(super) fn rebooting<C: Reboot>(
    options: &Options,
    mut flash: Vec<u8>,
    mut trace: Trace,
    mut create: impl FnMut(Vec<u8>, Clock) -> Result<(C, CpuModel), Box<dyn Error>>,
    mut report: impl FnMut(&mut Machine<C>),
) -> Result<(), Box<dyn Error>> {
    let mut disk_data = match &options.disk {
        Some(path) => Some(std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?),
        None => None,
    };
    let mut current_cmos: Option<[u8; 256]> =
        options.cmos.as_deref().map(read_cmos_file).transpose()?;
    const MAX_RESETS: u32 = 4;
    let mut remaining = options.max_instructions;
    for boot in 0..=MAX_RESETS {
        let clock = Clock::new();
        let (mut chipset, cpu) = create(flash, clock.clone())?;
        chipset.restore(current_cmos.as_ref(), disk_data.take());
        let base = chipset.reset_base();
        let mut machine = Machine::new(chipset, cpu, clock, trace);
        machine.set_reset_cs_base(base);
        let mut keys = options.keys.clone();
        keys.sort_by_key(|&(when, _)| when);
        let mut next_key = 0;
        let outcome = execute(&mut machine, options, remaining, |m| {
            while next_key < keys.len() && m.system.instructions >= keys[next_key].0 {
                if let Some(usage) = femu_usb::ps2_set1_to_hid_usage(keys[next_key].1) {
                    m.system.chipset.inject_usb_key(usage);
                }
                next_key += 1;
            }
            m.system.chipset.pending()
        })?;
        report(&mut machine);
        let board = &machine.system.chipset;
        remaining = remaining.saturating_sub(machine.system.instructions);
        current_cmos = Some(board.cmos_image());
        if matches!(outcome, Outcome::Reset) && boot < MAX_RESETS && remaining > 0 {
            flash = board.flash_image();
            disk_data = board.disk_image();
            trace = machine.system.trace;
            eprintln!("[reset] 0xcf9 system reset (boot #{})", boot + 1);
            continue;
        }
        if let Some(path) = &options.save_flash {
            std::fs::write(path, board.flash_image())?;
        }
        if let Some(path) = &options.save_cmos {
            std::fs::write(path, board.cmos_image())?;
        }
        if let Some(path) = &options.save_disk
            && let Some(bytes) = board.disk_image()
        {
            std::fs::write(path, bytes)?;
        }
        if matches!(outcome, Outcome::Reset) && remaining == 0 {
            return Err("instruction budget exhausted at reset".into());
        }
        return outcome.check(options, &machine.system.trace);
    }
    unreachable!()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn console(expected: Option<&str>, sends: &[(&str, &[u8])]) -> Console {
        let sends = sends
            .iter()
            .map(|(after, bytes)| (after.as_bytes().to_vec(), bytes.to_vec()))
            .collect();
        Console::new(expected.map(str::to_owned), sends).unwrap()
    }

    fn drain(console: &Console) -> Vec<u8> {
        std::iter::from_fn(|| console.next_input()).collect()
    }

    #[test]
    fn sends_follow_their_triggers_in_order() {
        let c = console(None, &[("login:", b"root\r"), ("# ", b"ls\r")]);
        let mut w = c.writer();
        w.write_all(b"# boot\n").unwrap();
        assert!(drain(&c).is_empty(), "second trigger before the first");
        w.write_all(b"host login:").unwrap();
        // Trigger does not advance until queued input drains.
        w.write_all(b"# ").unwrap();
        assert_eq!(drain(&c), b"root\r");
        w.write_all(b"# ").unwrap();
        assert_eq!(drain(&c), b"ls\r");
        assert!(c.scripted());
    }

    #[test]
    fn expect_counts_only_after_the_last_send() {
        let c = console(Some("prompt#"), &[("prompt#", b"reboot\r")]);
        let mut w = c.writer();
        w.write_all(b"prompt#").unwrap();
        assert!(!c.seen.get(), "first prompt consumed by the send");
        w.write_all(b"prompt#").unwrap();
        assert!(!c.seen.get(), "not armed until reboot\\r drains");
        assert_eq!(drain(&c), b"reboot\r");
        w.write_all(b"booting\nprompt#").unwrap();
        assert!(c.seen.get());
    }

    #[test]
    fn trigger_split_across_writes() {
        let c = console(None, &[("cairn#", b"help\r")]);
        let mut w = c.writer();
        w.write_all(b"cai").unwrap();
        w.write_all(b"rn#").unwrap();
        assert_eq!(drain(&c), b"help\r");
    }

    #[test]
    fn empty_trigger_rejected() {
        assert!(Console::new(None, vec![(Vec::new(), b"x".to_vec())]).is_err());
    }
}
