//! Execution policy is independent of board construction and diagnostics.
use crate::cli::Options;
use femu_bus::Clock;
use femu_pc::{Chipset, CpuModel, Machine, Stop, Trace};
use femu_x86::{Trap, seg};
use std::{
    cell::Cell,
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
}
impl Console {
    pub fn new(expected: Option<String>) -> Result<Self, String> {
        if expected.as_deref() == Some("") {
            return Err("--expect-serial needs nonempty text".into());
        }
        Ok(Self {
            expected,
            seen: Rc::default(),
        })
    }
    pub fn writer(&self) -> Box<dyn Write> {
        match &self.expected {
            None => Box::new(io::stderr()),
            Some(text) => Box::new(Matcher {
                needle: text.as_bytes().to_vec(),
                seen: self.seen.clone(),
                tail: VecDeque::new(),
            }),
        }
    }
}
struct Matcher {
    needle: Vec<u8>,
    seen: Rc<Cell<bool>>,
    tail: VecDeque<u8>,
}
impl Write for Matcher {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = io::stderr().write(buf)?;
        for &byte in &buf[..n] {
            if self.tail.len() == self.needle.len() {
                self.tail.pop_front();
            }
            self.tail.push_back(byte);
            if self.tail == self.needle {
                self.seen.set(true);
            }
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
    Stopped(Stop),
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
            Self::Stopped(Stop::Halted) | Self::Limit => Ok(()),
            Self::Stopped(_) => Err("emulation stopped abnormally".into()),
        }
    }
}

pub(super) fn execute<C: Chipset>(
    machine: &mut Machine<C>,
    options: &Options,
    max_instructions: u64,
    mut reset: impl FnMut(&mut Machine<C>) -> bool,
) -> Result<Outcome, Box<dyn Error>> {
    let mut recent = VecDeque::with_capacity(64);
    let stop = loop {
        if machine
            .system
            .trace
            .audit
            .as_ref()
            .is_some_and(femu_pc::Audit::reached)
        {
            break Outcome::Write;
        }
        if options.console.seen.get() {
            break Outcome::Serial;
        }
        if reset(machine) {
            break Outcome::Reset;
        }
        if machine.system.instructions >= max_instructions {
            break Outcome::Limit;
        }
        let at = (machine.cpus[0].seg[seg::CS].selector, machine.cpus[0].ip);
        if recent.len() == recent.capacity() {
            recent.pop_front();
        }
        recent.push_back(at);
        if options.instructions {
            let text = machine.disassemble();
            let note = format_args!("[{:04x}:{:08x}] {text}", at.0, at.1);
            machine.system.trace.note(note)?;
        }
        if let Err(stop) = machine.step() {
            break Outcome::Stopped(stop);
        }
    };
    machine.system.trace.flush()?;
    if let Some(audit) = &mut machine.system.trace.audit {
        machine.system.chipset.report_gaps(audit);
    }
    for (addr, len, path) in &options.dumps {
        let mut bytes = vec![0u8; *len];
        let access = femu_pc::Access {
            write: false,
            fetch: false,
            smm: false,
        };
        let got = machine.system.chipset.peek(*addr, access, &mut bytes);
        std::fs::write(path, &bytes[..got]).map_err(|e| format!("{}: {e}", path.display()))?;
    }

    let reason = match &stop {
        Outcome::Limit => "instruction limit reached".into(),
        Outcome::Reset => "platform reset requested".into(),
        Outcome::Write => "write milestone reached".into(),
        Outcome::Serial => "serial milestone reached".into(),
        Outcome::Stopped(Stop::Halted) => "processor halted with interrupts disabled".into(),
        Outcome::Stopped(Stop::Trap(Trap::Fault(fault))) => format!("fault {fault:?}"),
        Outcome::Stopped(Stop::Trap(Trap::Unimplemented(what))) => format!("unimplemented: {what}"),
        Outcome::Stopped(Stop::FetchedUnmapped(addr)) => {
            format!("executed unmapped memory at {addr:#010x}")
        }
        Outcome::Stopped(Stop::Trace(error)) => {
            return Err(io::Error::new(error.kind(), error.to_string()).into());
        }
    };
    eprintln!("stopped: {reason}");
    eprintln!(
        "{} instructions, {} logged accesses",
        machine.system.instructions, machine.system.trace.events
    );
    let path: Vec<_> = recent
        .iter()
        .map(|(cs, ip)| format!("{cs:04x}:{ip:x}"))
        .collect();
    eprintln!("last instructions: {}", path.join(" "));
    eprintln!("next: {}", machine.disassemble());
    eprintln!("{}", machine.cpus[0]);
    if machine.cpus.len() > 1 {
        eprintln!("cpu1:\n{}", machine.cpus[1]);
    }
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
