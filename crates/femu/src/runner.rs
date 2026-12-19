//! Execution policy is independent of board construction and diagnostics.
use crate::{cli::Options, drives::Drive};
use femu_bus::Clock;
use femu_core::{Audit, Runnable, StopReason, Trace};
use femu_pc::{Chipset, CpuModel, Machine};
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
            Some(text) => {
                let seen = self.seen.clone();
                on_serial(Box::new(io::stderr()), [((), text.clone())], move |()| {
                    seen.set(true)
                })
            }
        }
    }
}

/// Match markers in script order. A later action cannot consume earlier
/// output, even when two actions wait for the same text.
pub(super) fn on_serial<T: 'static>(
    inner: Box<dyn Write>,
    actions: impl IntoIterator<Item = (T, String)>,
    apply: impl FnMut(T) + 'static,
) -> Box<dyn Write> {
    let pending: VecDeque<_> = actions.into_iter().collect();
    if pending.is_empty() {
        return inner;
    }
    Box::new(Matcher {
        inner,
        pending,
        apply,
        tail: VecDeque::new(),
    })
}

struct Matcher<T, F> {
    inner: Box<dyn Write>,
    pending: VecDeque<(T, String)>,
    apply: F,
    tail: VecDeque<u8>,
}
impl<T, F: FnMut(T)> Write for Matcher<T, F> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = self.inner.write(buf)?;
        for &byte in &buf[..n] {
            let Some((_, needle)) = self.pending.front() else {
                break;
            };
            if self.tail.len() == needle.len() {
                self.tail.pop_front();
            }
            self.tail.push_back(byte);
            if self.tail == needle.as_bytes() {
                let (action, _) = self.pending.pop_front().unwrap();
                self.tail.clear();
                (self.apply)(action);
            }
        }
        Ok(n)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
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

pub(super) trait Storage {
    fn attach(&mut self, drive: &Drive, data: Vec<u8>) -> Result<(), String>;
    fn image(&self, drive: &Drive) -> Option<Vec<u8>>;
}

impl Storage for femu_amd::phoenix::Phoenix {
    fn attach(&mut self, drive: &Drive, data: Vec<u8>) -> Result<(), String> {
        self.populate_m2(drive.name, data, drive.fault)
    }
    fn image(&self, drive: &Drive) -> Option<Vec<u8>> {
        self.drives()
            .find(|(name, _)| *name == drive.name)
            .map(|(_, disk)| disk.disk_bytes())
    }
}

macro_rules! single_disk {
    ($($ty:ty),+) => {$(
        impl Storage for $ty {
            fn attach(&mut self, _: &Drive, data: Vec<u8>) -> Result<(), String> {
                self.attach_nvme(data);
                Ok(())
            }
            fn image(&self, _: &Drive) -> Option<Vec<u8>> { self.nvme_disk_bytes() }
        }
    )+};
}
single_disk!(
    femu_amd::zeppelin::Zeppelin,
    femu_amd::sp3::Sp3,
    femu_amd::venice::Venice,
    femu_amd::am4::Am4
);

/// These boards restart via the PSP boot path. Only flash, battery-backed CMOS
/// and NVMe survive. CPU-only resets remain inside Machine.
pub(super) trait Reboot: Chipset + Storage {
    fn pending(&self) -> bool;
    fn reset_base(&self) -> u64;
    fn restore_cmos(&mut self, cmos: &[u8; 256]);
    fn cmos_image(&self) -> [u8; 256];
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
            fn restore_cmos(&mut self, cmos: &[u8; 256]) {
                self.cmos.load(cmos);
            }
            fn cmos_image(&self) -> [u8; 256] {
                *self.cmos.dump()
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
    let mut disks = Vec::new();
    for drive in &options.drives {
        let data =
            std::fs::read(&drive.image).map_err(|e| format!("{}: {e}", drive.image.display()))?;
        disks.push((drive, data));
    }
    let mut current_cmos: Option<[u8; 256]> =
        options.cmos.as_deref().map(read_cmos_file).transpose()?;
    const MAX_RESETS: u32 = 4;
    let mut remaining = options.max_instructions;
    for boot in 0..=MAX_RESETS {
        let clock = Clock::new();
        let (mut chipset, cpu) = create(flash, clock.clone())?;
        if let Some(cmos) = &current_cmos {
            chipset.restore_cmos(cmos);
        }
        for (drive, data) in disks.drain(..) {
            chipset.attach(drive, data)?;
        }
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
            for drive in &options.drives {
                disks.push((
                    drive,
                    board
                        .image(drive)
                        .ok_or_else(|| format!("lost NVMe drive {} at reset", drive.name))?,
                ));
            }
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
        for drive in &options.drives {
            if let Some(path) = &drive.save {
                let bytes = board
                    .image(drive)
                    .ok_or_else(|| format!("lost NVMe drive {}", drive.name))?;
                std::fs::write(path, bytes)?;
            }
        }
        if matches!(outcome, Outcome::Reset) && remaining == 0 {
            return Err("instruction budget exhausted at reset".into());
        }
        return outcome.check(options, &machine.system.trace);
    }
    unreachable!()
}
