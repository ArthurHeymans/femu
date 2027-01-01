//! Execution policy is independent of board construction and diagnostics.
use crate::{cli::Options, drives::Drive};
use femu_bus::Clock;
use femu_core::{Audit, Recent, Runnable, StopReason, Trace};
use femu_pc::{Chipset, CpuModel, Machine, uart::Uart};
use femu_spi::NorFlash;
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

#[derive(Debug)]
pub(super) struct SerialStep {
    pub after: Vec<u8>,
    pub send: Vec<u8>,
}

pub(super) struct Console {
    expected: Option<String>,
    seen: Rc<Cell<bool>>,
    steps: Vec<SerialStep>,
    input: Rc<RefCell<VecDeque<u8>>>,
}
impl Console {
    pub fn new(expected: Option<String>, steps: Vec<SerialStep>) -> Result<Self, String> {
        if expected.as_deref() == Some("") {
            return Err("--expect-serial needs nonempty text".into());
        }
        if steps.iter().any(|s| s.after.is_empty()) {
            return Err("--serial-send needs nonempty trigger text".into());
        }
        Ok(Self {
            expected,
            seen: Rc::default(),
            steps,
            input: Rc::default(),
        })
    }
    pub fn writer(&self) -> Box<dyn Write> {
        enum Action {
            Send(Vec<u8>),
            Expect,
        }
        let mut actions: Vec<(Action, Vec<u8>)> = self
            .steps
            .iter()
            .map(|s| (Action::Send(s.send.clone()), s.after.clone()))
            .collect();
        if let Some(text) = &self.expected {
            actions.push((Action::Expect, text.as_bytes().to_vec()));
        }
        if actions.is_empty() {
            return Box::new(io::stderr());
        }
        let seen = self.seen.clone();
        let input = self.input.clone();
        let ready = self.input.clone();
        on_serial_bytes(
            Box::new(io::stderr()),
            actions,
            move || ready.borrow().is_empty(),
            move |action| match action {
                Action::Send(bytes) => input.borrow_mut().extend(bytes),
                Action::Expect => seen.set(true),
            },
        )
    }
    /// Whether `--serial-send` steps were given.
    pub fn scripted(&self) -> bool {
        !self.steps.is_empty()
    }
    /// The next byte of console input that is due, if any.
    fn next_input(&self) -> Option<u8> {
        self.input.borrow_mut().pop_front()
    }
    /// Types the next due byte on `uart` once the firmware took the last one.
    pub fn type_on(&self, uart: &mut Uart) {
        if uart.rx_empty()
            && let Some(byte) = self.next_input()
        {
            uart.receive(&[byte]);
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
    on_serial_bytes(
        inner,
        actions
            .into_iter()
            .map(|(action, needle)| (action, needle.into_bytes())),
        || true,
        apply,
    )
}

/// Like [`on_serial`], with raw byte needles and a `ready` gate that pauses
/// matching while queued input from a previous action is still draining.
pub(super) fn on_serial_bytes<T: 'static>(
    inner: Box<dyn Write>,
    actions: impl IntoIterator<Item = (T, Vec<u8>)>,
    ready: impl Fn() -> bool + 'static,
    apply: impl FnMut(T) + 'static,
) -> Box<dyn Write> {
    let pending: VecDeque<_> = actions.into_iter().collect();
    if pending.is_empty() {
        return inner;
    }
    Box::new(Matcher {
        inner,
        pending,
        ready,
        apply,
        tail: VecDeque::new(),
    })
}

struct Matcher<T, R, F> {
    inner: Box<dyn Write>,
    pending: VecDeque<(T, Vec<u8>)>,
    ready: R,
    apply: F,
    tail: VecDeque<u8>,
}
impl<T, R: Fn() -> bool, F: FnMut(T)> Write for Matcher<T, R, F> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = self.inner.write(buf)?;
        for &byte in &buf[..n] {
            if !(self.ready)() {
                continue;
            }
            let Some((_, needle)) = self.pending.front() else {
                break;
            };
            self.tail.push_back(byte);
            while self.tail.len() > needle.len() {
                self.tail.pop_front();
            }
            if self.tail == *needle {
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
    /// The one that `--flash-cut` or `--bmc-flash-cut` asked for.
    PowerCut,
    Stopped(StopReason),
}
impl Outcome {
    pub fn check(self, options: &Options, trace: &Trace) -> Result<(), Box<dyn Error>> {
        let passed = match self {
            Self::Serial | Self::Write | Self::PowerCut => Ok(()),
            _ if options.report.checkpoint.is_some() => Err("missing write milestone".into()),
            Self::Reset => Err("platform reset limit reached".into()),
            _ if options.console.expected.is_some() => Err(format!(
                "missing serial milestone: {:?}",
                options.console.expected.as_deref().unwrap()
            )
            .into()),
            Self::Stopped(StopReason::Halted) | Self::Limit => Ok(()),
            Self::Stopped(_) => Err("emulation stopped abnormally".into()),
        };
        let report = options.report.finish(trace, passed.is_ok());
        passed.and(report)
    }
}

/// Fails a run that should have ended in a power cut and did not.
pub(super) fn check_cut(flash: &NorFlash) -> Result<(), String> {
    match flash.planned_cut() {
        Some((left, _)) => Err(format!(
            "--flash-cut: no power cut, {left} more flash programs or erases to go"
        )),
        None => Ok(()),
    }
}

/// What ends a run between two instructions: a reset or a power cut.
pub(super) fn ends(reset: bool, flash: &NorFlash) -> Option<Outcome> {
    if flash.cut_happened() {
        Some(Outcome::PowerCut)
    } else {
        reset.then_some(Outcome::Reset)
    }
}

/// Runs the machine until something stops it. `end` is asked before every
/// burst of instructions.
pub(super) fn execute<M: Runnable>(
    machine: &mut M,
    options: &Options,
    max_instructions: u64,
    mut end: impl FnMut(&mut M) -> Option<Outcome>,
) -> Result<Outcome, Box<dyn Error>> {
    let mut recent = Recent::default();
    let stop = loop {
        let ended = end(machine);
        if let Some(Outcome::PowerCut) = ended {
            break Outcome::PowerCut;
        }
        if machine.trace().audit.as_ref().is_some_and(Audit::reached) {
            break Outcome::Write;
        }
        if options.console.seen.get() {
            break Outcome::Serial;
        }
        if let Some(outcome) = ended {
            break outcome;
        }
        if machine.instructions() >= max_instructions {
            break Outcome::Limit;
        }
        if !options.instructions {
            // Keys are due at exact instruction counts.
            let keys = options.keys.iter().map(|&(when, _)| when);
            let next_key = keys.filter(|&when| when > machine.instructions()).min();
            let limit = next_key.map_or(max_instructions, |when| when.min(max_instructions));
            let before = machine.instructions();
            if let Err(stop) = machine.burst(limit, &mut recent) {
                break Outcome::Stopped(stop);
            }
            // The last instruction may have been the one to stop at.
            if machine.instructions() > before {
                continue;
            }
        }
        let at = machine.pc();
        recent.push(at);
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
        Outcome::PowerCut => "power cut during the planned flash write".into(),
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
    fn cmos_image(&mut self) -> [u8; 256];
    fn flash_image(&self) -> Vec<u8>;
    fn flash(&self) -> NorFlash;
    fn inject_usb_key(&mut self, _usage: u8) {}
    /// The memory its APOB and fabric describe.
    fn dram(&self) -> femu_amd::dram::Dram;
    /// Break SMN registers for the guest.
    fn set_smn_faults(&mut self, faults: &femu_bus::Faults);
    /// The console, if `--serial-send` can type on it.
    fn console(&mut self) -> Option<&mut Uart> {
        None
    }
}
macro_rules! reboot {
    ($ty:ty $(, bridge: $bridge:ident)? $(, fabric: $fabric:ident)? $(, usb: $usb:ident)? $(, console: $uart:ident)?) => {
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
            fn cmos_image(&mut self) -> [u8; 256] {
                *self.cmos.dump()
            }
            fn flash_image(&self) -> Vec<u8> {
                self.flash_bytes()
            }
            fn flash(&self) -> NorFlash {
                self.spi.flash()
            }
            fn dram(&self) -> femu_amd::dram::Dram {
                self.boot.dram
            }
            fn set_smn_faults(&mut self, faults: &femu_bus::Faults) {
                $(self.$bridge.faults = faults.clone();)?
                $(self.$fabric.set_smn_faults(faults);)?
            }
            $(
                fn inject_usb_key(&mut self, usage: u8) {
                    self.$usb
                        .bus
                        .borrow_mut()
                        .inject_key(&femu_usb::PortPath(vec![2]), 0, usage);
                }
            )?
            $(
                fn console(&mut self) -> Option<&mut Uart> {
                    Some(&mut self.$uart)
                }
            )?
        }
    };
}
reboot!(femu_amd::phoenix::Phoenix, bridge: host_bridge, fabric: peer_fabric, usb: xhci);
reboot!(femu_amd::zeppelin::Zeppelin, bridge: host_bridge, fabric: peer_fabric, usb: xhci, console: com1);
reboot!(femu_amd::sp3::Sp3, fabric: fabric, console: com1);
reboot!(femu_amd::venice::Venice, fabric: fabric, usb: xhci);
reboot!(femu_amd::am4::Am4, bridge: host_bridge, usb: xhci, console: com1);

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
    // Every boot has a new chip with the contents of the last one.
    let mut cut = options.flash_cut;
    for boot in 0..=MAX_RESETS {
        let clock = Clock::new();
        let (mut chipset, mut cpu) = create(flash, clock.clone())?;
        chipset.dram().set_msrs(&mut cpu);
        if let Some(cmos) = &current_cmos {
            chipset.restore_cmos(cmos);
        }
        for (drive, data) in disks.drain(..) {
            chipset.attach(drive, data)?;
        }
        chipset.set_smn_faults(&options.faults);
        let nor = chipset.flash();
        if let Some((n, fraction)) = cut {
            nor.plan_power_cut(n, fraction);
        }
        let base = chipset.reset_base();
        let mut machine = Machine::new(chipset, cpu, clock, trace);
        machine.set_reset_cs_base(base);
        machine.set_fast_forward(options.fast_forward);
        machine.system.faults = options.faults.clone();
        if let Some(seed) = options.jitter {
            machine.set_jitter(seed);
        }
        let mut keys = options.keys.clone();
        keys.sort_by_key(|&(when, _)| when);
        let mut next_key = 0;
        let outcome = execute(&mut machine, options, remaining, |m| {
            if let Some(uart) = m.system.chipset.console() {
                options.console.type_on(uart);
            }
            while next_key < keys.len() && m.system.instructions >= keys[next_key].0 {
                if let Some(usage) = femu_usb::ps2_set1_to_hid_usage(keys[next_key].1) {
                    m.system.chipset.inject_usb_key(usage);
                }
                next_key += 1;
            }
            ends(m.system.chipset.pending(), &nor)
        })?;
        cut = nor.planned_cut();
        report(&mut machine);
        let board = &mut machine.system.chipset;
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
            nor.power_off();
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
        outcome.check(options, &machine.system.trace)?;
        return Ok(check_cut(&nor)?);
    }
    unreachable!()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serial_send_waits_for_drain_before_arming_next_trigger_or_expect() {
        let console = Console::new(
            Some("prompt#".into()),
            vec![
                SerialStep {
                    after: b"login:".to_vec(),
                    send: b"root\r".to_vec(),
                },
                SerialStep {
                    after: b"prompt#".to_vec(),
                    send: b"reboot\r".to_vec(),
                },
            ],
        )
        .unwrap();
        let mut w = console.writer();
        w.write_all(b"login:prompt#").unwrap();
        let drained: Vec<u8> = std::iter::from_fn(|| console.next_input()).collect();
        assert_eq!(drained, b"root\r");
        assert!(!console.seen.get());
        w.write_all(b"prompt#prompt#").unwrap();
        assert!(!console.seen.get(), "expect waits until reboot\\r drains");
        let drained: Vec<u8> = std::iter::from_fn(|| console.next_input()).collect();
        assert_eq!(drained, b"reboot\r");
        w.write_all(b"prompt#").unwrap();
        assert!(console.seen.get());
        assert!(console.scripted());
    }
}
