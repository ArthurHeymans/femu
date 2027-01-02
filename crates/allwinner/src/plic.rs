//! The interrupt controllers of T-Head cores: a PLIC and a CLINT.

use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Clock, Device, Line, Width};
use femu_core::fabric::{ticks, time_of};
use femu_riscv::c906::{Privilege, interrupt};

use crate::OSC24M;
use crate::chip::Interrupts;

#[derive(Clone, Copy, Debug)]
pub enum Part {
    Plic,
    Clint,
}

/// Sources, of which the first does not exist.
const SOURCES: usize = 176;
const WORDS: usize = SOURCES.div_ceil(32);
/// Machine and supervisor mode.
const CONTEXTS: usize = 2;
/// Lets supervisor mode write to the PLIC.
const DELEGATION: u64 = 0x1f_fffc;

/// The platform-level interrupt controller.
pub struct Plic {
    lines: Vec<Line>,
    priority: [u32; SOURCES],
    enabled: [[u32; WORDS]; CONTEXTS],
    threshold: [u32; CONTEXTS],
    /// Requests that wait to be claimed, and what was claimed and not yet
    /// completed.
    pending: [u32; WORDS],
    claimed: [u32; WORDS],
    delegated: bool,
}

/// What an address in the PLIC is.
enum Register {
    Priority(usize),
    Pending(usize),
    Enable(usize, usize),
    Threshold(usize),
    Claim(usize),
    Delegation,
}

impl Plic {
    fn new() -> Self {
        Self {
            lines: (0..SOURCES).map(|_| Line::new()).collect(),
            priority: [0; SOURCES],
            enabled: [[0; WORDS]; CONTEXTS],
            threshold: [0; CONTEXTS],
            pending: [0; WORDS],
            claimed: [0; WORDS],
            delegated: false,
        }
    }

    fn decode(offset: u64) -> Option<Register> {
        let word = (offset / 4) as usize;
        Some(match offset {
            DELEGATION => Register::Delegation,
            0..0x1000 if word < SOURCES => Register::Priority(word),
            0x1000..0x1080 => Register::Pending(word - 0x400),
            0x2000..0x2100 => Register::Enable((word - 0x800) / 32, word % 32),
            0x20_0000..0x20_2000 => {
                let context = ((offset - 0x20_0000) / 0x1000) as usize;
                match offset % 0x1000 {
                    0 => Register::Threshold(context),
                    4 => Register::Claim(context),
                    _ => return None,
                }
            }
            _ => return None,
        })
    }

    /// Takes requests from the lines. One that came stays, even if its line goes
    /// low again, and the next waits until this one is completed.
    fn sample(&mut self) {
        for (source, line) in self.lines.iter().enumerate().skip(1) {
            let (word, bit) = (source / 32, 1 << (source % 32));
            if (line.take_edge() || line.level()) && self.claimed[word] & bit == 0 {
                self.pending[word] |= bit;
            }
        }
    }

    fn enables(&self, context: usize, source: usize) -> bool {
        let word = self.enabled[context].get(source / 32);
        word.is_some_and(|word| word >> (source % 32) & 1 != 0)
    }

    /// Whether `privilege` gets to `register`. Supervisor mode has its own
    /// threshold and claim register, and the others if machine mode lets it.
    fn open(&self, register: &Register, privilege: Privilege) -> bool {
        match (privilege, register) {
            (Privilege::Machine, _) => true,
            (Privilege::User, _) | (_, Register::Delegation) => false,
            (_, Register::Threshold(1) | Register::Claim(1)) => true,
            _ => self.delegated,
        }
    }

    /// The interrupt that `context` would claim: the highest priority, and the
    /// lowest number among those.
    fn best(&self, context: usize) -> Option<usize> {
        let candidates = (1..SOURCES).filter(|&source| {
            self.enables(context, source) && self.pending[source / 32] >> (source % 32) & 1 != 0
        });
        candidates
            .filter(|&source| self.priority[source] > 0)
            .min_by_key(|&source| (u32::MAX - self.priority[source], source))
    }

    fn signals(&mut self, context: usize) -> bool {
        self.sample();
        let best = self.best(context);
        best.is_some_and(|source| self.priority[source] > self.threshold[context])
    }

    fn read(&mut self, offset: u64, privilege: Privilege) -> u32 {
        self.sample();
        let register = Self::decode(offset).filter(|register| self.open(register, privilege));
        let Some(register) = register else {
            return 0;
        };
        match register {
            Register::Priority(source) => self.priority[source],
            Register::Pending(word) => self.pending.get(word).copied().unwrap_or(0),
            Register::Enable(context, word) => {
                self.enabled[context].get(word).copied().unwrap_or(0)
            }
            Register::Threshold(context) => self.threshold[context],
            Register::Claim(context) => {
                let source = self.best(context).unwrap_or(0);
                if source != 0 {
                    let (word, bit) = (source / 32, 1 << (source % 32));
                    self.pending[word] &= !bit;
                    self.claimed[word] |= bit;
                }
                source as u32
            }
            Register::Delegation => self.delegated.into(),
        }
    }

    fn write(&mut self, offset: u64, value: u32, privilege: Privilege) {
        self.sample();
        let register = Self::decode(offset).filter(|register| self.open(register, privilege));
        let Some(register) = register else {
            return;
        };
        match register {
            // There is no source 0. Priorities have five bits.
            Register::Priority(0) | Register::Pending(_) => {}
            Register::Priority(source) => self.priority[source] = value & 0x1f,
            Register::Enable(context, word) => {
                if let Some(bits) = self.enabled[context].get_mut(word) {
                    *bits = value;
                }
            }
            Register::Threshold(context) => self.threshold[context] = value & 0x1f,
            // Only a context that has the source enabled completes it.
            Register::Claim(context) => {
                let source = value as usize;
                if self.enables(context, source) {
                    self.claimed[source / 32] &= !(1 << (source % 32));
                }
            }
            Register::Delegation => self.delegated = value & 1 != 0,
        }
    }

    fn reset(&mut self) {
        *self = Self {
            lines: std::mem::take(&mut self.lines),
            ..Self::new()
        };
    }
}

/// The registers of the PLIC as software with one privilege gets to them.
struct PlicView {
    plic: Rc<RefCell<Plic>>,
    privilege: Privilege,
}

impl Device for PlicView {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let mut plic = self.plic.borrow_mut();
        plic.read(offset, self.privilege).into()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let mut plic = self.plic.borrow_mut();
        plic.write(offset, value as u32, self.privilege);
    }

    fn storage_only(&self, offset: u64) -> bool {
        Plic::decode(offset).is_none()
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match Plic::decode(offset)? {
            Register::Priority(source) => format!("priority{source}"),
            Register::Pending(word) => format!("pending[{word}]"),
            Register::Enable(context, word) => format!("enable{context}[{word}]"),
            Register::Threshold(context) => format!("threshold{context}"),
            Register::Claim(context) => format!("claim{context}"),
            Register::Delegation => "delegation".into(),
        })
    }

    fn reset(&mut self) {
        self.plic.borrow_mut().reset();
    }
}

/// The core-local interruptor. It has no register for the time itself, which
/// the `time` register of the hart shows.
pub struct Clint {
    clock: Clock,
    software: [bool; 2],
    compare: [u64; 2],
}

/// Machine and supervisor halves of the CLINT.
const M: usize = 0;
const S: usize = 1;

impl Clint {
    fn new(clock: Clock) -> Self {
        Self {
            clock,
            software: [false; 2],
            compare: [u64::MAX; 2],
        }
    }

    fn time(&self) -> u64 {
        ticks(self.clock.now(), OSC24M.into())
    }

    /// Which timer a word of a compare register belongs to, and its shift.
    fn compare_at(offset: u64) -> Option<(usize, u32)> {
        match offset {
            0x4000 => Some((M, 0)),
            0x4004 => Some((M, 32)),
            0xd000 => Some((S, 0)),
            0xd004 => Some((S, 32)),
            _ => None,
        }
    }

    fn software_at(offset: u64) -> Option<usize> {
        match offset {
            0x0000 => Some(M),
            0xc000 => Some(S),
            _ => None,
        }
    }

    fn levels(&self) -> u64 {
        let now = self.time();
        let bits = [
            (self.software[M], interrupt::MACHINE_SOFTWARE),
            (self.software[S], interrupt::SUPERVISOR_SOFTWARE),
            (now >= self.compare[M], interrupt::MACHINE_TIMER),
            (now >= self.compare[S], interrupt::SUPERVISOR_TIMER),
        ];
        let set = bits.into_iter().filter(|(level, _)| *level);
        set.fold(0, |all, (_, bit)| all | bit)
    }

    fn next_event_ns(&self) -> Option<u64> {
        let now = self.time();
        let waiting = self.compare.into_iter().filter(|&at| at > now);
        waiting
            .min()
            .filter(|&at| at != u64::MAX)
            .map(|at| time_of(at, OSC24M.into()))
    }
}

impl Device for Clint {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        if let Some((timer, shift)) = Self::compare_at(offset) {
            return self.compare[timer] >> shift & 0xffff_ffff;
        }
        Self::software_at(offset).map_or(0, |half| self.software[half].into())
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        if let Some((timer, shift)) = Self::compare_at(offset) {
            let compare = &mut self.compare[timer];
            *compare = *compare & !(0xffff_ffff << shift) | (value & 0xffff_ffff) << shift;
        } else if let Some(half) = Self::software_at(offset) {
            self.software[half] = value & 1 != 0;
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        Self::compare_at(offset).is_none() && Self::software_at(offset).is_none()
    }

    fn name(&self, offset: u64) -> Option<String> {
        let half = |n: usize| if n == M { 'm' } else { 's' };
        if let Some((timer, shift)) = Self::compare_at(offset) {
            return Some(format!("{}timecmp[{}]", half(timer), shift / 32));
        }
        Self::software_at(offset).map(|n| format!("{}sip", half(n)))
    }

    fn reset(&mut self) {
        *self = Self::new(self.clock.clone());
    }
}

pub struct TheadInterrupts {
    plic: Rc<RefCell<Plic>>,
    machine: PlicView,
    supervisor: PlicView,
    user: PlicView,
    clint: Clint,
}

impl TheadInterrupts {
    /// The inputs of the hart, in the bit positions of `mip`.
    pub fn levels(&mut self) -> u64 {
        let mut plic = self.plic.borrow_mut();
        let external = [
            (plic.signals(0), interrupt::MACHINE_EXTERNAL),
            (plic.signals(1), interrupt::SUPERVISOR_EXTERNAL),
        ];
        let set = external.into_iter().filter(|(level, _)| *level);
        set.fold(self.clint.levels(), |all, (_, bit)| all | bit)
    }
}

impl Interrupts for TheadInterrupts {
    type Part = Part;
    type Origin = Privilege;

    fn new(clock: &Clock) -> Self {
        let plic = Rc::new(RefCell::new(Plic::new()));
        let view = |privilege| PlicView {
            plic: plic.clone(),
            privilege,
        };
        Self {
            machine: view(Privilege::Machine),
            supervisor: view(Privilege::Supervisor),
            user: view(Privilege::User),
            plic,
            clint: Clint::new(clock.clone()),
        }
    }

    fn line(&self, number: u32) -> Line {
        self.plic.borrow().lines[number as usize].clone()
    }

    fn part(&mut self, part: Part, origin: Privilege) -> &mut dyn Device {
        match (part, origin) {
            (Part::Plic, Privilege::Machine) => &mut self.machine,
            (Part::Plic, Privilege::Supervisor) => &mut self.supervisor,
            (Part::Plic, Privilege::User) => &mut self.user,
            (Part::Clint, _) => &mut self.clint,
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.clint.next_event_ns()
    }

    fn reset(&mut self) {
        self.plic.borrow_mut().reset();
        self.clint.reset();
    }
}
