//! What a NOR flash chip does with programs and erases over time: they take a
//! while, and the chip ignores further ones until it is done. If the power
//! goes away meanwhile, the array is left in between.

use std::ops::Range;

use femu_bus::Clock;

use crate::flash::{NorFlash, NorFlashInner};
use crate::violation::SpiViolation;

/// Times from the MT25QL512ABB datasheet (typical values).
pub const PAGE_PROGRAM_NS: u64 = 120_000;
/// From the W25Q01JV datasheet.
const WRITE_STATUS_NS: u64 = 10_000_000;

/// ORed into the bytes that an erase had not finished when the power went.
/// Because it only sets bits, a torn byte can still equal the old byte or `0xff`.
pub const TEAR_ERASE_MASK: u8 = 0xa5;

/// The erase commands, by how much they erase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Erase {
    Sector4K,
    Block32K,
    Block64K,
    Chip,
}

impl Erase {
    /// How long it takes, from the MT25QL512ABB datasheet (typical values).
    pub const fn duration_ns(self) -> u64 {
        match self {
            Self::Sector4K => 50_000_000,
            Self::Block32K => 100_000_000,
            Self::Block64K => 150_000_000,
            Self::Chip => 153_000_000_000,
        }
    }

    /// What it erases of a chip of `len` bytes, if sent with `addr`.
    fn range(self, addr: usize, len: usize) -> Range<usize> {
        let size = match self {
            Self::Sector4K => 4 << 10,
            Self::Block32K => 32 << 10,
            Self::Block64K => 64 << 10,
            Self::Chip => return 0..len,
        };
        let start = (addr & !(size - 1)) % len;
        start..(start + size).min(len)
    }
}

/// A planned power cut in the nth program or erase, `fraction` of which is done.
#[derive(Clone, Copy, Default)]
enum Cut {
    #[default]
    None,
    Armed {
        remaining: u32,
        fraction: f64,
    },
    Fired,
}

pub(crate) enum Operation {
    /// `len` bytes from `first` within the page, going on at its start.
    Program {
        first: usize,
        len: usize,
    },
    Erase,
}

/// A program or erase that the chip is busy with. The array has its result
/// already. The old bytes are kept to undo what a power cut stops.
struct InFlight {
    operation: Operation,
    at: usize,
    old: Vec<u8>,
    start: u64,
    end: u64,
}

/// The part of [`NorFlash`] that has to do with time.
#[derive(Default)]
pub(crate) struct Progress {
    /// Without one, the chip is as fast as the bus.
    clock: Option<Clock>,
    busy_until: u64,
    in_flight: Option<InFlight>,
    cut: Cut,
}

impl Progress {
    fn now(&self) -> u64 {
        self.clock.as_ref().map_or(0, Clock::now)
    }

    fn busy(&self) -> bool {
        self.now() < self.busy_until
    }

    /// Whether the chip has power and nothing to do.
    fn ready(&self) -> bool {
        !self.busy() && !matches!(self.cut, Cut::Fired)
    }

    fn begin(&mut self, duration_ns: u64) -> Range<u64> {
        let now = self.now();
        let duration_ns = self.clock.as_ref().map_or(0, |_| duration_ns);
        self.busy_until = now + duration_ns;
        now..self.busy_until
    }
}

impl NorFlashInner {
    fn begin(&mut self, operation: Operation, range: Range<usize>, duration_ns: u64) {
        let time = self.progress.begin(duration_ns);
        self.progress.in_flight = Some(InFlight {
            operation,
            at: range.start,
            old: self.data[range].to_vec(),
            start: time.start,
            end: time.end,
        });
    }

    /// Cuts the power if it was planned for this command, whose effect on the
    /// array is in place.
    fn maybe_cut(&mut self) {
        let Cut::Armed {
            remaining,
            fraction,
        } = &mut self.progress.cut
        else {
            return;
        };
        *remaining -= 1;
        if *remaining == 0 {
            let fraction = *fraction;
            self.progress.cut = Cut::Fired;
            self.tear(fraction);
        }
    }

    /// Undoes what the running command has not done at `fraction` of its time.
    fn tear(&mut self, fraction: f64) {
        let Some(command) = self.progress.in_flight.take() else {
            return;
        };
        self.progress.busy_until = 0;
        self.revision += 1;
        let done = |len: usize| (len as f64 * fraction.clamp(0.0, 1.0)) as usize;
        let InFlight { at, old, .. } = command;
        match command.operation {
            Operation::Program { first, len } => {
                for i in done(len)..len {
                    let i = (first + i) % old.len();
                    self.data[at + i] = old[i];
                }
            }
            // The cells read as neither the old nor the new value.
            Operation::Erase => {
                for i in done(old.len())..old.len() {
                    self.data[at + i] = old[i] | TEAR_ERASE_MASK;
                }
            }
        }
    }
}

impl NorFlash {
    /// Lets programs and erases take as long as on a real chip.
    pub fn set_clock(&self, clock: Clock) {
        self.inner.borrow_mut().progress.clock = Some(clock);
    }

    /// Whether a program or erase is still running (`WIP` in the status register).
    pub fn busy(&self) -> bool {
        let progress = &mut self.inner.borrow_mut().progress;
        let busy = progress.busy();
        if !busy {
            // What it finished can't be undone. These may be many old bytes.
            progress.in_flight = None;
        }
        busy
    }

    /// The first status register, with `WIP` while the chip is busy.
    pub fn status_now(&self) -> u8 {
        self.status() | u8::from(self.busy())
    }

    /// Whether the chip ignores `opcode` because it is busy. Records that.
    pub fn ignores(&self, opcode: u8) -> bool {
        // Status reads, and suspend, resume and reset, which this model lacks.
        let accepted = matches!(
            opcode,
            0x05 | 0x15 | 0x35 | 0x70 | 0x75 | 0xb0 | 0x7a | 0x30 | 0x66 | 0x99
        );
        let ignored = !accepted && self.busy();
        // A write enable is spent by then, so losing WRDI does no harm.
        // MegaRAC sends it after every command.
        if ignored && opcode != 0x04 {
            self.record_violation(SpiViolation::CommandWhileBusy { opcode });
        }
        ignored
    }

    /// When the chip is done with what it does.
    pub fn busy_until(&self) -> u64 {
        self.inner.borrow().progress.busy_until
    }

    /// A page program command. The chip ignores it without a write enable,
    /// which it uses up, and while it is busy. Returns the page.
    pub fn start_program(&self, addr: u32, bytes: &[u8]) -> Option<Range<usize>> {
        let enabled = self.wel();
        self.set_wel(false);
        if bytes.is_empty() || !enabled || !self.inner.borrow().progress.ready() {
            return None;
        }
        let (page, first) = self.page(addr)?;
        let program = Operation::Program {
            first,
            len: bytes.len().min(page.len()),
        };
        self.inner
            .borrow_mut()
            .begin(program, page.clone(), PAGE_PROGRAM_NS);
        self.program_page(addr, bytes);
        self.inner.borrow_mut().maybe_cut();
        Some(page)
    }

    /// An erase command. The chip ignores it without a write enable, which it
    /// uses up, and while it is busy. Returns what it erases.
    pub fn start_erase(&self, addr: u32, erase: Erase) -> Option<Range<usize>> {
        if !self.wel() {
            return None;
        }
        let range = {
            let mut inner = self.inner.borrow_mut();
            let len = inner.data.len();
            if len == 0 || !inner.progress.ready() {
                return None;
            }
            let range = erase.range(addr as usize, len);
            inner.begin(Operation::Erase, range.clone(), erase.duration_ns());
            inner.erases += 1;
            inner.revision += 1;
            inner.data[range.clone()].fill(0xff);
            inner.maybe_cut();
            range
        };
        self.set_wel(false);
        Some(range)
    }

    /// Sends the write enable for `opcode`, as controllers do that sequence
    /// commands themselves. Returns whether the chip takes both.
    pub fn enable_write(&self, opcode: u8) -> bool {
        let taken = !self.ignores(opcode);
        if taken {
            self.set_wel(true);
        }
        taken
    }

    /// A write of the first status register, unless the chip is busy.
    pub fn start_write_status(&self, value: u8) {
        if self.inner.borrow().progress.ready() {
            self.write_status(value);
            self.start_write_registers();
        }
    }

    /// The chip is busy with a write of status registers that the caller keeps.
    pub fn start_write_registers(&self) {
        self.set_wel(false);
        let progress = &mut self.inner.borrow_mut().progress;
        if progress.ready() {
            progress.begin(WRITE_STATUS_NS);
        }
    }

    /// Lose power in the `n`th program or erase from now, when `fraction` of
    /// it is done. The chip then ignores further ones.
    pub fn plan_power_cut(&self, n: u32, fraction: f64) {
        self.inner.borrow_mut().progress.cut = if n > 0 {
            Cut::Armed {
                remaining: n,
                fraction,
            }
        } else {
            Cut::None
        };
    }

    /// A command that whoever sends it waits for, such as the PSP.
    pub(crate) fn at_once(&self, operation: Operation, range: Range<usize>, effect: impl FnOnce()) {
        if self.cut_happened() {
            return;
        }
        let running = {
            let mut inner = self.inner.borrow_mut();
            let progress = &mut inner.progress;
            let running = (progress.busy_until, progress.in_flight.take());
            inner.begin(operation, range, 0);
            running
        };
        effect();
        self.inner.borrow_mut().maybe_cut();
        if !self.cut_happened() {
            // No time passed for a command that was running before.
            let progress = &mut self.inner.borrow_mut().progress;
            (progress.busy_until, progress.in_flight) = running;
        }
    }

    /// The planned power cut, with the programs and erases that are left
    /// until then.
    pub fn planned_cut(&self) -> Option<(u32, f64)> {
        match self.inner.borrow().progress.cut {
            Cut::Armed {
                remaining,
                fraction,
            } => Some((remaining, fraction)),
            Cut::None | Cut::Fired => None,
        }
    }

    /// Whether the planned power cut happened.
    pub fn cut_happened(&self) -> bool {
        matches!(self.inner.borrow().progress.cut, Cut::Fired)
    }

    /// The power goes away now. What the chip is busy with stays unfinished.
    pub fn power_off(&self) {
        let mut inner = self.inner.borrow_mut();
        let now = inner.progress.now();
        match &inner.progress.in_flight {
            Some(InFlight { start, end, .. }) if now < *end => {
                let fraction = (now - start) as f64 / (end - start) as f64;
                inner.tear(fraction);
            }
            _ => inner.progress.in_flight = None,
        }
    }
}
