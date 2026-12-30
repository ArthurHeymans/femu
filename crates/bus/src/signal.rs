//! What connects devices besides the bus: interrupt lines and time.

use std::cell::Cell;
use std::rc::Rc;

/// A wire from one device to another, such as an interrupt request.
///
/// The driver sets the level; the receiver reads it, and can also ask
/// whether it rose since it last asked, so a pulse shorter than the
/// receiver's polling interval is not lost. Clones are the same wire.
#[derive(Debug, Clone, Default)]
pub struct Line(Rc<LineState>);

#[derive(Debug, Default)]
struct LineState {
    level: Cell<bool>,
    rose: Cell<bool>,
    /// Set when the level changes.
    changed: Rc<Cell<bool>>,
}

impl Line {
    pub fn new() -> Self {
        Self::default()
    }

    /// A line that sets `changed` with every change of its level, so that who
    /// watches many lines need not look at each.
    pub fn with_flag(changed: Rc<Cell<bool>>) -> Self {
        Self(Rc::new(LineState {
            changed,
            ..LineState::default()
        }))
    }

    pub fn set(&self, level: bool) {
        if level == self.0.level.replace(level) {
            return;
        }
        if level {
            self.0.rose.set(true);
        }
        self.0.changed.set(true);
    }

    /// Low then high: one rising edge, leaving the line high.
    pub fn pulse(&self) {
        self.set(false);
        self.set(true);
    }

    pub fn level(&self) -> bool {
        self.0.level.get()
    }

    /// Whether the line rose since the last call.
    pub fn take_edge(&self) -> bool {
        self.0.rose.replace(false)
    }
}

/// The machine's time in nanoseconds since power-on. The machine advances
/// it as instructions run; devices read it. Clones are the same clock.
#[derive(Debug, Clone, Default)]
pub struct Clock(Rc<Cell<u64>>);

impl Clock {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn now(&self) -> u64 {
        self.0.get()
    }

    pub fn advance(&self, nanoseconds: u64) {
        self.0.set(self.0.get() + nanoseconds);
    }
}

/// When a tick next has something to do, for as long as software reaches no
/// register before. It is a promise: whoever ticks may leave out every tick
/// until then. In order, so that the least of several is that of all of them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum NextTick {
    /// Any tick may find something, such as memory that is polled. Also the
    /// answer of a model that cannot tell.
    Every,
    /// Not before this time on the [`Clock`], in nanoseconds.
    At(u64),
    /// Only an access gives it something to do.
    OnAccess,
}

impl NextTick {
    /// For a model that only waits for `deadline`, if for anything.
    pub fn at_deadline(deadline: Option<u64>) -> Self {
        deadline.map_or(Self::OnAccess, Self::At)
    }

    /// The time it waits for, if it waits for one.
    pub fn deadline(self) -> Option<u64> {
        match self {
            Self::At(time) => Some(time),
            Self::Every | Self::OnAccess => None,
        }
    }

    /// Whether a tick at `now` may find something to do.
    pub fn is_due(self, now: u64) -> bool {
        match self {
            Self::Every => true,
            Self::At(time) => now >= time,
            Self::OnAccess => false,
        }
    }
}

/// The device an access was decoded to.
pub struct Hit<'a> {
    pub device: &'a mut dyn crate::Device,
    pub offset: u64,
    /// What the access log calls the device.
    pub label: std::borrow::Cow<'static, str>,
    pub kind: HitKind,
}

/// What an access reached, apart from which device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HitKind {
    /// A register, which the access log shows.
    Register,
    /// Plumbing, which the access log leaves out.
    Quiet,
    /// Read-only memory: a write goes nowhere.
    Rom,
    /// Read-write memory, as is all of the 4 KiB page around the address.
    Ram,
}

impl<'a> Hit<'a> {
    pub fn new(
        device: &'a mut dyn crate::Device,
        offset: u64,
        label: impl Into<std::borrow::Cow<'static, str>>,
    ) -> Self {
        Self {
            device,
            offset,
            label: label.into(),
            kind: HitKind::Register,
        }
    }

    pub fn quiet(mut self) -> Self {
        self.kind = HitKind::Quiet;
        self
    }

    /// The device is a [`Ram`](crate::Ram) and backs the whole 4 KiB page
    /// around the address, for the same kind of access.
    pub fn ram(mut self) -> Self {
        self.kind = HitKind::Ram;
        self
    }

    pub fn rom(mut self) -> Self {
        self.kind = HitKind::Rom;
        self
    }
}
