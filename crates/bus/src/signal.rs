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
}

impl Line {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set(&self, level: bool) {
        if level && !self.0.level.get() {
            self.0.rose.set(true);
        }
        self.0.level.set(level);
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

/// The device an access was decoded to.
pub struct Hit<'a> {
    pub device: &'a mut dyn crate::Device,
    pub offset: u64,
    /// What the access log calls the device.
    pub label: std::borrow::Cow<'static, str>,
    /// Plain memory and plumbing, which the access log leaves out.
    pub quiet: bool,
    /// Read-only memory: a write goes nowhere.
    pub rom: bool,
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
            quiet: false,
            rom: false,
        }
    }

    pub fn quiet(mut self) -> Self {
        self.quiet = true;
        self
    }

    pub fn rom(mut self) -> Self {
        self.rom = true;
        self.quiet()
    }
}
