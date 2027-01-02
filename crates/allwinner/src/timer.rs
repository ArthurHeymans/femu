//! The timers and the watchdog that Allwinner chips have had since the A10.

use femu_bus::{Clock, Device, Line, Width};
use femu_core::fabric::{ticks, time_of};
use tock_registers::LocalRegisterCopy;
use tock_registers::register_bitfields;

register_bitfields![u32,
    CONTROL [
        ENABLE OFFSET(0) NUMBITS(1) [],
        /// Loads the interval and clears itself.
        RELOAD OFFSET(1) NUMBITS(1) [],
        SOURCE OFFSET(2) NUMBITS(2) [
            Losc = 0,
            Osc24M = 1
        ],
        PRESCALE OFFSET(4) NUMBITS(3) [],
        SINGLE OFFSET(7) NUMBITS(1) []
    ]
];

/// A timer that counts down.
#[derive(Clone, Copy)]
struct Timer {
    control: LocalRegisterCopy<u32, CONTROL::Register>,
    interval: u32,
    /// The count at `since`.
    count: u32,
    since: u64,
}

impl Default for Timer {
    fn default() -> Self {
        Self {
            control: LocalRegisterCopy::new(0),
            interval: 0,
            count: 0,
            since: 0,
        }
    }
}

impl Timer {
    /// Counts per second.
    fn rate(&self) -> u64 {
        let source = match self.control.read_as_enum(CONTROL::SOURCE) {
            Some(CONTROL::SOURCE::Value::Losc) => 32_768,
            _ => u64::from(crate::OSC24M),
        };
        source >> self.control.read(CONTROL::PRESCALE)
    }

    fn running(&self) -> bool {
        self.control.is_set(CONTROL::ENABLE)
    }

    /// Counts that passed since [`Self::since`].
    fn passed(&self, now: u64) -> u64 {
        ticks(now.saturating_sub(self.since), self.rate())
    }

    fn value(&self, now: u64) -> u32 {
        if !self.running() {
            return self.count;
        }
        u32::try_from(self.passed(now)).map_or(0, |passed| self.count.saturating_sub(passed))
    }

    /// When the count gets to zero.
    fn expires(&self) -> Option<u64> {
        let counts = self.running() && self.count != 0;
        counts.then(|| self.since + time_of(self.count.into(), self.rate()))
    }

    /// Goes on from zero. Returns whether it got there.
    fn tick(&mut self, now: u64) -> bool {
        let Some(at) = self.expires().filter(|&at| at <= now) else {
            return false;
        };
        self.since = at;
        if self.control.is_set(CONTROL::SINGLE) {
            self.control.modify(CONTROL::ENABLE::CLEAR);
            self.count = 0;
        } else {
            // Of several periods that passed at once only the last counts.
            self.count = self.interval;
            if let Some(period) = self.expires().map(|end| end - at).filter(|&ns| ns > 0) {
                self.since = at + (now - at) / period * period;
            }
        }
        true
    }

    fn set_control(&mut self, value: u32, now: u64) {
        self.count = self.value(now);
        self.since = now;
        self.control.set(value);
        if self.control.is_set(CONTROL::RELOAD) {
            self.count = self.interval;
            self.control.modify(CONTROL::RELOAD::CLEAR);
        }
    }
}

/// Where the watchdog of a chip is in the block, and what its bits are.
#[derive(Clone, Copy, Debug)]
pub enum WatchdogKind {
    /// A10 and A20: control at 90h, mode at 94h with the enable in bit 0 and
    /// the reset in bit 1.
    Sun4i,
    /// A31 and later: control at B0h, configuration at B4h, mode at B8h.
    Sun6i,
    /// D1: as before, but the control of the reset only takes writes with a key
    /// in the upper half.
    Sun20i,
}

/// What the upper half of a write has to be on the D1.
const KEY: u32 = 0x16aa;

struct Watchdog {
    kind: WatchdogKind,
    config: u32,
    mode: u32,
    restarted: u64,
}

impl Watchdog {
    /// When it resets the chip.
    fn expires(&self) -> Option<u64> {
        let (resets, interval) = match self.kind {
            WatchdogKind::Sun4i => (self.mode & 3 == 3, self.mode >> 3 & 0xf),
            WatchdogKind::Sun6i | WatchdogKind::Sun20i => (
                self.mode & 1 != 0 && self.config & 3 == 1,
                self.mode >> 4 & 0xf,
            ),
        };
        // 0.5, 1, 2, 3, 4, 5, 6, 8, 10, 12, 14 and 16 seconds.
        let half_seconds = match interval {
            0 => 1,
            n @ 1..=6 => 2 * n,
            n => 4 * n - 12,
        };
        resets.then(|| self.restarted + u64::from(half_seconds) * 500_000_000)
    }

    fn read(&self, offset: u64) -> Option<u32> {
        match (self.kind, offset) {
            (WatchdogKind::Sun4i, 0x90) => Some(0),
            (WatchdogKind::Sun4i, 0x94) => Some(self.mode),
            (WatchdogKind::Sun4i, _) => None,
            (_, 0xa0 | 0xa4 | 0xb0) => Some(0),
            (_, 0xb4) => Some(self.config),
            (_, 0xb8) => Some(self.mode),
            _ => None,
        }
    }

    fn write(&mut self, offset: u64, value: u32, now: u64) {
        let locked = matches!(self.kind, WatchdogKind::Sun20i) && value >> 16 != KEY;
        match (self.kind, offset) {
            (WatchdogKind::Sun20i, 0xb4 | 0xb8) if locked => {}
            (WatchdogKind::Sun4i, 0x90) if value & 1 != 0 => self.restarted = now,
            // The key makes a stray write harmless.
            (WatchdogKind::Sun6i | WatchdogKind::Sun20i, 0xb0)
                if value & 0x1fff == 0xa57 << 1 | 1 =>
            {
                self.restarted = now;
            }
            (WatchdogKind::Sun6i | WatchdogKind::Sun20i, 0xb4) => self.config = value & 0xffff,
            (WatchdogKind::Sun4i, 0x94) | (WatchdogKind::Sun6i | WatchdogKind::Sun20i, 0xb8) => {
                self.mode = value & 0xffff;
                self.restarted = now;
            }
            _ => {}
        }
    }
}

/// The timer block.
pub struct Timers {
    clock: Clock,
    timers: Vec<Timer>,
    lines: Vec<Line>,
    enabled: u32,
    pending: u32,
    watchdog: Watchdog,
}

impl Timers {
    /// As many timers as `lines`, which are their interrupts.
    pub fn new(clock: Clock, lines: Vec<Line>, watchdog: WatchdogKind) -> Self {
        Self {
            clock,
            timers: vec![Timer::default(); lines.len()],
            lines,
            enabled: 0,
            pending: 0,
            watchdog: Watchdog {
                kind: watchdog,
                config: 1,
                mode: 0,
                restarted: 0,
            },
        }
    }

    pub fn tick(&mut self) {
        let now = self.clock.now();
        for (n, timer) in self.timers.iter_mut().enumerate() {
            self.pending |= u32::from(timer.tick(now)) << n;
        }
        for (n, line) in self.lines.iter().enumerate() {
            line.set(self.pending & self.enabled & 1 << n != 0);
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let timers = self.timers.iter().filter_map(Timer::expires);
        timers.chain(self.watchdog.expires()).min()
    }

    /// Whether the watchdog ran out.
    pub fn bites(&self) -> bool {
        let now = self.clock.now();
        self.watchdog.expires().is_some_and(|at| at <= now)
    }

    fn timer_at(&self, offset: u64) -> Option<(usize, u64)> {
        let at = offset.checked_sub(0x10)?;
        let n = (at / 0x10) as usize;
        (n < self.timers.len()).then_some((n, at % 0x10))
    }
}

impl Device for Timers {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        self.tick();
        let now = self.clock.now();
        if let Some((n, register)) = self.timer_at(offset) {
            let timer = &self.timers[n];
            return match register {
                0x0 => timer.control.get(),
                0x4 => timer.interval,
                0x8 => timer.value(now),
                _ => 0,
            }
            .into();
        }
        match offset {
            0x00 => self.enabled,
            0x04 => self.pending,
            _ => self.watchdog.read(offset).unwrap_or(0),
        }
        .into()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        self.tick();
        let now = self.clock.now();
        let value = value as u32;
        if let Some((n, register)) = self.timer_at(offset) {
            let timer = &mut self.timers[n];
            match register {
                0x0 => timer.set_control(value, now),
                0x4 => timer.interval = value,
                0x8 => {
                    timer.count = value;
                    timer.since = now;
                }
                _ => {}
            }
        } else {
            match offset {
                0x00 => self.enabled = value,
                0x04 => self.pending &= !value,
                _ => self.watchdog.write(offset, value, now),
            }
        }
        self.tick();
    }

    fn storage_only(&self, offset: u64) -> bool {
        offset > 4 && self.timer_at(offset).is_none() && self.watchdog.read(offset).is_none()
    }

    fn name(&self, offset: u64) -> Option<String> {
        if let Some((n, register)) = self.timer_at(offset) {
            let register = match register {
                0x0 => "control",
                0x4 => "interval",
                0x8 => "count",
                _ => return None,
            };
            return Some(format!("timer{n}_{register}"));
        }
        match offset {
            0x00 => Some("irq_enable".into()),
            0x04 => Some("irq_status".into()),
            _ => self.watchdog.read(offset).map(|_| "watchdog".into()),
        }
    }

    fn reset(&mut self) {
        self.timers.fill(Timer::default());
        self.enabled = 0;
        self.pending = 0;
        self.watchdog.config = 1;
        self.watchdog.mode = 0;
        self.tick();
    }
}
