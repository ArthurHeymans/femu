//! The 8254 interval timer, with the timer bits of the system control port.
//!
//! Counting follows the machine clock. Modes 2 and 3 are periodic and mode 0
//! counts down once; the hardware-triggered modes 1 and 5 count like mode 0.
//! The status half of the read-back command is not modelled.

use femu_bus::{Clock, Device, Line, Width};

/// Input clock of all three counters.
const HERTZ: u128 = 1_193_182;
/// The refresh request bit of the system control port toggles at this rate.
const REFRESH_NANOSECONDS: u64 = 15_085;

#[derive(Default)]
struct Channel {
    mode: u8,
    /// Bit 0: the low byte is accessed; bit 1: the high byte.
    access: u8,
    reload: u16,
    /// The low byte of a two-byte write, waiting for the high byte.
    pending_low: Option<u8>,
    /// A two-byte read is half done.
    read_high_next: bool,
    latched: Option<u16>,
    /// When the count was loaded; `None` while there is nothing to count.
    started: Option<u64>,
}

impl Channel {
    fn period(&self) -> u128 {
        if self.reload == 0 {
            0x1_0000
        } else {
            self.reload.into()
        }
    }

    fn periodic(&self) -> bool {
        matches!(self.mode, 2 | 3)
    }

    /// Input clock pulses counted since the count was loaded.
    fn elapsed(&self, now: u64) -> u128 {
        let started = self.started.unwrap_or(now);
        u128::from(now - started) * HERTZ / 1_000_000_000
    }

    fn count(&self, now: u64) -> u16 {
        let (elapsed, period) = (self.elapsed(now), self.period());
        match self.mode {
            2 => (period - elapsed % period) as u16,
            // The square wave counts down by two, twice per period.
            3 => (period - elapsed * 2 % period) as u16 & !1,
            _ => (period.wrapping_sub(elapsed)) as u16,
        }
    }

    fn output(&self, now: u64) -> bool {
        let (elapsed, period) = (self.elapsed(now), self.period());
        match self.mode {
            2 => elapsed % period != period - 1,
            3 => elapsed % period < period.div_ceil(2),
            _ => self.started.is_some() && elapsed >= period,
        }
    }

    fn write(&mut self, value: u8, now: u64) {
        let reload = match (self.access, self.pending_low.take()) {
            (1, _) => self.reload & 0xff00 | u16::from(value),
            (2, _) => u16::from(value) << 8,
            (_, Some(low)) => u16::from_le_bytes([low, value]),
            (_, None) => {
                self.pending_low = Some(value);
                return;
            }
        };
        self.reload = reload;
        self.started = Some(now);
    }

    fn read(&mut self, now: u64) -> u8 {
        let [low, high] = self
            .latched
            .unwrap_or_else(|| self.count(now))
            .to_le_bytes();
        let high_now = self.access == 2 || self.access == 3 && self.read_high_next;
        self.read_high_next = self.access == 3 && !high_now;
        if !self.read_high_next {
            self.latched = None;
        }
        if high_now { high } else { low }
    }
}

/// Offsets 0 to 3 are the counter ports; [`Pit::SYSTEM_CONTROL`] is the
/// system control port (61h on a PC), whose timer bits live here.
pub struct Pit {
    clock: Clock,
    channels: [Channel; 3],
    /// Counter 0 drives the timer interrupt.
    interrupt: Line,
    /// Periods of counter 0 already signalled.
    signalled: u128,
    gate2: bool,
    speaker: bool,
}

impl Pit {
    pub const SYSTEM_CONTROL: u64 = 4;

    pub fn new(clock: Clock, interrupt: Line) -> Self {
        Self {
            clock,
            channels: Default::default(),
            interrupt,
            signalled: 0,
            // Counters 0 and 1 have their gates tied high; counter 2 waits
            // for the system control port.
            gate2: false,
            speaker: false,
        }
    }

    /// Raises the timer interrupt for the periods that have gone by.
    pub fn tick(&mut self) {
        let now = self.clock.now();
        let channel = &self.channels[0];
        if channel.started.is_none() {
            return;
        }
        if channel.periodic() {
            let periods = channel.elapsed(now) / channel.period();
            if periods != self.signalled {
                self.signalled = periods;
                self.interrupt.pulse();
            }
        } else {
            self.interrupt.set(channel.output(now));
        }
    }

    /// When [`Pit::tick`] next changes the timer interrupt, if counter 0 runs.
    /// That is in the past if no tick came since.
    pub fn next_event_ns(&self) -> Option<u64> {
        let channel = &self.channels[0];
        let started = channel.started?;
        let periods = if channel.periodic() {
            self.signalled + 1
        } else if self.interrupt.level() {
            // After a reload, the next tick takes back the last interrupt.
            let now = self.clock.now();
            return (!channel.output(now)).then_some(now);
        } else {
            1
        };
        // The first nanosecond by which that many input clocks have elapsed.
        let delay = (periods * channel.period() * 1_000_000_000).div_ceil(HERTZ);
        Some(started.saturating_add(u64::try_from(delay).unwrap_or(u64::MAX)))
    }

    fn control(&mut self, value: u8) {
        let now = self.clock.now();
        let select = usize::from(value >> 6);
        if select == 3 {
            // Read-back: latch the count of every selected counter.
            if value & 0x20 == 0 {
                for (index, channel) in self.channels.iter_mut().enumerate() {
                    if value & 2 << index != 0 {
                        channel.latched.get_or_insert(channel.count(now));
                    }
                }
            }
            return;
        }
        let channel = &mut self.channels[select];
        let access = value >> 4 & 3;
        if access == 0 {
            channel.latched.get_or_insert(channel.count(now));
            return;
        }
        // Bit 2 of the mode is ignored for modes 2 and 3.
        let mode = value >> 1 & 7;
        *channel = Channel {
            mode: if mode > 5 { mode & 3 } else { mode },
            access,
            ..Channel::default()
        };
        if select == 0 {
            self.signalled = 0;
            self.interrupt.set(false);
        }
    }
}

impl Device for Pit {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let now = self.clock.now();
        match offset {
            0..=2 => self.channels[offset as usize].read(now).into(),
            Self::SYSTEM_CONTROL => {
                let refresh = now / REFRESH_NANOSECONDS % 2 == 1;
                let output = self.gate2 && self.channels[2].output(now);
                u64::from(self.gate2)
                    | u64::from(self.speaker) << 1
                    | u64::from(refresh) << 4
                    | u64::from(output) << 5
            }
            // The control word cannot be read.
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let now = self.clock.now();
        match offset {
            0..=2 => {
                self.channels[offset as usize].write(value as u8, now);
                if offset == 0 {
                    self.signalled = 0;
                }
            }
            3 => self.control(value as u8),
            Self::SYSTEM_CONTROL => {
                let gate = value & 1 != 0;
                // A rising gate restarts counter 2.
                if gate && !self.gate2 && self.channels[2].started.is_some() {
                    self.channels[2].started = Some(now);
                }
                self.gate2 = gate;
                self.speaker = value & 2 != 0;
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0..=2 => format!("counter{offset}"),
            3 => "control".into(),
            _ => "system_control".into(),
        })
    }

    fn reset(&mut self) {
        self.channels = Default::default();
        self.signalled = 0;
        self.gate2 = false;
        self.speaker = false;
        self.interrupt.set(false);
        let _ = self.interrupt.take_edge();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counter_0_interrupts_once_per_period() {
        let (clock, interrupt) = (Clock::new(), Line::new());
        let mut pit = Pit::new(clock.clone(), interrupt.clone());
        // Rate generator, 11932 counts: 100 Hz.
        pit.write(3, Width::B1, 0x34);
        pit.write(0, Width::B1, 0x9c);
        pit.write(0, Width::B1, 0x2e);
        pit.tick();
        assert!(!interrupt.take_edge());

        clock.advance(5_000_000);
        pit.tick();
        assert!(!interrupt.take_edge(), "half a period");
        // The count is latched as a whole and read low byte first.
        pit.write(3, Width::B1, 0x00);
        clock.advance(1_000_000);
        let count = pit.read(0, Width::B1) | pit.read(0, Width::B1) << 8;
        assert!((5960..5972).contains(&count), "{count}");

        clock.advance(4_100_000);
        pit.tick();
        assert!(interrupt.take_edge());
        pit.tick();
        assert!(!interrupt.take_edge(), "one edge per period");
        clock.advance(10_000_000);
        pit.tick();
        assert!(interrupt.take_edge());
    }

    /// Fast-forward jumps a halted processor to the reported time, so the
    /// interrupt must fire exactly there and not a nanosecond before.
    #[test]
    fn counter_0_interrupts_at_the_reported_event() {
        for (mode, events) in [(0x30, 1), (0x34, 3), (0x36, 3)] {
            let (clock, interrupt) = (Clock::new(), Line::new());
            let mut pit = Pit::new(clock.clone(), interrupt.clone());
            assert_eq!(pit.next_event_ns(), None, "counter not loaded");
            clock.advance(12_345);
            pit.write(3, Width::B1, mode);
            pit.write(0, Width::B1, 0x9c);
            pit.write(0, Width::B1, 0x2e);
            for _ in 0..events {
                let event = pit.next_event_ns().unwrap();
                clock.advance(event - clock.now() - 1);
                pit.tick();
                assert!(!interrupt.take_edge(), "early in mode {mode:#x}");
                clock.advance(1);
                pit.tick();
                assert!(interrupt.take_edge(), "late in mode {mode:#x}");
            }
            assert_eq!(pit.next_event_ns().is_some(), mode != 0x30);
        }
    }

    /// How firmware measures time without interrupts: counter 2 as a
    /// one-shot, polled through the system control port.
    #[test]
    fn counter_2_times_a_delay_through_the_system_control_port() {
        let clock = Clock::new();
        let mut pit = Pit::new(clock.clone(), Line::new());
        pit.write(Pit::SYSTEM_CONTROL, Width::B1, 0x01);
        pit.write(3, Width::B1, 0xb0);
        pit.write(2, Width::B1, 0xa9);
        pit.write(2, Width::B1, 0x04); // 1193 counts: one millisecond
        clock.advance(900_000);
        assert_eq!(pit.read(Pit::SYSTEM_CONTROL, Width::B1) & 0x21, 0x01);
        clock.advance(200_000);
        assert_eq!(pit.read(Pit::SYSTEM_CONTROL, Width::B1) & 0x21, 0x21);
    }
}
