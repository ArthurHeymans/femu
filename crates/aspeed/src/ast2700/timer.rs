//! The 1 MHz system timer of the BootMCU (`0x14c3_6000`) and the watchdogs
//! (`0x14c3_7000`).

use femu_bus::{Clock, Device, Line, Width};

const NS_PER_TICK: u64 = 1_000;

pub struct McuTimer {
    clock: Clock,
    /// Machine time at which the counter was zero.
    zero_ns: u64,
    alarm: u64,
    enabled: bool,
    reset_on_alarm: bool,
    pending: bool,
    irq: Line,
}

impl McuTimer {
    const ENABLE: u32 = 1 << 0;
    const RESET_ON_ALARM: u32 = 1 << 3;
    const CLEAR_COUNT: u32 = 1 << 4;
    const PENDING: u32 = 1 << 16;

    pub fn new(clock: Clock, irq: Line) -> Self {
        Self {
            clock,
            zero_ns: 0,
            alarm: u64::MAX,
            enabled: false,
            reset_on_alarm: false,
            pending: false,
            irq,
        }
    }

    fn count(&self) -> u64 {
        (self.clock.now() - self.zero_ns) / NS_PER_TICK
    }

    pub fn tick(&mut self) {
        if self.enabled && !self.pending && self.count() >= self.alarm {
            self.pending = true;
            if self.reset_on_alarm {
                self.zero_ns = self.clock.now();
            }
        }
        self.irq.set(self.enabled && self.pending);
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        (self.enabled && !self.pending).then(|| {
            self.alarm
                .checked_mul(NS_PER_TICK)?
                .checked_add(self.zero_ns)
        })?
    }

    fn set_alarm(&mut self, alarm: u64) {
        self.alarm = alarm;
        self.pending = false;
        self.tick();
    }

    fn control(&self) -> u32 {
        [
            (self.enabled, Self::ENABLE),
            (self.reset_on_alarm, Self::RESET_ON_ALARM),
            (self.pending, Self::PENDING),
        ]
        .into_iter()
        .filter_map(|(on, bit)| on.then_some(bit))
        .sum()
    }
}

impl Device for McuTimer {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0x00 => self.count() & 0xffff_ffff,
            0x04 => self.count() >> 32,
            0x08 => self.alarm & 0xffff_ffff,
            0x0c => self.alarm >> 32,
            0x10 => u64::from(self.control()),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let bits = value as u32;
        match offset {
            0x08 => self.set_alarm(self.alarm & !0xffff_ffff | value & 0xffff_ffff),
            0x0c => self.set_alarm(self.alarm & 0xffff_ffff | value << 32),
            0x10 => {
                self.enabled |= bits & Self::ENABLE != 0;
                self.reset_on_alarm |= bits & Self::RESET_ON_ALARM != 0;
                if bits & Self::CLEAR_COUNT != 0 {
                    self.zero_ns = self.clock.now();
                }
                self.tick();
            }
            0x14 => {
                self.enabled &= bits & Self::ENABLE == 0;
                self.reset_on_alarm &= bits & Self::RESET_ON_ALARM == 0;
                self.tick();
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = [
            "count_lo", "count_hi", "alarm_lo", "alarm_hi", "ctrl", "ctrl_clr",
        ];
        name.get(offset as usize / 4).map(|name| (*name).into())
    }

    fn reset(&mut self) {
        *self = Self::new(self.clock.clone(), self.irq.clone());
        self.zero_ns = self.clock.now();
        self.tick();
    }
}

/// One watchdog, counting down at 1 MHz.
#[derive(Clone)]
struct Watchdog {
    /// What the counter held at `since_ns`.
    counter: u32,
    since_ns: u64,
    regs: [u32; 0x80 / 4],
}

const RELOAD: usize = 1;
const CONTROL: usize = 3;
const STATUS: usize = 4;
const SOFT_RESET: usize = 12;

impl Watchdog {
    const ENABLE: u32 = 1 << 0;
    const RESET_SYSTEM: u32 = 1 << 1;
    const MODE: u32 = 3 << 5;
    const MODE_FULL: u32 = 1 << 5;

    fn new(now: u64) -> Self {
        let mut regs = [0; 0x80 / 4];
        regs[RELOAD] = 0x03ef_1480;
        Self {
            counter: 0x03ef_1480,
            since_ns: now,
            regs,
        }
    }

    fn enabled(&self) -> bool {
        self.regs[CONTROL] & Self::ENABLE != 0
    }

    fn expires_ns(&self) -> u64 {
        self.since_ns + u64::from(self.counter) * NS_PER_TICK
    }

    fn current(&self, now: u64) -> u32 {
        if !self.enabled() {
            return self.counter;
        }
        let ticks = (now - self.since_ns) / NS_PER_TICK;
        self.counter
            .saturating_sub(u32::try_from(ticks).unwrap_or(u32::MAX))
    }
}

/// A watchdog that ran out and resets the chip.
#[derive(Clone, Copy, Debug)]
pub struct WatchdogReset {
    pub number: usize,
    /// The whole chip, instead of what the reset mask selects.
    pub full: bool,
}

impl WatchdogReset {
    /// The bit for it in the reset logs of both SCUs. Each watchdog has four:
    /// full chip, ARM, SoC and software.
    pub fn log_bit(self) -> u32 {
        let kind = if self.full { 0 } else { 2 };
        1 << (4 * self.number + kind)
    }
}

pub struct Watchdogs {
    clock: Clock,
    dogs: [Watchdog; 8],
    /// The watchdog that wants to reset the chip.
    fired: Option<WatchdogReset>,
}

impl Watchdogs {
    const RESTART_KEY: u32 = 0x4755;
    const SOFT_RESET_KEY: u32 = 0xaeed_f123;
    pub const SIZE: u64 = 8 * 0x80;

    pub fn new(clock: Clock) -> Self {
        let now = clock.now();
        Self {
            clock,
            dogs: std::array::from_fn(|_| Watchdog::new(now)),
            fired: None,
        }
    }

    pub fn tick(&mut self) {
        let now = self.clock.now();
        for (n, dog) in self.dogs.iter_mut().enumerate() {
            if dog.enabled() && now >= dog.expires_ns() {
                dog.counter = 0;
                // Bits 15:8 count the timeouts.
                let count = (dog.regs[STATUS] >> 8).wrapping_add(1) & 0xff;
                dog.regs[STATUS] = count << 8 | 1;
                if dog.regs[CONTROL] & Watchdog::RESET_SYSTEM != 0 {
                    let full = dog.regs[CONTROL] & Watchdog::MODE == Watchdog::MODE_FULL;
                    self.fired.get_or_insert(WatchdogReset { number: n, full });
                }
                dog.regs[CONTROL] &= !Watchdog::ENABLE;
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let running = self.dogs.iter().filter(|dog| dog.enabled());
        running.map(Watchdog::expires_ns).min()
    }

    /// Resets all but the timeout status, which tells the next boot who reset
    /// the chip.
    pub fn watchdog_reset(&mut self) {
        let status = self.dogs.each_ref().map(|dog| dog.regs[STATUS]);
        self.reset();
        for (dog, status) in self.dogs.iter_mut().zip(status) {
            dog.regs[STATUS] = status;
        }
    }

    pub fn take_fired(&mut self) -> Option<WatchdogReset> {
        self.fired.take()
    }
}

impl Device for Watchdogs {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let now = self.clock.now();
        let dog = &self.dogs[offset as usize / 0x80 % 8];
        u64::from(match offset as usize % 0x80 / 4 {
            0 => dog.current(now),
            register => dog.regs[register],
        })
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let now = self.clock.now();
        let n = offset as usize / 0x80 % 8;
        let dog = &mut self.dogs[n];
        let value = value as u32;
        match offset as usize % 0x80 / 4 {
            0 | STATUS => {}
            2 if value == Self::RESTART_KEY => {
                dog.counter = dog.regs[RELOAD];
                dog.since_ns = now;
            }
            2 => {}
            CONTROL => {
                dog.counter = dog.current(now);
                dog.since_ns = now;
                dog.regs[CONTROL] = value;
            }
            // Clears the timeout status and, with a key, the count.
            5 => {
                if value & 1 != 0 {
                    dog.regs[STATUS] &= !1;
                }
                if value & 0xfe == 0x76 {
                    dog.regs[STATUS] &= !0xff00;
                }
            }
            // Resets the units its mask selects, which only the DRAM
            // controller's setup uses, before it writes every register.
            SOFT_RESET if value == Self::SOFT_RESET_KEY => {}
            register => dog.regs[register] = value,
        }
    }

    /// The software reset and its masks have no effect.
    fn storage_only(&self, offset: u64) -> bool {
        offset as usize % 0x80 / 4 >= SOFT_RESET
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("wdt{}+{:#04x}", offset / 0x80, offset % 0x80))
    }

    fn reset(&mut self) {
        *self = Self::new(self.clock.clone());
    }
}
