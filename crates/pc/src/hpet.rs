//! High Precision Event Timer (HPET) at `0xfed0_0000` (14.31818 MHz main
//! counter, 3 timers with IOAPIC and optional legacy IRQ0 delivery).

use femu_bus::{Clock, Device, Latch, Line, Width};

use crate::ioapic::IoApic;

/// HPET timer comparator state.
#[derive(Default)]
struct HpetTimer {
    config: u64,
    comparator: u64,
    period: u64,
    armed: bool,
    /// Set by `VAL_SET_CNF` (bit 6) in periodic mode: the next comparator write
    /// loads the accumulator, and the write after sets the period.
    val_set_next_period: bool,
}

/// HPET at `0xfed0_0000` (14.31818 MHz main counter, 3 timers with IRQ delivery).
pub struct Hpet {
    clock: Clock,
    vendor_id: u16,
    config: u64,
    int_status: u64,
    counter_offset: u64,
    timers: [HpetTimer; 3],
    regs: Latch<0x400>,
}

impl Hpet {
    pub const BASE: u64 = 0xfed0_0000;
    pub const LEN: u64 = 0x400;

    pub fn new(clock: Clock) -> Self {
        Self::with_vendor(clock, 0x1022)
    }

    pub fn with_vendor(clock: Clock, vendor_id: u16) -> Self {
        Self {
            clock,
            vendor_id,
            config: 0,
            int_status: 0,
            counter_offset: 0,
            timers: [
                HpetTimer::default(),
                HpetTimer::default(),
                HpetTimer::default(),
            ],
            regs: Latch::default(),
        }
    }

    fn raw_ticks(&self) -> u64 {
        // 14.31818 MHz ~ ns * 14_318_180 / 1_000_000_000
        ((u128::from(self.clock.now()) * 14_318_180) / 1_000_000_000) as u64
    }

    fn counter(&self) -> u64 {
        self.raw_ticks().wrapping_sub(self.counter_offset)
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        if self.config & 1 == 0 {
            return None;
        }
        let now_ticks = self.counter();
        let now_ns = self.clock.now();
        self.timers
            .iter()
            .filter(|t| t.armed && (t.config & (1 << 2)) != 0)
            .map(|t| {
                let rem_ticks = t.comparator.saturating_sub(now_ticks);
                // Convert 14.31818 MHz ticks back to nanoseconds (rounding up).
                let rem_ns = (u128::from(rem_ticks) * 1_000_000_000).div_ceil(14_318_180) as u64;
                now_ns.saturating_add(rem_ns)
            })
            .min()
    }

    pub fn tick(&mut self, ioapic: &mut IoApic) {
        self.tick_with_legacy(ioapic, None);
    }

    pub fn tick_with_legacy(&mut self, ioapic: &mut IoApic, legacy_irq0: Option<&Line>) {
        if self.config & 1 == 0 {
            return;
        }
        let now = self.counter();
        let legacy_rt = self.config & 2 != 0;
        for (i, t) in self.timers.iter_mut().enumerate() {
            let level = t.config & (1 << 1) != 0;
            let irq = if legacy_rt && i == 0 {
                2
            } else if legacy_rt && i == 1 {
                8
            } else {
                ((t.config >> 9) & 0x1f) as u8
            };
            if t.armed && (t.config & (1 << 2)) != 0 && now >= t.comparator {
                if level {
                    self.int_status |= 1 << i;
                } else {
                    ioapic.raise(irq);
                    if legacy_rt
                        && i == 0
                        && let Some(line) = legacy_irq0
                    {
                        line.pulse();
                    }
                }
                let periodic = t.config & (1 << 3) != 0;
                if periodic && t.period > 0 {
                    let next = t.comparator.wrapping_add(t.period);
                    t.comparator = if next <= now {
                        now.wrapping_add(t.period)
                    } else {
                        next
                    };
                } else {
                    t.armed = false;
                }
            }
            if level {
                let asserted = (self.int_status & (1 << i)) != 0 && (t.config & (1 << 2)) != 0;
                ioapic.set_level(irq, asserted);
                if legacy_rt
                    && i == 0
                    && let Some(line) = legacy_irq0
                {
                    line.set(asserted);
                }
            }
        }
    }
}

impl Device for Hpet {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = offset & !7;
        let shift = (offset & 7) * 8;
        let val = match aligned {
            // General Capabilities & ID: 69841279 fs period (14.31818 MHz), 64-bit counter, 3 timers.
            0x00 => {
                (69_841_279u64 << 32)
                    | (u64::from(self.vendor_id) << 16)
                    | (1 << 15)
                    | (1 << 13)
                    | (2 << 8)
                    | 1
            }
            0x10 => self.config,
            0x20 => self.int_status,
            0xf0 => self.counter(),
            // Timer 0/1/2 Config & Capabilities: INT_ROUTE_CAP = IRQs 0..23, 64-bit, periodic capable.
            0x100 | 0x120 | 0x140 => {
                let idx = ((aligned - 0x100) / 0x20) as usize;
                let rw = self.timers[idx].config & 0x0000_0000_0000_7fcf;
                rw | (0x00ff_ffffu64 << 32) | (1 << 5) | (1 << 4)
            }
            0x108 | 0x128 | 0x148 => {
                let idx = ((aligned - 0x108) / 0x20) as usize;
                self.timers[idx].comparator
            }
            _ => return self.regs.read(offset, width),
        };
        (val >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = offset & !7;
        let shift = (offset & 7) * 8;
        let mask = width.mask() << shift;
        let shifted = (value << shift) & mask;
        match aligned {
            0x00 => {}
            0x10 => self.config = (self.config & !mask) | shifted,
            0x20 => self.int_status &= !shifted,
            0xf0 => {
                let cur = self.counter();
                let next = (cur & !mask) | shifted;
                self.counter_offset = self.raw_ticks().wrapping_sub(next);
            }
            0x100 | 0x120 | 0x140 => {
                let idx = ((aligned - 0x100) / 0x20) as usize;
                let t = &mut self.timers[idx];
                t.config = (t.config & !mask) | shifted;
                if t.config & (1 << 6) != 0 {
                    t.val_set_next_period = true;
                }
            }
            0x108 | 0x128 | 0x148 => {
                let idx = ((aligned - 0x108) / 0x20) as usize;
                let t = &mut self.timers[idx];
                let periodic = t.config & (1 << 3) != 0;
                if periodic && t.config & (1 << 6) != 0 {
                    // VAL_SET_CNF is set: write loads the comparator (and default period
                    // for single-write callers like AmiHpetTimer), then auto-clears.
                    t.comparator = (t.comparator & !mask) | shifted;
                    t.period = t.comparator;
                    t.val_set_next_period = false;
                    t.config &= !(1 << 6);
                    t.armed = true;
                } else if periodic && t.val_set_next_period {
                    // Second write after VAL_SET_CNF loads the period.
                    t.period = (t.period & !mask) | shifted;
                    t.val_set_next_period = false;
                    t.armed = true;
                } else {
                    t.comparator = (t.comparator & !mask) | shifted;
                    if periodic {
                        t.period = t.comparator;
                    }
                    t.armed = true;
                }
            }
            _ => self.regs.write(offset, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & !7 {
            0x00 => Some("hpet_cap".into()),
            0x10 => Some("hpet_cfg".into()),
            0x20 => Some("hpet_sts".into()),
            0xf0 => Some("hpet_cnt".into()),
            _ => None,
        }
    }
}
