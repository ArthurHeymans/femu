//! High Precision Event Timer (HPET) at `0xfed0_0000` (14.31818 MHz main
//! counter, 3 timers with IOAPIC and optional legacy IRQ0 delivery).

use femu_bus::{Clock, Device, Latch, Line, NextTick, Width};
use tock_registers::register_bitfields;

use crate::ioapic::IoApic;

register_bitfields![u64,
    /// HPET General Capabilities and ID register (`0x00`).
    GEN_CAP [
        REV_ID OFFSET(0) NUMBITS(8) [],
        NUM_TIM_CAP OFFSET(8) NUMBITS(5) [],
        COUNT_SIZE_CAP OFFSET(13) NUMBITS(1) [],
        LEG_RT_CAP OFFSET(15) NUMBITS(1) [],
        VENDOR_ID OFFSET(16) NUMBITS(16) [],
        CLK_PERIOD OFFSET(32) NUMBITS(32) []
    ],
    /// HPET General Configuration register (`0x10`).
    GEN_CFG [
        ENABLE OFFSET(0) NUMBITS(1) [],
        LEG_RT OFFSET(1) NUMBITS(1) []
    ],
    /// HPET Timer N Configuration and Capability register (`0x100 + 0x20*N`).
    TN_CFG [
        INT_TYPE_LEVEL OFFSET(1) NUMBITS(1) [],
        INT_ENB OFFSET(2) NUMBITS(1) [],
        TYPE_PERIODIC OFFSET(3) NUMBITS(1) [],
        PER_INT_CAP OFFSET(4) NUMBITS(1) [],
        SIZE_CAP OFFSET(5) NUMBITS(1) [],
        VAL_SET OFFSET(6) NUMBITS(1) [],
        MODE32 OFFSET(8) NUMBITS(1) [],
        INT_ROUTE OFFSET(9) NUMBITS(5) [],
        INT_ROUTE_CAP OFFSET(32) NUMBITS(32) []
    ]
];

/// Nanoseconds per second.
const NS_PER_SEC: u128 = 1_000_000_000;
/// Main counter tick period in femtoseconds (14.31818 MHz).
const PERIOD_FS: u64 = 69_841_279;
/// Advertised HPET revision ID.
const REV_ID: u64 = 1;
/// Advertised timer interrupt routing capability (IRQs 0..23).
const INT_ROUTE_CAP_0_23: u64 = 0x00ff_ffff;
/// Writable bits of a timer configuration register.
const TN_CFG_RW_MASK: u64 = 0x0000_0000_0000_7fcf;

/// HPET timer comparator state.
#[derive(Clone)]
struct HpetTimer {
    config: u64,
    comparator: u64,
    period: u64,
    armed: bool,
    /// Set by `VAL_SET_CNF` (bit 6) in periodic mode: the next comparator write
    /// loads the accumulator, and the write after sets the period.
    val_set_next_period: bool,
}

impl Default for HpetTimer {
    fn default() -> Self {
        Self {
            config: 0,
            // IA-PC HPET 1.0a §2.3.8: timer comparator resets to all 1s.
            comparator: u64::MAX,
            period: 0,
            armed: false,
            val_set_next_period: false,
        }
    }
}

/// Decodes a timer register offset into `(timer_index, is_config)`.
fn timer_reg(aligned: u64, count: usize) -> Option<(usize, bool)> {
    let rel = aligned.checked_sub(0x100)?;
    let idx = usize::try_from(rel / 0x20).ok()?;
    if idx >= count {
        return None;
    }
    match rel % 0x20 {
        0x00 => Some((idx, true)),
        0x08 => Some((idx, false)),
        _ => None,
    }
}

/// HPET at `0xfed0_0000` (14.31818 MHz main counter, 3 or 8 timers with IRQ delivery).
pub struct Hpet {
    clock: Clock,
    vendor_id: u16,
    timer_count: u8,
    config: u64,
    int_status: u64,
    /// Counter value latched when the counter was last stopped or written.
    base: u64,
    /// Clock timestamp (ns) when `base` was last latched.
    since: u64,
    timers: Vec<HpetTimer>,
    regs: Latch<0x400>,
}

impl Hpet {
    pub const BASE: u64 = 0xfed0_0000;
    pub const LEN: u64 = 0x400;
    /// Counter ticks per second (14.31818 MHz).
    const HZ: u128 = 14_318_180;

    pub fn new(clock: Clock) -> Self {
        Self::with_profile(clock, 0x1022, 3)
    }

    pub fn with_vendor(clock: Clock, vendor_id: u16) -> Self {
        Self::with_profile(clock, vendor_id, 3)
    }

    /// Creates an HPET with the given PCI vendor ID and advertised timer count.
    pub fn with_profile(clock: Clock, vendor_id: u16, timer_count: u8) -> Self {
        assert!(timer_count >= 1, "HPET must advertise at least one timer");
        Self {
            clock,
            vendor_id,
            timer_count,
            config: 0,
            int_status: 0,
            base: 0,
            since: 0,
            timers: vec![HpetTimer::default(); usize::from(timer_count)],
            regs: Latch::default(),
        }
    }

    /// Intel ICH7 HPET (3 timers, vendor `0x8086`).
    pub fn ich7(clock: Clock) -> Self {
        Self::with_profile(clock, 0x8086, 3)
    }

    /// Intel 6-series PCH HPET (8 advertised timers, vendor `0x8086`).
    pub fn intel_pch(clock: Clock) -> Self {
        Self::with_profile(clock, 0x8086, 8)
    }

    fn enabled(&self) -> bool {
        GEN_CFG::ENABLE.is_set(self.config)
    }

    fn elapsed_ticks(&self) -> u64 {
        let elapsed = u128::from(self.clock.now().saturating_sub(self.since));
        u64::try_from(elapsed * Self::HZ / NS_PER_SEC).unwrap_or(u64::MAX)
    }

    fn counter(&self) -> u64 {
        if !self.enabled() {
            return self.base;
        }
        self.base.wrapping_add(self.elapsed_ticks())
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        if !self.enabled() {
            return None;
        }
        self.timers
            .iter()
            .filter(|t| t.armed && TN_CFG::INT_ENB.is_set(t.config))
            .map(|t| self.reaches_ns(t.comparator))
            .min()
    }

    /// The first nanosecond at which the running counter reaches
    /// `comparator`, or the present if it did.
    fn reaches_ns(&self, comparator: u64) -> u64 {
        if comparator <= self.counter() {
            return self.clock.now();
        }
        // The counter may have wrapped since it was at `base`.
        let ticks = comparator.wrapping_sub(self.base);
        let ns = (u128::from(ticks) * NS_PER_SEC).div_ceil(Self::HZ);
        let ns = u64::try_from(ns).unwrap_or(u64::MAX);
        self.since.saturating_add(ns)
    }

    /// When [`tick`](Self::tick) next has something to do. It drives an
    /// asserted level each time, as the pin may have other sources.
    pub fn next_tick(&self) -> NextTick {
        if self.enabled() && self.int_status != 0 {
            NextTick::Every
        } else {
            NextTick::at_deadline(self.next_event_ns())
        }
    }

    /// When [`legacy_irq0`](Self::legacy_irq0) next changes anything. `None`
    /// selects the PIT as well. The interrupt enable of timer 0 does not
    /// count, as the comparator moves on without it.
    pub fn next_legacy_irq0(&self) -> Option<NextTick> {
        let timer = &self.timers[0];
        let runs = self.enabled() && timer.armed;
        GEN_CFG::LEG_RT
            .is_set(self.config)
            .then(|| NextTick::at_deadline(runs.then(|| self.reaches_ns(timer.comparator))))
    }

    /// Legacy replacement poll for Intel ICH/PCH: `None` selects the PIT.
    /// In legacy mode the comparator replaces the PIT even when its own
    /// interrupt output is masked.
    pub fn legacy_irq0(&mut self) -> Option<bool> {
        if !GEN_CFG::LEG_RT.is_set(self.config) {
            return None;
        }
        let now = self.counter();
        let enabled = self.enabled();
        let t = &mut self.timers[0];
        if enabled && t.armed && now >= t.comparator {
            let level = TN_CFG::INT_TYPE_LEVEL.is_set(t.config);
            let periodic = TN_CFG::TYPE_PERIODIC.is_set(t.config);
            if level {
                self.int_status |= 1;
            }
            if periodic && t.period > 0 {
                let next = now.wrapping_add(t.period - (now - t.comparator) % t.period);
                t.comparator = next;
            } else {
                t.armed = false;
            }
            return Some(TN_CFG::INT_ENB.is_set(t.config));
        }
        Some(false)
    }

    pub fn tick(&mut self, ioapic: &mut IoApic) {
        self.tick_with_legacy(ioapic, None);
    }

    pub fn tick_with_legacy(&mut self, ioapic: &mut IoApic, legacy_irq0: Option<&Line>) {
        if !self.enabled() {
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
            // General Capabilities & ID: 69841279 fs period (14.31818 MHz), 64-bit counter.
            0x00 => {
                (GEN_CAP::CLK_PERIOD.val(PERIOD_FS)
                    + GEN_CAP::VENDOR_ID.val(u64::from(self.vendor_id))
                    + GEN_CAP::LEG_RT_CAP::SET
                    + GEN_CAP::COUNT_SIZE_CAP::SET
                    + GEN_CAP::NUM_TIM_CAP.val(u64::from(self.timer_count - 1))
                    + GEN_CAP::REV_ID.val(REV_ID))
                .value
            }
            0x10 => self.config,
            0x20 => self.int_status,
            0xf0 => self.counter(),
            // Timer N Config & Capabilities: INT_ROUTE_CAP = IRQs 0..23, 64-bit, periodic capable.
            _ if let Some((idx, is_cfg)) = timer_reg(aligned, self.timers.len()) => {
                if is_cfg {
                    let rw = self.timers[idx].config & TN_CFG_RW_MASK;
                    rw | (TN_CFG::INT_ROUTE_CAP.val(INT_ROUTE_CAP_0_23)
                        + TN_CFG::SIZE_CAP::SET
                        + TN_CFG::PER_INT_CAP::SET)
                        .value
                } else {
                    self.timers[idx].comparator
                }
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
            0x10 => {
                let was_enabled = self.enabled();
                self.config = (self.config & !mask) | shifted;
                if was_enabled != self.enabled() {
                    if was_enabled {
                        self.base = self.base.wrapping_add(self.elapsed_ticks());
                    }
                    self.since = self.clock.now();
                }
            }
            0x20 => self.int_status &= !shifted,
            0xf0 => {
                let cur = self.counter();
                self.base = (cur & !mask) | shifted;
                self.since = self.clock.now();
            }
            _ if let Some((idx, is_cfg)) = timer_reg(aligned, self.timers.len()) => {
                if is_cfg {
                    let t = &mut self.timers[idx];
                    t.config = (t.config & !mask) | shifted;
                    if TN_CFG::VAL_SET.is_set(t.config) {
                        t.val_set_next_period = true;
                    }
                } else {
                    let now = self.counter();
                    let t = &mut self.timers[idx];
                    let periodic = TN_CFG::TYPE_PERIODIC.is_set(t.config);
                    let mode32 = TN_CFG::MODE32.is_set(t.config);
                    let wrap_comparator = |val: u64| {
                        if mode32 {
                            let [v0, v1, v2, v3, ..] = val.to_le_bytes();
                            let [n0, n1, n2, n3, ..] = now.to_le_bytes();
                            let target_lo = u32::from_le_bytes([v0, v1, v2, v3]);
                            let now_lo = u32::from_le_bytes([n0, n1, n2, n3]);
                            now.wrapping_add(u64::from(target_lo.wrapping_sub(now_lo)))
                        } else {
                            val
                        }
                    };
                    let mask_mode = |val: u64| {
                        if mode32 { u64::from(val as u32) } else { val }
                    };
                    if periodic && TN_CFG::VAL_SET.is_set(t.config) {
                        // VAL_SET_CNF is set: write loads the comparator (and default period
                        // for single-write callers like AmiHpetTimer), then auto-clears.
                        // Keep val_set_next_period set so a second write updates the period
                        // without overwriting the initial expiry.
                        let next = (t.comparator & !mask) | shifted;
                        t.comparator = wrap_comparator(next);
                        t.period = mask_mode(next);
                        t.val_set_next_period = true;
                        t.config &= !TN_CFG::VAL_SET.val(1).value;
                        t.armed = true;
                    } else if periodic && t.val_set_next_period {
                        // Second write after VAL_SET_CNF loads the period.
                        t.period = mask_mode((t.period & !mask) | shifted);
                        t.val_set_next_period = false;
                        t.armed = true;
                    } else {
                        let next = (t.comparator & !mask) | shifted;
                        t.comparator = wrap_comparator(next);
                        if periodic {
                            t.period = mask_mode(next);
                        }
                        t.armed = true;
                    }
                }
            }
            _ => self.regs.write(offset, width, value),
        }
    }

    fn reset(&mut self) {
        self.config = 0;
        self.int_status = 0;
        self.base = 0;
        self.since = self.clock.now();
        self.timers.fill_with(HpetTimer::default);
        self.regs.reset();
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

impl std::fmt::Debug for Hpet {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Hpet")
            .field("counter", &self.counter())
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timer_zero_uses_the_first_deadline_then_the_period() {
        let clock = Clock::new();
        let mut hpet = Hpet::ich7(clock.clone());
        assert_eq!(hpet.legacy_irq0(), None);
        hpet.write(0x100, Width::B4, 0x14c); // enable periodic, SETVAL, 32-bit
        hpet.write(0x108, Width::B4, 2000);
        hpet.write(0x108, Width::B4, 1000);
        hpet.write(0x10, Width::B4, 3);
        clock.advance(100_000); // 1431 ticks
        assert_eq!(hpet.legacy_irq0(), Some(false));
        clock.advance(50_000); // 2147 ticks
        assert_eq!(hpet.legacy_irq0(), Some(true));
        assert_eq!(hpet.legacy_irq0(), Some(false));
        assert_eq!(hpet.read(0x108, Width::B4), 3000);
        clock.advance(100_000);
        assert_eq!(hpet.legacy_irq0(), Some(true));
        hpet.write(0x10, Width::B4, 1);
        assert_eq!(hpet.legacy_irq0(), None);
    }

    #[test]
    fn hpet_counts_only_while_enabled_and_resets() {
        let clock = Clock::new();
        let mut hpet = Hpet::intel_pch(clock.clone());
        clock.advance(1_000_000);
        assert_eq!(hpet.read(0xf0, Width::B4), 0);
        hpet.write(0x10, Width::B4, 1);
        clock.advance(1_000_000); // 1 ms
        assert_eq!(hpet.read(0xf0, Width::B4), 14_318);
        hpet.write(0x10, Width::B4, 0);
        clock.advance(1_000_000);
        assert_eq!(hpet.read(0xf0, Width::B4), 14_318);
        hpet.reset();
        assert_eq!(hpet.read(0xf0, Width::B4), 0);
    }
}
