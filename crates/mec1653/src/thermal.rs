//! MEC1653 thermal peripheral subsystem for femu.
//!
//! Models four SPB peripherals and an internal deterministic fan plant:
//! - PWM1 (`0x00f0_5880`): 16-bit ON/OFF/CONFIG registers with holding-register commit
//! - TACH0 (`0x00f0_6000`): Mode 0/1 tachometer with glitch filter, limits, overflow, GIRQ17:0
//! - PECI (`0x00f0_6400`): 32-byte TX/RX FIFOs, CRC-8 WFCS/RFCS, GetTemp/RdPkgConfig/GetDIB/Ping,
//!   configurable response delay and timeout recovery, GIRQ16:3
//! - ADC0 (`0x00f0_6800`): 16-channel 10-bit one-shot and repeat conversions, GIRQ16:1..2
//!
//! GIRQ routing and GPIO pin muxing are owned by the parent machine.

use femu_bus::Line;

const MCLK_HZ: u64 = crate::MCLK_HZ;
const CLOCK_LOW_DIV: u64 = 203;
const NS_PER_SEC: u64 = crate::NS_PER_SEC;

const GIRQ16_IDX: usize = 0;
const GIRQ17_IDX: usize = 1;

const GIRQ16_ADC_ONE: u32 = 1 << 1;
const GIRQ16_ADC_RPT: u32 = 1 << 2;
const GIRQ16_PECI: u32 = 1 << 3;
const GIRQ17_TACH0: u32 = 1 << 0;

/// Exact virtual nanoseconds for `ticks` of `CLOCK_LOW` (`MCLK / 203`), rounded up so
/// `clow_ticks(clow_ns(n)) == n`.
const fn clow_ns(ticks: u64) -> u64 {
    let num = (ticks as u128) * (CLOCK_LOW_DIV as u128) * (NS_PER_SEC as u128);
    num.div_ceil(MCLK_HZ as u128) as u64
}

/// Whole `CLOCK_LOW` ticks elapsed in `dt_ns`.
const fn clow_ticks(dt_ns: u64) -> u64 {
    let num = (dt_ns as u128) * (MCLK_HZ as u128);
    let den = (CLOCK_LOW_DIV as u128) * (NS_PER_SEC as u128);
    (num / den) as u64
}

/// Connects a `femu_bus::Line` edge detector to a GIRQ pending-bit slot.
#[derive(Clone, Debug)]
struct IrqLine {
    line: Line,
    group: usize,
    bit: u32,
}

impl IrqLine {
    fn new(group: usize, bit: u32) -> Self {
        Self {
            line: Line::new(),
            group,
            bit,
        }
    }

    fn update(&mut self, new_level: bool, pending: &mut [u32; 2]) {
        self.line.set(new_level);
        if self.line.take_edge() {
            pending[self.group] |= self.bit;
        }
    }

    fn pulse(&self, pending: &mut [u32; 2]) {
        pending[self.group] |= self.bit;
    }
}

/// Decoded MMIO register target. Rejects unsupported addresses, widths, and alignments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RegAddr {
    Pwm(pwm::Channel, pwm::Reg),
    Tach0(tach::Reg),
    Peci(peci::Reg),
    Adc0(adc::Reg),
}

impl RegAddr {
    fn decode(addr: u32, size: u8) -> Option<Self> {
        if let Some((channel, reg)) = pwm::decode(addr, size) {
            return Some(Self::Pwm(channel, reg));
        }
        if let Some(reg) = tach::Reg::decode(addr, size) {
            return Some(Self::Tach0(reg));
        }
        if let Some(reg) = peci::Reg::decode(addr, size) {
            return Some(Self::Peci(reg));
        }
        if let Some(reg) = adc::Reg::decode(addr, size) {
            return Some(Self::Adc0(reg));
        }
        None
    }
}

/// MEC1653 thermal peripheral cluster (PECI, PWM1, TACH0, fan plant, ADC0).
#[derive(Debug)]
pub struct Thermal {
    now_ns: u64,
    pwm_muxed: bool,
    tach_muxed: bool,
    peci_muxed: bool,
    pending_irqs: [u32; 2],
    peci: peci::Peci,
    pwm1: pwm::Pwm,
    /// PWM0: the keyboard backlight (NM-B501 sheet 55).
    backlight: pwm::Pwm,
    backlight_muxed: bool,
    /// PWM2: the speaker.
    speaker: pwm::Pwm,
    tach0: tach::Tach0,
    plant: plant::FanPlant,
    adc0: adc::Adc0,
    peci_irq: IrqLine,
    tach0_irq: IrqLine,
    adc_one_irq: IrqLine,
    adc_rpt_irq: IrqLine,
}

impl Default for Thermal {
    fn default() -> Self {
        let mut this = Self {
            now_ns: 0,
            pwm_muxed: true,
            tach_muxed: true,
            peci_muxed: true,
            pending_irqs: [0; 2],
            peci: peci::Peci::new(),
            pwm1: pwm::Pwm::new(),
            backlight: pwm::Pwm::new(),
            backlight_muxed: false,
            speaker: pwm::Pwm::new(),
            tach0: tach::Tach0::new(),
            plant: plant::FanPlant::new(),
            adc0: adc::Adc0::new(),
            peci_irq: IrqLine::new(GIRQ16_IDX, GIRQ16_PECI),
            tach0_irq: IrqLine::new(GIRQ17_IDX, GIRQ17_TACH0),
            adc_one_irq: IrqLine::new(GIRQ16_IDX, GIRQ16_ADC_ONE),
            adc_rpt_irq: IrqLine::new(GIRQ16_IDX, GIRQ16_ADC_RPT),
        };
        this.plant.set_duty_ppm(this.pwm1.duty_ppm());
        this
    }
}

impl Thermal {
    /// A controller reset stops the PWM, not the physical rotor, CPU sensor, or pad wiring.
    pub(crate) fn warm_reset(&mut self, now_ns: u64) {
        let mut reset = Self {
            now_ns,
            pwm_muxed: self.pwm_muxed,
            tach_muxed: self.tach_muxed,
            peci_muxed: self.peci_muxed,
            ..Self::default()
        };
        reset.peci = self.peci.reset_controller();
        std::mem::swap(&mut self.plant, &mut reset.plant);
        reset.plant.set_duty_ppm(0);
        reset
            .tach0
            .connect(!reset.tach_muxed || reset.plant.pin_level);
        *self = reset;
    }

    pub(crate) fn set_mux(&mut self, pwm: bool, tach: bool, peci: bool) {
        if self.tach_muxed != tach {
            self.tach0.connect(!tach || self.plant.pin_level);
        }
        self.pwm_muxed = pwm;
        self.tach_muxed = tach;
        self.peci_muxed = peci;
        self.apply_duty();
    }

    fn apply_duty(&mut self) {
        self.plant.set_duty_ppm(if self.pwm_muxed {
            self.pwm1.duty_ppm()
        } else {
            0
        });
    }

    /// W1C at the aggregator cannot quench an asserted device interrupt.
    pub(crate) fn irq_levels(&self) -> [u32; 2] {
        [
            u32::from(self.peci.irq_level()) * GIRQ16_PECI,
            u32::from(self.tach0.irq_level()) * GIRQ17_TACH0,
        ]
    }

    /// Read a modeled thermal peripheral register at absolute address `addr` with width `size` bytes.
    /// Returns `None` for unmodeled addresses, unsupported widths, or misaligned accesses.
    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        let val = match RegAddr::decode(addr, size)? {
            RegAddr::Pwm(channel, reg) => self.pwm(channel).read(reg),
            RegAddr::Tach0(reg) => self.tach0.read(reg),
            RegAddr::Peci(reg) => self.peci.read(reg),
            RegAddr::Adc0(reg) => self.adc0.read(reg),
        };
        self.sync_irqs();
        Some(val)
    }

    /// Write a modeled thermal peripheral register at absolute address `addr` with width `size` bytes.
    /// Returns `false` for unmodeled addresses, unsupported widths, read-only registers, or reserved bits.
    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        let Some(target) = RegAddr::decode(addr, size) else {
            return false;
        };
        let ok = match target {
            RegAddr::Pwm(pwm::Channel::Backlight, reg) => {
                self.backlight.write(reg, value, self.now_ns)
            }
            RegAddr::Pwm(pwm::Channel::Speaker, reg) => self.speaker.write(reg, value, self.now_ns),
            RegAddr::Pwm(pwm::Channel::Fan, reg) => {
                let ok = self.pwm1.write(reg, value, self.now_ns);
                if ok {
                    self.apply_duty();
                }
                ok
            }
            RegAddr::Tach0(reg) => self.tach0.write(reg, value, self.now_ns),
            RegAddr::Peci(reg) => self.peci.write(reg, value, self.now_ns),
            RegAddr::Adc0(reg) => self.adc0.write(reg, value, self.now_ns),
        };
        if ok {
            self.sync_irqs();
        }
        ok
    }

    /// Advance internal timers, fan plant, PECI transactions, TACH0 captures, and ADC0 conversions
    /// to virtual time `now_ns`.
    pub fn tick(&mut self, now_ns: u64) {
        if now_ns < self.now_ns {
            return;
        }

        for pwm in [&mut self.backlight, &mut self.speaker] {
            pwm.commit_at(now_ns);
        }
        // Advance PWM1 holding commits, fan plant physics, and TACH0 edges in chronological order.
        let mut cursor = self.now_ns;
        while cursor < now_ns {
            let next_pwm = self.pwm1.commit_deadline_ns().filter(|&t| t <= now_ns);
            let segment_end = next_pwm.unwrap_or(now_ns);
            if segment_end > cursor {
                self.advance_fan_and_tach(cursor, segment_end);
                cursor = segment_end;
            }
            if next_pwm == Some(cursor) {
                self.pwm1.commit_at(cursor);
                self.apply_duty();
            }
        }
        // Handle zero-delta ticks (e.g. delay_ns == 0) and TACH0 deadlines at now_ns.
        self.advance_tach_to(now_ns);

        self.now_ns = now_ns;
        if self.peci_muxed && self.peci.tick(now_ns) && self.peci.irq_level() {
            self.peci_irq.pulse(&mut self.pending_irqs);
        }
        let (adc_one_done, adc_rpt_done) = self.adc0.tick(now_ns);
        if adc_one_done {
            self.adc_one_irq.pulse(&mut self.pending_irqs);
        }
        if adc_rpt_done {
            self.adc_rpt_irq.pulse(&mut self.pending_irqs);
        }
        self.sync_irqs();
    }

    /// Drain edge-triggered interrupt bits for `[GIRQ16, GIRQ17]`.
    pub fn take_irqs(&mut self) -> [u32; 2] {
        std::mem::take(&mut self.pending_irqs)
    }

    /// Set the CPU package temperature reported by PECI `GetTemp` in degrees Celsius.
    pub fn set_temp(&mut self, c: i16) {
        self.peci.set_temp(c);
    }

    /// Without power the CPU leaves each PECI transaction unanswered.
    pub(crate) fn set_cpu_powered(&mut self, on: bool) {
        self.peci.cpu_powered = on;
    }

    /// Stall or release the simulated fan rotor.
    pub fn set_stalled(&mut self, stalled: bool) {
        self.plant.set_stalled(stalled);
    }

    /// Current simulated fan speed in RPM.
    pub fn rpm(&self) -> u32 {
        self.plant.rpm()
    }

    /// Set the PECI transaction completion delay in nanoseconds.
    /// `u64::MAX` stalls PECI transactions indefinitely until software soft-resets the block.
    pub fn set_delay(&mut self, ns: u64) {
        self.peci.set_delay(ns);
    }

    fn pwm(&self, channel: pwm::Channel) -> &pwm::Pwm {
        match channel {
            pwm::Channel::Backlight => &self.backlight,
            pwm::Channel::Fan => &self.pwm1,
            pwm::Channel::Speaker => &self.speaker,
        }
    }

    /// Keyboard backlight duty in 500ths, as the pin drives it.
    pub fn backlight_duty(&self) -> u16 {
        if self.backlight_muxed {
            self.backlight.duty_500ths()
        } else {
            0
        }
    }

    pub(crate) fn set_backlight_mux(&mut self, muxed: bool) {
        self.backlight_muxed = muxed;
    }

    /// Current active PWM1 duty cycle in 500ths (`0..=500`).
    pub fn duty(&self) -> u16 {
        if self.pwm_muxed {
            self.pwm1.duty_500ths()
        } else {
            0
        }
    }

    fn advance_fan_and_tach(&mut self, from_ns: u64, to_ns: u64) {
        let tach = &mut self.tach0;
        let tach_irq = &mut self.tach0_irq;
        let pending = &mut self.pending_irqs;
        self.plant.advance(from_ns, to_ns, |edge_ns, level| {
            let captured = tach.advance_to(edge_ns);
            if captured && tach.irq_level() {
                tach_irq.pulse(pending);
            }
            let edge_captured = self.tach_muxed && tach.push_raw_edge(edge_ns, level);
            tach_irq.update(tach.irq_level(), pending);
            if edge_captured && tach.irq_level() {
                tach_irq.pulse(pending);
            }
        });
        self.advance_tach_to(to_ns);
    }

    fn advance_tach_to(&mut self, at_ns: u64) {
        let captured = self.tach0.advance_to(at_ns);
        self.tach0_irq
            .update(self.tach0.irq_level(), &mut self.pending_irqs);
        if captured && self.tach0.irq_level() {
            self.tach0_irq.pulse(&mut self.pending_irqs);
        }
    }

    fn sync_irqs(&mut self) {
        self.peci_irq
            .update(self.peci.irq_level(), &mut self.pending_irqs);
        self.tach0_irq
            .update(self.tach0.irq_level(), &mut self.pending_irqs);
        self.adc_one_irq
            .update(self.adc0.one_shot_stat(), &mut self.pending_irqs);
        self.adc_rpt_irq
            .update(self.adc0.repeat_stat(), &mut self.pending_irqs);
    }
}

mod pwm {
    use tock_registers::{LocalRegisterCopy, register_bitfields};

    use super::{CLOCK_LOW_DIV, MCLK_HZ, NS_PER_SEC};

    register_bitfields![u16,
        CONFIG [
            ENABLE OFFSET(0) NUMBITS(1) [],
            CLOCK_LOW OFFSET(1) NUMBITS(1) [],
            INVERT OFFSET(2) NUMBITS(1) [],
            /// Minus one.
            PREDIVIDER OFFSET(3) NUMBITS(4) [],
        ],
    ];

    const CFG_VALID_MASK: u16 = CONFIG::ENABLE::SET.value
        | CONFIG::CLOCK_LOW::SET.value
        | CONFIG::INVERT::SET.value
        | CONFIG::PREDIVIDER::SET.value;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum Reg {
        OnTime,
        OffTime,
        Config,
    }

    /// PWM0..2, the channels the T480 uses.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum Channel {
        Backlight,
        Fan,
        Speaker,
    }

    pub(super) fn decode(addr: u32, size: u8) -> Option<(Channel, Reg)> {
        if size != 2 {
            return None;
        }
        let offset = addr.checked_sub(0x00f0_5800)?;
        let channel = match offset >> 7 {
            0 => Channel::Backlight,
            1 => Channel::Fan,
            2 => Channel::Speaker,
            _ => return None,
        };
        let reg = match offset & 0x7f {
            0x00 => Reg::OnTime,
            0x04 => Reg::OffTime,
            0x08 => Reg::Config,
            _ => return None,
        };
        Some((channel, reg))
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Holding {
        Empty,
        OnOnly(u16),
        OffOnly(u16),
        Armed {
            on: u16,
            off: u16,
            commit_at_ns: u64,
        },
    }

    #[derive(Debug)]
    pub(super) struct Pwm {
        on_time: u16,
        off_time: u16,
        config: u16,
        epoch_ns: u64,
        holding: Holding,
    }

    impl Pwm {
        pub(super) const fn new() -> Self {
            Self {
                on_time: 0x0000,
                off_time: 0xffff,
                config: 0x0000,
                epoch_ns: 0,
                holding: Holding::Empty,
            }
        }

        fn config(&self) -> LocalRegisterCopy<u16, CONFIG::Register> {
            LocalRegisterCopy::new(self.config)
        }

        fn enabled(&self) -> bool {
            self.config().is_set(CONFIG::ENABLE)
        }

        fn is_toggling(&self) -> bool {
            self.enabled() && self.on_time != 0 && self.off_time != 0
        }

        fn period_ns(&self) -> Option<u64> {
            if !self.is_toggling() {
                return None;
            }
            let ticks = (self.on_time as u64 + 1) + (self.off_time as u64 + 1);
            let prediv = u64::from(self.config().read(CONFIG::PREDIVIDER)) + 1;
            let clk_mul = if self.config().is_set(CONFIG::CLOCK_LOW) {
                CLOCK_LOW_DIV
            } else {
                1
            };
            let num = (ticks as u128) * (prediv as u128) * (clk_mul as u128) * (NS_PER_SEC as u128);
            let ns = (num / (MCLK_HZ as u128)) as u64;
            Some(if ns == 0 { 1 } else { ns })
        }

        fn next_period_boundary(&self, now_ns: u64) -> Option<u64> {
            let period = self.period_ns()?;
            let elapsed = now_ns.saturating_sub(self.epoch_ns);
            let next_period = (elapsed / period).saturating_add(1);
            Some(
                self.epoch_ns
                    .saturating_add(next_period.saturating_mul(period)),
            )
        }

        pub(super) fn commit_deadline_ns(&self) -> Option<u64> {
            match self.holding {
                Holding::Armed { commit_at_ns, .. } => Some(commit_at_ns),
                _ => None,
            }
        }

        pub(super) fn commit_at(&mut self, at_ns: u64) {
            if let Holding::Armed {
                on,
                off,
                commit_at_ns,
            } = self.holding
                && at_ns >= commit_at_ns
            {
                self.on_time = on;
                self.off_time = off;
                self.epoch_ns = commit_at_ns;
                self.holding = Holding::Empty;
            }
        }

        pub(super) fn duty_ppm(&self) -> u64 {
            if !self.enabled() {
                return 0;
            }
            let high = match (self.on_time, self.off_time) {
                (_, 0) => 1_000_000,
                (0, _) => 0,
                (on, off) => (u64::from(on) + 1) * 1_000_000 / (u64::from(on) + u64::from(off) + 2),
            };
            if !self.config().is_set(CONFIG::INVERT) {
                high
            } else {
                1_000_000 - high
            }
        }

        pub(super) fn duty_500ths(&self) -> u16 {
            ((self.duty_ppm() + 1000) / 2000) as u16
        }

        pub(super) fn read(&self, reg: Reg) -> u32 {
            match reg {
                Reg::OnTime => u32::from(self.on_time),
                Reg::OffTime => u32::from(self.off_time),
                Reg::Config => u32::from(self.config),
            }
        }

        pub(super) fn write(&mut self, reg: Reg, value: u32, now_ns: u64) -> bool {
            let val = value as u16;
            match reg {
                Reg::OnTime => {
                    if !self.enabled() {
                        self.on_time = val;
                        self.holding = Holding::Empty;
                    } else {
                        self.stage_on(val, now_ns);
                    }
                    true
                }
                Reg::OffTime => {
                    if !self.enabled() {
                        self.off_time = val;
                        self.holding = Holding::Empty;
                    } else {
                        self.stage_off(val, now_ns);
                    }
                    true
                }
                Reg::Config => {
                    if (val & !CFG_VALID_MASK) != 0 {
                        return false;
                    }
                    let was_enabled = self.enabled();
                    let clock = CONFIG::CLOCK_LOW::SET.value | CONFIG::PREDIVIDER::SET.value;
                    let timing_changed = (self.config ^ val) & clock != 0;
                    self.config = val;
                    let now_enabled = self.enabled();
                    if !now_enabled {
                        self.holding = Holding::Empty;
                    } else if !was_enabled {
                        self.epoch_ns = now_ns;
                        self.holding = Holding::Empty;
                    } else if timing_changed {
                        self.epoch_ns = now_ns;
                        if let Holding::Armed { on, off, .. } = self.holding {
                            self.arm_or_commit(on, off, now_ns);
                        }
                    }
                    true
                }
            }
        }

        fn stage_on(&mut self, on: u16, now_ns: u64) {
            match self.holding {
                Holding::Empty | Holding::OnOnly(_) => self.holding = Holding::OnOnly(on),
                Holding::OffOnly(off) | Holding::Armed { off, .. } => {
                    self.arm_or_commit(on, off, now_ns);
                }
            }
        }

        fn stage_off(&mut self, off: u16, now_ns: u64) {
            match self.holding {
                Holding::Empty | Holding::OffOnly(_) => self.holding = Holding::OffOnly(off),
                Holding::OnOnly(on) | Holding::Armed { on, .. } => {
                    self.arm_or_commit(on, off, now_ns);
                }
            }
        }

        fn arm_or_commit(&mut self, on: u16, off: u16, now_ns: u64) {
            if let Some(commit_at_ns) = self.next_period_boundary(now_ns) {
                self.holding = Holding::Armed {
                    on,
                    off,
                    commit_at_ns,
                };
            } else {
                // MEC1632 Section 31.3.1: Full On / Full Off commits immediately once both halves are written.
                self.on_time = on;
                self.off_time = off;
                self.epoch_ns = now_ns;
                self.holding = Holding::Empty;
            }
        }
    }
}

mod tach {
    use tock_registers::{LocalRegisterCopy, register_bitfields};

    use super::{clow_ns, clow_ticks};

    register_bitfields![u32,
        CONTROL [
            LIMIT_IRQ_EN OFFSET(0) NUMBITS(1) [],
            ENABLE OFFSET(1) NUMBITS(1) [],
            FILTER_EN OFFSET(8) NUMBITS(1) [],
            PERIOD_CAPTURE OFFSET(10) NUMBITS(1) [],
            EDGES OFFSET(11) NUMBITS(2) [
                Two = 0,
                Three = 1,
                Five = 2,
                Nine = 3,
            ],
            CAPTURE_IRQ_EN OFFSET(14) NUMBITS(1) [],
            INPUT_IRQ_EN OFFSET(15) NUMBITS(1) [],
            /// The latched counter. Read only.
            COUNT OFFSET(16) NUMBITS(16) [],
        ],
        STATUS [
            OUT_OF_LIMIT OFFSET(0) NUMBITS(1) [],
            PIN OFFSET(1) NUMBITS(1) [],
            TOGGLED OFFSET(2) NUMBITS(1) [],
            CAPTURED OFFSET(3) NUMBITS(1) [],
        ],
    ];

    const BASE: u32 = 0x00f0_6000;

    const CTRL_WRITABLE_MASK: u32 = CONTROL::LIMIT_IRQ_EN::SET.value
        | CONTROL::ENABLE::SET.value
        | CONTROL::FILTER_EN::SET.value
        | CONTROL::PERIOD_CAPTURE::SET.value
        | CONTROL::EDGES::SET.value
        | CONTROL::CAPTURE_IRQ_EN::SET.value
        | CONTROL::INPUT_IRQ_EN::SET.value;
    const CTRL_VALID_MASK: u32 = CTRL_WRITABLE_MASK | CONTROL::COUNT::SET.value;

    const STAT_W1C_MASK: u32 =
        STATUS::OUT_OF_LIMIT::SET.value | STATUS::TOGGLED::SET.value | STATUS::CAPTURED::SET.value;
    const STAT_VALID_MASK: u32 = STAT_W1C_MASK | STATUS::PIN::SET.value;

    const OVERFLOW_TICKS: u64 = 0xffff;
    const GLITCH_FILTER_TICKS: u64 = 3;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum Reg {
        Control,
        Status,
        HighLimit,
        LowLimit,
    }

    impl Reg {
        pub(super) fn decode(addr: u32, size: u8) -> Option<Self> {
            if size != 4 {
                return None;
            }
            match addr.checked_sub(BASE)? {
                0x00 => Some(Self::Control),
                0x04 => Some(Self::Status),
                0x08 => Some(Self::HighLimit),
                0x0c => Some(Self::LowLimit),
                _ => None,
            }
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Mode {
        PulseCount,
        PeriodCapture,
    }

    use CONTROL::EDGES::Value as Edges;

    /// The edges that end a capture.
    fn edge_count(edges: Edges) -> u8 {
        match edges {
            Edges::Two => 2,
            Edges::Three => 3,
            Edges::Five => 5,
            Edges::Nine => 9,
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum CaptureState {
        Idle,
        Running { since_ns: u64, edges_seen: u8 },
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum FilterPending {
        None,
        Waiting {
            target_level: bool,
            ready_at_ns: u64,
        },
    }

    #[derive(Debug)]
    pub(super) struct Tach0 {
        control: u32,
        latched_count: u16,
        status_flags: u32,
        high_limit: u16,
        low_limit: u16,
        raw_level: bool,
        filtered_level: bool,
        filter_pending: FilterPending,
        capture: CaptureState,
    }

    impl Tach0 {
        pub(super) const fn new() -> Self {
            Self {
                control: 0,
                latched_count: 0,
                status_flags: 0,
                high_limit: 0xffff,
                low_limit: 0x0000,
                raw_level: true,
                filtered_level: true,
                filter_pending: FilterPending::None,
                capture: CaptureState::Idle,
            }
        }

        fn control(&self) -> LocalRegisterCopy<u32, CONTROL::Register> {
            LocalRegisterCopy::new(self.control)
        }

        fn enabled(&self) -> bool {
            self.control().is_set(CONTROL::ENABLE)
        }

        /// `EDGES` has two bits, so every value names a count.
        fn edges(&self) -> Edges {
            self.control()
                .read_as_enum(CONTROL::EDGES)
                .unwrap_or(Edges::Nine)
        }

        fn mode(&self) -> Mode {
            if self.control().is_set(CONTROL::PERIOD_CAPTURE) {
                Mode::PeriodCapture
            } else {
                Mode::PulseCount
            }
        }

        fn filter_enabled(&self) -> bool {
            self.control().is_set(CONTROL::FILTER_EN)
        }

        pub(super) fn irq_level(&self) -> bool {
            let status = LocalRegisterCopy::<u32, STATUS::Register>::new(self.status_flags);
            let control = self.control();
            let captured =
                status.is_set(STATUS::CAPTURED) && control.is_set(CONTROL::CAPTURE_IRQ_EN);
            let out_of_limit =
                status.is_set(STATUS::OUT_OF_LIMIT) && control.is_set(CONTROL::LIMIT_IRQ_EN);
            let toggled = status.is_set(STATUS::TOGGLED) && control.is_set(CONTROL::INPUT_IRQ_EN);
            captured || out_of_limit || toggled
        }

        pub(super) fn read(&self, reg: Reg) -> u32 {
            match reg {
                Reg::Control => CONTROL::COUNT.val(self.latched_count.into()).value | self.control,
                Reg::Status => {
                    self.status_flags | STATUS::PIN.val(self.filtered_level.into()).value
                }
                Reg::HighLimit => u32::from(self.high_limit),
                Reg::LowLimit => u32::from(self.low_limit),
            }
        }

        pub(super) fn write(&mut self, reg: Reg, value: u32, now_ns: u64) -> bool {
            match reg {
                Reg::Control => {
                    if (value & !CTRL_VALID_MASK) != 0 {
                        return false;
                    }
                    let prev_enable = self.enabled();
                    let prev_mode = self.mode();
                    let prev_edges = self.edges();
                    let prev_filter = self.filter_enabled();

                    // Upper 16 bits are read-only latched counter; ignore on write so RMW works.
                    self.control = value & CTRL_WRITABLE_MASK;

                    if self.mode() == Mode::PulseCount {
                        self.status_flags &= !STATUS::CAPTURED::SET.value;
                    }

                    if prev_filter && !self.filter_enabled() {
                        self.filter_pending = FilterPending::None;
                        self.filtered_level = self.raw_level;
                    }

                    if !self.enabled() {
                        self.capture = CaptureState::Idle;
                    } else if self.mode() == Mode::PeriodCapture {
                        let rearm = !prev_enable
                            || prev_mode != Mode::PeriodCapture
                            || prev_edges != self.edges();
                        if rearm {
                            self.capture = CaptureState::Running {
                                since_ns: now_ns,
                                edges_seen: 0,
                            };
                        }
                    } else {
                        self.capture = CaptureState::Idle;
                    }
                    true
                }
                Reg::Status => {
                    if (value & !STAT_VALID_MASK) != 0 {
                        return false;
                    }
                    self.status_flags &= !(value & STAT_W1C_MASK);
                    true
                }
                Reg::HighLimit => {
                    if (value & !0xffff) != 0 {
                        return false;
                    }
                    self.high_limit = value as u16;
                    true
                }
                Reg::LowLimit => {
                    if (value & !0xffff) != 0 {
                        return false;
                    }
                    self.low_limit = value as u16;
                    true
                }
            }
        }

        /// Advance glitch filter and Mode 1 overflow timers up to `at_ns`.
        /// Returns `true` if a new capture or overflow event occurred.
        pub(super) fn advance_to(&mut self, at_ns: u64) -> bool {
            let mut event = false;
            loop {
                let next_filter = match self.filter_pending {
                    FilterPending::Waiting { ready_at_ns, .. } if ready_at_ns <= at_ns => {
                        Some(ready_at_ns)
                    }
                    _ => None,
                };
                let next_ovf = self.overflow_deadline_ns().filter(|&t| t <= at_ns);
                match (next_filter, next_ovf) {
                    (Some(ft), Some(ot)) if ft <= ot => {
                        if let FilterPending::Waiting { target_level, .. } = self.filter_pending {
                            self.filter_pending = FilterPending::None;
                            if self.accept_filtered_edge(ft, target_level) {
                                event = true;
                            }
                        }
                    }
                    (_, Some(ot)) => {
                        self.handle_overflow(ot);
                        event = true;
                    }
                    (Some(ft), None) => {
                        if let FilterPending::Waiting { target_level, .. } = self.filter_pending {
                            self.filter_pending = FilterPending::None;
                            if self.accept_filtered_edge(ft, target_level) {
                                event = true;
                            }
                        }
                    }
                    (None, None) => break,
                }
            }
            event
        }

        /// Inject a raw pin transition at `edge_ns`. Returns `true` if it immediately latched a capture.
        pub(super) fn connect(&mut self, level: bool) {
            self.raw_level = level;
            self.filtered_level = level;
        }

        pub(super) fn push_raw_edge(&mut self, edge_ns: u64, level: bool) -> bool {
            if level == self.raw_level {
                return false;
            }
            self.raw_level = level;

            if !self.filter_enabled() {
                return self.accept_filtered_edge(edge_ns, level);
            }

            if level == self.filtered_level {
                // Returned to prior stable state before glitch window expired: reject glitch.
                self.filter_pending = FilterPending::None;
                false
            } else {
                let ready_at_ns = edge_ns.saturating_add(clow_ns(GLITCH_FILTER_TICKS));
                self.filter_pending = FilterPending::Waiting {
                    target_level: level,
                    ready_at_ns,
                };
                false
            }
        }

        fn overflow_deadline_ns(&self) -> Option<u64> {
            if !self.enabled() || self.mode() != Mode::PeriodCapture {
                return None;
            }
            match self.capture {
                CaptureState::Running { since_ns, .. } => {
                    Some(since_ns.saturating_add(clow_ns(OVERFLOW_TICKS)))
                }
                CaptureState::Idle => None,
            }
        }

        fn handle_overflow(&mut self, overflow_ns: u64) {
            self.latched_count = 0xffff;
            self.status_flags |= STATUS::CAPTURED::SET.value;
            self.check_limits(0xffff);
            self.capture = CaptureState::Running {
                since_ns: overflow_ns,
                edges_seen: 0,
            };
        }

        fn accept_filtered_edge(&mut self, edge_ns: u64, level: bool) -> bool {
            if level == self.filtered_level {
                return false;
            }
            let rising = !self.filtered_level && level;
            self.filtered_level = level;
            if !self.enabled() {
                return false;
            }
            self.status_flags |= STATUS::TOGGLED::SET.value;

            match self.mode() {
                Mode::PulseCount => {
                    if rising {
                        self.latched_count = self.latched_count.wrapping_add(1);
                        self.check_limits(self.latched_count);
                    }
                    false
                }
                Mode::PeriodCapture => {
                    let target = edge_count(self.edges());
                    match self.capture {
                        CaptureState::Idle => {
                            self.capture = CaptureState::Running {
                                since_ns: edge_ns,
                                edges_seen: 1,
                            };
                            false
                        }
                        CaptureState::Running {
                            since_ns,
                            edges_seen,
                        } => {
                            if edges_seen == 0 {
                                self.capture = CaptureState::Running {
                                    since_ns: edge_ns,
                                    edges_seen: 1,
                                };
                                return false;
                            }
                            let next_edges = edges_seen.saturating_add(1);
                            if next_edges >= target {
                                let ticks = clow_ticks(edge_ns.saturating_sub(since_ns))
                                    .min(OVERFLOW_TICKS)
                                    as u16;
                                self.latched_count = ticks;
                                self.status_flags |= STATUS::CAPTURED::SET.value;
                                self.check_limits(ticks);
                                // The closing edge starts the next N-edge tach interval.
                                self.capture = CaptureState::Running {
                                    since_ns: edge_ns,
                                    edges_seen: 1,
                                };
                                true
                            } else {
                                self.capture = CaptureState::Running {
                                    since_ns,
                                    edges_seen: next_edges,
                                };
                                false
                            }
                        }
                    }
                }
            }
        }

        fn check_limits(&mut self, count: u16) {
            if count > self.high_limit || count < self.low_limit {
                self.status_flags |= STATUS::OUT_OF_LIMIT::SET.value;
            }
        }
    }
}

mod plant {
    /// Maximum nominal fan speed at 100% PWM duty (matches T480 RPM/duty table scale).
    const MAX_RPM: u64 = 12_000;
    const MAX_MRPM: u64 = MAX_RPM * 1_000;
    /// Minimum PWM duty (10%, 50/500) to break static friction from rest.
    const START_DUTY_PPM: u64 = 100_000;
    /// Minimum PWM duty (4%, 20/500) to sustain rotation once spinning.
    const SUSTAIN_DUTY_PPM: u64 = 40_000;
    /// Acceleration and coast-down rates in RPM/s.
    const ACCEL_RPM_PER_S: u64 = 20_000;
    const DECEL_RPM_PER_S: u64 = 20_000;
    const STALL_DECEL_RPM_PER_S: u64 = 60_000;
    /// 2 pulses per revolution = 4 tach edges per revolution -> 15e12 mRPM*ns per edge.
    const EDGE_PHASE_THRESHOLD: u128 = 15_000_000_000_000;
    /// Fixed 200 us physics integration substep during acceleration/deceleration.
    const STEP_NS: u64 = 200_000;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum MotorState {
        Stopped,
        Spinning,
        Stalled,
    }

    #[derive(Debug)]
    pub(super) struct FanPlant {
        duty_ppm: u64,
        motor: MotorState,
        rpm_milli: u64,
        rpm_frac: u64,
        phase_accum: u128,
        pub(super) pin_level: bool,
    }

    impl FanPlant {
        pub(super) const fn new() -> Self {
            Self {
                duty_ppm: 0,
                motor: MotorState::Stopped,
                rpm_milli: 0,
                rpm_frac: 0,
                phase_accum: 0,
                pin_level: true,
            }
        }

        pub(super) fn set_duty_ppm(&mut self, duty_ppm: u64) {
            self.duty_ppm = duty_ppm.min(1_000_000);
            self.refresh_motor();
        }

        pub(super) fn set_stalled(&mut self, stalled: bool) {
            if stalled {
                self.motor = MotorState::Stalled;
            } else if self.motor == MotorState::Stalled {
                self.motor = if self.rpm_milli > 0 && self.duty_ppm >= SUSTAIN_DUTY_PPM {
                    MotorState::Spinning
                } else {
                    MotorState::Stopped
                };
                self.refresh_motor();
            }
        }

        pub(super) const fn rpm(&self) -> u32 {
            ((self.rpm_milli + 500) / 1_000) as u32
        }

        fn refresh_motor(&mut self) {
            match self.motor {
                MotorState::Stalled => {}
                MotorState::Stopped => {
                    if self.duty_ppm >= START_DUTY_PPM {
                        self.motor = MotorState::Spinning;
                    }
                }
                MotorState::Spinning => {
                    if self.duty_ppm < SUSTAIN_DUTY_PPM {
                        self.motor = MotorState::Stopped;
                    }
                }
            }
        }

        fn target_mrpm(&self) -> u64 {
            match self.motor {
                MotorState::Spinning => (MAX_MRPM * self.duty_ppm) / 1_000_000,
                MotorState::Stopped | MotorState::Stalled => 0,
            }
        }

        /// Advance deterministic fan physics from `from_ns` to `to_ns`, invoking `on_edge` for
        /// every tach pin transition in chronological order.
        pub(super) fn advance<F>(&mut self, from_ns: u64, to_ns: u64, mut on_edge: F)
        where
            F: FnMut(u64, bool),
        {
            if to_ns <= from_ns {
                return;
            }
            self.refresh_motor();
            let mut t = from_ns;
            let target = self.target_mrpm();

            while t < to_ns {
                if self.rpm_milli == target {
                    self.rpm_frac = 0;
                    if target == 0 {
                        return;
                    }
                    // Steady-state fast path: jump directly from edge to edge without 200 us substeps.
                    self.emit_steady_edges(t, to_ns, target, &mut on_edge);
                    return;
                }

                let dt = (to_ns - t).min(STEP_NS);
                let prev_rpm = self.rpm_milli;
                if self.rpm_milli < target {
                    let num = (ACCEL_RPM_PER_S as u128) * (dt as u128) + u128::from(self.rpm_frac);
                    let step = (num / 1_000_000) as u64;
                    self.rpm_frac = (num % 1_000_000) as u64;
                    let next = self.rpm_milli.saturating_add(step);
                    if next >= target {
                        self.rpm_milli = target;
                        self.rpm_frac = 0;
                    } else {
                        self.rpm_milli = next;
                    }
                } else {
                    let rate = if self.motor == MotorState::Stalled {
                        STALL_DECEL_RPM_PER_S
                    } else {
                        DECEL_RPM_PER_S
                    };
                    let num = (rate as u128) * (dt as u128) + u128::from(self.rpm_frac);
                    let step = (num / 1_000_000) as u64;
                    self.rpm_frac = (num % 1_000_000) as u64;
                    let next = self.rpm_milli.saturating_sub(step);
                    if next <= target {
                        self.rpm_milli = target;
                        self.rpm_frac = 0;
                    } else {
                        self.rpm_milli = next;
                    }
                }

                let avg_rpm = (prev_rpm + self.rpm_milli) / 2;
                if avg_rpm > 0 {
                    self.emit_steady_edges(t, t + dt, avg_rpm, &mut on_edge);
                }
                t += dt;
            }
        }

        fn emit_steady_edges<F>(
            &mut self,
            mut start_ns: u64,
            end_ns: u64,
            mrpm: u64,
            on_edge: &mut F,
        ) where
            F: FnMut(u64, bool),
        {
            let speed = u128::from(mrpm);
            while start_ns < end_ns {
                let dt = u128::from(end_ns - start_ns);
                let need = EDGE_PHASE_THRESHOLD - self.phase_accum;
                let avail = speed * dt;
                if avail < need {
                    self.phase_accum += avail;
                    break;
                }
                let offset_ns = need.div_ceil(speed) as u64;
                let edge_ns = start_ns.saturating_add(offset_ns).min(end_ns);
                self.phase_accum = 0;
                self.pin_level = !self.pin_level;
                on_edge(edge_ns, self.pin_level);
                start_ns = edge_ns;
            }
        }
    }
}

mod peci {
    use tock_registers::{LocalRegisterCopy, register_bitfields};

    register_bitfields![u8,
        CONTROL [
            POWER_DOWN OFFSET(0) NUMBITS(1) [],
            RESET OFFSET(3) NUMBITS(1) [],
            FIFO_RESET OFFSET(5) NUMBITS(1) [],
            /// Transmit and receive enable.
            START OFFSET(6) NUMBITS(2) [
                Both = 3,
            ],
        ],
        STATUS1 [
            DONE OFFSET(0) NUMBITS(1) [],
            ERROR OFFSET(2) NUMBITS(1) [],
        ],
        STATUS2 [
            WRITE_FULL OFFSET(0) NUMBITS(1) [],
            READ_READY OFFSET(1) NUMBITS(1) [],
            READ_EMPTY OFFSET(3) NUMBITS(1) [],
            IDLE OFFSET(7) NUMBITS(1) [],
        ],
        ERROR [
            FRAME OFFSET(0) NUMBITS(1) [],
            BUS OFFSET(3) NUMBITS(1) [],
        ],
        INTERRUPT_ENABLE1 [
            DONE OFFSET(1) NUMBITS(1) [],
            ERROR OFFSET(2) NUMBITS(1) [],
        ],
    ];

    const BASE: u32 = 0x00f0_6400;
    const CPU_TARGET_ADDR: u8 = 0x30;
    const DEFAULT_TEMP_C: i16 = 55;
    const DEFAULT_TJMAX_C: u8 = 100;
    const DEFAULT_DELAY_NS: u64 = 50_000;
    const PECI_DIB_REV: u8 = 0x31;
    const PECI_BLK_ID: u8 = 0x01;

    const STA1_W1C_MASK: u8 = 0x07;

    const CMD_GET_TEMP: u8 = 0x01;
    const CMD_RD_PKG_CFG: u8 = 0xa1;
    const CMD_GET_DIB: u8 = 0xf7;

    const CC_PASSED: u8 = 0x40;
    const CC_ILLEGAL_REQ: u8 = 0x90;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum Reg {
        WrBuf,
        RdBuf,
        Ctrl,
        Sta1,
        Sta2,
        Err,
        IntEn1,
        IntEn2,
        Obt1,
        Obt2,
        Rtr1,
        Rtr2,
        BlkId,
        Rev,
    }

    impl Reg {
        pub(super) fn decode(addr: u32, size: u8) -> Option<Self> {
            if size != 1 {
                return None;
            }
            match addr.checked_sub(BASE)? {
                0x00 => Some(Self::WrBuf),
                0x04 => Some(Self::RdBuf),
                0x08 => Some(Self::Ctrl),
                0x0c => Some(Self::Sta1),
                0x10 => Some(Self::Sta2),
                0x14 => Some(Self::Err),
                0x18 => Some(Self::IntEn1),
                0x1c => Some(Self::IntEn2),
                0x20 => Some(Self::Obt1),
                0x24 => Some(Self::Obt2),
                0x28 => Some(Self::Rtr1),
                0x2c => Some(Self::Rtr2),
                0x40 => Some(Self::BlkId),
                0x44 => Some(Self::Rev),
                _ => None,
            }
        }
    }

    use std::collections::VecDeque;

    const FIFO_CAP: usize = 32;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Command {
        Ping,
        GetDib,
        GetTemp,
        RdPkgConfig { index: u8, param: u16 },
        BadTarget,
        BadFrame,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct InFlight {
        deadline_ns: Option<u64>,
        cmd: Command,
        wfcs: u8,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum State {
        PoweredDown,
        Idle,
        Busy(InFlight),
    }

    #[derive(Debug)]
    pub(super) struct Peci {
        state: State,
        tx_fifo: VecDeque<u8>,
        rx_fifo: VecDeque<u8>,
        last_wr: u8,
        ctrl: u8,
        sta1: u8,
        err: u8,
        inten1: u8,
        inten2: u8,
        obt1: u8,
        obt2: u8,
        rtr1: u8,
        rtr2: u8,
        temp_c: i16,
        tjmax_c: u8,
        delay_ns: u64,
        /// The CPU only answers in S0.
        pub(super) cpu_powered: bool,
    }

    impl Peci {
        pub(super) fn new() -> Self {
            Self {
                state: State::PoweredDown,
                tx_fifo: VecDeque::with_capacity(FIFO_CAP),
                rx_fifo: VecDeque::with_capacity(FIFO_CAP),
                last_wr: 0,
                ctrl: CONTROL::POWER_DOWN::SET.value,
                sta1: 0,
                err: 0,
                inten1: 0,
                inten2: 0,
                obt1: 0,
                obt2: 0,
                rtr1: 0,
                rtr2: 0,
                temp_c: DEFAULT_TEMP_C,
                tjmax_c: DEFAULT_TJMAX_C,
                delay_ns: DEFAULT_DELAY_NS,
                cpu_powered: true,
            }
        }

        pub(super) fn reset_controller(&self) -> Self {
            Self {
                temp_c: self.temp_c,
                tjmax_c: self.tjmax_c,
                delay_ns: self.delay_ns,
                cpu_powered: self.cpu_powered,
                ..Self::new()
            }
        }

        pub(super) fn set_temp(&mut self, c: i16) {
            self.temp_c = c;
        }

        pub(super) fn set_delay(&mut self, ns: u64) {
            self.delay_ns = ns;
        }

        pub(super) fn irq_level(&self) -> bool {
            let status = LocalRegisterCopy::<u8, STATUS1::Register>::new(self.sta1);
            let enable = LocalRegisterCopy::<u8, INTERRUPT_ENABLE1::Register>::new(self.inten1);
            let done = status.is_set(STATUS1::DONE) && enable.is_set(INTERRUPT_ENABLE1::DONE);
            let error = status.is_set(STATUS1::ERROR) && enable.is_set(INTERRUPT_ENABLE1::ERROR);
            done || error
        }

        fn sta2(&self) -> u8 {
            match self.state {
                State::Busy(_) => STATUS2::READ_EMPTY::SET.value,
                State::Idle | State::PoweredDown => {
                    let empty = self.rx_fifo.is_empty();
                    (STATUS2::IDLE::SET
                        + STATUS2::WRITE_FULL.val((self.tx_fifo.len() >= FIFO_CAP).into())
                        + STATUS2::READ_EMPTY.val(empty.into())
                        + STATUS2::READ_READY.val((!empty).into()))
                    .value
                }
            }
        }

        pub(super) fn read(&mut self, reg: Reg) -> u32 {
            let byte = match reg {
                Reg::WrBuf => self.last_wr,
                Reg::RdBuf => match self.state {
                    State::Busy(_) => 0xff,
                    State::Idle | State::PoweredDown => self.rx_fifo.pop_front().unwrap_or(0xff),
                },
                Reg::Ctrl => self.ctrl,
                Reg::Sta1 => self.sta1,
                Reg::Sta2 => self.sta2(),
                Reg::Err => self.err,
                Reg::IntEn1 => self.inten1,
                Reg::IntEn2 => self.inten2,
                Reg::Obt1 => self.obt1,
                Reg::Obt2 => self.obt2,
                Reg::Rtr1 => self.rtr1,
                Reg::Rtr2 => self.rtr2,
                Reg::BlkId => PECI_BLK_ID,
                Reg::Rev => PECI_DIB_REV,
            };
            u32::from(byte)
        }

        pub(super) fn write(&mut self, reg: Reg, value: u32, now_ns: u64) -> bool {
            let val = value as u8;
            match reg {
                Reg::WrBuf => {
                    self.last_wr = val;
                    if matches!(self.state, State::Idle | State::PoweredDown)
                        && self.tx_fifo.len() < FIFO_CAP
                    {
                        self.tx_fifo.push_back(val);
                    }
                    true
                }
                Reg::RdBuf | Reg::Sta2 | Reg::BlkId | Reg::Rev => false,
                Reg::Ctrl => {
                    self.write_ctrl(val, now_ns);
                    true
                }
                Reg::Sta1 => {
                    self.sta1 &= !(val & STA1_W1C_MASK);
                    true
                }
                Reg::Err => {
                    self.err &= !val;
                    true
                }
                Reg::IntEn1 => {
                    self.inten1 = val;
                    true
                }
                Reg::IntEn2 => {
                    self.inten2 = val;
                    true
                }
                Reg::Obt1 => {
                    self.obt1 = val;
                    true
                }
                Reg::Obt2 => {
                    self.obt2 = val;
                    true
                }
                Reg::Rtr1 => {
                    self.rtr1 = val;
                    true
                }
                Reg::Rtr2 => {
                    self.rtr2 = val;
                    true
                }
            }
        }

        fn write_ctrl(&mut self, val: u8, now_ns: u64) {
            self.ctrl = val;
            let control = LocalRegisterCopy::<u8, CONTROL::Register>::new(val);

            if control.is_set(CONTROL::RESET) {
                self.tx_fifo.clear();
                self.rx_fifo.clear();
                self.sta1 = 0;
                self.err = 0;
                self.ctrl &= !CONTROL::START::SET.value;
                self.state = if control.is_set(CONTROL::POWER_DOWN) {
                    State::PoweredDown
                } else {
                    State::Idle
                };
                return;
            }

            if control.is_set(CONTROL::FIFO_RESET) {
                self.tx_fifo.clear();
                self.rx_fifo.clear();
            }

            if control.is_set(CONTROL::POWER_DOWN) {
                self.ctrl &= !CONTROL::START::SET.value;
                self.state = State::PoweredDown;
                return;
            }

            if matches!(self.state, State::PoweredDown) {
                self.state = State::Idle;
            }

            if control.matches_all(CONTROL::START::Both) && matches!(self.state, State::Idle) {
                let (cmd, wfcs) = self.decode_tx_frame();
                self.tx_fifo.clear();
                self.rx_fifo.clear();
                let deadline_ns = if self.delay_ns == u64::MAX || !self.cpu_powered {
                    None
                } else {
                    Some(now_ns.saturating_add(self.delay_ns))
                };
                self.state = State::Busy(InFlight {
                    deadline_ns,
                    cmd,
                    wfcs,
                });
            }
        }

        fn decode_tx_frame(&mut self) -> (Command, u8) {
            let raw = self.tx_fifo.make_contiguous();
            let len = raw.len();
            if len < 3 {
                return (Command::BadFrame, 0);
            }
            let addr = raw[0];
            let wl = usize::from(raw[1]);
            let rl = raw[2];
            if len != 3 + wl {
                return (Command::BadFrame, 0);
            }
            let wfcs = crate::crc8(raw);
            if addr != CPU_TARGET_ADDR {
                return (Command::BadTarget, wfcs);
            }
            let cmd = match (wl, rl) {
                (0, 0) => Command::Ping,
                (1, 2) if raw[3] == CMD_GET_TEMP => Command::GetTemp,
                (1, 8) if raw[3] == CMD_GET_DIB => Command::GetDib,
                (5, 5) if raw[3] == CMD_RD_PKG_CFG => Command::RdPkgConfig {
                    index: raw[5],
                    param: u16::from_le_bytes([raw[6], raw[7]]),
                },
                _ => Command::BadFrame,
            };
            (cmd, wfcs)
        }

        pub(super) fn tick(&mut self, now_ns: u64) -> bool {
            let State::Busy(tx) = self.state else {
                return false;
            };
            let Some(deadline) = tx.deadline_ns else {
                return false;
            };
            if now_ns < deadline {
                return false;
            }

            self.state = State::Idle;
            self.ctrl &= !CONTROL::START::SET.value;
            self.rx_fifo.clear();

            match tx.cmd {
                Command::Ping => {
                    self.sta1 |= STATUS1::DONE::SET.value;
                }
                Command::GetTemp => {
                    let rel = ((i32::from(self.temp_c) - i32::from(self.tjmax_c)) * 64)
                        .clamp(i32::from(i16::MIN), i32::from(i16::MAX))
                        as i16;
                    let payload = rel.to_le_bytes();
                    self.push_rx_frame(tx.wfcs, &payload);
                    self.sta1 |= STATUS1::DONE::SET.value;
                }
                Command::GetDib => {
                    let payload = [0x00, PECI_DIB_REV, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00];
                    self.push_rx_frame(tx.wfcs, &payload);
                    self.sta1 |= STATUS1::DONE::SET.value;
                }
                Command::RdPkgConfig { index, param } => {
                    let payload = match (index, param) {
                        (0x10, 0x0000) => [CC_PASSED, 0x00, 0x00, self.tjmax_c, 0x00],
                        (0x00, 0x0000) => [CC_PASSED, 0x00, 0x00, 0x00, 0x00],
                        _ => [CC_ILLEGAL_REQ, 0x00, 0x00, 0x00, 0x00],
                    };
                    self.push_rx_frame(tx.wfcs, &payload);
                    self.sta1 |= STATUS1::DONE::SET.value;
                }
                Command::BadTarget => {
                    self.err |= ERROR::BUS::SET.value;
                    self.sta1 |= STATUS1::ERROR::SET.value;
                }
                Command::BadFrame => {
                    self.err |= ERROR::FRAME::SET.value;
                    self.sta1 |= STATUS1::ERROR::SET.value;
                }
            }
            true
        }

        fn push_rx_frame(&mut self, wfcs: u8, payload: &[u8]) {
            self.rx_fifo.push_back(wfcs);
            self.rx_fifo.extend(payload.iter().copied());
            self.rx_fifo.push_back(crate::crc8(payload));
        }
    }
}

mod adc {
    use tock_registers::fields::Field;
    use tock_registers::{LocalRegisterCopy, register_bitfields};

    register_bitfields![u32,
        CONTROL [
            ACTIVATE OFFSET(0) NUMBITS(1) [],
            START_ONCE OFFSET(1) NUMBITS(1) [],
            START_REPEAT OFFSET(2) NUMBITS(1) [],
            POWER_SAVER OFFSET(3) NUMBITS(1) [],
            REPEAT_DONE OFFSET(6) NUMBITS(1) [],
            ONCE_DONE OFFSET(7) NUMBITS(1) [],
        ],
        /// In units of 40 us.
        DELAY [
            START OFFSET(0) NUMBITS(16) [],
            REPEAT OFFSET(16) NUMBITS(16) [],
        ],
    ];

    const BASE: u32 = 0x00f0_6800;
    const CONV_NS_PER_CHANNEL: u64 = 10_000;
    const DELAY_UNIT_NS: u64 = 40_000;
    const DEFAULT_CODE_10BIT: u16 = 0x155;

    const CTRL_VALID_MASK: u32 = CONTROL::ACTIVATE::SET.value
        | CONTROL::START_ONCE::SET.value
        | CONTROL::START_REPEAT::SET.value
        | CONTROL::POWER_SAVER::SET.value
        | CONTROL::REPEAT_DONE::SET.value
        | CONTROL::ONCE_DONE::SET.value;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum Reg {
        Control,
        Delay,
        Status,
        OneShot,
        Repeat,
        Reading(usize),
    }

    impl Reg {
        pub(super) fn decode(addr: u32, size: u8) -> Option<Self> {
            let off = addr.checked_sub(BASE)?;
            if (0x14..=0x50).contains(&off) && (off - 0x14).is_multiple_of(4) {
                if size == 4 || size == 2 {
                    return Some(Self::Reading(((off - 0x14) / 4) as usize));
                }
                return None;
            }
            if size != 4 {
                return None;
            }
            match off {
                0x00 => Some(Self::Control),
                0x04 => Some(Self::Delay),
                0x08 => Some(Self::Status),
                0x0c => Some(Self::OneShot),
                0x10 => Some(Self::Repeat),
                _ => None,
            }
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum ConvKind {
        OneShot,
        Repeat,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Phase {
        Idle,
        Converting {
            kind: ConvKind,
            channels: u16,
            deadline_ns: u64,
        },
        WaitingRepeat {
            deadline_ns: u64,
        },
    }

    #[derive(Debug)]
    pub(super) struct Adc0 {
        activate: bool,
        start_repeat: bool,
        power_saver: bool,
        one_stat: bool,
        rpt_stat: bool,
        delay_reg: u32,
        ch_status: u16,
        single_en: u16,
        rpt_en: u16,
        inputs: [u16; 16],
        readings: [u16; 16],
        phase: Phase,
        queued_oneshot: Option<u16>,
    }

    impl Adc0 {
        pub(super) const fn new() -> Self {
            Self {
                activate: false,
                start_repeat: false,
                power_saver: false,
                one_stat: false,
                rpt_stat: false,
                delay_reg: 0,
                ch_status: 0,
                single_en: 0,
                rpt_en: 0,
                inputs: [DEFAULT_CODE_10BIT; 16],
                readings: [0; 16],
                phase: Phase::Idle,
                queued_oneshot: None,
            }
        }

        pub(super) const fn one_shot_stat(&self) -> bool {
            self.one_stat
        }

        pub(super) const fn repeat_stat(&self) -> bool {
            self.rpt_stat
        }

        fn delay_ns(&self, field: Field<u32, DELAY::Register>) -> u64 {
            let delay = LocalRegisterCopy::<u32, DELAY::Register>::new(self.delay_reg);
            u64::from(delay.read(field)).saturating_mul(DELAY_UNIT_NS)
        }

        fn conv_duration_ns(channels: u16) -> u64 {
            u64::from(channels.count_ones()).saturating_mul(CONV_NS_PER_CHANNEL)
        }

        pub(super) fn read(&self, reg: Reg) -> u32 {
            match reg {
                Reg::Control => {
                    (CONTROL::ACTIVATE.val(self.activate.into())
                        + CONTROL::START_REPEAT.val(self.start_repeat.into())
                        + CONTROL::POWER_SAVER.val(self.power_saver.into())
                        + CONTROL::REPEAT_DONE.val(self.rpt_stat.into())
                        + CONTROL::ONCE_DONE.val(self.one_stat.into()))
                    .value
                }
                Reg::Delay => self.delay_reg,
                Reg::Status => u32::from(self.ch_status),
                Reg::OneShot => u32::from(self.single_en),
                Reg::Repeat => u32::from(self.rpt_en),
                Reg::Reading(ch) => u32::from(self.readings[ch] & 0x03ff),
            }
        }

        pub(super) fn write(&mut self, reg: Reg, value: u32, now_ns: u64) -> bool {
            match reg {
                Reg::Control => {
                    if (value & !CTRL_VALID_MASK) != 0 {
                        return false;
                    }
                    let control = LocalRegisterCopy::<u32, CONTROL::Register>::new(value);
                    if control.is_set(CONTROL::ONCE_DONE) {
                        self.one_stat = false;
                    }
                    if control.is_set(CONTROL::REPEAT_DONE) {
                        self.rpt_stat = false;
                    }
                    let prev_repeat = self.start_repeat;
                    self.activate = control.is_set(CONTROL::ACTIVATE);
                    self.power_saver = control.is_set(CONTROL::POWER_SAVER);
                    self.start_repeat = control.is_set(CONTROL::START_REPEAT);

                    if !self.start_repeat && matches!(self.phase, Phase::WaitingRepeat { .. }) {
                        self.phase = Phase::Idle;
                    }

                    let req_once = control.is_set(CONTROL::START_ONCE);
                    if req_once && self.activate && self.single_en != 0 {
                        self.one_stat = false;
                        match self.phase {
                            Phase::Idle | Phase::WaitingRepeat { .. } => {
                                self.start_conversion(ConvKind::OneShot, self.single_en, now_ns);
                            }
                            Phase::Converting { .. } => {
                                self.queued_oneshot = Some(self.single_en);
                            }
                        }
                    }

                    if self.start_repeat
                        && !prev_repeat
                        && self.activate
                        && self.rpt_en != 0
                        && matches!(self.phase, Phase::Idle)
                    {
                        let delay = self.delay_ns(DELAY::START);
                        if delay == 0 {
                            self.rpt_stat = false;
                            self.start_conversion(ConvKind::Repeat, self.rpt_en, now_ns);
                        } else {
                            self.phase = Phase::WaitingRepeat {
                                deadline_ns: now_ns.saturating_add(delay),
                            };
                        }
                    }
                    true
                }
                Reg::Delay => {
                    self.delay_reg = value;
                    true
                }
                Reg::Status => {
                    if (value & !0xffff) != 0 {
                        return false;
                    }
                    self.ch_status &= !(value as u16);
                    true
                }
                Reg::OneShot => {
                    if (value & !0xffff) != 0 {
                        return false;
                    }
                    self.single_en = value as u16;
                    true
                }
                Reg::Repeat => {
                    if (value & !0xffff) != 0 {
                        return false;
                    }
                    self.rpt_en = value as u16;
                    true
                }
                Reg::Reading(_) => false,
            }
        }

        fn start_conversion(&mut self, kind: ConvKind, channels: u16, now_ns: u64) {
            let duration = Self::conv_duration_ns(channels);
            self.phase = Phase::Converting {
                kind,
                channels,
                deadline_ns: now_ns.saturating_add(duration),
            };
        }

        pub(super) fn tick(&mut self, now_ns: u64) -> (bool, bool) {
            let mut one_done = false;
            let mut rpt_done = false;
            // Bounded loop to avoid infinite spinning when repeat_delay == 0 over huge time jumps.
            for _ in 0..64 {
                match self.phase {
                    Phase::Idle => break,
                    Phase::WaitingRepeat { deadline_ns } => {
                        if now_ns < deadline_ns {
                            break;
                        }
                        if self.activate && self.start_repeat && self.rpt_en != 0 {
                            self.rpt_stat = false;
                            self.start_conversion(ConvKind::Repeat, self.rpt_en, deadline_ns);
                        } else {
                            self.phase = Phase::Idle;
                        }
                    }
                    Phase::Converting {
                        kind,
                        channels,
                        deadline_ns,
                    } => {
                        if now_ns < deadline_ns {
                            break;
                        }
                        for ch in 0..16 {
                            if (channels & (1 << ch)) != 0 {
                                self.readings[ch] = self.inputs[ch] & 0x03ff;
                                self.ch_status |= 1 << ch;
                            }
                        }
                        match kind {
                            ConvKind::OneShot => {
                                self.one_stat = true;
                                one_done = true;
                            }
                            ConvKind::Repeat => {
                                self.rpt_stat = true;
                                rpt_done = true;
                            }
                        }
                        if let Some(ch_mask) = self.queued_oneshot.take()
                            && self.activate
                            && ch_mask != 0
                        {
                            self.one_stat = false;
                            self.start_conversion(ConvKind::OneShot, ch_mask, deadline_ns);
                        } else if self.activate && self.start_repeat && self.rpt_en != 0 {
                            let delay = self.delay_ns(DELAY::REPEAT);
                            self.phase = Phase::WaitingRepeat {
                                deadline_ns: deadline_ns.saturating_add(delay),
                            };
                        } else {
                            self.phase = Phase::Idle;
                        }
                    }
                }
            }
            (one_done, rpt_done)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PWM1_ON: u32 = 0x00f0_5880;
    const PWM1_OFF: u32 = 0x00f0_5884;
    const PWM1_CFG: u32 = 0x00f0_5888;

    const TACH0_CTRL: u32 = 0x00f0_6000;
    const TACH0_STAT: u32 = 0x00f0_6004;
    const TACH0_HI: u32 = 0x00f0_6008;
    const TACH0_LO: u32 = 0x00f0_600c;

    const PECI_WR: u32 = 0x00f0_6400;
    const PECI_RD: u32 = 0x00f0_6404;
    const PECI_CTRL: u32 = 0x00f0_6408;
    const PECI_STA1: u32 = 0x00f0_640c;
    const PECI_STA2: u32 = 0x00f0_6410;
    const PECI_ERR: u32 = 0x00f0_6414;
    const PECI_INTEN1: u32 = 0x00f0_6418;
    const PECI_BLKID: u32 = 0x00f0_6440;
    const PECI_REV: u32 = 0x00f0_6444;

    const ADC_CTRL: u32 = 0x00f0_6800;
    const ADC_DELAY: u32 = 0x00f0_6804;
    const ADC_STAT: u32 = 0x00f0_6808;
    const ADC_ONESHOT: u32 = 0x00f0_680c;
    const ADC_REPEAT: u32 = 0x00f0_6810;
    const ADC_CH0: u32 = 0x00f0_6814;

    use crate::crc8;

    fn peci_init(t: &mut Thermal) {
        assert_eq!(t.read(PECI_CTRL, 1), Some(0x01)); // PD=1 at POR
        assert!(t.write(PECI_CTRL, 1, 0x00));
        assert!(t.write(PECI_CTRL, 1, 0x08)); // RST
        assert!(t.write(PECI_CTRL, 1, 0x00));
        assert!(t.write(PECI_CTRL, 1, 0x20)); // FRST
        assert!(t.write(PECI_CTRL, 1, 0x00));
        assert_eq!(t.read(PECI_STA2, 1), Some(0x88)); // IDLE | RFE
    }

    fn peci_start(t: &mut Thermal, frame: &[u8]) {
        assert!(t.write(PECI_CTRL, 1, 0x20));
        assert!(t.write(PECI_CTRL, 1, 0x00));
        for &b in frame {
            assert!(t.write(PECI_WR, 1, u32::from(b)));
        }
        assert!(t.write(PECI_ERR, 1, 0xff));
        assert!(t.write(PECI_STA1, 1, 0x07));
        assert!(t.write(PECI_INTEN1, 1, 0x06));
        assert!(t.write(PECI_CTRL, 1, 0xc0));
    }

    fn peci_drain_rx(t: &mut Thermal) -> (u8, Vec<u8>, u8) {
        let wfcs = t.read(PECI_RD, 1).unwrap() as u8;
        let mut payload = Vec::new();
        let rfcs;
        loop {
            let b = t.read(PECI_RD, 1).unwrap() as u8;
            let s2 = t.read(PECI_STA2, 1).unwrap();
            if (s2 & 0x08) != 0 {
                rfcs = b;
                break;
            }
            payload.push(b);
        }
        (wfcs, payload, rfcs)
    }

    fn ticks_to_rpm(ticks: u16) -> u32 {
        600_000_000 / (u32::from(ticks) * 200)
    }

    #[test]
    fn strict_unsupported_rejects_bad_channels_widths_and_reserved_bits() {
        let mut t = Thermal::default();

        // Wrong channels and parent-owned GPIO/GIRQ spaces.
        for addr in [
            0x00f0_5980, // PWM3
            0x00f0_6080, // TACH1
            0x00f0_c0a0, // GIRQ16
            0x00f0_c4a0, // GPIO050
            0x00f0_6430, // PECI reserved
            0x00f0_588c, // PWM1 undefined
        ] {
            assert_eq!(t.read(addr, 4), None);
            assert!(!t.write(addr, 4, 0));
        }

        // Width and alignment checks.
        assert_eq!(t.read(PWM1_ON, 1), None);
        assert_eq!(t.read(PWM1_ON, 4), None);
        assert_eq!(t.read(PWM1_ON + 2, 2), None);
        assert!(!t.write(PWM1_CFG, 2, 0x0080)); // reserved bit 7

        assert_eq!(t.read(TACH0_CTRL, 2), None);
        assert!(!t.write(TACH0_STAT, 1, 1));
        assert!(!t.write(TACH0_CTRL, 4, 0x2000)); // reserved bit 13
        assert!(!t.write(TACH0_STAT, 4, 0x0010)); // reserved bit 4
        assert!(!t.write(TACH0_HI, 4, 0x1_0000)); // reserved upper 16
        assert!(!t.write(TACH0_LO, 4, 0x1_0000));

        assert_eq!(t.read(PECI_WR, 4), None);
        assert_eq!(t.read(PECI_WR + 1, 1), None);
        assert!(!t.write(PECI_RD, 1, 0));
        assert!(!t.write(PECI_STA2, 1, 0));
        assert!(!t.write(PECI_BLKID, 1, 0));
        assert!(!t.write(PECI_REV, 1, 0));

        assert_eq!(t.read(ADC_CTRL, 2), None);
        assert!(!t.write(ADC_CTRL, 4, 0x0100));
        assert!(!t.write(ADC_CH0, 4, 0));
    }

    #[test]
    fn peci_transactions_crc_early_read_and_timeout_recovery() {
        let mut t = Thermal::default();
        peci_init(&mut t);

        // 1. RdPkgConfig TjMax (default 100 C) with default 50 us delay.
        let tj_frame = [0x30, 0x05, 0x05, 0xa1, 0x00, 0x10, 0x00, 0x00];
        peci_start(&mut t, &tj_frame);
        assert_eq!(t.read(PECI_STA2, 1), Some(0x08)); // busy, IDLE=0, RFE=1
        assert_eq!(t.read(PECI_RD, 1), Some(0xff)); // early read returns 0xff
        t.tick(49_999);
        assert_eq!(t.take_irqs(), [0, 0]);
        t.tick(50_000);
        assert_eq!(t.take_irqs(), [GIRQ16_PECI, 0]);
        assert_eq!(t.read(PECI_STA1, 1), Some(0x01));
        assert_eq!(t.read(PECI_STA2, 1), Some(0x82));
        // Consuming the edge alone cannot clear the pending level.
        assert_eq!(t.irq_levels(), [GIRQ16_PECI, 0]);
        // Match ISR: disable INTEN1 bits 1..2.
        assert!(t.write(PECI_INTEN1, 1, 0x00));
        assert_eq!(t.irq_levels(), [0, 0]);
        let (wfcs, payload, rfcs) = peci_drain_rx(&mut t);
        assert_eq!(wfcs, crc8(&tj_frame));
        assert_eq!(payload, vec![0x40, 0x00, 0x00, 100, 0x00]);
        assert_eq!(rfcs, crc8(&payload));
        assert_eq!(t.read(PECI_STA2, 1), Some(0x88));

        // 2. GetTemp at default 55 C -> (55 - 100) * 64 = -2880 = 0xF4C0.
        let temp_frame = [0x30, 0x01, 0x02, 0x01];
        peci_start(&mut t, &temp_frame);
        t.tick(100_000);
        assert_eq!(t.take_irqs(), [GIRQ16_PECI, 0]);
        assert!(t.write(PECI_INTEN1, 1, 0x00));
        let (wfcs, payload, rfcs) = peci_drain_rx(&mut t);
        assert_eq!(wfcs, crc8(&temp_frame));
        assert_eq!(payload, vec![0xc0, 0xf4]);
        assert_eq!(rfcs, crc8(&payload));

        // 3. GetDIB returns revision 0x31.
        let dib_frame = [0x30, 0x01, 0x08, 0xf7];
        peci_start(&mut t, &dib_frame);
        t.tick(150_000);
        assert_eq!(t.take_irqs(), [GIRQ16_PECI, 0]);
        assert!(t.write(PECI_INTEN1, 1, 0x00));
        let (_, dib, _) = peci_drain_rx(&mut t);
        assert_eq!(dib.len(), 8);
        assert_eq!(dib[1], 0x31);

        // 4. Timeout via set_delay(u64::MAX), verify busy/no IRQ, soft-reset recovery, then 75 C.
        t.set_delay(u64::MAX);
        peci_start(&mut t, &temp_frame);
        t.tick(5_000_000);
        assert_eq!(t.take_irqs(), [0, 0]);
        assert_eq!(t.read(PECI_STA2, 1), Some(0x08)); // still busy
        // Soft reset + FIFO reset recovers cleanly.
        assert!(t.write(PECI_INTEN1, 1, 0x00));
        assert!(t.write(PECI_CTRL, 1, 0x08));
        assert!(t.write(PECI_CTRL, 1, 0x00));
        assert!(t.write(PECI_CTRL, 1, 0x20));
        assert!(t.write(PECI_CTRL, 1, 0x00));
        assert_eq!(t.read(PECI_STA2, 1), Some(0x88));

        t.set_delay(20_000);
        t.set_temp(75);
        peci_start(&mut t, &temp_frame);
        t.tick(5_020_000);
        assert_eq!(t.take_irqs(), [GIRQ16_PECI, 0]);
        let (_, payload, _) = peci_drain_rx(&mut t);
        assert_eq!(i16::from_le_bytes([payload[0], payload[1]]), -25 * 64);

        // 5. Masked ERR IRQ delivers immediately upon unmasking.
        assert!(t.write(PECI_INTEN1, 1, 0x00));
        assert!(t.write(PECI_ERR, 1, 0xff));
        assert!(t.write(PECI_STA1, 1, 0x07));
        assert!(t.write(PECI_WR, 1, 0x31)); // bad target
        assert!(t.write(PECI_WR, 1, 0x01));
        assert!(t.write(PECI_WR, 1, 0x02));
        assert!(t.write(PECI_WR, 1, 0x01));
        assert!(t.write(PECI_CTRL, 1, 0xc0));
        t.tick(5_040_000);
        assert_eq!(t.take_irqs(), [0, 0]);
        assert_eq!(t.read(PECI_STA1, 1).unwrap() & 0x04, 0x04);
        assert!(t.write(PECI_INTEN1, 1, 0x04));
        assert_eq!(t.take_irqs(), [GIRQ16_PECI, 0]);
    }

    #[test]
    fn pwm1_holding_registers_and_duty_500ths() {
        let mut t = Thermal::default();
        assert_eq!(t.read(PWM1_ON, 2), Some(0));
        assert_eq!(t.read(PWM1_OFF, 2), Some(0xffff));
        assert_eq!(t.duty(), 0);

        // Configure Level 4 duty (130/500 -> ON=263, OFF=750) while disabled, then enable.
        assert!(t.write(PWM1_ON, 2, 263));
        assert!(t.write(PWM1_OFF, 2, 750));
        assert_eq!(t.duty(), 0);
        assert!(t.write(PWM1_CFG, 2, 1));
        assert_eq!(t.duty(), 130);

        // Stage ON=506 only -> must NOT commit.
        assert!(t.write(PWM1_ON, 2, 506));
        t.tick(200_000);
        assert_eq!(t.read(PWM1_ON, 2), Some(263));
        assert_eq!(t.duty(), 130);

        // Stage OFF=507 at t=200_000 ns (inside period 3: 150_222..200_296 ns).
        // Writing CFG=1 (same enable state, as HAL FanPwm::set_duty does) must preserve holding!
        assert!(t.write(PWM1_OFF, 2, 507));
        assert!(t.write(PWM1_CFG, 2, 1));
        t.tick(200_295);
        assert_eq!(t.read(PWM1_ON, 2), Some(263));
        assert_eq!(t.duty(), 130);
        t.tick(200_296);
        assert_eq!(t.read(PWM1_ON, 2), Some(506));
        assert_eq!(t.read(PWM1_OFF, 2), Some(507));
        assert_eq!(t.duty(), 250);

        // Full-on (OFF=0) -> 500/500, and subsequent toggling update commits immediately.
        assert!(t.write(PWM1_ON, 2, 1013));
        assert!(t.write(PWM1_OFF, 2, 0));
        t.tick(320_000);
        assert_eq!(t.duty(), 500);
        assert!(t.write(PWM1_ON, 2, 283));
        assert!(t.write(PWM1_OFF, 2, 730));
        assert_eq!(t.duty(), 140);

        assert!(t.write(PWM1_CFG, 2, 5)); // invert the physical PWM output
        assert_eq!(t.duty(), 360);
        t.set_mux(false, true, true);
        assert_eq!(t.duty(), 0);
        t.set_mux(true, true, true);
        assert_eq!(t.duty(), 360);
        // Disable -> 0/500.
        assert!(t.write(PWM1_CFG, 2, 0));
        assert_eq!(t.duty(), 0);
    }

    #[test]
    fn fan_plant_spinup_sustain_stall_overflow_and_recovery() {
        let mut t = Thermal::default();
        assert_eq!(t.rpm(), 0);

        // Enable TACH0 Mode 1, 3 edges, filter on, CR + OOL interrupts enabled, HIGH_LIMIT=0x8000.
        assert!(t.write(TACH0_HI, 4, 0x8000));
        assert!(t.write(TACH0_CTRL, 4, 0x4d03));

        // Below start threshold (8% = 40/500 -> ON=81, OFF=932): rotor stays stopped.
        assert!(t.write(PWM1_ON, 2, 81));
        assert!(t.write(PWM1_OFF, 2, 932));
        assert!(t.write(PWM1_CFG, 2, 1));
        t.tick(100_000_000); // 100 ms
        assert_eq!(t.rpm(), 0);
        assert_eq!(t.take_irqs(), [0, 0]);

        // Drive Level 4 (130/500 -> ON=263, OFF=750, target ~3120 RPM) and collect captures.
        assert!(t.write(PWM1_CFG, 2, 0));
        assert!(t.write(PWM1_ON, 2, 263));
        assert!(t.write(PWM1_OFF, 2, 750));
        assert!(t.write(PWM1_CFG, 2, 1));

        let mut captures = Vec::new();
        for ms in 101..=450 {
            t.tick(ms * 1_000_000);
            if (t.take_irqs()[1] & GIRQ17_TACH0) != 0 {
                let stat = t.read(TACH0_STAT, 4).unwrap();
                let ctrl = t.read(TACH0_CTRL, 4).unwrap();
                assert!(t.write(TACH0_STAT, 4, stat & 0x09));
                if (stat & 0x08) != 0 {
                    captures.push((ctrl >> 16) as u16);
                }
            }
        }
        assert!(captures.len() >= 15, "captures={captures:?}");
        // Finite inertia: first capture slower (larger tick count) than settled steady speed.
        assert!(captures[0] > captures[captures.len() - 1]);
        let steady_rpm = ticks_to_rpm(*captures.last().unwrap());
        assert!(
            (3050..=3200).contains(&steady_rpm),
            "steady_rpm={steady_rpm}"
        );
        assert!((3100..=3150).contains(&t.rpm()), "rpm={}", t.rpm());

        // Drop duty to 6% (30/500 -> ON=60, OFF=953): below start (10%) but above sustain (4%).
        assert!(t.write(PWM1_ON, 2, 60));
        assert!(t.write(PWM1_OFF, 2, 953));
        t.tick(700_000_000);
        assert!(t.rpm() >= 600 && t.rpm() <= 850, "sustain rpm={}", t.rpm());
        let _ = t.take_irqs();
        assert!(t.write(TACH0_STAT, 4, 0x0d));

        // RMW TACH0_CONTROL with upper 16-bit counter intact must succeed and preserve counter.
        let raw_ctrl = t.read(TACH0_CTRL, 4).unwrap();
        assert!(t.write(TACH0_CTRL, 4, raw_ctrl));
        assert_eq!(t.read(TACH0_CTRL, 4).unwrap() >> 16, raw_ctrl >> 16);

        // Stall fan -> RPM drops to 0, TACH0 overflows to 0xFFFF with CR + OOL!
        assert!(t.write(PWM1_ON, 2, 1013));
        assert!(t.write(PWM1_OFF, 2, 0));
        t.set_stalled(true);
        let mut saw_overflow = false;
        for step in 1..=90 {
            t.tick(700_000_000 + step * 10_000_000);
            if (t.take_irqs()[1] & GIRQ17_TACH0) != 0 {
                let stat = t.read(TACH0_STAT, 4).unwrap();
                let count = (t.read(TACH0_CTRL, 4).unwrap() >> 16) as u16;
                assert!(t.write(TACH0_STAT, 4, stat & 0x0d));
                if count == 0xffff && (stat & 0x09) == 0x09 {
                    saw_overflow = true;
                    break;
                }
            }
        }
        assert_eq!(t.rpm(), 0);
        assert!(saw_overflow, "expected 0xFFFF overflow + OOL during stall");

        // Release stall while PWM1 is Full On -> recovers rotation and produces normal captures.
        t.set_stalled(false);
        let mut recovered = Vec::new();
        let base_ns = t.now_ns;
        for step in 1..=30 {
            t.tick(base_ns + step * 10_000_000);
            if (t.take_irqs()[1] & GIRQ17_TACH0) != 0 {
                let stat = t.read(TACH0_STAT, 4).unwrap();
                let count = (t.read(TACH0_CTRL, 4).unwrap() >> 16) as u16;
                assert!(t.write(TACH0_STAT, 4, stat & 0x0d));
                if count != 0xffff {
                    recovered.push(count);
                }
            }
        }
        assert!(recovered.len() >= 5, "recovered={recovered:?}");
        assert!(t.rpm() > 5000, "rpm={}", t.rpm());
    }

    #[test]
    fn tach0_masked_pending_unmask_and_disable_persistence() {
        let mut t = Thermal::default();
        // Start fan at 50% duty with TACH0 interrupts MASKED (0x0c02).
        assert!(t.write(PWM1_ON, 2, 506));
        assert!(t.write(PWM1_OFF, 2, 507));
        assert!(t.write(PWM1_CFG, 2, 1));
        assert!(t.write(TACH0_CTRL, 4, 0x0c02));

        t.tick(200_000_000);
        assert_eq!(t.take_irqs(), [0, 0]);
        let stat = t.read(TACH0_STAT, 4).unwrap();
        assert_eq!(stat & 0x0c, 0x0c); // Count Ready + Toggle set while masked
        let latched = t.read(TACH0_CTRL, 4).unwrap() >> 16;
        assert!(latched > 0 && latched < 0xffff);

        // Disable TACH0: stale flags and latched count persist.
        assert!(t.write(TACH0_CTRL, 4, 0x0c00));
        assert_eq!(t.read(TACH0_STAT, 4).unwrap() & 0x0c, 0x0c);
        assert_eq!(t.read(TACH0_CTRL, 4).unwrap() >> 16, latched);

        // Unmask CR_INT_EN while disabled: immediate GIRQ17:0 edge!
        assert!(t.write(TACH0_CTRL, 4, 0x4c00));
        assert_eq!(t.take_irqs(), [0, GIRQ17_TACH0]);
    }

    #[test]
    fn adc0_oneshot_and_repeat_conversions() {
        let mut t = Thermal::default();

        // One-shot channel 0 (matches MEC1632 + T480 M_TEMP sequence).
        assert!(t.write(ADC_ONESHOT, 4, 0x0001));
        assert!(t.write(ADC_CTRL, 4, 0x0003)); // ACTIVATE | START_ONCE
        assert_eq!(t.read(ADC_CTRL, 4), Some(0x0001)); // START_ONCE auto-cleared, pending
        t.tick(9_999);
        assert_eq!(t.read(ADC_CTRL, 4), Some(0x0001));
        assert_eq!(t.take_irqs(), [0, 0]);

        t.tick(10_000);
        assert_eq!(t.take_irqs(), [GIRQ16_ADC_ONE, 0]);
        assert_eq!(t.read(ADC_CTRL, 4), Some(0x0081)); // ONESTAT | ACTIVATE
        assert_eq!(t.read(ADC_STAT, 4), Some(0x0001));
        assert_eq!(t.read(ADC_CH0, 4), Some(0x0155));
        assert_eq!(t.read(ADC_CH0, 2), Some(0x0155));

        // W1C channel status and control status.
        assert!(t.write(ADC_STAT, 4, 0x0001));
        assert_eq!(t.read(ADC_STAT, 4), Some(0x0000));
        assert_eq!(t.read(ADC_CTRL, 4), Some(0x0081));
        assert!(t.write(ADC_CTRL, 4, 0x00c0)); // clear ONESTAT/RPTSTAT, deactivate
        assert_eq!(t.read(ADC_CTRL, 4), Some(0x0000));

        // Repeat conversion on channels 0 and 4 with 40 us start delay + 80 us repeat delay.
        assert!(t.write(ADC_DELAY, 4, (2 << 16) | 1));
        assert!(t.write(ADC_REPEAT, 4, (1 << 0) | (1 << 4)));
        assert!(t.write(ADC_CTRL, 4, 0x0005)); // ACTIVATE | START_REPEAT
        // Start delay 40 us (to 50 us) + 2 channels * 10 us = completes at 70 us.
        t.tick(69_999);
        assert_eq!(t.take_irqs(), [0, 0]);
        t.tick(70_000);
        assert_eq!(t.take_irqs(), [GIRQ16_ADC_RPT, 0]);
        assert_eq!(t.read(ADC_STAT, 4), Some((1 << 0) | (1 << 4)));
        assert_eq!(t.read(ADC_CH0 + 4 * 4, 4), Some(0x0155));
    }

    #[test]
    fn fine_grained_ticks_match_coarse_spinup_and_mode0_counts_pulses() {
        // Verify 10 ns tick cadence does not suffer integer truncation in fan acceleration.
        let mut fine = Thermal::default();
        let mut coarse = Thermal::default();
        for t in [&mut fine, &mut coarse] {
            assert!(t.write(PWM1_ON, 2, 506));
            assert!(t.write(PWM1_OFF, 2, 507));
            assert!(t.write(PWM1_CFG, 2, 1));
            // Mode 0 (rising-edge pulse counter), enable, no filter.
            assert!(t.write(TACH0_CTRL, 4, 0x0002));
        }
        // Advance 20 ms: fine uses 10 ns steps for the first 1 ms, then 1 ms steps.
        for i in 1..=100_000u64 {
            fine.tick(i * 10);
        }
        coarse.tick(1_000_000);
        assert_eq!(fine.rpm(), coarse.rpm());
        assert!(
            fine.rpm() >= 19 && fine.rpm() <= 21,
            "1ms rpm={}",
            fine.rpm()
        );

        fine.tick(100_000_000);
        coarse.tick(100_000_000);
        assert_eq!(fine.rpm(), coarse.rpm());
        let pulses = (coarse.read(TACH0_CTRL, 4).unwrap() >> 16) as u16;
        assert!(pulses >= 3, "mode0 rising pulses={pulses}");
        // Mode 0 keeps COUNT_READY cleared.
        assert_eq!(coarse.read(TACH0_STAT, 4).unwrap() & 0x08, 0);
    }

    #[test]
    fn peci_ping_and_illegal_pkg_cfg_and_tach0_low_limit() {
        let mut t = Thermal::default();
        peci_init(&mut t);

        // Ping (wl=0, rl=0) completes with DONE and empty RX FIFO.
        peci_start(&mut t, &[0x30, 0x00, 0x00]);
        t.tick(50_000);
        assert_eq!(t.take_irqs(), [GIRQ16_PECI, 0]);
        assert_eq!(t.read(PECI_STA1, 1), Some(0x01));
        assert_eq!(t.read(PECI_STA2, 1), Some(0x88)); // IDLE | RFE
        assert!(t.write(PECI_INTEN1, 1, 0x00));

        // Unknown RdPkgConfig index returns completion code 0x90 (Illegal Request).
        let bad_idx = [0x30, 0x05, 0x05, 0xa1, 0x00, 0x7f, 0x00, 0x00];
        peci_start(&mut t, &bad_idx);
        t.tick(100_000);
        assert_eq!(t.take_irqs(), [GIRQ16_PECI, 0]);
        let (wfcs, payload, rfcs) = peci_drain_rx(&mut t);
        assert_eq!(wfcs, crc8(&bad_idx));
        assert_eq!(payload, vec![0x90, 0x00, 0x00, 0x00, 0x00]);
        assert_eq!(rfcs, crc8(&payload));

        // TACH0 LOW_LIMIT violation sets OOL when fast fan count drops below low_limit.
        assert!(t.write(TACH0_LO, 4, 2000));
        assert!(t.write(TACH0_CTRL, 4, 0x4d03));
        assert!(t.write(PWM1_ON, 2, 1013));
        assert!(t.write(PWM1_OFF, 2, 0));
        assert!(t.write(PWM1_CFG, 2, 1));
        t.tick(100_000_000);
        assert_eq!(t.take_irqs()[1], GIRQ17_TACH0);
        assert_eq!(t.read(TACH0_STAT, 4).unwrap() & 0x09, 0x09); // CR | OOL
    }
}
