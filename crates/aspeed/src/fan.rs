//! ASPEED PWM and fan tachometer controllers (AST2500 and AST2600), with the fans.

use femu_bus::{Clock, Device, Width};

pub const FANS: usize = 8;

const CTRL: usize = 0x00;
const CLK_CTRL: usize = 0x04;
const DUTY: usize = 0x08;
const TACH_SOURCE: usize = 0x20;
const TRIGGER: usize = 0x28;
const RESULT: usize = 0x2c;
const CTRL_EXT: usize = 0x40;
const CLK_CTRL_EXT: usize = 0x44;
const DUTY_EXT: usize = 0x48;
const TACH_SOURCE_EXT: usize = 0x60;
const REGISTERS: usize = 0x80;

/// A measurement is in the result register.
const RESULT_DONE: u32 = 1 << 31;
const RESULT_MASK: u32 = 0xf_ffff;
/// The counter runs from the 24 MHz crystal.
const TACH_HZ: u64 = 24_000_000;
/// A fan gives two pulses per turn.
const PULSES: u64 = 2;

/// A fan that follows its duty cycle the way a real one does.
#[derive(Debug, Clone, Copy)]
pub struct Fan {
    /// Speed at full duty.
    pub max_rpm: u32,
    /// The rotor is blocked.
    pub stuck: bool,
    rpm: f64,
}

impl Fan {
    pub fn new(max_rpm: u32) -> Self {
        Self {
            max_rpm,
            stuck: false,
            rpm: 0.0,
        }
    }

    pub fn rpm(&self) -> u32 {
        self.rpm as u32
    }

    /// Moves the speed toward what `duty` percent asks for.
    pub fn turn(&mut self, duty: u32, elapsed_ns: u64) {
        const SPIN_UP_NS: f64 = 1.5e9;
        let target = if self.stuck {
            0.0
        } else {
            f64::from(self.max_rpm * duty / 100)
        };
        let step = 1.0 - (-(elapsed_ns as f64) / SPIN_UP_NS).exp();
        self.rpm += (target - self.rpm) * step;
    }
}

/// The three sets of PWM clock and tachometer settings.
enum Kind {
    M,
    N,
    O,
}

pub struct FanController {
    pub(crate) regs: [u32; REGISTERS / 4],
    /// SCU88[7:0], the pins that are PWM outputs. The machine keeps it up to
    /// date.
    pub(crate) pins: u8,
    /// The fan on each PWM output. Its tachometer is on the input of the same
    /// number.
    fans: [Option<Fan>; FANS],
    /// The outputs that hold their pin low, as of the last tick.
    low: u8,
    /// Those that began to since somebody asked.
    stopped: u8,
    clock: Clock,
    updated_ns: u64,
}

impl FanController {
    pub fn new(clock: Clock) -> Self {
        Self {
            regs: [0; REGISTERS / 4],
            pins: 0,
            low: 0,
            stopped: 0,
            fans: [None; FANS],
            updated_ns: clock.now(),
            clock,
        }
    }

    pub fn attach(&mut self, output: usize, fan: Fan) {
        self.fans[output] = Some(fan);
    }

    pub fn fan(&mut self, output: usize) -> Option<&mut Fan> {
        self.fans.get_mut(output)?.as_mut()
    }

    /// The control register of an output, and its number in it.
    fn control(&self, output: usize) -> (u32, usize) {
        let register = if output < 4 { CTRL } else { CTRL_EXT };
        (self.regs[register / 4], output % 4)
    }

    /// The set of clock and tachometer settings an output uses.
    fn kind(&self, output: usize) -> Kind {
        let (control, output) = self.control(output);
        match (control >> (4 + output) & 1, control >> (12 + output) & 1) {
            (0, 0) => Kind::M,
            (0, _) => Kind::N,
            _ => Kind::O,
        }
    }

    /// The duty cycle of an output in percent. A pin that is not a PWM output
    /// floats high, which a fan takes as full speed. One that is, but whose
    /// output is off, is held low: the fan stops.
    pub fn duty(&self, output: usize) -> u32 {
        if self.pins >> output & 1 == 0 {
            return 100;
        }
        let (control, bit) = self.control(output);
        if control & 1 << (8 + bit) == 0 {
            return 0;
        }
        let duty = if output < 4 { DUTY } else { DUTY_EXT };
        let edges = self.regs[duty / 4 + bit / 2] >> (output % 2 * 16);
        let (rise, fall) = (edges & 0xff, edges >> 8 & 0xff);
        let period = match self.kind(output) {
            Kind::M => self.regs[CLK_CTRL / 4] >> 8,
            Kind::N => self.regs[CLK_CTRL / 4] >> 24,
            Kind::O => self.regs[CLK_CTRL_EXT / 4] >> 8,
        };
        // Equal edges never switch the output off.
        match fall.wrapping_sub(rise) & 0xff {
            0 => 100,
            on => (on * 100).div_ceil((period & 0xff) + 1).min(100),
        }
    }

    /// The outputs with a fan whose pin went low since the last call, a bit for
    /// each. It may have been too short for the speed to tell.
    pub fn take_stopped(&mut self) -> u8 {
        std::mem::take(&mut self.stopped)
    }

    pub fn tick(&mut self) {
        let low = (0..FANS)
            .filter(|&output| self.fans[output].is_some() && self.duty(output) == 0)
            .fold(0, |low, output| low | 1 << output);
        self.stopped |= low & !self.low;
        self.low = low;
        let now = self.clock.now();
        let elapsed = now - self.updated_ns;
        // The speed changes over seconds.
        if elapsed < 10_000_000 {
            return;
        }
        self.updated_ns = now;
        for output in 0..FANS {
            let duty = self.duty(output);
            if let Some(fan) = &mut self.fans[output] {
                fan.turn(duty, elapsed);
            }
        }
    }

    /// The length of a tachometer pulse in counter ticks, all ones when the
    /// rotor stands still.
    fn measure(&self) -> u32 {
        // The lower half has a bit for each tachometer.
        let trigger = self.regs[TRIGGER / 4] as u16;
        if trigger == 0 {
            return 0;
        }
        let input = trigger.trailing_zeros() as usize;
        let fan = self.fans.get(input).copied().flatten();
        let rpm = fan.map_or(0, |fan| u64::from(fan.rpm()));
        // The input is measured with the settings of the output it belongs to.
        let source = self.regs[TACH_SOURCE / 4] >> (2 * input) & 3
            | (self.regs[TACH_SOURCE_EXT / 4] >> (2 * input) & 1) << 2;
        let settings = self.regs[match self.kind(source as usize) {
            Kind::M => 0x10,
            Kind::N => 0x18,
            Kind::O => 0x50,
        } / 4];
        // What is counted, and the divider of the counter.
        let both_edges = u64::from(settings >> 5 & 1);
        let divider = (4 << both_edges) << ((settings >> 1 & 7) * 2);
        let count = (TACH_HZ * 60)
            .checked_div(rpm * PULSES * divider)
            .map_or(RESULT_MASK, |count| (count as u32).min(RESULT_MASK));
        RESULT_DONE | count
    }
}

impl Device for FanController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let at = offset as usize & !3;
        let word = match at {
            RESULT => self.measure(),
            _ => self.regs.get(at / 4).copied().unwrap_or(0),
        };
        u64::from(word) >> ((offset & 3) * 8) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let Some(reg) = self.regs.get_mut(offset as usize / 4) else {
            return;
        };
        let shift = (offset & 3) * 8;
        let mask = (width.mask() << shift) as u32;
        *reg = *reg & !mask | (value << shift) as u32 & mask;
    }

    fn reset(&mut self) {
        self.regs = [0; REGISTERS / 4];
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset as usize & !3 {
            CTRL => "ctrl".into(),
            0x08 | 0x0c | 0x48 | 0x4c => "duty".into(),
            TRIGGER => "trigger".into(),
            RESULT => "result".into(),
            _ => return None,
        })
    }
}

/// AST2600 16-channel PWM and fan tachometer controller (`0x1e61_0000`).
///
/// Each channel occupies 0x10 bytes:
/// - `+0x00`: `PWM_CTRL` (`BIT(16)` clk_en, `BIT(14)` inverse, `BIT(12)` pin_en)
/// - `+0x04`: `PWM_DUTY_CYCLE` (`[31:24]` period, `[15:8]` falling, `[7:0]` rising)
/// - `+0x08`: `TACH_CTRL` (`BIT(28)` enable, `[23:20]` clk_div_t -> divisor = 4^n)
/// - `+0x0c`: `TACH_STS` (`BIT(20)` full_measurement, `[19:0]` counter value)
pub const AST2600_FANS: usize = 16;
const AST2600_PWM_CLK_EN: u32 = 1 << 16;
const AST2600_PWM_INVERSE: u32 = 1 << 14;
const AST2600_PWM_PIN_EN: u32 = 1 << 12;
const AST2600_TACH_EN: u32 = 1 << 28;
const AST2600_TACH_FULL: u32 = 1 << 20;
const AST2600_TACH_VALUE_MASK: u32 = 0xf_ffff;
/// AST2600 PWM/tach input clock (AHB = 200 MHz).
const AST2600_TACH_HZ: u64 = 200_000_000;

pub struct Ast2600FanController {
    pub(crate) regs: [u32; AST2600_FANS * 4],
    fans: [Option<Fan>; AST2600_FANS],
    /// Which PWM/fan index each tachometer input reads (default: 1:1).
    tach_fan: [usize; AST2600_FANS],
    clock: Clock,
    updated_ns: u64,
}

impl Ast2600FanController {
    pub fn new(clock: Clock) -> Self {
        Self {
            regs: [0; AST2600_FANS * 4],
            fans: [None; AST2600_FANS],
            tach_fan: std::array::from_fn(|i| i),
            updated_ns: clock.now(),
            clock,
        }
    }

    /// Routes tachometer input `tach` to read the fan attached to PWM `pwm`.
    pub fn set_tach_fan(&mut self, tach: usize, pwm: usize) {
        if tach < AST2600_FANS && pwm < AST2600_FANS {
            self.tach_fan[tach] = pwm;
        }
    }

    pub fn attach(&mut self, channel: usize, fan: Fan) {
        if let Some(slot) = self.fans.get_mut(channel) {
            *slot = Some(fan);
        }
    }

    pub fn fan(&mut self, channel: usize) -> Option<&mut Fan> {
        self.fans.get_mut(channel)?.as_mut()
    }

    /// Duty cycle of `channel` in percent (0..=100).
    /// An unenabled pin floats high (100% speed for standard 4-wire fans).
    pub fn duty(&self, channel: usize) -> u32 {
        if channel >= AST2600_FANS {
            return 0;
        }
        let ctrl = self.regs[channel * 4];
        if ctrl & AST2600_PWM_PIN_EN == 0 {
            return 100;
        }
        let raw = if ctrl & AST2600_PWM_CLK_EN == 0 {
            0
        } else {
            let duty_reg = self.regs[channel * 4 + 1];
            let period = (duty_reg >> 24) & 0xff;
            let falling = (duty_reg >> 8) & 0xff;
            let rising = duty_reg & 0xff;
            match falling.wrapping_sub(rising) & 0xff {
                0 => 100,
                on => (on * 100).div_ceil(period + 1).min(100),
            }
        };
        if ctrl & AST2600_PWM_INVERSE != 0 {
            100 - raw
        } else {
            raw
        }
    }

    pub fn tick(&mut self) {
        let now = self.clock.now();
        let elapsed = now - self.updated_ns;
        if elapsed < 10_000_000 {
            return;
        }
        self.updated_ns = now;
        for ch in 0..AST2600_FANS {
            let duty = self.duty(ch);
            if let Some(fan) = &mut self.fans[ch] {
                fan.turn(duty, elapsed);
            }
        }
    }

    fn tach_sts(&self, channel: usize) -> u32 {
        let tach_ctrl = self.regs[channel * 4 + 2];
        if tach_ctrl & AST2600_TACH_EN == 0 {
            return 0;
        }
        let fan_idx = self.tach_fan[channel];
        let rpm = self.fans[fan_idx].map_or(0, |f| u64::from(f.rpm()));
        if rpm == 0 {
            return 0;
        }
        let div_n = ((tach_ctrl >> 20) & 0xf).min(11);
        let divisor = 1u64 << (div_n * 2);
        let count = (AST2600_TACH_HZ * 60)
            .checked_div(rpm * PULSES * divisor)
            .map_or(AST2600_TACH_VALUE_MASK, |c| {
                (c as u32).min(AST2600_TACH_VALUE_MASK)
            });
        AST2600_TACH_FULL | count
    }
}

impl Device for Ast2600FanController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let at = (offset & !3) as usize;
        let idx = at / 4;
        let word = if idx < self.regs.len() {
            if idx % 4 == 3 {
                self.tach_sts(idx / 4)
            } else {
                self.regs[idx]
            }
        } else {
            0
        };
        u64::from(word) >> ((offset & 3) * 8) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let idx = (offset as usize) / 4;
        let Some(reg) = self.regs.get_mut(idx) else {
            return;
        };
        let shift = (offset & 3) * 8;
        let mask = (width.mask() << shift) as u32;
        *reg = (*reg & !mask) | ((value << shift) as u32 & mask);
    }

    fn reset(&mut self) {
        self.regs = [0; AST2600_FANS * 4];
    }

    fn name(&self, offset: u64) -> Option<String> {
        let at = (offset & !3) as usize;
        let ch = at / 0x10;
        if ch >= AST2600_FANS {
            return None;
        }
        let reg = match at % 0x10 {
            0x00 => "pwm_ctrl",
            0x04 => "pwm_duty",
            0x08 => "tach_ctrl",
            0x0c => "tach_sts",
            _ => return None,
        };
        Some(format!("{reg}[{ch}]"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// AMI's `pwmtach_hw.ko`: duty in 1/255 as the falling edge, speed as
    /// 24 MHz * 60 / (8 * result).
    #[test]
    fn a_fan_follows_the_duty_the_bmc_sets() {
        let clock = Clock::new();
        let mut fans = FanController::new(clock.clone());
        fans.attach(2, Fan::new(10_000));
        assert_eq!(fans.duty(2), 100, "the pin floats");
        fans.pins = 1 << 2;
        assert_eq!(fans.duty(2), 0, "the output is off");
        fans.write(CTRL as u64, Width::B4, 0xffff_0f01);
        fans.write(CLK_CTRL as u64, Width::B4, 0xff00);
        fans.write(0x0c, Width::B4, 128 << 8);
        assert_eq!(fans.duty(2), 50);

        let rpm = |fans: &mut FanController| {
            fans.write(TRIGGER as u64, Width::B4, 0);
            fans.write(TRIGGER as u64, Width::B4, 1 << 2);
            let result = fans.read(RESULT as u64, Width::B4) as u32;
            assert_ne!(result & RESULT_DONE, 0);
            1_440_000_000 / (result & RESULT_MASK) / 8
        };
        clock.advance(20_000_000_000);
        fans.tick();
        assert!(rpm(&mut fans).abs_diff(5_000) < 50);

        // The same with the output and its tachometer on the type N settings,
        // whose counter runs at a quarter of the speed.
        fans.write(CTRL as u64, Width::B4, 0xffff_4f01);
        fans.write(CLK_CTRL as u64, Width::B4, 0xff00_0000);
        fans.write(0x18, Width::B4, 1 << 1);
        fans.write(TACH_SOURCE as u64, Width::B4, 2 << 4);
        assert_eq!(fans.duty(2), 50);
        assert!(rpm(&mut fans).abs_diff(4 * 5_000) < 200);

        fans.write(TRIGGER as u64, Width::B4, 1 << 16);
        assert_eq!(fans.read(RESULT as u64, Width::B4), 0, "no such input");

        fans.fan(2).unwrap().stuck = true;
        clock.advance(20_000_000_000);
        fans.tick();
        assert!(rpm(&mut fans) < 200);
    }

    #[test]
    fn ast2600_fan_follows_duty_and_reports_tach_rpm() {
        let clock = Clock::new();
        let mut fans = Ast2600FanController::new(clock.clone());
        fans.attach(3, Fan::new(10_000));
        // Channel 3: offset 0x30 (PWM_CTRL), 0x34 (PWM_DUTY), 0x38 (TACH_CTRL), 0x3c (TACH_STS)
        fans.write(
            0x30,
            Width::B4,
            u64::from(AST2600_PWM_PIN_EN | AST2600_PWM_CLK_EN),
        );
        // period = 255, falling = 128, rising = 0 -> 50% duty
        fans.write(0x34, Width::B4, (0xff << 24) | (128 << 8));
        assert_eq!(fans.duty(3), 50);

        // Enable tach with divisor = 1024 (div_n = 5 -> 4^5 = 1024)
        fans.write(0x38, Width::B4, u64::from(AST2600_TACH_EN | (5 << 20)));
        clock.advance(20_000_000_000);
        fans.tick();

        let sts = fans.read(0x3c, Width::B4) as u32;
        assert_ne!(sts & AST2600_TACH_FULL, 0);
        let count = sts & AST2600_TACH_VALUE_MASK;
        let rpm = (AST2600_TACH_HZ * 60) / (u64::from(count) * 1024 * 2);
        assert!(rpm.abs_diff(5_000) < 50, "expected ~5000 RPM, got {rpm}");
    }
}
