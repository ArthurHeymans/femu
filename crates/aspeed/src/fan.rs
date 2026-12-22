//! AST2500 PWM and fan tachometer controller (`0x1e78_6000`), with the fans.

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
    fn turn(&mut self, duty: u32, elapsed_ns: u64) {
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
    /// The fan on each PWM output. Its tachometer is on the input of the same
    /// number.
    fans: [Option<Fan>; FANS],
    clock: Clock,
    updated_ns: u64,
}

impl FanController {
    pub fn new(clock: Clock) -> Self {
        Self {
            regs: [0; REGISTERS / 4],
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

    /// The duty cycle of an output in percent. An output that is not driven
    /// floats high, which a fan takes as full speed.
    pub fn duty(&self, output: usize) -> u32 {
        let (control, bit) = self.control(output);
        if control & 1 << (8 + bit) == 0 {
            return 100;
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

    pub fn tick(&mut self) {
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
}
