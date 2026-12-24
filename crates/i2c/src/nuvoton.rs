//! Nuvoton hardware monitors: the NCT7363Y fan controller and the
//! NCT7201/NCT7202 voltage monitors. The registers are the ones Linux uses in
//! `drivers/hwmon/nct7363.c` and `drivers/iio/adc/nct7201.c`.

use std::cell::RefCell;
use std::rc::Rc;

use crate::server::{Reading, Registers};

/// PWM outputs and tachometer inputs of an NCT7363Y.
const CHANNELS: usize = 16;
/// Tachometer count of channel 0, high byte. The low five bits follow.
const FANIN: u8 = 0x48;
/// Duty cycle of output 0 out of 255. Every second register is a divider.
const DUTY: u8 = 0x90;
/// The count of a fan that stands still.
const COUNT_MAX: u32 = 0x1fff;
/// The count of a fan is this over its RPM.
const COUNT_RPM: u32 = 1_350_000;

/// A fan on one output, with its tachometer on one input.
#[derive(Debug, Clone, Copy)]
pub struct WiredFan {
    pub output: usize,
    pub input: usize,
    pub max_rpm: u32,
    /// The rotor is blocked.
    pub stuck: bool,
    rpm: f64,
}

impl WiredFan {
    pub fn new(output: usize, input: usize, max_rpm: u32) -> Self {
        assert!(output < CHANNELS && input < CHANNELS);
        Self {
            output,
            input,
            max_rpm,
            stuck: false,
            rpm: 0.0,
        }
    }

    pub fn rpm(&self) -> u32 {
        self.rpm as u32
    }
}

/// The registers of an NCT7363Y and the fans on it.
pub struct FanChip {
    regs: [u8; 256],
    pub fans: Vec<WiredFan>,
}

impl FanChip {
    /// The outputs start at full speed, which is what the fans do when nothing
    /// drives them.
    pub fn new(fans: Vec<WiredFan>) -> Self {
        let mut regs = [0; 256];
        for output in 0..CHANNELS {
            regs[usize::from(DUTY) + 2 * output] = 0xff;
        }
        Self { regs, fans }
    }

    /// Duty cycle of `output` in percent.
    pub fn duty(&self, output: usize) -> u32 {
        u32::from(self.regs[usize::from(DUTY) + 2 * output]) * 100 / 255
    }

    /// Moves every fan toward the speed its duty cycle asks for. Without
    /// `powered` they run down.
    pub fn turn(&mut self, elapsed: f64, powered: bool) {
        const SPIN_UP_SECONDS: f64 = 1.5;
        let step = 1.0 - (-elapsed / SPIN_UP_SECONDS).exp();
        for i in 0..self.fans.len() {
            let duty = self.duty(self.fans[i].output);
            let fan = &mut self.fans[i];
            let target = if powered && !fan.stuck {
                f64::from(fan.max_rpm * duty / 100)
            } else {
                0.0
            };
            fan.rpm += (target - fan.rpm) * step;
        }
    }

    fn count(&self, input: usize) -> u32 {
        self.fans
            .iter()
            .find(|fan| fan.input == input)
            .and_then(|fan| COUNT_RPM.checked_div(fan.rpm()))
            .map_or(COUNT_MAX, |count| count.min(COUNT_MAX))
    }
}

/// The bus side of a [`FanChip`] the board shares.
pub struct Nct7363(pub Rc<RefCell<FanChip>>);

impl Registers for Nct7363 {
    fn read(&self, command: u8, index: usize) -> u8 {
        let chip = self.0.borrow();
        let register = command.wrapping_add(index as u8);
        match register.checked_sub(FANIN) {
            Some(offset) if usize::from(offset) < 2 * CHANNELS => {
                let count = chip.count(usize::from(offset / 2));
                if offset % 2 == 0 {
                    (count >> 5) as u8
                } else {
                    (count & 0x1f) as u8
                }
            }
            _ => chip.regs[usize::from(register)],
        }
    }

    fn write(&mut self, command: u8, index: usize, byte: u8) {
        let register = command.wrapping_add(index as u8);
        self.0.borrow_mut().regs[usize::from(register)] = byte;
    }

    fn registers(&self) -> Vec<u8> {
        self.0.borrow().regs.to_vec()
    }

    fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        for (register, saved) in self.0.borrow_mut().regs.iter_mut().zip(registers) {
            *register = saved;
        }
    }
}

/// `BUSY_STATUS`: power-up is complete.
const POWERED_UP: u8 = 1 << 1;

/// An NCT7201 (8 inputs) or NCT7202 (12 inputs). Each input is in steps of
/// 0.4995 mV in bits 15:3 of its register.
pub struct Nct720x {
    /// Millivolts at the pins.
    inputs: Vec<Reading>,
    regs: [u8; 32],
}

impl Nct720x {
    pub fn new(inputs: Vec<Reading>) -> Self {
        assert!(inputs.len() <= 12);
        let mut regs = [0; 32];
        regs[0x1e] = POWERED_UP;
        Self { inputs, regs }
    }
}

impl Registers for Nct720x {
    fn read(&self, command: u8, index: usize) -> u8 {
        if let Some(input) = self.inputs.get(usize::from(command)) {
            let steps = (input.get().max(0) as u32 * 10_000 / 4_995).min(0x1fff) as u16;
            return (steps << 3).to_be_bytes()[index & 1];
        }
        let register = usize::from(command) + index;
        self.regs.get(register).copied().unwrap_or(0)
    }

    fn write(&mut self, command: u8, index: usize, byte: u8) {
        // The inputs and the status are read-only.
        if let register @ 0x10..=0x1d = usize::from(command) + index {
            self.regs[register] = byte;
        }
    }

    fn registers(&self) -> Vec<u8> {
        self.regs.to_vec()
    }

    fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        for (register, saved) in self.regs.iter_mut().zip(registers) {
            *register = saved;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::reading;

    /// `fan_from_reg` of the Linux driver.
    fn linux_rpm(part: &Nct7363, input: u8) -> u32 {
        let high = u32::from(part.read(FANIN + 2 * input, 0));
        let low = u32::from(part.read(FANIN + 2 * input, 1));
        match high << 5 | low & 0x1f {
            0 | COUNT_MAX => 0,
            count => COUNT_RPM / count,
        }
    }

    #[test]
    fn a_fan_follows_its_duty_cycle() {
        let chip = Rc::new(RefCell::new(FanChip::new(vec![WiredFan::new(
            4, 14, 8_000,
        )])));
        let mut part = Nct7363(chip.clone());
        assert_eq!(linux_rpm(&part, 14), 0);
        chip.borrow_mut().turn(60.0, true);
        assert!((7_900..8_100).contains(&linux_rpm(&part, 14)));
        part.write(DUTY + 2 * 4, 0, 128);
        chip.borrow_mut().turn(60.0, true);
        assert!((3_900..4_100).contains(&linux_rpm(&part, 14)));
        chip.borrow_mut().fans[0].stuck = true;
        chip.borrow_mut().turn(60.0, true);
        assert_eq!(linux_rpm(&part, 14), 0);
    }

    #[test]
    fn linux_reads_the_voltage_back() {
        let part = Nct720x::new(vec![reading(1_100)]);
        let word = u16::from_be_bytes([part.read(0, 0), part.read(0, 1)]);
        assert_eq!((f64::from(word >> 3) * 0.4995).round(), 1_100.0);
        assert_eq!(part.read(0x1e, 0) & POWERED_UP, POWERED_UP);
    }
}
