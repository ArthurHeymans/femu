//! ASPEED AST2500 GPIO Controller (`0x1e78_0000`, 0x200 bytes).

use femu_bus::{Device, Width};

/// Registers of the data and direction words of each group of 32 pins, and
/// of the word that reads back what the latch drives.
const BANKS: [(usize, usize); 8] = [
    (0x000, 0x0c0),
    (0x020, 0x0c4),
    (0x070, 0x0c8),
    (0x078, 0x0cc),
    (0x080, 0x0d0),
    (0x088, 0x0d4),
    (0x1e0, 0x0d8),
    (0x1e8, 0x0dc),
];

pub struct Gpio {
    pub(crate) regs: [u32; 0x80],
    /// Levels the board drives. A reset of the SoC leaves them alone.
    inputs: [u32; BANKS.len()],
}

impl Default for Gpio {
    fn default() -> Self {
        Self {
            regs: [0; 0x80],
            inputs: [0; BANKS.len()],
        }
    }
}

impl Gpio {
    pub fn new() -> Self {
        Self::default()
    }

    fn latch(&self, bank: usize) -> u32 {
        self.regs[BANKS[bank].0 / 4]
    }

    /// Set bits are outputs.
    fn direction(&self, bank: usize) -> u32 {
        self.regs[BANKS[bank].0 / 4 + 1]
    }

    /// Drives `pin` from the board. An output wins over it.
    pub fn set_input(&mut self, pin: usize, high: bool) {
        let bit = 1 << (pin % 32);
        let bank = &mut self.inputs[pin / 32];
        *bank = if high { *bank | bit } else { *bank & !bit };
    }

    /// The level the SoC drives `pin` to, if it is an output.
    pub fn output(&self, pin: usize) -> Option<bool> {
        let (bank, bit) = (pin / 32, 1 << (pin % 32));
        (self.direction(bank) & bit != 0).then(|| self.latch(bank) & bit != 0)
    }
}

impl Device for Gpio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let at = offset as usize & !3;
        let word = BANKS
            .iter()
            .enumerate()
            .find_map(|(bank, &(data, readback))| match at {
                _ if at == data => {
                    let outputs = self.direction(bank);
                    Some(self.latch(bank) & outputs | self.inputs[bank] & !outputs)
                }
                _ if at == readback => Some(self.latch(bank)),
                _ => None,
            })
            .or_else(|| self.regs.get(at / 4).copied())
            .unwrap_or(0);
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
        self.regs = [0; 0x80];
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("regs[{}]", offset / 4))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inputs_read_the_board_and_outputs_the_latch() {
        let mut gpio = Gpio::new();
        gpio.set_input(56, true); // H0
        gpio.set_input(57, true);
        assert_eq!(gpio.read(0x20, Width::B4), 0b11 << 24);
        gpio.write(0x24, Width::B4, 1 << 25);
        assert_eq!(gpio.read(0x20, Width::B4), 1 << 24);
        assert_eq!((gpio.output(56), gpio.output(57)), (None, Some(false)));
        gpio.write(0x20, Width::B4, 1 << 25);
        assert_eq!(gpio.output(57), Some(true));
    }
}
