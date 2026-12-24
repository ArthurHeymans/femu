//! ASPEED AST2500 GPIO Controller (`0x1e78_0000`, 0x200 bytes).

use femu_bus::{Device, Line, Width};

/// Per-bank register offsets: `(data, readback, irq_base)` where `irq_base`
/// holds enable (+0x00), sens0 (+0x04), sens1 (+0x08), sens2 (+0x0c), status (+0x10).
const BANKS: [(usize, usize, usize); 8] = [
    (0x000, 0x0c0, 0x008), // A..D
    (0x020, 0x0c4, 0x028), // E..H
    (0x070, 0x0c8, 0x098), // I..L
    (0x078, 0x0cc, 0x0e8), // M..P
    (0x080, 0x0d0, 0x118), // Q..T
    (0x088, 0x0d4, 0x148), // U..X
    (0x1e0, 0x0d8, 0x178), // Y..AB
    (0x1e8, 0x0dc, 0x1a8), // AC
];

pub struct Gpio {
    pub(crate) regs: [u32; 0x80],
    /// Levels the board drives. A reset of the SoC leaves them alone.
    inputs: [u32; BANKS.len()],
    irq: Line,
}

impl Default for Gpio {
    fn default() -> Self {
        Self::with_irq(Line::new())
    }
}

impl Gpio {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_irq(irq: Line) -> Self {
        Self {
            regs: [0; 0x80],
            inputs: [0; BANKS.len()],
            irq,
        }
    }

    fn latch(&self, bank: usize) -> u32 {
        self.regs[BANKS[bank].0 / 4]
    }

    /// Set bits are outputs.
    fn direction(&self, bank: usize) -> u32 {
        self.regs[BANKS[bank].0 / 4 + 1]
    }

    fn irq_en(&self, bank: usize) -> u32 {
        self.regs[BANKS[bank].2 / 4]
    }

    fn irq_status_idx(bank: usize) -> usize {
        (BANKS[bank].2 + 0x10) / 4
    }

    fn sync_irq(&self) {
        let pending = (0..BANKS.len())
            .any(|bank| (self.regs[Self::irq_status_idx(bank)] & self.irq_en(bank)) != 0);
        self.irq.set(pending);
    }

    /// Drives `pin` from the board. An output wins over it.
    pub fn set_input(&mut self, pin: usize, high: bool) {
        let bank_idx = pin / 32;
        if bank_idx >= BANKS.len() {
            return;
        }
        let bit = 1u32 << (pin % 32);
        let old_high = (self.inputs[bank_idx] & bit) != 0;
        let bank = &mut self.inputs[bank_idx];
        *bank = if high { *bank | bit } else { *bank & !bit };
        if old_high == high || (self.direction(bank_idx) & bit) != 0 {
            return;
        }
        let irq_base = BANKS[bank_idx].2 / 4;
        let en = self.regs[irq_base];
        if en & bit == 0 {
            return;
        }
        let sens0 = (self.regs[irq_base + 1] & bit) != 0;
        let sens1 = (self.regs[irq_base + 2] & bit) != 0;
        let sens2 = (self.regs[irq_base + 3] & bit) != 0;
        let trigger = if sens2 {
            true // dual-edge
        } else if !sens1 {
            high == sens0 // rising (sens0=1) or falling (sens0=0)
        } else {
            high == sens0 // level-high (sens0=1) or level-low (sens0=0)
        };
        if trigger {
            self.regs[Self::irq_status_idx(bank_idx)] |= bit;
            self.sync_irq();
        }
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
            .find_map(|(bank, &(data, readback, _))| match at {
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
        let at = offset as usize & !3;
        let Some(reg) = self.regs.get_mut(at / 4) else {
            return;
        };
        let shift = (offset & 3) * 8;
        let mask = (width.mask() << shift) as u32;
        let written = (value << shift) as u32 & mask;
        let is_status = BANKS.iter().any(|&(_, _, irq_base)| at == irq_base + 0x10);
        if is_status {
            // Interrupt status registers are write-1-to-clear.
            *reg &= !written;
        } else {
            *reg = (*reg & !mask) | written;
        }
        self.sync_irq();
    }

    fn reset(&mut self) {
        self.regs = [0; 0x80];
        self.irq.set(false);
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

    #[test]
    fn edge_interrupt_latches_and_clears_on_w1c() {
        let irq = Line::new();
        let mut gpio = Gpio::with_irq(irq.clone());
        // Enable dual-edge IRQ on D3 (bank 0, bit 27)
        let bit = 1u64 << 27;
        gpio.write(0x014, Width::B4, bit); // sens2 = dual-edge
        gpio.write(0x008, Width::B4, bit); // irq_en
        assert!(!irq.level());
        gpio.set_input(27, true);
        assert!(irq.level());
        assert_eq!(gpio.read(0x018, Width::B4) & bit, bit);
        // W1C clears status and drops IRQ line
        gpio.write(0x018, Width::B4, bit);
        assert!(!irq.level());
        assert_eq!(gpio.read(0x018, Width::B4) & bit, 0);
    }
}
