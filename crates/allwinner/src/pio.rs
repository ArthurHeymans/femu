//! The pin controller (PIO).

use femu_bus::{Device, Width};

/// The layout of a bank of pins, which changed with the D1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Generation {
    /// Banks of 24h bytes, pulls at 1Ch, three-bit functions.
    Sun4i,
    /// Banks of 30h bytes, pulls at 24h, four-bit functions.
    Sun20i,
}

impl Generation {
    const fn bank_len(self) -> usize {
        match self {
            Self::Sun4i => 0x24,
            Self::Sun20i => 0x30,
        }
    }

    /// The function bits of a pin that is off, which all are after reset.
    const fn off(self) -> u32 {
        match self {
            Self::Sun4i => 0x7777_7777,
            Self::Sun20i => 0xffff_ffff,
        }
    }
}

const WORDS: usize = 0x400 / 4;
const DATA: usize = 0x10;

/// A pin: its bank, with PA as 0, and its number there.
pub type Pin = (usize, usize);

pub struct Pio {
    generation: Generation,
    banks: usize,
    words: [u32; WORDS],
    /// What the board drives the pins of each bank to.
    inputs: Vec<u32>,
}

impl Pio {
    pub fn new(generation: Generation, banks: usize) -> Self {
        let mut pio = Self {
            generation,
            banks,
            words: [0; WORDS],
            inputs: vec![u32::MAX; banks],
        };
        pio.reset();
        pio
    }

    /// The bank at `offset`, and where in it.
    fn bank_at(&self, offset: usize) -> Option<(usize, usize)> {
        let len = self.generation.bank_len();
        (offset / len < self.banks).then_some((offset / len, offset % len))
    }

    /// Which function firmware gave to a pin.
    pub fn function(&self, (bank, pin): Pin) -> u32 {
        let word = bank * self.generation.bank_len() / 4 + pin / 8;
        self.words[word] >> (4 * (pin % 8)) & (self.generation.off() & 0xf)
    }

    pub fn set_function(&mut self, (bank, pin): Pin, function: u32) {
        let word = bank * self.generation.bank_len() / 4 + pin / 8;
        let shift = 4 * (pin % 8);
        self.words[word] = self.words[word] & !(0xf << shift) | function << shift;
    }

    /// The board drives a pin.
    pub fn drive(&mut self, (bank, pin): Pin, high: bool) {
        let level = &mut self.inputs[bank];
        *level = *level & !(1 << pin) | u32::from(high) << pin;
    }

    /// What the data register reads: the latch of outputs, the level of inputs.
    fn data(&self, bank: usize) -> u32 {
        let latch = self.words[(bank * self.generation.bank_len() + DATA) / 4];
        (0..32).fold(0, |value, pin| {
            let level = match self.function((bank, pin)) {
                0 => self.inputs[bank],
                1 => latch,
                _ => 0,
            };
            value | level & 1 << pin
        })
    }
}

impl Device for Pio {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let offset = offset as usize & !3;
        match self.bank_at(offset) {
            Some((bank, DATA)) => self.data(bank).into(),
            _ => self.words.get(offset / 4).copied().unwrap_or(0).into(),
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        if let Some(word) = self.words.get_mut(offset as usize / 4) {
            *word = value as u32;
        }
    }

    /// Interrupts from pins are not modelled.
    fn storage_only(&self, offset: u64) -> bool {
        self.bank_at(offset as usize).is_none()
    }

    fn name(&self, offset: u64) -> Option<String> {
        let (bank, register) = self.bank_at(offset as usize & !3)?;
        let pulls = self.generation.bank_len()
            - if self.generation == Generation::Sun4i {
                8
            } else {
                12
            };
        let letter = char::from(b'A' + bank as u8);
        Some(match register {
            0x00..DATA => format!("P{letter}_cfg{}", register / 4),
            DATA => format!("P{letter}_data"),
            _ if register < pulls => format!("P{letter}_drive{}", (register - DATA) / 4 - 1),
            _ => format!("P{letter}_pull{}", (register - pulls) / 4),
        })
    }

    fn reset(&mut self) {
        self.words.fill(0);
        for bank in 0..self.banks {
            let at = bank * self.generation.bank_len() / 4;
            self.words[at..at + DATA / 4].fill(self.generation.off());
        }
    }
}
