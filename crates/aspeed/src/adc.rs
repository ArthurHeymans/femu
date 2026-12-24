//! ASPEED ADC (`0x1e6e_9000` / `0x1e6e_9100`): 10-bit channels.
//!
//! AST2500 has 16 channels against a fixed 1.8 V reference; AST2600 has two
//! 8-channel engines whose internal reference (2.5 V or 1.2 V) is selected by
//! `ADC00[7:6]`.

use femu_bus::{Device, Width};

pub const CHANNELS: usize = 16;
/// AST2500 fixed full-scale reference in millivolts.
const AST2500_REFERENCE_MV: u32 = 1800;
const FULL_SCALE: u32 = 0x3ff;

const CTRL: u64 = 0x00;
const CLOCK_CTRL: u64 = 0x0c;
const DATA: std::ops::Range<u64> = 0x10..0x30;
const COMPENSATION: u64 = 0xc4;
/// AST2500 v1.6 ADC0C reset value: non-zero clock divisor (Linux clk-divider warns on 0).
const CLOCK_CTRL_RESET: u32 = 0x0000_000f;

const CTRL_ENABLE: u32 = 1;
/// Offset calibration; the engine clears it when done.
const CTRL_COMPENSATE: u32 = 1 << 5;
const CTRL_INIT_DONE: u32 = 1 << 8;
const CTRL_CHANNELS_SHIFT: usize = 16;
/// The calibration reading of an engine without offset, mid-scale.
const NO_OFFSET: u32 = 0x200 << 16;

pub struct Adc {
    pub(crate) regs: [u32; 0x100 / 4],
    /// What is wired to each pin, in millivolts. Not part of the engine, so
    /// a reset leaves it alone.
    inputs: [u32; CHANNELS],
    /// AST2600 selects 2.5 V / 1.2 V reference via `ADC00[7:6]`; AST2500 uses fixed 1.8 V.
    ast2600: bool,
}

impl Default for Adc {
    fn default() -> Self {
        let mut adc = Self {
            regs: [0; 0x100 / 4],
            inputs: [0; CHANNELS],
            ast2600: false,
        };
        adc.reset();
        adc
    }
}

impl Adc {
    /// AST2600 ADC engine whose reference voltage is controlled by `ADC00[7:6]`.
    pub fn ast2600() -> Self {
        let mut adc = Self {
            regs: [0; 0x100 / 4],
            inputs: [0; CHANNELS],
            ast2600: true,
        };
        adc.reset();
        adc
    }

    fn reference_mv(&self) -> u32 {
        if !self.ast2600 {
            return AST2500_REFERENCE_MV;
        }
        match (self.regs[0] >> 6) & 0x3 {
            0 | 2 => 2500, // internal 2.5 V or external high
            _ => 1200,     // internal 1.2 V or external low
        }
    }

    /// Puts `millivolts` on the pin of `channel`, after the board's divider.
    /// Readings above the active reference saturate at full scale.
    pub fn set_input(&mut self, channel: usize, millivolts: u32) {
        if let Some(input) = self.inputs.get_mut(channel) {
            *input = millivolts;
        }
    }

    fn sample(&self, channel: usize) -> u32 {
        let ctrl = self.regs[0];
        if ctrl & CTRL_ENABLE == 0 || ctrl & 1 << (CTRL_CHANNELS_SHIFT + channel) == 0 {
            return 0;
        }
        let vref = self.reference_mv();
        self.inputs[channel].min(vref) * FULL_SCALE / vref
    }

    fn register(&self, offset: u64) -> u32 {
        match offset {
            // Two channels share a data register.
            _ if DATA.contains(&offset) => {
                let channel = (offset - DATA.start) as usize / 2;
                self.sample(channel) | self.sample(channel + 1) << 16
            }
            COMPENSATION => NO_OFFSET,
            _ => self.regs.get(offset as usize / 4).copied().unwrap_or(0),
        }
    }
}

impl Device for Adc {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let word = u64::from(self.register(offset & !3));
        word >> ((offset & 3) * 8) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let Some(reg) = self.regs.get_mut(offset as usize / 4) else {
            return;
        };
        let shift = (offset & 3) * 8;
        let mask = (width.mask() << shift) as u32;
        *reg = *reg & !mask | (value << shift) as u32 & mask;
        if offset & !3 == CTRL {
            // Initialisation and calibration are over at once.
            *reg &= !CTRL_COMPENSATE;
            if *reg & CTRL_ENABLE != 0 {
                *reg |= CTRL_INIT_DONE;
            }
        }
    }

    fn reset(&mut self) {
        self.regs = [0; 0x100 / 4];
        self.regs[(CLOCK_CTRL / 4) as usize] = CLOCK_CTRL_RESET;
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset & !3 {
            CTRL => "ctrl".into(),
            COMPENSATION => "compensation".into(),
            data if DATA.contains(&data) => format!("data[{}]", (offset - DATA.start) / 2),
            _ => return None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sequence of AMI's `adc_hw.ko`, which polls both bits without a
    /// timeout and takes the whole BMC sensor stack down with it.
    #[test]
    fn calibration_finishes_and_channels_read_their_input() {
        let mut adc = Adc::default();
        adc.set_input(3, 900);
        adc.write(CTRL, Width::B4, 0xf);
        assert_ne!(adc.read(CTRL, Width::B4) & u64::from(CTRL_INIT_DONE), 0);
        adc.write(CTRL, Width::B4, 0x2f);
        assert_eq!(adc.read(CTRL, Width::B4) & u64::from(CTRL_COMPENSATE), 0);
        assert_eq!(adc.read(COMPENSATION, Width::B4) >> 16 & 0x3ff, 0x200);

        assert_eq!(adc.read(0x16, Width::B2), 0, "the channel is off");
        adc.write(CTRL, Width::B4, 0xffff_000f);
        assert_eq!(adc.read(0x14, Width::B4), 0x1ff << 16);
    }

    #[test]
    fn ast2600_selects_2500mv_and_1200mv_vref() {
        let mut adc = Adc::ast2600();
        adc.set_input(0, 1250);
        // ADC00[7:6] = 0b00 -> 2.5 V internal Vref, channel 0 enabled
        adc.write(CTRL, Width::B4, (1 << 16) | 1);
        let raw_2v5 = adc.read(0x10, Width::B2);
        assert_eq!(raw_2v5, 1250 * 0x3ff / 2500);

        // ADC00[7:6] = 0b01 -> 1.2 V internal Vref -> 1250 mV saturates at 0x3ff
        adc.write(CTRL, Width::B4, (1 << 16) | (1 << 6) | 1);
        assert_eq!(adc.read(0x10, Width::B2), 0x3ff);
    }
}
