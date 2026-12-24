//! GPIO controllers with one control register for each pin.

use femu_bus::{Device, Line, Reg, Width};
use tock_registers::register_bitfields;

register_bitfields![u32,
    Control [
        OUTPUT OFFSET(0) NUMBITS(1) [],
        DIRECTION OFFSET(1) NUMBITS(1) [Input = 0, Output = 1],
        IRQ_ENABLE OFFSET(2) NUMBITS(1) [],
        /// Rising or high, instead of falling or low.
        IRQ_HIGH OFFSET(3) NUMBITS(1) [],
        IRQ_LEVEL OFFSET(4) NUMBITS(1) [],
        IRQ_BOTH OFFSET(5) NUMBITS(1) [],
        IRQ_STATUS OFFSET(12) NUMBITS(1) [],
        INPUT OFFSET(13) NUMBITS(1) []
    ]
];

struct Pin {
    control: Reg<u32, Control::Register>,
    /// What the board drives.
    input: bool,
}

impl Pin {
    fn level(&self) -> bool {
        if self.control.is_set(Control::DIRECTION) {
            self.control.is_set(Control::OUTPUT)
        } else {
            self.input
        }
    }

    /// Notes an interrupt for a pin that went from `before` to its level.
    fn sense(&mut self, before: bool) {
        let level = self.level();
        let wanted = self.control.is_set(Control::IRQ_HIGH);
        let hit = if self.control.is_set(Control::IRQ_BOTH) {
            level != before
        } else if self.control.is_set(Control::IRQ_LEVEL) {
            level == wanted
        } else {
            level != before && level == wanted
        };
        if hit && self.control.is_set(Control::IRQ_ENABLE) {
            self.control.modify(Control::IRQ_STATUS::SET);
        }
    }
}

pub struct Gpio {
    pins: Vec<Pin>,
    /// Debounce timers and other registers in front of the pins.
    common: [u32; Self::PINS as usize / 4],
    irq: Line,
}

impl Gpio {
    const STATUS: u64 = 0x100;
    const PINS: u64 = 0x180;

    pub fn new(pins: usize, irq: Line) -> Self {
        let pin = |_| Pin {
            control: Reg::new(0),
            input: true,
        };
        Self {
            pins: (0..pins).map(pin).collect(),
            common: [0; Self::PINS as usize / 4],
            irq,
        }
    }

    pub fn set_input(&mut self, pin: usize, high: bool) {
        if let Some(pin) = self.pins.get_mut(pin) {
            let before = pin.level();
            pin.input = high;
            pin.sense(before);
        }
        self.update();
    }

    /// What the chip drives, if the pin is an output.
    pub fn output(&self, pin: usize) -> Option<bool> {
        let control = &self.pins.get(pin)?.control;
        control
            .is_set(Control::DIRECTION)
            .then(|| control.is_set(Control::OUTPUT))
    }

    fn update(&self) {
        let pending = |pin: &Pin| pin.control.is_set(Control::IRQ_STATUS);
        self.irq.set(self.pins.iter().any(pending));
    }

    fn pin(offset: u64) -> Option<usize> {
        Some(offset.checked_sub(Self::PINS)? as usize / 4)
    }
}

impl Device for Gpio {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        if let Some(pin) = Self::pin(offset) {
            let Some(pin) = self.pins.get(pin) else {
                return 0;
            };
            let mut control = pin.control;
            control.modify(Control::INPUT.val(pin.level().into()));
            return control.get().into();
        }
        if offset >= Self::STATUS {
            // The interrupt status of 32 pins at a time.
            let first = (offset - Self::STATUS) as usize / 4 * 32;
            let pins = self.pins.iter().skip(first).take(32).enumerate();
            let set = pins.filter(|(_, pin)| pin.control.is_set(Control::IRQ_STATUS));
            return set.fold(0, |bits, (i, _)| bits | 1 << i);
        }
        self.common[offset as usize / 4].into()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let value = value as u32;
        if let Some(pin) = Self::pin(offset) {
            if let Some(pin) = self.pins.get_mut(pin) {
                let before = pin.level();
                let pending = pin.control.is_set(Control::IRQ_STATUS);
                pin.control = Reg::new(value);
                let cleared = pin.control.is_set(Control::IRQ_STATUS);
                let status = Control::IRQ_STATUS.val((pending && !cleared).into());
                pin.control.modify(status);
                pin.sense(before);
            }
            self.update();
        } else if offset < Self::STATUS {
            self.common[offset as usize / 4] = value;
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        offset < Self::STATUS
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match Self::pin(offset) {
            Some(pin) => {
                // Pins are named by banks of eight: A0 to Z7, AA0 to AC7.
                let letter = char::from(b'A' + (pin / 8 % 26) as u8);
                let prefix = if pin / 8 >= 26 { "A" } else { "" };
                format!("gpio{prefix}{letter}{}", pin % 8)
            }
            None => format!("gpio+{offset:#05x}"),
        })
    }

    fn reset(&mut self) {
        for pin in &mut self.pins {
            pin.control = Reg::new(0);
        }
        self.common = [0; Self::PINS as usize / 4];
        self.update();
    }
}
