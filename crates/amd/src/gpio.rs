//! Strict AMD FCH GPIO controller (`AMD0030`) matching `drivers/pinctrl/pinctrl-amd.c`.
//!
//! Each pin has a 32-bit control register at `offset = pin * 4`:
//! - Bit 16: `PinSts` (live physical pin level; 0 = low, 1 = high; RO)
//! - Bit 28: `InterruptSts` (W1C interrupt latch)
//! - Bit 29: `WakeSts` (W1C wake latch)
//!
//! External devices (HID-over-I2C, ELAN touchpad, I2C GSC TPM, etc.) signal
//! pins via [`femu_bus::Line`] handles obtained from [`AmdGpio::pin_line`].

use std::any::Any;
use std::fmt;

use femu_bus::{Device, DeviceViolation, DmaContext, Line, MmioPeripheral, Width};
use tock_registers::{LocalRegisterCopy, register_bitfields};

register_bitfields![u32, Pad [
    LEVEL OFFSET(8) NUMBITS(1) [],
    IRQ_ENABLE OFFSET(11) NUMBITS(1) [],
    UNMASK OFFSET(12) NUMBITS(1) [],
    HIGH OFFSET(22) NUMBITS(1) [],
    OUTPUT OFFSET(23) NUMBITS(1) []
]];

/// Default AMD FCH GPIO MMIO window size (256 pins * 4 bytes = 0x400).
pub const AMD_GPIO_MMIO_LEN: u64 = 0x400;

const BIT_PIN_STS: u32 = 1 << 16;
const BIT_INT_STS: u32 = 1 << 28;
const BIT_WAKE_STS: u32 = 1 << 29;
const STATUS_MASK: u32 = BIT_INT_STS | BIT_WAKE_STS;

/// Typed hardware contract violations recorded by [`AmdGpio`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AmdGpioViolation {
    /// Write clobbered pending `WakeSts` (bit 29) while acknowledging `InterruptSts` (bit 28).
    WakeStatusClobbered { pin: u16, value: u32 },
    /// Access outside the controller's MMIO bank.
    OutOfRange { offset: u64 },
}

impl DeviceViolation for AmdGpioViolation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl fmt::Display for AmdGpioViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::WakeStatusClobbered { pin, value } => write!(
                f,
                "AMD GPIO pin {pin} write {value:#x} clobbered pending WakeSts (bit 29)"
            ),
            Self::OutOfRange { offset } => {
                write!(
                    f,
                    "AMD GPIO access out of bank bounds at offset {offset:#x}"
                )
            }
        }
    }
}

/// Per-pin trigger configuration (normally set up by coreboot before handoff).
#[derive(Debug, Clone, Copy)]
pub struct PinConfig {
    pub active_low: bool,
    pub edge_triggered: bool,
    /// Initial non-status configuration bits (preserved across W1C clears).
    pub config_bits: u32,
}

impl Default for PinConfig {
    fn default() -> Self {
        Self {
            active_low: true,
            edge_triggered: false,
            config_bits: 0x0000_1000, // Typical coreboot input/interrupt-enabled pad
        }
    }
}

#[derive(Debug, Clone, Default)]
struct PinState {
    config: PinConfig,
    /// Shared interrupt wire driven by an external peripheral (true = logically asserted).
    line: Line,
    /// Latched `InterruptSts` (bit 28).
    interrupt_sts: bool,
    /// Latched `WakeSts` (bit 29).
    wake_sts: bool,
}

impl PinState {
    fn sync_from_line(&mut self) {
        let rose = self.line.take_edge();
        let asserted = self.line.level();
        if self.config.edge_triggered {
            if rose {
                self.interrupt_sts = true;
            }
        } else if asserted {
            self.interrupt_sts = true;
        }
    }

    fn pin_level_high(&self) -> bool {
        // The pad sense input follows a driven output. P0NV._STA and
        // _ON sample PERST# here, not the output latch.
        let pad = LocalRegisterCopy::<u32, Pad::Register>::new(self.config.config_bits);
        if pad.is_set(Pad::OUTPUT) {
            return pad.is_set(Pad::HIGH);
        }
        let asserted = self.line.level();
        if self.config.active_low {
            !asserted
        } else {
            asserted
        }
    }

    fn read_u32(&mut self) -> u32 {
        self.sync_from_line();
        let mut val = self.config.config_bits & !(BIT_PIN_STS | STATUS_MASK);
        if self.pin_level_high() {
            val |= BIT_PIN_STS;
        }
        if self.interrupt_sts {
            val |= BIT_INT_STS;
        }
        if self.wake_sts {
            val |= BIT_WAKE_STS;
        }
        val
    }
}

/// AMD FCH GPIO bank (`AMD0030`) signalling over [`Line`] and implementing [`MmioPeripheral`].
pub struct AmdGpio {
    pins: Vec<PinState>,
    power_good: Vec<(u16, u16)>,
    irq_inputs: Vec<usize>,
    pub(crate) irq: Line,
    violations: Vec<AmdGpioViolation>,
}

impl AmdGpio {
    pub fn new(num_pins: usize) -> Self {
        let pins = (0..num_pins)
            .map(|_| PinState {
                config: PinConfig::default(),
                line: Line::new(),
                interrupt_sts: false,
                wake_sts: false,
            })
            .collect();
        Self {
            pins,
            power_good: Vec::new(),
            irq_inputs: Vec::new(),
            irq: Line::new(),
            violations: Vec::new(),
        }
    }

    /// A floating input reading high is not a driven reset release.
    pub(crate) fn drives_high(&self, pin: u16) -> bool {
        self.pins.get(usize::from(pin)).is_some_and(|p| {
            let pad = LocalRegisterCopy::<u32, Pad::Register>::new(p.config.config_bits);
            pad.is_set(Pad::OUTPUT) && pad.is_set(Pad::HIGH)
        })
    }

    /// Power firmware can pull down a driven reset without changing the
    /// mux, interrupt configuration or the write-one-to-clear status bits.
    pub(crate) fn assert_reset(&mut self, pin: u16) {
        let Some(pad) = self.pins.get_mut(usize::from(pin)) else {
            return;
        };
        pad.config.config_bits = Pad::HIGH::CLEAR.modify(pad.config.config_bits);
        self.update_power_good(pin);
    }

    /// A populated, working power rail asserts its good signal when enabled.
    pub fn connect_power_good(&mut self, enable: u16, good: u16) {
        self.power_good.push((enable, good));
        self.update_power_good(enable);
    }

    fn update_power_good(&mut self, pin: u16) {
        for &(_, good) in self.power_good.iter().filter(|(enable, _)| *enable == pin) {
            let high = self.drives_high(pin);
            if let Some(input) = self.pins.get_mut(usize::from(good)) {
                input.line.set(high != input.config.active_low);
                input.sync_from_line();
            }
        }
    }

    /// Configure a pin's trigger mode (as coreboot would before payload handoff).
    pub fn configure_pin(&mut self, pin: u16, config: PinConfig) {
        if let Some(p) = self.pins.get_mut(usize::from(pin)) {
            p.config = config;
        }
    }

    /// Returns a shared [`Line`] handle for `pin` so an external peripheral can
    /// assert or deassert its logical IRQ level directly.
    pub fn pin_line(&self, pin: u16) -> Option<Line> {
        self.pins.get(usize::from(pin)).map(|p| p.line.clone())
    }

    /// Peripheral IRQ inputs share the GPIO controller's interrupt, unlike
    /// GEVENT inputs which the FCH routes directly to ACPI.
    pub fn irq_input(&mut self, pin: u16) -> Line {
        let index = usize::from(pin);
        if !self.irq_inputs.contains(&index) {
            self.irq_inputs.push(index);
        }
        self.pins[index].line.clone()
    }

    pub(crate) fn update_irq(&mut self) {
        let mut asserted = false;
        for &index in &self.irq_inputs {
            let pin = &mut self.pins[index];
            pin.sync_from_line();
            let cfg = pin.config.config_bits;
            asserted |= pin.interrupt_sts && Pad::IRQ_ENABLE.is_set(cfg) && Pad::UNMASK.is_set(cfg);
        }
        self.irq.set(asserted);
    }

    fn summary(&mut self) -> u64 {
        let mut groups = 0;
        // WAKE_INT_STATUS[0:1]: each bit summarizes four GPIOs.
        for (index, pin) in self.pins.iter_mut().take(184).enumerate() {
            pin.sync_from_line();
            if pin.wake_sts || (pin.interrupt_sts && Pad::IRQ_ENABLE.is_set(pin.config.config_bits))
            {
                groups |= 1u64 << (index / 4);
            }
        }
        groups
    }

    /// Set a pin's `WakeSts` bit (bit 29) to verify that interrupt acknowledgement
    /// does not accidentally clobber pending wake status.
    pub fn set_wake_status(&mut self, pin: u16, wake: bool) {
        if let Some(p) = self.pins.get_mut(usize::from(pin)) {
            p.wake_sts = wake;
        }
    }

    /// Drive a pin's logical interrupt assertion directly (equivalent to setting its [`Line`]).
    pub fn set_line(&mut self, pin: u16, asserted: bool) {
        if let Some(p) = self.pins.get_mut(usize::from(pin)) {
            p.line.set(asserted);
            p.sync_from_line();
        }
    }

    /// Sample all pin [`Line`]s to latch any edges or active levels.
    pub fn sync_lines(&mut self) {
        for p in &mut self.pins {
            p.sync_from_line();
        }
    }

    /// Returns whether `WakeSts` (bit 29) is currently set on `pin`.
    pub fn wake_status(&self, pin: u16) -> bool {
        self.pins.get(usize::from(pin)).is_some_and(|p| p.wake_sts)
    }

    pub fn take_violations(&mut self) -> Vec<AmdGpioViolation> {
        std::mem::take(&mut self.violations)
    }
}

impl Device for AmdGpio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if (0x2f8..0x300).contains(&offset) {
            return (self.summary() >> ((offset - 0x2f8) * 8)) & width.mask();
        }
        let pin_idx = (offset / 4) as usize;
        let Some(pin) = self.pins.get_mut(pin_idx) else {
            self.violations
                .push(AmdGpioViolation::OutOfRange { offset });
            return width.mask();
        };
        let word = pin.read_u32();
        let shift = (offset % 4) * 8;
        (u64::from(word) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if (0x2f8..0x300).contains(&offset) {
            return;
        }
        let pin_idx = (offset / 4) as usize;
        let Some(pin) = self.pins.get_mut(pin_idx) else {
            self.violations
                .push(AmdGpioViolation::OutOfRange { offset });
            return;
        };
        pin.sync_from_line();
        let Some(part) = femu_bus::block::Write::new(offset, width, value).part(offset & !3, 4)
        else {
            return;
        };
        let writable = u64::from(!(BIT_PIN_STS | STATUS_MASK));
        let next_cfg = u32::try_from(part.apply(u64::from(pin.config.config_bits), writable, 0))
            .unwrap_or_default();
        let int_cleared = part.apply(u64::from(BIT_INT_STS), 0, u64::from(BIT_INT_STS)) == 0;
        let wake_cleared = part.apply(u64::from(BIT_WAKE_STS), 0, u64::from(BIT_WAKE_STS)) == 0;

        // Check for WakeSts clobber when acknowledging InterruptSts.
        if pin.wake_sts && int_cleared && wake_cleared {
            self.violations.push(AmdGpioViolation::WakeStatusClobbered {
                pin: pin_idx as u16,
                value: u32::try_from(part.apply(0, u64::from(u32::MAX), 0)).unwrap_or_default(),
            });
        }

        // Update RW config bits (ignoring RO PinSts and W1C status bits).
        pin.config.config_bits = next_cfg;
        if self.irq_inputs.contains(&pin_idx) {
            pin.config.edge_triggered = !Pad::LEVEL.is_set(next_cfg);
        }

        // W1C status bits only for lanes actually written by this access.
        if int_cleared {
            // Real AMD GPIO level-trigger quirk: if line is still asserted on a
            // level-triggered pin, InterruptSts immediately re-asserts.
            pin.interrupt_sts = !pin.config.edge_triggered && pin.line.level();
        }
        if wake_cleared {
            pin.wake_sts = false;
        }
        self.update_power_good(pin_idx as u16);
    }
}

impl MmioPeripheral for AmdGpio {
    fn label(&self) -> &'static str {
        "amd_gpio"
    }

    fn tick(&mut self, _dma: &mut DmaContext<'_>) {
        self.sync_lines();
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        AmdGpio::take_violations(self)
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn amd_gpio_line_signalling_and_wake_status_clobber() {
        let mut gpio = AmdGpio::new(16);
        gpio.configure_pin(
            3,
            PinConfig {
                active_low: true,
                edge_triggered: true,
                config_bits: 0x1000,
            },
        );
        gpio.set_wake_status(3, true);
        let line = gpio.pin_line(3).expect("pin 3 exists");
        line.set(true);

        let reg = gpio.read(3 * 4, Width::B4) as u32;
        assert_eq!(reg & BIT_PIN_STS, 0, "active-low asserted => PinSts=0");
        assert_ne!(reg & BIT_INT_STS, 0);
        assert_ne!(reg & BIT_WAKE_STS, 0);

        // Proper W1C: mask out WakeSts (bit 29) before writing back.
        gpio.write(3 * 4, Width::B4, u64::from(reg & !BIT_WAKE_STS));
        assert!(gpio.take_violations().is_empty());
        assert!(gpio.wake_status(3));

        // Buggy W1C: writing back raw reg clobbers WakeSts.
        line.set(false);
        line.set(true);
        let reg2 = gpio.read(3 * 4, Width::B4) as u32;
        gpio.write(3 * 4, Width::B4, u64::from(reg2));
        assert!(matches!(
            gpio.take_violations().as_slice(),
            [AmdGpioViolation::WakeStatusClobbered { pin: 3, .. }]
        ));
    }
}
