//! Shared server-board mechanisms around a BMC: power/reset buttons, thermal
//! model, fan/temperature gauges, and the host/board traits used by
//! [`crate::dual::DualMachine`].

use femu_amd::phoenix::Phoenix;
use femu_amd::sp3::Sp3;
use femu_amd::zeppelin::Zeppelin;
use femu_bus::Ram;
use femu_pc::Chipset;
use femu_usb::{PortPath, ps2_extended_to_hid_usage, ps2_set1_to_hid_usage};

/// The USB root port a host's virtual keyboard is attached to in `femu-web`.
pub const KEYBOARD_PORT: u8 = 1;

/// The chipset ignores a button that is down for less than this. The BMC pulls
/// power/reset pins low briefly while initializing GPIOs.
pub const DEBOUNCE_NS: u64 = 16_000_000;
/// Holding the power button this long forces the host off.
pub const FORCE_OFF_NS: u64 = 4_000_000_000;

/// GPIO pin numbers for a board's host power-good and power/reset outputs.
#[derive(Clone, Copy, Debug)]
pub struct PowerPins {
    /// Input to BMC: high while the host power rails are up.
    pub power_good: usize,
    /// Output from BMC: active-low pulse turns host on; long hold forces off.
    pub power_button: usize,
    /// Output from BMC: active-low pulse resets a powered-on host.
    pub reset_button: usize,
}

/// Minimal GPIO interface needed by [`HostPower`].
pub trait PowerGpio {
    fn set_power_input(&mut self, pin: usize, high: bool);
    fn power_output(&self, pin: usize) -> Option<bool>;
}

impl PowerGpio for femu_aspeed::Ast2500 {
    fn set_power_input(&mut self, pin: usize, high: bool) {
        self.gpio.set_input(pin, high);
    }

    fn power_output(&self, pin: usize) -> Option<bool> {
        self.gpio.output(pin)
    }
}

impl PowerGpio for femu_aspeed::ast2600::Ast2600 {
    fn set_power_input(&mut self, pin: usize, high: bool) {
        self.gpio0.set_input(pin, high);
    }

    fn power_output(&self, pin: usize) -> Option<bool> {
        self.gpio0.output(pin)
    }
}

/// A button the BMC can press by pulling its pin low.
#[derive(Default)]
pub struct Button {
    down_since_ns: Option<u64>,
    pressed: bool,
}

impl Button {
    /// Whether the button went down past debounce since the last look.
    pub fn pressed(&mut self, down: bool, now_ns: u64) -> bool {
        if !down {
            *self = Self::default();
            return false;
        }
        let since = *self.down_since_ns.get_or_insert(now_ns);
        let first = !self.pressed && now_ns - since >= DEBOUNCE_NS;
        self.pressed |= first;
        first
    }

    pub fn held_ns(&self, now_ns: u64) -> u64 {
        self.down_since_ns.map_or(0, |since| now_ns - since)
    }
}

/// The host's power supply as its buttons and power-good pin show it.
pub struct HostPower {
    pins: PowerPins,
    on: bool,
    power_button: Button,
    reset_button: Button,
    /// The host has to start from its reset vector.
    start: bool,
}

impl HostPower {
    pub fn new(pins: PowerPins) -> Self {
        Self {
            pins,
            on: false,
            power_button: Button::default(),
            reset_button: Button::default(),
            start: false,
        }
    }

    pub fn is_on(&self) -> bool {
        self.on
    }

    /// Switches the host on or off, as its front panel button would.
    pub fn set(&mut self, gpio: &mut impl PowerGpio, on: bool) {
        self.start = on && (self.start || !self.on);
        self.on = on;
        gpio.set_power_input(self.pins.power_good, on);
    }

    /// Whether the power came on or the reset button was pressed since the last call.
    pub fn take_start(&mut self) -> bool {
        std::mem::take(&mut self.start)
    }

    pub fn tick(&mut self, gpio: &mut impl PowerGpio, now_ns: u64) {
        let reset = gpio.power_output(self.pins.reset_button) == Some(false);
        self.start |= self.reset_button.pressed(reset, now_ns) && self.on;
        let down = gpio.power_output(self.pins.power_button) == Some(false);
        let pressed = self.power_button.pressed(down, now_ns);
        if pressed && !self.on {
            self.set(gpio, true);
        } else if self.on && self.power_button.held_ns(now_ns) >= FORCE_OFF_NS {
            self.set(gpio, false);
        }
    }
}

/// First-order processor thermal model shared across server boards.
pub struct ThermalModel {
    pub idle_watts: f64,
    pub tdp_watts: f64,
    pub heat_sink_seconds: f64,
    pub max_celsius: f64,
    pub celsius: f64,
}

impl ThermalModel {
    pub fn new(idle_watts: f64, tdp_watts: f64, initial_celsius: f64) -> Self {
        Self {
            idle_watts,
            tdp_watts,
            heat_sink_seconds: 8.0,
            max_celsius: 115.0,
            celsius: initial_celsius,
        }
    }

    /// Steps the thermal model by `elapsed` seconds, returning current power in watts.
    pub fn step(
        &mut self,
        elapsed: f64,
        powered: bool,
        load_percent: u32,
        inlet: u32,
        airflow: f64,
    ) -> f64 {
        let load = f64::from(load_percent.min(100)) / 100.0;
        let watts = if powered {
            self.idle_watts + (self.tdp_watts - self.idle_watts) * load
        } else {
            0.0
        };
        // Heat sink resistance in K/W. A stopped fan leaves some convection.
        let resistance = 0.45 + 0.44 / airflow.max(0.08);
        let settled = f64::from(inlet) + watts * resistance;
        let step = 1.0 - (-elapsed / self.heat_sink_seconds).exp();
        self.celsius = (self.celsius + (settled - self.celsius) * step).min(self.max_celsius);
        watts
    }
}

/// One fan's current duty cycle and tachometer speed (RPM).
#[derive(Clone, Debug)]
pub struct FanGauge {
    pub name: &'static str,
    pub duty: u32,
    pub rpm: u32,
}

/// Live physical telemetry reported by a board's surroundings.
#[derive(Clone, Debug)]
pub struct Gauges {
    pub cpu_celsius: f64,
    pub fans: Vec<FanGauge>,
}

/// Host chipset hooks needed by [`crate::dual::DualMachine`] and `femu-web`.
pub trait ServerHost: Chipset {
    fn reset_pending(&self) -> bool;
    fn take_ram(&mut self) -> Ram;
    fn vga_screen(&self) -> Option<(u32, u32, Vec<u8>)>;
    fn inject_usb_key(&mut self, _scancode: u16) -> bool {
        false
    }
}

fn inject_xhci_key(xhci: &femu_usb::XhciController, scancode: u16) -> bool {
    let [prefix, code] = scancode.to_be_bytes();
    let usage = match prefix {
        0xe0 => ps2_extended_to_hid_usage(code),
        0 => ps2_set1_to_hid_usage(code),
        _ => None,
    };
    if let Some(usage) = usage {
        xhci.bus
            .borrow_mut()
            .inject_key(&PortPath::root(KEYBOARD_PORT), 0, usage);
        return true;
    }
    false
}

impl ServerHost for Zeppelin {
    fn reset_pending(&self) -> bool {
        Zeppelin::reset_pending(self)
    }

    fn take_ram(&mut self) -> Ram {
        std::mem::replace(&mut self.ram, Ram::new(0))
    }

    fn vga_screen(&self) -> Option<(u32, u32, Vec<u8>)> {
        self.ast2500_vga.screen()
    }

    fn inject_usb_key(&mut self, scancode: u16) -> bool {
        inject_xhci_key(&self.xhci, scancode)
    }
}

impl ServerHost for Sp3 {
    fn reset_pending(&self) -> bool {
        Sp3::reset_pending(self)
    }

    fn take_ram(&mut self) -> Ram {
        std::mem::replace(&mut self.ram, Ram::new(0))
    }

    fn vga_screen(&self) -> Option<(u32, u32, Vec<u8>)> {
        self.vga.screen()
    }
}

impl ServerHost for Phoenix {
    fn reset_pending(&self) -> bool {
        Phoenix::reset_pending(self)
    }

    fn take_ram(&mut self) -> Ram {
        std::mem::replace(&mut self.ram, Ram::new(0))
    }

    fn vga_screen(&self) -> Option<(u32, u32, Vec<u8>)> {
        Phoenix::vga_screen(self)
    }

    fn inject_usb_key(&mut self, scancode: u16) -> bool {
        inject_xhci_key(&self.xhci, scancode)
    }
}

/// Board surroundings around a BMC SoC `S`: sensors, fans, rails, and host power.
pub trait BoardSurroundings<S> {
    fn tick(&mut self, soc: &mut S);
    fn power_is_on(&self) -> bool;
    fn set_power(&mut self, soc: &mut S, on: bool);
    fn take_host_start(&mut self) -> bool;
    fn set_load(&mut self, percent: u32);
    fn set_inlet(&mut self, celsius: u32);
    fn set_rail(&mut self, millivolts: u32);
    fn block_fan(&mut self, soc: &mut S, fan: usize, blocked: bool);
    fn gauges(&mut self, soc: &mut S) -> Gauges;
}

impl<S, B: BoardSurroundings<S> + ?Sized> BoardSurroundings<S> for Box<B> {
    fn tick(&mut self, soc: &mut S) {
        (**self).tick(soc)
    }

    fn power_is_on(&self) -> bool {
        (**self).power_is_on()
    }

    fn set_power(&mut self, soc: &mut S, on: bool) {
        (**self).set_power(soc, on)
    }

    fn take_host_start(&mut self) -> bool {
        (**self).take_host_start()
    }

    fn set_load(&mut self, percent: u32) {
        (**self).set_load(percent)
    }

    fn set_inlet(&mut self, celsius: u32) {
        (**self).set_inlet(celsius)
    }

    fn set_rail(&mut self, millivolts: u32) {
        (**self).set_rail(millivolts)
    }

    fn block_fan(&mut self, soc: &mut S, fan: usize, blocked: bool) {
        (**self).block_fan(soc, fan, blocked)
    }

    fn gauges(&mut self, soc: &mut S) -> Gauges {
        (**self).gauges(soc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_glitch_does_not_press_a_button() {
        let mut button = Button::default();
        assert!(!button.pressed(true, 1_000));
        assert!(!button.pressed(false, 50_000));
        assert!(!button.pressed(true, DEBOUNCE_NS));
        assert!(button.pressed(true, 2 * DEBOUNCE_NS));
        assert!(!button.pressed(true, 3 * DEBOUNCE_NS));
    }
}
