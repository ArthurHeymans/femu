//! What the MJ11's BMC measures, and a processor that heats up under load.
//!
//! The wiring is that of the vendor firmware's own map of the board. The
//! temperatures come from a first-order thermal model: load makes heat, and
//! the processor fan takes it away as fast as the BMC lets it turn.

use std::collections::BTreeMap;

use femu_aspeed::Ast2500;
use femu_aspeed::fan::Fan;
use femu_aspeed::i2c::I2cBusId;
use femu_bus::Clock;
use femu_i2c::I2cBus;
use femu_i2c::server::{
    DimmSensor, PmBus, Reading, RegisterSlave, Registers, SbTsi, Tmp75, reading,
};

/// PWM outputs and tachometer inputs of the board's fan headers.
pub const CPU_FAN: usize = 0;
pub const SYSTEM_FANS: [usize; 2] = [2, 3];

/// Power the processor turns into heat, idle and at its TDP.
const IDLE_WATTS: f64 = 12.0;
const TDP_WATTS: f64 = 45.0;
/// How fast the heat sink follows, in seconds.
const HEAT_SINK_SECONDS: f64 = 8.0;
/// The model gets no hotter than this.
const MAX_CELSIUS: f64 = 115.0;

/// Supply rails on the ADC: channel, nominal millivolts, and what the BMC
/// reads for 1 V on the pin (the board's divider, as the vendor scales it).
const RAILS: [(usize, u32, f64); 13] = [
    (RAIL_12V, 12_000, 9.23),
    (1, 5_000, 3.649),
    (2, 3_300, 2.457),
    (4, 950, 0.994),
    (5, 3_050, 3.010),
    (6, 1_000, 0.994),
    (7, 950, 0.994),
    (8, 1_200, 0.994),
    (10, 2_500, 1.860),
    (12, 1_800, 1.392),
    (13, 1_800, 1.392),
    (14, 3_300, 2.457),
    (15, 5_000, 3.649),
];
const RAIL_12V: usize = 0;

/// PMBus commands the vendor firmware reads.
const READ_VIN: u8 = 0x88;
const READ_VOUT: u8 = 0x8b;
const READ_IOUT: u8 = 0x8c;
const READ_TEMPERATURE_1: u8 = 0x8d;
const READ_PIN: u8 = 0x97;
/// The processor regulator reports its current in a vendor command.
const READ_CPU_IOUT: u8 = 0xd0;

/// The BMC's pins to the host's power control.
const POWER_GOOD: usize = 56; // H0
const POWER_BUTTON: usize = 25; // D1, active low
const RESET_BUTTON: usize = 27; // D3, active low
/// Low while the processor throttles, which the model never does.
const PROCHOT: usize = 34; // E2
/// The chipset ignores a button that is down for less than this. The BMC pulls
/// both low for a moment when it sets up its pins.
const DEBOUNCE_NS: u64 = 16_000_000;
/// Holding the button this long cuts the power.
const FORCE_OFF_NS: u64 = 4_000_000_000;

/// A button the BMC can press by pulling its pin low.
#[derive(Default)]
struct Button {
    down_since_ns: Option<u64>,
    pressed: bool,
}

impl Button {
    /// Whether the button went down for good since the last look.
    fn pressed(&mut self, down: bool, now_ns: u64) -> bool {
        if !down {
            *self = Self::default();
            return false;
        }
        let since = *self.down_since_ns.get_or_insert(now_ns);
        let first = !self.pressed && now_ns - since >= DEBOUNCE_NS;
        self.pressed |= first;
        first
    }

    fn held_ns(&self, now_ns: u64) -> u64 {
        self.down_since_ns.map_or(0, |since| now_ns - since)
    }
}

/// The host's power supply as its buttons and power-good pin show it.
#[derive(Default)]
pub struct HostPower {
    on: bool,
    power_button: Button,
    reset_button: Button,
    /// The host has to start from its reset vector.
    start: bool,
}

impl HostPower {
    pub fn is_on(&self) -> bool {
        self.on
    }

    /// Switches the host on or off, as its front panel button would.
    pub fn set(&mut self, soc: &mut Ast2500, on: bool) {
        self.start = on && (self.start || !self.on);
        self.on = on;
        soc.gpio.set_input(POWER_GOOD, on);
    }

    /// Whether the power came on or the reset button was pressed since the
    /// last call.
    pub fn take_start(&mut self) -> bool {
        std::mem::take(&mut self.start)
    }

    fn tick(&mut self, soc: &mut Ast2500, now_ns: u64) {
        let reset = soc.gpio.output(RESET_BUTTON) == Some(false);
        self.start |= self.reset_button.pressed(reset, now_ns) && self.on;
        let down = soc.gpio.output(POWER_BUTTON) == Some(false);
        let pressed = self.power_button.pressed(down, now_ns);
        if pressed && !self.on {
            self.set(soc, true);
        } else if self.on && self.power_button.held_ns(now_ns) >= FORCE_OFF_NS {
            self.set(soc, false);
        }
    }
}

pub struct Sensors {
    pub power: HostPower,
    /// Processor load in percent.
    pub load: u32,
    /// Air going into the chassis, in °C.
    pub inlet: u32,
    /// What the 12 V rail really is, in millivolts.
    pub rail_12v: u32,
    cpu: Reading,
    board: Reading,
    dimm: Reading,
    regulator: Reading,
    cpu_amps: Reading,
    supply_watts: Reading,
    celsius: f64,
    clock: Clock,
    updated_ns: u64,
}

fn part(address: u8, registers: impl Registers + 'static) -> Box<RegisterSlave<impl Registers>> {
    Box::new(RegisterSlave::new(address, registers))
}

impl Sensors {
    /// Fits the sensors, supplies and fans of an MJ11 around its BMC.
    pub fn attach(soc: &mut Ast2500, clock: Clock) -> Self {
        let sensors = Self {
            power: HostPower::default(),
            load: 0,
            inlet: 25,
            rail_12v: 12_000,
            cpu: reading(38_000),
            board: reading(31_000),
            dimm: reading(34_000),
            regulator: reading(40_000),
            cpu_amps: reading(8_000),
            supply_watts: reading(48_000),
            celsius: 38.0,
            updated_ns: clock.now(),
            clock,
        };
        let bus = |number| I2cBusId::try_from(number).expect("the AST2500 has 14 buses");
        soc.i2c
            .bus(bus(2))
            .attach(part(0x4c, SbTsi(sensors.cpu.clone())));

        for address in [0x58, 0x59] {
            let supply = BTreeMap::from([
                (READ_VIN, reading(230_000)),
                (READ_VOUT, reading(12_000)),
                (READ_PIN, sensors.supply_watts.clone()),
                (READ_TEMPERATURE_1, reading(35_000)),
            ]);
            soc.i2c.bus(bus(3)).attach(part(address, PmBus(supply)));
        }

        let mut board = I2cBus::new();
        board.attach(part(0x4c, Tmp75::new(sensors.board.clone())));
        let mut regulators = I2cBus::new();
        regulators.attach(part(
            0x70,
            PmBus(BTreeMap::from([
                (READ_VIN, reading(12_000)),
                (READ_VOUT, reading(1_000)),
                (READ_CPU_IOUT, sensors.cpu_amps.clone()),
                (READ_TEMPERATURE_1, sensors.regulator.clone()),
            ])),
        ));
        regulators.attach(part(
            0x74,
            PmBus(BTreeMap::from([
                (READ_VIN, reading(12_000)),
                (READ_VOUT, reading(1_200)),
                (READ_IOUT, reading(4_000)),
                (READ_TEMPERATURE_1, sensors.regulator.clone()),
            ])),
        ));
        soc.i2c
            .bus(bus(4))
            .attach_switch(0x71, vec![board, regulators]);

        let mut dimms = I2cBus::new();
        for address in [0x18, 0x1a] {
            dimms.attach(part(address, DimmSensor(sensors.dimm.clone())));
        }
        let mut channels: Vec<_> = (0..4).map(|_| I2cBus::new()).collect();
        channels.push(dimms);
        soc.i2c.bus(bus(5)).attach_switch(0x71, channels);

        soc.gpio.set_input(PROCHOT, true);
        soc.fans.attach(CPU_FAN, Fan::new(9_000));
        for output in SYSTEM_FANS {
            soc.fans.attach(output, Fan::new(7_000));
        }
        sensors.drive_rails(soc);
        sensors
    }

    /// Processor temperature in °C.
    pub fn cpu_celsius(&self) -> f64 {
        self.celsius
    }

    /// Puts the supply voltages on the pins of the ADC.
    fn drive_rails(&self, soc: &mut Ast2500) {
        for (channel, nominal, scale) in RAILS {
            // Standby rails and the clock battery stay when the host is off.
            let standby = matches!(channel, 5 | 12 | 14 | 15);
            let rail = match channel {
                _ if !self.power.on && !standby => 0,
                RAIL_12V => self.rail_12v,
                _ => nominal,
            };
            soc.adc
                .set_input(channel, (f64::from(rail) / scale).round() as u32);
        }
    }

    /// Lets heat flow for the time that passed.
    pub fn tick(&mut self, soc: &mut Ast2500) {
        let now = self.clock.now();
        self.power.tick(soc, now);
        // A restored snapshot moves the clock without the heat.
        let elapsed = ((now - self.updated_ns) as f64 / 1e9).min(1.0);
        if elapsed < 0.05 {
            return;
        }
        self.updated_ns = now;
        self.drive_rails(soc);
        let airflow = soc.fans.fan(CPU_FAN).map_or(0.0, |fan| {
            f64::from(fan.rpm()) / f64::from(fan.max_rpm.max(1))
        });
        let load = f64::from(self.load.min(100)) / 100.0;
        let watts = if self.power.on {
            IDLE_WATTS + (TDP_WATTS - IDLE_WATTS) * load
        } else {
            0.0
        };
        // Heat sink resistance in K/W. A stopped fan leaves some convection.
        let resistance = 0.45 + 0.44 / airflow.max(0.08);
        let settled = f64::from(self.inlet) + watts * resistance;
        let step = 1.0 - (-elapsed / HEAT_SINK_SECONDS).exp();
        self.celsius = (self.celsius + (settled - self.celsius) * step).min(MAX_CELSIUS);

        let milli = |value: f64| (value * 1000.0) as i32;
        let inlet = f64::from(self.inlet);
        self.cpu.set(milli(self.celsius));
        self.board.set(milli(inlet + 6.0 + watts * 0.08));
        self.dimm.set(milli(inlet + 9.0 + 6.0 * load));
        self.regulator.set(milli(inlet + 12.0 + watts * 0.45));
        self.cpu_amps.set(milli(watts / 1.2));
        self.supply_watts.set(milli((36.0 + watts) / 0.9));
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
