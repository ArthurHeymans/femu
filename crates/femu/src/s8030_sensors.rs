//! What the Tyan S8030's AST2500 BMC measures, and its host power wiring.
//!
//! Derived from the S8030 OpenBMC device tree and `power-config-host0.json`.

use femu_aspeed::Ast2500;
use femu_aspeed::fan::Fan;
use femu_aspeed::i2c::I2cBusId;
use femu_bus::Clock;
use femu_i2c::server::{Reading, RegisterSlave, Registers, SbTsi, Tmp75, reading};

use crate::board::{BoardSurroundings, FanGauge, Gauges, HostPower, PowerPins, ThermalModel};

/// PWM/tach headers of the Tyan S8030 (`cpufan@0`, `fan@0..3`, `fan@4` on PWM5).
pub const S8030_FANS: [(&str, usize, u32); 6] = [
    ("CPU_FAN", 0, 9_000),
    ("SYS_FAN0", 1, 7_000),
    ("SYS_FAN1", 2, 7_000),
    ("SYS_FAN2", 3, 7_000),
    ("SYS_FAN3", 4, 7_000),
    ("SYS_FAN4", 5, 7_000),
];

/// S8030 power control GPIOs from the S8030 OpenBMC DTS and `power-config-host0.json`.
const POWER_PINS: PowerPins = PowerPins {
    power_good: 27,   // D3: BMC_SYS_MON_PWROK (active high)
    power_button: 33, // E1: PWR_CHASSIS_CTRL (active low)
    reset_button: 35, // E3: RESET_CTRL (active low)
};

/// Active-low inputs that must idle high when not pressed / no fault.
const IDLE_HIGH_INPUTS: [usize; 7] = [
    32,  // E0: PWR_BTN (active low)
    34,  // E2: RESET_BTN (active low)
    36,  // E4: NMI_BTN (active low)
    60,  // H4: BMC_SYS_MON_P0_PROCHOT
    62,  // H6: BMC_SYS_MON_P0_THERMTRIP_L
    100, // M4: BMC_AC_LOSS_L
    144, // S0: P0_CPU_PRESENT_L (set false below once CPU present)
];

/// ADC channels wired in `s8030.dts` (`iio-hwmon`): `(channel, nominal_mv, divider, standby)`.
const RAILS: [(usize, u32, f64, bool); 11] = [
    (0, 5_000, 3.649, true),  // BMC_ADC_5_DUAL
    (1, 3_300, 2.457, true),  // BMC_ADC_33_DUAL
    (2, 12_000, 9.23, false), // BMC_ADC_12_RUN
    (3, 5_000, 3.649, false), // BMC_ADC_5_RUN
    (4, 3_300, 2.457, false), // BMC_ADC_33_RUN
    (5, 1_800, 1.392, false), // BMC_P0_ADC_18_RUN
    (7, 1_100, 1.0, false),   // BMC_ADC_P0_VDD_CORE_RUN
    (8, 950, 1.0, false),     // BMC_ADC_P0_VDD_SOC_RUN
    (9, 1_200, 1.0, false),   // BMC_ADC_P0_VDD_MEM_ABCD_RUN
    (10, 1_200, 1.0, false),  // BMC_ADC_P0_VDD_MEM_EFGH_RUN
    (15, 3_050, 3.010, true), // BMC_ADC_VBAT_33
];
const RAIL_12V_CHANNEL: usize = 2;

fn part(address: u8, registers: impl Registers + 'static) -> Box<RegisterSlave<impl Registers>> {
    Box::new(RegisterSlave::new(address, registers))
}

pub struct S8030Sensors {
    pub power: HostPower,
    pub load: u32,
    pub inlet: u32,
    pub rail_12v: u32,
    thermal: ThermalModel,
    cpu: Reading,
    nic_temp: Reading,
    clock: Clock,
    updated_ns: u64,
}

impl S8030Sensors {
    /// Fits the S8030's sensors, rails, GPIOs, and fans around its AST2500 BMC.
    pub fn attach(soc: &mut Ast2500, clock: Clock) -> Self {
        let sensors = Self {
            power: HostPower::new(POWER_PINS),
            load: 0,
            inlet: 25,
            rail_12v: 12_000,
            thermal: ThermalModel::new(35.0, 180.0, 38.0),
            cpu: reading(38_000),
            nic_temp: reading(33_000),
            updated_ns: clock.now(),
            clock,
        };

        let bus = |n| I2cBusId::try_from(n).expect("AST2500 has 14 I2C buses");
        // i2c0: AMD SB-TSI CPU thermal sensor at 0x4c
        soc.i2c
            .bus(bus(0))
            .attach(part(0x4c, SbTsi(sensors.cpu.clone())));
        // i2c5: TMP411 X550 thermal sensor at 0x4c (register 0x00 compatible with TMP75)
        soc.i2c
            .bus(bus(5))
            .attach(part(0x4c, Tmp75::new(sensors.nic_temp.clone())));

        for pin in IDLE_HIGH_INPUTS {
            soc.gpio.set_input(pin, true);
        }
        // S0: P0_CPU_PRESENT_L is active low -> socket 0 populated.
        soc.gpio.set_input(144, false);

        for &(_, output, max_rpm) in &S8030_FANS {
            soc.fans.attach(output, Fan::new(max_rpm));
        }
        sensors.drive_rails(soc);
        sensors
    }

    fn drive_rails(&self, soc: &mut Ast2500) {
        let on = self.power.is_on();
        for &(channel, nominal, scale, standby) in &RAILS {
            let rail = match channel {
                _ if !on && !standby => 0,
                RAIL_12V_CHANNEL => self.rail_12v,
                _ => nominal,
            };
            soc.adc
                .set_input(channel, (f64::from(rail) / scale).round() as u32);
        }
    }
}

impl BoardSurroundings<Ast2500> for S8030Sensors {
    fn tick(&mut self, soc: &mut Ast2500) {
        let now = self.clock.now();
        self.power.tick(soc, now);
        let elapsed = ((now - self.updated_ns) as f64 / 1e9).min(1.0);
        if elapsed < 0.05 {
            return;
        }
        self.updated_ns = now;
        self.drive_rails(soc);
        let airflow = soc.fans.fan(S8030_FANS[0].1).map_or(0.0, |fan| {
            f64::from(fan.rpm()) / f64::from(fan.max_rpm.max(1))
        });
        let watts = self
            .thermal
            .step(elapsed, self.power.is_on(), self.load, self.inlet, airflow);
        let milli = |v: f64| (v * 1000.0) as i32;
        self.cpu.set(milli(self.thermal.celsius));
        self.nic_temp
            .set(milli(f64::from(self.inlet) + 8.0 + watts * 0.05));
    }

    fn power_is_on(&self) -> bool {
        self.power.is_on()
    }

    fn set_power(&mut self, soc: &mut Ast2500, on: bool) {
        self.power.set(soc, on);
    }

    fn take_host_start(&mut self) -> bool {
        self.power.take_start()
    }

    fn set_load(&mut self, percent: u32) {
        self.load = percent.min(100);
    }

    fn set_inlet(&mut self, celsius: u32) {
        self.inlet = celsius.min(60);
    }

    fn set_rail(&mut self, millivolts: u32) {
        self.rail_12v = millivolts;
    }

    fn block_fan(&mut self, soc: &mut Ast2500, fan: usize, blocked: bool) {
        if let Some(&(_, output, _)) = S8030_FANS.get(fan)
            && let Some(f) = soc.fans.fan(output)
        {
            f.stuck = blocked;
        }
    }

    fn gauges(&mut self, soc: &mut Ast2500) -> Gauges {
        let fans = S8030_FANS
            .iter()
            .map(|&(name, output, _)| FanGauge {
                name,
                duty: soc.fans.duty(output),
                rpm: soc.fans.fan(output).as_deref().map_or(0, Fan::rpm),
            })
            .collect();
        Gauges {
            cpu_celsius: self.thermal.celsius,
            fans,
        }
    }
}
