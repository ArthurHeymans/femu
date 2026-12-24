//! AST2600 board surroundings for Tyan S8040, MSI S4056, and ASRock Rack TURIN2D24TM3-2L+.
//!
//! Derived from each board's OpenBMC device tree and `x86-power-control/power-config-host0.json`.

use std::collections::BTreeMap;

use femu_aspeed::ast2600::Ast2600;
use femu_aspeed::fan::Fan;
use femu_aspeed::i2c::I2cBusId;
use femu_bus::Clock;
use femu_i2c::I2cBus;
use femu_i2c::server::{PmBus, Reading, RegisterSlave, Registers, SbTsi, Tmp75, reading};

use crate::board::{BoardSurroundings, FanGauge, Gauges, HostPower, PowerPins, ThermalModel};

const FANS: [(&str, usize, u32); 6] = [
    ("FAN0", 0, 9_000),
    ("FAN1", 1, 7_000),
    ("FAN2", 2, 7_000),
    ("FAN3", 3, 7_000),
    ("FAN4", 4, 7_000),
    ("FAN5", 5, 7_000),
];

/// Tyan S8040 power GPIOs.
const S8040_POWER_PINS: PowerPins = PowerPins {
    power_good: 53,    // G5: ATX_PWROK (active high)
    power_button: 123, // P3: PWR_BTN_OUT (active low)
    reset_button: 121, // P1: RST_BTN_OUT (active low)
};
const S8040_IDLE_HIGH: [usize; 4] = [
    52,  // G4: BMC_IDBTN_IN_OUT
    120, // P0: RST_BTN_IN
    122, // P2: PWR_BTN_IN
    124, // P4: BMC_SYS_MON_NMI_BTN
];

/// MSI S4056 power GPIOs.
const S4056_POWER_PINS: PowerPins = PowerPins {
    power_good: 52,    // G4: BMC_PS_PWROK (active high)
    power_button: 69,  // I5: SIO_PWR_BTN_OUT (active low)
    reset_button: 121, // P1: RST_BTN_OUT (active low)
};
const S4056_IDLE_HIGH: [usize; 3] = [
    70,  // I6: SIO_PWR_BTN_IN
    120, // P0: RST_BTN_IN
    122, // P2: PWR_BTN_IN
];

/// ASRock Rack TURIN2D24TM3-2L+ power GPIOs.
const TURIN2D24TM3_POWER_PINS: PowerPins = PowerPins {
    power_good: 47,    // F7: PWROK_PS_BMC (active high)
    power_button: 123, // P3: PWR_BTN_OUT (active low)
    reset_button: 121, // P1: RST_BTN_OUT (active low)
};
const TURIN2D24TM3_IDLE_HIGH: [usize; 6] = [
    46,  // F6: UID_LED_BTN
    120, // P0: RST_BTN_IN
    122, // P2: PWR_BTN_IN
    124, // P4: NMI_BTN_IN
    150, // S6: CPU0_THERMTRIP
    151, // S7: CPU1_THERMTRIP
];

fn part(address: u8, registers: impl Registers + 'static) -> Box<RegisterSlave<impl Registers>> {
    Box::new(RegisterSlave::new(address, registers))
}

/// Shared AST2600 server board sensor/power/fan surroundings (S8040 and S4056).
pub struct Ast2600Sensors {
    pub power: HostPower,
    pub load: u32,
    pub inlet: u32,
    pub rail_12v: u32,
    thermal: ThermalModel,
    cpu: Reading,
    board: Reading,
    clock: Clock,
    updated_ns: u64,
}

impl Ast2600Sensors {
    /// Fits the Tyan S8040's sensors, GPIOs, and fans around its AST2600 BMC.
    pub fn attach_s8040(soc: &mut Ast2600, clock: Clock) -> Self {
        let sensors = Self::new(S8040_POWER_PINS, 45.0, 225.0, clock);
        let bus = |n: usize| I2cBusId::try_from(n).expect("AST2600 has 16 I2C buses");
        // i2c5: CPU SB-TSI @ 0x4c
        soc.i2c
            .bus(bus(5))
            .attach(part(0x4c, SbTsi(sensors.cpu.clone())));
        // i2c6..9: board I2C muxes per the S8040 OpenBMC device tree
        soc.i2c
            .bus(bus(6))
            .attach_switch(0x71, (0..8).map(|_| I2cBus::new()).collect());
        soc.i2c
            .bus(bus(7))
            .attach_switch(0x72, (0..4).map(|_| I2cBus::new()).collect());
        soc.i2c
            .bus(bus(8))
            .attach_switch(0x72, (0..4).map(|_| I2cBus::new()).collect());
        soc.i2c
            .bus(bus(9))
            .attach_switch(0x71, (0..8).map(|_| I2cBus::new()).collect());
        for pin in S8040_IDLE_HIGH {
            soc.gpio0.set_input(pin, true);
        }
        sensors.attach_common(soc);
        sensors
    }

    /// Fits the MSI S4056's sensors, GPIOs, and fans around its AST2600 BMC.
    pub fn attach_s4056(soc: &mut Ast2600, clock: Clock) -> Self {
        let sensors = Self::new(S4056_POWER_PINS, 60.0, 360.0, clock);
        let bus = |n: usize| I2cBusId::try_from(n).expect("AST2600 has 16 I2C buses");
        // i2c3: PCA9543 @ 0x71
        soc.i2c
            .bus(bus(3))
            .attach_switch(0x71, (0..2).map(|_| I2cBus::new()).collect());
        // i2c4: PCA9546 @ 0x70 (ch3: nested PCA9548 @ 0x71 + PCA9546 @ 0x72)
        let mut ch3 = I2cBus::new();
        ch3.attach_switch(0x71, (0..8).map(|_| I2cBus::new()).collect());
        ch3.attach_switch(0x72, (0..4).map(|_| I2cBus::new()).collect());
        soc.i2c
            .bus(bus(4))
            .attach_switch(0x70, vec![I2cBus::new(), I2cBus::new(), I2cBus::new(), ch3]);
        // i2c6: LM75 @ 0x4b + PCA9548 @ 0x70 (ch1: LM75 @ 0x49, ch6: LM75 @ 0x4a, ch7: LM75 @ 0x4f)
        soc.i2c
            .bus(bus(6))
            .attach(part(0x4b, Tmp75::new(sensors.board.clone())));
        let mut i2c6_mux: Vec<I2cBus> = (0..8).map(|_| I2cBus::new()).collect();
        i2c6_mux[1].attach(part(0x49, Tmp75::new(sensors.board.clone())));
        i2c6_mux[6].attach(part(0x4a, Tmp75::new(sensors.board.clone())));
        i2c6_mux[7].attach(part(0x4f, Tmp75::new(sensors.board.clone())));
        soc.i2c.bus(bus(6)).attach_switch(0x70, i2c6_mux);
        // i2c9: PCA9548 @ 0x71, 0x72, 0x73
        for mux_addr in [0x71, 0x72, 0x73] {
            soc.i2c
                .bus(bus(9))
                .attach_switch(mux_addr, (0..8).map(|_| I2cBus::new()).collect());
        }
        for pin in S4056_IDLE_HIGH {
            soc.gpio0.set_input(pin, true);
        }
        sensors.attach_common(soc);
        sensors
    }

    /// Fits the ASRock Rack TURIN2D24TM3-2L+ sensors, GPIOs, and fans around its AST2600 BMC.
    pub fn attach_turin2d24tm3(soc: &mut Ast2600, clock: Clock) -> Self {
        let sensors = Self::new(TURIN2D24TM3_POWER_PINS, 90.0, 500.0, clock);
        let bus = |n: usize| I2cBusId::try_from(n).expect("AST2600 has 16 I2C buses");
        // i2c1: PCA9548 @ 0x70
        soc.i2c
            .bus(bus(1))
            .attach_switch(0x70, (0..8).map(|_| I2cBus::new()).collect());
        // i2c2: CPU0 SB-TSI @ 0x4c; i2c3: CPU1 SB-TSI @ 0x48
        soc.i2c
            .bus(bus(2))
            .attach(part(0x4c, SbTsi(sensors.cpu.clone())));
        soc.i2c
            .bus(bus(3))
            .attach(part(0x48, SbTsi(sensors.cpu.clone())));
        // i2c10: PCA9548 @ 0x74
        soc.i2c
            .bus(bus(10))
            .attach_switch(0x74, (0..8).map(|_| I2cBus::new()).collect());
        // i2c12: PSU1 @ 0x58, PSU2 @ 0x59 (PMBus)
        for addr in [0x58, 0x59] {
            let psu = BTreeMap::from([
                (0x88, reading(230_000)), // READ_VIN
                (0x8b, reading(12_000)),  // READ_VOUT
                (0x8d, sensors.board.clone()),
                (0x97, reading(120_000)), // READ_PIN
            ]);
            soc.i2c.bus(bus(12)).attach(part(addr, PmBus(psu)));
        }
        for pin in TURIN2D24TM3_IDLE_HIGH {
            soc.gpio0.set_input(pin, true);
        }
        sensors.attach_common(soc);
        sensors
    }

    fn new(pins: PowerPins, idle_watts: f64, tdp_watts: f64, clock: Clock) -> Self {
        Self {
            power: HostPower::new(pins),
            load: 0,
            inlet: 25,
            rail_12v: 12_000,
            thermal: ThermalModel::new(idle_watts, tdp_watts, 38.0),
            cpu: reading(38_000),
            board: reading(28_000),
            updated_ns: clock.now(),
            clock,
        }
    }

    fn attach_common(&self, soc: &mut Ast2600) {
        for &(_, output, max_rpm) in &FANS {
            soc.fans.attach(output, Fan::new(max_rpm));
        }
        self.drive_rails(soc);
    }

    fn drive_rails(&self, soc: &mut Ast2600) {
        let on = self.power.is_on();
        // Standby 3.3V / 5V + VBAT stay up; 12V run rail follows host power.
        soc.adc0.set_input(
            0,
            if on {
                (f64::from(self.rail_12v) / 9.23).round() as u32
            } else {
                0
            },
        );
        soc.adc0.set_input(1, 1370); // 5V standby
        soc.adc0.set_input(2, 1343); // 3.3V standby
        soc.adc1.set_input(7, 1013); // VBAT 3.05V
    }
}

impl BoardSurroundings<Ast2600> for Ast2600Sensors {
    fn tick(&mut self, soc: &mut Ast2600) {
        let now = self.clock.now();
        self.power.tick(soc, now);
        let elapsed = ((now - self.updated_ns) as f64 / 1e9).min(1.0);
        if elapsed < 0.05 {
            return;
        }
        self.updated_ns = now;
        self.drive_rails(soc);
        let airflow = soc.fans.fan(FANS[0].1).map_or(0.0, |fan| {
            f64::from(fan.rpm()) / f64::from(fan.max_rpm.max(1))
        });
        self.thermal
            .step(elapsed, self.power.is_on(), self.load, self.inlet, airflow);
        self.cpu.set((self.thermal.celsius * 1000.0) as i32);
        self.board.set((self.inlet as i32 + 4) * 1000);
    }

    fn power_is_on(&self) -> bool {
        self.power.is_on()
    }

    fn set_power(&mut self, soc: &mut Ast2600, on: bool) {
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

    fn block_fan(&mut self, soc: &mut Ast2600, fan: usize, blocked: bool) {
        if let Some(&(_, output, _)) = FANS.get(fan)
            && let Some(f) = soc.fans.fan(output)
        {
            f.stuck = blocked;
        }
    }

    fn gauges(&mut self, soc: &mut Ast2600) -> Gauges {
        let fans = FANS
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
