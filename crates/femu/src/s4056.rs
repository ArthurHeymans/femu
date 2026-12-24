//! The MSI S4056 (MS-S378) around its AST2600: what its OpenBMC device tree and
//! entity-manager configuration say is on the board.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use femu_aspeed::ast2600::Ast2600;
use femu_aspeed::i2c::I2cBusId;
use femu_bus::Clock;
use femu_i2c::I2cBus;
use femu_i2c::nuvoton::{FanChip, Nct720x, Nct7363, WiredFan};
use femu_i2c::server::{Eeprom16, PmBus, Reading, RegisterSlave, Registers, Tmp75, reading};

use crate::board::{BoardSurroundings, FanGauge, Gauges, HostPower, PowerPins, ThermalModel};

const POWER_PINS: PowerPins = PowerPins {
    power_good: 52,    // G4: BMC_PS_PWROK (active high)
    power_button: 69,  // I5: SIO_PWR_BTN_OUT (active low)
    reset_button: 121, // P1: RST_BTN_OUT (active low)
};
/// Buttons and signals that are high when nothing happens.
const IDLE_HIGH: [usize; 6] = [
    70,  // I6: SIO_PWR_BTN_IN
    117, // O5: FM_BIOS_POST_CMPLT
    118, // O6: FP_NMI_BTN
    120, // P0: RST_BTN_IN
    122, // P2: PWR_BTN_IN
    132, // Q4: FP_ID_BTN
];

const FAN_NAMES: [&str; 8] = [
    "FAN1", "FAN2", "FAN3", "FAN4", "FAN5", "FAN6", "FAN7", "FAN8",
];
/// PWM output and tachometer input of the four fans on each fan chip.
const FAN_WIRES: [(usize, usize); 4] = [(0, 10), (4, 14), (8, 2), (12, 6)];
const FAN_RPM: u32 = 9_000;

/// Which of the board's supplies a rail follows.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Rail {
    Standby,
    Main,
    /// 12 V standby, which the user can change.
    Input,
}

/// Millivolts at the pin of each monitor input, after the board's divider.
const RAILS: [(Rail, i32); 15] = [
    (Rail::Main, 1_050),    // PVDDCR_CPU0
    (Rail::Main, 950),      // PVDDCR_SOC
    (Rail::Main, 1_050),    // PVDDCR_CPU1
    (Rail::Main, 1_100),    // PVDDIO_P0
    (Rail::Main, 1_100),    // PVDD11_S3_P0
    (Rail::Standby, 1_800), // PVDD18_S5_P0
    (Rail::Standby, 1_886), // PVDD33_S5: 3.3 V
    (Rail::Standby, 1_800), // P1V8_AUX
    (Rail::Input, 1_920),   // P12V_AUX: 12 V
    (Rail::Standby, 1_886), // P3V3_AUX: 3.3 V
    (Rail::Standby, 1_702), // P5V_AUX: 5 V
    (Rail::Standby, 1_000), // P1V0_AUX
    (Rail::Main, 1_886),    // P3V3: 3.3 V
    (Rail::Main, 1_702),    // P5V: 5 V
    (Rail::Standby, 1_017), // P3V_BAT: 3.05 V
];
/// The first inputs are on the NCT7202, the rest on the NCT7201.
const NCT7202_INPUTS: usize = 12;

/// The model with twelve NVMe bays. The host lays out its PCIe lanes by it.
const PART_NUMBER: &str = "S4056X271RAU12";

/// Thermal resistance of an SP5 heat sink over the one of [`ThermalModel`].
const HEAT_SINK: f64 = 0.3;
/// Watts of the processor at rest and under full load.
const CPU_WATTS: [f64; 2] = [60.0, 360.0];
/// Watts the board takes besides its processor.
const STANDBY_WATTS: f64 = 18.0;
const BOARD_WATTS: f64 = 70.0;

fn part(address: u8, registers: impl Registers + 'static) -> Box<RegisterSlave<impl Registers>> {
    Box::new(RegisterSlave::new(address, registers))
}

fn empty(channels: usize) -> Vec<I2cBus> {
    (0..channels).map(|_| I2cBus::new()).collect()
}

/// What a power supply measures.
struct Supply {
    volts_in: Reading,
    amps_in: Reading,
    watts_in: Reading,
    amps_out: Reading,
    watts_out: Reading,
    celsius: [Reading; 2],
}

impl Supply {
    fn new() -> Self {
        Self {
            volts_in: reading(230_000),
            amps_in: reading(0),
            watts_in: reading(0),
            amps_out: reading(0),
            watts_out: reading(0),
            celsius: [reading(30_000), reading(34_000)],
        }
    }

    fn part(&self, address: u8) -> Box<RegisterSlave<impl Registers + use<>>> {
        part(
            address,
            PmBus(BTreeMap::from([
                (0x88, self.volts_in.clone()),
                (0x89, self.amps_in.clone()),
                (0x8b, reading(12_050)), // READ_VOUT
                (0x8c, self.amps_out.clone()),
                (0x8d, self.celsius[0].clone()),
                (0x8e, self.celsius[1].clone()),
                (0x90, reading(7_200_000)), // READ_FAN_SPEED_1
                (0x96, self.watts_out.clone()),
                (0x97, self.watts_in.clone()),
            ])),
        )
    }

    fn deliver(&self, watts: f64, inlet: f64) {
        const EFFICIENCY: f64 = 0.94;
        let milli = |value: f64| (value * 1000.0) as i32;
        self.watts_out.set(milli(watts));
        self.amps_out.set(milli(watts / 12.05));
        self.watts_in.set(milli(watts / EFFICIENCY));
        self.amps_in.set(milli(watts / EFFICIENCY / 230.0));
        self.celsius[0].set(milli(inlet + 5.0 + watts / 40.0));
        self.celsius[1].set(milli(inlet + 9.0 + watts / 25.0));
    }
}

/// A type/length byte and its text, padded by the caller.
fn fru_text(area: &mut Vec<u8>, text: &str) {
    area.push(0xc0 | text.len() as u8);
    area.extend_from_slice(text.as_bytes());
}

/// Ends an IPMI FRU area: end marker, padding, length and checksum.
fn fru_area(mut area: Vec<u8>) -> Vec<u8> {
    area.push(0xc1);
    while area.len() % 8 != 7 {
        area.push(0);
    }
    area[1] = (area.len() / 8 + 1) as u8;
    area.push(checksum(&area));
    area
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |sum, byte| sum.wrapping_sub(*byte))
}

/// The board's identity in IPMI FRU format, by which OpenBMC picks its
/// configuration.
fn identity() -> Vec<u8> {
    // Format version, length (filled in later), English, then for the board
    // area three bytes of date.
    let mut board = vec![1, 0, 25, 0, 0, 0];
    for text in ["MSI", "MS-S378", "EMULATED-0001", "MS-S378"] {
        fru_text(&mut board, text);
    }
    fru_text(&mut board, ""); // FRU file
    let mut product = vec![1, 0, 25];
    for text in ["MSI", "CX271-S4056", PART_NUMBER, "1.0", "EMULATED-0001"] {
        fru_text(&mut product, text);
    }
    let (board, product) = (fru_area(board), fru_area(product));
    let mut header = vec![1, 0, 0, 1, (1 + board.len() / 8) as u8, 0, 0];
    header.push(checksum(&header));
    [header, board, product].concat()
}

/// An EEPROM image of 32 KiB that starts with `data`.
fn eeprom(mut data: Vec<u8>) -> Vec<u8> {
    data.resize(32 * 1024, 0xff);
    data
}

/// Everything on the S4056 its BMC measures or switches.
pub struct S4056Board {
    power: HostPower,
    load: u32,
    inlet: u32,
    rail_12v: u32,
    thermal: ThermalModel,
    fans: [Rc<RefCell<FanChip>>; 2],
    supplies: [Supply; 2],
    rails: Vec<Reading>,
    /// Front, near the processor, near the slots, rear.
    air: [Reading; 4],
    clock: Clock,
    updated_ns: u64,
}

impl S4056Board {
    pub fn attach(soc: &mut Ast2600, clock: Clock) -> Self {
        let board = Self {
            power: HostPower::new(POWER_PINS),
            load: 0,
            inlet: 25,
            rail_12v: 12_000,
            thermal: ThermalModel::new(CPU_WATTS[0] * HEAT_SINK, CPU_WATTS[1] * HEAT_SINK, 30.0),
            fans: std::array::from_fn(|_| {
                Rc::new(RefCell::new(FanChip::new(
                    FAN_WIRES
                        .map(|(output, input)| WiredFan::new(output, input, FAN_RPM))
                        .to_vec(),
                )))
            }),
            supplies: [Supply::new(), Supply::new()],
            rails: RAILS.map(|(_, milli)| reading(milli)).to_vec(),
            air: std::array::from_fn(|_| reading(28_000)),
            updated_ns: clock.now(),
            clock,
        };
        let id = |n: usize| I2cBusId::try_from(n).expect("the AST2600 has 16 I2C buses");

        soc.i2c.bus(id(3)).attach_switch(0x71, empty(2));

        let mut slots = empty(4);
        slots[3].attach_switch(0x71, empty(8));
        slots[3].attach_switch(0x72, empty(4));
        soc.i2c.bus(id(4)).attach_switch(0x70, slots);

        let mut monitors = empty(8);
        monitors[1].attach(part(0x49, Tmp75::new(board.air[1].clone())));
        let (first, rest) = board.rails.split_at(NCT7202_INPUTS);
        monitors[2].attach(part(0x1e, Nct720x::new(first.to_vec())));
        monitors[2].attach(part(0x1d, Nct720x::new(rest.to_vec())));
        let mut fan_buses = empty(4);
        for (address, chip) in [0x22, 0x23].into_iter().zip(&board.fans) {
            fan_buses[1].attach(part(address, Nct7363(chip.clone())));
        }
        monitors[4].attach_switch(0x74, fan_buses);
        monitors[6].attach(part(0x4a, Tmp75::new(board.air[2].clone())));
        monitors[7].attach(part(0x4f, Tmp75::new(board.air[3].clone())));
        let bus = soc.i2c.bus(id(6));
        bus.attach(part(0x4b, Tmp75::new(board.air[0].clone())));
        bus.attach_switch(0x70, monitors);

        for (address, supply) in [0x58, 0x59].into_iter().zip(&board.supplies) {
            soc.i2c.bus(id(7)).attach(supply.part(address));
        }
        for address in [0x71, 0x72, 0x73] {
            soc.i2c.bus(id(9)).attach_switch(address, empty(8));
        }

        let mut macs = vec![0xff; 0x608];
        macs.extend([0x02, 0x40, 0x56, 0, 0, 1]);
        macs.resize(0x618, 0xff);
        macs.extend([0x02, 0x40, 0x56, 0, 0, 2]);
        let bus = soc.i2c.bus(id(14));
        bus.attach(Box::new(Eeprom16::new(0x50, eeprom(identity()))));
        bus.attach(Box::new(Eeprom16::new(0x52, eeprom(macs))));

        for pin in IDLE_HIGH {
            soc.gpio0.set_input(pin, true);
        }
        board.drive_rails();
        board
    }

    fn drive_rails(&self) {
        for (pin, (rail, milli)) in self.rails.iter().zip(RAILS) {
            pin.set(match rail {
                Rail::Main if !self.power.is_on() => 0,
                Rail::Input => milli * self.rail_12v as i32 / 12_000,
                _ => milli,
            });
        }
    }

    fn fan(&self, fan: usize) -> Option<(&Rc<RefCell<FanChip>>, usize)> {
        let per_chip = FAN_WIRES.len();
        Some((self.fans.get(fan / per_chip)?, fan % per_chip))
    }

    /// Mean speed of the fans over their top speed.
    fn airflow(&self) -> f64 {
        let rpm: u32 = self
            .fans
            .iter()
            .flat_map(|chip| chip.borrow().fans.clone())
            .map(|fan| fan.rpm())
            .sum();
        f64::from(rpm) / f64::from(FAN_RPM * FAN_NAMES.len() as u32)
    }
}

impl BoardSurroundings<Ast2600> for S4056Board {
    fn tick(&mut self, soc: &mut Ast2600) {
        let now = self.clock.now();
        self.power.tick(soc, now);
        let elapsed = (now - self.updated_ns) as f64 / 1e9;
        if elapsed < 0.05 {
            return;
        }
        self.updated_ns = now;
        self.drive_rails();
        let on = self.power.is_on();
        for chip in &self.fans {
            chip.borrow_mut().turn(elapsed, on);
        }
        let airflow = self.airflow();
        let cpu = self
            .thermal
            .step(elapsed, on, self.load, self.inlet, airflow)
            / HEAT_SINK;
        let watts = STANDBY_WATTS + if on { BOARD_WATTS + cpu } else { 0.0 };
        let inlet = f64::from(self.inlet);
        for supply in &self.supplies {
            supply.deliver(watts / 2.0, inlet);
        }
        // The air warms up on its way past the processor.
        let warmed = (watts / 30.0 / airflow.max(0.2)).min(45.0);
        for (sensor, share) in self.air.iter().zip([0.1, 0.5, 0.7, 1.0]) {
            sensor.set(((inlet + 2.0 + warmed * share) * 1000.0) as i32);
        }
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
        self.rail_12v = millivolts.min(20_000);
    }

    fn block_fan(&mut self, _soc: &mut Ast2600, fan: usize, blocked: bool) {
        if let Some((chip, index)) = self.fan(fan) {
            chip.borrow_mut().fans[index].stuck = blocked;
        }
    }

    fn gauges(&mut self, _soc: &mut Ast2600) -> Gauges {
        let fans = FAN_NAMES
            .iter()
            .enumerate()
            .filter_map(|(number, &name)| {
                let (chip, index) = self.fan(number)?;
                let chip = chip.borrow();
                let fan = chip.fans[index];
                Some(FanGauge {
                    name,
                    duty: chip.duty(fan.output),
                    rpm: fan.rpm(),
                })
            })
            .collect();
        Gauges {
            cpu_celsius: self.thermal.celsius,
            fans,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_identity_is_a_valid_fru() {
        let fru = identity();
        assert_eq!(checksum(&fru[..8]), 0);
        for area in [3, 4] {
            let start = usize::from(fru[area]) * 8;
            let length = usize::from(fru[start + 1]) * 8;
            assert_eq!(checksum(&fru[start..start + length]), 0);
        }
        assert!(fru.windows(5).any(|text| text == b"CX271"));
    }
}
