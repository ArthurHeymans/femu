//! TI BQ25700A battery charger on SMB02, 7-bit address 0x09 (NM-B501
//! sheet 69). Register behavior from TI SLUSCQ8A §8.3.9.1 and §8.6. The
//! board uses 10 mΩ sense resistors (PR151, PR156) and a 3-cell setting on
//! CELL_BATPRESZ (PR154, 71.5 kΩ).

use femu_smbus::Slave;
use tock_registers::{LocalRegisterCopy, register_bitfields};

const WATCHDOG_S: [Option<u64>; 4] = [None, Some(5), Some(88), Some(175)];

register_bitfields![u16,
    CHARGE_OPTION0 [
        CHRG_INHIBIT OFFSET(0) NUMBITS(1) [],
        WDTMR_ADJ OFFSET(13) NUMBITS(2) [],
    ],
    CHARGE_STATUS [
        IN_FAST_CHARGE OFFSET(10) NUMBITS(1) [],
        AC_STAT OFFSET(15) NUMBITS(1) [],
    ],
    ADC_IBAT [
        IDCHG OFFSET(0) NUMBITS(7) [],
        ICHG OFFSET(8) NUMBITS(7) [],
    ]
];

/// SLUSCQ8A Table 6 register file. Unlisted commands NACK.
#[derive(Clone, Debug)]
pub(crate) struct Bq25700a {
    option0: u16,
    charge_current: u16,
    max_charge_voltage: u16,
    option1: u16,
    option2: u16,
    option3: u16,
    prochot0: u16,
    prochot1: u16,
    adc_option: u16,
    otg_voltage: u16,
    otg_current: u16,
    input_voltage: u16,
    min_system_voltage: u16,
    iin_host: u16,
    /// Last write of 0x12[14:13], 0x14 or 0x15 (§8.3.9.1).
    watchdog_from_ns: u64,
    /// AC adapter present on VBUS: CHRG_OK and ChargerStatus bit 15.
    ac: bool,
    /// Times the watchdog cleared a nonzero ChargeCurrent.
    watchdog_expiries: u32,
    readings: Readings,
    now_ns: u64,
    /// Opt-in trace of accepted write words as `(ns, cmd, value)`.
    record_history: bool,
    writes: Vec<(u64, u8, u16)>,
}

/// What a test can observe of the charger.
#[derive(Clone, Debug)]
pub struct ChargerView {
    pub charge_option0: u16,
    pub charge_ma: u32,
    pub max_charge_mv: u32,
    pub watchdog_expiries: u32,
    pub writes: Vec<(u64, u8, u16)>,
}

pub(crate) const CHARGER_ADDR8: u8 = 0x12;
/// §8.6.6.1: 3.3 A at POR and after the adapter is removed.
const IIN_HOST_DEFAULT: u16 = 0x4100;
/// §8.6.4 POR value for the 3-cell strap.
const MAX_CHARGE_VOLTAGE_3S: u16 = 12_592;

/// Electrical state the charger's ADC and status registers report.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Readings {
    pub battery_mv: u32,
    /// Positive while charging, negative while discharging.
    pub battery_ma: i32,
}

fn adc_field(val: u32, offset: u32, lsb: u32, max_field: u16) -> u16 {
    let steps = val.saturating_sub(offset) / lsb;
    u16::try_from(steps).unwrap_or(max_field).min(max_field)
}

impl Default for Bq25700a {
    fn default() -> Self {
        Self {
            option0: 0xe20e,
            charge_current: 0,
            max_charge_voltage: MAX_CHARGE_VOLTAGE_3S,
            option1: 0x0211,
            option2: 0x02b7,
            option3: 0,
            prochot0: 0x4a54,
            prochot1: 0x8120,
            adc_option: 0x2000,
            otg_voltage: 0,
            otg_current: 0,
            input_voltage: 0,
            min_system_voltage: 0x2400,
            iin_host: IIN_HOST_DEFAULT,
            watchdog_from_ns: 0,
            ac: true,
            watchdog_expiries: 0,
            readings: Readings::default(),
            now_ns: 0,
            record_history: false,
            writes: Vec::new(),
        }
    }
}

impl Bq25700a {
    pub fn supports(cmd: u8) -> bool {
        matches!(cmd, 0x12 | 0x14 | 0x15 | 0x20..=0x26 | 0x30..=0x35 | 0x3b..=0x3f | 0xfe | 0xff)
    }

    pub fn enable_history(&mut self) {
        self.record_history = true;
    }

    pub fn set_readings(&mut self, readings: Readings) {
        self.readings = readings;
    }

    pub fn set_now(&mut self, now_ns: u64) {
        self.now_ns = now_ns;
    }

    pub fn read(&self, cmd: u8, r: Readings) -> Option<u16> {
        Some(match cmd {
            0x12 => self.option0,
            0x14 => self.charge_current,
            0x15 => self.max_charge_voltage,
            0x20 => {
                let charging = self.charge_ma() > 0 && r.battery_ma > 0;
                (CHARGE_STATUS::AC_STAT.val(u16::from(self.ac))
                    + CHARGE_STATUS::IN_FAST_CHARGE.val(u16::from(charging)))
                .value
            }
            0x21 => 0,
            0x22 => self.iin_host & 0x7f00,
            // Real conversions need ADCOption; report what the plant holds.
            0x24 => {
                // §8.6.10: two 7-bit fields, ICHG in 14:8 and IDCHG in 6:0.
                let ichg = adc_field(r.battery_ma.max(0).unsigned_abs(), 0, 64, 0x7f);
                let idchg = adc_field(r.battery_ma.min(0).unsigned_abs(), 0, 256, 0x7f);
                (ADC_IBAT::ICHG.val(ichg) + ADC_IBAT::IDCHG.val(idchg)).value
            }
            0x26 => adc_field(r.battery_mv, 2880, 64, 0xff),
            0x23 | 0x25 => 0,
            0x30 => self.option1,
            0x31 => self.option2,
            0x32 => self.option3,
            0x33 => self.prochot0,
            0x34 => self.prochot1,
            0x35 => self.adc_option,
            0x3b => self.otg_voltage,
            0x3c => self.otg_current,
            0x3d => self.input_voltage,
            0x3e => self.min_system_voltage,
            0x3f => self.iin_host,
            0xfe => 0x0040,
            0xff => 0x0079,
            _ => return None,
        })
    }

    pub fn write(&mut self, cmd: u8, value: u16, now_ns: u64) -> bool {
        let accepted = self.store(cmd, value, now_ns);
        if accepted && self.record_history {
            self.writes.push((now_ns, cmd, value));
        }
        accepted
    }

    pub fn view(&self) -> ChargerView {
        ChargerView {
            charge_option0: self.option0,
            charge_ma: self.charge_ma(),
            max_charge_mv: self.max_charge_mv(),
            watchdog_expiries: self.watchdog_expiries,
            writes: self.writes.clone(),
        }
    }

    fn store(&mut self, cmd: u8, value: u16, now_ns: u64) -> bool {
        let reg = match cmd {
            0x12 => {
                let prev = LocalRegisterCopy::<u16, CHARGE_OPTION0::Register>::new(self.option0);
                let next = LocalRegisterCopy::<u16, CHARGE_OPTION0::Register>::new(value);
                if next.read(CHARGE_OPTION0::WDTMR_ADJ) != prev.read(CHARGE_OPTION0::WDTMR_ADJ) {
                    self.watchdog_from_ns = now_ns;
                }
                &mut self.option0
            }
            0x14 => {
                self.watchdog_from_ns = now_ns;
                self.charge_current = value & 0x1fc0;
                return true;
            }
            // §8.6.4: zero restores the strapped default and stops charging;
            // values outside 1.024-19.2 V or with bit 15 set are ignored.
            0x15 => {
                self.watchdog_from_ns = now_ns;
                match value & 0x7ff0 {
                    0 if value & 0x8000 == 0 => {
                        self.max_charge_voltage = MAX_CHARGE_VOLTAGE_3S;
                        self.charge_current = 0;
                    }
                    mv if value & 0x8000 == 0 && (1024..=19_200).contains(&mv) => {
                        self.max_charge_voltage = mv;
                    }
                    _ => {}
                }
                return true;
            }
            // §8.6.5: bits 13:8, 1.024-16.128 V, other writes ignored.
            0x3e => {
                if (1024..=16_128).contains(&(value & 0x3f00)) {
                    self.min_system_voltage = value & 0x3f00;
                }
                return true;
            }
            0x30 => &mut self.option1,
            0x31 => &mut self.option2,
            0x32 => &mut self.option3,
            0x33 => &mut self.prochot0,
            0x34 => &mut self.prochot1,
            0x35 => &mut self.adc_option,
            0x3b => &mut self.otg_voltage,
            0x3c => &mut self.otg_current,
            0x3d => &mut self.input_voltage,
            0x3f => &mut self.iin_host,
            _ => return false,
        };
        *reg = value;
        true
    }

    /// §8.3.9.1: without a write of 0x14 or 0x15 inside the period,
    /// ChargeCurrent resets to zero and every other register is kept.
    /// §8.6.3: CHRG_OK low (adapter removed) also clears it, and §8.6.6.1
    /// puts IIN_HOST back to its default.
    pub fn tick(&mut self, now_ns: u64, ac: bool) {
        self.now_ns = now_ns;
        self.ac = ac;
        if !ac {
            self.charge_current = 0;
            self.iin_host = IIN_HOST_DEFAULT;
        }
        if self.watchdog_deadline().is_some_and(|d| now_ns >= d) {
            self.charge_current = 0;
            self.watchdog_expiries += 1;
        }
    }

    /// When the watchdog would clear a nonzero ChargeCurrent.
    pub fn watchdog_deadline(&self) -> Option<u64> {
        let opt = LocalRegisterCopy::<u16, CHARGE_OPTION0::Register>::new(self.option0);
        let period = WATCHDOG_S[usize::from(opt.read(CHARGE_OPTION0::WDTMR_ADJ))]?;
        (self.charge_current != 0).then(|| self.watchdog_from_ns + period * crate::NS_PER_SEC)
    }

    /// Programmed fast-charge current. ChargeOption0 bit 0 is CHRG_INHIBIT.
    pub fn charge_ma(&self) -> u32 {
        let opt = LocalRegisterCopy::<u16, CHARGE_OPTION0::Register>::new(self.option0);
        if !self.ac || opt.is_set(CHARGE_OPTION0::CHRG_INHIBIT) {
            0
        } else {
            u32::from(self.charge_current)
        }
    }

    pub fn max_charge_mv(&self) -> u32 {
        u32::from(self.max_charge_voltage)
    }
}

impl Slave for Bq25700a {
    fn read_word_data(&mut self, command: u8) -> Option<u16> {
        self.read(command, self.readings)
    }

    fn write_word_data(&mut self, command: u8, value: u16) -> bool {
        self.write(command, value, self.now_ns)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn watchdog_and_adapter_loss_stop_charging() {
        let mut c = Bq25700a::default();
        assert_eq!(c.read(0xff, Readings::default()), Some(0x79));
        assert!(c.write(0x14, 0x0800, 0)); // 2048 mA
        c.tick(174_000_000_000, true);
        assert_eq!(c.charge_ma(), 2048);
        c.tick(175_000_000_000, true);
        assert_eq!(c.charge_ma(), 0);
        assert!(c.write(0x14, 0x0800, 175_000_000_000));
        c.tick(175_000_000_001, false);
        assert_eq!(c.read(0x14, Readings::default()), Some(0));
        assert!(!c.write(0xfe, 0, 0));
        // Zero voltage restores the default and stops an armed charge.
        assert!(c.write(0x15, 8_400, 200_000_000_000));
        assert!(c.write(0x14, 0x0800, 200_000_000_000));
        assert!(c.write(0x15, 0x8000 | 8_400, 200_000_000_000));
        assert_eq!(c.max_charge_mv(), 8_400);
        assert!(c.write(0x15, 0, 200_000_000_000));
        assert_eq!((c.max_charge_mv(), c.charge_ma()), (12_592, 0));
    }
}
