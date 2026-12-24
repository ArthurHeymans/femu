//! Parts a server's BMC watches: temperature sensors, power supplies and the
//! EEPROMs and bus switches around them.

use std::cell::Cell;
use std::collections::BTreeMap;
use std::rc::Rc;

use crate::bus::{I2cAbort, I2cSlave};

/// A quantity a part measures, in thousandths of its unit (m°C, mV, mA, mW,
/// thousandths of an RPM). The board keeps a clone and changes it.
pub type Reading = Rc<Cell<i32>>;

pub fn reading(milli: i32) -> Reading {
    Rc::new(Cell::new(milli))
}

/// A part that is read and written as registers behind a command byte.
pub trait Registers {
    /// Byte `index` of the register `command`.
    fn read(&self, command: u8, index: usize) -> u8;

    fn write(&mut self, _command: u8, _index: usize, _byte: u8) {}

    /// See [`I2cSlave::registers`].
    fn registers(&self) -> Vec<u8> {
        Vec::new()
    }

    /// See [`I2cSlave::restore`].
    fn restore(&mut self, _registers: &mut dyn Iterator<Item = u8>) {}
}

/// The bus side of a [`Registers`] part: the first byte written selects the
/// register, and the selection survives into the read that follows.
pub struct RegisterSlave<R> {
    address: u8,
    part: R,
    command: u8,
    selected: bool,
    index: usize,
}

impl<R: Registers> RegisterSlave<R> {
    pub fn new(address: u8, part: R) -> Self {
        Self {
            address,
            part,
            command: 0,
            selected: false,
            index: 0,
        }
    }
}

impl<R: Registers> I2cSlave for RegisterSlave<R> {
    fn address(&self) -> u8 {
        self.address
    }

    fn start(&mut self, is_read: bool, _now_ns: u64) -> Result<u64, I2cAbort> {
        self.index = 0;
        self.selected = is_read;
        Ok(0)
    }

    fn write_byte(&mut self, byte: u8, _now_ns: u64) -> Result<u64, I2cAbort> {
        if self.selected {
            self.part.write(self.command, self.index, byte);
            self.index += 1;
        } else {
            self.command = byte;
            self.selected = true;
        }
        Ok(0)
    }

    fn read_byte(&mut self, _now_ns: u64) -> Result<(u8, u64), I2cAbort> {
        let byte = self.part.read(self.command, self.index);
        self.index += 1;
        Ok((byte, 0))
    }

    fn stop(&mut self, _now_ns: u64) {}

    fn registers(&self) -> Vec<u8> {
        self.part.registers()
    }

    fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        self.part.restore(registers);
    }
}

/// The temperature sensor interface of an AMD processor.
pub struct SbTsi(pub Reading);

impl Registers for SbTsi {
    fn read(&self, command: u8, _index: usize) -> u8 {
        // Eighths of a degree, never negative.
        let eighths = (self.0.get().max(0) / 125).min(0x7ff) as u32;
        match command {
            0x01 => (eighths >> 3) as u8,
            0x10 => ((eighths & 7) << 5) as u8,
            0x04 => 8,    // update rate: 16 Hz
            0x07 => 70,   // high limit
            0xff => 0x04, // revision
            _ => 0,
        }
    }
}

/// A TI TMP75 temperature sensor.
pub struct Tmp75 {
    temperature: Reading,
    config: u8,
    /// T(LOW) and T(HIGH).
    limits: [[u8; 2]; 2],
}

impl Tmp75 {
    pub fn new(temperature: Reading) -> Self {
        Self {
            temperature,
            config: 0,
            limits: [[75, 0], [80, 0]],
        }
    }
}

impl Registers for Tmp75 {
    fn read(&self, command: u8, index: usize) -> u8 {
        match command & 3 {
            0 => {
                // Bits 6:5 of the configuration choose 9 to 12 bits.
                let unused = 7 - u32::from(self.config >> 5 & 3);
                let word = (self.temperature.get() * 256 / 1000) as i16 >> unused << unused;
                word.to_be_bytes()[index & 1]
            }
            1 => self.config,
            limit => self.limits[usize::from(limit) - 2][index & 1],
        }
    }

    fn write(&mut self, command: u8, index: usize, byte: u8) {
        match command & 3 {
            0 => {}
            1 => self.config = byte,
            limit => self.limits[usize::from(limit) - 2][index & 1] = byte,
        }
    }

    fn registers(&self) -> Vec<u8> {
        let [low, high] = self.limits;
        [&[self.config][..], &low, &high].concat()
    }

    fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        let limits = self.limits.as_flattened_mut();
        for (register, saved) in std::iter::once(&mut self.config)
            .chain(limits)
            .zip(registers)
        {
            *register = saved;
        }
    }
}

/// The JC-42.4 sensor of a memory module, 1/16 °C.
pub struct DimmSensor(pub Reading);

impl Registers for DimmSensor {
    fn read(&self, command: u8, index: usize) -> u8 {
        let word: u16 = match command {
            0x00 => 0x00ef,
            0x05 => (self.0.get() * 16 / 1000) as u16 & 0x1fff,
            0x06 => 0x1131, // manufacturer: Atmel
            0x07 => 0x2201,
            _ => 0,
        };
        word.to_be_bytes()[index & 1]
    }
}

/// PMBus command whose value has the exponent of `VOUT_MODE`.
const READ_VOUT: u8 = 0x8b;
/// `VOUT_MODE`: linear, 2^-9 V.
const VOUT_MODE: u16 = 0x17;

/// A PMBus power supply or regulator with its readings by command code.
/// `READ_VOUT` is in the format of `VOUT_MODE`, the others are LINEAR11.
pub struct PmBus(pub BTreeMap<u8, Reading>);

impl Registers for PmBus {
    fn read(&self, command: u8, index: usize) -> u8 {
        let word = match self.0.get(&command) {
            Some(reading) if command == READ_VOUT => (reading.get() * 512 / 1000) as u16,
            Some(reading) => linear11(reading.get()),
            None => match command {
                0x19 => 0x20, // CAPABILITY: 400 kHz, no PEC, no alert
                0x20 => VOUT_MODE,
                0x98 => 0x22,        // PMBUS_REVISION 1.2
                0x78..=0x7e => 0x00, // status: no fault
                _ => 0,
            },
        };
        word.to_le_bytes().get(index).copied().unwrap_or(0)
    }
}

/// `milli` thousandths as LINEAR11: an 11-bit mantissa and a power of two.
fn linear11(milli: i32) -> u16 {
    let mut exponent = -10;
    let mut mantissa = i64::from(milli) * 1024 / 1000;
    while !(-1024..1024).contains(&mantissa) {
        mantissa >>= 1;
        exponent += 1;
    }
    (exponent as u16 & 0x1f) << 11 | mantissa as u16 & 0x7ff
}

/// A 24Cxx EEPROM with 16-bit addresses.
pub struct Eeprom16 {
    address: u8,
    data: Vec<u8>,
    at: usize,
    address_bytes: u8,
}

impl Eeprom16 {
    /// Without `data` every byte reads as erased.
    pub fn new(address: u8, data: Vec<u8>) -> Self {
        Self {
            address,
            data,
            at: 0,
            address_bytes: 0,
        }
    }

    /// The byte at the address counter, which moves on and wraps.
    fn next(&mut self) -> Option<&mut u8> {
        let at = self.at.checked_rem(self.data.len())?;
        self.at = at + 1;
        self.data.get_mut(at)
    }
}

impl I2cSlave for Eeprom16 {
    fn address(&self) -> u8 {
        self.address
    }

    fn start(&mut self, is_read: bool, _now_ns: u64) -> Result<u64, I2cAbort> {
        if !is_read {
            self.address_bytes = 0;
        }
        Ok(0)
    }

    fn write_byte(&mut self, byte: u8, _now_ns: u64) -> Result<u64, I2cAbort> {
        match self.address_bytes {
            0 => self.at = usize::from(byte) << 8,
            1 => self.at |= usize::from(byte),
            _ => {
                if let Some(cell) = self.next() {
                    *cell = byte;
                }
            }
        }
        self.address_bytes = self.address_bytes.saturating_add(1);
        Ok(0)
    }

    fn read_byte(&mut self, _now_ns: u64) -> Result<(u8, u64), I2cAbort> {
        Ok((self.next().copied().unwrap_or(0xff), 0))
    }

    fn stop(&mut self, _now_ns: u64) {}
}

/// Nuvoton NCT7363Y 16-channel I2C PWM/tachometer fan controller.
///
/// Register map matches Linux `drivers/hwmon/nct7363.c`:
/// - `0x48 + ch*2`: `FANINX_HVAL` (`count[12:5]`)
/// - `0x49 + ch*2`: `FANINX_LVAL` (`count[4:0]`), where `RPM = 1_350_000 / count`
/// - `0x90 + ch*2`: `FSCPXDUTY` (0..=255 PWM duty; resets to 0xff = 100%)
pub struct Nct7363 {
    pwms: [Reading; 16],
    rpms: [Reading; 16],
    regs: [u8; 0x100],
}

impl Nct7363 {
    pub fn new() -> (Self, [Reading; 16], [Reading; 16]) {
        let pwms = std::array::from_fn(|_| reading(0xff));
        let rpms = std::array::from_fn(|_| reading(0));
        let dev = Self {
            pwms: pwms.clone(),
            rpms: rpms.clone(),
            regs: [0; 0x100],
        };
        (dev, pwms, rpms)
    }

    fn tach_count(&self, ch: usize) -> u16 {
        let rpm = self.rpms[ch].get();
        if rpm <= 0 {
            0x1fff
        } else {
            (1_350_000u32 / rpm as u32).clamp(1, 0x1fff) as u16
        }
    }
}

impl Registers for Nct7363 {
    fn read(&self, command: u8, index: usize) -> u8 {
        let reg = command.wrapping_add(index as u8);
        match reg {
            0x34..=0x35 => 0, // LSRS: no fan alarm
            0x48..=0x67 => {
                let off = usize::from(reg - 0x48);
                let count = self.tach_count(off / 2);
                if off & 1 == 0 {
                    (count >> 5) as u8
                } else {
                    (count & 0x1f) as u8
                }
            }
            0x90..=0xaf if reg & 1 == 0 => {
                let ch = usize::from(reg - 0x90) / 2;
                self.pwms[ch].get().clamp(0, 255) as u8
            }
            _ => self.regs[usize::from(reg)],
        }
    }

    fn write(&mut self, command: u8, index: usize, byte: u8) {
        let reg = command.wrapping_add(index as u8);
        self.regs[usize::from(reg)] = byte;
        if (0x90..=0xaf).contains(&reg) && (reg & 1 == 0) {
            let ch = usize::from(reg - 0x90) / 2;
            self.pwms[ch].set(i32::from(byte));
        }
    }

    fn registers(&self) -> Vec<u8> {
        let mut out = self.regs.to_vec();
        for p in &self.pwms {
            out.push(p.get().clamp(0, 255) as u8);
        }
        out
    }

    fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        for r in &mut self.regs {
            if let Some(b) = registers.next() {
                *r = b;
            }
        }
        for p in &self.pwms {
            if let Some(b) = registers.next() {
                p.set(i32::from(b));
            }
        }
    }
}

/// Nuvoton NCT7201 (8-ch) / NCT7202 (12-ch) I2C voltage monitor ADC.
///
/// Register map matches Linux `drivers/iio/adc/nct7201.c`:
/// - `0x00..=0x0b`: 16-bit big-endian `VIN(i)`, 13-bit raw code in `[15:3]`,
///   `0.4995 mV` per LSB (`IIO_CHAN_INFO_SCALE = 0.0004995` V).
/// - `0x1e`: `BUSY_STATUS` (0 = ready, powered up).
pub struct Nct7201 {
    channels: Vec<Reading>,
    regs: [u8; 0x40],
}

impl Nct7201 {
    pub fn new(num_channels: usize) -> (Self, Vec<Reading>) {
        let channels: Vec<Reading> = (0..num_channels).map(|_| reading(0)).collect();
        let dev = Self {
            channels: channels.clone(),
            regs: [0; 0x40],
        };
        (dev, channels)
    }
}

impl Registers for Nct7201 {
    fn read(&self, command: u8, index: usize) -> u8 {
        if usize::from(command) < self.channels.len() {
            let mv = f64::from(self.channels[usize::from(command)].get().max(0));
            let raw = (mv / 0.4995).round().clamp(0.0, 8191.0) as u16;
            return (raw << 3).to_be_bytes()[index & 1];
        }
        let reg = command.wrapping_add(index as u8);
        match reg {
            0x0c | 0x1e => 0, // INTERRUPT_STATUS, BUSY_STATUS (ready)
            _ => self.regs.get(usize::from(reg)).copied().unwrap_or(0),
        }
    }

    fn write(&mut self, command: u8, index: usize, byte: u8) {
        let reg = command.wrapping_add(index as u8);
        if reg == 0x10 && (byte & 0x80) != 0 {
            self.regs.fill(0);
            return;
        }
        if let Some(slot) = self.regs.get_mut(usize::from(reg)) {
            *slot = byte;
        }
    }

    fn registers(&self) -> Vec<u8> {
        self.regs.to_vec()
    }

    fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        for r in &mut self.regs {
            if let Some(b) = registers.next() {
                *r = b;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::I2cBus;

    fn word(bus: &mut I2cBus, address: u8, command: u8) -> [u8; 2] {
        bus.start(address, false, 0).unwrap();
        bus.write_byte(address, command, 0).unwrap();
        bus.start(address, true, 0).unwrap();
        let bytes = [(); 2].map(|()| bus.read_byte(address, 0).unwrap().0);
        bus.stop(address, 0);
        bytes
    }

    #[test]
    fn sensors_follow_their_reading() {
        let temperature = reading(61_375);
        let mut bus = I2cBus::new();
        bus.attach(Box::new(RegisterSlave::new(
            0x4c,
            SbTsi(temperature.clone()),
        )));
        bus.attach(Box::new(RegisterSlave::new(
            0x48,
            Tmp75::new(temperature.clone()),
        )));
        assert_eq!(word(&mut bus, 0x4c, 0x01)[0], 61);
        assert_eq!(word(&mut bus, 0x4c, 0x10)[0], 3 << 5);
        // 0.5 °C steps until the driver asks for more.
        assert_eq!(word(&mut bus, 0x48, 0x00), [61, 0]);
        bus.start(0x48, false, 0).unwrap();
        bus.write_byte(0x48, 1, 0).unwrap();
        bus.write_byte(0x48, 0x60, 0).unwrap();
        bus.stop(0x48, 0);
        assert_eq!(word(&mut bus, 0x48, 0x00), [61, 0x60]);
        temperature.set(90_000);
        assert_eq!(word(&mut bus, 0x4c, 0x01)[0], 90);
    }

    #[test]
    fn a_switch_shows_only_the_selected_channel() {
        let mut behind = I2cBus::new();
        behind.attach(Box::new(RegisterSlave::new(
            0x4c,
            Tmp75::new(reading(30_000)),
        )));
        let mut bus = I2cBus::new();
        bus.attach_switch(0x71, vec![I2cBus::new(), behind]);
        assert_eq!(bus.start(0x4c, true, 0), Err(I2cAbort::AddressNack));
        bus.start(0x71, false, 0).unwrap();
        bus.write_byte(0x71, 1 << 1, 0).unwrap();
        // The channel connects at the STOP, not for a repeated START.
        assert_eq!(bus.start(0x4c, true, 0), Err(I2cAbort::AddressNack));
        bus.stop(0x71, 0);
        assert_eq!(word(&mut bus, 0x4c, 0x00), [30, 0]);
        bus.start(0x71, false, 0).unwrap();
        bus.write_byte(0x71, 0, 0).unwrap();
        bus.stop(0x71, 0);
        assert_eq!(bus.start(0x4c, true, 0), Err(I2cAbort::AddressNack));
    }

    /// Values and encodings of the PMBus specification, part II, 7.1.
    #[test]
    fn linear11_keeps_the_value() {
        for milli in [0, 850, 12_000, 47_500, 450_000] {
            let raw = linear11(milli);
            let exponent = (raw as i16) >> 11;
            let mantissa = ((raw << 5) as i16) >> 5;
            let value = f64::from(mantissa) * 2f64.powi(exponent.into()) * 1000.0;
            assert!((value - f64::from(milli)).abs() <= f64::from(milli) / 500.0 + 1.0);
        }
    }

    #[test]
    fn nct7363_reports_tach_and_updates_pwm_duty() {
        let (dev, pwms, rpms) = Nct7363::new();
        rpms[10].set(5_000);
        let mut bus = I2cBus::new();
        bus.attach(Box::new(RegisterSlave::new(0x22, dev)));

        let raw = word(&mut bus, 0x22, 0x48 + 10 * 2);
        let count = (u16::from(raw[0]) << 5) | u16::from(raw[1] & 0x1f);
        assert_eq!(1_350_000 / u32::from(count), 5_000);

        bus.start(0x22, false, 0).unwrap();
        bus.write_byte(0x22, 0x90 + 4 * 2, 0).unwrap();
        bus.write_byte(0x22, 128, 0).unwrap();
        bus.stop(0x22, 0);
        assert_eq!(pwms[4].get(), 128);
    }

    #[test]
    fn nct7201_encodes_millivolts_in_upper_13_bits() {
        let (dev, channels) = Nct7201::new(8);
        channels[2].set(1_250);
        let mut bus = I2cBus::new();
        bus.attach(Box::new(RegisterSlave::new(0x1d, dev)));

        let bytes = word(&mut bus, 0x1d, 0x02);
        let raw = u16::from_be_bytes(bytes) >> 3;
        let mv = (f64::from(raw) * 0.4995).round() as i32;
        assert_eq!(mv, 1_250);
    }
}
