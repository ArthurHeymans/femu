//! MC146818-compatible CMOS RAM and real-time clock at ports 70h/71h (and
//! extended bank 72h/73h).

use femu_bus::{Clock, Device, Width};

const SECOND_NS: u64 = 1_000_000_000;
/// MC146818: UIP rises 244 us before an update cycle, which takes 1984 us.
const UPDATE_IN_PROGRESS_NS: u64 = 244_000 + 1_984_000;

const SECONDS: usize = 0x00;
const MINUTES: usize = 0x02;
const HOURS: usize = 0x04;
const WEEKDAY: usize = 0x06;
const DAY: usize = 0x07;
const MONTH: usize = 0x08;
const YEAR: usize = 0x09;
const STATUS_A: usize = 0x0a;
const STATUS_B: usize = 0x0b;

const STATUS_A_UIP: u8 = 1 << 7;
/// Divider select values 11x hold the divider in reset.
const STATUS_A_DIVIDER_RESET: u8 = 0b110 << 4;
/// Halts the update cycle while software sets the time.
const STATUS_B_SET: u8 = 1 << 7;
/// Registers are binary instead of BCD.
const STATUS_B_BINARY: u8 = 1 << 2;
const STATUS_B_24_HOUR: u8 = 1 << 1;
/// PM flag of the hours register in 12-hour mode.
const HOURS_PM: u8 = 1 << 7;

pub struct Cmos {
    index: u8,
    ext_index: u8,
    ram: [u8; 256],
    clock: Clock,
    /// When the time registers last ticked.
    ticked_at: u64,
}

impl Cmos {
    /// Offset added to direct MMIO register indices (`0x00..=0xff`) when
    /// dispatching FCH `CMOSRAM` (`0xfed8_0700..0xfed8_0800`) through [`Device`].
    pub const MMIO_OFFSET: u64 = 0x100;

    pub fn new(clock: Clock) -> Self {
        let mut ram = [0u8; 256];
        // Valid BCD RTC date/time (2026-08-01 12:00:00, Saturday) so modern
        // UEFI/BIOS POST does not halt with an invalid/pre-build RTC date error.
        ram[HOURS] = 0x12;
        ram[WEEKDAY] = 0x07;
        ram[DAY] = 0x01;
        ram[MONTH] = 0x08;
        ram[YEAR] = 0x26;
        ram[0x32] = 0x20; // century (20xx)
        ram[0x48] = 0x20; // AMD FCH AltCentury (20xx)
        // 32.768 kHz time base.
        ram[STATUS_A] = 0x26;
        ram[STATUS_B] = STATUS_B_24_HOUR;
        // Status register D: valid RAM and time (VRT=1).
        ram[0x0d] = 0x80;
        Self {
            index: 0,
            ext_index: 0,
            ram,
            ticked_at: clock.now(),
            clock,
        }
    }

    /// Initializes CMOS RAM from a 256-byte image (e.g. board factory defaults).
    pub fn load(&mut self, image: &[u8; 256]) {
        self.ram = *image;
        self.ticked_at = self.clock.now();
    }

    /// Returns the current 256-byte CMOS NVRAM contents.
    pub fn dump(&mut self) -> &[u8; 256] {
        self.update();
        &self.ram
    }

    fn stopped(&self) -> bool {
        self.ram[STATUS_B] & STATUS_B_SET != 0
            || self.ram[STATUS_A] & STATUS_A_DIVIDER_RESET == STATUS_A_DIVIDER_RESET
    }

    /// Runs the update cycles since the last access.
    fn update(&mut self) {
        let now = self.clock.now();
        if self.stopped() {
            self.ticked_at = now;
            return;
        }
        let seconds = (now - self.ticked_at) / SECOND_NS;
        self.ticked_at += seconds * SECOND_NS;
        for _ in 0..seconds {
            self.tick();
        }
    }

    fn tick(&mut self) {
        if !self.roll(SECONDS, 0, 59) || !self.roll(MINUTES, 0, 59) || !self.roll_hours() {
            return;
        }
        self.roll(WEEKDAY, 1, 7);
        let days = match (self.get(MONTH), self.get(YEAR)) {
            (2, year) if year.is_multiple_of(4) => 29,
            (2, _) => 28,
            (4 | 6 | 9 | 11, _) => 30,
            _ => 31,
        };
        if self.roll(DAY, 1, days) && self.roll(MONTH, 1, 12) {
            self.roll(YEAR, 0, 99);
        }
    }

    /// Increments a time register. True when it wrapped from `last` to `first`.
    fn roll(&mut self, reg: usize, first: u8, last: u8) -> bool {
        let value = self.get(reg);
        let wraps = value >= last;
        self.set(reg, if wraps { first } else { value + 1 });
        wraps
    }

    /// Increments the hours. True at midnight.
    fn roll_hours(&mut self) -> bool {
        if self.ram[STATUS_B] & STATUS_B_24_HOUR != 0 {
            return self.roll(HOURS, 0, 23);
        }
        let pm = self.ram[HOURS] & HOURS_PM;
        self.ram[HOURS] &= !HOURS_PM;
        self.roll(HOURS, 1, 12);
        // 11 turns into 12 of the other half of the day.
        let half_over = self.get(HOURS) == 12;
        self.ram[HOURS] |= if half_over { pm ^ HOURS_PM } else { pm };
        half_over && pm != 0
    }

    fn get(&self, reg: usize) -> u8 {
        let raw = self.ram[reg];
        if self.ram[STATUS_B] & STATUS_B_BINARY != 0 {
            raw
        } else {
            (raw >> 4) * 10 + (raw & 0x0f)
        }
    }

    fn set(&mut self, reg: usize, value: u8) {
        self.ram[reg] = if self.ram[STATUS_B] & STATUS_B_BINARY != 0 {
            value
        } else {
            ((value / 10) << 4) | (value % 10)
        };
    }

    /// Reads a single CMOS register (`0x00..=0xff`).
    pub fn read_reg(&mut self, reg: u8) -> u8 {
        self.update();
        let value = self.ram[usize::from(reg)];
        if usize::from(reg) != STATUS_A {
            return value;
        }
        let updating = !self.stopped()
            && self.clock.now() - self.ticked_at >= SECOND_NS - UPDATE_IN_PROGRESS_NS;
        (value & !STATUS_A_UIP) | if updating { STATUS_A_UIP } else { 0 }
    }

    /// Writes a single CMOS register (`0x00..=0xff`); status registers `0x0c`/`0x0d` are read-only.
    pub fn write_reg(&mut self, reg: u8, value: u8) {
        self.update();
        if reg != 0x0c && reg != 0x0d {
            self.ram[usize::from(reg)] = value;
        }
    }
}

impl Device for Cmos {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if (Self::MMIO_OFFSET..Self::MMIO_OFFSET + 0x100).contains(&offset) {
            let base = offset - Self::MMIO_OFFSET;
            let mut out = 0u64;
            for i in 0..width.bytes() {
                if base + i < 0x100 {
                    out |= u64::from(self.read_reg((base + i) as u8)) << (i * 8);
                }
            }
            return out;
        }
        match offset {
            0 => u64::from(self.index),
            1 => u64::from(self.read_reg(self.index & 0x7f)),
            2 => u64::from(self.ext_index),
            3 => u64::from(self.read_reg(0x80 | (self.ext_index & 0x7f))),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if (Self::MMIO_OFFSET..Self::MMIO_OFFSET + 0x100).contains(&offset) {
            let base = offset - Self::MMIO_OFFSET;
            for i in 0..width.bytes() {
                if base + i < 0x100 {
                    let byte = ((value >> (i * 8)) & 0xff) as u8;
                    self.write_reg((base + i) as u8, byte);
                }
            }
            return;
        }
        let byte = value as u8;
        match offset {
            0 => self.index = byte,
            1 => self.write_reg(self.index & 0x7f, byte),
            2 => self.ext_index = byte,
            3 => self.write_reg(0x80 | (self.ext_index & 0x7f), byte),
            _ => {}
        }
    }

    fn reset(&mut self) {
        // CMOS NVRAM is battery-backed; platform reset only clears index latches.
        self.index = 0;
        self.ext_index = 0;
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("index".into()),
            1 => Some(format!("reg[{:#04x}]", self.index & 0x7f)),
            2 => Some("ext_index".into()),
            3 => Some(format!("ext[{:#04x}]", self.ext_index & 0x7f)),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cmos_stores_nvram_and_keeps_vrt_read_only() {
        let mut cmos = Cmos::new(Clock::new());
        cmos.write(0, Width::B1, 0x0d);
        assert_eq!(cmos.read(1, Width::B1), 0x80);
        cmos.write(1, Width::B1, 0x00);
        assert_eq!(cmos.read(1, Width::B1), 0x80);

        cmos.write(0, Width::B1, 0x80 | 0x38); // NMI disable bit masked off
        cmos.write(1, Width::B1, 0x5a);
        cmos.write(0, Width::B1, 0x38);
        assert_eq!(cmos.read(1, Width::B1), 0x5a);
    }

    #[test]
    fn seconds_advance_without_reads_of_status_a() {
        let clock = Clock::new();
        let mut cmos = Cmos::new(clock.clone());
        clock.advance(3 * SECOND_NS);
        assert_eq!(cmos.read_reg(0x00), 0x03);
    }

    #[test]
    fn divider_reset_stops_the_clock() {
        let clock = Clock::new();
        let mut cmos = Cmos::new(clock.clone());
        cmos.write_reg(0x0a, 0x66);
        clock.advance(3 * SECOND_NS - 1);
        assert_eq!((cmos.read_reg(0x00), cmos.read_reg(0x0a)), (0, 0x66));
        cmos.write_reg(0x0a, 0x26);
        clock.advance(SECOND_NS);
        assert_eq!(cmos.read_reg(0x00), 1);
    }

    #[test]
    fn new_year_rolls_every_register_after_uip() {
        let clock = Clock::new();
        let mut cmos = Cmos::new(clock.clone());
        cmos.write_reg(0x0b, 0x82); // SET, 24-hour BCD
        for (reg, value) in [
            (0, 0x59),
            (2, 0x59),
            (4, 0x23),
            (6, 5),
            (7, 0x31),
            (8, 0x12),
        ] {
            cmos.write_reg(reg, value);
        }
        clock.advance(10 * SECOND_NS);
        assert_eq!(cmos.read_reg(0x00), 0x59, "SET stops the clock");
        cmos.write_reg(0x0b, 0x02);

        assert_eq!(cmos.read_reg(0x0a) & 0x80, 0);
        clock.advance(SECOND_NS - UPDATE_IN_PROGRESS_NS);
        assert_eq!(cmos.read_reg(0x0a) & 0x80, 0x80);
        clock.advance(UPDATE_IN_PROGRESS_NS);
        assert_eq!(cmos.read_reg(0x0a) & 0x80, 0);
        let time = [0, 2, 4, 6, 7, 8, 9].map(|reg| cmos.read_reg(reg));
        assert_eq!(time, [0, 0, 0, 6, 1, 1, 0x27]);
    }

    #[test]
    fn twelve_hour_clock_reaches_midnight() {
        let clock = Clock::new();
        let mut cmos = Cmos::new(clock.clone());
        cmos.write_reg(0x0b, 0x00);
        cmos.write_reg(0x04, 0x91); // 11 PM
        clock.advance(3600 * SECOND_NS);
        assert_eq!((cmos.read_reg(0x04), cmos.read_reg(0x07)), (0x12, 0x02));
    }
}
