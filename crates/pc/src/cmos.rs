//! MC146818-compatible CMOS RAM and real-time clock at ports 70h/71h (and
//! extended bank 72h/73h).

use femu_bus::{Device, Width};

pub struct Cmos {
    index: u8,
    ext_index: u8,
    ram: [u8; 256],
    uip_phase: u8,
}

impl Default for Cmos {
    fn default() -> Self {
        let mut ram = [0u8; 256];
        // Valid BCD RTC date/time (2026-08-01 12:00:00, Saturday) so modern
        // UEFI/BIOS POST does not halt with an invalid/pre-build RTC date error.
        ram[0x04] = 0x12; // hours
        ram[0x06] = 0x07; // day of week (Saturday)
        ram[0x07] = 0x01; // day of month
        ram[0x08] = 0x08; // month (August)
        ram[0x09] = 0x26; // year (2026)
        ram[0x32] = 0x20; // century (20xx)
        ram[0x48] = 0x20; // AMD FCH AltCentury (20xx)
        // Status register A: 32.768 kHz time base, UIP=0.
        ram[0x0a] = 0x26;
        // Status register B: 24-hour mode.
        ram[0x0b] = 0x02;
        // Status register D: valid RAM and time (VRT=1).
        ram[0x0d] = 0x80;
        Self {
            index: 0,
            ext_index: 0,
            ram,
            uip_phase: 0,
        }
    }
}

fn inc_bcd(value: u8, limit: u8) -> u8 {
    let bin = (value >> 4) * 10 + (value & 0x0f);
    let next = (bin + 1) % limit;
    ((next / 10) << 4) | (next % 10)
}

impl Cmos {
    /// Offset added to direct MMIO register indices (`0x00..=0xff`) when
    /// dispatching FCH `CMOSRAM` (`0xfed8_0700..0xfed8_0800`) through [`Device`].
    pub const MMIO_OFFSET: u64 = 0x100;

    /// Initializes CMOS RAM from a 256-byte image (e.g. board factory defaults).
    pub fn load(&mut self, image: &[u8; 256]) {
        self.ram = *image;
    }

    /// Returns the current 256-byte CMOS NVRAM contents.
    pub fn dump(&self) -> &[u8; 256] {
        &self.ram
    }

    /// Reads a single CMOS register (`0x00..=0xff`), advancing the RTC UIP tick on `0x0a`.
    pub fn read_reg(&mut self, reg: u8) -> u8 {
        if reg == 0x0a {
            let mut uip = false;
            if self.ram[0x0b] & 0x80 == 0 {
                let was_uip = self.uip_phase == 3;
                self.uip_phase = (self.uip_phase + 1) & 3;
                uip = self.uip_phase == 3;
                if was_uip && !uip {
                    self.ram[0x00] = if self.ram[0x0b] & 0x04 != 0 {
                        (self.ram[0x00].wrapping_add(1)) % 60
                    } else {
                        inc_bcd(self.ram[0x00], 60)
                    };
                }
            }
            return (self.ram[0x0a] & 0x7f) | if uip { 0x80 } else { 0 };
        }
        self.ram[usize::from(reg)]
    }

    /// Writes a single CMOS register (`0x00..=0xff`); status registers `0x0c`/`0x0d` are read-only.
    pub fn write_reg(&mut self, reg: u8, value: u8) {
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
        let mut cmos = Cmos::default();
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
    fn status_a_toggles_uip_and_wraps_bcd_seconds() {
        let mut cmos = Cmos::default();
        // Set seconds to BCD 59.
        cmos.write(0, Width::B1, 0x00);
        cmos.write(1, Width::B1, 0x59);

        // Two consecutive reads see UIP=0 (allowing bracketed RTC reads), then UIP=1,
        // and the falling edge wraps 59 -> 00.
        cmos.write(0, Width::B1, 0x0a);
        assert_eq!(cmos.read(1, Width::B1) & 0x80, 0x00);
        assert_eq!(cmos.read(1, Width::B1) & 0x80, 0x00);
        assert_eq!(cmos.read(1, Width::B1) & 0x80, 0x80);
        assert_eq!(cmos.read(1, Width::B1) & 0x80, 0x00);
        cmos.write(0, Width::B1, 0x00);
        assert_eq!(cmos.read(1, Width::B1), 0x00);
    }
}
