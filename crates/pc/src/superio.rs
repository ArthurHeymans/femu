//! Generic ISA Plug-and-Play Super I/O configuration port pair (e.g. 2Eh/2Fh).
//!
//! Global registers (`0x00..0x2f`) are shared across logical devices, with
//! `0x07` selecting the active LDN and `0x20`/`0x21` reporting chip ID and
//! revision. Registers `0x30..0xff` are banked per LDN.

use std::collections::BTreeMap;

use femu_bus::{Device, Width};

pub struct SuperIo {
    index: u8,
    chip_id: u8,
    revision: u8,
    global: [u8; 0x30],
    /// Read-only hardware status bits that always read high in global registers
    /// (e.g. PC87382 reg 0x29 PLL lock bits 4:3).
    status_bits: [u8; 0x30],
    ldns: BTreeMap<u8, [u8; 0xd0]>,
}

impl SuperIo {
    pub const LEN: u64 = 2;

    pub fn new(chip_id: u8, revision: u8) -> Self {
        let mut sio = Self {
            index: 0,
            chip_id,
            revision,
            global: [0; 0x30],
            status_bits: [0; 0x30],
            ldns: BTreeMap::new(),
        };
        sio.reset();
        sio
    }

    /// Sets read-only status bits that always read as 1 in a global register
    /// (`0x00..0x2f`), surviving writes to the register's control bits.
    pub fn with_status_bits(mut self, reg: usize, bits: u8) -> Self {
        self.status_bits[reg] |= bits;
        self.global[reg] |= bits;
        self
    }

    fn ldn(&self) -> u8 {
        self.global[0x07]
    }
}

impl Device for SuperIo {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0 => u64::from(self.index),
            1 => {
                let reg = usize::from(self.index);
                let val = if reg < 0x30 {
                    self.global[reg]
                } else {
                    self.ldns
                        .get(&self.ldn())
                        .map_or(0, |bank| bank[reg - 0x30])
                };
                u64::from(val)
            }
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            0 => self.index = byte,
            1 => {
                let reg = usize::from(self.index);
                if reg < 0x30 {
                    if reg != 0x20 && reg != 0x21 {
                        self.global[reg] = byte | self.status_bits[reg];
                    }
                } else {
                    let bank = self.ldns.entry(self.ldn()).or_insert([0; 0xd0]);
                    bank[reg - 0x30] = byte;
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.index = 0;
        self.global = self.status_bits;
        self.global[0x20] = self.chip_id;
        self.global[0x21] = self.revision;
        self.ldns.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("index".into()),
            1 if self.index < 0x30 => Some(format!("reg[{:#04x}]", self.index)),
            1 => Some(format!("ldn[{:#04x}].reg[{:#04x}]", self.ldn(), self.index)),
            _ => None,
        }
    }
}

/// Banked hardware monitor I/O ports of the Nuvoton NCT6791D and NCT6797D
/// (index at `+5`, data at `+6`).
#[derive(Default)]
pub struct NuvotonHwm {
    index: u8,
    bank: u8,
    regs: BTreeMap<(u8, u8), u8>,
    aux: [u8; 0x20],
}

impl NuvotonHwm {
    pub const LEN: u64 = 0x20;
}

impl Device for NuvotonHwm {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            5 => u64::from(self.index),
            6 => {
                if self.index == 0x4e {
                    u64::from(self.bank)
                } else if self.index == 0x4f && matches!(self.bank & 0x0f, 0 | 4) {
                    // Nuvoton vendor ID 0x5ca3 (HBACS bit 7 selects high byte 0x5c vs low byte 0xa3).
                    if self.bank & 0x80 != 0 { 0x5c } else { 0xa3 }
                } else if self.index == 0x58 && (self.bank & 0x0f) == 0 {
                    // HWM chip ID, common to the family.
                    0xc1
                } else {
                    u64::from(
                        self.regs
                            .get(&(self.bank & 0x0f, self.index))
                            .copied()
                            .unwrap_or(0),
                    )
                }
            }
            o if (o as usize) < self.aux.len() => u64::from(self.aux[o as usize]),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            5 => self.index = byte,
            6 => {
                if self.index == 0x4e {
                    self.bank = byte;
                } else {
                    self.regs.insert((self.bank & 0x0f, self.index), byte);
                }
            }
            o if (o as usize) < self.aux.len() => self.aux[o as usize] = byte,
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nuvoton_hwm_reports_nuvoton_vendor_id_across_hbacs() {
        let mut hwm = NuvotonHwm::default();
        hwm.write(5, Width::B1, 0x4e);
        hwm.write(6, Width::B1, 0x00); // bank 0, HBACS=0 -> low byte 0xa3
        hwm.write(5, Width::B1, 0x4f);
        assert_eq!(hwm.read(6, Width::B1), 0xa3);
        hwm.write(5, Width::B1, 0x4e);
        hwm.write(6, Width::B1, 0x80); // bank 0, HBACS=1 -> high byte 0x5c
        hwm.write(5, Width::B1, 0x4f);
        assert_eq!(hwm.read(6, Width::B1), 0x5c);
    }

    #[test]
    fn reports_chip_id_and_banks_per_ldn() {
        let mut sio = SuperIo::new(0xea, 0x01);
        sio.write(0, Width::B1, 0x20);
        assert_eq!(sio.read(0, Width::B1), 0x20);
        assert_eq!(sio.read(1, Width::B1), 0xea);

        // Write register 0x60 in LDN 1 and verify LDN 2 is separate.
        sio.write(0, Width::B1, 0x07);
        sio.write(1, Width::B1, 0x01);
        sio.write(0, Width::B1, 0x60);
        sio.write(1, Width::B1, 0x16);

        sio.write(0, Width::B1, 0x07);
        sio.write(1, Width::B1, 0x02);
        sio.write(0, Width::B1, 0x60);
        assert_eq!(sio.read(1, Width::B1), 0x00);

        sio.write(0, Width::B1, 0x07);
        sio.write(1, Width::B1, 0x01);
        sio.write(0, Width::B1, 0x60);
        assert_eq!(sio.read(1, Width::B1), 0x16);
    }
}
