//! Standard ACPI Embedded Controller at ports 62h (data) and 66h (status/cmd).
//!
//! Supports RD_EC (0x80), WR_EC (0x81), BE_EC (0x82), BD_EC (0x83) and QR_EC
//! (0x84) backed by a 256-byte EC address space.

use std::{cell::RefCell, rc::Rc};

use crate::chromeec::ChromeEcState;
use femu_bus::{Device, Width};

const OBF: u8 = 1 << 0;
const BURST: u8 = 1 << 4;
const SCI_EVT: u8 = 1 << 5;

enum State {
    Idle,
    ReadAddr,
    WriteAddr,
    WriteData(u8),
}

pub struct AcpiEc {
    status: u8,
    output: u8,
    state: State,
    pub ram: [u8; 256],
    self_clearing: [bool; 256],
    chrome: Option<Rc<RefCell<ChromeEcState>>>,
}

impl Default for AcpiEc {
    fn default() -> Self {
        Self {
            status: 0,
            output: 0,
            state: State::Idle,
            ram: [0; 256],
            self_clearing: [false; 256],
            chrome: None,
        }
    }
}

impl AcpiEc {
    pub fn chrome(ec: Rc<RefCell<ChromeEcState>>) -> Self {
        Self {
            chrome: Some(ec),
            ..Self::default()
        }
    }

    /// Pre-loads the output buffer (e.g. ThinkPad H8 EC power-on `0x55` handshake).
    pub fn set_output(&mut self, byte: u8) {
        self.reply(byte);
    }

    /// Marks an EC RAM offset as a self-clearing command register (writes
    /// complete immediately and clear back to 0).
    pub fn set_self_clearing(&mut self, addr: u8) {
        self.self_clearing[usize::from(addr)] = true;
    }

    fn reply(&mut self, byte: u8) {
        self.output = byte;
        self.status |= OBF;
    }
}

impl Device for AcpiEc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0 => {
                self.status &= !OBF;
                u64::from(self.output)
            }
            4 => {
                let pending = self
                    .chrome
                    .as_ref()
                    .is_some_and(|ec| ec.borrow().sci_pending());
                u64::from(self.status | if pending { SCI_EVT } else { 0 })
            }
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            0 => match self.state {
                State::ReadAddr => {
                    let data = match (&self.chrome, byte) {
                        (Some(ec), 0x20..) => ec.borrow().mapped_byte(byte - 0x20),
                        _ => self.ram[usize::from(byte)],
                    };
                    self.reply(data);
                    self.state = State::Idle;
                }
                State::WriteAddr => {
                    self.state = State::WriteData(byte);
                }
                State::WriteData(addr) => {
                    let slot = usize::from(addr);
                    self.ram[slot] = if self.self_clearing[slot] { 0 } else { byte };
                    self.state = State::Idle;
                }
                State::Idle => {}
            },
            4 => match byte {
                0x80 => self.state = State::ReadAddr,
                0x81 => self.state = State::WriteAddr,
                0x82 => {
                    self.status |= BURST;
                    self.reply(0x90); // Burst acknowledge
                    self.state = State::Idle;
                }
                0x83 => {
                    self.status &= !BURST;
                    self.state = State::Idle;
                }
                0x84 => {
                    let event = self.chrome.as_ref().map_or(0, |ec| ec.borrow_mut().query());
                    self.reply(event);
                    self.state = State::Idle;
                }
                _ => self.state = State::Idle,
            },
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.status = 0;
        self.output = 0;
        self.state = State::Idle;
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("data".into()),
            4 => Some("status".into()),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_and_writes_ec_ram() {
        let mut ec = AcpiEc::default();
        // Write 0x5a to EC address 0x3b.
        ec.write(4, Width::B1, 0x81);
        ec.write(0, Width::B1, 0x3b);
        ec.write(0, Width::B1, 0x5a);
        assert_eq!(ec.ram[0x3b], 0x5a);

        // Read back EC address 0x3b.
        ec.write(4, Width::B1, 0x80);
        ec.write(0, Width::B1, 0x3b);
        assert_eq!(ec.read(4, Width::B1) & u64::from(OBF), u64::from(OBF));
        assert_eq!(ec.read(0, Width::B1), 0x5a);
        assert_eq!(ec.read(4, Width::B1) & u64::from(OBF), 0);
    }
}
