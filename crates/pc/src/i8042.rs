//! The 8042 keyboard controller at ports 60h (data) and 64h (status/command).
//!
//! Enough for early firmware: cold-reset status (SYS flag clear), self-test
//! (0xAA -> 0x55), reading/writing the command byte (0x20/0x60), and the
//! output port (0xD0/0xD1, including A20).

use femu_bus::{Device, Line, Width};

/// Status register bits (port 64h read).
const OBF: u8 = 1 << 0;
const SYS: u8 = 1 << 2;

pub struct I8042 {
    status: u8,
    command_byte: u8,
    output_port: u8,
    output: Option<u8>,
    pending_write: Option<u8>,
    interrupt: Line,
}

impl Default for I8042 {
    fn default() -> Self {
        Self::new(Line::new())
    }
}

impl I8042 {
    pub fn new(interrupt: Line) -> Self {
        Self {
            // Cold reset: OBF=0, IBF=0, SYS=0.
            status: 0,
            command_byte: 0,
            output_port: 0x03, // A20 enabled, not in reset
            output: None,
            pending_write: None,
            interrupt,
        }
    }

    fn queue(&mut self, byte: u8) {
        self.output = Some(byte);
        self.status |= OBF;
    }

    /// Injects a PS/2 set-1 scancode and pulses IRQ1.
    pub fn push_scancode(&mut self, scancode: u8) {
        self.queue(scancode);
        self.interrupt.pulse();
    }
}

impl Device for I8042 {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0 => {
                self.status &= !OBF;
                u64::from(self.output.take().unwrap_or(0))
            }
            4 => u64::from(self.status),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            0 => match self.pending_write.take() {
                Some(0x60) => {
                    self.command_byte = byte;
                    if byte & SYS != 0 {
                        self.status |= SYS;
                    } else {
                        self.status &= !SYS;
                    }
                }
                Some(0xd1) => self.output_port = byte,
                _ => {}
            },
            4 => match byte {
                0x20 => self.queue(self.command_byte),
                0x60 | 0xd1 => self.pending_write = Some(byte),
                0xaa => {
                    self.status |= SYS;
                    self.queue(0x55);
                }
                0xab => self.queue(0x00),
                0xd0 => self.queue(self.output_port),
                _ => {}
            },
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.status = 0;
        self.command_byte = 0;
        self.output_port = 0x03;
        self.output = None;
        self.pending_write = None;
        self.interrupt.set(false);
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
    fn cold_reset_clears_sys_flag_and_self_test_sets_it() {
        let mut kbc = I8042::default();
        assert_eq!(kbc.read(4, Width::B1) & u64::from(SYS), 0);

        kbc.write(4, Width::B1, 0xaa);
        assert_eq!(
            kbc.read(4, Width::B1) & u64::from(SYS | OBF),
            u64::from(SYS | OBF)
        );
        assert_eq!(kbc.read(0, Width::B1), 0x55);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), 0);
    }

    #[test]
    fn push_scancode_queues_byte_and_pulses_irq1() {
        let irq1 = Line::new();
        let mut kbc = I8042::new(irq1.clone());
        kbc.push_scancode(0x01);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), u64::from(OBF));
        assert_eq!(kbc.read(0, Width::B1), 0x01);
    }
}
