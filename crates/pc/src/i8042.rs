//! The 8042 keyboard controller at ports 60h (data) and 64h (status/command).
//!
//! Enough for early firmware: cold-reset status (SYS flag clear), self-test
//! (0xAA -> 0x55), reading/writing the command byte (0x20/0x60), and the
//! output port (0xD0/0xD1, including A20).

use std::collections::VecDeque;

use femu_bus::{Device, Line, Width};

/// Status register bits (port 64h read).
const OBF: u8 = 1 << 0;
const SYS: u8 = 1 << 2;
/// Keyboard not inhibited (keylock unlocked).
const INH: u8 = 1 << 4;

pub struct I8042 {
    status: u8,
    command_byte: u8,
    output_port: u8,
    output: VecDeque<u8>,
    pending_write: Option<u8>,
    interrupt: Line,
    reset_requested: bool,
}

impl Default for I8042 {
    fn default() -> Self {
        Self::new(Line::new())
    }
}

impl I8042 {
    pub fn new(interrupt: Line) -> Self {
        Self {
            // Cold reset: OBF=0, IBF=0, SYS=0, INH=1 (keylock unlocked).
            status: INH,
            command_byte: 0,
            output_port: 0x03, // A20 enabled, not in reset
            output: VecDeque::new(),
            pending_write: None,
            interrupt,
            reset_requested: false,
        }
    }

    fn queue(&mut self, byte: u8) {
        self.output.push_back(byte);
        self.status |= OBF;
    }

    fn queue_kbd(&mut self, bytes: &[u8]) {
        let was_empty = self.output.is_empty();
        for &b in bytes {
            self.queue(b);
        }
        if was_empty && self.command_byte & 1 != 0 {
            self.interrupt.pulse();
        }
    }

    /// Injects a PS/2 set-1 scancode and pulses IRQ1.
    pub fn push_scancode(&mut self, scancode: u8) {
        self.queue(scancode);
        self.interrupt.pulse();
    }

    /// Consumes a pending CPU reset request issued via command `0xFE`.
    pub fn take_reset(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }
}

impl Device for I8042 {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0 => {
                let byte = self.output.pop_front().unwrap_or(0);
                if self.output.is_empty() {
                    self.status &= !OBF;
                } else if self.command_byte & 1 != 0 {
                    self.interrupt.pulse();
                }
                u64::from(byte)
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
                Some(0xd4) => {} // Aux/mouse port: no mouse attached
                _ => match byte {
                    0xee => self.queue_kbd(&[0xee]), // Echo
                    0xf2 => {
                        let id2 = if self.command_byte & 0x40 != 0 {
                            0x41
                        } else {
                            0x83
                        };
                        self.queue_kbd(&[0xfa, 0xab, id2]); // Identify MF2
                    }
                    0xff => self.queue_kbd(&[0xfa, 0xaa]), // Reset + BAT
                    _ => self.queue_kbd(&[0xfa]),          // ACK
                },
            },
            4 => match byte {
                0x20 => self.queue(self.command_byte),
                0x60 | 0xd1 | 0xd4 => self.pending_write = Some(byte),
                0xaa => {
                    self.status |= SYS;
                    self.queue(0x55);
                }
                0xab => self.queue(0x00),
                0xd0 => self.queue(self.output_port),
                0xfe => self.reset_requested = true,
                _ => {}
            },
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.status = INH;
        self.command_byte = 0;
        self.output_port = 0x03;
        self.output.clear();
        self.pending_write = None;
        self.interrupt.set(false);
        self.reset_requested = false;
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

    #[test]
    fn keyboard_commands_irq1_gating_aux_and_reset() {
        let irq1 = Line::new();
        let mut kbc = I8042::new(irq1.clone());

        // With command byte bit 0 clear, 0xFF queues FA AA without pulsing IRQ1.
        kbc.write(0, Width::B1, 0xff);
        assert!(!irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0xfa);
        assert_eq!(kbc.read(0, Width::B1), 0xaa);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), 0);

        // Enable IRQ1 (bit 0) and translation (bit 6): 0xF2 returns FA AB 41 with IRQ1.
        kbc.write(4, Width::B1, 0x60);
        kbc.write(0, Width::B1, 0x41);
        kbc.write(0, Width::B1, 0xf2);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0xfa);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0xab);
        assert!(irq1.take_edge());
        assert_eq!(kbc.read(0, Width::B1), 0x41);
        assert!(!irq1.take_edge());

        // 0xD4 swallows the following aux byte without queuing a keyboard ACK.
        kbc.write(4, Width::B1, 0xd4);
        kbc.write(0, Width::B1, 0xff);
        assert_eq!(kbc.read(4, Width::B1) & u64::from(OBF), 0);

        // 0xFE requests a reset once.
        assert!(!kbc.take_reset());
        kbc.write(4, Width::B1, 0xfe);
        assert!(kbc.take_reset());
        assert!(!kbc.take_reset());
    }
}
