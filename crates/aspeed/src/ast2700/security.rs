//! The one-time programmable memory (`0x14c0_7000`) and the NIST random
//! number generator (`0x14c3_b000`).

use femu_bus::{Device, Width};

/// 16-bit words of the memory.
const OTP_WORDS: usize = 0x2000;

/// One of the command interfaces, which are 0x20 apart.
#[derive(Clone, Copy, Default)]
struct OtpPort {
    address: u32,
    write_data: [u32; 4],
    read_data: u32,
    status: u32,
}

/// The memory of a part that was never provisioned: all zero.
pub struct Otp {
    words: Vec<u16>,
    ports: [OtpPort; 5],
    regs: [u32; 0x1000 / 4],
}

impl Default for Otp {
    fn default() -> Self {
        Self {
            words: vec![0; OTP_WORDS],
            ports: [OtpPort::default(); 5],
            regs: [0; 0x1000 / 4],
        }
    }
}

impl Otp {
    const COMMAND_READ: u32 = 0x23b1_e361;
    const COMMAND_PROGRAM: u32 = 0x23b1_e364;
    /// The command did not work, in bits 7:4 of the status.
    const STATUS_FAIL: u32 = 1 << 4;

    fn command(&mut self, port: usize, command: u32) {
        let port = &mut self.ports[port];
        let word = self.words.get_mut(port.address as usize);
        port.status = match (command, word) {
            (Self::COMMAND_READ, Some(word)) => {
                port.read_data = u32::from(*word);
                0
            }
            // Programming only turns zeros into ones.
            (Self::COMMAND_PROGRAM, Some(word)) => {
                *word |= port.write_data[0] as u16;
                0
            }
            _ => Self::STATUS_FAIL,
        };
    }

    /// Splits an offset into the port and the register relative to it.
    fn port(offset: u64) -> Option<(usize, u64)> {
        let at = offset.checked_sub(4)?;
        let port = (at / 0x20) as usize;
        (port < 5).then_some((port, at % 0x20 + 4))
    }
}

impl Device for Otp {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        u64::from(match Self::port(offset) {
            Some((n, register)) => {
                let port = &self.ports[n];
                match register {
                    0x08..0x18 => port.write_data[(register - 8) as usize / 4],
                    0x18 => port.status,
                    0x1c => port.address,
                    0x20 => port.read_data,
                    _ => 0,
                }
            }
            None => self.regs[offset as usize / 4],
        })
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let value = value as u32;
        match Self::port(offset) {
            Some((n, 0x04)) => self.command(n, value),
            Some((n, register @ 0x08..0x18)) => {
                self.ports[n].write_data[(register - 8) as usize / 4] = value;
            }
            Some((n, 0x1c)) => self.ports[n].address = value,
            Some(_) => {}
            None => self.regs[offset as usize / 4] = value,
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        Self::port(offset).is_none()
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("otp+{offset:#05x}"))
    }

    /// The memory keeps what was programmed.
    fn reset(&mut self) {
        self.ports = Default::default();
        self.regs = [0; 0x1000 / 4];
    }
}

/// The generator, with a deterministic source so that runs repeat.
pub struct Trng {
    state: u64,
    mode: u32,
    events: u32,
    output: [u32; 4],
}

impl Default for Trng {
    fn default() -> Self {
        Self {
            state: 0x9e37_79b9_7f4a_7c15,
            mode: 0,
            events: 0,
            output: [0; 4],
        }
    }
}

impl Trng {
    const DONE: u32 = 1 << 4;
    const ZEROIZED: u32 = 1 << 0;
    const GENERATE: u32 = 6;
    const ZEROIZE: u32 = 0xf;

    fn next(&mut self) -> u32 {
        // splitmix64
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ z >> 30).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ z >> 27).wrapping_mul(0x94d0_49bb_1331_11eb);
        (z ^ z >> 31) as u32
    }
}

impl Device for Trng {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        u64::from(match offset {
            0x04 => self.mode,
            0x14 => self.events,
            0x24..0x34 => self.output[(offset - 0x24) as usize / 4],
            _ => 0,
        })
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let value = value as u32;
        match offset {
            0x00 => {
                self.events |= Self::DONE;
                match value & 0xf {
                    Self::GENERATE => self.output = std::array::from_fn(|_| self.next()),
                    Self::ZEROIZE => {
                        self.output = [0; 4];
                        self.events |= Self::ZEROIZED;
                    }
                    _ => {}
                }
            }
            0x04 => self.mode = value,
            0x14 => self.events &= !value,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("trng+{offset:#04x}"))
    }

    fn reset(&mut self) {
        *self = Self {
            state: self.state,
            ..Self::default()
        };
    }
}
