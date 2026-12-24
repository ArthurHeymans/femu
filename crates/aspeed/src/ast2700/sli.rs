//! SLI, the serial link between the CPU die and the I/O die.
//!
//! Each die has a controller with three channels: M carries the memory bus,
//! H the AHB and V video. A channel samples its lanes with programmable pad
//! delays. At speed, only delays inside the data eye bring the receiver up,
//! which firmware finds by sweeping them and looking at the status register.

use std::ops::RangeInclusive;

use femu_bus::{Device, Width};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Die {
    Cpu = 0,
    Io = 1,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Channel {
    M = 0,
    H = 1,
    V = 2,
}

impl Channel {
    fn from_offset(offset: u64) -> Option<Self> {
        match offset >> 9 {
            0 => Some(Self::M),
            1 => Some(Self::H),
            2 => Some(Self::V),
            _ => None,
        }
    }

    fn lanes(self) -> u32 {
        match self {
            Self::M => 4,
            Self::H | Self::V => 2,
        }
    }

    /// The sum of transmit and receive pad delays that samples inside the
    /// data eye. ASPEED's defaults, 12 and 11, are the centres.
    fn eye(self) -> RangeInclusive<u32> {
        match self {
            Self::M | Self::V => 6..=18,
            Self::H => 5..=17,
        }
    }
}

const CTRL1: usize = 0;
const CTRL3: usize = 0x08 / 4;
const CTRL4: usize = 0x0c / 4;
const STATUS: usize = 0x14 / 4;

/// Reset and clear triggers of `CTRL1`, which clear themselves.
const TRIGGERS: u32 = 1 << 6 | 1 << 2 | 1 << 1 | 1 << 0;

const RX_SUSPEND: u32 = 1 << 1;
const TX_SUSPEND: u32 = 1 << 4;
const RX_ERROR: u32 = 1 << 13;

type Bank = [u32; 0x200 / 4];

/// Both ends of the link.
pub struct Sli {
    banks: [[Bank; 3]; 2],
}

impl Default for Sli {
    fn default() -> Self {
        Self {
            banks: [[[0; 0x200 / 4]; 3]; 2],
        }
    }
}

impl Sli {
    fn bank(&self, die: Die, channel: Channel) -> &Bank {
        &self.banks[die as usize][channel as usize]
    }

    /// Whether `die` receives what the other one sends on `channel`.
    fn receives(&self, die: Die, channel: Channel) -> bool {
        let sender = match die {
            Die::Cpu => Die::Io,
            Die::Io => Die::Cpu,
        };
        // All channels of a die send with the clock its H channel selects.
        // The reset value is 25 MHz, which works at any delay.
        let at_speed = self.bank(sender, Channel::H)[CTRL3] >> 24 & 0xf != 0;
        let lane = |value: u32, n: u32| value >> (6 * n) & 0x3f;
        let receive = self.bank(die, channel)[CTRL3];
        let send = self.bank(sender, channel);
        !at_speed
            || (0..channel.lanes()).all(|n| {
                let sent = match channel {
                    Channel::M => lane(send[CTRL4], n),
                    Channel::H | Channel::V => lane(send[CTRL3], n + 2),
                };
                channel.eye().contains(&(lane(receive, n) + sent))
            })
    }

    fn status(&self, die: Die, channel: Channel) -> u32 {
        let link = if self.receives(die, channel) {
            RX_SUSPEND
        } else {
            RX_ERROR
        };
        self.bank(die, channel)[STATUS] | link | TX_SUSPEND
    }
}

fn read(sli: &Sli, die: Die, offset: u64) -> u64 {
    let Some(channel) = Channel::from_offset(offset) else {
        return 0;
    };
    let register = (offset & 0x1ff) as usize / 4;
    u64::from(match register {
        STATUS => sli.status(die, channel),
        _ => sli.bank(die, channel)[register],
    })
}

fn write(sli: &mut Sli, die: Die, offset: u64, value: u32) {
    let Some(channel) = Channel::from_offset(offset) else {
        return;
    };
    let register = (offset & 0x1ff) as usize / 4;
    let bank = &mut sli.banks[die as usize][channel as usize];
    match register {
        CTRL1 => bank[CTRL1] = value & !TRIGGERS,
        STATUS => bank[STATUS] &= !value,
        _ => bank[register] = value,
    }
}

/// The device for both dies: the CPU die's registers at 0, the I/O die's at
/// [`Sli::IO_DIE`].
impl Sli {
    pub const IO_DIE: u64 = 0x1000;

    fn split(offset: u64) -> (Die, u64) {
        if offset < Self::IO_DIE {
            (Die::Cpu, offset)
        } else {
            (Die::Io, offset - Self::IO_DIE)
        }
    }
}

impl Device for Sli {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let (die, offset) = Self::split(offset);
        read(self, die, offset)
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let (die, offset) = Self::split(offset);
        write(self, die, offset, value as u32);
    }

    fn name(&self, offset: u64) -> Option<String> {
        let (die, offset) = Self::split(offset);
        let die = if die == Die::Cpu { "cpu" } else { "io" };
        let channel = match Channel::from_offset(offset)? {
            Channel::M => 'm',
            Channel::H => 'h',
            Channel::V => 'v',
        };
        Some(format!("{die}.sli{channel}+{:#04x}", offset & 0x1fc))
    }

    fn reset(&mut self) {
        *self = Self::default();
    }
}
