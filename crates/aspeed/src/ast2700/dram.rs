//! The DRAM controller (`0x12c0_0000`) and the DesignWare DDR PHY
//! (`0x1300_0000`) whose own microcontroller trains the interface.

use femu_bus::{Device, Width};

/// Written to the key register to open the others.
const UNLOCK_KEY: u32 = 0x1688_a8a8;

mod irq {
    pub const PHY_INIT_DONE: u32 = 1 << 0;
    pub const MODE_REGISTER_DONE: u32 = 1 << 1;
    pub const BIST_DONE: u32 = 1 << 8;
    pub const SELF_REFRESH_DONE: u32 = 1 << 10;
}

mod reg {
    pub const KEY: u64 = 0x00;
    pub const IRQ_STATUS: u64 = 0x04;
    pub const IRQ_CLEAR: u64 = 0x08;
    pub const CONTROL: u64 = 0x14;
    pub const MODE_CONTROL: u64 = 0x48;
    pub const BIST_CONFIG: u64 = 0xc0;
    pub const BIST_RESULT: u64 = 0xd0;
}

pub struct Dramc {
    /// Commands to the DRAM that were done at once, without one.
    pub(super) assumed_commands: u64,
    /// Memory tests that passed without a test.
    pub(super) assumed_tests: u64,
    regs: [u32; 0x1000 / 4],
}

impl Default for Dramc {
    fn default() -> Self {
        Self {
            assumed_commands: 0,
            assumed_tests: 0,
            regs: [0; 0x1000 / 4],
        }
    }
}

impl Dramc {
    fn get(&self, offset: u64) -> u32 {
        self.regs[offset as usize / 4]
    }

    fn set(&mut self, offset: u64, value: u32) {
        self.regs[offset as usize / 4] = value;
    }

    fn raise(&mut self, bit: u32) {
        self.set(reg::IRQ_STATUS, self.get(reg::IRQ_STATUS) | bit);
    }

    fn unlocked(&self) -> bool {
        self.get(reg::KEY) == 1
    }
}

impl Device for Dramc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        u64::from(self.get(offset & 0xffc))
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let (offset, value) = (offset & 0xffc, value as u32);
        if offset == reg::KEY {
            return self.set(reg::KEY, u32::from(value == UNLOCK_KEY));
        }
        // The reset and power controls of the PHY work before the unlock.
        if !self.unlocked() && offset != reg::CONTROL {
            return;
        }
        match offset {
            reg::IRQ_STATUS | reg::BIST_RESULT => {}
            reg::IRQ_CLEAR => self.set(reg::IRQ_STATUS, self.get(reg::IRQ_STATUS) & !value),
            reg::CONTROL => {
                const PHY_INIT_START: u32 = 1 << 0;
                const SELF_REFRESH_START: u32 = 1 << 1;
                if value & PHY_INIT_START != 0 {
                    self.assumed_commands += 1;
                    self.raise(irq::PHY_INIT_DONE);
                }
                if value & SELF_REFRESH_START != 0 {
                    self.assumed_commands += 1;
                    self.raise(irq::SELF_REFRESH_DONE);
                }
                self.set(offset, value & !(PHY_INIT_START | SELF_REFRESH_START));
            }
            reg::MODE_CONTROL => {
                if value & 1 != 0 {
                    self.assumed_commands += 1;
                    self.raise(irq::MODE_REGISTER_DONE);
                }
                self.set(offset, value & !1);
            }
            reg::BIST_CONFIG => {
                const START: u32 = 1 << 0;
                const PASSED: u32 = 1 << 8;
                if value & START != 0 {
                    self.assumed_tests += 1;
                    self.set(reg::BIST_RESULT, PASSED);
                    self.raise(irq::BIST_DONE);
                }
                self.set(offset, value & !START);
            }
            _ => self.set(offset, value),
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        !matches!(offset & 0xffc, 0x00..=0x08 | 0x14 | 0x48 | 0xc0 | 0xd0)
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("dramc+{:#05x}", offset & 0xffc))
    }

    fn reset(&mut self) {
        // The report is about the whole run.
        *self = Self {
            assumed_commands: self.assumed_commands,
            assumed_tests: self.assumed_tests,
            ..Self::default()
        };
    }
}

/// Registers of the PHY, by the 16-bit word address its documentation uses.
/// The bus address is twice that.
mod phy {
    pub const WORDS: usize = 0x10_0000;
    /// Bit 0 is low while the microcontroller has a message.
    pub const MESSAGE_PENDING_N: usize = 0xd0004;
    /// Written low to acknowledge the message, and high after that.
    pub const MESSAGE_ACK_N: usize = 0xd0031;
    pub const MESSAGE: usize = 0xd0032;
    /// The microcontroller runs while this is zero.
    pub const MICRO_RESET: usize = 0xd0099;
    pub const TRAINING_PASSED: u16 = 0x07;
}

/// The PHY. The training firmware that the BootMCU loads is not executed:
/// the PHY reports success once that firmware is loaded and started.
pub struct DdrPhy {
    /// Trainings that succeeded without being run.
    pub(super) assumed_trainings: u64,
    words: Vec<u16>,
}

impl Default for DdrPhy {
    fn default() -> Self {
        let mut words = vec![0; phy::WORDS];
        words[phy::MESSAGE_PENDING_N] = 1;
        words[phy::MICRO_RESET] = 9;
        Self {
            assumed_trainings: 0,
            words,
        }
    }
}

impl DdrPhy {
    pub const SIZE: u64 = 2 * phy::WORDS as u64;
    /// The instruction and data memory of the microcontroller.
    const MEMORY: std::ops::Range<usize> = 0x50000..0x60000;

    fn write_word(&mut self, at: usize, value: u16) {
        let old = std::mem::replace(&mut self.words[at], value);
        match at {
            phy::MESSAGE_PENDING_N | phy::MESSAGE => self.words[at] = old,
            phy::MICRO_RESET if value == 0 && old != 0 && self.firmware_loaded() => {
                self.assumed_trainings += 1;
                self.words[phy::MESSAGE] = phy::TRAINING_PASSED;
                self.words[phy::MESSAGE_PENDING_N] = 0;
            }
            phy::MESSAGE_ACK_N if value == 0 => self.words[phy::MESSAGE_PENDING_N] = 1,
            _ => {}
        }
    }

    fn firmware_loaded(&self) -> bool {
        self.words[Self::MEMORY].iter().any(|&word| word != 0)
    }

    /// Stores what a DMA engine writes at `offset`.
    pub fn load(&mut self, offset: u64, bytes: &[u8]) {
        let words = bytes.chunks(2).map(|pair| {
            let high = pair.get(1).copied().unwrap_or(0);
            u16::from_le_bytes([pair[0], high])
        });
        let start = (offset / 2) as usize;
        for (at, word) in (start..phy::WORDS).zip(words) {
            self.write_word(at, word);
        }
    }
}

impl Device for DdrPhy {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let at = (offset / 2) as usize;
        let count = width.bytes().div_ceil(2) as usize;
        let words = self.words[at..].iter().take(count).enumerate();
        let value = words.fold(0, |value, (i, &w)| value | u64::from(w) << (16 * i));
        value >> (8 * (offset & 1)) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let start = (offset / 2) as usize;
        let count = width.bytes().div_ceil(2) as usize;
        for (i, at) in (start..phy::WORDS).take(count).enumerate() {
            self.write_word(at, (value >> (16 * i)) as u16);
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("phy[{:#x}]", offset / 2))
    }

    fn reset(&mut self) {
        *self = Self {
            assumed_trainings: self.assumed_trainings,
            ..Self::default()
        };
    }
}

/// The gate in front of the PHY (`0x13c0_0000`). A key asks for access; the
/// register then reads one while it is granted.
pub struct PhyGate {
    open: bool,
    timing: [u32; 0x100 / 4],
}

impl Default for PhyGate {
    fn default() -> Self {
        Self {
            open: false,
            timing: [0; 0x100 / 4],
        }
    }
}

impl Device for PhyGate {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        u64::from(match offset {
            0 => u32::from(self.open),
            _ => self.timing[offset as usize / 4],
        })
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match offset {
            0 => self.open = value == 0xabcd_2700,
            _ => self.timing[offset as usize / 4] = value as u32,
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        offset != 0
    }

    fn reset(&mut self) {
        *self = Self::default();
    }
}
