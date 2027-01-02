//! Embedded flash and its register interface (DS00001592B Ch. 14, MEC1632
//! sibling; the array is the MEC1653's 280 KiB).
//!
//! The EC owns the registers. Handing them to the host (`Host_Ctl`) is not
//! modeled and rejected, as are the read-protect modes.

use std::collections::VecDeque;

use femu_bus::Reg;
use tock_registers::register_bitfields;

const BASE: u32 = 0xff3900;
const PAGE: usize = 2048;
const BOOT_BLOCK: u32 = 0x1000;
/// Table 14-8 (typical, one dword) and Table 14-4 (maximum).
const PROGRAM_NS: u64 = 19_000;
const ERASE_PAGE_NS: u64 = 5_000_000;
const ERASE_ALL_NS: u64 = 40_000_000;
/// Address bits 23:19 of a mass erase (Table 14-9).
const MASS_ERASE: u32 = 0x1f << 19;
const FIFO: usize = 2;

register_bitfields![u32,
    COMMAND [
        MODE OFFSET(0) NUMBITS(2) [
            Standby = 0,
            Read = 1,
            Program = 2,
            Erase = 3,
        ],
        BURST OFFSET(2) NUMBITS(1) [],
        EC_INT OFFSET(3) NUMBITS(1) [],
        REG_CTL OFFSET(8) NUMBITS(1) [],
    ],
    STATUS [
        BUSY OFFSET(0) NUMBITS(1) [],
        DATA_FULL OFFSET(1) NUMBITS(1) [],
        ADDRESS_FULL OFFSET(2) NUMBITS(1) [],
        BOOT_LOCK OFFSET(3) NUMBITS(1) [],
        BUSY_ERR OFFSET(8) NUMBITS(1) [],
        CMD_ERR OFFSET(9) NUMBITS(1) [],
        PROTECT_ERR OFFSET(10) NUMBITS(1) [],
    ],
    CONFIG [
        REG_CTL_EN OFFSET(0) NUMBITS(1) [],
        BOOT_LOCK OFFSET(2) NUMBITS(1) [],
    ],
];

#[derive(Clone, Copy, Debug)]
enum Operation {
    Program { address: u32, data: u32 },
    ErasePage(u32),
    EraseAll,
}

pub(crate) struct Flash {
    array: Vec<u8>,
    command: Reg<u32, COMMAND::Register>,
    errors: Reg<u32, STATUS::Register>,
    config: Reg<u32, CONFIG::Register>,
    addresses: VecDeque<u32>,
    data: VecDeque<u32>,
    /// The operation under way and when it ends.
    busy: Option<(Operation, u64)>,
    /// A program or erase started since the last `take_activity`.
    activity: bool,
}

impl Flash {
    pub fn new(array: Vec<u8>) -> Self {
        Self {
            array,
            command: Reg::new(0),
            errors: Reg::new(0),
            config: Reg::new(0),
            addresses: VecDeque::new(),
            data: VecDeque::new(),
            busy: None,
            activity: false,
        }
    }

    pub fn owns(addr: u32) -> bool {
        (BASE..BASE + 0x18).contains(&addr)
    }

    pub fn len(&self) -> usize {
        self.array.len()
    }

    /// The array, whoever owns it. For checks, not for the EC.
    pub fn bytes(&self) -> &[u8] {
        &self.array
    }

    /// The registers drive the array: the EC can neither run from it nor
    /// read it (§14.12.3).
    pub fn is_detached(&self) -> bool {
        self.command.is_set(COMMAND::REG_CTL)
    }

    /// A reset stops the operation half way (§14.4.4).
    pub fn reset(&mut self) {
        match self.busy.take() {
            Some((Operation::Program { address, .. }, _)) => {
                // Some of the bits: here the low half of the word.
                self.array[address as usize..][..2].fill(0);
            }
            Some((Operation::ErasePage(page), _)) => {
                let page = &mut self.array[page as usize..][..PAGE];
                page.iter_mut().step_by(2).for_each(|b| *b = 0xff);
            }
            Some((Operation::EraseAll, _)) => {
                self.array.iter_mut().step_by(2).for_each(|b| *b = 0xff);
            }
            None => {}
        }
        *self = Self::new(std::mem::take(&mut self.array));
    }

    pub fn take_activity(&mut self) -> bool {
        std::mem::take(&mut self.activity)
    }

    fn boot_locked(&self) -> bool {
        self.config.is_set(CONFIG::BOOT_LOCK)
    }

    pub fn tick(&mut self, now: u64) {
        if let Some((operation, _)) = self.busy.take_if(|(_, until)| now >= *until) {
            match operation {
                Operation::Program { address, data } => {
                    // Programming only clears bits.
                    for (byte, new) in self.array[address as usize..]
                        .iter_mut()
                        .zip(data.to_le_bytes())
                    {
                        *byte &= new;
                    }
                }
                Operation::ErasePage(page) => self.array[page as usize..][..PAGE].fill(0xff),
                Operation::EraseAll => self.array.fill(0xff),
            }
        }
        if self.busy.is_none() && self.is_detached() {
            self.start(now);
        }
    }

    /// Start the next operation the FIFOs hold.
    fn start(&mut self, now: u64) {
        let Some(&address) = self.addresses.front() else {
            return;
        };
        match self.command.read_as_enum(COMMAND::MODE) {
            Some(COMMAND::MODE::Value::Read) if self.data.len() < FIFO => {
                let word = self.array.get(address as usize..address as usize + 4);
                let word = word.map_or(u32::MAX, |w| {
                    u32::from_le_bytes(w.try_into().expect("four bytes"))
                });
                self.data.push_back(word);
                self.advance_address();
            }
            Some(COMMAND::MODE::Value::Program) => {
                let Some(data) = self.data.pop_front() else {
                    return;
                };
                self.advance_address();
                if address < BOOT_BLOCK && self.boot_locked() {
                    self.errors.modify(STATUS::PROTECT_ERR::SET);
                } else {
                    self.begin(Operation::Program { address, data }, now + PROGRAM_NS);
                }
            }
            Some(COMMAND::MODE::Value::Erase) => {
                self.addresses.pop_front();
                let all = address & MASS_ERASE == MASS_ERASE;
                if self.boot_locked() && (all || address < BOOT_BLOCK) {
                    self.errors.modify(STATUS::PROTECT_ERR::SET);
                } else if all {
                    self.begin(Operation::EraseAll, now + ERASE_ALL_NS);
                } else {
                    let page = address & !(PAGE as u32 - 1);
                    self.begin(Operation::ErasePage(page), now + ERASE_PAGE_NS);
                }
            }
            _ => {}
        }
    }

    fn begin(&mut self, operation: Operation, until: u64) {
        self.busy = Some((operation, until));
        self.activity = true;
    }

    /// Burst mode moves on to the next dword (§14.9.3.2).
    fn advance_address(&mut self) {
        if let Some(address) = self.addresses.pop_front()
            && self.command.is_set(COMMAND::BURST)
            && self.addresses.is_empty()
        {
            self.addresses.push_back(address + 4);
        }
    }

    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        if size != 4 {
            return None;
        }
        Some(match addr - BASE {
            0x00 => self.data.pop_front()?,
            0x04 => *self.addresses.front()?,
            0x08 => self.command.get(),
            0x0c => {
                let status = STATUS::BUSY.val(self.busy.is_some().into())
                    + STATUS::DATA_FULL.val((self.data.len() == FIFO).into())
                    + STATUS::ADDRESS_FULL.val((self.addresses.len() == FIFO).into())
                    + STATUS::BOOT_LOCK.val(self.boot_locked().into());
                self.errors.get() | status.value
            }
            0x10 => self.config.get(),
            // Loaded from the flash's dword at 0xffc.
            0x14 => self.initialization(),
            _ => return None,
        })
    }

    fn initialization(&self) -> u32 {
        self.array.get(0xffc..0x1000).map_or(u32::MAX, |w| {
            u32::from_le_bytes(w.try_into().expect("four bytes"))
        })
    }

    pub fn write(&mut self, addr: u32, size: u8, value: u32, now: u64) -> bool {
        let accepted = size == 4 && self.write_register(addr, value);
        // Busy is up by the time the EC can read the status.
        if self.busy.is_none() && self.is_detached() {
            self.start(now);
        }
        accepted
    }

    fn write_register(&mut self, addr: u32, value: u32) -> bool {
        match addr - BASE {
            0x00 if self.data.len() == FIFO => self.errors.modify(STATUS::BUSY_ERR::SET),
            0x00 => self.data.push_back(value),
            0x04 if self.addresses.len() == FIFO => self.errors.modify(STATUS::BUSY_ERR::SET),
            0x04 => {
                let in_array = ((value & !3) as usize) < self.array.len();
                if value & 3 != 0 || !in_array && value & MASS_ERASE != MASS_ERASE {
                    return false;
                }
                self.addresses.push_back(value);
            }
            0x08 => return self.write_command(value),
            0x0c => {
                let left = self.errors.get() & !value;
                self.errors.set(left);
            }
            0x10 => {
                let writable = CONFIG::REG_CTL_EN::SET + CONFIG::BOOT_LOCK::SET;
                if value & !writable.value != 0 {
                    return false;
                }
                self.config.set(value);
                if !self.config.is_set(CONFIG::REG_CTL_EN) {
                    self.command.modify(COMMAND::REG_CTL::CLEAR);
                }
            }
            _ => return false,
        }
        true
    }

    fn write_command(&mut self, value: u32) -> bool {
        if value & !0x107 != 0 {
            return false;
        }
        if self.busy.is_some() {
            self.errors.modify(STATUS::BUSY_ERR::SET);
            return true;
        }
        let standby = self.command.matches_all(COMMAND::MODE::Standby);
        self.command.set(value);
        if !self.config.is_set(CONFIG::REG_CTL_EN) {
            self.command.modify(COMMAND::REG_CTL::CLEAR);
        }
        // Modes change only through standby (§14.9.1).
        if !standby && !self.command.matches_all(COMMAND::MODE::Standby) {
            self.errors.modify(STATUS::CMD_ERR::SET);
            self.command.modify(COMMAND::MODE::Standby);
        }
        if self.command.matches_all(COMMAND::MODE::Standby) {
            self.addresses.clear();
            self.data.clear();
        }
        true
    }
}
