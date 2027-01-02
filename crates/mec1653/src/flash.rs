//! Embedded flash and its register interface (DS00001592B Ch. 14, MEC1632
//! sibling; the array is the MEC1653's 280 KiB).
//!
//! The EC owns the registers. Handing them to the host (`Host_Ctl`) and the
//! host's way to hand them back (`EC_Int`) are not modeled and rejected, as
//! are the read-protect modes.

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
/// The address bits that Read and Program mode look at (§14.12.2).
const DWORD_ADDRESS: u32 = (1 << 19) - 1;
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
    /// Program or Erase mode was entered since the last `take_activity`.
    activity: bool,
    /// Embedded Flash Initialization: the dword at 0xffc at power-on
    /// (§14.10.4). Programming it shows only after the next one.
    initialization: u32,
}

impl Flash {
    pub fn new(array: Vec<u8>) -> Self {
        let initialization = array.get(0xffc..0x1000).map_or(u32::MAX, |w| {
            u32::from_le_bytes(w.try_into().expect("four bytes"))
        });
        Self {
            initialization,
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
        // An EC reset is not the power-on that loads the initialization word.
        *self = Self {
            initialization: self.initialization,
            ..Self::new(std::mem::take(&mut self.array))
        };
    }

    /// GIRQ15 error sources (§14.5), asserted while the bit is.
    pub fn error_irqs(&self) -> u32 {
        [
            (STATUS::BUSY_ERR, 1 << 5),
            (STATUS::CMD_ERR, 1 << 6),
            (STATUS::PROTECT_ERR, 1 << 7),
        ]
        .into_iter()
        .filter(|(error, _)| self.errors.is_set(*error))
        .fold(0, |irqs, (_, irq)| irqs | irq)
    }

    pub fn take_activity(&mut self) -> bool {
        std::mem::take(&mut self.activity)
    }

    fn boot_locked(&self) -> bool {
        self.config.is_set(CONFIG::BOOT_LOCK)
    }

    pub fn tick(&mut self, now: u64) {
        if let Some((operation, _)) = self.busy.take_if(|(_, until)| now >= *until) {
            // The heads move on when the array is done with them (§14.9.3).
            if let Operation::Program { .. } = operation {
                self.data.pop_front();
                self.advance_address();
            } else {
                self.addresses.pop_front();
            }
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
                let word = &self.array[address as usize..][..4];
                let word = u32::from_le_bytes(word.try_into().expect("four bytes"));
                self.data.push_back(word);
                self.advance_address();
            }
            Some(COMMAND::MODE::Value::Program) => {
                let Some(&data) = self.data.front() else {
                    return;
                };
                if address < BOOT_BLOCK && self.boot_locked() {
                    self.errors.modify(STATUS::PROTECT_ERR::SET);
                    self.data.pop_front();
                    self.advance_address();
                } else {
                    self.begin(Operation::Program { address, data }, now + PROGRAM_NS);
                }
            }
            Some(COMMAND::MODE::Value::Erase) => {
                let all = address & MASS_ERASE == MASS_ERASE;
                if self.boot_locked() && (all || address < BOOT_BLOCK) {
                    self.errors.modify(STATUS::PROTECT_ERR::SET);
                    self.addresses.pop_front();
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
    }

    fn advance_address(&mut self) {
        self.addresses.pop_front();
        self.fill_tail();
    }

    /// Burst keeps the next dword's address in the tail while the head is
    /// valid (§14.9.2.2, §14.9.3.2). Guess: none after the array's last.
    fn fill_tail(&mut self) {
        let erase = self.command.matches_all(COMMAND::MODE::Erase);
        if self.command.is_set(COMMAND::BURST)
            && !erase
            && let (1, Some(&head)) = (self.addresses.len(), self.addresses.front())
            && self.holds_dword(head + 4)
        {
            self.addresses.push_back(head + 4);
        }
    }

    fn holds_dword(&self, address: u32) -> bool {
        address as usize + 4 <= self.array.len()
    }

    /// The address as the current mode takes it, if the array has it.
    fn decode_address(&self, value: u32) -> Option<u32> {
        if value & 3 != 0 {
            return None;
        }
        if self.command.matches_all(COMMAND::MODE::Erase) {
            let mass = value & MASS_ERASE == MASS_ERASE;
            let page = value as usize & !(PAGE - 1);
            return (mass || page + PAGE <= self.array.len()).then_some(value);
        }
        let address = value & DWORD_ADDRESS;
        self.holds_dword(address).then_some(address)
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
            0x14 => self.initialization,
            _ => return None,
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
                let Some(address) = self.decode_address(value) else {
                    return false;
                };
                self.addresses.push_back(address);
                self.fill_tail();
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
        // Standby flushes the FIFOs, and on the way out of it only what is
        // written from then on counts (§14.9.1).
        self.addresses.clear();
        self.data.clear();
        self.activity |= self.command.matches_all(COMMAND::MODE::Program)
            || self.command.matches_all(COMMAND::MODE::Erase);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DATA: u32 = BASE;
    const ADDRESS: u32 = BASE + 4;
    const STATUS: u32 = BASE + 0xc;
    const LEN: usize = 0x46000;
    const ADDRESS_FULL: u32 = 1 << 2;
    const REG_CTL: u32 = 0x100;

    fn in_mode(mode: u32) -> Flash {
        in_mode_of(LEN, mode)
    }

    fn in_mode_of(len: usize, mode: u32) -> Flash {
        let mut flash = Flash::new((0..len).map(|i| (i / 4) as u8).collect());
        assert!(flash.write(BASE + 0x10, 4, 1, 0));
        assert!(flash.write(BASE + 8, 4, REG_CTL | mode, 0));
        flash
    }

    #[test]
    fn a_mass_erase_address_is_one_only_in_erase_mode() {
        let (program, erase) = (2, 3);
        let mut flash = in_mode(program);
        assert!(flash.write(ADDRESS, 4, MASS_ERASE, 0));
        assert!(flash.write(DATA, 4, 0, 0));
        flash.tick(PROGRAM_NS);
        assert_eq!(flash.bytes()[..4], [0; 4]);
        assert_eq!(flash.bytes()[4..8], [1; 4]);
        // The last dword exists, the one after it does not.
        assert!(flash.write(ADDRESS, 4, LEN as u32 - 4, PROGRAM_NS));
        assert!(!flash.write(ADDRESS, 4, LEN as u32, PROGRAM_NS));

        let mut flash = in_mode(erase);
        assert!(!flash.write(ADDRESS, 4, LEN as u32, 0));
        assert!(flash.write(ADDRESS, 4, MASS_ERASE, 0));
        flash.tick(ERASE_ALL_NS);
        assert!(flash.bytes().iter().all(|b| *b == 0xff));

        // An image that ends inside a page has no such page to erase.
        let mut flash = in_mode_of(PAGE + 4, erase);
        assert!(!flash.write(ADDRESS, 4, PAGE as u32, 0));
        assert!(flash.write(ADDRESS, 4, PAGE as u32 - 4, 0));
        flash.tick(ERASE_PAGE_NS);
        assert_eq!(flash.bytes()[PAGE - 1], 0xff);
    }

    #[test]
    fn burst_keeps_the_address_tail_filled() {
        let (burst_read, burst_program) = (5, 6);
        let mut flash = in_mode(burst_program);
        assert!(flash.write(ADDRESS, 4, 0x2000, 0));
        assert_eq!(flash.read(STATUS, 4), Some(ADDRESS_FULL));

        let mut flash = in_mode(burst_read);
        assert!(flash.write(ADDRESS, 4, LEN as u32 - 12, 0));
        let mut now = 0;
        for i in (1..=3).rev() {
            for _ in 0..2 {
                now += 1;
                flash.tick(now);
            }
            let want = u32::from_le_bytes([((LEN / 4 - i) & 0xff) as u8; 4]);
            assert_eq!(flash.read(DATA, 4), Some(want));
        }
        flash.tick(now + 1);
        assert_eq!(flash.read(DATA, 4), None);
    }
}
