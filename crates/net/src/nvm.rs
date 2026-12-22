//! Intel GbE non-volatile memory: discrete EEPROM (EERD) and ICH/PCH/SPT GbE flash.

use femu_bus::{Device, Reg, Width};

use crate::model::{MacFamily, NvmBank, NvmKind};
use crate::regs::{GFPREG, HSFCTL, HSFSTS};
use crate::violation::NetViolation;

const SECTOR_SIZE: usize = 4096;
/// Non-zero GbE region base sector for BAR1 parts (ICH8–LPT) so drivers must
/// honor `GFPREG.BASE` instead of assuming offset 0.
const BAR1_BASE_SECTOR: u32 = 1;
const BAR1_LIMIT_SECTOR: u32 = 2;
/// SPT+ has no `GFPREG`; flash addresses are region-relative starting at 0.
const SPT_BASE_SECTOR: u32 = 0;
const SPT_LIMIT_SECTOR: u32 = 1;

/// Non-volatile memory backing an Intel GbE controller.
#[derive(Debug, Clone)]
pub enum Nvm {
    Eeprom([u16; 64]),
    Internal,
    Flash(GbeFlash),
}

impl Nvm {
    pub fn build(family: MacFamily, mac: [u8; 6], active_bank: NvmBank) -> Self {
        match family.spec().nvm {
            NvmKind::Flashless => Self::Internal,
            NvmKind::Eerd => Self::Eeprom(build_discrete_eeprom(mac, family.spec().device_id)),
            NvmKind::FlashBar1 | NvmKind::FlashBar0E000 => {
                Self::Flash(GbeFlash::new(family, mac, active_bank))
            }
        }
    }

    pub fn read_eeprom_word(&self, addr: u16) -> u16 {
        match self {
            Self::Eeprom(words) => words.get(usize::from(addr)).copied().unwrap_or(0xFFFF),
            Self::Internal | Self::Flash(_) => 0xFFFF,
        }
    }

    pub fn flash_mut(&mut self) -> Option<&mut GbeFlash> {
        match self {
            Self::Flash(f) => Some(f),
            Self::Internal | Self::Eeprom(_) => None,
        }
    }
}

/// Hardware-sequencing GbE SPI flash controller (ICH8–LPT BAR1 and SPT BAR0+0xE000).
#[derive(Debug, Clone)]
pub struct GbeFlash {
    base_sector: u32,
    limit_sector: u32,
    /// Raw NOR image up to `(limit_sector + 1) * SECTOR_SIZE`.
    image: Vec<u8>,
    hsfsts: u16,
    hsfctl: u16,
    faddr: u32,
    fdata0: u32,
    pending_violations: Vec<NetViolation>,
}

impl GbeFlash {
    pub fn new(family: MacFamily, mac: [u8; 6], active_bank: NvmBank) -> Self {
        let (base_sector, limit_sector) = if family.is_spt() {
            (SPT_BASE_SECTOR, SPT_LIMIT_SECTOR)
        } else {
            (BAR1_BASE_SECTOR, BAR1_LIMIT_SECTOR)
        };
        let base_addr = (base_sector as usize) * SECTOR_SIZE;
        let end_addr = ((limit_sector as usize) + 1) * SECTOR_SIZE;
        let mut image = vec![0xFFu8; end_addr];
        let bank_words = build_ich_flash_bank(family, mac);
        let bank_offset = match active_bank {
            NvmBank::Bank0 => base_addr,
            NvmBank::Bank1 => base_addr + SECTOR_SIZE,
        };
        for (i, word) in bank_words.iter().enumerate() {
            let off = bank_offset + i * 2;
            image[off..off + 2].copy_from_slice(&word.to_le_bytes());
        }

        let mut init_sts = Reg::<u32, HSFSTS::Register>::new(0);
        init_sts.write(HSFSTS::FDV::SET);

        Self {
            base_sector,
            limit_sector,
            image,
            hsfsts: init_sts.get() as u16,
            hsfctl: 0,
            faddr: 0,
            fdata0: 0,
            pending_violations: Vec::new(),
        }
    }

    pub fn take_violations(&mut self) -> Vec<NetViolation> {
        std::mem::take(&mut self.pending_violations)
    }

    fn base_addr(&self) -> usize {
        (self.base_sector as usize) * SECTOR_SIZE
    }

    fn end_addr(&self) -> usize {
        ((self.limit_sector as usize) + 1) * SECTOR_SIZE
    }

    fn gfpreg_value(&self) -> u32 {
        let mut r = Reg::<u32, GFPREG::Register>::new(0);
        r.write(GFPREG::BASE.val(self.base_sector) + GFPREG::LIMIT.val(self.limit_sector));
        r.get()
    }

    fn execute_cycle(&mut self) {
        let mut sts = Reg::<u32, HSFSTS::Register>::new(u32::from(self.hsfsts));
        if sts.is_set(HSFSTS::SCIP) {
            self.pending_violations
                .push(NetViolation::FlashBusyCollision);
            return;
        }
        let ctl = Reg::<u32, HSFCTL::Register>::new(u32::from(self.hsfctl));
        let count = (ctl.read(HSFCTL::FDBC) as usize) + 1;
        let addr = (self.faddr & 0x01FF_FFFF) as usize;
        let base_addr = self.base_addr();
        let end_addr = self.end_addr();

        if addr < base_addr || addr.saturating_add(count) > end_addr {
            self.pending_violations.push(NetViolation::FlashOutOfRange {
                offset: addr as u32,
                limit: end_addr as u32,
            });
            sts.modify(HSFSTS::FCERR::SET + HSFSTS::FDONE::SET);
            self.hsfsts = sts.get() as u16;
            self.hsfctl &= !1; // clear FGO
            return;
        }

        match ctl.read_as_enum(HSFCTL::FCYCLE) {
            Some(HSFCTL::FCYCLE::Value::Read) => {
                let mut buf = [0u8; 4];
                let n = count.min(4);
                buf[..n].copy_from_slice(&self.image[addr..addr + n]);
                self.fdata0 = u32::from_le_bytes(buf);
                sts.modify(HSFSTS::FDONE::SET + HSFSTS::FCERR::CLEAR);
            }
            Some(HSFCTL::FCYCLE::Value::Write) => {
                // Real NOR flash programming can only clear bits (1 -> 0).
                let bytes = self.fdata0.to_le_bytes();
                let n = count.min(4);
                for (dst, &byte) in self.image[addr..addr + n].iter_mut().zip(&bytes[..n]) {
                    *dst &= byte;
                }
                sts.modify(HSFSTS::FDONE::SET + HSFSTS::FCERR::CLEAR);
            }
            Some(HSFCTL::FCYCLE::Value::Erase) => {
                let sector_base = addr & !(SECTOR_SIZE - 1);
                if sector_base >= base_addr && sector_base + SECTOR_SIZE <= end_addr {
                    self.image[sector_base..sector_base + SECTOR_SIZE].fill(0xFF);
                    sts.modify(HSFSTS::FDONE::SET + HSFSTS::FCERR::CLEAR);
                } else {
                    sts.modify(HSFSTS::FCERR::SET + HSFSTS::FDONE::SET);
                }
            }
            None => {
                sts.modify(HSFSTS::FCERR::SET + HSFSTS::FDONE::SET);
            }
        }
        self.hsfsts = sts.get() as u16;
        self.hsfctl &= !1; // clear FGO
    }

    /// Read a register inside the GbE flash window (BAR1 offset `0x00..0x20` or SPT `0xE000..0xE020`).
    pub fn read_reg(&self, offset: u64, width: Width) -> u64 {
        match (offset, width) {
            (0x00, Width::B4) => u64::from(self.gfpreg_value()),
            (0x04, Width::B2) => u64::from(self.hsfsts),
            (0x06, Width::B2) => u64::from(self.hsfctl),
            (0x04, Width::B4) => u64::from(self.hsfsts) | (u64::from(self.hsfctl) << 16),
            (0x08, Width::B4) => u64::from(self.faddr),
            (0x10, Width::B4) => u64::from(self.fdata0),
            (0x10, Width::B2) => u64::from(self.fdata0 & 0xFFFF),
            (0x12, Width::B2) => u64::from((self.fdata0 >> 16) & 0xFFFF),
            _ => 0,
        }
    }

    /// Write a register inside the GbE flash window.
    pub fn write_reg(&mut self, offset: u64, width: Width, value: u64) {
        match (offset, width) {
            (0x04, Width::B2) => {
                // W1C bits: FDONE(0), FCERR(1), AEL(2).
                let clear = (value as u16) & 0x0007;
                self.hsfsts &= !clear;
            }
            (0x06, Width::B2) => {
                self.hsfctl = value as u16;
                if self.hsfctl & 1 != 0 {
                    self.execute_cycle();
                }
            }
            (0x04, Width::B4) => {
                let clear = (value as u16) & 0x0007;
                self.hsfsts &= !clear;
                self.hsfctl = (value >> 16) as u16;
                if self.hsfctl & 1 != 0 {
                    self.execute_cycle();
                }
            }
            (0x08, Width::B4) => {
                self.faddr = (value as u32) & 0x01FF_FFFF;
            }
            (0x10, Width::B4) => {
                self.fdata0 = value as u32;
            }
            (0x10, Width::B2) => {
                self.fdata0 = (self.fdata0 & 0xFFFF_0000) | (value as u32 & 0xFFFF);
            }
            (0x12, Width::B2) => {
                let mut bytes = self.fdata0.to_le_bytes();
                bytes[2..4].copy_from_slice(&value.to_le_bytes()[..2]);
                self.fdata0 = u32::from_le_bytes(bytes);
            }
            _ => {}
        }
    }
}

impl Device for GbeFlash {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.read_reg(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.write_reg(offset, width, value);
    }

    fn reset(&mut self) {
        let mut init_sts = Reg::<u32, HSFSTS::Register>::new(0);
        init_sts.write(HSFSTS::FDV::SET);
        self.hsfsts = init_sts.get() as u16;
        self.hsfctl = 0;
        self.faddr = 0;
        self.fdata0 = 0;
    }
}

fn finalize_nvm_checksum(words: &mut [u16; 64]) {
    let sum: u16 = words[..63].iter().fold(0u16, |acc, &w| acc.wrapping_add(w));
    words[63] = 0xBABA_u16.wrapping_sub(sum);
}

fn build_discrete_eeprom(mac: [u8; 6], device_id: u16) -> [u16; 64] {
    let mut words = [0u16; 64];
    words[0] = u16::from_le_bytes([mac[0], mac[1]]);
    words[1] = u16::from_le_bytes([mac[2], mac[3]]);
    words[2] = u16::from_le_bytes([mac[4], mac[5]]);
    words[0x0A] = 0x0402;
    words[0x0B] = device_id;
    words[0x0C] = 0x8086;
    words[0x0D] = device_id;
    words[0x0F] = 0x0040;
    finalize_nvm_checksum(&mut words);
    words
}

fn build_ich_flash_bank(family: MacFamily, mac: [u8; 6]) -> [u16; 64] {
    let mut words = [0u16; 64];
    words[0] = u16::from_le_bytes([mac[0], mac[1]]);
    words[1] = u16::from_le_bytes([mac[2], mac[3]]);
    words[2] = u16::from_le_bytes([mac[4], mac[5]]);
    // Factory valid-checksum indicator flags so drivers don't trigger a full
    // bank-to-bank NVM rewrite on probe.
    if matches!(family, MacFamily::Lpt | MacFamily::Spt { .. }) {
        words[0x03] = 0x0001;
    } else {
        words[0x19] = 0x0040;
    }
    // Signature bits [15:14] = 0b10 in word 0x13 mark this bank as valid.
    words[0x13] = 0x8000;
    finalize_nvm_checksum(&mut words);
    words
}
