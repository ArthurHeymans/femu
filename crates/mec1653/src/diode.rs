//! The remote-diode temperature monitor at 0xf04c00 (NM-B501 sheet 56, DP/DN
//! pins). No public manual covers it. Writes are stored; a register the EC
//! has not written reads as bits no model drives.

const BASE: u32 = 0xf04c00;
const LEN: usize = 0x100;

pub(crate) struct Diodes([Option<u8>; LEN]);

impl Default for Diodes {
    fn default() -> Self {
        Self([None; LEN])
    }
}

impl Diodes {
    fn slot(&mut self, addr: u32, size: u8) -> Option<&mut Option<u8>> {
        let offset = addr.checked_sub(BASE)? as usize;
        (size == 1).then(|| self.0.get_mut(offset))?
    }

    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        self.slot(addr, size).map(|s| s.unwrap_or(0).into())
    }

    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        let Some(slot) = self.slot(addr, size) else {
            return false;
        };
        *slot = Some(value as u8);
        true
    }

    pub fn undetermined(&mut self, addr: u32) -> u32 {
        match self.slot(addr, 1) {
            Some(None) => 0xff,
            _ => 0,
        }
    }
}
