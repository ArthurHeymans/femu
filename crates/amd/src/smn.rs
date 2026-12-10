//! AMD System Management Network (SMN) register fabric.
//!
//! Reached indirectly through host bridge `00:00.0` index/data register pairs
//! (`0x60`/`0x64`, `0xb8`/`0xbc`, `0xc4`/`0xc8`). Unmodelled registers retain
//! written values in a backing map so firmware read-modify-write sequences
//! behave consistently.

use std::collections::BTreeMap;
use std::rc::Rc;

/// PSP fTPM / TEE mailbox command trigger (`MP0_C2PMSG_7`).
const MP0_FTPM_CMD: u32 = 0x0381_051c;

/// PSP / MP0 C2P mailbox command/status register (`MP0_C2PMSG_28`).
const MP0_C2P_CMD: u32 = 0x0381_0570;
/// PSP / MP0 C2P mailbox buffer address low (`MP0_C2PMSG_29`).
const MP0_C2P_BUF_LO: u32 = 0x0381_0574;
/// PSP / MP0 C2P mailbox buffer address high (`MP0_C2PMSG_30`).
const MP0_C2P_BUF_HI: u32 = 0x0381_0578;

/// PSP / MP0 C2P ready bit.
const C2P_READY: u32 = 1 << 31;

/// Phoenix MP1 (SMU) C2P mailbox registers (BIOS-to-SMU).
const MP1_C2P_MSG: u32 = 0x03b1_0528;
const MP1_C2P_RESP: u32 = 0x03b1_0578;
const MP1_C2P_MSG_ALT: u32 = 0x03b1_0530;
const MP1_C2P_RESP_ALT: u32 = 0x03b1_057c;

/// SMU response code: OK.
const SMU_RESP_OK: u32 = 1;

/// Phoenix MPIO C2P mailbox command/status and doorbell registers.
const MPIO_C2P_CMD: u32 = 0x0c91_09c8;
const MPIO_C2P_DOORBELL: u32 = 0x0c91_0554;
const MPIO_READY_OK: u32 = 0x8000_0001;

/// NBIO PSP BAR low/high SMN addresses (`NBIFMM::PSP_BASE_ADDR_LO/HI`).
pub const NBIO_PSP_BAR_LO: u32 = 0x13b1_02e0;
pub const NBIO_PSP_BAR_HI: u32 = 0x13b1_02e4;

/// State of the SMN register fabric for one die.
pub struct Smn {
    regs: BTreeMap<u32, u32>,
    /// SPI flash backing the 64 MiB SMN ROM window (`0x4400_0000..0x4800_0000`).
    flash: Rc<[u8]>,
    /// PSP C2P mailbox command/status register.
    pub psp_cmd: u32,
    pub psp_buf_lo: u32,
    pub psp_buf_hi: u32,
    /// Pending PSP C2P command that requires DRAM/flash access in `Phoenix::tick`.
    pub pending_psp_cmd: Option<(u8, u64)>,
    /// SMU MP1 mailbox response registers.
    pub smu_resp: u32,
    pub smu_resp_alt: u32,
    /// MPIO C2P mailbox response register.
    pub mpio_resp: u32,
}

impl Smn {
    pub fn new(flash: Rc<[u8]>) -> Self {
        let mut regs = BTreeMap::new();
        // MP0_C2PMSG_37 / PSP feature flags: report normal boot (not recovery).
        regs.insert(0x0381_0594, 0);
        Self {
            regs,
            flash,
            psp_cmd: C2P_READY,
            psp_buf_lo: 0,
            psp_buf_hi: 0,
            pending_psp_cmd: None,
            smu_resp: SMU_RESP_OK,
            smu_resp_alt: SMU_RESP_OK,
            mpio_resp: MPIO_READY_OK,
        }
    }
}

impl Default for Smn {
    fn default() -> Self {
        Self::new(Rc::from([]))
    }
}

impl Smn {
    pub fn read(&mut self, addr: u32) -> u32 {
        let aligned = addr & !3;
        // 64 MiB SMN SPI ROM window (0x4400_0000..0x4800_0000), wrapping at flash size.
        if (0x4400_0000..0x4800_0000).contains(&aligned) && !self.flash.is_empty() {
            let off = ((aligned - 0x4400_0000) as usize) % self.flash.len();
            if off + 4 <= self.flash.len() {
                return u32::from_le_bytes(self.flash[off..off + 4].try_into().unwrap());
            }
            return 0xffff_ffff;
        }
        match aligned {
            MP0_C2P_CMD => self.psp_cmd,
            MP0_C2P_BUF_LO => self.psp_buf_lo,
            MP0_C2P_BUF_HI => self.psp_buf_hi,
            MP1_C2P_RESP => self.smu_resp,
            MP1_C2P_RESP_ALT => self.smu_resp_alt,
            MPIO_C2P_CMD => self.mpio_resp,
            _ => self.regs.get(&aligned).copied().unwrap_or(0),
        }
    }

    pub fn write(&mut self, addr: u32, value: u32) {
        let aligned = addr & !3;
        match aligned {
            MP0_FTPM_CMD => {
                if value != 0 {
                    eprintln!("[smn] PSP fTPM/TEE cmd={value:#x}");
                }
                self.regs.insert(aligned, 0);
            }
            MP0_C2P_CMD => {
                let cmd = ((value >> 16) & 0xff) as u8;
                let buf = u64::from(self.psp_buf_lo) | (u64::from(self.psp_buf_hi) << 32);
                if cmd != 0 {
                    eprintln!(
                        "[smn] PSP C2P cmd={cmd:#04x} buf={:#010x}_{:08x}",
                        self.psp_buf_hi, self.psp_buf_lo
                    );
                }
                if matches!(cmd, 0x50 | 0x51) {
                    // Defer to Phoenix::tick so we can update DRAM/flash backing.
                    self.pending_psp_cmd = Some((cmd, buf));
                    self.psp_cmd = value & !C2P_READY;
                } else {
                    self.psp_cmd = C2P_READY;
                }
            }
            MP0_C2P_BUF_LO => self.psp_buf_lo = value,
            MP0_C2P_BUF_HI => self.psp_buf_hi = value,
            MP1_C2P_MSG => {
                eprintln!("[smn] SMU MP1 msg={value:#x}");
                self.smu_resp = SMU_RESP_OK;
                self.regs.insert(aligned, value);
            }
            MP1_C2P_RESP => self.smu_resp = value,
            MP1_C2P_MSG_ALT => {
                eprintln!("[smn] SMU MP1(alt) msg={value:#x}");
                self.smu_resp_alt = SMU_RESP_OK;
                self.regs.insert(aligned, value);
            }
            MP1_C2P_RESP_ALT => self.smu_resp_alt = value,
            MPIO_C2P_CMD => {
                let cmd = (value >> 8) & 0xff;
                eprintln!("[smn] MPIO cmd={cmd:#04x}");
                self.mpio_resp = MPIO_READY_OK;
                // MPIO cmd 0x07 returns status=1 in arg0 (0x0c91_09cc).
                if cmd == 0x07 {
                    self.regs.insert(0x0c91_09cc, 1);
                }
                self.regs.insert(aligned, value);
            }
            MPIO_C2P_DOORBELL => {
                self.mpio_resp = MPIO_READY_OK;
            }
            _ => {
                self.regs.insert(aligned, value);
            }
        }
    }

    pub fn set(&mut self, addr: u32, value: u32) {
        self.regs.insert(addr & !3, value);
    }

    pub fn complete_psp_cmd(&mut self, status: u16) {
        self.pending_psp_cmd = None;
        self.psp_cmd = C2P_READY | u32::from(status);
    }

    /// Returns the enabled 32-bit PSP BAR base address from `NBIO_PSP_BAR_LO`, if enabled.
    pub fn psp_bar_base(&self) -> Option<u64> {
        let lo = self.regs.get(&NBIO_PSP_BAR_LO).copied().unwrap_or(0);
        if lo & 1 != 0 {
            Some(u64::from(lo & 0xfff0_0000))
        } else {
            None
        }
    }
}

/// MMIO view of the PSP BAR (`0x0380_0000 + offset` in SMN).
pub struct PspBarView<'a>(pub &'a mut Smn);

impl femu_bus::Device for PspBarView<'_> {
    fn read(&mut self, offset: u64, width: femu_bus::Width) -> u64 {
        let aligned = (offset as u32) & !3;
        let shift = (offset & 3) * 8;
        let val = self.0.read(0x0380_0000 + aligned);
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: femu_bus::Width, value: u64) {
        let aligned = (offset as u32) & !3;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let shifted = ((value as u32) << shift) & mask;
        let cur = if width == femu_bus::Width::B4 {
            0
        } else {
            self.0.read(0x0380_0000 + aligned)
        };
        self.0
            .write(0x0380_0000 + aligned, (cur & !mask) | shifted);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("mp0[{:#010x}]", 0x0380_0000 + (offset & !3)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smu_psp_and_mpio_mailboxes_complete_with_ok() {
        let mut smn = Smn::new(Rc::from([]));

        // SMU BIOS mailbox: write command, verify response = 1 (OK).
        smn.write(MP1_C2P_MSG, 0x01);
        assert_eq!(smn.read(MP1_C2P_RESP), SMU_RESP_OK);

        // PSP C2P mailbox: write command with ready=0, verify ready bit (bit 31) is set and status=0.
        smn.write(MP0_C2P_CMD, 0x001b_0000);
        let st = smn.read(MP0_C2P_CMD);
        assert_ne!(st & C2P_READY, 0, "PSP C2P ready bit set");
        assert_eq!(st & 0xffff, 0, "PSP C2P status OK");

        // MPIO mailbox: write command + doorbell, verify MPIO_READY_OK.
        smn.write(MPIO_C2P_CMD, 0x21 << 16);
        smn.write(MPIO_C2P_DOORBELL, 1);
        assert_eq!(smn.read(MPIO_C2P_CMD), MPIO_READY_OK);
    }
}
