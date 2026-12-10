//! AMD System Management Network (SMN) register fabric.
//!
//! Reached indirectly through host bridge `00:00.0` index/data register pairs
//! (`0x60`/`0x64`, `0xb8`/`0xbc`, `0xc4`/`0xc8`). Unmodelled registers retain
//! written values in a backing map so firmware read-modify-write sequences
//! behave consistently.

use std::cell::RefCell;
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
const NBIO_IOAPIC_BAR_LO: u32 = 0x13b1_02f0;
pub const NBIO_PSP_BAR_HI: u32 = 0x13b1_02e4;

/// State of the SMN register fabric for one die.
pub struct Smn {
    regs: BTreeMap<u32, u32>,
    /// Shared SPI flash backing the 64 MiB SMN ROM window (`0x4400_0000..0x4800_0000`).
    flash: Rc<RefCell<Vec<u8>>>,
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
    /// What the MPIO firmware model keeps between requests: the ASK count
    /// of the last TRANSFER_ASK and the phase of the last SETUP_LINK.
    mpio_asks: u32,
    mpio_phase: u32,
    /// A GET_ASK waiting for [`Smn::take_mpio_get_ask`]: the ASK buffer.
    mpio_get_ask: Option<u64>,
}

/// A GET_ASK the chipset completes against RAM: the ASKs at `buffer`, the
/// SETUP_LINK `phase` they come back from.
#[derive(Debug, Clone, Copy)]
pub struct MpioGetAsk {
    pub buffer: u64,
    pub count: u32,
    pub phase: u32,
}

/// MPIO argument registers (`0x0c91_09cc + 4 * n`).
const MPIO_ARG: u32 = 0x0c91_09cc;

impl Smn {
    pub fn new(flash: Rc<RefCell<Vec<u8>>>) -> Self {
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
            mpio_asks: 0,
            mpio_phase: 0,
            mpio_get_ask: None,
        }
    }
}

impl Default for Smn {
    fn default() -> Self {
        Self::new(Rc::new(RefCell::new(Vec::new())))
    }
}

impl Smn {
    pub fn read(&mut self, addr: u32) -> u32 {
        let aligned = addr & !3;
        // 64 MiB SMN SPI ROM window (0x4400_0000..0x4800_0000), wrapping at flash size.
        if (0x4400_0000..0x4800_0000).contains(&aligned) {
            let flash = self.flash.borrow();
            if !flash.is_empty() {
                let off = ((aligned - 0x4400_0000) as usize) % flash.len();
                if off + 4 <= flash.len() {
                    return u32::from_le_bytes(flash[off..off + 4].try_into().unwrap());
                }
                return 0xffff_ffff;
            }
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
                let arg = |n: u32| self.regs.get(&(MPIO_ARG + 4 * n)).copied().unwrap_or(0);
                match cmd {
                    // TRANSFER_ASK: the ASK count in argument 4.
                    0x07 => self.mpio_asks = arg(4),
                    // SETUP_LINK: the phase in argument 0.
                    0x04 => self.mpio_phase = arg(0),
                    // GET_ASK: the buffer in argument 1, filled by the chipset.
                    0x03 => self.mpio_get_ask = Some(u64::from(arg(1))),
                    _ => {}
                }
                self.mpio_resp = if self.mpio_get_ask.is_some() {
                    0
                } else {
                    MPIO_READY_OK
                };
                // MPIO cmd 0x07 returns status=1 in arg0 (0x0c91_09cc).
                if cmd == 0x07 {
                    self.regs.insert(0x0c91_09cc, 1);
                }
                self.regs.insert(aligned, value);
            }
            MPIO_C2P_DOORBELL => {
                if self.mpio_get_ask.is_none() {
                    self.mpio_resp = MPIO_READY_OK;
                }
            }
            _ => {
                self.regs.insert(aligned, value);
            }
        }
    }

    /// The GET_ASK MPIO is busy with, for the chipset to complete against
    /// RAM; [`Smn::mpio_done`] then reports it.
    pub fn take_mpio_get_ask(&mut self) -> Option<MpioGetAsk> {
        let buffer = self.mpio_get_ask.take()?;
        Some(MpioGetAsk {
            buffer,
            count: self.mpio_asks,
            phase: self.mpio_phase,
        })
    }

    /// MPIO finished its request.
    pub fn mpio_done(&mut self) {
        self.mpio_resp = MPIO_READY_OK;
    }

    pub fn set(&mut self, addr: u32, value: u32) {
        self.regs.insert(addr & !3, value);
    }

    pub fn complete_psp_cmd(&mut self, status: u16) {
        self.pending_psp_cmd = None;
        self.psp_cmd = C2P_READY | u32::from(status);
    }

    /// The NBIO IOAPIC's base from `IOAPIC_BASE_ADDR_LO`/`HI` (IOHC 2F0h),
    /// if enabled.
    pub fn ioapic_bar_base(&self) -> Option<u64> {
        let lo = self.regs.get(&NBIO_IOAPIC_BAR_LO).copied().unwrap_or(0);
        let hi = self
            .regs
            .get(&(NBIO_IOAPIC_BAR_LO + 4))
            .copied()
            .unwrap_or(0);
        (lo & 1 != 0).then(|| u64::from(hi) << 32 | u64::from(lo & 0xffff_ff00))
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smu_psp_and_mpio_mailboxes_complete_with_ok() {
        let mut smn = Smn::default();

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
