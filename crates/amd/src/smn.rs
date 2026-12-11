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
pub const C2P_READY: u32 = 1 << 31;

/// Phoenix MP1 (SMU v13) BIOS mailbox registers (`openSIL SmuPhx`).
const MP1_C2P_MSG: u32 = 0x03b1_0528;
const MP1_C2P_RESP: u32 = 0x03b1_0578;
const MP1_C2P_ARG_BASE: u32 = 0x03b1_0998;
const MP1_C2P_MSG_ALT: u32 = 0x03b1_0530;
const MP1_C2P_RESP_ALT: u32 = 0x03b1_057c;

/// SMU v13 response codes.
const SMU_RESP_OK: u32 = 1;
const SMU_RESP_UNKNOWN_CMD: u32 = 0xfe;
/// First invalid BIOS message ID on Phoenix (`SMC_Message_Count_PHX`).
const SMU_PHX_MSG_COUNT: u32 = 0x69;
/// Synthetic Phoenix SMU firmware version (`76.71.0`).
const SMU_PHX_VERSION: u32 = 0x004c_4700;

/// Phoenix MPIO C2P mailbox command/status, arguments, and doorbell registers.
const MPIO_C2P_CMD: u32 = 0x0c91_09c8;
/// MPIO argument registers (`0x0c91_09cc + 4 * n`, n = 0..6).
const MPIO_ARG: u32 = 0x0c91_09cc;
const MPIO_C2P_DOORBELL: u32 = 0x0c91_0554;
const MPIO_READY_OK: u32 = 0x8000_0001;

/// SMU thread enable / topology configuration registers (Zen 4 CCX/SMU).
const SMU_THREAD_ENABLE: u32 = 0x0005_a818;
const SMU_THREAD_CONFIG: u32 = 0x0005_a81c;

/// NBIO IOAPIC ID register (`IOHUB0NBIO0::IOAPIC_ID_REGISTER`).
const NBIO_IOAPIC_ID_REG: u32 = 0x0280_1000;
/// IOHC programmable bridge device remap table (`0x13b1_00b8 + 4 * bridge`, 20 entries).
const IOHC_DEV_REMAP_BASE: u32 = 0x13b1_00b8;
/// NBIO IOAPIC bridge interrupt routing table (`0x1430_0040 + 4 * bridge`, 20 entries).
const NBIO_BR_INT_ROUTING_BASE: u32 = 0x1430_0040;
const NBIO_MAX_BRIDGES: u32 = 20;
/// NBIO PSP BAR low/high SMN addresses (`NBIFMM::PSP_BASE_ADDR_LO/HI`).
pub const NBIO_PSP_BAR_LO: u32 = 0x13b1_02e0;
pub const NBIO_PSP_BAR_HI: u32 = 0x13b1_02e4;
const NBIO_IOAPIC_BAR_LO: u32 = 0x13b1_02f0;

/// A GET_ASK the chipset completes against RAM: the ASKs at `buffer`, the
/// SETUP_LINK `phase` they come back from.
#[derive(Debug, Clone, Copy)]
pub struct MpioGetAsk {
    pub buffer: u64,
    pub count: u32,
    pub phase: u32,
}

/// A TRANSFER_ASK the chipset inspects in RAM to trace the submitted ASK table.
#[derive(Debug, Clone, Copy)]
pub struct MpioTransferAsk {
    pub buffer: u64,
    pub count: u32,
}

/// Human-readable name for a Phoenix SMU v13 BIOS mailbox message ID
/// (openSIL `SmuPhx` / `SMC_Message_*`).
pub fn smu_msg_name(msg: u32) -> &'static str {
    match msg {
        0x01 => "TestMessage",
        0x02 => "GetSmuVersion",
        0x04 => "GetName",
        0x05 => "SetBiosDramAddrLow",
        0x06 => "SetBiosDramAddrHigh",
        0x2b => "UsbInit",
        0x2c => "UsbConfigUpdate",
        _ => "Unknown",
    }
}

/// Human-readable name for a Phoenix MPIO mailbox command ID.
pub fn mpio_cmd_name(cmd: u32) -> &'static str {
    match cmd {
        0x01 => "GET_FIRMWARE_VERSION",
        0x02 => "GET_STATUS",
        0x03 => "GET_ASK",
        0x04 => "SETUP_LINK",
        0x05 => "EXEC_PIPELINE",
        0x07 => "TRANSFER_ASK",
        0x08 => "TRANSFER_EXT_ATTR",
        0x0a => "POLL_AND_WAIT",
        0x0c => "SET_PORT_PARAM",
        0x13 => "SET_GLOBAL_CONFIG",
        _ => "Unknown",
    }
}

/// Human-readable name for an MPIO `SETUP_LINK` phase argument.
pub fn mpio_phase_name(phase: u32) -> &'static str {
    match phase {
        1 => "Map",
        6 => "Configure",
        8 => "Perst",
        0x30 => "Train",
        _ => "Other",
    }
}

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
    /// A TRANSFER_ASK waiting for the chipset to inspect and trace the ASK buffer.
    mpio_transfer_ask: Option<MpioTransferAsk>,
    /// A GET_ASK waiting for [`Smn::take_mpio_get_ask`]: the ASK buffer.
    mpio_get_ask: Option<u64>,
    /// Pending write to `IOAPIC_ID_REGISTER` (`0x0280_1000`) to sync into `nbio_ioapic`.
    pending_nbio_ioapic_id: Option<u32>,
    /// Bitmask of enabled threads in `SMU::THREAD_ENABLE` (`0x0005_a818`), bit 0 = BSP.
    thread_enable: u32,
    /// Newly enabled AP thread bits waiting to be released by `Machine`.
    pending_released_cores: u32,
    /// Decoded mailbox / doorbell events queued for `Chipset::take_trace_events`.
    trace_events: Vec<String>,
}

impl Smn {
    pub fn new(flash: Rc<RefCell<Vec<u8>>>) -> Self {
        Self::with_cores(flash, 1)
    }

    pub fn with_cores(flash: Rc<RefCell<Vec<u8>>>, cores: usize) -> Self {
        let mut regs = BTreeMap::new();
        // MP0_C2PMSG_37 / PSP feature flags: report normal boot (not recovery).
        regs.insert(0x0381_0594, 0);
        // SMU::THREAD_CONFIG (0x0005_a81c):
        //   bits 3:0 = cores_per_complex - 1, bits 7:4 = complexes - 1 (0), bit 8 = NOT_SMT (1).
        let core_count = (cores.clamp(1, 8) - 1) as u32;
        regs.insert(SMU_THREAD_CONFIG, core_count | (1 << 8));
        // Default NBIO bridge interrupt routing for Internal Bus A (`00:08.1`, devfn 0x41,
        // bridge index 16): group 3, swizzle 2 (`0x0000_0023`), matching K11 hardware
        // (INTD# -> NBIO pin 13, INTA# -> NBIO pin 14).
        regs.insert(IOHC_DEV_REMAP_BASE + 16 * 4, (8 << 3) | 1);
        regs.insert(NBIO_BR_INT_ROUTING_BASE + 16 * 4, 0x0000_0023);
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
            mpio_transfer_ask: None,
            mpio_get_ask: None,
            pending_nbio_ioapic_id: None,
            thread_enable: 1,
            pending_released_cores: 0,
            trace_events: Vec::new(),
        }
    }

    pub fn push_trace(&mut self, event: String) {
        self.trace_events.push(event);
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }

    fn smu_args(&self) -> [u32; 6] {
        std::array::from_fn(|i| {
            self.regs
                .get(&(MP1_C2P_ARG_BASE + (i as u32) * 4))
                .copied()
                .unwrap_or(0)
        })
    }

    fn set_smu_arg(&mut self, index: u32, value: u32) {
        self.regs.insert(MP1_C2P_ARG_BASE + index * 4, value);
    }

    fn mpio_args(&self) -> [u32; 6] {
        std::array::from_fn(|i| {
            self.regs
                .get(&(MPIO_ARG + (i as u32) * 4))
                .copied()
                .unwrap_or(0)
        })
    }

    fn handle_smu_msg(&mut self, msg: u32, alt: bool) {
        let prev_resp = if alt {
            self.smu_resp_alt
        } else {
            self.smu_resp
        };
        let args = self.smu_args();
        let (resp, out0) = if !alt && msg >= SMU_PHX_MSG_COUNT {
            (SMU_RESP_UNKNOWN_CMD, args[0])
        } else {
            match msg {
                0x01 => {
                    // TestMessage: real SMU increments arg0 by 1.
                    let next = args[0].wrapping_add(1);
                    self.set_smu_arg(0, next);
                    (SMU_RESP_OK, next)
                }
                0x02 => {
                    // GetSmuVersion: return synthetic Phoenix SMU version in arg0.
                    self.set_smu_arg(0, SMU_PHX_VERSION);
                    (SMU_RESP_OK, SMU_PHX_VERSION)
                }
                _ => (SMU_RESP_OK, args[0]),
            }
        };
        if alt {
            self.smu_resp_alt = resp;
        } else {
            self.smu_resp = resp;
        }
        let warn = if prev_resp != 0 {
            " [warn: resp not cleared]"
        } else {
            ""
        };
        let chan = if alt { "SMU(alt)" } else { "SMU" };
        let name = smu_msg_name(msg);
        self.trace_events.push(format!(
            "{chan} msg={msg:#04x}({name}) args=[{:#x}, {:#x}, {:#x}, {:#x}, {:#x}, {:#x}] => resp={resp:#x} arg0={out0:#x}{warn}",
            args[0], args[1], args[2], args[3], args[4], args[5]
        ));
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
            SMU_THREAD_ENABLE => self.thread_enable,
            _ => self.regs.get(&aligned).copied().unwrap_or(0),
        }
    }

    pub fn write(&mut self, addr: u32, value: u32) {
        let aligned = addr & !3;
        match aligned {
            MP0_FTPM_CMD => {
                if value != 0 {
                    self.trace_events
                        .push(format!("PSP fTPM/TEE cmd={value:#x}"));
                }
                self.regs.insert(aligned, 0);
            }
            MP0_C2P_CMD => {
                let cmd = ((value >> 16) & 0xff) as u8;
                let buf = u64::from(self.psp_buf_lo) | (u64::from(self.psp_buf_hi) << 32);
                if cmd != 0 {
                    // Defer all non-zero PSP C2P commands to Phoenix::tick so DRAM buffers
                    // can be validated, handled semantically, and logged.
                    self.pending_psp_cmd = Some((cmd, buf));
                    self.psp_cmd = value & !C2P_READY;
                } else {
                    self.psp_cmd = C2P_READY;
                }
            }
            MP0_C2P_BUF_LO => self.psp_buf_lo = value,
            MP0_C2P_BUF_HI => self.psp_buf_hi = value,
            MP1_C2P_MSG => {
                self.regs.insert(aligned, value);
                self.handle_smu_msg(value, false);
            }
            MP1_C2P_RESP => self.smu_resp = value,
            MP1_C2P_MSG_ALT => {
                self.regs.insert(aligned, value);
                self.handle_smu_msg(value, true);
            }
            MP1_C2P_RESP_ALT => self.smu_resp_alt = value,
            MPIO_C2P_CMD => {
                let cmd = (value >> 8) & 0xff;
                let args = self.mpio_args();
                let name = mpio_cmd_name(cmd);
                match cmd {
                    // TRANSFER_ASK: buffer in arg0(hi)/arg1(lo), type in arg2, ASK count in arg4.
                    0x07 => {
                        let buffer = u64::from(args[1]) | (u64::from(args[0]) << 32);
                        let count = args[4];
                        self.mpio_asks = count;
                        self.mpio_transfer_ask = Some(MpioTransferAsk { buffer, count });
                        self.trace_events.push(format!(
                            "MPIO cmd={cmd:#04x}({name}) buf={buffer:#x} type={:#x} count={count}",
                            args[2]
                        ));
                    }
                    // SETUP_LINK: phase in arg0.
                    0x04 => {
                        self.mpio_phase = args[0];
                        let phase_name = mpio_phase_name(args[0]);
                        self.trace_events.push(format!(
                            "MPIO cmd={cmd:#04x}({name}) phase={:#x}({phase_name}) args=[{:#x}, {:#x}, {:#x}]",
                            args[0], args[1], args[2], args[3]
                        ));
                    }
                    // GET_ASK: buffer in arg1, filled by the chipset in tick().
                    0x03 => {
                        let buffer = u64::from(args[1]);
                        self.mpio_get_ask = Some(buffer);
                        self.trace_events.push(format!(
                            "MPIO cmd={cmd:#04x}({name}) buf={buffer:#x} count={} phase={:#x}({})",
                            self.mpio_asks,
                            self.mpio_phase,
                            mpio_phase_name(self.mpio_phase)
                        ));
                    }
                    _ => {
                        self.trace_events.push(format!(
                            "MPIO cmd={cmd:#04x}({name}) args=[{:#x}, {:#x}, {:#x}, {:#x}, {:#x}, {:#x}]",
                            args[0], args[1], args[2], args[3], args[4], args[5]
                        ));
                    }
                }
                self.mpio_resp = if self.mpio_get_ask.is_some() {
                    0
                } else {
                    MPIO_READY_OK
                };
                // MPIO cmd 0x07 returns status=1 in arg0 (0x0c91_09cc).
                if cmd == 0x07 {
                    self.regs.insert(MPIO_ARG, 1);
                }
                self.regs.insert(aligned, value);
            }
            MPIO_C2P_DOORBELL => {
                if self.mpio_get_ask.is_none() {
                    self.mpio_resp = MPIO_READY_OK;
                }
            }
            SMU_THREAD_ENABLE => {
                // Donor contract: low 16 bits are the thread enable field; upper 16 bits preserved.
                let low16 = value & 0xffff;
                let newly_enabled = low16 & !(self.thread_enable & 0xffff);
                self.thread_enable =
                    (self.thread_enable & !0xffff) | (self.thread_enable & 0xffff) | low16;
                if newly_enabled != 0 {
                    self.pending_released_cores |= newly_enabled;
                    self.trace_events.push(format!(
                        "SMN THREAD_ENABLE <= {low16:#x} (released={newly_enabled:#x})"
                    ));
                }
            }
            NBIO_IOAPIC_ID_REG => {
                self.pending_nbio_ioapic_id = Some(value);
                self.regs.insert(aligned, value);
            }
            _ => {
                self.regs.insert(aligned, value);
            }
        }
    }

    /// Consumes a pending `TRANSFER_ASK` so the chipset can trace the ASK buffer in RAM.
    pub fn take_mpio_transfer_ask(&mut self) -> Option<MpioTransferAsk> {
        self.mpio_transfer_ask.take()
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

    /// Consumes a pending SMN write to `IOAPIC_ID_REGISTER` (`0x0280_1000`).
    pub fn take_nbio_ioapic_id(&mut self) -> Option<u32> {
        self.pending_nbio_ioapic_id.take()
    }

    /// Mirrors an MMIO-written NBIO IOAPIC ID back into SMN `0x0280_1000`
    /// unless a newer SMN write is waiting to be applied.
    pub fn sync_nbio_ioapic_id(&mut self, id: u32) {
        if self.pending_nbio_ioapic_id.is_none() {
            self.regs.insert(NBIO_IOAPIC_ID_REG, id);
        }
    }

    /// Consumes newly enabled AP thread bits from `SMU::THREAD_ENABLE` (`0x0005_a818`).
    pub fn take_released_cores(&mut self) -> u64 {
        u64::from(std::mem::take(&mut self.pending_released_cores))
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

    /// Resolves the NBIO IOAPIC input pin (`0..24`) for a PCI INTx pin (`0=INTA..3=INTD`)
    /// behind the bridge matching `devfn` (`device << 3 | function`), using the live
    /// IOHC remap (`0x13b1_00b8`) and IOAPIC routing (`0x1430_0040`) SMN tables.
    pub fn nbio_bridge_irq_pin(&self, devfn: u8, intx_pin: u8) -> Option<u8> {
        for idx in 0..NBIO_MAX_BRIDGES {
            let remap = self
                .regs
                .get(&(IOHC_DEV_REMAP_BASE + idx * 4))
                .copied()
                .unwrap_or(0);
            if (remap & 0xff) as u8 == devfn {
                let routing = self
                    .regs
                    .get(&(NBIO_BR_INT_ROUTING_BASE + idx * 4))
                    .copied()
                    .unwrap_or(0);
                let group = (routing & 0x7) as u8;
                let swizzle = ((routing >> 4) & 0x3) as u8;
                return Some(group * 4 + (swizzle + (intx_pin & 3)) % 4);
            }
        }
        None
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
    fn smu_psp_and_mpio_mailboxes_complete_with_semantics_and_trace() {
        let mut smn = Smn::default();

        // SMU TestMessage (0x01): clears resp, writes arg0=0x41, expects arg0=0x42 and resp=OK.
        smn.write(MP1_C2P_RESP, 0);
        smn.write(MP1_C2P_ARG_BASE, 0x41);
        smn.write(MP1_C2P_MSG, 0x01);
        assert_eq!(smn.read(MP1_C2P_RESP), SMU_RESP_OK);
        assert_eq!(smn.read(MP1_C2P_ARG_BASE), 0x42);

        // SMU GetSmuVersion (0x02) without clearing resp flags warning in trace.
        smn.write(MP1_C2P_MSG, 0x02);
        assert_eq!(smn.read(MP1_C2P_RESP), SMU_RESP_OK);
        assert_eq!(smn.read(MP1_C2P_ARG_BASE), SMU_PHX_VERSION);

        // SMU out-of-range message ID (>= 0x69) returns UnknownCmd (0xfe).
        smn.write(MP1_C2P_RESP, 0);
        smn.write(MP1_C2P_MSG, SMU_PHX_MSG_COUNT);
        assert_eq!(smn.read(MP1_C2P_RESP), SMU_RESP_UNKNOWN_CMD);

        // PSP C2P mailbox: non-zero commands are deferred to Phoenix::tick and completed via complete_psp_cmd.
        smn.write(MP0_C2P_BUF_LO, 0x1000);
        smn.write(MP0_C2P_BUF_HI, 0);
        smn.write(MP0_C2P_CMD, 0x001b_0000);
        assert_eq!(smn.pending_psp_cmd, Some((0x1b, 0x1000)));
        assert_eq!(smn.read(MP0_C2P_CMD) & C2P_READY, 0);
        smn.complete_psp_cmd(0);
        let st = smn.read(MP0_C2P_CMD);
        assert_ne!(st & C2P_READY, 0, "PSP C2P ready bit set");
        assert_eq!(st & 0xffff, 0, "PSP C2P status OK");

        // MPIO mailbox: TRANSFER_ASK records count and pending inspection, returns status=1 in arg0.
        smn.write(MPIO_ARG + 4, 0x2000);
        smn.write(MPIO_ARG + 16, 3);
        smn.write(MPIO_C2P_CMD, 0x07 << 8);
        smn.write(MPIO_C2P_DOORBELL, 1);
        assert_eq!(smn.read(MPIO_C2P_CMD), MPIO_READY_OK);
        assert_eq!(smn.read(MPIO_ARG), 1);
        let xfer = smn.take_mpio_transfer_ask().expect("pending transfer_ask");
        assert_eq!(xfer.buffer, 0x2000);
        assert_eq!(xfer.count, 3);

        // SMU::THREAD_ENABLE masks writes to low 16 bits and releases only newly enabled cores.
        smn.write(SMU_THREAD_ENABLE, 0xdead_0007);
        assert_eq!(smn.read(SMU_THREAD_ENABLE), 0x0007);
        assert_eq!(smn.take_released_cores(), 0x0006);
        assert_eq!(smn.take_released_cores(), 0);
    }
}
