//! AMD Venice (SP7 / Weisshorn) Multi-IOD System Management Network (SMN) fabric.
//!
//! Models the per-IOD SMN register space:
//! - SMU MP1 mailbox (`0x03B1_0948` msg, `0x03B1_094C` resp, `0x03B1_0950..0x03B1_095C` args)
//! - MPIO C2P mailbox (`0x0C91_09C8` ctrl/status, `0x0C91_09CC..0x0C91_09E0` args, `0x0C91_0954` doorbell)
//! - PSP / MP0 C2P mailboxes (`0x0381_0570`, `0x0381_0970`, `0x0381_0A94`)
//! - Zen 6 CCX AP launch (`(phys_ccd << 24) | 0x2076_0020/24`)
//! - NBIO / IOHC (`0x13B0_0000 + rb * 0x10_0000`) and secondary FCH ACPI MMIO (`0x02D0_13D4`)
//! - 64 MiB SMN ROM window (`0x4400_0000..0x4800_0000`) backed directly by [`NorFlash`]

use std::collections::BTreeMap;

use femu_spi::NorFlash;

/// Venice SMU MP1 mailbox registers.
pub const WH_SMU_MSG: u32 = 0x03b1_0948;
pub const WH_SMU_RESP: u32 = 0x03b1_094c;
pub const WH_SMU_ARG0: u32 = 0x03b1_0950;
pub const WH_SMU_ARG3: u32 = 0x03b1_095c;
const WH_SMU_MSG_COUNT: u32 = 0x5b;
const SMU_RESP_OK: u32 = 1;
const SMU_RESP_UNKNOWN_CMD: u32 = 0xfe;

/// Venice MPIO C2P mailbox registers.
pub const WH_MPIO_CTRL: u32 = 0x0c91_09c8;
pub const WH_MPIO_ARG0: u32 = 0x0c91_09cc;
pub const WH_MPIO_ARG5: u32 = 0x0c91_09e0;
pub const WH_MPIO_DOORBELL: u32 = 0x0c91_0954;
const MPIO_READY_OK: u32 = 0x8000_0001;

/// PSP / MP0 C2P mailbox registers.
pub const MP0_FTPM_CMD: u32 = 0x0381_051c;
pub const MP0_C2P_CMD: u32 = 0x0381_0570;
pub const MP0_C2P_BUF_LO: u32 = 0x0381_0574;
pub const MP0_C2P_BUF_HI: u32 = 0x0381_0578;
/// Weisshorn (WH / SP7) PSP C2P mailbox (`PSP_BAR + 0x10970..0x10978`).
pub const MP0_C2P_WH_CMD: u32 = 0x0381_0970;
pub const MP0_C2P_WH_BUF_LO: u32 = 0x0381_0974;
pub const MP0_C2P_WH_BUF_HI: u32 = 0x0381_0978;
/// Secondary PSP C2P mailbox (`MP0_C2PMSG_105/106/107`).
pub const MP0_C2P_105: u32 = 0x0381_0a94;
pub const MP0_C2P_106: u32 = 0x0381_0a98;
pub const MP0_C2P_107: u32 = 0x0381_0a9c;
pub const C2P_READY: u32 = 1 << 31;
pub const C2P_STATUS_INVALID_PARAM: u32 = 0x01;

/// Secondary FCH ACPI MMIO base SMN register.
pub const WH_FCH_MULTI_ACPI_MMIO: u32 = 0x02d0_13d4;

/// NBIO PSP BAR low/high SMN addresses.
pub const NBIO_PSP_BAR_LO: u32 = 0x13b1_02e0;
pub const NBIO_PSP_BAR_HI: u32 = 0x13b1_02e4;

/// Human-readable name for a Venice SMU mailbox message ID.
pub fn wh_smu_msg_name(msg: u32) -> &'static str {
    match msg {
        0x01 => "TestMessage",
        0x02 => "GetSmuVersion",
        0x03 => "EnableSmuFeatures",
        0x04 => "DisableSmuFeatures",
        0x05 => "SetBiosInterfaceDramAddress",
        0x07 => "SetToolsDramAddress",
        0x0a => "UsbInit",
        0x0c => "SetGbeMacAddress",
        0x11 => "SetBrandString",
        0x13 => "UsbConfigUpdate",
        0x15 => "SetPptLimit",
        0x16 => "SetTdcLimit",
        0x17 => "SetEdcLimit",
        0x1d => "SetCtdpControl",
        0x21 => "SetXgmiPstate",
        0x2a => "GetDramBaseAddress",
        0x33 => "GetHsmpMailboxOffsets",
        0x36 => "ConfigureCppc",
        0x38 => "GetBootPartition",
        0x40 => "SetCxlConfig",
        0x48 => "NotifyDxeEntry",
        0x50 => "LateInitComplete",
        _ => "SmuMsg",
    }
}

/// Human-readable name for a Venice MPIO request opcode.
pub fn wh_mpio_req_name(req: u32) -> &'static str {
    match req {
        0x01 => "GET_STATUS",
        0x02 => "GET_VERSION",
        0x03 => "GET_ASK",
        0x04 => "SETUP_LINK",
        0x05 => "GET_PORT_STATUS",
        0x07 => "TRANSFER_ASK",
        0x08 => "TRANSFER_EXT_ATTR",
        0x0a => "PCIE_TRAINING",
        0x0c => "WRITE_STRAP",
        0x0e => "GET_DELI",
        0x10 => "ENABLE_CG",
        0x15 => "SET_CXL_CONFIG",
        0x26 => "WRITE_PCIE_REG",
        0x2c => "CNLI_INITIALIZE",
        0x30 => "CXL_HOST_BRIDGE_TRAP",
        0x304 => "SETUP_LINK_WH",
        0x322 => "UPDATE_LINK_WH",
        _ => "MPIO_REQ",
    }
}

/// Human-readable name for a known PSP C2P command ID, or `None` if unmodelled.
pub fn psp_cmd_name(cmd: u8) -> Option<&'static str> {
    Some(match cmd {
        0x02 => "SMM_INFO",
        0x05 => "FTPM_QUERY",
        0x06 => "BOOT_DONE",
        0x14 => "HSTI_QUERY",
        0x1b => "LOCK_DF_REG",
        0x27 => "PSP_CAPS_QUERY",
        0x30 => "LOCK_FCH_REG",
        0x36 => "GET_BOOTPARTITION",
        0x38 => "LOAD_UCODE",
        0x39 => "SET_RPMC_ADDRESS",
        0x50 => "ARMOR_ENTER_SMM_MODE",
        0x51 => "ARMOR_SPI_TRANSACTION",
        0x5c => "S5_RAS_DATA",
        0x62 => "DISABLE_DRTM_CAP",
        0x6c => "SMM_LOCK",
        _ => return None,
    })
}

/// Structured mailbox log entry for firmware comparison.
#[derive(Debug, Clone)]
pub struct MailboxLogEntry {
    pub iod: usize,
    pub target: &'static str,
    pub opcode: u32,
    pub name: &'static str,
    pub args_in: [u32; 6],
    pub response: u32,
    pub args_out: [u32; 6],
}

/// Per-IOD SMN register fabric for Venice (SP7).
pub struct VeniceSmn {
    pub iod_index: usize,
    pub cores_per_ccd: u32,
    regs: BTreeMap<u32, u32>,
    flash: NorFlash,
    smu_resp: u32,
    smu_args: [u32; 4],
    mpio_ctrl: u32,
    mpio_args: [u32; 6],
    mpio_pending_req: Option<u32>,
    mpio_setup_step: u32,
    /// Pending `GET_ASK` `(dram_buf, count, target_state)` populated in `Venice::tick`.
    pub pending_mpio_get_ask: Option<(u64, u32, u8)>,
    pub psp_cmd: u32,
    psp_buf_lo: u32,
    psp_buf_hi: u32,
    psp_105: u32,
    psp_106: u32,
    psp_107: u32,
    /// Pending PSP C2P command `(cmd, buf_addr)` handled in `Venice::tick` (ROM Armor `0x50`/`0x51`).
    pub pending_psp_cmd: Option<(u8, u64)>,
    /// Secondary FCH ACPI MMIO base programmed via SMN `0x02D0_13D4`.
    pub fch_acpi_mmio_base: Option<u64>,
    /// Pending AP launches `(ccd, thread_bit)` triggered via Zen 6 CCX SMN writes.
    pub pending_ap_launches: Vec<(u32, u32)>,
    /// Registered CXL host-bridge CHBCR trap windows `(trap_mmio, dram_shadow)` via MPIO `0x30`.
    pub chbcr_traps: Vec<(u64, u64)>,
    pub mailbox_log: Vec<MailboxLogEntry>,
    pub last_read_addr: u32,
    assumptions: crate::Assumptions,
}

impl VeniceSmn {
    pub fn new(iod_index: usize, flash: NorFlash) -> Self {
        let mut regs = BTreeMap::new();
        // PSP ready/caps defaults.
        regs.insert(0x0381_0a80, C2P_READY);
        regs.insert(0x0381_0a84, 0x0000_0001);
        regs.insert(0x0381_0a8c, 0x0000_0000);

        // Populate NBIO / IOHC defaults for all 4 root bridges per IOD.
        for rb in 0..4u32 {
            let iohc_base = 0x13b0_0000 + rb * 0x10_0000;
            regs.insert(iohc_base + 0x0000_0050, 0x0000_0000);
            regs.insert(iohc_base + 0x0000_02f0, 0x0000_0000);
            regs.insert(iohc_base + 0x0000_02f4, 0x0000_0000);
            regs.insert(iohc_base + 0x0000_0030, 0x0000_0000);
        }
        // Default PSP BAR on IOD0 at 0xfd10_0000 (enabled, bit 0 = 1).
        if iod_index == 0 {
            regs.insert(NBIO_PSP_BAR_LO, 0xfd10_0001);
            regs.insert(NBIO_PSP_BAR_HI, 0x0000_0000);
        }

        // Default SMU BAR on IOD0 at 0xfd20_0000 (enabled, bit 0 = 1).
        if iod_index == 0 {
            regs.insert(0x13b1_02f8, 0xfd20_0001);
            regs.insert(0x13b1_02fc, 0x0000_0000);
        }

        Self {
            iod_index,
            cores_per_ccd: 1,
            regs,
            flash,
            smu_resp: SMU_RESP_OK,
            smu_args: [0; 4],
            mpio_ctrl: MPIO_READY_OK,
            mpio_args: [0; 6],
            mpio_pending_req: None,
            mpio_setup_step: 0,
            pending_mpio_get_ask: None,
            psp_cmd: C2P_READY,
            psp_buf_lo: 0,
            psp_buf_hi: 0,
            psp_105: C2P_READY,
            psp_106: 0,
            psp_107: 0,
            pending_psp_cmd: None,
            fch_acpi_mmio_base: None,
            pending_ap_launches: Vec::new(),
            chbcr_traps: Vec::new(),
            mailbox_log: Vec::new(),
            last_read_addr: 0,
            assumptions: crate::Assumptions::default(),
        }
    }

    pub(crate) fn report_gaps(&self, audit: &mut femu_pc::Audit) {
        self.assumptions.report(audit);
    }

    pub fn complete_mpio_get_ask(&mut self) {
        self.mpio_ctrl = MPIO_READY_OK;
    }

    pub fn complete_psp_cmd(&mut self, status: u32) {
        self.psp_cmd = C2P_READY | (status & 0xffff);
    }

    pub fn psp_bar_base(&self) -> Option<u64> {
        let lo = self.regs.get(&NBIO_PSP_BAR_LO).copied().unwrap_or(0);
        let hi = self.regs.get(&NBIO_PSP_BAR_HI).copied().unwrap_or(0);
        let base = (u64::from(hi & 0xf_ffff) << 32) | u64::from(lo & 0xfff0_0000);
        if (lo & 1) != 0 && base != 0 {
            Some(base)
        } else {
            None
        }
    }

    pub fn ioapic_bar_base(&self, rb: u32) -> Option<u64> {
        let base_lo = 0x13b0_02f0 + rb * 0x10_0000;
        let base_hi = 0x13b0_02f4 + rb * 0x10_0000;
        let lo = self.regs.get(&base_lo).copied().unwrap_or(0);
        let hi = self.regs.get(&base_hi).copied().unwrap_or(0);
        let base = (u64::from(hi & 0xf_ffff) << 32) | u64::from(lo & 0xffff_ff00);
        if (lo & 1) != 0 && base != 0 {
            Some(base)
        } else {
            None
        }
    }

    pub fn read(&mut self, addr: u32) -> u32 {
        self.last_read_addr = addr;
        // 64 MiB SMN ROM window (0x4400_0000..0x4800_0000) backed directly by NorFlash.
        if (0x4400_0000..0x4800_0000).contains(&addr) {
            let off = addr - 0x4400_0000;
            if (off as usize) + 4 <= self.flash.len() {
                let mut bytes = [0xffu8; 4];
                self.flash.read_raw(off, &mut bytes);
                return u32::from_le_bytes(bytes);
            }
            return u32::MAX;
        }

        match addr {
            WH_SMU_RESP => self.smu_resp,
            WH_SMU_ARG0..=WH_SMU_ARG3 if (addr & 3) == 0 => {
                self.smu_args[((addr - WH_SMU_ARG0) / 4) as usize]
            }
            WH_MPIO_CTRL => self.mpio_ctrl,
            WH_MPIO_ARG0..=WH_MPIO_ARG5 if (addr & 3) == 0 => {
                self.mpio_args[((addr - WH_MPIO_ARG0) / 4) as usize]
            }
            MP0_C2P_CMD | MP0_C2P_WH_CMD => self.psp_cmd,
            MP0_C2P_BUF_LO | MP0_C2P_WH_BUF_LO => self.psp_buf_lo,
            MP0_C2P_BUF_HI | MP0_C2P_WH_BUF_HI => self.psp_buf_hi,
            MP0_C2P_105 => self.psp_105,
            MP0_C2P_106 => self.psp_106,
            MP0_C2P_107 => self.psp_107,
            MP0_FTPM_CMD => 0,
            _ => self.regs.get(&addr).copied().unwrap_or(0),
        }
    }

    pub fn write(&mut self, addr: u32, value: u32) {
        match addr {
            WH_SMU_RESP => {
                self.smu_resp = value;
            }
            WH_SMU_ARG0..=WH_SMU_ARG3 if (addr & 3) == 0 => {
                self.smu_args[((addr - WH_SMU_ARG0) / 4) as usize] = value;
            }
            WH_SMU_MSG => {
                self.handle_smu_message(value);
            }
            WH_MPIO_ARG0..=WH_MPIO_ARG5 if (addr & 3) == 0 => {
                self.mpio_args[((addr - WH_MPIO_ARG0) / 4) as usize] = value;
            }
            WH_MPIO_CTRL => {
                let req = (value >> 8) & 0xfff;
                self.mpio_ctrl = value & !C2P_READY;
                self.mpio_pending_req = Some(req);
            }
            WH_MPIO_DOORBELL => {
                if let Some(req) = self.mpio_pending_req.take() {
                    self.handle_mpio_request(req);
                }
            }
            MP0_C2P_BUF_LO | MP0_C2P_WH_BUF_LO => self.psp_buf_lo = value,
            MP0_C2P_BUF_HI | MP0_C2P_WH_BUF_HI => self.psp_buf_hi = value,
            MP0_C2P_CMD | MP0_C2P_WH_CMD => {
                let cmd = ((value >> 16) & 0xff) as u8;
                let buf = u64::from(self.psp_buf_lo) | (u64::from(self.psp_buf_hi) << 32);
                self.handle_psp_command(cmd, buf);
            }
            MP0_C2P_106 => self.psp_106 = value,
            MP0_C2P_107 => self.psp_107 = value,
            MP0_C2P_105 => {
                let cmd = ((value >> 16) & 0xff) as u8;
                let known = psp_cmd_name(cmd);
                let status = if known.is_some() {
                    self.assumptions.record("WH_PSP105", cmd.into());
                    0
                } else {
                    C2P_STATUS_INVALID_PARAM
                };
                self.psp_105 = C2P_READY | status;
                let name = known.unwrap_or("UNKNOWN");
                self.mailbox_log.push(MailboxLogEntry {
                    iod: self.iod_index,
                    target: "PSP105",
                    opcode: u32::from(cmd),
                    name,
                    args_in: [self.psp_106, self.psp_107, 0, 0, 0, 0],
                    response: status,
                    args_out: [0; 6],
                });
            }
            WH_FCH_MULTI_ACPI_MMIO => {
                self.regs.insert(addr, value);
                let base = u64::from(value & 0xffff_0000);
                if (value & 0x100) != 0 && base != 0 {
                    self.fch_acpi_mmio_base = Some(base);
                }
            }
            _ => {
                // Zen 6 CCX AP launch writes: (phys_ccd << 24) | 0x2076_0020 or 0x2076_0024.
                let low24 = addr & 0x00ff_ffff;
                if (addr & 0x00ff_fffb) == 0x0076_0020 && (addr >> 20) >= 0x200 {
                    let prev = self.regs.get(&addr).copied().unwrap_or(0);
                    let newly_set = value & !prev;
                    if newly_set != 0 {
                        let ccd = ((addr - 0x2076_0020) >> 24) & 0xff;
                        let bit_base = if (low24 & 4) != 0 { 32 } else { 0 };
                        for b in 0..32u32 {
                            if (newly_set & (1 << b)) != 0 {
                                self.pending_ap_launches.push((ccd, bit_base + b));
                            }
                        }
                    }
                }
                self.regs.insert(addr, value);
            }
        }
    }

    fn handle_smu_message(&mut self, msg: u32) {
        let args_in = self.smu_args;
        let name = wh_smu_msg_name(msg);
        if msg >= WH_SMU_MSG_COUNT {
            self.smu_resp = SMU_RESP_UNKNOWN_CMD;
        } else {
            match msg {
                // TestMessage: echo arg0 + 1
                0x01 => {
                    self.smu_args[0] = self.smu_args[0].wrapping_add(1);
                    self.smu_resp = SMU_RESP_OK;
                }
                // GetSmuVersion: synthetic Venice SMU firmware version 100.1.0
                0x02 => {
                    self.smu_args[0] = 0x0064_0100;
                    self.smu_resp = SMU_RESP_OK;
                }
                // GetHsmpMailboxOffsets: return valid HSMP offsets in SMU window
                0x33 => {
                    self.smu_args = [0x0000_0934, 0x0000_0980, 0x0000_09e0, 0];
                    self.smu_resp = SMU_RESP_OK;
                }
                _ => {
                    self.assumptions.record("WH_SMU", msg);
                    self.smu_resp = SMU_RESP_OK;
                }
            }
        }
        let args_out = self.smu_args;
        self.mailbox_log.push(MailboxLogEntry {
            iod: self.iod_index,
            target: "SMU",
            opcode: msg,
            name,
            args_in: [args_in[0], args_in[1], args_in[2], args_in[3], 0, 0],
            response: self.smu_resp,
            args_out: [args_out[0], args_out[1], args_out[2], args_out[3], 0, 0],
        });
    }

    fn handle_mpio_request(&mut self, req: u32) {
        let args_in = self.mpio_args;
        let name = wh_mpio_req_name(req);
        match req {
            0x01 => {
                self.mpio_args[0] = 0;
                self.mpio_ctrl = MPIO_READY_OK;
            }
            0x07 => {
                self.mpio_args[0] = 1;
                self.mpio_ctrl = MPIO_READY_OK;
            }
            0x04 | 0x304 => {
                self.mpio_setup_step = self.mpio_setup_step.saturating_add(1);
                self.mpio_ctrl = MPIO_READY_OK;
            }
            0x03 => {
                let buf = (u64::from(args_in[0]) << 32) | u64::from(args_in[1]);
                let count = args_in[4];
                let state = match self.mpio_setup_step {
                    0 | 1 => 1, // Mapped
                    2 => 2,     // Configured
                    3 => 4,     // PERST
                    _ => 8,     // Trained
                };
                if buf != 0 && count > 0 && count <= 64 {
                    self.pending_mpio_get_ask = Some((buf, count, state));
                    self.mpio_ctrl = 0;
                } else {
                    self.mpio_ctrl = MPIO_READY_OK;
                }
            }
            0x30 => {
                // MPIO_MSG_HOST_BRIDGE: register a 64 KiB CHBCR trap window (unless finalize bit).
                if args_in[4] != 0x8000_0000 {
                    let trap = u64::from(args_in[0]) | (u64::from(args_in[1]) << 32);
                    let shadow = u64::from(args_in[2]) | (u64::from(args_in[3]) << 32);
                    if trap != 0 && !self.chbcr_traps.iter().any(|&(t, _)| t == trap) {
                        self.chbcr_traps.push((trap, shadow));
                    }
                }
                self.mpio_ctrl = MPIO_READY_OK;
            }
            _ => {
                self.assumptions.record("WH_MPIO", req);
                self.mpio_ctrl = MPIO_READY_OK;
            }
        }
        let args_out = self.mpio_args;
        self.mailbox_log.push(MailboxLogEntry {
            iod: self.iod_index,
            target: "MPIO",
            opcode: req,
            name,
            args_in,
            response: self.mpio_ctrl,
            args_out,
        });
    }

    fn handle_psp_command(&mut self, cmd: u8, buf: u64) {
        let known = psp_cmd_name(cmd);
        let name = known.unwrap_or("UNKNOWN");
        let response = if matches!(cmd, 0x50 | 0x51) {
            self.psp_cmd = (u32::from(cmd) << 16) & !C2P_READY;
            self.pending_psp_cmd = Some((cmd, buf));
            0
        } else if known.is_some() {
            self.assumptions.record("WH_PSP", cmd.into());
            self.psp_cmd = C2P_READY;
            0
        } else {
            self.psp_cmd = C2P_READY | C2P_STATUS_INVALID_PARAM;
            C2P_STATUS_INVALID_PARAM
        };
        self.mailbox_log.push(MailboxLogEntry {
            iod: self.iod_index,
            target: "PSP",
            opcode: u32::from(cmd),
            name,
            args_in: [self.psp_buf_lo, self.psp_buf_hi, 0, 0, 0, 0],
            response,
            args_out: [0; 6],
        });
    }
}

impl crate::fabric::SmnNode for VeniceSmn {
    fn read(&mut self, addr: u32) -> u32 {
        VeniceSmn::read(self, addr)
    }

    fn write(&mut self, addr: u32, value: u32) {
        VeniceSmn::write(self, addr, value);
    }

    fn psp_bar(&self) -> Option<(u64, u64)> {
        self.psp_bar_base().map(|base| (base, 0x10_0000))
    }

    fn nbio_ioapic_bar(&self, rb: u8) -> Option<u64> {
        self.ioapic_bar_base(u32::from(rb))
    }

    fn secondary_fch_mmio(&self) -> Option<u64> {
        self.fch_acpi_mmio_base
    }

    fn drain_released_cores(&mut self, base_cpu: usize, out: &mut Vec<usize>) {
        if self.cores_per_ccd == 0 {
            self.pending_ap_launches.clear();
            return;
        }
        let per_ccd = self.cores_per_ccd;
        for (ccd, thread_bit) in self.pending_ap_launches.drain(..) {
            if ccd == 0 && thread_bit < per_ccd {
                out.push(base_cpu.saturating_add(thread_bit as usize));
            }
        }
    }
}
