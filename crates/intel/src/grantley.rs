//! Intel Grantley platform: Haswell-EP IIO/uncore with Wellsburg (C610) PCH.
//!
//! Reuses [`IchSouthbridge`] (`IchGeneration::Pch6`), [`Mei`]/[`MeiMmio`],
//! [`Hpet`], and [`ResetControl`], adding Haswell-EP's `MMCFG_RULE`,
//! `CPUBUSNO`, uncore PCI functions, and `TOLM`/`TOHM`/`TSEG` memory decoding.

use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};

use femu_bus::{Clock, Device, Hit, Latch, Width};
use femu_pc::{Access, Chipset, ResetKind};
use femu_pci::{Bdf, ConfigAddress, Header, Identity};
use tock_registers::register_bitfields;

use crate::bd82x6x::{Hpet, MEI, Mei, MeiMmio};
use crate::grantley_dram::{
    CHANNELS, CTL_BASE, ChannelIds, DDRIO_BASE, DDRIO_EXT_BASE, DP_BASE, GrantleyDram, TEST_BASE,
    ch_base,
};
use crate::ich::{GIB4, IchGeneration, IchSouthbridge, IchSpi, pam_allows, within};
use crate::sandybridge::ResetControl;

register_bitfields![u32,
    /// `CAPID0`, PCU3 `30.3:0x84` (E5 v3 vol. 2 §5.4.2).
    Capid0 [
        DE_SKTB2_UP OFFSET(0) NUMBITS(1) [],
        DE_SKTB2_EN OFFSET(1) NUMBITS(1) [],
        DE_SKTR_EP2S OFFSET(2) NUMBITS(1) [],
        DE_SKTR_EP4S OFFSET(3) NUMBITS(1) [],
        DE_SKTR1_EX OFFSET(4) NUMBITS(1) [],
        PRG_TDP_LIM_EN OFFSET(8) NUMBITS(1) [],
        LLC_WAY_EN OFFSET(9) NUMBITS(3) [],
        HT_DIS OFFSET(12) NUMBITS(1) []
    ],
    /// `BIOS_MAILBOX_INTERFACE`, PCU1 `30.1:0x90`.
    BiosMailboxIf [
        COMMAND OFFSET(0) NUMBITS(8) [],
        ADDRESS OFFSET(8) NUMBITS(21) [],
        RUN_BUSY OFFSET(31) NUMBITS(1) []
    ],
    /// `BIOS_RESET_CPL`, PCU1 `30.1:0x94`.
    BiosResetCpl [
        RST_CPL OFFSET(1) NUMBITS(4) [],
        PCODE_INIT_DONE OFFSET(9) NUMBITS(4) []
    ],
    /// `MC_BIOS_REQ`, PCU1 `30.1:0x98`.
    McBiosReq [
        REQ_DATA OFFSET(0) NUMBITS(6) [],
        REQ_TYPE OFFSET(8) NUMBITS(4) [],
        RUN_BUSY OFFSET(31) NUMBITS(1) []
    ],
    /// `SMBCNTL`, iMC0 `19.0:0x188`/`0x198` (E5 v3 vol. 2 §3.1).
    SmbCntl [
        SMB_SOFT_RST OFFSET(10) NUMBITS(1) [],
        SMB_DIS_WRT OFFSET(26) NUMBITS(1) [],
        SMB_CKOVRD OFFSET(27) NUMBITS(1) [],
        SMB_DTI OFFSET(28) NUMBITS(4) []
    ],
    /// `SMBCMD`, iMC0 `19.0:0x184`/`0x194`.
    SmbCmd [
        BYTE_ADDR OFFSET(16) NUMBITS(8) [],
        SLAVE_ADDR OFFSET(24) NUMBITS(3) [],
        CMD_WRITE OFFSET(27) NUMBITS(1) [],
        WORD_ACCESS OFFSET(29) NUMBITS(1) [],
        PNTR_SEL OFFSET(30) NUMBITS(1) [],
        CMD_TRIGGER OFFSET(31) NUMBITS(1) []
    ],
    /// `SMBSTAT`, iMC0 `19.0:0x180`/`0x190`.
    SmbStat [
        RDATA OFFSET(0) NUMBITS(16) [],
        BUSY OFFSET(28) NUMBITS(1) [],
        SBE OFFSET(29) NUMBITS(1) [],
        WOD OFFSET(30) NUMBITS(1) [],
        RDO OFFSET(31) NUMBITS(1) []
    ],
    /// `DRAM_RULE_n`, SAD Target `15.4:0x60+8*n`.
    DramRule [
        ENABLE OFFSET(0) NUMBITS(1) [],
        ATTR OFFSET(2) NUMBITS(2) [],
        LIMIT OFFSET(6) NUMBITS(20) []
    ],
    /// `TAD_n`, HA0 `18.0:0x40+4*n`.
    TadRuleReg [
        LIMIT OFFSET(12) NUMBITS(20) []
    ],
    /// `MMCFG_RULE`, SAD `15.5:0xc0`.
    MmcfgRule [
        ENABLE OFFSET(0) NUMBITS(1) [],
        LENGTH OFFSET(1) NUMBITS(2) [],
        BASE OFFSET(26) NUMBITS(6) []
    ],
    /// `CPUBUSNO`, UBOX `16.7:0xd0`.
    CpuBusNo [
        UNCORE OFFSET(8) NUMBITS(8) [],
        VALID OFFSET(31) NUMBITS(1) []
    ]
];

register_bitfields![u16,
    IobpStatus [
        BUSY OFFSET(0) NUMBITS(1) [],
        RESPONSE OFFSET(1) NUMBITS(2) [],
        OPCODE OFFSET(8) NUMBITS(8) []
    ],
    IobpBeRoute [
        ROUTE OFFSET(0) NUMBITS(8) [],
        BE OFFSET(12) NUMBITS(4) []
    ]
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum IobpOpcode {
    PciCfgRead,
    PciCfgWrite,
    Read,
    Write,
}

impl IobpOpcode {
    fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            0x04 => Some(Self::PciCfgRead),
            0x05 => Some(Self::PciCfgWrite),
            0x06 => Some(Self::Read),
            0x07 => Some(Self::Write),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct SadRule {
    start: u64,
    end: u64,
    is_dram: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct TadRule {
    start: u64,
    end: u64,
}

const RESET_CONTROL: u16 = 0xcf9;

/// Wellsburg MEI #2 / SPS HECI-2 (`00:16.1`).
const MEI2: Bdf = Bdf::new(0, 0x16, 1);
/// IIO address-map function (`00:05.0`).
pub const IIO_MAP: Bdf = Bdf::new(0, 0x05, 0);
/// Default Haswell-EP uncore bus before `CPUBUSNO` is changed (socket 0 resets to `0x01`).
pub const DEFAULT_UNCORE_BUS: u8 = 0x01;
/// SAD target/PAM/DRAM_RULE device (`uncore:15.4`).
pub const SAD_TARGET_DEV: u8 = 0x0f;
pub const SAD_TARGET_FN: u8 = 0x04;
/// SAD / Broadcast device (`uncore:15.5`) holding `MMCFG_RULE` and `SAD_CONTROL`.
pub const SAD_DEV: u8 = 0x0f;
pub const SAD_FN: u8 = 0x05;
/// UBOX misc/BIST function (`uncore:16.6`).
pub const UBOX_MISC_FN: u8 = 6;
/// UBOX scratchpad/bus-number device (`uncore:16.7`) holding `CPUBUSNO`.
pub const UBOX_DEV: u8 = 0x10;
pub const UBOX_BUSNO_FN: u8 = 7;
/// Home agent 0 (`uncore:18.0`) holding `TAD_0..11`.
pub const HA0_DEV: u8 = 0x12;
pub const HA0_FN: u8 = 0x00;

/// iMC0 main/SMBus function (`uncore:19.0`, E5 v3 vol. 2 §3).
pub const IMC0_DEV: u8 = 0x13;
pub const IMC0_MAIN_FN: u8 = 0;
/// iMC0 RAS/CPGC test engine function (`uncore:19.1`, E5 v3 vol. 2 §3.2).
pub const IMC0_TEST_FN: u8 = 1;
type DevFn = (u8, u8);
/// iMC0 channel 0..3 `(ctl, dp, ddrio, ddrio_ext)` `(dev, fn)` pairs.
const CH_DF: [(DevFn, DevFn, DevFn, DevFn); CHANNELS] = [
    ((0x14, 0), (0x14, 2), (0x14, 4), (0x14, 5)), // Ch0
    ((0x14, 1), (0x14, 3), (0x14, 6), (0x14, 7)), // Ch1
    ((0x15, 0), (0x15, 2), (0x17, 4), (0x17, 5)), // Ch2
    ((0x15, 1), (0x15, 3), (0x17, 6), (0x17, 7)), // Ch3
];

/// `PAM0..PAM6` (`uncore:15.4:0x40..0x46`), `DRAM_RULE_n` (`0x60 + 8*n`, 20 rules).
const PAM0_OFF: u64 = 0x40;
const DRAM_RULE_OFF: u64 = 0x60;
const SAD_RULES: usize = 20;
/// `TAD_n` (`uncore:18.0:0x40 + 4*n`, 12 rules).
const TAD_OFF: u64 = 0x40;
const TAD_RULES: usize = 12;
/// PCU mailbox/reset function (`uncore:30.1`, E5 v3 vol. 2 §5.2).
pub const PCU_MB_FN: u8 = 1;
/// PCU capability/fuse function (`uncore:30.3`, E5 v3 vol. 2 §5.4).
pub const PCU_DEV: u8 = 0x1e;
pub const PCU_CAP_FN: u8 = 3;

/// `MMCFG_RULE` low half (SAD `uncore:15.5:0xc0`, E5 v3 vol. 2 §5.1).
const MMCFG_RULE_OFF: u64 = 0xc0;
/// `SAD_CONTROL` (SAD `uncore:15.5:0xf4`).
const SAD_CONTROL_OFF: u64 = 0xf4;
/// `CPUBUSNO` (UBOX `uncore:16.7:0xd0`, mirrored in MSR `0x300`).
const CPUBUSNO_OFF: u64 = 0xd0;
/// `TOLM` (IIO `00:05.0:0xd0`) and `TOHM` (`0xd4..0xdc`).
const TOLM_OFF: u64 = 0xd0;
const TOHM_OFF: u64 = 0xd4;

/// Haswell-EP IIO / uncore PCI function configuration space (full 4 KiB PCIe config).
#[derive(Device)]
pub struct UncoreFn {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[block(0x40, len = 0xfc0)]
    pub regs: Latch<0xfc0>,
}

impl UncoreFn {
    pub fn new(identity: Identity) -> Self {
        Self {
            header: Header::new(identity),
            regs: Latch::default(),
        }
    }

    pub fn write_u32(&mut self, offset: u64, value: u32) {
        self.regs.write(offset - 0x40, Width::B4, u64::from(value));
    }

    pub fn read_u32(&mut self, offset: u64) -> u32 {
        self.regs.read(offset - 0x40, Width::B4) as u32
    }
}

/// IOBP sideband access bridge at `RCBA + 0x2330..0x233c` (C610/LynxPoint).
#[derive(Default)]
pub struct Iobp {
    addr: u32,
    data: u32,
    status: u16,
    be_route: u16,
    regs: BTreeMap<(u8, u32), u32>,
}

impl Iobp {
    pub const RCBA_OFFSET: u64 = 0x2330;
    pub const LEN: u64 = 0x0c;

    fn execute(&mut self) {
        let opcode = IobpStatus::OPCODE.read(self.status) as u8;
        let route = IobpBeRoute::ROUTE.read(self.be_route) as u8;
        let key = (route, self.addr);
        let resp = match IobpOpcode::from_raw(opcode) {
            Some(IobpOpcode::Read | IobpOpcode::PciCfgRead) => {
                self.data = self.regs.get(&key).copied().unwrap_or(0);
                0
            }
            Some(IobpOpcode::Write | IobpOpcode::PciCfgWrite) => {
                let be = IobpBeRoute::BE.read(self.be_route);
                let mask = (0..4u32)
                    .filter(|&byte| be & (1 << byte) != 0)
                    .fold(0u32, |acc, byte| acc | (0xff << (byte * 8)));
                let prev = self.regs.get(&key).copied().unwrap_or(0);
                self.regs.insert(key, (prev & !mask) | (self.data & mask));
                0
            }
            None => IobpStatus::RESPONSE.val(1).value,
        };
        // Clear BUSY (bit 0) and set RESPONSE (bits 2:1).
        self.status = (self.status & !(IobpStatus::BUSY::SET + IobpStatus::RESPONSE::SET).mask())
            | (resp & IobpStatus::RESPONSE::SET.mask());
    }

    fn read_bytes(&self) -> [u8; 12] {
        let mut out = [0u8; 12];
        out[0..4].copy_from_slice(&self.addr.to_le_bytes());
        out[4..8].copy_from_slice(&self.data.to_le_bytes());
        out[8..10].copy_from_slice(&self.status.to_le_bytes());
        out[10..12].copy_from_slice(&self.be_route.to_le_bytes());
        out
    }

    fn write_bytes(&mut self, bytes: &[u8; 12]) {
        self.addr = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        self.data = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
        self.status = u16::from_le_bytes([bytes[8], bytes[9]]);
        self.be_route = u16::from_le_bytes([bytes[10], bytes[11]]);
    }
}

impl Device for Iobp {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let bytes = self.read_bytes();
        let off = offset as usize;
        let n = width.bytes() as usize;
        let mut val = 0u64;
        for i in 0..n {
            if let Some(&b) = bytes.get(off + i) {
                val |= u64::from(b) << (i * 8);
            }
        }
        val
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut bytes = self.read_bytes();
        let off = offset as usize;
        let n = width.bytes() as usize;
        for i in 0..n {
            if let Some(slot) = bytes.get_mut(off + i) {
                *slot = (value >> (i * 8)) as u8;
            }
        }
        let prev_busy = self.status & 1;
        self.write_bytes(&bytes);
        if prev_busy == 0 && self.status & 1 != 0 {
            self.execute();
        }
    }

    fn reset(&mut self) {
        self.addr = 0;
        self.data = 0;
        self.status = 0;
        self.be_route = 0;
        self.regs.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0..4 => "iobpiri".into(),
            4..8 => "iobpd".into(),
            8..10 => "iobps".into(),
            10..12 => "iobpu".into(),
            _ => return None,
        })
    }
}

/// Haswell-EP PCU1 (`uncore:30.1`): BIOS-to-pCode mailbox, `BIOS_RESET_CPL`,
/// and `MC_BIOS_REQ` memory-PLL request.
pub struct Pcu1 {
    pub inner: UncoreFn,
    trace_events: Vec<String>,
}

impl Pcu1 {
    pub fn new(identity: Identity) -> Self {
        Self {
            inner: UncoreFn::new(identity),
            trace_events: Vec::new(),
        }
    }

    fn handle_write32(&mut self, offset: u64, value: u32) {
        match offset {
            // BIOS_MAILBOX_INTERFACE: RUN_BUSY triggers pCode command.
            // guess: command semantics are not documented in public E5 v3 vol. 2,
            // so commands are traced as unmodeled and completed with status 0.
            0x90 if BiosMailboxIf::RUN_BUSY.is_set(value) => {
                let cmd = BiosMailboxIf::COMMAND.read(value) as u8;
                let addr = BiosMailboxIf::ADDRESS.read(value);
                let data = self.inner.read_u32(0x8c);
                self.trace_events.push(format!(
                    "PCU1 mailbox (unmodeled) cmd={cmd:#04x} addr={addr:#x} data={data:#010x}"
                ));
                self.inner.write_u32(0x90, 0);
            }
            // BIOS_RESET_CPL: RST_CPL1..4 (bits 1..=4) mirror to PCODE_INIT_DONE1..4 (bits 9..=12).
            0x94 => {
                let rst = BiosResetCpl::RST_CPL.read(value);
                self.inner
                    .write_u32(0x94, value | BiosResetCpl::PCODE_INIT_DONE.val(rst).value);
            }
            // MC_BIOS_REQ: clear RUN_BUSY; QCLK ratio takes effect only on warm reset
            // into MC_BIOS_DATA (0x9c).
            0x98 if McBiosReq::RUN_BUSY.is_set(value) => {
                self.inner
                    .write_u32(0x98, value & !McBiosReq::RUN_BUSY::SET.mask());
            }
            _ => {}
        }
    }

    /// Warm reset: `BIOS_MAILBOX_*` and `BIOS_RESET_CPL` clear, while sticky
    /// `MC_BIOS_REQ` (`0x98`) survives and pCode applies its QCLK ratio into `MC_BIOS_DATA` (`0x9c`).
    pub fn warm_reset(&mut self) {
        let mc_bios_req = self.inner.read_u32(0x98);
        let req_type = McBiosReq::REQ_TYPE.read(mc_bios_req);
        let req_data = McBiosReq::REQ_DATA.read(mc_bios_req);
        let mc_bios_data = if req_data != 0 && req_type <= 1 {
            req_data
        } else {
            self.inner.read_u32(0x9c)
        };
        self.inner.reset();
        self.inner
            .write_u32(0x98, mc_bios_req & !McBiosReq::RUN_BUSY::SET.mask());
        self.inner.write_u32(0x9c, mc_bios_data);
        self.trace_events.clear();
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }
}

impl Device for Pcu1 {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.inner.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.inner.write(offset, width, value);
        if (0x90..0x9c).contains(&offset) {
            let aligned = offset & !3;
            let dword = self.inner.read_u32(aligned);
            self.handle_write32(aligned, dword);
        }
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.trace_events.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0x8c => "bios_mailbox_data".into(),
            0x90 => "bios_mailbox_interface".into(),
            0x94 => "bios_reset_cpl".into(),
            0x98 => "mc_bios_req".into(),
            0x9c => "mc_bios_data".into(),
            _ => return self.inner.name(offset),
        })
    }
}

/// Haswell-EP iMC0 (`uncore:19.0`): hosts the two processor SMBus engines
/// (`0x180/0x184/0x188` for channels 0–1, `0x190/0x194/0x198` for channels 2–3).
pub struct Imc0 {
    pub inner: UncoreFn,
    /// Attached 7-bit SPD EEPROMs per engine (`0x50..=0x57`).
    spds: [BTreeMap<u8, Vec<u8>>; 2],
    /// Active EE1004 256-byte page (0 or 1) per engine.
    spd_page: [u8; 2],
    /// Cached total DRAM capacity in bytes from attached DDR4 SPDs.
    spd_bytes_total: u64,
    /// Whether the most recent memory access was in SMM (guards `SMB_DIS_WRT`).
    in_smm: bool,
    trace_events: Vec<String>,
}

impl Imc0 {
    /// `SMBCNTL` resets to `DTI = 0xa`, `CKOVRD = 1`, `DIS_WRT = 1` (`0xac00_0000`,
    /// E5 v3 vol. 2 §3.1).
    const SMBCNTL_RESET: u32 =
        (0xa << 28) | SmbCntl::SMB_CKOVRD::SET.value | SmbCntl::SMB_DIS_WRT::SET.value;

    pub fn new(identity: Identity) -> Self {
        let mut inner = UncoreFn::new(identity);
        inner.write_u32(0x188, Self::SMBCNTL_RESET);
        inner.write_u32(0x198, Self::SMBCNTL_RESET);
        Self {
            inner,
            spds: [BTreeMap::new(), BTreeMap::new()],
            spd_page: [0, 0],
            spd_bytes_total: 0,
            in_smm: false,
            trace_events: Vec::new(),
        }
    }

    /// Updates whether CPU config writes originate from SMM (required to modify `SMB_DIS_WRT`).
    pub fn set_in_smm(&mut self, in_smm: bool) {
        self.in_smm = in_smm;
    }

    /// Total DRAM capacity in bytes decoded from attached DDR4 SPD EEPROMs.
    #[inline]
    pub fn spd_bytes(&self) -> u64 {
        self.spd_bytes_total
    }

    fn recompute_spd_bytes(&mut self) {
        self.spd_bytes_total = self
            .spds
            .iter()
            .flat_map(|m| m.values())
            .filter_map(|spd| {
                // DDR4 SPD (byte 2 == 0x0c): density (b4[3:0]), width (b12[2:0]),
                // ranks (b12[5:3] + 1), primary bus width (b13[2:0]).
                if spd.len() < 16 || spd[2] != 0x0c {
                    return None;
                }
                let die_bits = 256u64 << (spd[4] & 0x0f); // Mbit
                let width = 4u64 << (spd[12] & 0x07);
                let ranks = u64::from(((spd[12] >> 3) & 0x07) + 1);
                let bus_width = 8u64 << (spd[13] & 0x07);
                Some((die_bits << 17) * (bus_width / width) * ranks)
            })
            .sum();
    }

    pub fn warm_reset(&mut self) {
        let busy: [u32; 2] = [
            self.inner.read_u32(0x180) & SmbStat::BUSY::SET.mask(),
            self.inner.read_u32(0x190) & SmbStat::BUSY::SET.mask(),
        ];
        self.reset();
        for (seg, b) in busy.into_iter().enumerate() {
            if b != 0 {
                self.inner.write_u32(0x180 + (seg as u64) * 0x10, b);
            }
        }
    }

    pub fn attach_spd(&mut self, addr: u8, bytes: Vec<u8>) {
        if !(0x50..=0x57).contains(&addr) {
            return;
        }
        let seg = usize::from(addr >= 0x54);
        self.spds[seg].insert(addr, bytes);
        self.recompute_spd_bytes();
    }

    fn execute_smb(&mut self, seg: usize) {
        let base = 0x180 + (seg as u64) * 0x10;
        let cmd = self.inner.read_u32(base + 4);
        let cntl = self.inner.read_u32(base + 8);
        let dti = SmbCntl::SMB_DTI.read(cntl);
        let sa = SmbCmd::SLAVE_ADDR.read(cmd) as u8;
        let ba = SmbCmd::BYTE_ADDR.read(cmd) as usize;
        let is_write = SmbCmd::CMD_WRITE.is_set(cmd);
        let is_word = SmbCmd::WORD_ACCESS.is_set(cmd);
        let is_pntr = SmbCmd::PNTR_SEL.is_set(cmd);
        let dis_wrt = SmbCntl::SMB_DIS_WRT.is_set(cntl);

        // SMB_STAT bits: RDO, WOD, SBE, BUSY.
        let status = match dti {
            // EE1004 DDR4 SPD page select / RPA (0x36 = SPA0/RPA, 0x37 = SPA1).
            0x6 => {
                let has_512b = self.spds[seg].values().any(|s| s.len() > 256);
                let addr7 = (dti << 3) | u32::from(sa);
                match (addr7, is_write && !dis_wrt, is_pntr) {
                    (0x36, true, _) if has_512b => {
                        self.spd_page[seg] = 0;
                        SmbStat::WOD::SET.value
                    }
                    (0x37, true, _) if has_512b => {
                        self.spd_page[seg] = 1;
                        SmbStat::WOD::SET.value
                    }
                    (0x36, false, true) if has_512b && self.spd_page[seg] == 0 => {
                        SmbStat::RDO::SET.value
                    }
                    _ => SmbStat::SBE::SET.value,
                }
            }
            // SPD EEPROM read (0x50..=0x57).
            0xa if !is_write || dis_wrt => {
                let addr = 0x50 | sa;
                if let Some(spd) = self.spds[seg].get(&addr) {
                    let off = usize::from(self.spd_page[seg]) * 256 + ba;
                    if let Some(&b0) = spd.get(off) {
                        let data = if is_word {
                            // EE1004 word reads wrap within the active 256-byte page.
                            let off1 = usize::from(self.spd_page[seg]) * 256 + ((ba + 1) & 0xff);
                            let b1 = spd.get(off1).copied().unwrap_or(0xff);
                            u32::from(u16::from_le_bytes([b0, b1]))
                        } else {
                            u32::from(b0)
                        };
                        SmbStat::RDO::SET.value | SmbStat::RDATA.val(data).value
                    } else {
                        SmbStat::SBE::SET.value
                    }
                } else {
                    SmbStat::SBE::SET.value
                }
            }
            _ => SmbStat::SBE::SET.value,
        };
        if !SmbStat::SBE.is_set(status) || (dti == 0xa && ba == 0) {
            self.trace_events.push(format!(
                "iMC0 SMB[{seg}] dti={dti:#x} sa={sa} ba={ba:#04x} w={} => stat={status:#010x}",
                u8::from(is_write && !dis_wrt),
            ));
        }
        self.inner.write_u32(base, status);
        // Clear trigger bit so the command does not re-fire.
        self.inner
            .write_u32(base + 4, cmd & !SmbCmd::CMD_TRIGGER::SET.mask());
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }
}

impl Device for Imc0 {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.inner.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let prev_cntl = [self.inner.read_u32(0x188), self.inner.read_u32(0x198)];
        self.inner.write(offset, width, value);
        for (seg, &prev) in prev_cntl.iter().enumerate() {
            let stat_off = 0x180 + (seg as u64) * 0x10;
            let cmd_off = stat_off + 4;
            let cntl_off = stat_off + 8;
            if (cntl_off..cntl_off + 4).contains(&offset) {
                let mut cntl = self.inner.read_u32(cntl_off);
                // E5 v3 vol. 2 §3.1: SMB_DIS_WRT can only be written in SMM.
                // (CF8/CFC port accesses do not carry Access::smm, so MMCFG enforces this.)
                if !self.in_smm {
                    let dis = SmbCntl::SMB_DIS_WRT::SET.mask();
                    cntl = (cntl & !dis) | (prev & dis);
                    self.inner.write_u32(cntl_off, cntl);
                }
                // Holding SMB_CKOVRD low with SMB_SOFT_RST set recovers a sticky SMB_BUSY.
                if SmbCntl::SMB_SOFT_RST.is_set(cntl) && !SmbCntl::SMB_CKOVRD.is_set(cntl) {
                    let stat = self.inner.read_u32(stat_off);
                    self.inner
                        .write_u32(stat_off, stat & !SmbStat::BUSY::SET.mask());
                }
            }
            if (cmd_off..cmd_off + 4).contains(&offset) {
                let cmd = self.inner.read_u32(cmd_off);
                if SmbCmd::CMD_TRIGGER.is_set(cmd) {
                    self.execute_smb(seg);
                }
            }
        }
        // RCOMP_TIMER (19.0:0xc0): setting bit 30 (RCOMP) triggers impedance calibration;
        // completion sets bit 16 (FIRST_RCOMP_DONE) and clears bit 31 (RCOMP_IN_PROGRESS).
        if (0xc0..0xc4).contains(&offset) {
            let val = self.inner.read_u32(0xc0);
            if val & (1 << 30) != 0 {
                self.inner.write_u32(0xc0, (val & !(1 << 31)) | (1 << 16));
            }
        }
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.inner.write_u32(0x188, Self::SMBCNTL_RESET);
        self.inner.write_u32(0x198, Self::SMBCNTL_RESET);
        self.spd_page = [0, 0];
        self.in_smm = false;
        self.trace_events.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0xc0 => "rcomp_timer".into(),
            0x180 => "smb_stat_0".into(),
            0x184 => "smb_cmd_0".into(),
            0x188 => "smb_cntl_0".into(),
            0x190 => "smb_stat_1".into(),
            0x194 => "smb_cmd_1".into(),
            0x198 => "smb_cntl_1".into(),
            _ => return self.inner.name(offset),
        })
    }
}

/// Haswell-EP uncore + Wellsburg (C610) PCH chipset.
pub struct Grantley {
    pub iio_functions: BTreeMap<Bdf, UncoreFn>,
    pub uncore_functions: BTreeMap<(u8, u8), UncoreFn>,
    pub imc0: Imc0,
    pub dram: GrantleyDram,
    pub pcu1: Pcu1,
    pub mei: Mei,
    pub mei_mmio: MeiMmio,
    pub mei2: Option<Mei>,
    pub mei2_mmio: MeiMmio,
    pub hpet: Hpet,
    pub iobp: Iobp,
    pub reset_control: ResetControl,
    pub ich: IchSouthbridge,
    /// Active uncore bus number (reset default `0x01` on socket 0).
    pub uncore_bus: u8,
    /// Tracked `IA32_SMRR_PHYSBASE` (`0x1f2`) and `IA32_SMRR_PHYSMASK` (`0x1f3`).
    smrr_physbase: u64,
    smrr_physmask: u64,
    /// Cached `PAM0..6`, `SAD` (`DRAM_RULE`), and `HA0` `TAD` decode state.
    pam_cache: [u8; 7],
    sad_rules: Vec<SadRule>,
    tad_rules: Vec<TadRule>,
    decode_dirty: bool,
}

impl Deref for Grantley {
    type Target = IchSouthbridge;
    fn deref(&self) -> &Self::Target {
        &self.ich
    }
}

impl DerefMut for Grantley {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.ich
    }
}

impl Grantley {
    pub fn new(
        flash: Vec<u8>,
        lpc: Identity,
        mei: Identity,
        pch_functions: impl IntoIterator<Item = (Bdf, Identity)>,
        iio_functions: impl IntoIterator<Item = (Bdf, Identity)>,
        uncore_functions: impl IntoIterator<Item = ((u8, u8), Identity)>,
        clock: Clock,
    ) -> Self {
        let mut iio_map: BTreeMap<Bdf, UncoreFn> = iio_functions
            .into_iter()
            .map(|(bdf, id)| (bdf, UncoreFn::new(id)))
            .collect();
        let mut uncore_map: BTreeMap<(u8, u8), UncoreFn> = uncore_functions
            .into_iter()
            .map(|(df, id)| (df, UncoreFn::new(id)))
            .collect();

        // Reset defaults: uncore bus = 0x01 (CPUBUSNO valid), node ID = 0, MMCFG disabled.
        let reset_busno = 0x8000_0000 | (u32::from(DEFAULT_UNCORE_BUS) << 8);
        if let Some(ubox6) = uncore_map.get_mut(&(UBOX_DEV, UBOX_MISC_FN)) {
            // BIST_RESULTS (16.6:0xb4): 1 = core passed BIST (all 6 cores healthy).
            ubox6.write_u32(0xb4, 0x0000_003f);
        }
        if let Some(ubox) = uncore_map.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN)) {
            ubox.write_u32(CPUBUSNO_OFF, reset_busno);
            // BIOSNONSTICKYSCRATCHPAD0 (16.7:0x60): pCode LLC BIST complete (progress = 2).
            ubox.write_u32(0x60, 0x0000_0200);
        }
        if let Some(sad) = uncore_map.get_mut(&(SAD_DEV, SAD_FN)) {
            sad.write_u32(SAD_CONTROL_OFF, 0);
        }
        // Xeon E5-2620 v3 (Haswell-EP LCC, 6C, 1 HA, DDR4-1866) SKU fuses (E5 v3 vol. 2 §5.4).
        if let Some(pcu3) = uncore_map.get_mut(&(PCU_DEV, PCU_CAP_FN)) {
            // CAPID0: DE_SKTR1_EX = 0, DE_SKTR_EP4S = 0, DE_SKTR_EP2S = 1 (E5-2620 v3 is 2S EP),
            // LLC_WAY_EN = 0b100 (2.5 MiB/slice * 6 = 15 MiB).
            pcu3.write_u32(
                0x84,
                (Capid0::DE_SKTR_EP2S::SET + Capid0::LLC_WAY_EN.val(0b100)).value,
            );
            pcu3.write_u32(0x88, 0x1000_0000); // CAPID1: DMFC = 0b100 (DDR4-1866 max)
            pcu3.write_u32(0x8c, 0x0000_0000); // CAPID2: all PCIe/DMI/QPI links enabled
            pcu3.write_u32(0x90, 0x0000_0000); // CAPID3: all 4 memory channels enabled
            pcu3.write_u32(0x94, 0x0000_0000); // CAPID4: LCC physical chop (bits 7:6 = 0)
            pcu3.write_u32(0x98, 0x0000_003f); // CAPID5: 6 LLC/Cbo slices enabled (bits 17:0)
            pcu3.write_u32(0x9c, 0x0000_003f); // CAPID6: 6 LLC slices/cores, single HA (bit 29 = 0)
            pcu3.write_u32(0xb0, 0x0000_0100); // SMT_CONTROL: THREAD_MASK = 1 (1 thread/core)
            pcu3.write_u32(0xb4, 0x0000_003f); // RESOLVED_CORES: 6 cores
        }
        let take_id = |map: &mut BTreeMap<(u8, u8), UncoreFn>, key: (u8, u8), default_did: u16| {
            map.remove(&key)
                .map(|f| f.header.identity())
                .unwrap_or(Identity::intel(default_did, 0x02, 0x08_80_00, 0x80))
        };
        let imc0_id = take_id(&mut uncore_map, (IMC0_DEV, IMC0_MAIN_FN), 0x2fa8);
        let imc0_test_id = take_id(&mut uncore_map, (IMC0_DEV, IMC0_TEST_FN), 0x2f71);
        let default_dids: [[u16; 4]; CHANNELS] = [
            [0x2fb0, 0x2fb2, 0x2fbc, 0x2fbd],
            [0x2fb1, 0x2fb3, 0x2fbe, 0x2fbf],
            [0x2fb4, 0x2fb6, 0x2fb8, 0x2fb9],
            [0x2fb5, 0x2fb7, 0x2fba, 0x2fbb],
        ];
        let channel_ids: [ChannelIds; CHANNELS] = std::array::from_fn(|ch| {
            let (ctl, dp, ddrio, ddrio_ext) = CH_DF[ch];
            let dids = default_dids[ch];
            ChannelIds {
                ctl: take_id(&mut uncore_map, ctl, dids[0]),
                dp: take_id(&mut uncore_map, dp, dids[1]),
                ddrio: take_id(&mut uncore_map, ddrio, dids[2]),
                ddrio_ext: take_id(&mut uncore_map, ddrio_ext, dids[3]),
            }
        });
        let pcu1_id = take_id(&mut uncore_map, (PCU_DEV, PCU_MB_FN), 0x2f99);
        if let Some(map) = iio_map.get_mut(&IIO_MAP) {
            map.write_u32(TOLM_OFF, 0x0000_0000);
        }

        let mut ich = IchSouthbridge::new(
            flash,
            lpc,
            pch_functions,
            IchGeneration::Pch6,
            clock.clone(),
        );

        let mei_dev = Mei::new_sps(mei);
        let mei2_dev = ich
            .functions
            .remove(&MEI2)
            .map(|f| Mei::new_sps(f.header.identity()));

        Self {
            iio_functions: iio_map,
            uncore_functions: uncore_map,
            imc0: Imc0::new(imc0_id),
            dram: GrantleyDram::new(imc0_test_id, channel_ids),
            pcu1: Pcu1::new(pcu1_id),
            mei: mei_dev,
            mei_mmio: MeiMmio::new_sps(),
            mei2: mei2_dev,
            mei2_mmio: MeiMmio::new_sps(),
            hpet: Hpet::new(clock),
            iobp: Iobp::default(),
            reset_control: ResetControl::default(),
            ich,
            uncore_bus: DEFAULT_UNCORE_BUS,
            smrr_physbase: 0,
            smrr_physmask: 0,
            pam_cache: [0; 7],
            sad_rules: Vec::new(),
            tad_rules: Vec::new(),
            decode_dirty: true,
        }
    }

    pub fn with_cores(mut self, cores: usize) -> Self {
        let mask = if cores >= 18 {
            0x3_ffff
        } else {
            (1u32 << cores.max(1)) - 1
        };
        if let Some(ubox6) = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_MISC_FN)) {
            ubox6.write_u32(0xb4, mask);
        }
        if let Some(pcu3) = self.uncore_functions.get_mut(&(PCU_DEV, PCU_CAP_FN)) {
            pcu3.write_u32(0x98, mask);
            pcu3.write_u32(0x9c, mask);
            pcu3.write_u32(0xb4, mask);
        }
        self
    }

    pub fn attach_spd(&mut self, addr: u8, bytes: Vec<u8>) {
        self.imc0.attach_spd(addr, bytes);
    }

    #[cfg(test)]
    fn invalidate_decode_cache(&mut self) {
        self.decode_dirty = true;
    }

    fn refresh_decode_cache(&mut self) {
        self.decode_dirty = false;
        self.pam_cache = [0x33; 7];
        self.pam_cache[0] = 0x30;
        self.sad_rules.clear();
        if let Some(sad) = self
            .uncore_functions
            .get_mut(&(SAD_TARGET_DEV, SAD_TARGET_FN))
        {
            for (i, slot) in self.pam_cache.iter_mut().enumerate() {
                *slot = sad.read(PAM0_OFF + i as u64, Width::B1) as u8;
            }
            let mut prev_limit = 0u64;
            for n in 0..SAD_RULES {
                let rule = sad.read_u32(DRAM_RULE_OFF + (n as u64) * 8);
                if !DramRule::ENABLE.is_set(rule) {
                    continue;
                }
                let limit_end = (u64::from(DramRule::LIMIT.read(rule)) + 1) << 26;
                let is_dram = DramRule::ATTR.read(rule) == 0;
                self.sad_rules.push(SadRule {
                    start: prev_limit,
                    end: limit_end,
                    is_dram,
                });
                prev_limit = limit_end;
            }
        }
        self.tad_rules.clear();
        if let Some(ha0) = self.uncore_functions.get_mut(&(HA0_DEV, HA0_FN)) {
            let mut prev_limit = 0u64;
            for n in 0..TAD_RULES {
                let tad = ha0.read_u32(TAD_OFF + (n as u64) * 4);
                if tad == 0 {
                    continue;
                }
                let limit_end = (u64::from(TadRuleReg::LIMIT.read(tad)) + 1) << 26;
                if limit_end > prev_limit {
                    self.tad_rules.push(TadRule {
                        start: prev_limit,
                        end: limit_end,
                    });
                    prev_limit = limit_end;
                }
            }
        }
    }

    fn pam_allows(&self, addr: u64, write: bool) -> bool {
        pam_allows(addr, write, &self.pam_cache)
    }

    fn sad_allows_dram(&self, addr: u64) -> bool {
        self.sad_rules
            .iter()
            .find(|r| addr >= r.start && addr < r.end)
            .is_some_and(|r| r.is_dram)
    }

    fn tad_allows_dram(&self, addr: u64) -> bool {
        self.tad_rules
            .iter()
            .any(|r| addr >= r.start && addr < r.end)
    }

    fn mmcfg_window(&mut self) -> Option<(u64, u64)> {
        let sad = self.uncore_functions.get_mut(&(SAD_DEV, SAD_FN))?;
        let rule = sad.read_u32(MMCFG_RULE_OFF);
        if !MmcfgRule::ENABLE.is_set(rule) {
            return None;
        }
        let size = match MmcfgRule::LENGTH.read(rule) {
            0 => 256 << 20,
            1 => 128 << 20,
            2 => 64 << 20,
            _ => return None,
        };
        let base = u64::from(MmcfgRule::BASE.read(rule)) << 26;
        Some((base, size))
    }

    fn sync_uncore_bus(&mut self) {
        if let Some(ubox) = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN)) {
            let busno = ubox.read_u32(CPUBUSNO_OFF);
            if CpuBusNo::VALID.is_set(busno) {
                let bus = CpuBusNo::UNCORE.read(busno) as u8;
                if bus != 0 && bus != self.uncore_bus {
                    self.uncore_bus = bus;
                }
            }
        }
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        self.sync_uncore_bus();
        let label = format!("pci {bdf}");
        if bdf == MEI {
            return if register < 0x100 {
                Hit::new(&mut self.mei, register, label)
            } else {
                Hit::new(
                    &mut self.ich.absent,
                    register,
                    format!("{label} (extended)"),
                )
            };
        }
        if bdf == MEI2
            && let Some(mei2) = &mut self.mei2
        {
            return if register < 0x100 {
                Hit::new(mei2, register, label)
            } else {
                Hit::new(
                    &mut self.ich.absent,
                    register,
                    format!("{label} (extended)"),
                )
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (IMC0_DEV, IMC0_MAIN_FN) {
            return if register < 0x1000 {
                Hit::new(&mut self.imc0, register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (IMC0_DEV, IMC0_TEST_FN) {
            return if register < 0x1000 {
                Hit::new(
                    &mut self.dram,
                    TEST_BASE + register,
                    format!("uncore {bdf}"),
                )
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus {
            let df = (bdf.device, bdf.function);
            for (ch, &(ctl, dp, ddrio, ddrio_ext)) in CH_DF.iter().enumerate() {
                let block = if df == ctl {
                    Some(CTL_BASE)
                } else if df == dp {
                    Some(DP_BASE)
                } else if df == ddrio {
                    Some(DDRIO_BASE)
                } else if df == ddrio_ext {
                    Some(DDRIO_EXT_BASE)
                } else {
                    None
                };
                if let Some(base) = block {
                    return if register < 0x1000 {
                        Hit::new(
                            &mut self.dram,
                            ch_base(ch, base) + register,
                            format!("uncore {bdf}"),
                        )
                    } else {
                        Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
                    };
                }
            }
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (PCU_DEV, PCU_MB_FN) {
            return if register < 0x1000 {
                Hit::new(&mut self.pcu1, register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus
            && let Some(func) = self.uncore_functions.get_mut(&(bdf.device, bdf.function))
        {
            if matches!(
                (bdf.device, bdf.function),
                (SAD_TARGET_DEV, SAD_TARGET_FN) | (HA0_DEV, HA0_FN)
            ) {
                self.decode_dirty = true;
            }
            return if register < 0x1000 {
                Hit::new(func, register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if let Some(func) = self.iio_functions.get_mut(&bdf) {
            return if register < 0x1000 {
                Hit::new(func, register, format!("iio {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("iio {bdf} (hi)"))
            };
        }
        if register >= 0x100 {
            return Hit::new(
                &mut self.ich.absent,
                register,
                format!("{label} (extended)"),
            );
        }
        self.ich.config_southbridge(bdf, register)
    }

    fn mei_mmio_base(mei: &Mei) -> Option<u64> {
        if mei.header.command.get() & 2 == 0 {
            return None;
        }
        let low = u64::from(mei.header.bar[0].get() & !0xf);
        let high = u64::from(mei.header.bar[1].get());
        let base = high << 32 | low;
        (base != 0).then_some(base)
    }

    fn in_protected_smram(&mut self, addr: u64, access: Access) -> bool {
        if access.smm || addr >= GIB4 {
            return false;
        }
        // CPU SMRAM protection follows IA32_SMRR_PHYSBASE/PHYSMASK (MSR 0x1f2/0x1f3)
        // once valid (bit 11). SMRR encodes bits 31:12 only and covers memory below
        // 4 GiB (SDM Vol. 3 §12.11.8); upper bits must not alias high DRAM.
        // IIO TSEG only aborts DMA (E5 v3 vol. 2 §6.6.21).
        if self.smrr_physmask & (1 << 11) != 0 {
            let mask = self.smrr_physmask & 0xffff_f000;
            let base = self.smrr_physbase & mask;
            if (addr & mask) == base {
                return true;
            }
        }
        false
    }

    fn ram_offset(&mut self, addr: u64, access: Access) -> Option<u64> {
        if self.decode_dirty {
            self.refresh_decode_cache();
        }
        if self.in_protected_smram(addr, access)
            || !self.pam_allows(addr, access.write)
            || !self.sad_allows_dram(addr)
            || !self.tad_allows_dram(addr)
        {
            return None;
        }
        let spd_cap = self.imc0.spd_bytes();
        let map = self.iio_functions.get_mut(&IIO_MAP)?;
        let tolm = map.read_u32(TOLM_OFF);
        if tolm == 0 || spd_cap == 0 {
            return None;
        }
        // IIO TOLM bits 31:26 encode the inclusive 64 MiB top-of-low-memory granule.
        let tolm_end = ((u64::from(tolm >> 26) + 1) << 26).min(GIB4);
        let tohm_lo = map.read_u32(TOHM_OFF);
        let tohm_hi = map.read_u32(TOHM_OFF + 4);
        let tohm_raw = (u64::from(tohm_hi) << 32) | u64::from(tohm_lo);
        let high_cap = spd_cap.saturating_sub(tolm_end);
        let tohm_end = if tohm_raw != 0 && high_cap > 0 {
            (((tohm_raw >> 26) + 1) << 26).min(GIB4.saturating_add(high_cap))
        } else {
            0
        };
        // Grow `ich.ram` once to cover the full physical map (low + high) so
        // `PciDma` can reach DRAM above 4 GiB directly.
        let low_top = tolm_end.min(spd_cap);
        let span = if tohm_end > GIB4 { tohm_end } else { low_top };
        self.ich.ram.grow(span as usize);
        if addr >= GIB4 {
            (addr < tohm_end).then_some(addr)
        } else {
            (addr < low_top).then_some(addr)
        }
    }
}

impl Chipset for Grantley {
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        if let Some(offset) = self.ram_offset(addr, access)
            && let Some(bytes) = self.ich.ram.bytes()
            && (offset as usize) < bytes.len()
        {
            let source = &bytes[offset as usize..];
            let len = source.len().min(buf.len());
            buf[..len].copy_from_slice(&source[..len]);
            return len;
        }
        if let Some(offset) = self.ich.flash_offset(addr) {
            return self.ich.flash.peek_bios(offset, buf);
        }
        0
    }

    fn tick(&mut self) {
        self.ich.tick_with_hpet(self.hpet.legacy_irq0());
    }

    fn interrupt_pending(&mut self) -> bool {
        self.ich.interrupt_pending()
    }

    fn take_smi(&mut self) -> bool {
        self.ich.take_smi()
    }

    fn take_reset(&mut self) -> Option<ResetKind> {
        self.reset_control
            .take_reset()
            .or_else(|| self.ich.take_reset())
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        let mut events = self.imc0.take_trace_events();
        events.extend(self.dram.take_trace_events());
        events.extend(self.pcu1.take_trace_events());
        events
    }

    fn warm_reset(&mut self) {
        // Preserve sticky BIOSSCRATCHPAD0..7 (16.7:0x40..=0x5c) and SKU fuses / BIST results.
        let sticky_ubox: [u32; 8] = std::array::from_fn(|i| {
            self.uncore_functions
                .get_mut(&(UBOX_DEV, UBOX_BUSNO_FN))
                .map(|u| u.read_u32(0x40 + (i as u64) * 4))
                .unwrap_or(0)
        });
        let pcu3_fuses: Vec<(u64, u32)> = [0x84, 0x88, 0x8c, 0x90, 0x94, 0x98, 0x9c, 0xb0, 0xb4]
            .into_iter()
            .filter_map(|off| {
                let v = self
                    .uncore_functions
                    .get_mut(&(PCU_DEV, PCU_CAP_FN))?
                    .read_u32(off);
                Some((off, v))
            })
            .collect();
        let bist_results = self
            .uncore_functions
            .get_mut(&(UBOX_DEV, UBOX_MISC_FN))
            .map(|u| u.read_u32(0xb4))
            .unwrap_or(0x3f);

        for func in self.iio_functions.values_mut() {
            func.reset();
        }
        for func in self.uncore_functions.values_mut() {
            func.reset();
        }

        // Restore warm-reset-persistent state and pCode reset defaults.
        self.uncore_bus = DEFAULT_UNCORE_BUS;
        let reset_busno = 0x8000_0000 | (u32::from(DEFAULT_UNCORE_BUS) << 8);
        if let Some(ubox6) = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_MISC_FN)) {
            ubox6.write_u32(0xb4, bist_results);
        }
        if let Some(ubox) = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN)) {
            for (i, val) in sticky_ubox.into_iter().enumerate() {
                ubox.write_u32(0x40 + (i as u64) * 4, val);
            }
            ubox.write_u32(CPUBUSNO_OFF, reset_busno);
            ubox.write_u32(0x60, 0x0000_0200);
        }
        if let Some(pcu3) = self.uncore_functions.get_mut(&(PCU_DEV, PCU_CAP_FN)) {
            for (off, val) in pcu3_fuses {
                pcu3.write_u32(off, val);
            }
        }

        self.imc0.warm_reset();
        self.dram.reset();
        self.pcu1.warm_reset();
        self.mei.reset();
        self.mei_mmio.reset();
        if let Some(mei2) = &mut self.mei2 {
            mei2.reset();
        }
        self.mei2_mmio.reset();
        self.hpet.reset();
        self.iobp.reset();
        self.reset_control.reset();
        self.smrr_physbase = 0;
        self.smrr_physmask = 0;
        self.decode_dirty = true;
        self.ich.warm_reset();
    }

    fn msr_read(&mut self, index: u32) -> Option<u64> {
        if index == 0x300 {
            let ubox = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN))?;
            return Some(u64::from(ubox.read_u32(CPUBUSNO_OFF)));
        }
        None
    }

    fn msr_written(&mut self, index: u32, value: u64) {
        match index {
            0x1f2 => self.smrr_physbase = value,
            0x1f3 => self.smrr_physmask = value,
            _ => {}
        }
    }

    fn eoi(&mut self, vector: u8) {
        self.ich.ioapic.eoi(vector);
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.ich.acknowledge_interrupt()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        // Track SMM context for SPI SMM_BWP and iMC0 SMBCNTL.DIS_WRT.
        if let IchSpi::Pch(spi) = &self.ich.spi {
            spi.set_in_smm(access.smm);
        }
        self.imc0.set_in_smm(access.smm);
        if let Some((base, size)) = self.mmcfg_window()
            && let Some(offset) = within(addr, base, size)
        {
            let bdf = Bdf::new(
                (offset >> 20) as u8,
                (offset >> 15 & 0x1f) as u8,
                (offset >> 12 & 7) as u8,
            );
            return Some(self.config(bdf, offset & 0xfff));
        }
        if let Some(base) = Self::mei_mmio_base(&self.mei)
            && let Some(offset) = within(addr, base, 16)
        {
            return Some(Hit::new(&mut self.mei_mmio, offset, "mei mmio"));
        }
        if let Some(mei2) = &self.mei2
            && let Some(base) = Self::mei_mmio_base(mei2)
            && let Some(offset) = within(addr, base, 16)
        {
            return Some(Hit::new(&mut self.mei2_mmio, offset, "mei2 mmio"));
        }
        let hptc = self.ich.rcba.read(0x3404, Width::B1);
        if hptc & 0x80 != 0
            && let Some(offset) = within(addr, Hpet::BASE + ((hptc & 3) << 12), Hpet::LEN)
        {
            return Some(Hit::new(&mut self.hpet, offset, "hpet"));
        }
        let rcba = self.ich.lpc.rcba.get();
        if rcba & 1 != 0
            && let Some(offset) = within(
                addr,
                u64::from(rcba & 0xffff_c000) + Iobp::RCBA_OFFSET,
                Iobp::LEN,
            )
        {
            return Some(Hit::new(&mut self.iobp, offset, "iobp"));
        }
        if let Some(offset) = self.ram_offset(addr, access) {
            return Some(Hit::new(&mut self.ich.ram, offset, "ram").quiet());
        }
        self.ich.decode_mmio(addr)
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.ich.config_address, 0, "pci address").quiet());
        }
        if (ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port) {
            let (bdf, register) = self.ich.config_address.target(port)?;
            return Some(self.config(bdf, register));
        }
        if port == RESET_CONTROL && width == Width::B1 {
            return Some(Hit::new(&mut self.reset_control, 0, "rst_cnt"));
        }
        self.ich.decode_port(port)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(device: u16, class: u32) -> Identity {
        Identity {
            vendor: 0x8086,
            device,
            revision: 0x02,
            class,
            header_type: 0x80,
        }
    }

    fn grantley() -> Grantley {
        Grantley::new(
            vec![0; 0x1000],
            id(0x8d47, 0x06_01_00),
            id(0x8d3a, 0x07_80_00),
            [(MEI2, id(0x8d3b, 0x07_80_00))],
            [(IIO_MAP, id(0x2f28, 0x08_80_00))],
            [
                ((SAD_TARGET_DEV, SAD_TARGET_FN), id(0x2ffc, 0x08_80_00)),
                ((SAD_DEV, SAD_FN), id(0x2ffd, 0x08_80_00)),
                ((UBOX_DEV, UBOX_BUSNO_FN), id(0x2f1f, 0x08_80_00)),
                ((HA0_DEV, HA0_FN), id(0x2fa0, 0x08_80_00)),
                ((PCU_DEV, PCU_MB_FN), id(0x2f99, 0x08_80_00)),
            ],
            Clock::new(),
        )
    }

    #[test]
    fn grantley_enforces_sps_smbus_pcu_iobp_smrr_and_w1c() {
        let mut g = grantley();
        // Wellsburg SPS HECI personality.
        assert_eq!(g.mei.hfs.get(), crate::bd82x6x::HFS_SPS_NORMAL);
        assert_eq!(g.mei.uma.get(), 0);
        assert_eq!(
            g.mei2.as_ref().unwrap().hfs.get(),
            crate::bd82x6x::HFS_SPS_NORMAL
        );

        // SMBCNTL resets to 0xac00_0000 (DTI=0xa, CKOVRD=1, DIS_WRT=1);
        // DIS_WRT can only be cleared in SMM.
        assert_eq!(g.imc0.read(0x188, Width::B4), 0xac00_0000);
        g.imc0.set_in_smm(false);
        g.imc0.write(0x188, Width::B4, 0xa800_0000);
        assert_ne!(g.imc0.read(0x188, Width::B4) & (1 << 26), 0);
        g.imc0.set_in_smm(true);
        g.imc0.write(0x188, Width::B4, 0xa800_0000);
        assert_eq!(g.imc0.read(0x188, Width::B4) & (1 << 26), 0);
        g.warm_reset();
        assert_eq!(g.imc0.read(0x188, Width::B4), 0xac00_0000);

        // MC_BIOS_REQ latches QCLK into MC_BIOS_DATA only on warm reset.
        g.pcu1.write(0x98, Width::B4, 0x8000_000e);
        assert_eq!(g.pcu1.read(0x9c, Width::B4), 0);
        g.warm_reset();
        assert_eq!(g.pcu1.read(0x9c, Width::B4), 0x0e);

        // IOBP reports failure on unknown opcode.
        g.iobp.write(8, Width::B2, (0x99u64 << 8) | 1);
        assert_eq!(g.iobp.read(8, Width::B2) & 0x7, 0x2);

        // MMCFG window and SMRR protection are checked unconditionally (no SPD required).
        g.uncore_functions
            .get_mut(&(SAD_DEV, SAD_FN))
            .unwrap()
            .write_u32(MMCFG_RULE_OFF, 0x7c00_0001);
        assert_eq!(g.mmcfg_window(), Some((0x7c00_0000, 256 << 20)));
        assert_ne!(
            g.memory(0x7c00_0000, Access::default()).unwrap().label,
            "ram"
        );
        g.msr_written(0x1f2, 0x7f00_0000);
        g.msr_written(0x1f3, 0x0000_0000_ff00_0800);
        assert!(g.in_protected_smram(0x7f00_0000, Access::default()));
        assert!(!g.in_protected_smram(0x4_7f00_0000, Access::default()));
        assert!(!g.in_protected_smram(
            0x7f00_0000,
            Access {
                smm: true,
                ..Access::default()
            }
        ));

        // Sub-dword write to byte 1 of ALERTSIGNAL must not clear bit 0.
        g.dram.channels[0].dp.write_u32(0x164, 1);
        g.dram.write(DP_BASE + 0x165, Width::B1, 0xff);
        assert_eq!(g.dram.channels[0].dp.read_u32(0x164) & 1, 1);
        g.dram.write(DP_BASE + 0x164, Width::B1, 1);
        assert_eq!(g.dram.channels[0].dp.read_u32(0x164) & 1, 0);

        // PAM0..6 gate shadow RAM reads/writes at 0xc0000..0xfffff and deny VGA 0xa0000..0xbffff.
        g.refresh_decode_cache();
        assert!(!g.pam_allows(0xa0000, false));
        assert!(!g.pam_allows(0xf0000, false));
        assert!(!g.pam_allows(0xf0000, true));
        // Empty SAD denies DRAM.
        assert!(!g.sad_allows_dram(0x1000));
        assert!(!g.tad_allows_dram(0x1000));
        g.uncore_functions
            .get_mut(&(SAD_TARGET_DEV, SAD_TARGET_FN))
            .unwrap()
            .write_u32(PAM0_OFF, 0x0000_0010); // PAM0 RO
        g.invalidate_decode_cache();
        g.refresh_decode_cache();
        assert!(g.pam_allows(0xf0000, false));
        assert!(!g.pam_allows(0xf0000, true));
        g.uncore_functions
            .get_mut(&(SAD_TARGET_DEV, SAD_TARGET_FN))
            .unwrap()
            .write_u32(PAM0_OFF, 0x0000_0030); // PAM0 RW
        g.invalidate_decode_cache();
        g.refresh_decode_cache();
        assert!(g.pam_allows(0xf0000, true));

        // SAD DRAM_RULE and HA0 TAD enforce upper/hole limits once enabled.
        let sad_limit = ((0x4000_0000u32 >> 26) - 1) << 6;
        g.uncore_functions
            .get_mut(&(SAD_TARGET_DEV, SAD_TARGET_FN))
            .unwrap()
            .write_u32(DRAM_RULE_OFF, sad_limit | 1);
        g.invalidate_decode_cache();
        g.refresh_decode_cache();
        assert!(g.sad_allows_dram(0x3fff_f000));
        assert!(!g.sad_allows_dram(0x4000_0000));
        let tad_limit = ((0x2000_0000u32 >> 26) - 1) << 12;
        g.uncore_functions
            .get_mut(&(HA0_DEV, HA0_FN))
            .unwrap()
            .write_u32(TAD_OFF, tad_limit);
        g.invalidate_decode_cache();
        g.refresh_decode_cache();
        assert!(g.tad_allows_dram(0x1fff_f000));
        assert!(!g.tad_allows_dram(0x2000_0000));
    }
}
