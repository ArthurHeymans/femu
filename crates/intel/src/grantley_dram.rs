//! Haswell-EP / Grantley DDR4 memory controller test engine (`19.1`),
//! per-channel control (`20.0..1`, `21.0..1`), data path (`20.2..3`, `21.2..3`),
//! and DDRIO PHY (`20.4..7`, `23.4..7`) with physics-based training feedback
//! modeled after [`crate::snb_dram`].
//!
//! Register layouts follow Xeon E5 v3 datasheet vol. 2 §3 and `fstart`'s
//! `haswell_ep::raminit::{phy, receive, command, cpgc}`.

use femu_bus::{Device, Width};
use femu_pci::Identity;
use tock_registers::register_bitfields;

use crate::grantley::UncoreFn;

register_bitfields![u32,
    PatCadbMrs [
        START OFFSET(8) NUMBITS(4) [],
        END OFFSET(16) NUMBITS(4) [],
        CURRENT OFFSET(24) NUMBITS(4) []
    ],
    PatCadbProg0 [
        ADDR OFFSET(0) NUMBITS(17) [],
        BANK OFFSET(24) NUMBITS(4) []
    ],
    PatCadbProg1 [
        CS_N OFFSET(0) NUMBITS(10) [],
        CTRL OFFSET(12) NUMBITS(4) [],
        CKE OFFSET(24) NUMBITS(6) [],
        PAR OFFSET(31) NUMBITS(1) []
    ],
    MiscCkeCtl [
        CKE_OVR OFFSET(0) NUMBITS(8) [],
        CKE_ON OFFSET(15) NUMBITS(8) []
    ],
    MiscOdtCtl [
        MPR_READS OFFSET(31) NUMBITS(1) []
    ],
    SeqCtl [
        LOCAL_START OFFSET(0) NUMBITS(1) [],
        LOCAL_CLEAR_ERRS OFFSET(2) NUMBITS(1) [],
        GLOBAL_ENABLE OFFSET(7) NUMBITS(1) [],
        INIT_MODE OFFSET(8) NUMBITS(2) [],
        SUBSEQ_START OFFSET(15) NUMBITS(4) [],
        SUBSEQ_END OFFSET(19) NUMBITS(4) []
    ],
    GlobalCtrl [
        START_TEST OFFSET(0) NUMBITS(1) [],
        CLEAR_ERRS OFFSET(2) NUMBITS(1) []
    ],
    SubSeqCtl [
        TYPE OFFSET(20) NUMBITS(4) []
    ],
    BaseAddrStartHi [
        LOGICAL_RANK OFFSET(24) NUMBITS(3) []
    ],
    DataControl0 [
        RCVEN_TRAIN OFFSET(0) NUMBITS(1) [],
        WL_TRAIN OFFSET(1) NUMBITS(1) [],
        SENSE_AMP_TRAIN OFFSET(2) NUMBITS(1) [],
        RF_WRITE OFFSET(21) NUMBITS(1) [],
        RANK OFFSET(22) NUMBITS(3) []
    ],
    TxGroup0 [
        TX_DQ OFFSET(0) NUMBITS(9) [],
        TX_DQS OFFSET(9) NUMBITS(9) []
    ],
    RxGroup0 [
        RCVEN OFFSET(0) NUMBITS(9) [],
        DQS_P OFFSET(10) NUMBITS(7) [],
        DQS_N OFFSET(17) NUMBITS(7) []
    ],
    TcOthp [
        T_CWL_ADJ OFFSET(8) NUMBITS(3) []
    ],
    AlertSignal [
        SEEN OFFSET(0) NUMBITS(1) []
    ],
    VmseError [
        CURRENT OFFSET(24) NUMBITS(1) [],
        OBSERVED_ASSERT OFFSET(25) NUMBITS(1) []
    ]
];

/// Maximum DIMM slots per channel (4 CS bits per slot on the 10-CS bus).
pub const MAX_DIMMS: usize = 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CadbCmd {
    Mrs,
    MprWrite,
    Zqcl,
}

impl CadbCmd {
    fn from_ctrl(ctrl: u32) -> Option<Self> {
        match ctrl {
            0b1000 => Some(Self::Mrs),
            0b1100 => Some(Self::MprWrite),
            0b1110 => Some(Self::Zqcl),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CpgcMode {
    NormalTest,
    Mrs,
}

impl CpgcMode {
    fn from_raw(raw: u32) -> Option<Self> {
        match raw {
            1 => Some(Self::NormalTest),
            2 => Some(Self::Mrs),
            _ => None,
        }
    }
}

/// Channels per Haswell-EP memory controller (`1MC` configuration).
pub const CHANNELS: usize = 4;
/// Data + ECC byte lanes per DDR4 channel.
pub const BYTES: usize = 9;
/// Low + high nibble strobes per channel (DQS0..8 low, DQS9..17 high).
pub const STROBES: usize = 2 * BYTES;
/// Maximum logical ranks per channel.
pub const RANKS: usize = 8;

/// PI ticks per QCLK (one DCLK/DQS period = 2 QCLK = 128 PI ticks).
const QCLK_PI: i32 = 64;
const DCLK_PI: i32 = 2 * QCLK_PI;

/// Command PI groups across `DDRCRCMDPICODING{,2}` on sides A and B.
pub const CMD_GROUPS: usize = 12;

/// Window bases inside [`GrantleyDram`]'s [`Device`] implementation.
pub const TEST_BASE: u64 = 0x0000;
pub const DP_BASE: u64 = 0x1000;
pub const DDRIO_BASE: u64 = 0x2000;
pub const DDRIO_EXT_BASE: u64 = 0x3000;
pub const CTL_BASE: u64 = 0x4000;
/// Address stride between per-channel `(DP, DDRIO, DDRIO_EXT, CTL)` windows.
pub const CH_STRIDE: u64 = 0x4000;

/// Device offset for `channel`'s `block_base` (`DP_BASE`..=`CTL_BASE`).
#[inline]
pub const fn ch_base(channel: usize, block_base: u64) -> u64 {
    block_base + (channel as u64) * CH_STRIDE
}

/// PCI identities for one channel's four register functions.
#[derive(Clone, Copy, Debug)]
pub struct ChannelIds {
    pub ctl: Identity,
    pub dp: Identity,
    pub ddrio: Identity,
    pub ddrio_ext: Identity,
}

/// True physical signal timings for one channel's DIMM strobes and ranks.
///
/// Feedback registers are computed from the programmed delays relative to
/// these parameters rather than returning canned training answers.
#[derive(Clone, Debug)]
pub struct ChannelTiming {
    /// True DQS burst-start arrival time in PI ticks (`rcven + 64*(rtl - iol)`).
    pub dqs_start_pi: [[i32; STROBES]; RANKS],
    /// True center of the RCD command-to-clock passing eye for each CMD PI group.
    pub cmd_center_pi: [i32; CMD_GROUPS],
    /// Half-width of the command-to-clock passing eye in PI ticks.
    pub cmd_half_eye_pi: i32,
    /// True center of the read DQ/DQS passing eye in PI ticks (within `0..72`).
    pub rx_dqs_center_pi: [[i32; STROBES]; RANKS],
    /// Half-width of the read DQ/DQS passing eye in PI ticks.
    pub rx_dqs_half_eye_pi: i32,
    /// True CK arrival edge for write leveling in PI ticks (within `128..256`).
    pub wl_ck_pi: [[i32; STROBES]; RANKS],
    /// True write DQ offset relative to DQS in PI ticks.
    pub tx_dq_offset_pi: [[i32; STROBES]; RANKS],
    /// Half-width of the write DQ-to-DQS passing eye in PI ticks.
    pub tx_dq_half_eye_pi: i32,
    /// True `TCOTHP.T_CWL_ADJ` cycle offset (`0` = nominal DCLK).
    pub cwl_adj_cycles: i32,
}

impl Default for ChannelTiming {
    fn default() -> Self {
        let mut dqs_start_pi = [[0; STROBES]; RANKS];
        let mut rx_dqs_center_pi = [[0; STROBES]; RANKS];
        let mut wl_ck_pi = [[0; STROBES]; RANKS];
        let mut tx_dq_offset_pi = [[0; STROBES]; RANKS];
        for rank in 0..RANKS {
            for strobe in 0..STROBES {
                let lane = strobe % BYTES;
                let nibble = strobe / BYTES;
                // guess: synthetic RDIMM fly-by skew across byte lanes (no board measurement cited),
                // landing inside the BIOS/fstart seed window (SEED_RTL=69, SEED_IO=4).
                dqs_start_pi[rank][strobe] = QCLK_PI * (65 - 4)
                    + 24
                    + (lane as i32) * 2
                    + (nibble as i32)
                    + (rank as i32) * 3;
                rx_dqs_center_pi[rank][strobe] = 34 + (lane % 4) as i32 * 2 + nibble as i32;
                wl_ck_pi[rank][strobe] =
                    176 + (lane % 5) as i32 * 4 + nibble as i32 + (rank as i32) * 2;
                tx_dq_offset_pi[rank][strobe] = -8 + (lane % 5) as i32;
            }
        }
        let cmd_center_pi = std::array::from_fn(|g| 132 + (g % 5) as i32);
        Self {
            dqs_start_pi,
            cmd_center_pi,
            cmd_half_eye_pi: 38,
            rx_dqs_center_pi,
            rx_dqs_half_eye_pi: 18,
            wl_ck_pi,
            tx_dq_offset_pi,
            tx_dq_half_eye_pi: 24,
            cwl_adj_cycles: 0,
        }
    }
}

/// Per-channel control, data-path, DDRIO, CADB/MRS/CKE, and training state.
pub struct DramChannel {
    pub ctl: UncoreFn,
    pub dp: UncoreFn,
    pub ddrio: UncoreFn,
    pub ddrio_ext: UncoreFn,
    pub timing: ChannelTiming,
    /// Per-rank, per-strobe write validity latched by the last CPGC write sequence.
    tx_written: [[bool; STROBES]; RANKS],
    tx_seen_write: [bool; RANKS],
    /// 16-entry CADB pattern buffer (`(PATCADBPROG0, PATCADBPROG1)`).
    cadb_lines: [(u32, u32); 16],
    /// Effective per-rank CKE levels (from last CADB line or `MISCCKECTL` override).
    cke_level: u8,
    /// Per-rank DDR4 mode registers MR0..=MR6 (Side A view).
    mr: [[u16; 7]; RANKS],
    /// Per-DIMM RCD control words written via MR7 (4-bit RC00..RC0F, 8-bit RC1x..RCFx).
    rcw: [[u8; 256]; MAX_DIMMS],
    /// Per-rank ZQCL calibration observed.
    zq_calibrated: [bool; RANKS],
    /// Per-rank last MPR pattern write (Side A loc 0, Side B loc 3).
    mpr_pattern: [[u8; 2]; RANKS],
    cpgc_count: u32,
    wl_count: u32,
}

impl DramChannel {
    pub fn new(ids: ChannelIds) -> Self {
        Self {
            ctl: UncoreFn::new(ids.ctl),
            dp: UncoreFn::new(ids.dp),
            ddrio: UncoreFn::new(ids.ddrio),
            ddrio_ext: UncoreFn::new(ids.ddrio_ext),
            timing: ChannelTiming::default(),
            tx_written: [[false; STROBES]; RANKS],
            tx_seen_write: [false; RANKS],
            cadb_lines: [(0, 0); 16],
            cke_level: 0,
            mr: [[0; 7]; RANKS],
            rcw: [[0; 256]; MAX_DIMMS],
            zq_calibrated: [false; RANKS],
            mpr_pattern: [[0; 2]; RANKS],
            cpgc_count: 0,
            wl_count: 0,
        }
    }

    pub fn reset(&mut self) {
        self.ctl.reset();
        self.dp.reset();
        self.ddrio.reset();
        self.ddrio_ext.reset();
        self.tx_written = [[false; STROBES]; RANKS];
        self.tx_seen_write = [false; RANKS];
        self.cadb_lines = [(0, 0); 16];
        self.cke_level = 0;
        self.mr = [[0; 7]; RANKS];
        self.rcw = [[0; 256]; MAX_DIMMS];
        self.zq_calibrated = [false; RANKS];
        self.mpr_pattern = [[0; 2]; RANKS];
        self.cpgc_count = 0;
        self.wl_count = 0;
    }

    pub fn mr(&self, rank: usize, reg: usize) -> u16 {
        self.mr[rank][reg]
    }

    pub fn rcw(&self, dimm: usize, word: usize) -> u8 {
        self.rcw[dimm][word]
    }

    pub fn zq_calibrated(&self, rank: usize) -> bool {
        self.zq_calibrated[rank]
    }

    pub fn cke_level(&self) -> u8 {
        self.cke_level
    }

    pub fn mpr_pattern(&self, rank: usize, side: usize) -> u8 {
        self.mpr_pattern[rank][side]
    }

    fn byte_loc(lane: usize, offset: u64) -> (bool, u64) {
        if lane < 7 {
            (false, 0x200 * (lane as u64 + 1) + offset)
        } else {
            (true, 0x200 * (lane as u64 - 6) + offset)
        }
    }

    fn read_byte_u32(&mut self, lane: usize, offset: u64) -> u32 {
        let (ext, addr) = Self::byte_loc(lane, offset);
        if ext {
            self.ddrio_ext.read_u32(addr)
        } else {
            self.ddrio.read_u32(addr)
        }
    }

    fn write_byte_u32(&mut self, lane: usize, offset: u64, val: u32) {
        let (ext, addr) = Self::byte_loc(lane, offset);
        if ext {
            self.ddrio_ext.write_u32(addr, val);
        } else {
            self.ddrio.write_u32(addr, val);
        }
    }

    fn read_nibble_u32(&mut self, strobe: usize, offset: u64) -> u32 {
        let lane = strobe % BYTES;
        let off = offset + 0x100 * ((strobe / BYTES) as u64);
        self.read_byte_u32(lane, off)
    }

    fn round_trip(&mut self, rank: usize) -> i32 {
        let reg = self.dp.read_u32(0x80 + 4 * ((rank / 4) as u64));
        ((reg >> (8 * (rank % 4))) & 0xff) as i32
    }

    fn io_latency(&mut self, rank: usize) -> i32 {
        let reg = self.dp.read_u32(0x8c);
        ((reg >> (4 * rank)) & 0xf) as i32
    }

    fn cmd_pi_values(&mut self) -> [i32; CMD_GROUPS] {
        let mut out = [0i32; CMD_GROUPS];
        for (i, &off) in [0x608u64, 0x618, 0xc08, 0xc18].iter().enumerate() {
            let word = self.ddrio_ext.read_u32(off);
            for f in 0..3 {
                out[i * 3 + f] = ((word >> (f * 9)) & 0xff) as i32;
            }
        }
        out
    }

    fn clear_cpgc_errors(&mut self) {
        for off in [
            0x558u64, 0x55c, 0x560, 0x564, 0x568, 0x56c, 0x570, 0x574, 0x610,
        ] {
            self.ctl.write_u32(off, 0);
        }
    }

    fn cwl_adj_cycles(&mut self) -> i32 {
        let raw = TcOthp::T_CWL_ADJ.read(self.ctl.read_u32(0x20c)) as i32;
        if raw == 4 { -1 } else { raw }
    }

    /// Execute the programmed CADB pattern buffer (`PATCADBMRS.START..=END`)
    /// when `CPGC_SEQCTL_n` launches in `Mrs` mode (`INITIALIZATION_MODE == 2`).
    /// Returns `true` if an enabled RCD parity checker observed a C/A parity error.
    fn run_cadb_burst(&mut self) -> bool {
        let mrs = self.ctl.read_u32(0x504);
        let start = PatCadbMrs::START.read(mrs) as usize;
        let end = PatCadbMrs::END.read(mrs) as usize;
        let misc_cke = self.ctl.read_u32(0x544);
        let cke_ovr = MiscCkeCtl::CKE_OVR.read(misc_cke) as u8;
        let cke_on = MiscCkeCtl::CKE_ON.read(misc_cke) as u8;

        let mut idx = start;
        let mut parity_error = false;
        for _ in 0..16 {
            let (prog0, prog1) = self.cadb_lines[idx];
            let mrs_cur = self.ctl.read_u32(0x504);
            self.ctl.write_u32(
                0x504,
                (mrs_cur & !PatCadbMrs::CURRENT::SET.mask())
                    | PatCadbMrs::CURRENT.val(idx as u32).value,
            );

            let addr = PatCadbProg0::ADDR.read(prog0);
            let bank = PatCadbProg0::BANK.read(prog0) as u8;
            let cs_active = (!PatCadbProg1::CS_N.read(prog1)) & PatCadbProg1::CS_N::SET.mask();
            let ctrl = PatCadbProg1::CTRL.read(prog1);
            let cke_line = PatCadbProg1::CKE.read(prog1) as u8;
            let par = PatCadbProg1::PAR.read(prog1);

            let eff_cke = (cke_line & !cke_ovr) | (cke_on & cke_ovr);
            self.cke_level = eff_cke;

            // RCD cold parity checker is gated by RC0E=1 on the targeted DIMM(s)
            // (fstart ca.rs:208); each DIMM owns 4 CS bits (slot * 4..slot * 4 + 4).
            let parity_armed = (0..MAX_DIMMS)
                .any(|slot| cs_active & (0xf << (4 * slot)) != 0 && self.rcw[slot][0x0e] & 1 != 0);
            let ones = ctrl.count_ones() + bank.count_ones() + addr.count_ones();
            if parity_armed && (ones & 1) != par {
                parity_error = true;
            } else {
                match CadbCmd::from_ctrl(ctrl) {
                    Some(CadbCmd::Mrs) => {
                        if bank == 7 && cs_active != 0 {
                            let (word, data) = if addr & 0xf00 != 0 {
                                (((addr >> 4) & 0xf0) as usize, (addr & 0xff) as u8)
                            } else {
                                (((addr >> 4) & 0x0f) as usize, (addr & 0x0f) as u8)
                            };
                            for (slot, rcw) in self.rcw.iter_mut().enumerate() {
                                if cs_active & (0xf << (4 * slot)) != 0 {
                                    rcw[word] = data;
                                }
                            }
                        } else if bank <= 6 {
                            for (rank, mr) in self.mr.iter_mut().enumerate() {
                                if cs_active & (1 << rank) != 0 && (eff_cke & (1 << rank)) != 0 {
                                    mr[usize::from(bank)] = addr as u16;
                                }
                            }
                        }
                    }
                    Some(CadbCmd::MprWrite) => {
                        for (rank, mpr) in self.mpr_pattern.iter_mut().enumerate() {
                            if cs_active & (1 << rank) != 0 && (eff_cke & (1 << rank)) != 0 {
                                if bank == 0 {
                                    mpr[0] = addr as u8;
                                } else if bank == 0xc {
                                    mpr[1] = (addr ^ 0x2bf8) as u8;
                                }
                            }
                        }
                    }
                    Some(CadbCmd::Zqcl) if addr & (1 << 10) != 0 => {
                        for (rank, zq) in self.zq_calibrated.iter_mut().enumerate() {
                            if cs_active & (1 << rank) != 0 && (eff_cke & (1 << rank)) != 0 {
                                *zq = true;
                            }
                        }
                    }
                    _ => {}
                }
            }

            if idx == end {
                break;
            }
            idx = (idx + 1) & 0xf;
        }
        parity_error
    }

    /// Handle writes to `DATACONTROL0` (`byte + 0xe8`): write-leveling RF_WRITE pulses.
    fn handle_ddrio_write(&mut self, ch: usize, ext: bool, local: u64, trace: &mut Vec<String>) {
        // Byte slices are 0x200-aligned starting at 0x200; DATACONTROL0 is +0xe8.
        if local < 0x200 || (local & 0x1ff) < 0xe8 || (local & 0x1ff) >= 0xec {
            return;
        }
        let lane = if ext {
            let idx = (local / 0x200) as usize;
            if idx == 0 || idx > 2 {
                return;
            }
            6 + idx
        } else {
            let idx = (local / 0x200) as usize;
            if idx == 0 || idx > 7 {
                return;
            }
            idx - 1
        };
        let d0 = self.read_byte_u32(lane, 0xe8);
        // WL_TRAIN + RF_WRITE (self-clearing pulse command).
        if DataControl0::WL_TRAIN.is_set(d0) && DataControl0::RF_WRITE.is_set(d0) {
            let rank = DataControl0::RANK.read(d0) as usize;
            self.write_byte_u32(lane, 0xe8, d0 & !DataControl0::RF_WRITE::SET.mask());
            if rank < RANKS {
                let mut counts = [0u32; 2];
                for (upper, slot) in counts.iter_mut().enumerate() {
                    let strobe = lane + upper * BYTES;
                    let tx0 = self.read_nibble_u32(strobe, 0x40 + 4 * (rank as u64));
                    let dqs = TxGroup0::TX_DQS.read(tx0) as i32;
                    let ck = self.timing.wl_ck_pi[rank][strobe];
                    let phase = (dqs - ck).rem_euclid(DCLK_PI);
                    *slot = if phase < QCLK_PI { 16 } else { 0 };
                }
                let feedback = (counts[0] & 0x1ff) | ((counts[1] & 0x1ff) << 9);
                self.write_byte_u32(lane, 0xa8, feedback);
                if lane == 0 {
                    self.wl_count += 1;
                    if self.wl_count <= 5 || self.wl_count.is_multiple_of(50) {
                        let dqs0 = TxGroup0::TX_DQS
                            .read(self.read_nibble_u32(0, 0x40 + 4 * (rank as u64)));
                        trace.push(format!(
                            "CH{ch} WL#{} r={rank} dqs0={dqs0} fb0={feedback:#x}",
                            self.wl_count
                        ));
                    }
                }
            }
        }
    }
}

/// Shared state behind iMC0 CPGC (`19.1`) and channels `0..=3`
/// (`20.0..3`/`21.0..3` ctl/dp and `20.4..7`/`23.4..7` ddrio/ext).
pub struct GrantleyDram {
    pub test: UncoreFn,
    pub channels: [DramChannel; CHANNELS],
    trace_events: Vec<String>,
}

impl GrantleyDram {
    pub fn new(test_id: Identity, channel_ids: [ChannelIds; CHANNELS]) -> Self {
        let mut test = UncoreFn::new(test_id);
        // CPGC_GLOBALERR (0x204): CHANNEL_TEST_DONE_STATUS (bits 19:16) reset to 1 (idle).
        test.write_u32(0x204, 0x000f_0000);
        Self {
            test,
            channels: channel_ids.map(DramChannel::new),
            trace_events: Vec::new(),
        }
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }

    pub fn reset(&mut self) {
        self.test.reset();
        self.test.write_u32(0x204, 0x000f_0000);
        for ch in &mut self.channels {
            ch.reset();
        }
        self.trace_events.clear();
    }

    fn decode(offset: u64) -> Option<(Option<usize>, u64, u64)> {
        if offset < 0x1000 {
            return Some((None, TEST_BASE, offset));
        }
        let rel = offset - 0x1000;
        let ch = (rel / CH_STRIDE) as usize;
        if ch >= CHANNELS {
            return None;
        }
        let block = 0x1000 + ((rel % CH_STRIDE) & !0xfff);
        Some((Some(ch), block, offset & 0xfff))
    }

    /// Latches `ALERTSIGNAL.SEEN` on `ch` and `VMSE_ERROR.CURRENT` on its
    /// channel pair (`ch & !1`, matching fstart `ca.rs:181`).
    fn latch_alert(&mut self, ch: usize) {
        let alert = self.channels[ch].dp.read_u32(0x164);
        self.channels[ch]
            .dp
            .write_u32(0x164, alert | AlertSignal::SEEN::SET.value);
        let pair = ch & !1;
        let vmse = self.channels[pair].dp.read_u32(0x308);
        self.channels[pair]
            .dp
            .write_u32(0x308, vmse | VmseError::CURRENT::SET.value);
    }

    fn active_rank(&mut self, ch: usize) -> usize {
        // CPGC_SEQ_BASEADDRSTART_HI (19.1:0x468 + 4*ch) bits 26:24 = LOGICAL_RANK.
        // CPGC_SEQ_RANKLG2PHYMAP (19.1:0x2ac + 4*ch) maps logical rank to physical rank.
        let ch_off = 4 * (ch as u64);
        let base_hi = self.test.read_u32(0x468 + ch_off);
        let logical = BaseAddrStartHi::LOGICAL_RANK.read(base_hi) as usize;
        let map = self.test.read_u32(0x2ac + ch_off);
        ((map >> (logical * 3)) & 0x7) as usize
    }

    /// Evaluate DDRIO/RCD training feedback when a CPGC test runs on `ch`.
    /// Returns true if any CPGC data/ECC comparison error occurred.
    fn run_cpgc_feedback(&mut self, ch: usize) -> bool {
        let rank = self.active_rank(ch);
        let seqctl = self.test.read_u32(0x208 + 4 * (ch as u64));
        let sub_base = 0x310 + 0x50 * (ch as u64);
        let sub_start = SeqCtl::SUBSEQ_START.read(seqctl) as usize;
        let sub_end = SeqCtl::SUBSEQ_END.read(seqctl) as usize;
        let mut did_write = false;
        let mut did_read = false;
        for idx in sub_start..=sub_end.min(9) {
            let s = self.test.read_u32(sub_base + (idx as u64) * 4);
            match SubSeqCtl::TYPE.read(s) {
                0 => did_read = true,
                1 => did_write = true,
                _ => {}
            }
        }

        let chan = &mut self.channels[ch];
        let rtl = chan.round_trip(rank);
        let iol = chan.io_latency(rank);
        let d0_lane0 = chan.read_byte_u32(0, 0xe8);
        let rcven0 = RxGroup0::RCVEN.read(chan.read_nibble_u32(0, 4 * (rank as u64)));
        chan.cpgc_count += 1;

        let mut fb0 = 0u32;
        let mut err_byte = 0u32;
        let mut cmd_alert = false;
        let rx_mask = (DataControl0::RCVEN_TRAIN::SET + DataControl0::SENSE_AMP_TRAIN::SET).mask();
        let any_rx_train = (0..BYTES).any(|l| chan.read_byte_u32(l, 0xe8) & rx_mask != 0);
        if any_rx_train {
            let base_pi = QCLK_PI * (rtl - iol);
            for lane in 0..BYTES {
                let d0 = chan.read_byte_u32(lane, 0xe8);
                if d0 & rx_mask == 0 {
                    continue;
                }
                let mut counts = [0u32; 2];
                for (upper, slot) in counts.iter_mut().enumerate() {
                    let strobe = lane + upper * BYTES;
                    let rx_grp0 = chan.read_nibble_u32(strobe, 4 * (rank as u64));
                    let rcven = RxGroup0::RCVEN.read(rx_grp0) as i32;
                    let sample_pi = rcven + base_pi;
                    let t_start = chan.timing.dqs_start_pi[rank][strobe];
                    let t_end = t_start + 8 * QCLK_PI;
                    *slot = if sample_pi < t_start || sample_pi >= t_end {
                        0
                    } else {
                        let phase = (sample_pi - t_start).rem_euclid(DCLK_PI);
                        if phase < QCLK_PI { 128 } else { 0 }
                    };
                }
                let feedback = (counts[0] & 0x1ff) | ((counts[1] & 0x1ff) << 9);
                if lane == 0 {
                    fb0 = feedback;
                }
                chan.write_byte_u32(lane, 0xa8, feedback);
            }
        } else {
            let cmds = chan.cmd_pi_values();
            cmd_alert = cmds
                .iter()
                .zip(&chan.timing.cmd_center_pi)
                .any(|(&v, &c)| (v - c).abs() > chan.timing.cmd_half_eye_pi);
            let cwl_adj = chan.cwl_adj_cycles();
            if did_write {
                chan.tx_seen_write[rank] = true;
                for strobe in 0..STROBES {
                    let tx0 = chan.read_nibble_u32(strobe, 0x40 + 4 * (rank as u64));
                    let tx_dq = TxGroup0::TX_DQ.read(tx0) as i32;
                    let tx_dqs = TxGroup0::TX_DQS.read(tx0) as i32;
                    let off = tx_dq - tx_dqs;
                    // Both vendor MRC and fstart write_level.rs position TX_DQS one QCLK
                    // (64 PI) earlier than the measured WL_TRAIN rising edge.
                    let wl_target = chan.timing.wl_ck_pi[rank][strobe] - QCLK_PI;
                    let wl_phase = (tx_dqs - wl_target).rem_euclid(DCLK_PI);
                    let wl_ok = wl_phase <= chan.timing.tx_dq_half_eye_pi
                        || wl_phase >= DCLK_PI - chan.timing.tx_dq_half_eye_pi;
                    let ok = cwl_adj == chan.timing.cwl_adj_cycles
                        && wl_ok
                        && (off - chan.timing.tx_dq_offset_pi[rank][strobe]).abs()
                            <= chan.timing.tx_dq_half_eye_pi;
                    chan.tx_written[rank][strobe] = ok;
                }
            }
            let mut err_dq = 0u64;
            let mut err_ecc = 0u32;
            let base_pi = QCLK_PI * (rtl - iol);
            // CPGC_MISCODTCTL.MPR_READS (ctl + 0x540 bit 31): reads come from
            // the DRAM Multi-Purpose Register, not from prior array writes.
            let mpr_reads = MiscOdtCtl::MPR_READS.is_set(chan.ctl.read_u32(0x540));
            if did_read {
                for strobe in 0..STROBES {
                    let lane = strobe % BYTES;
                    let upper = strobe / BYTES;
                    let rx_grp0 = chan.read_nibble_u32(strobe, 4 * (rank as u64));
                    let rcven = RxGroup0::RCVEN.read(rx_grp0) as i32;
                    let sample_pi = rcven + base_pi;
                    let t_start = chan.timing.dqs_start_pi[rank][strobe];
                    let rcven_bad =
                        sample_pi < t_start - 6 * QCLK_PI || sample_pi > t_start + 8 * QCLK_PI + 32;
                    let dqs_p = RxGroup0::DQS_P.read(rx_grp0) as i32;
                    let dqs_n = RxGroup0::DQS_N.read(rx_grp0) as i32;
                    let center = chan.timing.rx_dqs_center_pi[rank][strobe];
                    let rx_bad = rcven_bad
                        || (dqs_p - center).abs() > chan.timing.rx_dqs_half_eye_pi
                        || (dqs_n - center).abs() > chan.timing.rx_dqs_half_eye_pi;
                    let tx_bad =
                        !mpr_reads && chan.tx_seen_write[rank] && !chan.tx_written[rank][strobe];
                    if rx_bad || tx_bad {
                        // CPGC_ERR_BYTE bit order: 2 * lane + upper (fstart cpgc::group).
                        err_byte |= 1 << (2 * lane + upper);
                        if lane < 8 {
                            err_dq |= 0xfu64 << (4 * (2 * lane + upper));
                        } else {
                            err_ecc |= 0xf << (4 * upper);
                        }
                    }
                }
            }
            if err_byte != 0 {
                let prev_byte = chan.ctl.read_u32(0x56c);
                chan.ctl.write_u32(0x56c, prev_byte | err_byte);
                let prev_chunk = chan.ctl.read_u32(0x568);
                chan.ctl.write_u32(0x568, prev_chunk | 0xff);
                for (i, word) in [
                    err_dq as u32,
                    (err_dq >> 32) as u32,
                    err_dq as u32,
                    (err_dq >> 32) as u32,
                ]
                .into_iter()
                .enumerate()
                {
                    let off = 0x558 + (i as u64) * 4;
                    let prev = chan.ctl.read_u32(off);
                    chan.ctl.write_u32(off, prev | word);
                }
                let prev_ecc = chan.ctl.read_u32(0x610);
                chan.ctl
                    .write_u32(0x610, prev_ecc | err_ecc | (err_ecc << 8));
            }
        }
        if cmd_alert {
            self.latch_alert(ch);
        }
        let chan = &mut self.channels[ch];
        if chan.cpgc_count <= 5 || chan.cpgc_count.is_multiple_of(5000) {
            let alert = chan.dp.read_u32(0x164);
            let rx0 = chan.read_nibble_u32(0, 4 * (rank as u64));
            let dqs_p = RxGroup0::DQS_P.read(rx0);
            let dqs_n = RxGroup0::DQS_N.read(rx0);
            let count = chan.cpgc_count;
            self.trace_events.push(format!(
                "CH{ch} CPGC#{count} d0={d0_lane0:#010x} r={rank} rcven0={rcven0} dqs0={dqs_p}/{dqs_n} fb0={fb0:#x} alert={alert:#x} err_b={err_byte:#07x}"
            ));
        }
        err_byte != 0
    }

    fn handle_test_write32(&mut self, offset: u64, value: u32) {
        match offset {
            // CPGC_GLOBALCTRL: START_TEST, STOP_TEST, CLEAR_ERRS.
            0x200 => {
                let mut err = self.test.read_u32(0x204);
                if GlobalCtrl::CLEAR_ERRS.is_set(value) {
                    err &= !0x0000_000f;
                    for ch in &mut self.channels {
                        ch.clear_cpgc_errors();
                    }
                }
                if GlobalCtrl::START_TEST.is_set(value) {
                    for ch in 0..CHANNELS {
                        let seqctl = self.test.read_u32(0x208 + 4 * (ch as u64));
                        if SeqCtl::GLOBAL_ENABLE.is_set(seqctl) && self.run_cpgc_feedback(ch) {
                            err |= 1 << ch;
                        }
                    }
                    err |= 0x000f_0000;
                }
                self.test.write_u32(0x204, err);
                let clear_mask = (GlobalCtrl::START_TEST::SET + GlobalCtrl::CLEAR_ERRS::SET).mask();
                self.test.write_u32(0x200, value & !clear_mask);
            }
            // CPGC_SEQCTL_n: LOCAL_START, LOCAL_CLEAR_ERRS.
            0x208 | 0x20c | 0x210 | 0x214 => {
                let ch = ((offset - 0x208) / 4) as usize;
                let mut err = self.test.read_u32(0x204);
                if SeqCtl::LOCAL_CLEAR_ERRS.is_set(value) {
                    err &= !(1 << ch);
                    self.channels[ch].clear_cpgc_errors();
                }
                if SeqCtl::LOCAL_START.is_set(value) {
                    match CpgcMode::from_raw(SeqCtl::INIT_MODE.read(value)) {
                        Some(CpgcMode::NormalTest) if self.run_cpgc_feedback(ch) => err |= 1 << ch,
                        Some(CpgcMode::Mrs) if self.channels[ch].run_cadb_burst() => {
                            self.latch_alert(ch);
                        }
                        _ => {}
                    }
                    err |= 1 << (16 + ch);
                }
                self.test.write_u32(0x204, err);
                // Only LOCAL_CLEAR_ERRS self-clears; LOCAL_START remains set until SW clears it.
                self.test
                    .write_u32(offset, value & !SeqCtl::LOCAL_CLEAR_ERRS::SET.mask());
            }
            _ => {}
        }
    }
}

impl Device for GrantleyDram {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let Some((ch, block, local)) = Self::decode(offset) else {
            return u64::MAX;
        };
        match (ch, block) {
            (None, TEST_BASE) => self.test.read(local, width),
            (Some(ch), DP_BASE) => self.channels[ch].dp.read(local, width),
            (Some(ch), DDRIO_BASE) => self.channels[ch].ddrio.read(local, width),
            (Some(ch), DDRIO_EXT_BASE) => self.channels[ch].ddrio_ext.read(local, width),
            (Some(ch), CTL_BASE) => self.channels[ch].ctl.read(local, width),
            _ => u64::MAX,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let Some((ch, block, local)) = Self::decode(offset) else {
            return;
        };
        match (ch, block) {
            (None, TEST_BASE) => {
                self.test.write(local, width, value);
                if (0x200..0x218).contains(&local) {
                    let aligned = local & !3;
                    let dword = self.test.read_u32(aligned);
                    self.handle_test_write32(aligned, dword);
                }
            }
            (Some(ch), DP_BASE) => {
                let chan = &mut self.channels[ch];
                // W1C bits: ALERTSIGNAL.SEEN (0x164 bit 0), VMSE_ERROR (0x308 bits 25:24).
                // Apply W1C only to bits inside the actually written byte lane(s).
                let aligned = local & !3;
                let prev = match aligned {
                    0x164 | 0x308 => chan.dp.read_u32(aligned),
                    _ => 0,
                };
                chan.dp.write(local, width, value);
                if matches!(aligned, 0x164 | 0x308) {
                    let shift = (local & 3) * 8;
                    let byte_mask = (width.mask() as u32) << shift;
                    let written_ones = ((value as u32) << shift) & byte_mask;
                    let w1c = if aligned == 0x164 { 1 } else { 3 << 24 };
                    let raw = chan.dp.read_u32(aligned);
                    let cleared = prev & !(written_ones & w1c) & w1c;
                    chan.dp.write_u32(aligned, cleared | (raw & !w1c));
                }
            }
            (Some(ch), DDRIO_BASE) => {
                self.channels[ch].ddrio.write(local, width, value);
                self.channels[ch].handle_ddrio_write(ch, false, local, &mut self.trace_events);
            }
            (Some(ch), DDRIO_EXT_BASE) => {
                self.channels[ch].ddrio_ext.write(local, width, value);
                self.channels[ch].handle_ddrio_write(ch, true, local, &mut self.trace_events);
            }
            (Some(ch), CTL_BASE) => {
                let chan = &mut self.channels[ch];
                let aligned = local & !3;
                let prev_mrs = if aligned == 0x504 {
                    chan.ctl.read_u32(0x504)
                } else {
                    0
                };
                chan.ctl.write(local, width, value);
                match aligned {
                    // PATCADBMRS: MRS_CURRENT_POINTER (bits 27:24) is read-only.
                    0x504 => {
                        let raw = chan.ctl.read_u32(0x504);
                        chan.ctl
                            .write_u32(0x504, (raw & !(0xf << 24)) | (prev_mrs & (0xf << 24)));
                    }
                    // PATCADBWRPNTR: 4-bit write pointer.
                    0x52c => {
                        let wr = chan.ctl.read_u32(0x52c) & 0xf;
                        chan.ctl.write_u32(0x52c, wr);
                    }
                    // PATCADBPROG1: commit (PROG0, PROG1) entry and advance write pointer.
                    0x534 if local + width.bytes() == 0x538 => {
                        let ptr = (chan.ctl.read_u32(0x52c) & 0xf) as usize;
                        let prog0 = chan.ctl.read_u32(0x530);
                        let prog1 = chan.ctl.read_u32(0x534);
                        chan.cadb_lines[ptr] = (prog0, prog1);
                        chan.ctl.write_u32(0x52c, ((ptr + 1) & 0xf) as u32);
                    }
                    // MISCCKECTL: update overridden rank CKE levels immediately.
                    0x544 => {
                        let cke_reg = chan.ctl.read_u32(0x544);
                        let cke_ovr = (cke_reg & 0xff) as u8;
                        let cke_on = ((cke_reg >> 15) & 0xff) as u8;
                        chan.cke_level = (chan.cke_level & !cke_ovr) | (cke_on & cke_ovr);
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        GrantleyDram::reset(self);
    }

    fn name(&self, offset: u64) -> Option<String> {
        let (ch, block, local) = Self::decode(offset)?;
        match (ch, block) {
            (None, TEST_BASE) => Some(match local {
                0x200 => "cpgc_globalctrl".into(),
                0x204 => "cpgc_globalerr".into(),
                0x208..0x218 => format!("cpgc_seqctl_{}", (local - 0x208) / 4),
                _ => return self.test.name(local),
            }),
            (Some(ch), DP_BASE) => match local {
                0x80 => Some("roundtrip0".into()),
                0x84 => Some("roundtrip1".into()),
                0x8c => Some("iolatency0".into()),
                0x90 => Some("iolatency1".into()),
                0x164 => Some("alertsignal".into()),
                0x308 => Some("vmse_error".into()),
                _ => self.channels[ch].dp.name(local),
            },
            (Some(ch), DDRIO_BASE) => self.channels[ch].ddrio.name(local),
            (Some(ch), DDRIO_EXT_BASE) => self.channels[ch].ddrio_ext.name(local),
            (Some(ch), CTL_BASE) => match local {
                0x500 => Some("patcadbctl".into()),
                0x504 => Some("patcadbmrs".into()),
                0x52c => Some("patcadbwrpntr".into()),
                0x530 => Some("patcadbprog0".into()),
                0x534 => Some("patcadbprog1".into()),
                0x540 => Some("cpgc_miscodtctl".into()),
                0x544 => Some("cpgc_miscckectl".into()),
                0x558..0x568 => Some(format!("cpgc_err_data{}", (local - 0x558) / 4)),
                0x568 => Some("cpgc_err_chunk".into()),
                0x56c => Some("cpgc_err_byte".into()),
                0x610 => Some("cpgc_err_ecc_s".into()),
                _ => self.channels[ch].ctl.name(local),
            },
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(device: u16) -> Identity {
        Identity::intel(device, 0x02, 0x08_80_00, 0x80)
    }

    fn test_dram() -> GrantleyDram {
        GrantleyDram::new(
            id(0x2f71),
            [
                ChannelIds {
                    ctl: id(0x2fb0),
                    dp: id(0x2fb2),
                    ddrio: id(0x2fbc),
                    ddrio_ext: id(0x2fbd),
                },
                ChannelIds {
                    ctl: id(0x2fb1),
                    dp: id(0x2fb3),
                    ddrio: id(0x2fbe),
                    ddrio_ext: id(0x2fbf),
                },
                ChannelIds {
                    ctl: id(0x2fb4),
                    dp: id(0x2fb6),
                    ddrio: id(0x2fbc),
                    ddrio_ext: id(0x2fbd),
                },
                ChannelIds {
                    ctl: id(0x2fb5),
                    dp: id(0x2fb7),
                    ddrio: id(0x2fbe),
                    ddrio_ext: id(0x2fbf),
                },
            ],
        )
    }

    fn prog1(cs_mask: u32, ctrl: u32, cke: u32, addr: u32, bank: u32, flip_parity: bool) -> u32 {
        let ones = ctrl.count_ones() + bank.count_ones() + addr.count_ones();
        let par = (ones & 1) ^ u32::from(flip_parity);
        ((!cs_mask) & 0x3ff) | (ctrl << 12) | (cke << 24) | (par << 31)
    }

    fn launch_mrs(dram: &mut GrantleyDram, ch: usize, start: u32, end: u32, prev_cur: u32) {
        let ctl = ch_base(ch, CTL_BASE);
        let seq = TEST_BASE + 0x208 + 4 * (ch as u64);
        // Attempt to clobber read-only MRS_CURRENT_POINTER (bits 27:24) with 0xf.
        dram.write(
            ctl + 0x504,
            Width::B4,
            u64::from(3 | (start << 8) | (end << 16) | (0xf << 24)),
        );
        assert_eq!(
            (dram.read(ctl + 0x504, Width::B4) >> 24) & 0xf,
            u64::from(prev_cur)
        );
        // fstart cadence: arm mode=Mrs (0x200), launch with START+CLEAR (0x205),
        // expect CLEAR self-cleared and START held (0x201), GLOBALERR done set.
        dram.write(seq, Width::B4, 0x200);
        assert_eq!(dram.read(seq, Width::B4), 0x200);
        dram.write(seq, Width::B4, 0x205);
        assert_eq!(dram.read(seq, Width::B4), 0x201);
        assert_ne!(
            dram.read(TEST_BASE + 0x204, Width::B4) & (1 << (16 + ch)),
            0
        );
        dram.write(seq, Width::B4, 0x204);
        assert_eq!(dram.read(seq, Width::B4), 0x200);
    }

    #[test]
    fn cadb_mrs_cke_and_parity_alert_are_per_channel() {
        let mut dram = test_dram();
        for ch in [0usize, 3usize] {
            let ctl = ch_base(ch, CTL_BASE);
            let dp = ch_base(ch, DP_BASE);

            // Hold rank 0 CKE low via MISCCKECTL override while line drives CKE high.
            dram.write(ctl + 0x544, Width::B4, 0x01);
            dram.write(ctl + 0x52c, Width::B4, 0);
            let mr0_addr = 0x0b20 + ch as u32;
            dram.write(ctl + 0x530, Width::B4, u64::from(mr0_addr));
            dram.write(
                ctl + 0x534,
                Width::B4,
                u64::from(prog1(1, 0b1000, 0x01, mr0_addr, 0, false)),
            );
            assert_eq!(dram.read(ctl + 0x52c, Width::B4), 1);
            launch_mrs(&mut dram, ch, 0, 0, 0);
            assert_eq!(dram.channels[ch].mr(0, 0), 0);
            assert_eq!(dram.channels[ch].cke_level(), 0);

            // Raise rank 0 CKE override, send MR0, RCW RC0F=0x5, ZQCL, and MPR pattern write.
            dram.write(ctl + 0x544, Width::B4, 0x01 | (0x01 << 15));
            dram.write(ctl + 0x52c, Width::B4, 0);
            let rcw_addr = 0x00f5;
            let mpr_addr = 0x0055;
            let zqcl_addr = 1 << 10;
            let entries = [
                (mr0_addr, prog1(1, 0b1000, 0, mr0_addr, 0, false)),
                (
                    rcw_addr | (7 << 24),
                    prog1(0b11, 0b1000, 0, rcw_addr, 7, false),
                ),
                (zqcl_addr, prog1(1, 0b1110, 0, zqcl_addr, 0, false)),
                (mpr_addr, prog1(1, 0b1100, 0, mpr_addr, 0, false)),
            ];
            for (p0, p1) in entries {
                dram.write(ctl + 0x530, Width::B4, u64::from(p0));
                dram.write(ctl + 0x534, Width::B4, u64::from(p1));
            }
            assert_eq!(dram.read(ctl + 0x52c, Width::B4), 4);
            launch_mrs(&mut dram, ch, 0, 3, 0);
            assert_eq!(dram.channels[ch].mr(0, 0), mr0_addr as u16);
            assert_eq!(dram.channels[ch].rcw(0, 0x0f), 0x5);
            assert_eq!(dram.channels[ch].rcw(1, 0x0f), 0);
            assert!(dram.channels[ch].zq_calibrated(0));
            assert_eq!(dram.channels[ch].mpr_pattern(0, 0), 0x55);
            assert_eq!(dram.read(dp + 0x164, Width::B4) & 1, 0);

            // RCW with no chip select asserted is ignored.
            dram.write(ctl + 0x52c, Width::B4, 0);
            dram.write(ctl + 0x530, Width::B4, u64::from(0x00f9u32 | (7 << 24)));
            dram.write(
                ctl + 0x534,
                Width::B4,
                u64::from(prog1(0, 0b1000, 0, 0x00f9, 7, false)),
            );
            launch_mrs(&mut dram, ch, 0, 0, 3);
            assert_eq!(dram.channels[ch].rcw(0, 0x0f), 0x5);

            // Bad C/A parity is ignored until RC0E=1 enables the RCD checker.
            dram.write(ctl + 0x52c, Width::B4, 0);
            let prea = 1 << 10;
            dram.write(ctl + 0x530, Width::B4, u64::from(prea));
            dram.write(
                ctl + 0x534,
                Width::B4,
                u64::from(prog1(1, 0b1010, 0, prea, 0, true)),
            );
            launch_mrs(&mut dram, ch, 0, 0, 0);
            assert_eq!(dram.read(dp + 0x164, Width::B4) & 1, 0);

            // Enable RC0E=1 on slot 0, then verify bad parity latches ALERTSIGNAL on `ch`
            // and VMSE_ERROR on its channel pair (`ch & !1`).
            dram.write(ctl + 0x52c, Width::B4, 0);
            dram.write(ctl + 0x530, Width::B4, u64::from(0x00e1u32 | (7 << 24)));
            dram.write(
                ctl + 0x534,
                Width::B4,
                u64::from(prog1(1, 0b1000, 0, 0x00e1, 7, false)),
            );
            dram.write(ctl + 0x530, Width::B4, u64::from(prea));
            dram.write(
                ctl + 0x534,
                Width::B4,
                u64::from(prog1(1, 0b1010, 0, prea, 0, true)),
            );
            launch_mrs(&mut dram, ch, 0, 1, 0);
            let pair_dp = ch_base(ch & !1, DP_BASE);
            assert_eq!(dram.read(dp + 0x164, Width::B4) & 1, 1);
            assert_ne!(dram.read(pair_dp + 0x308, Width::B4) & (1 << 24), 0);
            if ch & 1 != 0 {
                assert_eq!(dram.read(dp + 0x308, Width::B4) & (1 << 24), 0);
            }
        }
        assert_eq!(dram.channels[1].mr(0, 0), 0);
        assert_eq!(dram.read(ch_base(1, DP_BASE) + 0x164, Width::B4) & 1, 0);
    }
}
