//! Haswell-EP / Grantley DDR4 memory controller test engine (`19.1`),
//! channel data path (`20.2`), and DDRIO PHY (`20.4`/`20.5`) with physics-based
//! training feedback modeled after [`crate::snb_dram`].
//!
//! Register layouts follow Xeon E5 v3 datasheet vol. 2 §3 and `fstart`'s
//! `haswell_ep::raminit::{phy, receive, command}`.

use femu_bus::{Device, Width};
use femu_pci::Identity;

use crate::grantley::UncoreFn;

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
                // Realistic RDIMM fly-by skew across byte lanes, landing inside
                // the BIOS/fstart seed window (SEED_RTL=69, SEED_IO=4).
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

/// Shared state behind iMC0 CPGC (`19.1`), Ch0 Ctl (`20.0`), Ch0 DP (`20.2`), and Ch0 DDRIO (`20.4`/`20.5`).
pub struct GrantleyDram {
    pub test: UncoreFn,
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
    /// RCD control words written via MR7 (4-bit RC00..RC0F, 8-bit RC1x..RCFx).
    rcw: [u8; 256],
    /// Per-rank ZQCL calibration observed.
    zq_calibrated: [bool; RANKS],
    /// Per-rank last MPR pattern write (Side A loc 0, Side B loc 3).
    mpr_pattern: [[u8; 2]; RANKS],
    cadb_burst_count: u32,
    trace_events: Vec<String>,
    cpgc_count: u32,
    wl_count: u32,
}

impl GrantleyDram {
    pub fn new(
        test_id: Identity,
        ctl_id: Identity,
        dp_id: Identity,
        ddrio_id: Identity,
        ddrio_ext_id: Identity,
    ) -> Self {
        let mut test = UncoreFn::new(test_id);
        // CPGC_GLOBALERR (0x204): CHANNEL_TEST_DONE_STATUS (bits 19:16) reset to 1 (idle).
        test.write_u32(0x204, 0x000f_0000);
        Self {
            test,
            ctl: UncoreFn::new(ctl_id),
            dp: UncoreFn::new(dp_id),
            ddrio: UncoreFn::new(ddrio_id),
            ddrio_ext: UncoreFn::new(ddrio_ext_id),
            timing: ChannelTiming::default(),
            tx_written: [[false; STROBES]; RANKS],
            tx_seen_write: [false; RANKS],
            cadb_lines: [(0, 0); 16],
            cke_level: 0,
            mr: [[0; 7]; RANKS],
            rcw: [0; 256],
            zq_calibrated: [false; RANKS],
            mpr_pattern: [[0; 2]; RANKS],
            cadb_burst_count: 0,
            trace_events: Vec::new(),
            cpgc_count: 0,
            wl_count: 0,
        }
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }

    pub fn mr(&self, rank: usize, reg: usize) -> u16 {
        self.mr[rank][reg]
    }

    pub fn rcw(&self, word: usize) -> u8 {
        self.rcw[word]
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

    pub fn cadb_burst_count(&self) -> u32 {
        self.cadb_burst_count
    }

    pub fn reset(&mut self) {
        self.test.reset();
        self.test.write_u32(0x204, 0x000f_0000);
        self.ctl.reset();
        self.dp.reset();
        self.ddrio.reset();
        self.ddrio_ext.reset();
        self.tx_written = [[false; STROBES]; RANKS];
        self.tx_seen_write = [false; RANKS];
        self.cadb_lines = [(0, 0); 16];
        self.cke_level = 0;
        self.mr = [[0; 7]; RANKS];
        self.rcw = [0; 256];
        self.zq_calibrated = [false; RANKS];
        self.mpr_pattern = [[0; 2]; RANKS];
        self.cadb_burst_count = 0;
        self.trace_events.clear();
        self.cpgc_count = 0;
        self.wl_count = 0;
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

    fn active_rank(&mut self) -> usize {
        // CPGC_SEQ_BASEADDRSTART_HI (19.1:0x468) bits 26:24 = LOGICAL_RANK for ch0.
        // CPGC_SEQ_RANKLG2PHYMAP (19.1:0x2ac) maps logical rank (4 bits? 3 bits each) to physical rank.
        let base_hi = self.test.read_u32(0x468);
        let logical = ((base_hi >> 24) & 0x7) as usize;
        let map = self.test.read_u32(0x2ac);
        let physical = ((map >> (logical * 3)) & 0x7) as usize;
        physical.min(RANKS - 1)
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

    fn latch_alert(&mut self) {
        let alert = self.dp.read_u32(0x164);
        self.dp.write_u32(0x164, alert | 1);
        let vmse = self.dp.read_u32(0x308);
        self.dp.write_u32(0x308, vmse | (1 << 24));
    }

    /// Execute the programmed CADB pattern buffer (`PATCADBMRS.START..=END`)
    /// when `CPGC_SEQCTL_0` launches in `Mrs` mode (`INITIALIZATION_MODE == 2`).
    fn run_cadb_burst(&mut self) {
        let mrs = self.ctl.read_u32(0x504);
        let start = ((mrs >> 8) & 0xf) as usize;
        let end = ((mrs >> 16) & 0xf) as usize;
        let misc_cke = self.ctl.read_u32(0x544);
        let cke_ovr = (misc_cke & 0xff) as u8;
        let cke_on = ((misc_cke >> 15) & 0xff) as u8;

        let mut idx = start;
        let mut parity_error = false;
        for _ in 0..16 {
            let (prog0, prog1) = self.cadb_lines[idx];
            let mrs_cur = self.ctl.read_u32(0x504);
            self.ctl
                .write_u32(0x504, (mrs_cur & !(0xf << 24)) | ((idx as u32) << 24));

            let addr = prog0 & 0x1_ffff;
            let bank = ((prog0 >> 24) & 0xf) as u8;
            let cs_active = (!prog1) & 0x3ff;
            let ctrl = ((prog1 >> 12) & 0xf) as u8;
            let cke_line = ((prog1 >> 24) & 0x3f) as u8;
            let par = (prog1 >> 31) & 1;

            let eff_cke = (cke_line & !cke_ovr) | (cke_on & cke_ovr);
            self.cke_level = eff_cke;

            // Even C/A parity over ACT_n:RAS_n:CAS_n:WE_n, BG1:BG0:BA1:BA0, and A16:0.
            let ones = ctrl.count_ones() + bank.count_ones() + addr.count_ones();
            if cs_active != 0 && (ones & 1) != par {
                parity_error = true;
            } else {
                match ctrl {
                    // MRS / RCD control word (MR7).
                    0b1000 => {
                        if bank == 7 {
                            let (word, data) = if addr & 0xf00 != 0 {
                                (((addr >> 4) & 0xf0) as usize, (addr & 0xff) as u8)
                            } else {
                                (((addr >> 4) & 0x0f) as usize, (addr & 0x0f) as u8)
                            };
                            self.rcw[word] = data;
                        } else if bank <= 6 {
                            for (rank, mr) in self.mr.iter_mut().enumerate() {
                                if cs_active & (1 << rank) != 0 && (eff_cke & (1 << rank)) != 0 {
                                    mr[usize::from(bank)] = addr as u16;
                                }
                            }
                        }
                    }
                    // MPR pattern write (Side A loc 0, Side B inverted loc 3).
                    0b1100 => {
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
                    // ZQCL (A10 high).
                    0b1110 if addr & (1 << 10) != 0 => {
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
        if parity_error {
            self.latch_alert();
        }
        self.cadb_burst_count += 1;
    }

    fn clear_cpgc_errors(&mut self) {
        for off in [
            0x558u64, 0x55c, 0x560, 0x564, 0x568, 0x56c, 0x570, 0x574, 0x610,
        ] {
            self.ctl.write_u32(off, 0);
        }
    }

    fn cwl_adj_cycles(&mut self) -> i32 {
        let raw = ((self.ctl.read_u32(0x20c) >> 8) & 0x7) as i32;
        if raw == 4 { -1 } else { raw }
    }

    /// Handle writes to `DATACONTROL0` (`byte + 0xe8`): write-leveling RF_WRITE pulses.
    fn handle_ddrio_write(&mut self, ext: bool, local: u64) {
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
        // WL_TRAIN (bit 1) + RF_WRITE (bit 21, self-clearing pulse command).
        if d0 & ((1 << 1) | (1 << 21)) == ((1 << 1) | (1 << 21)) {
            let rank = ((d0 >> 22) & 0x7) as usize;
            self.write_byte_u32(lane, 0xe8, d0 & !(1 << 21));
            if rank < RANKS {
                let mut counts = [0u32; 2];
                for (upper, slot) in counts.iter_mut().enumerate() {
                    let strobe = lane + upper * BYTES;
                    let tx0 = self.read_nibble_u32(strobe, 0x40 + 4 * (rank as u64));
                    let dqs = ((tx0 >> 9) & 0x1ff) as i32;
                    let ck = self.timing.wl_ck_pi[rank][strobe];
                    let phase = (dqs - ck).rem_euclid(DCLK_PI);
                    *slot = if phase < QCLK_PI { 16 } else { 0 };
                }
                let feedback = (counts[0] & 0x1ff) | ((counts[1] & 0x1ff) << 9);
                self.write_byte_u32(lane, 0xa8, feedback);
                if lane == 0 {
                    self.wl_count += 1;
                    if self.wl_count <= 5 || self.wl_count.is_multiple_of(50) {
                        let dqs0 = (self.read_nibble_u32(0, 0x40 + 4 * (rank as u64)) >> 9) & 0x1ff;
                        self.trace_events.push(format!(
                            "WL#{} r={rank} dqs0={dqs0} fb0={feedback:#x}",
                            self.wl_count
                        ));
                    }
                }
            }
        }
    }

    /// Evaluate DDRIO/RCD training feedback when a CPGC test runs on channel 0.
    /// Returns true if any CPGC data/ECC comparison error occurred.
    fn run_cpgc_feedback(&mut self) -> bool {
        let rank = self.active_rank();
        let rtl = self.round_trip(rank);
        let iol = self.io_latency(rank);
        let d0_lane0 = self.read_byte_u32(0, 0xe8);
        let rcven0 = self.read_nibble_u32(0, 4 * (rank as u64)) & 0x1ff;
        self.cpgc_count += 1;
        // RX_TRAIN (bit 0) or READ_LEVEL (bit 2): Receive Enable DQS sampling (per lane).
        let mut fb0 = 0u32;
        let mut err_byte = 0u32;
        let any_rx_train =
            (0..BYTES).any(|l| self.read_byte_u32(l, 0xe8) & ((1 << 0) | (1 << 2)) != 0);
        if any_rx_train {
            let base_pi = QCLK_PI * (rtl - iol);

            for lane in 0..BYTES {
                let d0 = self.read_byte_u32(lane, 0xe8);
                if d0 & ((1 << 0) | (1 << 2)) == 0 {
                    continue;
                }
                let mut counts = [0u32; 2];
                for (upper, slot) in counts.iter_mut().enumerate() {
                    let strobe = lane + upper * BYTES;
                    let rx_grp0 = self.read_nibble_u32(strobe, 4 * (rank as u64));
                    let rcven = (rx_grp0 & 0x1ff) as i32;
                    let sample_pi = rcven + base_pi;
                    let t_start = self.timing.dqs_start_pi[rank][strobe];
                    let t_end = t_start + 8 * QCLK_PI;
                    // Before the burst arrives or after BL8 finishes, DQS sits idle (low).
                    // During the burst, DQS toggles with period DCLK_PI (128 ticks).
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
                self.write_byte_u32(lane, 0xa8, feedback);
            }
        } else {
            // Command-to-clock timing window: if any CMD PI group is outside its
            // passing eye relative to the RCD clock, latch ALERT_n (ALERTSIGNAL + VMSE_ERROR).
            let cmds = self.cmd_pi_values();
            let cmd_fail = cmds
                .iter()
                .zip(&self.timing.cmd_center_pi)
                .any(|(&v, &c)| (v - c).abs() > self.timing.cmd_half_eye_pi);
            if cmd_fail {
                self.latch_alert();
            }
            // Read/Write DQ/DQS timing windows (CPGC_SUBSEQ0_CTL 0x310 bits 23:20:
            // 0 = Read, 1 = Write).
            let seqctl = self.test.read_u32(0x208);
            let sub_start = ((seqctl >> 15) & 0xf) as usize;
            let sub_end = ((seqctl >> 19) & 0xf) as usize;
            let mut did_write = false;
            let mut did_read = false;
            for idx in sub_start..=sub_end.min(9) {
                let s = self.test.read_u32(0x310 + (idx as u64) * 4);
                match (s >> 20) & 0xf {
                    0 => did_read = true,
                    1 => did_write = true,
                    _ => {}
                }
            }
            let cwl_adj = self.cwl_adj_cycles();
            if did_write {
                self.tx_seen_write[rank] = true;
                for strobe in 0..STROBES {
                    let tx0 = self.read_nibble_u32(strobe, 0x40 + 4 * (rank as u64));
                    let tx_dq = (tx0 & 0x1ff) as i32;
                    let tx_dqs = ((tx0 >> 9) & 0x1ff) as i32;
                    let off = tx_dq - tx_dqs;
                    // Check both DQ-to-DQS alignment and write-leveled DQS-to-CK phase.
                    // Both vendor MRC and fstart write_level.rs position TX_DQS one QCLK
                    // (64 PI) earlier than the measured WL_TRAIN rising edge.
                    let wl_target = self.timing.wl_ck_pi[rank][strobe] - QCLK_PI;
                    let wl_phase = (tx_dqs - wl_target).rem_euclid(DCLK_PI);
                    let wl_ok = wl_phase <= self.timing.tx_dq_half_eye_pi
                        || wl_phase >= DCLK_PI - self.timing.tx_dq_half_eye_pi;
                    let ok = cwl_adj == self.timing.cwl_adj_cycles
                        && wl_ok
                        && (off - self.timing.tx_dq_offset_pi[rank][strobe]).abs()
                            <= self.timing.tx_dq_half_eye_pi;
                    self.tx_written[rank][strobe] = ok;
                }
            }
            let mut err_dq = 0u64;
            let mut err_ecc = 0u32;
            let base_pi = QCLK_PI * (rtl - iol);
            // CPGC_MISCODTCTL.MPR_READS (ctl + 0x540 bit 31): reads come from
            // the DRAM Multi-Purpose Register, not from prior array writes.
            let mpr_reads = self.ctl.read_u32(0x540) & (1 << 31) != 0;
            if did_read {
                for strobe in 0..STROBES {
                    let lane = strobe % BYTES;
                    let upper = strobe / BYTES;
                    let rx_grp0 = self.read_nibble_u32(strobe, 4 * (rank as u64));
                    let rcven = (rx_grp0 & 0x1ff) as i32;
                    let sample_pi = rcven + base_pi;
                    let t_start = self.timing.dqs_start_pi[rank][strobe];
                    // Vendor MRC subtracts up to 6 QCLKs from ROUNDTRIP when transitioning
                    // from ReceiveEnable (READ_LEVEL=1) to RdDqDqs (MPR reads).
                    let rcven_bad =
                        sample_pi < t_start - 6 * QCLK_PI || sample_pi > t_start + 8 * QCLK_PI + 32;
                    let dqs_p = ((rx_grp0 >> 10) & 0x7f) as i32;
                    let dqs_n = ((rx_grp0 >> 17) & 0x7f) as i32;
                    let center = self.timing.rx_dqs_center_pi[rank][strobe];
                    let rx_bad = rcven_bad
                        || (dqs_p - center).abs() > self.timing.rx_dqs_half_eye_pi
                        || (dqs_n - center).abs() > self.timing.rx_dqs_half_eye_pi;
                    let tx_bad =
                        !mpr_reads && self.tx_seen_write[rank] && !self.tx_written[rank][strobe];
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
                let prev_byte = self.ctl.read_u32(0x56c);
                self.ctl.write_u32(0x56c, prev_byte | err_byte);
                let prev_chunk = self.ctl.read_u32(0x568);
                self.ctl.write_u32(0x568, prev_chunk | 0xff);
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
                    let prev = self.ctl.read_u32(off);
                    self.ctl.write_u32(off, prev | word);
                }
                let prev_ecc = self.ctl.read_u32(0x610);
                self.ctl
                    .write_u32(0x610, prev_ecc | err_ecc | (err_ecc << 8));
            }
        }
        if self.cpgc_count <= 5 || self.cpgc_count.is_multiple_of(5000) {
            let alert = self.dp.read_u32(0x164);
            let rx0 = self.read_nibble_u32(0, 4 * (rank as u64));
            let dqs_p = (rx0 >> 10) & 0x7f;
            let dqs_n = (rx0 >> 17) & 0x7f;
            self.trace_events.push(format!(
                "CPGC#{} d0={d0_lane0:#010x} r={rank} rcven0={rcven0} dqs0={dqs_p}/{dqs_n} fb0={fb0:#x} alert={alert:#x} err_b={err_byte:#07x}",
                self.cpgc_count
            ));
        }
        err_byte != 0
    }

    fn handle_test_write32(&mut self, offset: u64, value: u32) {
        match offset {
            // CPGC_GLOBALCTRL: bit 0 START_TEST, bit 1 STOP_TEST, bit 2 CLEAR_ERRS.
            0x200 => {
                let mut err = self.test.read_u32(0x204);
                if value & (1 << 2) != 0 {
                    err &= !0x0000_000f;
                    self.clear_cpgc_errors();
                }
                if value & (1 << 0) != 0 {
                    if self.run_cpgc_feedback() {
                        err |= 1;
                    }
                    err |= 0x000f_0000;
                }
                self.test.write_u32(0x204, err);
                self.test.write_u32(0x200, value & !0x5);
            }
            // CPGC_SEQCTL_n: bit 0 LOCAL_START_TEST, bit 2 LOCAL_CLEAR_ERRS.
            0x208 | 0x20c | 0x210 | 0x214 => {
                let ch = ((offset - 0x208) / 4) as u32;
                let mut err = self.test.read_u32(0x204);
                if value & (1 << 2) != 0 {
                    err &= !(1 << ch);
                    if ch == 0 {
                        self.clear_cpgc_errors();
                    }
                }
                if value & (1 << 0) != 0 {
                    let mode = (value >> 8) & 0x3;
                    if ch == 0 {
                        match mode {
                            1 if self.run_cpgc_feedback() => err |= 1,
                            2 => self.run_cadb_burst(),
                            _ => {}
                        }
                    }
                    err |= 1 << (16 + ch);
                }
                self.test.write_u32(0x204, err);
                // Only LOCAL_CLEAR_ERRS (bit 2) self-clears; LOCAL_START_TEST (bit 0)
                // remains set until software clears it after completion.
                self.test.write_u32(offset, value & !0x4);
            }
            _ => {}
        }
    }
}

/// Window bases inside [`GrantleyDram`]'s [`Device`] implementation.
pub const TEST_BASE: u64 = 0x0000;
pub const DP_BASE: u64 = 0x1000;
pub const DDRIO_BASE: u64 = 0x2000;
pub const DDRIO_EXT_BASE: u64 = 0x3000;
pub const CTL_BASE: u64 = 0x4000;

impl Device for GrantleyDram {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let local = offset & 0xfff;
        match offset & !0xfff {
            TEST_BASE => self.test.read(local, width),
            DP_BASE => self.dp.read(local, width),
            DDRIO_BASE => self.ddrio.read(local, width),
            DDRIO_EXT_BASE => self.ddrio_ext.read(local, width),
            CTL_BASE => self.ctl.read(local, width),
            _ => u64::MAX,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let local = offset & 0xfff;
        match offset & !0xfff {
            TEST_BASE => {
                self.test.write(local, width, value);
                if (0x200..0x218).contains(&local) {
                    let aligned = local & !3;
                    let dword = self.test.read_u32(aligned);
                    self.handle_test_write32(aligned, dword);
                }
            }
            DP_BASE => {
                // W1C bits: ALERTSIGNAL.SEEN (0x164 bit 0), VMSE_ERROR (0x308 bits 25:24).
                // Apply W1C only to bits inside the actually written byte lane(s).
                let aligned = local & !3;
                let prev = match aligned {
                    0x164 | 0x308 => self.dp.read_u32(aligned),
                    _ => 0,
                };
                self.dp.write(local, width, value);
                if matches!(aligned, 0x164 | 0x308) {
                    let shift = (local & 3) * 8;
                    let byte_mask = (width.mask() as u32) << shift;
                    let written_ones = ((value as u32) << shift) & byte_mask;
                    let w1c = if aligned == 0x164 { 1 } else { 3 << 24 };
                    let raw = self.dp.read_u32(aligned);
                    let cleared = prev & !(written_ones & w1c) & w1c;
                    self.dp.write_u32(aligned, cleared | (raw & !w1c));
                }
            }
            DDRIO_BASE => {
                self.ddrio.write(local, width, value);
                self.handle_ddrio_write(false, local);
            }
            DDRIO_EXT_BASE => {
                self.ddrio_ext.write(local, width, value);
                self.handle_ddrio_write(true, local);
            }
            CTL_BASE => {
                let aligned = local & !3;
                let prev_mrs = if aligned == 0x504 {
                    self.ctl.read_u32(0x504)
                } else {
                    0
                };
                self.ctl.write(local, width, value);
                match aligned {
                    // PATCADBMRS: MRS_CURRENT_POINTER (bits 27:24) is read-only.
                    0x504 => {
                        let raw = self.ctl.read_u32(0x504);
                        self.ctl
                            .write_u32(0x504, (raw & !(0xf << 24)) | (prev_mrs & (0xf << 24)));
                    }
                    // PATCADBWRPNTR: 4-bit write pointer.
                    0x52c => {
                        let wr = self.ctl.read_u32(0x52c) & 0xf;
                        self.ctl.write_u32(0x52c, wr);
                    }
                    // PATCADBPROG1: commit (PROG0, PROG1) entry and advance write pointer.
                    0x534 if local + width.bytes() == 0x538 => {
                        let ptr = (self.ctl.read_u32(0x52c) & 0xf) as usize;
                        let prog0 = self.ctl.read_u32(0x530);
                        let prog1 = self.ctl.read_u32(0x534);
                        self.cadb_lines[ptr] = (prog0, prog1);
                        self.ctl.write_u32(0x52c, ((ptr + 1) & 0xf) as u32);
                    }
                    // MISCCKECTL: update overridden rank CKE levels immediately.
                    0x544 => {
                        let cke_reg = self.ctl.read_u32(0x544);
                        let cke_ovr = (cke_reg & 0xff) as u8;
                        let cke_on = ((cke_reg >> 15) & 0xff) as u8;
                        self.cke_level = (self.cke_level & !cke_ovr) | (cke_on & cke_ovr);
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
        let local = offset & 0xfff;
        match offset & !0xfff {
            TEST_BASE => Some(match local {
                0x200 => "cpgc_globalctrl".into(),
                0x204 => "cpgc_globalerr".into(),
                0x208..0x218 => format!("cpgc_seqctl_{}", (local - 0x208) / 4),
                _ => return self.test.name(local),
            }),
            DP_BASE => match local {
                0x80 => Some("roundtrip0".into()),
                0x84 => Some("roundtrip1".into()),
                0x8c => Some("iolatency0".into()),
                0x90 => Some("iolatency1".into()),
                0x164 => Some("alertsignal".into()),
                0x308 => Some("vmse_error".into()),
                _ => self.dp.name(local),
            },
            DDRIO_BASE => self.ddrio.name(local),
            DDRIO_EXT_BASE => self.ddrio_ext.name(local),
            CTL_BASE => match local {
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
                _ => self.ctl.name(local),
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

    fn prog1(cs_mask: u32, ctrl: u32, cke: u32, addr: u32, bank: u32, flip_parity: bool) -> u32 {
        let ones = ctrl.count_ones() + bank.count_ones() + addr.count_ones();
        let par = (ones & 1) ^ u32::from(flip_parity);
        ((!cs_mask) & 0x3ff) | (ctrl << 12) | (cke << 24) | (par << 31)
    }

    fn launch_mrs(dram: &mut GrantleyDram, start: u32, end: u32, prev_cur: u32) {
        // Attempt to clobber read-only MRS_CURRENT_POINTER (bits 27:24) with 0xf.
        dram.write(
            CTL_BASE + 0x504,
            Width::B4,
            u64::from(3 | (start << 8) | (end << 16) | (0xf << 24)),
        );
        assert_eq!(
            (dram.read(CTL_BASE + 0x504, Width::B4) >> 24) & 0xf,
            u64::from(prev_cur)
        );
        // fstart cadence: arm mode=Mrs (0x200), launch with START+CLEAR (0x205),
        // expect CLEAR self-cleared and START held (0x201), GLOBALERR done set.
        dram.write(TEST_BASE + 0x208, Width::B4, 0x200);
        assert_eq!(dram.read(TEST_BASE + 0x208, Width::B4), 0x200);
        dram.write(TEST_BASE + 0x208, Width::B4, 0x205);
        assert_eq!(dram.read(TEST_BASE + 0x208, Width::B4), 0x201);
        assert_ne!(dram.read(TEST_BASE + 0x204, Width::B4) & (1 << 16), 0);
        dram.write(TEST_BASE + 0x208, Width::B4, 0x204);
        assert_eq!(dram.read(TEST_BASE + 0x208, Width::B4), 0x200);
    }

    #[test]
    fn cadb_mrs_cke_and_parity_alert() {
        let mut dram =
            GrantleyDram::new(id(0x2f71), id(0x2fb0), id(0x2fb2), id(0x2fbc), id(0x2fbd));

        // Hold rank 0 CKE low via MISCCKECTL override while line drives CKE high.
        dram.write(CTL_BASE + 0x544, Width::B4, 0x01);
        dram.write(CTL_BASE + 0x52c, Width::B4, 0);
        let mr0_addr = 0x0b20;
        dram.write(CTL_BASE + 0x530, Width::B4, u64::from(mr0_addr));
        dram.write(
            CTL_BASE + 0x534,
            Width::B4,
            u64::from(prog1(1, 0b1000, 0x01, mr0_addr, 0, false)),
        );
        assert_eq!(dram.read(CTL_BASE + 0x52c, Width::B4), 1);
        launch_mrs(&mut dram, 0, 0, 0);
        assert_eq!(dram.mr(0, 0), 0);
        assert_eq!(dram.cke_level(), 0);

        // Raise rank 0 CKE override, send MR0, RCW RC0F=0x5, ZQCL, and MPR pattern write.
        dram.write(CTL_BASE + 0x544, Width::B4, 0x01 | (0x01 << 15));
        dram.write(CTL_BASE + 0x52c, Width::B4, 0);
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
            dram.write(CTL_BASE + 0x530, Width::B4, u64::from(p0));
            dram.write(CTL_BASE + 0x534, Width::B4, u64::from(p1));
        }
        assert_eq!(dram.read(CTL_BASE + 0x52c, Width::B4), 4);
        launch_mrs(&mut dram, 0, 3, 0);
        assert_eq!(dram.mr(0, 0), mr0_addr as u16);
        assert_eq!(dram.rcw(0x0f), 0x5);
        assert!(dram.zq_calibrated(0));
        assert_eq!(dram.mpr_pattern(0, 0), 0x55);
        assert_eq!(dram.read(DP_BASE + 0x164, Width::B4) & 1, 0);
        assert_eq!(dram.cadb_burst_count(), 2);

        // Inverted C/A parity on PREA latches ALERTSIGNAL and VMSE_ERROR.
        dram.write(CTL_BASE + 0x52c, Width::B4, 0);
        let prea = 1 << 10;
        dram.write(CTL_BASE + 0x530, Width::B4, u64::from(prea));
        dram.write(
            CTL_BASE + 0x534,
            Width::B4,
            u64::from(prog1(1, 0b1010, 0, prea, 0, true)),
        );
        launch_mrs(&mut dram, 0, 0, 3);
        assert_eq!(dram.read(DP_BASE + 0x164, Width::B4) & 1, 1);
        assert_ne!(dram.read(DP_BASE + 0x308, Width::B4) & (1 << 24), 0);
    }
}
