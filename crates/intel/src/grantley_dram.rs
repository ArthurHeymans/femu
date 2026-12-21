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
            trace_events: Vec::new(),
            cpgc_count: 0,
            wl_count: 0,
        }
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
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
                let alert = self.dp.read_u32(0x164);
                self.dp.write_u32(0x164, alert | 1);
                let vmse = self.dp.read_u32(0x308);
                self.dp.write_u32(0x308, vmse | (1 << 24));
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
                    if ch == 0 && mode == 1 && self.run_cpgc_feedback() {
                        err |= 1;
                    }
                    err |= 1 << (16 + ch);
                }
                self.test.write_u32(0x204, err);
                self.test.write_u32(offset, value & !0x5);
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
            CTL_BASE => self.ctl.write(local, width, value),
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
