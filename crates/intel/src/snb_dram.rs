//! The DDR3 controller and PHY behind the Sandy Bridge MCHBAR.
//!
//! Register offsets follow coreboot's
//! `northbridge/intel/sandybridge/registers/mchbar.h`. Per-channel registers
//! repeat every 400h from 4000h; the copy at channel index 3 (4C00h..4FFFh)
//! is the broadcast alias that writes both channels.
//!
//! # Training feedback
//!
//! Memory training programs delays, runs a command sequence on the IOSAV
//! sequencer and reads back what the PHY saw. The model does not move data:
//! each lane of each rank has true signal timings ([`LaneTiming`]), and a
//! sequence's result is computed from how the programmed delays relate to
//! them:
//!
//! - Receive enable mode: the DQS level at the sampling point
//!   `rcven + 64 * (roundtrip - io_latency)` PI ticks (one DCLK is 128 PI;
//!   DQS idles low, then toggles from its first rising edge for the burst).
//! - Write leveling mode: the CK level the DRAM sees at the DQS edge.
//! - DQ/DQS training result mode (write flyby): which whole QCLKs the write
//!   DQS is off by, as the read-back pattern shows it.
//! - Otherwise reads are checked against the data a write left, or against
//!   the MPR pattern: a lane errs when the command/clock relationship, the
//!   receive enable, the read strobe (rising or falling edge, as IOSAV_DC_MASK
//!   selects) or, for written data, the write strobe or write data delay is
//!   outside its window.

use femu_bus::Width;

/// The MCHBAR register file with the DRAM controller's behaviour.
pub struct Dram {
    regs: Vec<u8>,
    /// The signal timings the training is measured against.
    pub calibration: Calibration,
    /// Per channel: whether each rank is in MPR read mode (MR3 bit 2).
    mpr: [[bool; RANKS]; 2],
    /// Per channel, rank and lane: whether the last write stored good data.
    written: [[[bool; LANES]; RANKS]; 2],
}

pub const RANKS: usize = 4;
/// Eight data lanes and the ECC lane.
pub const LANES: usize = 9;
/// PI ticks per QCLK; a DCLK (one DQS or CK period) is two QCLKs.
pub(crate) const QCLK_PI: i32 = 64;
pub(crate) const DCLK_PI: i32 = 2 * QCLK_PI;

/// MCHBAR offset of each lane's PHY registers (lane 8 is ECC).
const LANE_BASE: [u64; LANES] = [
    0x0000, 0x0200, 0x0400, 0x0600, 0x1000, 0x1200, 0x1400, 0x1600, 0x0800,
];

/// First per-channel controller register.
const CHANNEL_BASE: u64 = 0x4000;
const CHANNEL_STRIDE: u64 = 0x400;
/// The broadcast alias of the per-channel registers.
const BROADCAST: u64 = CHANNEL_BASE + 3 * CHANNEL_STRIDE;
const CHANNELS: u64 = 2;

// Channel-relative controller registers.
const TC_RAP: u64 = 0x004;
const SC_ROUNDT_LAT: u64 = 0x024;
const SC_IO_LATENCY: u64 = 0x028;
const IOSAV_BW_SERROR: u64 = 0x040;
const IOSAV_BW_SERROR_C: u64 = 0x140;
const IOSAV_SP_CMD_ADDR: u64 = 0x200;
const IOSAV_SP_CMD_CTRL: u64 = 0x220;
const IOSAV_SUBSEQ_CTRL: u64 = 0x230;
const IOSAV_SEQ_CTL: u64 = 0x284;
/// IOSAV sequencer state: bit 0 = idle, bit 2 = done, bit 4 = panic refresh
/// abort, bit 6 = done and refresh counter drained.
const IOSAV_STATUS: u64 = 0x28c;
const IOSAV_IDLE: u64 = 0x45;
const IOSAV_DC_MASK: u64 = 0x2b0;
const IOSAV_ERROR_COUNT: u64 = 0x340;
const IOSAV_G_ERROR_COUNT: u64 = 0x364;
const IOSAV_BYTE_SERROR: u64 = 0x368;
const IOSAV_BYTE_SERROR_C: u64 = 0x36c;

// PHY registers.
const GDCRTRAININGRESULT: u64 = 0x004;
const GDCRRX: u64 = 0x010;
const GDCRTX: u64 = 0x020;
const GDCRCKPICODE: u64 = 0x0c14;
const GDCRCKLOGICDELAY: u64 = 0x0c18;
const GDCRCMDPICODING: u64 = 0x320c;
const GDCRTRAININGMOD: u64 = 0x3400;

// IOSAV commands (IOSAV_n_SP_CMD_CTRL bits 15:0).
const IOSAV_MRS: u64 = 0xf000;
const IOSAV_RD: u64 = 0xf105;
const IOSAV_WR: u64 = 0xf201;
// IOSAV_n_SUBSEQ_CTRL data direction (bits 27:26).
const SSQ_RD: u64 = 1;
const SSQ_WR: u64 = 2;
const SSQ_RW: u64 = 3;

// GDCRTRAININGMOD bits.
const RECEIVE_ENABLE_MODE: u64 = 1 << 0;
const WRITE_LEVELING_MODE: u64 = 1 << 1;
const DQ_DQS_TRAINING_RES: u64 = 1 << 9;

/// Half widths of the passing windows, in PI ticks.
const RCVEN_WINDOW: i32 = 40;
const RX_DQS_WINDOW: i32 = 20;
const TX_DQS_WINDOW: i32 = 40;
const TX_DQ_WINDOW: i32 = 16;
const COMMAND_WINDOW: i32 = 24;
/// DQS toggles for at least this long after its first edge in a burst of
/// back-to-back reads.
const BURST_PI: i32 = 64 * DCLK_PI;

/// The true signal timings of one byte lane of one rank, in PI ticks, as
/// the controller's delay settings that centre each eye.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LaneTiming {
    /// Receive enable, as `rcven + 64 * (roundtrip - io_latency)` with
    /// 1N command timing.
    pub rcven: i32,
    pub rx_dqs_p: i32,
    pub rx_dqs_n: i32,
    pub tx_dqs: i32,
    pub tx_dq: i32,
}

/// The true signal timings of one rank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RankTiming {
    /// Clock-to-command PI delay that centres the command eye.
    pub command: i32,
    pub lanes: [LaneTiming; LANES],
}

/// The board's DRAM signal timings: what memory training should find.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Calibration {
    pub channels: [[RankTiming; RANKS]; 2],
}

impl RankTiming {
    /// Timings from the delay registers of a trained controller: the
    /// rank's roundtrip and I/O latency, its clock and command PI codes, and
    /// per lane `(rcven, rx_dqs_p, rx_dqs_n, tx_dqs, tx_dq)` with 1N
    /// command timing.
    pub fn from_trained(
        roundtrip: i32,
        io_latency: i32,
        clock_pi: i32,
        command_pi: i32,
        lanes: [(i32, i32, i32, i32, i32); LANES],
    ) -> Self {
        Self {
            command: clock_pi - command_pi,
            lanes: lanes.map(|(rcven, rx_dqs_p, rx_dqs_n, tx_dqs, tx_dq)| LaneTiming {
                rcven: rcven + QCLK_PI * (roundtrip - io_latency),
                rx_dqs_p,
                rx_dqs_n,
                tx_dqs,
                tx_dq,
            }),
        }
    }
}

impl Default for Calibration {
    /// A short, evenly routed channel: every lane alike.
    fn default() -> Self {
        let lane = LaneTiming {
            rcven: 120 + QCLK_PI * 32,
            rx_dqs_p: 31,
            rx_dqs_n: 31,
            tx_dqs: 220,
            tx_dq: 60,
        };
        let rank = RankTiming {
            command: 10,
            lanes: [lane; LANES],
        };
        Self {
            channels: [[rank; RANKS]; 2],
        }
    }
}

impl Default for Dram {
    fn default() -> Self {
        Self::new()
    }
}

/// Whether `value` is within `window` of `centre`.
pub(crate) fn near(value: i32, centre: i32, window: i32) -> bool {
    (value - centre).abs() <= window
}

/// How far `value` is from the nearest strobe edge in phase with `edge`.
pub(crate) fn phase_error(value: i32, edge: i32) -> i32 {
    (value - edge + DCLK_PI / 2).rem_euclid(DCLK_PI) - DCLK_PI / 2
}

impl Dram {
    pub const LEN: usize = 0x8000;

    pub fn new() -> Self {
        Self {
            regs: vec![0; Self::LEN],
            calibration: Calibration::default(),
            mpr: [[false; RANKS]; 2],
            written: [[[false; LANES]; RANKS]; 2],
        }
    }

    /// Clears the registers as a platform reset does; the DRAM's signal
    /// timings stay what they are.
    pub fn reset(&mut self) {
        let calibration = std::mem::take(&mut self.calibration);
        *self = Self::new();
        self.calibration = calibration;
    }

    /// The stored value, without side effects.
    pub fn load(&self, offset: u64, width: Width) -> u64 {
        let mut value = 0;
        for i in 0..width.bytes() {
            let byte = self.regs.get((offset + i) as usize).copied().unwrap_or(0);
            value |= u64::from(byte) << (8 * i);
        }
        value
    }

    /// Stores a value, without side effects.
    pub fn store(&mut self, offset: u64, width: Width, value: u64) {
        for i in 0..width.bytes() {
            if let Some(byte) = self.regs.get_mut((offset + i) as usize) {
                *byte = (value >> (8 * i)) as u8;
            }
        }
    }

    fn reg(&self, offset: u64) -> u64 {
        self.load(offset, Width::B4)
    }

    fn set_reg(&mut self, offset: u64, value: u64) {
        self.store(offset, Width::B4, value);
    }

    fn channel_reg(&self, channel: usize, register: u64) -> u64 {
        self.reg(CHANNEL_BASE + channel as u64 * CHANNEL_STRIDE + register)
    }

    fn set_channel_reg(&mut self, channel: usize, register: u64, value: u64) {
        self.set_reg(
            CHANNEL_BASE + channel as u64 * CHANNEL_STRIDE + register,
            value,
        );
    }

    fn lane_reg(channel: usize, lane: usize, register: u64) -> u64 {
        LANE_BASE[lane] + register + 0x100 * channel as u64
    }

    pub fn read(&mut self, offset: u64, width: Width) -> u64 {
        if let Some((channel, register)) = Self::channel_register(offset) {
            let aligned = offset & !3;
            let shift = 8 * (offset & 3);
            let value = match register & !3 {
                IOSAV_STATUS => self.reg(aligned) | IOSAV_IDLE,
                // Reading a sticky error register's clear alias returns the
                // errors and clears them.
                IOSAV_BYTE_SERROR_C if channel < 2 => {
                    let sticky = aligned - IOSAV_BYTE_SERROR_C + IOSAV_BYTE_SERROR;
                    let value = self.reg(sticky);
                    self.set_reg(sticky, 0);
                    value
                }
                IOSAV_BW_SERROR_C..0x164 if channel < 2 => {
                    let sticky = aligned - IOSAV_BW_SERROR_C + IOSAV_BW_SERROR;
                    let value = self.reg(sticky);
                    self.set_reg(sticky, 0);
                    value
                }
                _ => return self.load(offset, width),
            };
            return value >> shift & width.mask();
        }
        self.load(offset, width)
    }

    pub fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.store(offset, width, value);
        let mut channels = Vec::new();
        if (BROADCAST..BROADCAST + CHANNEL_STRIDE).contains(&offset) {
            for channel in 0..CHANNELS {
                let alias = offset - BROADCAST + CHANNEL_BASE + channel * CHANNEL_STRIDE;
                self.store(alias, width, value);
                channels.push(channel as usize);
            }
        } else if let Some((channel, _)) = Self::channel_register(offset)
            && channel < CHANNELS
        {
            channels.push(channel as usize);
        }
        if let Some((_, register)) = Self::channel_register(offset)
            && register & !3 == IOSAV_SEQ_CTL
        {
            for channel in channels {
                self.run_iosav(channel);
            }
        }
    }

    /// Runs the subsequences programmed on `channel` once, in order, and
    /// records what the PHY and the DRAM report.
    fn run_iosav(&mut self, channel: usize) {
        let count = (self.channel_reg(channel, IOSAV_SEQ_CTL) >> 18 & 3) as usize + 1;
        let mode = self.reg(GDCRTRAININGMOD);
        let training_rank = (mode >> 2 & 3) as usize;
        if mode & WRITE_LEVELING_MODE != 0 {
            // Only NOPs and MRS commands run while the DRAM feeds CK back.
            self.write_leveling(channel, training_rank);
            return;
        }
        for ssq in 0..count {
            let at = 4 * ssq as u64;
            let command = self.channel_reg(channel, IOSAV_SP_CMD_CTRL + at) & 0xffff;
            let subseq = self.channel_reg(channel, IOSAV_SUBSEQ_CTRL + at);
            let address = self.channel_reg(channel, IOSAV_SP_CMD_ADDR + at);
            let rank = (address >> 24 & 3) as usize;
            let direction = subseq >> 26 & 3;
            match command {
                IOSAV_MRS if address >> 20 & 7 == 3 => {
                    // MR3: bit 2 switches reads to the multi-purpose register.
                    self.mpr[channel][rank] = address & 4 != 0;
                }
                IOSAV_WR if matches!(direction, SSQ_WR | SSQ_RW) => {
                    for lane in 0..LANES {
                        self.written[channel][rank][lane] = self.write_ok(channel, rank, lane);
                    }
                }
                IOSAV_RD if mode & RECEIVE_ENABLE_MODE != 0 => {
                    self.receive_enable(channel, training_rank);
                }
                IOSAV_RD if matches!(direction, SSQ_RD | SSQ_RW) => {
                    if mode & DQ_DQS_TRAINING_RES != 0 {
                        self.write_flyby(channel, rank);
                    } else {
                        self.check_read(channel, rank);
                    }
                }
                _ => {}
            }
        }
    }

    /// The rank's command timing: 0 for 1N, 2 for 2N, 3 for 3N.
    fn command_stretch(&self, channel: usize) -> u64 {
        self.channel_reg(channel, TC_RAP) >> 30
    }

    fn sampling_point(&self, channel: usize, rank: usize, lane: usize) -> i32 {
        let rx = self.reg(Self::lane_reg(channel, lane, GDCRRX + 4 * rank as u64));
        let rcven = (rx & 0x3f) as i32 + QCLK_PI * (rx >> 16 & 7) as i32;
        let roundtrip = (self.channel_reg(channel, SC_ROUNDT_LAT) >> (8 * rank) & 0xff) as i32;
        let io_latency = (self.channel_reg(channel, SC_IO_LATENCY) >> (4 * rank) & 0xf) as i32;
        rcven + QCLK_PI * (roundtrip - io_latency)
    }

    /// Where the first DQS rising edge of a read arrives, in sampling-point
    /// units. Stretched command timing issues the read later.
    fn dqs_edge(&self, channel: usize, rank: usize, lane: usize) -> i32 {
        // Coreboot lowers the roundtrip latency by 2 QCLK per step from 3N
        // to 2N and by 4 from 3N to 1N.
        let stretch = match self.command_stretch(channel) {
            3 => 4,
            n => n as i32,
        };
        // The receive enable centres one QCLK and one PI before the edge.
        self.calibration.channels[channel][rank].lanes[lane].rcven + QCLK_PI + 1 + QCLK_PI * stretch
    }

    fn receive_enable(&mut self, channel: usize, rank: usize) {
        for lane in 0..LANES {
            let at = self.sampling_point(channel, rank, lane) - self.dqs_edge(channel, rank, lane);
            let high = (0..BURST_PI).contains(&at) && at % DCLK_PI < QCLK_PI;
            let rx = self.reg(Self::lane_reg(channel, lane, GDCRRX + 4 * rank as u64));
            self.record_result_bit(channel, lane, rx & 0x3f, high);
        }
    }

    fn tx_dqs(&self, channel: usize, rank: usize, lane: usize) -> (i32, i32) {
        let tx = self.reg(Self::lane_reg(channel, lane, GDCRTX + 4 * rank as u64));
        let tx_dq = (tx & 0x3f) as i32 + QCLK_PI * (tx >> 19 & 1) as i32;
        let tx_dqs = (tx >> 8 & 0x3f) as i32 + QCLK_PI * (tx >> 15 & 7) as i32;
        (tx_dqs, tx_dq)
    }

    fn write_leveling(&mut self, channel: usize, rank: usize) {
        for lane in 0..LANES {
            let (tx_dqs, _) = self.tx_dqs(channel, rank, lane);
            let edge = self.calibration.channels[channel][rank].lanes[lane].tx_dqs;
            let high = (tx_dqs - edge).rem_euclid(DCLK_PI) < QCLK_PI;
            self.record_result_bit(channel, lane, (tx_dqs % QCLK_PI) as u64, high);
        }
    }

    /// Latches a PHY sample into bit `pi` of the lane's 64-bit training
    /// result.
    fn record_result_bit(&mut self, channel: usize, lane: usize, pi: u64, high: bool) {
        let register = Self::lane_reg(channel, lane, GDCRTRAININGRESULT + 4 * (pi / 32));
        let bit = 1 << (pi % 32);
        let value = self.reg(register);
        self.set_reg(register, if high { value | bit } else { value & !bit });
    }

    /// The read-back of a pattern of ones followed by zeros: all ones when
    /// the write DQS is in the right QCLK, shifted by a byte per QCLK off.
    fn write_flyby(&mut self, channel: usize, rank: usize) {
        for lane in 0..LANES {
            let (tx_dqs, _) = self.tx_dqs(channel, rank, lane);
            let edge = self.calibration.channels[channel][rank].lanes[lane].tx_dqs;
            let qclks = ((edge - tx_dqs) as f64 / f64::from(QCLK_PI)).round() as i32;
            let result = match qclks.clamp(-7, 7) {
                0 => u64::MAX,
                early @ 1.. => u64::MAX >> (8 * early),
                late => u64::MAX << (8 * -late),
            };
            self.set_reg(
                Self::lane_reg(channel, lane, GDCRTRAININGRESULT),
                result & 0xffff_ffff,
            );
            self.set_reg(
                Self::lane_reg(channel, lane, GDCRTRAININGRESULT + 4),
                result >> 32,
            );
        }
    }

    /// Whether commands reach the rank's DRAM intact.
    fn command_ok(&self, channel: usize, rank: usize) -> bool {
        let base = 0x100 * channel as u64;
        let clock_pi = (self.reg(GDCRCKPICODE + base) >> (6 * rank) & 0x3f) as i32;
        let clock_logic = (self.reg(GDCRCKLOGICDELAY + base) >> rank & 1) as i32;
        let command = self.reg(GDCRCMDPICODING + base);
        let command_delay = (command & 0x3f) as i32 + QCLK_PI * (command >> 12 & 1) as i32;
        let relation = clock_pi + QCLK_PI * clock_logic - command_delay;
        near(
            relation,
            self.calibration.channels[channel][rank].command,
            COMMAND_WINDOW,
        )
    }

    fn write_ok(&self, channel: usize, rank: usize, lane: usize) -> bool {
        let truth = self.calibration.channels[channel][rank].lanes[lane];
        let (tx_dqs, tx_dq) = self.tx_dqs(channel, rank, lane);
        // A whole DCLK off only shifts the burst; the patterns that rely on
        // it are caught by the flyby check.
        self.command_ok(channel, rank)
            && phase_error(tx_dqs, truth.tx_dqs).abs() <= TX_DQS_WINDOW
            && near(tx_dq, truth.tx_dq, TX_DQ_WINDOW)
    }

    fn read_ok(&self, channel: usize, rank: usize, lane: usize) -> bool {
        let truth = self.calibration.channels[channel][rank].lanes[lane];
        let rx = self.reg(Self::lane_reg(channel, lane, GDCRRX + 4 * rank as u64));
        let rx_dqs_p = (rx >> 8 & 0x7f) as i32;
        let rx_dqs_n = (rx >> 20 & 0x7f) as i32;
        let centre = self.dqs_edge(channel, rank, lane) - QCLK_PI - 1;
        let rcven_ok = near(
            self.sampling_point(channel, rank, lane),
            centre,
            RCVEN_WINDOW,
        );
        // IOSAV_DC_MASK bit 9 masks one edge's data; bit 8 says which.
        let mask = self.channel_reg(channel, IOSAV_DC_MASK) >> 8 & 3;
        let rising_ok = mask == 3 || near(rx_dqs_p, truth.rx_dqs_p, RX_DQS_WINDOW);
        let falling_ok = mask == 2 || near(rx_dqs_n, truth.rx_dqs_n, RX_DQS_WINDOW);
        self.command_ok(channel, rank) && rcven_ok && rising_ok && falling_ok
    }

    fn check_read(&mut self, channel: usize, rank: usize) {
        let mpr = self.mpr[channel][rank];
        let mut byte_errors = 0;
        for lane in 0..LANES {
            let good =
                self.read_ok(channel, rank, lane) && (mpr || self.written[channel][rank][lane]);
            if good {
                continue;
            }
            byte_errors |= 1 << lane;
            let lane_offset = 4 * lane as u64;
            let count = self.channel_reg(channel, IOSAV_ERROR_COUNT + lane_offset);
            self.set_channel_reg(
                channel,
                IOSAV_ERROR_COUNT + lane_offset,
                (count + 1).min(0xffff),
            );
            self.set_channel_reg(channel, IOSAV_BW_SERROR + lane_offset, 0xff);
            let global = self.channel_reg(channel, IOSAV_G_ERROR_COUNT);
            self.set_channel_reg(channel, IOSAV_G_ERROR_COUNT, (global + 1).min(0xffff));
        }
        let sticky = self.channel_reg(channel, IOSAV_BYTE_SERROR);
        self.set_channel_reg(channel, IOSAV_BYTE_SERROR, sticky | byte_errors);
    }

    /// The channel (3 for broadcast) and channel-relative offset of a
    /// per-channel controller register.
    fn channel_register(offset: u64) -> Option<(u64, u64)> {
        let relative = offset.checked_sub(CHANNEL_BASE)?;
        let channel = relative / CHANNEL_STRIDE;
        (channel < 4).then_some((channel, relative % CHANNEL_STRIDE))
    }

    pub fn name(&self, offset: u64) -> Option<String> {
        let fixed = match offset & !3 {
            0x3400 => "gdcrtrainingmod",
            0x3714 => "crcompofst2",
            0x5000 => "mad_chnl",
            0x5004 => "mad_dimm_ch0",
            0x5008 => "mad_dimm_ch1",
            0x5014 => "mad_zr",
            0x5024 => "channel_hash",
            0x5030 => "mc_init_state_g",
            0x5034 => "mrc_revision",
            0x5060 => "pm_sref_config",
            0x5064 => "pm_dll_config",
            0x5084 => "rcomp_timer",
            0x50fc => "mc_lock",
            0x5d10 => "sskpd",
            0x5d14 => "sskpd_hi",
            0x5da8 => "bios_reset_cpl",
            0x5e00 => "mc_bios_req",
            0x5e04 => "mc_bios_data",
            0x5f00 => "sapmctl",
            0x5f08 => "m_comp",
            0x5f10 => "sapmtimers",
            _ => "",
        };
        if !fixed.is_empty() {
            return Some(fixed.into());
        }
        let (channel, register) = Self::channel_register(offset)?;
        let name = match register & !3 {
            0x000 => "tc_dbp",
            0x004 => "tc_rap",
            0x008 => "tc_rwp",
            0x00c => "tc_othp",
            0x014 => "tc_dtp",
            0x01c => "sched_second_cbit",
            0x020 => "sched_cbit",
            0x024 => "sc_roundt_lat",
            0x028 => "sc_io_latency",
            0x034..0x040 => "scrambling_seed",
            0x040..0x064 => "iosav_bw_serror",
            0x080..0x0a4 => "iosav_bw_mask",
            0x140..0x164 => "iosav_bw_serror_c",
            0x200..0x210 => "iosav_sp_cmd_addr",
            0x210..0x220 => "iosav_addr_update",
            0x220..0x230 => "iosav_sp_cmd_ctrl",
            0x230..0x240 => "iosav_subseq_ctrl",
            0x240..0x250 => "iosav_address_lfsr",
            0x280 => "pm_thml_stat",
            0x284 => "iosav_seq_ctl",
            0x288 => "iosav_data_ctl",
            0x28c => "iosav_status",
            0x290 => "tc_zqcal",
            0x294 => "tc_rfp",
            0x298 => "tc_rftp",
            0x29c => "tc_mr2_shadow",
            0x2a0 => "mc_init_state",
            0x2a4 => "tc_srftp",
            0x2ac => "iosav_error",
            0x2b0 => "iosav_dc_mask",
            0x340..0x364 => "iosav_error_count",
            0x364 => "iosav_g_error_count",
            0x368 => "iosav_byte_serror",
            0x36c => "iosav_byte_serror_c",
            _ => return None,
        };
        let channel = if channel == 3 {
            "all".to_owned()
        } else {
            channel.to_string()
        };
        Some(format!("{name}[ch{channel}] +{:x}", register))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn broadcast_writes_reach_both_channels() {
        let mut dram = Dram::new();
        dram.write(0x4c24, Width::B4, 0x1234);
        assert_eq!(dram.read(0x4024, Width::B4), 0x1234);
        assert_eq!(dram.read(0x4424, Width::B4), 0x1234);
        // A channel write does not reach the other channel.
        dram.write(0x4024, Width::B4, 0x55);
        assert_eq!(dram.read(0x4424, Width::B4), 0x1234);
    }

    #[test]
    fn iosav_reports_idle() {
        let mut dram = Dram::new();
        // Bit 6 (done & drained) and bit 2 (done) set; bit 4 (panic) clear.
        assert_eq!(dram.read(0x428c, Width::B4) & 0x50, 0x40);
        assert_eq!(dram.read(0x468c, Width::B4) & 0x14, 0x04);
    }

    #[test]
    fn reserved_channel_seq_ctl_does_not_panic() {
        let mut dram = Dram::new();
        dram.write(GDCRTRAININGMOD, Width::B4, WRITE_LEVELING_MODE);
        // Channel 2 (0x4800..0x4bff) is reserved; writing IOSAV_SEQ_CTL must be a no-op.
        dram.write(0x4a84, Width::B4, 1);
    }

    #[test]
    fn write_leveling_samples_ck_edge() {
        let mut dram = Dram::new();
        let edge = dram.calibration.channels[0][0].lanes[0].tx_dqs;
        dram.write(GDCRTRAININGMOD, Width::B4, WRITE_LEVELING_MODE);

        // Just before the edge: CK is low (0); at the edge: CK is high (1).
        let before = edge - 1;
        let encode_tx = |dqs: i32| {
            let fine = (dqs % QCLK_PI) as u64;
            let coarse = (dqs / QCLK_PI) as u64;
            fine << 8 | coarse << 15
        };
        dram.write(GDCRTX, Width::B4, encode_tx(before));
        dram.write(0x4284, Width::B4, 1);
        dram.write(GDCRTX, Width::B4, encode_tx(edge));
        dram.write(0x4284, Width::B4, 1);

        let res_lo = dram.read(GDCRTRAININGRESULT, Width::B4);
        let res_hi = dram.read(GDCRTRAININGRESULT + 4, Width::B4);
        let bits = res_lo | res_hi << 32;
        assert_eq!(bits >> (before % QCLK_PI) & 1, 0);
        assert_eq!(bits >> (edge % QCLK_PI) & 1, 1);
    }

    #[test]
    fn mpr_read_reports_and_clears_sticky_errors() {
        let mut dram = Dram::new();
        // Enable MPR on channel 0 rank 0 via MRS MR3 (bank 3, bit 2 set).
        dram.write(0x4200, Width::B4, 3 << 20 | 4);
        dram.write(0x4220, Width::B4, IOSAV_MRS);
        dram.write(0x4230, Width::B4, 0);
        dram.write(0x4284, Width::B4, 1);

        // Issue a read with uncalibrated timings -> all 9 lanes report errors.
        dram.write(0x4200, Width::B4, 0);
        dram.write(0x4220, Width::B4, IOSAV_RD);
        dram.write(0x4230, Width::B4, SSQ_RD << 26);
        dram.write(0x4284, Width::B4, 1);

        assert_eq!(dram.read(0x4368, Width::B4), 0x1ff);
        // Clear-on-read alias returns the sticky bits and clears them.
        assert_eq!(dram.read(0x436c, Width::B4), 0x1ff);
        assert_eq!(dram.read(0x4368, Width::B4), 0);
    }
}
