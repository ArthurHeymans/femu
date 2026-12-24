//! Skylake / Kaby Lake `MCHBAR` (32 KiB) memory controller and fixed DDR4 PHY
//! training model.
//!
//! Register layouts and bitfields follow `fstart`'s `driver-intel::skylake`
//! modules (`registers.rs`, `phy_registers.rs`, `read_training.rs`, and
//! `write_leveling.rs`).

use femu_bus::{Device, Latch, Width};
use tock_registers::{LocalRegisterCopy, register_bitfields};

register_bitfields![u32,
    DataComp0 [
        DRIVE_UP OFFSET(0) NUMBITS(6) [],
        DRIVE_DOWN OFFSET(9) NUMBITS(6) [],
        SLEW OFFSET(20) NUMBITS(5) [],
        TCO OFFSET(26) NUMBITS(6) []
    ],
    DataComp1 [
        ODT_UP OFFSET(0) NUMBITS(6) [],
        ODT_DOWN OFFSET(26) NUMBITS(6) []
    ],
    CommandComp [
        SLEW OFFSET(0) NUMBITS(6) [],
        DRIVE_UP OFFSET(12) NUMBITS(6) [],
        DRIVE_DOWN OFFSET(18) NUMBITS(6) []
    ],
    ClockComp [
        DRIVE_UP OFFSET(11) NUMBITS(6) [],
        DRIVE_DOWN OFFSET(17) NUMBITS(6) []
    ],
    DataControl0 [
        RX_TRAIN OFFSET(0) NUMBITS(1) [],
        WL_TRAIN OFFSET(1) NUMBITS(1) [],
        RL_TRAIN OFFSET(2) NUMBITS(1) [],
        READ_RF_RANK OFFSET(22) NUMBITS(2) []
    ],
    DataOffsetTrain [
        RX_DQS OFFSET(6) NUMBITS(6) [],
        TX_DQ OFFSET(12) NUMBITS(6) [],
        TX_DQS OFFSET(18) NUMBITS(6) [],
        VREF OFFSET(24) NUMBITS(7) []
    ],
    RxTrain [
        RCVEN OFFSET(0) NUMBITS(9) [],
        VREF OFFSET(26) NUMBITS(6) []
    ],
    TxTrain [
        DQS OFFSET(9) NUMBITS(9) []
    ],
    TcOdt [
        TCL OFFSET(16) NUMBITS(5) []
    ],
    IoLatency [
        IO_COMP OFFSET(16) NUMBITS(7) []
    ],
    ReutSequence [
        GLOBAL_CONTROL OFFSET(11) NUMBITS(1) [],
        INIT_MODE OFFSET(12) NUMBITS(2) []
    ],
    ReutControl [
        START OFFSET(0) NUMBITS(1) [],
        CLEAR_ERRORS OFFSET(2) NUMBITS(1) []
    ],
    ErrorCounterControl [
        KIND OFFSET(7) NUMBITS(2) [
            Channel = 0,
            Byte = 2
        ]
    ],
    McInitStateG [
        MRC_DONE OFFSET(0) NUMBITS(1) [],
        MRC_DONE_ACK OFFSET(5) NUMBITS(1) [],
        DRAIN_SET OFFSET(11) NUMBITS(1) [],
        DRAIN_CLEAR OFFSET(12) NUMBITS(1) [],
        IO_RESET OFFSET(24) NUMBITS(1) []
    ],
    PmSrefConfig [
        CLEAR_DRAIN OFFSET(9) NUMBITS(1) []
    ],
    StallDrain [
        ACTIVE OFFSET(8) NUMBITS(1) []
    ],
    RcompTimer [
        DONE OFFSET(16) NUMBITS(1) []
    ],
    PcodeInterface [
        RUN_BUSY OFFSET(31) NUMBITS(1) []
    ],
    McBiosReq [
        RATIO_FIELDS OFFSET(0) NUMBITS(9) [],
        RUN_BUSY OFFSET(31) NUMBITS(1) []
    ],
    CompPcu [
        FORCE OFFSET(8) NUMBITS(1) []
    ]
];

const DATA_COMP0: u64 = 0x3a00;
const DATA_COMP1: u64 = 0x3a04;
const CMD_COMP: u64 = 0x3a08;
const CTL_COMP: u64 = 0x3a0c;
const CLK_COMP: u64 = 0x3a10;
const MR_CMD0: u64 = 0x4214;
const MR_CMD1: u64 = 0x4614;
const REUT_GLOBAL_CTL: u64 = 0x4800;
const REUT_GLOBAL_ERR: u64 = 0x4804;
const REUT_SEQ_BASE: u64 = 0x48a8;
const REUT_CTL0: u64 = 0x48b8;
const REUT_CTL1: u64 = 0x48bc;
const MAD_DIMM_CH0: u64 = 0x500c;
const MAD_DIMM_CH1: u64 = 0x5010;
const MC_INIT_STATE_G: u64 = 0x5030;
const PM_SREF_CONFIG: u64 = 0x5060;
const STALL_DRAIN: u64 = 0x5074;
const RCOMP_TIMER: u64 = 0x5084;
const EDRAM_BAR: u64 = 0x5408;
const GDXC_BAR: u64 = 0x5420;
const SSKPD: u64 = 0x5d10;
const PCODE_DATA: u64 = 0x5da0;
const PCODE_IFACE: u64 = 0x5da4;
const MC_BIOS_REQ: u64 = 0x5e00;
const MC_BIOS_DATA: u64 = 0x5e04;
const COMP_PCU: u64 = 0x5f08;

/// Receive-enable fixed QCLK offset past `2 * tCL + IO_COMP` (from
/// `fstart/.../skylake/read_training.rs:567`).
const RCVEN_BASE_QCLKS: i32 = 10;
/// PI ticks per QCLK half-cycle.
const PI_PER_QCLK: i32 = 64;
/// PI ticks per full DCLK/CK cycle (write-leveling wraps modulo DCLK_PI).
const DCLK_PI: i32 = 256;
/// Fixed receive-enable high window width in PI ticks.
const RCVEN_WINDOW_PI: i32 = 64;
/// Fixed write-leveling high window half-width around calibrated `tx_dqs_pi`.
const WL_WINDOW_HALF_PI: i32 = 32;
/// Fixed bitmask of `McBiosReq` fields mirrored into `McBiosData` (`RATIO`, `RATIO_MSB`, `ODD_RATIO`).
const MC_BIOS_DATA_MASK: u32 = 0x012f;

/// True physical signal timings for one byte lane (modeled on `snb_dram::LaneTiming`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LaneTiming {
    pub rx_dqs_offset: i32,
    pub rx_vref_offset: i32,
    pub tx_dqs_pi: i32,
    pub tx_dq_offset: i32,
    pub rcven_skew: i32,
}

/// True physical signal timings for one rank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RankTiming {
    pub command_pi: i32,
    pub lanes: [LaneTiming; 9],
}

/// Board DDR4 signal timing profile that Skylake/KBL memory training must discover.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Calibration {
    pub channels: [[RankTiming; 4]; 2],
}

impl Default for Calibration {
    fn default() -> Self {
        let channels = std::array::from_fn(|ch| {
            std::array::from_fn(|rank| RankTiming {
                command_pi: 0,
                lanes: std::array::from_fn(|lane| LaneTiming {
                    rx_dqs_offset: 0,
                    rx_vref_offset: 0,
                    // Centered at 192 PI mod 256 (window 160..=224).
                    tx_dqs_pi: 192,
                    tx_dq_offset: 0,
                    // Fixed 1-PI per-channel/rank/lane trace skew.
                    rcven_skew: (ch as i32) + (rank as i32) + (lane as i32) / 4,
                }),
            })
        });
        Self { channels }
    }
}

/// Skylake/Kaby Lake `MCHBAR` with PLL, RCOMP, PCODE mailbox, REUT, lane
/// broadcast apertures, and a per-channel/rank/lane DDR4 PHY delay model.
pub struct Mchbar {
    pub raw: Latch<0x8000>,
    pub calibration: Calibration,
    mr_programmed: [bool; 2],
}

impl Default for Mchbar {
    fn default() -> Self {
        Self::new()
    }
}

impl Mchbar {
    fn seed_defaults(raw: &mut Latch<0x8000>) {
        // Mid-range RCOMP calibration codes so drive/ODT/slew training stays in bounds.
        let data_comp0 = (DataComp0::DRIVE_UP.val(32)
            + DataComp0::DRIVE_DOWN.val(32)
            + DataComp0::SLEW.val(16)
            + DataComp0::TCO.val(32))
        .value;
        raw.write(DATA_COMP0, Width::B4, u64::from(data_comp0));
        let data_comp1 = (DataComp1::ODT_UP.val(32) + DataComp1::ODT_DOWN.val(32)).value;
        raw.write(DATA_COMP1, Width::B4, u64::from(data_comp1));
        let cmd_comp = (CommandComp::SLEW.val(32)
            + CommandComp::DRIVE_UP.val(32)
            + CommandComp::DRIVE_DOWN.val(32))
        .value;
        raw.write(CMD_COMP, Width::B4, u64::from(cmd_comp));
        raw.write(CTL_COMP, Width::B4, u64::from(cmd_comp));
        let clk_comp = (ClockComp::DRIVE_UP.val(32) + ClockComp::DRIVE_DOWN.val(32)).value;
        raw.write(CLK_COMP, Width::B4, u64::from(clk_comp));
        raw.write(
            RCOMP_TIMER,
            Width::B4,
            u64::from(RcompTimer::DONE::SET.value),
        );
        // PCU boot default MC_BIOS_DATA ratio = 9 (9 * 266.67 MT/s = DDR4-2400 at 133 MHz refclk).
        raw.write(MC_BIOS_DATA, Width::B4, 9);
    }

    pub fn new() -> Self {
        let mut raw = Latch::default();
        Self::seed_defaults(&mut raw);
        Self {
            raw,
            calibration: Calibration::default(),
            mr_programmed: [false; 2],
        }
    }

    pub fn reset(&mut self) {
        // SSKPD (0x5d10, 8 bytes) survives warm reset (like sandybridge.rs:215-219).
        let sskpd = self.raw.read(SSKPD, Width::B8);
        self.raw.reset();
        self.raw.write(SSKPD, Width::B8, sskpd);
        self.mr_programmed = [false; 2];
        Self::seed_defaults(&mut self.raw);
    }

    /// Populated DRAM in bytes from `MAD_DIMM_CH0` (`0x500c`) and `MAD_DIMM_CH1` (`0x5010`).
    /// `L_SIZE` (bits 5:0) and `S_SIZE` (bits 21:16) are in 1 GiB units (`fstart` `address_decode.rs:82`).
    pub fn dram_bytes(&mut self) -> u64 {
        [MAD_DIMM_CH0, MAD_DIMM_CH1]
            .into_iter()
            .map(|reg| {
                let mad = self.read_u32(reg);
                let l_gib = u64::from(mad & 0x3f);
                let s_gib = u64::from((mad >> 16) & 0x3f);
                (l_gib + s_gib) << 30
            })
            .sum()
    }

    fn decode_sa_bar(&mut self, offset: u64, len: u64) -> Option<u64> {
        let lo = u64::from(self.read_u32(offset));
        if lo & 1 == 0 {
            return None;
        }
        let hi = u64::from(self.read_u32(offset + 4));
        let base = ((hi << 32) | lo) & 0x7f_ffff_ffff & !(len - 1);
        (base != 0).then_some(base)
    }

    pub fn edram_bar(&mut self, len: u64) -> Option<u64> {
        self.decode_sa_bar(EDRAM_BAR, len)
    }

    pub fn gdxc_bar(&mut self, len: u64) -> Option<u64> {
        self.decode_sa_bar(GDXC_BAR, len)
    }

    pub fn set_mad_dimm_ch0(&mut self, gib: u32) {
        self.raw
            .write(MAD_DIMM_CH0, Width::B4, u64::from(gib.min(0x3f)));
    }

    pub fn mrc_done(&mut self) -> bool {
        let init = LocalRegisterCopy::<u32, McInitStateG::Register>::new(
            self.raw.read(MC_INIT_STATE_G, Width::B4) as u32,
        );
        init.is_set(McInitStateG::MRC_DONE)
    }

    fn sign_extend(val: u32, bits: u32) -> i32 {
        let shift = 32 - bits;
        ((val << shift) as i32) >> shift
    }

    fn read_u32(&mut self, offset: u64) -> u32 {
        self.raw.read(offset, Width::B4) as u32
    }

    fn rtl_and_iol(&mut self, ch: usize, rank: usize) -> (i32, i32) {
        let ch_base = 0x4000 + (ch as u64) * 0x400;
        let rtl_reg = self.read_u32(ch_base + 0x20);
        let iol_reg = self.read_u32(ch_base + 0x24);
        let rtl = ((rtl_reg >> (rank * 8)) & 0x7f) as i32;
        let iol = ((iol_reg >> (rank * 4)) & 0x0f) as i32;
        (rtl, iol)
    }

    /// Fixed physical receive-enable flight delay (in PI ticks) derived from
    /// `TC_ODT.TCL`, `IO_LATENCY.IO_COMP`, and the lane's calibrated trace skew.
    fn rx_enable_window_start(&mut self, ch: usize, rank: usize, lane: usize) -> i32 {
        let ch_base = 0x4000 + (ch as u64) * 0x400;
        let tc_odt = LocalRegisterCopy::<u32, TcOdt::Register>::new(self.read_u32(ch_base + 0x70));
        let io_lat =
            LocalRegisterCopy::<u32, IoLatency::Register>::new(self.read_u32(ch_base + 0x24));
        let tcl = tc_odt.read(TcOdt::TCL) as i32;
        let io_comp = io_lat.read(IoLatency::IO_COMP) as i32;
        let base_qclks = 2 * tcl + io_comp + RCVEN_BASE_QCLKS;
        let skew = self.calibration.channels[ch][rank].lanes[lane].rcven_skew;
        (base_qclks + 1) * PI_PER_QCLK + skew
    }

    fn set_stall_drain(&mut self, asserted: bool) {
        let sd = self.read_u32(STALL_DRAIN);
        let next = if asserted {
            sd | StallDrain::ACTIVE::SET.value
        } else {
            sd & !StallDrain::ACTIVE::SET.value
        };
        self.raw.write(STALL_DRAIN, Width::B4, u64::from(next));
    }

    fn complete_reut(
        &mut self,
        channel_mask: u32,
        ctl: LocalRegisterCopy<u32, ReutControl::Register>,
    ) {
        let mut err = self.read_u32(REUT_GLOBAL_ERR);
        if ctl.is_set(ReutControl::CLEAR_ERRORS) {
            err &= !(channel_mask | (channel_mask << 16));
            for ch in 0..2u64 {
                if channel_mask & (1 << ch) != 0 {
                    let ch_base = 0x4000 + ch * 0x400;
                    for lane in 0..9u64 {
                        self.raw.write(ch_base + 0x300 + lane * 4, Width::B4, 0);
                    }
                    self.raw.write(ch_base + 0x348, Width::B4, 0);
                    self.raw.write(ch_base + 0x34c, Width::B4, 0);
                }
            }
        }
        if ctl.is_set(ReutControl::START) {
            for ch in 0..2usize {
                if channel_mask & (1 << ch) == 0 {
                    continue;
                }
                let seq = LocalRegisterCopy::<u32, ReutSequence::Register>::new(
                    self.read_u32(REUT_SEQ_BASE + (ch as u64) * 8),
                );
                if seq.read(ReutSequence::INIT_MODE) == 2 {
                    self.mr_programmed[ch] = true;
                }
            }
            err |= channel_mask << 16;
            err |= self.update_training_feedback(channel_mask, false);
        }
        self.raw.write(REUT_GLOBAL_ERR, Width::B4, u64::from(err));
    }

    fn update_training_feedback(&mut self, channel_mask: u32, from_io_reset: bool) -> u32 {
        let mut error_channels = 0u32;
        for ch in 0..2usize {
            if channel_mask & (1 << ch) == 0 {
                continue;
            }
            let ch_base = 0x4000 + (ch as u64) * 0x400;
            let mut byte_groups = 0u32;
            let mut ch_err_sum = 0u32;
            let mut in_traffic_test = false;
            for lane in 0..9usize {
                let base = (lane as u64) * 0x200 + (ch as u64) * 0x100;
                let ctl0 = LocalRegisterCopy::<u32, DataControl0::Register>::new(
                    self.read_u32(base + 0x80),
                );
                let active_rank = ctl0.read(DataControl0::READ_RF_RANK) as usize;
                let cal = self.calibration.channels[ch][active_rank].lanes[lane];

                if !from_io_reset && ctl0.is_set(DataControl0::RX_TRAIN) {
                    let off_train = LocalRegisterCopy::<u32, DataOffsetTrain::Register>::new(
                        self.read_u32(base + 0x7c),
                    );
                    let rx_dqs = Self::sign_extend(off_train.read(DataOffsetTrain::RX_DQS), 6)
                        - cal.rx_dqs_offset;
                    let rx_train = LocalRegisterCopy::<u32, RxTrain::Register>::new(
                        self.read_u32(base + (active_rank as u64) * 4),
                    );
                    let rx_vref =
                        Self::sign_extend(rx_train.read(RxTrain::VREF), 6) - cal.rx_vref_offset;
                    let pass = u32::from(rx_dqs.abs() * 2 + rx_vref.abs() <= 24);
                    self.raw.write(base + 0x60, Width::B4, u64::from(pass));
                } else if !from_io_reset && ctl0.is_set(DataControl0::RL_TRAIN) {
                    let rx_train = LocalRegisterCopy::<u32, RxTrain::Register>::new(
                        self.read_u32(base + (active_rank as u64) * 4),
                    );
                    let rcven = rx_train.read(RxTrain::RCVEN) as i32;
                    let (rtl, iol) = self.rtl_and_iol(ch, active_rank);
                    let total = rcven + PI_PER_QCLK * (rtl - iol);
                    let start = self.rx_enable_window_start(ch, active_rank, lane);
                    let fb = if (start..start + RCVEN_WINDOW_PI).contains(&total) {
                        63u32
                    } else {
                        0u32
                    };
                    self.raw.write(base + 0x60, Width::B4, u64::from(fb));
                } else if from_io_reset && ctl0.is_set(DataControl0::WL_TRAIN) {
                    let tx_train = LocalRegisterCopy::<u32, TxTrain::Register>::new(
                        self.read_u32(base + 0x20 + (active_rank as u64) * 4),
                    );
                    let tx_dqs = tx_train.read(TxTrain::DQS) as i32;
                    let phase = (tx_dqs - cal.tx_dqs_pi).rem_euclid(DCLK_PI);
                    let dist = phase.min(DCLK_PI - phase);
                    let fb = if dist <= WL_WINDOW_HALF_PI {
                        31u32
                    } else {
                        0u32
                    };
                    self.raw.write(base + 0x60, Width::B4, u64::from(fb));
                } else if !from_io_reset && lane < 8 {
                    let seq = LocalRegisterCopy::<u32, ReutSequence::Register>::new(
                        self.read_u32(REUT_SEQ_BASE + (ch as u64) * 8),
                    );
                    if seq.read(ReutSequence::INIT_MODE) != 1 {
                        continue;
                    }
                    in_traffic_test = true;
                    let off_train = LocalRegisterCopy::<u32, DataOffsetTrain::Register>::new(
                        self.read_u32(base + 0x7c),
                    );
                    let rx_train = LocalRegisterCopy::<u32, RxTrain::Register>::new(
                        self.read_u32(base + (active_rank as u64) * 4),
                    );
                    let base_rx_vref = Self::sign_extend(rx_train.read(RxTrain::VREF), 6);
                    let rx_dqs = (Self::sign_extend(off_train.read(DataOffsetTrain::RX_DQS), 6)
                        - cal.rx_dqs_offset)
                        .abs();
                    let tx_dq = (Self::sign_extend(off_train.read(DataOffsetTrain::TX_DQ), 6)
                        - cal.tx_dq_offset)
                        .abs();
                    let tx_dqs =
                        Self::sign_extend(off_train.read(DataOffsetTrain::TX_DQS), 6).abs();
                    let rx_vref = (base_rx_vref
                        + Self::sign_extend(off_train.read(DataOffsetTrain::VREF), 7)
                        - cal.rx_vref_offset)
                        .abs();
                    // Also require trained receive-enable alignment and prior MR init.
                    let mr_penalty = if self.mr_programmed[ch] { 0 } else { 8 };
                    let excess = (rx_dqs + rx_vref / 2 - 16).max(0)
                        + (tx_dq - 16).max(0)
                        + (tx_dqs - 16).max(0)
                        + (rx_vref - 16).max(0)
                        + mr_penalty;
                    let ec = if excess > 0 {
                        (1u32 << (excess.min(18) as u32)).min(0x007f_ffff)
                    } else {
                        0
                    };
                    self.raw.write(
                        ch_base + 0x300 + (lane as u64) * 4,
                        Width::B4,
                        u64::from(ec),
                    );
                    if ec > 0 {
                        byte_groups |= 1 << lane;
                        ch_err_sum = ch_err_sum.saturating_add(ec).min(0x007f_ffff);
                    }
                }
            }
            if in_traffic_test {
                if byte_groups != 0 {
                    error_channels |= 1 << ch;
                }
                self.raw
                    .write(ch_base + 0x34c, Width::B4, u64::from(byte_groups));
                let ctr0_ctl = LocalRegisterCopy::<u32, ErrorCounterControl::Register>::new(
                    self.read_u32(ch_base + 0x360),
                );
                if ctr0_ctl.read_as_enum(ErrorCounterControl::KIND)
                    == Some(ErrorCounterControl::KIND::Value::Channel)
                {
                    self.raw
                        .write(ch_base + 0x300, Width::B4, u64::from(ch_err_sum));
                }
            }
        }
        error_channels
    }

    fn write_broadcast_lane(&mut self, offset: u64, width: Width, value: u64) {
        let (ch_range, reg) = if (0x3000..0x3200).contains(&offset) {
            let ch = (offset - 0x3000) / 0x100;
            (ch..ch + 1, offset & 0xff)
        } else {
            (0..2, offset - 0x3600)
        };
        for ch in ch_range {
            for lane in 0..9u64 {
                self.raw
                    .write(lane * 0x200 + ch * 0x100 + reg, width, value);
            }
        }
    }

    fn apply_special_write(&mut self, offset: u64) {
        let v = self.read_u32(offset);
        match offset {
            MR_CMD0 | MR_CMD1 => {
                let ch = usize::from(offset == MR_CMD1);
                self.mr_programmed[ch] = true;
                self.raw
                    .write(offset, Width::B4, u64::from(v & !0x8000_0000));
            }
            REUT_GLOBAL_CTL => {
                let ctl = LocalRegisterCopy::<u32, ReutControl::Register>::new(v);
                self.raw.write(
                    offset,
                    Width::B4,
                    u64::from(v & !ReutControl::START::SET.value),
                );
                let mask = (0..2u32)
                    .filter(|&ch| {
                        let seq = LocalRegisterCopy::<u32, ReutSequence::Register>::new(
                            self.read_u32(REUT_SEQ_BASE + u64::from(ch) * 8),
                        );
                        seq.is_set(ReutSequence::GLOBAL_CONTROL)
                    })
                    .fold(0u32, |acc, ch| acc | (1 << ch));
                self.complete_reut(mask, ctl);
            }
            REUT_CTL0 | REUT_CTL1 => {
                let ch = u32::from(offset == REUT_CTL1);
                let ctl = LocalRegisterCopy::<u32, ReutControl::Register>::new(v);
                self.raw.write(
                    offset,
                    Width::B4,
                    u64::from(v & !ReutControl::START::SET.value),
                );
                self.complete_reut(1 << ch, ctl);
            }
            MC_INIT_STATE_G => {
                let reg = LocalRegisterCopy::<u32, McInitStateG::Register>::new(v);
                let mut out = v & !(McInitStateG::IO_RESET::SET.value
                    | McInitStateG::DRAIN_CLEAR::SET.value
                    | McInitStateG::DRAIN_SET::SET.value);
                if reg.is_set(McInitStateG::MRC_DONE) {
                    out |= McInitStateG::MRC_DONE_ACK::SET.value;
                }
                self.raw.write(offset, Width::B4, u64::from(out));
                if reg.is_set(McInitStateG::DRAIN_SET) {
                    self.set_stall_drain(true);
                } else if reg.is_set(McInitStateG::DRAIN_CLEAR) {
                    self.set_stall_drain(false);
                }
                if reg.is_set(McInitStateG::IO_RESET) {
                    self.update_training_feedback(0b11, true);
                }
            }
            PM_SREF_CONFIG => {
                let reg = LocalRegisterCopy::<u32, PmSrefConfig::Register>::new(v);
                if reg.is_set(PmSrefConfig::CLEAR_DRAIN) {
                    self.set_stall_drain(false);
                }
            }
            PCODE_IFACE => {
                // Commands modeled from fstart driver-intel/src/skylake/{overrides,energy_perf_gain}.rs:
                // 0x20/0x120 SET_EPG_BIOS_POWER_OVERHEAD_{0,1}, 0x29 read_dll_bandwidth, 0x2a override.
                let cmd = v & 0x1ff;
                let status = match cmd {
                    0x20 | 0x120 | 0x2a => 0u32,
                    0x29 => {
                        self.raw.write(PCODE_DATA, Width::B4, 0x0000_0000);
                        0u32
                    }
                    // Unknown command: return illegal command status (1) rather than silent success.
                    _ => 1u32,
                };
                self.raw.write(offset, Width::B4, u64::from(status));
            }
            MC_BIOS_REQ => {
                let req = LocalRegisterCopy::<u32, McBiosReq::Register>::new(v);
                self.raw.write(
                    offset,
                    Width::B4,
                    u64::from(v & !McBiosReq::RUN_BUSY::SET.value),
                );
                if req.is_set(McBiosReq::RUN_BUSY) {
                    self.raw
                        .write(MC_BIOS_DATA, Width::B4, u64::from(v & MC_BIOS_DATA_MASK));
                }
            }
            COMP_PCU => {
                self.raw
                    .write(offset, Width::B4, u64::from(v & !CompPcu::FORCE::SET.value));
            }
            _ => {}
        }
    }
}

impl Device for Mchbar {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.raw.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.raw.write(offset, width, value);
        if (0x3000..0x3200).contains(&offset) || (0x3600..0x3700).contains(&offset) {
            self.write_broadcast_lane(offset, width, value);
            return;
        }
        let end = offset.saturating_add(width.bytes());
        for reg in [
            MR_CMD0,
            MR_CMD1,
            REUT_GLOBAL_CTL,
            REUT_CTL0,
            REUT_CTL1,
            MC_INIT_STATE_G,
            PM_SREF_CONFIG,
            PCODE_IFACE,
            MC_BIOS_REQ,
            COMP_PCU,
        ] {
            if offset < reg + 4 && end > reg {
                self.apply_special_write(reg);
            }
        }
    }

    fn reset(&mut self) {
        self.reset();
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset {
            MR_CMD0 => "mr_cmd0",
            MR_CMD1 => "mr_cmd1",
            REUT_GLOBAL_CTL => "reut_global_ctl",
            REUT_GLOBAL_ERR => "reut_global_err",
            REUT_CTL0 => "reut_ctl0",
            REUT_CTL1 => "reut_ctl1",
            MC_INIT_STATE_G => "mc_init_state_g",
            PM_SREF_CONFIG => "pm_sref_config",
            STALL_DRAIN => "stall_drain",
            RCOMP_TIMER => "rcomp_timer",
            PCODE_IFACE => "pcode_iface",
            MC_BIOS_REQ => "mc_bios_req",
            MC_BIOS_DATA => "mc_bios_data",
            COMP_PCU => "comp_pcu",
            _ => return None,
        };
        Some(name.into())
    }
}
