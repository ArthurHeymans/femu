//! Native safe Rust MEC1653 SMBus (0xf01800..=0xf019ff), DMA (0xf02400..=0xf0253f),
//! and dual ThinkPad T480 Smart Battery peers (BT0 on SMB00/0x36, BT1 on SMB07/0x16).
//!
//! Hardware register layout follows MEC1632 DS00001592B chapters 26 and 27 and
//! MEC142x DS00002343C Table 44-1. Pin controls and GIRQ aggregation belong to
//! sibling modules; this device owns only SMBus and DMA MMIO and exposes GIRQ12
//! controller edge bits via [`Battery::take_irqs`].
//!
//! The packs are a plant, not fixed tables. A pack connected by the power
//! path charges at the BQ25700A's programmed current while AC is present and
//! discharges at the system load without AC. Its voltage is linear in state
//! of charge around the initial point (a plant model, not characterization).
//! Which pack the path connects is an assumption: ThinkEngine `0x101` bit 0
//! for BT0 and bit 2 for BT1, from the stock setter's `0x99`/`0x96` cases and
//! one live observation of `0x96` while BT1 charged.

#![forbid(unsafe_code)]

use crate::charger::{Bq25700a, CHARGER_ADDR8, ChargerView, Readings};
use crate::crc8_update;
use crate::pd::{PD_ADDR8, PD_SMB_PORT, Tps65988};
use femu_smbus::Slave;
use std::collections::VecDeque;
use tock_registers::{LocalRegisterCopy, register_bitfields};

const SRAM_LEN: usize = 16 * 1024;
const DEFAULT_DELAY_NS: u64 = 50_000;

const SMB_BASE: u32 = 0x00f0_1800;
const SMB_STRIDE: u32 = 0x80;
const SMB_COUNT: usize = 4;
const SMB_END: u32 = SMB_BASE + SMB_STRIDE * (SMB_COUNT as u32) - 1;

const DMA_BASE: u32 = 0x00f0_2400;
const DMA_STRIDE: u32 = 0x20;
const DMA_COUNT: usize = 10;
const DMA_END: u32 = DMA_BASE + DMA_STRIDE * (DMA_COUNT as u32) - 1;

/// GIRQ12 source bit per SMBus controller instance (MEC1632 Table 17-26).
const SMB_GIRQ12_BIT: [u32; SMB_COUNT] = [1 << 0, 1 << 1, 1 << 2, 1 << 18];

/// DMA DEVICE field for each SMBus controller's Master interface (MEC1632 Table 26-3).
const SMB_MASTER_DMA_DEV: [u8; SMB_COUNT] = [1, 3, 5, 9];

// SMBus Status register bits (offset 0x00, read).
const STS_NBB: u8 = 1 << 0;
const STS_LRB: u8 = 1 << 3;
const STS_PIN: u8 = 1 << 7;

// SMBus Completion register bits (offset 0x20, W1C).
const COMPL_MNAKX: u32 = 1 << 24;
const COMPL_MDONE: u32 = 1 << 30;

register_bitfields![u8,
    SMB_CTRL [
        ACK OFFSET(0) NUMBITS(1) [],
        STOP OFFSET(1) NUMBITS(1) [],
        START OFFSET(2) NUMBITS(1) [],
        ENI OFFSET(3) NUMBITS(1) [],
        ESO OFFSET(6) NUMBITS(1) [],
    ]
];

register_bitfields![u16,
    DMA_CTRL [
        RUN OFFSET(0) NUMBITS(1) [],
        DONE OFFSET(2) NUMBITS(1) [],
        STATUS OFFSET(3) NUMBITS(2) [],
        BUSY OFFSET(5) NUMBITS(1) [],
        DIR OFFSET(8) NUMBITS(1) [],
        DEV OFFSET(9) NUMBITS(4) [],
    ]
];

register_bitfields![u32,
    SMB_CFG [
        PORT OFFSET(0) NUMBITS(4) [],
        RESET OFFSET(9) NUMBITS(1) [],
        ENAB OFFSET(10) NUMBITS(1) [],
        ENMI OFFSET(18) NUMBITS(1) [],
        EN_NL OFFSET(30) NUMBITS(1) [],
    ],
    SMB_MCMD [
        MRUN OFFSET(0) NUMBITS(1) [],
        MPROCEED OFFSET(1) NUMBITS(1) [],
        START0 OFFSET(8) NUMBITS(1) [],
        STARTN OFFSET(9) NUMBITS(1) [],
        STOP OFFSET(10) NUMBITS(1) [],
        WR_CNT OFFSET(16) NUMBITS(8) [],
        RD_CNT OFFSET(24) NUMBITS(8) [],
    ]
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SmbusReg {
    CtrlStatus,
    OwnAddr,
    Data,
    MasterCmd,
    SlaveCmd,
    Pec,
    DataTiming2,
    Completion,
    IdleScaling,
    Config,
    BusClock,
    BlockId,
    Revision,
    TimeoutCtrl,
    DataTiming,
    TimeoutScaling,
    SlaveTxBuf,
    SlaveRxBuf,
    MasterTxBuf,
    MasterRxBuf,
    WakeStatus,
    WakeEnable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DmaReg {
    Control,
    DmiEnd,
    DmiStart,
    AhbAddr,
    Activate,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MmioTarget {
    Smbus { ctl: usize, reg: SmbusReg },
    Dma { ch: usize, reg: DmaReg },
}

fn decode_mmio(addr: u32, size: u8) -> Option<MmioTarget> {
    if (SMB_BASE..=SMB_END).contains(&addr) {
        let rel = addr - SMB_BASE;
        let ctl = (rel / SMB_STRIDE) as usize;
        let off = rel % SMB_STRIDE;
        let reg = match (off, size) {
            (0x00, 1) => SmbusReg::CtrlStatus,
            (0x04, 2) => SmbusReg::OwnAddr,
            (0x08, 1) => SmbusReg::Data,
            (0x0c, 4) => SmbusReg::MasterCmd,
            (0x10, 4) => SmbusReg::SlaveCmd,
            (0x14, 1) => SmbusReg::Pec,
            (0x18, 1) => SmbusReg::DataTiming2,
            (0x20, 4) => SmbusReg::Completion,
            (0x24, 4) => SmbusReg::IdleScaling,
            (0x28, 4) => SmbusReg::Config,
            (0x2c, 2) => SmbusReg::BusClock,
            (0x30, 1) => SmbusReg::BlockId,
            (0x34, 1) => SmbusReg::Revision,
            (0x38, 1) => SmbusReg::TimeoutCtrl,
            (0x40, 4) => SmbusReg::DataTiming,
            (0x44, 4) => SmbusReg::TimeoutScaling,
            (0x48, 1) => SmbusReg::SlaveTxBuf,
            (0x4c, 1) => SmbusReg::SlaveRxBuf,
            (0x50, 1) => SmbusReg::MasterTxBuf,
            (0x54, 1) => SmbusReg::MasterRxBuf,
            (0x60, 4) => SmbusReg::WakeStatus,
            (0x64, 4) => SmbusReg::WakeEnable,
            _ => return None,
        };
        return Some(MmioTarget::Smbus { ctl, reg });
    }
    if (DMA_BASE..=DMA_END).contains(&addr) {
        let rel = addr - DMA_BASE;
        let ch = (rel / DMA_STRIDE) as usize;
        let off = rel % DMA_STRIDE;
        let reg = match (off, size) {
            (0x00, 2) => DmaReg::Control,
            (0x04, 2) => DmaReg::DmiEnd,
            (0x08, 2) => DmaReg::DmiStart,
            (0x0c, 4) => DmaReg::AhbAddr,
            // MEC1632 Table 26-10 specifies byte lane 0; stock and Rust firmware access 32-bit.
            (0x10, 1 | 4) => DmaReg::Activate,
            _ => return None,
        };
        return Some(MmioTarget::Dma { ch, reg });
    }
    None
}

#[derive(Clone, Copy, Debug)]
struct SmbusConfig(LocalRegisterCopy<u32, SMB_CFG::Register>);

impl Default for SmbusConfig {
    fn default() -> Self {
        Self::new(0)
    }
}

impl SmbusConfig {
    const fn new(raw: u32) -> Self {
        Self(LocalRegisterCopy::new(raw))
    }

    fn raw(self) -> u32 {
        self.0.get()
    }

    fn port(self) -> u8 {
        u8::try_from(self.0.read(SMB_CFG::PORT)).expect("4-bit port")
    }

    fn reset(self) -> bool {
        self.0.is_set(SMB_CFG::RESET)
    }

    fn enabled(self) -> bool {
        self.0.is_set(SMB_CFG::ENAB)
    }

    fn master_irq_enabled(self) -> bool {
        self.0.is_set(SMB_CFG::ENMI)
    }

    fn network_layer_enabled(self) -> bool {
        self.0.is_set(SMB_CFG::EN_NL)
    }
}

#[derive(Clone, Copy, Debug)]
struct SmbusControl(LocalRegisterCopy<u8, SMB_CTRL::Register>);

impl Default for SmbusControl {
    fn default() -> Self {
        Self::new(0)
    }
}

impl SmbusControl {
    const fn new(raw: u8) -> Self {
        Self(LocalRegisterCopy::new(raw))
    }

    fn eso(self) -> bool {
        self.0.is_set(SMB_CTRL::ESO)
    }

    fn eni(self) -> bool {
        self.0.is_set(SMB_CTRL::ENI)
    }

    fn start(self) -> bool {
        self.0.is_set(SMB_CTRL::START)
    }

    fn stop(self) -> bool {
        self.0.is_set(SMB_CTRL::STOP)
    }

    fn ack(self) -> bool {
        self.0.is_set(SMB_CTRL::ACK)
    }
}

#[derive(Clone, Copy, Debug)]
struct MasterCmd(LocalRegisterCopy<u32, SMB_MCMD::Register>);

impl Default for MasterCmd {
    fn default() -> Self {
        Self::new(0)
    }
}

impl MasterCmd {
    const fn new(raw: u32) -> Self {
        Self(LocalRegisterCopy::new(raw))
    }

    fn raw(self) -> u32 {
        self.0.get()
    }

    fn run(self) -> bool {
        self.0.is_set(SMB_MCMD::MRUN)
    }

    fn proceed(self) -> bool {
        self.0.is_set(SMB_MCMD::MPROCEED)
    }

    fn start0(self) -> bool {
        self.0.is_set(SMB_MCMD::START0)
    }

    fn startn(self) -> bool {
        self.0.is_set(SMB_MCMD::STARTN)
    }

    fn stop(self) -> bool {
        self.0.is_set(SMB_MCMD::STOP)
    }

    fn wr_cnt(self) -> u8 {
        u8::try_from(self.0.read(SMB_MCMD::WR_CNT)).expect("8-bit wr_cnt")
    }

    fn rd_cnt(self) -> u8 {
        u8::try_from(self.0.read(SMB_MCMD::RD_CNT)).expect("8-bit rd_cnt")
    }

    fn cleared_active(self) -> Self {
        Self::new(
            self.0.get()
                & !(SMB_MCMD::MRUN.mask << SMB_MCMD::MRUN.shift
                    | SMB_MCMD::MPROCEED.mask << SMB_MCMD::MPROCEED.shift
                    | 0xffff_0000),
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DmaDirection {
    RxToSram,
    TxFromSram,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DmaCompletion {
    MatchedEnd,
    Terminated,
    BusError,
}

impl DmaCompletion {
    const fn status_bits(self) -> u16 {
        match self {
            Self::MatchedEnd => 1,
            Self::Terminated => 2,
            Self::BusError => 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DmaState {
    Idle,
    Running,
    Completed(DmaCompletion),
}

#[derive(Clone, Copy, Debug)]
struct DmaChannel {
    activate: bool,
    device: u8,
    dir: DmaDirection,
    state: DmaState,
    dmi_start: u16,
    dmi_end: u16,
    ahb_addr: u32,
}

impl Default for DmaChannel {
    fn default() -> Self {
        Self {
            activate: false,
            device: 0,
            dir: DmaDirection::RxToSram,
            state: DmaState::Idle,
            dmi_start: 0,
            dmi_end: 0,
            ahb_addr: 0,
        }
    }
}

impl DmaChannel {
    const fn is_running(&self) -> bool {
        matches!(self.state, DmaState::Running)
    }

    fn ctrl_value(&self) -> u16 {
        let base = DMA_CTRL::DEV.val(u16::from(self.device))
            + DMA_CTRL::DIR.val(u16::from(self.dir == DmaDirection::TxFromSram));
        match self.state {
            DmaState::Idle => base.value,
            DmaState::Running => (base + DMA_CTRL::RUN::SET + DMA_CTRL::BUSY::SET).value,
            DmaState::Completed(reason) => {
                (base
                    + DMA_CTRL::RUN::SET
                    + DMA_CTRL::DONE::SET
                    + DMA_CTRL::STATUS.val(reason.status_bits()))
                .value
            }
        }
    }

    fn complete(&mut self, reason: DmaCompletion) {
        self.state = DmaState::Completed(reason);
    }

    fn validate_transfer(&self, expected_dir: DmaDirection, expected_ahb: u32, count: u8) -> bool {
        if !self.activate || !self.is_running() {
            return false;
        }
        if self.dir != expected_dir || self.ahb_addr != expected_ahb {
            return false;
        }
        if self.dmi_end < self.dmi_start {
            return false;
        }
        let end = usize::from(self.dmi_end);
        let avail = usize::from(self.dmi_end - self.dmi_start);
        end <= SRAM_LEN && avail >= usize::from(count)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BatterySlot {
    Bt0,
    Bt1,
    Charger,
    /// TPS65988 port 0 (Thunderbolt) or 1 (USB-C).
    Pd(u8),
}

impl BatterySlot {
    const fn port(self) -> u8 {
        match self {
            Self::Bt0 => 0,
            Self::Bt1 => 7,
            Self::Charger => 2,
            Self::Pd(_) => PD_SMB_PORT,
        }
    }

    const fn addr8(self) -> u8 {
        match self {
            Self::Bt0 => 0x36,
            Self::Bt1 => 0x16,
            Self::Charger => CHARGER_ADDR8,
            Self::Pd(i) => PD_ADDR8[i as usize],
        }
    }

    /// Pad group in [`Battery::set_mux`].
    const fn mux(self) -> usize {
        match self {
            Self::Bt0 => 0,
            Self::Bt1 => 1,
            Self::Charger => 2,
            Self::Pd(_) => 3,
        }
    }
}

/// Pack plant: SBS words derive from the integrated charge. The voltage
/// curve is piecewise linear, not a measured 3-cell curve.
const PACK_FULL_MV: i128 = 12_600;
const PACK_EMPTY_MV: i128 = 9_000;
const PACK_MOHM: i64 = 100;
const PLANT_STEP_NS: u64 = 1_000_000;
pub const SBS_OVER_CHARGED_ALARM: u16 = 0x8000;
pub const SBS_TERMINATE_CHARGE_ALARM: u16 = 0x4000;
pub const SBS_OVER_TEMP_ALARM: u16 = 0x1000;
pub const SBS_TERMINATE_DISCHARGE_ALARM: u16 = 0x0800;
pub const SBS_FULLY_CHARGED: u16 = 1 << 5;
pub const SBS_DISCHARGING: u16 = 1 << 6;
pub const SBS_FULLY_DISCHARGED: u16 = 1 << 4;

/// A pack's SBS data, or the charger, whose registers live in `Battery`.
#[derive(Clone, Copy, Debug)]
enum PeerData {
    Pack(BatteryData),
    Charger,
    Pd(usize),
}

impl PeerData {
    fn supports_cmd(&self, cmd: u8) -> bool {
        match self {
            Self::Pack(d) => d.supports_cmd(cmd),
            Self::Charger => Bq25700a::supports(cmd),
            Self::Pd(_) => cmd < 0x80,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct BatteryData {
    battery_mode: u16,
    voltage_mv: u16,
    current_ma: i16,
    remaining_cap: u16,
    /// SBS ChargingCurrent/ChargingVoltage (0x14/0x15) the pack requests
    /// while not full. Pack firmware values, not measured: BT1 uses the
    /// ~2.7 A seen live on a 01AV425; BT0 assumes 0.5 C of 2400 mAh.
    charging_current_ma: u16,
    charging_voltage_mv: u16,
    /// Scenario bits ORed into the reported BatteryStatus only; the plant
    /// and the charge request do not see them.
    status_report_bits: u16,
    /// Scenario overrides of the reported charge request.
    request_override: Option<(u16, u16)>,
    /// Plant state: initial operating point and charge moved since, in mA·ns.
    initial_mv: u16,
    initial_cap: u16,
    moved_mans: i128,
    full_charge_cap: u16,
    battery_status: u16,
    cycle_count: u16,
    design_cap: u16,
    design_voltage_mv: u16,
    serial: u16,
    probe_word: u16,
    mfr_name: &'static [u8],
    device_name: &'static [u8],
    chemistry: &'static [u8],
}

impl BatteryData {
    const fn bt0_default() -> Self {
        Self {
            battery_mode: 0x8001,
            charging_current_ma: 1_200,
            charging_voltage_mv: 12_600,
            status_report_bits: 0,
            request_override: None,
            voltage_mv: 11_400,
            current_ma: 0,
            remaining_cap: 1_800,
            initial_mv: 11_400,
            initial_cap: 1_800,
            moved_mans: 0,
            full_charge_cap: 2_400,
            battery_status: 0x0080 | SBS_DISCHARGING,
            cycle_count: 42,
            design_cap: 2_400,
            design_voltage_mv: 11_400,
            serial: 0x1234,
            probe_word: 0xa55a,
            mfr_name: b"SANYO",
            device_name: b"01AV421",
            chemistry: b"LION",
        }
    }

    const fn bt1_default() -> Self {
        Self {
            battery_mode: 0x8001,
            charging_current_ma: 2_700,
            charging_voltage_mv: 12_600,
            status_report_bits: 0,
            request_override: None,
            voltage_mv: 11_850,
            current_ma: 0,
            remaining_cap: 1_150,
            initial_mv: 11_850,
            initial_cap: 1_150,
            moved_mans: 0,
            full_charge_cap: 2_400,
            battery_status: 0x0080 | SBS_DISCHARGING,
            cycle_count: 119,
            design_cap: 2_400,
            design_voltage_mv: 11_100,
            serial: 0x5678,
            probe_word: 0x5aa5,
            mfr_name: b"LGC",
            device_name: b"01AV425",
            chemistry: b"LION",
        }
    }

    /// Open-circuit voltage at `moved` mA·ns from the initial point: linear
    /// from the initial point to 12.6 V at full and to 9.0 V at empty, so
    /// each fixture's boot voltage holds and the ends stay in 3-cell range.
    fn ocv_at(&self, moved: i128) -> i64 {
        const MAS: i128 = 3_600_000_000_000;
        let init = i128::from(self.initial_mv);
        let (span_mv, span) = if moved >= 0 {
            (
                PACK_FULL_MV - init,
                i128::from(self.full_charge_cap - self.initial_cap) * MAS,
            )
        } else {
            (init - PACK_EMPTY_MV, i128::from(self.initial_cap) * MAS)
        };
        (init + span_mv * moved / span.max(1)) as i64
    }

    fn ocv_mv(&self) -> i64 {
        self.ocv_at(self.moved_mans)
    }

    /// Move charge at the present current for `dt_ns`.
    fn advance(&mut self, dt_ns: u64) {
        let floor = -i128::from(self.initial_cap) * 3_600_000_000_000;
        let ceil =
            (i128::from(self.full_charge_cap) - i128::from(self.initial_cap)) * 3_600_000_000_000;
        self.moved_mans =
            (self.moved_mans + i128::from(self.current_ma) * i128::from(dt_ns)).clamp(floor, ceil);
        let cap = i128::from(self.initial_cap) + self.moved_mans.div_euclid(3_600_000_000_000);
        self.remaining_cap = cap as u16;
        let mut status = self.battery_status & !(SBS_FULLY_CHARGED | SBS_FULLY_DISCHARGED);
        if self.moved_mans == ceil {
            status |= SBS_FULLY_CHARGED;
        }
        if self.moved_mans == floor {
            status |= SBS_FULLY_DISCHARGED;
        }
        self.battery_status = status;
        self.set_current(i32::from(self.current_ma));
    }

    /// Set the pack current (positive charges) and refresh voltage and status.
    fn set_current(&mut self, ma: i32) {
        let clamped = ma.clamp(i32::from(i16::MIN), i32::from(i16::MAX));
        let mv = self.ocv_mv() + i64::from(clamped) * PACK_MOHM / 1000;
        self.voltage_mv = mv.clamp(0, i64::from(u16::MAX)) as u16;
        self.current_ma = clamped as i16;
        self.battery_status &= !SBS_DISCHARGING;
        if clamped <= 0 {
            self.battery_status |= SBS_DISCHARGING;
        }
    }

    /// CC/CV: the programmed current until the terminal voltage would pass
    /// the charger's limit, then only what the headroom over OCV allows.
    /// Charging ends below C/20, as SBS packs report FULLY_CHARGED.
    fn charge_ma(&mut self, programmed: u32, limit_mv: u32) -> i32 {
        if self.full() || programmed == 0 {
            return 0;
        }
        let headroom = (i64::from(limit_mv) - self.ocv_mv()).max(0) * 1000 / PACK_MOHM;
        if headroom < i64::from(programmed) && headroom < i64::from(self.design_cap / 20) {
            self.battery_status |= SBS_FULLY_CHARGED;
            return 0;
        }
        headroom.min(i64::from(programmed)) as i32
    }

    fn full(&self) -> bool {
        self.battery_status & SBS_FULLY_CHARGED != 0
    }

    fn empty(&self) -> bool {
        self.battery_status & SBS_FULLY_DISCHARGED != 0
    }

    fn word(&self, cmd: u8) -> Option<u16> {
        match cmd {
            0x03 => Some(self.battery_mode),
            0x09 => Some(self.voltage_mv),
            0x0a | 0x0b => Some(self.current_ma as u16),
            // SBS 1.1 §5.1.13-14: no charge wanted once full.
            0x14 => Some(match self.request_override {
                Some((ma, _)) => ma,
                None if self.full() => 0,
                None => self.charging_current_ma,
            }),
            0x15 => Some(
                self.request_override
                    .map_or(self.charging_voltage_mv, |(_, mv)| mv),
            ),
            0x0d => Some(
                (u32::from(self.remaining_cap) * 100 / u32::from(self.full_charge_cap.max(1)))
                    as u16,
            ),
            0x0f => Some(self.remaining_cap),
            0x10 => Some(self.full_charge_cap),
            0x16 => Some(self.battery_status | self.status_report_bits),
            0x17 => Some(self.cycle_count),
            0x18 => Some(self.design_cap),
            0x19 => Some(self.design_voltage_mv),
            0x1c => Some(self.serial),
            0x34 => Some(self.probe_word),
            _ => None,
        }
    }

    fn block(&self, cmd: u8) -> Option<&'static [u8]> {
        match cmd {
            0x20 => Some(self.mfr_name),
            0x21 => Some(self.device_name),
            0x22 => Some(self.chemistry),
            _ => None,
        }
    }

    fn supports_cmd(&self, cmd: u8) -> bool {
        self.word(cmd).is_some() || self.block(cmd).is_some()
    }
}

impl Slave for BatteryData {
    fn read_word_data(&mut self, command: u8) -> Option<u16> {
        self.word(command)
    }

    fn read_block_data(&mut self, command: u8) -> Option<Vec<u8>> {
        self.block(command).map(<[u8]>::to_vec)
    }
}

#[derive(Clone, Debug)]
struct SmbusReply(VecDeque<u8>);

impl SmbusReply {
    fn from_word(addr8: u8, cmd: u8, word: u16, corrupt_pec: bool) -> Self {
        let [lo, hi] = word.to_le_bytes();
        let mut crc = [addr8 & 0xfe, cmd, addr8 | 1, lo, hi]
            .into_iter()
            .fold(0u8, crc8_update);
        if corrupt_pec {
            crc ^= 0x01;
        }
        Self(VecDeque::from([lo, hi, crc]))
    }

    fn from_block(addr8: u8, cmd: u8, payload: &[u8], corrupt_pec: bool) -> Self {
        let n = payload.len().min(32);
        let mut crc = [addr8 & 0xfe, cmd, addr8 | 1, n as u8]
            .into_iter()
            .chain(payload[..n].iter().copied())
            .fold(0u8, crc8_update);
        if corrupt_pec {
            crc ^= 0x01;
        }
        let mut out = VecDeque::with_capacity(n + 2);
        out.push_back(n as u8);
        out.extend(payload[..n].iter().copied());
        out.push_back(crc);
        Self(out)
    }

    /// Bytes as the peer sends them, without PEC (TPS65988 reads).
    fn raw(data: &[u8]) -> Self {
        Self(VecDeque::from(data.to_vec()))
    }

    fn pop(&mut self) -> u8 {
        self.0.pop_front().unwrap_or(0xff)
    }
}

#[derive(Clone, Copy, Debug)]
struct BatteryPeer {
    slot: BatterySlot,
    present: bool,
    stalled: bool,
    data: PeerData,
    unmodeled_writes: u64,
    /// Scenario fault: every reply carries a wrong PEC.
    corrupt_pec: bool,
}

impl BatteryPeer {
    const fn new(slot: BatterySlot, data: PeerData) -> Self {
        Self {
            slot,
            present: true,
            stalled: false,
            data,
            unmodeled_writes: 0,
            corrupt_pec: false,
        }
    }

    /// SMBus write word via `femu_smbus::Slave`. Packs accept no writes in this model.
    fn write_word(&mut self, charger: &mut Bq25700a, cmd: u8, word: u16, now_ns: u64) -> bool {
        match &mut self.data {
            PeerData::Charger => {
                charger.set_now(now_ns);
                charger.write_word_data(cmd, word)
            }
            PeerData::Pd(_) => false,
            // Pack writes are not modeled. Count them rather than answer
            // with a made-up NACK being taken for pack behavior.
            PeerData::Pack(_) => {
                self.unmodeled_writes += 1;
                false
            }
        }
    }

    fn matches(&self, port: u8, addr8: u8) -> bool {
        self.slot.port() == port && self.slot.addr8() == (addr8 & 0xfe)
    }

    fn take_corrupt_pec(&mut self) -> bool {
        self.corrupt_pec
    }

    fn prepare_read(&mut self, dev: Devices<'_>, cmd: u8) -> Option<SmbusReply> {
        let addr8 = self.slot.addr8();
        let (word, block) = match &mut self.data {
            PeerData::Pack(d) => (d.read_word_data(cmd), d.read_block_data(cmd)),
            PeerData::Charger => {
                dev.charger.set_readings(dev.readings);
                (dev.charger.read_word_data(cmd), None)
            }
            PeerData::Pd(port) => {
                return Some(SmbusReply::raw(&dev.pd.read(*port, cmd, dev.now_ns)));
            }
        };
        if let Some(word) = word {
            let corrupt = self.take_corrupt_pec();
            Some(SmbusReply::from_word(addr8, cmd, word, corrupt))
        } else if let Some(block) = block {
            let corrupt = self.take_corrupt_pec();
            Some(SmbusReply::from_block(addr8, cmd, &block, corrupt))
        } else {
            None
        }
    }
}

/// What a peer read may look at.
struct Devices<'a> {
    charger: &'a mut Bq25700a,
    pd: &'a mut Tps65988,
    readings: Readings,
    now_ns: u64,
}

/// Longest TPS65988 write: register, count and 64 data bytes.
const MAX_WRITE_BYTES: usize = 66;

#[derive(Clone, Debug)]
struct PeerSession {
    port: u8,
    addr8: u8,
    cmd: Option<u8>,
    reply: Option<SmbusReply>,
    /// Data bytes written after the command byte.
    written: [u8; MAX_WRITE_BYTES],
    written_len: u8,
}

impl PeerSession {
    const fn new(port: u8, addr8: u8) -> Self {
        Self {
            port,
            addr8: addr8 & 0xfe,
            cmd: None,
            reply: None,
            written: [0; MAX_WRITE_BYTES],
            written_len: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PioTxKind {
    StartAddr,
    WriteData,
    RestartReadAddr,
}

#[derive(Clone, Debug)]
enum BusState {
    Idle,
    PioTxInFlight {
        deadline_ns: u64,
        session: PeerSession,
        byte: u8,
        kind: PioTxKind,
    },
    PioWaitGuest {
        session: PeerSession,
        nacked: bool,
        pending_restart: bool,
    },
    PioRxInFlight {
        deadline_ns: u64,
        session: PeerSession,
        ack_byte: bool,
    },
    DmaTxInFlight {
        deadline_ns: u64,
        dma_ch: usize,
        cmd: MasterCmd,
        /// Session a write without START0 continues.
        open: Option<PeerSession>,
    },
    DmaSessionOpen {
        session: PeerSession,
    },
    DmaRxInFlight {
        deadline_ns: u64,
        dma_ch: usize,
        cmd: MasterCmd,
        session: Option<PeerSession>,
    },
}

#[derive(Clone, Debug)]
struct SmbusController {
    ctrl: SmbusControl,
    own_addr: u16,
    data_reg: u8,
    mcmd: MasterCmd,
    scmd: u32,
    pec: u8,
    data_timing2: u8,
    compl: u32,
    idle_scaling: u32,
    cfg: SmbusConfig,
    busclk: u16,
    timeout_ctrl: u8,
    data_timing: u32,
    timeout_scaling: u32,
    slave_tx_buf: u8,
    slave_rx_buf: u8,
    master_tx_buf: u8,
    master_rx_buf: u8,
    wake_status: u32,
    wake_enable: u32,
    bus: BusState,
}

impl Default for SmbusController {
    fn default() -> Self {
        Self {
            ctrl: SmbusControl::default(),
            own_addr: 0,
            data_reg: 0,
            mcmd: MasterCmd::default(),
            scmd: 0,
            pec: 0,
            data_timing2: 0,
            compl: 0,
            idle_scaling: 0,
            cfg: SmbusConfig::default(),
            busclk: 0,
            timeout_ctrl: 0,
            data_timing: 0,
            timeout_scaling: 0,
            slave_tx_buf: 0,
            slave_rx_buf: 0,
            master_tx_buf: 0,
            master_rx_buf: 0,
            wake_status: 0,
            wake_enable: 0,
            bus: BusState::Idle,
        }
    }
}

impl SmbusController {
    const fn master_tx_ahb(ctl: usize) -> u32 {
        SMB_BASE + (ctl as u32) * SMB_STRIDE + 0x50
    }

    const fn master_rx_ahb(ctl: usize) -> u32 {
        SMB_BASE + (ctl as u32) * SMB_STRIDE + 0x54
    }

    fn status_byte(&self) -> u8 {
        match self.bus {
            BusState::Idle => STS_PIN | STS_NBB,
            BusState::PioTxInFlight { .. }
            | BusState::PioRxInFlight { .. }
            | BusState::DmaTxInFlight { .. }
            | BusState::DmaRxInFlight { .. }
            | BusState::DmaSessionOpen { .. } => STS_PIN,
            BusState::PioWaitGuest { nacked, .. } => {
                if nacked {
                    STS_LRB
                } else {
                    0
                }
            }
        }
    }

    fn is_dma_in_flight(&self) -> bool {
        matches!(
            self.bus,
            BusState::DmaTxInFlight { .. } | BusState::DmaRxInFlight { .. }
        )
    }

    fn cancel_bus(&mut self) {
        self.bus = BusState::Idle;
        self.mcmd = self.mcmd.cleared_active();
    }

    fn soft_reset(&mut self) {
        self.cancel_bus();
        self.compl = 0;
        self.pec = 0;
        self.scmd = 0;
    }
}

/// MEC1653 SMBus controllers, 10-channel DMA controller, and dual T480 Smart Battery peers.
pub struct Battery {
    smb: [SmbusController; SMB_COUNT],
    dma: [DmaChannel; DMA_COUNT],
    peers: [BatteryPeer; 5],
    charger: Bq25700a,
    pd: Tps65988,
    readings: Readings,
    /// SMB00, SMB07, SMB02 and SMB05 pads routed to their controllers.
    muxed: [bool; 4],
    /// Supply seen by the plant: AC present, ThinkEngine `0x101` path byte.
    ac: bool,
    path: u8,
    load_ma: u32,
    plant_ns: u64,
    /// Time without AC and with no connected pack: discharge source unknown.
    unexplained_ns: u64,
    delay_ns: u64,
    now_ns: u64,
    pending_irqs: u32,
}

impl Default for Battery {
    fn default() -> Self {
        Self::new()
    }
}

impl Battery {
    /// Cancel controller and DMA work, preserving the external packs and bus timing.
    pub(crate) fn warm_reset(&mut self, now_ns: u64) {
        for c in &mut self.smb {
            *c = SmbusController::default();
        }
        self.dma.fill(DmaChannel::default());
        self.pending_irqs = 0;
        self.now_ns = now_ns;
    }

    pub fn new() -> Self {
        Self {
            smb: std::array::from_fn(|_| SmbusController::default()),
            dma: [DmaChannel::default(); DMA_COUNT],
            muxed: [true; 4],
            peers: [
                BatteryPeer::new(BatterySlot::Bt0, PeerData::Pack(BatteryData::bt0_default())),
                BatteryPeer::new(BatterySlot::Bt1, PeerData::Pack(BatteryData::bt1_default())),
                BatteryPeer::new(BatterySlot::Charger, PeerData::Charger),
                BatteryPeer::new(BatterySlot::Pd(0), PeerData::Pd(0)),
                BatteryPeer::new(BatterySlot::Pd(1), PeerData::Pd(1)),
            ],
            charger: Bq25700a::default(),
            pd: Tps65988::default(),
            readings: Readings::default(),
            ac: true,
            path: 0,
            load_ma: 1_000,
            plant_ns: 0,
            unexplained_ns: 0,
            delay_ns: DEFAULT_DELAY_NS,
            now_ns: 0,
            pending_irqs: 0,
        }
    }

    /// Read an SMBus (`0xf01800..=0xf019ff`) or DMA (`0xf02400..=0xf0253f`) register.
    /// Returns `None` for unowned addresses, unmapped offsets, or mismatched widths.
    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        match decode_mmio(addr, size)? {
            MmioTarget::Smbus { ctl, reg } => Some(self.read_smb(ctl, reg)),
            MmioTarget::Dma { ch, reg } => Some(self.read_dma(ch, reg)),
        }
    }

    /// Write an SMBus (`0xf01800..=0xf019ff`) or DMA (`0xf02400..=0xf0253f`) register.
    /// Returns `false` for unowned addresses, read-only registers, invalid widths, or illegal DMA states.
    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        let Some(target) = decode_mmio(addr, size) else {
            return false;
        };
        match target {
            MmioTarget::Smbus { ctl, reg } => self.write_smb(ctl, reg, value),
            MmioTarget::Dma { ch, reg } => self.write_dma(ch, reg, value),
        }
    }

    pub fn enable_history(&mut self) {
        self.charger.enable_history();
        self.pd.enable_history();
    }

    /// Advance simulated virtual time and complete any due PIO or DMA transfers.
    /// `sram` maps EC SRAM starting at `0x800000` (length 16 KiB).
    pub fn tick(&mut self, now_ns: u64, sram: &mut [u8]) {
        if now_ns < self.now_ns {
            return;
        }
        self.now_ns = now_ns;
        // The plant integrates exactly between calls, so coarse steps only
        // delay what an SMBus read can see, by under a millisecond.
        if now_ns.saturating_sub(self.plant_ns) >= PLANT_STEP_NS {
            self.run_plant(now_ns);
        }
        for ctl in 0..SMB_COUNT {
            self.tick_smb(ctl, now_ns, sram);
        }
    }

    /// Drain pending GIRQ12 edge interrupt bits for SMBus controllers 0..3.
    pub fn take_irqs(&mut self) -> u32 {
        std::mem::take(&mut self.pending_irqs)
    }

    /// Stall or release a battery slot (`0` = BT0/SMB00, `1` = BT1/SMB07).
    /// A stalled peer holds transfers incomplete without issuing interrupts.
    pub fn set_stalled(&mut self, slot: usize, stalled: bool) {
        if let Some(peer) = self.peers.get_mut(slot) {
            peer.stalled = stalled;
        }
    }

    /// Insert or remove a battery slot (`0` = BT0/SMB00, `1` = BT1/SMB07).
    /// Takes effect on the next bus phase, including mid-transfer hot removal.
    pub fn set_present(&mut self, slot: usize, present: bool) {
        if let Some(peer) = self.peers.get_mut(slot) {
            peer.present = present;
        }
    }

    /// Configure the per-phase virtual transaction delay in nanoseconds.
    pub fn set_delay(&mut self, ns: u64) {
        self.delay_ns = ns;
    }

    /// Board supply for the plant: adapter presence and the ThinkEngine
    /// `0x101` power-path byte.
    pub(crate) fn set_supply(&mut self, ac: bool, path: u8) {
        if (ac, path) != (self.ac, self.path) {
            // Close the interval under the old supply first.
            self.run_plant(self.now_ns);
            self.ac = ac;
            self.path = path;
            self.run_plant(self.now_ns);
        }
    }

    /// System load drawn from the connected pack without AC, in mA.
    /// Clamped to `i16::MAX` so SBS signed current cannot wrap positive.
    pub fn set_load(&mut self, ma: u32) {
        self.load_ma = ma.min(i16::MAX as u32);
    }

    /// Pack state `(remaining mAh, mV, mA)` for checks.
    pub fn pack(&self, slot: usize) -> Option<(u16, u16, i16)> {
        match self.peers.get(slot)?.data {
            PeerData::Pack(d) => Some((d.remaining_cap, d.voltage_mv, d.current_ma)),
            PeerData::Charger | PeerData::Pd(_) => None,
        }
    }

    /// Restart a pack's plant at `remaining_mah`, keeping its other data.
    /// Voltage stays linear around the pack's original operating point.
    pub fn set_remaining(&mut self, slot: usize, remaining_mah: u16) {
        self.run_plant(self.now_ns);
        if let Some(PeerData::Pack(d)) = self.peers.get_mut(slot).map(|p| &mut p.data) {
            let remaining_mah = remaining_mah.min(d.full_charge_cap);
            let moved = (i128::from(remaining_mah) - i128::from(d.initial_cap)) * 3_600_000_000_000;
            d.initial_mv = d.ocv_at(moved) as u16;
            d.initial_cap = remaining_mah;
            d.moved_mans = 0;
            d.battery_status &= !(SBS_FULLY_CHARGED | SBS_FULLY_DISCHARGED);
            if d.initial_cap == d.full_charge_cap {
                d.battery_status |= SBS_FULLY_CHARGED;
            }
            if d.initial_cap == 0 {
                d.battery_status |= SBS_FULLY_DISCHARGED;
            }
            d.remaining_cap = d.initial_cap;
            d.set_current(0);
        }
    }

    /// Report extra BatteryStatus bits (alarms, FULLY_CHARGED) without
    /// changing the plant. 0 clears.
    pub fn set_status_report(&mut self, slot: usize, bits: u16) {
        if let Some(PeerData::Pack(d)) = self.peers.get_mut(slot).map(|p| &mut p.data) {
            d.status_report_bits = bits;
        }
    }

    /// Report this ChargingCurrent/ChargingVoltage instead of the plant's.
    pub fn set_request(&mut self, slot: usize, request: Option<(u16, u16)>) {
        if let Some(PeerData::Pack(d)) = self.peers.get_mut(slot).map(|p| &mut p.data) {
            d.request_override = request;
        }
    }

    /// Corrupt the PEC of every reply from `slot`.
    pub fn set_corrupt_pec(&mut self, slot: usize, on: bool) {
        if let Some(peer) = self.peers.get_mut(slot) {
            peer.corrupt_pec = on;
        }
    }

    /// Charger registers and history, for checks.
    pub fn charger(&self) -> ChargerView {
        self.charger.view()
    }

    /// SMBus write words sent to a pack, which this model does not handle.
    pub fn unmodeled_pack_writes(&self) -> u64 {
        self.peers.iter().map(|p| p.unmodeled_writes).sum()
    }

    /// Nanoseconds the machine ran on battery with no pack connected.
    pub fn unexplained_ns(&self) -> u64 {
        self.unexplained_ns
    }

    /// Advance the packs to `now_ns`, splitting at the charger watchdog
    /// deadline so the result does not depend on the caller's tick size.
    fn run_plant(&mut self, now_ns: u64) {
        let charger = &mut self.charger;
        loop {
            let next = charger
                .watchdog_deadline()
                .filter(|&d| d > self.plant_ns)
                .map_or(now_ns, |d| d.min(now_ns));
            let dt = next.saturating_sub(self.plant_ns);
            // Exactly one of 0x101 bits 0 (BT0) and 2 (BT1) names the pack;
            // neither or both is no known path.
            let path = match self.path & 0x05 {
                0x01 => Some(0),
                0x04 => Some(1),
                _ => None,
            };
            let supplying = path.is_some_and(|slot| {
                self.peers[slot].present
                    && matches!(self.peers[slot].data, PeerData::Pack(ref d) if !d.empty())
            });
            for peer in self.peers.iter_mut().take(2) {
                if let PeerData::Pack(ref mut d) = peer.data
                    && d.current_ma != 0
                {
                    d.advance(dt);
                }
            }
            if !self.ac && !supplying {
                self.unexplained_ns += dt;
            }
            self.plant_ns = next;
            charger.tick(next, self.ac);
            let mut readings = Readings::default();
            for slot in 0..2 {
                let on = self.peers[slot].present && path == Some(slot);
                let PeerData::Pack(ref mut d) = self.peers[slot].data else {
                    continue;
                };
                let ma = match (on, self.ac) {
                    (true, true) => d.charge_ma(charger.charge_ma(), charger.max_charge_mv()),
                    (true, false) if !d.empty() => -(self.load_ma as i32),
                    _ => 0,
                };
                if ma != i32::from(d.current_ma) {
                    d.set_current(ma);
                }
                if on {
                    readings = Readings {
                        battery_mv: u32::from(d.voltage_mv),
                        battery_ma: ma,
                    };
                }
            }
            self.readings = readings;
            if next == now_ns {
                return;
            }
        }
    }

    pub(crate) fn set_mux(&mut self, muxed: [bool; 4]) {
        self.muxed = muxed;
    }

    pub fn pd(&mut self) -> &mut Tps65988 {
        &mut self.pd
    }

    fn find_peer_index(&self, port: u8, addr8: u8) -> Option<usize> {
        self.peers
            .iter()
            .position(|peer| peer.matches(port, addr8))
            .filter(|&i| self.muxed[self.peers[i].slot.mux()])
    }

    /// Hand a finished TPS65988 register write to the controller model.
    fn commit_pd_write(&mut self, session: &PeerSession) {
        let Some(idx) = self.find_peer_index(session.port, session.addr8) else {
            return;
        };
        if let (PeerData::Pd(port), Some(reg)) = (self.peers[idx].data, session.cmd)
            && session.written_len > 0
        {
            let n = usize::from(session.written_len);
            self.pd.write(port, reg, &session.written[..n], self.now_ns);
        }
    }

    fn peer_is_stalled(&self, port: u8, addr8: u8) -> bool {
        self.find_peer_index(port, addr8)
            .is_some_and(|idx| self.peers[idx].stalled)
    }

    fn find_running_dma_channel(&self, device: u8) -> Option<usize> {
        self.dma
            .iter()
            .position(|ch| ch.activate && ch.is_running() && ch.device == device)
    }

    fn read_smb(&mut self, ctl: usize, reg: SmbusReg) -> u32 {
        let c = &mut self.smb[ctl];
        match reg {
            SmbusReg::CtrlStatus => u32::from(c.status_byte()),
            SmbusReg::OwnAddr => u32::from(c.own_addr),
            SmbusReg::Data => {
                let val = c.data_reg;
                if matches!(c.bus, BusState::PioWaitGuest { nacked: false, .. }) {
                    let BusState::PioWaitGuest { session, .. } =
                        std::mem::replace(&mut c.bus, BusState::Idle)
                    else {
                        unreachable!()
                    };
                    let deadline_ns = self.now_ns.saturating_add(self.delay_ns);
                    let ack_byte = c.ctrl.ack();
                    c.bus = BusState::PioRxInFlight {
                        deadline_ns,
                        session,
                        ack_byte,
                    };
                }
                u32::from(val)
            }
            SmbusReg::MasterCmd => c.mcmd.raw(),
            SmbusReg::SlaveCmd => c.scmd,
            SmbusReg::Pec => u32::from(c.pec),
            SmbusReg::DataTiming2 => u32::from(c.data_timing2),
            SmbusReg::Completion => c.compl,
            SmbusReg::IdleScaling => c.idle_scaling,
            SmbusReg::Config => c.cfg.raw(),
            SmbusReg::BusClock => u32::from(c.busclk),
            SmbusReg::BlockId => 0x00,
            SmbusReg::Revision => 0x00,
            SmbusReg::TimeoutCtrl => u32::from(c.timeout_ctrl),
            SmbusReg::DataTiming => c.data_timing,
            SmbusReg::TimeoutScaling => c.timeout_scaling,
            SmbusReg::SlaveTxBuf => u32::from(c.slave_tx_buf),
            SmbusReg::SlaveRxBuf => u32::from(c.slave_rx_buf),
            SmbusReg::MasterTxBuf => u32::from(c.master_tx_buf),
            SmbusReg::MasterRxBuf => u32::from(c.master_rx_buf),
            SmbusReg::WakeStatus => c.wake_status,
            SmbusReg::WakeEnable => c.wake_enable,
        }
    }

    fn write_smb(&mut self, ctl: usize, reg: SmbusReg, value: u32) -> bool {
        match reg {
            SmbusReg::CtrlStatus => {
                let ctrl = SmbusControl::new(value as u8);
                if !ctrl.eso() || ctrl.stop() {
                    if let BusState::PioWaitGuest {
                        session,
                        nacked: false,
                        ..
                    } = &self.smb[ctl].bus
                    {
                        let session = session.clone();
                        self.commit_pd_write(&session);
                    }
                    self.terminate_smb_dma(ctl);
                    let c = &mut self.smb[ctl];
                    c.ctrl = ctrl;
                    // Preserve `data_reg` so STOP_LAST can read the final received byte afterward.
                    c.cancel_bus();
                } else {
                    let c = &mut self.smb[ctl];
                    c.ctrl = ctrl;
                    if ctrl.start() {
                        match c.bus {
                            BusState::Idle => {
                                if c.cfg.enabled() {
                                    let byte = c.data_reg;
                                    let port = c.cfg.port();
                                    c.pec = crc8_update(0, byte);
                                    let deadline_ns = self.now_ns.saturating_add(self.delay_ns);
                                    c.bus = BusState::PioTxInFlight {
                                        deadline_ns,
                                        session: PeerSession::new(port, byte),
                                        byte,
                                        kind: PioTxKind::StartAddr,
                                    };
                                }
                            }
                            BusState::PioWaitGuest {
                                ref mut pending_restart,
                                ..
                            } => {
                                *pending_restart = true;
                            }
                            _ => {}
                        }
                    }
                }
                true
            }
            SmbusReg::OwnAddr => {
                self.smb[ctl].own_addr = value as u16;
                true
            }
            SmbusReg::Data => {
                let byte = value as u8;
                let c = &mut self.smb[ctl];
                c.data_reg = byte;
                if matches!(c.bus, BusState::PioWaitGuest { nacked: false, .. }) {
                    let BusState::PioWaitGuest {
                        session,
                        pending_restart,
                        ..
                    } = std::mem::replace(&mut c.bus, BusState::Idle)
                    else {
                        unreachable!()
                    };
                    c.pec = crc8_update(c.pec, byte);
                    let deadline_ns = self.now_ns.saturating_add(self.delay_ns);
                    let kind = if pending_restart {
                        PioTxKind::RestartReadAddr
                    } else {
                        PioTxKind::WriteData
                    };
                    c.bus = BusState::PioTxInFlight {
                        deadline_ns,
                        session,
                        byte,
                        kind,
                    };
                }
                true
            }
            SmbusReg::MasterCmd => self.write_smb_mcmd(ctl, MasterCmd::new(value)),
            SmbusReg::SlaveCmd => {
                self.smb[ctl].scmd = value;
                true
            }
            SmbusReg::Pec => {
                self.smb[ctl].pec = value as u8;
                true
            }
            SmbusReg::DataTiming2 => {
                self.smb[ctl].data_timing2 = value as u8;
                true
            }
            SmbusReg::Completion => {
                self.smb[ctl].compl &= !value;
                true
            }
            SmbusReg::IdleScaling => {
                self.smb[ctl].idle_scaling = value;
                true
            }
            SmbusReg::Config => {
                let cfg = SmbusConfig::new(value);
                self.smb[ctl].cfg = cfg;
                if cfg.reset() {
                    self.terminate_smb_dma(ctl);
                    self.smb[ctl].soft_reset();
                } else if !cfg.enabled() {
                    self.terminate_smb_dma(ctl);
                    self.smb[ctl].cancel_bus();
                }
                true
            }
            SmbusReg::BusClock => {
                self.smb[ctl].busclk = value as u16;
                true
            }
            SmbusReg::BlockId
            | SmbusReg::Revision
            | SmbusReg::SlaveRxBuf
            | SmbusReg::MasterRxBuf => false,
            SmbusReg::TimeoutCtrl => {
                self.smb[ctl].timeout_ctrl = value as u8;
                true
            }
            SmbusReg::DataTiming => {
                self.smb[ctl].data_timing = value;
                true
            }
            SmbusReg::TimeoutScaling => {
                self.smb[ctl].timeout_scaling = value;
                true
            }
            SmbusReg::SlaveTxBuf => {
                self.smb[ctl].slave_tx_buf = value as u8;
                true
            }
            SmbusReg::MasterTxBuf => {
                self.smb[ctl].master_tx_buf = value as u8;
                true
            }
            SmbusReg::WakeStatus => {
                self.smb[ctl].wake_status &= !value;
                true
            }
            SmbusReg::WakeEnable => {
                self.smb[ctl].wake_enable = value;
                true
            }
        }
    }

    fn write_smb_mcmd(&mut self, ctl: usize, cmd: MasterCmd) -> bool {
        if !cmd.run() {
            self.terminate_smb_dma(ctl);
            let c = &mut self.smb[ctl];
            c.mcmd = cmd;
            // Clearing MRUN aborts a running phase. Between phases the bus
            // stays held, so the next phase can be set up with MRUN clear
            // (stock's TPS65988 writes do this).
            if c.is_dma_in_flight() {
                c.cancel_bus();
            }
            return true;
        }
        if !cmd.proceed() {
            self.smb[ctl].mcmd = cmd;
            return true;
        }

        let cfg = self.smb[ctl].cfg;
        if !cfg.enabled() || !cfg.network_layer_enabled() || self.smb[ctl].is_dma_in_flight() {
            return false;
        }

        let wr_cnt = cmd.wr_cnt();
        let rd_cnt = cmd.rd_cnt();
        match (wr_cnt, rd_cnt) {
            (1..=u8::MAX, 0) => {
                let dev = SMB_MASTER_DMA_DEV[ctl];
                let Some(ch) = self.find_running_dma_channel(dev) else {
                    return false;
                };
                if !self.dma[ch].validate_transfer(
                    DmaDirection::TxFromSram,
                    SmbusController::master_tx_ahb(ctl),
                    wr_cnt,
                ) {
                    return false;
                }
                let open = match std::mem::replace(&mut self.smb[ctl].bus, BusState::Idle) {
                    BusState::DmaSessionOpen { session } => Some(session),
                    _ => None,
                };
                let deadline_ns = self.now_ns.saturating_add(self.delay_ns);
                self.smb[ctl].mcmd = cmd;
                self.smb[ctl].bus = BusState::DmaTxInFlight {
                    deadline_ns,
                    dma_ch: ch,
                    cmd,
                    open,
                };
                true
            }
            (0, 1..=u8::MAX) => {
                let dev = SMB_MASTER_DMA_DEV[ctl];
                let Some(ch) = self.find_running_dma_channel(dev) else {
                    return false;
                };
                if !self.dma[ch].validate_transfer(
                    DmaDirection::RxToSram,
                    SmbusController::master_rx_ahb(ctl),
                    rd_cnt,
                ) {
                    return false;
                }
                let session = match std::mem::replace(&mut self.smb[ctl].bus, BusState::Idle) {
                    BusState::DmaSessionOpen { session } => Some(session),
                    BusState::Idle => None,
                    other => {
                        self.smb[ctl].bus = other;
                        return false;
                    }
                };
                let deadline_ns = self.now_ns.saturating_add(self.delay_ns);
                self.smb[ctl].mcmd = cmd;
                self.smb[ctl].bus = BusState::DmaRxInFlight {
                    deadline_ns,
                    dma_ch: ch,
                    cmd,
                    session,
                };
                true
            }
            (0, 0) if cmd.stop() => {
                if let BusState::DmaSessionOpen { session } =
                    std::mem::replace(&mut self.smb[ctl].bus, BusState::Idle)
                {
                    self.commit_pd_write(&session);
                }
                self.smb[ctl].cancel_bus();
                self.smb[ctl].compl |= COMPL_MDONE;
                if cfg.master_irq_enabled() {
                    self.pending_irqs |= SMB_GIRQ12_BIT[ctl];
                }
                true
            }
            _ => false,
        }
    }

    fn read_dma(&self, ch: usize, reg: DmaReg) -> u32 {
        let d = &self.dma[ch];
        match reg {
            DmaReg::Control => u32::from(d.ctrl_value()),
            DmaReg::DmiEnd => u32::from(d.dmi_end),
            DmaReg::DmiStart => u32::from(d.dmi_start),
            DmaReg::AhbAddr => d.ahb_addr,
            DmaReg::Activate => u32::from(d.activate),
        }
    }

    fn write_dma(&mut self, ch: usize, reg: DmaReg, value: u32) -> bool {
        match reg {
            DmaReg::Control => {
                let reg = LocalRegisterCopy::<u16, DMA_CTRL::Register>::new(value as u16);
                let want_run = reg.is_set(DMA_CTRL::RUN);
                let want_dir = if reg.is_set(DMA_CTRL::DIR) {
                    DmaDirection::TxFromSram
                } else {
                    DmaDirection::RxToSram
                };
                let want_dev = u8::try_from(reg.read(DMA_CTRL::DEV)).expect("4-bit device");

                if self.dma[ch].is_running() {
                    if !want_run {
                        self.dma[ch].state = DmaState::Idle;
                        self.cancel_dma_channel_transfers(ch);
                        return true;
                    }
                    return self.dma[ch].dir == want_dir && self.dma[ch].device == want_dev;
                }

                self.dma[ch].dir = want_dir;
                self.dma[ch].device = want_dev;
                self.dma[ch].state = if want_run {
                    DmaState::Running
                } else {
                    DmaState::Idle
                };
                true
            }
            DmaReg::DmiEnd => {
                if self.dma[ch].is_running() {
                    return false;
                }
                self.dma[ch].dmi_end = value as u16;
                true
            }
            DmaReg::DmiStart => {
                if self.dma[ch].is_running() {
                    return false;
                }
                self.dma[ch].dmi_start = value as u16;
                true
            }
            DmaReg::AhbAddr => {
                if self.dma[ch].is_running() {
                    return false;
                }
                self.dma[ch].ahb_addr = value & 0x00ff_ffff;
                true
            }
            DmaReg::Activate => {
                if self.dma[ch].is_running() {
                    return false;
                }
                self.dma[ch].activate = (value & 1) != 0;
                true
            }
        }
    }

    fn terminate_smb_dma(&mut self, ctl: usize) {
        let active_ch = match self.smb[ctl].bus {
            BusState::DmaTxInFlight { dma_ch, .. } | BusState::DmaRxInFlight { dma_ch, .. } => {
                Some(dma_ch)
            }
            _ => None,
        };
        if let Some(ch) = active_ch
            && self.dma[ch].is_running()
        {
            self.dma[ch].complete(DmaCompletion::Terminated);
        }
    }

    fn cancel_dma_channel_transfers(&mut self, dma_ch: usize) {
        for c in &mut self.smb {
            let matches_ch = matches!(
                c.bus,
                BusState::DmaTxInFlight { dma_ch: active, .. }
                    | BusState::DmaRxInFlight { dma_ch: active, .. }
                    if active == dma_ch
            );
            if matches_ch {
                c.cancel_bus();
            }
        }
    }

    fn tick_smb(&mut self, ctl: usize, now_ns: u64, sram: &mut [u8]) {
        match &self.smb[ctl].bus {
            BusState::Idle | BusState::PioWaitGuest { .. } | BusState::DmaSessionOpen { .. } => {
                return;
            }
            BusState::PioTxInFlight {
                deadline_ns,
                session,
                ..
            } => {
                if now_ns < *deadline_ns || self.peer_is_stalled(session.port, session.addr8) {
                    return;
                }
            }
            BusState::PioRxInFlight {
                deadline_ns,
                session,
                ..
            } => {
                if now_ns < *deadline_ns || self.peer_is_stalled(session.port, session.addr8) {
                    return;
                }
            }
            BusState::DmaTxInFlight { deadline_ns, .. }
            | BusState::DmaRxInFlight { deadline_ns, .. } => {
                if now_ns < *deadline_ns {
                    return;
                }
            }
        }
        if self.plant_ns < now_ns {
            self.run_plant(now_ns);
        }
        match std::mem::replace(&mut self.smb[ctl].bus, BusState::Idle) {
            BusState::Idle | BusState::PioWaitGuest { .. } | BusState::DmaSessionOpen { .. } => {
                unreachable!()
            }
            BusState::PioTxInFlight {
                mut session,
                byte,
                kind,
                ..
            } => {
                let nacked = match kind {
                    PioTxKind::StartAddr => {
                        if let Some(idx) = self.find_peer_index(session.port, session.addr8) {
                            if self.peers[idx].present {
                                if (byte & 1) != 0 {
                                    // Direct read address without preceding write command.
                                    if let Some(cmd) = session.cmd {
                                        let dev = Devices {
                                            charger: &mut self.charger,
                                            pd: &mut self.pd,
                                            readings: self.readings,
                                            now_ns,
                                        };
                                        session.reply = self.peers[idx].prepare_read(dev, cmd);
                                    }
                                }
                                false
                            } else {
                                true
                            }
                        } else {
                            true
                        }
                    }
                    PioTxKind::WriteData => {
                        if let Some(idx) = self.find_peer_index(session.port, session.addr8) {
                            if !self.peers[idx].present {
                                true
                            } else if let (PeerData::Pd(_), Some(_)) =
                                (self.peers[idx].data, session.cmd)
                            {
                                let n = usize::from(session.written_len);
                                if n < MAX_WRITE_BYTES {
                                    session.written[n] = byte;
                                    session.written_len += 1;
                                    false
                                } else {
                                    true
                                }
                            } else if let Some(cmd) = session.cmd {
                                let n = usize::from(session.written_len);
                                if n >= 2 {
                                    true
                                } else {
                                    session.written[n] = byte;
                                    session.written_len += 1;
                                    n == 1
                                        && !self.peers[idx].write_word(
                                            &mut self.charger,
                                            cmd,
                                            u16::from_le_bytes([
                                                session.written[0],
                                                session.written[1],
                                            ]),
                                            now_ns,
                                        )
                                }
                            } else {
                                session.cmd = Some(byte);
                                !self.peers[idx].data.supports_cmd(byte)
                            }
                        } else {
                            true
                        }
                    }
                    PioTxKind::RestartReadAddr => {
                        if (byte & 1) == 0 || (byte & 0xfe) != session.addr8 {
                            true
                        } else if let Some(idx) = self.find_peer_index(session.port, session.addr8)
                        {
                            if !self.peers[idx].present {
                                true
                            } else {
                                if let Some(cmd) = session.cmd {
                                    let dev = Devices {
                                        charger: &mut self.charger,
                                        pd: &mut self.pd,
                                        readings: self.readings,
                                        now_ns,
                                    };
                                    session.reply = self.peers[idx].prepare_read(dev, cmd);
                                }
                                session.reply.is_none()
                            }
                        } else {
                            true
                        }
                    }
                };
                let c = &mut self.smb[ctl];
                c.bus = BusState::PioWaitGuest {
                    session,
                    nacked,
                    pending_restart: false,
                };
                if c.ctrl.eni() && c.cfg.enabled() {
                    self.pending_irqs |= SMB_GIRQ12_BIT[ctl];
                }
            }
            BusState::PioRxInFlight {
                mut session,
                ack_byte,
                ..
            } => {
                let present = self
                    .find_peer_index(session.port, session.addr8)
                    .is_some_and(|idx| self.peers[idx].present);
                let byte = if present {
                    session.reply.as_mut().map_or(0xff, SmbusReply::pop)
                } else {
                    0xff
                };
                if !ack_byte {
                    // Master NACKed this byte on the wire, ending the peer's read stream.
                    session.reply = None;
                }
                let c = &mut self.smb[ctl];
                c.data_reg = byte;
                c.master_rx_buf = byte;
                c.pec = crc8_update(c.pec, byte);
                c.bus = BusState::PioWaitGuest {
                    session,
                    nacked: false,
                    pending_restart: false,
                };
                if c.ctrl.eni() && c.cfg.enabled() {
                    self.pending_irqs |= SMB_GIRQ12_BIT[ctl];
                }
            }
            BusState::DmaTxInFlight {
                dma_ch, cmd, open, ..
            } => {
                self.complete_dma_tx(ctl, dma_ch, cmd, open, sram);
            }
            BusState::DmaRxInFlight {
                dma_ch,
                cmd,
                session,
                ..
            } => {
                self.complete_dma_rx(ctl, dma_ch, cmd, session, sram);
            }
        }
    }

    fn complete_dma_tx(
        &mut self,
        ctl: usize,
        dma_ch: usize,
        cmd: MasterCmd,
        open: Option<PeerSession>,
        sram: &[u8],
    ) {
        let count = usize::from(cmd.wr_cnt());
        let start = usize::from(self.dma[dma_ch].dmi_start);
        let Some(tx) = sram.get(start..start.saturating_add(count)) else {
            self.dma[dma_ch].complete(DmaCompletion::BusError);
            self.finish_dma_phase(ctl, COMPL_MDONE | COMPL_MNAKX, BusState::Idle);
            return;
        };

        let port = self.smb[ctl].cfg.port();
        let addr8 = if cmd.start0() {
            tx[0] & 0xfe
        } else {
            open.as_ref().map_or(0, |s| s.addr8)
        };
        if self.peer_is_stalled(port, addr8) {
            self.smb[ctl].bus = BusState::DmaTxInFlight {
                deadline_ns: self.now_ns,
                dma_ch,
                cmd,
                open,
            };
            return;
        }

        let pec = tx.iter().copied().fold(
            if cmd.start0() { 0 } else { self.smb[ctl].pec },
            crc8_update,
        );
        self.smb[ctl].pec = pec;
        self.smb[ctl].master_tx_buf = tx[count - 1];

        let next_session = if cmd.start0() && cmd.startn() && count >= 3 {
            let addr_w = tx[0];
            let cmd_byte = tx[1];
            let addr_r = tx[count - 1];
            if (addr_w & 1) == 0 && addr_r == (addr_w | 1) {
                self.find_peer_index(port, addr_w).and_then(|idx| {
                    if !self.peers[idx].present {
                        return None;
                    }
                    let dev = Devices {
                        charger: &mut self.charger,
                        pd: &mut self.pd,
                        readings: self.readings,
                        now_ns: self.now_ns,
                    };
                    let reply = self.peers[idx].prepare_read(dev, cmd_byte)?;
                    Some(PeerSession {
                        cmd: Some(cmd_byte),
                        reply: Some(reply),
                        ..PeerSession::new(port, addr_w)
                    })
                })
            } else {
                None
            }
        } else if let Some(mut session) = open.filter(|_| !cmd.start0() && !cmd.startn()) {
            // Data continuing an open write: only the TPS65988 takes these.
            let pd = self
                .find_peer_index(port, session.addr8)
                .is_some_and(|idx| matches!(self.peers[idx].data, PeerData::Pd(_)));
            let n = usize::from(session.written_len);
            if pd && n + count <= MAX_WRITE_BYTES {
                session.written[n..n + count].copy_from_slice(tx);
                session.written_len += count as u8;
                if cmd.stop() {
                    self.commit_pd_write(&session);
                }
                Some(session)
            } else {
                None
            }
        } else if cmd.start0() && !cmd.startn() && count >= 1 {
            let first = tx[0];
            self.find_peer_index(port, first).and_then(|idx| {
                if !self.peers[idx].present {
                    return None;
                }
                let mut session = PeerSession::new(port, first);
                if (first & 1) == 0 && count >= 2 {
                    if !self.peers[idx].data.supports_cmd(tx[1]) {
                        return None;
                    }
                    session.cmd = Some(tx[1]);
                }
                if let PeerData::Pd(_) = self.peers[idx].data
                    && (first & 1) == 0
                    && (2..=MAX_WRITE_BYTES + 2).contains(&count)
                {
                    let data = &tx[2..];
                    session.written[..data.len()].copy_from_slice(data);
                    session.written_len = data.len() as u8;
                    if cmd.stop() {
                        self.commit_pd_write(&session);
                    }
                } else if (first & 1) == 0 && count == 4 {
                    let word = u16::from_le_bytes([tx[2], tx[3]]);
                    if !self.peers[idx].write_word(&mut self.charger, tx[1], word, self.now_ns) {
                        return None;
                    }
                }
                Some(session)
            })
        } else {
            None
        };

        self.dma[dma_ch].dmi_start = self.dma[dma_ch].dmi_start.wrapping_add(count as u16);
        match next_session {
            Some(session) => {
                self.dma[dma_ch].complete(DmaCompletion::MatchedEnd);
                let next_bus = if cmd.stop() {
                    BusState::Idle
                } else {
                    BusState::DmaSessionOpen { session }
                };
                self.finish_dma_phase(ctl, COMPL_MDONE, next_bus);
            }
            None => {
                self.dma[dma_ch].complete(DmaCompletion::Terminated);
                self.finish_dma_phase(ctl, COMPL_MDONE | COMPL_MNAKX, BusState::Idle);
            }
        }
    }

    fn complete_dma_rx(
        &mut self,
        ctl: usize,
        dma_ch: usize,
        cmd: MasterCmd,
        session: Option<PeerSession>,
        sram: &mut [u8],
    ) {
        let Some(mut session) = session else {
            self.dma[dma_ch].complete(DmaCompletion::Terminated);
            self.finish_dma_phase(ctl, COMPL_MDONE | COMPL_MNAKX, BusState::Idle);
            return;
        };

        if self.peer_is_stalled(session.port, session.addr8) {
            self.smb[ctl].bus = BusState::DmaRxInFlight {
                deadline_ns: self.now_ns,
                dma_ch,
                cmd,
                session: Some(session),
            };
            return;
        }

        let present = self
            .find_peer_index(session.port, session.addr8)
            .is_some_and(|idx| self.peers[idx].present);
        if !present || session.reply.is_none() {
            self.dma[dma_ch].complete(DmaCompletion::Terminated);
            self.finish_dma_phase(ctl, COMPL_MDONE | COMPL_MNAKX, BusState::Idle);
            return;
        }

        let count = usize::from(cmd.rd_cnt());
        let start = usize::from(self.dma[dma_ch].dmi_start);
        let Some(dst) = sram.get_mut(start..start.saturating_add(count)) else {
            self.dma[dma_ch].complete(DmaCompletion::BusError);
            self.finish_dma_phase(ctl, COMPL_MDONE | COMPL_MNAKX, BusState::Idle);
            return;
        };

        let mut pec = self.smb[ctl].pec;
        let mut last = 0xffu8;
        if let Some(reply) = session.reply.as_mut() {
            for slot in dst.iter_mut() {
                let b = reply.pop();
                *slot = b;
                pec = crc8_update(pec, b);
                last = b;
            }
        }
        self.smb[ctl].pec = pec;
        self.smb[ctl].master_rx_buf = last;
        self.dma[dma_ch].dmi_start = self.dma[dma_ch].dmi_start.wrapping_add(count as u16);
        self.dma[dma_ch].complete(DmaCompletion::MatchedEnd);

        let next_bus = if cmd.stop() {
            BusState::Idle
        } else {
            BusState::DmaSessionOpen { session }
        };
        self.finish_dma_phase(ctl, COMPL_MDONE, next_bus);
    }

    fn finish_dma_phase(&mut self, ctl: usize, compl_bits: u32, next_bus: BusState) {
        let c = &mut self.smb[ctl];
        c.compl |= compl_bits;
        c.mcmd = c.mcmd.cleared_active();
        c.bus = next_bus;
        if c.cfg.enabled() && c.cfg.network_layer_enabled() && c.cfg.master_irq_enabled() {
            self.pending_irqs |= SMB_GIRQ12_BIT[ctl];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SMB2: u32 = 0x00f0_1900;
    const DMA5: u32 = 0x00f0_24a0;
    const CFG_ENAB: u32 = SMB_CFG::ENAB.mask << SMB_CFG::ENAB.shift;
    const CFG_ENMI: u32 = SMB_CFG::ENMI.mask << SMB_CFG::ENMI.shift;
    const CFG_EN_NL: u32 = SMB_CFG::EN_NL.mask << SMB_CFG::EN_NL.shift;

    fn advance_and_expect_irq(
        bat: &mut Battery,
        sram: &mut [u8],
        now: &mut u64,
        delay: u64,
        expected_mask: u32,
    ) {
        if delay > 0 {
            bat.tick(*now + delay - 1, sram);
            assert_eq!(bat.take_irqs(), 0, "IRQ fired before delay expired");
        }
        *now += delay;
        bat.tick(*now, sram);
        assert_eq!(bat.take_irqs(), expected_mask);
    }

    fn init_smb2(bat: &mut Battery) {
        assert!(bat.write(SMB2 + 0x28, 4, 0));
        assert!(bat.write(SMB2, 1, 0x80));
        assert!(bat.write(SMB2 + 0x04, 2, 0));
        assert!(bat.write(SMB2 + 0x18, 1, 0x0e));
        assert!(bat.write(SMB2 + 0x40, 4, 0x0e15_1508));
        assert!(bat.write(SMB2 + 0x2c, 2, 0x2121));
        assert!(bat.write(SMB2 + 0x38, 1, 0));
        assert!(bat.write(SMB2 + 0x28, 4, 0x400));
        assert!(bat.write(SMB2, 1, 0xc8));
        assert!(bat.write(DMA5 + 0x10, 4, 0));
    }

    fn pio_read_word(
        bat: &mut Battery,
        sram: &mut [u8],
        now: &mut u64,
        (base, irq_bit): (u32, u32),
        (port, addr8): (u8, u8),
        cmd: u8,
        with_pec: bool,
    ) -> Result<(u16, Option<u8>), u8> {
        let delay = bat.delay_ns;
        assert!(bat.write(base + 0x28, 4, CFG_ENAB | u32::from(port)));
        assert!(bat.write(base, 1, 0xc8));
        assert!(bat.write(base + 0x08, 1, u32::from(addr8)));
        assert!(bat.write(base, 1, 0xcd));
        assert_eq!(bat.read(base, 1), Some(STS_PIN as u32));

        advance_and_expect_irq(bat, sram, now, delay, irq_bit);
        let sts = bat.read(base, 1).unwrap() as u8;
        if sts & STS_LRB != 0 {
            assert!(bat.write(base, 1, 0xcb));
            return Err(sts);
        }

        assert!(bat.write(base + 0x08, 1, u32::from(cmd)));
        advance_and_expect_irq(bat, sram, now, delay, irq_bit);
        let sts = bat.read(base, 1).unwrap() as u8;
        if sts & STS_LRB != 0 {
            assert!(bat.write(base, 1, 0xcb));
            return Err(sts);
        }

        assert!(bat.write(base, 1, 0x4d));
        assert!(bat.write(base + 0x08, 1, u32::from(addr8 | 1)));
        advance_and_expect_irq(bat, sram, now, delay, irq_bit);
        let sts = bat.read(base, 1).unwrap() as u8;
        if sts & STS_LRB != 0 {
            assert!(bat.write(base, 1, 0xcb));
            return Err(sts);
        }

        // Dummy read echoes read address and clocks in low byte.
        assert_eq!(bat.read(base + 0x08, 1), Some(u32::from(addr8 | 1)));
        advance_and_expect_irq(bat, sram, now, delay, irq_bit);

        if !with_pec {
            assert!(bat.write(base, 1, 0x48));
        }
        let lo = bat.read(base + 0x08, 1).unwrap() as u8;
        advance_and_expect_irq(bat, sram, now, delay, irq_bit);

        if with_pec {
            assert!(bat.write(base, 1, 0x48));
            let hi = bat.read(base + 0x08, 1).unwrap() as u8;
            advance_and_expect_irq(bat, sram, now, delay, irq_bit);
            assert!(bat.write(base, 1, 0xcb));
            let pec = bat.read(base + 0x08, 1).unwrap() as u8;
            assert!(bat.write(base, 1, 0xcb));
            assert_eq!(bat.read(base, 1), Some(u32::from(STS_PIN | STS_NBB)));
            Ok((u16::from_le_bytes([lo, hi]), Some(pec)))
        } else {
            assert!(bat.write(base, 1, 0xcb));
            let hi = bat.read(base + 0x08, 1).unwrap() as u8;
            assert!(bat.write(base, 1, 0xcb));
            assert_eq!(bat.read(base, 1), Some(u32::from(STS_PIN | STS_NBB)));
            Ok((u16::from_le_bytes([lo, hi]), None))
        }
    }

    #[test]
    fn pio_word_reads_both_batteries_match_fidelity_log_and_pec() {
        let mut bat = Battery::default();
        let mut sram = [0u8; SRAM_LEN];
        let mut now = 0u64;
        init_smb2(&mut bat);

        // Verified against build/t480-fidelity/rust.log (BT0 port 0, addr 0x36).
        let bt0_cases: &[(u8, u16, u8)] = &[
            (0x09, 11_400, 0x96),
            (0x0a, 0, 0x76), // idle path: the fixture had a fixed -850 mA
            (0x0f, 1_800, 0x85),
            (0x10, 2_400, 0x47),
            (0x16, 0x00c0, 0x14),
            (0x17, 42, 0xc3),
            (0x18, 2_400, 0xf7),
            (0x19, 11_400, 0xf1),
            (0x1c, 0x1234, 0xb6),
            (0x34, 0xa55a, 0xe7),
        ];
        for &(cmd, expected_word, expected_pec) in bt0_cases {
            let (word, pec) = pio_read_word(
                &mut bat,
                &mut sram,
                &mut now,
                (SMB2, 1 << 2),
                (0, 0x36),
                cmd,
                true,
            )
            .unwrap();
            assert_eq!(word, expected_word, "BT0 cmd 0x{cmd:02x}");
            assert_eq!(pec, Some(expected_pec), "BT0 PEC cmd 0x{cmd:02x}");
        }

        // Verified against build/t480-fidelity/rust.log (BT1 port 7, addr 0x16).
        let bt1_cases: &[(u8, u16, u8)] = &[
            (0x09, 11_850, 0x78),
            (0x0a, 0, 0x51), // idle path: the fixture had a fixed -420 mA
            (0x0f, 1_150, 0x77),
            (0x10, 2_400, 0x60),
            (0x16, 0x00c0, 0x33),
            (0x17, 119, 0x01),
            (0x18, 2_400, 0xd0),
            (0x19, 11_100, 0x2d),
            (0x1c, 0x5678, 0xed),
            (0x34, 0x5aa5, 0xe4),
        ];
        for &(cmd, expected_word, expected_pec) in bt1_cases {
            let (word, pec) = pio_read_word(
                &mut bat,
                &mut sram,
                &mut now,
                (SMB2, 1 << 2),
                (7, 0x16),
                cmd,
                true,
            )
            .unwrap();
            assert_eq!(word, expected_word, "BT1 cmd 0x{cmd:02x}");
            assert_eq!(pec, Some(expected_pec), "BT1 PEC cmd 0x{cmd:02x}");
        }

        // No-PEC Read Word stops cleanly after 2 bytes with no stray IRQ.
        let (word, pec) = pio_read_word(
            &mut bat,
            &mut sram,
            &mut now,
            (SMB2, 1 << 2),
            (0, 0x36),
            0x09,
            false,
        )
        .unwrap();
        assert_eq!((word, pec), (11_400, None));
        bat.tick(now + 200_000, &mut sram);
        assert_eq!(bat.take_irqs(), 0);
    }

    #[test]
    fn charge_current_tapers_at_the_voltage_limit_instead_of_cycling() {
        let mut d = BatteryData::bt1_default();
        // 742 mV of headroom over OCV through 100 mOhm allows 7420 mA.
        let ma = d.charge_ma(8_128, 12_592);
        assert_eq!(ma, 7_420);
        d.set_current(ma);
        assert_eq!(d.voltage_mv, 12_592);
        d.advance(1_000_000_000);
        assert!(d.charge_ma(8_128, 12_592) < ma);
        // A small programmed current is not end of charge.
        assert_eq!(BatteryData::bt1_default().charge_ma(64, 12_592), 64);
        // Headroom below C/20 (120 mA here) terminates the charge.
        d.initial_mv = 12_590;
        assert_eq!(d.charge_ma(8_128, 12_592), 0);
        assert!(d.full());
    }

    #[test]
    fn charger_write_word_charges_the_connected_pack_until_the_watchdog() {
        const S: u64 = 1_000_000_000;
        let mut bat = Battery::new();
        let mut sram = vec![0u8; SRAM_LEN];
        let mut now = 0u64;
        init_smb2(&mut bat);
        let delay = bat.delay_ns;
        let irq = 1 << 2;
        // PIO write word: ChargeCurrent (0x14) = 0x0800, 2048 mA.
        assert!(bat.write(SMB2 + 0x28, 4, CFG_ENAB | 2));
        assert!(bat.write(SMB2, 1, 0xc8));
        assert!(bat.write(SMB2 + 0x08, 1, u32::from(CHARGER_ADDR8)));
        assert!(bat.write(SMB2, 1, 0xcd));
        for byte in [0x14, 0x00, 0x08] {
            advance_and_expect_irq(&mut bat, &mut sram, &mut now, delay, irq);
            assert_eq!(bat.read(SMB2, 1).unwrap() as u8 & STS_LRB, 0);
            assert!(bat.write(SMB2 + 0x08, 1, byte));
        }
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, delay, irq);
        assert_eq!(bat.read(SMB2, 1).unwrap() as u8 & STS_LRB, 0);
        assert!(bat.write(SMB2, 1, 0xcb));
        let read = |bat: &mut Battery, now: &mut u64, sram: &mut [u8], cmd| {
            pio_read_word(bat, sram, now, (SMB2, irq), (2, CHARGER_ADDR8), cmd, false)
                .unwrap()
                .0
        };
        assert_eq!(read(&mut bat, &mut now, &mut sram, 0x14), 0x0800);
        assert_eq!(read(&mut bat, &mut now, &mut sram, 0xff), 0x79);

        // BT1 connected on AC charges at 2048 mA: 90 s adds 51.2 mAh.
        let mut run = |bat: &mut Battery, secs: u64| {
            for _ in 0..secs {
                now += S;
                bat.tick(now, &mut sram);
            }
        };
        bat.set_supply(true, 0x04);
        run(&mut bat, 1);
        assert_eq!(bat.pack(1).unwrap().2, 2048);
        run(&mut bat, 90);
        assert_eq!(bat.pack(1).unwrap().0, 1_150 + 51);
        assert_eq!(bat.pack(0).unwrap().0, 1_800); // BT0 not connected

        // No write of 0x14/0x15 for 175 s: ChargeCurrent resets to zero.
        run(&mut bat, 90);
        assert_eq!(bat.pack(1).unwrap().2, 0);
        let charged = bat.pack(1).unwrap().0;

        // Adapter removed: the connected pack carries the system load.
        bat.set_load(3_600);
        bat.set_supply(false, 0x04);
        run(&mut bat, 100);
        // The supply change applies from the next tick: 99 s at 3.6 A.
        assert!((charged - 100..=charged - 99).contains(&bat.pack(1).unwrap().0));
        assert_eq!(bat.unexplained_ns(), 0);
        bat.set_supply(false, 0x90);
        run(&mut bat, 1);
        assert_eq!(bat.unexplained_ns(), S);
    }

    #[test]
    fn pio_corrupt_pec_recovers_on_retry() {
        let mut bat = Battery::default();
        let mut sram = [0u8; SRAM_LEN];
        let mut now = 0u64;
        init_smb2(&mut bat);
        bat.set_corrupt_pec(0, true);

        let (word1, pec1) = pio_read_word(
            &mut bat,
            &mut sram,
            &mut now,
            (SMB2, 1 << 2),
            (0, 0x36),
            0x34,
            true,
        )
        .unwrap();
        assert_eq!((word1, pec1), (0xa55a, Some(0xe6)));

        bat.set_corrupt_pec(0, false);
        let (word2, pec2) = pio_read_word(
            &mut bat,
            &mut sram,
            &mut now,
            (SMB2, 1 << 2),
            (0, 0x36),
            0x34,
            true,
        )
        .unwrap();
        assert_eq!((word2, pec2), (0xa55a, Some(0xe7)));
    }

    #[test]
    fn dma_two_phase_and_single_phase_block_reads_with_guards_and_delay() {
        let mut bat = Battery::default();
        bat.set_delay(20_000);
        let mut sram = [0u8; SRAM_LEN];
        let mut now = 10_000u64;
        bat.tick(now, &mut sram);

        // Two-phase DMA block read (matching mec1653-hal): BT0 cmd 0x20 -> "SANYO".
        assert!(bat.write(SMB2 + 0x28, 4, CFG_EN_NL | CFG_ENMI | (1 << 19) | CFG_ENAB));
        assert!(bat.write(SMB2, 1, 0xc1));
        assert!(bat.write(SMB2 + 0x20, 4, 0xe139_7f00));
        sram[0x2000..0x2003].copy_from_slice(&[0x36, 0x20, 0x37]);

        assert!(bat.write(DMA5 + 0x10, 4, 1));
        assert!(bat.write(DMA5, 2, 0));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1950));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2000));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2003));
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0003_0303));

        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 20_000, 1 << 2);
        let compl = bat.read(SMB2 + 0x20, 4).unwrap();
        assert_eq!(compl, COMPL_MDONE);
        assert!(bat.write(SMB2 + 0x20, 4, compl));
        assert_eq!(bat.read(SMB2 + 0x20, 4), Some(0));
        assert_eq!(bat.read(DMA5 + 0x08, 2), Some(0x2003));
        assert_eq!(bat.read(DMA5, 2).unwrap() & 0x3f, 0x0d); // RUN|DONE|STATUS=1

        // Phase 2a: read 1-byte length into 0x2100 with 0xaa guards and 0x55 sentinel.
        sram[0x20ff] = 0xaa;
        sram[0x2100] = 0x55;
        sram[0x2101] = 0xaa;
        assert!(bat.write(DMA5, 2, 0));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1954));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2100));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2101));
        assert!(bat.write(DMA5, 2, 0x0a01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0100_0003));

        // Premature poll check: SRAM still holds sentinel before delay expires.
        bat.tick(now + 19_999, &mut sram);
        assert_eq!(sram[0x2100], 0x55);
        assert_eq!(bat.take_irqs(), 0);

        now += 20_000;
        bat.tick(now, &mut sram);
        assert_eq!(bat.take_irqs(), 1 << 2);
        assert_eq!(sram[0x20ff], 0xaa);
        assert_eq!(sram[0x2100], 5);
        assert_eq!(sram[0x2101], 0xaa);
        assert!(bat.write(SMB2 + 0x20, 4, COMPL_MDONE));

        // Phase 2b: read 5 payload bytes + 1 PEC byte with STOP.
        sram[0x2106] = 0xaa;
        assert!(bat.write(DMA5, 2, 0));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1954));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2100));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2106));
        assert!(bat.write(DMA5, 2, 0x0a01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0600_0403));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 20_000, 1 << 2);
        assert_eq!(&sram[0x2100..0x2105], b"SANYO");
        assert_eq!(sram[0x20ff], 0xaa);
        assert_eq!(sram[0x2106], 0xaa);
        let mut expected_pec = 0u8;
        for &b in &[0x36, 0x20, 0x37, 5, b'S', b'A', b'N', b'Y', b'O'] {
            expected_pec = crc8_update(expected_pec, b);
        }
        assert_eq!(sram[0x2105], expected_pec);
        assert!(bat.write(SMB2 + 0x20, 4, COMPL_MDONE));

        // Single-phase DMA block read on BT1 (port 7, addr 0x16, cmd 0x20 -> [3, "LGC", PEC])
        // reprogramming DMA directly after completion without writing CTRL=0 first.
        assert!(bat.write(
            SMB2 + 0x28,
            4,
            CFG_EN_NL | CFG_ENMI | (1 << 19) | CFG_ENAB | 7
        ));
        sram[0x2000..0x2003].copy_from_slice(&[0x16, 0x20, 0x17]);
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1950));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2000));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2003));
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0003_0303));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 20_000, 1 << 2);
        assert!(bat.write(SMB2 + 0x20, 4, COMPL_MDONE));

        sram[0x21ff] = 0xaa;
        sram[0x2205] = 0xaa;
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1954));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2200));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2205));
        assert!(bat.write(DMA5, 2, 0x0a01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0500_0403));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 20_000, 1 << 2);
        assert_eq!(sram[0x21ff], 0xaa);
        assert_eq!(sram[0x2200], 3);
        assert_eq!(&sram[0x2201..0x2204], b"LGC");
        assert_eq!(sram[0x2205], 0xaa);
    }

    #[test]
    fn port_isolation_mid_transfer_hot_removal_and_recovery() {
        let mut bat = Battery::default();
        let mut sram = [0u8; SRAM_LEN];
        let mut now = 0u64;
        init_smb2(&mut bat);

        // Wrong port: BT1 address (0x16) on port 0 NACKs.
        assert_eq!(
            pio_read_word(
                &mut bat,
                &mut sram,
                &mut now,
                (SMB2, 1 << 2),
                (0, 0x16),
                0x09,
                true
            ),
            Err(STS_LRB)
        );

        // Mid-transfer PIO hot removal of BT0 after address ACK -> command byte NACKs.
        assert!(bat.write(SMB2 + 0x28, 4, CFG_ENAB));
        assert!(bat.write(SMB2, 1, 0xc8));
        assert!(bat.write(SMB2 + 0x08, 1, 0x36));
        assert!(bat.write(SMB2, 1, 0xcd));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 50_000, 1 << 2);
        assert_eq!(bat.read(SMB2, 1), Some(0x00));

        bat.set_present(0, false);
        assert!(bat.write(SMB2 + 0x08, 1, 0x34));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 50_000, 1 << 2);
        assert_eq!(bat.read(SMB2, 1), Some(u32::from(STS_LRB)));
        assert!(bat.write(SMB2, 1, 0xcb));

        // BT1 remains readable while BT0 is absent.
        let (bt1_v, _) = pio_read_word(
            &mut bat,
            &mut sram,
            &mut now,
            (SMB2, 1 << 2),
            (7, 0x16),
            0x09,
            true,
        )
        .unwrap();
        assert_eq!(bt1_v, 11_850);

        // Re-insert BT0 -> recovers cleanly, then remove mid-DMA after length byte.
        bat.set_present(0, true);
        let (bt0_v, _) = pio_read_word(
            &mut bat,
            &mut sram,
            &mut now,
            (SMB2, 1 << 2),
            (0, 0x36),
            0x09,
            true,
        )
        .unwrap();
        assert_eq!(bt0_v, 11_400);

        assert!(bat.write(SMB2 + 0x28, 4, CFG_EN_NL | CFG_ENMI | CFG_ENAB));
        assert!(bat.write(SMB2, 1, 0xc1));
        assert!(bat.write(SMB2 + 0x20, 4, 0xe139_7f00));
        sram[0x1000..0x1003].copy_from_slice(&[0x36, 0x20, 0x37]);
        assert!(bat.write(DMA5 + 0x10, 4, 1));
        assert!(bat.write(DMA5, 2, 0));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1950));
        assert!(bat.write(DMA5 + 0x08, 2, 0x1000));
        assert!(bat.write(DMA5 + 0x04, 2, 0x1003));
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0003_0303));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 50_000, 1 << 2);
        assert!(bat.write(SMB2 + 0x20, 4, COMPL_MDONE));

        // Read len byte -> succeeds with 5.
        assert!(bat.write(DMA5, 2, 0));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1954));
        assert!(bat.write(DMA5 + 0x08, 2, 0x1100));
        assert!(bat.write(DMA5 + 0x04, 2, 0x1101));
        assert!(bat.write(DMA5, 2, 0x0a01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0100_0003));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 50_000, 1 << 2);
        assert_eq!(sram[0x1100], 5);
        assert!(bat.write(SMB2 + 0x20, 4, COMPL_MDONE));

        // Remove BT0 before payload RX -> NACKs with MNAKX and leaves sentinel intact.
        bat.set_present(0, false);
        sram[0x1100] = 0x55;
        assert!(bat.write(DMA5, 2, 0));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1954));
        assert!(bat.write(DMA5 + 0x08, 2, 0x1100));
        assert!(bat.write(DMA5 + 0x04, 2, 0x1106));
        assert!(bat.write(DMA5, 2, 0x0a01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0600_0403));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 50_000, 1 << 2);
        assert_eq!(bat.read(SMB2 + 0x20, 4), Some(COMPL_MDONE | COMPL_MNAKX));
        assert_eq!(sram[0x1100], 0x55);
    }

    #[test]
    fn stalled_peer_and_dma_cancel_suppress_late_writes_and_irqs() {
        let mut bat = Battery::default();
        let mut sram = [0u8; SRAM_LEN];
        let mut now = 0u64;
        init_smb2(&mut bat);

        // Stall BT0: PIO transfer never completes even far past delay_ns.
        bat.set_stalled(0, true);
        assert!(bat.write(SMB2 + 0x28, 4, CFG_ENAB));
        assert!(bat.write(SMB2, 1, 0xc8));
        assert!(bat.write(SMB2 + 0x08, 1, 0x36));
        assert!(bat.write(SMB2, 1, 0xcd));
        now += 10_000_000;
        bat.tick(now, &mut sram);
        assert_eq!(bat.take_irqs(), 0);
        assert_eq!(bat.read(SMB2, 1), Some(u32::from(STS_PIN)));

        // Abort matching mec1653-hal::abort(), then verify BT1 still works.
        assert!(bat.write(DMA5, 2, 0));
        assert!(bat.write(DMA5 + 0x10, 4, 0));
        assert!(bat.write(SMB2 + 0x28, 4, 0));
        assert!(bat.write(SMB2, 1, 0x80));
        assert!(bat.write(SMB2 + 0x20, 4, 0xe139_7f00));
        bat.set_stalled(0, false);
        now += 100_000;
        bat.tick(now, &mut sram);
        assert_eq!(bat.take_irqs(), 0);

        let (bt1_v, _) = pio_read_word(
            &mut bat,
            &mut sram,
            &mut now,
            (SMB2, 1 << 2),
            (7, 0x16),
            0x09,
            true,
        )
        .unwrap();
        assert_eq!(bt1_v, 11_850);

        // Cancel an active DMA RX via CTRL.RUN=0 -> no late SRAM write, no COMPL, no IRQ.
        assert!(bat.write(SMB2 + 0x28, 4, CFG_EN_NL | CFG_ENMI | CFG_ENAB));
        assert!(bat.write(SMB2, 1, 0xc1));
        assert!(bat.write(SMB2 + 0x20, 4, 0xe139_7f00));
        sram[0x2000..0x2003].copy_from_slice(&[0x36, 0x20, 0x37]);
        assert!(bat.write(DMA5 + 0x10, 4, 1));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1950));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2000));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2003));
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0003_0303));
        advance_and_expect_irq(&mut bat, &mut sram, &mut now, 50_000, 1 << 2);
        assert!(bat.write(SMB2 + 0x20, 4, COMPL_MDONE));

        sram[0x2100] = 0x55;
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1954));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2100));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2107));
        assert!(bat.write(DMA5, 2, 0x0a01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0700_0403));

        // Cancel before deadline expires.
        assert!(bat.write(DMA5, 2, 0));
        now += 500_000;
        bat.tick(now, &mut sram);
        assert_eq!(sram[0x2100], 0x55);
        assert_eq!(bat.read(SMB2 + 0x20, 4), Some(0));
        assert_eq!(bat.take_irqs(), 0);
    }

    #[test]
    fn strict_mmio_widths_ownership_dma_guards_and_all_four_controllers() {
        let mut bat = Battery::default();
        let mut sram = [0u8; SRAM_LEN];

        // Do not own GIRQ12 or GPIO pin controls.
        assert_eq!(bat.read(0x00f0_c050, 4), None);
        assert!(!bat.write(0x00f0_c054, 4, 4));
        assert_eq!(bat.read(0x00f0_c40c, 4), None);
        assert!(!bat.write(0x00f0_c40c, 4, 0x1100));
        assert_eq!(bat.read(0x00f0_1a00, 4), None);
        assert_eq!(bat.read(0x00f0_2540, 4), None);

        // Strict widths and read-only enforcement.
        assert_eq!(bat.read(0x00f0_1800, 4), None);
        assert!(!bat.write(0x00f0_1928, 1, 0));
        assert!(!bat.write(0x00f0_2408, 1, 0));
        assert!(!bat.write(0x00f0_24a0, 4, 0));
        assert!(!bat.write(0x00f0_1930, 1, 1)); // BLK_ID RO
        assert!(!bat.write(0x00f0_1954, 1, 1)); // MST_RX_BUF RO

        // DMA RUN write protection rejects DMI_START write while busy.
        assert!(bat.write(DMA5 + 0x10, 4, 1));
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(!bat.write(DMA5 + 0x08, 2, 0x2000));
        assert!(bat.write(DMA5, 2, 0));

        // Misconfigured DMA direction, short buffer, outside SRAM, and overlapping MCMD rejected.
        assert!(bat.write(SMB2 + 0x28, 4, CFG_EN_NL | CFG_ENMI | CFG_ENAB));
        assert!(bat.write(DMA5 + 0x0c, 4, 0x00f0_1950));
        assert!(bat.write(DMA5 + 0x08, 2, 0x2000));
        assert!(bat.write(DMA5 + 0x04, 2, 0x2003));
        assert!(bat.write(DMA5, 2, 0x0a01)); // DIR=0 on TX MCMD
        assert!(!bat.write(SMB2 + 0x0c, 4, 0x0003_0303));
        assert!(bat.write(DMA5, 2, 0));

        assert!(bat.write(DMA5 + 0x04, 2, 0x2002)); // short buffer (2 < 3)
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(!bat.write(SMB2 + 0x0c, 4, 0x0003_0303));
        assert!(bat.write(DMA5, 2, 0));

        assert!(bat.write(DMA5 + 0x04, 2, 0x4001)); // outside 16 KiB SRAM
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(!bat.write(SMB2 + 0x0c, 4, 0x0003_0303));
        assert!(bat.write(DMA5, 2, 0));

        assert!(bat.write(DMA5 + 0x04, 2, 0x2003));
        assert!(bat.write(DMA5, 2, 0x0b01));
        assert!(bat.write(SMB2 + 0x0c, 4, 0x0003_0303));
        assert!(!bat.write(SMB2 + 0x0c, 4, 0x0003_0303)); // second start while active
        assert!(bat.write(DMA5, 2, 0));

        // All 4 controllers emit their exact GIRQ12 bits (0, 1, 2, 18 -> 0x40007).
        let mut now = 0u64;
        for (ctl, &bit) in SMB_GIRQ12_BIT.iter().enumerate() {
            let base = SMB_BASE + (ctl as u32) * SMB_STRIDE;
            let (v, _) = pio_read_word(
                &mut bat,
                &mut sram,
                &mut now,
                (base, bit),
                (0, 0x36),
                0x09,
                true,
            )
            .unwrap();
            assert_eq!(v, 11_400);
        }
    }
}
