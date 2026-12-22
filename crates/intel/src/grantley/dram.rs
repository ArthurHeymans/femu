//! The DDR4 channels of Haswell-EP: the CPGC test engine (`19.1`), and per
//! channel the controller, data path and DDRIO PHY functions.
//!
//! Register layouts follow the Xeon E5 v3 datasheet vol. 2 §3 and fstart's
//! `haswell_ep::raminit`.
//!
//! As in [`snb_dram`](crate::snb_dram), the model does not move data. Each
//! strobe has true signal timings ([`StrobeTiming`]), and what training reads
//! back follows from how the programmed delays relate to them.

use femu_bus::{Device, Latch, Reg};
use tock_registers::fields::Field;
use tock_registers::register_bitfields;

use super::uncore::{Function, PciFunction, system_peripheral};
use crate::snb_dram::{DCLK_PI, QCLK_PI, near, phase_error};

register_bitfields![u32,
    GLOBAL_CONTROL [
        START_TEST OFFSET(0) NUMBITS(1) [],
        CLEAR_ERRORS OFFSET(2) NUMBITS(1) []
    ],
    /// One bit per channel.
    GLOBAL_STATUS [
        ERROR OFFSET(0) NUMBITS(4) [],
        DONE OFFSET(16) NUMBITS(4) []
    ],
    SEQUENCE_CONTROL [
        START OFFSET(0) NUMBITS(1) [],
        CLEAR_ERRORS OFFSET(2) NUMBITS(1) [],
        GLOBAL_ENABLE OFFSET(7) NUMBITS(1) [],
        MODE OFFSET(8) NUMBITS(2) [
            Test = 1,
            Cadb = 2
        ],
        FIRST_SUBSEQUENCE OFFSET(15) NUMBITS(4) [],
        LAST_SUBSEQUENCE OFFSET(19) NUMBITS(4) []
    ],
    SUBSEQUENCE_CONTROL [
        TYPE OFFSET(20) NUMBITS(4) [
            Read = 0,
            Write = 1
        ]
    ],
    BASE_ADDRESS_HI [
        LOGICAL_RANK OFFSET(24) NUMBITS(3) []
    ],
    TCOTHP [
        T_CWL_ADJ OFFSET(8) NUMBITS(3) []
    ],
    PATCADBMRS [
        FIRST OFFSET(8) NUMBITS(4) [],
        LAST OFFSET(16) NUMBITS(4) [],
        CURRENT OFFSET(24) NUMBITS(4) []
    ],
    PATCADBPROG0 [
        ADDRESS OFFSET(0) NUMBITS(17) [],
        BANK OFFSET(24) NUMBITS(4) []
    ],
    PATCADBPROG1 [
        /// Active low, four per module.
        CS_N OFFSET(0) NUMBITS(10) [],
        /// ACT#, RAS#, CAS# and WE#.
        COMMAND OFFSET(12) NUMBITS(4) [
            ModeRegisterSet = 0b1000
        ],
        PARITY OFFSET(31) NUMBITS(1) []
    ],
    MISCODTCTL [
        /// Reads return the DRAM's multi-purpose register.
        MPR_READS OFFSET(31) NUMBITS(1) []
    ],
    ALERTSIGNAL [
        SEEN OFFSET(0) NUMBITS(1) []
    ],
    VMSE_ERROR [
        CURRENT OFFSET(24) NUMBITS(1) [],
        OBSERVED_ASSERT OFFSET(25) NUMBITS(1) []
    ],
    DATACONTROL0 [
        RCVEN_TRAIN OFFSET(0) NUMBITS(1) [],
        WL_TRAIN OFFSET(1) NUMBITS(1) [],
        SENSE_AMP_TRAIN OFFSET(2) NUMBITS(1) [],
        /// Sends one write leveling pulse, then clears.
        RF_WRITE OFFSET(21) NUMBITS(1) [],
        RANK OFFSET(22) NUMBITS(3) []
    ],
    /// How many samples of each nibble's strobe were high.
    TRAINING_FEEDBACK [
        LOW_NIBBLE OFFSET(0) NUMBITS(9) [],
        HIGH_NIBBLE OFFSET(9) NUMBITS(9) []
    ],
    RXGROUP0 [
        RCVEN OFFSET(0) NUMBITS(9) [],
        DQS_P OFFSET(10) NUMBITS(7) [],
        DQS_N OFFSET(17) NUMBITS(7) []
    ],
    TXGROUP0 [
        TX_DQ OFFSET(0) NUMBITS(9) [],
        TX_DQS OFFSET(9) NUMBITS(9) []
    ],
    DDRCRCMDPICODING [
        GROUP0 OFFSET(0) NUMBITS(8) [],
        GROUP1 OFFSET(9) NUMBITS(8) [],
        GROUP2 OFFSET(18) NUMBITS(8) []
    ]
];

const CHANNELS: usize = 4;
const RANKS: usize = 8;
/// Modules per channel.
const SLOTS: usize = 3;
/// Lanes 0 to 7 carry data and lane 8 ECC.
const ECC_LANE: usize = 8;

// Half widths of the passing windows, in PI ticks (one DCLK is 128).
const COMMAND_WINDOW: i32 = 38;
const RX_DQS_WINDOW: i32 = 18;
const TX_DQS_WINDOW: i32 = 24;
const TX_DQ_WINDOW: i32 = 24;
/// How long the strobe toggles in receive enable training.
const BURST_PI: i32 = 8 * QCLK_PI;

/// The signal timings of one nibble's strobe on one rank, in PI ticks.
#[derive(Clone, Copy, Debug, Default)]
struct StrobeTiming {
    /// Where a read burst starts, as `rcven + 64 * (round trip - I/O latency)`.
    burst_start: i32,
    /// The read DQS delay that centres the read eye.
    rx_dqs: i32,
    /// The write DQS delay at which the DRAM sees CK rise.
    ck_edge: i32,
    /// The write DQ delay, relative to write DQS, that centres the write eye.
    tx_dq_offset: i32,
}

impl StrobeTiming {
    /// guess: an RDIMM's fly-by skew across the lanes, inside the window where
    /// vendor firmware and fstart start to search (round trip 69, I/O latency
    /// 4). No board was measured.
    fn synthetic(lane: usize, nibble: usize, rank: usize) -> Self {
        let [lane, nibble, rank] = [lane, nibble, rank].map(|index| index as i32);
        Self {
            burst_start: QCLK_PI * (65 - 4) + 24 + 2 * lane + nibble + 3 * rank,
            rx_dqs: 34 + 2 * (lane % 4) + nibble,
            ck_edge: 176 + 4 * (lane % 5) + nibble + 2 * rank,
            tx_dq_offset: -8 + lane % 5,
        }
    }
}

/// Delays of one nibble's strobe, per rank.
#[derive(Device, Default)]
struct Nibble {
    #[reg(0x00)]
    rx: [Reg<u32, RXGROUP0::Register>; RANKS],
    #[reg(0x40)]
    tx: [Reg<u32, TXGROUP0::Register>; RANKS],
    #[rest]
    rest: Latch<0x60>,

    timing: [StrobeTiming; RANKS],
}

impl Nibble {
    /// When the receiver opens, relative to the start of the read burst.
    fn receive_enable(&self, rank: usize, latency_pi: i32) -> i32 {
        self.rx[rank].read(RXGROUP0::RCVEN) as i32 + latency_pi - self.timing[rank].burst_start
    }

    fn samples_strobe_high(&self, rank: usize, latency_pi: i32) -> bool {
        let at = self.receive_enable(rank, latency_pi);
        (0..BURST_PI).contains(&at) && at % DCLK_PI < QCLK_PI
    }

    /// Whether the DRAM samples CK high at the write DQS edge.
    fn samples_clock_high(&self, rank: usize) -> bool {
        let tx_dqs = self.tx[rank].read(TXGROUP0::TX_DQS) as i32;
        (tx_dqs - self.timing[rank].ck_edge).rem_euclid(DCLK_PI) < QCLK_PI
    }

    fn write_ok(&self, rank: usize) -> bool {
        let tx_dq = self.tx[rank].read(TXGROUP0::TX_DQ) as i32;
        let tx_dqs = self.tx[rank].read(TXGROUP0::TX_DQS) as i32;
        let timing = &self.timing[rank];
        // Vendor firmware and fstart both place write DQS one QCLK before the
        // edge that write leveling finds.
        phase_error(tx_dqs, timing.ck_edge - QCLK_PI).abs() <= TX_DQS_WINDOW
            && near(tx_dq - tx_dqs, timing.tx_dq_offset, TX_DQ_WINDOW)
    }

    fn read_ok(&self, rank: usize, latency_pi: i32) -> bool {
        let centred = |delay: u32| near(delay as i32, self.timing[rank].rx_dqs, RX_DQS_WINDOW);
        (-6 * QCLK_PI..=BURST_PI + 32).contains(&self.receive_enable(rank, latency_pi))
            && centred(self.rx[rank].read(RXGROUP0::DQS_P))
            && centred(self.rx[rank].read(RXGROUP0::DQS_N))
    }
}

/// The PHY registers of one byte lane.
#[derive(Device, Default)]
struct ByteLane {
    #[block(0x000, len = 0x60)]
    low: Nibble,
    #[reg(0x0a8)]
    feedback: Reg<u32, TRAINING_FEEDBACK::Register>,
    #[reg(0x0e8, write = Self::control_written)]
    control: Reg<u32, DATACONTROL0::Register>,
    #[block(0x100, len = 0x60)]
    high: Nibble,
    #[rest]
    rest: Latch<0x200>,
}

impl ByteLane {
    fn set_timings(&mut self, lane: usize) {
        for (nibble, strobe) in [&mut self.low, &mut self.high].into_iter().enumerate() {
            strobe.timing = std::array::from_fn(|rank| StrobeTiming::synthetic(lane, nibble, rank));
        }
    }

    fn control_written(&mut self, _old: u32) {
        let pulse = DATACONTROL0::WL_TRAIN::SET + DATACONTROL0::RF_WRITE::SET;
        if self.control.matches_all(pulse) {
            self.control.modify(DATACONTROL0::RF_WRITE::CLEAR);
            let rank = self.control.read(DATACONTROL0::RANK) as usize;
            self.report(16, |nibble| nibble.samples_clock_high(rank));
        }
    }

    fn trains_receiver(&self) -> bool {
        self.control.any_matching_bits_set(
            DATACONTROL0::RCVEN_TRAIN::SET + DATACONTROL0::SENSE_AMP_TRAIN::SET,
        )
    }

    /// Reports `samples` high samples for each nibble that `high` holds for.
    fn report(&mut self, samples: u32, high: impl Fn(&Nibble) -> bool) {
        let count = |nibble| if high(nibble) { samples } else { 0 };
        self.feedback.write(
            TRAINING_FEEDBACK::LOW_NIBBLE.val(count(&self.low))
                + TRAINING_FEEDBACK::HIGH_NIBBLE.val(count(&self.high)),
        );
    }
}

/// DDRIO: byte lanes 0 to 6.
#[derive(Device, Default)]
struct Ddrio {
    #[block(0x200, len = 0x200)]
    lanes: [ByteLane; 7],
    #[rest]
    rest: Latch<0x1000>,
}

/// DDRIO extension: byte lanes 7 and 8, and the command delays of sides A
/// and B.
#[derive(Device, Default)]
struct DdrioExt {
    #[block(0x200, len = 0x200)]
    lanes: [ByteLane; 2],
    #[reg(0x608)]
    command_a: Reg<u32, DDRCRCMDPICODING::Register>,
    #[reg(0x618)]
    command_a2: Reg<u32, DDRCRCMDPICODING::Register>,
    #[reg(0xc08)]
    command_b: Reg<u32, DDRCRCMDPICODING::Register>,
    #[reg(0xc18)]
    command_b2: Reg<u32, DDRCRCMDPICODING::Register>,
    #[rest]
    rest: Latch<0x1000>,
}

impl DdrioExt {
    /// Whether commands reach the modules' registers intact.
    fn commands_ok(&self) -> bool {
        use DDRCRCMDPICODING::{GROUP0, GROUP1, GROUP2};

        [
            &self.command_a,
            &self.command_a2,
            &self.command_b,
            &self.command_b2,
        ]
        .into_iter()
        .flat_map(|register| [GROUP0, GROUP1, GROUP2].map(|group| register.read(group) as i32))
        .zip(0..)
        // guess: synthetic, as StrobeTiming.
        .all(|(delay, group)| near(delay, 132 + group % 5, COMMAND_WINDOW))
    }
}

/// A command in the CADB pattern buffer: PATCADBPROG0 and PATCADBPROG1.
#[derive(Clone, Copy, Default)]
struct CadbLine(u32, u32);

impl CadbLine {
    fn selects(self, slot: usize) -> bool {
        !PATCADBPROG1::CS_N.read(self.1) & PATCADBPROG1::CS_N.mask & 0xf << (4 * slot) != 0
    }

    fn parity_ok(self) -> bool {
        let ones = PATCADBPROG1::COMMAND.read(self.1).count_ones()
            + PATCADBPROG0::BANK.read(self.0).count_ones()
            + PATCADBPROG0::ADDRESS.read(self.0).count_ones();
        ones % 2 == PATCADBPROG1::PARITY.read(self.1)
    }

    /// The value of a write to RC0E, the parity control word of a module's
    /// register. Control words are written as mode register 7.
    fn parity_control_word(self) -> Option<u32> {
        let address = PATCADBPROG0::ADDRESS.read(self.0);
        (PATCADBPROG1::COMMAND::ModeRegisterSet.matches_all(self.1)
            && PATCADBPROG0::BANK.read(self.0) == 7
            && address >> 4 & 0xff == 0x0e)
            .then_some(address & 0xf)
    }
}

/// Channel control: timings, the CADB pattern buffer and CPGC errors.
#[derive(Device, Default)]
struct Control {
    #[reg(0x20c)]
    tcothp: Reg<u32, TCOTHP::Register>,
    #[reg(0x504, mask = !(0xf << 24))]
    cadb_mrs: Reg<u32, PATCADBMRS::Register>,
    #[reg(0x52c, mask = 0xf)]
    cadb_write_pointer: Reg<u32>,
    #[reg(0x530)]
    cadb_prog0: Reg<u32>,
    #[reg(0x534, write = Self::cadb_line_written)]
    cadb_prog1: Reg<u32>,
    #[reg(0x540)]
    miscodtctl: Reg<u32, MISCODTCTL::Register>,
    #[reg(0x558)]
    error_data: [Reg<u32>; 4],
    #[reg(0x568)]
    error_chunk: Reg<u32>,
    #[reg(0x56c)]
    error_byte: Reg<u32>,
    #[reg(0x570)]
    error_address: [Reg<u32>; 2],
    #[reg(0x610)]
    error_ecc: Reg<u32>,
    #[rest]
    rest: Latch<0x1000>,

    cadb: [CadbLine; 16],
}

impl Control {
    fn cadb_line_written(&mut self, _old: u32) {
        let at = self.cadb_write_pointer.get() as usize % self.cadb.len();
        self.cadb[at] = CadbLine(self.cadb_prog0.get(), self.cadb_prog1.get());
        let next = (at + 1) % self.cadb.len();
        self.cadb_write_pointer.set(next as u32);
    }

    /// The programmed commands in order. The buffer wraps.
    fn cadb_commands(&mut self) -> impl Iterator<Item = CadbLine> + use<> {
        let first = self.cadb_mrs.read(PATCADBMRS::FIRST) as usize;
        let last = self.cadb_mrs.read(PATCADBMRS::LAST);
        self.cadb_mrs.modify(PATCADBMRS::CURRENT.val(last));
        let lines = self.cadb;
        let count = (last as usize + lines.len() - first) % lines.len() + 1;
        lines.into_iter().cycle().skip(first).take(count)
    }

    fn clear_errors(&mut self) {
        let arrays = self.error_data.iter_mut().chain(&mut self.error_address);
        for register in arrays.chain([
            &mut self.error_chunk,
            &mut self.error_byte,
            &mut self.error_ecc,
        ]) {
            register.set(0);
        }
    }

    /// Adds failed nibbles to the sticky error registers. Bit `2 * lane +
    /// nibble` of `failed` stands for four data bits.
    fn record_errors(&mut self, failed: u32) {
        let bits = (0..2 * (ECC_LANE + 1))
            .filter(|group| failed & 1 << group != 0)
            .fold(0u128, |bits, group| bits | 0xf << (4 * group));
        let ecc = (bits >> 64) as u32;
        let add = |register: &mut Reg<u32>, bits: u32| {
            let old = register.get();
            register.set(old | bits);
        };
        // Both halves of the burst fail alike.
        for (half, register) in self.error_data.iter_mut().enumerate() {
            add(register, (bits >> (32 * (half % 2))) as u32);
        }
        add(&mut self.error_ecc, ecc | ecc << 8);
        add(&mut self.error_byte, failed);
        add(&mut self.error_chunk, 0xff);
    }
}

#[derive(Device, Default)]
struct DataPath {
    /// In QCLKs, per rank.
    #[reg(0x80)]
    round_trip: [Reg<u8>; RANKS],
    /// In QCLKs, four bits per rank.
    #[reg(0x8c)]
    io_latency: Reg<u32>,
    #[reg(0x164, w1c = 1)]
    alert: Reg<u32, ALERTSIGNAL::Register>,
    #[reg(0x308, w1c = 3 << 24)]
    vmse_error: Reg<u32, VMSE_ERROR::Register>,
    #[rest]
    rest: Latch<0x1000>,
}

impl DataPath {
    fn latency_pi(&self, rank: usize) -> i32 {
        let io_latency = (self.io_latency.get() >> (4 * rank) & 0xf) as i32;
        QCLK_PI * (i32::from(self.round_trip[rank].get()) - io_latency)
    }
}

/// What the test engine saw of one test.
#[derive(Default)]
struct Outcome {
    data_errors: bool,
    /// The modules' registers saw a bad command and pulled ALERT_N.
    alert: bool,
}

struct Channel {
    control: PciFunction<Control>,
    data_path: PciFunction<DataPath>,
    ddrio: PciFunction<Ddrio>,
    ddrio_ext: PciFunction<DdrioExt>,

    /// The nibbles of each rank that hold what the test engine last wrote.
    written: [[[bool; 2]; ECC_LANE + 1]; RANKS],
    /// Whether each module checks command parity (RC0E).
    checks_parity: [bool; SLOTS],
}

impl Channel {
    fn new([control, data_path, ddrio, ddrio_ext]: [u16; 4]) -> Self {
        let mut channel = Self {
            control: PciFunction::new(system_peripheral(control)),
            data_path: PciFunction::new(system_peripheral(data_path)),
            ddrio: PciFunction::new(system_peripheral(ddrio)),
            ddrio_ext: PciFunction::new(system_peripheral(ddrio_ext)),
            written: Default::default(),
            checks_parity: Default::default(),
        };
        for (index, lane) in channel.lanes_mut().enumerate() {
            lane.set_timings(index);
        }
        channel
    }

    fn reset(&mut self) {
        self.control.reset();
        self.data_path.reset();
        self.ddrio.reset();
        self.ddrio_ext.reset();
        self.written = Default::default();
        self.checks_parity = Default::default();
    }

    fn lanes(&self) -> impl Iterator<Item = &ByteLane> {
        self.ddrio.lanes.iter().chain(&self.ddrio_ext.lanes)
    }

    fn lanes_mut(&mut self) -> impl Iterator<Item = &mut ByteLane> {
        let ddrio = self.ddrio.lanes.iter_mut();
        ddrio.chain(&mut self.ddrio_ext.lanes)
    }

    /// Sends the CADB pattern to the modules. Returns whether one of them
    /// reports bad parity.
    fn run_cadb(&mut self) -> bool {
        let mut alert = false;
        for line in self.control.cadb_commands() {
            let selected = |slot: &usize| line.selects(*slot);
            let checked = (0..SLOTS)
                .filter(selected)
                .any(|slot| self.checks_parity[slot]);
            if checked && !line.parity_ok() {
                alert = true;
            } else if let Some(value) = line.parity_control_word() {
                for slot in (0..SLOTS).filter(selected) {
                    self.checks_parity[slot] = value & 1 != 0;
                }
            }
        }
        alert
    }

    /// Runs the subsequences of a test in order.
    fn run_test(&mut self, rank: usize, test: impl IntoIterator<Item = Transfer>) -> Outcome {
        let latency_pi = self.data_path.latency_pi(rank);
        if self.lanes().any(ByteLane::trains_receiver) {
            for lane in self.lanes_mut().filter(|lane| lane.trains_receiver()) {
                lane.report(128, |nibble| nibble.samples_strobe_high(rank, latency_pi));
            }
            return Outcome::default();
        }

        let mut failed = 0;
        for transfer in test {
            match transfer {
                Transfer::Write => self.write_pattern(rank),
                Transfer::Read => failed |= self.check_pattern(rank, latency_pi),
            }
        }
        if failed != 0 {
            self.control.record_errors(failed);
        }
        Outcome {
            data_errors: failed != 0,
            alert: !self.ddrio_ext.commands_ok(),
        }
    }

    fn write_pattern(&mut self, rank: usize) {
        let cwl_ok = self.control.tcothp.read(TCOTHP::T_CWL_ADJ) == 0;
        let lanes = self.ddrio.lanes.iter().chain(&self.ddrio_ext.lanes);
        for (written, lane) in self.written[rank].iter_mut().zip(lanes) {
            *written = [&lane.low, &lane.high].map(|nibble| cwl_ok && nibble.write_ok(rank));
        }
    }

    /// Reads the pattern back, or the DRAM's own from its multi-purpose
    /// register. Returns a bit for every nibble that is wrong.
    fn check_pattern(&self, rank: usize, latency_pi: i32) -> u32 {
        let mpr = self.control.miscodtctl.is_set(MISCODTCTL::MPR_READS);
        let nibbles = self.lanes().flat_map(|lane| [&lane.low, &lane.high]);
        let written = self.written[rank].iter().flatten();
        nibbles
            .zip(written)
            .map(|(nibble, &written)| nibble.read_ok(rank, latency_pi) && (mpr || written))
            .enumerate()
            .filter(|&(_, ok)| !ok)
            .fold(0, |failed, (group, _)| failed | 1 << group)
    }
}

/// What a subsequence of a test does.
#[derive(Clone, Copy)]
enum Transfer {
    Read,
    Write,
}

#[derive(Device, Default)]
struct Sequence {
    #[reg(0x0)]
    subsequences: [Reg<u32, SUBSEQUENCE_CONTROL::Register>; 10],
    #[rest]
    rest: Latch<0x50>,
}

/// The Converged Pattern Generator and Checker, shared by the channels.
#[derive(Device, Default)]
struct Cpgc {
    #[reg(0x200)]
    control: Reg<u32, GLOBAL_CONTROL::Register>,
    #[reg(0x204, reset = GLOBAL_STATUS::DONE::SET.value)]
    status: Reg<u32, GLOBAL_STATUS::Register>,
    #[reg(0x208)]
    sequence_control: [Reg<u32, SEQUENCE_CONTROL::Register>; CHANNELS],
    /// Three bits per logical rank.
    #[reg(0x2ac)]
    physical_ranks: [Reg<u32>; CHANNELS],
    #[block(0x310, len = 0x50)]
    sequences: [Sequence; CHANNELS],
    #[reg(0x468)]
    base_address_hi: [Reg<u32, BASE_ADDRESS_HI::Register>; CHANNELS],
    #[rest]
    rest: Latch<0x1000>,
}

impl Cpgc {
    /// The physical rank a test on `channel` addresses.
    fn rank(&self, channel: usize) -> usize {
        let logical = self.base_address_hi[channel].read(BASE_ADDRESS_HI::LOGICAL_RANK);
        (self.physical_ranks[channel].get() >> (3 * logical) & 7) as usize
    }

    /// The subsequences that `channel` runs.
    fn test(&self, channel: usize) -> impl Iterator<Item = Transfer> {
        use SUBSEQUENCE_CONTROL::TYPE::Value as Type;

        let control = &self.sequence_control[channel];
        let first = control.read(SEQUENCE_CONTROL::FIRST_SUBSEQUENCE) as usize;
        let last = control.read(SEQUENCE_CONTROL::LAST_SUBSEQUENCE) as usize;
        let subsequences = self.sequences[channel].subsequences.iter();
        subsequences
            .take(last + 1)
            .skip(first)
            .filter_map(
                |control| match control.read_as_enum(SUBSEQUENCE_CONTROL::TYPE)? {
                    Type::Read => Some(Transfer::Read),
                    Type::Write => Some(Transfer::Write),
                },
            )
    }

    /// Changes one channel's bit in a field of the global status.
    fn set_status(&mut self, field: Field<u32, GLOBAL_STATUS::Register>, channel: usize, on: bool) {
        let bit = 1 << channel;
        let bits = self.status.read(field) & !bit | if on { bit } else { 0 };
        self.status.modify(field.val(bits));
    }
}

/// The test engine and the four channels it drives.
pub struct Dram {
    cpgc: PciFunction<Cpgc>,
    channels: [Channel; CHANNELS],
}

/// The functions of each channel, in the order [`Channel::new`] takes their
/// device IDs.
const CHANNEL_FUNCTIONS: [[Function; 4]; CHANNELS] = [
    [(0x14, 0), (0x14, 2), (0x14, 4), (0x14, 5)],
    [(0x14, 1), (0x14, 3), (0x14, 6), (0x14, 7)],
    [(0x15, 0), (0x15, 2), (0x17, 4), (0x17, 5)],
    [(0x15, 1), (0x15, 3), (0x17, 6), (0x17, 7)],
];
/// The test engine.
pub const CPGC: Function = (0x13, 1);

/// Finds the device behind a function, borrowed as `$($borrow)+`.
macro_rules! find {
    ($dram:ident, $function:ident, $($borrow:tt)+) => {{
        if $function == CPGC {
            return Some($($borrow)+ $dram.cpgc);
        }
        let mut places = CHANNEL_FUNCTIONS.iter().enumerate();
        let (channel, block) = places.find_map(|(channel, blocks)| {
            Some((channel, blocks.iter().position(|&block| block == $function)?))
        })?;
        let channel = $($borrow)+ $dram.channels[channel];
        Some(match block {
            0 => $($borrow)+ channel.control,
            1 => $($borrow)+ channel.data_path,
            2 => $($borrow)+ channel.ddrio,
            _ => $($borrow)+ channel.ddrio_ext,
        })
    }};
}

impl Dram {
    pub fn new() -> Self {
        Self {
            cpgc: PciFunction::new(system_peripheral(0x2f71)),
            channels: [
                Channel::new([0x2fb0, 0x2fb2, 0x2fbc, 0x2fbd]),
                Channel::new([0x2fb1, 0x2fb3, 0x2fbe, 0x2fbf]),
                Channel::new([0x2fb4, 0x2fb6, 0x2fb8, 0x2fb9]),
                Channel::new([0x2fb5, 0x2fb7, 0x2fba, 0x2fbb]),
            ],
        }
    }

    pub fn reset(&mut self) {
        self.cpgc.reset();
        self.channels.iter_mut().for_each(Channel::reset);
    }

    pub fn function(&self, function: Function) -> Option<&dyn Device> {
        find!(self, function, &)
    }

    pub fn function_mut(&mut self, function: Function) -> Option<&mut dyn Device> {
        find!(self, function, &mut)
    }

    /// Runs what a write to a [`CPGC`] register started.
    pub fn cpgc_written(&mut self, register: u64) {
        match register {
            0x200..0x204 => self.global_control(),
            0x208..0x218 => self.sequence((register - 0x208) as usize / 4),
            _ => {}
        }
    }

    fn global_control(&mut self) {
        if self.cpgc.control.is_set(GLOBAL_CONTROL::CLEAR_ERRORS) {
            self.cpgc.status.modify(GLOBAL_STATUS::ERROR::CLEAR);
            for channel in &mut self.channels {
                channel.control.clear_errors();
            }
        }
        if self.cpgc.control.is_set(GLOBAL_CONTROL::START_TEST) {
            for channel in 0..CHANNELS {
                if self.cpgc.sequence_control[channel].is_set(SEQUENCE_CONTROL::GLOBAL_ENABLE) {
                    self.run_test(channel);
                }
            }
            self.cpgc.status.modify(GLOBAL_STATUS::DONE::SET);
        }
        self.cpgc
            .control
            .modify(GLOBAL_CONTROL::START_TEST::CLEAR + GLOBAL_CONTROL::CLEAR_ERRORS::CLEAR);
    }

    /// Acts on a write to one channel's sequence control. START stays set
    /// until firmware clears it.
    fn sequence(&mut self, channel: usize) {
        use SEQUENCE_CONTROL::MODE::Value as Mode;

        let control = &mut self.cpgc.sequence_control[channel];
        let mode = control.read_as_enum(SEQUENCE_CONTROL::MODE);
        let start = control.is_set(SEQUENCE_CONTROL::START);
        let clear = control.is_set(SEQUENCE_CONTROL::CLEAR_ERRORS);
        control.modify(SEQUENCE_CONTROL::CLEAR_ERRORS::CLEAR);
        if clear {
            self.cpgc.set_status(GLOBAL_STATUS::ERROR, channel, false);
            self.channels[channel].control.clear_errors();
        }
        if start {
            match mode {
                Some(Mode::Test) => self.run_test(channel),
                Some(Mode::Cadb) if self.channels[channel].run_cadb() => self.alert(channel),
                Some(Mode::Cadb) | None => {}
            }
            self.cpgc.set_status(GLOBAL_STATUS::DONE, channel, true);
        }
    }

    fn run_test(&mut self, channel: usize) {
        let rank = self.cpgc.rank(channel);
        let outcome = self.channels[channel].run_test(rank, self.cpgc.test(channel));
        if outcome.data_errors {
            self.cpgc.set_status(GLOBAL_STATUS::ERROR, channel, true);
        }
        if outcome.alert {
            self.alert(channel);
        }
    }

    /// ALERT_N reaches the channel's own data path, and the VMSE error
    /// register of the first channel in the pair.
    fn alert(&mut self, channel: usize) {
        self.channels[channel]
            .data_path
            .alert
            .modify(ALERTSIGNAL::SEEN::SET);
        self.channels[channel & !1]
            .data_path
            .vmse_error
            .modify(VMSE_ERROR::CURRENT::SET);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::Width;

    /// Writes a register the way firmware does.
    fn write(dram: &mut Dram, function: Function, register: u64, value: u32) {
        let device = dram.function_mut(function).unwrap();
        device.write(register, Width::B4, value.into());
        if function == CPGC {
            dram.cpgc_written(register);
        }
    }

    fn read(dram: &mut Dram, function: Function, register: u64) -> u32 {
        let device = dram.function_mut(function).unwrap();
        device.read(register, Width::B4) as u32
    }

    /// Sends one command to module 0 of `channel` through the CADB.
    fn send(dram: &mut Dram, channel: usize, command: u32, bank: u32, address: u32, parity: u32) {
        let [control, ..] = CHANNEL_FUNCTIONS[channel];
        write(dram, control, 0x52c, 0);
        write(dram, control, 0x530, bank << 24 | address);
        write(dram, control, 0x534, parity << 31 | command << 12 | 0x3fe);
        write(dram, control, 0x504, 0);
        let sequencer = 0x208 + 4 * channel as u64;
        write(dram, CPGC, sequencer, 0x205);
        assert_eq!(read(dram, CPGC, sequencer), 0x201, "START stays set");
    }

    #[test]
    fn a_module_reports_bad_parity_once_rc0e_enables_the_check() {
        const PRECHARGE_ALL: (u32, u32, u32) = (0b1010, 0, 1 << 10);
        const RC0E_ENABLE: (u32, u32, u32) = (0b1000, 7, 0x0e1);
        let channel = 3;
        let [_, data_path, ..] = CHANNEL_FUNCTIONS[channel];
        let [_, pair, ..] = CHANNEL_FUNCTIONS[channel & !1];
        let mut dram = Dram::new();
        let mut run = |(command, bank, address): (u32, u32, u32), flip: u32| {
            let ones = command.count_ones() + bank.count_ones() + address.count_ones();
            send(
                &mut dram,
                channel,
                command,
                bank,
                address,
                (ones % 2) ^ flip,
            );
            (
                read(&mut dram, data_path, 0x164),
                read(&mut dram, pair, 0x308),
                read(&mut dram, data_path, 0x308),
            )
        };
        assert_eq!(run(PRECHARGE_ALL, 1), (0, 0, 0));
        assert_eq!(run(RC0E_ENABLE, 0), (0, 0, 0));
        assert_eq!(run(PRECHARGE_ALL, 0), (0, 0, 0));
        assert_eq!(run(PRECHARGE_ALL, 1), (1, 1 << 24, 0));

        // Only a one written to the bit itself clears it.
        let device = dram.function_mut(data_path).unwrap();
        device.write(0x165, Width::B1, 0xff);
        assert_eq!(read(&mut dram, data_path, 0x164) & 1, 1);
        write(&mut dram, data_path, 0x164, 1);
        assert_eq!(read(&mut dram, data_path, 0x164) & 1, 0);
    }

    #[test]
    fn write_leveling_finds_the_clock_edge() {
        let [_, _, ddrio, _] = CHANNEL_FUNCTIONS[0];
        let edge = StrobeTiming::synthetic(0, 0, 0).ck_edge as u32;
        let mut dram = Dram::new();
        let mut sample = |tx_dqs: u32| {
            write(&mut dram, ddrio, 0x240, tx_dqs << 9);
            write(&mut dram, ddrio, 0x2e8, 1 << 21 | 1 << 1);
            assert_eq!(read(&mut dram, ddrio, 0x2e8), 1 << 1, "the pulse ends");
            read(&mut dram, ddrio, 0x2a8) & 0x1ff
        };
        assert_eq!((sample(edge - 1), sample(edge)), (0, 16));
    }

    #[test]
    fn a_read_needs_fitting_delays_and_a_prior_write() {
        const READ: u32 = 0;
        const WRITE: u32 = 1;
        let [control, data_path, ddrio, ddrio_ext] = CHANNEL_FUNCTIONS[0];
        let mut dram = Dram::new();
        // Runs two subsequences and returns the nibbles in error.
        let test = |dram: &mut Dram, types: [u32; 2]| {
            write(dram, CPGC, 0x310, types[0] << 20);
            write(dram, CPGC, 0x314, types[1] << 20);
            write(dram, CPGC, 0x208, 1 << 19 | 1 << 8 | 1 << 2 | 1);
            let failed = read(dram, control, 0x56c);
            assert_eq!(read(dram, CPGC, 0x204), 0xf_0000 | u32::from(failed != 0));
            failed
        };
        write(&mut dram, data_path, 0x80, 65);
        write(&mut dram, data_path, 0x8c, 4);
        for lane in 0..=ECC_LANE {
            let (function, base) = match lane {
                0..7 => (ddrio, 0x200 * (lane as u64 + 1)),
                _ => (ddrio_ext, 0x200 * (lane as u64 - 6)),
            };
            for nibble in 0..2 {
                let timing = StrobeTiming::synthetic(lane, nibble, 0);
                let register = base + 0x100 * nibble as u64;
                let rx_dqs = timing.rx_dqs as u32;
                write(
                    &mut dram,
                    function,
                    register,
                    rx_dqs << 17 | rx_dqs << 10 | 24,
                );
                let tx_dqs = timing.ck_edge - QCLK_PI;
                let tx_dq = tx_dqs + timing.tx_dq_offset;
                write(
                    &mut dram,
                    function,
                    register + 0x40,
                    (tx_dqs << 9 | tx_dq) as u32,
                );
            }
        }
        assert_eq!(test(&mut dram, [READ, WRITE]), 0x3_ffff, "written too late");
        assert_eq!(test(&mut dram, [WRITE, READ]), 0);
        // One byte lane samples too late.
        write(&mut dram, ddrio, 0x200, 0);
        assert_eq!(test(&mut dram, [WRITE, READ]), 1);
    }
}
