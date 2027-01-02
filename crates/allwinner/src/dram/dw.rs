//! The DRAM controller of the H3, H5 and D1, a DesignWare one with its PHY.
//!
//! It is a stand-in where the analog side begins: read gate training finds the
//! lanes and ranks that are there and never fails on those, and nothing checks
//! delays, timings, drive strength or impedance.

use std::marker::PhantomData;

use femu_bus::{Device, Width};
use tock_registers::{LocalRegisterCopy, register_bitfields};

use super::Geometry;
use crate::chip::DramController;

register_bitfields![u32,
    COM_CONTROL [
        DUAL_RANK OFFSET(0) NUMBITS(1) [],
        EIGHT_BANKS OFFSET(2) NUMBITS(1) [],
        /// One less than the row bits.
        ROWS OFFSET(4) NUMBITS(4) [],
        /// Three less than the log of the page size in bytes.
        PAGE OFFSET(8) NUMBITS(4) [],
        FULL_WIDTH OFFSET(12) NUMBITS(1) [],
        TYPE OFFSET(16) NUMBITS(3) [
            Ddr3 = 3
        ]
    ],
    PHY_INIT [
        START OFFSET(0) NUMBITS(1) [],
        ZQ OFFSET(1) NUMBITS(1) [],
        PLL OFFSET(4) NUMBITS(1) [],
        DELAY_LINES OFFSET(5) NUMBITS(1) [],
        PHY_RESET OFFSET(6) NUMBITS(1) [],
        DRAM_RESET OFFSET(7) NUMBITS(1) [],
        DRAM_INIT OFFSET(8) NUMBITS(1) [],
        READ_GATE OFFSET(10) NUMBITS(1) [],
        CLEAR_STATUS OFFSET(27) NUMBITS(1) []
    ],
    PHY_STATUS [
        DONE OFFSET(0) NUMBITS(1) [],
        READ_GATE_ERROR OFFSET(22) NUMBITS(1) []
    ],
    TRAINING [
        RANKS OFFSET(24) NUMBITS(2) []
    ]
];

const CONTROL: usize = 0x0000;
/// The controller and PHY follow the common block after 4 KiB.
const PIR: usize = 0x1000;
const PGSR0: usize = 0x1010;
const STATR: usize = 0x1018;
const RFSHTMG: usize = 0x1090;
const DTCR: usize = 0x10c0;
const ZQDR: std::ops::RangeInclusive<usize> = 0x1148..=0x1150;
const LANES: usize = 0x1300;
const LANE_LEN: usize = 0x80;
const LANE_CONTROL: usize = 0x44;
const LANE_STATUS: usize = 0x48;
const LANE_COUNT: usize = 4;

/// What the PHY has to go through before the DRAM works: its PLL, its delay
/// lines, its reset, and the reset and initialization of the DRAM.
const STEPS: u32 = 1 << 4 | 1 << 5 | 1 << 6 | 1 << 7 | 1 << 8;
const READ_GATE: u32 = 1 << 10;

/// How the controller is built into a chip.
pub trait Flavor {
    /// The register with the bus masters that may use the DRAM, where the
    /// processor is one of them.
    const MASTERS: Option<usize>;
    /// The PHY only reads after its read gate was trained.
    const NEEDS_TRAINING: bool;
    /// Byte lanes of a bus at half its width.
    const HALF_LANES: u32;
}

/// With 32 data lines.
pub struct H3;

impl Flavor for H3 {
    const MASTERS: Option<usize> = Some(0x0094);
    const NEEDS_TRAINING: bool = true;
    const HALF_LANES: u32 = 2;
}

/// With 16 data lines. It can find the read gate as it goes, without training.
pub struct D1;

impl Flavor for D1 {
    const MASTERS: Option<usize> = None;
    const NEEDS_TRAINING: bool = false;
    const HALF_LANES: u32 = 1;
}

/// What the calibration against the external resistor finds: the middle of the
/// range. Boards differ here.
const IMPEDANCE: u32 = 0x0a0a_0a0a;

pub struct Controller<F> {
    flavor: PhantomData<F>,
    chips: Geometry,
    words: Vec<u32>,
    /// The steps that the PHY has done since its clocks run, apart from the
    /// training of the read gate.
    done: u32,
    status: LocalRegisterCopy<u32, PHY_STATUS::Register>,
    /// Whether the last training of the read gate worked, if there was one.
    trained: Option<bool>,
    trainings: u64,
    /// The clocks run and the block is out of reset.
    clocked: bool,
}

impl<F: Flavor> Controller<F> {
    fn lane(n: usize, register: usize) -> usize {
        LANES + n * LANE_LEN + register
    }

    fn word(&self, offset: usize) -> u32 {
        self.words[offset / 4]
    }

    /// The PHY goes through the steps in `steps`.
    fn initialize(&mut self, steps: LocalRegisterCopy<u32, PHY_INIT::Register>) {
        if steps.is_set(PHY_INIT::CLEAR_STATUS) {
            self.status.set(0);
        }
        if !steps.is_set(PHY_INIT::START) || !self.clocked {
            return;
        }
        if steps.is_set(PHY_INIT::ZQ) {
            self.words[ZQDR.start() / 4..=ZQDR.end() / 4].fill(IMPEDANCE);
        }
        self.done |= steps.get() & !READ_GATE;
        if steps.is_set(PHY_INIT::READ_GATE) {
            self.train_read_gate();
        }
        self.status.modify(PHY_STATUS::DONE::SET);
    }

    /// Nothing drives the strobe of a lane or rank that is not there.
    fn train_read_gate(&mut self) {
        let chips = self.chips;
        self.trainings += 1;
        let training = LocalRegisterCopy::<u32, TRAINING::Register>::new(self.word(DTCR));
        let asked = training.read(TRAINING::RANKS);
        let there = if chips.dual_rank { 3 } else { 1 };
        let mut failed = asked == 0;
        for lane in 0..LANE_COUNT {
            let on = self.word(Self::lane(lane, LANE_CONTROL)) & 1 != 0;
            let missing = match lane < chips.lanes as usize {
                true => asked & !there,
                false => asked,
            };
            let errors = if on { missing } else { 0 };
            self.words[Self::lane(lane, LANE_STATUS) / 4] = errors << 24;
            failed |= errors != 0;
        }
        // Software can clear the error, but that does not train anything.
        self.status
            .modify(PHY_STATUS::READ_GATE_ERROR.val(failed.into()));
        self.trained = Some(!failed);
    }
}

impl<F: Flavor> DramController for Controller<F> {
    fn new(chips: Geometry) -> Self {
        let mut new = Self {
            flavor: PhantomData,
            chips,
            words: vec![0; 0x2000 / 4],
            done: 0,
            status: LocalRegisterCopy::new(0),
            trained: None,
            trainings: 0,
            clocked: false,
        };
        new.reset();
        new
    }

    fn set_clocked(&mut self, clocked: bool) {
        if self.clocked && !clocked {
            self.reset();
        }
        self.clocked = clocked;
    }

    fn geometry(&self) -> Option<Geometry> {
        let trained = self.trained.unwrap_or(!F::NEEDS_TRAINING);
        let trained = trained && self.done & STEPS == STEPS;
        // Cells that nobody refreshes lose what they hold.
        let refreshed = self.word(RFSHTMG) >> 16 != 0;
        let open = F::MASTERS.is_none_or(|masters| self.word(masters) & 1 != 0);
        let control = LocalRegisterCopy::<u32, COM_CONTROL::Register>::new(self.word(CONTROL));
        let ddr3 = control.matches_all(COM_CONTROL::TYPE::Ddr3);
        (self.clocked && trained && refreshed && open && ddr3).then(|| Geometry {
            dual_rank: control.is_set(COM_CONTROL::DUAL_RANK),
            row_bits: control.read(COM_CONTROL::ROWS) + 1,
            bank_bits: 2 + control.read(COM_CONTROL::EIGHT_BANKS),
            page: 8 << control.read(COM_CONTROL::PAGE),
            lanes: F::HALF_LANES << control.read(COM_CONTROL::FULL_WIDTH),
        })
    }

    fn trainings(&self) -> u64 {
        self.trainings
    }
}

impl<F: Flavor> Device for Controller<F> {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let offset = offset as usize & !3;
        match offset {
            PGSR0 => self.status.get(),
            STATR => u32::from(self.done & 1 << 8 != 0),
            _ => self.word(offset),
        }
        .into()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let offset = offset as usize & !3;
        let value = value as u32;
        match offset {
            PIR => {
                // The start bit clears itself. The steps stay, for software that
                // sets it after them.
                self.words[offset / 4] = value & !1;
                self.initialize(LocalRegisterCopy::new(value));
            }
            PGSR0 | STATR => {}
            _ => self.words[offset / 4] = value,
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        let lane = (offset as usize).checked_sub(LANES);
        let lane = lane.filter(|at| *at < LANE_COUNT * LANE_LEN);
        !matches!(
            offset as usize,
            CONTROL | PIR | PGSR0 | STATR | RFSHTMG | DTCR
        ) && F::MASTERS != Some(offset as usize)
            && !lane.is_some_and(|at| matches!(at % LANE_LEN, LANE_CONTROL | LANE_STATUS))
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(
            match offset as usize {
                CONTROL => "com_control",
                at if F::MASTERS == Some(at) => "com_masters",
                PIR => "phy_init",
                PGSR0 => "phy_status",
                STATR => "status",
                RFSHTMG => "refresh_timing",
                DTCR => "training",
                _ => return None,
            }
            .into(),
        )
    }

    fn reset(&mut self) {
        self.words.fill(0);
        for lane in 0..LANE_COUNT {
            // All lanes are on.
            self.words[Self::lane(lane, LANE_CONTROL) / 4] = 1;
        }
        self.done = 0;
        self.trained = None;
        self.status.set(0);
    }
}
