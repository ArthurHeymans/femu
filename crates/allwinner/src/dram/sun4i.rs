//! The DRAM controller of the A10 and A20.
//!
//! It is a stand-in where the analog side begins: data training finds the
//! lanes and ranks that are there and never fails on those, and nothing checks
//! delays, timings, drive strength or impedance.

use femu_bus::{Device, Latch, Reg};
use tock_registers::register_bitfields;

use super::Geometry;
use crate::chip::DramController;

register_bitfields![u32,
    CONFIGURATION [
        /// Keeps the interface timing module in reset.
        ITM_OFF OFFSET(28) NUMBITS(1) [],
        /// Trains the read gate and clears itself.
        TRAIN OFFSET(30) NUMBITS(1) [],
        /// Initializes the DRAM and clears itself.
        INITIALIZE OFFSET(31) NUMBITS(1) []
    ],
    CHIPS [
        TYPE OFFSET(0) NUMBITS(1) [
            Ddr2 = 0,
            Ddr3 = 1
        ],
        /// Data lines of a chip, in bytes.
        CHIP_LANES OFFSET(1) NUMBITS(2) [],
        /// 256 Mbit, doubled this many times.
        DENSITY OFFSET(3) NUMBITS(3) [],
        /// One less than the bytes of the bus.
        LANES OFFSET(6) NUMBITS(3) [],
        /// One less than the ranks.
        RANKS OFFSET(10) NUMBITS(2) []
    ],
    STATUS [
        TRAINING_ERROR OFFSET(20) NUMBITS(1) []
    ],
    REFRESH [
        INTERVAL OFFSET(8) NUMBITS(16) []
    ],
    DLL [
        RUNNING OFFSET(30) NUMBITS(1) [],
        DISABLED OFFSET(31) NUMBITS(1) []
    ],
    IMPEDANCE [
        DONE OFFSET(31) NUMBITS(1) []
    ],
    MODE [
        RESET_RELEASED OFFSET(12) NUMBITS(1) [],
        CLOCK_OUT OFFSET(16) NUMBITS(1) []
    ]
];

#[derive(Device)]
#[device(reset = Self::forget)]
pub struct Controller {
    #[reg(0x00, write = Self::configured)]
    configuration: Reg<u32, CONFIGURATION::Register>,
    #[reg(0x04)]
    chips: Reg<u32, CHIPS::Register>,
    #[reg(0x0c)]
    status: Reg<u32, STATUS::Register>,
    #[reg(0x10)]
    refresh: Reg<u32, REFRESH::Register>,
    /// The calibration against the external resistor is done at once.
    #[reg(0xb0, ro, reset = IMPEDANCE::DONE::SET.value)]
    impedance: Reg<u32, IMPEDANCE::Register>,
    /// One for the commands, and one for each lane.
    #[reg(0x204)]
    dlls: [Reg<u32, DLL::Register>; 5],
    #[reg(0x230)]
    mode: Reg<u32, MODE::Register>,
    #[rest]
    rest: Latch<0x1000>,

    there: Geometry,
    clocked: bool,
    /// The DRAM went through its initialization, and then the training worked.
    initialized: bool,
    trained: bool,
    trainings: u64,
}

impl Controller {
    fn forget(&mut self) {
        self.initialized = false;
        self.trained = false;
    }

    /// The chips that firmware described.
    fn described(&self) -> Option<Geometry> {
        let chip_lanes = self.chips.read(CHIPS::CHIP_LANES);
        let lanes = self.chips.read(CHIPS::LANES) + 1;
        let density = self.chips.read(CHIPS::DENSITY);
        let ranks = self.chips.read(CHIPS::RANKS);
        let ddr3 = self.chips.matches_all(CHIPS::TYPE::Ddr3);
        // Chips have eight banks and 1024 columns. The rest is rows.
        (ddr3 && matches!(chip_lanes, 1 | 2) && ranks < 2).then(|| Geometry {
            dual_rank: ranks == 1,
            row_bits: 13 + density - chip_lanes,
            bank_bits: 3,
            page: 1024 * u64::from(lanes),
            lanes,
        })
    }

    fn configured(&mut self, _old: u32) {
        if !self.clocked {
            return;
        }
        if self.configuration.is_set(CONFIGURATION::INITIALIZE) {
            self.configuration.modify(CONFIGURATION::INITIALIZE::CLEAR);
            self.trained = false;
            self.initialized = self.mode.is_set(MODE::CLOCK_OUT)
                && self.mode.is_set(MODE::RESET_RELEASED)
                && self.described().is_some();
        }
        if self.configuration.is_set(CONFIGURATION::TRAIN) {
            self.configuration.modify(CONFIGURATION::TRAIN::CLEAR);
            self.train();
        }
    }

    /// Nothing drives the strobe of a lane or rank that is not there.
    fn train(&mut self) {
        self.trainings += 1;
        let described = self.described().filter(|_| self.initialized);
        self.trained = described.is_some_and(|asked| {
            let mut dlls = self.dlls.iter().take(1 + asked.lanes as usize);
            let dlls_run = dlls.all(|dll| dll.is_set(DLL::RUNNING) && !dll.is_set(DLL::DISABLED));
            let there = asked.lanes <= self.there.lanes && asked.dual_rank <= self.there.dual_rank;
            dlls_run && there
        });
        let failed = STATUS::TRAINING_ERROR.val((!self.trained).into());
        self.status.modify(failed);
    }
}

impl DramController for Controller {
    fn new(there: Geometry) -> Self {
        let mut new = Self {
            configuration: Reg::default(),
            chips: Reg::default(),
            status: Reg::default(),
            refresh: Reg::default(),
            impedance: Reg::default(),
            dlls: Default::default(),
            mode: Reg::default(),
            rest: Latch::default(),
            there,
            clocked: false,
            initialized: false,
            trained: false,
            trainings: 0,
        };
        new.reset();
        new
    }

    fn set_clocked(&mut self, clocked: bool) {
        if self.clocked && !clocked {
            self.forget();
        }
        self.clocked = clocked;
    }

    fn geometry(&self) -> Option<Geometry> {
        let runs = self.clocked
            && self.trained
            && self.mode.is_set(MODE::CLOCK_OUT)
            && !self.configuration.is_set(CONFIGURATION::ITM_OFF);
        // Cells that nobody refreshes lose what they hold.
        let refreshed = self.refresh.read(REFRESH::INTERVAL) != 0;
        self.described().filter(|_| runs && refreshed)
    }

    fn trainings(&self) -> u64 {
        self.trainings
    }
}
