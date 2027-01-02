//! What the clock controllers of the chips have in common.

use femu_bus::{Clock, Device, Reg, Width};
use tock_registers::register_bitfields;

use crate::OSC24M;

register_bitfields![u32,
    pub PLL [
        K OFFSET(4) NUMBITS(2) [],
        N OFFSET(8) NUMBITS(5) [],
        /// Starts the DRAM PLL with new factors and clears itself.
        UPDATE OFFSET(20) NUMBITS(1) [],
        LOCK OFFSET(28) NUMBITS(1) [],
        ENABLE OFFSET(31) NUMBITS(1) []
    ],
    /// The clock of an SD/MMC host.
    pub MODULE_CLOCK [
        M OFFSET(0) NUMBITS(4) [],
        N OFFSET(16) NUMBITS(2) [],
        SOURCE OFFSET(24) NUMBITS(2) [
            Osc24M = 0,
            PllPeriph = 1
        ],
        ENABLE OFFSET(31) NUMBITS(1) []
    ]
];

/// How long a PLL takes to lock. The manuals ask software to wait for the lock
/// bit, and give no time. U-Boot waits for a few hundred instructions instead,
/// which take longer on hardware: there the processor runs at 24 MHz meanwhile.
pub(crate) const LOCK_NS: u64 = 200;

/// A PLL with its lock bit.
pub struct Pll {
    control: Reg<u32, PLL::Register>,
    reset: u32,
    clock: Clock,
    locked_at: u64,
}

impl Pll {
    pub fn new(reset: u32, clock: Clock) -> Self {
        Self {
            control: Reg::new(reset),
            reset,
            clock,
            locked_at: 0,
        }
    }

    pub fn locked(&self) -> bool {
        self.control.is_set(PLL::ENABLE) && self.clock.now() >= self.locked_at
    }

    /// The output of a PLL that runs at 24 MHz * N * K / `divider`, once it is
    /// locked.
    pub fn rate(&self, divider: u32) -> Option<u32> {
        let n = self.control.read(PLL::N) + 1;
        let k = self.control.read(PLL::K) + 1;
        self.locked().then(|| OSC24M * n * k / divider)
    }
}

impl Device for Pll {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        let lock = PLL::LOCK.val(self.locked().into());
        let mut value = self.control;
        value.modify(lock);
        value.get().into()
    }

    fn write(&mut self, _offset: u64, _width: Width, value: u64) {
        let old = self.control.get();
        self.control.set(value as u32);
        self.control.modify(PLL::UPDATE::CLEAR + PLL::LOCK::CLEAR);
        if self.control.get() != old {
            self.locked_at = self.clock.now() + LOCK_NS;
        }
    }

    fn reset(&mut self) {
        self.control.set(self.reset);
    }
}

/// The rate of a module clock that runs from the crystal or from `pll`.
pub fn module_rate(control: &Reg<u32, MODULE_CLOCK::Register>, pll: Option<u32>) -> Option<u32> {
    let source = match control.read_as_enum(MODULE_CLOCK::SOURCE)? {
        MODULE_CLOCK::SOURCE::Value::Osc24M => OSC24M,
        MODULE_CLOCK::SOURCE::Value::PllPeriph => pll?,
    };
    let divider = (control.read(MODULE_CLOCK::M) + 1) << control.read(MODULE_CLOCK::N);
    control
        .is_set(MODULE_CLOCK::ENABLE)
        .then(|| source / divider)
}

/// What a device looks like while its bus clock is off or it is in reset: it
/// drops writes and reads as zero. The log counts such accesses as gaps.
#[derive(Default)]
pub struct Off;

impl Device for Off {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        0
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn storage_only(&self, _offset: u64) -> bool {
        true
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("+{offset:#x} without a clock or in reset"))
    }
}
