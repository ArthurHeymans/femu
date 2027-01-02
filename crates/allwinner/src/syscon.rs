//! The system control block, which names the chip.

use femu_bus::{Device, Latch, Reg};
use tock_registers::register_bitfields;

register_bitfields![u32,
    VERSION [
        /// Shows the number of the chip in the upper half.
        UNLOCK OFFSET(15) NUMBITS(1) [],
        CHIP OFFSET(16) NUMBITS(16) []
    ]
];

#[derive(Device)]
pub struct Syscon {
    #[reg(0x24, mask = 0x8000, read = Self::read_version)]
    version: Reg<u32, VERSION::Register>,
    #[rest]
    rest: Latch<0x1000>,
    chip: u16,
}

impl Syscon {
    pub fn new(chip: u16) -> Self {
        Self {
            version: Reg::default(),
            rest: Latch::default(),
            chip,
        }
    }

    /// The revision in the lowest bits is zero, for the first one.
    fn read_version(&mut self) -> u32 {
        let mut shown = self.version;
        if shown.is_set(VERSION::UNLOCK) {
            shown.modify(VERSION::CHIP.val(self.chip.into()));
        }
        shown.get()
    }
}
