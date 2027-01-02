//! The H5: an H3 with four Cortex-A53 in place of the Cortex-A7, of which only
//! the one that boots is there. Its boot ROM is 32-bit code.

use femu_aarch64::{Context, Interrupts, Soc, Timer};
use femu_bus::{Clock, Device, Latch, Line, Reg};
use femu_gic::{Gic400, PPI_PHYS_TIMER, PPI_VIRT_TIMER, SPI_BASE};

use crate::OSC24M;
use crate::chip::{self, Block, Board, Chip, Mapping, Spec, Variant};
use crate::dram::{Geometry, dw};
use crate::gic::{Part, Registers};
use crate::h3::{Ccu, PF, Sun8iH3};

/// The Xunlong Orange Pi PC2, with two 512 MiB DDR3 chips with 16 data lines
/// each.
pub const ORANGEPI_PC2: Board = Board {
    dram: Geometry {
        dual_rank: false,
        row_bits: 15,
        bank_bits: 3,
        page: 4096,
        lanes: 4,
    },
    card_detect: Some((PF, 6)),
};

/// Where the boot ROM puts the image, in SRAM A1.
const ENTRY: u32 = 0x1_0000;
const PPI_HYP_TIMER: u32 = 26;
const PPI_SECURE_TIMER: u32 = 29;

/// The GIC of the H5, where TF-A keeps secure and non-secure software apart.
pub struct SecureGic {
    gic: Gic400,
    secure: Registers,
    non_secure: Registers,
}

impl chip::Interrupts for SecureGic {
    type Part = Part;
    type Origin = Context;

    fn new(_clock: &Clock) -> Self {
        let gic = Gic400::with_security();
        Self {
            secure: Registers {
                distributor: gic.distributor(),
                cpu_interface: gic.cpu_interface(),
            },
            non_secure: Registers {
                distributor: gic.distributor().into_non_secure(),
                cpu_interface: gic.cpu_interface().into_non_secure(),
            },
            gic,
        }
    }

    fn line(&self, number: u32) -> Line {
        self.gic.line(SPI_BASE + number)
    }

    fn part(&mut self, part: Part, origin: Context) -> &mut dyn Device {
        let registers = match origin.secure {
            true => &mut self.secure,
            false => &mut self.non_secure,
        };
        registers.part(part)
    }

    fn reset(&mut self) {
        self.gic.reset();
    }
}

/// The registers that control the processor.
#[derive(Device, Default)]
pub struct Cpucfg {
    /// The writable alias of `RVBAR` of the first core. Those of the others
    /// follow, which are not there.
    #[reg(0xa0)]
    rvbar: Reg<u64>,
    #[rest]
    rest: Latch<0x1000>,
}

/// What the H5 has besides the blocks of the H3.
const MAP: &[Mapping<Part>] = &[
    (Block::Processor, 0x0170_0000, 0x1000, "cpucfg"),
    (Block::Stored, 0x01f0_1c00, 0x400, "r_cpucfg"),
    (Block::Stored, 0x01c0_2000, 0x1000, "dma"),
    (Block::Stored, 0x01c2_3400, 0x400, "spc"),
];

pub struct Sun50iH5;

impl Variant for Sun50iH5 {
    type Clocks = Ccu;
    type DramController = dw::Controller<dw::H3>;
    type Interrupts = SecureGic;
    type Processor = Cpucfg;

    const SPEC: Spec<Part> = Spec {
        more: MAP,
        // SRAM A1, C and A2.
        srams: &[
            (ENTRY as u64, 0x8000),
            (0x1_8000, 0x2_8000),
            (0x4_4000, 0x1_0000),
        ],
        chip: 0x1718,
        ..Sun8iH3::SPEC
    };
}

pub type H5 = Chip<Sun50iH5>;

impl Soc for H5 {
    fn interrupts(&mut self) -> Interrupts {
        let signals = self.interrupts.gic.signals();
        Interrupts {
            irq: signals.irq,
            fiq: signals.fiq,
        }
    }

    fn timer_output(&mut self, timer: Timer, level: bool) {
        let number = match timer {
            Timer::Hypervisor => PPI_HYP_TIMER,
            Timer::Virtual => PPI_VIRT_TIMER,
            Timer::Secure => PPI_SECURE_TIMER,
            Timer::Physical => PPI_PHYS_TIMER,
        };
        self.interrupts.gic.line(number).set(level);
    }

    fn counter_hz(&self) -> u64 {
        OSC24M.into()
    }

    fn entry(&self) -> u32 {
        ENTRY
    }

    fn reset_vector(&self) -> u64 {
        self.processor.rvbar.get()
    }
}
