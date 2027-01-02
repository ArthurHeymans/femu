//! The A20: two Cortex-A7, of which only the one that boots is there.

use femu_bus::{Clock, Device, Latch, Reg};
use tock_registers::register_bitfields;

use crate::OSC24M;
use crate::brom;
use crate::chip::{Block, Board, Chip, Clocks, Mapping, Pins, Spec, Variant};
use crate::clock::{MODULE_CLOCK, Off, module_rate};
use crate::dram::{Geometry, sun4i};
use crate::gic::{Gic, Part};
use crate::pio::Generation;
use crate::timer::WatchdogKind;

/// The Banana Pi M1, with two 512 MiB DDR3 chips with 16 data lines each.
pub const BANANAPI_M1: Board = Board {
    dram: Geometry {
        dual_rank: false,
        row_bits: 15,
        bank_bits: 3,
        page: 4096,
        lanes: 4,
    },
    card_detect: Some((PH, 10)),
};

register_bitfields![u32,
    /// The PLLs of this generation do not say when they are locked.
    PLL [
        K OFFSET(4) NUMBITS(2) [],
        N OFFSET(8) NUMBITS(5) [],
        /// Only the DRAM PLL has it: the output to the DRAM.
        DRAM_OUT OFFSET(29) NUMBITS(1) [],
        ENABLE OFFSET(31) NUMBITS(1) []
    ],
    CPU_CLOCK [
        AHB_SOURCE OFFSET(6) NUMBITS(2) [
            Axi = 0
        ],
        SOURCE OFFSET(16) NUMBITS(2) [
            Losc = 0,
            Osc24M = 1,
            PllCpu = 2,
            PllPeriph = 3
        ]
    ],
    APB1_CLOCK [
        M OFFSET(0) NUMBITS(5) [],
        N OFFSET(16) NUMBITS(2) [],
        SOURCE OFFSET(24) NUMBITS(2) [
            Osc24M = 0,
            PllPeriph = 1,
            Losc = 2
        ]
    ]
];

const AHB_MMC0: u32 = 1 << 8;
const AHB_DRAM: u32 = 1 << 14;
const APB0_PIO: u32 = 1 << 5;
const APB1_UART0: u32 = 1 << 16;

/// The clock control unit.
#[derive(Device)]
pub struct Ccu {
    #[reg(0x00, reset = 0x2100_5000)]
    pll_cpu: Reg<u32, PLL::Register>,
    #[reg(0x20, reset = 0x1104_9280)]
    pll_ddr: Reg<u32, PLL::Register>,
    #[reg(0x28, reset = 0x2100_9911)]
    pll_periph: Reg<u32, PLL::Register>,
    #[reg(0x54, reset = 0x0001_0010)]
    cpu_ahb_apb0: Reg<u32, CPU_CLOCK::Register>,
    #[reg(0x58)]
    apb1: Reg<u32, APB1_CLOCK::Register>,
    #[reg(0x60)]
    ahb_gates: [Reg<u32>; 2],
    #[reg(0x68)]
    apb0_gates: Reg<u32>,
    #[reg(0x6c)]
    apb1_gates: Reg<u32>,
    #[reg(0x88)]
    mmc0_clock: Reg<u32, MODULE_CLOCK::Register>,
    #[rest]
    rest: Latch<0x400>,
}

impl Ccu {
    /// The peripheral PLL at its usual output, 24 MHz * N * K / 2.
    fn periph(&self) -> Option<u32> {
        let n = self.pll_periph.read(PLL::N);
        let k = self.pll_periph.read(PLL::K) + 1;
        self.pll_periph
            .is_set(PLL::ENABLE)
            .then_some(OSC24M * n * k / 2)
    }
}

impl Clocks for Ccu {
    fn new(_clock: &Clock) -> Self {
        let mut ccu = Self {
            pll_cpu: Reg::default(),
            pll_ddr: Reg::default(),
            pll_periph: Reg::default(),
            cpu_ahb_apb0: Reg::default(),
            apb1: Reg::default(),
            ahb_gates: Default::default(),
            apb0_gates: Reg::default(),
            apb1_gates: Reg::default(),
            mmc0_clock: Reg::default(),
            rest: Latch::default(),
        };
        ccu.reset();
        ccu
    }

    fn reaches<P>(&self, block: Block<P>) -> bool {
        // Without a clock on the buses, no register answers.
        let from_cpu = self.cpu_ahb_apb0.matches_all(CPU_CLOCK::AHB_SOURCE::Axi);
        (from_cpu || self.periph().is_some())
            && match block {
                Block::Mmc0 => self.ahb_gates[0].get() & AHB_MMC0 != 0,
                Block::DramController => self.ahb_gates[0].get() & AHB_DRAM != 0,
                Block::Uart(n) => self.apb1_gates.get() & APB1_UART0 << n != 0,
                Block::Pio => self.apb0_gates.get() & APB0_PIO != 0,
                _ => true,
            }
    }

    fn cpu_runs(&self) -> bool {
        match self.cpu_ahb_apb0.read_as_enum(CPU_CLOCK::SOURCE) {
            Some(CPU_CLOCK::SOURCE::Value::PllCpu) => self.pll_cpu.is_set(PLL::ENABLE),
            Some(CPU_CLOCK::SOURCE::Value::PllPeriph) => self.periph().is_some(),
            _ => true,
        }
    }

    fn dram_runs(&self) -> bool {
        self.pll_ddr.is_set(PLL::ENABLE) && self.pll_ddr.is_set(PLL::DRAM_OUT)
    }

    fn mmc0_hz(&self) -> Option<u32> {
        module_rate(&self.mmc0_clock, self.periph())
    }

    fn uart_hz(&self) -> Option<u32> {
        let source = match self.apb1.read_as_enum(APB1_CLOCK::SOURCE)? {
            APB1_CLOCK::SOURCE::Value::Osc24M => OSC24M,
            APB1_CLOCK::SOURCE::Value::PllPeriph => self.periph()?,
            APB1_CLOCK::SOURCE::Value::Losc => 32_768,
        };
        Some((source >> self.apb1.read(APB1_CLOCK::N)) / (self.apb1.read(APB1_CLOCK::M) + 1))
    }

    fn leave_boot_rom(&mut self) {
        self.apb0_gates.set(APB0_PIO);
    }
}

const MAP: &[Mapping<Part>] = &[
    (Block::Syscon, 0x01c0_0000, 0x1000, "syscon"),
    (Block::DramController, 0x01c0_1000, 0x1000, "dramc"),
    (Block::Mmc0, 0x01c0_f000, 0x1000, "mmc0"),
    (Block::Ccu, 0x01c2_0000, 0x400, "ccu"),
    (Block::Pio, 0x01c2_0800, 0x400, "pio"),
    (Block::Timers, 0x01c2_0c00, 0x100, "timers"),
    (Block::Uart(0), 0x01c2_8000, 0x400, "uart0"),
    (Block::Uart(1), 0x01c2_8400, 0x400, "uart1"),
    (Block::Uart(2), 0x01c2_8800, 0x400, "uart2"),
    (Block::Uart(3), 0x01c2_8c00, 0x400, "uart3"),
    (Block::Uart(4), 0x01c2_9000, 0x400, "uart4"),
    (Block::Uart(5), 0x01c2_9400, 0x400, "uart5"),
    (Block::Uart(6), 0x01c2_9800, 0x400, "uart6"),
    (Block::Uart(7), 0x01c2_9c00, 0x400, "uart7"),
    (Block::Stored, 0x01c6_0000, 0x1000, "high_speed_timer"),
    (
        Block::Interrupts(Part::Distributor),
        0x01c8_1000,
        0x1000,
        "gicd",
    ),
    (
        Block::Interrupts(Part::CpuInterface),
        0x01c8_2000,
        0x2000,
        "gicc",
    ),
];

const PB: usize = 1;
const PF: usize = 5;
const PH: usize = 7;

pub struct Sun7iA20;

impl Variant for Sun7iA20 {
    type Clocks = Ccu;
    type DramController = sun4i::Controller;
    type Interrupts = Gic;
    type Processor = Off;

    const SPEC: Spec<Part> = Spec {
        map: MAP,
        more: &[],
        // SRAM A1 to A4.
        srams: &[(0, 0xc000)],
        chip: 0x1651,
        spl_len: 0x8000,
        slots: &[brom::SD],
        dram_end: 0xc000_0000,
        pio: Generation::Sun4i,
        pio_banks: 9,
        uart0: Pins {
            pins: &[(PB, 22), (PB, 23)],
            function: 2,
        },
        uart_irqs: &[1, 2, 3, 4, 17, 18, 19, 20],
        card: Pins {
            pins: &[(PF, 0), (PF, 1), (PF, 2), (PF, 3), (PF, 4), (PF, 5)],
            function: 2,
        },
        mmc0_irq: 32,
        mmc_fifo: 0x100,
        timer_irqs: &[22, 23, 24, 25, 67, 68],
        watchdog: WatchdogKind::Sun4i,
    };
}

pub type A20 = Chip<Sun7iA20>;
