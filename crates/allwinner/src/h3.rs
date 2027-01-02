//! The H3 and its H2+ variant: four Cortex-A7, of which only the one that
//! boots is there.

use femu_bus::{Clock, Device, Latch, Reg};
use tock_registers::register_bitfields;

use crate::OSC24M;
use crate::brom;
use crate::chip::{Block, Board, Chip, Clocks, Mapping, Pins, Spec, Variant};
use crate::clock::{MODULE_CLOCK, Off, Pll, module_rate};
use crate::dram::{Geometry, dw};
use crate::gic::{Gic, Part};
use crate::pio::Generation;
use crate::timer::WatchdogKind;

/// The Xunlong Orange Pi R1, with one 256 MiB DDR3 chip with 16 data lines.
pub const ORANGEPI_R1: Board = Board {
    dram: Geometry {
        dual_rank: false,
        row_bits: 14,
        bank_bits: 3,
        page: 2048,
        lanes: 2,
    },
    card_detect: Some((PF, 6)),
};

register_bitfields![u32,
    CPU_CLOCK [
        SOURCE OFFSET(16) NUMBITS(2) [
            Losc = 0,
            Osc24M = 1
            // 2 and 3 are the CPU PLL.
        ]
    ],
    AHB1_CLOCK [
        SOURCE OFFSET(12) NUMBITS(2) [
            PllPeriph = 3
        ]
    ],
    APB2_CLOCK [
        M OFFSET(0) NUMBITS(5) [],
        N OFFSET(16) NUMBITS(2) [],
        SOURCE OFFSET(24) NUMBITS(2) [
            Losc = 0,
            Osc24M = 1
            // 2 and 3 are the peripheral PLL.
        ]
    ],
    DRAM_CLOCK [
        UPDATE OFFSET(16) NUMBITS(1) [],
        RUNNING OFFSET(31) NUMBITS(1) []
    ]
];

/// A bus clock gate and the reset that goes with it, both in word 0 of their
/// arrays except for the UARTs.
const MMC0: u32 = 1 << 8;
const DRAM: u32 = 1 << 14;
const UART0: u32 = 1 << 16;
const PIO: u32 = 1 << 5;

/// The clock control unit.
#[derive(Device)]
pub struct Ccu {
    #[block(0x00, len = 4)]
    pll_cpu: Pll,
    #[block(0x08, len = 4)]
    pll_audio: Pll,
    #[block(0x10, len = 4)]
    pll_video: Pll,
    #[block(0x18, len = 4)]
    pll_ve: Pll,
    #[block(0x20, len = 4)]
    pll_ddr: Pll,
    #[block(0x28, len = 4)]
    pll_periph0: Pll,
    #[block(0x38, len = 4)]
    pll_gpu: Pll,
    #[block(0x44, len = 4)]
    pll_periph1: Pll,
    #[block(0x48, len = 4)]
    pll_de: Pll,
    #[reg(0x50, reset = 0x0001_0000)]
    cpu_axi: Reg<u32, CPU_CLOCK::Register>,
    #[reg(0x54, reset = 0x0000_1010)]
    ahb1_apb1: Reg<u32, AHB1_CLOCK::Register>,
    #[reg(0x58, reset = 0x0100_0000)]
    apb2: Reg<u32, APB2_CLOCK::Register>,
    #[reg(0x60)]
    gates: [Reg<u32>; 5],
    #[reg(0x88)]
    mmc0_clock: Reg<u32, MODULE_CLOCK::Register>,
    #[reg(0xf4, write = Self::dram_clock_written)]
    dram_clock: Reg<u32, DRAM_CLOCK::Register>,
    #[reg(0x2c0)]
    resets: [Reg<u32>; 3],
    #[reg(0x2d0)]
    apb1_reset: Reg<u32>,
    #[reg(0x2d8)]
    apb2_reset: Reg<u32>,
    #[rest]
    rest: Latch<0x400>,
}

impl Ccu {
    /// The new DRAM clock settings take effect at once.
    fn dram_clock_written(&mut self, _old: u32) {
        self.dram_clock.modify(DRAM_CLOCK::UPDATE::CLEAR);
    }

    /// The peripheral PLL at its usual output, 24 MHz * N * K / 2.
    fn periph0(&self) -> Option<u32> {
        self.pll_periph0.rate(2)
    }

    fn ahb_on(&self, device: u32) -> bool {
        self.gates[0].get() & self.resets[0].get() & device != 0
    }
}

impl Clocks for Ccu {
    fn new(clock: &Clock) -> Self {
        let pll = |reset| Pll::new(reset, clock.clone());
        let mut ccu = Self {
            pll_cpu: pll(0x0000_1000),
            pll_audio: pll(0x0003_5514),
            pll_video: pll(0x0300_6207),
            pll_ve: pll(0x0300_6207),
            pll_ddr: pll(0x0000_1000),
            pll_periph0: pll(0x0004_1811),
            pll_gpu: pll(0x0300_6207),
            pll_periph1: pll(0x0004_1811),
            pll_de: pll(0x0300_6207),
            cpu_axi: Reg::default(),
            ahb1_apb1: Reg::default(),
            apb2: Reg::default(),
            gates: Default::default(),
            mmc0_clock: Reg::default(),
            dram_clock: Reg::default(),
            resets: Default::default(),
            apb1_reset: Reg::default(),
            apb2_reset: Reg::default(),
            rest: Latch::default(),
        };
        ccu.reset();
        ccu
    }

    fn reaches<P>(&self, block: Block<P>) -> bool {
        // Without a clock on the buses, no register answers.
        let buses_run =
            !self.ahb1_apb1.matches_all(AHB1_CLOCK::SOURCE::PllPeriph) || self.pll_periph0.locked();
        buses_run
            && match block {
                Block::Mmc0 => self.ahb_on(MMC0),
                Block::DramController => self.ahb_on(DRAM),
                Block::Uart(n) => self.gates[3].get() & self.apb2_reset.get() & UART0 << n != 0,
                Block::Pio => self.gates[2].get() & PIO != 0,
                _ => true,
            }
    }

    fn cpu_runs(&self) -> bool {
        self.cpu_axi.read(CPU_CLOCK::SOURCE) < 2 || self.pll_cpu.locked()
    }

    /// The bus clock gate only matters to the registers: Linux turns it off.
    fn dram_runs(&self) -> bool {
        self.resets[0].get() & DRAM != 0
            && self.pll_ddr.locked()
            && self.dram_clock.is_set(DRAM_CLOCK::RUNNING)
    }

    fn mmc0_hz(&self) -> Option<u32> {
        module_rate(&self.mmc0_clock, self.periph0())
    }

    fn uart_hz(&self) -> Option<u32> {
        let source = match self.apb2.read_as_enum(APB2_CLOCK::SOURCE) {
            Some(APB2_CLOCK::SOURCE::Value::Losc) => 32_768,
            Some(APB2_CLOCK::SOURCE::Value::Osc24M) => OSC24M,
            None => self.periph0()?,
        };
        Some((source >> self.apb2.read(APB2_CLOCK::N)) / (self.apb2.read(APB2_CLOCK::M) + 1))
    }

    fn leave_boot_rom(&mut self) {
        self.gates[2].set(PIO);
    }
}

const MAP: &[Mapping<Part>] = &[
    (Block::Stored, 0x0100_0000, 0x1000, "de2_clocks"),
    (Block::Syscon, 0x01c0_0000, 0x1000, "syscon"),
    (Block::Mmc0, 0x01c0_f000, 0x1000, "mmc0"),
    (Block::Stored, 0x01c1_4000, 0x400, "sid"),
    (Block::Ccu, 0x01c2_0000, 0x400, "ccu"),
    (Block::Pio, 0x01c2_0800, 0x400, "pio"),
    (Block::Timers, 0x01c2_0c00, 0x100, "timers"),
    (Block::Uart(0), 0x01c2_8000, 0x400, "uart0"),
    (Block::Uart(1), 0x01c2_8400, 0x400, "uart1"),
    (Block::Uart(2), 0x01c2_8800, 0x400, "uart2"),
    (Block::Uart(3), 0x01c2_8c00, 0x400, "uart3"),
    (Block::Stored, 0x01c3_0000, 0x1000, "emac"),
    (Block::DramController, 0x01c6_2000, 0x2000, "dramc"),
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
    (Block::Stored, 0x01f0_0c00, 0x400, "r_intc"),
    (Block::Stored, 0x01f0_1400, 0x400, "prcm"),
    (Block::Stored, 0x01f0_2c00, 0x400, "r_pio"),
];

const PA: usize = 0;
pub(crate) const PF: usize = 5;

pub struct Sun8iH3;

impl Variant for Sun8iH3 {
    type Clocks = Ccu;
    type DramController = dw::Controller<dw::H3>;
    type Interrupts = Gic;
    type Processor = Off;

    const SPEC: Spec<Part> = Spec {
        map: MAP,
        more: &[],
        // SRAM A1.
        srams: &[(0, 0x1_0000)],
        chip: 0x1680,
        spl_len: 0x8000,
        slots: &[brom::SD, brom::SD_HIGH],
        dram_end: 0xc000_0000,
        pio: Generation::Sun4i,
        pio_banks: 7,
        uart0: Pins {
            pins: &[(PA, 4), (PA, 5)],
            function: 2,
        },
        uart_irqs: &[0, 1, 2, 3],
        card: Pins {
            pins: &[(PF, 0), (PF, 1), (PF, 2), (PF, 3), (PF, 4), (PF, 5)],
            function: 2,
        },
        mmc0_irq: 60,
        mmc_fifo: 0x200,
        timer_irqs: &[18, 19],
        watchdog: WatchdogKind::Sun6i,
    };
}

pub type H3 = Chip<Sun8iH3>;
