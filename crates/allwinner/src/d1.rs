//! The D1 with its T-Head C906.

use femu_bus::{Clock, Device, Latch, Reg};
use femu_riscv::c906::{Privilege, Soc};
use tock_registers::register_bitfields;

use crate::OSC24M;
use crate::brom;
use crate::chip::{Block, Board, Chip, Clocks, Mapping, Pins, Spec, Variant};
use crate::clock::{LOCK_NS, Off};
use crate::dram::{Geometry, dw};
use crate::pio::Generation;
use crate::plic::{Part, TheadInterrupts};
use crate::timer::WatchdogKind;

/// The Sipeed Lichee RV Dock, with one 512 MiB DDR3 chip with 16 data lines. Its
/// card slot has no detection that software could use.
pub const LICHEERV_DOCK: Board = Board {
    dram: Geometry {
        dual_rank: false,
        row_bits: 15,
        bank_bits: 3,
        page: 2048,
        lanes: 2,
    },
    card_detect: None,
};

/// Where the boot ROM puts the image, in SRAM A1.
const ENTRY: u64 = 0x2_0000;

register_bitfields![u32,
    PLL [
        /// Divides the input by two.
        INPUT_DIVIDER OFFSET(1) NUMBITS(1) [],
        /// One less than the factor, as for all here.
        N OFFSET(8) NUMBITS(8) [],
        /// The divider of the output at twice the usual rate.
        P0 OFFSET(16) NUMBITS(3) [],
        OUTPUT OFFSET(27) NUMBITS(1) [],
        LOCK OFFSET(28) NUMBITS(1) [],
        /// Without it, the lock bit stays clear.
        LOCK_ENABLE OFFSET(29) NUMBITS(1) [],
        LDO OFFSET(30) NUMBITS(1) [],
        ENABLE OFFSET(31) NUMBITS(1) []
    ],
    CPU_CLOCK [
        SOURCE OFFSET(24) NUMBITS(3) [
            Osc24M = 0,
            Losc = 1,
            Rc16M = 2,
            Periph800M = 3,
            Periph1x = 4,
            PllCpu = 5,
            Audio1 = 6
        ]
    ],
    BUS_CLOCK [
        M OFFSET(0) NUMBITS(5) [],
        N OFFSET(8) NUMBITS(2) [],
        SOURCE OFFSET(24) NUMBITS(2) [
            Osc24M = 0,
            Losc = 1,
            Psi = 2,
            Periph1x = 3
        ]
    ],
    CARD_CLOCK [
        M OFFSET(0) NUMBITS(4) [],
        N OFFSET(8) NUMBITS(2) [],
        SOURCE OFFSET(24) NUMBITS(3) [
            Osc24M = 0,
            Periph1x = 1,
            Periph2x = 2
        ],
        ENABLE OFFSET(31) NUMBITS(1) []
    ],
    DRAM_CLOCK [
        /// The module is out of reset.
        RELEASED OFFSET(30) NUMBITS(1) [],
        ENABLE OFFSET(31) NUMBITS(1) []
    ],
    /// Gates in the lower half, resets in the upper half.
    BUS_GATING [
        GATES OFFSET(0) NUMBITS(16) [],
        RESETS OFFSET(16) NUMBITS(16) []
    ]
];

/// A PLL, which says that it is locked if it was asked to.
struct Pll {
    control: Reg<u32, PLL::Register>,
    reset: u32,
    clock: Clock,
    locked_at: u64,
}

impl Pll {
    fn new(reset: u32, clock: Clock) -> Self {
        Self {
            control: Reg::new(reset),
            reset,
            clock,
            locked_at: 0,
        }
    }

    fn locked(&self) -> bool {
        let on = PLL::ENABLE::SET + PLL::LDO::SET;
        self.control.matches_all(on) && self.clock.now() >= self.locked_at
    }

    /// Whether others get its clock. It locks with its output off too.
    fn runs(&self) -> bool {
        self.locked() && self.control.is_set(PLL::OUTPUT)
    }

    /// 24 MHz * N / P0, while others get it.
    fn rate(&self) -> Option<u32> {
        let n = self.control.read(PLL::N) + 1;
        let p = self.control.read(PLL::P0) + 1;
        let input = OSC24M >> self.control.read(PLL::INPUT_DIVIDER);
        self.runs().then(|| input * n / p)
    }
}

impl Device for Pll {
    fn read(&mut self, _offset: u64, _width: femu_bus::Width) -> u64 {
        let shown = self.locked() && self.control.is_set(PLL::LOCK_ENABLE);
        let mut value = self.control;
        value.modify(PLL::LOCK.val(shown.into()));
        value.get().into()
    }

    fn write(&mut self, _offset: u64, _width: femu_bus::Width, value: u64) {
        let old = self.control;
        self.control.set(value as u32);
        self.control.modify(PLL::LOCK::CLEAR);
        let starts = !old.is_set(PLL::ENABLE) && self.control.is_set(PLL::ENABLE);
        if starts || old.read(PLL::N) != self.control.read(PLL::N) {
            self.locked_at = self.clock.now() + LOCK_NS;
        }
    }

    fn reset(&mut self) {
        self.control.set(self.reset);
    }
}

/// The clock control unit.
#[derive(Device)]
pub struct Ccu {
    #[block(0x000, len = 4)]
    pll_cpu: Pll,
    #[block(0x010, len = 4)]
    pll_ddr: Pll,
    #[block(0x020, len = 4)]
    pll_periph: Pll,
    #[block(0x040, len = 4)]
    pll_video0: Pll,
    #[block(0x048, len = 4)]
    pll_video1: Pll,
    #[block(0x058, len = 4)]
    pll_ve: Pll,
    #[block(0x078, len = 4)]
    pll_audio0: Pll,
    #[block(0x080, len = 4)]
    pll_audio1: Pll,
    #[reg(0x524)]
    apb1: Reg<u32, BUS_CLOCK::Register>,
    #[reg(0x800)]
    dram_clock: Reg<u32, DRAM_CLOCK::Register>,
    #[reg(0x80c)]
    dram_gating: Reg<u32, BUS_GATING::Register>,
    #[reg(0x830)]
    mmc0_clock: Reg<u32, CARD_CLOCK::Register>,
    #[reg(0x84c)]
    mmc_gating: Reg<u32, BUS_GATING::Register>,
    #[reg(0x90c)]
    uart_gating: Reg<u32, BUS_GATING::Register>,
    /// The clock of the C906. The one at 500h is for the Arm cores that the T113
    /// has in its place.
    #[reg(0xd00)]
    riscv_clock: Reg<u32, CPU_CLOCK::Register>,
    #[rest]
    rest: Latch<0x1000>,
}

/// Whether device `n` of a gating register has its clock and is out of reset.
fn on(gating: &Reg<u32, BUS_GATING::Register>, n: usize) -> bool {
    gating.read(BUS_GATING::GATES) & gating.read(BUS_GATING::RESETS) & 1 << n != 0
}

impl Clocks for Ccu {
    fn new(clock: &Clock) -> Self {
        let pll = |reset| Pll::new(reset, clock.clone());
        let mut ccu = Self {
            pll_cpu: pll(0x4a00_1000),
            pll_ddr: pll(0x4800_2301),
            pll_periph: pll(0x4821_6300),
            pll_video0: pll(0x4800_6203),
            pll_video1: pll(0x4800_6203),
            pll_ve: pll(0x4800_2301),
            pll_audio0: pll(0x4814_2a01),
            pll_audio1: pll(0x4841_7f00),
            apb1: Reg::default(),
            dram_clock: Reg::default(),
            dram_gating: Reg::default(),
            mmc0_clock: Reg::default(),
            mmc_gating: Reg::default(),
            uart_gating: Reg::default(),
            riscv_clock: Reg::default(),
            rest: Latch::default(),
        };
        ccu.reset();
        ccu
    }

    fn reaches<P>(&self, block: Block<P>) -> bool {
        match block {
            Block::Mmc0 => on(&self.mmc_gating, 0),
            Block::DramController => on(&self.dram_gating, 0),
            Block::Uart(n) => on(&self.uart_gating, n),
            _ => true,
        }
    }

    fn cpu_runs(&self) -> bool {
        match self.riscv_clock.read_as_enum(CPU_CLOCK::SOURCE) {
            Some(
                CPU_CLOCK::SOURCE::Value::Osc24M
                | CPU_CLOCK::SOURCE::Value::Losc
                | CPU_CLOCK::SOURCE::Value::Rc16M,
            ) => true,
            Some(CPU_CLOCK::SOURCE::Value::PllCpu) => self.pll_cpu.runs(),
            Some(CPU_CLOCK::SOURCE::Value::Audio1) => self.pll_audio1.runs(),
            Some(_) => self.pll_periph.runs(),
            None => false,
        }
    }

    fn dram_runs(&self) -> bool {
        self.dram_gating.read(BUS_GATING::RESETS) & 1 != 0
            && self.pll_ddr.runs()
            && self.dram_clock.is_set(DRAM_CLOCK::ENABLE)
            && self.dram_clock.is_set(DRAM_CLOCK::RELEASED)
    }

    fn mmc0_hz(&self) -> Option<u32> {
        let source = match self.mmc0_clock.read_as_enum(CARD_CLOCK::SOURCE)? {
            CARD_CLOCK::SOURCE::Value::Osc24M => OSC24M,
            CARD_CLOCK::SOURCE::Value::Periph1x => self.pll_periph.rate()? / 2,
            CARD_CLOCK::SOURCE::Value::Periph2x => self.pll_periph.rate()?,
        };
        let divided = source >> self.mmc0_clock.read(CARD_CLOCK::N);
        self.mmc0_clock
            .is_set(CARD_CLOCK::ENABLE)
            // Another divider by two comes after the one in the register.
            .then(|| divided / (self.mmc0_clock.read(CARD_CLOCK::M) + 1) / 2)
    }

    fn uart_hz(&self) -> Option<u32> {
        let source = match self.apb1.read_as_enum(BUS_CLOCK::SOURCE)? {
            BUS_CLOCK::SOURCE::Value::Osc24M => OSC24M,
            BUS_CLOCK::SOURCE::Value::Losc => 32_768,
            BUS_CLOCK::SOURCE::Value::Periph1x => self.pll_periph.rate()? / 2,
            // The clock of the PSI bus is not followed.
            BUS_CLOCK::SOURCE::Value::Psi => return None,
        };
        Some((source >> self.apb1.read(BUS_CLOCK::N)) / (self.apb1.read(BUS_CLOCK::M) + 1))
    }

    /// The peripheral PLL runs: oreboot found it at F8216300h on a Nezha.
    fn leave_boot_rom(&mut self) {
        self.pll_periph.control.set(0xe821_6300);
    }
}

const INTERRUPT_BASE: u64 = 0x1000_0000;

const MAP: &[Mapping<Part>] = &[
    (Block::Pio, 0x0200_0000, 0x800, "pio"),
    (Block::Ccu, 0x0200_1000, 0x1000, "ccu"),
    (Block::Timers, 0x0205_0000, 0x100, "timers"),
    (Block::Uart(0), 0x0250_0000, 0x400, "uart0"),
    (Block::Uart(1), 0x0250_0400, 0x400, "uart1"),
    (Block::Uart(2), 0x0250_0800, 0x400, "uart2"),
    (Block::Uart(3), 0x0250_0c00, 0x400, "uart3"),
    (Block::Uart(4), 0x0250_1000, 0x400, "uart4"),
    (Block::Uart(5), 0x0250_1400, 0x400, "uart5"),
    (Block::Syscon, 0x0300_0000, 0x1000, "syscon"),
    (Block::Stored, 0x0300_6000, 0x1000, "sid"),
    (Block::DramController, 0x0310_2000, 0x2000, "dramc"),
    (Block::Mmc0, 0x0402_0000, 0x1000, "mmc0"),
    (Block::Stored, 0x0500_0000, 0x1000, "de2_clocks"),
    (Block::Stored, 0x0601_0000, 0x1000, "riscv_cfg"),
    (Block::Stored, 0x0700_0000, 0x1000, "standby"),
    (Block::Stored, 0x0700_1000, 0x1000, "ppu"),
    (Block::Stored, 0x0701_0000, 0x1000, "prcm"),
    (Block::Stored, 0x0709_0000, 0x1000, "rtc"),
    (
        Block::Interrupts(Part::Plic),
        INTERRUPT_BASE,
        0x400_0000,
        "plic",
    ),
    (
        Block::Interrupts(Part::Clint),
        0x1400_0000,
        0x1_0000,
        "clint",
    ),
];

const PB: usize = 1;
const PF: usize = 5;

pub struct Sun20iD1;

impl Variant for Sun20iD1 {
    type Clocks = Ccu;
    type DramController = dw::Controller<dw::D1>;
    type Interrupts = TheadInterrupts;
    type Processor = Off;

    const SPEC: Spec<Part> = Spec {
        map: MAP,
        more: &[],
        // SRAM A1 and C.
        srams: &[(ENTRY, 0x2_9000)],
        chip: 0x1859,
        spl_len: 0x2_0000,
        slots: &[brom::SD, brom::SD_HIGH],
        dram_end: 0xc000_0000,
        pio: Generation::Sun20i,
        pio_banks: 7,
        uart0: Pins {
            pins: &[(PB, 8), (PB, 9)],
            function: 6,
        },
        // The numbers in the manual count from the first after the 16 that the
        // core keeps.
        uart_irqs: &[18, 19, 20, 21, 22, 23],
        card: Pins {
            pins: &[(PF, 0), (PF, 1), (PF, 2), (PF, 3), (PF, 4), (PF, 5)],
            function: 2,
        },
        mmc0_irq: 56,
        mmc_fifo: 0x200,
        timer_irqs: &[75, 76],
        watchdog: WatchdogKind::Sun20i,
    };
}

pub type D1 = Chip<Sun20iD1>;

impl Soc for D1 {
    fn interrupts(&mut self) -> u64 {
        self.interrupts.levels()
    }

    fn set_privilege(&mut self, privilege: Privilege) {
        self.interrupts.set_privilege(privilege);
    }

    fn time_hz(&self) -> u64 {
        OSC24M.into()
    }

    fn interrupt_base(&self) -> u64 {
        INTERRUPT_BASE
    }

    fn entry(&self) -> u64 {
        ENTRY
    }
}
