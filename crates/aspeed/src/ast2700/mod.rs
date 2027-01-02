//! ASPEED AST2700: two dies with processors of three instruction sets.
//!
//! The BootMCU, a RISC-V Ibex on the I/O die, starts first. It trains the
//! link between the dies and the DRAM, loads everything else from flash and
//! releases the four Cortex-A35 and the two Cortex-M4 (SSP and TSP) on the
//! CPU die. All of them reach the same devices, each through its own view of
//! the address map.

pub mod caliptra;
pub mod dram;
pub mod gic;
pub mod gpio;
pub mod i2c;
pub mod intc;
pub mod ipc;
pub mod machine;
pub mod rom;
pub mod scu;
pub mod security;
pub mod sli;
pub mod timer;

use std::cell::RefCell;
use std::io::Write;
use std::ops::Range;
use std::rc::Rc;

use femu_bus::{Clock, Device, DmaPort, Hit, Line, Ram, SparseRegs};
use femu_core::Audit;
use femu_core::uart::Uart;
use femu_sdhci::{SdhciConfig, SdhciController};
use femu_spi::{NorFlash, NorFlashConfig};

use self::caliptra::Caliptra;
use self::dram::{DdrPhy, Dramc, PhyGate};
use self::gic::Gic;
use self::gpio::Gpio;
use self::i2c::{I2c, Memory};
use self::intc::{Intc, Target};
use self::ipc::Ipc;
use self::scu::{Coprocessor, Revision, Scu0, Scu1, Straps};
use self::security::{Otp, Trng};
use self::sli::Sli;
use self::timer::{McuTimer, WatchdogReset, Watchdogs};
use crate::adc::Adc;
use crate::ast2600::Ast2600Mdio;
use crate::fan::Ast2600FanController;
use crate::fmc::{Fmc, FmcCtrl, FmcFlashWindow};
use crate::ftgmac100::{DmaMem, Ftgmac100};
use crate::rtl8211e::Rtl8211e;

pub use self::machine::Machine;

pub const DRAM_BASE: u64 = 0x4_0000_0000;
const SRAM0_BASE: u64 = 0x1000_0000;
const SRAM0_SIZE: usize = 0x2_0000;
const SSP_TCM_BASE: u64 = 0x1080_0000;
const SSP_TCM_SIZE: usize = 0x2000;
const SRAM1_BASE: u64 = rom::SRAM_BASE as u64;
const SRAM1_SIZE: usize = 0x4_0000;
/// The flash windows of all SPI controllers.
const FLASH_WINDOWS: Range<u64> = 0x1_0000_0000..0x3_0000_0000;
/// The GIC interrupt that the first output of INTC0 raises.
const GIC_FROM_INTC: usize = 192;
/// The first input of an NVIC that comes from INTC0.
const NVIC_FROM_INTC: usize = 160;
/// The first interrupt of the mailboxes on the CPU die.
const IPC0_INTERRUPT: usize = 100;
const PHY_BASE: u64 = 0x1300_0000;

/// The UARTs of the I/O die, 0x100 apart.
const UART_BASE: u64 = 0x14c3_3000;
const UART_END: u64 = UART_BASE + 0x100 * UARTS as u64;
const UART_NAMES: [&str; UARTS] = [
    "uart0", "uart1", "uart2", "uart3", "uart5", "uart6", "uart7", "uart8", "uart9", "uart10",
    "uart11", "uart12",
];

/// Blocks that firmware sets up and nothing here depends on.
const PASSIVE: &[(u64, u64, &str)] = &[
    (0x1101_0000, 0x3_0000, "dpmcu"),
    (0x1200_0000, 0x1000, "ahbc0"),
    (0x1201_0000, 0x1_0000, "usb0_phy"),
    (0x1202_0000, 0x1_0000, "usb1_phy"),
    (0x1206_0000, 0x4000, "usb_vhub"),
    (0x1209_0000, 0x100, "emmc_top"),
    (0x120a_0000, 0x2000, "video"),
    (0x120e_0000, 0x2_0000, "pcie"),
    (0x1211_0000, 0x2_0000, "bmc_device"),
    (0x1214_0000, 0x1000, "prictrl0"),
    (0x12c0_1000, 0x1000, "darb"),
    (0x12c0_4000, 0x4000, "xdma_mctp"),
    (0x12c0_8000, 0x1000, "ufs"),
    (0x12c0_9000, 0x1000, "gfx"),
    (0x12c0_a000, 0x1000, "dp"),
    (0x12c0_f000, 0x1000, "rtc"),
    (0x12c1_5000, 0x1000, "pcie_phy"),
    (0x12c1_8000, 0x2000, "pcie_uart_lpc"),
    (0x12c1_d000, 0x1000, "tdp"),
    (0x12c2_1000, 0x2000, "e2m"),
    (0x140b_0000, 0x1000, "ahbc1"),
    (0x140d_0000, 0x2_0000, "pcie2"),
    (0x1410_0000, 0x1000, "prictrl1"),
    (0x1411_0000, 0x1_4000, "usb2"),
    (0x14c0_4000, 0x1000, "chassis"),
    (0x14c0_5000, 0x2000, "espi"),
    (0x14c0_9000, 0x1000, "jtag"),
    (0x14c0_c000, 0x2000, "sgpio"),
    (0x14c1_2000, 0x1000, "uart_dma"),
    (0x14c1_9000, 0x2000, "xdma_mctp2"),
    (0x14c1_c000, 0x1000, "pcie2_phy"),
    (0x14c1_f000, 0x1000, "peci"),
    (0x14c2_0000, 0x1_0000, "i3c"),
    (0x14c3_0000, 0x3000, "lpc"),
    (0x14c3_4000, 0x2000, "ltpi"),
    (0x14c3_8000, 0x400, "edaf"),
    (0x14c3_c000, 0x1000, "sgpios"),
];

/// What the board decides about the chip.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub revision: Revision,
    pub straps: Straps,
    pub dram_size: usize,
    pub flash_size: usize,
    pub flash_id: [u8; 3],
}

impl Config {
    /// ASPEED's DC-SCM reference card: DDR4 and a 128 MiB W25Q01JV.
    pub const fn dcscm(revision: Revision) -> Self {
        Self {
            revision,
            straps: Straps {
                strap1: Straps::DDR4,
                strap2: Straps::FLASH_128M,
            },
            dram_size: 1 << 30,
            flash_size: 128 << 20,
            flash_id: [0xef, 0x40, 0x21],
        }
    }
}

/// Who drives the bus. Each sees the devices and the DRAM elsewhere.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Master {
    BootMcu,
    Ca35(usize),
    Coprocessor(Coprocessor),
}

impl Master {
    pub fn name(self) -> &'static str {
        match self {
            Self::BootMcu => "bootmcu",
            Self::Ca35(0) => "ca35.0",
            Self::Ca35(1) => "ca35.1",
            Self::Ca35(2) => "ca35.2",
            Self::Ca35(_) => "ca35.3",
            Self::Coprocessor(Coprocessor::Ssp) => "ssp",
            Self::Coprocessor(Coprocessor::Tsp) => "tsp",
        }
    }
}

/// A block whose registers only hold what firmware writes to them. The access
/// log marks them, so that nobody takes them for a model.
struct Passive {
    at: Range<u64>,
    name: &'static str,
    regs: SparseRegs,
}

/// An SPI controller with its registers and flash window.
struct Spi {
    /// The start of the window.
    window: u64,
    bus: Fmc,
    ctrl: FmcCtrl,
    flash: FmcFlashWindow,
}

impl Spi {
    const WINDOW_SIZE: u64 = 0x1000_0000;

    fn new(window: u64, flash: Vec<u8>, id: [u8; 3], clock: &Clock, irq: Line) -> Self {
        let mut part = NorFlashConfig::w25q128jv();
        part.jedec_id = id;
        let bus = Fmc::ast2700(NorFlash::from_bytes(flash, part), clock.clone(), irq);
        Self {
            window,
            ctrl: bus.ctrl_device(),
            flash: bus.flash_window(),
            bus,
        }
    }
}

/// What a bus without a driver reads as, instead of a flash ID.
const NO_FLASH: [u8; 3] = [0xff; 3];

/// The group of the UARTs in INTC1, and the bit of the first one.
const UART_GROUP: usize = 4;
const UART_FIRST_BIT: u32 = 7;
/// The register blocks of the I/O die, by number. UART4 is on the CPU die.
const UARTS: usize = 12;
const CONSOLE: usize = 11;

pub struct Ast2700 {
    pub config: Config,
    /// Boots whose firmware signature nobody checked.
    assumed_signatures: u64,
    pub scu0: Scu0,
    pub scu1: Scu1,
    sli: Sli,
    dramc: Dramc,
    phy: DdrPhy,
    phy_gate: PhyGate,
    /// The firmware SPI bus and three more.
    spi: [Spi; 4],
    pub caliptra: Caliptra,
    pub gic: Gic,
    intc0: Intc,
    intc1: Intc,
    /// The inputs of the interrupt controllers of the SSP and the TSP.
    nvic_lines: [Vec<(usize, Line)>; 2],
    mcu_timer: McuTimer,
    pub mcu_timer_irq: Line,
    watchdogs: Watchdogs,
    /// Those of the I/O die, in the order of [`UART_NAMES`].
    uarts: Vec<Uart>,
    uart4: Uart,
    pub i2c: I2c,
    pub gpio: Gpio,
    gpio_cpu_die: Gpio,
    pub adc: [Adc; 2],
    pub fans: Ast2600FanController,
    mdio: Ast2600Mdio,
    pub mac: [Ftgmac100; 2],
    otp: Otp,
    trng: Trng,
    ipc0: Ipc,
    ipc1: Ipc,
    emmc: SdhciController,
    passive: Vec<Passive>,
    sram0: Ram,
    sram1: Ram,
    ssp_tcm: Ram,
    dram: Ram,
}

/// Where the serial ports of the board lead.
pub struct Consoles {
    /// UART12: the BootMCU, TF-A, OP-TEE, U-Boot and Linux.
    pub main: Box<dyn Write>,
    /// UART4 on the CPU die, which the SSP uses.
    pub ssp: Box<dyn Write>,
    /// UART7, which the TSP uses.
    pub tsp: Box<dyn Write>,
}

impl Ast2700 {
    pub fn new(config: Config, flash: Vec<u8>, clock: Clock, consoles: Consoles) -> Self {
        let (mut intc0, mut intc1) = (Intc::cpu_die(), Intc::io_die());
        for target in Target::ALL {
            for (input, line) in intc1.outputs(target).into_iter().enumerate() {
                intc0.connect_for(target, 0, input as u32, line);
            }
        }
        let mut gic = Gic::default();
        for (output, line) in intc0.outputs(Target::Ca35).into_iter().enumerate() {
            gic.connect(GIC_FROM_INTC + output, line);
        }
        let mut nvic_lines = [Target::Ssp, Target::Tsp].map(|target| {
            let lines = intc0.outputs(target).into_iter().enumerate();
            lines
                .map(|(n, line)| (NVIC_FROM_INTC + n, line))
                .collect::<Vec<_>>()
        });
        // The devices of the CPU die reach every processor directly.
        let mut direct = |number: usize| {
            let line = Line::new();
            gic.connect(number, line.clone());
            for lines in &mut nvic_lines {
                lines.push((number, line.clone()));
            }
            line
        };
        let mut collected = |group: usize, bit: u32| {
            let line = Line::new();
            intc1.connect(group, bit, line.clone());
            line
        };

        let phy = Rc::new(RefCell::new(Rtl8211e::new(0)));

        // The boot flash is the only one that the card has.
        let mut flash = Some(flash);
        let spi = [0x1_0000_0000, 0x1_8000_0000, 0x2_0000_0000, 0x2_8000_0000];
        let mut spi = spi.into_iter().zip(25..).map(|(window, bit)| {
            let irq = collected(3, bit);
            match flash.take() {
                Some(flash) => Spi::new(window, flash, config.flash_id, &clock, irq),
                None => Spi::new(window, Vec::new(), NO_FLASH, &clock, irq),
            }
        });
        let spi = std::array::from_fn(|_| spi.next().expect("four windows"));

        let (mut main, mut tsp) = (Some(consoles.main), Some(consoles.tsp));
        let uarts = UART_NAMES.iter().zip(UART_FIRST_BIT..).map(|(&name, bit)| {
            let output = match name {
                "uart12" => main.take(),
                "uart7" => tsp.take(),
                _ => None,
            };
            Uart::new(output.unwrap_or_else(|| Box::new(std::io::sink())))
                .with_register_shift(2)
                .with_interrupt(collected(UART_GROUP, bit))
        });
        let uarts = uarts.collect();

        let mcu_timer_irq = Line::new();
        Self {
            config,
            assumed_signatures: 0,
            scu0: Scu0::new(config.revision),
            scu1: Scu1::new(config.revision, config.straps),
            sli: Sli::default(),
            dramc: Dramc::default(),
            phy: DdrPhy::default(),
            phy_gate: PhyGate::default(),
            spi,
            caliptra: Caliptra::default(),
            mcu_timer: McuTimer::new(clock.clone(), mcu_timer_irq.clone()),
            mcu_timer_irq,
            watchdogs: Watchdogs::new(clock.clone()),
            uarts,
            uart4: Uart::new(consoles.ssp)
                .with_register_shift(2)
                .with_interrupt(direct(8)),
            i2c: I2c::new((0..i2c::BUSES as u32).map(|bus| collected(2, bus))),
            gpio: Gpio::new(216, collected(2, 18)),
            gpio_cpu_die: Gpio::new(12, direct(11)),
            adc: std::array::from_fn(|_| Adc::ast2600()),
            fans: Ast2600FanController::new(clock.clone()),
            mdio: Ast2600Mdio::new(0, phy.clone()),
            mac: [0, 1].map(|n| {
                let mac = Ftgmac100::new(clock.clone(), collected(UART_GROUP, n))
                    .with_wide_dma((DRAM_BASE >> 32) as u32);
                // The card has a PHY on the first one only.
                if n == 0 {
                    mac.with_shared_phy(phy.clone())
                } else {
                    mac
                }
            }),
            otp: Otp::default(),
            trng: Trng::default(),
            // Mailboxes from and to the other processors.
            ipc0: Ipc::new("ipc0", (0..16).map(|block| direct(IPC0_INTERRUPT + block))),
            ipc1: Ipc::new("ipc1", (0..8).map(|block| collected(5, 14 + block))),
            emmc: SdhciController::new(SdhciConfig::pci_v3(), clock, None),
            passive: PASSIVE
                .iter()
                .map(|&(base, len, name)| Passive {
                    at: base..base + len,
                    name,
                    regs: SparseRegs::new(),
                })
                .collect(),
            sram0: Ram::new(SRAM0_SIZE),
            sram1: Ram::new(SRAM1_SIZE),
            ssp_tcm: Ram::new(SSP_TCM_SIZE),
            dram: Ram::new(config.dram_size),
            nvic_lines,
            gic,
            intc0,
            intc1,
        }
    }

    pub fn flash(&self) -> &Fmc {
        &self.spi[0].bus
    }

    pub fn console(&mut self) -> &mut Uart {
        &mut self.uarts[CONSOLE]
    }

    /// When a flash chip will be done that software does nothing but ask for
    /// its status.
    pub fn flash_awaited(&mut self) -> Option<u64> {
        self.spi.iter_mut().find_map(|spi| spi.bus.take_poll())
    }

    /// The interrupt inputs of a coprocessor.
    pub fn nvic_levels(&self, which: Coprocessor) -> femu_arm::cortex_m::InterruptLevels {
        let mut levels = femu_arm::cortex_m::InterruptLevels::default();
        for (number, line) in &self.nvic_lines[which as usize] {
            levels[number / 32] |= u32::from(line.level()) << (number % 32);
        }
        levels
    }

    pub fn take_reset(&mut self) -> Option<WatchdogReset> {
        self.watchdogs.take_fired()
    }

    /// What a watchdog does to the chip. The flash, the one-time programmable
    /// memory and what is in the DRAM stay. A reset of the SoC leaves alone
    /// what its mask spares, which this model resets too.
    pub fn reset(&mut self, cause: WatchdogReset) {
        self.scu0.watchdog_reset(cause);
        self.scu1.watchdog_reset(cause);
        self.gic.reset();
        self.watchdogs.watchdog_reset();
        let devices: [&mut dyn Device; 19] = [
            &mut self.sli,
            &mut self.dramc,
            &mut self.phy,
            &mut self.phy_gate,
            &mut self.caliptra,
            &mut self.intc0,
            &mut self.intc1,
            &mut self.mcu_timer,
            &mut self.uart4,
            &mut self.i2c,
            &mut self.gpio,
            &mut self.gpio_cpu_die,
            &mut self.fans,
            &mut self.mdio,
            &mut self.otp,
            &mut self.trng,
            &mut self.ipc0,
            &mut self.ipc1,
            &mut self.emmc,
        ];
        for device in devices {
            device.reset();
        }
        self.spi.iter_mut().for_each(|spi| spi.ctrl.reset());
        self.uarts.iter_mut().for_each(Device::reset);
        self.adc.iter_mut().for_each(Device::reset);
        self.mac.iter_mut().for_each(Device::reset);
        self.passive.iter_mut().for_each(|block| block.regs.clear());
    }

    /// Runs the mask ROMs. Returns where the BootMCU starts.
    pub fn boot_rom(&mut self) -> Result<u32, String> {
        let flash = self.flash().image();
        let sram = self.sram1.as_mut_slice();
        let hand_off = rom::boot(self.config.revision, &flash, sram)?;
        self.assumed_signatures += 1;
        self.caliptra.set_manifest(hand_off.manifest);
        self.scu1.hand_off();
        Ok(hand_off.entry)
    }

    /// Where `addr` of a master with 32-bit addresses is in the system map.
    pub fn map(&self, master: Master, addr: u32) -> u64 {
        let wide = u64::from(addr);
        match master {
            Master::BootMcu => match addr {
                0x2000_0000..0x3000_0000 => self.spi[0].window + (wide - 0x2000_0000),
                0x3000_0000..0x4000_0000 => self.spi[1].window + (wide - 0x3000_0000),
                0x8000_0000.. => {
                    let window = self.scu1.bootmcu_window(addr >> 30 & 1 != 0);
                    window + (wide & 0x3fff_ffff)
                }
                _ => wide,
            },
            Master::Coprocessor(which) => {
                let remaps = self.scu0.remaps(which);
                let hit = remaps
                    .into_iter()
                    .find(|remap| addr.wrapping_sub(remap.base) < remap.size);
                match (hit, addr) {
                    (Some(remap), _) => remap.target + u64::from(addr.wrapping_sub(remap.base)),
                    // The AHB matrix is above the DRAM windows.
                    (None, 0x6000_0000..0xe000_0000) => wide - 0x6000_0000,
                    (None, _) => wide,
                }
            }
            Master::Ca35(_) => wide,
        }
    }

    #[inline]
    pub fn dram(&mut self) -> &mut [u8] {
        self.dram.as_mut_slice()
    }

    pub fn is_flash(addr: u64) -> bool {
        FLASH_WINDOWS.contains(&addr)
    }

    /// Whether `addr` belongs to the GIC, which only the A35 cores reach.
    pub fn is_gic(addr: u64) -> bool {
        (Gic::DISTRIBUTOR..Gic::REDISTRIBUTORS + 0x8_0000).contains(&addr)
    }

    /// The memory at `addr` and the offset of `addr` in it.
    #[inline]
    pub fn memory(&mut self, addr: u64) -> Option<(&mut [u8], usize)> {
        let (ram, base) = match addr {
            DRAM_BASE.. => {
                // Accesses past the end wrap, which firmware sizes it by.
                let offset = (addr - DRAM_BASE) as usize % self.config.dram_size;
                return Some((self.dram.as_mut_slice(), offset));
            }
            0x1000_0000..0x1002_0000 => (&mut self.sram0, SRAM0_BASE),
            0x1080_0000..0x1080_2000 => (&mut self.ssp_tcm, SSP_TCM_BASE),
            0x14b8_0000..0x14bc_0000 => (&mut self.sram1, SRAM1_BASE),
            _ => return None,
        };
        Some((ram.as_mut_slice(), (addr - base) as usize))
    }

    /// The device behind `addr`, which is not memory.
    pub fn device(&mut self, addr: u64) -> Option<Hit<'_>> {
        if FLASH_WINDOWS.contains(&addr) {
            let mut buses = self.spi.iter_mut();
            let spi =
                buses.find(|spi| (spi.window..spi.window + Spi::WINDOW_SIZE).contains(&addr))?;
            let offset = addr - spi.window;
            // The flash is on the first of the chip selects.
            let segment = spi.bus.segment(0);
            return segment
                .contains(&offset)
                .then(|| Hit::new(&mut spi.flash, offset - segment.start, "flash").quiet());
        }
        if let UART_BASE..UART_END = addr {
            let (n, offset) = ((addr - UART_BASE) / 0x100, addr % 0x100);
            let uart = self.uarts.get_mut(n as usize)?;
            return Some(Hit::new(uart, offset, UART_NAMES[n as usize]));
        }
        if let 0x1400_0000..0x1404_0000 = addr {
            let (n, offset) = ((addr >> 16 & 3) as usize, addr & 0xffff);
            let name = ["fmc", "spi0", "spi1", "spi2"][n];
            return (offset < 0x200).then(|| Hit::new(&mut self.spi[n].ctrl, offset, name));
        }
        let (device, base, name): (&mut dyn Device, u64, &'static str) = match addr {
            0x1209_0100..0x1209_0200 => (&mut self.emmc, 0x1209_0100, "emmc"),
            0x1210_0000..0x1210_4000 => (&mut self.intc0, 0x1210_0000, "intc0"),
            0x12c0_0000..0x12c0_1000 => (&mut self.dramc, 0x12c0_0000, "dramc"),
            0x12c0_2000..0x12c0_3000 => (&mut self.scu0, 0x12c0_2000, "scu0"),
            0x12c1_1000..0x12c1_2000 => (&mut self.gpio_cpu_die, 0x12c1_1000, "gpio0"),
            0x12c1_a000..0x12c1_a100 => (&mut self.uart4, 0x12c1_a000, "uart4"),
            0x12c1_c000..0x12c1_d000 => (&mut self.ipc0, 0x12c1_c000, "ipc0"),
            0x12c1_7000..0x12c1_7600 => (&mut self.sli, 0x12c1_7000, "sli"),
            0x14c1_e000..0x14c1_e600 => (&mut self.sli, 0x14c1_e000 - Sli::IO_DIE, "sli"),
            0x1300_0000..0x1320_0000 => {
                return Some(Hit::new(&mut self.phy, addr - PHY_BASE, "ddrphy").quiet());
            }
            0x13c0_0000..0x13c0_0100 => (&mut self.phy_gate, 0x13c0_0000, "phygate"),
            0x1404_0000..0x1404_0020 => (&mut self.mdio, 0x1404_0000, "mdio"),
            0x1405_0000..0x1405_0200 => (&mut self.mac[0], 0x1405_0000, "mac0"),
            0x1406_0000..0x1406_0200 => (&mut self.mac[1], 0x1406_0000, "mac1"),
            0x140c_0000..0x140c_0100 => (&mut self.fans, 0x140c_0000, "pwm"),
            0x14c0_0000..0x14c0_0100 => (&mut self.adc[0], 0x14c0_0000, "adc0"),
            0x14c0_0100..0x14c0_0200 => (&mut self.adc[1], 0x14c0_0100, "adc1"),
            0x14c0_2000..0x14c0_3000 => (&mut self.scu1, 0x14c0_2000, "scu1"),
            0x14c0_7000..0x14c0_8000 => (&mut self.otp, 0x14c0_7000, "otp"),
            0x14c0_b000..0x14c0_c000 => (&mut self.gpio, 0x14c0_b000, "gpio1"),
            0x14c0_f000..0x14c1_0100 => (&mut self.i2c, 0x14c0_f000, "i2c"),
            0x14c1_8000..0x14c1_9000 => (&mut self.intc1, 0x14c1_8000, "intc1"),
            0x14c3_6000..0x14c3_6040 => (&mut self.mcu_timer, 0x14c3_6000, "mcutimer"),
            0x14c3_7000..0x14c3_7400 => (&mut self.watchdogs, 0x14c3_7000, "wdt"),
            0x14c3_9000..0x14c3_9800 => (&mut self.ipc1, 0x14c3_9000, "ipc1"),
            0x14c3_b000..0x14c3_b040 => (&mut self.trng, 0x14c3_b000, "trng"),
            0x14c6_0000..0x14c8_0000 => (&mut self.caliptra, 0x14c6_0000, "caliptra"),
            _ => {
                let block = self.passive.iter_mut().find(|p| p.at.contains(&addr))?;
                let (base, name) = (block.at.start, block.name);
                (&mut block.regs, base, name)
            }
        };
        Some(Hit::new(device, addr - base, name))
    }

    /// Adds what the model only pretended, or refused, to the audit.
    fn report_gaps(&self, audit: &mut Audit) {
        let assumed = [
            ("ddrphy training", self.phy.assumed_trainings),
            ("dramc commands to the DRAM", self.dramc.assumed_commands),
            ("dramc self test", self.dramc.assumed_tests),
            ("boot firmware signature", self.assumed_signatures),
            (
                "caliptra manifest signature",
                self.caliptra.assumed_signatures,
            ),
        ];
        for (what, count) in assumed.into_iter().filter(|(_, count)| *count > 0) {
            audit.gaps.insert(format!("AssumedSuccess {what}"), count);
        }
        for (command, count) in &self.caliptra.unmodelled {
            let key = format!("Unmodelled caliptra command {command}");
            audit.gaps.insert(key, *count);
        }
    }

    pub fn tick(&mut self) {
        self.mcu_timer.tick();
        self.watchdogs.tick();
        for n in 0..self.spi.len() {
            self.service_flash_dma(n);
        }
        self.i2c.service(&mut Dram(&mut self.dram));
        // Service the cardless controller's timers without granting DMA access.
        self.emmc.process(&mut DmaPort::new(&mut self.dram, false));
        // All of the DRAM has the same upper address bits.
        let mut memory = DmaMem::new(0, self.dram.as_mut_slice(), u32::MAX, &mut []);
        for mac in &mut self.mac {
            mac.tick(&mut memory);
        }
        self.fans.tick();
        self.intc1.sample();
        self.intc0.sample();
        self.gic.sample();
    }

    fn service_flash_dma(&mut self, n: usize) {
        let dram_size = self.config.dram_size;
        let Self {
            spi,
            dram,
            sram0,
            sram1,
            phy,
            ..
        } = self;
        // The PHY memory has side effects, so it gets the bytes afterwards.
        let mut for_phy = None;
        let mut bounce = Vec::new();
        spi[n].bus.service_dma_with(|addr, len| {
            let (ram, base) = match addr {
                DRAM_BASE.. => (dram, DRAM_BASE),
                0x1000_0000..0x1002_0000 => (sram0, SRAM0_BASE),
                0x14b8_0000..0x14bc_0000 => (sram1, SRAM1_BASE),
                0x1300_0000..0x1320_0000 => {
                    for_phy = Some(addr - PHY_BASE);
                    bounce.resize(len, 0);
                    return Some(&mut bounce[..]);
                }
                _ => return None,
            };
            let start = (addr - base) as usize % dram_size;
            ram.as_mut_slice().get_mut(start..start.checked_add(len)?)
        });
        if let Some(offset) = for_phy {
            phy.load(offset, &bounce);
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        [
            self.mcu_timer.next_event_ns(),
            self.watchdogs.next_event_ns(),
            self.emmc.next_event_ns(),
        ]
        .into_iter()
        .flatten()
        .min()
    }
}

/// The DRAM as DMA engines address it.
struct Dram<'a>(&'a mut Ram);

impl Memory for Dram<'_> {
    fn bytes(&mut self, addr: u64, len: usize) -> Option<&mut [u8]> {
        let start = usize::try_from(addr.checked_sub(DRAM_BASE)?).ok()?;
        self.0
            .as_mut_slice()
            .get_mut(start..start.checked_add(len)?)
    }
}
