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
pub mod intc;
pub mod ipc;
pub mod machine;
pub mod rom;
pub mod scu;
pub mod security;
pub mod sli;
pub mod timer;

use std::io::Write;
use std::ops::Range;

use femu_bus::{Clock, Device, Hit, Line, Ram, Width};
use femu_core::uart::Uart;
use femu_sdhci::{SdhciConfig, SdhciController};
use femu_spi::{NorFlash, NorFlashConfig};

use self::caliptra::Caliptra;
use self::dram::{DdrPhy, Dramc, PhyGate};
use self::gic::Gic;
use self::intc::Intc;
use self::ipc::Ipc;
use self::scu::{Coprocessor, Revision, Scu0, Scu1, Straps};
use self::security::{Otp, Trng};
use self::sli::Sli;
use self::timer::{McuTimer, Watchdogs};
use crate::fmc::{Fmc, FmcCtrl, FmcFlashWindow};

pub use self::machine::Machine;

pub const DRAM_BASE: u64 = 0x4_0000_0000;
const SRAM0_BASE: u64 = 0x1000_0000;
const SRAM0_SIZE: usize = 0x2_0000;
const SSP_TCM_BASE: u64 = 0x1080_0000;
const SSP_TCM_SIZE: usize = 0x2000;
const SRAM1_BASE: u64 = rom::SRAM_BASE as u64;
const SRAM1_SIZE: usize = 0x4_0000;
/// The flash window of the firmware SPI controller.
const FMC_WINDOW: Range<u64> = 0x1_0000_0000..0x1_1000_0000;
/// The GIC interrupt that the first output of INTC0 raises.
const GIC_FROM_INTC: usize = 192;
const PHY_BASE: u64 = 0x1300_0000;

/// What the board decides about the chip.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub revision: Revision,
    pub straps: Straps,
    pub dram_size: usize,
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
    ram: Ram,
}

impl Passive {
    fn new(base: u64, len: u64, name: &'static str) -> Self {
        Self {
            at: base..base + len,
            name,
            ram: Ram::new(len as usize),
        }
    }
}

impl Device for Passive {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.ram.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.ram.write(offset, width, value);
    }

    fn storage_only(&self, _offset: u64) -> bool {
        true
    }

    fn reset(&mut self) {
        self.ram.as_mut_slice().fill(0);
    }
}

pub struct Ast2700 {
    pub config: Config,
    pub scu0: Scu0,
    pub scu1: Scu1,
    sli: Sli,
    dramc: Dramc,
    phy: DdrPhy,
    phy_gate: PhyGate,
    pub fmc: Fmc,
    fmc_ctrl: FmcCtrl,
    fmc_window: FmcFlashWindow,
    pub caliptra: Caliptra,
    pub gic: Gic,
    intc0: Intc,
    intc1: Intc,
    mcu_timer: McuTimer,
    pub mcu_timer_irq: Line,
    watchdogs: Watchdogs,
    /// The console of the BootMCU, TF-A, U-Boot and Linux.
    pub uart12: Uart,
    otp: Otp,
    trng: Trng,
    ipc1: Ipc,
    emmc: SdhciController,
    passive: Vec<Passive>,
    sram0: Ram,
    sram1: Ram,
    ssp_tcm: Ram,
    dram: Ram,
}

impl Ast2700 {
    pub fn new(config: Config, flash: Vec<u8>, clock: Clock, console: Box<dyn Write>) -> Self {
        let mut part = NorFlashConfig::w25q128jv();
        part.jedec_id = config.flash_id;
        let fmc = Fmc::ast2700(
            NorFlash::from_bytes(flash, part),
            clock.clone(),
            Line::new(),
        );
        let mcu_timer_irq = Line::new();
        let (mut intc0, mut intc1) = (Intc::cpu_die(), Intc::io_die());
        let mut gic = Gic::default();
        for (input, line) in intc1.outputs().into_iter().enumerate() {
            intc0.connect(0, input as u32, line);
        }
        for (output, line) in intc0.outputs().into_iter().enumerate() {
            gic.connect(GIC_FROM_INTC + output, line);
        }
        let uart12_irq = Line::new();
        intc1.connect(4, 18, uart12_irq.clone());
        Self {
            gic,
            intc0,
            intc1,
            config,
            scu0: Scu0::new(config.revision),
            scu1: Scu1::new(config.revision, config.straps),
            sli: Sli::default(),
            dramc: Dramc::default(),
            phy: DdrPhy::default(),
            phy_gate: PhyGate::default(),
            fmc_ctrl: fmc.ctrl_device(),
            fmc_window: fmc.flash_window(),
            fmc,
            caliptra: Caliptra::default(),
            mcu_timer: McuTimer::new(clock.clone(), mcu_timer_irq.clone()),
            mcu_timer_irq,
            watchdogs: Watchdogs::new(clock.clone()),
            otp: Otp::default(),
            trng: Trng::default(),
            ipc1: Ipc::new("ipc1", (0..8).map(|_| Line::new())),
            emmc: SdhciController::new(SdhciConfig::pci_v3(), clock, None),
            uart12: Uart::new(console)
                .with_register_shift(2)
                .with_interrupt(uart12_irq),
            passive: vec![
                Passive::new(0x1200_0000, 0x1000, "ahbc0"),
                Passive::new(0x12c0_1000, 0x1000, "darb"),
                Passive::new(0x140b_0000, 0x1000, "ahbc1"),
                Passive::new(0x1209_0000, 0x100, "emmc_top"),
                Passive::new(0x1214_0000, 0x1000, "prictrl0"),
                Passive::new(0x1410_0000, 0x1000, "prictrl1"),
                Passive::new(0x14c3_8000, 0x400, "edaf"),
            ],
            sram0: Ram::new(SRAM0_SIZE),
            sram1: Ram::new(SRAM1_SIZE),
            ssp_tcm: Ram::new(SSP_TCM_SIZE),
            dram: Ram::new(config.dram_size),
        }
    }

    /// Runs the mask ROMs. Returns where the BootMCU starts.
    pub fn boot_rom(&mut self) -> Result<u32, String> {
        let flash = self.fmc.image();
        let sram = self.sram1.as_mut_slice();
        let hand_off = rom::boot(self.config.revision, &flash, sram)?;
        self.caliptra.set_manifest(hand_off.manifest);
        self.scu1.hand_off();
        Ok(hand_off.entry)
    }

    /// Where `addr` of a master with 32-bit addresses is in the system map.
    pub fn map(&self, master: Master, addr: u32) -> u64 {
        let wide = u64::from(addr);
        match master {
            Master::BootMcu => match addr {
                0x2000_0000..0x3000_0000 => FMC_WINDOW.start + (wide - 0x2000_0000),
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
                    (Some(remap), _) => remap.target + u64::from(addr - remap.base),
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
        FMC_WINDOW.contains(&addr)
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
        if FMC_WINDOW.contains(&addr) {
            let offset = addr - FMC_WINDOW.start;
            let segment = self.fmc.segment(0);
            return segment.contains(&offset).then(|| {
                Hit::new(&mut self.fmc_window, offset - segment.start, "fmc_window").quiet()
            });
        }
        let (device, base, name): (&mut dyn Device, u64, &'static str) = match addr {
            0x1209_0100..0x1209_0200 => (&mut self.emmc, 0x1209_0100, "emmc"),
            0x1210_0000..0x1210_4000 => (&mut self.intc0, 0x1210_0000, "intc0"),
            0x12c0_0000..0x12c0_1000 => (&mut self.dramc, 0x12c0_0000, "dramc"),
            0x12c0_2000..0x12c0_3000 => (&mut self.scu0, 0x12c0_2000, "scu0"),
            0x12c1_7000..0x12c1_7600 => (&mut self.sli, 0x12c1_7000, "sli"),
            0x14c1_e000..0x14c1_e600 => (&mut self.sli, 0x14c1_e000 - Sli::IO_DIE, "sli"),
            0x1300_0000..0x1320_0000 => {
                return Some(Hit::new(&mut self.phy, addr - PHY_BASE, "ddrphy").quiet());
            }
            0x13c0_0000..0x13c0_0100 => (&mut self.phy_gate, 0x13c0_0000, "phygate"),
            0x1400_0000..0x1400_0200 => (&mut self.fmc_ctrl, 0x1400_0000, "fmc"),
            0x14c0_2000..0x14c0_3000 => (&mut self.scu1, 0x14c0_2000, "scu1"),
            0x14c0_7000..0x14c0_8000 => (&mut self.otp, 0x14c0_7000, "otp"),
            0x14c1_8000..0x14c1_9000 => (&mut self.intc1, 0x14c1_8000, "intc1"),
            0x14c3_3b00..0x14c3_3c00 => (&mut self.uart12, 0x14c3_3b00, "uart12"),
            0x14c3_6000..0x14c3_6040 => (&mut self.mcu_timer, 0x14c3_6000, "mcutimer"),
            0x14c3_7000..0x14c3_7400 => (&mut self.watchdogs, 0x14c3_7000, "wdt"),
            0x14c3_9000..0x14c3_9800 => (&mut self.ipc1, 0x14c3_9000, "ipc1"),
            0x14c3_b000..0x14c3_b040 => (&mut self.trng, 0x14c3_b000, "trng"),
            0x14c6_0000..0x14c8_0000 => (&mut self.caliptra, 0x14c6_0000, "caliptra"),
            _ => {
                let block = self.passive.iter_mut().find(|p| p.at.contains(&addr))?;
                let (base, name) = (block.at.start, block.name);
                (block, base, name)
            }
        };
        Some(Hit::new(device, addr - base, name))
    }

    pub fn tick(&mut self) {
        self.mcu_timer.tick();
        self.watchdogs.tick();
        self.service_flash_dma();
        self.intc1.sample();
        self.intc0.sample();
        self.gic.sample();
    }

    fn service_flash_dma(&mut self) {
        let dram_size = self.config.dram_size;
        let Self {
            fmc,
            dram,
            sram0,
            sram1,
            phy,
            ..
        } = self;
        // The PHY memory has side effects, so it gets the bytes afterwards.
        let mut for_phy = None;
        let mut bounce = Vec::new();
        fmc.service_dma_with(|addr, len| {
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
        ]
        .into_iter()
        .flatten()
        .min()
    }
}
