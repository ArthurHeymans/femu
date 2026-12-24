//! ASPEED AST2600 BMC SoC model implementing [`femu_arm::Soc`].
//!
//! Uses a Cortex-A7 (ARMv7-A) CPU with GIC-400 (`0x4046_0000`), 88 KiB internal
//! SRAM (`0x1000_0000`), FMC/SPI1/SPI2 flash windows, AST2600 SCU/SDMC/WDT, and
//! shared ASPEED UART/Timer/GPIO/I2C/LPC/FTGMAC100/ADC/Fan peripherals.

use std::io::Write;

use femu_arm::{MemAccess, Soc};
use femu_bus::{Clock, Device, Hit, Latch, Ram, Width};
use femu_core::KcsBmcSide;
use femu_core::uart::Uart;

use crate::adc::Adc;
use crate::fan::FanController;
use crate::fmc::{Fmc, FmcCtrl, FmcFlashWindow};
use crate::ftgmac100::{DmaMem, Ftgmac100};
use crate::gic::{
    Gic400, Gicc, Gicd, IRQ_GPIO0, IRQ_GPIO1, IRQ_I2C_BASE, IRQ_LPC, IRQ_MAC1, IRQ_MAC2, IRQ_MAC3,
    IRQ_MAC4, IRQ_TIMER1, IRQ_TIMER2, IRQ_TIMER3, IRQ_UART1, IRQ_UART2, IRQ_UART3, IRQ_UART4,
    IRQ_UART5, PPI_PHYS_TIMER, PPI_VIRT_TIMER,
};
use crate::gpio::Gpio;
use crate::i2c::AspeedI2c;
use crate::lpc::Lpc;
use crate::rtl8211e::Rtl8211e;
use crate::scu::Wdt;
use crate::timer::Timers;
use crate::{SdhciStub, ScratchBlock};

/// AST2600 GIC-400 base address (reported via Cortex-A7 `CBAR`).
pub const GIC_BASE: u32 = 0x4046_0000;
/// 88 KiB internal SRAM (`0x1000_0000`, used by U-Boot SPL).
pub const SRAM_BASE: u32 = 0x1000_0000;
pub const SRAM_SIZE: usize = 88 * 1024;
/// SDRAM base (`0x8000_0000`); default 512 MiB (fits alongside a 2 GiB host in wasm32).
pub const SDRAM_BASE: u32 = 0x8000_0000;
pub const SDRAM_SIZE: usize = 512 * 1024 * 1024;
/// FMC CE0 flash window (`0x2000_0000`, up to 128 MiB).
pub const FMC_CE0_BASE: u32 = 0x2000_0000;
/// SPI1 CE0 (host flash) window (`0x3000_0000`).
pub const SPI1_CE0_BASE: u32 = 0x3000_0000;

/// AST2600 SCU unlock key (`SCU000`).
const SCU_KEY: u32 = 0x1688_a8a8;
/// AST2600 SDMC unlock key (`MCR000`).
const SDMC_KEY: u32 = 0xfc60_0309;
/// AST2600-A3 silicon revision (`SCU004` / `SCU014`).
pub const AST2600_A3_REV: u32 = 0x0503_0303;

/// AST2600 System Control Unit (`0x1e6e_2000`, 4 KiB).
pub struct Ast2600Scu {
    unlocked: bool,
    regs: [u32; 0x400],
    rng: u32,
    hwstrap1: u32,
    hwstrap2: u32,
}

impl Ast2600Scu {
    pub fn new(hwstrap1: u32, hwstrap2: u32) -> Self {
        let mut s = Self {
            unlocked: false,
            regs: [0; 0x400],
            rng: 0x2468_ace1,
            hwstrap1,
            hwstrap2,
        };
        s.reset();
        s
    }

    fn set(&mut self, offset: usize, val: u32) {
        self.regs[offset / 4] = val;
    }
}

impl Device for Ast2600Scu {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let off = (offset & !3) as usize;
        match off {
            0x000 => u64::from(u32::from(self.unlocked)),
            // PLL extended parameter registers: bit 31 = PLL locked
            0x204 | 0x214 | 0x224 | 0x244 | 0x254 => u64::from(self.regs[off / 4] | (1 << 31)),
            0x524 => {
                self.rng = self.rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                u64::from(self.rng)
            }
            _ => self.regs.get(off / 4).copied().map(u64::from).unwrap_or(0),
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let off = (offset & !3) as usize;
        let v = value as u32;
        if off == 0x000 {
            self.unlocked = v == SCU_KEY;
            return;
        }
        if !self.unlocked {
            return;
        }
        match off {
            // SCU500/SCU510 HWSTRAP1/2: W1S; SCU504/SCU514: W1C
            0x500 => self.regs[0x500 / 4] |= v,
            0x504 => self.regs[0x500 / 4] &= !v,
            0x510 => self.regs[0x510 / 4] |= v,
            0x514 => self.regs[0x510 / 4] &= !v,
            // Reset clear registers (W1C on corresponding set register)
            0x044 => self.regs[0x040 / 4] &= !v,
            0x054 => self.regs[0x050 / 4] &= !v,
            // Clock stop clear registers
            0x084 => self.regs[0x080 / 4] &= !v,
            0x094 => self.regs[0x090 / 4] &= !v,
            _ if off / 4 < self.regs.len() => self.regs[off / 4] = v,
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.unlocked = false;
        self.regs.fill(0);
        self.set(0x004, AST2600_A3_REV); // Silicon revision ID
        self.set(0x014, AST2600_A3_REV); // Silicon revision ID alias
        self.set(0x064, 0x0000_0001); // System reset log: power-on reset
        self.set(0x074, 0x0000_0001); // SRST# log
        // HPLL (1200 MHz), APLL (800 MHz), MPLL (400 MHz), DPLL, EPLL
        self.set(0x200, 0x1000_405f); // HPLL
        self.set(0x210, 0x1000_403f); // APLL
        self.set(0x220, 0x1008_405f); // MPLL
        self.set(0x240, 0x1000_405f); // EPLL
        self.set(0x300, 0x0000_0000); // Clock selection 1
        self.set(0x304, 0x0000_0000); // Clock selection 2
        self.set(0x310, 0x0000_0000); // Clock selection 4
        self.set(0x500, self.hwstrap1);
        self.set(0x510, self.hwstrap2);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("scu_{:#05x}", offset & !3))
    }
}

/// AST2600 SDRAM Memory Controller (`0x1e6e_0000`, 4 KiB).
pub struct Ast2600Sdmc {
    unlocked: bool,
    regs: [u32; 0x200],
}

impl Default for Ast2600Sdmc {
    fn default() -> Self {
        let mut s = Self {
            unlocked: false,
            regs: [0; 0x200],
        };
        s.reset();
        s
    }
}

impl Device for Ast2600Sdmc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let off = (offset & !3) as usize;
        match off {
            0x00 => u64::from(u32::from(self.unlocked)),
            // DDR4 PHY training eye-window results (phy_status base 0x400: +0x50, +0x68, +0x7c, +0x88, +0x90, +0xc8)
            0x450 | 0x468 | 0x47c | 0x488 | 0x490 | 0x4c8 => 0x0080_0080,
            _ => self.regs.get(off / 4).copied().map(u64::from).unwrap_or(0),
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let off = (offset & !3) as usize;
        let v = value as u32;
        if off == 0x00 {
            self.unlocked = v == SDMC_KEY;
            return;
        }
        if !self.unlocked {
            return;
        }
        if off / 4 < self.regs.len() {
            self.regs[off / 4] = v;
        }
        // MCR04: keep size bits reflecting 512 MiB (bits[1:0] = 0b01) and DDR4 (bit 4)
        if off == 0x04 {
            self.regs[1] = (v & !0x03) | 0x01;
        }
        // MCR60: bit 0 starts DDR4 PHY init and self-clears once complete.
        if off == 0x60 && (v & 1) != 0 {
            self.regs[0x60 / 4] &= !1;
        }
        // MCR70: BIST / ECC init finishes immediately (bit 12 = done, bit 13 = 0 pass).
        if off == 0x70 && (v & ((1 << 9) | 1)) != 0 {
            self.regs[0x70 / 4] = (v & !1) | (1 << 12);
        }
    }

    fn reset(&mut self) {
        self.unlocked = false;
        self.regs.fill(0);
        // AST2600 MCR04: DDR4, 512 MiB (bits[1:0] = 0b01 = 512 MiB on AST2600), 16 MiB VGA
        self.regs[1] = 0x0000_0015;
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("sdmc_{:#04x}", offset & !3))
    }
}

/// Board configuration for [`Ast2600`].
#[derive(Clone, Copy, Debug)]
pub struct Ast2600Config {
    pub hwstrap1: u32,
    pub hwstrap2: u32,
    pub fmc_jedec_id: [u8; 3],
    pub spi1_jedec_id: [u8; 3],
    pub mac_phy_addr: Option<(usize, u8)>,
}

impl Ast2600Config {
    /// Tyan S8040GM2NE: 64 MiB BMC flash, 32 MiB host flash, MAC0/MAC3.
    pub const fn s8040() -> Self {
        Self {
            // AST2600: 25 MHz CLKIN, SPI boot, MAC0 RGMII, MAC3 RMII
            hwstrap1: 0x0000_00c0,
            hwstrap2: 0x0000_0000,
            fmc_jedec_id: [0x20, 0xba, 0x20], // MT25QL512ABB (64 MiB)
            spi1_jedec_id: [0xef, 0x40, 0x19],
            mac_phy_addr: Some((0, 0)),
        }
    }

    /// MSI S4056 (MS-S378): 128 MiB BMC flash, 32 MiB host flash, MAC1 RGMII.
    pub const fn s4056() -> Self {
        Self {
            hwstrap1: 0x0000_00c0,
            hwstrap2: 0x0000_0000,
            fmc_jedec_id: [0x20, 0xba, 0x21], // MT25QL01G (128 MiB)
            spi1_jedec_id: [0xef, 0x40, 0x19],
            mac_phy_addr: Some((1, 0)),
        }
    }
}

pub struct Ast2600 {
    pub gic: Gic400,
    gicd: Gicd,
    gicc: Gicc,
    pub fmc: Fmc,
    fmc_ctrl: FmcCtrl,
    fmc_win: FmcFlashWindow,
    pub spi1: Fmc,
    spi1_ctrl: FmcCtrl,
    spi1_win: FmcFlashWindow,
    pub scu: Ast2600Scu,
    pub sdmc: Ast2600Sdmc,
    pub sram: Ram,
    pub sdram: Ram,
    pub gpio0: Gpio,
    pub gpio1: Gpio,
    pub timers: Timers,
    pub wdt: Wdt,
    pub lpc: Lpc,
    pub uart1: Uart,
    pub uart2: Uart,
    pub uart3: Uart,
    pub uart4: Uart,
    pub uart5: Uart,
    pub i2c: AspeedI2c,
    pub mac0: Ftgmac100,
    pub mac1: Ftgmac100,
    pub mac2: Ftgmac100,
    pub mac3: Ftgmac100,
    pub adc0: Adc,
    pub adc1: Adc,
    pub fans: FanController,
    sdhci_scratch: SdhciStub,
    misc_scratch: ScratchBlock,
    sbc_scratch: Latch<0x100>,
}

impl Ast2600 {
    pub fn new(
        config: Ast2600Config,
        bmc_flash: Vec<u8>,
        host_flash: Option<femu_spi::NorFlash>,
        clock: Clock,
        console: Box<dyn Write>,
        kcs3: Option<KcsBmcSide>,
        kcs4: Option<KcsBmcSide>,
    ) -> Self {
        let gic = Gic400::new();
        let gicd = gic.distributor();
        let gicc = gic.cpu_interface();

        let timers = Timers::new(
            clock.clone(),
            gic.line(IRQ_TIMER1),
            gic.line(IRQ_TIMER2),
            gic.line(IRQ_TIMER3),
        );
        let mut mac0 = Ftgmac100::new(clock.clone(), gic.line(IRQ_MAC1));
        let mut mac1 = Ftgmac100::new(clock.clone(), gic.line(IRQ_MAC2));
        let mut mac2 = Ftgmac100::new(clock.clone(), gic.line(IRQ_MAC3));
        let mut mac3 = Ftgmac100::new(clock.clone(), gic.line(IRQ_MAC4));
        if let Some((idx, addr)) = config.mac_phy_addr {
            let phy = Rtl8211e::new(addr);
            match idx {
                0 => mac0 = mac0.with_phy(phy),
                1 => mac1 = mac1.with_phy(phy),
                2 => mac2 = mac2.with_phy(phy),
                3 => mac3 = mac3.with_phy(phy),
                _ => {}
            }
        }
        let fmc = Fmc::ast2500_fmc(bmc_flash, config.fmc_jedec_id, clock.clone());
        let fmc_ctrl = fmc.ctrl_device();
        let fmc_win = fmc.flash_window();
        let spi1 = match host_flash {
            Some(nor) => Fmc::from_nor_flash(nor),
            None => Fmc::new(Vec::new(), config.spi1_jedec_id),
        };
        let spi1_ctrl = spi1.ctrl_device();
        let spi1_win = spi1.flash_window();

        let uart1 = Uart::new(Box::new(std::io::sink()))
            .with_register_shift(2)
            .with_interrupt(gic.line(IRQ_UART1));
        let uart2 = Uart::new(Box::new(std::io::sink()))
            .with_register_shift(2)
            .with_interrupt(gic.line(IRQ_UART2));
        let uart3 = Uart::new(Box::new(std::io::sink()))
            .with_register_shift(2)
            .with_interrupt(gic.line(IRQ_UART3));
        let uart4 = Uart::new(Box::new(std::io::sink()))
            .with_register_shift(2)
            .with_interrupt(gic.line(IRQ_UART4));
        let uart5 = Uart::new(console)
            .with_register_shift(2)
            .with_interrupt(gic.line(IRQ_UART5));

        Self {
            gicd,
            gicc,
            fmc,
            fmc_ctrl,
            fmc_win,
            spi1,
            spi1_ctrl,
            spi1_win,
            scu: Ast2600Scu::new(config.hwstrap1, config.hwstrap2),
            sdmc: Ast2600Sdmc::default(),
            sram: Ram::new(SRAM_SIZE),
            sdram: Ram::new(SDRAM_SIZE),
            gpio0: Gpio::with_irq(gic.line(IRQ_GPIO0)),
            gpio1: Gpio::with_irq(gic.line(IRQ_GPIO1)),
            timers,
            wdt: Wdt::new(clock.clone()),
            lpc: Lpc::new(kcs3, kcs4),
            uart1,
            uart2,
            uart3,
            uart4,
            uart5,
            i2c: AspeedI2c::new(gic.line(IRQ_I2C_BASE)),
            mac0,
            mac1,
            mac2,
            mac3,
            adc0: Adc::default(),
            adc1: Adc::default(),
            fans: FanController::new(clock),
            sdhci_scratch: SdhciStub::default(),
            misc_scratch: ScratchBlock::default(),
            sbc_scratch: Latch::default(),
            gic,
        }
    }

    /// Connects the Cortex-A7 Generic Timer IRQ lines to GIC PPI 30 and PPI 27.
    pub fn attach_cpu_timers(&self, cpu: &mut femu_arm::Cpu) {
        cpu.cp15
            .attach_timer_irqs(self.gic.line(PPI_PHYS_TIMER), self.gic.line(PPI_VIRT_TIMER));
    }

    pub fn lpc_irq_line(&self) -> femu_bus::Line {
        self.gic.line(IRQ_LPC)
    }
}

impl Soc for Ast2600 {
    fn global_exclusive_monitor(&self) -> bool {
        true
    }

    fn memory(&mut self, addr: u32, _access: MemAccess) -> Option<Hit<'_>> {
        // SDRAM at 0x8000_0000..
        if addr >= SDRAM_BASE && (addr - SDRAM_BASE) < SDRAM_SIZE as u32 {
            return Some(Hit::new(&mut self.sdram, u64::from(addr - SDRAM_BASE), "sdram").quiet());
        }
        // Boot flash alias at 0x0000_0000..
        if (addr as usize) < self.fmc.len().min(0x0800_0000) {
            return Some(Hit::new(&mut self.fmc_win, u64::from(addr), "boot_flash").quiet());
        }
        // Internal SRAM at 0x1000_0000..0x1001_6000
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32).contains(&addr) {
            return Some(Hit::new(&mut self.sram, u64::from(addr - SRAM_BASE), "sram").quiet());
        }
        // FMC CE0 window at 0x2000_0000..0x2800_0000 (up to 128 MiB)
        if (FMC_CE0_BASE..FMC_CE0_BASE + 0x0800_0000).contains(&addr) {
            return Some(
                Hit::new(&mut self.fmc_win, u64::from(addr - FMC_CE0_BASE), "fmc_ce0").quiet(),
            );
        }
        // SPI1 CE0 window at 0x3000_0000..
        let spi1_len = (self.spi1.len() as u32).clamp(0x0100_0000, 0x0800_0000);
        if (SPI1_CE0_BASE..SPI1_CE0_BASE + spi1_len).contains(&addr) {
            return Some(Hit::new(
                &mut self.spi1_win,
                u64::from(addr - SPI1_CE0_BASE),
                "spi1_ce0",
            ));
        }

        match addr {
            // GIC-400 Distributor & CPU Interface
            0x4046_1000..=0x4046_1fff => Some(Hit::new(
                &mut self.gicd,
                u64::from(addr - 0x4046_1000),
                "gicd",
            )),
            0x4046_2000..=0x4046_3fff => Some(Hit::new(
                &mut self.gicc,
                u64::from(addr - 0x4046_2000),
                "gicc",
            )),
            // Secure Boot Controller (SBC) at 0x1e6f_2000 (report non-secure / unlocked)
            0x1e6f_2000..=0x1e6f_20ff => Some(Hit::new(
                &mut self.sbc_scratch,
                u64::from(addr - 0x1e6f_2000),
                "sbc",
            )),
            0x1e61_0000..=0x1e61_0fff => Some(Hit::new(
                &mut self.fans,
                u64::from(addr - 0x1e61_0000),
                "pwm_tach",
            )),
            0x1e62_0000..=0x1e62_0fff => Some(Hit::new(
                &mut self.fmc_ctrl,
                u64::from(addr - 0x1e62_0000),
                "fmc",
            )),
            0x1e63_0000..=0x1e63_0fff => Some(Hit::new(
                &mut self.spi1_ctrl,
                u64::from(addr - 0x1e63_0000),
                "spi1",
            )),
            0x1e66_0000..=0x1e66_0fff => Some(Hit::new(
                &mut self.mac0,
                u64::from(addr - 0x1e66_0000),
                "mac0",
            )),
            0x1e68_0000..=0x1e68_0fff => Some(Hit::new(
                &mut self.mac1,
                u64::from(addr - 0x1e68_0000),
                "mac1",
            )),
            0x1e67_0000..=0x1e67_0fff => Some(Hit::new(
                &mut self.mac2,
                u64::from(addr - 0x1e67_0000),
                "mac2",
            )),
            0x1e69_0000..=0x1e69_0fff => Some(Hit::new(
                &mut self.mac3,
                u64::from(addr - 0x1e69_0000),
                "mac3",
            )),
            0x1e6e_0000..=0x1e6e_0fff => Some(Hit::new(
                &mut self.sdmc,
                u64::from(addr - 0x1e6e_0000),
                "sdmc",
            )),
            0x1e6e_2000..=0x1e6e_2fff => Some(Hit::new(
                &mut self.scu,
                u64::from(addr - 0x1e6e_2000),
                "scu",
            )),
            0x1e6e_9000..=0x1e6e_90ff => Some(Hit::new(
                &mut self.adc0,
                u64::from(addr - 0x1e6e_9000),
                "adc0",
            )),
            0x1e6e_9100..=0x1e6e_91ff => Some(Hit::new(
                &mut self.adc1,
                u64::from(addr - 0x1e6e_9100),
                "adc1",
            )),
            0x1e74_0000..=0x1e74_0fff => Some(Hit::new(
                &mut self.sdhci_scratch,
                u64::from(addr - 0x1e74_0000),
                "sdhci",
            )),
            0x1e78_0000..=0x1e78_01ff => Some(Hit::new(
                &mut self.gpio0,
                u64::from(addr - 0x1e78_0000),
                "gpio0",
            )),
            0x1e78_0800..=0x1e78_09ff => Some(Hit::new(
                &mut self.gpio1,
                u64::from(addr - 0x1e78_0800),
                "gpio1",
            )),
            0x1e78_2000..=0x1e78_207f => Some(Hit::new(
                &mut self.timers,
                u64::from(addr - 0x1e78_2000),
                "timers",
            )),
            0x1e78_3000..=0x1e78_301f => Some(Hit::new(
                &mut self.uart1,
                u64::from(addr - 0x1e78_3000),
                "uart1",
            )),
            0x1e78_4000..=0x1e78_401f => Some(Hit::new(
                &mut self.uart5,
                u64::from(addr - 0x1e78_4000),
                "uart5",
            )),
            0x1e78_5000..=0x1e78_50ff => Some(Hit::new(
                &mut self.wdt,
                u64::from(addr - 0x1e78_5000),
                "wdt",
            )),
            0x1e78_9000..=0x1e78_91ff => Some(Hit::new(
                &mut self.lpc,
                u64::from(addr - 0x1e78_9000),
                "lpc",
            )),
            0x1e78_a000..=0x1e78_afff => Some(Hit::new(
                &mut self.i2c,
                u64::from(addr - 0x1e78_a000),
                "i2c",
            )),
            0x1e78_d000..=0x1e78_d01f => Some(Hit::new(
                &mut self.uart2,
                u64::from(addr - 0x1e78_d000),
                "uart2",
            )),
            0x1e78_e000..=0x1e78_e01f => Some(Hit::new(
                &mut self.uart3,
                u64::from(addr - 0x1e78_e000),
                "uart3",
            )),
            0x1e78_f000..=0x1e78_f01f => Some(Hit::new(
                &mut self.uart4,
                u64::from(addr - 0x1e78_f000),
                "uart4",
            )),
            0x1e6e_6000..=0x1e6e_6fff => Some(Hit::new(
                &mut self.misc_scratch,
                u64::from(addr - 0x1e6e_6000),
                "gfx",
            )),
            _ => None,
        }
    }

    fn peek(&mut self, addr: u32, buf: &mut [u8]) -> usize {
        if addr >= SDRAM_BASE && (addr - SDRAM_BASE) < SDRAM_SIZE as u32 {
            let off = (addr - SDRAM_BASE) as usize;
            let slice = self.sdram.as_mut_slice();
            let n = buf.len().min(slice.len().saturating_sub(off));
            buf[..n].copy_from_slice(&slice[off..off + n]);
            return n;
        }
        if (addr as usize) < self.fmc.len().min(0x0800_0000) {
            return self.fmc.peek(addr, buf);
        }
        if (FMC_CE0_BASE..FMC_CE0_BASE + 0x0800_0000).contains(&addr) {
            return self.fmc.peek(addr - FMC_CE0_BASE, buf);
        }
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32).contains(&addr) {
            let off = (addr - SRAM_BASE) as usize;
            let slice = self.sram.as_mut_slice();
            let n = buf.len().min(slice.len().saturating_sub(off));
            buf[..n].copy_from_slice(&slice[off..off + n]);
            return n;
        }
        0
    }

    fn ram_window(&mut self) -> Option<(u32, &mut [u8])> {
        Some((SDRAM_BASE, self.sdram.as_mut_slice()))
    }

    fn tick(&mut self) {
        self.timers.tick();
        self.wdt.tick();
        self.fans.tick();
        self.i2c.service_dma(SDRAM_BASE, self.sdram.as_mut_slice());
        self.fmc.service_dma(SDRAM_BASE, self.sdram.as_mut_slice());
        self.spi1.service_dma(SDRAM_BASE, self.sdram.as_mut_slice());
        let mut dma = DmaMem::new(
            SDRAM_BASE,
            self.sdram.as_mut_slice(),
            SRAM_BASE,
            self.sram.as_mut_slice(),
        );
        self.mac0.tick(&mut dma);
        self.mac1.tick(&mut dma);
        self.mac2.tick(&mut dma);
        self.mac3.tick(&mut dma);
    }

    fn irq_pending(&mut self) -> bool {
        self.gic.irq_pending()
    }

    fn fiq_pending(&mut self) -> bool {
        false
    }

    fn take_reset(&mut self) -> bool {
        std::mem::take(&mut self.wdt.reset_requested)
    }

    fn reset(&mut self) {
        self.gic.reset();
        self.fmc_ctrl.reset();
        self.scu.reset();
        self.sdmc.reset();
        self.gpio0.reset();
        self.gpio1.reset();
        self.timers.reset();
        self.wdt.reset();
        self.lpc.reset();
        self.uart1.reset();
        self.uart2.reset();
        self.uart3.reset();
        self.uart4.reset();
        self.uart5.reset();
        self.i2c.reset();
        self.mac0.reset();
        self.mac1.reset();
        self.mac2.reset();
        self.mac3.reset();
        self.adc0.reset();
        self.adc1.reset();
        self.fans.reset();
    }

    fn next_event_ns(&self) -> Option<u64> {
        let t = self.timers.next_event_ns();
        let w = self.wdt.next_event_ns();
        match (t, w) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) | (None, Some(a)) => Some(a),
            (None, None) => None,
        }
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        self.lpc.take_trace_events()
    }
}
