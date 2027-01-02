//! How the AST2600 wires its GIC-400 (`0x4046_0000`).

pub use femu_gic::{Gic400, Gicc, Gicd, PPI_PHYS_TIMER, PPI_VIRT_TIMER};

use femu_gic::SPI_BASE;

/// AST2600 GIC SPI numbers (offset by +32 for GIC INTID).
pub const IRQ_HACE: u32 = SPI_BASE + 4;
pub const IRQ_MAC1: u32 = SPI_BASE + 2;
pub const IRQ_MAC2: u32 = SPI_BASE + 3;
pub const IRQ_MAC3: u32 = SPI_BASE + 32;
pub const IRQ_MAC4: u32 = SPI_BASE + 33;
pub const IRQ_LPC: u32 = SPI_BASE + 35;
pub const IRQ_GPIO0: u32 = SPI_BASE + 40;
pub const IRQ_GPIO1: u32 = SPI_BASE + 11;
pub const IRQ_UART1: u32 = SPI_BASE + 47;
pub const IRQ_UART2: u32 = SPI_BASE + 48;
pub const IRQ_UART3: u32 = SPI_BASE + 49;
pub const IRQ_UART4: u32 = SPI_BASE + 50;
pub const IRQ_UART5: u32 = SPI_BASE + 8;
pub const IRQ_TIMER1: u32 = SPI_BASE + 16;
pub const IRQ_TIMER2: u32 = SPI_BASE + 17;
pub const IRQ_TIMER3: u32 = SPI_BASE + 18;
pub const IRQ_I2C_BASE: u32 = SPI_BASE + 110;
pub const IRQ_KCS1: u32 = SPI_BASE + 138;
pub const IRQ_KCS2: u32 = SPI_BASE + 139;
pub const IRQ_KCS3: u32 = SPI_BASE + 140;
pub const IRQ_KCS4: u32 = SPI_BASE + 141;
