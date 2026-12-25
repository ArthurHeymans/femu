//! Strict DesignWare APB I2C controller (`MmioPeripheral`), virtual [`I2cBus`],
//! HID-over-I2C slave, and native ELAN touchpad models.

#![forbid(unsafe_code)]

pub mod bus;
pub mod designware;
pub mod elan;
pub mod hid_i2c;
pub mod nuvoton;
pub mod server;
pub mod violation;

pub use bus::{I2cAbort, I2cBus, I2cSlave, I2cSpeed, SharedI2cBus, SharedSlave};
pub use designware::{DESIGNWARE_MMIO_LEN, DesignWareConfig, DesignWareI2c};
pub use elan::{ElanConfig, ElanTouchpadDevice, ElanTouchpadDevice as ElanTouchpad};
pub use hid_i2c::{
    HidI2cConfig, HidI2cDevice, HidI2cDevice as HidI2cSlave, HidI2cFaults,
    REPORT_DESC_COMBO_MOUSE_KBD, REPORT_DESC_QUIRKY_UNSIGNED_ABS_MOUSE,
};
pub use violation::I2cViolation;

#[cfg(test)]
mod tests {
    use femu_bus::{Clock, Device, DmaBus, DmaContext, MmioPeripheral, Ram, Width};

    use super::*;

    #[test]
    fn designware_enforces_delayed_disable_and_config_while_enabled() {
        let clock = Clock::new();
        let bus = I2cBus::new_shared();
        let mut dw = DesignWareI2c::new(
            DesignWareConfig::amd_fch(I2cSpeed::Fast400k),
            clock.clone(),
            bus,
        );
        assert_eq!(MmioPeripheral::label(&dw), "designware_i2c");
        assert_eq!(dw.read(0xfc, Width::B4), 0x4457_0140);

        dw.write(0x6c, Width::B4, 1);
        assert_eq!(dw.read(0x9c, Width::B4), 1);

        // Writing IC_TAR while enabled must record a violation.
        dw.write(0x04, Width::B4, 0x2c);
        assert!(matches!(
            dw.take_violations().as_slice(),
            [I2cViolation::ConfigWhileEnabled { reg: "IC_TAR", .. }]
        ));

        // Disable takes 5 us; IC_ENABLE_STATUS remains 1 until deadline.
        dw.write(0x6c, Width::B4, 0);
        assert_eq!(dw.read(0x9c, Width::B4), 1);
        clock.advance(5_000);
        assert_eq!(dw.read(0x9c, Width::B4), 0);
        assert!(MmioPeripheral::take_violations(&mut dw).is_empty());
    }

    #[test]
    fn designware_reports_address_nack_and_clears_via_clr_tx_abrt() {
        let clock = Clock::new();
        let bus = I2cBus::new_shared();
        let mut dw = DesignWareI2c::new(
            DesignWareConfig::amd_fch(I2cSpeed::Fast400k),
            clock.clone(),
            bus,
        );
        dw.write(0x04, Width::B4, 0x33); // absent device
        dw.write(0x6c, Width::B4, 1);
        dw.write(0x10, Width::B4, 0xaa | (1 << 9));
        clock.advance(50_000);
        let mut ram = Ram::new(4096);
        let mut dma = DmaBus::default();
        let mut ctx = DmaContext::new(&mut ram, &mut dma, true);
        MmioPeripheral::tick(&mut dw, &mut ctx);

        assert_ne!(dw.read(0x34, Width::B4) & (1 << 6), 0); // TX_ABRT
        assert_ne!(dw.read(0x80, Width::B4) & 1, 0); // ABRT_7B_ADDR_NOACK
        let _ = dw.read(0x54, Width::B4); // IC_CLR_TX_ABRT
        assert_eq!(dw.read(0x34, Width::B4) & (1 << 6), 0);
        assert_eq!(dw.read(0x80, Width::B4), 0);
    }
}
