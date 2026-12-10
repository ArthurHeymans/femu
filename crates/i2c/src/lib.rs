//! Strict DesignWare APB I2C controller (`MmioPeripheral`), virtual [`I2cBus`],
//! HID-over-I2C slave, and native ELAN touchpad models.

#![forbid(unsafe_code)]

pub mod bus;
pub mod designware;
pub mod elan;
pub mod hid_i2c;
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
    use std::cell::RefCell;
    use std::rc::Rc;

    use femu_bus::{Clock, Device, DmaBus, DmaContext, Line, MmioPeripheral, Ram, Width};

    use super::*;

    fn dw_write_read(dw: &mut DesignWareI2c, clock: &Clock, addr: u8, tx: &[u8], rx: &mut [u8]) {
        dw.write(0x04, Width::B4, u64::from(addr)); // IC_TAR
        dw.write(0x6c, Width::B4, 1); // IC_ENABLE = 1

        for (i, &b) in tx.iter().enumerate() {
            let stop = rx.is_empty() && i + 1 == tx.len();
            let cmd = u64::from(b) | if stop { 1 << 9 } else { 0 };
            dw.write(0x10, Width::B4, cmd);
        }

        let rx_len = rx.len();
        for (i, slot) in rx.iter_mut().enumerate() {
            let stop = i + 1 == rx_len;
            let cmd = (1 << 8) | if stop { 1 << 9 } else { 0 };
            dw.write(0x10, Width::B4, cmd);
            while (dw.read(0x70, Width::B4) & (1 << 3)) == 0 {
                clock.advance(5_000);
                dw.process();
            }
            *slot = (dw.read(0x10, Width::B4) & 0xff) as u8;
        }

        while (dw.read(0x34, Width::B4) & (1 << 9)) == 0 {
            clock.advance(5_000);
            dw.process();
        }
        let _ = dw.read(0x60, Width::B4); // IC_CLR_STOP_DET
        dw.write(0x6c, Width::B4, 0); // IC_ENABLE = 0
        while (dw.read(0x9c, Width::B4) & 1) != 0 {
            clock.advance(5_000);
            dw.process();
        }
    }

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

    #[test]
    fn hid_i2c_full_protocol_with_delayed_reset_sentinel_and_line() {
        let clock = Clock::new();
        let bus = I2cBus::new_shared();
        let hid = Rc::new(RefCell::new(HidI2cSlave::new(
            HidI2cConfig::combo_mouse_keyboard(0x2c, 10, 0x0020),
        )));
        let irq_line = Line::new();
        bus.borrow_mut().attach_shared(hid.clone());
        bus.borrow_mut().attach_irq_line(0x2c, irq_line.clone());

        let mut dw = DesignWareI2c::new(
            DesignWareConfig::amd_fch(I2cSpeed::Fast400k),
            clock.clone(),
            bus,
        );

        // Fetch 30-byte HID descriptor from 0x0020.
        let mut desc = [0u8; 30];
        dw_write_read(&mut dw, &clock, 0x2c, &0x0020u16.to_le_bytes(), &mut desc);
        assert_eq!(u16::from_le_bytes([desc[0], desc[1]]), 30);
        assert_eq!(u16::from_le_bytes([desc[2], desc[3]]), 0x0100);

        // SET_POWER(ON), wait 60 ms, then RESET.
        dw_write_read(&mut dw, &clock, 0x2c, &[0x05, 0x00, 0x00, 0x08], &mut []);
        clock.advance(60_000_000);
        dw_write_read(&mut dw, &clock, 0x2c, &[0x05, 0x00, 0x00, 0x01], &mut []);

        // Not yet asserted before 5 ms reset delay elapses.
        dw.process();
        assert!(!irq_line.level());

        // After 5 ms, reset sentinel asserts the wired Line.
        clock.advance(5_000_000);
        dw.process();
        assert!(irq_line.level());

        // Reading input returns 0x0000 reset sentinel and deasserts the Line.
        let mut sentinel = [0xffu8; 16];
        dw_write_read(&mut dw, &clock, 0x2c, &[], &mut sentinel);
        assert_eq!(&sentinel[0..2], &[0, 0]);
        assert!(!irq_line.level());
        assert!(dw.take_violations().is_empty());
    }

    #[test]
    fn elan_touchpad_init_and_34_39_byte_reports() {
        for precise in [false, true] {
            let clock = Clock::new();
            let bus = I2cBus::new_shared();
            let cfg = if precise {
                ElanConfig::high_precision_39(0x15, 9)
            } else {
                ElanConfig::standard_34(0x15, 9)
            };
            let elan = Rc::new(RefCell::new(ElanTouchpad::new(cfg)));
            bus.borrow_mut().attach_shared(elan.clone());
            let mut dw = DesignWareI2c::new(
                DesignWareConfig::amd_fch(I2cSpeed::Fast400k),
                clock.clone(),
                bus,
            );

            // RESET + ack
            dw_write_read(&mut dw, &clock, 0x15, &[0x05, 0x00, 0x00, 0x01], &mut []);
            let mut ack = [0xffu8; 2];
            dw_write_read(&mut dw, &clock, 0x15, &[], &mut ack);
            assert_eq!(ack, [0, 0]);

            // Query MAX_X
            let mut max_x = [0u8; 2];
            dw_write_read(&mut dw, &clock, 0x15, &0x0106u16.to_le_bytes(), &mut max_x);
            let expected_x = if precise { 4095 } else { 3282 };
            assert_eq!(u16::from_le_bytes(max_x), expected_x);

            // Queue contact and read report
            elan.borrow_mut().push_contact(Some(0), 500, 600, 1, true);
            assert!(elan.borrow().irq_asserted());
            let mut rpt = vec![0u8; if precise { 39 } else { 34 }];
            dw_write_read(&mut dw, &clock, 0x15, &[], &mut rpt);
            assert_eq!(rpt[2], if precise { 0x60 } else { 0x5d });
            assert!(!elan.borrow().irq_asserted());
            assert!(dw.take_violations().is_empty());
        }
    }
}
