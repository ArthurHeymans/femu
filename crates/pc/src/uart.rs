//! 16550A serial port re-exported from [`femu_core::uart`], plus [`StrictUart`]
//! for virtual-time firmware validation.

mod strict;

use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

pub use femu_core::uart::{DesignWare, Uart};
pub use strict::{
    CHAR_TIME_115200_NS, FloatingUart, LSR_BI, LSR_DR, LSR_ERFIFO, LSR_FE, LSR_OE, LSR_PE,
    LSR_TEMT, LSR_THRE, PreconfiguredState, RxEvent, StrictUart, StrictUartConfig, UartBusKind,
    UartQuirks, UartStats, UartViolation,
};

/// Shared in-memory UART sink so callers and tests can inspect serial output live.
#[derive(Clone, Default)]
pub struct SerialCapture(Rc<RefCell<Vec<u8>>>);

impl SerialCapture {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.borrow()).into_owned()
    }

    pub fn bytes(&self) -> Vec<u8> {
        self.0.borrow().clone()
    }
}

impl Write for SerialCapture {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use femu_bus::{Device, Line, Width};

    use super::*;

    const IER_THRI: u8 = 1 << 1;

    #[test]
    fn strict_uart_tx_fifo_backpressure_and_virtual_time_drain() {
        let clock = femu_bus::Clock::new();
        let cap = SerialCapture::new();
        let mut cfg = StrictUartConfig::com1_16550a();
        cfg.char_time_ns = 10_000;
        let mut uart = StrictUart::new(cfg, clock.clone(), Box::new(cap.clone()));

        uart.write(3, Width::B1, 0x03);
        uart.write(2, Width::B1, 0xc7);
        assert_eq!(
            uart.read(5, Width::B1) as u8 & (LSR_THRE | LSR_TEMT),
            LSR_THRE | LSR_TEMT
        );

        uart.write(0, Width::B1, u64::from(b'A'));
        let lsr = uart.read(5, Width::B1) as u8;
        assert_ne!(lsr & LSR_THRE, 0);
        assert_eq!(lsr & LSR_TEMT, 0);

        uart.write(0, Width::B1, u64::from(b'B'));
        let lsr = uart.read(5, Width::B1) as u8;
        assert_eq!(lsr & LSR_THRE, 0);
        assert_eq!(uart.stats().tx_backpressure_polls, 1);

        clock.advance(10_000);
        uart.tick();
        assert_eq!(cap.text(), "A");
        let lsr = uart.read(5, Width::B1) as u8;
        assert_ne!(lsr & LSR_THRE, 0);
        assert_eq!(lsr & LSR_TEMT, 0);

        clock.advance(10_000);
        uart.tick();
        assert_eq!(cap.text(), "AB");
        assert_eq!(
            uart.read(5, Width::B1) as u8 & (LSR_THRE | LSR_TEMT),
            LSR_THRE | LSR_TEMT
        );
        assert!(uart.take_violations().is_empty());
    }

    #[test]
    fn strict_uart_rx_overrun_and_lsr_error_bits_read_to_clear() {
        let clock = femu_bus::Clock::new();
        let cap = SerialCapture::new();
        let mut cfg = StrictUartConfig::com1_16550a();
        cfg.rx_fifo_depth = 4;
        let mut uart = StrictUart::new(cfg, clock.clone(), Box::new(cap));
        uart.write(2, Width::B1, 0xc7);

        uart.schedule_rx_error(1_000, 0x00, LSR_FE | LSR_PE | LSR_BI);
        uart.schedule_rx(2_000, RxEvent::Burst(b"12345".to_vec()));

        clock.advance(2_000);
        uart.tick();

        let lsr = uart.read(5, Width::B1) as u8;
        assert_ne!(lsr & LSR_DR, 0);
        assert_eq!(lsr & (LSR_FE | LSR_PE | LSR_BI), LSR_FE | LSR_PE | LSR_BI);
        assert_ne!(lsr & LSR_OE, 0);
        assert_ne!(lsr & LSR_ERFIFO, 0);

        let lsr_second = uart.read(5, Width::B1) as u8;
        assert_ne!(lsr_second & LSR_DR, 0);
        assert_eq!(
            lsr_second & (LSR_OE | LSR_PE | LSR_FE | LSR_BI | LSR_ERFIFO),
            0
        );

        assert_eq!(uart.read(0, Width::B1), 0x00);
        assert_eq!(uart.stats().rx_error_bytes_popped, 1);

        let mut drained = Vec::new();
        while uart.read(5, Width::B1) as u8 & LSR_DR != 0 {
            drained.push(uart.read(0, Width::B1) as u8);
        }
        assert_eq!(drained, b"123");
        assert_eq!(uart.stats().rx_overruns, 2);
    }

    #[test]
    fn strict_uart_amd_fch_dw_busy_and_test_board_integration() {
        use crate::test_board::{BoardViolation, TestBoard};
        use crate::{Access, Chipset};

        let clock = femu_bus::Clock::new();
        let mut board = TestBoard::new(4096, clock.clone());
        let cap = SerialCapture::new();
        let uart = StrictUart::new(
            StrictUartConfig::amd_fch_dw8250(),
            clock.clone(),
            Box::new(cap),
        );
        board
            .add_mmio(0xfedc_9000..0xfedc_9100, Box::new(uart))
            .unwrap();
        board
            .add_io(0x2f8..0x300, Box::new(FloatingUart::default()))
            .unwrap();

        let hit = board.port(0x2fd, Width::B1).unwrap();
        assert_eq!(hit.device.read(hit.offset, Width::B1), 0xff);

        let hit = board
            .memory(0xfedc_9000 + 5 * 4, Access::default())
            .unwrap();
        let _ = hit.device.read(hit.offset, Width::B1);
        let violations = board.take_violations();
        assert!(violations.iter().any(|v| matches!(
            v,
            BoardViolation::Peripheral { label: "strict_uart", detail }
                if detail.as_any().downcast_ref::<UartViolation>()
                    == Some(&UartViolation::InvalidAccessWidth {
                        offset: 20,
                        expected: Width::B4,
                        actual: Width::B1,
                    })
        )));

        let hit = board
            .memory(0xfedc_9000 + 3 * 4, Access::default())
            .unwrap();
        hit.device.write(hit.offset, Width::B4, 0x80);
        let hit = board
            .memory(0xfedc_9000 + 2 * 4, Access::default())
            .unwrap();
        assert_eq!(hit.device.read(hit.offset, Width::B4) & 0x0f, 0x07);
        let hit = board
            .memory(0xfedc_9000 + 31 * 4, Access::default())
            .unwrap();
        let _ = hit.device.read(hit.offset, Width::B4);
        let hit = board
            .memory(0xfedc_9000 + 2 * 4, Access::default())
            .unwrap();
        assert_eq!(hit.device.read(hit.offset, Width::B4) & 0x0f, 0x01);
        let _ = board.take_violations();

        clock.advance(CHAR_TIME_115200_NS * 3);
        board.tick();
        let hit = board
            .memory(0xfedc_9000 + 3 * 4, Access::default())
            .unwrap();
        hit.device.write(hit.offset, Width::B4, 0x80);
        assert!(board.take_violations().iter().any(|v| matches!(
            v,
            BoardViolation::Peripheral { label: "strict_uart", detail }
                if matches!(
                    detail.as_any().downcast_ref::<UartViolation>(),
                    Some(UartViolation::ClobberedPreconfigured { reg: "LCR", .. })
                )
        )));
    }

    #[test]
    fn strict_uart_linux_bug_thre_and_nomsr() {
        let clock = femu_bus::Clock::new();
        let irq = Line::new();
        let mut cfg = StrictUartConfig::com1_16550a();
        cfg.quirks.bug_thre = true;
        cfg.quirks.bug_nomsr = true;
        let mut uart =
            StrictUart::new(cfg, clock, Box::new(std::io::sink())).with_interrupt(irq.clone());

        assert_eq!(uart.read(6, Width::B1), 0);
        uart.write(1, Width::B1, u64::from(IER_THRI));
        assert!(irq.take_edge());
        assert_eq!(uart.read(2, Width::B1) & 0x0f, 0x02);

        uart.write(1, Width::B1, 0);
        uart.write(1, Width::B1, u64::from(IER_THRI));
        assert!(!irq.take_edge());
        assert_eq!(uart.read(2, Width::B1) & 0x0f, 0x01);
    }
}
