//! A 16550 serial port that prints what is sent to it, plus a strict
//! virtual-time 16550A / DesignWare 8250 model for firmware validation.

mod strict;

pub use strict::{
    CHAR_TIME_115200_NS, FloatingUart, LSR_BI, LSR_DR, LSR_ERFIFO, LSR_FE, LSR_OE, LSR_PE,
    LSR_TEMT, LSR_THRE, PreconfiguredState, RxEvent, SerialCapture, StrictUart, StrictUartConfig,
    UartBusKind, UartQuirks, UartStats, UartViolation,
};

use std::io::Write;

use femu_bus::{Device, Line, Reg};

const DIVISOR_LATCH_ACCESS: u8 = 0x80;
const IER_THRE: u8 = 1 << 1;

#[derive(Device)]
pub struct Uart {
    #[reg(0, write = Self::transmit)]
    data: Reg<u8>,
    #[reg(1, write = Self::ier_written)]
    interrupt_enable: Reg<u8>,
    /// Interrupt Identification Register (bit 0 = 0 when pending, 0x02 = THRE).
    #[reg(2, ro, reset = 0x01, read = Self::read_iir)]
    interrupt_identity: Reg<u8>,
    #[reg(3)]
    line_control: Reg<u8>,
    #[reg(4, mask = 0x1f)]
    modem_control: Reg<u8>,
    /// Transmitter holding register and shift register empty.
    #[reg(5, ro, reset = 0x60)]
    line_status: Reg<u8>,
    #[reg(6, ro)]
    modem_status: Reg<u8>,
    #[reg(7)]
    scratch: Reg<u8>,

    output: Box<dyn Write>,
    interrupt: Line,
    thre_pending: bool,
}

impl Uart {
    pub const LEN: u64 = 8;

    pub fn new(output: Box<dyn Write>) -> Self {
        let mut uart = Self {
            data: Reg::default(),
            interrupt_enable: Reg::default(),
            interrupt_identity: Reg::default(),
            line_control: Reg::default(),
            modem_control: Reg::default(),
            line_status: Reg::default(),
            modem_status: Reg::default(),
            scratch: Reg::default(),
            output,
            interrupt: Line::new(),
            thre_pending: false,
        };
        uart.reset();
        uart
    }

    /// Connects the UART interrupt output (e.g. ISA IRQ 4 for COM1).
    pub fn with_interrupt(mut self, interrupt: Line) -> Self {
        self.interrupt = interrupt;
        self
    }

    fn raise_thre(&mut self) {
        if self.interrupt_enable.get() & IER_THRE != 0 {
            self.thre_pending = true;
            self.interrupt.pulse();
        }
    }

    fn ier_written(&mut self, _old: u8) {
        if self.line_control.get() & DIVISOR_LATCH_ACCESS != 0 {
            return;
        }
        if self.interrupt_enable.get() & IER_THRE != 0 {
            self.raise_thre();
        } else {
            self.thre_pending = false;
        }
    }

    fn read_iir(&mut self) -> u8 {
        if std::mem::take(&mut self.thre_pending) {
            0x02
        } else {
            0x01
        }
    }

    fn transmit(&mut self, _old: u8) {
        // With the divisor latch selected this is the divisor's low byte.
        if self.line_control.get() & DIVISOR_LATCH_ACCESS != 0 {
            return;
        }
        let byte = self.data.get();
        // A console that cannot be written to is not the guest's problem.
        let _ = self.output.write_all(&[byte]);
        if byte == b'\n' {
            let _ = self.output.flush();
        }
        self.raise_thre();
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

    use femu_bus::Width;

    use super::*;

    struct Shared(Rc<RefCell<Vec<u8>>>);

    impl Write for Shared {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.borrow_mut().extend_from_slice(bytes);
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn prints_data_but_not_the_divisor() {
        let sent = Rc::new(RefCell::new(Vec::new()));
        let mut uart = Uart::new(Box::new(Shared(sent.clone())));
        uart.write(3, Width::B1, 0x83);
        uart.write(0, Width::B1, 0x01); // divisor
        uart.write(3, Width::B1, 0x03);
        assert_eq!(uart.read(5, Width::B1), 0x60, "ready to send");
        uart.write(0, Width::B1, b'o'.into());
        uart.write(0, Width::B1, b'k'.into());
        assert_eq!(*sent.borrow(), b"ok");
    }

    #[test]
    fn thre_interrupt_fires_when_enabled_and_clears_on_iir_read() {
        let irq = Line::new();
        let mut uart = Uart::new(Box::new(std::io::sink())).with_interrupt(irq.clone());
        assert_eq!(uart.read(2, Width::B1), 0x01);

        uart.write(1, Width::B1, u64::from(IER_THRE));
        assert!(irq.take_edge());
        assert_eq!(uart.read(2, Width::B1), 0x02);
        assert_eq!(uart.read(2, Width::B1), 0x01);

        uart.write(0, Width::B1, u64::from(b'A'));
        assert!(irq.take_edge());
        assert_eq!(uart.read(2, Width::B1), 0x02);
    }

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

        // First LSR read observes FE/PE/BI + OE + ERFIFO.
        let lsr = uart.read(5, Width::B1) as u8;
        assert_ne!(lsr & LSR_DR, 0);
        assert_eq!(lsr & (LSR_FE | LSR_PE | LSR_BI), LSR_FE | LSR_PE | LSR_BI);
        assert_ne!(lsr & LSR_OE, 0);
        assert_ne!(lsr & LSR_ERFIFO, 0);

        // Second LSR read BEFORE reading RBR must have FE/PE/BI/OE/ERFIFO cleared,
        // while DR remains set (matching real 16550A read-to-clear LSR semantics).
        let lsr_second = uart.read(5, Width::B1) as u8;
        assert_ne!(lsr_second & LSR_DR, 0);
        assert_eq!(
            lsr_second & (LSR_OE | LSR_PE | LSR_FE | LSR_BI | LSR_ERFIFO),
            0
        );

        // Popping RBR still accounts for the corrupted byte in telemetry.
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

        // Floating UART on COM2 returns all-ones.
        let hit = board.port(0x2fd, Width::B1).unwrap();
        assert_eq!(hit.device.read(hit.offset, Width::B1), 0xff);

        // Wrong access width on MMIO UART is collected via TestBoard::take_violations.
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

        // DW busy-detect on LCR write while preconfigured in-flight bytes are draining.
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

        // After draining, clobbering LCR triggers ClobberedPreconfigured.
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
        // First ETBEI enable still raises THRE; only re-enabling while empty is suppressed.
        uart.write(1, Width::B1, u64::from(IER_THRE));
        assert!(irq.take_edge());
        assert_eq!(uart.read(2, Width::B1) & 0x0f, 0x02);

        uart.write(1, Width::B1, 0);
        uart.write(1, Width::B1, u64::from(IER_THRE));
        assert!(!irq.take_edge());
        assert_eq!(uart.read(2, Width::B1) & 0x0f, 0x01);
    }
}
