//! A 16550 serial port that prints what is sent to it.
//!
//! The transmitter is always ready and nothing is ever received. The baud
//! rate divisor is accepted and ignored.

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
}
