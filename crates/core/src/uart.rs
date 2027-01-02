//! A 16550A serial port, as PC COM ports and the UARTs of SoCs have it.
//!
//! What is sent goes to the output at once, so the transmitter is always
//! empty and THRE interrupts follow every write. Received bytes come from
//! [`Uart::receive`]. The baud rate divisor is kept and otherwise ignored.
//! Loopback mode works as on hardware, since operating systems test for a
//! UART with it.
//!
//! The registers are bytes; a SoC that places them on wider strides says so
//! with [`Uart::with_register_shift`], and a Synopsys DesignWare APB UART
//! adds its component registers with [`Uart::designware`].

use std::collections::VecDeque;
use std::io::Write;

use femu_bus::{Device, Line, Width};

const RBR_THR: u64 = 0;
const IER: u64 = 1;
const IIR_FCR: u64 = 2;
const LCR: u64 = 3;
const MCR: u64 = 4;
const LSR: u64 = 5;
const MSR: u64 = 6;
const SCR: u64 = 7;

const LCR_DLAB: u8 = 0x80;

const IER_RDI: u8 = 1 << 0;
const IER_THRI: u8 = 1 << 1;
const IER_RLSI: u8 = 1 << 2;
const IER_MSI: u8 = 1 << 3;

const IIR_NO_INT: u8 = 0x01;
const IIR_THRI: u8 = 0x02;
const IIR_RDI: u8 = 0x04;
const IIR_RLSI: u8 = 0x06;
const IIR_FIFO_ENABLED: u8 = 0xc0;

const FCR_ENABLE_FIFO: u8 = 1 << 0;
const FCR_CLEAR_RCVR: u8 = 1 << 1;

const MCR_DTR: u8 = 1 << 0;
const MCR_RTS: u8 = 1 << 1;
const MCR_OUT1: u8 = 1 << 2;
const MCR_OUT2: u8 = 1 << 3;
const MCR_LOOP: u8 = 1 << 4;

const LSR_DR: u8 = 1 << 0;
const LSR_OE: u8 = 1 << 1;
const LSR_THRE: u8 = 1 << 5;
const LSR_TEMT: u8 = 1 << 6;

const MSR_CTS: u8 = 1 << 4;
const MSR_DSR: u8 = 1 << 5;
const MSR_RI: u8 = 1 << 6;
const MSR_DCD: u8 = 1 << 7;

/// Deep enough for a 16550A; what does not fit is an overrun.
const RX_FIFO: usize = 16;

/// The component registers of a Synopsys DesignWare APB UART (`DW_apb_uart`),
/// at their byte offsets in its 256-byte block.
#[derive(Debug, Clone, Copy)]
pub struct DesignWare {
    /// UART Component Parameter Register (`CPR`, F4h): the configuration
    /// the block was built with. Zero means "not implemented".
    pub cpr: u32,
    /// UART Component Version (`UCV`, F8h).
    pub ucv: u32,
}

impl DesignWare {
    const USR: u64 = 0x7c;
    const RFL: u64 = 0x84;
    const SRR: u64 = 0x88;
    const SRR_UART_RESET: u8 = 1;
    const SRR_RX_FIFO_RESET: u8 = 2;
    const CPR: u64 = 0xf4;
    const UCV: u64 = 0xf8;
    const CTR: u64 = 0xfc;
    const COMPONENT_TYPE: u32 = 0x4457_0110;
}

pub struct Uart {
    ier: u8,
    lcr: u8,
    mcr: u8,
    scr: u8,
    divisor: u16,
    fifo_enabled: bool,
    overrun: bool,
    /// A THRE interrupt was raised and not yet taken by reading IIR or
    /// writing THR.
    thre_pending: bool,
    rx: VecDeque<u8>,

    shift: u32,
    designware: Option<DesignWare>,
    output: Box<dyn Write>,
    interrupt: Line,
}

impl Uart {
    /// The eight byte registers of a port-mapped UART.
    pub const LEN: u64 = 8;

    pub fn new(output: Box<dyn Write>) -> Self {
        Self {
            ier: 0,
            lcr: 0,
            mcr: 0,
            scr: 0,
            divisor: 0,
            fifo_enabled: false,
            overrun: false,
            thre_pending: false,
            rx: VecDeque::new(),
            shift: 0,
            designware: None,
            output,
            interrupt: Line::new(),
        }
    }

    /// Connects the interrupt output. It is a level: high while an enabled
    /// interrupt is pending.
    pub fn with_interrupt(mut self, interrupt: Line) -> Self {
        self.interrupt = interrupt;
        self
    }

    /// Register `n` is at byte `n << shift`, as on a SoC bus with 32-bit
    /// registers (shift 2).
    pub fn with_register_shift(mut self, shift: u32) -> Self {
        self.shift = shift;
        self
    }

    pub fn save_state(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&[
            self.ier,
            self.lcr,
            self.mcr,
            self.scr,
            u8::from(self.fifo_enabled),
            u8::from(self.overrun),
            u8::from(self.thre_pending),
        ]);
        out.extend_from_slice(&self.divisor.to_le_bytes());
    }

    pub fn load_state(&mut self, data: &mut &[u8]) -> Result<(), String> {
        if data.len() < 9 {
            return Err("truncated UART state in snapshot".into());
        }
        self.ier = data[0];
        self.lcr = data[1];
        self.mcr = data[2];
        self.scr = data[3];
        self.fifo_enabled = data[4] != 0;
        self.overrun = data[5] != 0;
        self.thre_pending = data[6] != 0;
        self.divisor = u16::from_le_bytes([data[7], data[8]]);
        *data = &data[9..];
        self.update_interrupt();
        Ok(())
    }

    /// Adds the DesignWare APB UART's component registers.
    pub fn designware(mut self, designware: DesignWare) -> Self {
        self.designware = Some(designware);
        self
    }

    /// The bytes of a register block: the eight registers on their stride,
    /// and a DesignWare block's 256 bytes.
    pub fn block_len(&self) -> u64 {
        match self.designware {
            Some(_) => 0x100,
            None => Self::LEN << self.shift,
        }
    }

    /// Bytes arriving on the line, as far as the receive FIFO (or holding
    /// register) takes them.
    pub fn receive(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.push_rx(byte);
        }
        self.update_interrupt();
    }

    /// What the input clock is divided by, before the 16 of the receiver.
    pub fn divisor(&self) -> u16 {
        self.divisor
    }

    /// Whether a write at `offset` sends a byte out of the chip.
    pub fn sends(&self, offset: u64) -> bool {
        offset >> self.shift == RBR_THR && !self.dlab() && !self.loopback()
    }

    /// Whether the receive FIFO (or holding register) is empty.
    pub fn rx_empty(&self) -> bool {
        self.rx.is_empty()
    }

    fn push_rx(&mut self, byte: u8) {
        let depth = if self.fifo_enabled { RX_FIFO } else { 1 };
        if self.rx.len() < depth {
            self.rx.push_back(byte);
        } else {
            self.overrun = true;
        }
    }

    fn dlab(&self) -> bool {
        self.lcr & LCR_DLAB != 0
    }

    fn loopback(&self) -> bool {
        self.mcr & MCR_LOOP != 0
    }

    fn lsr(&self) -> u8 {
        let mut lsr = LSR_THRE | LSR_TEMT;
        if !self.rx.is_empty() {
            lsr |= LSR_DR;
        }
        if self.overrun {
            lsr |= LSR_OE;
        }
        lsr
    }

    fn msr(&self) -> u8 {
        if self.loopback() {
            let mut msr = 0;
            for (out, input) in [
                (MCR_RTS, MSR_CTS),
                (MCR_DTR, MSR_DSR),
                (MCR_OUT1, MSR_RI),
                (MCR_OUT2, MSR_DCD),
            ] {
                if self.mcr & out != 0 {
                    msr |= input;
                }
            }
            msr
        } else {
            MSR_CTS | MSR_DSR | MSR_DCD
        }
    }

    fn interrupt_identity(&self) -> u8 {
        if self.ier & IER_RLSI != 0 && self.overrun {
            IIR_RLSI
        } else if self.ier & IER_RDI != 0 && !self.rx.is_empty() {
            IIR_RDI
        } else if self.ier & IER_THRI != 0 && self.thre_pending {
            IIR_THRI
        } else {
            IIR_NO_INT
        }
    }

    fn update_interrupt(&mut self) {
        self.interrupt.set(self.interrupt_identity() != IIR_NO_INT);
    }

    fn transmit(&mut self, byte: u8) {
        if self.loopback() {
            self.push_rx(byte);
        } else {
            let _ = self.output.write_all(&[byte]);
            if byte == b'\n' {
                let _ = self.output.flush();
            }
        }
        self.thre_pending = true;
    }

    fn read_register(&mut self, register: u64) -> u8 {
        match register {
            RBR_THR if self.dlab() => self.divisor as u8,
            RBR_THR => self.rx.pop_front().unwrap_or(0),
            IER if self.dlab() => (self.divisor >> 8) as u8,
            IER => self.ier,
            IIR_FCR => {
                let identity = self.interrupt_identity();
                if identity == IIR_THRI {
                    self.thre_pending = false;
                }
                identity
                    | if self.fifo_enabled {
                        IIR_FIFO_ENABLED
                    } else {
                        0
                    }
            }
            LCR => self.lcr,
            MCR => self.mcr,
            LSR => {
                let lsr = self.lsr();
                self.overrun = false;
                lsr
            }
            MSR => self.msr(),
            SCR => self.scr,
            _ => 0,
        }
    }

    fn write_register(&mut self, register: u64, value: u8) {
        match register {
            RBR_THR if self.dlab() => self.divisor = self.divisor & 0xff00 | u16::from(value),
            RBR_THR => self.transmit(value),
            IER if self.dlab() => self.divisor = self.divisor & 0xff | u16::from(value) << 8,
            IER => {
                let enabled = value & !self.ier;
                self.ier = value & (IER_RDI | IER_THRI | IER_RLSI | IER_MSI);
                if enabled & IER_THRI != 0 {
                    self.thre_pending = true;
                }
            }
            IIR_FCR => {
                self.fifo_enabled = value & FCR_ENABLE_FIFO != 0;
                if value & FCR_CLEAR_RCVR != 0 || !self.fifo_enabled {
                    self.rx.clear();
                }
            }
            LCR => self.lcr = value,
            MCR => self.mcr = value & 0x1f,
            SCR => self.scr = value,
            _ => {}
        }
    }

    fn read_designware(&mut self, dw: DesignWare, offset: u64) -> u32 {
        match offset {
            DesignWare::USR => {
                let mut usr = 0x06;
                if !self.rx.is_empty() {
                    usr |= 0x08;
                }
                usr
            }
            DesignWare::RFL => self.rx.len() as u32,
            DesignWare::CPR => dw.cpr,
            DesignWare::UCV => dw.ucv,
            DesignWare::CTR => DesignWare::COMPONENT_TYPE,
            _ => 0,
        }
    }

    fn write_designware(&mut self, offset: u64, width: Width, value: u64) {
        // SRR (0x88) bits 0 and 1 live in byte 0 of the register.
        if let Some(part) =
            femu_bus::block::Write::new(offset, width, value).part(DesignWare::SRR, 1)
        {
            let srr_byte = part.apply(0, u64::MAX, 0);
            if srr_byte & u64::from(DesignWare::SRR_UART_RESET) != 0 {
                self.reset();
            } else if srr_byte & u64::from(DesignWare::SRR_RX_FIFO_RESET) != 0 {
                self.rx.clear();
            }
        }
    }
}

impl Device for Uart {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let value = match self.designware {
            Some(dw) if offset >= Self::LEN << self.shift => {
                u64::from(self.read_designware(dw, offset & !3) >> (offset % 4 * 8))
            }
            _ if !offset.is_multiple_of(1 << self.shift) => 0,
            _ => u64::from(self.read_register(offset >> self.shift)),
        };
        self.update_interrupt();
        value & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match self.designware {
            Some(_) if offset >= Self::LEN << self.shift => {
                self.write_designware(offset, width, value);
            }
            _ if !offset.is_multiple_of(1 << self.shift) => {}
            _ => self.write_register(offset >> self.shift, value as u8),
        }
        self.update_interrupt();
    }

    fn name(&self, offset: u64) -> Option<String> {
        let register = offset >> self.shift;
        let name = match (register, self.dlab()) {
            _ if self.designware.is_some() && offset >= Self::LEN << self.shift => {
                return Some(format!("dw[{offset:#x}]"));
            }
            (RBR_THR, false) => "data",
            (RBR_THR, true) => "divisor_low",
            (IER, false) => "interrupt_enable",
            (IER, true) => "divisor_high",
            (IIR_FCR, _) => "interrupt_identity",
            (LCR, _) => "line_control",
            (MCR, _) => "modem_control",
            (LSR, _) => "line_status",
            (MSR, _) => "modem_status",
            (SCR, _) => "scratch",
            _ => return None,
        };
        Some(name.into())
    }

    fn reset(&mut self) {
        self.ier = 0;
        self.lcr = 0;
        self.mcr = 0;
        self.scr = 0;
        self.divisor = 0;
        self.fifo_enabled = false;
        self.overrun = false;
        self.thre_pending = false;
        self.rx.clear();
        self.update_interrupt();
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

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
        uart.write(0, Width::B1, 0x01);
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

        uart.write(1, Width::B1, u64::from(IER_THRI));
        assert!(irq.take_edge());
        assert_eq!(uart.read(2, Width::B1), 0x02);
        assert_eq!(uart.read(2, Width::B1), 0x01);
        assert!(!irq.level());

        uart.write(0, Width::B1, u64::from(b'A'));
        assert!(irq.take_edge());
        assert_eq!(uart.read(2, Width::B1), 0x02);
    }

    #[test]
    fn passes_the_16550a_probe_on_a_designware_mmio_block() {
        let mut uart = Uart::new(Box::new(std::io::sink()))
            .with_register_shift(2)
            .designware(DesignWare { cpr: 0, ucv: 0 });
        uart.write(MCR << 2, Width::B4, 0x1a);
        assert_eq!(uart.read(MSR << 2, Width::B4) & 0xf0, 0x90);
        uart.write(RBR_THR << 2, Width::B4, 0x55);
        assert_eq!(uart.read(LSR << 2, Width::B4) & 1, 1, "looped back");
        assert_eq!(uart.read(RBR_THR << 2, Width::B4), 0x55);
        uart.write(MCR << 2, Width::B4, 0);
        uart.write(IIR_FCR << 2, Width::B4, 1);
        assert_eq!(uart.read(IIR_FCR << 2, Width::B4) >> 6, 3);
        assert_eq!(uart.read(0xfc, Width::B4) >> 16, 0x4457, "DW");
    }
}
