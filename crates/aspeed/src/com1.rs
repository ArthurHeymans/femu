//! The way between the first serial port of the host and the UARTs of an AST2400 or AST2500.
//!
//! The host's COM1 is in the Super I/O of the BMC and arrives at UART1. HICRA routes it: UART4
//! can listen to what the host sends, and take the place of the pins of UART1 for what the host
//! receives (AST2500 datasheet v1.8, HICRA). Those two routes are all that is modelled. Nothing
//! is on the pins.
//!
//! The bytes take the time they have at 115200 baud, whatever the divisors say. A UART that is
//! read too late loses some.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::io::{self, Write};
use std::rc::Rc;

use femu_bus::Clock;
use femu_core::uart::Uart;

/// HICRA\[27:25\], what UART4 receives, and \[18:16\], what the host does.
const TO_UART4: u32 = 7 << 25;
const TO_UART4_HOST: u32 = 4 << 25;
const TO_HOST: u32 = 7 << 16;
const TO_HOST_UART4: u32 = 6 << 16;

/// Ten bits at 115200 baud.
const BYTE_NS: u64 = 10 * 1_000_000_000 / 115_200;

/// Whether a value of HICRA selects a route that is not modelled.
pub(crate) fn unknown_routes(hicra: u32) -> bool {
    let (uart4, host) = (hicra & TO_UART4, hicra & TO_HOST);
    !matches!(uart4, 0 | TO_UART4_HOST)
        || !matches!(host, 0 | TO_HOST_UART4)
        || hicra & !(TO_UART4 | TO_HOST) != 0
}

/// Bytes on their way, one by one.
#[derive(Default)]
struct Wire {
    bytes: VecDeque<u8>,
    due: u64,
}

impl Wire {
    fn push(&mut self, bytes: &[u8], now: u64) {
        if self.bytes.is_empty() {
            self.due = self.due.max(now + BYTE_NS);
        }
        self.bytes.extend(bytes);
    }

    fn arrived(&mut self, now: u64) -> Option<u8> {
        if now < self.due {
            return None;
        }
        let byte = self.bytes.pop_front()?;
        self.due += BYTE_NS;
        Some(byte)
    }

    fn next_event_ns(&self) -> Option<u64> {
        (!self.bytes.is_empty()).then_some(self.due)
    }
}

/// The transmitter of UART4.
struct Transmitter(Rc<RefCell<Wire>>, Clock);

impl Write for Transmitter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().push(bytes, self.1.now());
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// The serial port of the host, as far as the BMC sees it.
pub struct HostCom1 {
    clock: Clock,
    sent: Wire,
    uart4: Rc<RefCell<Wire>>,
    received: Box<dyn Write>,
}

impl HostCom1 {
    pub(crate) fn new(clock: Clock) -> Self {
        Self {
            clock,
            sent: Wire::default(),
            uart4: Rc::default(),
            received: Box::new(io::sink()),
        }
    }

    /// The output of UART4.
    pub(crate) fn uart4(&self) -> Box<dyn Write> {
        Box::new(Transmitter(self.uart4.clone(), self.clock.clone()))
    }

    /// Where the bytes go that the host receives.
    pub fn attach(&mut self, received: Box<dyn Write>) {
        self.received = received;
    }

    /// Makes the host send `bytes`. It does not wait for anybody to read them.
    pub fn send(&mut self, bytes: &[u8]) {
        self.sent.push(bytes, self.clock.now());
    }

    pub(crate) fn tick(&mut self, hicra: u32, uart4: &mut Uart) {
        let now = self.clock.now();
        while let Some(byte) = self.sent.arrived(now) {
            if hicra & TO_UART4 == TO_UART4_HOST {
                uart4.receive(&[byte]);
            }
        }
        while let Some(byte) = self.uart4.borrow_mut().arrived(now) {
            if hicra & TO_HOST == TO_HOST_UART4 {
                let _ = self.received.write_all(&[byte]);
                let _ = self.received.flush();
            }
        }
    }

    pub(crate) fn next_event_ns(&self) -> Option<u64> {
        let uart4 = self.uart4.borrow().next_event_ns();
        self.sent.next_event_ns().into_iter().chain(uart4).min()
    }
}
