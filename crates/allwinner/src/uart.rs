//! The console: a UART with a terminal at the other end of its pins.

use std::cell::Cell;
use std::io::{self, Write};
use std::rc::Rc;

use femu_bus::{Device, Line, Width};
use femu_core::uart::{DesignWare, Uart};

/// What the terminal runs at, and how far off it still reads.
const BAUD: u32 = 115_200;
const TOLERANCE_PERCENT: u32 = 3;

/// A UART as these chips have it. Its component registers read as zero.
pub fn new(output: Box<dyn Write>, interrupt: Line) -> Uart {
    Uart::new(output)
        .with_register_shift(2)
        .designware(DesignWare { cpr: 0, ucv: 0 })
        .with_interrupt(interrupt)
}

/// Passes on what the UART sends if the terminal can read it.
struct Pad {
    terminal: Box<dyn Write>,
    readable: Rc<Cell<bool>>,
}

impl Write for Pad {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if self.readable.get() {
            self.terminal.write_all(bytes)?;
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.terminal.flush()
    }
}

pub struct Console {
    pub uart: Uart,
    readable: Rc<Cell<bool>>,
    muxed: bool,
    clock_hz: u32,
    complaint: Option<String>,
    /// It said so since the terminal last could read.
    complained: bool,
}

impl Console {
    pub fn new(terminal: Box<dyn Write>, interrupt: Line) -> Self {
        let readable = Rc::new(Cell::new(false));
        let pad = Pad {
            terminal,
            readable: readable.clone(),
        };
        Self {
            uart: new(Box::new(pad), interrupt),
            readable,
            muxed: false,
            clock_hz: 0,
            complaint: None,
            complained: false,
        }
    }

    /// Whether the pins are the UART's, and the clock it gets.
    pub fn connect(&mut self, muxed: bool, clock_hz: Option<u32>) {
        self.muxed = muxed;
        self.clock_hz = clock_hz.unwrap_or(0);
    }

    fn baud(&self) -> u32 {
        self.clock_hz / 16 / u32::from(self.uart.divisor()).max(1)
    }

    /// Something else than what was sent arrives, or nothing.
    pub fn take_complaint(&mut self) -> Option<String> {
        self.complaint.take()
    }
}

impl Device for Console {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.uart.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let baud = self.baud();
        let matches = baud.abs_diff(BAUD) * 100 <= BAUD * TOLERANCE_PERCENT;
        let readable = self.muxed && matches;
        self.readable.set(readable);
        if self.uart.sends(offset) {
            if !readable && !self.complained {
                self.complaint = Some(match self.muxed {
                    true => format!("uart0: sends at {baud} baud, the terminal reads {BAUD}"),
                    false => "uart0: sends, but its pins have another function".into(),
                });
            }
            self.complained = !readable;
        }
        self.uart.write(offset, width, value);
    }

    fn storage_only(&self, offset: u64) -> bool {
        self.uart.storage_only(offset)
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.uart.name(offset)
    }

    fn reset(&mut self) {
        self.uart.reset();
    }
}
