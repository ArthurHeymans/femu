//! Virtual I2C bus and slave device abstraction.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use femu_bus::Line;

/// I2C bus speed mode matching DesignWare `IC_CON.SPEED`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum I2cSpeed {
    /// 100 kHz Standard Mode (`IC_CON.SPEED = 1`).
    Standard100k,
    /// 400 kHz Fast Mode (`IC_CON.SPEED = 2`).
    Fast400k,
}

impl I2cSpeed {
    pub const fn hz(self) -> u32 {
        match self {
            Self::Standard100k => 100_000,
            Self::Fast400k => 400_000,
        }
    }

    pub const fn ic_con_bits(self) -> u32 {
        match self {
            Self::Standard100k => 1,
            Self::Fast400k => 2,
        }
    }

    /// Nominal per-byte transfer time on the wire (9 SCL clocks).
    pub const fn byte_time_ns(self) -> u64 {
        match self {
            Self::Standard100k => 90_000, // 9 bits @ 100 kHz = 90 us
            Self::Fast400k => 22_500,     // 9 bits @ 400 kHz = 22.5 us
        }
    }
}

/// Hardware abort cause during an I2C transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum I2cAbort {
    /// 7-bit target address was not acknowledged (`ABRT_7B_ADDR_NOACK`).
    AddressNack,
    /// Transmitted data byte was not acknowledged (`ABRT_TXDATA_NOACK`).
    DataNack,
    /// Bus arbitration lost to another master (`ARB_LOST`).
    ArbitrationLost,
}

/// An I2C slave device attached to an [`I2cBus`].
pub trait I2cSlave {
    /// 7-bit I2C slave address (`0x08..0x78`).
    fn address(&self) -> u8;

    /// Called on START or Repeated START with `is_read` indicating the R/W bit.
    /// Returns optional clock-stretching delay in nanoseconds.
    fn start(&mut self, is_read: bool, now_ns: u64) -> Result<u64, I2cAbort>;

    /// Master writes one byte to the slave. Returns optional clock-stretching delay in ns.
    fn write_byte(&mut self, byte: u8, now_ns: u64) -> Result<u64, I2cAbort>;

    /// Master reads one byte from the slave. Returns `(byte, clock_stretch_ns)`.
    fn read_byte(&mut self, now_ns: u64) -> Result<(u8, u64), I2cAbort>;

    /// Called on STOP condition (or abort termination).
    fn stop(&mut self, now_ns: u64);

    /// Advance internal timers (delayed reset sentinel, scheduled events).
    fn tick(&mut self, _now_ns: u64) {}

    /// Earliest virtual timestamp at which this slave has a scheduled state transition.
    fn next_event_ns(&self) -> Option<u64> {
        None
    }

    /// Whether this slave is currently asserting its interrupt output (logical asserted = true).
    fn irq_asserted(&self) -> bool {
        false
    }

    /// Optional AMD GPIO pin number wired to this slave's interrupt line.
    fn irq_pin(&self) -> Option<u16> {
        None
    }
}

/// Wrapper allowing an `Rc<RefCell<T>>` slave to be attached to [`I2cBus`] while
/// tests keep a direct handle for live event injection and counters.
pub struct SharedSlave<T>(pub Rc<RefCell<T>>);

impl<T: I2cSlave> I2cSlave for SharedSlave<T> {
    fn address(&self) -> u8 {
        self.0.borrow().address()
    }

    fn start(&mut self, is_read: bool, now_ns: u64) -> Result<u64, I2cAbort> {
        self.0.borrow_mut().start(is_read, now_ns)
    }

    fn write_byte(&mut self, byte: u8, now_ns: u64) -> Result<u64, I2cAbort> {
        self.0.borrow_mut().write_byte(byte, now_ns)
    }

    fn read_byte(&mut self, now_ns: u64) -> Result<(u8, u64), I2cAbort> {
        self.0.borrow_mut().read_byte(now_ns)
    }

    fn stop(&mut self, now_ns: u64) {
        self.0.borrow_mut().stop(now_ns);
    }

    fn tick(&mut self, now_ns: u64) {
        self.0.borrow_mut().tick(now_ns);
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.0.borrow().next_event_ns()
    }

    fn irq_asserted(&self) -> bool {
        self.0.borrow().irq_asserted()
    }

    fn irq_pin(&self) -> Option<u16> {
        self.0.borrow().irq_pin()
    }
}

/// Shared handle to a virtual I2C bus.
pub type SharedI2cBus = Rc<RefCell<I2cBus>>;

/// Virtual I2C bus hosting 7-bit addressed slaves.
#[derive(Default)]
pub struct I2cBus {
    isolated: bool,
    slaves: BTreeMap<u8, Box<dyn I2cSlave>>,
    irq_lines: BTreeMap<u8, Line>,
    /// Optional forced arbitration loss on the next `start()` call.
    pub inject_arb_lost_count: u32,
}

impl I2cBus {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn new_shared() -> SharedI2cBus {
        Rc::new(RefCell::new(Self::new()))
    }

    /// Attach a slave at its 7-bit address.
    pub fn attach(&mut self, slave: Box<dyn I2cSlave>) {
        let addr = slave.address();
        assert!(
            (0x08..0x78).contains(&addr),
            "invalid 7-bit I2C address {addr:#x}"
        );
        self.slaves.insert(addr, slave);
    }

    /// Attach a shared slave (`Rc<RefCell<T>>`) so the caller keeps a handle for live injection.
    pub fn attach_shared<T: I2cSlave + 'static>(&mut self, slave: Rc<RefCell<T>>) {
        self.attach(Box::new(SharedSlave(slave)));
    }

    /// Wire a slave's interrupt output directly to a [`Line`] (for example from `AmdGpio::pin_line`).
    pub fn attach_irq_line(&mut self, addr: u8, line: Line) {
        if let Some(slave) = self.slaves.get(&addr) {
            line.set(slave.irq_asserted());
        }
        self.irq_lines.insert(addr, line);
    }

    /// Push every wired slave's current `irq_asserted()` state to its [`Line`].
    pub fn sync_irq_lines(&self) {
        for (&addr, line) in &self.irq_lines {
            if let Some(slave) = self.slaves.get(&addr) {
                line.set(slave.irq_asserted());
            }
        }
    }

    /// An unselected pad mux isolates the wires, not the controller registers.
    pub fn set_isolated(&mut self, isolated: bool) {
        self.isolated = isolated;
    }

    pub fn start(&mut self, addr: u8, is_read: bool, now_ns: u64) -> Result<u64, I2cAbort> {
        if self.isolated {
            return Err(I2cAbort::AddressNack);
        }
        if self.inject_arb_lost_count > 0 {
            self.inject_arb_lost_count -= 1;
            return Err(I2cAbort::ArbitrationLost);
        }
        let Some(slave) = self.slaves.get_mut(&addr) else {
            return Err(I2cAbort::AddressNack);
        };
        slave.start(is_read, now_ns)
    }

    pub fn write_byte(&mut self, addr: u8, byte: u8, now_ns: u64) -> Result<u64, I2cAbort> {
        if self.isolated {
            return Err(I2cAbort::AddressNack);
        }
        let Some(slave) = self.slaves.get_mut(&addr) else {
            return Err(I2cAbort::AddressNack);
        };
        slave.write_byte(byte, now_ns)
    }

    pub fn read_byte(&mut self, addr: u8, now_ns: u64) -> Result<(u8, u64), I2cAbort> {
        if self.isolated {
            return Err(I2cAbort::AddressNack);
        }
        let Some(slave) = self.slaves.get_mut(&addr) else {
            return Err(I2cAbort::AddressNack);
        };
        slave.read_byte(now_ns)
    }

    pub fn stop(&mut self, addr: u8, now_ns: u64) {
        if self.isolated {
            return;
        }
        if let Some(slave) = self.slaves.get_mut(&addr) {
            slave.stop(now_ns);
            if let Some(line) = self.irq_lines.get(&addr) {
                line.set(slave.irq_asserted());
            }
        }
    }

    pub fn tick(&mut self, now_ns: u64) {
        for (&addr, slave) in &mut self.slaves {
            slave.tick(now_ns);
            if let Some(line) = self.irq_lines.get(&addr) {
                line.set(slave.irq_asserted());
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.slaves.values().filter_map(|s| s.next_event_ns()).min()
    }

    /// Collect `(gpio_pin, asserted)` states for all slaves with an interrupt pin.
    pub fn irq_states(&self) -> Vec<(u16, bool)> {
        self.slaves
            .values()
            .filter_map(|s| s.irq_pin().map(|pin| (pin, s.irq_asserted())))
            .collect()
    }
}
