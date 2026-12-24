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

    /// The registers a driver sets up, for a snapshot.
    fn registers(&self) -> Vec<u8> {
        Vec::new()
    }

    /// Takes back what [`Self::registers`] returned.
    fn restore(&mut self, _registers: &mut dyn Iterator<Item = u8>) {}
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

    fn registers(&self) -> Vec<u8> {
        self.0.borrow().registers()
    }

    fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        self.0.borrow_mut().restore(registers);
    }
}

/// Shared handle to a virtual I2C bus.
pub type SharedI2cBus = Rc<RefCell<I2cBus>>;

/// A PCA954x bus switch. Its one register connects each channel whose bit is
/// set to the bus the switch is on.
struct Switch {
    /// The register, which takes effect at the next STOP.
    control: u8,
    connected: u8,
    channels: Vec<I2cBus>,
}

/// Virtual I2C bus hosting 7-bit addressed slaves.
#[derive(Default)]
pub struct I2cBus {
    isolated: bool,
    slaves: BTreeMap<u8, Box<dyn I2cSlave>>,
    switches: BTreeMap<u8, Switch>,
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

    /// Attach a PCA954x switch at its 7-bit address, with nothing connected.
    pub fn attach_switch(&mut self, address: u8, channels: Vec<I2cBus>) {
        assert!(
            (0x70..0x78).contains(&address) && channels.len() <= 8,
            "no PCA954x has address {address:#x} and {} channels",
            channels.len()
        );
        let switch = Switch {
            control: 0,
            connected: 0,
            channels,
        };
        self.switches.insert(address, switch);
    }

    /// The bus with the part that `address` reaches: this one, or one behind
    /// the switches.
    fn reached(&mut self, address: u8) -> Option<&mut Self> {
        if self.slaves.contains_key(&address) || self.switches.contains_key(&address) {
            return Some(self);
        }
        self.switches.values_mut().find_map(|switch| {
            let connected = switch.connected;
            let mut channels = switch.channels.iter_mut().enumerate();
            channels.find_map(|(i, bus)| {
                (connected & 1 << i != 0)
                    .then(|| bus.reached(address))
                    .flatten()
            })
        })
    }

    fn channels(&self) -> impl Iterator<Item = &Self> {
        self.switches.values().flat_map(|switch| &switch.channels)
    }

    /// The registers of the parts and switches here and behind the switches,
    /// for a snapshot.
    pub fn registers(&self) -> Vec<u8> {
        let parts = self.slaves.values().flat_map(|slave| slave.registers());
        let mut registers: Vec<_> = parts.collect();
        for switch in self.switches.values() {
            registers.push(switch.control);
            registers.extend(switch.channels.iter().flat_map(Self::registers));
        }
        registers
    }

    /// Puts back what [`Self::registers`] returned for a bus with the same
    /// parts, between transactions.
    pub fn restore(&mut self, registers: &mut dyn Iterator<Item = u8>) {
        for slave in self.slaves.values_mut() {
            slave.restore(registers);
        }
        for switch in self.switches.values_mut() {
            switch.control = registers.next().unwrap_or(0);
            switch.connected = switch.control;
            for bus in &mut switch.channels {
                bus.restore(registers);
            }
        }
    }

    /// Every switch that sees a STOP connects the channels it was told to.
    fn stop_switches(&mut self) {
        for switch in self.switches.values_mut() {
            for (i, bus) in switch.channels.iter_mut().enumerate() {
                if switch.connected & 1 << i != 0 {
                    bus.stop_switches();
                }
            }
            switch.connected = switch.control;
        }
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
        self.channels().for_each(Self::sync_irq_lines);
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
        let bus = self.reached(addr).ok_or(I2cAbort::AddressNack)?;
        match bus.slaves.get_mut(&addr) {
            Some(slave) => slave.start(is_read, now_ns),
            None => Ok(0),
        }
    }

    pub fn write_byte(&mut self, addr: u8, byte: u8, now_ns: u64) -> Result<u64, I2cAbort> {
        if self.isolated {
            return Err(I2cAbort::AddressNack);
        }
        let bus = self.reached(addr).ok_or(I2cAbort::AddressNack)?;
        if let Some(switch) = bus.switches.get_mut(&addr) {
            switch.control = byte;
            return Ok(0);
        }
        let slave = bus.slaves.get_mut(&addr).ok_or(I2cAbort::AddressNack)?;
        slave.write_byte(byte, now_ns)
    }

    pub fn read_byte(&mut self, addr: u8, now_ns: u64) -> Result<(u8, u64), I2cAbort> {
        if self.isolated {
            return Err(I2cAbort::AddressNack);
        }
        let bus = self.reached(addr).ok_or(I2cAbort::AddressNack)?;
        if let Some(switch) = bus.switches.get(&addr) {
            return Ok((switch.control, 0));
        }
        let slave = bus.slaves.get_mut(&addr).ok_or(I2cAbort::AddressNack)?;
        slave.read_byte(now_ns)
    }

    /// A STOP on the bus, with `addr` the part addressed last. It reaches every
    /// switch, also if nothing answered at `addr`.
    pub fn stop(&mut self, addr: u8, now_ns: u64) {
        if self.isolated {
            return;
        }
        if let Some(bus) = self.reached(addr)
            && let Some(slave) = bus.slaves.get_mut(&addr)
        {
            slave.stop(now_ns);
            if let Some(line) = bus.irq_lines.get(&addr) {
                line.set(slave.irq_asserted());
            }
        }
        self.stop_switches();
    }

    pub fn tick(&mut self, now_ns: u64) {
        for (&addr, slave) in &mut self.slaves {
            slave.tick(now_ns);
            if let Some(line) = self.irq_lines.get(&addr) {
                line.set(slave.irq_asserted());
            }
        }
        for switch in self.switches.values_mut() {
            for bus in &mut switch.channels {
                bus.tick(now_ns);
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let here = self.slaves.values().filter_map(|s| s.next_event_ns());
        here.chain(self.channels().filter_map(Self::next_event_ns))
            .min()
    }

    /// Collect `(gpio_pin, asserted)` states for all slaves with an interrupt pin.
    pub fn irq_states(&self) -> Vec<(u16, bool)> {
        self.slaves
            .values()
            .filter_map(|s| s.irq_pin().map(|pin| (pin, s.irq_asserted())))
            .chain(self.channels().flat_map(Self::irq_states))
            .collect()
    }
}
