//! Fixed-address MMIO/PIO peripheral traits and typed device violations.

use std::any::Any;
use std::fmt;

use crate::{Device, DmaBus, DmaViolation, Ram};

/// Trait implemented by device-specific typed violations (e.g. `femu_usb::Violation`)
/// so violations stay typed through fabric and board sinks instead of stringifying early.
pub trait DeviceViolation: fmt::Debug + fmt::Display + Any + 'static {
    fn as_any(&self) -> &dyn Any;

    /// The DMA contract violation inside, if that is what this is.
    fn dma(&self) -> Option<&DmaViolation> {
        None
    }
}

/// DMA context passed to peripheral and PCI endpoint `tick` hooks, enforcing
/// Bus Master Enable permission at the [`DmaBus`] boundary.
pub struct DmaContext<'a> {
    ram: &'a mut Ram,
    bus: &'a mut DmaBus,
    bme_allowed: bool,
}

impl<'a> DmaContext<'a> {
    pub fn new(ram: &'a mut Ram, bus: &'a mut DmaBus, bme_allowed: bool) -> Self {
        bus.set_bme_enabled(bme_allowed);
        Self {
            ram,
            bus,
            bme_allowed,
        }
    }

    /// Whether Bus Master DMA is currently permitted for this device.
    pub fn bme_allowed(&self) -> bool {
        self.bme_allowed
    }

    /// Underlying guest RAM (for controllers that enforce `bme_allowed()` on their own [`DmaBus`]).
    pub fn ram_mut(&mut self) -> &mut Ram {
        self.ram
    }

    pub fn dma_bus_mut(&mut self) -> &mut DmaBus {
        self.bus
    }

    pub fn read_bytes(
        &mut self,
        label: &'static str,
        addr: u64,
        align: u64,
        out: &mut [u8],
    ) -> bool {
        self.bus.read_bytes(self.ram, label, addr, align, out)
    }

    pub fn write_bytes(&mut self, label: &'static str, addr: u64, align: u64, data: &[u8]) -> bool {
        self.bus.write_bytes(self.ram, label, addr, align, data)
    }

    pub fn read_u32(&mut self, label: &'static str, addr: u64, align: u64) -> Option<u32> {
        self.bus.read_u32(self.ram, label, addr, align)
    }

    pub fn write_u32(&mut self, label: &'static str, addr: u64, align: u64, value: u32) -> bool {
        self.bus.write_u32(self.ram, label, addr, align, value)
    }

    pub fn read_u64(&mut self, label: &'static str, addr: u64, align: u64) -> Option<u64> {
        self.bus.read_u64(self.ram, label, addr, align)
    }

    pub fn write_u64(&mut self, label: &'static str, addr: u64, align: u64, value: u64) -> bool {
        self.bus.write_u64(self.ram, label, addr, align, value)
    }
}

/// Fixed-range MMIO peripheral mountable on a board (such as `femu_pc::TestBoard`).
pub trait MmioPeripheral: Device + Any {
    fn label(&self) -> &'static str;

    fn tick(&mut self, _dma: &mut DmaContext<'_>) {}

    fn next_event_ns(&self) -> Option<u64> {
        None
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        Vec::new()
    }

    fn arm_handoff(&mut self) {}

    fn check_quiesced(&mut self) -> Vec<String> {
        Vec::new()
    }
}

/// Fixed-range PIO peripheral mountable on a board (such as `femu_pc::TestBoard`).
pub trait IoPeripheral: Device + Any {
    fn label(&self) -> &'static str;

    fn tick(&mut self, _dma: &mut DmaContext<'_>) {}

    fn next_event_ns(&self) -> Option<u64> {
        None
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        Vec::new()
    }

    fn arm_handoff(&mut self) {}

    fn check_quiesced(&mut self) -> Vec<String> {
        Vec::new()
    }
}
