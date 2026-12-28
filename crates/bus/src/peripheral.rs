//! Fixed-address MMIO/PIO peripheral traits and typed device violations.

use std::any::Any;
use std::fmt;

use crate::{Device, DmaPort, DmaViolation};

/// Trait implemented by device-specific typed violations (e.g. `femu_usb::Violation`)
/// so violations stay typed through fabric and board sinks instead of stringifying early.
pub trait DeviceViolation: fmt::Debug + fmt::Display + Any + 'static {
    fn as_any(&self) -> &dyn Any;

    /// The DMA contract violation inside, if that is what this is.
    fn dma(&self) -> Option<&DmaViolation> {
        None
    }
}

/// Fixed-range MMIO peripheral mountable on a board (such as `femu_pc::TestBoard`).
pub trait MmioPeripheral: Device + Any {
    fn label(&self) -> &'static str;

    fn tick(&mut self, _dma: &mut DmaPort<'_>) {}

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

    fn tick(&mut self, _dma: &mut DmaPort<'_>) {}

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
