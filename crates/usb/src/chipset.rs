//! Adapters mounting strict [`femu_usb`](crate) host controllers onto
//! [`femu_pci::PciFabric`] (`PciEndpoint`).

use std::any::Any;

use femu_bus::{Device, Width};
#[cfg(test)]
use femu_pc::test_board::MmioPeripheral;
#[cfg(test)]
use femu_pci::DeviceViolation;
use femu_pci::{
    Bdf, CMD_IO_ENABLE, CMD_MEM_ENABLE, EndpointViolation, Header, PciDma, PciEndpoint,
    QuiesceIssue,
};

#[cfg(test)]
pub use femu_pc::test_board::{SerialCapture, TestBoard};

use crate::ehci::{EHCI_MMIO_LEN, EhciController};
use crate::ohci::{OHCI_MMIO_LEN, OhciController};
use crate::uhci::{UHCI_IO_LEN, UhciController};
use crate::violation::Violation;
use crate::xhci::{XHCI_MMIO_LEN, XhciController};

fn map_violations(
    bdf: Bdf,
    label: &'static str,
    violations: Vec<Violation>,
) -> Vec<EndpointViolation> {
    violations
        .into_iter()
        .map(|v| match v {
            Violation::Dma(dma) => EndpointViolation::Dma {
                bdf,
                violation: dma,
            },
            other => EndpointViolation::Device {
                bdf,
                label,
                detail: Box::new(other),
            },
        })
        .collect()
}

fn map_quiesce(bdf: Bdf, label: &'static str, res: Result<(), Vec<String>>) -> Vec<QuiesceIssue> {
    match res {
        Ok(()) => Vec::new(),
        Err(list) => list
            .into_iter()
            .map(|detail| QuiesceIssue::ControllerStillRunning { bdf, label, detail })
            .collect(),
    }
}

impl PciEndpoint for XhciController {
    fn label(&self) -> &'static str {
        "xhci"
    }

    fn config(&self) -> &Header {
        &self.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let lo = u64::from(self.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        (base != 0).then_some((base, XHCI_MMIO_LEN))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn assign_bars(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        let base = (*next_mmio32 + (XHCI_MMIO_LEN - 1)) & !(XHCI_MMIO_LEN - 1);
        *next_mmio32 = base + XHCI_MMIO_LEN;
        self.pci.write(0x10, Width::B4, base & 0xffff_ffff);
        self.pci.write(0x14, Width::B4, base >> 32);
        self.pci.write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE));
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.set_dma_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        XhciController::next_event_ns(self)
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        map_violations(bdf, "xhci", XhciController::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        map_quiesce(bdf, "xhci", XhciController::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

impl PciEndpoint for EhciController {
    fn label(&self) -> &'static str {
        "ehci"
    }

    fn config(&self) -> &Header {
        &self.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let base = u64::from(self.pci.header.bar[0].get() & !0xf);
        (base != 0).then_some((base, EHCI_MMIO_LEN))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn assign_bars(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        let base = (*next_mmio32 + (EHCI_MMIO_LEN - 1)) & !(EHCI_MMIO_LEN - 1);
        *next_mmio32 = base + EHCI_MMIO_LEN;
        self.pci.write(0x10, Width::B4, base);
        self.pci.write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE));
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.set_dma_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        EhciController::next_event_ns(self)
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        map_violations(bdf, "ehci", EhciController::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        map_quiesce(bdf, "ehci", EhciController::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
impl MmioPeripheral for EhciController {
    fn label(&self) -> &'static str {
        "ehci_mmio"
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.set_dma_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        EhciController::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        EhciController::take_violations(self)
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self) -> Vec<String> {
        EhciController::check_quiesced(self)
            .err()
            .unwrap_or_default()
    }
}

impl PciEndpoint for OhciController {
    fn label(&self) -> &'static str {
        "ohci"
    }

    fn config(&self) -> &Header {
        &self.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let base = u64::from(self.pci.header.bar[0].get() & !0xf);
        (base != 0).then_some((base, OHCI_MMIO_LEN))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn assign_bars(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        let base = (*next_mmio32 + (OHCI_MMIO_LEN - 1)) & !(OHCI_MMIO_LEN - 1);
        *next_mmio32 = base + OHCI_MMIO_LEN;
        self.pci.write(0x10, Width::B4, base);
        self.pci.write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE));
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.set_dma_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        OhciController::next_event_ns(self)
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        map_violations(bdf, "ohci", OhciController::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        map_quiesce(bdf, "ohci", OhciController::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

impl PciEndpoint for UhciController {
    fn label(&self) -> &'static str {
        "uhci"
    }

    fn config(&self) -> &Header {
        &self.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn io_window(&self) -> Option<(u16, u16)> {
        if self.pci.header.command.get() & CMD_IO_ENABLE == 0 {
            return None;
        }
        let base = (self.pci.header.bar[4].get() & !0x3) as u16;
        (base != 0).then_some((base, UHCI_IO_LEN as u16))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn assign_bars(&mut self, _next_mmio32: &mut u64, next_io: &mut u16) {
        let base = (*next_io + 31) & !31;
        *next_io = base + 32;
        self.pci.write(0x20, Width::B4, u64::from(base));
        self.pci.write(0x04, Width::B2, u64::from(CMD_IO_ENABLE));
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.set_dma_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        UhciController::next_event_ns(self)
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        map_violations(bdf, "uhci", UhciController::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        map_quiesce(bdf, "uhci", UhciController::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}
