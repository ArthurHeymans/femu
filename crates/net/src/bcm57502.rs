//! Broadcom BCM57502 (`14e4:1752`) as firmware sees it: the configuration
//! space of one of its functions, as read on a Tyan S8047 but without the VPD,
//! MSI-X and extended capabilities. Its registers are not modelled. No BAR decodes, so an access to one counts as unmapped.

use femu_bus::{Device, Width};
use femu_pci::{Header, Identity, PciEndpoint, PcieFunction};

const PM_CAP: u8 = 0x48;
const PCIE_CAP: u8 = 0xac;
/// Of [`PcieFunction::specific`].
const PCIE_CAP_AT: u64 = PCIE_CAP as u64 - 0x40;

pub struct Bcm57502 {
    pci: PcieFunction,
}

impl Bcm57502 {
    /// The controller's two ports, functions 0 and 1.
    pub fn ports() -> Vec<Box<dyn PciEndpoint>> {
        vec![Box::new(Self::port(1)), Box::new(Self::port(2))]
    }

    fn port(interrupt_pin: u8) -> Self {
        let mut pci = PcieFunction::new(Identity {
            vendor: 0x14e4,
            device: 0x1752,
            revision: 0x12,
            class: 0x02_00_00,
            header_type: 0x80,
        });
        pci.header.set_mmio64_bar(0, 0x1_0000, true);
        pci.header.set_mmio64_bar(2, 0x100_0000, true);
        pci.header.set_mmio64_bar(4, 0x8000, true);
        pci.header.subsystem.set(0x4250_14e4);
        pci.header.interrupt_pin.set(interrupt_pin);
        // Express endpoint, 16 GT/s x8 and trained. Device Control is as the
        // vendor BIOS leaves it.
        for (at, value) in [
            (0x00, 0x0002_0010),
            (0x04, 0x112c_8da2),
            (0x08, 0x0000_2d57),
            (0x0c, 0x0044_c084),
            (0x10, 0x1084_0040),
        ] {
            pci.specific.write(PCIE_CAP_AT + at, Width::B4, value);
        }
        pci.header.capabilities_ptr.set(PCIE_CAP);
        pci.configure_pm(PM_CAP, 0xc803);
        Self { pci }
    }
}

impl PciEndpoint for Bcm57502 {
    fn label(&self) -> &'static str {
        "bcm57502"
    }

    fn config(&self) -> &Header {
        &self.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }

    fn as_any(&self) -> &(dyn std::any::Any + 'static) {
        self
    }

    fn as_any_mut(&mut self) -> &mut (dyn std::any::Any + 'static) {
        self
    }
}
