//! SATA and USB controllers that the boards with an Intel PCH attach alike.

use femu_ahci::{AhciConfig, AhciController, AhciDevice, SataDisk};
use femu_bus::Clock;
use femu_intel::ich::IchSouthbridge;
use femu_pci::{Bdf, Identity};
use femu_usb::{EhciConfig, EhciController};

const EHCI1: Bdf = Bdf::new(0, 0x1d, 0);
const EHCI2: Bdf = Bdf::new(0, 0x1a, 0);

/// Attaches an AHCI controller with `disk` on port 0. `interrupt_pin` is what
/// its header reports, 1 for INTA#.
pub fn attach_ahci(
    ich: &mut IchSouthbridge,
    bdf: Bdf,
    config: AhciConfig,
    interrupt_pin: Option<u8>,
    disk: Option<femu_ahci::Medium>,
    clock: Clock,
) {
    let config = AhciConfig {
        // Idle ports stop immediately on real hardware; zero virtual delays
        // avoid multi-million-instruction SMM PIT-polling waits during POST.
        hba_reset_delay_ns: 0,
        stop_delay_ns: 0,
        clo_delay_ns: 0,
        ..config
    };
    let mut ahci = AhciController::new(config, clock).with_irq_line(ich.endpoint_irq_line(bdf));
    if let Some(pin) = interrupt_pin {
        ahci.pci.func.header.interrupt_pin.set(pin);
    }
    if let Some(image) = disk {
        ahci.attach(0, AhciDevice::Sata(SataDisk::new("FEMU SSD", image)));
    }
    ich.attach_pci_endpoint(bdf, Box::new(ahci));
}

/// Attaches EHCI 1 with 8 ports and EHCI 2 with 6, both on INTA#.
pub fn attach_ehci(ich: &mut IchSouthbridge, ehci1: Identity, ehci2: Identity, clock: &Clock) {
    for (bdf, pci_identity, ports) in [(EHCI1, ehci1, 8), (EHCI2, ehci2, 6)] {
        let config = EhciConfig {
            pci_identity,
            ..EhciConfig::intel_pch(ports)
        };
        let mut ehci =
            EhciController::new(config, clock.clone()).with_irq_line(ich.endpoint_irq_line(bdf));
        ehci.pci.func.header.interrupt_pin.set(1);
        ich.attach_pci_endpoint(bdf, Box::new(ehci));
    }
}
