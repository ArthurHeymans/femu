//! Lenovo ThinkPad X60: a 945GM and ICH7-M with a Yonah processor.

use std::{cell::RefCell, rc::Rc};

use femu_bus::Clock;
use femu_intel::i945::I945Ich7;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};

use crate::thinkpad::{self, BoardIdentity};

/// The functions on bus 0 besides the host and LPC bridges.
const FUNCTIONS: &[(Bdf, Identity)] = &[
    (
        Bdf::new(0, 0x02, 0),
        Identity::intel(0x27a2, 0x03, 0x03_00_00, 0x80),
    ), // graphics
    (
        Bdf::new(0, 0x02, 1),
        Identity::intel(0x27a6, 0x03, 0x03_80_00, 0x80),
    ),
    (
        Bdf::new(0, 0x1b, 0),
        Identity::intel(0x27d8, 0x02, 0x04_03_00, 0x00),
    ), // HD audio
    (
        Bdf::new(0, 0x1c, 0),
        Identity::intel(0x27d0, 0x02, 0x06_04_00, 0x81),
    ), // PCIe ports
    (
        Bdf::new(0, 0x1c, 1),
        Identity::intel(0x27d2, 0x02, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 2),
        Identity::intel(0x27d4, 0x02, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 3),
        Identity::intel(0x27d6, 0x02, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1d, 0),
        Identity::intel(0x27c8, 0x02, 0x0c_03_00, 0x80),
    ), // UHCI
    (
        Bdf::new(0, 0x1d, 1),
        Identity::intel(0x27c9, 0x02, 0x0c_03_00, 0x00),
    ),
    (
        Bdf::new(0, 0x1d, 2),
        Identity::intel(0x27ca, 0x02, 0x0c_03_00, 0x00),
    ),
    (
        Bdf::new(0, 0x1d, 3),
        Identity::intel(0x27cb, 0x02, 0x0c_03_00, 0x00),
    ),
    (
        Bdf::new(0, 0x1d, 7),
        Identity::intel(0x27cc, 0x02, 0x0c_03_20, 0x00),
    ), // EHCI
    (
        Bdf::new(0, 0x1e, 0),
        Identity::intel(0x2448, 0xe2, 0x06_04_01, 0x01),
    ), // PCI bridge
    (
        Bdf::new(0, 0x1f, 1),
        Identity::intel(0x27df, 0x02, 0x01_01_8a, 0x00),
    ), // IDE
    (
        Bdf::new(0, 0x1f, 2),
        Identity::intel(0x27c4, 0x02, 0x01_01_8a, 0x00),
    ), // SATA
    (
        Bdf::new(0, 0x1f, 3),
        Identity::intel(0x27da, 0x02, 0x0c_05_00, 0x00),
    ), // SMBus
];

const IDENTITY: BoardIdentity<'static> = BoardIdentity {
    ec_build_id: b"79HT50WW",
    part_number: b"17097HU",
    serial_number: b"L3A1234",
    version: b"ThinkPad X60",
    // ICS954309 clock generator on SMBus 0x69.
    ck505_regs: &[
        0x2e, 0xf7, 0x3c, 0x20, 0x01, 0x00, 0x1b, 0x01, 0x54, 0xff, 0xff, 0x07,
    ],
};

/// `console` receives what firmware prints on the serial port. The port is
/// in the docking station; the model has it present whether or not the dock's
/// Super I/O was told to enable it.
pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
) -> (I945Ich7, Rc<RefCell<Uart>>) {
    let mut chipset = I945Ich7::new(
        flash,
        Identity::intel(0x27a0, 0x03, 0x06_00_00, 0x00),
        Identity::intel(0x27b9, 0x02, 0x06_01_00, 0x80),
        FUNCTIONS.iter().copied(),
        clock.clone(),
    );
    attach_usb(&mut chipset, clock);
    let uart = thinkpad::attach_peripherals(&mut chipset, console, &IDENTITY);
    (chipset, uart)
}

// Eight ICH7 ports shared by one EHCI controller and four UHCI companions.
fn attach_usb(chipset: &mut I945Ich7, clock: Clock) {
    use femu_usb::{EhciConfig, EhciController, PortOwner, UhciController};
    let mut cfg = EhciConfig::intel_ich9(8, 4);
    cfg.pci_identity = Identity::intel(0x27cc, 2, 0x0c_03_20, 0);
    let ehci_bdf = Bdf::new(0, 0x1d, 7);
    let mut ehci =
        EhciController::new(cfg, clock.clone()).with_irq_line(chipset.endpoint_irq_line(ehci_bdf));
    for &(bdf, id) in FUNCTIONS
        .iter()
        .filter(|(bdf, _)| bdf.device == 0x1d && bdf.function < 4)
    {
        let idx = usize::from(bdf.function);
        let mut uhci = UhciController::with_shared_bus(
            id,
            clock.clone(),
            ehci.bus.clone(),
            PortOwner::Companion(idx),
            idx * 2,
        )
        .with_irq_line(chipset.endpoint_irq_line(bdf));
        uhci.pci.header.interrupt_pin.set(bdf.function + 1);
        chipset.attach_pci_endpoint(bdf, Box::new(uhci));
    }
    ehci.pci.func.header.interrupt_pin.set(4);
    chipset.attach_pci_endpoint(ehci_bdf, Box::new(ehci));
}

pub fn attach_ahci(
    ich: &mut femu_intel::ich::IchSouthbridge,
    clock: Clock,
    disk: Option<femu_ahci::Medium>,
) {
    use femu_ahci::{AhciController, AhciDevice, SataDisk};
    use femu_intel::ich::SATA;
    let mut hba = AhciController::ich7m(clock, ich.endpoint_irq_line(SATA));
    if let Some(data) = disk {
        hba.attach(0, AhciDevice::Sata(SataDisk::new("FEMU SATA", data)));
    }
    ich.attach_pci_endpoint(SATA, Box::new(hba));
}

/// The two SO-DIMM sockets are on separate channels. SPD byte 31 encodes
/// rank density starting at 128 MiB at bit 5 and wrapping at bit 7.
pub fn configure_memory(
    chipset: &mut I945Ich7,
    spds: &[(u8, Vec<u8>)],
    preamble: u8,
) -> Result<(), String> {
    use femu_intel::i945::Ddr2Channel;
    chipset.mchbar.channels = [None; 2];
    for (addr, spd) in spds {
        let slot = match addr {
            0x50 => 0,
            0x51 => 1,
            _ => continue,
        };
        if spd.len() < 32 || spd[2] != 8 || !spd[31].is_power_of_two() {
            return Err(format!(
                "SPD {addr:#x}: expected a single-density DDR2 module"
            ));
        }
        let rank_mib = 128u64 << spd[31].rotate_left(3).trailing_zeros();
        let ranks = u64::from(spd[5] & 7) + 1;
        // Synthetic window, not a measured calibration. Moving the window
        // should change the delays selected by firmware.
        chipset.mchbar.channels[slot] = Some(Ddr2Channel {
            bytes: (rank_mib * ranks) << 20,
            preamble,
            burst: preamble + 12,
        });
    }
    Ok(())
}

/// ThinkWiki lists the AT97SC3203 for the X60 family. A firmware probe
/// alone does not establish that the module is fitted and enabled.
pub fn attach_tpm(chipset: &mut I945Ich7) {
    use femu_pc::tpm::TpmTis;
    chipset
        .mmio
        .map(TpmTis::BASE, TpmTis::LEN, "tpm", TpmTis::new(0x3203_1114))
        .expect("TPM window overlaps another device");
}

#[cfg(test)]
mod tests {
    use femu_bus::{Device, Width};

    use super::*;

    /// What Linux uses on a real X60 for the functions it drives with a
    /// legacy interrupt (the others use MSI): its `/proc/interrupts`.
    const REAL_MACHINE: &[((u8, u8), u8)] = &[
        ((0x1d, 0), 16),
        ((0x1d, 1), 17),
        ((0x1d, 2), 18),
        ((0x1d, 3), 19),
        ((0x1d, 7), 19),
        ((0x1f, 3), 23),
    ];

    /// The root complex routing fstart programs, checked against what the
    /// operating system is told on the real machine.
    #[test]
    fn fstart_routing_matches_the_interrupts_linux_uses() {
        let (mut chipset, _) = chipset(vec![0; 0x1000], Clock::new(), Box::new(std::io::sink()));
        for (offset, width, value) in [
            (0x3100, Width::B4, 0x0000_1230), // D31IP
            (0x3140, Width::B2, 0x1007),      // D31IR
            (0x3108, Width::B4, 0x4000_4321), // D29IP
            (0x3144, Width::B2, 0x3210),      // D29IR
        ] {
            chipset.rcba.write(offset, width, value);
        }
        let routes = chipset.interrupt_routes();
        for ((device, function), gsi) in REAL_MACHINE {
            let bdf = Bdf::new(0, *device, *function);
            let route = routes.iter().find(|route| route.function == bdf);
            assert_eq!(route.map(|route| route.gsi), Some(*gsi), "{bdf}");
        }
        // Northbridge integrated graphics (00:02.0) routes INTA# -> PIRQA -> GSI 16.
        let igd = routes
            .iter()
            .find(|r| r.function == Bdf::new(0, 2, 0))
            .expect("IGD route present");
        assert_eq!((igd.pin, igd.pirq, igd.gsi), (0, 0, 16));
    }

    #[test]
    fn sata_intb_stays_asserted_until_the_device_clears_it() {
        use femu_intel::ich::SATA;
        use femu_pc::Chipset;
        let clock = Clock::new();
        let (mut pc, _) = chipset(vec![0; 0x1000], clock.clone(), Box::new(std::io::sink()));
        pc.rcba.write(0x3100, Width::B4, 0x1230);
        pc.rcba.write(0x3140, Width::B2, 0x1007);
        let irq = pc.endpoint_irq_line(SATA);
        pc.ioapic.redirection[16] = (1 << 15) | 0x31;
        irq.set(true);
        pc.tick();
        assert!(pc.interrupt_pending());
        assert_eq!(pc.acknowledge_interrupt(), 0x31);
        assert!(!pc.interrupt_pending());
        pc.eoi(0x31);
        assert!(pc.interrupt_pending());
        assert_eq!(pc.acknowledge_interrupt(), 0x31);
        irq.set(false);
        pc.tick();
        pc.eoi(0x31);
        assert!(!pc.interrupt_pending());
    }

    #[test]
    fn pic_routing_and_bridge_swizzling() {
        let (mut chipset, _) = chipset(vec![0; 0x1000], Clock::new(), Box::new(std::io::sink()));
        chipset.rcba.write(0x3146, Width::B2, 0x3210);
        chipset.rcba.write(0x3142, Width::B2, 0x7654);
        chipset.lpc.write(0x60, Width::B1, 11);
        chipset.lpc.write(0x61, Width::B1, 10);

        let rp0 = chipset
            .route_behind_bridge(Bdf::new(0, 0x1c, 0), 1, 0, 0)
            .unwrap();
        assert_eq!((rp0.pirq, rp0.gsi, rp0.pic_irq), (0, 16, Some(11)));

        let rp1 = chipset
            .route_behind_bridge(Bdf::new(0, 0x1c, 1), 2, 0, 0)
            .unwrap();
        assert_eq!((rp1.pirq, rp1.gsi, rp1.pic_irq), (1, 17, Some(10)));

        let pci = chipset
            .route_behind_bridge(Bdf::new(0, 0x1e, 0), 5, 0, 0)
            .unwrap();
        assert_eq!((pci.pirq, pci.gsi, pci.pic_irq), (4, 20, None));
    }
}
