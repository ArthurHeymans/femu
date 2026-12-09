//! Lenovo ThinkPad X60: a 945GM and ICH7-M with a Yonah processor.

use femu_bus::Clock;
use femu_intel::i945::I945Ich7;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};

const INTEL: u16 = 0x8086;

const fn intel(device: u16, revision: u8, class: u32, header_type: u8) -> Identity {
    Identity {
        vendor: INTEL,
        device,
        revision,
        class,
        header_type,
    }
}

/// The functions on bus 0 besides the host and LPC bridges.
const FUNCTIONS: &[(Bdf, Identity)] = &[
    (Bdf::new(0, 0x02, 0), intel(0x27a2, 0x03, 0x03_00_00, 0x80)), // graphics
    (Bdf::new(0, 0x02, 1), intel(0x27a6, 0x03, 0x03_80_00, 0x80)),
    (Bdf::new(0, 0x1b, 0), intel(0x27d8, 0x02, 0x04_03_00, 0x00)), // HD audio
    (Bdf::new(0, 0x1c, 0), intel(0x27d0, 0x02, 0x06_04_00, 0x81)), // PCIe ports
    (Bdf::new(0, 0x1c, 1), intel(0x27d2, 0x02, 0x06_04_00, 0x81)),
    (Bdf::new(0, 0x1c, 2), intel(0x27d4, 0x02, 0x06_04_00, 0x81)),
    (Bdf::new(0, 0x1c, 3), intel(0x27d6, 0x02, 0x06_04_00, 0x81)),
    (Bdf::new(0, 0x1d, 0), intel(0x27c8, 0x02, 0x0c_03_00, 0x80)), // UHCI
    (Bdf::new(0, 0x1d, 1), intel(0x27c9, 0x02, 0x0c_03_00, 0x00)),
    (Bdf::new(0, 0x1d, 2), intel(0x27ca, 0x02, 0x0c_03_00, 0x00)),
    (Bdf::new(0, 0x1d, 3), intel(0x27cb, 0x02, 0x0c_03_00, 0x00)),
    (Bdf::new(0, 0x1d, 7), intel(0x27cc, 0x02, 0x0c_03_20, 0x00)), // EHCI
    (Bdf::new(0, 0x1e, 0), intel(0x2448, 0xe2, 0x06_04_01, 0x01)), // PCI bridge
    (Bdf::new(0, 0x1f, 1), intel(0x27df, 0x02, 0x01_01_8a, 0x00)), // IDE
    (Bdf::new(0, 0x1f, 2), intel(0x27c4, 0x02, 0x01_01_80, 0x00)), // SATA
    (Bdf::new(0, 0x1f, 3), intel(0x27da, 0x02, 0x0c_05_00, 0x00)), // SMBus
];

/// `console` receives what firmware prints on the serial port. The port is
/// in the docking station; the model has it present whether or not the dock's
/// Super I/O was told to enable it.
pub fn chipset(flash: Vec<u8>, clock: Clock, console: Box<dyn std::io::Write>) -> I945Ich7 {
    let mut chipset = I945Ich7::new(
        flash,
        intel(0x27a0, 0x03, 0x06_00_00, 0x00),
        intel(0x27b9, 0x02, 0x06_01_00, 0x80),
        FUNCTIONS.iter().copied(),
        clock,
    );
    chipset
        .ports
        .map(0x3f8, Uart::LEN, "uart", Uart::new(console))
        .expect("nothing else is mapped yet");
    chipset
}
