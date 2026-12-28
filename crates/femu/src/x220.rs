//! Lenovo ThinkPad X220: a Sandy Bridge processor (Core i5-2540M) with a
//! QM67 PCH (Cougar Point).
//!
//! The PCI functions and their IDs are those of a running X220.

use femu_intel::sandybridge::{Capabilities, PlatformIds};
use femu_pci::{Bdf, Identity};

use crate::thinkpad::SnbThinkPadSpec;

/// PCH stepping B3 reports revision 05h; its PCIe root ports B5h.
const PCH_REVISION: u8 = 0x05;
const ROOT_PORT_REVISION: u8 = 0xb5;

/// The functions on bus 0 besides the host bridge, LPC bridge and MEI.
const FUNCTIONS: &[(Bdf, Identity)] = &[
    (
        Bdf::new(0, 0x02, 0),
        Identity::intel(0x0126, 0x09, 0x03_00_00, 0x00),
    ), // HD Graphics 3000
    (
        Bdf::new(0, 0x1b, 0),
        Identity::intel(0x1c20, PCH_REVISION, 0x04_03_00, 0x00),
    ), // HD audio
    (
        Bdf::new(0, 0x1c, 0),
        Identity::intel(0x1c10, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ), // PCIe ports
    (
        Bdf::new(0, 0x1c, 1),
        Identity::intel(0x1c12, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 2),
        Identity::intel(0x1c14, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 3),
        Identity::intel(0x1c16, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 4),
        Identity::intel(0x1c18, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 5),
        Identity::intel(0x1c1a, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 6),
        Identity::intel(0x1c1c, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 7),
        Identity::intel(0x1c1e, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1f, 3),
        Identity::intel(0x1c22, PCH_REVISION, 0x0c_05_00, 0x00),
    ), // SMBus
    (
        Bdf::new(0, 0x1f, 6),
        Identity::intel(0x1c24, PCH_REVISION, 0x11_80_00, 0x00),
    ), // Thermal
];

pub const SPEC: SnbThinkPadSpec = SnbThinkPadSpec {
    ids: PlatformIds {
        host: Identity::intel(0x0104, 0x09, 0x06_00_00, 0x00),
        capabilities: Capabilities::SANDY_BRIDGE,
        lpc: Identity::intel(0x1c4f, PCH_REVISION, 0x06_01_00, 0x80),
        mei: Identity::intel(0x1c3a, 0x04, 0x07_80_00, 0x80),
    },
    pch_revision: PCH_REVISION,
    functions: FUNCTIONS,
    // GPIO22 is the active-low ThinkPad BIOS recovery / clear-NVRAM strap; pull high for normal boot.
    gpio_lvl_strap: 1 << 22,
    sata_device: 0x1c03,
    sata_ports_implemented: 0x3f,
    xhci: None,
    bios_region_flash: None,
    ehci_devices: [0x1c26, 0x1c2d],
    mac: [0x00, 0x16, 0x3E, 0x52, 0x54, 0x20],
    ec_build_id: b"8DHT34WW",
    // STMicro ST33 TPM 1.2 (vendor 104Ah, device 0).
    tpm_did_vid: 0x0000_104a,
    part_number: b"42912WU",
    serial_number: b"R9A1234",
    version: b"ThinkPad X220",
};
