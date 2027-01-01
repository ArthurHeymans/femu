//! Lenovo ThinkPad T430: an Ivy Bridge processor (Core i5-3320M) with a QM77
//! PCH (Panther Point).
//!
//! Panther Point is Cougar Point with an xHCI controller in front of four of
//! the USB 2.0 ports, so the machine reuses the Sandy Bridge / Cougar Point
//! model with 7-series and Ivy Bridge identities. The device IDs are the ones
//! Intel's 7-series PCH and 3rd generation Core datasheets list for these
//! parts; the board wiring follows coreboot's `lenovo/t530` (variant `t430`).

use femu_intel::sandybridge::{Capabilities, PlatformIds};
use femu_pci::{Bdf, Identity};

use crate::thinkpad::{BiosRegionFlash, SnbThinkPadSpec};

/// PCH stepping C1 reports revision 04h; its PCIe root ports C4h.
const PCH_REVISION: u8 = 0x04;
const ROOT_PORT_REVISION: u8 = 0xc4;
/// Ivy Bridge E1 stepping: host bridge and graphics report revision 09h.
const CPU_REVISION: u8 = 0x09;

/// The functions on bus 0 besides the host bridge, LPC bridge, MEI and the
/// USB, SATA and network controllers attached by the shared builder.
const FUNCTIONS: &[(Bdf, Identity)] = &[
    (
        Bdf::new(0, 0x02, 0),
        Identity::intel(0x0166, CPU_REVISION, 0x03_00_00, 0x00),
    ), // HD Graphics 4000
    (
        Bdf::new(0, 0x1b, 0),
        Identity::intel(0x1e20, PCH_REVISION, 0x04_03_00, 0x00),
    ), // HD audio
    (
        Bdf::new(0, 0x1c, 0),
        Identity::intel(0x1e10, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ), // PCIe ports
    (
        Bdf::new(0, 0x1c, 1),
        Identity::intel(0x1e12, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 2),
        Identity::intel(0x1e14, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 3),
        Identity::intel(0x1e16, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 4),
        Identity::intel(0x1e18, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 5),
        Identity::intel(0x1e1a, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 6),
        Identity::intel(0x1e1c, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 7),
        Identity::intel(0x1e1e, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1f, 3),
        Identity::intel(0x1e22, PCH_REVISION, 0x0c_05_00, 0x00),
    ), // SMBus
    (
        Bdf::new(0, 0x1f, 6),
        Identity::intel(0x1e24, PCH_REVISION, 0x11_80_00, 0x00),
    ), // Thermal
];

pub const SPEC: SnbThinkPadSpec = SnbThinkPadSpec {
    ids: PlatformIds {
        host: Identity::intel(0x0154, CPU_REVISION, 0x06_00_00, 0x00),
        capabilities: Capabilities::IVY_BRIDGE,
        lpc: Identity::intel(0x1e55, PCH_REVISION, 0x06_01_00, 0x80),
        mei: Identity::intel(0x1e3a, PCH_REVISION, 0x07_80_00, 0x80),
    },
    pch_revision: PCH_REVISION,
    functions: FUNCTIONS,
    // GPIO21 = DGPU_NOT_INSTALLED (coreboot hybrid_graphics); GPIO22 = active-low recovery strap.
    gpio_lvl_strap: (1 << 21) | (1 << 22),
    gpio_lvl2_strap: 0,
    sata_device: 0x1e03,
    // coreboot `variants/t430/overridetree.cb`: sata_port_map = 0x17.
    sata_ports_implemented: 0x17,
    xhci: Some(Identity::intel(0x1e31, PCH_REVISION, 0x0c_03_30, 0x00)),
    // An Eon EN25QH128 (16 MiB), one of the parts the vendor firmware has a
    // driver for. It looks the part up in the descriptor's VSCC table and
    // stops in DXE if it finds no driver for it. 4 KiB erase with opcode
    // 0x20, 64-byte write granularity.
    bios_region_flash: Some(BiosRegionFlash {
        jedec_id: [0x1c, 0x70, 0x18],
        size: 16 << 20,
        vscc: 0x2005_2005,
    }),
    ehci_devices: [0x1e26, 0x1e2d],
    mac: [0x00, 0x16, 0x3E, 0x52, 0x54, 0x30],
    ec_build_id: b"G1HT35WW",
    // Infineon TPM 1.2 (vendor 15D1h, device 000Bh).
    tpm_did_vid: 0x000b_15d1,
    part_number: b"2349AB1",
    serial_number: b"R9A1234",
    version: b"ThinkPad T430",
};
