//! PCI functions of the Intel C610 PCH (Wellsburg).
//!
//! The PCH itself is [`IchSouthbridge`](crate::ich::IchSouthbridge) with
//! [`IchGeneration::Pch6`](crate::ich::IchGeneration::Pch6).

use femu_pci::{Bdf, Identity};

use crate::ich::SMBUS;

/// Stepping B1.
const REVISION: u8 = 0x05;
const ROOT_PORT_REVISION: u8 = 0xd5;

/// Host Embedded Controller Interface 2.
pub const MEI2: Bdf = Bdf::new(0, 0x16, 1);

const fn function(device: u16, class: u32, header_type: u8) -> Identity {
    Identity::intel(device, REVISION, class, header_type)
}

/// C610-T / X99 LPC bridge.
pub const LPC_ID: Identity = function(0x8d47, 0x06_01_00, 0x80);
pub const MEI_ID: Identity = function(0x8d3a, 0x07_80_00, 0x80);
pub const MEI2_ID: Identity = function(0x8d3b, 0x07_80_00, 0x80);
pub const SATA_ID: Identity = function(0x8d02, 0x01_06_01, 0x80);
pub const SSATA_ID: Identity = function(0x8d62, 0x01_06_01, 0x80);
pub const XHCI_ID: Identity = function(0x8d31, 0x0c_03_30, 0x00);
pub const EHCI1_ID: Identity = function(0x8d26, 0x0c_03_20, 0x00);
pub const EHCI2_ID: Identity = function(0x8d2d, 0x0c_03_20, 0x00);

/// Functions without a model of their own.
pub(crate) const STUBS: [(Bdf, Identity); 3] = [
    (Bdf::new(0, 0x11, 0), function(0x8d7c, 0x08_80_00, 0x80)), // SPSR
    (SMBUS, function(0x8d22, 0x0c_05_00, 0x00)),
    (Bdf::new(0, 0x1f, 6), function(0x8d24, 0x11_80_00, 0x00)), // Thermal
];

/// PCIe root port `index`, from 0. Boards choose which ones exist.
pub const fn root_port(index: u8) -> (Bdf, Identity) {
    let device = 0x8d10 + 2 * index as u16;
    (
        Bdf::new(0, 0x1c, index),
        Identity::intel(device, ROOT_PORT_REVISION, 0x06_04_00, 0x81),
    )
}
