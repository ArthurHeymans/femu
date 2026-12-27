//! Lenovo ThinkPad T430: an Ivy Bridge processor (Core i5-3320M) with a QM77
//! PCH (Panther Point).
//!
//! Panther Point is Cougar Point with an xHCI controller in front of four of
//! the USB 2.0 ports, so the machine reuses the Sandy Bridge / Cougar Point
//! model with 7-series and Ivy Bridge identities. The device IDs are the ones
//! Intel's 7-series PCH and 3rd generation Core datasheets list for these
//! parts; the board wiring follows coreboot's `lenovo/t530` (variant `t430`).

use femu_ahci::AhciConfig;
use femu_bus::Clock;
use femu_intel::ich::SATA;
use femu_intel::sandybridge::SandyBridge;
use femu_net::{
    IntelGbE, IntelGbEConfig, LinkMode, LoopbackWire, MacFamily, PxeConfig, PxeWire, WireBackend,
};
use femu_pc::ec::AcpiEc;
use femu_pc::tpm::TpmTis;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};
use femu_usb::{XhciConfig, XhciController};

use crate::pch;
use crate::thinkpad::{self, Pmh7};
use crate::x220;

/// PCH stepping C1 reports revision 04h; its PCIe root ports C4h.
const PCH_REVISION: u8 = 0x04;
const ROOT_PORT_REVISION: u8 = 0xc4;
/// Ivy Bridge E1 stepping: host bridge and graphics report revision 09h.
const CPU_REVISION: u8 = 0x09;

const XHCI: Bdf = Bdf::new(0, 0x14, 0);

/// CAPID0_A as on the i5-2540M; Ivy Bridge reads the DDR frequency fuse
/// from CAPID0_B instead, and bit 1 (write Vref training) stays set.
const CAPID0_A: u32 = 0xe200_619e;
/// CAPID0_B: DDR3-1600 fused maximum (DMFC, bits 6:4 = 5), no 100 MHz
/// reference clock ratios (bits 23:21).
const CAPID0_B: u32 = 0x1408_00d0;

/// The functions on bus 0 besides the host bridge, LPC bridge, MEI and the
/// USB, SATA and network controllers attached below.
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

pub struct T430Options {
    pub disk: Option<Vec<u8>>,
    pub pxe: Option<(String, Vec<u8>)>,
    pub nic_link: LinkMode,
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
    opts: T430Options,
) -> SandyBridge {
    let mut chipset = SandyBridge::new(
        flash,
        Identity::intel(0x0154, CPU_REVISION, 0x06_00_00, 0x00), // Ivy Bridge mobile host bridge
        Identity::intel(0x1e55, PCH_REVISION, 0x06_01_00, 0x80), // QM77 LPC
        Identity::intel(0x1e3a, PCH_REVISION, 0x07_80_00, 0x80), // MEI #1
        // Stands in for the T430's 14" 1366x768 LVDS panel: the X220's
        // 12.5" panel has the same mode.
        x220::PANEL_EDID,
        FUNCTIONS.iter().copied(),
        clock.clone(),
    );
    chipset.set_capabilities(CAPID0_A, CAPID0_B);
    // The modules respond like the X220's when trained.
    chipset.mchbar.dram.calibration = x220::calibration();
    attach_peripherals(&mut chipset, console);

    // QM77 AHCI at 00:1f.2 (6 ports; --disk attaches to port 0).
    let mut ahci = AhciConfig::intel_cougar_point(6);
    ahci.pci_identity.device = 0x1e03;
    ahci.pci_identity.revision = PCH_REVISION;
    pch::attach_ahci(&mut chipset, SATA, ahci, Some(2), opts.disk, clock.clone());

    // xHCI: four SuperSpeed ports and the four USB 2.0 ports it can take
    // over from EHCI (XUSB2PR, USB3_PSSEN).
    let xhci = XhciConfig {
        pci_identity: Identity::intel(0x1e31, PCH_REVISION, 0x0c_03_30, 0x00),
        ..XhciConfig::intel_pch(4, 4)
    };
    let mut xhci =
        XhciController::new(xhci, clock.clone()).with_irq_line(chipset.endpoint_irq_line(XHCI));
    xhci.pci.header.interrupt_pin.set(1); // INTA#
    chipset.attach_pci_endpoint(XHCI, Box::new(xhci));
    let ehci = |device| Identity::intel(device, PCH_REVISION, 0x0c_03_20, 0x00);
    pch::attach_ehci(&mut chipset, ehci(0x1e26), ehci(0x1e2d), &clock);

    // Integrated 82579LM GbE at 00:19.0 (BARs left at 0 for firmware allocation).
    let nic_bdf = Bdf::new(0, 0x19, 0);
    let wire: Box<dyn WireBackend> = match opts.pxe {
        Some((name, data)) => Box::new(PxeWire::new(PxeConfig::new(name, data))),
        None => Box::new(LoopbackWire::new()),
    };
    let gbe = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Pch2)
            .with_mac([0x00, 0x16, 0x3E, 0x52, 0x54, 0x30])
            .with_link(opts.nic_link)
            .with_bar0_base(0)
            .with_bar1_base(0),
        wire,
    )
    .with_irq_line(chipset.endpoint_irq_line(nic_bdf));
    chipset.attach_pci_endpoint(nic_bdf, Box::new(gbe));
    chipset
}

/// The LPC devices of the T430: H8 embedded controller, PMH7, TPM, and a
/// 16550 at 3F8h standing in for the dock's serial port (the console).
fn attach_peripherals(chipset: &mut SandyBridge, console: Box<dyn std::io::Write>) {
    let uart_irq = chipset.irq_line(4);
    chipset
        .ports
        .map(
            0x3f8,
            Uart::LEN,
            "uart",
            Uart::new(console).with_interrupt(uart_irq),
        )
        .expect("uart 3f8");
    chipset
        .ports
        .map(0x15e0, 0x10, "pmh7", Pmh7::default())
        .expect("pmh7");

    // H8 EC: the ACPI interface at 62h/66h and the second one at 1600h.
    let mut h8_ec2 = AcpiEc::default();
    thinkpad::init_h8(&mut h8_ec2, b"G1HT35WW");
    chipset
        .ports
        .map(0x1600, 5, "h8_ec2", h8_ec2)
        .expect("h8_ec2");
    chipset.ec.set_output(0x55);
    thinkpad::init_h8(&mut chipset.ec, b"G1HT35WW");

    // Infineon TPM 1.2 (vendor 15D1h, device 000Bh), one of the parts the
    // vendor DSDT identifies, at 0xFED4_0000.
    chipset
        .mmio
        .map(TpmTis::BASE, TpmTis::LEN, "tpm", TpmTis::new(0x000b_15d1))
        .expect("tpm");

    // ThinkPad security + DMI EEPROM on SMBus 0x54..0x57, 0x5c..0x5f.
    thinkpad::attach_security_eeprom(&mut chipset.smbus, b"2349AB1", b"R9A1234", b"ThinkPad T430");
}
