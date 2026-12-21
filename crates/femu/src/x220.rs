//! Lenovo ThinkPad X220: a Sandy Bridge processor (Core i5-2540M) with a
//! QM67 PCH (Cougar Point).
//!
//! The PCI functions and their IDs are those of a running X220.

use femu_ahci::{AhciConfig, AhciController, AhciDevice, SataDisk};
use femu_bus::Clock;
use femu_intel::sandybridge::SandyBridge;
use femu_intel::snb_dram::{Calibration, RankTiming};
use femu_net::{
    IntelGbE, IntelGbEConfig, LinkMode, LoopbackWire, MacFamily, PxeConfig, PxeWire, WireBackend,
};
use femu_pc::ec::AcpiEc;
use femu_pc::tpm::TpmTis;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};
use femu_usb::{EhciConfig, EhciController};

use crate::thinkpad::{self, Pmh7};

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

/// EDID of the X220's 12.5" 1366x768 panel (Samsung LTN125AT01).
const PANEL_EDID: [u8; 128] = [
    0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x4c, 0xa3, 0x47, 0x30, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x14, 0x01, 0x03, 0x80, 0x1c, 0x10, 0x78, 0xea, 0x1d, 0x85, 0x91, 0x56, 0x59, 0x8f, 0x26,
    0x18, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x38, 0x1d, 0x56, 0xd4, 0x50, 0x00, 0x16, 0x30, 0x30, 0x20,
    0x25, 0x00, 0x15, 0x9c, 0x10, 0x00, 0x00, 0x19, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x25, 0xd9, 0x06, 0x6a, 0x00, 0x00, 0x00, 0x00, 0xfe, 0x00, 0x53,
    0x41, 0x4d, 0x53, 0x55, 0x4e, 0x47, 0x0a, 0x20, 0x4c, 0xa3, 0x41, 0x54, 0x00, 0x00, 0x00, 0xfe,
    0x00, 0x4c, 0x54, 0x4e, 0x31, 0x32, 0x35, 0x41, 0x54, 0x30, 0x31, 0x34, 0x30, 0x31, 0x00, 0x5d,
];

pub struct X220Options {
    pub disk: Option<Vec<u8>>,
    pub pxe: Option<(String, Vec<u8>)>,
    pub nic_link: LinkMode,
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
    opts: X220Options,
) -> SandyBridge {
    let mut chipset = SandyBridge::new(
        flash,
        Identity::intel(0x0104, 0x09, 0x06_00_00, 0x00), // Sandy Bridge mobile host bridge
        Identity::intel(0x1c4f, PCH_REVISION, 0x06_01_00, 0x80), // QM67 LPC
        Identity::intel(0x1c3a, 0x04, 0x07_80_00, 0x80), // MEI #1
        PANEL_EDID,
        FUNCTIONS.iter().copied(),
        clock.clone(),
    );
    chipset.mchbar.dram.calibration = calibration();
    // GPIO22 is the active-low ThinkPad BIOS recovery / clear-NVRAM strap; pull high for normal boot.
    chipset.set_gpio_lvl_strap(1 << 22);
    attach_peripherals(&mut chipset, console);

    // QM67 Cougar Point AHCI at 00:1f.2 (6 ports; --disk attaches to port 0).
    let sata_bdf = Bdf::new(0, 0x1f, 2);
    let mut ahci_cfg = AhciConfig::intel_cougar_point(6);
    ahci_cfg.pci_identity.revision = PCH_REVISION;
    // Idle ports stop immediately on real hardware; zero virtual delays avoid
    // multi-million-instruction SMM PIT-polling waits during POST.
    ahci_cfg.hba_reset_delay_ns = 0;
    ahci_cfg.stop_delay_ns = 0;
    ahci_cfg.clo_delay_ns = 0;
    let mut ahci = AhciController::new(ahci_cfg, clock.clone())
        .with_irq_line(chipset.endpoint_irq_line(sata_bdf));
    ahci.pci.func.header.interrupt_pin.set(2); // INTB#
    if let Some(image) = opts.disk {
        ahci.attach(0, AhciDevice::Sata(SataDisk::new("FEMU SSD", image)));
    }
    chipset.attach_pci_endpoint(sata_bdf, Box::new(ahci));

    // QM67 Cougar Point EHCI #2 (00:1a.0, 6 ports) and EHCI #1 (00:1d.0, 8 ports).
    let ehci2_bdf = Bdf::new(0, 0x1a, 0);
    let mut ehci2_cfg = EhciConfig::intel_pch(6);
    ehci2_cfg.pci_identity = Identity::intel(0x1c2d, PCH_REVISION, 0x0c_03_20, 0x00);
    let mut ehci2 = EhciController::new(ehci2_cfg, clock.clone())
        .with_irq_line(chipset.endpoint_irq_line(ehci2_bdf));
    ehci2.pci.header.interrupt_pin.set(1); // INTA#
    chipset.attach_pci_endpoint(ehci2_bdf, Box::new(ehci2));

    let ehci1_bdf = Bdf::new(0, 0x1d, 0);
    let mut ehci1_cfg = EhciConfig::intel_pch(8);
    ehci1_cfg.pci_identity = Identity::intel(0x1c26, PCH_REVISION, 0x0c_03_20, 0x00);
    let mut ehci1 =
        EhciController::new(ehci1_cfg, clock).with_irq_line(chipset.endpoint_irq_line(ehci1_bdf));
    ehci1.pci.header.interrupt_pin.set(1); // INTA#
    chipset.attach_pci_endpoint(ehci1_bdf, Box::new(ehci1));

    // QM67 PCH2 integrated 82579LM GbE at 00:19.0 (BARs left at 0 for firmware allocation).
    let nic_bdf = Bdf::new(0, 0x19, 0);
    let wire: Box<dyn WireBackend> = match opts.pxe {
        Some((name, data)) => Box::new(PxeWire::new(PxeConfig::new(name, data))),
        None => Box::new(LoopbackWire::new()),
    };
    let gbe = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Pch2)
            .with_mac([0x00, 0x16, 0x3E, 0x52, 0x54, 0x20])
            .with_link(opts.nic_link)
            .with_bar0_base(0)
            .with_bar1_base(0),
        wire,
    )
    .with_irq_line(chipset.endpoint_irq_line(nic_bdf));
    chipset.attach_pci_endpoint(nic_bdf, Box::new(gbe));
    chipset
}

/// The DRAM signal timings of the X220 this machine was modelled on (two
/// 4 GiB dual-rank DDR3-1333 SO-DIMMs), as its coreboot native raminit
/// trained them. Per lane: receive enable, read DQS P/N, write DQS, write DQ.
fn calibration() -> Calibration {
    type Lane = (i32, i32, i32, i32, i32);
    // No ECC: the ninth lane is never trained; repeat lane 0.
    fn lanes(l: [Lane; 8]) -> [Lane; 9] {
        [l[0], l[1], l[2], l[3], l[4], l[5], l[6], l[7], l[0]]
    }
    let ch0_r0 = lanes([
        (110, 31, 33, 195, 36),
        (91, 29, 33, 193, 30),
        (120, 29, 31, 221, 61),
        (60, 28, 35, 171, 73),
        (193, 28, 32, 301, 76),
        (139, 28, 32, 248, 87),
        (171, 29, 31, 278, 53),
        (162, 30, 34, 253, 93),
    ]);
    let ch0_r1 = lanes([
        (108, 30, 33, 196, 36),
        (89, 29, 33, 192, 30),
        (120, 27, 32, 221, 61),
        (60, 30, 32, 170, 73),
        (194, 29, 29, 301, 76),
        (137, 30, 31, 246, 85),
        (171, 29, 31, 280, 55),
        (162, 31, 33, 251, 91),
    ]);
    let ch1_r0 = lanes([
        (49, 31, 31, 196, 36),
        (33, 32, 33, 188, 90),
        (63, 31, 33, 217, 54),
        (2, 31, 31, 172, 74),
        (140, 31, 30, 299, 72),
        (92, 30, 33, 239, 77),
        (123, 34, 32, 269, 43),
        (112, 31, 33, 250, 87),
    ]);
    let ch1_r1 = lanes([
        (52, 30, 32, 198, 37),
        (35, 33, 34, 189, 90),
        (66, 33, 32, 219, 56),
        (1, 30, 32, 172, 74),
        (142, 30, 32, 299, 72),
        (94, 31, 32, 239, 77),
        (125, 34, 34, 271, 45),
        (113, 32, 33, 251, 90),
    ]);
    // Roundtrip and I/O latency per channel; clock PI per rank; command PI 0.
    let ch0 = |clock, lanes| RankTiming::from_trained(35, 3, clock, 0, lanes);
    let ch1 = |clock, lanes| RankTiming::from_trained(35, 2, clock, 0, lanes);
    let mut calibration = Calibration::default();
    calibration.channels[0][0] = ch0(10, ch0_r0);
    calibration.channels[0][1] = ch0(10, ch0_r1);
    calibration.channels[1][0] = ch1(12, ch1_r0);
    calibration.channels[1][1] = ch1(10, ch1_r1);
    calibration
}

/// The LPC devices of the X220: H8 embedded controller, PMH7, TPM, and a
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
    let init_h8 = |ec: &mut AcpiEc| {
        ec.set_self_clearing(0x0b);
        ec.set_self_clearing(0x3d);
        ec.set_self_clearing(0x50);
        ec.ram[0xf0..0xf8].copy_from_slice(b"8DHT34WW");
    };
    let mut h8_ec2 = AcpiEc::default();
    init_h8(&mut h8_ec2);
    chipset
        .ports
        .map(0x1600, 5, "h8_ec2", h8_ec2)
        .expect("h8_ec2");
    chipset.ec.set_output(0x55);
    init_h8(&mut chipset.ec);

    // STMicro ST33 TPM 1.2 (vendor 104Ah, device 0) at 0xFED4_0000.
    chipset
        .mmio
        .map(TpmTis::BASE, TpmTis::LEN, "tpm", TpmTis::new(0x0000_104a))
        .expect("tpm");

    // ThinkPad AT24RF08C security + DMI EEPROM on SMBus 0x54..0x57, 0x5c..0x5f.
    thinkpad::attach_security_eeprom(&mut chipset.smbus, b"42912WU", b"R9A1234", b"ThinkPad X220");
}
