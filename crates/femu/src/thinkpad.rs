//! Shared Lenovo ThinkPad board peripherals and builders: PMH7, H8 EC,
//! Super I/O, AT24RF08C security/identity EEPROM, CK505 clock generator,
//! Ricoh SD, and the Sandy Bridge / Ivy Bridge ThinkPad builder.

use std::{cell::RefCell, rc::Rc};

use femu_ahci::AhciConfig;
use femu_bus::{Clock, Device, Latch, Ram, Width};
use femu_intel::ich::{IchSouthbridge, SATA};
use femu_intel::sandybridge::{PlatformIds, SandyBridge};
use femu_intel::snb_dram::{Calibration, RankTiming};
use femu_net::{
    IntelGbE, IntelGbEConfig, LinkMode, LoopbackWire, MacFamily, PxeConfig, PxeWire, WireBackend,
};
use femu_pc::ec::AcpiEc;
use femu_pc::superio::SuperIo;
use femu_pc::tpm::TpmTis;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};
use femu_smbus::Eeprom;
use femu_spi::{IFD_SIGNATURE, wrap_bios_region};
use femu_usb::{XhciConfig, XhciController};

use crate::pch;

/// ThinkPad PMH7 (Power Management Hub 7) at I/O 0x15e0..0x15f0.
pub struct Pmh7 {
    addr: u8,
    regs: [u8; 256],
    ports: [u8; 16],
}

impl Default for Pmh7 {
    fn default() -> Self {
        let mut regs = [0u8; 256];
        regs[0xc2] = 0x10; // PMH7 ID
        regs[0xc3] = 0x01; // PMH7 revision
        Self {
            addr: 0,
            regs,
            ports: [0; 16],
        }
    }
}

impl Device for Pmh7 {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0x0c => u64::from(self.addr),
            0x0e => u64::from(self.regs[usize::from(self.addr)]),
            n if (n as usize) < self.ports.len() => u64::from(self.ports[n as usize]),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let byte = value as u8;
        match offset {
            0x0c => self.addr = byte,
            0x0e => self.regs[usize::from(self.addr)] = byte,
            n if (n as usize) < self.ports.len() => self.ports[n as usize] = byte,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0x0c => Some("addr_l".into()),
            0x0d => Some("addr_h".into()),
            0x0e => Some(format!("reg[{:#04x}]", self.addr)),
            _ => None,
        }
    }
}

/// NSC PC87382 LDN 0x19 status/command port at 0x164c (bit 3 = ready).
struct SioPm(u8);

impl Device for SioPm {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        u64::from(self.0 | 0x08)
    }

    fn write(&mut self, _offset: u64, _width: Width, value: u64) {
        self.0 = value as u8;
    }
}

pub struct BoardIdentity<'a> {
    pub ec_build_id: &'a [u8; 8],
    pub part_number: &'a [u8; 7],
    pub serial_number: &'a [u8; 7],
    pub version: &'a [u8],
    pub ck505_regs: &'a [u8],
}

/// ThinkPad security + DMI EEPROM (Atmel AT24RF08C) on SMBus 0x54..0x57 and 0x5c..0x5f.
/// Returns `(bank54, bank56)` for boards that also expose the H8-gated LPC window.
pub fn attach_security_eeprom(
    smbus: &mut femu_intel::i801::Smbus,
    part_number: &[u8; 7],
    serial_number: &[u8; 7],
    version: &[u8],
) -> (Vec<u8>, Vec<u8>) {
    let eeprom_bank = |magic: &[u8; 4], len_bytes: &[u8]| {
        let mut buf = vec![0u8; 256];
        buf[0..4].copy_from_slice(magic);
        buf[4..4 + len_bytes.len()].copy_from_slice(len_bytes);
        let sum = buf[..7].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        buf[7] = sum.wrapping_neg();
        buf
    };
    let mut bank54 = eeprom_bank(b"SER#", &[1, 1]);
    bank54[0x27..0x2e].copy_from_slice(part_number);
    bank54[0x2e..0x35].copy_from_slice(serial_number);
    let mut bank56 = eeprom_bank(b"CON#", &[0x10]);
    bank56[0x12..0x22].copy_from_slice(&[
        0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff,
        0x01,
    ]);
    bank56[0x26] = (version.len() + 2) as u8;
    bank56[0x27..0x27 + version.len()].copy_from_slice(version);

    let mut bank57 = vec![0u8; 256];
    // Bit 7 of bank 0x57 offset 0x55 is checked by the X61 vendor BIOS early
    // boot security check before proceeding to memory initialization.
    bank57[0x55] = 0x80;

    for addr in (0x54..=0x57).chain(0x5c..=0x5f) {
        let data = match addr {
            0x54 => bank54.clone(),
            0x56 => bank56.clone(),
            0x57 => bank57.clone(),
            _ => vec![0; 256],
        };
        smbus.bus.attach(addr, Eeprom::new(data));
    }

    (bank54, bank56)
}

/// Attaches the ThinkPad X6x EC, PMH7, dock UART/SIO, AT24RF08C EEPROM,
/// CK505 clock generator, and Ricoh R5C822 SD controller to `ich`.
/// Returns the dock's UART, the console.
pub fn attach_peripherals(
    ich: &mut IchSouthbridge,
    console: Box<dyn std::io::Write>,
    id: &BoardIdentity<'_>,
) -> Rc<RefCell<Uart>> {
    // Ricoh RL5C476 CardBus bridge, function 0 of the device the SD controller
    // is part of: PCI enumeration skips a device without one. The revision is
    // a guess.
    ich.attach_behind_pci_bridge(
        0,
        0,
        Identity {
            vendor: 0x1180,
            device: 0x0476,
            revision: 0xb4,
            class: 0x06_07_00,
            header_type: 0x82,
        },
    );
    // Ricoh R5C822 SD/MMC host controller behind the ICH PCI bridge (00:1e.0).
    ich.attach_behind_pci_bridge(
        0,
        2,
        Identity {
            vendor: 0x1180,
            device: 0x0822,
            revision: 0x19,
            class: 0x08_05_00,
            header_type: 0x80,
        },
    );

    let uart = Uart::new(console).with_interrupt(ich.irq_line(4));
    let uart = Rc::new(RefCell::new(uart));
    ich.ports
        .map(0x3f8, Uart::LEN, "uart", uart.clone())
        .expect("uart 3f8");
    ich.ports
        .map(
            0x2e,
            SuperIo::LEN,
            "sio",
            SuperIo::new(0xea, 0x01).with_status_bits(0x29, 0x18),
        )
        .expect("sio 2e");
    ich.ports
        .map(0x15e0, 0x10, "pmh7", Pmh7::default())
        .expect("pmh7");

    let mut h8_ec2 = AcpiEc::default();
    init_h8(&mut h8_ec2, id.ec_build_id);
    h8_ec2.ram[0x34] = 0x10;
    h8_ec2.ram[0x35] = 0x04;
    h8_ec2.ram[0x46] = 0x14;
    h8_ec2.ram[0x78..0x80].fill(40);
    ich.ports.map(0x1600, 5, "h8_ec2", h8_ec2).expect("h8_ec2");
    ich.ports
        .map(0x164c, 1, "sio_pm", SioPm(0))
        .expect("sio_pm");
    ich.ports
        .map(
            0x164e,
            SuperIo::LEN,
            "h8_sio",
            SuperIo::new(0xea, 0x01).with_status_bits(0x29, 0x18),
        )
        .expect("h8_sio");
    ich.ports
        .map(0x1650, 0x10, "h8_io", Latch::<0x10>::default())
        .expect("h8_io");

    // ThinkPad H8 EC signals power-on readiness with 0x55 on port 62h.
    ich.ec.set_output(0x55);
    init_h8(&mut ich.ec, id.ec_build_id);
    ich.ec.ram[0x34] = 0x10;
    ich.ec.ram[0x35] = 0x04;
    ich.ec.ram[0x46] = 0x14;
    ich.ec.ram[0x78..0x80].fill(40);

    let (bank54, bank56) =
        attach_security_eeprom(&mut ich.smbus, id.part_number, id.serial_number, id.version);

    // Clock generator on SMBus 0x69.
    ich.smbus
        .bus
        .attach(0x69, Eeprom::new(id.ck505_regs.to_vec()));

    // ThinkPad H8-gated LPC security EEPROM window at 0xFFD0_0000.
    let mut sec_eeprom = Ram::new(0x1000);
    for (i, &b) in bank54.iter().enumerate() {
        sec_eeprom.write(i as u64, Width::B1, u64::from(b));
    }
    for (i, &b) in bank56.iter().enumerate() {
        sec_eeprom.write(0x200 + i as u64, Width::B1, u64::from(b));
    }
    ich.mmio
        .map(0xffd0_0000, 0x1000, "sec_eeprom", sec_eeprom)
        .expect("sec_eeprom");
    uart
}

/// Initializes a Lenovo H8/MEC ACPI EC register bank with common self-clearing
/// bits, H8 version bytes (`0xeb`/`0xef`), and the 8-byte board build ID.
pub(crate) fn init_h8(ec: &mut AcpiEc, build_id: &[u8; 8]) {
    ec.set_self_clearing(0x0b);
    ec.set_self_clearing(0x3d);
    ec.set_self_clearing(0x50);
    ec.ram[0xeb] = 0x07;
    ec.ram[0xef] = 0x01;
    ec.ram[0xf0..0xf8].copy_from_slice(build_id);
}

/// EDID of the X220's 12.5" 1366x768 LVDS panel (Samsung LTN125AT01), also
/// used as a stand-in for the T430's 14" 1366x768 panel.
pub(crate) const PANEL_EDID_1366X768: [u8; 128] = [
    0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x4c, 0xa3, 0x47, 0x30, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x14, 0x01, 0x03, 0x80, 0x1c, 0x10, 0x78, 0xea, 0x1d, 0x85, 0x91, 0x56, 0x59, 0x8f, 0x26,
    0x18, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x38, 0x1d, 0x56, 0xd4, 0x50, 0x00, 0x16, 0x30, 0x30, 0x20,
    0x25, 0x00, 0x15, 0x9c, 0x10, 0x00, 0x00, 0x19, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x25, 0xd9, 0x06, 0x6a, 0x00, 0x00, 0x00, 0x00, 0xfe, 0x00, 0x53,
    0x41, 0x4d, 0x53, 0x55, 0x4e, 0x47, 0x0a, 0x20, 0x4c, 0xa3, 0x41, 0x54, 0x00, 0x00, 0x00, 0xfe,
    0x00, 0x4c, 0x54, 0x4e, 0x31, 0x32, 0x35, 0x41, 0x54, 0x30, 0x31, 0x34, 0x30, 0x31, 0x00, 0x5d,
];

/// Runtime options for Sandy Bridge / Ivy Bridge ThinkPads (X220, T430).
pub struct SnbThinkPadOptions {
    pub disk: Option<Vec<u8>>,
    pub pxe: Option<(String, Vec<u8>)>,
    pub nic_link: LinkMode,
    /// No firmware runs to set up the chipset.
    pub direct_kernel: bool,
}

/// The flash part a BIOS region image on its own is put into.
pub struct BiosRegionFlash {
    pub jedec_id: [u8; 3],
    pub size: usize,
    pub vscc: u32,
}

impl BiosRegionFlash {
    /// The flash as the machine has it, and whether it is this part. A BIOS
    /// region image on its own is put behind a flash descriptor: the Ivy
    /// Bridge vendor firmware runs in descriptor mode only (it checks
    /// HSFS.FDV before it lets memory initialisation run). A whole flash
    /// image is taken as it is.
    fn flash_image(&self, image: Vec<u8>) -> (Vec<u8>, bool) {
        let signature = image
            .get(0x10..0x14)
            .map(|b| u32::from_le_bytes(b.try_into().unwrap()));
        if signature == Some(IFD_SIGNATURE) || image.len() > self.size - 0x1000 {
            return (image, false);
        }
        (
            wrap_bios_region(&image, self.size, self.jedec_id, self.vscc),
            true,
        )
    }
}

/// Static hardware description of a Sandy Bridge / Ivy Bridge ThinkPad.
pub struct SnbThinkPadSpec {
    pub ids: PlatformIds,
    pub pch_revision: u8,
    pub functions: &'static [(Bdf, Identity)],
    pub gpio_lvl_strap: u32,
    /// Board-strapped levels of GPIO32-63, read through `GP_LVL2`.
    pub gpio_lvl2_strap: u32,
    pub sata_device: u16,
    pub sata_ports_implemented: u32,
    pub xhci: Option<Identity>,
    /// The flash part to put a BIOS region image behind a descriptor in,
    /// if the vendor firmware needs descriptor mode.
    pub bios_region_flash: Option<BiosRegionFlash>,
    pub ehci_devices: [u16; 2],
    pub mac: [u8; 6],
    pub ec_build_id: &'static [u8; 8],
    pub tpm_did_vid: u32,
    pub part_number: &'static [u8; 7],
    pub serial_number: &'static [u8; 7],
    pub version: &'static [u8],
}

/// Builds a Sandy Bridge or Ivy Bridge ThinkPad chipset from `spec`.
pub fn build_snb_thinkpad(
    spec: &SnbThinkPadSpec,
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
    opts: SnbThinkPadOptions,
) -> SandyBridge {
    let (flash, wrapped) = match &spec.bios_region_flash {
        Some(part) => part.flash_image(flash),
        None => (flash, false),
    };
    let mut chipset = SandyBridge::new(
        flash,
        spec.ids,
        PANEL_EDID_1366X768,
        spec.functions.iter().copied(),
        clock.clone(),
    );
    if wrapped && let Some(part) = &spec.bios_region_flash {
        chipset.ich.flash.nor().set_jedec_id(part.jedec_id);
    }
    chipset.mchbar.dram.calibration = x220_dram_calibration();
    chipset.set_gpio_lvl_strap(spec.gpio_lvl_strap);
    chipset.set_gpio_lvl2_strap(spec.gpio_lvl2_strap);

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

    let mut h8_ec2 = AcpiEc::default();
    init_h8(&mut h8_ec2, spec.ec_build_id);
    chipset
        .ports
        .map(0x1600, 5, "h8_ec2", h8_ec2)
        .expect("h8_ec2");
    chipset.ec.set_output(0x55);
    init_h8(&mut chipset.ec, spec.ec_build_id);

    chipset
        .mmio
        .map(
            TpmTis::BASE,
            TpmTis::LEN,
            "tpm",
            TpmTis::new(spec.tpm_did_vid),
        )
        .expect("tpm");

    attach_security_eeprom(
        &mut chipset.smbus,
        spec.part_number,
        spec.serial_number,
        spec.version,
    );

    let mut ahci = AhciConfig::intel_cougar_point(6);
    ahci.pci_identity.device = spec.sata_device;
    ahci.pci_identity.revision = spec.pch_revision;
    if opts.direct_kernel {
        ahci.ports_implemented = spec.sata_ports_implemented;
    } else {
        ahci.ports_implemented = 0;
        ahci = ahci.set_up_by_firmware();
    }
    pch::attach_ahci(&mut chipset, SATA, ahci, Some(2), opts.disk, clock.clone());

    if let Some(pci_identity) = spec.xhci {
        const XHCI: Bdf = Bdf::new(0, 0x14, 0);
        let config = XhciConfig {
            pci_identity,
            ..XhciConfig::intel_pch(4, 4)
        };
        let mut xhci = XhciController::new(config, clock.clone())
            .with_irq_line(chipset.endpoint_irq_line(XHCI));
        xhci.pci.header.interrupt_pin.set(1);
        chipset.attach_pci_endpoint(XHCI, Box::new(xhci));
    }

    let ehci = |device| Identity::intel(device, spec.pch_revision, 0x0c_03_20, 0x00);
    pch::attach_ehci(
        &mut chipset,
        ehci(spec.ehci_devices[0]),
        ehci(spec.ehci_devices[1]),
        &clock,
    );

    let nic_bdf = Bdf::new(0, 0x19, 0);
    let wire: Box<dyn WireBackend> = match opts.pxe {
        Some((name, data)) => Box::new(PxeWire::new(PxeConfig::new(name, data))),
        None => Box::new(LoopbackWire::new()),
    };
    let gbe = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Pch2)
            .with_mac(spec.mac)
            .with_link(opts.nic_link)
            .with_bar0_base(0)
            .with_bar1_base(0),
        wire,
    )
    .with_irq_line(chipset.endpoint_irq_line(nic_bdf));
    chipset.attach_pci_endpoint(nic_bdf, Box::new(gbe));
    chipset
}

/// The DRAM signal timings of an X220 (two 4 GiB dual-rank DDR3-1333 SO-DIMMs)
/// trained by coreboot native raminit. Per lane: receive enable, read DQS P/N,
/// write DQS, write DQ.
fn x220_dram_calibration() -> Calibration {
    type Lane = (i32, i32, i32, i32, i32);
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
    let ch0 = |clock, lanes| RankTiming::from_trained(35, 3, clock, 0, lanes);
    let ch1 = |clock, lanes| RankTiming::from_trained(35, 2, clock, 0, lanes);
    let mut calibration = Calibration::default();
    calibration.channels[0][0] = ch0(10, ch0_r0);
    calibration.channels[0][1] = ch0(10, ch0_r1);
    calibration.channels[1][0] = ch1(12, ch1_r0);
    calibration.channels[1][1] = ch1(10, ch1_r1);
    calibration
}
