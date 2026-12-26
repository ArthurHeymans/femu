//! Shared Lenovo ThinkPad X60/X61 board peripherals: PMH7, H8 EC, Super I/O,
//! AT24RF08C security/identity EEPROM, CK505 clock generator, and Ricoh SD.

use std::{cell::RefCell, rc::Rc};

use femu_bus::{Device, Latch, Ram, Width};
use femu_intel::ich::IchSouthbridge;
use femu_pc::ec::AcpiEc;
use femu_pc::superio::SuperIo;
use femu_pc::uart::Uart;
use femu_pci::Identity;
use femu_smbus::Eeprom;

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
