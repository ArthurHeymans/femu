//! Lenovo ThinkPad X60: a 945GM and ICH7-M with a Yonah processor.

use femu_bus::{Clock, Device, Latch, Ram, Width};
use femu_intel::i945::I945Ich7;
use femu_pc::ec::AcpiEc;
use femu_pc::superio::SuperIo;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};
use femu_smbus::Eeprom;

/// ThinkPad PMH7 (Power Management Hub 7) at I/O 0x15e0..0x15f0.
struct Pmh7 {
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
    (Bdf::new(0, 0x1f, 2), intel(0x27c4, 0x02, 0x01_01_8a, 0x00)), // SATA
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
        .ports
        .map(
            0x2e,
            SuperIo::LEN,
            "sio",
            // PC87382: reg 0x29 bits 4 & 3 = clock PLLs locked.
            SuperIo::new(0xea, 0x01).with_status_bits(0x29, 0x18),
        )
        .expect("sio 2e");
    chipset
        .ports
        .map(0x15e0, 0x10, "pmh7", Pmh7::default())
        .expect("pmh7");
    let init_h8 = |ec: &mut AcpiEc| {
        // H8 command registers cleared by the EC once completed:
        // 0x0b = H8_TRACKPOINT_CTRL, 0x3d = H8 command/busy (bit 7).
        ec.set_self_clearing(0x0b);
        ec.set_self_clearing(0x3d);
        // 0x34 bit 4 = fan spinning OK; 0x35 bit 2 = fan check done, bit 4 = 0 (no error).
        ec.ram[0x34] = 0x10;
        ec.ram[0x35] = 0x04;
        // 0x46: bit 2 = LIDS (lid open), bit 4 = HPAC (AC online).
        ec.ram[0x46] = 0x14;
        // 0x78..0x7f: thermal sensors in degrees C.
        ec.ram[0x78..0x80].fill(40);
    };
    let mut h8_ec2 = AcpiEc::default();
    init_h8(&mut h8_ec2);
    chipset
        .ports
        .map(0x1600, 5, "h8_ec2", h8_ec2)
        .expect("h8_ec2");
    chipset
        .ports
        .map(0x164c, 1, "sio_pm", SioPm(0))
        .expect("sio_pm");
    chipset
        .ports
        .map(
            0x164e,
            SuperIo::LEN,
            "h8_sio",
            SuperIo::new(0xea, 0x01).with_status_bits(0x29, 0x18),
        )
        .expect("h8_sio");
    chipset
        .ports
        .map(0x1650, 0x10, "h8_io", Latch::<0x10>::default())
        .expect("h8_io");
    // ThinkPad H8 EC signals power-on readiness with 0x55 on port 62h.
    chipset.ec.set_output(0x55);
    init_h8(&mut chipset.ec);
    // Atmel AT24RF08C / ThinkPad security EEPROM: 4x256B data banks (0x54..0x57)
    // plus 4 control banks (0x5c..0x5f), also mirrored in the H8-gated LPC MMIO
    // window at 0xFFD0_0000. Banks 0x54 ("SER#") and 0x56 ("CON#") need valid
    // non-zero length fields and 8-bit zero-sum headers, otherwise the vendor
    // BIOS enters a CX=0 64 KiB loop that overwrites the IVT.
    let eeprom_bank = |magic: &[u8; 4], len_bytes: &[u8]| {
        let mut buf = vec![0u8; 256];
        buf[0..4].copy_from_slice(magic);
        buf[4..4 + len_bytes.len()].copy_from_slice(len_bytes);
        let sum = buf[..7].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        buf[7] = sum.wrapping_neg();
        buf
    };
    let bank54 = eeprom_bank(b"SER#", &[1, 1]);
    let bank56 = eeprom_bank(b"CON#", &[0x10]);
    for addr in (0x54..=0x57).chain(0x5c..=0x5f) {
        let data = match addr {
            0x54 => bank54.clone(),
            0x56 => bank56.clone(),
            _ => vec![0; 256],
        };
        chipset.smbus.bus.attach(addr, Eeprom::new(data));
    }
    // ICS954309 clock generator on SMBus 0x69.
    chipset.smbus.bus.attach(
        0x69,
        Eeprom::new(vec![
            0x2e, 0xf7, 0x3c, 0x20, 0x01, 0x00, 0x1b, 0x01, 0x54, 0xff, 0xff, 0x07,
        ]),
    );
    // ThinkPad X60 H8-gated LPC security EEPROM window at 0xFFD0_0000.
    let mut sec_eeprom = Ram::new(0x1000);
    for (i, &b) in bank54.iter().enumerate() {
        sec_eeprom.write(i as u64, Width::B1, u64::from(b));
    }
    for (i, &b) in bank56.iter().enumerate() {
        sec_eeprom.write(0x200 + i as u64, Width::B1, u64::from(b));
    }
    chipset
        .mmio
        .map(0xffd0_0000, 0x1000, "sec_eeprom", sec_eeprom)
        .expect("sec_eeprom");
    // Factory-default CMOS image programmed by the X60 vendor BIOS (7BETC9WW)
    // on first boot after an invalid CMOS checksum, with RTC date 2006-01-01.
    #[rustfmt::skip]
    const X60_DEFAULT_CMOS: [u8; 256] = [
        0x00, 0x00, 0x00, 0x00, 0x12, 0x00, 0x01, 0x01, 0x01, 0x06, 0x26, 0x02, 0x00, 0x80, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x02, 0x00, 0xfc, 0x00, 0x00, 0x03, 0x00, 0x9f, 0x05, 0x00,
        0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0xbb, 0xbb, 0x01, 0x00, 0x00, 0x03, 0xa5,
        0x00, 0xfc, 0x20, 0x8c, 0xc1, 0x86, 0x70, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x04, 0x00, 0xb0, 0xbb, 0x00, 0x63, 0xbb, 0x54, 0x2f, 0x07, 0xd0, 0x30, 0x80, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xc0, 0x05, 0x52, 0xf8, 0x01, 0x1d, 0x00, 0x5b, 0x03, 0x02, 0x03, 0x00, 0x00, 0x00,
        0x04, 0x00, 0x00, 0x38, 0xd0, 0x00, 0x00, 0x72, 0x01, 0x06, 0x00, 0x02, 0x87, 0x01, 0x07, 0x00,
        0x00, 0xfe, 0x00, 0x06, 0x71, 0x00, 0x03, 0x12, 0xfc, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xe8, 0x06, 0x00, 0x3c, 0x00, 0xe0, 0x00, 0x08, 0x00, 0x00, 0xb5, 0x04, 0x10, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x66, 0x19, 0xc3, 0x47, 0x34,
        0x00, 0x00, 0x00, 0x00, 0x24, 0x4d, 0x00, 0x44, 0x41, 0x00, 0x00, 0x40, 0x39, 0xaa, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xc0, 0x08, 0x3f, 0x60, 0x00, 0x83, 0x41, 0x1c, 0x00, 0x12, 0xfc, 0x00, 0x00, 0x00, 0x08, 0x00,
        0x80, 0x01, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x40, 0x20, 0x00, 0xff, 0x43, 0x00, 0x00,
        0x00, 0x40, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    ];
    chipset.cmos.load(&X60_DEFAULT_CMOS);
    chipset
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
        let mut chipset = chipset(vec![0; 0x1000], Clock::new(), Box::new(std::io::sink()));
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
    fn pic_routing_and_bridge_swizzling() {
        let mut chipset = chipset(vec![0; 0x1000], Clock::new(), Box::new(std::io::sink()));
        // Program D28IR (PCIe root ports) = 0x3210 (A->PIRQA, B->PIRQB, C->PIRQC, D->PIRQD)
        // and D30IR (PCI bridge) = 0x7654 (A->PIRQE..D->PIRQH).
        chipset.rcba.write(0x3146, Width::B2, 0x3210);
        chipset.rcba.write(0x3142, Width::B2, 0x7654);
        // Program PIRQA -> IRQ 11, PIRQB -> IRQ 10, PIRQE -> disabled (0x80).
        chipset.lpc.write(0x60, Width::B1, 11);
        chipset.lpc.write(0x61, Width::B1, 10);

        // Device 0 INTA# behind PCIe root port 00:1c.0 -> PIRQA (GSI 16, PIC IRQ 11).
        let rp0 = chipset
            .route_behind_bridge(Bdf::new(0, 0x1c, 0), 1, 0, 0)
            .unwrap();
        assert_eq!((rp0.pirq, rp0.gsi, rp0.pic_irq), (0, 16, Some(11)));

        // Device 0 INTA# behind PCIe root port 00:1c.1 rotates by function -> PIRQB (GSI 17, PIC IRQ 10).
        let rp1 = chipset
            .route_behind_bridge(Bdf::new(0, 0x1c, 1), 2, 0, 0)
            .unwrap();
        assert_eq!((rp1.pirq, rp1.gsi, rp1.pic_irq), (1, 17, Some(10)));

        // CardBus/FireWire slot 0 INTA# behind PCI bridge 00:1e.0 -> PIRQE (GSI 20, PIC disabled).
        let pci = chipset
            .route_behind_bridge(Bdf::new(0, 0x1e, 0), 5, 0, 0)
            .unwrap();
        assert_eq!((pci.pirq, pci.gsi, pci.pic_irq), (4, 20, None));
    }
}
