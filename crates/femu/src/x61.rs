//! Lenovo ThinkPad X61: a GM965 (Crestline) and ICH8-M with a Merom processor.

use std::{cell::RefCell, rc::Rc};

use femu_bus::Clock;
use femu_intel::gm965::Gm965Ich8;
use femu_net::{IntelGbE, IntelGbEConfig, LinkMode, LoopbackWire, MacFamily};
use femu_pc::tpm::TpmTis;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};

use crate::thinkpad::{self, BoardIdentity};

/// The functions on bus 0 besides the host and LPC bridges.
const FUNCTIONS: &[(Bdf, Identity)] = &[
    (
        Bdf::new(0, 0x02, 0),
        Identity::intel(0x2a02, 0x0c, 0x03_00_00, 0x80),
    ), // GM965 IGD
    (
        Bdf::new(0, 0x02, 1),
        Identity::intel(0x2a03, 0x0c, 0x03_80_00, 0x80),
    ),
    (
        Bdf::new(0, 0x1a, 0),
        Identity::intel(0x2834, 0x03, 0x0c_03_00, 0x80),
    ), // UHCI #4
    (
        Bdf::new(0, 0x1a, 1),
        Identity::intel(0x2835, 0x03, 0x0c_03_00, 0x00),
    ), // UHCI #5
    (
        Bdf::new(0, 0x1a, 7),
        Identity::intel(0x283a, 0x03, 0x0c_03_20, 0x00),
    ), // EHCI #2
    (
        Bdf::new(0, 0x1b, 0),
        Identity::intel(0x284b, 0x03, 0x04_03_00, 0x00),
    ), // HD audio
    (
        Bdf::new(0, 0x1c, 0),
        Identity::intel(0x283f, 0x03, 0x06_04_00, 0x81),
    ), // PCIe ports
    (
        Bdf::new(0, 0x1c, 1),
        Identity::intel(0x2841, 0x03, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 2),
        Identity::intel(0x2843, 0x03, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1c, 3),
        Identity::intel(0x2845, 0x03, 0x06_04_00, 0x81),
    ),
    (
        Bdf::new(0, 0x1d, 0),
        Identity::intel(0x2830, 0x03, 0x0c_03_00, 0x80),
    ), // UHCI #1
    (
        Bdf::new(0, 0x1d, 1),
        Identity::intel(0x2831, 0x03, 0x0c_03_00, 0x00),
    ), // UHCI #2
    (
        Bdf::new(0, 0x1d, 2),
        Identity::intel(0x2832, 0x03, 0x0c_03_00, 0x00),
    ), // UHCI #3
    (
        Bdf::new(0, 0x1d, 7),
        Identity::intel(0x2836, 0x03, 0x0c_03_20, 0x00),
    ), // EHCI #1
    (
        Bdf::new(0, 0x1e, 0),
        Identity::intel(0x2448, 0xf3, 0x06_04_01, 0x01),
    ), // PCI bridge
    (
        Bdf::new(0, 0x1f, 2),
        Identity::intel(0x2828, 0x03, 0x01_01_8f, 0x00),
    ), // SATA (IDE mode)
    (
        Bdf::new(0, 0x1f, 3),
        Identity::intel(0x283e, 0x03, 0x0c_05_00, 0x00),
    ), // SMBus
];

const IDENTITY: BoardIdentity<'static> = BoardIdentity {
    ec_build_id: b"7MHT25WW",
    part_number: b"7675CTO",
    serial_number: b"L3B5678",
    version: b"ThinkPad X61",
    // CK505 clock generator on SMBus 0x69.
    ck505_regs: &[
        0x2e, 0xf7, 0x3c, 0x20, 0x01, 0x00, 0x1b, 0x01, 0x54, 0xff, 0xff, 0x07,
    ],
};

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
    nic_link: LinkMode,
) -> (Gm965Ich8, Rc<RefCell<Uart>>) {
    let mut chipset = Gm965Ich8::new(
        flash,
        Identity::intel(0x2a00, 0x0c, 0x06_00_00, 0x00), // GM965 host bridge
        Identity::intel(0x2815, 0x03, 0x06_01_00, 0x80), // ICH8-M LPC
        FUNCTIONS.iter().copied(),
        clock,
    );
    let uart = thinkpad::attach_peripherals(&mut chipset, console, &IDENTITY);
    // Atmel AT97SC3203 TPM 1.2 TIS at 0xFED4_0000.
    chipset
        .mmio
        .map(TpmTis::BASE, TpmTis::LEN, "tpm", TpmTis::new(0x3203_1114))
        .expect("tpm");
    // ICH8-M integrated 82566MM GbE at 00:19.0 (BARs left at 0 for firmware allocation).
    let nic_bdf = Bdf::new(0, 0x19, 0);
    let gbe = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Ich8)
            .with_mac([0x00, 0x16, 0x3E, 0x52, 0x54, 0x61])
            .with_link(nic_link)
            .with_bar0_base(0)
            .with_bar1_base(0),
        Box::new(LoopbackWire::new()),
    )
    .with_irq_line(chipset.endpoint_irq_line(nic_bdf));
    chipset.attach_pci_endpoint(nic_bdf, Box::new(gbe));
    (chipset, uart)
}

#[cfg(test)]
mod tests {
    use femu_bus::Width;
    use femu_intel::i801::{HST_CNT, HST_STS, XMIT_SLVA};
    use femu_intel::ich::SMBUS;
    use femu_pc::Chipset;
    use femu_pci::CMD_IO_ENABLE;

    use super::*;

    #[test]
    fn warm_reset_keeps_gbe_inta() {
        let (mut pc, _) = chipset(
            Vec::new(),
            Clock::new(),
            Box::new(std::io::sink()),
            LinkMode::default(),
        );
        let interrupt_pin = |pc: &mut Gm965Ich8| {
            let hit = pc.config_southbridge(Bdf::new(0, 0x19, 0), 0x3d);
            hit.device.read(hit.offset, Width::B1)
        };
        assert_eq!(interrupt_pin(&mut pc), 1, "INTA# before warm reset");
        Chipset::warm_reset(&mut pc);
        assert_eq!(interrupt_pin(&mut pc), 1, "INTA# after warm reset");
    }

    #[test]
    fn warm_reset_aborts_smbus_block_read() {
        const SMBASE: u16 = 0x400;
        let (mut pc, _) = chipset(
            Vec::new(),
            Clock::new(),
            Box::new(std::io::sink()),
            LinkMode::default(),
        );
        let enable_smbus = |pc: &mut Gm965Ich8| {
            for (reg, width, value) in [
                (0x20, Width::B4, u64::from(SMBASE | 1)), // SMB_BASE
                (0x04, Width::B2, u64::from(CMD_IO_ENABLE)),
                (0x40, Width::B1, 1), // HOSTC.HST_EN
            ] {
                let hit = pc.config_southbridge(SMBUS, reg);
                hit.device.write(hit.offset, width, value);
            }
        };
        let start_block_read = |pc: &mut Gm965Ich8| {
            let clockgen = XMIT_SLVA::ADDRESS.val(0x69) + XMIT_SLVA::READ::SET;
            let start = HST_CNT::START::SET + HST_CNT::SMB_CMD::Block;
            for (reg, value) in [(0x03, 0), (0x04, clockgen.value), (0x02, start.value)] {
                let hit = pc.port(SMBASE + reg, Width::B1).expect("SMBus I/O");
                hit.device.write(hit.offset, Width::B1, u64::from(value));
            }
        };
        let status = |pc: &mut Gm965Ich8| {
            let hit = pc.port(SMBASE, Width::B1).expect("SMBus I/O");
            hit.device.read(hit.offset, Width::B1)
        };
        let block_pending = u64::from((HST_STS::HOST_BUSY::SET + HST_STS::BYTE_DONE::SET).value);

        enable_smbus(&mut pc);
        start_block_read(&mut pc);
        assert_eq!(status(&mut pc), block_pending, "block read started");
        Chipset::warm_reset(&mut pc);
        enable_smbus(&mut pc);
        assert_eq!(status(&mut pc), 0, "host status after warm reset");
        start_block_read(&mut pc);
        assert_eq!(status(&mut pc) & block_pending, block_pending);
    }
}
