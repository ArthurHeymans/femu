//! Quanta F06 / OCP Leopard: Haswell-EP (Xeon E5-2600 v3) with Wellsburg (C610)
//! PCH and an ASPEED AST2400 BMC on LPC.

use std::cell::RefCell;
use std::rc::Rc;

use femu_ahci::{AhciConfig, AhciController, AhciDevice, SataDisk};
use femu_aspeed::host::{IpmiKcs, KcsUnknownPolicy};
use femu_bus::{Clock, Device, Width};
use femu_intel::grantley::Grantley;
use femu_pc::superio::SuperIo;
use femu_pc::uart::Uart;
use femu_pci::{Bdf, Identity};
use femu_usb::{EhciConfig, EhciController, XhciConfig, XhciController};

struct KcsPort {
    kcs: Rc<RefCell<IpmiKcs>>,
    reg: u64,
}

impl Device for KcsPort {
    fn read(&mut self, _offset: u64, width: Width) -> u64 {
        self.kcs.borrow_mut().read(self.reg, width)
    }

    fn write(&mut self, _offset: u64, width: Width, value: u64) {
        self.kcs.borrow_mut().write(self.reg, width, value);
    }
}

/// Wellsburg C610 B1 stepping revision (`0x05`).
const PCH_REV: u8 = 0x05;

/// PCH PCI functions on bus 0 (excluding LPC `1f.0` and MEI `16.0`).
const PCH_FUNCTIONS: &[(Bdf, Identity)] = &[
    (
        Bdf::new(0, 0x11, 0),
        Identity::intel(0x8d7c, PCH_REV, 0x08_80_00, 0x80),
    ), // SPSR
    (
        Bdf::new(0, 0x11, 4),
        Identity::intel(0x8d62, PCH_REV, 0x01_06_01, 0x80),
    ), // sSATA AHCI
    (
        Bdf::new(0, 0x16, 1),
        Identity::intel(0x8d3b, PCH_REV, 0x07_80_00, 0x80),
    ), // MEI #2
    (
        Bdf::new(0, 0x1c, 0),
        Identity::intel(0x8d10, 0xd5, 0x06_04_00, 0x81),
    ), // RP1
    (
        Bdf::new(0, 0x1c, 1),
        Identity::intel(0x8d12, 0xd5, 0x06_04_00, 0x81),
    ), // RP2
    (
        Bdf::new(0, 0x1c, 2),
        Identity::intel(0x8d14, 0xd5, 0x06_04_00, 0x81),
    ), // RP3
    (
        Bdf::new(0, 0x1c, 3),
        Identity::intel(0x8d16, 0xd5, 0x06_04_00, 0x81),
    ), // RP4
    (
        Bdf::new(0, 0x1f, 2),
        Identity::intel(0x8d02, PCH_REV, 0x01_06_01, 0x80),
    ), // SATA AHCI
    (
        Bdf::new(0, 0x1f, 3),
        Identity::intel(0x8d22, PCH_REV, 0x0c_05_00, 0x00),
    ), // SMBus
    (
        Bdf::new(0, 0x1f, 6),
        Identity::intel(0x8d24, PCH_REV, 0x11_80_00, 0x00),
    ), // Thermal
];

/// Haswell-EP IIO functions on bus 0 (E5 v3 vol. 2 §6).
const IIO_FUNCTIONS: &[(Bdf, Identity)] = &[
    (
        Bdf::new(0, 0x00, 0),
        Identity::intel(0x2f00, 0x02, 0x06_00_00, 0x00),
    ), // DMI2
    (
        Bdf::new(0, 0x01, 0),
        Identity::intel(0x2f02, 0x02, 0x06_04_00, 0x81),
    ), // PCIe 1A
    (
        Bdf::new(0, 0x02, 0),
        Identity::intel(0x2f04, 0x02, 0x06_04_00, 0x81),
    ), // PCIe 2A
    (
        Bdf::new(0, 0x03, 0),
        Identity::intel(0x2f08, 0x02, 0x06_04_00, 0x81),
    ), // PCIe 3A
    (
        Bdf::new(0, 0x04, 0),
        Identity::intel(0x2f20, 0x02, 0x08_80_00, 0x80),
    ), // CBDMA 0
    (
        Bdf::new(0, 0x05, 0),
        Identity::intel(0x2f28, 0x02, 0x08_80_00, 0x80),
    ), // Address Map / VT-d
    (
        Bdf::new(0, 0x05, 1),
        Identity::intel(0x2f29, 0x02, 0x08_80_00, 0x80),
    ), // Hot Plug
    (
        Bdf::new(0, 0x05, 2),
        Identity::intel(0x2f2a, 0x02, 0x08_80_00, 0x80),
    ), // RAS / Global Errors
    (
        Bdf::new(0, 0x05, 4),
        Identity::intel(0x2f2c, 0x02, 0x08_00_20, 0x80),
    ), // IOAPIC
];

/// Haswell-EP uncore functions on the CPU uncore bus (default `0x01`).
const UNCORE_FUNCTIONS: &[((u8, u8), Identity)] = &[
    ((0x08, 0), Identity::intel(0x2f80, 0x02, 0x08_80_00, 0x80)), // QPI 0
    ((0x08, 3), Identity::intel(0x2f83, 0x02, 0x08_80_00, 0x80)), // QPI 0 Link/PHY
    ((0x09, 0), Identity::intel(0x2f90, 0x02, 0x08_80_00, 0x80)), // QPI 1
    ((0x09, 3), Identity::intel(0x2f93, 0x02, 0x08_80_00, 0x80)), // QPI 1 Link/PHY
    ((0x0b, 0), Identity::intel(0x2f81, 0x02, 0x08_80_00, 0x80)), // R3QPI 0
    ((0x0b, 1), Identity::intel(0x2f36, 0x02, 0x11_01_00, 0x80)), // R3QPI 0 PMON
    ((0x0c, 0), Identity::intel(0x2fe0, 0x02, 0x08_80_00, 0x80)), // Cbo 0
    ((0x0c, 1), Identity::intel(0x2fe1, 0x02, 0x08_80_00, 0x80)), // Cbo 1
    ((0x0c, 2), Identity::intel(0x2fe2, 0x02, 0x08_80_00, 0x80)), // Cbo 2
    ((0x0c, 3), Identity::intel(0x2fe3, 0x02, 0x08_80_00, 0x80)), // Cbo 3
    ((0x0c, 4), Identity::intel(0x2fe4, 0x02, 0x08_80_00, 0x80)), // Cbo 4
    ((0x0c, 5), Identity::intel(0x2fe5, 0x02, 0x08_80_00, 0x80)), // Cbo 5
    ((0x0f, 0), Identity::intel(0x2ff8, 0x02, 0x08_80_00, 0x80)), // SAD / Broadcast
    ((0x0f, 1), Identity::intel(0x2ff9, 0x02, 0x08_80_00, 0x80)), // Broadcast
    ((0x0f, 2), Identity::intel(0x2ffa, 0x02, 0x08_80_00, 0x80)), // Broadcast
    ((0x0f, 3), Identity::intel(0x2ffb, 0x02, 0x08_80_00, 0x80)), // Broadcast
    ((0x0f, 4), Identity::intel(0x2ffc, 0x02, 0x08_80_00, 0x80)), // SAD Target
    ((0x0f, 5), Identity::intel(0x2ffd, 0x02, 0x08_80_00, 0x80)), // SAD Target
    ((0x0f, 6), Identity::intel(0x2ffe, 0x02, 0x08_80_00, 0x80)), // SAD Target
    ((0x10, 0), Identity::intel(0x2f1d, 0x02, 0x08_80_00, 0x80)), // R2PCIe
    ((0x10, 5), Identity::intel(0x2f1e, 0x02, 0x08_80_00, 0x80)), // UBOX DECS
    ((0x10, 6), Identity::intel(0x2f7d, 0x02, 0x11_01_00, 0x80)), // UBOX Misc
    ((0x10, 7), Identity::intel(0x2f1f, 0x02, 0x08_80_00, 0x80)), // UBOX Scratchpad
    ((0x12, 0), Identity::intel(0x2fa0, 0x02, 0x08_80_00, 0x80)), // HA0
    ((0x12, 1), Identity::intel(0x2f30, 0x02, 0x11_01_00, 0x80)), // HA0 PMON
    ((0x13, 0), Identity::intel(0x2fa8, 0x02, 0x08_80_00, 0x80)), // iMC0 Main
    ((0x13, 1), Identity::intel(0x2f71, 0x02, 0x08_80_00, 0x80)), // iMC0 RAS
    ((0x13, 2), Identity::intel(0x2faa, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch0
    ((0x13, 3), Identity::intel(0x2fab, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch1
    ((0x13, 4), Identity::intel(0x2fac, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch2
    ((0x13, 5), Identity::intel(0x2fad, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch3
    ((0x14, 0), Identity::intel(0x2fb0, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch0 Ctl / Thermal
    ((0x14, 1), Identity::intel(0x2fb1, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch1 Ctl / Thermal
    ((0x14, 2), Identity::intel(0x2fb2, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch0 DP / Error
    ((0x14, 3), Identity::intel(0x2fb3, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch1 DP / Error
    ((0x14, 4), Identity::intel(0x2fbc, 0x02, 0x08_80_00, 0x80)), // DDRIO 0
    ((0x14, 5), Identity::intel(0x2fbd, 0x02, 0x08_80_00, 0x80)), // DDRIO 0 Ext
    ((0x14, 6), Identity::intel(0x2fbe, 0x02, 0x08_80_00, 0x80)), // DDRIO 1 / Ch0-1 Pair
    ((0x14, 7), Identity::intel(0x2fbf, 0x02, 0x08_80_00, 0x80)), // DDRIO 1 Ext / Ch0-1 Pair Ext
    ((0x15, 0), Identity::intel(0x2fb4, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch2 Ctl / Thermal
    ((0x15, 1), Identity::intel(0x2fb5, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch3 Ctl / Thermal
    ((0x15, 2), Identity::intel(0x2fb6, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch2 DP / Error
    ((0x15, 3), Identity::intel(0x2fb7, 0x02, 0x08_80_00, 0x80)), // iMC0 Ch3 DP / Error
    ((0x17, 4), Identity::intel(0x2fb8, 0x02, 0x08_80_00, 0x80)), // DDRIO 2
    ((0x17, 5), Identity::intel(0x2fb9, 0x02, 0x08_80_00, 0x80)), // DDRIO 2 Ext
    ((0x17, 6), Identity::intel(0x2fba, 0x02, 0x08_80_00, 0x80)), // DDRIO 3 / Ch2-3 Pair
    ((0x17, 7), Identity::intel(0x2fbb, 0x02, 0x08_80_00, 0x80)), // DDRIO 3 Ext / Ch2-3 Pair Ext
    ((0x1e, 0), Identity::intel(0x2f98, 0x02, 0x08_80_00, 0x80)), // PCU0
    ((0x1e, 1), Identity::intel(0x2f99, 0x02, 0x08_80_00, 0x80)), // PCU1
    ((0x1e, 2), Identity::intel(0x2f9a, 0x02, 0x08_80_00, 0x80)), // PCU2
    ((0x1e, 3), Identity::intel(0x2fc0, 0x02, 0x08_80_00, 0x80)), // PCU3
    ((0x1e, 4), Identity::intel(0x2f9c, 0x02, 0x08_80_00, 0x80)), // PCU4
    ((0x1f, 0), Identity::intel(0x2f88, 0x02, 0x08_80_00, 0x80)), // VCU0
    ((0x1f, 2), Identity::intel(0x2f8a, 0x02, 0x08_80_00, 0x80)), // VCU2
];

struct SharedUart(Rc<RefCell<Uart>>);

impl Device for SharedUart {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.0.borrow_mut().read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.0.borrow_mut().write(offset, width, value);
    }

    fn reset(&mut self) {
        self.0.borrow_mut().reset();
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.0.borrow().name(offset)
    }
}

pub struct LeopardOptions {
    pub disk: Option<Vec<u8>>,
    pub cores: usize,
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
    opts: LeopardOptions,
) -> (Grantley, Rc<RefCell<Uart>>) {
    let mut chipset = Grantley::new(
        flash,
        Identity::intel(0x8d47, PCH_REV, 0x06_01_00, 0x80), // Wellsburg C610-T / X99 LPC
        Identity::intel(0x8d3a, PCH_REV, 0x07_80_00, 0x80), // Wellsburg MEI #1
        PCH_FUNCTIONS.iter().copied(),
        IIO_FUNCTIONS.iter().copied(),
        UNCORE_FUNCTIONS.iter().copied(),
        clock.clone(),
    )
    .with_cores(opts.cores);
    // GPIO9 high selects AST2400 (vs AST1010) on Quanta F06.
    chipset.set_gpio_lvl_strap(1 << 9);
    // GPIO45 (bit 13) and GPIO55 (bit 23) on GP_LVL2 high select normal boot
    // (low selects BIOS recovery / TopSwap override in Quanta F06 PlatformEarlyInit).
    chipset.set_gpio_lvl2_strap((1 << 13) | (1 << 23));

    // COM1 (0x3f8) is the host serial console on Quanta F06 / OCP Leopard (57600 8N1).
    let com1_irq = chipset.irq_line(4);
    let uart1 = Rc::new(RefCell::new(Uart::new(console).with_interrupt(com1_irq)));
    chipset
        .ports
        .map(0x3f8, Uart::LEN, "uart1", SharedUart(uart1.clone()))
        .expect("uart 3f8");
    let com2_irq = chipset.irq_line(3);
    chipset
        .ports
        .map(
            0x2f8,
            Uart::LEN,
            "uart2",
            Uart::new(Box::new(std::io::sink())).with_interrupt(com2_irq),
        )
        .expect("uart 2f8");

    // ASPEED AST2400 Super I/O configuration port at 0x2e/0x2f.
    chipset
        .ports
        .map(0x2e, SuperIo::LEN, "ast2400_sio", SuperIo::new(0x00, 0x00))
        .expect("ast2400 sio");

    // IPMI KCS interface (0xca2 data, 0xca3 cmd/status).
    chipset
        .ports
        .map(
            0xca2,
            2,
            "ipmi_kcs",
            IpmiKcs::with_product_id(0x2400, KcsUnknownPolicy::RejectInvalid),
        )
        .expect("ipmi kcs");

    // SMM IPMI KCS channel (0xca8 data, 0xcac cmd/status, spacing 4;
    // bound by Quanta F06 SmmIpmiBmcInitialize).
    let smm_kcs = Rc::new(RefCell::new(IpmiKcs::with_product_id(
        0x2400,
        KcsUnknownPolicy::RejectInvalid,
    )));
    chipset
        .ports
        .map(
            0xca8,
            1,
            "ipmi_smm_kcs_data",
            KcsPort {
                kcs: smm_kcs.clone(),
                reg: 0,
            },
        )
        .expect("ipmi smm kcs data");
    chipset
        .ports
        .map(
            0xcac,
            1,
            "ipmi_smm_kcs_cmd",
            KcsPort {
                kcs: smm_kcs,
                reg: 1,
            },
        )
        .expect("ipmi smm kcs cmd");

    // Wellsburg C610 sSATA AHCI at 00:11.4 (4 ports, 2 KiB ABAR, hardwired INTA# -> PIRQA).
    // Zero virtual reset/stop/CLO delays keep emulation fast; AHCI state transitions still occur.
    let ssata_bdf = Bdf::new(0, 0x11, 4);
    let mut ssata_cfg = AhciConfig::intel_cougar_point(4);
    ssata_cfg.pci_identity = Identity::intel(0x8d62, PCH_REV, 0x01_06_01, 0x80);
    ssata_cfg.abar_len = 0x800;
    ssata_cfg.hba_reset_delay_ns = 0;
    ssata_cfg.stop_delay_ns = 0;
    ssata_cfg.clo_delay_ns = 0;
    let mut ssata = AhciController::new(ssata_cfg, clock.clone())
        .with_irq_line(chipset.endpoint_irq_line(ssata_bdf));
    ssata.pci.func.header.interrupt_pin.set(1);
    chipset.attach_pci_endpoint(ssata_bdf, Box::new(ssata));

    // Primary SATA AHCI at 00:1f.2 (6 ports).
    // Zero virtual reset/stop/CLO delays keep emulation fast; AHCI state transitions still occur.
    let sata_bdf = Bdf::new(0, 0x1f, 2);
    let mut ahci_cfg = AhciConfig::intel_cougar_point(6);
    ahci_cfg.pci_identity = Identity::intel(0x8d02, PCH_REV, 0x01_06_01, 0x80);
    // Wellsburg C610 SATA AHCI (00:1f.2) exposes a 2 KiB ABAR (matches sSATA 00:11.4).
    ahci_cfg.abar_len = 0x800;
    ahci_cfg.hba_reset_delay_ns = 0;
    ahci_cfg.stop_delay_ns = 0;
    ahci_cfg.clo_delay_ns = 0;
    let mut ahci = AhciController::new(ahci_cfg, clock.clone())
        .with_irq_line(chipset.endpoint_irq_line(sata_bdf));
    if let Some(image) = opts.disk {
        ahci.attach(0, AhciDevice::Sata(SataDisk::new("FEMU SSD", image)));
    }
    chipset.attach_pci_endpoint(sata_bdf, Box::new(ahci));

    // Wellsburg C610 USB controllers: xHCI (00:14.0), EHCI #2 (00:1a.0), EHCI #1 (00:1d.0).
    let xhci_bdf = Bdf::new(0, 0x14, 0);
    let mut xhci_cfg = XhciConfig::intel_pch(14, 6);
    xhci_cfg.pci_identity = Identity::intel(0x8d31, PCH_REV, 0x0c_03_30, 0x00);
    let mut xhci = XhciController::new(xhci_cfg, clock.clone())
        .with_irq_line(chipset.endpoint_irq_line(xhci_bdf));
    xhci.pci.header.interrupt_pin.set(1); // INTA#
    chipset.attach_pci_endpoint(xhci_bdf, Box::new(xhci));
    let ehci2_bdf = Bdf::new(0, 0x1a, 0);
    let mut ehci2_cfg = EhciConfig::intel_pch(6);
    ehci2_cfg.pci_identity = Identity::intel(0x8d2d, PCH_REV, 0x0c_03_20, 0x00);
    let mut ehci2 = EhciController::new(ehci2_cfg, clock.clone())
        .with_irq_line(chipset.endpoint_irq_line(ehci2_bdf));
    ehci2.pci.header.interrupt_pin.set(1); // INTA#
    chipset.attach_pci_endpoint(ehci2_bdf, Box::new(ehci2));
    let ehci1_bdf = Bdf::new(0, 0x1d, 0);
    let mut ehci1_cfg = EhciConfig::intel_pch(8);
    ehci1_cfg.pci_identity = Identity::intel(0x8d26, PCH_REV, 0x0c_03_20, 0x00);
    let mut ehci1 =
        EhciController::new(ehci1_cfg, clock).with_irq_line(chipset.endpoint_irq_line(ehci1_bdf));
    ehci1.pci.header.interrupt_pin.set(1); // INTA#
    chipset.attach_pci_endpoint(ehci1_bdf, Box::new(ehci1));
    (chipset, uart1)
}
