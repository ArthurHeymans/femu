//! Quanta F06 / OCP Leopard: Haswell-EP (Xeon E5-2600 v3) with Wellsburg (C610)
//! PCH and an ASPEED AST2400 BMC on LPC.

use std::cell::RefCell;
use std::rc::Rc;

use femu_ahci::AhciConfig;
use femu_aspeed::host::{IpmiKcs, KcsUnknownPolicy};
use femu_bus::{Clock, Device, Width};
use femu_intel::grantley::{Grantley, Memory};
use femu_intel::ich::{SATA, SSATA, XHCI};
use femu_intel::wellsburg;
use femu_pc::superio::SuperIo;
use femu_pc::uart::Uart;
use femu_usb::{XhciConfig, XhciController};

use crate::pch;
use crate::setup::SpdEntry;

const AST2400: u16 = 0x2400;

/// The memory sockets: every channel has two, and each of the processor's
/// SMBus segments serves two channels (F06 UncoreInitPeim ffe9fa24).
const SOCKETS: [(usize, u8); 8] = [
    (0, 0x50),
    (0, 0x51),
    (0, 0x54),
    (0, 0x55),
    (1, 0x50),
    (1, 0x51),
    (1, 0x54),
    (1, 0x55),
];

/// One of a KCS interface's two registers, for a board that spreads them.
struct KcsRegister {
    kcs: Rc<RefCell<IpmiKcs>>,
    register: u64,
}

impl Device for KcsRegister {
    fn read(&mut self, _offset: u64, width: Width) -> u64 {
        self.kcs.read(self.register, width)
    }

    fn write(&mut self, _offset: u64, width: Width, value: u64) {
        self.kcs.write(self.register, width, value);
    }

    fn name(&self, _offset: u64) -> Option<String> {
        self.kcs.name(self.register)
    }
}

pub struct LeopardOptions {
    pub disk: Option<femu_ahci::Medium>,
    pub cores: usize,
}

/// Returns the machine and its console, COM1.
pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
    spds: Vec<SpdEntry>,
    opts: LeopardOptions,
) -> Result<(Grantley, Rc<RefCell<Uart>>), String> {
    let root_ports = (0..4).map(wellsburg::root_port);
    let memory = Memory::new(&SOCKETS, spds)?;
    let mut chipset = Grantley::new(flash, memory, root_ports, opts.cores, clock.clone());
    // GPIO9 high selects AST2400 (vs AST1010) on Quanta F06.
    chipset.set_gpio_lvl_strap(1 << 9);
    // GPIO45 (bit 13) and GPIO55 (bit 23) on GP_LVL2 high select normal boot
    // (low selects BIOS recovery / TopSwap override in Quanta F06 PlatformEarlyInit).
    chipset.set_gpio_lvl2_strap((1 << 13) | (1 << 23));
    let com1 = attach_lpc(&mut chipset, console);

    // sSATA has 4 ports and SATA 6. Both have a 2 KiB ABAR.
    let ahci = |ports, pci_identity| AhciConfig {
        pci_identity,
        abar_len: 0x800,
        // Grantley does not deliver messages yet.
        pch_capabilities: false,
        ..AhciConfig::intel_cougar_point(ports).set_up_by_firmware()
    };
    let ssata = ahci(4, wellsburg::SSATA_ID);
    pch::attach_ahci(&mut chipset, SSATA, ssata, Some(1), None, clock.clone());
    // D31IP routes the pin of the primary controller.
    let sata = ahci(6, wellsburg::SATA_ID);
    pch::attach_ahci(&mut chipset, SATA, sata, None, opts.disk, clock.clone());

    let xhci = XhciConfig {
        pci_identity: wellsburg::XHCI_ID,
        ..XhciConfig::intel_pch(14, 6)
    };
    let mut xhci =
        XhciController::new(xhci, clock.clone()).with_irq_line(chipset.endpoint_irq_line(XHCI));
    xhci.pci.header.interrupt_pin.set(1); // INTA#
    chipset.attach_pci_endpoint(XHCI, Box::new(xhci));
    pch::attach_ehci(
        &mut chipset,
        wellsburg::EHCI1_ID,
        wellsburg::EHCI2_ID,
        &clock,
    );
    Ok((chipset, com1))
}

/// The devices at fixed ports: two UARTs and the BMC. Returns COM1, the host
/// console (57600 8N1).
fn attach_lpc(chipset: &mut Grantley, console: Box<dyn std::io::Write>) -> Rc<RefCell<Uart>> {
    let com1 = Uart::new(console).with_interrupt(chipset.irq_line(4));
    let com1 = Rc::new(RefCell::new(com1));
    let com2 = Uart::new(Box::new(std::io::sink())).with_interrupt(chipset.irq_line(3));
    let kcs = || {
        IpmiKcs::with_product_id(AST2400, KcsUnknownPolicy::RejectInvalid)
            .with_events(chipset.board_events.clone())
    };
    let host_kcs = kcs();
    let smm_kcs = Rc::new(RefCell::new(kcs()));

    let ports = &mut chipset.ports;
    ports
        .map(0x3f8, Uart::LEN, "uart1", com1.clone())
        .expect("uart1");
    ports.map(0x2f8, Uart::LEN, "uart2", com2).expect("uart2");
    let sio = SuperIo::new(0x00, 0x00);
    ports
        .map(0x2e, SuperIo::LEN, "ast2400_sio", sio)
        .expect("ast2400_sio");
    ports.map(0xca2, 2, "ipmi_kcs", host_kcs).expect("ipmi_kcs");
    // F06 SmmIpmiBmcInitialize uses this interface, with the registers four
    // ports apart.
    for (register, port, label) in [
        (0, 0xca8, "ipmi_smm_kcs_data"),
        (1, 0xcac, "ipmi_smm_kcs_cmd"),
    ] {
        let kcs = smm_kcs.clone();
        ports
            .map(port, 1, label, KcsRegister { kcs, register })
            .expect(label);
    }
    com1
}
