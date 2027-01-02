//! Writes that are not as wide as the host controller register they go to.

use femu_bus::{Clock, Device, DmaPort, Ram, Width};
use femu_usb::{
    EhciConfig, EhciController, HidKeyboard, KeyboardProfile, OhciController, PortPath, SharedBus,
    UhciController, Violation, XhciConfig, XhciController,
};

fn plug_keyboard(bus: &SharedBus) {
    let keyboard = HidKeyboard::new(KeyboardProfile::default());
    bus.borrow_mut()
        .attach(&PortPath::root(1), Box::new(keyboard))
        .unwrap();
}

/// The offsets of the writes that covered only part of their register.
fn partial_writes(violations: Vec<Violation>) -> Vec<u64> {
    violations
        .into_iter()
        .map(|violation| match violation {
            Violation::PartialRegisterWrite { offset, .. } => offset,
            other => panic!("{other}"),
        })
        .collect()
}

#[test]
fn uhci_writes_reach_the_bytes_they_cover() {
    let mut uhci = UhciController::intel_ich9(Clock::new());
    plug_keyboard(&uhci.bus);

    uhci.write(0x08, Width::B4, 0x1234_5000);
    uhci.write(0x0a, Width::B1, 0xff);
    assert_eq!(uhci.read(0x08, Width::B4), 0x12ff_5000, "FRBASEADD");
    uhci.write(0x04, Width::B4, 0x0123_000f);
    assert_eq!(uhci.read(0x04, Width::B4), 0x0123_000f, "USBINTR, FRNUM");

    // FRNUM and PORTSC take words only.
    let port = uhci.read(0x10, Width::B2);
    uhci.write(0x06, Width::B1, 0x45);
    uhci.write(0x10, Width::B1, 0x02);
    assert_eq!(uhci.read(0x06, Width::B2), 0x0123, "FRNUM");
    assert_eq!(uhci.read(0x10, Width::B2), port, "PORTSC1");
    assert_eq!(partial_writes(uhci.take_violations()), [0x06, 0x10]);
}

#[test]
fn ohci_writes_reach_the_bytes_they_cover() {
    let mut ohci = OhciController::amd_fch(5, Clock::new());
    plug_keyboard(&ohci.bus);

    ohci.write(0x04, Width::B4, 0x0000_0601);
    ohci.write(0x04, Width::B1, 0x02);
    assert_eq!(ohci.read(0x04, Width::B4), 0x0000_0602, "HcControl");
    ohci.write(0x13, Width::B1, 0x80);
    assert_eq!(ohci.read(0x10, Width::B4), 0x8000_0000, "HcInterruptEnable");

    // The root hub registers take dwords only.
    let port = ohci.read(0x54, Width::B4);
    ohci.write(0x56, Width::B1, 0x01);
    assert_eq!(port & 0x1_0101, 0x1_0101, "connected, powered, changed");
    assert_eq!(ohci.read(0x54, Width::B4), port, "HcRhPortStatus");
    assert_eq!(partial_writes(ohci.take_violations()), [0x56]);
}

#[test]
fn ehci_writes_reach_the_bytes_they_cover() {
    let mut ehci = EhciController::new(EhciConfig::intel_pch(6), Clock::new());
    plug_keyboard(&ehci.bus);

    // FRINDEX and the schedule addresses take dwords only.
    ehci.write(0x2c, Width::B4, 0x1234);
    ehci.write(0x34, Width::B4, 0x2000);
    ehci.write(0x38, Width::B4, 0x1000);
    for offset in [0x2c, 0x35, 0x39] {
        ehci.write(offset, Width::B1, 0x42);
    }
    assert_eq!(ehci.read(0x2c, Width::B4), 0x1234, "FRINDEX");
    assert_eq!(ehci.read(0x34, Width::B4), 0x2000, "PERIODICLISTBASE");
    assert_eq!(ehci.read(0x38, Width::B4), 0x1000, "ASYNCLISTADDR");
    assert_eq!(partial_writes(ehci.take_violations()), [0x2c, 0x35, 0x39]);

    // Run an asynchronous schedule of one idle queue head.
    let mut ram = Ram::new(0x3000);
    ram.write(0x1000, Width::B4, 0x1002); // links to itself
    ram.write(0x1004, Width::B4, 1 << 15 | 2 << 12); // list head, high speed
    ram.write(0x1008, Width::B4, 1 << 30); // one transaction per microframe
    ram.write(0x1010, Width::B4, 1); // no qTD
    ram.write(0x1014, Width::B4, 1);
    ehci.write(0x22, Width::B1, 0x04);
    ehci.write(0x20, Width::B1, 0x21);
    assert_eq!(ehci.read(0x20, Width::B4), 0x0004_0021, "USBCMD");

    // The doorbell latches Interrupt on Async Advance, which a one clears.
    ehci.write(0x20, Width::B1, 0x61);
    ehci.process(&mut DmaPort::new(&mut ram, true));
    ehci.write(0x25, Width::B1, 0x20);
    assert_eq!(ehci.read(0x24, Width::B4) & 0x3f, 0x20, "USBSTS");
    ehci.write(0x24, Width::B1, 0x20);
    assert_eq!(ehci.read(0x24, Width::B4) & 0x3f, 0, "USBSTS");

    // Resetting the port with a byte leaves the connect change for later.
    ehci.write(0x64, Width::B4, 0x1000);
    ehci.write(0x65, Width::B1, 0x11);
    assert_eq!(ehci.read(0x64, Width::B4), 0x1103, "PORTSC1");
    assert_eq!(ehci.take_violations(), []);
}

#[test]
fn xhci_writes_reach_the_bytes_they_cover() {
    let mut xhci = XhciController::new(XhciConfig::amd_fch(4, 2), Clock::new());
    plug_keyboard(&xhci.bus);

    xhci.write(0x20, Width::B4, 0x0404);
    xhci.write(0x20, Width::B1, 0x08);
    assert_eq!(xhci.read(0x20, Width::B4), 0x0408, "USBCMD");
    xhci.write(0x50, Width::B8, 0x0000_0001_2345_6780);
    assert_eq!(xhci.read(0x50, Width::B8), 0x0000_0001_2345_6780, "DCBAAP");
    xhci.write(0x54, Width::B4, 0x0000_0002);
    assert_eq!(xhci.read(0x50, Width::B8), 0x0000_0002_2345_6780, "DCBAAP");

    let port = xhci.read(0x420, Width::B4);
    xhci.write(0x422, Width::B1, 0x02);
    assert_eq!(port & 0x2_0001, 0x2_0001, "connected, changed");
    assert_eq!(xhci.read(0x420, Width::B4), port & !0x2_0000, "PORTSC1");

    // DNCTRL, the halves of 64-bit registers and doorbells take dwords only.
    for offset in [0x34, 0x39, 0x51, 0x2000] {
        xhci.write(offset, Width::B1, 0x02);
    }
    assert_eq!(xhci.read(0x34, Width::B4), 0, "DNCTRL");
    assert_eq!(xhci.read(0x38, Width::B8), 0, "CRCR");
    assert_eq!(xhci.read(0x50, Width::B8), 0x0000_0002_2345_6780, "DCBAAP");
    let partial = partial_writes(xhci.take_violations());
    assert_eq!(partial, [0x34, 0x39, 0x51, 0x2000]);
}
