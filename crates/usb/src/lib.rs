//! Virtual USB bus, hubs, devices, fault scripts, and strict host controllers.

#![forbid(unsafe_code)]

pub mod bus;
pub mod chipset;
pub mod ehci;
pub mod fault;
pub mod hid;
pub mod hub;
pub mod mass_storage;
pub mod ohci;
pub mod uhci;
pub mod violation;
pub mod xhci;

pub use bus::{
    ControlPipe, Link, PortOwner, PortPath, PortState, SetupPacket, SharedBus, TransferResult,
    UsbBus, UsbDevice, UsbSpeed,
};
pub use chipset::{HostController, SerialCapture, UsbTestChipset};
pub use ehci::{EHCI_MMIO_LEN, EhciConfig, EhciController};
pub use fault::{FaultEvent, FaultScript};
pub use hid::{
    HidKeyboard, HidMouse, KeyboardProfile, KeyboardReportMode, MouseProfile, MouseReportMode,
};
pub use hub::{Hub, HubKind};
pub use mass_storage::{MassStorage, StorageFaults};
pub use ohci::{OHCI_MMIO_LEN, OhciController};
pub use uhci::{UHCI_IO_LEN, UhciController};
pub use violation::Violation;
pub use xhci::{XHCI_MMIO_LEN, XhciConfig, XhciController};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shared_topology_moves_device_across_owners_and_catches_addr0_collision() {
        let bus = UsbBus::new_shared(4, true, PortOwner::Ehci);
        bus.borrow_mut()
            .attach(
                &PortPath::root(1),
                Box::new(HidKeyboard::new(KeyboardProfile::default())),
            )
            .unwrap();
        bus.borrow_mut()
            .attach(
                &PortPath::root(2),
                Box::new(HidKeyboard::new(KeyboardProfile::default())),
            )
            .unwrap();

        // Transfer port 1 from EHCI to Companion(0); EHCI no longer sees port 1.
        bus.borrow_mut().set_owner(0, PortOwner::Companion(0));
        assert_eq!(bus.borrow().ports[0].owner, PortOwner::Companion(0));
        assert!(bus.borrow().ports[0].connect_change);

        // Enable both ports under the same owner at address 0 -> collision detected.
        bus.borrow_mut().set_owner(0, PortOwner::Ehci);
        bus.borrow_mut().ports[0].finish_reset(true);
        bus.borrow_mut().ports[1].finish_reset(true);
        let mut guard = bus.borrow_mut();
        let res = guard.find_by_address_for_owner_mut(PortOwner::Ehci, 0);
        assert!(matches!(
            res,
            Err(Violation::AddressZeroCollision { count: 2 })
        ));
    }

    #[test]
    fn control_pipe_buffers_multi_chunk_in_and_handles_out_data_plus_status_in() {
        let mut kbd = HidKeyboard::new(KeyboardProfile::default());
        let mut pipe = ControlPipe::default();

        // Multi-chunk IN: GET_DESCRIPTOR(Device, 18 bytes) read in 8 + 8 + 2 chunks.
        let setup_in = SetupPacket {
            request_type: 0x80,
            request: 0x06,
            value: 0x0100,
            index: 0,
            length: 18,
        };
        assert_eq!(pipe.on_setup(setup_in), TransferResult::ack());
        let TransferResult::Done(c1) = pipe.on_in(&mut kbd, 8) else {
            panic!("chunk 1");
        };
        let TransferResult::Done(c2) = pipe.on_in(&mut kbd, 8) else {
            panic!("chunk 2");
        };
        let TransferResult::Done(c3) = pipe.on_in(&mut kbd, 8) else {
            panic!("chunk 3");
        };
        assert_eq!((c1.len(), c2.len(), c3.len()), (8, 8, 2));
        assert_eq!(pipe.on_out(&mut kbd, &[]), TransferResult::ack());

        // Control OUT with data: HID SET_REPORT(LEDs) -> DataOut -> StatusIn.
        let setup_out = SetupPacket {
            request_type: 0x21,
            request: 0x09,
            value: 0x0200,
            index: 0,
            length: 1,
        };
        assert_eq!(pipe.on_setup(setup_out), TransferResult::ack());
        assert_eq!(pipe.on_out(&mut kbd, &[0x01]), TransferResult::ack());
        assert_eq!(pipe.on_in(&mut kbd, 0), TransferResult::ack());
    }
}
