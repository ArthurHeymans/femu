//! Virtual USB bus, hubs, devices, fault scripts, and strict host controllers.

#![forbid(unsafe_code)]

pub mod bus;
pub mod chipset;
mod descriptor;
pub mod ehci;
pub mod fault;
pub mod hid;
pub mod hub;
pub mod mass_storage;
pub mod ohci;
mod registers;
mod transaction;
pub mod uhci;
pub mod violation;
pub mod xhci;

pub use bus::{
    ControlPipe, Link, PortOwner, PortPath, PortState, SetupPacket, SharedBus, TransferResult,
    UsbBus, UsbDevice, UsbSpeed,
};
#[cfg(test)]
pub use chipset::{SerialCapture, TestBoard};
pub use ehci::{EHCI_MMIO_LEN, EhciConfig, EhciController, EhciPci};
pub use fault::{FaultEvent, FaultScript};
pub use hid::{
    HidKeyboard, HidMouse, KeyboardProfile, KeyboardReportMode, MouseProfile, MouseReportMode,
    ps2_extended_to_hid_usage, ps2_set1_to_hid_usage,
};
pub use hub::{Hub, HubKind};
pub use mass_storage::{MassStorage, StorageFaults};
pub use ohci::{OHCI_MMIO_LEN, OhciController};
pub use uhci::{UHCI_IO_LEN, UhciController};
pub use violation::Violation;
pub use xhci::{XHCI_MMIO_LEN, XhciConfig, XhciController, XhciLayout};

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
}
