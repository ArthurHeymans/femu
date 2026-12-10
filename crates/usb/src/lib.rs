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
pub mod xhci;

pub use bus::{PortPath, PortState, SetupPacket, TransferResult, UsbBus, UsbDevice, UsbSpeed};
pub use chipset::{
    LoadSegment, SerialCapture, UsbHost, UsbTestChipset, build_coreboot_machine,
    build_coreboot_table, test_cpu_model,
};
pub use ehci::{EHCI_MMIO_LEN, EhciConfig, EhciController, EhciViolation};
pub use ohci::{OHCI_MMIO_LEN, OhciController};
pub use uhci::{UHCI_IO_LEN, UhciController};
pub use xhci::{XHCI_MMIO_LEN, XhciConfig, XhciController, XhciPersonality, XhciViolation};
pub use fault::{FaultEvent, FaultScript};
pub use hid::{HidKeyboard, HidMouse, KeyboardProfile};
pub use hub::{Hub, HubKind};
pub use mass_storage::{MassStorage, StorageFaults};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn high_speed_hub_powers_resets_and_routes_low_speed_keyboard() {
        let mut bus = UsbBus::new(4, true);
        let mut hs_hub = Hub::new(HubKind::HighSpeedMultiTt, 4);
        hs_hub
            .port_mut(2)
            .unwrap()
            .attach(Box::new(HidKeyboard::new(KeyboardProfile::default())));
        bus.attach(&PortPath::root(1), Box::new(hs_hub)).unwrap();

        // Reset root port 1 so the hub enters Default state.
        bus.ports[0].start_reset(0, 10_000_000);
        bus.ports[0].finish_reset();

        // Assign address 2 to the hub and power/reset downstream port 2.
        let hub = bus.find_by_address_mut(0).expect("hub at addr 0");
        assert_eq!(hub.speed(), UsbSpeed::High);
        assert_eq!(
            hub.control(
                SetupPacket {
                    request_type: 0x00,
                    request: 0x05,
                    value: 2,
                    index: 0,
                    length: 0,
                },
                &[]
            ),
            TransferResult::Ack
        );
        // SET_FEATURE(PORT_POWER) on port 2
        assert_eq!(
            hub.control(
                SetupPacket {
                    request_type: 0x23,
                    request: 0x03,
                    value: 8,
                    index: 2,
                    length: 0,
                },
                &[]
            ),
            TransferResult::Ack
        );
        // SET_FEATURE(PORT_RESET) on port 2
        assert_eq!(
            hub.control(
                SetupPacket {
                    request_type: 0x23,
                    request: 0x03,
                    value: 4,
                    index: 2,
                    length: 0,
                },
                &[]
            ),
            TransferResult::Ack
        );
        let next = bus.next_event_ns().expect("reset timer scheduled");
        bus.tick(next);

        // Keyboard is now enabled at address 0 and reachable by both address and xHCI route.
        let kbd = bus.find_by_route_mut(1, 0x2).expect("keyboard at route 2");
        assert_eq!(kbd.speed(), UsbSpeed::Low);
        assert!(kbd.inject_key(0, 0x0b)); // 'h'
        assert_eq!(
            kbd.transfer_in(1, 8),
            TransferResult::Data(vec![0, 0, 0x0b, 0, 0, 0, 0, 0])
        );
        assert_eq!(kbd.transfer_in(1, 8), TransferResult::Data(vec![0; 8]));
        assert_eq!(kbd.transfer_in(1, 8), TransferResult::Nak);
    }

    #[test]
    fn mass_storage_bot_reads_sector_and_recovers_from_unit_attention() {
        let mut disk = vec![0u8; 1024];
        disk[512..516].copy_from_slice(b"CRAB");
        let mut msc = MassStorage::new(UsbSpeed::High, disk);
        msc.faults.unit_attention_count = 1;

        // First TEST UNIT READY fails with status=1 (UNIT ATTENTION).
        let mut cbw = [0u8; 31];
        cbw[0..4].copy_from_slice(&0x4342_5355u32.to_le_bytes());
        cbw[4..8].copy_from_slice(&1u32.to_le_bytes());
        cbw[14] = 6;
        assert_eq!(msc.transfer_out(2, &cbw), TransferResult::Ack);
        let TransferResult::Data(csw) = msc.transfer_in(1, 13) else {
            panic!("expected CSW");
        };
        assert_eq!(csw[12], 1);

        // Second TEST UNIT READY succeeds.
        assert_eq!(msc.transfer_out(2, &cbw), TransferResult::Ack);
        let TransferResult::Data(csw) = msc.transfer_in(1, 13) else {
            panic!("expected CSW");
        };
        assert_eq!(csw[12], 0);

        // READ(10) LBA 1, 1 block.
        cbw[4..8].copy_from_slice(&2u32.to_le_bytes());
        cbw[8..12].copy_from_slice(&512u32.to_le_bytes());
        cbw[12] = 0x80;
        cbw[14] = 10;
        cbw[15] = 0x28;
        cbw[17..21].copy_from_slice(&1u32.to_be_bytes());
        cbw[22..24].copy_from_slice(&1u16.to_be_bytes());
        assert_eq!(msc.transfer_out(2, &cbw), TransferResult::Ack);
        let TransferResult::Data(sector) = msc.transfer_in(1, 512) else {
            panic!("expected sector");
        };
        assert_eq!(&sector[0..4], b"CRAB");
        let TransferResult::Data(csw) = msc.transfer_in(1, 13) else {
            panic!("expected CSW");
        };
        assert_eq!(csw[12], 0);
    }
}
