//! USB 2.0 chapter 9 and HID 1.11 descriptors.

use zerocopy::little_endian::U16;
use zerocopy::{Immutable, IntoBytes};

const DEVICE: u8 = 0x01;
const CONFIGURATION: u8 = 0x02;
const INTERFACE: u8 = 0x04;
const ENDPOINT: u8 = 0x05;
const HID: u8 = 0x21;
const HID_REPORT: u8 = 0x22;
const SUPERSPEED_COMPANION: u8 = 0x30;

const BULK: u8 = 2;
const INTERRUPT: u8 = 3;

/// What differs between the device descriptors of the virtual devices.
pub(crate) struct Device {
    pub usb: u16,
    /// Class, subclass and protocol.
    pub class: [u8; 3],
    pub ep0_mps: u8,
    pub vendor: u16,
    pub product: u16,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct DeviceDescriptor {
    length: u8,
    kind: u8,
    usb: U16,
    class: [u8; 3],
    ep0_mps: u8,
    vendor: U16,
    product: U16,
    release: U16,
    /// Manufacturer, product and serial number: none.
    strings: [u8; 3],
    configurations: u8,
}

impl Device {
    pub fn descriptor(&self) -> Vec<u8> {
        DeviceDescriptor {
            length: size_of::<DeviceDescriptor>() as u8,
            kind: DEVICE,
            usb: self.usb.into(),
            class: self.class,
            ep0_mps: self.ep0_mps,
            vendor: self.vendor.into(),
            product: self.product.into(),
            release: 0x0100.into(),
            strings: [0; 3],
            configurations: 1,
        }
        .as_bytes()
        .to_vec()
    }
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct ConfigurationDescriptor {
    length: u8,
    kind: u8,
    total_length: U16,
    interfaces: u8,
    value: u8,
    string: u8,
    attributes: u8,
    max_power: u8,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct InterfaceDescriptor {
    length: u8,
    kind: u8,
    number: u8,
    alternate: u8,
    endpoints: u8,
    class: [u8; 3],
    string: u8,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct EndpointDescriptor {
    length: u8,
    kind: u8,
    address: u8,
    attributes: u8,
    max_packet: U16,
    interval: u8,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct CompanionDescriptor {
    length: u8,
    kind: u8,
    max_burst: u8,
    attributes: u8,
    bytes_per_interval: U16,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct HidDescriptor {
    length: u8,
    kind: u8,
    hid: U16,
    country: u8,
    descriptors: u8,
    report_kind: u8,
    report_length: U16,
}

/// A configuration descriptor and everything it contains.
pub(crate) struct Configuration {
    attributes: u8,
    max_power: u8,
    interfaces: u8,
    body: Vec<u8>,
}

impl Configuration {
    pub fn new(attributes: u8, max_power: u8) -> Self {
        Self {
            attributes,
            max_power,
            interfaces: 0,
            body: Vec::new(),
        }
    }

    fn push(mut self, descriptor: &(impl IntoBytes + Immutable)) -> Self {
        self.body.extend_from_slice(descriptor.as_bytes());
        self
    }

    /// Starts the next interface. `class` is its class, subclass and protocol.
    pub fn interface(mut self, endpoints: u8, class: [u8; 3]) -> Self {
        self.interfaces += 1;
        self.setting(0, endpoints, class)
    }

    /// Adds an alternate setting to the current interface.
    pub fn setting(self, alternate: u8, endpoints: u8, class: [u8; 3]) -> Self {
        let number = self.interfaces - 1;
        self.push(&InterfaceDescriptor {
            length: size_of::<InterfaceDescriptor>() as u8,
            kind: INTERFACE,
            number,
            alternate,
            endpoints,
            class,
            string: 0,
        })
    }

    /// A vendor-specific interface that no driver binds to.
    pub fn vendor_interface(self) -> Self {
        self.interface(0, [0xff, 0, 0])
    }

    fn endpoint(self, address: u8, attributes: u8, max_packet: u16, interval: u8) -> Self {
        self.push(&EndpointDescriptor {
            length: size_of::<EndpointDescriptor>() as u8,
            kind: ENDPOINT,
            address,
            attributes,
            max_packet: max_packet.into(),
            interval,
        })
    }

    pub fn bulk(self, address: u8, max_packet: u16) -> Self {
        self.endpoint(address, BULK, max_packet, 0)
    }

    pub fn interrupt(self, address: u8, max_packet: u16, interval: u8) -> Self {
        self.endpoint(address, INTERRUPT, max_packet, interval)
    }

    /// Follows every endpoint of a SuperSpeed device.
    pub fn companion(self, bytes_per_interval: u16) -> Self {
        self.push(&CompanionDescriptor {
            length: size_of::<CompanionDescriptor>() as u8,
            kind: SUPERSPEED_COMPANION,
            max_burst: 0,
            attributes: 0,
            bytes_per_interval: bytes_per_interval.into(),
        })
    }

    /// Follows the interface descriptor of a HID interface.
    pub fn hid(self, report_descriptor: &[u8]) -> Self {
        self.push(&HidDescriptor {
            length: size_of::<HidDescriptor>() as u8,
            kind: HID,
            hid: 0x0111.into(),
            country: 0,
            descriptors: 1,
            report_kind: HID_REPORT,
            report_length: (report_descriptor.len() as u16).into(),
        })
    }

    pub fn descriptor(self) -> Vec<u8> {
        let length = size_of::<ConfigurationDescriptor>();
        let header = ConfigurationDescriptor {
            length: length as u8,
            kind: CONFIGURATION,
            total_length: ((length + self.body.len()) as u16).into(),
            interfaces: self.interfaces,
            value: 1,
            string: 0,
            attributes: self.attributes,
            max_power: self.max_power,
        };
        [header.as_bytes(), &self.body].concat()
    }
}
