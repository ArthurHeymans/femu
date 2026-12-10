//! Virtual USB Hub (FS, HS Single-TT, HS Multi-TT, and SuperSpeed).

use crate::bus::{PortState, SetupPacket, TransferResult, UsbDevice, UsbSpeed};

const PORT_RESET_DURATION_NS: u64 = 10_000_000; // 10 ms

/// Hub speed and transaction translator topology.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HubKind {
    FullSpeed,
    HighSpeedSingleTt,
    HighSpeedMultiTt,
    SuperSpeed,
}

impl HubKind {
    pub const fn speed(self) -> UsbSpeed {
        match self {
            Self::FullSpeed => UsbSpeed::Full,
            Self::HighSpeedSingleTt | Self::HighSpeedMultiTt => UsbSpeed::High,
            Self::SuperSpeed => UsbSpeed::Super,
        }
    }

    pub const fn device_protocol(self) -> u8 {
        match self {
            Self::FullSpeed => 0,
            Self::HighSpeedSingleTt => 1,
            Self::HighSpeedMultiTt => 2,
            Self::SuperSpeed => 3,
        }
    }
}

/// Virtual USB hub supporting standard hub class requests and downstream ports.
pub struct Hub {
    kind: HubKind,
    address: u8,
    configured: bool,
    alt_setting: u8,
    pwr_on_2_pwr_good: u8,
    ports: Vec<PortState>,
    now_ns: u64,
    /// Optional fault counter: next N port-control requests fail with TransactionError.
    pub fail_port_control_count: u32,
}

impl Hub {
    pub fn new(kind: HubKind, num_ports: u8) -> Self {
        assert!((1..=15).contains(&num_ports), "hub port count must be 1..=15");
        let ports = (0..num_ports).map(|_| PortState::new(false)).collect();
        Self {
            kind,
            address: 0,
            configured: false,
            alt_setting: 0,
            pwr_on_2_pwr_good: 10, // 20 ms (units of 2 ms)
            ports,
            now_ns: 0,
            fail_port_control_count: 0,
        }
    }

    pub fn kind(&self) -> HubKind {
        self.kind
    }

    pub fn num_ports(&self) -> u8 {
        self.ports.len() as u8
    }

    pub fn port_mut(&mut self, port_1based: u8) -> Option<&mut PortState> {
        self.ports.get_mut(usize::from(port_1based.checked_sub(1)?))
    }

    pub fn ports(&self) -> &[PortState] {
        &self.ports
    }

    pub fn ports_mut(&mut self) -> &mut [PortState] {
        &mut self.ports
    }

    fn device_descriptor(&self) -> [u8; 18] {
        let (bcd_usb_lo, bcd_usb_hi, ep0_mps) = match self.kind {
            HubKind::FullSpeed => (0x10, 0x01, 64),
            HubKind::HighSpeedSingleTt | HubKind::HighSpeedMultiTt => (0x00, 0x02, 64),
            HubKind::SuperSpeed => (0x00, 0x03, 9), // USB 3.0 encodes 2^9 = 512
        };
        [
            18,                          // bLength
            0x01,                        // bDescriptorType = DEVICE
            bcd_usb_lo,                  // bcdUSB lo
            bcd_usb_hi,                  // bcdUSB hi
            0x09,                        // bDeviceClass = HUB
            0x00,                        // bDeviceSubClass
            self.kind.device_protocol(), // bDeviceProtocol
            ep0_mps,                     // bMaxPacketSize0
            0x09,
            0x04, // idVendor (0x0409)
            0x5a,
            0x00, // idProduct (0x005a)
            0x00,
            0x01, // bcdDevice
            0,    // iManufacturer
            0,    // iProduct
            0,    // iSerialNumber
            1,    // bNumConfigurations
        ]
    }

    fn config_descriptor(&self) -> Vec<u8> {
        // Configuration (9) + Interface (9) + Interrupt IN Endpoint (7) = 25 bytes
        // For Multi-TT HS hubs, also advertise alt setting 1 with bInterfaceProtocol=2.
        let mut out = Vec::new();
        let has_mtt = self.kind == HubKind::HighSpeedMultiTt;
        let total_len: u16 = if has_mtt { 9 + 9 + 7 + 9 + 7 } else { 9 + 9 + 7 };
        out.extend_from_slice(&[
            9,
            0x02, // CONFIGURATION
            (total_len & 0xff) as u8,
            (total_len >> 8) as u8,
            1,    // bNumInterfaces
            1,    // bConfigurationValue
            0,    // iConfiguration
            0xe0, // bmAttributes (self-powered, remote wakeup)
            0,    // bMaxPower
        ]);
        // Interface 0, Alt 0
        let if0_proto = if has_mtt { 1 } else { 0 };
        out.extend_from_slice(&[
            9, 0x04, 0, 0, 1, 0x09, 0x00, if0_proto, 0,
        ]);
        out.extend_from_slice(&[7, 0x05, 0x81, 0x03, 0x02, 0x00, 0x0c]);
        if has_mtt {
            // Interface 0, Alt 1 (Multi-TT)
            out.extend_from_slice(&[9, 0x04, 0, 1, 1, 0x09, 0x00, 2, 0]);
            out.extend_from_slice(&[7, 0x05, 0x81, 0x03, 0x02, 0x00, 0x0c]);
        }
        out
    }

    fn hub_descriptor(&self) -> Vec<u8> {
        if self.kind == HubKind::SuperSpeed {
            // USB 3.0 SuperSpeed Hub Descriptor (0x2A), 12 bytes.
            return vec![
                12,
                0x2a,
                self.num_ports(),
                0x00,
                0x00, // wHubCharacteristics
                self.pwr_on_2_pwr_good,
                0x00, // bHubContrCurrent
                0x00, // bHubHdrDecLat
                0x00,
                0x00, // wHubDelay
                0x00,
                0x00, // DeviceRemovable
            ];
        }
        // USB 2.0 Hub Descriptor (0x29): 7 + 2 * mask_bytes (1 byte for <=7 ports, 2 for 8..15).
        let mask_bytes = (self.ports.len() + 1).div_ceil(8);
        let len = (7 + 2 * mask_bytes) as u8;
        let mut out = vec![
            len,
            0x29,
            self.num_ports(),
            0x09, // wHubCharacteristics lo: individual port power + per-port OC
            0x00, // wHubCharacteristics hi
            self.pwr_on_2_pwr_good,
            100, // bHubContrCurrent
        ];
        out.resize(7 + mask_bytes, 0x00); // DeviceRemovable
        out.resize(7 + 2 * mask_bytes, 0xff); // PortPwrCtrlMask
        out
    }

    fn port_status_bytes(&self, port_idx: usize) -> [u8; 4] {
        let port = &self.ports[port_idx];
        let mut status: u16 = 0;
        if port.connected() {
            status |= 1 << 0; // PORT_CONNECTION
        }
        if port.enabled {
            status |= 1 << 1; // PORT_ENABLE
        }
        if port.resetting {
            status |= 1 << 4; // PORT_RESET
        }
        if port.powered {
            status |= 1 << 8; // PORT_POWER
        }
        if let Some(dev) = port.device.as_ref()
            && port.powered
        {
            match dev.speed() {
                UsbSpeed::Low => status |= 1 << 9,   // PORT_LOW_SPEED
                UsbSpeed::High => status |= 1 << 10, // PORT_HIGH_SPEED
                UsbSpeed::Full | UsbSpeed::Super => {}
            }
        }
        let mut change: u16 = 0;
        if port.connect_change {
            change |= 1 << 0; // C_PORT_CONNECTION
        }
        if port.enable_change {
            change |= 1 << 1; // C_PORT_ENABLE
        }
        if port.reset_change {
            change |= 1 << 4; // C_PORT_RESET
        }
        let mut out = [0u8; 4];
        out[0..2].copy_from_slice(&status.to_le_bytes());
        out[2..4].copy_from_slice(&change.to_le_bytes());
        out
    }
}

impl UsbDevice for Hub {
    fn speed(&self) -> UsbSpeed {
        self.kind.speed()
    }

    fn address(&self) -> u8 {
        self.address
    }

    fn set_address(&mut self, addr: u8) {
        self.address = addr;
    }

    fn reset(&mut self) {
        self.address = 0;
        self.configured = false;
        self.alt_setting = 0;
        for port in &mut self.ports {
            port.set_power(false);
        }
    }

    fn control(&mut self, setup: SetupPacket, _out_data: &[u8]) -> TransferResult {
        let req_len = usize::from(setup.length);
        match (setup.request_type, setup.request) {
            // Standard GET_DESCRIPTOR
            (0x80, 0x06) => {
                let desc_type = (setup.value >> 8) as u8;
                let data = match desc_type {
                    0x01 => self.device_descriptor().to_vec(),
                    0x02 => self.config_descriptor(),
                    _ => return TransferResult::Stall,
                };
                TransferResult::Data(data[..data.len().min(req_len)].to_vec())
            }
            // Standard SET_ADDRESS
            (0x00, 0x05) => {
                self.address = (setup.value & 0x7f) as u8;
                TransferResult::Ack
            }
            // Standard SET_CONFIGURATION
            (0x00, 0x09) => {
                self.configured = (setup.value & 0xff) != 0;
                TransferResult::Ack
            }
            // Standard SET_INTERFACE (used to enable Multi-TT alt setting 1)
            (0x01, 0x0b) => {
                self.alt_setting = (setup.value & 0xff) as u8;
                TransferResult::Ack
            }
            // Class GET_DESCRIPTOR (Hub descriptor 0x29 or SS Hub 0x2A)
            (0xa0, 0x06) => {
                let desc_type = (setup.value >> 8) as u8;
                let expected = if self.kind == HubKind::SuperSpeed {
                    0x2a
                } else {
                    0x29
                };
                if desc_type != expected && desc_type != 0 {
                    return TransferResult::Stall;
                }
                let data = self.hub_descriptor();
                TransferResult::Data(data[..data.len().min(req_len)].to_vec())
            }
            // Class GET_STATUS (Hub)
            (0xa0, 0x00) => TransferResult::Data(vec![0u8; req_len.min(4)]),
            // Class SET_HUB_DEPTH (USB 3.0)
            (0x20, 0x0c) => TransferResult::Ack,
            // Class GET_STATUS (Port)
            (0xa3, 0x00) => {
                if self.fail_port_control_count > 0 {
                    self.fail_port_control_count -= 1;
                    return TransferResult::TransactionError;
                }
                let Some(idx) = usize::from(setup.index).checked_sub(1) else {
                    return TransferResult::Stall;
                };
                if idx >= self.ports.len() {
                    return TransferResult::Stall;
                }
                let data = self.port_status_bytes(idx);
                TransferResult::Data(data[..data.len().min(req_len)].to_vec())
            }
            // Class SET_FEATURE (Port)
            (0x23, 0x03) => {
                if self.fail_port_control_count > 0 {
                    self.fail_port_control_count -= 1;
                    return TransferResult::TransactionError;
                }
                let Some(idx) = usize::from(setup.index).checked_sub(1) else {
                    return TransferResult::Stall;
                };
                let Some(port) = self.ports.get_mut(idx) else {
                    return TransferResult::Stall;
                };
                match setup.value {
                    8 => port.set_power(true), // PORT_POWER
                    4 | 28 => port.start_reset(self.now_ns, PORT_RESET_DURATION_NS), // PORT_RESET / BH_PORT_RESET
                    _ => {}
                }
                TransferResult::Ack
            }
            // Class CLEAR_FEATURE (Port)
            (0x23, 0x01) => {
                if self.fail_port_control_count > 0 {
                    self.fail_port_control_count -= 1;
                    return TransferResult::TransactionError;
                }
                let Some(idx) = usize::from(setup.index).checked_sub(1) else {
                    return TransferResult::Stall;
                };
                let Some(port) = self.ports.get_mut(idx) else {
                    return TransferResult::Stall;
                };
                match setup.value {
                    1 => port.enabled = false,        // PORT_ENABLE
                    8 => port.set_power(false),       // PORT_POWER
                    16 => port.connect_change = false, // C_PORT_CONNECTION
                    17 => port.enable_change = false,  // C_PORT_ENABLE
                    20 | 29 => port.reset_change = false, // C_PORT_RESET / C_BH_PORT_RESET
                    _ => {}
                }
                TransferResult::Ack
            }
            _ => TransferResult::Stall,
        }
    }

    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        if endpoint != 1 {
            return TransferResult::Stall;
        }
        let mut bitmap: u16 = 0;
        for (i, port) in self.ports.iter().enumerate() {
            if port.connect_change || port.enable_change || port.reset_change {
                bitmap |= 1 << (i + 1);
            }
        }
        if bitmap == 0 {
            return TransferResult::Nak;
        }
        let bytes = bitmap.to_le_bytes();
        let len = (self.ports.len() + 1).div_ceil(8).min(max_len);
        TransferResult::Data(bytes[..len].to_vec())
    }

    fn as_hub(&self) -> Option<&Hub> {
        Some(self)
    }

    fn as_hub_mut(&mut self) -> Option<&mut Hub> {
        Some(self)
    }

    fn tick(&mut self, now_ns: u64) {
        self.now_ns = now_ns;
        for port in &mut self.ports {
            if let Some(done) = port.reset_done_ns
                && now_ns >= done
            {
                port.finish_reset();
            }
            if let Some(dev) = port.device.as_mut() {
                dev.tick(now_ns);
            }
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        let mut earliest: Option<u64> = None;
        for port in &self.ports {
            if let Some(t) = port.reset_done_ns {
                earliest = Some(earliest.map_or(t, |cur| cur.min(t)));
            }
            if let Some(dev) = port.device.as_ref()
                && let Some(t) = dev.next_event_ns()
            {
                earliest = Some(earliest.map_or(t, |cur| cur.min(t)));
            }
        }
        earliest
    }
}
