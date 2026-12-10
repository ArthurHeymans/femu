//! HCD-agnostic USB wire types, port state, and device tree routing.

use std::collections::VecDeque;

use crate::fault::{FaultEvent, FaultScript};
use crate::hub::Hub;

/// USB bus signaling speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbSpeed {
    Low,
    Full,
    High,
    Super,
}

impl UsbSpeed {
    /// xHCI Port Speed ID (PSI) for standard speeds.
    pub const fn xhci_speed_id(self) -> u8 {
        match self {
            Self::Full => 1,
            Self::Low => 2,
            Self::High => 3,
            Self::Super => 4,
        }
    }

    pub const fn default_ep0_mps(self) -> u16 {
        match self {
            Self::Low => 8,
            Self::Full => 64,
            Self::High => 64,
            Self::Super => 512,
        }
    }
}

/// Standard 8-byte USB SETUP packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetupPacket {
    pub request_type: u8,
    pub request: u8,
    pub value: u16,
    pub index: u16,
    pub length: u16,
}

impl SetupPacket {
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < 8 {
            return None;
        }
        Some(Self {
            request_type: bytes[0],
            request: bytes[1],
            value: u16::from_le_bytes([bytes[2], bytes[3]]),
            index: u16::from_le_bytes([bytes[4], bytes[5]]),
            length: u16::from_le_bytes([bytes[6], bytes[7]]),
        })
    }

    pub fn is_in(self) -> bool {
        self.request_type & 0x80 != 0
    }
}

/// Outcome of one USB transfer (control, bulk, or interrupt).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TransferResult {
    /// IN transfer returned payload bytes (may be shorter than requested).
    Data(Vec<u8>),
    /// OUT transfer or zero-length status stage succeeded.
    Ack,
    /// Endpoint has no data ready (e.g., idle interrupt IN).
    Nak,
    /// Endpoint returned STALL.
    Stall,
    /// Device returned more bytes than the host expected.
    Babble,
    /// Transport/CRC/timeout error.
    TransactionError,
}

/// Trait implemented by every virtual USB device (HID, MSC, Hub, etc.).
pub trait UsbDevice {
    fn speed(&self) -> UsbSpeed;
    fn address(&self) -> u8;
    fn set_address(&mut self, addr: u8);

    /// Bus reset: returns device to Default state (address 0).
    fn reset(&mut self);

    /// Handles a control transfer (SETUP + optional OUT data -> IN data / Ack / Stall).
    fn control(&mut self, setup: SetupPacket, out_data: &[u8]) -> TransferResult;

    /// Handles a bulk or interrupt IN transfer on `endpoint` (1..=15).
    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        let _ = (endpoint, max_len);
        TransferResult::Stall
    }

    /// Handles a bulk or interrupt OUT transfer on `endpoint` (1..=15).
    fn transfer_out(&mut self, endpoint: u8, data: &[u8]) -> TransferResult {
        let _ = (endpoint, data);
        TransferResult::Stall
    }

    /// Downcast hook for hubs so the bus can traverse child ports.
    fn as_hub(&self) -> Option<&Hub> {
        None
    }

    /// Mutable downcast hook for hubs.
    fn as_hub_mut(&mut self) -> Option<&mut Hub> {
        None
    }

    /// Optional keyboard key injection hook (`usage` = HID usage code).
    fn inject_key(&mut self, _modifiers: u8, _usage: u8) -> bool {
        false
    }

    /// Advances device internal timers (e.g., hub port resets) to `now_ns`.
    fn tick(&mut self, _now_ns: u64) {}

    /// Earliest future timestamp at which this device has a pending timer.
    fn next_event_ns(&self) -> Option<u64> {
        None
    }
}

/// 1-based port path from root (e.g. `[1]` for root port 1, `[2, 1]` for hub on port 2, child port 1).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortPath(pub Vec<u8>);

impl PortPath {
    pub fn root(port: u8) -> Self {
        Self(vec![port])
    }

    pub fn from_slice(ports: &[u8]) -> Self {
        Self(ports.to_vec())
    }
}

/// State of a single physical USB port (root port or external hub port).
pub struct PortState {
    pub device: Option<Box<dyn UsbDevice>>,
    pub powered: bool,
    pub enabled: bool,
    pub resetting: bool,
    pub reset_done_ns: Option<u64>,
    pub connect_change: bool,
    pub enable_change: bool,
    pub reset_change: bool,
    /// EHCI companion ownership bit (true = owned by companion OHCI/UHCI).
    pub companion_owner: bool,
}

impl PortState {
    pub fn new(powered: bool) -> Self {
        Self {
            device: None,
            powered,
            enabled: false,
            resetting: false,
            reset_done_ns: None,
            connect_change: false,
            enable_change: false,
            reset_change: false,
            companion_owner: false,
        }
    }

    pub fn connected(&self) -> bool {
        self.powered && self.device.is_some()
    }

    pub fn attach(&mut self, dev: Box<dyn UsbDevice>) {
        self.device = Some(dev);
        self.enabled = false;
        self.resetting = false;
        self.reset_done_ns = None;
        if self.powered {
            self.connect_change = true;
        }
    }

    pub fn detach(&mut self) -> Option<Box<dyn UsbDevice>> {
        let prev = self.device.take();
        if prev.is_some() {
            if self.enabled {
                self.enable_change = true;
            }
            self.enabled = false;
            self.resetting = false;
            self.reset_done_ns = None;
            if self.powered {
                self.connect_change = true;
            }
        }
        prev
    }

    pub fn set_power(&mut self, on: bool) {
        if self.powered == on {
            return;
        }
        self.powered = on;
        if on {
            if self.device.is_some() {
                self.connect_change = true;
            }
        } else {
            self.enabled = false;
            self.resetting = false;
            self.reset_done_ns = None;
            self.connect_change = false;
            self.enable_change = false;
            self.reset_change = false;
        }
    }

    pub fn start_reset(&mut self, now_ns: u64, duration_ns: u64) {
        self.resetting = true;
        self.enabled = false;
        self.reset_done_ns = Some(now_ns.saturating_add(duration_ns));
    }

    pub fn finish_reset(&mut self) {
        self.resetting = false;
        self.reset_done_ns = None;
        self.reset_change = true;
        if let Some(dev) = self.device.as_mut() {
            dev.reset();
            self.enabled = true;
        } else {
            self.enabled = false;
        }
    }
}

/// A USB root bus holding root ports and a programmable fault/event timeline.
pub struct UsbBus {
    pub ports: Vec<PortState>,
    script: FaultScript,
    /// Stashed devices temporarily detached during `Bounce` or `PortMigrate`.
    in_transit: VecDeque<(u64, PortPath, Box<dyn UsbDevice>)>,
}

impl UsbBus {
    pub fn new(num_ports: usize, initially_powered: bool) -> Self {
        let ports = (0..num_ports)
            .map(|_| PortState::new(initially_powered))
            .collect();
        Self {
            ports,
            script: FaultScript::default(),
            in_transit: VecDeque::new(),
        }
    }

    pub fn script_mut(&mut self) -> &mut FaultScript {
        &mut self.script
    }

    /// Attaches a device at a 1-based port path (root port or behind hubs).
    pub fn attach(&mut self, path: &PortPath, dev: Box<dyn UsbDevice>) -> Result<(), &'static str> {
        let port = self.port_mut(path).ok_or("invalid USB port path")?;
        port.attach(dev);
        Ok(())
    }

    /// Detaches a device at a 1-based port path.
    pub fn detach(&mut self, path: &PortPath) -> Option<Box<dyn UsbDevice>> {
        self.port_mut(path)?.detach()
    }

    /// Looks up a port by 1-based path (`[root_port, hub_port, ...]`).
    pub fn port_mut(&mut self, path: &PortPath) -> Option<&mut PortState> {
        let (&first, rest) = path.0.split_first()?;
        let mut current = self.ports.get_mut(usize::from(first.checked_sub(1)?))?;
        for &child_port in rest {
            let hub = current.device.as_mut()?.as_hub_mut()?;
            current = hub.port_mut(child_port)?;
        }
        Some(current)
    }

    /// Finds an enabled device on this bus by its assigned USB device address.
    ///
    /// When `addr == 0`, returns the first enabled device still at address 0
    /// (Default state). Only traverses enabled ports.
    pub fn find_by_address_mut(&mut self, addr: u8) -> Option<&mut dyn UsbDevice> {
        for port in &mut self.ports {
            if !port.enabled || !port.powered {
                continue;
            }
            if let Some(dev) = port.device.as_deref_mut()
                && let Some(found) = find_in_subtree_mut(dev, addr)
            {
                return Some(found);
            }
        }
        None
    }

    /// Finds an enabled device by 1-based root port and xHCI 20-bit route string
    /// (4 bits per tier, LSB first, 0 terminates).
    pub fn find_by_route_mut(&mut self, root_port: u8, route: u32) -> Option<&mut dyn UsbDevice> {
        let port = self.ports.get_mut(usize::from(root_port.checked_sub(1)?))?;
        if !port.enabled || !port.powered {
            return None;
        }
        let mut dev: &mut dyn UsbDevice = port.device.as_deref_mut()?;
        let mut remaining = route;
        while remaining != 0 {
            let tier_port = (remaining & 0x0f) as u8;
            remaining >>= 4;
            let hub = dev.as_hub_mut()?;
            let child_port = hub.port_mut(tier_port)?;
            if !child_port.enabled || !child_port.powered {
                return None;
            }
            dev = child_port.device.as_deref_mut()?;
        }
        Some(dev)
    }

    /// Advances all port resets, hubs, and scheduled fault events to `now_ns`.
    pub fn tick(&mut self, now_ns: u64) {
        // Process due in-transit re-attachments (from bounce / migration).
        let mut remaining = VecDeque::new();
        while let Some((at_ns, path, dev)) = self.in_transit.pop_front() {
            if at_ns <= now_ns {
                let _ = self.attach(&path, dev);
            } else {
                remaining.push_back((at_ns, path, dev));
            }
        }
        self.in_transit = remaining;

        // Process due scripted events.
        while let Some(event) = self.script.pop_due(now_ns) {
            match event {
                FaultEvent::Attach { path, device } => {
                    let _ = self.attach(&path, device);
                }
                FaultEvent::Detach { path } => {
                    let _ = self.detach(&path);
                }
                FaultEvent::PortMigrate {
                    from,
                    to,
                    reattach_delay_ns,
                } => {
                    if let Some(dev) = self.detach(&from) {
                        self.in_transit
                            .push_back((now_ns.saturating_add(reattach_delay_ns), to, dev));
                    }
                }
                FaultEvent::KeyPress {
                    path,
                    modifiers,
                    usage,
                } => {
                    if let Some(port) = self.port_mut(&path)
                        && let Some(dev) = port.device.as_mut()
                    {
                        dev.inject_key(modifiers, usage);
                    }
                }
            }
        }

        // Advance hub timers.
        for port in &mut self.ports {
            if let Some(dev) = port.device.as_mut() {
                dev.tick(now_ns);
            }
        }
    }

    /// Earliest future timestamp at which the bus, a hub, or the fault script
    /// has a scheduled event.
    pub fn next_event_ns(&self) -> Option<u64> {
        let mut earliest = self.script.next_event_ns();
        for (at_ns, _, _) in &self.in_transit {
            earliest = Some(earliest.map_or(*at_ns, |cur| cur.min(*at_ns)));
        }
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

fn find_in_subtree_mut(dev: &mut dyn UsbDevice, addr: u8) -> Option<&mut dyn UsbDevice> {
    if dev.address() == addr {
        return Some(dev);
    }
    if let Some(hub) = dev.as_hub_mut() {
        for child in hub.ports_mut() {
            if !child.enabled || !child.powered {
                continue;
            }
            if let Some(child_dev) = child.device.as_deref_mut()
                && let Some(found) = find_in_subtree_mut(child_dev, addr)
            {
                return Some(found);
            }
        }
    }
    None
}
