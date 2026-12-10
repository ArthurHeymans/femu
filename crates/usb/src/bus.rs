//! Shared physical USB port topology, `Link` typestate, `PortOwner`, and `ControlPipe`.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

use crate::fault::{FaultEvent, FaultScript};
use crate::hub::Hub;
use crate::violation::Violation;

/// USB bus signaling speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbSpeed {
    Low,
    Full,
    High,
    Super,
}

impl UsbSpeed {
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

/// Which host controller currently owns a physical root port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PortOwner {
    Xhci,
    Ehci,
    Companion(usize),
}

/// Typestate of one physical USB port (replaces five booleans and shadow flags).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    Unpowered,
    Disconnected,
    Disabled,
    Resetting { done_ns: Option<u64> },
    Enabled,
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

/// Outcome of one USB transfer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TransferResult {
    /// Transfer completed (empty vec for OUT/status ACK, payload bytes for IN).
    Done(Vec<u8>),
    /// Endpoint has no data ready (e.g. idle interrupt IN).
    Nak,
    /// Endpoint returned STALL.
    Stall,
    /// Device returned more bytes than the host expected.
    Babble,
    /// Transport/CRC/timeout error.
    TransactionError,
}

impl TransferResult {
    pub fn ack() -> Self {
        Self::Done(Vec::new())
    }
}

/// Shared USB control-transfer state machine used by EHCI, OHCI, UHCI, and xHCI.
///
/// Buffers IN responses across multi-descriptor data stages and retains OUT data
/// until the Status IN stage so control-OUT with data (such as HID SET_REPORT)
/// succeeds cleanly.
#[derive(Debug, Default)]
pub enum ControlPipe {
    #[default]
    Idle,
    DataIn {
        setup: SetupPacket,
        buf: Option<Vec<u8>>,
        offset: usize,
        need_zlp: bool,
    },
    DataOut {
        setup: SetupPacket,
        buf: Vec<u8>,
        expected: usize,
    },
    StatusIn {
        setup: SetupPacket,
        out_data: Vec<u8>,
    },
    StatusOut,
}

impl ControlPipe {
    pub fn on_setup(&mut self, setup: SetupPacket) -> TransferResult {
        if setup.length == 0 {
            *self = Self::StatusIn {
                setup,
                out_data: Vec::new(),
            };
        } else if setup.is_in() {
            *self = Self::DataIn {
                setup,
                buf: None,
                offset: 0,
                need_zlp: false,
            };
        } else {
            *self = Self::DataOut {
                setup,
                buf: Vec::with_capacity(usize::from(setup.length)),
                expected: usize::from(setup.length),
            };
        }
        TransferResult::ack()
    }

    pub fn on_in(&mut self, dev: &mut dyn UsbDevice, max_len: usize) -> TransferResult {
        match std::mem::take(self) {
            Self::DataIn {
                setup,
                mut buf,
                offset,
                need_zlp,
            } => {
                if need_zlp {
                    *self = Self::StatusOut;
                    return TransferResult::Done(Vec::new());
                }
                if buf.is_none() {
                    match dev.control(setup, &[]) {
                        TransferResult::Done(data) => buf = Some(data),
                        TransferResult::Nak => {
                            *self = Self::DataIn {
                                setup,
                                buf: None,
                                offset,
                                need_zlp: false,
                            };
                            return TransferResult::Nak;
                        }
                        other => return other,
                    }
                }
                let data = buf.as_ref().unwrap();
                let avail = data.len().saturating_sub(offset);
                let take = avail.min(max_len);
                let chunk = data[offset..offset + take].to_vec();
                let next_offset = offset + take;
                if next_offset >= data.len() {
                    if take == max_len && max_len > 0 && next_offset < usize::from(setup.length) {
                        *self = Self::DataIn {
                            setup,
                            buf,
                            offset: next_offset,
                            need_zlp: true,
                        };
                    } else {
                        *self = Self::StatusOut;
                    }
                } else {
                    *self = Self::DataIn {
                        setup,
                        buf,
                        offset: next_offset,
                        need_zlp: false,
                    };
                }
                TransferResult::Done(chunk)
            }
            Self::StatusIn { setup, out_data } => match dev.control(setup, &out_data) {
                TransferResult::Done(_) => TransferResult::ack(),
                TransferResult::Nak => {
                    *self = Self::StatusIn { setup, out_data };
                    TransferResult::Nak
                }
                other => other,
            },
            Self::DataOut {
                setup,
                buf,
                expected,
            } if max_len == 0 => match dev.control(setup, &buf) {
                TransferResult::Done(_) => TransferResult::ack(),
                TransferResult::Nak => {
                    *self = Self::DataOut {
                        setup,
                        buf,
                        expected,
                    };
                    TransferResult::Nak
                }
                other => other,
            },
            _ => TransferResult::TransactionError,
        }
    }

    pub fn on_out(&mut self, dev: &mut dyn UsbDevice, data: &[u8]) -> TransferResult {
        match std::mem::take(self) {
            Self::StatusOut => TransferResult::ack(),
            Self::DataIn { .. } if data.is_empty() => TransferResult::ack(),
            Self::DataOut {
                setup,
                mut buf,
                expected,
            } => {
                buf.extend_from_slice(data);
                if buf.len() >= expected {
                    *self = Self::StatusIn {
                        setup,
                        out_data: buf,
                    };
                } else {
                    *self = Self::DataOut {
                        setup,
                        buf,
                        expected,
                    };
                }
                let _ = dev;
                TransferResult::ack()
            }
            _ => TransferResult::TransactionError,
        }
    }
}

/// Trait implemented by every virtual USB device (Hub, HID, Mass Storage).
pub trait UsbDevice {
    fn speed(&self) -> UsbSpeed;
    fn address(&self) -> u8;
    fn set_address(&mut self, addr: u8);
    fn reset(&mut self);
    fn control(&mut self, setup: SetupPacket, out_data: &[u8]) -> TransferResult;

    fn transfer_in(&mut self, endpoint: u8, max_len: usize) -> TransferResult {
        let _ = (endpoint, max_len);
        TransferResult::Stall
    }

    fn transfer_out(&mut self, endpoint: u8, data: &[u8]) -> TransferResult {
        let _ = (endpoint, data);
        TransferResult::Stall
    }

    fn as_hub(&self) -> Option<&Hub> {
        None
    }

    fn as_hub_mut(&mut self) -> Option<&mut Hub> {
        None
    }

    fn inject_key(&mut self, _modifiers: u8, _usage: u8) -> bool {
        false
    }

    fn tick(&mut self, _now_ns: u64) {}

    fn next_event_ns(&self) -> Option<u64> {
        None
    }
}

/// 1-based port path from root (`[1]` for root port 1, `[1, 2]` for hub on port 1, child port 2).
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
    pub link: Link,
    pub owner: PortOwner,
    pub connect_change: bool,
    pub enable_change: bool,
    pub reset_change: bool,
}

impl PortState {
    pub fn new(powered: bool, owner: PortOwner) -> Self {
        Self {
            device: None,
            link: if powered {
                Link::Disconnected
            } else {
                Link::Unpowered
            },
            owner,
            connect_change: false,
            enable_change: false,
            reset_change: false,
        }
    }

    pub fn is_powered(&self) -> bool {
        self.link != Link::Unpowered
    }

    pub fn is_connected(&self) -> bool {
        self.is_powered() && self.device.is_some()
    }

    pub fn is_enabled(&self) -> bool {
        self.link == Link::Enabled
    }

    pub fn is_resetting(&self) -> bool {
        matches!(self.link, Link::Resetting { .. })
    }

    pub fn attach(&mut self, dev: Box<dyn UsbDevice>) {
        let auto_enable = dev.speed() == UsbSpeed::Super;
        self.device = Some(dev);
        if self.is_powered() {
            self.link = if auto_enable {
                Link::Enabled
            } else {
                Link::Disabled
            };
            self.connect_change = true;
        }
    }

    pub fn detach(&mut self) -> Option<Box<dyn UsbDevice>> {
        let prev = self.device.take();
        if prev.is_some() {
            if self.is_enabled() {
                self.enable_change = true;
            }
            if self.is_powered() {
                self.link = Link::Disconnected;
                self.connect_change = true;
            }
        }
        prev
    }

    pub fn set_power(&mut self, on: bool) {
        match (self.is_powered(), on) {
            (false, true) => {
                if let Some(dev) = self.device.as_ref() {
                    self.link = if dev.speed() == UsbSpeed::Super {
                        Link::Enabled
                    } else {
                        Link::Disabled
                    };
                    self.connect_change = true;
                } else {
                    self.link = Link::Disconnected;
                }
            }
            (true, false) => {
                self.link = Link::Unpowered;
                self.connect_change = false;
                self.enable_change = false;
                self.reset_change = false;
            }
            _ => {}
        }
    }

    pub fn start_reset(&mut self, done_ns: Option<u64>) {
        if self.is_powered() {
            self.link = Link::Resetting { done_ns };
        }
    }

    pub fn finish_reset(&mut self, enable_if_present: bool) {
        if !self.is_powered() {
            return;
        }
        self.reset_change = true;
        if let Some(dev) = self.device.as_mut() {
            dev.reset();
            self.link = if enable_if_present {
                Link::Enabled
            } else {
                Link::Disabled
            };
        } else {
            self.link = Link::Disconnected;
        }
    }

    pub fn disable(&mut self) {
        if self.is_enabled() {
            self.link = if self.device.is_some() {
                Link::Disabled
            } else {
                Link::Disconnected
            };
        }
    }
}

/// Shared physical USB root port bank, potentially shared across xHCI, EHCI, and companions.
pub type SharedBus = Rc<RefCell<UsbBus>>;

/// Physical USB root port bank plus scripted hotplug/fault timeline.
pub struct UsbBus {
    pub ports: Vec<PortState>,
    script: FaultScript,
    in_transit: VecDeque<(u64, PortPath, Box<dyn UsbDevice>)>,
    last_tick_ns: u64,
}

impl UsbBus {
    pub fn new(num_ports: usize, initially_powered: bool, initial_owner: PortOwner) -> Self {
        let ports = (0..num_ports)
            .map(|_| PortState::new(initially_powered, initial_owner))
            .collect();
        Self {
            ports,
            script: FaultScript::default(),
            in_transit: VecDeque::new(),
            last_tick_ns: 0,
        }
    }

    pub fn new_shared(
        num_ports: usize,
        initially_powered: bool,
        initial_owner: PortOwner,
    ) -> SharedBus {
        Rc::new(RefCell::new(Self::new(
            num_ports,
            initially_powered,
            initial_owner,
        )))
    }

    pub fn script_mut(&mut self) -> &mut FaultScript {
        &mut self.script
    }

    pub fn attach(&mut self, path: &PortPath, dev: Box<dyn UsbDevice>) -> Result<(), &'static str> {
        let port = self.port_mut(path).ok_or("invalid USB port path")?;
        port.attach(dev);
        Ok(())
    }

    /// Injects a HID key press/release into the device at `path`.
    pub fn inject_key(&mut self, path: &PortPath, modifiers: u8, usage: u8) -> bool {
        self.port_mut(path)
            .and_then(|port| port.device.as_mut())
            .is_some_and(|dev| dev.inject_key(modifiers, usage))
    }

    pub fn detach(&mut self, path: &PortPath) -> Option<Box<dyn UsbDevice>> {
        self.port_mut(path)?.detach()
    }

    /// Transfers ownership of root port `port_idx` (0-based) to `new_owner`.
    pub fn set_owner(&mut self, port_idx: usize, new_owner: PortOwner) {
        let Some(port) = self.ports.get_mut(port_idx) else {
            return;
        };
        if port.owner == new_owner {
            return;
        }
        port.owner = new_owner;
        if port.device.is_some() {
            if port.is_powered() {
                let auto_enable = new_owner == PortOwner::Xhci
                    && port
                        .device
                        .as_ref()
                        .is_some_and(|d| d.speed() == UsbSpeed::Super);
                port.link = if auto_enable {
                    Link::Enabled
                } else {
                    Link::Disabled
                };
                port.connect_change = true;
            }
        } else if port.is_powered() {
            port.link = Link::Disconnected;
        }
    }

    pub fn port_mut(&mut self, path: &PortPath) -> Option<&mut PortState> {
        let (&first, rest) = path.0.split_first()?;
        let mut current = self.ports.get_mut(usize::from(first.checked_sub(1)?))?;
        for &child_port in rest {
            let hub = current.device.as_mut()?.as_hub_mut()?;
            current = hub.port_mut(child_port)?;
        }
        Some(current)
    }

    /// Finds an enabled device on ports owned by `owner` by USB device address.
    ///
    /// When `addr == 0`, returns `Err(Violation::AddressZeroCollision)` if more than
    /// one enabled device owned by `owner` is at address 0 simultaneously.
    pub fn find_by_address_for_owner_mut(
        &mut self,
        owner: PortOwner,
        addr: u8,
    ) -> Result<Option<&mut dyn UsbDevice>, Violation> {
        if addr == 0 {
            let count: usize = self
                .ports
                .iter()
                .filter(|p| p.owner == owner && p.is_enabled())
                .filter_map(|p| p.device.as_deref())
                .map(count_addr_zero)
                .sum();
            if count > 1 {
                return Err(Violation::AddressZeroCollision { count });
            }
        }
        for port in &mut self.ports {
            if port.owner != owner || !port.is_enabled() {
                continue;
            }
            if let Some(dev) = port.device.as_deref_mut()
                && let Some(found) = find_in_subtree_mut(dev, addr)
            {
                return Ok(Some(found));
            }
        }
        Ok(None)
    }

    /// Finds an enabled device by 1-based root port and xHCI 20-bit route string,
    /// enforcing that `owner` currently owns `root_port`.
    pub fn find_by_route_for_owner_mut(
        &mut self,
        owner: PortOwner,
        root_port: u8,
        route: u32,
    ) -> Option<&mut dyn UsbDevice> {
        let port = self.ports.get_mut(usize::from(root_port.checked_sub(1)?))?;
        if port.owner != owner || !port.is_enabled() {
            return None;
        }
        let mut dev: &mut dyn UsbDevice = port.device.as_deref_mut()?;
        let mut remaining = route;
        while remaining != 0 {
            let tier_port = (remaining & 0x0f) as u8;
            remaining >>= 4;
            let hub = dev.as_hub_mut()?;
            let child_port = hub.port_mut(tier_port)?;
            if !child_port.is_enabled() {
                return None;
            }
            dev = child_port.device.as_deref_mut()?;
        }
        Some(dev)
    }

    /// Returns `(hs_hub_address, child_port_1based)` for a LS/FS device behind a HS hub.
    pub fn split_parent_for_owner(&self, owner: PortOwner, dev_addr: u8) -> Option<(u8, u8)> {
        for port in &self.ports {
            if port.owner != owner || !port.is_enabled() {
                continue;
            }
            if let Some(dev) = port.device.as_deref()
                && let Some(found) = find_split_parent(dev, dev_addr, None)
            {
                return Some(found);
            }
        }
        None
    }

    pub fn tick(&mut self, now_ns: u64) {
        if now_ns < self.last_tick_ns {
            return;
        }
        self.last_tick_ns = now_ns;

        let mut remaining = VecDeque::new();
        while let Some((at_ns, path, dev)) = self.in_transit.pop_front() {
            if at_ns <= now_ns {
                let _ = self.attach(&path, dev);
            } else {
                remaining.push_back((at_ns, path, dev));
            }
        }
        self.in_transit = remaining;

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
                        self.in_transit.push_back((
                            now_ns.saturating_add(reattach_delay_ns),
                            to,
                            dev,
                        ));
                    }
                }
                FaultEvent::KeyPress {
                    path,
                    modifiers,
                    usage,
                } => {
                    self.inject_key(&path, modifiers, usage);
                }
            }
        }

        for port in &mut self.ports {
            if let Link::Resetting {
                done_ns: Some(done),
            } = port.link
                && now_ns >= done
            {
                port.finish_reset(true);
            }
            if let Some(dev) = port.device.as_mut() {
                dev.tick(now_ns);
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let mut earliest = self.script.next_event_ns();
        for (at_ns, _, _) in &self.in_transit {
            earliest = Some(earliest.map_or(*at_ns, |cur| cur.min(*at_ns)));
        }
        for port in &self.ports {
            if let Link::Resetting { done_ns: Some(t) } = port.link {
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

fn count_addr_zero(dev: &dyn UsbDevice) -> usize {
    let mut n = usize::from(dev.address() == 0);
    if let Some(hub) = dev.as_hub() {
        for child in hub.ports() {
            if child.is_enabled()
                && let Some(c) = child.device.as_deref()
            {
                n += count_addr_zero(c);
            }
        }
    }
    n
}

fn find_split_parent(
    dev: &dyn UsbDevice,
    target_addr: u8,
    hs_parent: Option<(u8, u8)>,
) -> Option<(u8, u8)> {
    if dev.address() == target_addr {
        return hs_parent;
    }
    if let Some(hub) = dev.as_hub() {
        for (idx, child) in hub.ports().iter().enumerate() {
            if !child.is_enabled() {
                continue;
            }
            let next_parent = if dev.speed() == UsbSpeed::High {
                Some((dev.address(), idx as u8 + 1))
            } else {
                hs_parent
            };
            if let Some(child_dev) = child.device.as_deref()
                && let Some(found) = find_split_parent(child_dev, target_addr, next_parent)
            {
                return Some(found);
            }
        }
    }
    None
}

fn find_in_subtree_mut(dev: &mut dyn UsbDevice, addr: u8) -> Option<&mut dyn UsbDevice> {
    if dev.address() == addr {
        return Some(dev);
    }
    if let Some(hub) = dev.as_hub_mut() {
        for child in hub.ports_mut() {
            if !child.is_enabled() {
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
