//! What the UHCI, OHCI and EHCI controllers do with a transfer descriptor
//! once they have decoded it.

use std::collections::BTreeMap;

use crate::bus::{ControlPipe, PortOwner, SetupPacket, SharedBus, TransferResult};
use crate::violation::Violation;

/// The token of a transaction. Every controller encodes it differently.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Pid {
    Setup,
    In,
    Out,
}

/// Where a transfer descriptor sends its data.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Target {
    pub owner: PortOwner,
    pub address: u8,
    pub endpoint: u8,
    pub max_packet: usize,
    /// Data toggle of the first packet.
    pub toggle: bool,
}

/// The endpoints of the devices behind a controller.
#[derive(Default)]
pub(crate) struct Endpoints {
    control: BTreeMap<u8, ControlPipe>,
    /// The next data toggle of each device, by address and endpoint address.
    /// An endpoint without an entry is at DATA0.
    toggles: BTreeMap<(u8, u8), bool>,
}

const IN: u8 = 0x80;

/// What a transaction on endpoint 0 is for.
enum ControlStage {
    Setup,
    Data,
    /// With the request that the device carries out in this stage, if it does.
    Status(Option<SetupPacket>),
}

impl Endpoints {
    pub(crate) fn clear(&mut self) {
        self.control.clear();
        self.toggles.clear();
    }

    fn control_stage(&self, address: u8, pid: Pid, len: usize) -> ControlStage {
        match (pid, self.control.get(&address)) {
            (Pid::Setup, _) => ControlStage::Setup,
            (Pid::In, Some(ControlPipe::StatusIn { setup, .. })) => {
                ControlStage::Status(Some(*setup))
            }
            // The host ends the data stage early.
            (Pid::In, Some(ControlPipe::DataOut { setup, .. })) if len == 0 => {
                ControlStage::Status(Some(*setup))
            }
            (Pid::Out, Some(ControlPipe::DataOut { .. })) => ControlStage::Data,
            (Pid::Out, _) => ControlStage::Status(None),
            (Pid::In, _) => ControlStage::Data,
        }
    }

    /// Compare the toggle of a control transaction that went through, and
    /// return the next one. SETUP is DATA0, the first data packet and the
    /// status are DATA1 (USB 2.0, 8.5.3).
    fn control_toggle(
        &mut self,
        violations: &mut Vec<Violation>,
        target: Target,
        stage: &ControlStage,
        packets: usize,
    ) -> bool {
        let data = self.toggles.entry((target.address, 0)).or_default();
        let expected = match stage {
            ControlStage::Setup => false,
            ControlStage::Data => *data,
            ControlStage::Status(_) => true,
        };
        check(violations, target, 0, expected);
        // A SETUP is always one packet.
        let next = expected ^ (matches!(stage, ControlStage::Setup) || packets % 2 == 1);
        *data = next;
        next
    }

    /// Put endpoints back to DATA0 after a request that does so (USB 2.0,
    /// 9.1.1.5 and 9.4.5).
    fn request_done(&mut self, address: u8, setup: SetupPacket) {
        match (setup.request_type, setup.request) {
            // SET_ADDRESS: a device that was just reset.
            (0x00, 0x05) => {
                let new = (setup.value & 0x7f) as u8;
                self.toggles.retain(|key, _| key.0 != new);
            }
            // SET_CONFIGURATION, and SET_INTERFACE. Only the hub accepts the
            // latter, and it has one interface.
            (0x00, 0x09) | (0x01, 0x0b) => self.toggles.retain(|key, _| key.0 != address),
            // CLEAR_FEATURE(ENDPOINT_HALT).
            (0x02, 0x01) if setup.value == 0 => {
                self.toggles.remove(&(address, setup.index as u8));
            }
            _ => {}
        }
    }
}

fn check(violations: &mut Vec<Violation>, target: Target, direction: u8, expected: bool) {
    if expected != target.toggle {
        violations.push(Violation::DataToggleMismatch {
            address: target.address,
            endpoint: target.endpoint | direction,
            expected,
        });
    }
}

/// Packets the device and the host exchanged for `len` of `requested` bytes.
/// A short transfer ends with a packet below the maximum, empty if need be.
fn packets(len: usize, requested: usize, max_packet: usize) -> usize {
    let max_packet = max_packet.max(1);
    if len < requested || requested == 0 {
        len / max_packet + 1
    } else {
        len.div_ceil(max_packet)
    }
}

/// Runs the transaction of a transfer descriptor for `len` bytes. `pid` is
/// `None` for a reserved token. `read` fills its argument from the buffer of
/// the descriptor and returns whether it could. Returns the result and the
/// data toggle of the next packet.
pub(crate) fn run(
    bus: &SharedBus,
    endpoints: &mut Endpoints,
    violations: &mut Vec<Violation>,
    target: Target,
    pid: Option<Pid>,
    len: usize,
    read: impl FnOnce(&mut [u8]) -> bool,
) -> (TransferResult, bool) {
    let stage = pid
        .filter(|_| target.endpoint == 0)
        .map(|pid| endpoints.control_stage(target.address, pid, len));
    let result = transfer(bus, endpoints, violations, target, pid, len, read);
    let (TransferResult::Done(data), Some(pid)) = (&result, pid) else {
        return (result, target.toggle);
    };
    let (done, direction) = match pid {
        Pid::In => (data.len(), IN),
        Pid::Out | Pid::Setup => (len, 0),
    };
    let packets = packets(done, len, target.max_packet);
    let next = if let Some(stage) = stage {
        let next = endpoints.control_toggle(violations, target, &stage, packets);
        if let ControlStage::Status(Some(setup)) = stage {
            endpoints.request_done(target.address, setup);
        }
        next
    } else {
        let toggle = endpoints
            .toggles
            .entry((target.address, target.endpoint | direction))
            .or_default();
        check(violations, target, direction, *toggle);
        *toggle ^= packets % 2 == 1;
        *toggle
    };
    (result, next)
}

fn transfer(
    bus: &SharedBus,
    endpoints: &mut Endpoints,
    violations: &mut Vec<Violation>,
    target: Target,
    pid: Option<Pid>,
    len: usize,
    read: impl FnOnce(&mut [u8]) -> bool,
) -> TransferResult {
    let Target {
        owner,
        address,
        endpoint,
        ..
    } = target;
    if endpoint == 0 && pid == Some(Pid::Setup) {
        let mut raw = [0; 8];
        if !read(&mut raw) {
            return TransferResult::TransactionError;
        }
        let setup = SetupPacket::from_bytes(raw);
        return endpoints
            .control
            .entry(address)
            .or_default()
            .on_setup(setup);
    }
    let mut out = Vec::new();
    if pid == Some(Pid::Out) && len > 0 {
        out.resize(len, 0);
        if !read(&mut out) {
            return TransferResult::TransactionError;
        }
    }

    let mut bus = bus.borrow_mut();
    let dev = match bus.find_by_address_for_owner_mut(owner, address) {
        Ok(Some(dev)) => dev,
        Ok(None) => return TransferResult::TransactionError,
        Err(violation) => {
            violations.push(violation);
            return TransferResult::TransactionError;
        }
    };
    match (pid, endpoint) {
        (Some(Pid::In), 0) => endpoints
            .control
            .entry(address)
            .or_default()
            .on_in(dev, len),
        (Some(Pid::In), _) => dev.transfer_in(endpoint, len),
        (Some(Pid::Out), 0) => endpoints
            .control
            .entry(address)
            .or_default()
            .on_out(dev, &out),
        (Some(Pid::Out), _) => dev.transfer_out(endpoint, &out),
        (Some(Pid::Setup) | None, _) => TransferResult::TransactionError,
    }
}

#[cfg(test)]
mod tests {
    use super::packets;

    #[test]
    fn a_short_transfer_ends_with_one_more_packet() {
        assert_eq!(packets(1024, 1024, 512), 2);
        assert_eq!(packets(1000, 1024, 512), 2);
        assert_eq!(packets(512, 1024, 512), 2);
        assert_eq!(packets(0, 1024, 512), 1);
        assert_eq!(packets(0, 0, 512), 1);
    }
}
