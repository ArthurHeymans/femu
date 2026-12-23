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
}

/// Runs the transaction of a transfer descriptor for `len` bytes. `pid` is
/// `None` for a reserved token. `read` fills its argument from the buffer of
/// the descriptor and returns whether it could.
pub(crate) fn run(
    bus: &SharedBus,
    pipes: &mut BTreeMap<u8, ControlPipe>,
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
    } = target;
    if endpoint == 0 && pid == Some(Pid::Setup) {
        let mut raw = [0; 8];
        if !read(&mut raw) {
            return TransferResult::TransactionError;
        }
        let setup = SetupPacket::from_bytes(raw);
        return pipes.entry(address).or_default().on_setup(setup);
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
        (Some(Pid::In), 0) => pipes.entry(address).or_default().on_in(dev, len),
        (Some(Pid::In), _) => dev.transfer_in(endpoint, len),
        (Some(Pid::Out), 0) => pipes.entry(address).or_default().on_out(dev, &out),
        (Some(Pid::Out), _) => dev.transfer_out(endpoint, &out),
        (Some(Pid::Setup) | None, _) => TransferResult::TransactionError,
    }
}
