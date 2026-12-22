//! TCG storage security subsystem behind ATA TRUSTED SEND/RECEIVE, NVMe Security
//! Send/Receive and SCSI SECURITY PROTOCOL IN/OUT.
//!
//! The transports decode their own command layout and hand over the Security
//! Protocol, the SP Specific field and the payload. Only the parts of SIIS and
//! the Opal SSC that need no session are modelled: the protocol list, Level 0
//! Discovery, TPER_RESET and polling an idle session ComID.

use std::cell::RefCell;
use std::rc::Rc;

use zerocopy::big_endian::{U16, U32};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

use crate::response;

/// Security protocol information (SPC-4).
const PROTOCOL_INFORMATION: u8 = 0x00;
/// TCG protocol 1: ComPackets and Level 0 Discovery.
const PROTOCOL_TCG_1: u8 = 0x01;
/// TCG protocol 2: ComID management and TPER_RESET.
const PROTOCOL_TCG_2: u8 = 0x02;
/// ComID of Level 0 Discovery.
const COM_ID_DISCOVERY: u16 = 0x0001;
/// ComID of TPER_RESET.
const COM_ID_TPER_RESET: u16 = 0x0004;
/// The ComID for Opal sessions, as reported by Level 0 Discovery. Neither of its
/// bytes alone, nor both swapped, is a ComID this drive accepts.
pub const BASE_COM_ID: u16 = 0x1234;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// IF-SEND: host to drive.
    Send,
    /// IF-RECV: drive to host.
    Receive,
}

/// One security command as the drive decoded it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SecurityCommand {
    pub direction: Direction,
    pub protocol: u8,
    pub sp_specific: u16,
    /// Transfer length announced by the command, in bytes.
    pub length: usize,
    /// Payload of an IF-SEND.
    pub data: Vec<u8>,
    pub accepted: bool,
}

/// The drive does not support this protocol, ComID or transfer length.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rejected;

#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct ProtocolList {
    _reserved: [u8; 6],
    length: U16,
    protocols: [u8; 3],
}

#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Feature<T> {
    code: U16,
    version: u8,
    length: u8,
    data: T,
}

#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Flags {
    flags: u8,
    _reserved: [u8; 11],
}

#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct OpalV2 {
    base_com_id: U16,
    com_id_count: U16,
    _range_crossing: u8,
    locking_admins: U16,
    locking_users: U16,
    _pin_and_reserved: [u8; 7],
}

/// Level 0 Discovery response: header, then the TPer, Locking and Opal SSC V2
/// feature descriptors.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Discovery {
    /// Bytes that follow this field.
    length: U32,
    revision: U32,
    _reserved: [u8; 40],
    tper: Feature<Flags>,
    locking: Feature<Flags>,
    opal: Feature<OpalV2>,
}

/// ComPacket header (TCG Storage Core). Zero lengths mean no response is pending.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct ComPacket {
    _reserved: U32,
    com_id: U16,
    com_id_extension: U16,
    outstanding_data: U32,
    min_transfer: U32,
    length: U32,
}

/// An Opal V2 security subsystem in its factory state. Clones share one command log, so a test can
/// keep a handle to the subsystem it attached to a drive.
#[derive(Clone, Debug, Default)]
pub struct SecuritySubsystem {
    /// ProgrammaticResetEnable of the TPerInfo table, FALSE from the factory.
    tper_reset_enabled: bool,
    log: Rc<RefCell<Vec<SecurityCommand>>>,
}

impl SecuritySubsystem {
    /// A drive whose owner has enabled TPER_RESET.
    pub fn with_tper_reset() -> Self {
        Self {
            tper_reset_enabled: true,
            ..Self::default()
        }
    }

    /// Every command received so far, rejected ones included.
    pub fn commands(&self) -> Vec<SecurityCommand> {
        self.log.borrow().clone()
    }

    /// IF-RECV. The response is padded or cut to `length`.
    pub fn receive(
        &self,
        protocol: u8,
        sp_specific: u16,
        length: usize,
    ) -> Result<Vec<u8>, Rejected> {
        let reply = match (protocol, sp_specific) {
            _ if length == 0 => None,
            (PROTOCOL_INFORMATION, 0) => Some(protocol_list()),
            (PROTOCOL_TCG_1, COM_ID_DISCOVERY) => Some(discovery()),
            (PROTOCOL_TCG_1, BASE_COM_ID) => Some(response(|packet: &mut ComPacket| {
                packet.com_id.set(BASE_COM_ID);
            })),
            _ => None,
        };
        self.record(SecurityCommand {
            direction: Direction::Receive,
            protocol,
            sp_specific,
            length,
            data: Vec::new(),
            accepted: reply.is_some(),
        });
        let mut reply = reply.ok_or(Rejected)?;
        reply.resize(length, 0);
        Ok(reply)
    }

    /// IF-SEND.
    pub fn send(&self, protocol: u8, sp_specific: u16, data: &[u8]) -> Result<(), Rejected> {
        let accepted = !data.is_empty()
            && self.tper_reset_enabled
            && (protocol, sp_specific) == (PROTOCOL_TCG_2, COM_ID_TPER_RESET);
        self.record(SecurityCommand {
            direction: Direction::Send,
            protocol,
            sp_specific,
            length: data.len(),
            data: data.to_vec(),
            accepted,
        });
        accepted.then_some(()).ok_or(Rejected)
    }

    /// Log a command that the transport refuses by itself, for example because
    /// its length does not match the data or is zero.
    pub fn refuse(
        &self,
        direction: Direction,
        protocol: u8,
        sp_specific: u16,
        length: usize,
    ) -> Rejected {
        self.record(SecurityCommand {
            direction,
            protocol,
            sp_specific,
            length,
            data: Vec::new(),
            accepted: false,
        });
        Rejected
    }

    fn record(&self, command: SecurityCommand) {
        self.log.borrow_mut().push(command);
    }
}

fn protocol_list() -> Vec<u8> {
    response(|list: &mut ProtocolList| {
        list.protocols = [PROTOCOL_INFORMATION, PROTOCOL_TCG_1, PROTOCOL_TCG_2];
        list.length.set(list.protocols.len() as u16);
    })
}

fn discovery() -> Vec<u8> {
    fn header<T>(feature: &mut Feature<T>, code: u16) {
        feature.code.set(code);
        feature.version = 0x10;
        feature.length = size_of::<T>() as u8;
    }
    response(|reply: &mut Discovery| {
        reply
            .length
            .set((size_of::<Discovery>() - size_of::<U32>()) as u32);
        reply.revision.set(1);
        header(&mut reply.tper, 0x0001);
        reply.tper.data.flags = 0x11; // Sync and streaming supported
        header(&mut reply.locking, 0x0002);
        reply.locking.data.flags = 0x09; // Locking and media encryption supported
        header(&mut reply.opal, 0x0203);
        reply.opal.data.base_com_id.set(BASE_COM_ID);
        reply.opal.data.com_id_count.set(1);
        reply.opal.data.locking_admins.set(4);
        reply.opal.data.locking_users.set(8);
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_only_supported_protocols_and_com_ids() {
        let drive = SecuritySubsystem::with_tper_reset();
        let reply = drive.receive(1, 1, 512).unwrap();
        assert_eq!(reply.len(), 512);
        // The Opal V2 descriptor follows the header and two 16-byte descriptors.
        assert_eq!(reply[80..86], [0x02, 0x03, 0x10, 16, 0x12, 0x34]);
        assert_eq!(drive.receive(0, 0, 512).unwrap()[6..11], [0, 3, 0, 1, 2]);
        assert_eq!(drive.receive(1, 0x1234, 512).unwrap()[4..6], [0x12, 0x34]);
        // A byte-swapped ComID must not pass for the real one.
        assert_eq!(drive.receive(1, 0x0100, 512), Err(Rejected));
        assert_eq!(drive.send(2, 0x0400, &[0; 512]), Err(Rejected));
        assert_eq!(drive.send(2, 4, &[0; 512]), Ok(()));
        let accepted: Vec<_> = drive.commands().iter().map(|c| c.accepted).collect();
        assert_eq!(accepted, [true, true, true, false, false, true]);
        // TPER_RESET is disabled from the factory.
        let factory = SecuritySubsystem::default();
        assert_eq!(factory.send(2, 4, &[0; 512]), Err(Rejected));
    }
}
