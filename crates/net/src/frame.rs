//! Shared Ethernet / IPv4 / UDP wire headers (via `zerocopy`) and checksum helpers.

use zerocopy::{
    FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned,
    byteorder::network_endian::{U16, U32},
};

pub const MIN_FRAME: usize = 60;

pub const ETH_TYPE_IPV4: u16 = 0x0800;
pub const ETH_TYPE_ARP: u16 = 0x0806;
pub const ETH_TYPE_IPV6: u16 = 0x86dd;
pub const ETH_TYPE_VLAN: u16 = 0x8100;

pub const IP_PROTO_HOPOPTS: u8 = 0;
pub const IP_PROTO_UDP: u8 = 17;
pub const IP_PROTO_ICMPV6: u8 = 58;

/// IEEE 802.3 Ethernet header (without optional 802.1Q tag or FCS).
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned,
)]
#[repr(C)]
pub struct EthHdr {
    pub dst: [u8; 6],
    pub src: [u8; 6],
    pub ethertype: U16,
}

/// IEEE 802.1Q tag control information and the EtherType it covers, after an [`EthHdr`]
/// whose EtherType is [`ETH_TYPE_VLAN`].
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned,
)]
#[repr(C)]
pub struct VlanTag {
    pub tci: U16,
    pub ethertype: U16,
}

/// RFC 791 IPv4 header (fixed 20 bytes without options).
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned,
)]
#[repr(C)]
pub struct Ipv4Hdr {
    pub ver_ihl: u8,
    pub dscp_ecn: u8,
    pub total_len: U16,
    pub id: U16,
    pub flags_frag: U16,
    pub ttl: u8,
    pub proto: u8,
    pub checksum: U16,
    pub src: [u8; 4],
    pub dst: [u8; 4],
}

impl Ipv4Hdr {
    /// The header length in bytes, options included.
    pub fn header_len(&self) -> usize {
        usize::from(self.ver_ihl & 0x0f) * 4
    }
}

/// RFC 8200 IPv6 fixed header.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned,
)]
#[repr(C)]
pub struct Ipv6Hdr {
    pub ver_tc_flow: U32,
    pub payload_len: U16,
    pub next_header: u8,
    pub hop_limit: u8,
    pub src: [u8; 16],
    pub dst: [u8; 16],
}

/// RFC 768 UDP header.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned,
)]
#[repr(C)]
pub struct UdpHdr {
    pub src_port: U16,
    pub dst_port: U16,
    pub len: U16,
    pub checksum: U16,
}

/// The transport protocol and payload of an IPv4 or IPv6 packet, after the IPv4 options or the
/// IPv6 Hop-by-Hop Options header.
pub fn transport(ethertype: u16, packet: &[u8]) -> Option<(u8, &[u8])> {
    match ethertype {
        ETH_TYPE_IPV4 => {
            let (ip, _) = Ipv4Hdr::ref_from_prefix(packet).ok()?;
            Some((ip.proto, packet.get(ip.header_len()..)?))
        }
        ETH_TYPE_IPV6 => {
            let (ip, rest) = Ipv6Hdr::ref_from_prefix(packet).ok()?;
            if ip.next_header != IP_PROTO_HOPOPTS {
                return Some((ip.next_header, rest));
            }
            // RFC 8200 4.3: next header, then the length in 8-byte units after the first.
            let &[next, len, ..] = rest else {
                return None;
            };
            Some((next, rest.get((usize::from(len) + 1) * 8..)?))
        }
        _ => None,
    }
}

/// The UDP destination port of an IPv4 or IPv6 packet, if it is UDP.
pub fn udp_dst_port(ethertype: u16, packet: &[u8]) -> Option<u16> {
    let (proto, payload) = transport(ethertype, packet)?;
    if proto != IP_PROTO_UDP {
        return None;
    }
    let (udp, _) = UdpHdr::ref_from_prefix(payload).ok()?;
    Some(udp.dst_port.get())
}

/// Accumulates big-endian 16-bit words into a one's-complement sum, including
/// a trailing odd byte as the high byte of the final word (RFC 1071).
pub fn ones_sum(data: &[u8], sum: u32) -> u32 {
    let (pairs, rest) = data.as_chunks::<2>();
    let sum = pairs
        .iter()
        .fold(sum, |acc, c| acc + u32::from(u16::from_be_bytes(*c)));
    match rest {
        [last] => sum + (u32::from(*last) << 8),
        _ => sum,
    }
}

/// Folds carries of a one's-complement sum into 16 bits.
pub fn fold(mut sum: u32) -> u16 {
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    sum as u16
}

/// RFC 1071 one's-complement checksum (returns `0` when verifying a valid packet).
pub fn ipv4_checksum(data: &[u8]) -> u16 {
    !fold(ones_sum(data, 0))
}

/// Builds an Ethernet + IPv4 frame (padded to [`MIN_FRAME`]).
pub fn build_eth_ipv4(
    dst_mac: [u8; 6],
    src_mac: [u8; 6],
    src_ip: [u8; 4],
    dst_ip: [u8; 4],
    ip_id: u16,
    proto: u8,
    payload: &[u8],
) -> Vec<u8> {
    let eth = EthHdr {
        dst: dst_mac,
        src: src_mac,
        ethertype: U16::new(ETH_TYPE_IPV4),
    };
    let mut ip = Ipv4Hdr {
        ver_ihl: 0x45,
        dscp_ecn: 0,
        total_len: U16::new((size_of::<Ipv4Hdr>() + payload.len()) as u16),
        id: U16::new(ip_id),
        flags_frag: U16::new(0x4000), // DF
        ttl: 64,
        proto,
        checksum: U16::new(0),
        src: src_ip,
        dst: dst_ip,
    };
    ip.checksum = U16::new(ipv4_checksum(ip.as_bytes()));

    let len = (size_of::<EthHdr>() + size_of::<Ipv4Hdr>() + payload.len()).max(MIN_FRAME);
    let mut frame = Vec::with_capacity(len);
    frame.extend_from_slice(eth.as_bytes());
    frame.extend_from_slice(ip.as_bytes());
    frame.extend_from_slice(payload);
    frame.resize(len, 0);
    frame
}
