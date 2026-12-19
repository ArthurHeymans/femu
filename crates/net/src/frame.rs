//! Shared Ethernet / IPv4 / UDP wire headers (via `zerocopy`) and checksum helpers.

use zerocopy::{
    FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned, byteorder::network_endian::U16,
};

pub const MIN_FRAME: usize = 60;

pub const ETH_TYPE_IPV4: u16 = 0x0800;
pub const ETH_TYPE_ARP: u16 = 0x0806;

pub const IP_PROTO_UDP: u8 = 17;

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ipv4_checksum_handles_odd_trailing_byte() {
        // 0x0800 + 0x0000 + 0x4a43 + 0x0007 + 0x0100 = 0x534a -> ~0x534a = 0xacb5
        assert_eq!(
            ipv4_checksum(&[0x08, 0x00, 0x00, 0x00, 0x4a, 0x43, 0x00, 0x07, 0x01]),
            0xacb5
        );
    }
}
