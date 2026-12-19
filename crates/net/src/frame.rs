//! Shared Ethernet / IPv4 framing, checksum, and CRC-32 helpers.

pub const ETH_HEADER: usize = 14;
pub const MIN_FRAME: usize = 60;

pub const ETH_TYPE_IPV4: u16 = 0x0800;
pub const ETH_TYPE_ARP: u16 = 0x0806;
pub const ETH_TYPE_VLAN: u16 = 0x8100;
pub const ETH_TYPE_IPV6: u16 = 0x86dd;

pub const IP_PROTO_ICMP: u8 = 1;
pub const IP_PROTO_TCP: u8 = 6;
pub const IP_PROTO_UDP: u8 = 17;

pub fn be16(b: &[u8], off: usize) -> u16 {
    u16::from_be_bytes([b[off], b[off + 1]])
}

pub fn be32(b: &[u8], off: usize) -> u32 {
    u32::from_be_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

const fn make_crc_table() -> [u32; 256] {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                0xedb8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}

static CRC_TABLE: [u32; 256] = make_crc_table();

/// IEEE 802.3 CRC-32 (frame check sequence).
pub fn crc32(data: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in data {
        c = CRC_TABLE[((c ^ u32::from(b)) & 0xff) as usize] ^ (c >> 8);
    }
    !c
}

/// Accumulates big-endian 16-bit words into a one's-complement sum, including
/// a trailing odd byte as the high byte of the final word (RFC 1071).
pub fn ones_sum(data: &[u8], mut sum: u32) -> u32 {
    let (pairs, rest) = data.as_chunks::<2>();
    for c in pairs {
        sum += u32::from(u16::from_be_bytes(*c));
    }
    if let [last] = rest {
        sum += u32::from(*last) << 8;
    }
    sum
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

/// Parsed offsets of an IPv4 packet inside an Ethernet frame (with optional 802.1Q tag).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ipv4Layout {
    pub ip_start: usize,
    pub ihl: usize,
    pub end: usize,
    pub proto: u8,
    pub fragmented: bool,
}

pub fn ipv4_layout(frame: &[u8]) -> Option<Ipv4Layout> {
    let mut ip_start = ETH_HEADER;
    if frame.len() >= ETH_HEADER + 4 && be16(frame, 12) == ETH_TYPE_VLAN {
        ip_start = ETH_HEADER + 4;
    }
    if frame.len() < ip_start + 20 || be16(frame, ip_start - 2) != ETH_TYPE_IPV4 {
        return None;
    }
    let ihl = usize::from(frame[ip_start] & 0x0f) * 4;
    if frame[ip_start] >> 4 != 4 || ihl < 20 || frame.len() < ip_start + ihl {
        return None;
    }
    let total = usize::from(be16(frame, ip_start + 2));
    let end = (ip_start + total).min(frame.len());
    if end < ip_start + ihl {
        return None;
    }
    let fragmented = be16(frame, ip_start + 6) & 0x3fff != 0;
    Some(Ipv4Layout {
        ip_start,
        ihl,
        end,
        proto: frame[ip_start + 9],
        fragmented,
    })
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
    let ip_len = (20 + payload.len()) as u16;
    let mut frame = Vec::with_capacity((ETH_HEADER + ip_len as usize).max(MIN_FRAME));
    frame.extend_from_slice(&dst_mac);
    frame.extend_from_slice(&src_mac);
    frame.extend_from_slice(&ETH_TYPE_IPV4.to_be_bytes());

    let ip_start = frame.len();
    frame.push(0x45); // version 4, IHL 5
    frame.push(0x00); // DSCP/ECN
    frame.extend_from_slice(&ip_len.to_be_bytes());
    frame.extend_from_slice(&ip_id.to_be_bytes());
    frame.extend_from_slice(&0x4000u16.to_be_bytes()); // DF
    frame.push(64); // TTL
    frame.push(proto);
    frame.extend_from_slice(&0u16.to_be_bytes());
    frame.extend_from_slice(&src_ip);
    frame.extend_from_slice(&dst_ip);
    let csum = ipv4_checksum(&frame[ip_start..ip_start + 20]);
    frame[ip_start + 10..ip_start + 12].copy_from_slice(&csum.to_be_bytes());

    frame.extend_from_slice(payload);
    if frame.len() < MIN_FRAME {
        frame.resize(MIN_FRAME, 0);
    }
    frame
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc32_matches_ieee_check_value() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    }

    #[test]
    fn ipv4_checksum_handles_odd_trailing_byte() {
        // 0x0800 + 0x0000 + 0x4a43 + 0x0007 + 0x0100 = 0x534a -> ~0x534a = 0xacb5
        assert_eq!(
            ipv4_checksum(&[0x08, 0x00, 0x00, 0x00, 0x4a, 0x43, 0x00, 0x07, 0x01]),
            0xacb5
        );
    }
}
