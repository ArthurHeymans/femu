//! Minimal in-process PXE server (`WireBackend`) speaking ARP, DHCP, and TFTP
//! so UEFI / firmware PXE boot paths can be validated end-to-end without host networking.

use std::collections::VecDeque;

use zerocopy::{IntoBytes, byteorder::network_endian::U16};

use crate::frame::{
    ETH_TYPE_ARP, ETH_TYPE_IPV4, IP_PROTO_UDP, UdpHdr, build_eth_ipv4, ipv4_checksum,
};
use crate::wire::WireBackend;

const IP_PROTO_ICMP: u8 = 1;

const DHCP_SERVER_PORT: u16 = 67;
const DHCP_CLIENT_PORT: u16 = 68;
const TFTP_PORT: u16 = 69;
const TFTP_TID: u16 = 40069;
const DHCP_MAGIC: [u8; 4] = [99, 130, 83, 99];

/// Configuration for [`PxeWire`].
#[derive(Debug, Clone)]
pub struct PxeConfig {
    pub server_mac: [u8; 6],
    pub server_ip: [u8; 4],
    pub client_ip: [u8; 4],
    pub netmask: [u8; 4],
    pub bootfile: String,
    pub payload: Vec<u8>,
}

impl PxeConfig {
    pub fn new(bootfile: impl Into<String>, payload: Vec<u8>) -> Self {
        Self {
            server_mac: [0x52, 0x54, 0x00, 0x12, 0x34, 0x02],
            server_ip: [10, 0, 2, 2],
            client_ip: [10, 0, 2, 15],
            netmask: [255, 255, 255, 0],
            bootfile: bootfile.into(),
            payload,
        }
    }
}

/// Active TFTP download session.
struct TftpSession {
    client_mac: [u8; 6],
    client_ip: [u8; 4],
    client_port: u16,
    blksize: usize,
    next_block: u64,
    total_blocks: u64,
}

/// Virtual Ethernet wire implementing an in-process ARP + DHCP + TFTP PXE server.
pub struct PxeWire {
    cfg: PxeConfig,
    link: bool,
    rx: VecDeque<Vec<u8>>,
    ip_id: u16,
    tftp: Option<TftpSession>,
    pub dhcp_offers: u64,
    pub dhcp_acks: u64,
    pub tftp_downloads_started: u64,
    pub tftp_downloads_completed: u64,
}

impl PxeWire {
    pub fn new(cfg: PxeConfig) -> Self {
        Self {
            cfg,
            link: true,
            rx: VecDeque::new(),
            ip_id: 1,
            tftp: None,
            dhcp_offers: 0,
            dhcp_acks: 0,
            tftp_downloads_started: 0,
            tftp_downloads_completed: 0,
        }
    }

    fn next_ip_id(&mut self) -> u16 {
        let id = self.ip_id;
        self.ip_id = self.ip_id.wrapping_add(1);
        id
    }

    fn push_ipv4_udp(
        &mut self,
        dst_mac: [u8; 6],
        dst_ip: [u8; 4],
        src_port: u16,
        dst_port: u16,
        udp_payload: &[u8],
    ) {
        let udp_hdr = UdpHdr {
            src_port: U16::new(src_port),
            dst_port: U16::new(dst_port),
            len: U16::new((size_of::<UdpHdr>() + udp_payload.len()) as u16),
            checksum: U16::new(0), // optional in IPv4
        };
        let mut udp = Vec::with_capacity(size_of::<UdpHdr>() + udp_payload.len());
        udp.extend_from_slice(udp_hdr.as_bytes());
        udp.extend_from_slice(udp_payload);
        let ip_id = self.next_ip_id();
        let frame = build_eth_ipv4(
            dst_mac,
            self.cfg.server_mac,
            self.cfg.server_ip,
            dst_ip,
            ip_id,
            IP_PROTO_UDP,
            &udp,
        );
        self.rx.push_back(frame);
    }

    fn handle_arp(&mut self, frame: &[u8]) {
        if frame.len() < 42 {
            return;
        }
        let arp = &frame[14..42];
        let oper = u16::from_be_bytes([arp[6], arp[7]]);
        if oper != 1 {
            return;
        }
        let target_ip: [u8; 4] = arp[24..28].try_into().unwrap();
        if target_ip != self.cfg.server_ip {
            return;
        }
        let sender_mac: [u8; 6] = arp[8..14].try_into().unwrap();
        let sender_ip: [u8; 4] = arp[14..18].try_into().unwrap();

        let mut reply = Vec::with_capacity(60);
        reply.extend_from_slice(&sender_mac);
        reply.extend_from_slice(&self.cfg.server_mac);
        reply.extend_from_slice(&ETH_TYPE_ARP.to_be_bytes());
        reply.extend_from_slice(&[0x00, 0x01, 0x08, 0x00, 6, 4, 0x00, 0x02]);
        reply.extend_from_slice(&self.cfg.server_mac);
        reply.extend_from_slice(&self.cfg.server_ip);
        reply.extend_from_slice(&sender_mac);
        reply.extend_from_slice(&sender_ip);
        reply.resize(60, 0);
        self.rx.push_back(reply);
    }

    /// Answers an ICMP echo request to the server address with the reply a
    /// host would send: same identifier, sequence and data. Requests with a
    /// bad checksum are dropped, as a host drops them.
    fn handle_icmp_echo(&mut self, src_mac: [u8; 6], ip: &[u8], ihl: usize) {
        let total = usize::from(u16::from_be_bytes([ip[2], ip[3]]));
        if total < ihl + 8 || total > ip.len() || ip[16..20] != self.cfg.server_ip {
            return;
        }
        if ipv4_checksum(&ip[..ihl]) != 0 {
            return;
        }
        let icmp = &ip[ihl..total];
        if icmp[0] != 8 || icmp[1] != 0 || ipv4_checksum(icmp) != 0 {
            return;
        }
        let mut reply = icmp.to_vec();
        reply[0] = 0;
        reply[2..4].fill(0);
        let icmp_csum = ipv4_checksum(&reply);
        reply[2..4].copy_from_slice(&icmp_csum.to_be_bytes());
        let dst_ip: [u8; 4] = ip[12..16].try_into().unwrap();
        let ip_id = self.next_ip_id();
        let frame = build_eth_ipv4(
            src_mac,
            self.cfg.server_mac,
            self.cfg.server_ip,
            dst_ip,
            ip_id,
            IP_PROTO_ICMP,
            &reply,
        );
        self.rx.push_back(frame);
    }

    fn handle_dhcp(&mut self, src_mac: [u8; 6], payload: &[u8]) {
        if payload.len() < 240 || payload[0] != 1 || payload[236..240] != DHCP_MAGIC {
            return;
        }
        let xid = &payload[4..8];
        let flags = u16::from_be_bytes([payload[10], payload[11]]);
        let chaddr = &payload[28..44];

        // Parse option 53 (DHCP Message Type)
        let mut msg_type = None;
        let mut i = 240;
        while i < payload.len() {
            let opt = payload[i];
            if opt == 255 {
                break;
            }
            if opt == 0 {
                i += 1;
                continue;
            }
            if i + 1 >= payload.len() {
                break;
            }
            let len = usize::from(payload[i + 1]);
            if i + 2 + len > payload.len() {
                break;
            }
            if opt == 53 && len == 1 {
                msg_type = Some(payload[i + 2]);
            }
            i += 2 + len;
        }

        let reply_type = match msg_type {
            Some(1) => {
                self.dhcp_offers += 1;
                2u8 // OFFER
            }
            Some(3) => {
                self.dhcp_acks += 1;
                5u8 // ACK
            }
            _ => return,
        };

        let mut resp = vec![0u8; 240];
        resp[0] = 2; // BOOTREPLY
        resp[1] = 1; // Ethernet
        resp[2] = 6; // MAC len
        resp[4..8].copy_from_slice(xid);
        resp[10..12].copy_from_slice(&flags.to_be_bytes());
        resp[16..20].copy_from_slice(&self.cfg.client_ip); // yiaddr
        resp[20..24].copy_from_slice(&self.cfg.server_ip); // siaddr (next-server / TFTP)
        resp[28..44].copy_from_slice(chaddr);
        // sname (offset 44..108)
        let sname = b"femu-pxe";
        resp[44..44 + sname.len()].copy_from_slice(sname);
        // file (offset 108..236)
        let bf = self.cfg.bootfile.as_bytes();
        let bf_len = bf.len().min(127);
        resp[108..108 + bf_len].copy_from_slice(&bf[..bf_len]);
        resp[236..240].copy_from_slice(&DHCP_MAGIC);

        // DHCP options
        resp.extend_from_slice(&[53, 1, reply_type]); // Message type
        resp.push(54);
        resp.push(4);
        resp.extend_from_slice(&self.cfg.server_ip); // Server identifier
        resp.extend_from_slice(&[51, 4, 0x00, 0x01, 0x51, 0x80]); // Lease time 86400s
        resp.push(1);
        resp.push(4);
        resp.extend_from_slice(&self.cfg.netmask); // Subnet mask
        resp.push(3);
        resp.push(4);
        resp.extend_from_slice(&self.cfg.server_ip); // Router
        let tftp_ip = format!(
            "{}.{}.{}.{}",
            self.cfg.server_ip[0],
            self.cfg.server_ip[1],
            self.cfg.server_ip[2],
            self.cfg.server_ip[3]
        );
        resp.push(66);
        resp.push(tftp_ip.len() as u8);
        resp.extend_from_slice(tftp_ip.as_bytes());
        if bf_len > 0 {
            resp.push(67);
            resp.push(bf_len as u8);
            resp.extend_from_slice(&bf[..bf_len]);
        }
        let vendor_class = b"PXEClient";
        resp.push(60);
        resp.push(vendor_class.len() as u8);
        resp.extend_from_slice(vendor_class);
        resp.push(255); // End

        let (dst_mac, dst_ip) = if flags & 0x8000 != 0 {
            ([0xff; 6], [255, 255, 255, 255])
        } else {
            (src_mac, self.cfg.client_ip)
        };
        self.push_ipv4_udp(dst_mac, dst_ip, DHCP_SERVER_PORT, DHCP_CLIENT_PORT, &resp);
    }

    fn send_tftp_block(&mut self, block: u64) {
        let Some(sess) = &self.tftp else { return };
        let blksize = sess.blksize;
        let client_mac = sess.client_mac;
        let client_ip = sess.client_ip;
        let client_port = sess.client_port;

        let offset = (block.saturating_sub(1) as usize).saturating_mul(blksize);
        let slice = if offset < self.cfg.payload.len() {
            let end = (offset + blksize).min(self.cfg.payload.len());
            &self.cfg.payload[offset..end]
        } else {
            &[]
        };

        let mut pkt = Vec::with_capacity(4 + slice.len());
        pkt.extend_from_slice(&3u16.to_be_bytes()); // DATA
        pkt.extend_from_slice(&((block & 0xffff) as u16).to_be_bytes());
        pkt.extend_from_slice(slice);
        self.push_ipv4_udp(client_mac, client_ip, TFTP_TID, client_port, &pkt);
    }

    fn handle_tftp(&mut self, src_mac: [u8; 6], src_ip: [u8; 4], src_port: u16, payload: &[u8]) {
        if payload.len() < 4 {
            return;
        }
        let opcode = u16::from_be_bytes([payload[0], payload[1]]);
        match opcode {
            // RRQ
            1 => {
                let parts: Vec<&[u8]> = payload[2..].split(|&b| b == 0).collect();
                let mut blksize = 512usize;
                let mut oack_opts: Vec<(String, String)> = Vec::new();
                // Parse RFC 2347 options starting after filename and mode
                let mut idx = 2;
                while idx + 1 < parts.len() {
                    let key = std::str::from_utf8(parts[idx])
                        .unwrap_or("")
                        .to_ascii_lowercase();
                    let val = std::str::from_utf8(parts[idx + 1]).unwrap_or("");
                    if key == "blksize"
                        && let Ok(n) = val.parse::<usize>()
                    {
                        blksize = n.clamp(8, 1468);
                        oack_opts.push(("blksize".into(), blksize.to_string()));
                    } else if key == "tsize" {
                        oack_opts.push(("tsize".into(), self.cfg.payload.len().to_string()));
                    }
                    idx += 2;
                }
                let total_blocks = (self.cfg.payload.len() / blksize) as u64 + 1;
                self.tftp_downloads_started += 1;
                self.tftp = Some(TftpSession {
                    client_mac: src_mac,
                    client_ip: src_ip,
                    client_port: src_port,
                    blksize,
                    next_block: if !oack_opts.is_empty() { 0 } else { 1 },
                    total_blocks,
                });
                if !oack_opts.is_empty() {
                    let mut oack = Vec::new();
                    oack.extend_from_slice(&6u16.to_be_bytes()); // OACK
                    for (k, v) in oack_opts {
                        oack.extend_from_slice(k.as_bytes());
                        oack.push(0);
                        oack.extend_from_slice(v.as_bytes());
                        oack.push(0);
                    }
                    self.push_ipv4_udp(src_mac, src_ip, TFTP_TID, src_port, &oack);
                } else {
                    self.send_tftp_block(1);
                }
            }
            // ACK
            4 => {
                let ack_block = u16::from_be_bytes([payload[2], payload[3]]);
                let Some(sess) = self.tftp.as_mut() else {
                    return;
                };
                if src_mac != sess.client_mac
                    || src_ip != sess.client_ip
                    || src_port != sess.client_port
                {
                    return;
                }
                if ack_block != (sess.next_block & 0xffff) as u16 {
                    return;
                }
                if sess.next_block < sess.total_blocks {
                    sess.next_block += 1;
                    let next = sess.next_block;
                    self.send_tftp_block(next);
                } else {
                    self.tftp_downloads_completed += 1;
                    self.tftp = None;
                }
            }
            _ => {}
        }
    }
}

impl WireBackend for PxeWire {
    fn link_up(&self) -> bool {
        self.link
    }

    fn on_tx(&mut self, frame: &[u8]) {
        if !self.link || frame.len() < 14 {
            return;
        }
        let eth_type = u16::from_be_bytes([frame[12], frame[13]]);
        match eth_type {
            ETH_TYPE_ARP => self.handle_arp(frame),
            ETH_TYPE_IPV4 => {
                if frame.len() < 34 {
                    return;
                }
                let src_mac: [u8; 6] = frame[6..12].try_into().unwrap();
                let ip = &frame[14..];
                if (ip[0] >> 4) != 4 {
                    return;
                }
                let frag = u16::from_be_bytes([ip[6], ip[7]]);
                if (frag & 0x3fff) != 0 {
                    return;
                }
                let ihl = usize::from(ip[0] & 0x0f) * 4;
                if ihl < 20 || ip.len() < ihl + 8 {
                    return;
                }
                if ip[9] == IP_PROTO_ICMP {
                    self.handle_icmp_echo(src_mac, ip, ihl);
                    return;
                }
                if ip[9] != IP_PROTO_UDP {
                    return;
                }
                let src_ip: [u8; 4] = ip[12..16].try_into().unwrap();
                let udp = &ip[ihl..];
                let src_port = u16::from_be_bytes([udp[0], udp[1]]);
                let dst_port = u16::from_be_bytes([udp[2], udp[3]]);
                let udp_len = usize::from(u16::from_be_bytes([udp[4], udp[5]]));
                if udp_len < 8 || udp_len > udp.len() {
                    return;
                }
                let udp_payload = &udp[8..udp_len];
                if dst_port == DHCP_SERVER_PORT {
                    self.handle_dhcp(src_mac, udp_payload);
                } else if dst_port == TFTP_PORT || dst_port == TFTP_TID {
                    self.handle_tftp(src_mac, src_ip, src_port, udp_payload);
                }
            }
            _ => {}
        }
    }

    fn poll_rx(&mut self) -> Option<Vec<u8>> {
        self.rx.pop_front()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pxe_wire_answers_icmp_echo_to_the_server_address() {
        let mut wire = PxeWire::new(PxeConfig::new("x", vec![]));
        let client_mac = [0x02, 0, 0, 0, 0, 2];
        let client_ip = [10, 0, 2, 15];
        let server_ip = wire.cfg.server_ip;
        let server_mac = wire.cfg.server_mac;

        let echo = |dst_ip: [u8; 4], corrupt: bool| {
            let mut icmp = vec![8u8, 0, 0, 0, 0x4a, 0x43, 0, 7];
            icmp.extend(0..56u8);
            let c = ipv4_checksum(&icmp);
            icmp[2..4].copy_from_slice(&c.to_be_bytes());
            if corrupt {
                icmp[10] ^= 0xff;
            }
            build_eth_ipv4(
                server_mac,
                client_mac,
                client_ip,
                dst_ip,
                1,
                IP_PROTO_ICMP,
                &icmp,
            )
        };

        wire.on_tx(&echo(server_ip, false));
        let reply = wire.poll_rx().expect("echo reply");
        assert_eq!(&reply[0..6], &client_mac);
        assert_eq!(&reply[6..12], &server_mac);
        assert_eq!(reply[14 + 9], IP_PROTO_ICMP);
        assert_eq!(reply[34], 0); // echo reply
        assert_eq!(ipv4_checksum(&reply[34..34 + 64]), 0);

        wire.on_tx(&echo(server_ip, true));
        assert!(wire.poll_rx().is_none(), "corrupt echo ignored");

        wire.on_tx(&echo([10, 0, 2, 99], false));
        assert!(wire.poll_rx().is_none(), "echo to other IP ignored");
    }
}
