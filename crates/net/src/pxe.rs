//! Minimal in-process PXE server (`WireBackend`) speaking ARP, DHCP, and TFTP
//! so UEFI / firmware PXE boot paths can be validated end-to-end without host networking.

use std::collections::VecDeque;
use std::net::Ipv4Addr;

use zerocopy::byteorder::network_endian::{U16, U32};
use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes, KnownLayout, Unaligned};

use crate::frame::{
    ETH_TYPE_ARP, ETH_TYPE_IPV4, EthHdr, IP_PROTO_UDP, Ipv4Hdr, MIN_FRAME, UdpHdr, build_eth_ipv4,
    ipv4_checksum,
};
use crate::wire::WireBackend;

const IP_PROTO_ICMP: u8 = 1;

const DHCP_SERVER_PORT: u16 = 67;
const DHCP_CLIENT_PORT: u16 = 68;
const TFTP_PORT: u16 = 69;
const TFTP_TID: u16 = 40069;
const DHCP_MAGIC: [u8; 4] = [99, 130, 83, 99];
const DHCP_BROADCAST: u16 = 0x8000;
const BOOT_REQUEST: u8 = 1;
const BOOT_REPLY: u8 = 2;

const ARP_REQUEST: u16 = 1;
const ARP_REPLY: u16 = 2;

const ICMP_ECHO_REPLY: u8 = 0;
const ICMP_ECHO: u8 = 8;

const TFTP_RRQ: u16 = 1;
const TFTP_DATA: u16 = 3;
const TFTP_ACK: u16 = 4;
const TFTP_OACK: u16 = 6;

/// RFC 826 ARP packet for IPv4 over Ethernet.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct ArpPacket {
    hardware: U16,
    protocol: U16,
    hardware_len: u8,
    protocol_len: u8,
    operation: U16,
    sender_mac: [u8; 6],
    sender_ip: [u8; 4],
    target_mac: [u8; 6],
    target_ip: [u8; 4],
}

/// RFC 792 echo message, followed by its data.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct IcmpEcho {
    kind: u8,
    code: u8,
    checksum: U16,
    id: U16,
    sequence: U16,
}

/// RFC 2131 DHCP message, followed by its options.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct DhcpHdr {
    op: u8,
    hardware: u8,
    hardware_len: u8,
    hops: u8,
    xid: U32,
    secs: U16,
    flags: U16,
    client_ip: [u8; 4],
    your_ip: [u8; 4],
    server_ip: [u8; 4],
    relay_ip: [u8; 4],
    client_mac: [u8; 16],
    server_name: [u8; 64],
    boot_file: [u8; 128],
    magic: [u8; 4],
}

/// RFC 1350 DATA and ACK header.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct TftpBlock {
    opcode: U16,
    block: U16,
}

/// The value of DHCP option `code`. RFC 2131 4.1: an option appears once.
fn dhcp_option(mut options: &[u8], code: u8) -> Option<&[u8]> {
    const PAD: u8 = 0;
    const END: u8 = 255;
    loop {
        match options {
            [] | [END, ..] | [_] => return None,
            [PAD, rest @ ..] => options = rest,
            [option, len, rest @ ..] => {
                let (value, rest) = rest.split_at_checked(usize::from(*len))?;
                if *option == code {
                    return Some(value);
                }
                options = rest;
            }
        }
    }
}

fn push_dhcp_option(message: &mut Vec<u8>, code: u8, value: &[u8]) {
    message.extend_from_slice(&[code, value.len() as u8]);
    message.extend_from_slice(value);
}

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

    fn handle_ipv4(&mut self, src_mac: [u8; 6], packet: &[u8]) {
        const FRAGMENT: u16 = 0x3fff; // More fragments, and the offset
        let Ok((ip, _)) = Ipv4Hdr::ref_from_prefix(packet) else {
            return;
        };
        if ip.ver_ihl >> 4 != 4
            || ip.header_len() < size_of::<Ipv4Hdr>()
            || ip.flags_frag.get() & FRAGMENT != 0
        {
            return;
        }
        match ip.proto {
            IP_PROTO_ICMP => self.handle_icmp_echo(src_mac, ip, packet),
            IP_PROTO_UDP => {
                let Some(datagram) = packet.get(ip.header_len()..) else {
                    return;
                };
                let Ok((udp, _)) = UdpHdr::ref_from_prefix(datagram) else {
                    return;
                };
                let Some(payload) = datagram.get(size_of::<UdpHdr>()..usize::from(udp.len.get()))
                else {
                    return;
                };
                match udp.dst_port.get() {
                    DHCP_SERVER_PORT => self.handle_dhcp(src_mac, payload),
                    TFTP_PORT | TFTP_TID => {
                        self.handle_tftp(src_mac, ip.src, udp.src_port.get(), payload)
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn handle_arp(&mut self, packet: &[u8]) {
        let Ok((request, _)) = ArpPacket::ref_from_prefix(packet) else {
            return;
        };
        if request.operation.get() != ARP_REQUEST || request.target_ip != self.cfg.server_ip {
            return;
        }
        let eth = EthHdr {
            dst: request.sender_mac,
            src: self.cfg.server_mac,
            ethertype: ETH_TYPE_ARP.into(),
        };
        let reply = ArpPacket {
            hardware: 1.into(), // Ethernet
            protocol: ETH_TYPE_IPV4.into(),
            hardware_len: 6,
            protocol_len: 4,
            operation: ARP_REPLY.into(),
            sender_mac: self.cfg.server_mac,
            sender_ip: self.cfg.server_ip,
            target_mac: request.sender_mac,
            target_ip: request.sender_ip,
        };
        let mut frame = [eth.as_bytes(), reply.as_bytes()].concat();
        frame.resize(MIN_FRAME, 0);
        self.rx.push_back(frame);
    }

    /// Answers an ICMP echo request to the server address with the reply a
    /// host would send: same identifier, sequence and data. Requests with a
    /// bad checksum are dropped, as a host drops them.
    fn handle_icmp_echo(&mut self, src_mac: [u8; 6], ip: &Ipv4Hdr, packet: &[u8]) {
        if ip.dst != self.cfg.server_ip {
            return;
        }
        let Some((header, icmp)) = packet
            .get(..usize::from(ip.total_len.get()))
            .and_then(|packet| packet.split_at_checked(ip.header_len()))
        else {
            return;
        };
        if ipv4_checksum(header) != 0 || ipv4_checksum(icmp) != 0 {
            return;
        }
        let Ok((&request, data)) = IcmpEcho::ref_from_prefix(icmp) else {
            return;
        };
        if (request.kind, request.code) != (ICMP_ECHO, 0) {
            return;
        }
        let mut echo = IcmpEcho {
            kind: ICMP_ECHO_REPLY,
            checksum: U16::ZERO,
            ..request
        };
        echo.checksum = ipv4_checksum(&[echo.as_bytes(), data].concat()).into();
        let ip_id = self.next_ip_id();
        let frame = build_eth_ipv4(
            src_mac,
            self.cfg.server_mac,
            self.cfg.server_ip,
            ip.src,
            ip_id,
            IP_PROTO_ICMP,
            &[echo.as_bytes(), data].concat(),
        );
        self.rx.push_back(frame);
    }

    fn handle_dhcp(&mut self, src_mac: [u8; 6], payload: &[u8]) {
        const DISCOVER: u8 = 1;
        const OFFER: u8 = 2;
        const REQUEST: u8 = 3;
        const ACK: u8 = 5;
        let Ok((request, options)) = DhcpHdr::ref_from_prefix(payload) else {
            return;
        };
        if request.op != BOOT_REQUEST || request.magic != DHCP_MAGIC {
            return;
        }
        let reply_type = match dhcp_option(options, 53) {
            Some([DISCOVER]) => {
                self.dhcp_offers += 1;
                OFFER
            }
            Some([REQUEST]) => {
                self.dhcp_acks += 1;
                ACK
            }
            _ => return,
        };

        let mut reply = DhcpHdr {
            op: BOOT_REPLY,
            hardware: 1, // Ethernet
            hardware_len: 6,
            xid: request.xid,
            flags: request.flags,
            your_ip: self.cfg.client_ip,
            server_ip: self.cfg.server_ip,
            client_mac: request.client_mac,
            magic: DHCP_MAGIC,
            ..DhcpHdr::new_zeroed()
        };
        let server_name = b"femu-pxe";
        reply.server_name[..server_name.len()].copy_from_slice(server_name);
        // The field ends with a NUL.
        let boot_file = self.cfg.bootfile.as_bytes();
        let boot_file = &boot_file[..boot_file.len().min(reply.boot_file.len() - 1)];
        reply.boot_file[..boot_file.len()].copy_from_slice(boot_file);

        let mut message = reply.as_bytes().to_vec();
        let tftp_server = Ipv4Addr::from(self.cfg.server_ip).to_string();
        push_dhcp_option(&mut message, 53, &[reply_type]);
        push_dhcp_option(&mut message, 54, &self.cfg.server_ip); // Server identifier
        push_dhcp_option(&mut message, 51, &86_400u32.to_be_bytes()); // Lease seconds
        push_dhcp_option(&mut message, 1, &self.cfg.netmask);
        push_dhcp_option(&mut message, 3, &self.cfg.server_ip); // Router
        push_dhcp_option(&mut message, 66, tftp_server.as_bytes());
        if !boot_file.is_empty() {
            push_dhcp_option(&mut message, 67, boot_file);
        }
        push_dhcp_option(&mut message, 60, b"PXEClient");
        message.push(255); // End

        let (dst_mac, dst_ip) = if request.flags.get() & DHCP_BROADCAST != 0 {
            ([0xff; 6], [255; 4])
        } else {
            (src_mac, self.cfg.client_ip)
        };
        self.push_ipv4_udp(
            dst_mac,
            dst_ip,
            DHCP_SERVER_PORT,
            DHCP_CLIENT_PORT,
            &message,
        );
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

        let header = TftpBlock {
            opcode: TFTP_DATA.into(),
            block: (block as u16).into(),
        };
        let pkt = [header.as_bytes(), slice].concat();
        self.push_ipv4_udp(client_mac, client_ip, TFTP_TID, client_port, &pkt);
    }

    fn handle_tftp(&mut self, src_mac: [u8; 6], src_ip: [u8; 4], src_port: u16, payload: &[u8]) {
        let Ok((header, _)) = TftpBlock::ref_from_prefix(payload) else {
            return;
        };
        match header.opcode.get() {
            TFTP_RRQ => {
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
                    oack.extend_from_slice(&TFTP_OACK.to_be_bytes());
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
            TFTP_ACK => {
                let Some(sess) = self.tftp.as_mut() else {
                    return;
                };
                if src_mac != sess.client_mac
                    || src_ip != sess.client_ip
                    || src_port != sess.client_port
                {
                    return;
                }
                if header.block.get() != sess.next_block as u16 {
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
        if !self.link {
            return;
        }
        let Ok((eth, packet)) = EthHdr::ref_from_prefix(frame) else {
            return;
        };
        match eth.ethertype.get() {
            ETH_TYPE_ARP => self.handle_arp(packet),
            ETH_TYPE_IPV4 => self.handle_ipv4(eth.src, packet),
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
