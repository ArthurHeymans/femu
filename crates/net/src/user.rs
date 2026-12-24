//! A user-mode network for a NIC: the in-process DHCP server of [`PxeWire`], plus a TCP/IP stack
//! (smoltcp) that answers ARP and ping for the server address and forwards TCP connections from
//! host sockets to ports of the guest, like QEMU's `hostfwd`.
//!
//! The stack runs on the machine's clock, not the host's, so its retransmission timers keep
//! pace with a guest that runs much slower than real time. Host sockets are polled, at most once
//! every `HOST_IO_EVERY` polls of the wire, to keep the cost of system calls out of the
//! emulation loop.

use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream};

use femu_bus::Clock;
use smoltcp::iface::{Config, Interface, PollResult, SocketHandle, SocketSet};
use smoltcp::phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken};
use smoltcp::socket::tcp;
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{EthernetAddress, HardwareAddress, IpAddress, IpCidr, Ipv4Address};
use zerocopy::FromBytes;

use crate::frame::{ETH_TYPE_IPV4, EthHdr, MIN_FRAME, udp_dst_port};
use crate::pxe::{PxeConfig, PxeWire};
use crate::wire::WireBackend;

/// Wire polls between two looks at the host sockets.
const HOST_IO_EVERY: u32 = 32;
/// The first of the dynamic ports (RFC 6335), which the connections to the guest come from.
const FIRST_PORT: u16 = 49152;
/// Host connections open at a time; further ones wait in the host's backlog.
const MAX_CONNECTIONS: usize = 64;
/// Machine time the guest has to answer a connection, so that a guest without a network does not
/// keep the slots of hosts that gave up.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(60);
/// Bytes of buffer per direction of a forwarded connection.
const BUFFER: usize = 32 * 1024;
/// Ethernet frame size the stack uses, without the FCS.
const MTU: usize = 1514;

/// One forwarded port: host connections to `bind` go to `guest_port` of the guest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HostForward {
    pub bind: SocketAddr,
    pub guest_port: u16,
}

/// The frames the stack and the guest exchange, as smoltcp's device.
#[derive(Default)]
struct FrameQueues {
    /// From the guest to the stack.
    to_stack: VecDeque<Vec<u8>>,
    /// From the stack to the guest.
    to_guest: VecDeque<Vec<u8>>,
}

struct Rx(Vec<u8>);

impl RxToken for Rx {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(&self.0)
    }
}

struct Tx<'a>(&'a mut VecDeque<Vec<u8>>);

impl TxToken for Tx<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut frame = vec![0; len];
        let result = f(&mut frame);
        self.0.push_back(frame);
        result
    }
}

impl Device for FrameQueues {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx<'a>;

    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx<'_>)> {
        let frame = self.to_stack.pop_front()?;
        Some((Rx(frame), Tx(&mut self.to_guest)))
    }

    fn transmit(&mut self, _: Instant) -> Option<Tx<'_>> {
        Some(Tx(&mut self.to_guest))
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let mut caps = DeviceCapabilities::default();
        caps.medium = Medium::Ethernet;
        caps.max_transmission_unit = MTU;
        caps
    }
}

/// The host's end of a connection. Reads and writes do not block.
pub trait HostStream: Read + Write {
    /// Tells the host that the guest sends nothing more.
    fn finish(&mut self);
}

impl HostStream for TcpStream {
    fn finish(&mut self) {
        let _ = self.shutdown(std::net::Shutdown::Write);
    }
}

/// Where the connections to the guest come from.
pub trait HostSide {
    /// The next connection and the guest port it is for.
    fn accept(&mut self) -> Option<(Box<dyn HostStream>, u16)>;
}

/// Listening sockets, each for a port of the guest.
struct Listeners(Vec<(TcpListener, u16)>);

impl HostSide for Listeners {
    fn accept(&mut self) -> Option<(Box<dyn HostStream>, u16)> {
        self.0.iter().find_map(|(listener, guest_port)| {
            let (stream, _) = listener.accept().ok()?;
            stream.set_nonblocking(true).ok()?;
            stream.set_nodelay(true).ok()?;
            Some((Box::new(stream) as Box<dyn HostStream>, *guest_port))
        })
    }
}

/// One host connection and the stack socket that carries it to the guest.
struct Connection {
    stream: Box<dyn HostStream>,
    handle: SocketHandle,
    /// Bytes the guest sent that the host socket did not take yet.
    to_host: Vec<u8>,
    /// The end of the guest's data was passed on to the host.
    shut_host_write: bool,
}

/// What becomes of a connection after its bytes were moved.
enum Fate {
    Open,
    /// Both directions are closed and delivered.
    Finished,
    /// The host socket failed; the guest is owed a reset.
    Broken,
}

impl Connection {
    /// Moves bytes between the host socket and the stack's socket.
    fn pump(&mut self, sock: &mut tcp::Socket<'_>) -> Fate {
        if sock.state() != tcp::State::SynSent {
            sock.set_timeout(None);
        }
        let mut buf = [0u8; 8192];

        // Guest to host.
        while sock.can_recv() && self.to_host.len() < BUFFER {
            match sock.recv_slice(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => self.to_host.extend_from_slice(&buf[..n]),
            }
        }
        while !self.to_host.is_empty() {
            match self.stream.write(&self.to_host) {
                Ok(0) => break,
                Ok(n) => {
                    self.to_host.drain(..n);
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(_) => return Fate::Broken,
            }
        }
        let guest_finished = matches!(
            sock.state(),
            tcp::State::CloseWait
                | tcp::State::Closing
                | tcp::State::LastAck
                | tcp::State::TimeWait
                | tcp::State::Closed
        );
        let delivered = guest_finished && !sock.can_recv() && self.to_host.is_empty();
        if delivered && !self.shut_host_write {
            self.shut_host_write = true;
            self.stream.finish();
        }

        // Host to guest; `close` ends `can_send`.
        while sock.can_send() {
            let room = sock.send_capacity() - sock.send_queue();
            let want = room.min(buf.len());
            match self.stream.read(&mut buf[..want]) {
                Ok(0) => sock.close(),
                Ok(n) => {
                    let _ = sock.send_slice(&buf[..n]);
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(_) => return Fate::Broken,
            }
        }

        // TIME-WAIT is not worth a slot: the stack answers a repeated FIN with a reset.
        if delivered && matches!(sock.state(), tcp::State::TimeWait | tcp::State::Closed) {
            Fate::Finished
        } else {
            Fate::Open
        }
    }
}

/// The wire of a user-mode network, see the module documentation.
pub struct UserWire {
    dhcp: PxeWire,
    clock: Clock,
    frames: FrameQueues,
    iface: Interface,
    sockets: SocketSet<'static>,
    guest: Ipv4Addr,
    host: Box<dyn HostSide>,
    connections: Vec<Connection>,
    next_port: u16,
    polls: u32,
}

impl UserWire {
    /// Builds the wire with the addresses of `cfg` and listens for every forward. The listeners
    /// are non-blocking; binding fails if a port is taken.
    pub fn new(cfg: PxeConfig, clock: Clock, forwards: &[HostForward]) -> std::io::Result<Self> {
        let mut listeners = Vec::new();
        for f in forwards {
            let listener = TcpListener::bind(f.bind)?;
            listener.set_nonblocking(true)?;
            listeners.push((listener, f.guest_port));
        }
        Ok(Self::with_host(cfg, clock, Box::new(Listeners(listeners))))
    }

    /// The same wire for connections that `host` hands over.
    pub fn with_host(cfg: PxeConfig, clock: Clock, host: Box<dyn HostSide>) -> Self {
        let server_ip = Ipv4Address::from(cfg.server_ip);
        let guest = Ipv4Addr::from(cfg.client_ip);
        let prefix = cfg.netmask.iter().map(|b| b.count_ones()).sum::<u32>() as u8;
        let mut frames = FrameQueues::default();
        let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(cfg.server_mac)));
        config.random_seed = 0x6665_6d75;
        let mut iface = Interface::new(config, &mut frames, now(&clock));
        iface.update_ip_addrs(|addrs| {
            addrs
                .push(IpCidr::new(IpAddress::Ipv4(server_ip), prefix))
                .expect("one address fits");
        });
        Self {
            dhcp: PxeWire::new(cfg),
            clock,
            frames,
            iface,
            sockets: SocketSet::new(Vec::new()),
            guest,
            host,
            connections: Vec::new(),
            next_port: FIRST_PORT,
            polls: 0,
        }
    }

    /// The next local port that no open connection uses.
    fn local_port(&mut self) -> u16 {
        loop {
            let port = self.next_port;
            self.next_port = port.checked_add(1).unwrap_or(FIRST_PORT);
            let used = self.connections.iter().any(|c| {
                let sock = self.sockets.get::<tcp::Socket>(c.handle);
                sock.local_endpoint().is_some_and(|e| e.port == port)
            });
            if !used {
                return port;
            }
        }
    }

    fn accept(&mut self) {
        while self.connections.len() < MAX_CONNECTIONS
            && let Some((stream, guest_port)) = self.host.accept()
        {
            let mut socket = tcp::Socket::new(
                tcp::SocketBuffer::new(vec![0; BUFFER]),
                tcp::SocketBuffer::new(vec![0; BUFFER]),
            );
            socket.set_nagle_enabled(false);
            // The acknowledgement of the guest's FIN must be out when TIME-WAIT is cut short.
            socket.set_ack_delay(None);
            socket.set_timeout(Some(CONNECT_TIMEOUT));
            let port = self.local_port();
            let remote = (IpAddress::Ipv4(self.guest), guest_port);
            if socket.connect(self.iface.context(), remote, port).is_err() {
                continue;
            }
            let handle = self.sockets.add(socket);
            self.connections.push(Connection {
                stream,
                handle,
                to_host: Vec::new(),
                shut_host_write: false,
            });
        }
    }

    /// Takes new host connections, moves the bytes of all and drops the finished ones.
    fn pump(&mut self) {
        self.accept();
        let mut i = 0;
        while i < self.connections.len() {
            let c = &mut self.connections[i];
            let handle = c.handle;
            let sock = self.sockets.get_mut::<tcp::Socket>(handle);
            match c.pump(sock) {
                Fate::Open => {
                    i += 1;
                    continue;
                }
                Fate::Finished => {}
                Fate::Broken => {
                    // The stack sends the reset when it is polled, so poll before removing.
                    sock.abort();
                    self.step();
                }
            }
            self.connections.swap_remove(i);
            self.sockets.remove(handle);
        }
    }

    fn step(&mut self) {
        let _: PollResult = self
            .iface
            .poll(now(&self.clock), &mut self.frames, &mut self.sockets);
    }
}

/// The machine time, which smoltcp wants in microseconds.
fn now(clock: &Clock) -> Instant {
    Instant::from_micros((clock.now() / 1000) as i64)
}

/// Whether a frame is for the DHCP or TFTP server of [`PxeWire`].
fn is_dhcp(frame: &[u8]) -> bool {
    EthHdr::ref_from_prefix(frame).is_ok_and(|(eth, packet)| {
        eth.ethertype.get() == ETH_TYPE_IPV4
            && matches!(udp_dst_port(ETH_TYPE_IPV4, packet), Some(67 | 69))
    })
}

impl WireBackend for UserWire {
    fn on_tx(&mut self, frame: &[u8]) {
        if is_dhcp(frame) {
            self.dhcp.on_tx(frame);
        } else {
            self.frames.to_stack.push_back(frame.to_vec());
        }
    }

    fn poll_rx(&mut self) -> Option<Vec<u8>> {
        if let Some(frame) = self.dhcp.poll_rx() {
            return Some(frame);
        }
        self.polls = self.polls.wrapping_add(1);
        if self.polls.is_multiple_of(HOST_IO_EVERY) {
            self.pump();
        }
        self.step();
        let mut frame = self.frames.to_guest.pop_front();
        // A wire pads short frames, and the MAC of the guest drops runts.
        if let Some(f) = frame.as_mut() {
            f.resize(f.len().max(MIN_FRAME), 0);
        }
        frame
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Connector;
    use crate::frame::transport;
    use smoltcp::socket::dhcpv4;
    use smoltcp::wire::TcpPacket;
    use std::time::{Duration as HostDuration, Instant as HostInstant};

    /// A guest: a smoltcp stack with the DHCP lease's address that echoes on a port.
    struct Guest {
        frames: FrameQueues,
        iface: Interface,
        sockets: SocketSet<'static>,
        handle: SocketHandle,
        clock: Clock,
        /// Sent as soon as a peer connects, and followed by a close.
        greeting: Option<&'static [u8]>,
        /// TCP resets the wire sent.
        resets: usize,
    }

    impl Guest {
        fn new(clock: Clock, port: u16) -> Self {
            let mut frames = FrameQueues::default();
            let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress([
                2, 0, 0, 0, 0, 9,
            ])));
            config.random_seed = 7;
            let mut iface = Interface::new(config, &mut frames, now(&clock));
            iface.update_ip_addrs(|a| {
                a.push(IpCidr::new(IpAddress::v4(10, 0, 2, 15), 24))
                    .unwrap();
            });
            let mut sockets = SocketSet::new(Vec::new());
            let mut s = tcp::Socket::new(
                tcp::SocketBuffer::new(vec![0; BUFFER]),
                tcp::SocketBuffer::new(vec![0; BUFFER]),
            );
            s.listen(port).unwrap();
            let handle = sockets.add(s);
            Self {
                frames,
                iface,
                sockets,
                handle,
                clock,
                greeting: None,
                resets: 0,
            }
        }

        fn state(&self) -> tcp::State {
            self.sockets.get::<tcp::Socket>(self.handle).state()
        }

        /// Echoes what arrived, and closes when the peer did.
        fn step(&mut self) {
            let _: PollResult =
                self.iface
                    .poll(now(&self.clock), &mut self.frames, &mut self.sockets);
            let s = self.sockets.get_mut::<tcp::Socket>(self.handle);
            if s.may_send()
                && let Some(greeting) = self.greeting.take()
            {
                s.send_slice(greeting).unwrap();
                s.close();
            }
            let mut buf = [0u8; 4096];
            while s.can_recv() && s.can_send() {
                let room = s.send_capacity() - s.send_queue();
                let n = s.recv_slice(&mut buf[..room.min(4096)]).unwrap();
                s.send_slice(&buf[..n]).unwrap();
            }
            if !s.may_recv() && s.may_send() {
                s.close();
            }
            let _: PollResult =
                self.iface
                    .poll(now(&self.clock), &mut self.frames, &mut self.sockets);
        }
    }

    /// How often the AST2500 MAC polls its wire.
    const WIRE_POLL_NS: u64 = 10_000;

    fn is_reset(frame: &[u8]) -> bool {
        let Ok((eth, packet)) = EthHdr::ref_from_prefix(frame) else {
            return false;
        };
        let Some((6, segment)) = transport(eth.ethertype.get(), packet) else {
            return false;
        };
        TcpPacket::new_checked(segment).is_ok_and(|t| t.rst())
    }

    /// Runs the wire and the guest against each other until `done` or a time limit, moving the
    /// machine clock on one poll of the MAC per round.
    fn run(
        wire: &mut UserWire,
        guest: &mut Guest,
        clock: &Clock,
        mut done: impl FnMut(&UserWire, &mut Guest) -> bool,
    ) {
        let limit = HostInstant::now() + HostDuration::from_secs(10);
        while !done(wire, guest) {
            assert!(
                HostInstant::now() < limit,
                "timed out: conns {} wire sockets {:?} guest {:?}",
                wire.connections.len(),
                wire.connections
                    .iter()
                    .map(|c| wire.sockets.get::<tcp::Socket>(c.handle).state())
                    .collect::<Vec<_>>(),
                guest.sockets.get::<tcp::Socket>(guest.handle).state()
            );
            clock.advance(WIRE_POLL_NS);
            while let Some(f) = wire.poll_rx() {
                guest.resets += usize::from(is_reset(&f));
                guest.frames.to_stack.push_back(f);
            }
            guest.step();
            while let Some(f) = guest.frames.to_guest.pop_front() {
                wire.on_tx(&f);
            }
        }
    }

    /// A wire, and the address it listens on for its first forward.
    fn user_wire(clock: &Clock, forwards: &[HostForward]) -> (UserWire, SocketAddr) {
        let listeners: Vec<_> = forwards
            .iter()
            .map(|f| {
                let listener = TcpListener::bind(f.bind).unwrap();
                listener.set_nonblocking(true).unwrap();
                (listener, f.guest_port)
            })
            .collect();
        let address = listeners[0].0.local_addr().unwrap();
        let wire = UserWire::with_host(
            PxeConfig::new("", Vec::new()),
            clock.clone(),
            Box::new(Listeners(listeners)),
        );
        (wire, address)
    }

    fn loopback_forward(guest_port: u16) -> HostForward {
        HostForward {
            bind: "127.0.0.1:0".parse().unwrap(),
            guest_port,
        }
    }

    #[test]
    fn forwards_a_connection_both_ways() {
        let clock = Clock::new();
        let fwd = loopback_forward(4433);
        let (mut wire, host) = user_wire(&clock, &[fwd]);
        let mut guest = Guest::new(clock.clone(), 4433);

        let mut client = TcpStream::connect(host).unwrap();
        client
            .set_read_timeout(Some(HostDuration::from_millis(1)))
            .unwrap();
        // More than one segment, so that windows and acknowledgements are used.
        let payload: Vec<u8> = (0..20_000u32).map(|i| (i % 251) as u8).collect();
        client.write_all(&payload).unwrap();

        let mut echoed = Vec::new();
        run(&mut wire, &mut guest, &clock, |_, _| {
            let mut buf = [0u8; 4096];
            if let Ok(n) = client.read(&mut buf) {
                echoed.extend_from_slice(&buf[..n]);
            }
            echoed.len() >= payload.len()
        });
        assert_eq!(echoed, payload);

        // The host closes, the guest follows, the connection goes away.
        drop(client);
        run(&mut wire, &mut guest, &clock, |w, g| {
            wire_closed(g) && w.connections.is_empty()
        });
    }

    fn wire_closed(guest: &Guest) -> bool {
        matches!(
            guest.sockets.get::<tcp::Socket>(guest.handle).state(),
            tcp::State::Closed | tcp::State::Listen | tcp::State::TimeWait
        )
    }

    #[test]
    fn a_host_reset_reaches_an_idle_guest() {
        let clock = Clock::new();
        let (mut wire, host) = user_wire(&clock, &[loopback_forward(4433)]);
        let mut guest = Guest::new(clock.clone(), 4433);
        let mut client = TcpStream::connect(host).unwrap();
        client.write_all(b"ping").unwrap();
        run(&mut wire, &mut guest, &clock, |_, _| {
            client.set_nonblocking(true).unwrap();
            client.peek(&mut [0; 4]).is_ok_and(|n| n == 4)
        });
        // Closing with the echo unread makes the host kernel send a reset.
        drop(client);
        run(&mut wire, &mut guest, &clock, |w, g| {
            w.connections.is_empty() && g.state() == tcp::State::Closed
        });
    }

    #[test]
    fn a_guest_that_greets_and_closes_at_once_ends_the_host_stream() {
        let clock = Clock::new();
        let (mut wire, host) = user_wire(&clock, &[loopback_forward(22)]);
        let mut guest = Guest::new(clock.clone(), 22);
        guest.greeting = Some(b"busy");
        let mut client = TcpStream::connect(host).unwrap();
        client.set_nonblocking(true).unwrap();
        let mut got = Vec::new();
        run(&mut wire, &mut guest, &clock, |_, _| {
            client.read_to_end(&mut got).is_ok()
        });
        assert_eq!(got, b"busy");
    }

    #[test]
    fn closed_connections_free_their_slots_at_once() {
        let clock = Clock::new();
        let (mut wire, host) = user_wire(&clock, &[loopback_forward(4433)]);
        let mut guest = Guest::new(clock.clone(), 4433);
        drop(TcpStream::connect(host).unwrap());
        run(&mut wire, &mut guest, &clock, |w, g| {
            w.connections.is_empty() && g.state() == tcp::State::Closed
        });
        // Well below the 10 s smoltcp stays in TIME-WAIT.
        assert!(clock.now() < 1_000_000_000, "{} ns", clock.now());
        assert_eq!(guest.resets, 0, "the guest's FIN is acknowledged");
    }

    #[test]
    fn an_absent_guest_frees_the_slot() {
        let clock = Clock::new();
        let (mut wire, host) = user_wire(&clock, &[loopback_forward(22)]);
        let _client = TcpStream::connect(host).unwrap();
        while wire.connections.is_empty() {
            wire.poll_rx();
        }
        for _ in 0..70 {
            clock.advance(1_000_000_000);
            for _ in 0..HOST_IO_EVERY {
                wire.poll_rx();
            }
        }
        assert!(wire.connections.is_empty());
    }

    #[test]
    fn an_idle_connection_outlives_the_connect_timeout() {
        let clock = Clock::new();
        let (mut wire, host) = user_wire(&clock, &[loopback_forward(22)]);
        let mut guest = Guest::new(clock.clone(), 22);
        let mut client = TcpStream::connect(host).unwrap();
        client.set_nonblocking(true).unwrap();
        for word in [b"ping", b"pong"] {
            client.write_all(word).unwrap();
            let mut got = Vec::new();
            run(&mut wire, &mut guest, &clock, |_, _| {
                let mut buf = [0; 4];
                let n = client.read(&mut buf).unwrap_or(0);
                got.extend_from_slice(&buf[..n]);
                got == word
            });
            for _ in 0..200 {
                clock.advance(1_000_000_000);
                assert!(wire.poll_rx().is_none(), "nothing to say when idle");
            }
        }
    }

    #[test]
    fn a_connector_skips_closed_connections_and_makes_the_guest_wait() {
        let clock = Clock::new();
        let connector = Connector::default();
        let mut wire = UserWire::with_host(
            PxeConfig::new("", Vec::new()),
            clock.clone(),
            Box::new(connector.clone()),
        );
        let mut guest = Guest::new(clock.clone(), 80);
        let cancelled = connector.connect(80);
        let id = connector.connect(80);
        connector.close(cancelled);

        let payload: Vec<u8> = (0..=250).cycle().take(1 << 20).collect();
        connector.send(id, &payload);
        // Nobody reads for long enough to echo all of it.
        let mut rounds = 0;
        run(&mut wire, &mut guest, &clock, |_, _| {
            rounds += 1;
            rounds > 5_000
        });
        let mut echoed = connector.receive(id).unwrap();
        assert!(!echoed.is_empty() && echoed.len() < payload.len() / 2);
        run(&mut wire, &mut guest, &clock, |_, _| {
            echoed.extend(connector.receive(id).unwrap());
            echoed.len() >= payload.len()
        });
        assert_eq!(echoed, payload);
    }

    #[test]
    fn a_guest_gets_a_dhcp_lease() {
        let clock = Clock::new();
        let mut wire = UserWire::new(PxeConfig::new("", Vec::new()), clock.clone(), &[]).unwrap();
        let mut guest = Guest::new(clock.clone(), 22);
        guest.iface.update_ip_addrs(|a| a.clear());
        let dhcp = guest.sockets.add(dhcpv4::Socket::new());
        let mut lease = None;
        run(&mut wire, &mut guest, &clock, |_, g| {
            let client = g.sockets.get_mut::<dhcpv4::Socket>(dhcp);
            if let Some(dhcpv4::Event::Configured(config)) = client.poll() {
                lease = Some(config.address.to_string());
            }
            lease.is_some()
        });
        assert_eq!(lease.unwrap(), "10.0.2.15/24");
    }

    #[test]
    fn a_wrapped_port_skips_a_live_connection() {
        let clock = Clock::new();
        let (mut wire, host) = user_wire(&clock, &[loopback_forward(22)]);
        let _live = TcpStream::connect(host).unwrap();
        while wire.connections.is_empty() {
            wire.poll_rx();
        }
        wire.next_port = FIRST_PORT;
        assert_eq!(wire.local_port(), FIRST_PORT + 1);
    }

    #[test]
    fn binding_a_taken_port_fails() {
        let taken = TcpListener::bind("127.0.0.1:0").unwrap();
        let fwd = HostForward {
            bind: taken.local_addr().unwrap(),
            guest_port: 1,
        };
        assert!(UserWire::new(PxeConfig::new("", Vec::new()), Clock::new(), &[fwd]).is_err());
    }
}
