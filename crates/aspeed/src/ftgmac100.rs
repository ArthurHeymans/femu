//! Faraday FTGMAC100 Ethernet MAC as integrated in the AST2500 (`0x1e66_0000` MAC1,
//! `0x1e68_0000` MAC2; datasheet chapter 16).
//!
//! The model covers the register file, software reset, the normal and high priority
//! transmit rings and the receive ring in guest memory, poll demand and the automatic
//! poll timers, interrupt status/enable with the ITC mitigation counters, destination
//! address filtering, the MDIO master (old and new interface) in front of an optional
//! PHY, IP/TCP/UDP checksum offload in both directions and VLAN insert/strip.
//! Wire traffic goes through a [`WireBackend`], which is polled from [`Ftgmac100::tick`].
//!
//! Not modelled: flow control and back pressure, wake-on-LAN, the source/protocol/port/type
//! drop filters (`MACF0..MAC14C` are storage only), collisions and half-duplex rules,
//! clause 45 MDIO and the debug FSM registers.

use std::cell::RefCell;
use std::rc::Rc;

use std::collections::VecDeque;

use femu_bus::{Clock, Device, Line, Reg, Width};
use femu_net::WireBackend;
use femu_net::frame::{ETH_TYPE_IPV4, EthHdr, Ipv4Hdr, MIN_FRAME, fold, ones_sum};
use tock_registers::fields::FieldValue;
use tock_registers::register_bitfields;
use zerocopy::{
    FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned,
    byteorder::{big_endian::U16 as BeU16, little_endian::U32 as LeU32},
};

use crate::rtl8211e::Rtl8211e;

const REG_WORDS: usize = 0x180 / 4;

const ISR: usize = 0x00;
const IER: usize = 0x04;
const MADR0: usize = 0x08;
const LADR0: usize = 0x0c;
const MAHT0: usize = 0x10;
const MAHT1: usize = 0x14;
const NPTXPD: usize = 0x18;
const RXPD: usize = 0x1c;
const NPTXR_BADR: usize = 0x20;
const RXR_BADR: usize = 0x24;
/// AST2700: the ring bases with 64 bits, low word first.
const TXR_BADR_WIDE: usize = 0x178;
const HPTXR_BADR_WIDE: usize = 0x180;
const RXR_BADR_WIDE: usize = 0x188;
const WIDE_BASES: [usize; 3] = [TXR_BADR_WIDE, HPTXR_BADR_WIDE, RXR_BADR_WIDE];
/// AST2700: bits 34:32 of the buffer address, in the third descriptor word.
const DES2_BUFFER_HIGH: u32 = 0b111 << 16;
const HPTXPD: usize = 0x28;
const HPTXR_BADR: usize = 0x2c;
const ITC: usize = 0x30;
const APTC: usize = 0x34;
const DBLAC: usize = 0x38;
const DMAFIFOS: usize = 0x3c;
const FEAR: usize = 0x40;
const TPAFCR: usize = 0x48;
const RBSR: usize = 0x4c;
const MACCR: usize = 0x50;
const MACSR: usize = 0x54;
const PHYCR: usize = 0x60;
const PHYDATA: usize = 0x64;
const FCR: usize = 0x68;
const BPR: usize = 0x6c;
const WOLSR: usize = 0x74;
const NPTXR_PTR: usize = 0x90;
const RXR_PTR: usize = 0x94;
const HPTXR_PTR: usize = 0x9c;
const TXCNT_PKT_OUT: usize = 0xa0;
const RXCNT_PKT_IN: usize = 0xb0;
const RXCNT_PKT_WR: usize = 0xb4;

/// Extra MAC address filters: `(MADR, LADR)` offsets of filters #1..#3 and #5..#7.
const EXTRA_ADDRS: [(usize, usize); 6] = [
    (0x78, 0x7c),
    (0x80, 0x84),
    (0x88, 0x8c),
    (0xd8, 0xdc),
    (0xe0, 0xe4),
    (0xe8, 0xec),
];

const INT_MASK: u32 = 0x1fff;
const MACCR_WRITABLE: u32 = 0x000f_ffff;

register_bitfields![u32,
    /// `ISR` and `IER`.
    Interrupt [
        RPKT_BUF OFFSET(0) NUMBITS(1) [],
        RPKT_FIFO OFFSET(1) NUMBITS(1) [],
        NO_RXBUF OFFSET(2) NUMBITS(1) [],
        RPKT_LOST OFFSET(3) NUMBITS(1) [],
        XPKT_ETH OFFSET(4) NUMBITS(1) [],
        XPKT_FIFO OFFSET(5) NUMBITS(1) [],
        NO_NPTXBUF OFFSET(6) NUMBITS(1) [],
        XPKT_LOST OFFSET(7) NUMBITS(1) [],
        AHB_ERR OFFSET(8) NUMBITS(1) [],
        PHYSTS_CHG OFFSET(9) NUMBITS(1) [],
        NO_HPTXBUF OFFSET(10) NUMBITS(1) [],
    ],
    Maccr [
        TXDMA_EN OFFSET(0) NUMBITS(1) [],
        RXDMA_EN OFFSET(1) NUMBITS(1) [],
        TXMAC_EN OFFSET(2) NUMBITS(1) [],
        RXMAC_EN OFFSET(3) NUMBITS(1) [],
        RM_VLAN OFFSET(4) NUMBITS(1) [],
        HPTXR_EN OFFSET(5) NUMBITS(1) [],
        GMAC_MODE OFFSET(9) NUMBITS(1) [],
        CRC_APD OFFSET(10) NUMBITS(1) [],
        RX_RUNT OFFSET(12) NUMBITS(1) [],
        JUMBO_LF OFFSET(13) NUMBITS(1) [],
        RX_ALL OFFSET(14) NUMBITS(1) [],
        HT_EN OFFSET(15) NUMBITS(1) [],
        RX_MULTIPKT OFFSET(16) NUMBITS(1) [],
        RX_BROADPKT OFFSET(17) NUMBITS(1) [],
        DISCARD_CRCERR OFFSET(18) NUMBITS(1) [],
        SPEED_100 OFFSET(19) NUMBITS(1) [],
        SW_RST OFFSET(31) NUMBITS(1) [],
    ],
    Macsr [
        MULTICAST OFFSET(0) NUMBITS(1) [],
        BROADCAST OFFSET(1) NUMBITS(1) [],
        RPKT_SAVE OFFSET(3) NUMBITS(1) [],
        RPKT_LOST OFFSET(4) NUMBITS(1) [],
        FTL OFFSET(6) NUMBITS(1) [],
        RUNT OFFSET(7) NUMBITS(1) [],
        TPKT_OK OFFSET(8) NUMBITS(1) [],
    ],
    /// `NEW_MDIO` selects the new MDC/MDIO interface, `LOOPBACK` feeds transmit back to receive.
    Fear [
        LOOPBACK OFFSET(30) NUMBITS(1) [],
        NEW_MDIO OFFSET(31) NUMBITS(1) [],
    ],
    TxDes0 [
        SIZE OFFSET(0) NUMBITS(14) [],
        CRC_ERR OFFSET(19) NUMBITS(1) [],
        LTS OFFSET(28) NUMBITS(1) [],
        FTS OFFSET(29) NUMBITS(1) [],
        EDOTR OFFSET(30) NUMBITS(1) [],
        OWN OFFSET(31) NUMBITS(1) [],
    ],
    TxDes1 [
        VLAN_TAG OFFSET(0) NUMBITS(16) [],
        INS_VLAN OFFSET(16) NUMBITS(1) [],
        TCPCS OFFSET(17) NUMBITS(1) [],
        UDPCS OFFSET(18) NUMBITS(1) [],
        IPCS OFFSET(19) NUMBITS(1) [],
        TX2FIC OFFSET(30) NUMBITS(1) [],
        TXIC OFFSET(31) NUMBITS(1) [],
    ],
    RxDes0 [
        LENGTH OFFSET(0) NUMBITS(14) [],
        UDP_OPT_CSUM OFFSET(15) NUMBITS(1) [],
        MULTICAST OFFSET(16) NUMBITS(1) [],
        BROADCAST OFFSET(17) NUMBITS(1) [],
        FTL OFFSET(20) NUMBITS(1) [],
        RUNT OFFSET(21) NUMBITS(1) [],
        LRS OFFSET(28) NUMBITS(1) [],
        FRS OFFSET(29) NUMBITS(1) [],
        EDORR OFFSET(30) NUMBITS(1) [],
        RDY OFFSET(31) NUMBITS(1) [],
    ],
    RxDes1 [
        VLAN_TAG OFFSET(0) NUMBITS(16) [],
        IPV6 OFFSET(19) NUMBITS(1) [],
        PROTOCOL OFFSET(20) NUMBITS(2) [
            Ip = 1,
            Tcp = 2,
            Udp = 3,
        ],
        LLC OFFSET(22) NUMBITS(1) [],
        DF OFFSET(23) NUMBITS(1) [],
        VLAN_AVA OFFSET(24) NUMBITS(1) [],
        TCPCS_FAIL OFFSET(25) NUMBITS(1) [],
        UDPCS_FAIL OFFSET(26) NUMBITS(1) [],
        IPCS_FAIL OFFSET(27) NUMBITS(1) [],
    ],
    /// Descriptor sizes in units of 8 bytes. Zero means 16 bytes.
    Dblac [
        RX_DESCRIPTOR_SIZE OFFSET(12) NUMBITS(4) [],
        TX_DESCRIPTOR_SIZE OFFSET(16) NUMBITS(4) [],
    ],
    /// Automatic polling: a timer count and its unit.
    Aptc [
        RX_COUNT OFFSET(0) NUMBITS(4) [],
        RX_LONG_UNIT OFFSET(4) NUMBITS(1) [],
        TX_COUNT OFFSET(8) NUMBITS(4) [],
        TX_LONG_UNIT OFFSET(12) NUMBITS(1) [],
    ],
    /// Interrupt mitigation: a timer count, a packet threshold and the unit of the timer.
    Itc [
        RX_COUNT OFFSET(0) NUMBITS(4) [],
        RX_THRESHOLD OFFSET(4) NUMBITS(3) [],
        RX_LONG_UNIT OFFSET(7) NUMBITS(1) [],
        TX_COUNT OFFSET(8) NUMBITS(4) [],
        TX_THRESHOLD OFFSET(12) NUMBITS(3) [],
        TX_LONG_UNIT OFFSET(15) NUMBITS(1) [],
    ],
    /// `PHYCR` with the old MDIO interface.
    PhycrOld [
        PHY OFFSET(16) NUMBITS(5) [],
        REGISTER OFFSET(21) NUMBITS(5) [],
        READ OFFSET(26) NUMBITS(1) [],
        WRITE OFFSET(27) NUMBITS(1) [],
    ],
    /// `PHYCR` with the new MDIO interface.
    PhycrNew [
        REGISTER OFFSET(0) NUMBITS(5) [],
        PHY OFFSET(5) NUMBITS(5) [],
        /// Clause 22 writes and reads with 1 and 2, clause 45 reads with 2 and 3.
        OPERATION OFFSET(10) NUMBITS(2) [],
        START OFFSET(12) NUMBITS(2) [
            Clause45 = 0,
            Clause22 = 1,
        ],
        BUSY OFFSET(15) NUMBITS(1) [],
        WRITE_DATA OFFSET(16) NUMBITS(16) [],
    ],
    PhyData [
        LOW OFFSET(0) NUMBITS(16) [],
        HIGH OFFSET(16) NUMBITS(16) [],
    ],
];

const ETH_P_IPV6: u16 = 0x86dd;
const ETH_P_8021Q: u16 = 0x8100;

/// AHB clock the MAC engine counts its timers in (H-PLL 792 MHz / 2 / 2).
const MHCLK_HZ: u64 = 198_000_000;
/// RX FIFO capacity in bytes.
const RX_FIFO_BYTES: usize = 8 * 1024;
/// How often the wire is sampled for incoming frames and link changes.
const WIRE_POLL_NS: u64 = 10_000;
/// Frames the TX engine sends per tick before yielding.
const TX_FRAMES_PER_TICK: u32 = 64;

fn cycles_to_ns(cycles: u64) -> u64 {
    cycles * 1_000_000_000 / MHCLK_HZ
}

/// Guest memory the DMA engine reaches: SDRAM and the internal SRAM.
pub struct DmaMem<'a> {
    sdram_base: u32,
    sdram: &'a mut [u8],
    sram_base: u32,
    sram: &'a mut [u8],
}

impl<'a> DmaMem<'a> {
    pub fn new(sdram_base: u32, sdram: &'a mut [u8], sram_base: u32, sram: &'a mut [u8]) -> Self {
        Self {
            sdram_base,
            sdram,
            sram_base,
            sram,
        }
    }
}

/// Hardware TX/RX ring descriptor (first four 32-bit LE words).
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct RingDesc {
    d0: LeU32,
    d1: LeU32,
    d2: LeU32,
    d3: LeU32,
}

#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct VlanTag {
    tpid: BeU16,
    tci: BeU16,
}

#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct VlanTail {
    _tci: BeU16,
    ethertype: BeU16,
}

#[derive(Clone, Copy)]
enum Dir {
    Tx,
    Rx,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TxRing {
    High,
    Normal,
}

#[derive(Default, Clone, Copy)]
struct TxFirst {
    d0: Reg<u32, TxDes0::Register>,
    d1: Reg<u32, TxDes1::Register>,
}

struct Ipv4Layout {
    ip: usize,
    ihl: usize,
    end: usize,
    proto: u8,
    fragmented: bool,
}

impl DmaMem<'_> {
    fn region(&mut self, addr: u32, len: usize) -> Option<&mut [u8]> {
        let in_range = |base: u32, mem: &[u8]| {
            addr.checked_sub(base)
                .map(|off| off as usize)
                .filter(|&off| off.checked_add(len).is_some_and(|end| end <= mem.len()))
        };
        if let Some(off) = in_range(self.sdram_base, self.sdram) {
            Some(&mut self.sdram[off..off + len])
        } else if let Some(off) = in_range(self.sram_base, self.sram) {
            Some(&mut self.sram[off..off + len])
        } else {
            None
        }
    }

    fn read_u32(&mut self, addr: u32) -> Option<u32> {
        let b = self.region(addr, 4)?;
        Some(LeU32::read_from_bytes(b).ok()?.get())
    }

    fn write_u32(&mut self, addr: u32, value: u32) -> bool {
        match self.region(addr, 4) {
            Some(b) => {
                b.copy_from_slice(LeU32::new(value).as_bytes());
                true
            }
            None => false,
        }
    }

    fn read_desc(&mut self, addr: u32) -> Option<RingDesc> {
        let b = self.region(addr, size_of::<RingDesc>())?;
        RingDesc::read_from_bytes(b).ok()
    }
}

struct RxFrame {
    data: Vec<u8>,
    broadcast: bool,
    multicast: bool,
    runt: bool,
    too_long: bool,
}

/// A received frame as it lands in the receive buffers.
struct RxBuilt {
    data: Vec<u8>,
    desc0: Reg<u32, RxDes0::Register>,
    desc1: Reg<u32, RxDes1::Register>,
    desc2: u32,
}

#[derive(Default)]
struct Mitigation {
    pkts: u32,
    deadline: Option<u64>,
}

/// A PHY its MAC gets the link from and an MDIO controller gets the registers of.
pub type SharedPhy = Rc<RefCell<Rtl8211e>>;

pub struct Ftgmac100 {
    regs: [u32; REG_WORDS],
    /// AST2700: DMA addresses have more than 32 bits. This is the upper word
    /// of those that lead to the DRAM.
    wide_dma: Option<u32>,
    /// The upper words of the ring bases, in the order of [`WIDE_BASES`]. No
    /// snapshot has them, as the AST2700 has no snapshots.
    high_bases: [u32; WIDE_BASES.len()],
    irq: Line,
    clock: Clock,
    wire: Option<Box<dyn WireBackend>>,
    phy: Option<SharedPhy>,
    /// Held in reset through SCU04: registers read as reset values, writes are dropped.
    held: bool,
    /// Stopped through SCU0C: no DMA, no wire, no timers.
    clock_stopped: bool,
    last_link: bool,
    tx_ptr: u32,
    htx_ptr: u32,
    rx_ptr: u32,
    tx_demand: bool,
    htx_demand: bool,
    /// The RX engine should try to move FIFO frames into the ring.
    rx_try: bool,
    /// An empty-ring condition was already reported for the head frame.
    rx_stalled: bool,
    fifo: VecDeque<RxFrame>,
    fifo_bytes: usize,
    tx_frame: Vec<u8>,
    tx_first: TxFirst,
    htx_frame: Vec<u8>,
    htx_first: TxFirst,
    tx_mit: Mitigation,
    rx_mit: Mitigation,
    next_wire_poll: u64,
    next_tx_poll: Option<u64>,
    next_rx_poll: Option<u64>,
}

impl Ftgmac100 {
    pub fn new(clock: Clock, irq: Line) -> Self {
        let mut mac = Self {
            regs: [0; REG_WORDS],
            wide_dma: None,
            high_bases: [0; WIDE_BASES.len()],
            irq,
            clock,
            wire: None,
            phy: None,
            held: false,
            clock_stopped: false,
            last_link: false,
            tx_ptr: 0,
            htx_ptr: 0,
            rx_ptr: 0,
            tx_demand: false,
            htx_demand: false,
            rx_try: false,
            rx_stalled: false,
            fifo: VecDeque::new(),
            fifo_bytes: 0,
            tx_frame: Vec::new(),
            tx_first: TxFirst::default(),
            htx_frame: Vec::new(),
            htx_first: TxFirst::default(),
            tx_mit: Mitigation::default(),
            rx_mit: Mitigation::default(),
            next_wire_poll: 0,
            next_tx_poll: None,
            next_rx_poll: None,
        };
        mac.reset_regs();
        mac
    }

    /// Puts a PHY on this MAC's MDIO bus.
    pub fn with_phy(self, phy: Rtl8211e) -> Self {
        self.with_shared_phy(Rc::new(RefCell::new(phy)))
    }

    /// Wires the MAC to a PHY that a separate MDIO controller reaches too.
    pub fn with_shared_phy(mut self, phy: SharedPhy) -> Self {
        self.phy = Some(phy);
        self.sync_phy_link();
        self
    }

    /// Gives the MAC 64-bit DMA addresses, with the DRAM at those whose upper
    /// word is `high`.
    pub fn with_wide_dma(mut self, high: u32) -> Self {
        self.wide_dma = Some(high);
        self
    }

    /// Whether the upper word of the ring base in `register` leads to memory.
    fn ring_reachable(&self, register: usize) -> bool {
        self.wide_dma
            .is_none_or(|high| self.high_base(register + 4) == Some(&high))
    }

    /// The register at `offset`, if it is the upper word of a ring base.
    fn high_base(&self, offset: usize) -> Option<&u32> {
        self.wide_dma?;
        let ring = WIDE_BASES.iter().position(|base| base + 4 == offset)?;
        self.high_bases.get(ring)
    }

    /// The same for a buffer, from the third word of its descriptor.
    fn buffer_reachable(&self, des2: u32) -> bool {
        self.wide_dma
            .is_none_or(|high| (des2 & DES2_BUFFER_HIGH) >> 16 == high)
    }

    /// The 32-bit register behind the low word of a 64-bit ring base.
    fn narrow_base(&self, offset: usize) -> usize {
        match offset {
            _ if self.wide_dma.is_none() => offset,
            TXR_BADR_WIDE => NPTXR_BADR,
            HPTXR_BADR_WIDE => HPTXR_BADR,
            RXR_BADR_WIDE => RXR_BADR,
            offset => offset,
        }
    }

    /// Cables the MAC to `wire`.
    pub fn attach_wire(&mut self, wire: Box<dyn WireBackend>) {
        self.last_link = wire.link_up();
        self.wire = Some(wire);
        self.sync_phy_link();
    }

    pub fn has_wire(&self) -> bool {
        self.wire.is_some()
    }

    /// Whether the interrupt line to the VIC is asserted.
    pub fn irq_asserted(&self) -> bool {
        self.irq.level()
    }

    /// Frames the MAC handed to the wire / took off the wire since reset.
    pub fn packet_counts(&self) -> (u32, u32) {
        (self.regs[TXCNT_PKT_OUT / 4], self.regs[RXCNT_PKT_WR / 4])
    }

    /// SCU04 reset and SCU0C clock-stop state of this MAC.
    pub fn set_power(&mut self, in_reset: bool, clock_stopped: bool) {
        self.held = in_reset;
        self.clock_stopped = clock_stopped;
    }

    /// The MAC's SCU04 reset bit rose: everything but the PHY returns to power-on state.
    pub fn assert_reset(&mut self) {
        self.reset_regs();
        self.reset_engine();
        self.update_irq();
    }

    fn link_now(&self) -> bool {
        self.wire.as_ref().is_some_and(|w| w.link_up())
    }

    fn sync_phy_link(&mut self) {
        let up = self.link_now();
        if let Some(phy) = &self.phy {
            phy.borrow_mut().set_link(up);
        }
    }

    fn reset_regs(&mut self) {
        self.regs = [0; REG_WORDS];
        self.high_bases = [0; WIDE_BASES.len()];
        self.regs[DBLAC / 4] = 0x0002_2500;
        self.regs[FEAR / 4] = 0x0000_0100;
        self.regs[TPAFCR / 4] = 0x0000_00f1;
        self.regs[RBSR / 4] = 0x0000_0640;
        self.regs[PHYCR / 4] = 0x0000_000f;
        self.regs[FCR / 4] = 0x0000_0400;
        self.regs[BPR / 4] = 0x0000_0200;
    }

    fn reset_engine(&mut self) {
        self.tx_ptr = 0;
        self.htx_ptr = 0;
        self.rx_ptr = 0;
        self.tx_demand = false;
        self.htx_demand = false;
        self.rx_try = false;
        self.rx_stalled = false;
        self.fifo.clear();
        self.fifo_bytes = 0;
        self.tx_frame.clear();
        self.tx_first = TxFirst::default();
        self.htx_frame.clear();
        self.htx_first = TxFirst::default();
        self.tx_mit = Mitigation::default();
        self.rx_mit = Mitigation::default();
        self.next_tx_poll = None;
        self.next_rx_poll = None;
    }

    /// `MACCR` software reset: registers return to reset values except the speed mode
    /// bits, which the datasheet says software reset cannot change.
    fn software_reset(&mut self) {
        let keep =
            self.regs[MACCR / 4] & (Maccr::GMAC_MODE::SET.value | Maccr::SPEED_100::SET.value);
        self.reset_regs();
        self.reset_engine();
        self.regs[MACCR / 4] = keep;
    }

    fn update_irq(&self) {
        self.irq
            .set(self.regs[ISR / 4] & self.regs[IER / 4] & INT_MASK != 0);
    }

    fn raise(&mut self, interrupt: FieldValue<u32, Interrupt::Register>) {
        self.regs[ISR / 4] |= interrupt.value;
    }

    fn record_status(&mut self, status: FieldValue<u32, Macsr::Register>) {
        self.regs[MACSR / 4] |= status.value;
    }

    fn maccr(&self) -> Reg<u32, Maccr::Register> {
        Reg::new(self.regs[MACCR / 4])
    }

    fn tx_stride(&self) -> u32 {
        let sizes = Reg::<u32, Dblac::Register>::new(self.regs[DBLAC / 4]);
        descriptor_stride(sizes.read(Dblac::TX_DESCRIPTOR_SIZE))
    }

    fn rx_stride(&self) -> u32 {
        let sizes = Reg::<u32, Dblac::Register>::new(self.regs[DBLAC / 4]);
        descriptor_stride(sizes.read(Dblac::RX_DESCRIPTOR_SIZE))
    }

    /// When the next timer or poll needs a tick, so an idle CPU does not sleep past it.
    pub fn next_event_ns(&self) -> Option<u64> {
        if self.held || self.clock_stopped {
            return None;
        }
        let mut next = self.tx_mit.deadline.unwrap_or(u64::MAX);
        next = next.min(self.rx_mit.deadline.unwrap_or(u64::MAX));
        if let Some(t) = self.next_tx_poll {
            next = next.min(t);
        }
        if let Some(t) = self.next_rx_poll {
            next = next.min(t);
        }
        if self.wire.is_some() && self.maccr().is_set(Maccr::RXMAC_EN) {
            next = next.min(self.next_wire_poll);
        }
        (next != u64::MAX).then_some(next)
    }

    /// Runs the engines: polls the wire, services poll demands and timers.
    pub fn tick(&mut self, mem: &mut DmaMem<'_>) {
        if self.held || self.clock_stopped {
            return;
        }
        let now = self.clock.now();
        if self.wire.is_some() && now >= self.next_wire_poll {
            self.next_wire_poll = now + WIRE_POLL_NS;
            self.poll_wire();
        }
        if self.next_tx_poll.is_some_and(|t| now >= t) {
            self.tx_demand |= self.maccr().is_set(Maccr::TXDMA_EN);
            self.schedule_poll(Dir::Tx, now);
        }
        if self.next_rx_poll.is_some_and(|t| now >= t) {
            self.rx_try = true;
            self.rx_stalled = false;
            self.schedule_poll(Dir::Rx, now);
        }
        if self.tx_demand || self.htx_demand {
            self.run_tx(mem);
        }
        if self.rx_try {
            self.run_rx(mem);
        }
        if self.tx_mit.deadline.is_some_and(|d| now >= d) {
            if self.tx_mit.pkts > 0 {
                self.raise(Interrupt::XPKT_ETH::SET);
            }
            self.tx_mit = Mitigation::default();
        }
        if self.rx_mit.deadline.is_some_and(|d| now >= d) {
            if self.rx_mit.pkts > 0 {
                self.raise(Interrupt::RPKT_BUF::SET);
            }
            self.rx_mit = Mitigation::default();
        }
        self.update_irq();
    }

    fn schedule_poll(&mut self, dir: Dir, now: u64) {
        let aptc = Reg::<u32, Aptc::Register>::new(self.regs[APTC / 4]);
        let (cnt, long_unit, slot) = match dir {
            Dir::Tx => (
                aptc.read(Aptc::TX_COUNT),
                aptc.is_set(Aptc::TX_LONG_UNIT),
                &mut self.next_tx_poll,
            ),
            Dir::Rx => (
                aptc.read(Aptc::RX_COUNT),
                aptc.is_set(Aptc::RX_LONG_UNIT),
                &mut self.next_rx_poll,
            ),
        };
        let cnt = u64::from(cnt);
        *slot = (cnt != 0).then(|| now + cycles_to_ns(cnt * timer_unit(long_unit)));
    }

    fn poll_wire(&mut self) {
        let up = self.link_now();
        self.sync_phy_link();
        if up != self.last_link {
            self.last_link = up;
            self.raise(Interrupt::PHYSTS_CHG::SET);
        }
        for _ in 0..16 {
            let Some(frame) = self.wire.as_mut().and_then(|w| w.poll_rx()) else {
                break;
            };
            self.receive(frame);
        }
    }

    // ---- receive -------------------------------------------------------------------

    fn address_matches(&self, dst: &[u8]) -> bool {
        let compare = |madr: u32, ladr: u32| {
            let want = [
                (madr >> 8) as u8,
                madr as u8,
                (ladr >> 24) as u8,
                (ladr >> 16) as u8,
                (ladr >> 8) as u8,
                ladr as u8,
            ];
            dst == want
        };
        let madr0 = self.regs[MADR0 / 4];
        if madr0 & (1 << 31) == 0 && compare(madr0, self.regs[LADR0 / 4]) {
            return true;
        }
        EXTRA_ADDRS.iter().any(|&(m, l)| {
            let madr = self.regs[m / 4];
            madr & (1 << 31) != 0 && compare(madr, self.regs[l / 4])
        })
    }

    /// `Some((broadcast, multicast))` when the destination address passes the filters.
    fn filter(&self, dst: &[u8]) -> Option<(bool, bool)> {
        let maccr = self.maccr();
        let broadcast = dst == [0xff; 6];
        let multicast = !broadcast && dst[0] & 1 != 0;
        let accepted = if maccr.is_set(Maccr::RX_ALL) {
            true
        } else if broadcast {
            maccr.is_set(Maccr::RX_BROADPKT)
                || maccr.is_set(Maccr::RX_MULTIPKT)
                || (maccr.is_set(Maccr::HT_EN) && self.regs[MAHT0 / 4] & 1 != 0)
        } else if multicast {
            maccr.is_set(Maccr::RX_MULTIPKT)
                || (maccr.is_set(Maccr::HT_EN) && {
                    let idx = hash_index(dst);
                    let table = if idx < 32 { MAHT0 } else { MAHT1 };
                    self.regs[table / 4] & (1 << (idx % 32)) != 0
                })
        } else {
            self.address_matches(dst)
        };
        accepted.then_some((broadcast, multicast))
    }

    /// A frame (without FCS) arrives at the RX MAC.
    fn receive(&mut self, frame: Vec<u8>) {
        let maccr = self.maccr();
        if !maccr.is_set(Maccr::RXMAC_EN) || frame.len() < 10 {
            return;
        }
        let Some((broadcast, multicast)) = self.filter(&frame[..6]) else {
            return;
        };
        let tagged = EthHdr::ref_from_prefix(&frame)
            .is_ok_and(|(eth, _)| eth.ethertype.get() == ETH_P_8021Q);
        let with_fcs = frame.len() + 4;
        let runt = with_fcs < if tagged { 68 } else { 64 };
        if runt && !maccr.is_set(Maccr::RX_RUNT) {
            self.record_status(Macsr::RUNT::SET);
            return;
        }
        let limit = if maccr.is_set(Maccr::JUMBO_LF) {
            2044
        } else {
            1518
        };
        let too_long = with_fcs > limit + if tagged { 4 } else { 0 };
        if self.fifo_bytes + frame.len() > RX_FIFO_BYTES {
            self.raise(Interrupt::RPKT_LOST::SET);
            self.record_status(Macsr::RPKT_LOST::SET);
            return;
        }
        self.fifo_bytes += frame.len();
        self.regs[RXCNT_PKT_IN / 4] = self.regs[RXCNT_PKT_IN / 4].wrapping_add(1);
        self.raise(Interrupt::RPKT_FIFO::SET);
        self.fifo.push_back(RxFrame {
            data: frame,
            broadcast,
            multicast,
            runt,
            too_long,
        });
        self.rx_try = true;
    }

    /// Frame as the RX DMA stores it: VLAN tag moved into the descriptor when
    /// `REMOVE VLAN` is set, FCS appended, checksum status computed.
    fn build_rx(&self, f: &RxFrame) -> RxBuilt {
        let mut data = f.data.clone();
        let mut d1 = Reg::<u32, RxDes1::Register>::default();
        if self.maccr().is_set(Maccr::RM_VLAN)
            && data.len() >= 18
            && let Ok((tag, _)) = VlanTag::ref_from_prefix(&data[12..])
            && tag.tpid.get() == ETH_P_8021Q
        {
            d1.modify(RxDes1::VLAN_AVA::SET + RxDes1::VLAN_TAG.val(tag.tci.get().into()));
            data.drain(12..16);
        }
        let ethertype = EthHdr::ref_from_prefix(&data).map_or(0, |(eth, _)| eth.ethertype.get());
        let mut d0 = Reg::<u32, RxDes0::Register>::default();
        d0.write(
            RxDes0::BROADCAST.val(f.broadcast.into())
                + RxDes0::MULTICAST.val(f.multicast.into())
                + RxDes0::RUNT.val(f.runt.into())
                + RxDes0::FTL.val(f.too_long.into()),
        );
        if ethertype != 0 && ethertype <= 1500 {
            d1.modify(RxDes1::LLC::SET);
        }
        if ethertype == ETH_P_IPV6 {
            d1.modify(RxDes1::IPV6::SET);
        }
        if ethertype == ETH_TYPE_IPV4 {
            set_rx_ip_status(&data, &mut d0, &mut d1);
        }
        let d2 = u32::from(ethertype);
        let fcs = crc32(&data).to_le_bytes();
        data.extend_from_slice(&fcs);
        RxBuilt {
            data,
            desc0: d0,
            desc1: d1,
            desc2: d2,
        }
    }

    fn next_rx(&self, ptr: u32, d0: Reg<u32, RxDes0::Register>) -> u32 {
        if d0.is_set(RxDes0::EDORR) {
            self.regs[RXR_BADR / 4]
        } else {
            ptr.wrapping_add(self.rx_stride())
        }
    }

    fn run_rx(&mut self, mem: &mut DmaMem<'_>) {
        if !self.maccr().is_set(Maccr::RXDMA_EN) {
            self.rx_try = false;
            return;
        }
        if !self.fifo.is_empty() && !self.ring_reachable(RXR_BADR_WIDE) {
            self.raise(Interrupt::AHB_ERR::SET);
            self.rx_try = false;
            return;
        }
        let rbsr = ((self.regs[RBSR / 4] & 0x3fff) as usize).max(1);
        while !self.fifo.is_empty() {
            // Compute the on-ring frame size (accounting for optional VLAN strip + FCS)
            // before cloning and running CRC-32 so stalled rings do not pay that cost.
            let raw_len = self.fifo[0].data.len();
            let stripped = self.maccr().is_set(Maccr::RM_VLAN)
                && raw_len >= 18
                && EthHdr::ref_from_prefix(&self.fifo[0].data)
                    .is_ok_and(|(eth, _)| eth.ethertype.get() == ETH_P_8021Q);
            let on_ring_len = raw_len - if stripped { 4 } else { 0 } + 4;
            let needed = on_ring_len.div_ceil(rbsr);

            // All descriptors the frame needs must belong to the MAC and be distinct
            // (a ring shorter than `needed` cannot hold the frame without overwriting).
            let mut ptr = self.rx_ptr;
            let mut free = true;
            for step in 0..needed {
                if step > 0 && ptr == self.rx_ptr {
                    free = false;
                    break;
                }
                match mem.read_u32(ptr).map(Reg::<u32, RxDes0::Register>::new) {
                    None => {
                        self.raise(Interrupt::AHB_ERR::SET);
                        self.rx_try = false;
                        return;
                    }
                    Some(d0) if d0.is_set(RxDes0::RDY) => {
                        free = false;
                        break;
                    }
                    Some(d0) => ptr = self.next_rx(ptr, d0),
                }
            }
            if !free {
                if !self.rx_stalled {
                    self.rx_stalled = true;
                    self.raise(Interrupt::NO_RXBUF::SET);
                }
                self.rx_try = false;
                return;
            }

            let built = self.build_rx(&self.fifo[0]);
            let total = built.data.len();
            for (i, chunk) in built.data.chunks(rbsr).enumerate() {
                let ptr = self.rx_ptr;
                let (d0, high, buf) = mem.read_desc(ptr).map_or((0, 0, 0), |d| {
                    (d.d0.get(), d.d2.get() & DES2_BUFFER_HIGH, d.d3.get())
                });
                let reachable = self.buffer_reachable(high);
                match mem.region(buf, chunk.len()).filter(|_| reachable) {
                    Some(dst) => dst.copy_from_slice(chunk),
                    None => {
                        self.raise(Interrupt::AHB_ERR::SET);
                        self.rx_try = false;
                        return;
                    }
                }
                let first = i == 0;
                let last = (i + 1) * rbsr >= total;
                let d0 = Reg::<u32, RxDes0::Register>::new(d0);
                let mut new0 = if first { built.desc0 } else { Reg::default() };
                new0.modify(
                    RxDes0::EDORR.val(d0.read(RxDes0::EDORR))
                        + RxDes0::RDY::SET
                        + RxDes0::FRS.val(first.into())
                        + RxDes0::LRS.val(last.into())
                        + RxDes0::LENGTH.val(chunk.len() as u32),
                );
                if first
                    && (!mem.write_u32(ptr.wrapping_add(4), built.desc1.get())
                        || !mem.write_u32(ptr.wrapping_add(8), built.desc2 | high))
                {
                    self.raise(Interrupt::AHB_ERR::SET);
                    self.rx_try = false;
                    return;
                }
                if !mem.write_u32(ptr, new0.get()) {
                    self.raise(Interrupt::AHB_ERR::SET);
                    self.rx_try = false;
                    return;
                }
                self.rx_ptr = self.next_rx(ptr, d0);
            }

            let f = self.fifo.pop_front().unwrap();
            self.fifo_bytes -= f.data.len();
            self.rx_stalled = false;
            let r = &mut self.regs;
            r[RXCNT_PKT_WR / 4] = r[RXCNT_PKT_WR / 4].wrapping_add(1);
            self.record_status(
                Macsr::RPKT_SAVE::SET
                    + Macsr::BROADCAST.val(f.broadcast.into())
                    + Macsr::MULTICAST.val(f.multicast.into())
                    + Macsr::RUNT.val(f.runt.into())
                    + Macsr::FTL.val(f.too_long.into()),
            );
            self.mitigate(Dir::Rx, true);
        }
        self.rx_try = false;
    }

    /// ITC interrupt mitigation. `gate` is TXIC for transmit and true for receive.
    fn mitigate(&mut self, dir: Dir, gate: bool) {
        let itc = Reg::<u32, Itc::Register>::new(self.regs[ITC / 4]);
        let (long_unit, thr, cnt, bit, m) = match dir {
            Dir::Tx => (
                itc.is_set(Itc::TX_LONG_UNIT),
                itc.read(Itc::TX_THRESHOLD),
                itc.read(Itc::TX_COUNT),
                Interrupt::XPKT_ETH::SET,
                &mut self.tx_mit,
            ),
            Dir::Rx => (
                itc.is_set(Itc::RX_LONG_UNIT),
                itc.read(Itc::RX_THRESHOLD),
                itc.read(Itc::RX_COUNT),
                Interrupt::RPKT_BUF::SET,
                &mut self.rx_mit,
            ),
        };
        let now = self.clock.now();
        m.pkts += 1;
        let fire = if thr != 0 {
            m.pkts >= thr
        } else {
            cnt == 0 && gate
        };
        if fire {
            *m = Mitigation::default();
            self.raise(bit);
        } else if cnt != 0 && m.deadline.is_none() {
            m.deadline = Some(now + cycles_to_ns(u64::from(cnt) * timer_unit(long_unit)));
        } else if thr == 0 && cnt == 0 {
            m.pkts = 0;
        }
    }

    // ---- transmit ------------------------------------------------------------------

    fn run_tx(&mut self, mem: &mut DmaMem<'_>) {
        let maccr = self.maccr();
        let running = maccr.matches_all(Maccr::TXDMA_EN::SET + Maccr::TXMAC_EN::SET);
        let mut budget = TX_FRAMES_PER_TICK;
        // High-priority ring goes first so normal traffic cannot starve it.
        for ring in [TxRing::High, TxRing::Normal] {
            let hp = ring == TxRing::High;
            let demand = match ring {
                TxRing::High => self.htx_demand,
                TxRing::Normal => self.tx_demand,
            };
            if !demand {
                continue;
            }
            if !running || (hp && !maccr.is_set(Maccr::HPTXR_EN)) {
                self.set_tx_demand(ring, false);
                continue;
            }
            let wide = if hp { HPTXR_BADR_WIDE } else { TXR_BADR_WIDE };
            if !self.ring_reachable(wide) {
                self.raise(Interrupt::AHB_ERR::SET);
                self.set_tx_demand(ring, false);
                continue;
            }
            let base = self.regs[if hp { HPTXR_BADR } else { NPTXR_BADR } / 4];
            let stride = self.tx_stride();
            loop {
                if budget == 0 {
                    return;
                }
                let ptr = match ring {
                    TxRing::High => self.htx_ptr,
                    TxRing::Normal => self.tx_ptr,
                };
                let Some(desc) = mem.read_desc(ptr) else {
                    self.raise(Interrupt::AHB_ERR::SET);
                    self.set_tx_demand(ring, false);
                    break;
                };
                let d0 = Reg::<u32, TxDes0::Register>::new(desc.d0.get());
                if !d0.is_set(TxDes0::OWN) {
                    self.raise(if hp {
                        Interrupt::NO_HPTXBUF::SET
                    } else {
                        Interrupt::NO_NPTXBUF::SET
                    });
                    self.set_tx_demand(ring, false);
                    break;
                }
                let d1 = Reg::new(desc.d1.get());
                let buf = desc.d3.get();
                let reachable = self.buffer_reachable(desc.d2.get());
                let (frame_buf, first_desc) = match ring {
                    TxRing::High => (&mut self.htx_frame, &mut self.htx_first),
                    TxRing::Normal => (&mut self.tx_frame, &mut self.tx_first),
                };
                if d0.is_set(TxDes0::FTS) {
                    frame_buf.clear();
                    *first_desc = TxFirst { d0, d1 };
                }
                let len = d0.read(TxDes0::SIZE) as usize;
                match mem.region(buf, len).filter(|_| reachable) {
                    Some(src) => frame_buf.extend_from_slice(src),
                    None => {
                        self.raise(Interrupt::AHB_ERR::SET);
                        self.set_tx_demand(ring, false);
                        break;
                    }
                }
                let mut released = d0;
                released.modify(TxDes0::OWN::CLEAR);
                if !mem.write_u32(ptr, released.get()) {
                    self.raise(Interrupt::AHB_ERR::SET);
                    self.set_tx_demand(ring, false);
                    break;
                }
                let next = if d0.is_set(TxDes0::EDOTR) {
                    base
                } else {
                    ptr.wrapping_add(stride)
                };
                match ring {
                    TxRing::High => self.htx_ptr = next,
                    TxRing::Normal => self.tx_ptr = next,
                }
                if d0.is_set(TxDes0::LTS) {
                    self.finish_tx(ring);
                    budget -= 1;
                }
            }
        }
    }

    fn set_tx_demand(&mut self, ring: TxRing, on: bool) {
        match ring {
            TxRing::High => self.htx_demand = on,
            TxRing::Normal => self.tx_demand = on,
        }
    }

    fn finish_tx(&mut self, ring: TxRing) {
        let (TxFirst { d0, d1 }, mut frame) = match ring {
            TxRing::High => (self.htx_first, std::mem::take(&mut self.htx_frame)),
            TxRing::Normal => (self.tx_first, std::mem::take(&mut self.tx_frame)),
        };
        let maccr = self.maccr();
        if d1.is_set(TxDes1::INS_VLAN) && frame.len() >= 12 {
            let tag = VlanTag {
                tpid: BeU16::new(ETH_P_8021Q),
                tci: BeU16::new(d1.read(TxDes1::VLAN_TAG) as u16),
            };
            frame.splice(12..12, tag.as_bytes().iter().copied());
        }
        let (ip, udp, tcp) = (
            d1.is_set(TxDes1::IPCS),
            d1.is_set(TxDes1::UDPCS),
            d1.is_set(TxDes1::TCPCS),
        );
        if ip || udp || tcp {
            tx_checksum_offload(&mut frame, ip, udp, tcp);
        }
        if d0.is_set(TxDes0::CRC_ERR) && maccr.is_set(Maccr::DISCARD_CRCERR) {
            return;
        }
        if maccr.is_set(Maccr::CRC_APD) {
            if frame.len() < MIN_FRAME {
                frame.resize(MIN_FRAME, 0);
            }
        } else if frame.len() > 4 {
            // Software supplied the FCS; the wire carries frames without it.
            frame.truncate(frame.len() - 4);
        }
        let r = &mut self.regs;
        r[TXCNT_PKT_OUT / 4] = r[TXCNT_PKT_OUT / 4].wrapping_add(1);
        self.record_status(Macsr::TPKT_OK::SET);
        let fear = Reg::<u32, Fear::Register>::new(self.regs[FEAR / 4]);
        if fear.is_set(Fear::LOOPBACK) {
            self.receive(frame);
        } else if let Some(w) = &mut self.wire
            && w.link_up()
        {
            w.on_tx(&frame);
        }
        if d1.is_set(TxDes1::TX2FIC) {
            self.raise(Interrupt::XPKT_FIFO::SET);
        }
        self.mitigate(Dir::Tx, d1.is_set(TxDes1::TXIC));
    }

    // ---- MDIO ----------------------------------------------------------------------

    fn phy_read(&mut self, addr: u8, reg: u8) -> u16 {
        let up = self.link_now();
        match self.phy.as_ref().map(|phy| phy.borrow_mut()) {
            Some(mut p) if p.addr() == addr => {
                p.set_link(up);
                p.read(reg)
            }
            // Nobody drives MDIO: it reads as pulled high.
            _ => 0xffff,
        }
    }

    fn phy_write(&mut self, addr: u8, reg: u8, value: u16) {
        let up = self.link_now();
        if let Some(mut p) = self.phy.as_ref().map(|phy| phy.borrow_mut())
            && p.addr() == addr
        {
            p.set_link(up);
            p.write(reg, value);
        }
    }

    /// Runs the MDIO transaction a write to `PHYCR` started. Transactions complete
    /// at once, so the busy bits read back clear.
    fn mdio_access(&mut self) {
        let fear = Reg::<u32, Fear::Register>::new(self.regs[FEAR / 4]);
        let mut data = Reg::<u32, PhyData::Register>::new(self.regs[PHYDATA / 4]);
        if fear.is_set(Fear::NEW_MDIO) {
            let mut phycr = Reg::<u32, PhycrNew::Register>::new(self.regs[PHYCR / 4]);
            if !phycr.is_set(PhycrNew::BUSY) {
                return;
            }
            let phy = phycr.read(PhycrNew::PHY) as u8;
            let register = phycr.read(PhycrNew::REGISTER) as u8;
            let clause22 = phycr.matches_all(PhycrNew::START::Clause22);
            match phycr.read(PhycrNew::OPERATION) {
                1 if clause22 => {
                    self.phy_write(phy, register, phycr.read(PhycrNew::WRITE_DATA) as u16);
                }
                2 if clause22 => {
                    data.modify(PhyData::LOW.val(self.phy_read(phy, register).into()));
                }
                // No clause 45 devices on the bus.
                2 | 3 if !clause22 => data.modify(PhyData::LOW.val(0xffff)),
                _ => {}
            }
            phycr.modify(PhycrNew::BUSY::CLEAR);
            self.regs[PHYCR / 4] = phycr.get();
        } else {
            let mut phycr = Reg::<u32, PhycrOld::Register>::new(self.regs[PHYCR / 4]);
            let phy = phycr.read(PhycrOld::PHY) as u8;
            let register = phycr.read(PhycrOld::REGISTER) as u8;
            if phycr.is_set(PhycrOld::WRITE) {
                self.phy_write(phy, register, data.read(PhyData::LOW) as u16);
            }
            if phycr.is_set(PhycrOld::READ) {
                data.modify(PhyData::HIGH.val(self.phy_read(phy, register).into()));
            }
            phycr.modify(PhycrOld::READ::CLEAR + PhycrOld::WRITE::CLEAR);
            self.regs[PHYCR / 4] = phycr.get();
        }
        self.regs[PHYDATA / 4] = data.get();
    }

    // ---- registers -----------------------------------------------------------------

    fn read_reg(&self, off: usize) -> u32 {
        match off {
            NPTXR_PTR => self.tx_ptr,
            RXR_PTR => self.rx_ptr,
            HPTXR_PTR => self.htx_ptr,
            NPTXPD | RXPD | HPTXPD | DMAFIFOS => 0,
            _ if let Some(high) = self.high_base(off) => *high,
            _ => self.regs.get(off / 4).copied().unwrap_or(0),
        }
    }

    fn write_reg(&mut self, off: usize, v: u32) {
        let now = self.clock.now();
        match off {
            ISR => self.regs[ISR / 4] &= !(v & INT_MASK),
            _ if self.high_base(off).is_some() => {
                self.high_bases[(off - TXR_BADR_WIDE) / 8] = v;
            }
            IER => self.regs[IER / 4] = v & INT_MASK,
            MADR0 => self.regs[MADR0 / 4] = v & 0x8000_ffff,
            _ if EXTRA_ADDRS.iter().any(|&(m, _)| m == off) => {
                self.regs[off / 4] = v & 0x8000_ffff;
            }
            NPTXPD => {
                if self.maccr().is_set(Maccr::TXDMA_EN) {
                    self.tx_demand = true;
                }
            }
            HPTXPD => {
                if self.maccr().is_set(Maccr::TXDMA_EN) {
                    self.htx_demand = true;
                }
            }
            RXPD => {
                if self.maccr().is_set(Maccr::RXDMA_EN) {
                    self.rx_try = true;
                    self.rx_stalled = false;
                }
            }
            // The datasheet says [29:4], but AST2500 DRAM sits at 0x8000_0000 and
            // drivers program the full bus address, so all of [31:4] is kept.
            NPTXR_BADR => {
                self.regs[off / 4] = v & !0xf;
                self.tx_ptr = v & !0xf;
            }
            HPTXR_BADR => {
                self.regs[off / 4] = v & !0xf;
                self.htx_ptr = v & !0xf;
            }
            RXR_BADR => {
                self.regs[off / 4] = v & !0xf;
                self.rx_ptr = v & !0xf;
            }
            ITC => self.regs[ITC / 4] = v & 0xffff,
            APTC => {
                self.regs[APTC / 4] = v & 0x1f1f;
                self.schedule_poll(Dir::Tx, now);
                self.schedule_poll(Dir::Rx, now);
            }
            DBLAC => self.regs[DBLAC / 4] = v & 0x00ff_ff00,
            // AST2500 v1.6 marks MAC40[31:30] read-only; keep them writable here so
            // software/tests can select the new MDIO layout and internal loopback.
            FEAR => {
                self.regs[FEAR / 4] =
                    0x100 | (v & (Fear::NEW_MDIO::SET.value | Fear::LOOPBACK::SET.value))
            }
            RBSR => self.regs[RBSR / 4] = v & 0x3fff,
            MACCR => {
                if Reg::<u32, Maccr::Register>::new(v).is_set(Maccr::SW_RST) {
                    self.software_reset();
                } else {
                    let old = self.maccr();
                    self.regs[MACCR / 4] = v & MACCR_WRITABLE;
                    let new = self.maccr();
                    if old.is_set(Maccr::TXDMA_EN) && !new.is_set(Maccr::TXDMA_EN) {
                        self.tx_demand = false;
                        self.htx_demand = false;
                    }
                    if !old.is_set(Maccr::RXDMA_EN) && new.is_set(Maccr::RXDMA_EN) {
                        self.rx_try = true;
                    }
                }
            }
            MACSR => self.regs[MACSR / 4] &= !(v & 0xfff),
            PHYCR => {
                self.regs[PHYCR / 4] = v;
                self.mdio_access();
            }
            PHYDATA => self.regs[PHYDATA / 4] = v,
            WOLSR => self.regs[WOLSR / 4] &= !(v & 7),
            0x3c | 0x90..=0x9c | 0xa0..=0xc8 => {}
            _ => {
                if let Some(r) = self.regs.get_mut(off / 4) {
                    *r = v;
                }
            }
        }
        self.update_irq();
    }

    // ---- snapshot ------------------------------------------------------------------

    pub(crate) fn save_state(&self, out: &mut Vec<u8>) {
        for r in &self.regs {
            out.extend_from_slice(&r.to_le_bytes());
        }
        for p in [self.tx_ptr, self.htx_ptr, self.rx_ptr] {
            out.extend_from_slice(&p.to_le_bytes());
        }
        out.push(u8::from(self.tx_demand));
        out.push(u8::from(self.htx_demand));
        out.push(u8::from(self.rx_try));
        out.push(u8::from(self.rx_stalled));
        out.extend_from_slice(&self.tx_first.d0.get().to_le_bytes());
        out.extend_from_slice(&self.tx_first.d1.get().to_le_bytes());
        out.extend_from_slice(&(self.tx_frame.len() as u32).to_le_bytes());
        out.extend_from_slice(&self.tx_frame);
        for m in [&self.tx_mit, &self.rx_mit] {
            out.extend_from_slice(&m.pkts.to_le_bytes());
            match m.deadline {
                Some(d) => {
                    out.push(1);
                    out.extend_from_slice(&d.to_le_bytes());
                }
                None => out.push(0),
            }
        }
        match &self.phy {
            Some(p) => {
                out.push(1);
                p.borrow().save_state(out);
            }
            None => out.push(0),
        }
    }

    /// Saves high-priority TX ring assembly state (snapshot V7+).
    pub(crate) fn save_hp_tx(&self, out: &mut Vec<u8>) {
        crate::snapshot::w32(out, self.htx_first.d0.get());
        crate::snapshot::w32(out, self.htx_first.d1.get());
        crate::snapshot::w32(out, u32::try_from(self.htx_frame.len()).unwrap_or(0));
        out.extend_from_slice(&self.htx_frame);
    }

    /// Restores high-priority TX ring assembly state (snapshot V7+).
    pub(crate) fn load_hp_tx(&mut self, d: &mut &[u8]) -> Result<(), String> {
        let r32 = crate::snapshot::r32;
        self.htx_first = TxFirst {
            d0: Reg::new(r32(d)?),
            d1: Reg::new(r32(d)?),
        };
        let len = usize::try_from(r32(d)?).map_err(|_| "HP TX frame length overflow")?;
        if d.len() < len {
            return Err("truncated MAC htx_frame in snapshot".into());
        }
        self.htx_frame = d[..len].to_vec();
        *d = &d[len..];
        Ok(())
    }

    pub(crate) fn load_state(&mut self, d: &mut &[u8]) -> Result<(), String> {
        const FIXED: usize = REG_WORDS * 4 + 12 + 4;
        if d.len() < FIXED {
            return Err("truncated MAC state in snapshot".into());
        }
        for (i, r) in self.regs.iter_mut().enumerate() {
            *r = u32::from_le_bytes(d[4 * i..4 * i + 4].try_into().unwrap());
        }
        let mut o = REG_WORDS * 4;
        let word = |o: &mut usize| {
            let v = u32::from_le_bytes(d[*o..*o + 4].try_into().unwrap());
            *o += 4;
            v
        };
        self.tx_ptr = word(&mut o);
        self.htx_ptr = word(&mut o);
        self.rx_ptr = word(&mut o);
        self.tx_demand = d[o] != 0;
        self.htx_demand = d[o + 1] != 0;
        self.rx_try = d[o + 2] != 0;
        self.rx_stalled = d[o + 3] != 0;
        *d = &d[o + 4..];
        let r32 = crate::snapshot::r32;
        self.tx_first = TxFirst {
            d0: Reg::new(r32(d)?),
            d1: Reg::new(r32(d)?),
        };
        let tx_len = r32(d)? as usize;
        if d.len() < tx_len {
            return Err("truncated MAC tx_frame in snapshot".into());
        }
        self.tx_frame = d[..tx_len].to_vec();
        *d = &d[tx_len..];
        for m in [&mut self.tx_mit, &mut self.rx_mit] {
            m.pkts = r32(d)?;
            if d.is_empty() {
                return Err("truncated MAC mitigation state in snapshot".into());
            }
            let has_deadline = d[0] != 0;
            *d = &d[1..];
            m.deadline = if has_deadline {
                if d.len() < 8 {
                    return Err("truncated MAC mitigation deadline in snapshot".into());
                }
                let val = u64::from_le_bytes(d[..8].try_into().unwrap());
                *d = &d[8..];
                Some(val)
            } else {
                None
            };
        }
        if d.is_empty() {
            return Err("truncated MAC PHY flag in snapshot".into());
        }
        let has_phy = d[0] != 0;
        *d = &d[1..];
        if has_phy {
            match &self.phy {
                Some(p) => p.borrow_mut().load_state(d)?,
                None => return Err("snapshot contains PHY state for MAC without a PHY".into()),
            }
        }
        self.fifo.clear();
        self.fifo_bytes = 0;
        self.htx_frame.clear();
        self.htx_first = TxFirst::default();
        let now = self.clock.now();
        self.schedule_poll(Dir::Tx, now);
        self.schedule_poll(Dir::Rx, now);
        self.sync_phy_link();
        self.last_link = self.link_now();
        self.update_irq();
        Ok(())
    }
}

impl Device for Ftgmac100 {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let off = self.narrow_base((offset & !3) as usize);
        let shift = (offset & 3) * 8;
        u64::from(self.read_reg(off)) >> shift & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if self.held {
            return;
        }
        let off = self.narrow_base((offset & !3) as usize);
        let shift = (offset & 3) * 8;
        let mut v = ((value & width.mask()) << shift) as u32;
        if width != Width::B4 {
            // Write-1-to-clear and trigger registers take the written bytes alone;
            // MACCR only acts as a trigger when SW_RST is set, otherwise untouched
            // bytes must be preserved.
            let trigger = matches!(off, ISR | MACSR | WOLSR | NPTXPD | RXPD | HPTXPD)
                || (off == MACCR && Reg::<u32, Maccr::Register>::new(v).is_set(Maccr::SW_RST));
            if !trigger {
                let keep = !((width.mask() as u32) << shift);
                v |= self.read_reg(off) & keep;
            }
        }
        self.write_reg(off, v);
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match (offset & !3) as usize {
            ISR => "isr",
            IER => "ier",
            MADR0 => "madr0",
            LADR0 => "ladr0",
            MAHT0 => "maht0",
            MAHT1 => "maht1",
            NPTXPD => "nptxpd",
            RXPD => "rxpd",
            NPTXR_BADR => "nptxr_badr",
            RXR_BADR => "rxr_badr",
            HPTXPD => "hptxpd",
            HPTXR_BADR => "hptxr_badr",
            ITC => "itc",
            APTC => "aptc",
            DBLAC => "dblac",
            FEAR => "fear",
            TPAFCR => "tpafcr",
            RBSR => "rbsr",
            MACCR => "maccr",
            MACSR => "macsr",
            PHYCR => "phycr",
            PHYDATA => "phydata",
            FCR => "fcr",
            NPTXR_PTR => "nptxr_ptr",
            RXR_PTR => "rxr_ptr",
            TXCNT_PKT_OUT => "txcnt_pkt_out",
            RXCNT_PKT_IN => "rxcnt_pkt_in",
            RXCNT_PKT_WR => "rxcnt_pkt_wr",
            _ => return None,
        };
        Some(name.into())
    }

    fn reset(&mut self) {
        self.reset_regs();
        self.reset_engine();
        self.held = false;
        self.clock_stopped = false;
        self.sync_phy_link();
        self.last_link = self.link_now();
        self.update_irq();
    }
}

// ---- helpers ---------------------------------------------------------------------

const fn crc_table() -> [u32; 256] {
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

static CRC_TABLE: [u32; 256] = crc_table();

/// IEEE 802.3 CRC-32, the frame check sequence.
fn crc32(data: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in data {
        c = CRC_TABLE[((c ^ u32::from(b)) & 0xff) as usize] ^ (c >> 8);
    }
    !c
}

/// Multicast hash table slot: IEEE 802.3 CRC-32 without final inversion,
/// bits 7:2 inverted (AST2500/FTGMAC100 multicast hash filter).
fn hash_index(addr: &[u8]) -> u32 {
    let crc_le = !crc32(addr);
    !(crc_le >> 2) & 0x3f
}

/// Frame offsets of an IPv4 packet inside an Ethernet frame (with optional 802.1Q tag).
fn ipv4_layout(frame: &[u8]) -> Option<Ipv4Layout> {
    let (eth, mut rest) = EthHdr::ref_from_prefix(frame).ok()?;
    let mut ethertype = eth.ethertype.get();
    let mut ip = size_of::<EthHdr>();
    if ethertype == ETH_P_8021Q {
        let (vlan, after_vlan) = VlanTail::read_from_prefix(rest).ok()?;
        ethertype = vlan.ethertype.get();
        ip += size_of::<VlanTail>();
        rest = after_vlan;
    }
    if ethertype != ETH_TYPE_IPV4 {
        return None;
    }
    let (hdr, _) = Ipv4Hdr::read_from_prefix(rest).ok()?;
    let ihl = usize::from(hdr.ver_ihl & 0xf) * 4;
    if hdr.ver_ihl >> 4 != 4 || ihl < size_of::<Ipv4Hdr>() || rest.len() < ihl {
        return None;
    }
    let end = (ip + usize::from(hdr.total_len.get())).min(frame.len());
    if end < ip + ihl {
        return None;
    }
    Some(Ipv4Layout {
        ip,
        ihl,
        end,
        proto: hdr.proto,
        fragmented: hdr.flags_frag.get() & 0x3fff != 0,
    })
}

fn l4_pseudo_sum(frame: &[u8], ip: usize, proto: u8, l4_len: usize) -> u32 {
    let sum = ones_sum(&frame[ip + 12..ip + 20], 0);
    sum + u32::from(proto) + l4_len as u32
}

/// IP header, TCP and UDP checksums for the frames the descriptor flags.
fn tx_checksum_offload(frame: &mut [u8], ip_cs: bool, udp_cs: bool, tcp_cs: bool) {
    let Some(Ipv4Layout {
        ip,
        ihl,
        end,
        proto,
        fragmented,
    }) = ipv4_layout(frame)
    else {
        return;
    };
    if ip_cs {
        frame[ip + 10..ip + 12].fill(0);
        let c = !fold(ones_sum(&frame[ip..ip + ihl], 0));
        frame[ip + 10..ip + 12].copy_from_slice(&c.to_be_bytes());
    }
    if fragmented {
        return;
    }
    let l4 = ip + ihl;
    let field = match proto {
        6 if tcp_cs && end >= l4 + 18 => l4 + 16,
        17 if udp_cs && end >= l4 + 8 => l4 + 6,
        _ => return,
    };
    frame[field..field + 2].fill(0);
    let sum = ones_sum(&frame[l4..end], l4_pseudo_sum(frame, ip, proto, end - l4));
    let mut c = !fold(sum);
    if proto == 17 && c == 0 {
        c = 0xffff;
    }
    frame[field..field + 2].copy_from_slice(&c.to_be_bytes());
}

/// Sets the descriptor bits of a received IPv4 frame: protocol class and checksum failures.
fn set_rx_ip_status(
    frame: &[u8],
    d0: &mut Reg<u32, RxDes0::Register>,
    d1: &mut Reg<u32, RxDes1::Register>,
) {
    let Some(Ipv4Layout {
        ip,
        ihl,
        end,
        proto,
        fragmented,
    }) = ipv4_layout(frame)
    else {
        return;
    };
    d1.modify(RxDes1::PROTOCOL::Ip);
    if fold(ones_sum(&frame[ip..ip + ihl], 0)) != 0xffff {
        d1.modify(RxDes1::IPCS_FAIL::SET);
    }
    if fragmented {
        return;
    }
    d1.modify(RxDes1::DF::SET);
    let l4 = ip + ihl;
    let verify = || {
        let sum = ones_sum(&frame[l4..end], l4_pseudo_sum(frame, ip, proto, end - l4));
        fold(sum) == 0xffff
    };
    match proto {
        6 if end >= l4 + 18 => {
            d1.modify(RxDes1::PROTOCOL::Tcp);
            if !verify() {
                d1.modify(RxDes1::TCPCS_FAIL::SET);
            }
        }
        17 if end >= l4 + 8 => {
            d1.modify(RxDes1::PROTOCOL::Udp);
            if BeU16::read_from_prefix(&frame[l4 + 6..]).is_ok_and(|(cs, _)| cs.get() == 0) {
                d0.modify(RxDes0::UDP_OPT_CSUM::SET);
            } else if !verify() {
                d1.modify(RxDes1::UDPCS_FAIL::SET);
            }
        }
        _ => {}
    }
}

/// Clock cycles per count of the poll and mitigation timers.
fn timer_unit(long: bool) -> u64 {
    if long { 4096 } else { 256 }
}

fn descriptor_stride(units: u32) -> u32 {
    if units == 0 { 16 } else { units * 8 }
}

#[cfg(test)]
mod tests {
    use femu_net::QueueWire;

    use super::*;

    const RAM: u32 = 0x8000_0000;
    const SRAM: u32 = 0x1e72_0000;
    const TX_RING: u32 = RAM + 0x1000;
    const RX_RING: u32 = RAM + 0x2000;
    const TX_BUF: u32 = RAM + 0x4000;
    const RX_BUF: u32 = RAM + 0x8000;
    const MAC_ADDR: [u8; 6] = [0x02, 0x00, 0x00, 0x11, 0x22, 0x33];

    struct Rig {
        mac: Ftgmac100,
        clock: Clock,
        irq: Line,
        wire: QueueWire,
        ram: Vec<u8>,
        sram: Vec<u8>,
    }

    impl Rig {
        fn new() -> Self {
            let clock = Clock::new();
            let irq = Line::new();
            let wire = QueueWire::new();
            let mut mac = Ftgmac100::new(clock.clone(), irq.clone()).with_phy(Rtl8211e::new(0));
            mac.attach_wire(Box::new(wire.clone()));
            Self {
                mac,
                clock,
                irq,
                wire,
                ram: vec![0; 0x2_0000],
                sram: vec![0; 0x1000],
            }
        }

        fn w(&mut self, off: usize, v: u32) {
            self.mac.write(off as u64, Width::B4, u64::from(v));
        }

        fn r(&mut self, off: usize) -> u32 {
            self.mac.read(off as u64, Width::B4) as u32
        }

        fn tick(&mut self) {
            self.clock.advance(WIRE_POLL_NS * 2);
            let mut mem = DmaMem::new(RAM, &mut self.ram, SRAM, &mut self.sram);
            self.mac.tick(&mut mem);
        }

        fn put32(&mut self, addr: u32, v: u32) {
            let o = (addr - RAM) as usize;
            self.ram[o..o + 4].copy_from_slice(&v.to_le_bytes());
        }

        fn get32(&self, addr: u32) -> u32 {
            let o = (addr - RAM) as usize;
            u32::from_le_bytes(self.ram[o..o + 4].try_into().unwrap())
        }

        fn put(&mut self, addr: u32, data: &[u8]) {
            let o = (addr - RAM) as usize;
            self.ram[o..o + data.len()].copy_from_slice(data);
        }

        fn get(&self, addr: u32, len: usize) -> &[u8] {
            let o = (addr - RAM) as usize;
            &self.ram[o..o + len]
        }

        /// MAC address, rings of `tx` and `rx` descriptors and the usual enables.
        fn setup(&mut self, tx: u32, rx: u32) {
            self.w(MADR0, 0x0000_0200);
            self.w(LADR0, 0x0011_2233);
            for i in 0..tx {
                let last = if i == tx - 1 {
                    TxDes0::EDOTR::SET.value
                } else {
                    0
                };
                self.put32(TX_RING + i * 16, last);
            }
            for i in 0..rx {
                let last = if i == rx - 1 {
                    RxDes0::EDORR::SET.value
                } else {
                    0
                };
                self.put32(RX_RING + i * 16, last);
                self.put32(RX_RING + i * 16 + 12, RX_BUF + i * 0x800);
            }
            self.w(NPTXR_BADR, TX_RING);
            self.w(RXR_BADR, RX_RING);
            self.w(RBSR, 0x640);
            self.w(IER, 0x1fff);
            self.w(
                MACCR,
                Maccr::TXDMA_EN::SET.value
                    | Maccr::RXDMA_EN::SET.value
                    | Maccr::TXMAC_EN::SET.value
                    | Maccr::RXMAC_EN::SET.value
                    | Maccr::CRC_APD::SET.value
                    | Maccr::RX_BROADPKT::SET.value,
            );
        }

        fn queue_tx(&mut self, idx: u32, buf: u32, data: &[u8], flags: u32) {
            self.put(buf, data);
            let ring = TX_RING + idx * 16;
            let edotr = self.get32(ring) & TxDes0::EDOTR::SET.value;
            self.put32(ring + 12, buf);
            self.put32(ring + 4, 0);
            self.put32(
                ring,
                TxDes0::OWN::SET.value | edotr | flags | data.len() as u32,
            );
        }
    }

    fn eth(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
        let mut f = Vec::new();
        f.extend_from_slice(&dst);
        f.extend_from_slice(&src);
        f.extend_from_slice(&ethertype.to_be_bytes());
        f.extend_from_slice(payload);
        if f.len() < 60 {
            f.resize(60, 0);
        }
        f
    }

    const PEER: [u8; 6] = [0x52, 0x54, 0x00, 0x12, 0x34, 0x02];

    #[test]
    fn reset_values_and_software_reset() {
        let mut rig = Rig::new();
        assert_eq!(rig.r(DBLAC), 0x0002_2500);
        assert_eq!(rig.r(RBSR), 0x640);
        assert_eq!(rig.r(PHYCR), 0xf);
        assert_eq!(rig.r(FCR), 0x400);
        rig.w(MADR0, 0x1234);
        rig.w(
            MACCR,
            Maccr::GMAC_MODE::SET.value | Maccr::TXDMA_EN::SET.value | Maccr::CRC_APD::SET.value,
        );
        rig.w(IER, 0x11);
        rig.w(MACCR, Maccr::SW_RST::SET.value);
        // SW_RST self-clears; the speed bits survive, the rest is back to reset values.
        assert_eq!(rig.r(MACCR), Maccr::GMAC_MODE::SET.value);
        assert_eq!(rig.r(MADR0), 0);
        assert_eq!(rig.r(IER), 0);
    }

    #[test]
    fn narrow_writes_keep_the_other_bytes() {
        let mut rig = Rig::new();
        rig.w(LADR0, 0x1122_3344);
        rig.mac.write(LADR0 as u64 + 1, Width::B1, 0xaa);
        assert_eq!(rig.r(LADR0), 0x1122_aa44);
        assert_eq!(rig.mac.read(LADR0 as u64 + 2, Width::B2), 0x1122);
    }

    #[test]
    fn isr_is_write_one_to_clear_and_drives_the_irq() {
        let mut rig = Rig::new();
        rig.mac
            .raise(Interrupt::XPKT_ETH::SET + Interrupt::RPKT_BUF::SET);
        rig.w(IER, Interrupt::XPKT_ETH::SET.value);
        assert!(rig.irq.level());
        rig.w(ISR, Interrupt::RPKT_BUF::SET.value);
        assert_eq!(rig.r(ISR), Interrupt::XPKT_ETH::SET.value);
        assert!(rig.irq.level());
        rig.w(ISR, Interrupt::XPKT_ETH::SET.value);
        assert_eq!(rig.r(ISR), 0);
        assert!(!rig.irq.level());
        rig.w(IER, 0);
        rig.mac.raise(Interrupt::XPKT_ETH::SET);
        rig.w(IER, 0);
        assert!(!rig.irq.level());
    }

    #[test]
    fn old_mdio_interface_reads_and_writes_the_phy() {
        let mut rig = Rig::new();
        // PHYAD 0, REGAD 2, MIIRD.
        rig.w(PHYCR, (2 << 21) | (1 << 26) | 0xf);
        assert_eq!(rig.r(PHYCR) & (1 << 26), 0);
        assert_eq!(rig.r(PHYDATA) >> 16, 0x001c);
        rig.w(PHYCR, (3 << 21) | (1 << 26) | 0xf);
        assert_eq!(rig.r(PHYDATA) >> 16, 0xc915);
        // No PHY at address 1.
        rig.w(PHYCR, (1 << 16) | (2 << 21) | (1 << 26));
        assert_eq!(rig.r(PHYDATA) >> 16, 0xffff);
        // Write the advertisement register, read it back.
        rig.w(PHYDATA, 0x0141);
        rig.w(PHYCR, (4 << 21) | (1 << 27));
        assert_eq!(rig.r(PHYCR) & (1 << 27), 0);
        rig.w(PHYCR, (4 << 21) | (1 << 26));
        assert_eq!(rig.r(PHYDATA) >> 16, 0x0141);
    }

    #[test]
    fn new_mdio_interface_reads_and_writes_the_phy() {
        let mut rig = Rig::new();
        rig.w(FEAR, Fear::NEW_MDIO::SET.value);
        assert_eq!(rig.r(FEAR), 0x8000_0100);
        // FIRE, clause 22, read, PHYAD 0, REGAD 3.
        rig.w(PHYCR, (1 << 15) | (1 << 12) | (2 << 10) | 3);
        assert_eq!(rig.r(PHYCR) & (1 << 15), 0);
        assert_eq!(rig.r(PHYDATA) & 0xffff, 0xc915);
        // Write ANAR = 0x0101 at PHYAD 0.
        rig.w(
            PHYCR,
            (0x0101 << 16) | (1 << 15) | (1 << 12) | (1 << 10) | 4,
        );
        rig.w(PHYCR, (1 << 15) | (1 << 12) | (2 << 10) | 4);
        assert_eq!(rig.r(PHYDATA) & 0xffff, 0x0101);
        // Clause 45 reads find nothing.
        rig.w(PHYCR, (1 << 15) | (3 << 10));
        assert_eq!(rig.r(PHYDATA) & 0xffff, 0xffff);
    }

    #[test]
    fn mac_without_phy_reads_mdio_as_floating() {
        let mut mac = Ftgmac100::new(Clock::new(), Line::new());
        mac.write(PHYCR as u64, Width::B4, (2 << 21) | (1 << 26));
        assert_eq!(mac.read(PHYDATA as u64, Width::B4) >> 16, 0xffff);
    }

    #[test]
    fn phy_link_follows_the_wire() {
        let mut rig = Rig::new();
        let bmsr = |rig: &mut Rig| {
            rig.w(PHYCR, (1 << 21) | (1 << 26));
            rig.r(PHYDATA) >> 16
        };
        assert_eq!(bmsr(&mut rig) & 4, 4);
        rig.wire.set_link_up(false);
        assert_eq!(bmsr(&mut rig) & 4, 0);
        // A drop nobody read while it lasted stays latched until the next read.
        rig.wire.set_link_up(true);
        rig.tick();
        rig.wire.set_link_up(false);
        rig.tick();
        rig.wire.set_link_up(true);
        rig.tick();
        assert_eq!(bmsr(&mut rig) & 4, 0);
        assert_eq!(bmsr(&mut rig) & 4, 4);
        rig.w(PHYCR, (0x11 << 21) | (1 << 26));
        assert_eq!(rig.r(PHYDATA) >> 16, 0xbc00);
    }

    #[test]
    fn link_change_raises_physts_chg() {
        let mut rig = Rig::new();
        rig.wire.set_link_up(false);
        rig.tick();
        assert_eq!(
            rig.r(ISR) & Interrupt::PHYSTS_CHG::SET.value,
            Interrupt::PHYSTS_CHG::SET.value
        );
    }

    #[test]
    fn transmitted_frame_reaches_the_wire() {
        let mut rig = Rig::new();
        rig.setup(4, 4);
        let frame = eth([0xff; 6], MAC_ADDR, 0x0806, &[1, 2, 3, 4]);
        rig.queue_tx(
            0,
            TX_BUF,
            &frame,
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.put32(TX_RING + 4, TxDes1::TXIC::SET.value);
        rig.w(NPTXPD, 1);
        // Nothing moves until the engine runs.
        assert_eq!(rig.wire.tx_count(), 0);
        rig.tick();
        assert_eq!(rig.wire.pop_tx().as_deref(), Some(frame.as_slice()));
        assert_eq!(rig.get32(TX_RING) & TxDes0::OWN::SET.value, 0);
        assert_eq!(
            rig.r(ISR) & Interrupt::XPKT_ETH::SET.value,
            Interrupt::XPKT_ETH::SET.value
        );
        assert!(rig.irq.level());
        assert_eq!(rig.r(NPTXR_PTR), TX_RING + 16);
        assert_eq!(rig.r(TXCNT_PKT_OUT), 1);
        assert_eq!(
            rig.r(MACSR) & Macsr::TPKT_OK::SET.value,
            Macsr::TPKT_OK::SET.value
        );
        // The next descriptor is software's: the poll reports it.
        assert_eq!(
            rig.r(ISR) & Interrupt::NO_NPTXBUF::SET.value,
            Interrupt::NO_NPTXBUF::SET.value
        );
    }

    #[test]
    fn tx_ring_wraps_at_edotr() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        for round in 0..3u8 {
            for idx in 0..2u32 {
                let f = eth(PEER, MAC_ADDR, 0x0800, &[round, idx as u8]);
                rig.queue_tx(
                    idx,
                    TX_BUF + idx * 0x800,
                    &f,
                    TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
                );
            }
            rig.w(NPTXPD, 1);
            rig.tick();
            assert_eq!(rig.wire.tx_count(), 2, "round {round}");
            assert_eq!(rig.r(NPTXR_PTR), TX_RING, "wrapped back to the ring base");
            while rig.wire.pop_tx().is_some() {}
        }
    }

    #[test]
    fn multi_descriptor_frame_is_joined_and_padded() {
        let mut rig = Rig::new();
        rig.setup(4, 4);
        let head = [PEER, MAC_ADDR].concat();
        rig.queue_tx(0, TX_BUF, &head, TxDes0::FTS::SET.value);
        rig.queue_tx(
            1,
            TX_BUF + 0x100,
            &[0x08, 0x00, 0xaa],
            TxDes0::LTS::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.tick();
        let sent = rig.wire.pop_tx().unwrap();
        // CRC_APD pads to the 60 byte minimum.
        assert_eq!(sent.len(), 60);
        assert_eq!(
            &sent[..15],
            &[head.as_slice(), &[0x08, 0x00, 0xaa]].concat()[..]
        );
        assert_eq!(rig.wire.tx_count(), 0);
        assert_eq!(rig.get32(TX_RING + 16) & TxDes0::OWN::SET.value, 0);
    }

    #[test]
    fn software_supplied_fcs_is_not_sent_to_the_wire() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        rig.w(MACCR, rig.mac.maccr().get() & !Maccr::CRC_APD::SET.value);
        let mut f = eth(PEER, MAC_ADDR, 0x0800, &[7; 20]);
        let fcs = crc32(&f).to_le_bytes();
        f.extend_from_slice(&fcs);
        rig.queue_tx(
            0,
            TX_BUF,
            &f,
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(rig.wire.pop_tx().unwrap(), f[..f.len() - 4]);
    }

    #[test]
    fn transmit_needs_dma_mac_and_ownership() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        let f = eth(PEER, MAC_ADDR, 0x0800, &[1]);
        rig.queue_tx(
            0,
            TX_BUF,
            &f,
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.w(MACCR, rig.mac.maccr().get() & !Maccr::TXMAC_EN::SET.value);
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 0);
        assert_ne!(rig.get32(TX_RING) & TxDes0::OWN::SET.value, 0);
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::TXMAC_EN::SET.value);
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 1);
    }

    #[test]
    fn auto_poll_sends_without_a_demand() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        rig.w(APTC, 1 << 8);
        let f = eth(PEER, MAC_ADDR, 0x0800, &[1]);
        rig.queue_tx(
            0,
            TX_BUF,
            &f,
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 1);
    }

    #[test]
    fn high_priority_ring_needs_hptxr_en() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        let hp_ring = RAM + 0x3000;
        rig.put32(hp_ring, TxDes0::EDOTR::SET.value);
        rig.w(HPTXR_BADR, hp_ring);
        let f = eth(PEER, MAC_ADDR, 0x0800, &[9]);
        rig.put(TX_BUF, &f);
        rig.put32(hp_ring + 12, TX_BUF);
        rig.put32(
            hp_ring,
            TxDes0::OWN::SET.value
                | TxDes0::EDOTR::SET.value
                | TxDes0::FTS::SET.value
                | TxDes0::LTS::SET.value
                | f.len() as u32,
        );
        rig.w(HPTXPD, 1);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 0);
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::HPTXR_EN::SET.value);
        rig.w(HPTXPD, 1);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 1);
        assert_eq!(rig.r(HPTXR_PTR), hp_ring);
    }

    #[test]
    fn received_frame_lands_in_the_ring_with_an_interrupt() {
        let mut rig = Rig::new();
        rig.setup(2, 4);
        rig.w(ITC, 1 << 4);
        rig.w(RXPD, 1);
        let frame = eth(MAC_ADDR, PEER, 0x0806, &[0x11, 0x22, 0x33]);
        rig.wire.push_rx(frame.clone());
        rig.tick();

        let d0 = rig.get32(RX_RING);
        assert_ne!(d0 & RxDes0::RDY::SET.value, 0);
        assert_eq!(
            d0 & (RxDes0::FRS::SET.value | RxDes0::LRS::SET.value),
            RxDes0::FRS::SET.value | RxDes0::LRS::SET.value
        );
        // VDBC counts the appended FCS.
        assert_eq!(d0 & 0x3fff, frame.len() as u32 + 4);
        assert_eq!(rig.get32(RX_RING + 8), 0x0806);
        assert_eq!(rig.get(RX_BUF, frame.len()), frame.as_slice());
        assert_eq!(
            rig.get(RX_BUF + frame.len() as u32, 4),
            crc32(&frame).to_le_bytes()
        );
        assert_eq!(
            rig.r(ISR) & (Interrupt::RPKT_BUF::SET.value | Interrupt::RPKT_FIFO::SET.value),
            3
        );
        assert!(rig.irq.level());
        assert_eq!(rig.r(RXR_PTR), RX_RING + 16);
        assert_eq!(rig.r(RXCNT_PKT_WR), 1);
    }

    #[test]
    fn rx_ring_wraps_and_reports_exhaustion_once() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        rig.w(ITC, 1 << 4);
        let frame = |n: u8| eth(MAC_ADDR, PEER, 0x0800, &[n]);
        for n in 0..3 {
            rig.wire.push_rx(frame(n));
        }
        rig.tick();
        // Two descriptors filled, the third frame waits in the FIFO.
        assert_ne!(rig.get32(RX_RING) & RxDes0::RDY::SET.value, 0);
        assert_ne!(rig.get32(RX_RING + 16) & RxDes0::RDY::SET.value, 0);
        assert_eq!(
            rig.get32(RX_RING + 16) & RxDes0::EDORR::SET.value,
            RxDes0::EDORR::SET.value
        );
        assert_eq!(rig.r(RXR_PTR), RX_RING);
        assert_eq!(
            rig.r(ISR) & Interrupt::NO_RXBUF::SET.value,
            Interrupt::NO_RXBUF::SET.value
        );
        rig.w(ISR, Interrupt::NO_RXBUF::SET.value);
        rig.tick();
        rig.tick();
        assert_eq!(
            rig.r(ISR) & Interrupt::NO_RXBUF::SET.value,
            0,
            "reported once per stall"
        );

        // Software releases the first descriptor and polls: the frame goes in.
        rig.put32(RX_RING, 0);
        rig.w(RXPD, 1);
        rig.tick();
        assert_eq!(rig.get(RX_BUF + 14, 1), &[2]);
        assert_eq!(rig.r(RXR_PTR), RX_RING + 16);
    }

    #[test]
    fn large_frame_spans_descriptors_by_rbsr() {
        let mut rig = Rig::new();
        rig.setup(2, 4);
        rig.w(RBSR, 600);
        let frame = eth(MAC_ADDR, PEER, 0x0800, &[0x5a; 1200]);
        rig.wire.push_rx(frame.clone());
        rig.tick();
        let sizes: Vec<u32> = (0..3)
            .map(|i| rig.get32(RX_RING + i * 16) & 0x3fff)
            .collect();
        // 14 + 1200 + 4 FCS = 1218 bytes.
        assert_eq!(sizes, [600, 600, 18]);
        let d0 = rig.get32(RX_RING);
        assert_eq!(
            d0 & (RxDes0::FRS::SET.value | RxDes0::LRS::SET.value),
            RxDes0::FRS::SET.value
        );
        assert_eq!(
            rig.get32(RX_RING + 16) & (RxDes0::FRS::SET.value | RxDes0::LRS::SET.value),
            0
        );
        assert_eq!(
            rig.get32(RX_RING + 32) & (RxDes0::FRS::SET.value | RxDes0::LRS::SET.value),
            RxDes0::LRS::SET.value
        );
        assert_eq!(rig.get(RX_BUF + 0x800, 600), &frame[600..1200]);
    }

    #[test]
    fn destination_filtering_follows_maccr() {
        let mut rig = Rig::new();
        rig.setup(2, 8);
        rig.w(
            MACCR,
            rig.mac.maccr().get() & !Maccr::RX_BROADPKT::SET.value,
        );
        let other = eth([0x02, 0, 0, 0, 0, 0x99], PEER, 0x0800, &[1]);
        let bcast = eth([0xff; 6], PEER, 0x0806, &[2]);
        let mcast = eth([0x01, 0x00, 0x5e, 0, 0, 1], PEER, 0x0800, &[3]);
        let ours = eth(MAC_ADDR, PEER, 0x0800, &[4]);
        for f in [&other, &bcast, &mcast, &ours] {
            rig.wire.push_rx(f.clone());
        }
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 1, "only the unicast frame passes");

        // Broadcast enable, then multicast through the hash table, then promiscuous.
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::RX_BROADPKT::SET.value);
        rig.wire.push_rx(bcast.clone());
        rig.wire.push_rx(mcast.clone());
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 2);
        let idx = hash_index(&mcast[..6]);
        rig.w(if idx < 32 { MAHT0 } else { MAHT1 }, 1 << (idx % 32));
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::HT_EN::SET.value);
        rig.wire.push_rx(mcast.clone());
        rig.wire.push_rx(other.clone());
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 3, "hash hit, unicast still filtered");
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::RX_ALL::SET.value);
        rig.wire.push_rx(other.clone());
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 4);
    }

    #[test]
    fn extra_address_filters_use_their_enable_bit() {
        let mut rig = Rig::new();
        rig.setup(2, 4);
        let alt = [0x02, 0, 0, 0xaa, 0xbb, 0xcc];
        rig.w(0x78, 0x0200);
        rig.w(0x7c, 0x00aa_bbcc);
        rig.wire.push_rx(eth(alt, PEER, 0x0800, &[1]));
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 0, "enable bit clear");
        rig.w(0x78, 0x8000_0200);
        rig.wire.push_rx(eth(alt, PEER, 0x0800, &[1]));
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 1);
        // MADR0 bit 31 disables address #0.
        rig.w(MADR0, 0x8000_0200);
        rig.wire.push_rx(eth(MAC_ADDR, PEER, 0x0800, &[1]));
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 1);
    }

    #[test]
    fn runts_are_dropped_unless_rx_runt_is_set() {
        let mut rig = Rig::new();
        rig.setup(2, 4);
        let mut short = eth(MAC_ADDR, PEER, 0x0800, &[1]);
        short.truncate(40);
        rig.wire.push_rx(short.clone());
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 0);
        assert_eq!(
            rig.r(MACSR) & Macsr::RUNT::SET.value,
            Macsr::RUNT::SET.value
        );
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::RX_RUNT::SET.value);
        rig.wire.push_rx(short);
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 1);
        assert_ne!(rig.get32(RX_RING) & RxDes0::RUNT::SET.value, 0);
    }

    #[test]
    fn rx_stays_in_the_fifo_until_rxdma_is_enabled() {
        let mut rig = Rig::new();
        rig.setup(2, 4);
        rig.w(MACCR, rig.mac.maccr().get() & !Maccr::RXDMA_EN::SET.value);
        rig.wire.push_rx(eth(MAC_ADDR, PEER, 0x0800, &[1]));
        rig.tick();
        assert_eq!(rig.get32(RX_RING) & RxDes0::RDY::SET.value, 0);
        assert_eq!(rig.r(RXCNT_PKT_IN), 1);
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::RXDMA_EN::SET.value);
        rig.tick();
        assert_ne!(rig.get32(RX_RING) & RxDes0::RDY::SET.value, 0);
    }

    #[test]
    fn rx_without_rxmac_is_lost_on_the_wire() {
        let mut rig = Rig::new();
        rig.setup(2, 4);
        rig.w(MACCR, rig.mac.maccr().get() & !Maccr::RXMAC_EN::SET.value);
        rig.wire.push_rx(eth(MAC_ADDR, PEER, 0x0800, &[1]));
        rig.tick();
        rig.w(MACCR, rig.mac.maccr().get() | Maccr::RXMAC_EN::SET.value);
        rig.tick();
        assert_eq!(rig.r(RXCNT_PKT_WR), 0);
    }

    #[test]
    fn fifo_overflow_loses_packets() {
        let mut rig = Rig::new();
        rig.setup(2, 1);
        // One descriptor, taken by the first frame; the rest pile up and overflow.
        for n in 0..16 {
            rig.wire.push_rx(eth(MAC_ADDR, PEER, 0x0800, &[n; 1000]));
        }
        rig.tick();
        rig.tick();
        assert_eq!(
            rig.r(ISR) & Interrupt::RPKT_LOST::SET.value,
            Interrupt::RPKT_LOST::SET.value
        );
        assert_eq!(
            rig.r(MACSR) & Macsr::RPKT_LOST::SET.value,
            Macsr::RPKT_LOST::SET.value
        );
    }

    #[test]
    fn loopback_feeds_transmit_back_into_receive() {
        let mut rig = Rig::new();
        rig.setup(2, 4);
        rig.w(FEAR, Fear::LOOPBACK::SET.value);
        let f = eth(MAC_ADDR, MAC_ADDR, 0x88b5, &[1, 2]);
        rig.queue_tx(
            0,
            TX_BUF,
            &f,
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 0);
        assert_eq!(rig.get(RX_BUF, f.len()), f.as_slice());
    }

    #[test]
    fn interrupt_mitigation_counts_packets() {
        let mut rig = Rig::new();
        rig.setup(4, 4);
        rig.w(ITC, (2 << 12) | (2 << 4));
        for i in 0..2u32 {
            rig.queue_tx(
                i,
                TX_BUF + i * 0x100,
                &eth(PEER, MAC_ADDR, 0x0800, &[1]),
                TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
            );
        }
        rig.put32(TX_RING + 4, TxDes1::TXIC::SET.value);
        rig.w(NPTXPD, 1);
        // First packet only, second descriptor not yet owned.
        rig.put32(
            TX_RING + 16,
            rig.get32(TX_RING + 16) & !TxDes0::OWN::SET.value,
        );
        rig.tick();
        assert_eq!(
            rig.r(ISR) & Interrupt::XPKT_ETH::SET.value,
            0,
            "one packet is below TXINT_THR"
        );
        rig.put32(
            TX_RING + 16,
            rig.get32(TX_RING + 16) | TxDes0::OWN::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(
            rig.r(ISR) & Interrupt::XPKT_ETH::SET.value,
            Interrupt::XPKT_ETH::SET.value
        );
    }

    #[test]
    fn interrupt_mitigation_timer_flushes_a_partial_batch() {
        let mut rig = Rig::new();
        rig.setup(4, 4);
        // Threshold of 4 packets, 1 time unit wait.
        rig.w(ITC, (4 << 12) | (1 << 8));
        rig.queue_tx(
            0,
            TX_BUF,
            &eth(PEER, MAC_ADDR, 0x0800, &[1]),
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(rig.r(ISR) & Interrupt::XPKT_ETH::SET.value, 0);
        rig.tick();
        assert_eq!(
            rig.r(ISR) & Interrupt::XPKT_ETH::SET.value,
            Interrupt::XPKT_ETH::SET.value
        );
    }

    #[test]
    fn descriptor_size_comes_from_dblac() {
        let mut rig = Rig::new();
        rig.setup(4, 4);
        // 32-byte transmit descriptors.
        rig.w(DBLAC, 0x0004_2500);
        rig.put32(TX_RING + 32, TxDes0::EDOTR::SET.value);
        rig.queue_tx(
            0,
            TX_BUF,
            &eth(PEER, MAC_ADDR, 0x0800, &[1]),
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(rig.r(NPTXR_PTR), TX_RING + 32);
    }

    #[test]
    fn bad_descriptor_address_raises_ahb_error() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        rig.w(NPTXR_BADR, 0x4000_0000);
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(
            rig.r(ISR) & Interrupt::AHB_ERR::SET.value,
            Interrupt::AHB_ERR::SET.value
        );
    }

    #[test]
    fn descriptors_may_live_in_sram() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        rig.w(NPTXR_BADR, SRAM + 0x100);
        let desc = (0x100usize, TX_BUF);
        rig.put(TX_BUF, &eth(PEER, MAC_ADDR, 0x0800, &[1]));
        rig.sram[desc.0 + 12..desc.0 + 16].copy_from_slice(&desc.1.to_le_bytes());
        let d0 = TxDes0::OWN::SET.value
            | TxDes0::EDOTR::SET.value
            | TxDes0::FTS::SET.value
            | TxDes0::LTS::SET.value
            | 60;
        rig.sram[desc.0..desc.0 + 4].copy_from_slice(&d0.to_le_bytes());
        rig.w(NPTXPD, 1);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 1);
    }

    #[test]
    fn held_in_reset_registers_are_frozen_and_dma_stops() {
        let mut rig = Rig::new();
        rig.setup(2, 2);
        rig.mac.assert_reset();
        rig.mac.set_power(true, false);
        rig.w(MADR0, 0x1234);
        assert_eq!(rig.r(MADR0), 0);
        rig.mac.set_power(false, false);
        rig.setup(2, 2);
        rig.queue_tx(
            0,
            TX_BUF,
            &eth(PEER, MAC_ADDR, 0x0800, &[1]),
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.mac.set_power(false, true);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 0, "clock stopped");
        rig.mac.set_power(false, false);
        rig.tick();
        assert_eq!(rig.wire.tx_count(), 1);
    }

    #[test]
    fn hash_index_matches_crc_bits_7_to_2_inverted() {
        // CRC-32 without final inversion over 01:00:5e:00:00:01, bits 7:2 inverted.
        let addr = [0x01, 0x00, 0x5e, 0x00, 0x00, 0x01];
        let mut crc = !0u32;
        for b in addr {
            crc ^= u32::from(b);
            for _ in 0..8 {
                crc = if crc & 1 != 0 {
                    (crc >> 1) ^ 0xedb8_8320
                } else {
                    crc >> 1
                };
            }
        }
        assert_eq!(hash_index(&addr), !(crc >> 2) & 0x3f);
    }

    #[test]
    fn crc32_matches_the_ieee_check_value() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    }

    #[test]
    fn state_round_trips_through_a_snapshot() {
        let mut rig = Rig::new();
        rig.setup(4, 4);
        rig.w(PHYDATA, 0x0141);
        rig.w(PHYCR, (4 << 21) | (1 << 27));
        rig.queue_tx(
            0,
            TX_BUF,
            &eth(PEER, MAC_ADDR, 0x0800, &[1]),
            TxDes0::FTS::SET.value | TxDes0::LTS::SET.value,
        );
        rig.w(NPTXPD, 1);
        rig.tick();
        let mut buf = Vec::new();
        rig.mac.save_state(&mut buf);
        let mut other = Rig::new();
        let mut d = buf.as_slice();
        other.mac.load_state(&mut d).unwrap();
        assert!(d.is_empty());
        assert_eq!(other.r(NPTXR_BADR), TX_RING);
        assert_eq!(other.r(NPTXR_PTR), TX_RING + 16);
        assert_eq!(other.r(MADR0), 0x200);
        other.w(PHYCR, (4 << 21) | (1 << 26));
        assert_eq!(other.r(PHYDATA) >> 16, 0x0141);
    }

    #[test]
    fn narrow_maccr_write_preserves_other_bytes() {
        let mut rig = Rig::new();
        rig.w(
            MACCR,
            Maccr::GMAC_MODE::SET.value
                | Maccr::RX_BROADPKT::SET.value
                | Maccr::TXMAC_EN::SET.value,
        );
        rig.mac.write(
            MACCR as u64,
            Width::B1,
            u64::from(Maccr::RXMAC_EN::SET.value),
        );
        assert_eq!(
            rig.r(MACCR),
            Maccr::GMAC_MODE::SET.value
                | Maccr::RX_BROADPKT::SET.value
                | Maccr::RXMAC_EN::SET.value
        );
    }

    #[test]
    fn rx_ring_shorter_than_frame_stalls_without_overwriting() {
        let mut rig = Rig::new();
        rig.setup(2, 1);
        rig.w(RBSR, 64);
        rig.wire.push_rx(eth(MAC_ADDR, PEER, 0x0800, &[0xaa; 200]));
        rig.tick();
        assert_eq!(rig.get32(RX_RING) & RxDes0::RDY::SET.value, 0);
        assert_eq!(
            rig.r(ISR) & Interrupt::NO_RXBUF::SET.value,
            Interrupt::NO_RXBUF::SET.value
        );
    }
}
