//! The host's COM1, which UART4 of the AST2500 can listen to and type on.

use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

use femu_arm::{MemAccess, Soc};
use femu_aspeed::Ast2500;
use femu_bus::{Clock, Width};

const UART4: u32 = 0x1e78_f000;
const DATA: u32 = UART4;
const INTERRUPT_ENABLE: u32 = UART4 + 0x04;
const FIFO_CONTROL: u32 = UART4 + 0x08;
const LINE_STATUS: u32 = UART4 + 0x14;
const HICRA: u32 = 0x1e78_909c;
const WDT1: u32 = 0x1e78_5000;
const VIC_RAW_HIGH: u32 = 0x1e6c_0094;

const LISTEN: u32 = 4 << 25;
const TYPE: u32 = 6 << 16;

const BYTE_NS: u64 = 87_000;

#[derive(Clone, Default)]
struct Sink(Rc<RefCell<Vec<u8>>>);

impl Write for Sink {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

struct Bmc {
    soc: Ast2500,
    clock: Clock,
    host: Sink,
}

impl Bmc {
    fn new() -> Self {
        let clock = Clock::new();
        let mut soc = Ast2500::mj11(
            vec![0xff; 4096],
            None,
            clock.clone(),
            Box::new(io::sink()),
            None,
            None,
        );
        soc.reset();
        let host = Sink::default();
        soc.com1.attach(Box::new(host.clone()));
        Self { soc, clock, host }
    }

    fn write(&mut self, addr: u32, value: u32) {
        let access = MemAccess {
            write: true,
            fetch: false,
        };
        let hit = self.soc.memory(addr, access).expect("mapped");
        hit.device.write(hit.offset, Width::B4, u64::from(value));
    }

    fn read(&mut self, addr: u32) -> u32 {
        let hit = self.soc.memory(addr, MemAccess::default()).expect("mapped");
        hit.device.read(hit.offset, Width::B4) as u32
    }

    fn pass(&mut self, ns: u64) {
        self.clock.advance(ns);
        self.soc.tick();
    }

    fn received(&mut self) -> String {
        let mut text = String::new();
        while self.read(LINE_STATUS) & 1 != 0 {
            text.push(self.read(DATA) as u8 as char);
        }
        text
    }
}

#[test]
fn nothing_is_connected_after_power_on() {
    let mut bmc = Bmc::new();
    assert_eq!(bmc.read(HICRA), 0);
    bmc.write(FIFO_CONTROL, 1);
    bmc.soc.com1.send(b"hello");
    bmc.write(DATA, u32::from(b'x'));
    bmc.pass(10 * BYTE_NS);
    assert_eq!(bmc.received(), "");
    assert!(bmc.host.0.borrow().is_empty());
}

#[test]
fn uart4_hears_the_host_at_its_pace() {
    let mut bmc = Bmc::new();
    bmc.write(HICRA, LISTEN);
    bmc.write(FIFO_CONTROL, 1);
    bmc.write(INTERRUPT_ENABLE, 1);
    bmc.soc.com1.send(b"hello");
    assert_eq!(bmc.soc.next_event_ns().map(|at| at / 1000), Some(86));
    bmc.pass(BYTE_NS / 2);
    assert_eq!(bmc.received(), "");
    assert_eq!(bmc.read(VIC_RAW_HIGH) & 1 << 2, 0);
    bmc.pass(BYTE_NS);
    assert_ne!(bmc.read(VIC_RAW_HIGH) & 1 << 2, 0, "VIC interrupt 34");
    assert_eq!(bmc.received(), "h");
    bmc.pass(4 * BYTE_NS);
    assert_eq!(bmc.received(), "ello");
}

#[test]
fn a_slow_reader_loses_bytes() {
    let mut bmc = Bmc::new();
    bmc.write(HICRA, LISTEN);
    bmc.write(FIFO_CONTROL, 1);
    bmc.soc.com1.send(b"0123456789abcdefgh");
    bmc.pass(18 * BYTE_NS);
    assert_ne!(bmc.read(LINE_STATUS) & 1 << 1, 0, "overrun");
    assert_eq!(bmc.received(), "0123456789abcdef");
}

#[test]
fn uart4_types_only_while_it_is_routed() {
    let mut bmc = Bmc::new();
    for (routes, byte) in [(LISTEN, b'1'), (LISTEN | TYPE, b'2'), (LISTEN, b'3')] {
        bmc.write(HICRA, routes);
        bmc.write(DATA, u32::from(byte));
        bmc.pass(2 * BYTE_NS);
    }
    assert_eq!(*bmc.host.0.borrow(), b"2");
}

/// The watchdog resets the SoC, but the routes stay until the power is lost.
#[test]
fn the_routes_survive_a_watchdog_reset() {
    const FULL_CHIP: u32 = 1 << 5;
    for (mode, want) in [(0, LISTEN | TYPE), (FULL_CHIP, 0)] {
        let mut bmc = Bmc::new();
        bmc.write(HICRA, LISTEN | TYPE);
        bmc.write(WDT1 + 0x04, 1000);
        bmc.write(WDT1 + 0x08, 0x4755);
        bmc.write(WDT1 + 0x0c, mode | 1 << 4 | 0b11);
        bmc.pass(2_000_000);
        assert!(bmc.soc.take_reset());
        bmc.soc.reset();
        assert_eq!(bmc.read(HICRA), want);
    }
}

#[test]
fn other_routes_are_reported() {
    let mut bmc = Bmc::new();
    for (routes, reported) in [
        (LISTEN | TYPE, false),
        (0, false),
        (5 << 25, true),
        (1 << 16, true),
        (1 << 19, true),
    ] {
        bmc.soc.take_trace_events();
        bmc.write(HICRA, routes);
        let events = bmc.soc.take_trace_events();
        assert_eq!(!events.is_empty(), reported, "{routes:#x}: {events:?}");
    }
}
