//! The host's way into the AST2500 through its Super I/O, and the BMC locking it.

use femu_arm::Soc;
use femu_aspeed::Ast2500;
use femu_aspeed::host::Ast2500SuperIo;
use femu_bus::{Clock, Device, Width};

const SCU_PROTECT: u32 = 0x1e6e_2000;
const SCU_KEY: u32 = 0x1688_a8a8;
/// SCU84, whose bits 23:16 route the pins of UART1.
const SCU84: u32 = 0x1e6e_2084;
const UART1_PINS: u32 = 0xff << 16;
/// HICRB, and the bit that locks the bridge.
const HICRB: u64 = 0x100;
const LOCK: u64 = 1 << 6;

struct Host(Ast2500SuperIo);

impl Host {
    fn new(soc: &Ast2500) -> Self {
        let mut host = Self(Ast2500SuperIo::wired(soc.ilpc2ahb()));
        for _ in 0..2 {
            host.0.write(0, Width::B1, 0xa5);
        }
        host.set(0x07, 0x0d);
        host.set(0x30, 1);
        host.set(0xf8, 2);
        host
    }

    fn set(&mut self, index: u8, value: u8) {
        self.0.write(0, Width::B1, u64::from(index));
        self.0.write(1, Width::B1, u64::from(value));
    }

    fn get(&mut self, index: u8) -> u8 {
        self.0.write(0, Width::B1, u64::from(index));
        self.0.read(1, Width::B1) as u8
    }

    fn length(&mut self, bytes: u8) {
        self.set(0xf8, bytes.ilog2() as u8);
    }

    fn address(&mut self, address: u32) {
        for (i, byte) in (0xf0..).zip(address.to_be_bytes()) {
            self.set(i, byte);
        }
    }

    fn read(&mut self, address: u32) -> u32 {
        self.address(address);
        self.get(0xfe);
        u32::from_be_bytes([0xf4, 0xf5, 0xf6, 0xf7].map(|i| self.get(i)))
    }

    fn write(&mut self, address: u32, value: u32) {
        self.address(address);
        for (i, byte) in (0xf4..).zip(value.to_be_bytes()) {
            self.set(i, byte);
        }
        self.set(0xfe, 0xcf);
    }
}

fn soc(clock: &Clock) -> Ast2500 {
    Ast2500::mj11(
        Vec::new(),
        None,
        clock.clone(),
        Box::new(std::io::sink()),
        None,
        None,
    )
}

fn scu84(soc: &mut Ast2500) -> u32 {
    soc.scu.read(0x84, Width::B4) as u32
}

/// What fstart's host firmware does for COM1.
fn route_uart1_pins(host: &mut Host) {
    host.write(SCU_PROTECT, SCU_KEY);
    let pins = host.read(SCU84);
    host.write(SCU84, pins | UART1_PINS);
}

/// Times out WDT1 with the given reset mode, as the BMC's firmware does to
/// reboot, and resets the SoC.
fn watchdog_reset(soc: &mut Ast2500, clock: &Clock, mode: u64) {
    soc.wdt.write(0x04, Width::B4, 1000);
    soc.wdt.write(0x08, Width::B4, 0x4755);
    soc.wdt.write(0x0c, Width::B4, mode << 5 | 0b11 | 1 << 4);
    clock.advance(2_000_000);
    soc.wdt.tick();
    soc.reset();
}

#[test]
fn the_host_changes_the_scu_until_the_bmc_locks_the_bridge() {
    let mut soc = soc(&Clock::new());
    let mut host = Host::new(&soc);
    assert_eq!(scu84(&mut soc) & UART1_PINS, 0);

    host.write(SCU84, UART1_PINS);
    assert_eq!(scu84(&mut soc) & UART1_PINS, 0, "the SCU is protected");
    route_uart1_pins(&mut host);
    assert_eq!(scu84(&mut soc) & UART1_PINS, UART1_PINS);
    assert_eq!(host.read(SCU84), scu84(&mut soc));

    soc.lpc.write(HICRB, Width::B4, LOCK);
    host.write(SCU84, 0);
    assert_eq!(
        scu84(&mut soc) & UART1_PINS,
        UART1_PINS,
        "a write got through"
    );
    soc.scu.write(0x84, Width::B4, 0x1234_5678);
    assert_eq!(host.read(SCU84), 0x1234_5678, "the lock stops writes only");

    soc.lpc.write(HICRB, Width::B4, 0);
    host.write(SCU84, 0);
    assert_eq!(scu84(&mut soc), 0);
}

#[test]
fn an_access_covers_the_bytes_of_its_length() {
    let mut soc = soc(&Clock::new());
    let mut host = Host::new(&soc);
    soc.scu.write(0, Width::B4, SCU_KEY.into());
    soc.scu.write(0x84, Width::B4, 0x1234_5678);

    host.length(1);
    host.write(SCU84 + 1, 0xaa);
    assert_eq!(scu84(&mut soc), 0x1234_aa78);
    assert_eq!(host.read(SCU84 + 2), 0x34);
    host.length(2);
    host.write(SCU84 + 2, 0xbeef);
    assert_eq!(scu84(&mut soc), 0xbeef_aa78);
    assert_eq!(host.read(SCU84), 0xaa78);

    let aligned = |host: &mut Host, address| {
        host.address(address);
        host.get(0xf8) & 0x80 != 0
    };
    assert!(aligned(&mut host, SCU84 + 2));
    assert!(!aligned(&mut host, SCU84 + 1));

    host.set(0x30, 0);
    host.length(4);
    host.write(SCU84, 0);
    assert_eq!(scu84(&mut soc), 0xbeef_aa78, "the bridge is off");
}

#[test]
fn the_host_cannot_write_the_status_of_the_bridge() {
    let mut soc = soc(&Clock::new());
    let mut host = Host::new(&soc);
    host.set(0xf8, 0xc2);
    assert_eq!(host.get(0xf8), 0x82);
    host.set(0xf8, 2);
    soc.lpc.write(HICRB, Width::B4, LOCK);
    assert_eq!(host.get(0xf8), 0xc2);
}

#[test]
fn a_watchdog_soc_reset_keeps_the_lock_and_the_pin_muxes() {
    let clock = Clock::new();
    let mut soc = soc(&clock);
    let mut host = Host::new(&soc);
    route_uart1_pins(&mut host);
    soc.lpc.write(HICRB, Width::B4, LOCK | 1 << 1);

    watchdog_reset(&mut soc, &clock, 0);
    assert_eq!(soc.scu.read(0, Width::B4), 0, "the SCU was locked again");
    assert_eq!(soc.lpc.read(HICRB, Width::B4), LOCK | 1 << 1);
    assert_eq!(scu84(&mut soc) & UART1_PINS, UART1_PINS);

    watchdog_reset(&mut soc, &clock, 1);
    assert_eq!(soc.lpc.read(HICRB, Width::B4), 0);
    assert_eq!(scu84(&mut soc) & UART1_PINS, 0);
}
