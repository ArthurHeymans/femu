//! The host's way into the AST2500 through its Super I/O, and the BMC locking it.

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

fn soc() -> Ast2500 {
    Ast2500::mj11(
        vec![0xff; 64 * 1024],
        None,
        Clock::new(),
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

#[test]
fn the_host_changes_the_scu_until_the_bmc_locks_the_bridge() {
    let mut soc = soc();
    let mut host = Host::new(&soc);
    assert_eq!(scu84(&mut soc) & UART1_PINS, 0);

    host.write(SCU84, UART1_PINS);
    assert_eq!(scu84(&mut soc) & UART1_PINS, 0, "the SCU is protected");
    route_uart1_pins(&mut host);
    assert_eq!(scu84(&mut soc) & UART1_PINS, UART1_PINS);
    assert_eq!(host.read(SCU84), scu84(&mut soc));

    soc.lpc.write(HICRB, Width::B4, LOCK);
    let pins = scu84(&mut soc);
    host.write(SCU84, 0);
    assert_eq!(scu84(&mut soc), pins, "a write got through the lock");

    soc.scu.write(0x84, Width::B4, 0x1234_5678);
    assert_ne!(host.read(SCU84), 0x1234_5678, "a read got through the lock");

    soc.lpc.write(HICRB, Width::B4, 0);
    assert_eq!(host.read(SCU84), 0x1234_5678);
}

#[test]
fn a_locked_bridge_leaves_the_rest_of_the_super_io_alone() {
    let mut soc = soc();
    soc.lpc.write(HICRB, Width::B4, LOCK);
    let mut host = Host::new(&soc);
    route_uart1_pins(&mut host);
    assert_eq!(scu84(&mut soc) & UART1_PINS, 0);

    host.set(0x07, 0x02);
    host.set(0x30, 0);
    assert_eq!(host.get(0x30), 0);
    host.set(0x30, 1);
    assert_eq!(host.get(0x30), 1);
}
