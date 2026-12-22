//! AST2500 MAC2 MMIO/SCU/MDIO integration tests.

use femu_arm::{MemAccess, Soc};
use femu_aspeed::Ast2500;
use femu_bus::{Clock, Width};

const MAC2: u32 = 0x1e68_0000;
const SCU: u32 = 0x1e6e_2000;

struct Bmc {
    soc: Ast2500,
}

impl Bmc {
    fn new() -> Self {
        let clock = Clock::new();
        let soc = Ast2500::mj11(
            vec![0xff; 4096],
            None,
            clock,
            Box::new(std::io::sink()),
            None,
            None,
        );
        Self { soc }
    }

    fn write(&mut self, addr: u32, value: u32) {
        let hit = self
            .soc
            .memory(
                addr,
                MemAccess {
                    write: true,
                    fetch: false,
                },
            )
            .expect("mapped");
        hit.device.write(hit.offset, Width::B4, u64::from(value));
    }

    fn read(&mut self, addr: u32) -> u32 {
        let hit = self
            .soc
            .memory(
                addr,
                MemAccess {
                    write: false,
                    fetch: false,
                },
            )
            .expect("mapped");
        hit.device.read(hit.offset, Width::B4) as u32
    }
}

#[test]
fn mdio_reaches_the_rtl8211e_through_mmio() {
    let mut bmc = Bmc::new();
    bmc.write(MAC2 + 0x60, 3 << 21 | 1 << 26 | 0xf);
    assert_eq!(bmc.read(MAC2 + 0x60) & 1 << 26, 0);
    assert_eq!(bmc.read(MAC2 + 0x64) >> 16, 0xc915);
    // MAC1 is the NC-SI port: nothing answers on its MDIO.
    let mac1 = 0x1e66_0000;
    bmc.write(mac1 + 0x60, 3 << 21 | 1 << 26 | 0xf);
    assert_eq!(bmc.read(mac1 + 0x64) >> 16, 0xffff);
}

#[test]
fn scu_reset_gates_the_mac() {
    let mut bmc = Bmc::new();
    bmc.write(SCU, 0x1688_a8a8);

    // SCU04[12] holds MAC2 in reset: its registers clear and ignore writes.
    let reset = bmc.read(SCU + 0x04);
    bmc.write(SCU + 0x04, reset | 1 << 12);
    assert_eq!(bmc.read(MAC2 + 0x08), 0);
    bmc.write(MAC2 + 0x08, 0x1234);
    assert_eq!(bmc.read(MAC2 + 0x08), 0);
    bmc.write(SCU + 0x04, reset & !(1 << 12));
    bmc.write(MAC2 + 0x08, 0x1234);
    assert_eq!(bmc.read(MAC2 + 0x08), 0x1234);
}
