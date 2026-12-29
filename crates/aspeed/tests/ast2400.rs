//! What sets the AST2400 apart from the AST2500.

use femu_arm::{MemAccess, Soc};
use femu_aspeed::{Ast2500, Ast2500Config};
use femu_bus::{Clock, Width};

const SCU: u32 = 0x1e6e_2000;
const SCU_KEY: u32 = 0x1688_a8a8;
const SDMC: u32 = 0x1e6e_0000;
const SDMC_KEY: u32 = 0xfc60_0309;
const TIMER1: u32 = 0x1e78_2000;
const WDT1: u32 = 0x1e78_5000;
const DRAM: u32 = 0x4000_0000;

struct Bmc {
    soc: Ast2500,
    clock: Clock,
}

impl Bmc {
    fn new() -> Self {
        let clock = Clock::new();
        let soc = Ast2500::new(
            Ast2500Config::leopard(),
            vec![0xff; 4096],
            None,
            clock.clone(),
            Box::new(std::io::sink()),
            None,
            None,
        );
        Self { soc, clock }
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

    /// Lets WDT1 time out after 1000 ticks, with `ctrl` besides enable and reset.
    fn watchdog(&mut self, ctrl: u32, ns: u64) -> bool {
        self.write(WDT1 + 0x04, 1000);
        self.write(WDT1 + 0x08, 0x4755);
        self.write(WDT1 + 0x0c, ctrl | 0b11);
        self.clock.advance(ns);
        self.soc.tick();
        self.soc.take_reset()
    }
}

#[test]
fn the_dram_starts_at_1_gib_and_is_found_initialised() {
    let mut bmc = Bmc::new();
    bmc.write(DRAM + (128 << 20) - 4, 0x1234_5678);
    assert_eq!(bmc.read(DRAM + (128 << 20) - 4), 0x1234_5678);
    for addr in [DRAM + (128 << 20), 0x8000_0000] {
        assert!(bmc.soc.memory(addr, MemAccess::default()).is_none());
    }
    assert_eq!(bmc.read(SDMC + 0x04), 0x41, "MCR04: 128 MiB");
    assert_eq!(bmc.read(SCU + 0x40), 1 << 6);
    assert_eq!(bmc.read(SCU + 0x7c), 0x0201_0303);
}

#[test]
fn the_strap_is_a_plain_register_and_the_revision_is_read_only() {
    let mut bmc = Bmc::new();
    bmc.write(SCU, SCU_KEY);
    bmc.write(SCU + 0x70, 0x1234);
    assert_eq!(bmc.read(SCU + 0x70), 0x1234);
    bmc.write(SCU + 0x7c, 0xffff_ffff);
    assert_eq!(bmc.read(SCU + 0x7c), 0x0201_0303);
    assert_eq!(bmc.read(SCU + 0x70), 0x1234);
}

#[test]
fn the_memory_controller_config_has_read_only_and_reserved_bits() {
    let mut bmc = Bmc::new();
    bmc.write(SDMC, SDMC_KEY);
    bmc.write(SDMC + 0x04, 0xffff_ffff);
    assert_eq!(bmc.read(SDMC + 0x04), 0x7f3);
    bmc.write(SDMC + 0x04, 0);
    assert_eq!(bmc.read(SDMC + 0x04), 0x40);
}

#[test]
fn a_watchdog_reset_keeps_the_dram_and_sets_the_common_flag() {
    let mut bmc = Bmc::new();
    bmc.write(DRAM, 0x1234_5678);
    // There is no reset mask to clear.
    bmc.write(WDT1 + 0x1c, 0);
    assert_eq!(bmc.read(WDT1 + 0x1c), 0);
    assert!(bmc.watchdog(1 << 4, 1_000_000));
    bmc.soc.reset();
    assert_eq!(bmc.read(SCU + 0x3c), 0b11);
    assert_eq!(bmc.read(DRAM), 0x1234_5678);
}

#[test]
fn the_watchdog_counts_the_apb_clock_unless_told_otherwise() {
    // 1000 ticks of 22.5 MHz are 44.4 us, and of 24 MHz 41.7 us.
    assert!(!Bmc::new().watchdog(0, 43_000));
    assert!(Bmc::new().watchdog(0, 45_000));
    assert!(!Bmc::new().watchdog(1 << 4, 100_000));
    assert!(Bmc::new().watchdog(1 << 4, 1_000_000));
}

#[test]
fn the_timers_count_the_apb_clock_too() {
    let mut bmc = Bmc::new();
    bmc.write(TIMER1 + 0x04, 0xffff_ffff);
    bmc.write(TIMER1 + 0x30, 1);
    bmc.clock.advance(1_000_000);
    assert_eq!(bmc.read(TIMER1), 0xffff_ffff - 22_500);
}

#[test]
fn there_are_two_watchdogs_and_scu9c_says_what_they_reset() {
    let mut bmc = Bmc::new();
    assert_eq!(bmc.read(SCU + 0x9c), 0x003f_fff3);
    bmc.write(WDT1 + 0x24, 1234);
    assert_eq!(bmc.read(WDT1 + 0x24), 1234);
    bmc.write(WDT1 + 0x44, 1234);
    assert_eq!(bmc.read(WDT1 + 0x44), 0);

    // An SoC reset takes the ARM only if SCU9C bit 0 says so.
    assert!(Bmc::new().watchdog(0, 1_000_000));
    let mut bmc = Bmc::new();
    bmc.write(SCU, SCU_KEY);
    bmc.write(SCU + 0x9c, 0x003f_fff2);
    assert!(!bmc.watchdog(1 << 4, 1_000_000));
}

#[test]
fn the_first_chip_select_of_the_fmc_decodes_64_mib() {
    let mut bmc = Bmc::new();
    assert_eq!(bmc.read(0x1e62_0030), 0x4840_0000);
}
