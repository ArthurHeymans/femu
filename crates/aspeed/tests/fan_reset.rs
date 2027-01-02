//! What a fan does when a watchdog resets the BMC.

use femu_arm::{MemAccess, Soc};
use femu_aspeed::fan::Fan;
use femu_aspeed::{Ast2500, Ast2500Config};
use femu_bus::{Clock, Width};

const SCU: u32 = 0x1e6e_2000;
const SCU_KEY: u32 = 0x1688_a8a8;
const PWM: u32 = 0x1e78_6000;
const WDT1: u32 = 0x1e78_5000;
/// WDT1C at power-on, and its bit of the PWM controller.
const MASK: u32 = 0x023f_fff3;
const MASK_PWM: u32 = 1 << 17;

struct Bmc {
    soc: Ast2500,
    clock: Clock,
}

impl Bmc {
    /// A fan on output 0 that runs at 50 %.
    fn new() -> Self {
        let clock = Clock::new();
        let mut soc = Ast2500::new(
            Ast2500Config::mj11(),
            vec![0xff; 4096],
            None,
            clock.clone(),
            Box::new(std::io::sink()),
            None,
            None,
        );
        soc.fans.attach(0, Fan::new(9_000));
        let mut bmc = Self { soc, clock };
        bmc.write(PWM + 0x04, 0xff11);
        bmc.write(PWM + 0x08, 128 << 8);
        bmc.write(PWM, 1 << 16 | 1 << 8 | 1);
        bmc.write(SCU, SCU_KEY);
        bmc.write(SCU + 0x88, 1);
        bmc.run();
        assert_eq!(bmc.soc.fans.duty(0), 50);
        bmc
    }

    fn write(&mut self, addr: u32, value: u32) {
        let access = MemAccess {
            write: true,
            fetch: false,
        };
        let hit = self.soc.memory(addr, access).expect("mapped");
        hit.device.write(hit.offset, Width::B4, u64::from(value));
    }

    /// Lets the fan reach its speed.
    fn run(&mut self) {
        self.clock.advance(20_000_000_000);
        self.soc.tick();
    }

    fn rpm(&mut self) -> u32 {
        self.soc.fans.fan(0).unwrap().rpm()
    }

    /// Resets the BMC with WDT1, in `mode` and with the reset mask `mask`.
    fn watchdog(&mut self, mode: u32, mask: u32) {
        self.write(WDT1 + 0x1c, mask);
        self.write(WDT1 + 0x04, 1000);
        self.write(WDT1 + 0x08, 0x4755);
        self.write(WDT1 + 0x0c, mode << 5 | 0b11);
        self.clock.advance(2_000_000);
        self.soc.tick();
        assert!(self.soc.take_reset());
        self.soc.reset();
        self.run();
    }
}

#[test]
fn a_reset_that_takes_the_pwm_stops_the_fan() {
    let mut bmc = Bmc::new();
    bmc.watchdog(0, MASK);
    assert_eq!(bmc.soc.fans.take_stopped(), 1);
    assert_eq!(bmc.rpm(), 0, "the pin is still a PWM output");

    bmc.write(SCU, SCU_KEY);
    bmc.write(SCU + 0x88, 0);
    bmc.run();
    assert!(bmc.rpm() > 8_900, "the pin floats");
}

#[test]
fn a_reset_that_spares_the_pwm_leaves_the_fan_alone() {
    for (mode, mask) in [(0, MASK & !MASK_PWM), (2, MASK)] {
        let mut bmc = Bmc::new();
        bmc.watchdog(mode, mask);
        assert_eq!(bmc.soc.fans.take_stopped(), 0);
        assert_eq!(bmc.soc.fans.duty(0), 50);
        assert!(bmc.rpm().abs_diff(4_500) < 50);
    }
}

#[test]
fn a_full_chip_reset_gives_full_speed() {
    let mut bmc = Bmc::new();
    bmc.watchdog(1, MASK & !MASK_PWM);
    assert!(bmc.rpm() > 8_900);
}
