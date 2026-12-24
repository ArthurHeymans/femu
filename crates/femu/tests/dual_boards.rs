//! End-to-end integration tests for multi-board BMC+Host wiring:
//! - Live KCS2/KCS3 shared IRQ on AST2500 (S8030) and per-channel SPIs 138..141 on AST2600
//! - Host power-on via BMC GPIO power button across S8030, S8040, S4056, and TURIN2D24TM3-2L+
//! - AST2600 on-chip PWM/tach + 2.5 V ADC (S8040/TURIN2D24TM3) and I2C6 NCT7363/NCT7201 (S4056)

use femu::ast2600_sensors::Ast2600Sensors;
use femu::board::BoardSurroundings;
use femu::s4056::S4056Board;
use femu::s8030_sensors::S8030Sensors;
use femu_arm::Soc;
use femu_aspeed::ast2600::{Ast2600, Ast2600Config};
use femu_aspeed::gic::{IRQ_KCS2, IRQ_KCS3};
use femu_aspeed::i2c::I2cBusId;
use femu_aspeed::{Ast2500, Ast2500Config};
use femu_bus::{Clock, Device, Width};
use femu_core::KcsChannel;

fn make_ast2500(clock: &Clock) -> Ast2500 {
    Ast2500::new(
        Ast2500Config::s8030(),
        vec![0xff; 64 * 1024],
        None,
        clock.clone(),
        Box::new(std::io::sink()),
        None,
        None,
    )
}

fn make_ast2600(config: Ast2600Config, clock: &Clock) -> Ast2600 {
    Ast2600::new(
        config,
        vec![0xff; 64 * 1024],
        None,
        clock.clone(),
        Box::new(std::io::sink()),
        None,
        None,
    )
}

/// Drives an AST2500/AST2600 GPIO pin as an output with `high` via its MMIO registers.
fn drive_gpio_output(gpio: &mut femu_aspeed::gpio::Gpio, pin: usize, high: bool) {
    // Bank layout: each 32-pin bank (ABCD=0, EFGH=1, IJKL=2, MNOP=3, QRST=4) has
    // data at base+0x00 and dir at base+0x04; banks 0..=4 sit at 0x00, 0x20, 0x70, 0x78, 0x80.
    let (data_off, dir_off) = match pin / 32 {
        0 => (0x00u64, 0x04u64),
        1 => (0x20, 0x24),
        2 => (0x70, 0x74),
        3 => (0x78, 0x7c),
        4 => (0x80, 0x84),
        bank => panic!("unexpected GPIO bank {bank}"),
    };
    let bit = 1u64 << (pin % 32);
    let dir = gpio.read(dir_off, Width::B4) | bit;
    gpio.write(dir_off, Width::B4, dir);
    let data = gpio.read(data_off, Width::B4);
    let next = if high { data | bit } else { data & !bit };
    gpio.write(data_off, Width::B4, next);
}

#[test]
fn ast2500_kcs2_and_kcs3_share_lpc_irq_without_clobbering() {
    let clock = Clock::new();
    let mut soc = make_ast2500(&clock);

    let kcs2 = KcsChannel::new(soc.kcs_irq_line(2));
    let kcs3 = KcsChannel::new(soc.kcs_irq_line(3));
    let mut host2 = kcs2.host_side_spaced(4);
    let mut host3 = kcs3.host_side();
    soc.lpc.attach_kcs2(kcs2.bmc_side());
    soc.lpc.attach_kcs3(kcs3.bmc_side());

    // Enable KCS2 (IBFIE2, bit 2) and KCS3 (IBFIE3, bit 3) in LPC HICR2 (0x08) and VIC LPC IRQ (bit 8).
    soc.lpc.write(0x08, Width::B4, (1 << 2) | (1 << 3));
    soc.vic.write(0x10, Width::B4, 1 << 8);
    assert!(!soc.irq_pending());

    // Host writes command bytes into both KCS2 (0xca8) and KCS3 (0xca2).
    host2.write(4, Width::B1, 0x61); // WRITE_START
    host3.write(1, Width::B1, 0x61); // WRITE_START
    assert!(
        soc.irq_pending(),
        "LPC IRQ must assert when KCS2/KCS3 IBF set"
    );

    // BMC reads KCS2 IDR2 (0x28): KCS3 still has IBF set, so LPC IRQ must remain asserted!
    let b2 = soc.lpc.read(0x28, Width::B1);
    assert_eq!(b2, 0x61);
    assert!(
        soc.irq_pending(),
        "reading KCS2 must not drop LPC IRQ while KCS3 IBF is still pending"
    );

    // BMC reads KCS3 IDR3 (0x2c): both cleared -> LPC IRQ deasserts.
    let b3 = soc.lpc.read(0x2c, Width::B1);
    assert_eq!(b3, 0x61);
    assert!(!soc.irq_pending());

    // BMC replies on KCS3 ODR3 (0x38) and host reads it back.
    soc.lpc.write(0x38, Width::B1, 0xab);
    assert_eq!(host3.read(0, Width::B1), 0xab);
}

#[test]
fn ast2600_kcs_routes_per_channel_spis_to_gic() {
    let clock = Clock::new();
    let mut soc = make_ast2600(Ast2600Config::s8040(), &clock);

    let kcs2 = KcsChannel::new(soc.kcs_irq_line(2));
    let kcs3 = KcsChannel::new(soc.kcs_irq_line(3));
    let mut host2 = kcs2.host_side_spaced(4);
    let mut host3 = kcs3.host_side();
    soc.lpc.attach_kcs2(kcs2.bmc_side());
    soc.lpc.attach_kcs3(kcs3.bmc_side());

    // Enable KCS2 & KCS3 IRQs in LPC HICR2 (0x08).
    soc.lpc.write(0x08, Width::B4, (1 << 2) | (1 << 3));

    // Enable GIC distributor + CPU interface + SPIs for KCS2 (139) and KCS3 (140).
    let mut gicd = soc.gic.distributor();
    let mut gicc = soc.gic.cpu_interface();
    gicd.write(0x000, Width::B4, 1); // GICD_CTLR enable
    gicc.write(0x000, Width::B4, 1); // GICC_CTLR enable
    gicc.write(0x004, Width::B4, 0xff); // GICC_PMR
    for irq in [IRQ_KCS2, IRQ_KCS3] {
        let reg = 0x100 + u64::from(irq / 32) * 4;
        gicd.write(reg, Width::B4, 1 << (irq % 32));
        // Target CPU0 (bit 0) in GICD_ITARGETSR
        gicd.write(0x800 + u64::from(irq), Width::B1, 1);
    }

    host3.write(1, Width::B1, 0x61);
    assert!(soc.irq_pending());
    assert_eq!(gicc.read(0x00c, Width::B4) as u32, IRQ_KCS3);
    gicc.write(0x010, Width::B4, u64::from(IRQ_KCS3));
    assert_eq!(soc.lpc.read(0x2c, Width::B1), 0x61);

    host2.write(4, Width::B1, 0x62);
    assert!(soc.irq_pending());
    assert_eq!(gicc.read(0x00c, Width::B4) as u32, IRQ_KCS2);
    gicc.write(0x010, Width::B4, u64::from(IRQ_KCS2));
    assert_eq!(soc.lpc.read(0x28, Width::B1), 0x62);
}

#[test]
fn s8030_power_button_and_adc_rails() {
    let clock = Clock::new();
    let mut soc = make_ast2500(&clock);
    let mut board = S8030Sensors::attach(&mut soc, clock.clone());

    assert!(!board.power_is_on());
    // Idle high on E1 (33), hold low for 100 ms, then release high.
    drive_gpio_output(&mut soc.gpio, 33, true);
    board.tick(&mut soc);
    drive_gpio_output(&mut soc.gpio, 33, false);
    board.tick(&mut soc);
    clock.advance(100_000_000);
    board.tick(&mut soc);
    drive_gpio_output(&mut soc.gpio, 33, true);
    board.tick(&mut soc);

    assert!(board.power_is_on());
    assert!(board.take_host_start());

    // Enable AST2500 ADC channel 2 (12V run rail, divider 9.23 -> ~1300 mV against 1.8 V ref).
    soc.adc.write(0x00, Width::B4, (1 << (16 + 2)) | 1);
    let raw = soc.adc.read(0x14, Width::B2) as u32;
    let pin_mv = raw * 1800 / 0x3ff;
    let rail_mv = (f64::from(pin_mv) * 9.23).round() as u32;
    assert!(
        rail_mv.abs_diff(12_000) < 200,
        "expected ~12000 mV, got {rail_mv}"
    );
}

#[test]
fn s8040_and_turin2d24tm3_power_pwm_and_2v5_adc() {
    for (config, is_turin) in [
        (Ast2600Config::s8040(), false),
        (Ast2600Config::turin2d24tm3(), true),
    ] {
        let clock = Clock::new();
        let mut soc = make_ast2600(config, &clock);
        let mut board = if is_turin {
            Ast2600Sensors::attach_turin2d24tm3(&mut soc, clock.clone())
        } else {
            Ast2600Sensors::attach_s8040(&mut soc, clock.clone())
        };

        assert!(!board.power_is_on());
        // Both S8040 and TURIN2D24TM3 use P3 (123) active-low power button.
        drive_gpio_output(&mut soc.gpio0, 123, true);
        board.tick(&mut soc);
        drive_gpio_output(&mut soc.gpio0, 123, false);
        board.tick(&mut soc);
        clock.advance(100_000_000);
        board.tick(&mut soc);
        drive_gpio_output(&mut soc.gpio0, 123, true);
        board.tick(&mut soc);
        assert!(board.power_is_on());
        assert!(board.take_host_start());

        // Set AST2600 PWM ch0 to 50% duty and advance 20s -> FAN0 spins to ~4500 RPM.
        soc.fans.write(0x00, Width::B4, (1 << 16) | (1 << 12));
        soc.fans.write(0x04, Width::B4, (0xff << 24) | (128 << 8));
        soc.fans.write(0x08, Width::B4, (1 << 28) | (5 << 20));
        clock.advance(20_000_000_000);
        soc.fans.tick();
        board.tick(&mut soc);

        let g = board.gauges(&mut soc);
        assert_eq!(g.fans[0].duty, 50);
        assert!(
            g.fans[0].rpm.abs_diff(4_500) < 100,
            "expected ~4500 RPM, got {}",
            g.fans[0].rpm
        );

        // AST2600 ADC0 ch1 (5V standby, 1370 mV pin) against 2.5 V internal Vref (ADC00[7:6]=0).
        soc.adc0.write(0x00, Width::B4, (1 << (16 + 1)) | 1);
        let raw = (soc.adc0.read(0x10, Width::B4) >> 16) as u32;
        let pin_mv = raw * 2500 / 0x3ff;
        assert!(
            pin_mv.abs_diff(1370) < 10,
            "expected ~1370 mV on 2.5V ref, got {pin_mv}"
        );
    }
}

#[test]
fn s4056_power_and_i2c6_nct7363_nct7201_end_to_end() {
    let clock = Clock::new();
    let mut soc = make_ast2600(Ast2600Config::s4056(), &clock);
    let mut board = S4056Board::attach(&mut soc, clock.clone());

    // Power on via S4056 I5 (69) active-low power button.
    drive_gpio_output(&mut soc.gpio0, 69, true);
    board.tick(&mut soc);
    drive_gpio_output(&mut soc.gpio0, 69, false);
    board.tick(&mut soc);
    clock.advance(100_000_000);
    board.tick(&mut soc);
    drive_gpio_output(&mut soc.gpio0, 69, true);
    board.tick(&mut soc);
    assert!(board.power_is_on());
    assert!(board.take_host_start());

    let bus6 = I2cBusId::try_from(6).unwrap();

    // Select i2c6 -> PCA9548 @ 0x70 ch4 -> PCA9546 @ 0x74 ch1 -> NCT7363 @ 0x22.
    {
        let b = soc.i2c.bus(bus6);
        b.start(0x70, false, 0).unwrap();
        b.write_byte(0x70, 1 << 4, 0).unwrap();
        b.stop(0x70, 0);

        b.start(0x74, false, 0).unwrap();
        b.write_byte(0x74, 1 << 1, 0).unwrap();
        b.stop(0x74, 0);

        // Write 50% duty (128) to fanctl0 PWM0 (reg 0x90).
        b.start(0x22, false, 0).unwrap();
        b.write_byte(0x22, 0x90, 0).unwrap();
        b.write_byte(0x22, 128, 0).unwrap();
        b.stop(0x22, 0);
    }

    clock.advance(20_000_000_000);
    board.tick(&mut soc);
    let g = board.gauges(&mut soc);
    assert_eq!(g.fans.len(), 8);
    assert_eq!(g.fans[0].duty, 50);
    assert!(
        g.fans[0].rpm.abs_diff(4_500) < 100,
        "expected ~4500 RPM, got {}",
        g.fans[0].rpm
    );

    // Read back tach ch10 (reg 0x48 + 20 = 0x5c) from fanctl0 @ 0x22.
    let rpm_readback = {
        let b = soc.i2c.bus(bus6);
        b.start(0x22, false, 0).unwrap();
        b.write_byte(0x22, 0x48 + 10 * 2, 0).unwrap();
        b.start(0x22, true, 0).unwrap();
        let hi = b.read_byte(0x22, 0).unwrap().0;
        let lo = b.read_byte(0x22, 0).unwrap().0;
        b.stop(0x22, 0);
        let count = (u16::from(hi) << 5) | u16::from(lo & 0x1f);
        1_350_000 / u32::from(count)
    };
    assert!(rpm_readback.abs_diff(g.fans[0].rpm) < 50);

    // Switch i2c6 -> 0x70 ch2 and read the processor core rail from NCT7202 @ 0x1e ch0.
    let read_eadc1_ch0 = |soc: &mut Ast2600| -> u32 {
        let b = soc.i2c.bus(bus6);
        b.start(0x70, false, 0).unwrap();
        b.write_byte(0x70, 1 << 2, 0).unwrap();
        b.stop(0x70, 0);

        b.start(0x1e, false, 0).unwrap();
        b.write_byte(0x1e, 0x00, 0).unwrap();
        b.start(0x1e, true, 0).unwrap();
        let hi = b.read_byte(0x1e, 0).unwrap().0;
        let lo = b.read_byte(0x1e, 0).unwrap().0;
        b.stop(0x1e, 0);
        let raw = u16::from_be_bytes([hi, lo]) >> 3;
        (f64::from(raw) * 0.4995).round() as u32
    };
    let on_mv = read_eadc1_ch0(&mut soc);
    assert!(on_mv.abs_diff(1050) < 5, "expected ~1050 mV, got {on_mv}");

    // Power off -> the core rail drops to 0.
    board.set_power(&mut soc, false);
    clock.advance(100_000_000);
    board.tick(&mut soc);
    assert_eq!(read_eadc1_ch0(&mut soc), 0);
}
