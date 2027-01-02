//! Scenarios for the release image through host ports, modeled board
//! signals and reset events. Every scenario must pass with undriven bits as
//! 0 and as 1.

use femu_core::Runnable;
use femu_mec1653::{Fill, Machine, Reset, SBS_FULLY_DISCHARGED, SBS_TERMINATE_DISCHARGE_ALARM};

use crate::charge::charge_invariants;
use crate::ec0::{ac_lid, ec_read, ec_write, identity, next_event, startup};
use crate::{
    BUTTON, HIGH, LOW, MS, PATH_BT0, PATH_BT1, PATH_NONE, TE_PATH, advance, exploring, in_s0,
    run_for, settle_or,
};

/// The size of a packaged image: 280 KiB.
const IMAGE_LEN: usize = 0x46000;

pub fn run(flash: &[u8]) -> Result<(), String> {
    use Scenario::*;
    ensure_eq!(flash.len(), IMAGE_LEN, "image size");
    for s in [
        Cycle,
        Inputs,
        Posted,
        Battery,
        Stalled,
        Thermal,
        FanStall,
        ButtonReset,
        External,
        SuspendReset,
        Watchdog,
    ] {
        for fill in [Fill::Zeros, Fill::Ones] {
            exercise(flash, s, fill).map_err(|e| format!("{s:?} {fill:?}: {e}"))?;
        }
    }
    for fill in [Fill::Zeros, Fill::Ones] {
        lid_wake(flash, fill).map_err(|e| format!("lid wake {fill:?}: {e}"))?;
        empty_packs(flash, fill).map_err(|e| format!("empty packs {fill:?}: {e}"))?;
        empty_at_boot(flash, fill).map_err(|e| format!("empty at boot {fill:?}: {e}"))?;
        for how in [EmptyInS3::Button, EmptyInS3::Reset, EmptyInS3::PchWake] {
            empty_in_s3(flash, fill, how)
                .map_err(|e| format!("empty in S3 {how:?} {fill:?}: {e}"))?;
        }
        prompt(flash, fill).map_err(|e| format!("latency {fill:?}: {e}"))?;
        hot_with_glitches(flash, fill).map_err(|e| format!("glitches {fill:?}: {e}"))?;
    }
    Ok(())
}

/// Boots counted by the firmware in VBAT SRAM.
fn boot_count(m: &Machine) -> u32 {
    let sram = m.vbat_sram();
    u32::from_le_bytes(sram[0x20..0x24].try_into().expect("VBAT SRAM boot counter"))
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Scenario {
    /// S0, S3, resume, S5.
    Cycle,
    /// Cycle with ECSPI writes posted 50 us late.
    Posted,
    /// Cycle on battery.
    Battery,
    /// On battery with both packs holding SMBus: never power on.
    Stalled,
    /// Power cycles, then 100 C: full fan and shutdown, twice.
    Thermal,
    /// An EC reset during the power-button pulse: stay off.
    ButtonReset,
    /// An EC reset in S0 keeps S0.
    External,
    /// An EC reset in S3 keeps S3.
    SuspendReset,
    /// A stalled CPU: the watchdog resets the EC, S0 stays.
    Watchdog,
    /// A stalled fan at a low manual level: full duty.
    FanStall,
    /// AC, lid and keyboard through the host interface.
    Inputs,
}

impl Scenario {
    /// How late the ThinkEngine commits ECSPI writes.
    fn ecspi_delay_ns(self) -> u64 {
        match self {
            Scenario::Posted => 50_000,
            Scenario::Battery | Scenario::ButtonReset | Scenario::Watchdog => 500_000,
            _ => 0,
        }
    }

    fn on_battery(self) -> bool {
        matches!(self, Scenario::Battery | Scenario::Stalled)
    }

    fn reaches_s0(self) -> bool {
        !matches!(self, Scenario::Stalled | Scenario::ButtonReset)
    }

    fn expected_reset(self) -> Option<Reset> {
        match self {
            Scenario::External | Scenario::ButtonReset | Scenario::SuspendReset => {
                Some(Reset::External)
            }
            Scenario::Watchdog => Some(Reset::Watchdog),
            _ => None,
        }
    }
}

fn exercise(flash: &[u8], scenario: Scenario, fill: Fill) -> Result<(), String> {
    use Scenario::*;
    let mut m = exploring(flash, fill)?;
    m.power().set_delay(scenario.ecspi_delay_ns());
    if scenario.on_battery() {
        m.power().set_ac(false);
    }
    if scenario == Stalled {
        m.battery().set_stalled(0, true);
        m.battery().set_stalled(1, true);
    }
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    advance(&mut m, 35 * MS)?;
    ensure!(m.resets().is_empty());
    ensure_eq!(m.power().presses(), 0);
    ensure_eq!(m.power().rails(), LOW);
    ensure!(m.kicks() > 4, "watchdog not serviced");
    ensure_eq!(boot_count(&m), 1);
    ensure_eq!(m.thermal().duty(), 0, "fan in S5");
    m.power().wake(0, BUTTON);
    advance(&mut m, 85 * MS)?;
    ensure_eq!(m.power().register(0x4a) & 2, 0);
    let kicks = m.kicks();
    if scenario == ButtonReset {
        ensure_eq!(m.power().presses(), 1);
        m.reset(Reset::External);
    }
    advance(&mut m, 150 * MS)?;
    if scenario.reaches_s0() {
        s0_reached(&mut m, scenario)?;
    }
    match scenario {
        Cycle | Battery | Posted => cycle(&mut m, scenario)?,
        Inputs => inputs(&mut m)?,
        Stalled => stalled(&mut m)?,
        FanStall => fan_stall(&mut m)?,
        Thermal => thermal(&mut m)?,
        ButtonReset => button_reset(&mut m, kicks)?,
        External | SuspendReset | Watchdog => ec_reset(&mut m, scenario)?,
    }
    let expected = scenario.expected_reset();
    ensure!(m.resets().iter().map(|(_, cause)| *cause).eq(expected));
    ensure_eq!(boot_count(&m), 1 + u32::from(expected.is_some()));
    ensure_eq!(m.power().stale_reads(), 0);
    ensure_eq!(m.power().overlaps(), 0);
    charge_invariants(&mut m)?;
    identity(&mut m)?;
    println!(
        "{scenario:?}: {} instructions, {} MMIO, {} watchdog kicks",
        m.instructions(),
        m.mmio_count(),
        m.kicks()
    );
    Ok(())
}

fn s0_reached(m: &mut Machine, scenario: Scenario) -> Result<(), String> {
    ensure!(in_s0(m), "not in S0");
    ensure_eq!(m.power().register(0x44) & 2, 2);
    ensure_eq!(m.power().presses(), 1);
    // On AC BT0 charges first (stock 0x4ac8); on battery the removable BT1
    // carries the load (measured on stock).
    let want = if scenario.on_battery() {
        PATH_BT1
    } else {
        PATH_BT0
    };
    ensure_eq!(m.power().register(TE_PATH), want);
    ensure_eq!(ec_read(m, 0x78)?, 55);
    ensure_eq!(ec_read(m, 0x38)? & 0x80, 0x80);
    ensure_eq!(ec_read(m, 0x39)? & 0x80, 0x80);
    Ok(())
}

fn cycle(m: &mut Machine, scenario: Scenario) -> Result<(), String> {
    if scenario == Scenario::Battery {
        // The selected pack carries the 1 A default load; the other idles.
        // Before the first path write no pack is connected, which the
        // plant reports rather than explains.
        ensure_eq!(m.battery().pack(1).map(|p| p.2), Some(-1000));
        ensure_eq!(m.battery().pack(0).map(|p| p.2), Some(0));
        let unexplained = m.battery().unexplained_ns();
        ensure!(unexplained > 0 && unexplained < 150 * MS);
        println!("Battery: {unexplained} ns on battery before a pack was connected");
    }
    m.power().set_sleep(false, true);
    advance(m, 165 * MS)?;
    ensure_eq!(m.power().rails(), HIGH);
    ensure!(!m.power().bpwrg());
    ensure_eq!(m.thermal().duty(), 0, "fan in S3");
    m.power().wake(0x10, 0);
    advance(m, 235 * MS)?;
    ensure_eq!(m.power().presses(), 2);
    ensure_eq!(m.power().register(0x49) & 0x10, 0);
    ensure!(m.power().bpwrg());
    m.power().set_sleep(false, false);
    advance(m, 260 * MS)?;
    ensure_eq!(m.power().rails(), LOW);
    ensure_eq!(m.power().register(0x40) & 0x22, 0x22);
    Ok(())
}

fn inputs(m: &mut Machine) -> Result<(), String> {
    // No host RAM shortcuts: H8 masks, AC and lid changes through the guest.
    ec_write(m, 0, 0x02)?;
    ec_write(m, 0x14, 0xc0)?;
    ec_write(m, 0x15, 0x0c)?;
    ensure_eq!(ac_lid(m)?, (true, true));
    let mut initial = Vec::new();
    for _ in 0..8 {
        let event = next_event(m)?;
        if event == 0 {
            break;
        }
        initial.push(event);
    }
    ensure!(
        initial.contains(&0x4b) && initial.contains(&0x4d),
        "{initial:?}"
    );
    for (ac, lid, event) in [
        (false, true, 0x27),
        (false, false, 0x2b),
        (true, false, 0x26),
        (true, true, 0x2a),
    ] {
        let sci = m.sci_pulses();
        m.power().set_ac(ac);
        m.power().set_lid(lid);
        run_for(m, 4 * MS)?;
        // The host learns of the event from an SCI, not by polling.
        ensure!(m.sci_pulses() > sci, "no SCI for event {event:#x}");
        ensure_eq!(ac_lid(m)?, (ac, lid));
        // Off AC BT1 at once; back on AC the path leaves BT1 for the
        // no-pack route and BT0 follows after the 60 ms dwell.
        ensure_eq!(
            m.power().register(TE_PATH),
            if ac { PATH_NONE } else { PATH_BT1 }
        );
        ensure_eq!(next_event(m)?, event);
        ensure_eq!(next_event(m)?, 0);
        ensure!(m.power().bpwrg());
    }
    // Enable the 8042, then require a real matrix press and break sequence.
    m.outb(0x64, 0xae)?;
    for (down, expected) in [(true, &[0x0e][..]), (false, &[0xf0, 0x0e][..])] {
        m.key(0, 0, down);
        let end = m.now_ns() + 35 * MS;
        let mut bytes = Vec::new();
        while m.now_ns() < end {
            run_for(m, 100_000)?;
            if m.inb(0x64)? & 1 != 0 {
                bytes.push(m.inb(0x60)?);
            }
        }
        ensure_eq!(bytes, expected);
    }
    Ok(())
}

fn stalled(m: &mut Machine) -> Result<(), String> {
    advance(m, 1100 * MS)?;
    ensure_eq!(m.power().register(TE_PATH), 0);
    ensure_eq!(m.power().presses(), 0);
    ensure_eq!(m.power().rails(), LOW);
    Ok(())
}

fn fan_stall(m: &mut Machine) -> Result<(), String> {
    // H8 0x2f: manual level 1 (measured: duty 112 of 500, ~2700 rpm).
    ec_write(m, 0x2f, 0x01)?;
    run_for(m, 450 * MS)?;
    let rpm = u16::from_le_bytes([ec_read(m, 0x84)?, ec_read(m, 0x85)?]);
    ensure!(
        m.thermal().rpm() > 1000 && rpm > 1000 && m.interrupts()[17] > 0,
        "fan not spinning: {rpm} rpm"
    );
    ensure!(
        m.thermal().duty() < 500,
        "duty {} before the stall",
        m.thermal().duty()
    );
    m.thermal().set_stalled(true);
    run_for(m, 750 * MS)?;
    ensure_eq!(m.thermal().rpm(), 0);
    ensure_eq!(ec_read(m, 0x84)?, 0);
    ensure_eq!(ec_read(m, 0x85)?, 0);
    // Only the stall failsafe raises the duty above the manual level.
    ensure_eq!(m.thermal().duty(), 500);
    Ok(())
}

fn thermal(m: &mut Machine) -> Result<(), String> {
    // Turn off at different points of a temperature read: the next S0 must
    // measure again.
    for phase in 0..8 {
        m.power().set_sleep(false, false);
        run_for(m, 60 * MS)?;
        m.power().wake(0, BUTTON);
        settle_or(m, 150 * MS, in_s0, "not on again")?;
        run_for(m, 100 * MS + phase * 60_000)?;
    }
    for _ in 0..2 {
        m.thermal().set_temp(100);
        run_for(m, 15 * MS)?;
        ensure_eq!(m.thermal().duty(), 500);
        run_for(m, 20 * MS)?;
        ensure_eq!(m.power().rails(), LOW);
        ensure_eq!(m.power().register(0x44) & 2, 0);
        m.thermal().set_temp(40);
        run_for(m, 100 * MS)?;
        ensure_eq!(m.thermal().duty(), 0, "fan in S5");
        m.power().wake(0, BUTTON);
        settle_or(m, 150 * MS, in_s0, "not on again")?;
        run_for(m, 50 * MS)?;
    }
    Ok(())
}

/// The lid opening (wake latch bit 1) resumes from S3 but does not turn the
/// board on. A latch from S5 or S0 must not resume a later S3 either.
fn lid_wake(flash: &[u8], fill: Fill) -> Result<(), String> {
    const LID: u8 = 1 << 1;
    let mut m = exploring(flash, fill)?;
    advance(&mut m, 100 * MS)?;
    m.power().wake(0, LID);
    run_for(&mut m, 200 * MS)?;
    ensure_eq!(m.power().rails(), LOW, "lid opening turned the board on");
    m.power().wake(0, BUTTON);
    settle_or(&mut m, 150 * MS, in_s0, "not in S0")?;
    for _ in 0..2 {
        run_for(&mut m, 200 * MS)?;
        m.power().wake(0, LID | BUTTON);
        run_for(&mut m, 100 * MS)?;
        m.power().set_sleep(false, true);
        run_for(&mut m, 200 * MS)?;
        ensure!(!m.power().bpwrg(), "S3 did not last");
        m.power().wake(0, LID);
        settle_or(&mut m, 150 * MS, in_s0, "lid opening did not resume")?;
    }
    // The adapter leaves as S3 begins: its route change comes in between.
    for step in 0..12 {
        m.power().set_ac(true);
        if step > 0 {
            m.power().wake(0, LID);
            settle_or(&mut m, 150 * MS, in_s0, "lid opening did not resume")?;
        }
        run_for(&mut m, 200 * MS)?;
        m.power().wake(0, LID);
        run_for(&mut m, 100 * MS)?;
        m.power().set_sleep(false, true);
        run_for(&mut m, step * MS / 4)?;
        m.power().set_ac(false);
        run_for(&mut m, 200 * MS)?;
        ensure!(!m.power().bpwrg(), "S3 did not last without the adapter");
    }
    // An opening while the EC restarts in S3 is a new one.
    m.reset(Reset::External);
    m.power().wake(0, LID);
    settle_or(&mut m, 500 * MS, in_s0, "lid lost over an EC reset")?;
    for step in 0..12 {
        // As is one at any time after the host asked for S3.
        run_for(&mut m, 200 * MS)?;
        let presses = m.power().presses();
        m.power().set_sleep(false, true);
        run_for(&mut m, step * MS / 4)?;
        m.power().wake(0, LID);
        settle_or(
            &mut m,
            150 * MS,
            |m| m.power().presses() > presses && in_s0(m),
            "lid lost as S3 began",
        )?;
        // One from S0 is none, even if the EC restarts at that time.
        run_for(&mut m, 200 * MS)?;
        m.power().wake(0, LID);
        run_for(&mut m, 100 * MS)?;
        m.power().set_sleep(false, true);
        run_for(&mut m, step * MS / 4)?;
        m.reset(Reset::External);
        run_for(&mut m, 300 * MS)?;
        ensure!(!m.power().bpwrg(), "S3 did not last over an EC reset");
        m.power().wake(0, LID);
        settle_or(&mut m, 150 * MS, in_s0, "lid opening did not resume")?;
    }
    Ok(())
}

/// How the board comes to run on empty packs in S3.
#[derive(Clone, Copy, Debug)]
enum EmptyInS3 {
    Button,
    /// The EC restarts, and the button is down before the packs answer.
    Reset,
    /// The PCH wakes by itself. The EC cannot refuse that, but still turns
    /// the board off in time.
    PchWake,
}

/// Packs that ask to end their discharge in S3: no resume on them.
fn empty_in_s3(flash: &[u8], fill: Fill, how: EmptyInS3) -> Result<(), String> {
    let mut m = exploring(flash, fill)?;
    m.power().set_ac(false);
    advance(&mut m, 100 * MS)?;
    m.power().wake(0, BUTTON);
    settle_or(&mut m, 300 * MS, in_s0, "not in S0")?;
    run_for(&mut m, 100 * MS)?;
    m.power().set_sleep(false, true);
    run_for(&mut m, 200 * MS)?;
    let route = m.power().register(TE_PATH);
    for slot in 0..2 {
        m.battery()
            .set_status_report(slot, SBS_TERMINATE_DISCHARGE_ALARM);
    }
    run_for(&mut m, 1_000 * MS)?;
    let presses = m.power().presses();
    match how {
        EmptyInS3::Button => m.power().wake(0, BUTTON),
        EmptyInS3::Reset => {
            m.reset(Reset::External);
            m.power().wake(0, BUTTON);
        }
        EmptyInS3::PchWake => m.power().set_sleep(true, true),
    }
    run_for(&mut m, 300 * MS)?;
    ensure_eq!(m.power().presses(), presses, "resumed on empty packs");
    // They carry S3 until it is given up.
    ensure_eq!(m.power().register(TE_PATH), route, "route in S3");
    run_for(&mut m, 5_000 * MS)?;
    ensure_eq!(m.power().rails(), LOW, "S3 on empty packs");
    Ok(())
}

/// A supply asking to end its discharge is not one: no start at a button
/// press latched before the EC ran.
fn empty_at_boot(flash: &[u8], fill: Fill) -> Result<(), String> {
    for bits in [SBS_FULLY_DISCHARGED, SBS_TERMINATE_DISCHARGE_ALARM] {
        let mut m = exploring(flash, fill)?;
        m.power().set_ac(false);
        m.battery().set_status_report(0, bits);
        m.battery().set_status_report(1, bits);
        m.power().wake(0, BUTTON);
        run_for(&mut m, 1_000 * MS)?;
        ensure_eq!(m.power().presses(), 0, "started with status {bits:#x}");
        // One good pack is enough.
        m.battery().set_status_report(0, 0);
        run_for(&mut m, 500 * MS)?;
        m.power().wake(0, BUTTON);
        settle_or(&mut m, 300 * MS, in_s0, "not on with one pack")?;
        ensure_eq!(m.power().register(TE_PATH), PATH_BT0, "supplying pack");
    }
    Ok(())
}

/// The EC takes a host byte within 500 us, whatever it was about to do: an
/// interrupt just before the idle sleep must not wait for the next tick.
fn prompt(flash: &[u8], fill: Fill) -> Result<(), String> {
    const IBF: u8 = 1 << 1;
    let mut m = exploring(flash, fill)?;
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    m.power().wake(0, BUTTON);
    settle_or(&mut m, 300 * MS, in_s0, "not in S0")?;
    let mut worst = 0;
    for i in 0..1_500 {
        // Steps of a prime, to meet every phase of the 1 ms tick.
        run_for(&mut m, MS + i % 7 * 10_007)?;
        m.outb(0x66, 0x80)?;
        let sent = m.now_ns();
        while m.inb(0x66)? & IBF != 0 {
            m.step_once()?;
        }
        worst = worst.max(m.now_ns() - sent);
        m.outb(0x62, 0x38)?;
        settle_or(
            &mut m,
            5 * MS,
            |m| m.inb(0x66).is_ok_and(|s| s & 1 != 0),
            "no answer",
        )?;
        m.inb(0x62)?;
    }
    println!("latency {fill:?}: {} us at most", worst / 1_000);
    ensure!(worst < 500_000, "{worst} ns to take a byte");
    Ok(())
}

/// At 100 C power good drops out for 2 ms again and again: still full fan
/// at once, and off.
fn hot_with_glitches(flash: &[u8], fill: Fill) -> Result<(), String> {
    let mut m = exploring(flash, fill)?;
    advance(&mut m, 100 * MS)?;
    m.power().wake(0, BUTTON);
    settle_or(&mut m, 150 * MS, in_s0, "not in S0")?;
    run_for(&mut m, 100 * MS)?;
    m.thermal().set_temp(100);
    run_for(&mut m, 15 * MS)?;
    ensure_eq!(m.thermal().duty(), 500, "fan before the glitches");
    for _ in 0..3 {
        for ms in 0..22 {
            m.power().set_bpwrg_dropped(ms < 2);
            run_for(&mut m, MS)?;
            ensure!(
                m.power().rails() != HIGH || m.thermal().duty() == 500,
                "fan off while hot"
            );
        }
    }
    ensure_eq!(m.power().rails(), LOW, "on while hot");
    Ok(())
}

/// On battery with both packs reporting empty: off after five seconds, and
/// not on again before the adapter returns.
fn empty_packs(flash: &[u8], fill: Fill) -> Result<(), String> {
    let mut m = exploring(flash, fill)?;
    m.power().set_ac(false);
    advance(&mut m, 100 * MS)?;
    m.power().wake(0, BUTTON);
    settle_or(&mut m, 150 * MS, in_s0, "not in S0")?;
    m.battery().set_status_report(1, SBS_FULLY_DISCHARGED);
    run_for(&mut m, 6_000 * MS)?;
    ensure!(in_s0(&mut m), "off with one pack left");
    m.battery().set_status_report(0, SBS_FULLY_DISCHARGED);
    run_for(&mut m, 4_000 * MS)?;
    ensure!(in_s0(&mut m), "off too early");
    run_for(&mut m, 2_000 * MS)?;
    ensure_eq!(m.power().rails(), LOW, "on with empty packs");
    m.power().wake(0, BUTTON);
    run_for(&mut m, 300 * MS)?;
    ensure_eq!(m.power().rails(), LOW, "turned on with empty packs");
    // The adapter charges them without a start first.
    m.battery().set_status_report(0, 0);
    m.battery().set_status_report(1, 0);
    m.power().set_ac(true);
    settle_or(
        &mut m,
        1_000 * MS,
        |m| m.battery().charger().charge_ma > 0,
        "no charging after the shutdown",
    )?;
    m.power().wake(0, BUTTON);
    settle_or(&mut m, 150 * MS, in_s0, "not on with the adapter")?;
    charge_invariants(&mut m)
}

fn button_reset(m: &mut Machine, kicks: u64) -> Result<(), String> {
    startup(m)?;
    ensure!(m.kicks() >= kicks + 5);
    ensure_eq!(m.power().rails(), LOW);
    ensure_eq!(m.power().register(0x40) & 0x22, 0x22);
    Ok(())
}

fn ec_reset(m: &mut Machine, scenario: Scenario) -> Result<(), String> {
    let suspended = scenario == Scenario::SuspendReset;
    if suspended {
        m.power().set_sleep(false, true);
        advance(m, 165 * MS)?;
    }
    let kicks = m.kicks();
    if scenario == Scenario::Watchdog {
        let before = m.now_ns();
        m.stall_cpu(5_100 * MS)?;
        ensure!((5_000 * MS..5_100 * MS).contains(&(m.now_ns() - before)));
    } else {
        m.reset(Reset::External);
    }
    ensure_eq!(m.power().rails(), HIGH);
    // Every instruction of the reboot keeps the host where it was.
    let end = m.now_ns() + 35 * MS;
    while m.now_ns() < end {
        m.step_once()?;
        ensure_eq!(m.power().rails(), HIGH);
        ensure_eq!(m.power().bpwrg(), !suspended);
    }
    startup(m)?;
    ensure!(m.kicks() >= kicks + 5);
    ensure_eq!(m.power().presses(), 1);
    Ok(())
}
