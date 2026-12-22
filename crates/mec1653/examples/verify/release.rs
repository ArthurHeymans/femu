//! Scenarios for the release image through host ports, modeled board
//! signals and reset events. Every scenario must pass with undriven bits as
//! 0 and as 1.

use femu_core::Runnable;
use femu_mec1653::{Fill, Machine, Reset};

use crate::charge::charge_invariants;
use crate::ec0::{ac_lid, ec_read, ec_write, identity, next_event, startup};
use crate::{
    HIGH, LOW, MS, PATH_BT0, PATH_BT1, PATH_NONE, TE_PATH, advance, exploring, in_s0, run_for,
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
    /// 100 C: full fan, then shut down.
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
    m.power().wake(0, 2);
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
    m.thermal().set_temp(100);
    advance(m, 165 * MS)?;
    ensure_eq!(m.thermal().duty(), 500);
    advance(m, 185 * MS)?;
    ensure_eq!(m.power().rails(), LOW);
    ensure_eq!(m.power().register(0x44) & 2, 0);
    Ok(())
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
