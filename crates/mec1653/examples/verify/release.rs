//! Scenarios for the release image through host ports, modeled board
//! signals and reset events. Every scenario must pass with undriven bits as
//! 0 and as 1.

use femu_core::Runnable;
use femu_mec1653::{Fill, Machine, Reset};

use crate::ec0::{ec_read, ec_write, identity, next_event, startup};
use crate::{HIGH, LOW, MS, PATH_BT0, PATH_BT1, PATH_NONE, TE_PATH, advance, exploring, run_for};

/// The size of a packaged image: 280 KiB.
const IMAGE_LEN: usize = 0x46000;

pub fn run(flash: &[u8]) -> Result<(), String> {
    use Scenario::*;
    if flash.len() != IMAGE_LEN {
        return Err(format!("{} bytes, want {IMAGE_LEN:#x}", flash.len()));
    }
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

#[derive(Clone, Copy, Debug)]
enum Scenario {
    Cycle,
    Posted,
    Battery,
    Stalled,
    Thermal,
    ButtonReset,
    External,
    SuspendReset,
    Watchdog,
    FanStall,
    Inputs,
}

fn exercise(flash: &[u8], scenario: Scenario, fill: Fill) -> Result<(), String> {
    use Scenario::*;
    let mut m = exploring(flash, fill)?;
    m.power().set_delay(match scenario {
        Posted => 50_000,
        Battery | ButtonReset | Watchdog => 500_000,
        _ => 0,
    });
    if matches!(scenario, Battery | Stalled) {
        m.power().set_ac(false);
    }
    if matches!(scenario, Stalled) {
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
    let before_button_reset = m.kicks();
    if matches!(scenario, ButtonReset) {
        ensure_eq!(m.power().presses(), 1);
        m.reset(Reset::External);
    }
    advance(&mut m, 150 * MS)?;
    if !matches!(scenario, Stalled | ButtonReset) {
        ensure_eq!(m.power().rails(), HIGH);
        ensure!(m.power().bpwrg());
        ensure_eq!(m.power().register(0x44) & 2, 2);
        ensure_eq!(m.power().presses(), 1);
        // On AC BT0 charges first (stock 0x4ac8); on battery the
        // removable BT1 carries the load (measured on stock).
        let want = if matches!(scenario, Battery) {
            PATH_BT1
        } else {
            PATH_BT0
        };
        ensure_eq!(m.power().register(TE_PATH), want);
        ensure_eq!(ec_read(&mut m, 0x78)?, 55);
        ensure_eq!(ec_read(&mut m, 0x38)? & 0x80, 0x80);
        ensure_eq!(ec_read(&mut m, 0x39)? & 0x80, 0x80);
    }
    match scenario {
        Cycle | Battery | Posted => {
            if matches!(scenario, Battery) {
                // The selected pack carries the 1 A default load; the other
                // idles. Before the first path write no pack is connected,
                // which the plant reports rather than explains.
                ensure_eq!(m.battery().pack(1).map(|p| p.2), Some(-1000));
                ensure_eq!(m.battery().pack(0).map(|p| p.2), Some(0));
                let unexplained = m.battery().unexplained_ns();
                ensure!(unexplained > 0 && unexplained < 150 * MS);
                println!("Battery: {unexplained} ns on battery before a pack was connected");
            }
            m.power().set_sleep(false, true);
            advance(&mut m, 165 * MS)?;
            ensure_eq!(m.power().rails(), HIGH);
            ensure!(!m.power().bpwrg());
            m.power().wake(0x10, 0);
            advance(&mut m, 235 * MS)?;
            ensure_eq!(m.power().presses(), 2);
            ensure_eq!(m.power().register(0x49) & 0x10, 0);
            ensure!(m.power().bpwrg());
            m.power().set_sleep(false, false);
            advance(&mut m, 260 * MS)?;
            ensure_eq!(m.power().rails(), LOW);
            ensure_eq!(m.power().register(0x40) & 0x22, 0x22);
        }
        Inputs => {
            // No host RAM shortcuts: H8 masks, AC and lid changes through the guest.
            ec_write(&mut m, 0, 0x02)?;
            ec_write(&mut m, 0x14, 0xc0)?;
            ec_write(&mut m, 0x15, 0x0c)?;
            ensure_eq!(ec_read(&mut m, 0x46)? & 0x14, 0x14);
            let mut initial = Vec::new();
            for _ in 0..8 {
                let event = next_event(&mut m)?;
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
                run_for(&mut m, 4 * MS)?;
                // The host learns of the event from an SCI, not by polling.
                ensure!(m.sci_pulses() > sci, "no SCI for event {event:#x}");
                ensure_eq!(
                    ec_read(&mut m, 0x46)? & 0x14,
                    u8::from(ac) * 16 + u8::from(lid) * 4
                );
                // Off AC BT1 at once; back on AC the path leaves BT1 for the
                // no-pack route and BT0 follows after the 60 ms dwell.
                ensure_eq!(
                    m.power().register(TE_PATH),
                    if ac { PATH_NONE } else { PATH_BT1 }
                );
                ensure_eq!(next_event(&mut m)?, event);
                ensure_eq!(next_event(&mut m)?, 0);
                ensure!(m.power().bpwrg());
            }
            // Enable the 8042, then require a real matrix press and break sequence.
            m.outb(0x64, 0xae)?;
            for (down, expected) in [(true, &[0x0e][..]), (false, &[0xf0, 0x0e][..])] {
                m.key(0, 0, down);
                let end = m.now_ns() + 35 * MS;
                let mut bytes = Vec::new();
                while m.now_ns() < end {
                    let next = m.now_ns() + 100_000;
                    advance(&mut m, next)?;
                    if m.inb(0x64)? & 1 != 0 {
                        bytes.push(m.inb(0x60)?);
                    }
                }
                ensure_eq!(bytes, expected);
            }
        }
        Stalled => {
            advance(&mut m, 1100 * MS)?;
            ensure_eq!(m.power().register(TE_PATH), 0);
            ensure_eq!(m.power().presses(), 0);
            ensure_eq!(m.power().rails(), LOW);
        }
        FanStall => {
            ec_write(&mut m, 0x2f, 0x40)?;
            advance(&mut m, 450 * MS)?;
            let rpm = u16::from_le_bytes([ec_read(&mut m, 0x84)?, ec_read(&mut m, 0x85)?]);
            ensure!(m.thermal().rpm() > 1000 && rpm > 1000 && m.interrupts()[17] > 0);
            m.thermal().set_stalled(true);
            advance(&mut m, 750 * MS)?;
            ensure_eq!(m.thermal().rpm(), 0);
            ensure_eq!(ec_read(&mut m, 0x84)?, 0);
            ensure_eq!(ec_read(&mut m, 0x85)?, 0);
            ensure_eq!(m.thermal().duty(), 500);
        }
        Thermal => {
            m.thermal().set_temp(100);
            advance(&mut m, 165 * MS)?;
            ensure_eq!(m.thermal().duty(), 500);
            advance(&mut m, 185 * MS)?;
            ensure_eq!(m.power().rails(), LOW);
            ensure_eq!(m.power().register(0x44) & 2, 0);
        }
        ButtonReset => {
            startup(&mut m)?;
            ensure!(m.kicks() >= before_button_reset + 5);
            ensure_eq!(m.power().rails(), LOW);
            ensure_eq!(m.power().register(0x40) & 0x22, 0x22);
        }
        External | SuspendReset | Watchdog => {
            let suspended = matches!(scenario, SuspendReset);
            if suspended {
                m.power().set_sleep(false, true);
                advance(&mut m, 165 * MS)?;
            }
            let kicks = m.kicks();
            if matches!(scenario, Watchdog) {
                let before = m.now_ns();
                m.stall_cpu(5_100 * MS)?;
                ensure!((5_000 * MS..5_100 * MS).contains(&(m.now_ns() - before)));
            } else {
                m.reset(Reset::External);
            }
            ensure_eq!(m.power().rails(), HIGH);
            let end = m.now_ns() + 35 * MS;
            while m.now_ns() < end {
                m.step_once()?;
                ensure_eq!(m.power().rails(), HIGH);
                ensure_eq!(m.power().bpwrg(), !suspended);
            }
            startup(&mut m)?;
            ensure!(m.kicks() >= kicks + 5);
            ensure_eq!(m.power().presses(), 1);
        }
    }
    let expected = match scenario {
        External | ButtonReset | SuspendReset => Some(Reset::External),
        Watchdog => Some(Reset::Watchdog),
        _ => None,
    };
    ensure!(m.resets().iter().map(|(_, cause)| *cause).eq(expected));
    ensure_eq!(boot_count(&m), 1 + u32::from(expected.is_some()));
    ensure_eq!(m.power().stale_reads(), 0);
    ensure_eq!(m.power().overlaps(), 0);
    ensure_eq!(m.battery().unmodeled_pack_writes(), 0);
    identity(&mut m)?;
    println!(
        "{scenario:?}: {} instructions, {} MMIO, {} watchdog kicks",
        m.instructions(),
        m.mmio_count(),
        m.kicks()
    );
    Ok(())
}
