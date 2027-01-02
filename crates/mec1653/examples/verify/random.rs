//! Seeded random host transitions and board events for the release image.

use std::env;

use femu_mec1653::{Fill, Machine, Reset};

use crate::charge::charge_invariants;
use crate::ec0::{ac_lid, identity, startup};
use crate::{BUTTON, HIGH, LOW, MS, TE_PATH, advance, exploring, in_s0, run_for, settle};

/// `FEMU_RANDOM_SEEDS` runs (default 32), from seed index
/// `FEMU_RANDOM_FIRST` (default 1).
pub fn run(flash: &[u8]) -> Result<(), String> {
    let var = |name: &str, default: u64| {
        env::var(name).map_or(Ok(default), |n| {
            n.parse().map_err(|e| format!("{name}: {e}"))
        })
    };
    let count = var("FEMU_RANDOM_SEEDS", 32)?;
    let first = var("FEMU_RANDOM_FIRST", 1)?;
    if count == 0 {
        return Err("FEMU_RANDOM_SEEDS must be at least 1".into());
    }
    for i in 0..count {
        let index = first
            .checked_add(i)
            .ok_or("FEMU_RANDOM_FIRST + FEMU_RANDOM_SEEDS overflows")?;
        let seed = index.wrapping_mul(0x9e37_79b9_7f4a_7c15);
        let summary = random_run(flash, seed).map_err(|e| format!("seed {seed:#x}: {e}"))?;
        println!("seed {seed:#x}: {summary}");
    }
    println!("random: {count} seeds passed");
    Ok(())
}

/// Deterministic xorshift64* stream; the seed alone reproduces a run.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: u8) -> u8 {
        u8::try_from(self.next() % u64::from(n)).expect("remainder below a u8")
    }
}

/// Firmware and OS take far longer than this before a host can ask for S3
/// or S5. Sooner requests land inside the 50 ms power-button pulse, which
/// the sequencer treats as a stuck sleep line and powers off.
const MIN_S0_NS: u64 = 200 * MS;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Host {
    Off,
    S0 { since_ns: u64 },
    S3,
}

impl Host {
    /// The board signals match the host state: rails and power good.
    /// BPWRG drops with SLP_S3# in the board model, so S3 has it low.
    fn check(self, m: &mut Machine) -> Result<(), String> {
        let (rails, good) = (m.power().rails(), m.power().bpwrg());
        let want = match self {
            Host::Off => (LOW, false),
            Host::S0 { .. } => (HIGH, true),
            Host::S3 => (HIGH, false),
        };
        ensure_eq!((rails, good), want, "board in {self:?}");
        Ok(())
    }

    /// In S0 long enough for the host to ask for S3 or S5.
    fn settled_s0(self, now_ns: u64) -> bool {
        matches!(self, Host::S0 { since_ns } if now_ns - since_ns >= MIN_S0_NS)
    }
}

/// What a step of a run does; drawn uniformly.
#[derive(Clone, Copy, Debug)]
enum Event {
    /// Power button in Off, S3 in S0, resume in S3.
    Sleep,
    /// S5 from S0 or S3.
    Shutdown,
    Ac,
    Lid,
    Key,
    /// 100 C in S0.
    Hot,
    Battery,
    /// An external EC reset.
    Reset,
    Idle,
}

const EVENTS: [Event; 9] = [
    Event::Sleep,
    Event::Shutdown,
    Event::Ac,
    Event::Lid,
    Event::Key,
    Event::Hot,
    Event::Battery,
    Event::Reset,
    Event::Idle,
];

/// One seeded run: valid random host transitions and board events over
/// about a second, checking after each event that:
/// - execution stays strict (no rejected access) and only injected resets happen,
/// - the board's rails and power good match the host state,
/// - the watchdog keeps being serviced and ECSPI never reads stale data,
/// - S5->S0, S3->S0 and S0->S5 complete within fixed windows and S3 keeps
///   the suspend rails,
/// - an EC reset keeps Off, S3 and settled S0,
/// - 100 C in S0 shuts the board down,
/// - EC RAM 0x46 reports AC and lid within 4 ms,
/// - and at the end the charging invariants and identity reads.
fn random_run(flash: &[u8], seed: u64) -> Result<String, String> {
    let mut rng = Rng(seed | 1);
    // Undriven bits draw from their own stream, also fixed by the seed.
    let mut m = exploring(flash, Fill::Random(seed.rotate_left(17) | 1))?;
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    let (mut host, mut ac, mut lid, mut present) = (Host::Off, true, true, [true, true]);
    let mut resets = 0;
    let mut log = Vec::new();
    for _ in 0..40 {
        let kicks = m.kicks();
        run_for(&mut m, (5 + u64::from(rng.below(35))) * MS)?;
        let count = u8::try_from(EVENTS.len()).expect("fewer than 256 events");
        let event = EVENTS[usize::from(rng.below(count))];
        let now = m.now_ns();
        let state = |m: &mut Machine| {
            let p = m.power();
            format!(
                "rails={:?} bpwrg={} presses={} te44={:#x} te49={:#x} te4a={:#x} path={:#x}",
                p.rails(),
                p.bpwrg(),
                p.presses(),
                p.register(0x44),
                p.register(0x49),
                p.register(0x4a),
                p.register(TE_PATH)
            )
        };
        match (event, host) {
            (Event::Sleep | Event::Shutdown, Host::S0 { .. }) if !host.settled_s0(now) => continue,
            (Event::Sleep, Host::Off) => {
                m.power().wake(0, BUTTON);
                log.push(format!("{}ms button", now / MS));
                let on = settle(&mut m, 150 * MS, in_s0)?;
                ensure!(on, "S5->S0 incomplete after {log:?}");
                host = Host::S0 {
                    since_ns: m.now_ns(),
                };
            }
            (Event::Sleep, Host::S0 { .. }) => {
                m.power().set_sleep(false, true);
                log.push(format!("{}ms S3", now / MS));
                // The EC's part of S3 is to keep the suspend rails up; the
                // resume step checks the rest.
                let end = m.now_ns() + 30 * MS;
                while m.now_ns() < end {
                    run_for(&mut m, 100_000)?;
                    let up = m.power().rails() == HIGH;
                    ensure!(
                        up,
                        "suspend rails dropped in S3 ({}) after {log:?}",
                        state(&mut m)
                    );
                }
                host = Host::S3;
            }
            (Event::Sleep, Host::S3) => {
                m.power().wake(0x10, 0);
                log.push(format!("{}ms resume", now / MS));
                let before = state(&mut m);
                let up = settle(&mut m, 150 * MS, |m| m.power().bpwrg())?;
                ensure!(
                    up,
                    "S3->S0 incomplete ({before} -> {}) after {log:?}",
                    state(&mut m)
                );
                host = Host::S0 {
                    since_ns: m.now_ns(),
                };
            }
            (Event::Shutdown, Host::S0 { .. } | Host::S3) => {
                m.power().set_sleep(false, false);
                log.push(format!("{}ms S5", now / MS));
                let off = settle(&mut m, 60 * MS, |m| m.power().rails() == LOW)?;
                ensure!(off, "S0->S5 incomplete after {log:?}");
                host = Host::Off;
            }
            (Event::Ac, _) if !ac || present.contains(&true) => {
                ac = !ac;
                m.power().set_ac(ac);
                log.push(format!("{}ms ac={ac}", now / MS));
            }
            (Event::Lid, _) => {
                lid = !lid;
                m.power().set_lid(lid);
                log.push(format!("{}ms lid={lid}", now / MS));
            }
            (Event::Key, _) => {
                let (col, row) = (rng.below(16), rng.below(8));
                m.key(col, row, true);
                run_for(&mut m, 30 * MS)?;
                m.key(col, row, false);
                log.push(format!("{}ms key {col},{row}", m.now_ns() / MS));
            }
            (Event::Hot, Host::S0 { .. }) => {
                m.thermal().set_temp(100);
                log.push(format!("{}ms 100C", now / MS));
                let shut = settle(&mut m, 250 * MS, |m| m.power().rails() == LOW)?;
                m.thermal().set_temp(40);
                ensure!(
                    shut,
                    "no thermal shutdown ({}, duty {}) after {log:?}",
                    state(&mut m),
                    m.thermal().duty()
                );
                host = Host::Off;
            }
            (Event::Battery, _) => {
                let slot = usize::from(rng.below(2));
                if ac || present[1 - slot] || !present[slot] {
                    present[slot] = !present[slot];
                    m.battery().set_present(slot, present[slot]);
                    m.power().set_battery(present.contains(&true));
                    log.push(format!("{}ms bat{slot}={}", now / MS, present[slot]));
                }
            }
            (Event::Reset, _) => {
                m.reset(Reset::External);
                resets += 1;
                log.push(format!("{}ms reset", now / MS));
                run_for(&mut m, 35 * MS)?;
                startup(&mut m)?;
                // The firmware keeps the rails only once S0 qualification
                // has retained them in VBAT; a reset during power-on turns
                // the board off by design.
                if let Host::S0 { .. } = host
                    && !host.settled_s0(now)
                    && !in_s0(&mut m)
                {
                    host = Host::Off;
                }
            }
            _ => continue,
        }
        host.check(&mut m)
            .map_err(|e| format!("{e} ({}) after {log:?}", state(&mut m)))?;
        let expected =
            m.resets().len() == resets && m.resets().iter().all(|r| r.1 == Reset::External);
        ensure!(expected, "unexpected reset after {log:?}");
        let ecspi = m.power().stale_reads() == 0 && m.power().overlaps() == 0;
        ensure!(ecspi, "ECSPI stale read or overlap after {log:?}");
        run_for(&mut m, 4 * MS)?;
        let serviced = m.kicks() > kicks || matches!(event, Event::Reset);
        ensure!(serviced, "watchdog not serviced after {log:?}");
        ensure_eq!(ac_lid(&mut m)?, (ac, lid), "EC RAM 0x46 after {log:?}");
    }
    identity(&mut m)?;
    host.check(&mut m)?;
    ensure_eq!(m.resets().len(), resets, "resets at the end");
    ensure!(
        m.power().stale_reads() == 0 && m.power().overlaps() == 0,
        "ECSPI fault at the end"
    );
    // AC and pack changes go through the charging policy too.
    charge_invariants(&mut m)?;
    Ok(format!(
        "{} events, {} ms, final {host:?}",
        log.len(),
        m.now_ns() / MS
    ))
}
