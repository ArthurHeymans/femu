//! Seeded random host transitions and board events for the release image.

use std::env;

use femu_mec1653::{Fill, Machine, Reset};

use crate::charge::charge_invariants;
use crate::ec0::{ec_read, identity, startup};
use crate::{HIGH, LOW, MS, TE_PATH, advance, exploring, run_for, settle};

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
    for seed in first..first + count {
        println!(
            "{}",
            random_run(flash, seed.wrapping_mul(0x9e37_79b9_7f4a_7c15))?
        );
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

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Host {
    Off,
    S0,
    S3,
}

/// One seeded run: valid random host transitions and board events over
/// about a second, checking after each event that:
/// - execution stays strict (no rejected access) and only injected resets happen,
/// - the watchdog keeps being serviced and ECSPI never reads stale data,
/// - S5->S0, S3->S0 and S0->S5 complete within fixed windows and S3 keeps
///   the suspend rails,
/// - an EC reset in settled S0 keeps S0,
/// - 100 C in S0 shuts the board down,
/// - EC RAM 0x46 reports AC and lid within 4 ms,
/// - the host interface still answers identity reads at the end.
fn random_run(flash: &[u8], seed: u64) -> Result<String, String> {
    let mut rng = Rng(seed | 1);
    // Undriven bits draw from their own stream, also fixed by the seed.
    let mut m = exploring(flash, Fill::Random(seed.rotate_left(17) | 1))?;
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    let (mut host, mut ac, mut lid, mut present) = (Host::Off, true, true, [true, true]);
    // Firmware and OS take far longer than this before a host can ask for
    // S3 or S5. Sooner requests land inside the 50 ms power-button pulse,
    // which the sequencer treats as a stuck sleep line and powers off.
    let mut awake_since = 0;
    const MIN_S0_NS: u64 = 200 * MS;
    let mut resets = 0;
    let mut log = Vec::new();
    for _ in 0..40 {
        let kicks = m.kicks();
        let gap = (5 + u64::from(rng.below(35))) * MS;
        let next = m.now_ns() + gap;
        advance(&mut m, next)?;
        let event = rng.below(9);
        let fail =
            |what: &str, log: &[String]| Err(format!("seed {seed:#x}: {what} after {:?}", log));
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
            (0 | 1, Host::S0) if m.now_ns() - awake_since < MIN_S0_NS => continue,
            (0, Host::Off) => {
                m.power().wake(0, 2);
                log.push(format!("{}ms button", m.now_ns() / MS));
                if !settle(&mut m, 150 * MS, |m| {
                    m.power().bpwrg() && m.power().rails() == HIGH
                })? {
                    return fail("S5->S0 incomplete", &log);
                }
                host = Host::S0;
                awake_since = m.now_ns();
            }
            (0, Host::S0) => {
                m.power().set_sleep(false, true);
                log.push(format!("{}ms S3", m.now_ns() / MS));
                // BPWRG drops with SLP_S3# in the board model, so it says
                // nothing about the firmware. The EC's part of S3 is to keep
                // the suspend rails up; the resume step checks the rest.
                let end = m.now_ns() + 30 * MS;
                while m.now_ns() < end {
                    let next = m.now_ns() + 100_000;
                    advance(&mut m, next)?;
                    if m.power().rails() != HIGH {
                        let now = state(&mut m);
                        return fail(&format!("suspend rails dropped in S3 ({now})"), &log);
                    }
                }
                host = Host::S3;
            }
            (0, Host::S3) => {
                m.power().wake(0x10, 0);
                log.push(format!("{}ms resume", m.now_ns() / MS));
                let before = state(&mut m);
                if !settle(&mut m, 150 * MS, |m| m.power().bpwrg())? {
                    let after = state(&mut m);
                    return fail(&format!("S3->S0 incomplete ({before} -> {after})"), &log);
                }
                host = Host::S0;
                awake_since = m.now_ns();
            }
            (1, Host::S0 | Host::S3) => {
                m.power().set_sleep(false, false);
                log.push(format!("{}ms S5", m.now_ns() / MS));
                if !settle(&mut m, 60 * MS, |m| m.power().rails() == LOW)? {
                    return fail("S0->S5 incomplete", &log);
                }
                host = Host::Off;
            }
            (2, _) if !ac || present.contains(&true) => {
                ac = !ac;
                m.power().set_ac(ac);
                log.push(format!("{}ms ac={ac}", m.now_ns() / MS));
            }
            (3, _) => {
                lid = !lid;
                m.power().set_lid(lid);
                log.push(format!("{}ms lid={lid}", m.now_ns() / MS));
            }
            (4, _) => {
                let (col, row) = (rng.below(16), rng.below(8));
                m.key(col, row, true);
                run_for(&mut m, 30 * MS)?;
                m.key(col, row, false);
                log.push(format!("{}ms key {col},{row}", m.now_ns() / MS));
            }
            (5, Host::S0) => {
                m.thermal().set_temp(100);
                log.push(format!("{}ms 100C", m.now_ns() / MS));
                let shut = settle(&mut m, 250 * MS, |m| m.power().rails() == LOW)?;
                m.thermal().set_temp(40);
                if !shut {
                    return fail("no thermal shutdown", &log);
                }
                host = Host::Off;
            }
            (6, _) => {
                let slot = usize::from(rng.below(2));
                if ac || present[1 - slot] || !present[slot] {
                    present[slot] = !present[slot];
                    m.battery().set_present(slot, present[slot]);
                    m.power().set_battery(present.contains(&true));
                    log.push(format!("{}ms bat{slot}={}", m.now_ns() / MS, present[slot]));
                }
            }
            (7, _) => {
                let settled_s0 = host == Host::S0 && m.now_ns() - awake_since >= MIN_S0_NS;
                m.reset(Reset::External);
                resets += 1;
                log.push(format!("{}ms reset", m.now_ns() / MS));
                run_for(&mut m, 35 * MS)?;
                startup(&mut m)?;
                // The firmware keeps the rails only once S0 qualification has
                // retained them in VBAT; a reset during power-on turns the
                // board off by design. Read the host state back.
                let (rails, good) = (m.power().rails(), m.power().bpwrg());
                if settled_s0 && !(rails == HIGH && good) {
                    return fail("EC reset in S0 lost S0", &log);
                }
                host = match (rails, good, host) {
                    (HIGH, true, _) => Host::S0,
                    (HIGH, false, Host::S3) => Host::S3,
                    (LOW, false, _) => Host::Off,
                    _ => return fail("EC reset left an unexpected power state", &log),
                };
            }
            _ => continue,
        }
        if m.resets().len() != resets || m.resets().iter().any(|r| r.1 != Reset::External) {
            return fail("unexpected reset", &log);
        }
        if m.power().stale_reads() != 0 || m.power().overlaps() != 0 {
            return fail("ECSPI stale read or overlap", &log);
        }
        run_for(&mut m, 4 * MS)?;
        if m.kicks() <= kicks && event != 7 {
            return fail("watchdog not serviced", &log);
        }
        let flags = ec_read(&mut m, 0x46)? & 0x14;
        if flags != u8::from(ac) * 16 + u8::from(lid) * 4 {
            return fail(
                &format!("EC RAM 0x46 = {flags:#x}, ac={ac} lid={lid}"),
                &log,
            );
        }
    }
    identity(&mut m)?;
    if m.resets().len() != resets || m.power().stale_reads() != 0 || m.power().overlaps() != 0 {
        return Err(format!("seed {seed:#x}: reset or ECSPI fault at the end"));
    }
    // AC and pack changes go through the charging policy too.
    charge_invariants(&mut m).map_err(|e| format!("seed {seed:#x}: {e}"))?;
    Ok(format!(
        "seed {seed:#x}: {} events, {} ms, final {host:?}",
        log.len(),
        m.now_ns() / MS
    ))
}
