//! Charging scenarios for the release image: pack order, stop requests,
//! unplug, heat, a missing charger, S5, USB-PD contracts, and the invariants
//! every one of them shares.

use femu_mec1653::pd::Adapter;
use femu_mec1653::power::CompanionLink;
use femu_mec1653::{
    Fill, Machine, Reset, SBS_FULLY_CHARGED, SBS_FULLY_DISCHARGED, SBS_OVER_CHARGED_ALARM,
    SBS_OVER_TEMP_ALARM, SBS_TERMINATE_CHARGE_ALARM,
};

use crate::ec0::{ec_read, identity, startup};
use crate::stock::check_stock_pd_driver;
use crate::{
    BUTTON, LOW, MS, PATH_BT0, PATH_BT1, PATH_NONE, TE_PATH, advance, exploring, in_s0, run_for,
    settle, settle_or,
};

/// BQ25700A registers (TI SLUSCQ8A Table 6).
const CHARGE_OPTION0: u8 = 0x12;
const CHARGE_CURRENT: u8 = 0x14;
const MAX_CHARGE_VOLTAGE: u8 = 0x15;
pub const IIN_HOST: u8 = 0x3f;
/// ChargeOption0 bit 0.
const CHRG_INHIBIT: u16 = 1;
/// ChargeOption0 bits 14:13: the charger watchdog. 0b11 is 175 s, the POR
/// value; 0b00 disables it (SLUSCQ8A Table 7).
const WDTMR_ADJ: u16 = 0b11 << 13;
/// IIN_HOST at POR (SLUSCQ8A Figure 29).
const IIN_POR: u16 = 0x4100;
/// IIN_HOST on AC with no USB-PD contract, as stock writes it.
const IIN_NO_CONTRACT: u16 = 0x0900;
/// The largest IIN_HOST stock writes: 65 W, asleep.
const IIN_MAX: u16 = 0x3e00;
/// Stock's charge current cap in S0 without a contract.
const LOW_CAP_MA: u16 = 1000;
/// MaxChargeVoltage for stock's fixed 12600 mV, in 16 mV steps.
const BT_MV: u16 = 12_592;

/// Input current limit IIN_HOST programs: 50 mA steps in bits 14:8 plus a
/// 50 mA offset (SLUSCQ8A §8.6.6.1).
fn iin_ma(word: u16) -> u32 {
    u32::from((word >> 8) & 0x7f) * 50 + 50
}

/// BQ25700A POR values (TI SLUSCQ8A §8.6, 3-cell strap) put through the
/// N24HT37W init table at flash 0x315c0: `{reg, keep mask, set}`; 0x3d and
/// 0x3e are written without a read. Stock also ORs ProchotOption0 bit 4
/// from GPIO062, an undriven input here, so that bit is not checked.
#[expect(
    clippy::identity_op,
    reason = "kept as POR & keep | set to match the stock init table"
)]
const CHARGER_INIT: [(u8, u16); 7] = [
    (CHARGE_OPTION0, (0xe20e & 0x7fde) | 0x0210),
    (0x30, 0x0211 & 0xfffe),
    (0x31, (0x02b7 & 0x3f7d) | 0xc000),
    (0x33, (0x4a54 & 0x01e7) | 0x4000),
    (0x34, (0x8120 & 0x0080) | 0x2638),
    (0x3d, 0),
    (0x3e, 0x2800),
];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Pack {
    /// Internal.
    Bt0,
    /// Removable.
    Bt1,
}

impl Pack {
    fn slot(self) -> usize {
        match self {
            Pack::Bt0 => 0,
            Pack::Bt1 => 1,
        }
    }

    fn path(self) -> u8 {
        match self {
            Pack::Bt0 => PATH_BT0,
            Pack::Bt1 => PATH_BT1,
        }
    }
}

/// The USB-PD adapters stock knows a limit for.
#[derive(Clone, Copy, Debug)]
enum Contract {
    W65,
    W45,
}

impl Contract {
    fn adapter(self) -> Adapter {
        Adapter::watts(match self {
            Contract::W65 => 65,
            Contract::W45 => 45,
        })
    }

    /// IIN_HOST in S0 (stock).
    fn iin_s0(self) -> u16 {
        match self {
            Contract::W65 => 0x3c00,
            Contract::W45 => 0x2900,
        }
    }

    /// IIN_HOST before S0 (stock).
    fn iin_asleep(self) -> u16 {
        match self {
            Contract::W65 => IIN_MAX,
            Contract::W45 => 0x2a00,
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Charge {
    /// Off (S5) on AC: charge, at the 2200 mA asleep cap, as stock does.
    Off,
    /// A USB-PD contract: stock's IIN_HOST for it, then a second adapter.
    Pd(Contract),
    /// Booted to S0 first.
    S0(S0Charge),
    /// The EC resets while a pack charges, and the ThinkEngine is silent for
    /// this many microseconds after it: the charger still stops first.
    Reset { silent_us: u64 },
    /// The EC resets while a pack charges, and for two seconds the bus is too
    /// slow to stop the charger: the pack stays with it.
    SlowReset,
}

#[derive(Clone, Copy, Debug)]
enum S0Charge {
    /// AC, BT0 at 75 % and BT1 at 48 %: charge BT0 first (stock 0x4ac8)
    /// at its request under the S0 cap, and tell the host.
    Order,
    /// BT0 charges until it reports full, then BT1, then stop.
    Switch,
    /// Each way a pack asks to stop, alone, stops charging it; clearing
    /// it resumes.
    StopRequests,
    /// The charging pack's replies all fail PEC: stop on stale data.
    BadPec,
    /// BT1 charging (BT0 full); BT0 then asks for charge again: keep
    /// charging BT1 while it asks (stock 0x5234).
    Sticky,
    /// On battery, BT1 reports empty: switch straight to BT0.
    BatterySwitch,
    /// AC removed while charging, then restored.
    Unplug,
    /// AC removed while idle on 0x90 with both packs full.
    UnplugIdle,
    /// 100 C while charging: stop charging and stay stopped.
    Hot,
    /// The charger does not answer: never route a pack to charge.
    NoCharger,
    /// 70 s of charging: ChargeCurrent rewritten at most 60 s apart.
    Long,
}

impl S0Charge {
    /// Boot on AC with both packs asking: BT0 charges first.
    fn starts_on_bt0(self) -> bool {
        use S0Charge::*;
        match self {
            Order | StopRequests | BadPec | Unplug | Hot | Long => true,
            Switch | UnplugIdle | NoCharger | BatterySwitch | Sticky => false,
        }
    }
}

pub fn run(flash: &[u8]) -> Result<(), String> {
    use S0Charge::*;
    let s0 = [
        Order,
        Switch,
        StopRequests,
        BadPec,
        Sticky,
        BatterySwitch,
        Unplug,
        UnplugIdle,
        Hot,
        NoCharger,
    ]
    .map(Charge::S0);
    let rest = [
        Charge::Off,
        Charge::Pd(Contract::W65),
        Charge::Pd(Contract::W45),
        Charge::Reset { silent_us: 0 },
        Charge::Reset { silent_us: 1_000 },
        Charge::Reset { silent_us: 30_000 },
        Charge::SlowReset,
    ];
    for s in s0.into_iter().chain(rest) {
        for fill in [Fill::Zeros, Fill::Ones] {
            charge(flash, s, fill).map_err(|e| format!("{s:?} {fill:?}: {e}"))?;
        }
    }
    Ok(())
}

/// 70 s of simulated time, about 14 minutes. The refresh does not depend on
/// undriven inputs, so one fill.
pub fn run_long(flash: &[u8]) -> Result<(), String> {
    let fill = Fill::Zeros;
    charge(flash, Charge::S0(S0Charge::Long), fill).map_err(|e| format!("Long {fill:?}: {e}"))
}

fn charge(flash: &[u8], scenario: Charge, fill: Fill) -> Result<(), String> {
    let mut m = match scenario {
        Charge::Off => off(flash, fill)?,
        Charge::Pd(contract) => pd(flash, fill, contract)?,
        Charge::S0(s) => s0(flash, fill, s)?,
        Charge::Reset { silent_us } => reset(flash, fill, silent_us)?,
        Charge::SlowReset => slow_reset(flash, fill)?,
    };
    charge_invariants(&mut m)?;
    let paths = routes(&mut m);
    let writes = m.battery().charger().writes.len();
    println!("{scenario:?} {fill:?}: path {paths:02x?}, {writes} charger writes");
    Ok(())
}

fn reset(flash: &[u8], fill: Fill, silent_us: u64) -> Result<Machine, String> {
    let mut m = off(flash, fill)?;
    wait_charging(&mut m, Some(Pack::Bt0), 500 * MS)?;
    m.reset(Reset::External);
    if silent_us > 0 {
        m.power().set_companion(CompanionLink::NoReply);
        run_for(&mut m, silent_us * 1_000)?;
        m.power().set_companion(CompanionLink::Responding);
    }
    run_for(&mut m, 500 * MS)?;
    wait_charging(&mut m, Some(Pack::Bt0), 1_000 * MS)?;
    Ok(m)
}

fn slow_reset(flash: &[u8], fill: Fill) -> Result<Machine, String> {
    let mut m = off(flash, fill)?;
    wait_charging(&mut m, Some(Pack::Bt0), 500 * MS)?;
    m.reset(Reset::External);
    m.battery().set_delay(2 * MS);
    run_for(&mut m, 2_000 * MS)?;
    ensure!(!charger_stopped(&mut m), "the bus was fast enough");
    ensure_eq!(
        m.power().register(TE_PATH),
        PATH_BT0,
        "route while charging"
    );
    m.battery().set_delay(MS / 20);
    wait_charging(&mut m, Some(Pack::Bt0), 5_000 * MS)?;
    Ok(m)
}

fn boot_s0(flash: &[u8], fill: Fill, setup: impl FnOnce(&mut Machine)) -> Result<Machine, String> {
    let mut m = exploring(flash, fill)?;
    setup(&mut m);
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    advance(&mut m, 35 * MS)?;
    m.power().wake(0, BUTTON);
    advance(&mut m, 150 * MS)?;
    ensure!(in_s0(&mut m), "not in S0");
    Ok(m)
}

fn routes(m: &mut Machine) -> Vec<u8> {
    m.power().path_writes().iter().map(|p| p.1).collect()
}

/// The last value written to `reg` in `writes`.
fn last_write(writes: &[(u64, u8, u16)], reg: u8) -> Option<u16> {
    writes.iter().rev().find(|w| w.1 == reg).map(|w| w.2)
}

fn last_iin(m: &mut Machine) -> Option<u16> {
    last_write(&m.battery().charger().writes, IIN_HOST)
}

/// Run until the firmware has handled the TPS65988 interrupt and written
/// IIN_HOST again, and the last value is `want`. That takes ~10 ms; the 1 s
/// poll alone misses the window.
fn expect_iin(m: &mut Machine, want: u16, what: &str) -> Result<(), String> {
    let since = m.now_ns();
    let done = settle(m, 100 * MS, |m| {
        let c = m.battery().charger();
        let fresh = c.writes.iter().any(|w| w.0 > since && w.1 == IIN_HOST);
        fresh && last_iin(m) == Some(want) && !m.battery().pd().irq()
    })?;
    ensure!(
        done,
        "{what}: IIN_HOST {:x?}, want {want:#06x}",
        last_iin(m)
    );
    Ok(())
}

/// Like `expect_iin` for an event that must not change the limit: the
/// interrupt is handled and IIN_HOST still holds `want`.
fn expect_iin_held(m: &mut Machine, want: u16, what: &str) -> Result<(), String> {
    let handled = settle(m, 100 * MS, |m| !m.battery().pd().irq())?;
    ensure!(handled, "{what}: PD interrupt not handled");
    ensure_eq!(last_iin(m), Some(want), "{what}: IIN_HOST");
    Ok(())
}

fn off(flash: &[u8], fill: Fill) -> Result<Machine, String> {
    let mut m = exploring(flash, fill)?;
    // BT0 asks 2700 mA, above the 2200 mA asleep cap.
    m.battery()
        .set_request(Pack::Bt0.slot(), Some((2_700, 12_600)));
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    wait_charging(&mut m, Some(Pack::Bt0), 1_000 * MS)?;
    ensure_eq!(m.power().rails(), LOW, "not off");
    // The asleep cap in 64 mA steps.
    ensure_eq!(m.battery().charger().charge_ma, 2176);
    // Turning on keeps the same pack and drops to the S0 cap.
    m.power().wake(0, BUTTON);
    settle_or(
        &mut m,
        500 * MS,
        |m| m.battery().charger().charge_ma == 960 && in_s0(m),
        "S0 cap not applied after power-on",
    )?;
    ensure_eq!(m.power().register(TE_PATH), PATH_BT0);
    Ok(m)
}

fn pd(flash: &[u8], fill: Fill, contract: Contract) -> Result<Machine, String> {
    // BT0 full: BT1 charges, asking 2700 mA, above the 1000 mA low cap.
    let mut m = boot_s0(flash, fill, |m| {
        m.battery().set_remaining(Pack::Bt0.slot(), 2_400);
        m.battery().pd().attach(1, contract.adapter());
    })?;
    let full = settle(&mut m, 3_000 * MS, |m| {
        m.battery().charger().charge_ma == 2688 && m.power().register(TE_PATH) == PATH_BT1
    })?;
    let iin = last_iin(&mut m);
    ensure!(
        full && iin == Some(contract.iin_s0()),
        "IIN_HOST {iin:x?}, charge {} mA, want {:#06x} then 2688 mA",
        m.battery().charger().charge_ma,
        contract.iin_s0()
    );
    // A current above the low cap waits for the contract's limit: before
    // the contract is read IIN_HOST is the no-contract limit.
    let c = m.battery().charger();
    let big = c
        .writes
        .iter()
        .position(|w| w.1 == CHARGE_CURRENT && w.2 > LOW_CAP_MA);
    let limit = big.and_then(|i| last_write(&c.writes[..i], IIN_HOST));
    ensure!(
        limit.is_some_and(|v| [contract.iin_asleep(), contract.iin_s0()].contains(&v)),
        "charge above the low cap with IIN_HOST {limit:x?}"
    );
    check_stock_pd_driver(&mut m)?;
    // Two adapters, each one on either port: the weaker contract sets the
    // limit. That is the Rust firmware's policy; stock, not in S0, kept
    // 0x3e00 after 45 W was added on port 0 (measured).
    let (w65, w45) = (Contract::W65, Contract::W45);
    if let Contract::W45 = contract {
        // The stronger adapter attached last does not win.
        m.battery().pd().attach(0, w65.adapter());
        expect_iin_held(&mut m, w45.iin_s0(), "65 W added on port 0")?;
        m.battery().pd().detach(0);
        expect_iin_held(&mut m, w45.iin_s0(), "port 0 detached")?;
        m.battery().pd().attach(1, w65.adapter());
        expect_iin(&mut m, w65.iin_s0(), "65 W on port 1")?;
    }
    let steps = [
        ("45 W added on port 0", 0, Some(w45), w45.iin_s0()),
        ("port 0 detached", 0, None, w65.iin_s0()),
        ("port 1 detached", 1, None, IIN_NO_CONTRACT),
        ("65 W on port 0", 0, Some(w65), w65.iin_s0()),
        ("45 W added on port 1", 1, Some(w45), w45.iin_s0()),
        ("port 1 detached", 1, None, w65.iin_s0()),
        ("port 0 detached", 0, None, IIN_NO_CONTRACT),
    ];
    for (what, port, adapter, want) in steps {
        match adapter {
            Some(a) => m.battery().pd().attach(port, a.adapter()),
            None => m.battery().pd().detach(port),
        }
        expect_iin(&mut m, want, what)?;
        if adapter.is_some_and(|a| matches!(a, Contract::W45)) {
            // The low cap holds until the charger acknowledged the new limit.
            settle_or(
                &mut m,
                30 * MS,
                |m| m.battery().charger().charge_ma == 2688,
                &format!("{what}: charge not back"),
            )?;
        }
    }
    // The contract goes, AC stays (another source): the low cap.
    settle_or(
        &mut m,
        3_000 * MS,
        |m| m.battery().charger().charge_ma == 960,
        "low cap not applied without a contract",
    )?;
    // The whole log, renegotiation and detach included.
    check_stock_pd_driver(&mut m)?;
    println!(
        "Pd({contract:?}) {fill:?}: IIN_HOST {} mA, 2688 mA into BT1; {} mA with both; {} mA and 960 mA without contract",
        iin_ma(contract.iin_s0()),
        iin_ma(Contract::W45.iin_s0()),
        iin_ma(IIN_NO_CONTRACT)
    );
    Ok(m)
}

/// Run until the charger and power path settle on `pack` (None: no charging).
fn wait_charging(m: &mut Machine, pack: Option<Pack>, within_ns: u64) -> Result<(), String> {
    let path = pack.map_or(PATH_NONE, Pack::path);
    let done = settle(m, within_ns, |m| {
        m.power().register(TE_PATH) == path && charger_stopped(m) != pack.is_some()
    })?;
    let c = m.battery().charger();
    ensure!(
        done,
        "expected {pack:?}: path={:#x} charger {:#x}/{} mA, packs {:?} {:?}",
        m.power().register(TE_PATH),
        c.charge_option0,
        c.charge_ma,
        m.battery().pack(0),
        m.battery().pack(1)
    );
    Ok(())
}

/// The charger is inhibited or programmed to 0 mA.
fn charger_stopped(m: &mut Machine) -> bool {
    let c = m.battery().charger();
    c.charge_ma == 0 || c.charge_option0 & CHRG_INHIBIT != 0
}

fn enables_charge(reg: u8, value: u16) -> bool {
    (reg == CHARGE_OPTION0 && value & CHRG_INHIBIT == 0) || (reg == CHARGE_CURRENT && value != 0)
}

/// Stop charging within `within_ns`, and write nothing that enables it
/// again for `hold_ns` while the cause persists.
fn stops(m: &mut Machine, within_ns: u64, hold_ns: u64, what: &str) -> Result<(), String> {
    ensure!(
        settle(m, within_ns, charger_stopped)?,
        "still charging after {what}"
    );
    let since = m.now_ns();
    run_for(m, hold_ns)?;
    let c = m.battery().charger();
    let resumed = c
        .writes
        .iter()
        .find(|w| w.0 > since && enables_charge(w.1, w.2));
    ensure!(
        resumed.is_none(),
        "charge enabled again during {what}: {resumed:x?}"
    );
    Ok(())
}

/// Checks every charging scenario shares, on the timestamped histories of
/// charger writes and committed power paths.
pub fn charge_invariants(m: &mut Machine) -> Result<(), String> {
    let c = m.battery().charger();
    let first_current = c
        .writes
        .iter()
        .position(|&(_, r, v)| r == CHARGE_CURRENT && v != 0);
    if let Some(i) = first_current {
        // Stock's init writes come before any charge current.
        for (reg, value) in CHARGER_INIT {
            let ignored = match reg {
                0x33 => 0x10, // GPIO062-dependent in stock
                CHARGE_OPTION0 => CHRG_INHIBIT,
                _ => 0,
            };
            let seen = c.writes[..i]
                .iter()
                .any(|&(_, r, v)| r == reg && v & !ignored == value & !ignored);
            ensure!(seen, "init {reg:#x}={value:#06x} missing before charging");
        }
        // SLUSCQ8A §8.6.4: write the voltage before the current.
        let voltage = last_write(&c.writes[..i], MAX_CHARGE_VOLTAGE);
        ensure_eq!(
            voltage,
            Some(BT_MV),
            "MaxChargeVoltage before ChargeCurrent"
        );
    }
    let mut iin = IIN_POR;
    let mut ma = 0;
    for &(t, reg, v) in &c.writes {
        match reg {
            // Disabling the watchdog would let a hung firmware charge on.
            CHARGE_OPTION0 => ensure_eq!(v & WDTMR_ADJ, WDTMR_ADJ, "watchdog at {t} ns"),
            MAX_CHARGE_VOLTAGE => ensure_eq!(v, BT_MV, "MaxChargeVoltage at {t} ns"),
            CHARGE_CURRENT => ma = v,
            IIN_HOST => iin = v,
            _ => {}
        }
        // A lower input limit with a higher current is safe (input DPM cuts
        // the charge); POR or more than stock's largest limit is not.
        ensure!(
            ma <= LOW_CAP_MA || iin <= IIN_MAX,
            "IIN_HOST {iin:#06x} with {ma} mA at {t} ns"
        );
    }
    // Charger state as of time `t`: (inhibited, current) from the last
    // writes at or before `t`. POR is inhibited-unknown with 0 mA.
    let charger_at = |t: u64| {
        let until = c.writes.partition_point(|w| w.0 <= t);
        let last = |reg| last_write(&c.writes[..until], reg);
        (
            last(CHARGE_OPTION0).map(|v| v & CHRG_INHIBIT != 0),
            last(CHARGE_CURRENT).unwrap_or(0),
        )
    };
    // No pack is routed at POR.
    let paths: Vec<(u64, u8)> = [(0, PATH_NONE)]
        .into_iter()
        .chain(m.power().path_writes().iter().copied())
        .collect();
    let route_at = |t: u64| paths.iter().rev().find(|&&(w, _)| w <= t).map(|p| p.1);
    for w in paths.windows(2) {
        let ((t0, from), (t1, to)) = (w[0], w[1]);
        ensure!(
            [PATH_NONE, PATH_BT0, PATH_BT1].contains(&to),
            "unknown route {to:#x} at {t1} ns"
        );
        let ac = m.power().ac_at(t1);
        // Stock's ladder 0x1d068: never directly between packs on AC.
        ensure!(
            !(ac && from != PATH_NONE && to != PATH_NONE && from != to),
            "direct pack switch on AC at {t1} ns"
        );
        // Detaching a pack on AC: the charger acknowledged an inhibit and
        // 0 mA first, so its current never loses the pack it flows into.
        // Stock's order is not measured.
        if from != PATH_NONE && to == PATH_NONE && ac {
            let (inhibited, ma) = charger_at(t1);
            ensure!(
                inhibited == Some(true) && ma == 0,
                "pack unrouted at {t1} ns while charging at {ma} mA"
            );
        }
        // Attaching a pack on AC from the no-pack route: the charger
        // acknowledged an inhibit with 0 mA, and the route held for stock's
        // three 20-tick ladder steps.
        if from == PATH_NONE && to != PATH_NONE && ac {
            let (inhibited, ma) = charger_at(t1);
            ensure!(
                inhibited == Some(true) && ma == 0,
                "pack attached at {t1} ns without an acknowledged inhibit"
            );
            ensure!(
                t1 - t0 >= 60 * MS,
                "pack attached {} us after leaving another",
                (t1 - t0) / 1000
            );
        }
    }
    // Every write that enables charge lands while a pack is routed.
    for &(t, r, v) in &c.writes {
        ensure!(
            !enables_charge(r, v) || matches!(route_at(t), Some(PATH_BT0 | PATH_BT1)),
            "charge enabled at {t} ns with no pack routed"
        );
    }
    ensure!(
        m.battery().unmodeled_pack_writes() == 0 && m.power().stale_reads() == 0,
        "unmodeled pack write or stale ECSPI read"
    );
    Ok(())
}

fn s0(flash: &[u8], fill: Fill, scenario: S0Charge) -> Result<Machine, String> {
    use S0Charge::*;
    let (bt0, bt1) = (Pack::Bt0.slot(), Pack::Bt1.slot());
    let mut m = boot_s0(flash, fill, |m| match scenario {
        Switch => {
            m.battery().set_remaining(bt0, 2_300);
            m.battery().set_remaining(bt1, 2_000);
        }
        UnplugIdle => {
            m.battery().set_remaining(bt0, 2_400);
            m.battery().set_remaining(bt1, 2_400);
        }
        Sticky => m.battery().set_remaining(bt0, 2_400),
        BatterySwitch => m.power().set_ac(false),
        // BT1 full so BT0 is the only pack to charge; otherwise BT1 takes
        // over while BT0 is stopped and keeps charging until it is full.
        StopRequests | BadPec => m.battery().set_remaining(bt1, 2_400),
        // Slot 2 on the battery bus is the charger.
        NoCharger => m.battery().set_present(2, false),
        _ => {}
    })?;
    if scenario.starts_on_bt0() {
        // Stock 0x4ac8: with no pack charging, BT0 first.
        wait_charging(&mut m, Some(Pack::Bt0), 500 * MS)?;
        // 1200 mA request under the 1000 mA S0 cap, 64 mA steps.
        ensure_eq!(m.battery().charger().charge_ma, 960);
        // The firmware reads each pack's current at its own pace.
        run_for(&mut m, 300 * MS)?;
        ensure!(
            m.battery().pack(bt0).is_some_and(|p| p.2 > 0),
            "BT0 not charging"
        );
        ensure!(
            m.battery().pack(bt1).is_some_and(|p| p.2 == 0),
            "BT1 not idle"
        );
        // EC RAM 0x38/0x39 bit 5: charging (coreboot h8 battery.asl).
        ensure_eq!(ec_read(&mut m, 0x38)? & 0x20, 0x20);
        ensure_eq!(ec_read(&mut m, 0x39)? & 0x20, 0);
    }
    match scenario {
        Order => {}
        Switch => {
            // Packs report full (ChargingCurrent 0, FULLY_CHARGED); the CV
            // taper that leads there is minutes of simulated time.
            wait_charging(&mut m, Some(Pack::Bt0), 500 * MS)?;
            m.battery().set_remaining(bt0, 2_400);
            wait_charging(&mut m, Some(Pack::Bt1), 500 * MS)?;
            m.battery().set_remaining(bt1, 2_400);
            wait_charging(&mut m, None, 500 * MS)?;
            let paths = routes(&mut m);
            ensure!(
                paths.ends_with(&[PATH_BT0, PATH_NONE, PATH_BT1, PATH_NONE]),
                "{paths:02x?}"
            );
        }
        StopRequests => {
            let cases = [
                ("FULLY_CHARGED", SBS_FULLY_CHARGED, None::<(u16, u16)>),
                ("OVER_CHARGED_ALARM", SBS_OVER_CHARGED_ALARM, None),
                ("TERMINATE_CHARGE_ALARM", SBS_TERMINATE_CHARGE_ALARM, None),
                ("OVER_TEMP_ALARM", SBS_OVER_TEMP_ALARM, None),
                ("ChargingCurrent 0", 0, Some((0, 12_600))),
                ("ChargingVoltage 0", 0, Some((2_700, 0))),
            ];
            for (what, bits, request) in cases {
                m.battery().set_status_report(bt0, bits);
                m.battery().set_request(bt0, request);
                stops(&mut m, 500 * MS, 1_000 * MS, what)?;
                m.battery().set_status_report(bt0, 0);
                m.battery().set_request(bt0, None);
                wait_charging(&mut m, Some(Pack::Bt0), 1_000 * MS)
                    .map_err(|e| format!("not resumed after {what}: {e}"))?;
            }
        }
        BadPec => {
            m.battery().set_corrupt_pec(bt0, true);
            stops(&mut m, 3_000 * MS, 1_000 * MS, "bad PEC from BT0")?;
            m.battery().set_corrupt_pec(bt0, false);
            wait_charging(&mut m, Some(Pack::Bt0), 1_000 * MS)?;
        }
        Sticky => {
            wait_charging(&mut m, Some(Pack::Bt1), 500 * MS)?;
            m.battery().set_remaining(bt0, 2_000);
            run_for(&mut m, 2_000 * MS)?;
            let paths = routes(&mut m);
            ensure!(!paths.contains(&PATH_BT0), "left BT1 for BT0: {paths:02x?}");
            ensure!(
                m.battery().pack(bt1).is_some_and(|p| p.2 > 0),
                "BT1 not charging"
            );
        }
        BatterySwitch => {
            let on_bt1 = settle(&mut m, 100 * MS, |m| {
                m.power().register(TE_PATH) == PATH_BT1
            })?;
            ensure!(on_bt1, "BT1 not carrying the load");
            // Boot spends time on battery before routing a pack (the
            // Battery scenario); only the switch is checked here.
            let before = m.battery().unexplained_ns();
            m.battery().set_status_report(bt1, SBS_FULLY_DISCHARGED);
            let on_bt0 = settle(&mut m, 500 * MS, |m| {
                m.power().register(TE_PATH) == PATH_BT0
            })?;
            ensure!(on_bt0, "not switched to BT0 after BT1 reported empty");
            let paths = routes(&mut m);
            ensure!(paths.ends_with(&[PATH_BT1, PATH_BT0]), "{paths:02x?}");
            ensure_eq!(m.battery().unexplained_ns(), before);
        }
        Unplug => {
            let t = m.now_ns();
            m.power().set_ac(false);
            run_for(&mut m, 50 * MS)?;
            // The firmware itself inhibits; the charger's own CHRG_OK reset
            // alone would satisfy a "0 mA" check.
            let c = m.battery().charger();
            let inhibited = c
                .writes
                .iter()
                .any(|&(w, r, v)| w > t && r == CHARGE_OPTION0 && v & CHRG_INHIBIT != 0);
            ensure!(inhibited, "no inhibit written after unplug");
            // On battery BT1 carries the load (measured on stock), switched
            // directly from BT0.
            ensure_eq!(m.power().register(TE_PATH), PATH_BT1);
            ensure!(
                m.battery().pack(bt1).is_some_and(|p| p.2 < 0),
                "BT1 not carrying the load"
            );
            ensure_eq!(m.battery().unexplained_ns(), 0);
            // Unplugging reset IIN_HOST to 3.3 A (SLUSCQ8A §8.6.6.1).
            m.power().set_ac(true);
            expect_iin(&mut m, IIN_NO_CONTRACT, "AC restored")?;
            wait_charging(&mut m, Some(Pack::Bt0), 500 * MS)?;
        }
        UnplugIdle => {
            wait_charging(&mut m, None, 500 * MS)?;
            ensure_eq!(m.power().register(TE_PATH), PATH_NONE);
            m.power().set_ac(false);
            let routed = settle(&mut m, 10 * MS, |m| m.power().register(TE_PATH) == PATH_BT1)?;
            ensure!(routed, "no pack routed within 10 ms of unplug");
            // Stock idles on 0x90 too, so any firmware has a gap here: one
            // pass of its 1 ms loop plus the posted ECSPI write. Whether the
            // board's selector diodes carry the load across it is not
            // modeled (VSYS follows pack presence).
            let gap = m.battery().unexplained_ns();
            ensure!(gap <= 2 * MS, "{gap} ns on battery with no pack routed");
            println!("UnplugIdle {fill:?}: {gap} ns on battery before a pack was routed");
        }
        Hot => {
            // The board shuts down to S5, where it would otherwise charge.
            m.thermal().set_temp(100);
            stops(&mut m, 185 * MS, 3_000 * MS, "100 C")?;
        }
        NoCharger => {
            run_for(&mut m, 500 * MS)?;
            let paths = routes(&mut m);
            ensure!(
                paths.iter().all(|&p| p == PATH_NONE),
                "routed a pack with no charger: {paths:02x?}"
            );
            identity(&mut m)?;
        }
        Long => {
            let start = m.now_ns();
            run_for(&mut m, 70_000 * MS)?;
            let end = m.now_ns();
            let c = m.battery().charger();
            // From the last write before the run to the end of it.
            let current = |w: &&(u64, u8, u16)| w.1 == CHARGE_CURRENT && w.2 != 0;
            let before = c.writes.iter().filter(|w| w.0 < start).rfind(current);
            let during = c.writes.iter().filter(|w| w.0 >= start).filter(current);
            let times: Vec<u64> = before
                .into_iter()
                .chain(during)
                .map(|w| w.0)
                .chain([end])
                .collect();
            ensure!(times.len() >= 3, "no ChargeCurrent refresh in 70 s");
            let gap = times.windows(2).map(|w| w[1] - w[0]).max().unwrap_or(0);
            ensure!(gap <= 61_000 * MS, "refresh gap {} ms", gap / MS);
            ensure!(c.charge_ma > 0, "not charging after 70 s");
        }
    }
    Ok(m)
}
