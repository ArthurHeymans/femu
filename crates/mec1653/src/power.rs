//! Native MEC1653 ECSPI bridge, ThinkEngine-2 indexed register bank, and
//! causal T480 board power plant for `femu`.
//!
//! Models:
//! - ECSPI indexed bridge (`0xffc100..=0xffc1ff`, byte-wide only) with
//!   optional posted write latency, overlapping write cancellation, stale
//!   read detection, and warm-reset transfer cancellation.
//! - Dedicated ECSPI pin mux controls (`0xf0c408`, `0xf0c660`, `0xf0c664`,
//!   `0xf0c66c`, 32-bit word only, mux 0 or 2).
//! - Host LPC LDN 30 BAR (`0xff3394`, 32-bit word).
//! - Board power GPIO Pin Controls (`GPIO100`, `GPIO101`, `GPIO102`,
//!   `GPIO106`, `GPIO172`) and external power-domain input pins.
//! - Causal T480 power graph (`VSYS` -> `M_ON` -> `MPWRG` -> Q200/Q201
//!   `-RSMRST` clamp -> `SUS_ON1`/`SUS_ON2` -> `-PWRSW_EC` -> PCH
//!   `SLP_S4#`/`SLP_S3#` -> D285/D286 `CPUCORE_ON` -> `BPWRG`).
//!
//! - PCH `SLP_LAN#` on `GPIO135`, defined only where the PCH datasheet fixes it.
//!
//! PCR (`0xf0c808`) and VBAT BGPO (`0xf0cc8c/90/94`) are owned by `timing`.

use crate::gpio::{PinControl, PinMux, sample_input_bank};

const ECSPI_BASE: u32 = 0xffc100;
const ECSPI_END: u32 = 0xffc1ff;
const ECSPI_INDEX_LO: u32 = 0xffc100;
const ECSPI_INDEX_HI: u32 = 0xffc101;
const ECSPI_DATA: u32 = 0xffc102;
const ECSPI_CTRL20: u32 = 0xffc120;
const ECSPI_CTRL30: u32 = 0xffc130;
const ECSPI_CTRL34: u32 = 0xffc134;
const ECSPI_CTRL3C: u32 = 0xffc13c;

const LDN30_BAR_ADDR: u32 = 0xff3394;
const LDN30_BAR_POR: u32 = 0x15e0_301f;

const PIN_ECSPI_CS: u32 = 0xf0c408;
const PIN_ECSPI_CLK: u32 = 0xf0c660;
const PIN_ECSPI_MOSI: u32 = 0xf0c664;
const PIN_ECSPI_MISO: u32 = 0xf0c66c;

const PIN_GPIO100_SCI: u32 = 0xf0c500;
const PIN_GPIO101_SUS1: u32 = 0xf0c504;
const PIN_GPIO102_SUS2: u32 = 0xf0c508;
const PIN_GPIO106_PWRSW: u32 = 0xf0c518;
const PIN_GPIO172_RSMRST: u32 = 0xf0c5e8;

const GPIO_BANK0: u32 = 0xf0c700;
const GPIO_BANK9: u32 = 0xf0c709;
const GPIO_BANK4: u32 = 0xf0c704;
const GPIO_BANK10: u32 = 0xf0c70a;
const GPIO_BANK11: u32 = 0xf0c70b;
const GPIO_BANK12: u32 = 0xf0c70c;
const GPIO_BANK15: u32 = 0xf0c70f;

const GPIO_POR_ALT_FUNC1: u32 = 0x0000_1000;

const DEFAULT_GAID: u8 = 0x06;
const DEFAULT_ABSENT_BYTE: u8 = 0xff;
const DEFAULT_IDX52: u8 = 0xfc;
const DEFAULT_RAIL_DELAY_NS: u64 = 7_000_000;
const DEFAULT_PCH_DELAY_NS: u64 = 100_000;
const DEFAULT_BPWRG_DELAY_NS: u64 = 200_000;

/// Link visibility of the external ThinkEngine-2 companion over ECSPI.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CompanionLink {
    /// ThinkEngine is present and answers ECSPI transfers.
    Responding,
    /// ThinkEngine is present on the board but currently silent on ECSPI.
    NoReply,
    /// ThinkEngine is absent from the board.
    Absent,
}

/// Behavior of the external ThinkEngine register bank across a warm EC reset.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RetentionPolicy {
    /// External ThinkEngine keeps its register contents across warm EC reset.
    Retain,
    /// Clear ThinkEngine registers to POR defaults on warm EC reset.
    ClearOnWarmReset,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum BgpoPin {
    SusOn1 = 1,
    SusOn2 = 2,
    Rsmrst = 3,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct PostedWrite {
    index: u16,
    value: u8,
    deadline_ns: u64,
}

/// MEC1653 dedicated ECSPI bridge (`0xffc100..=0xffc1ff`), pin mux, and LDN 30 BAR.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct EcspiBridge {
    index_lo: u8,
    index_hi: u8,
    ctrl20: u8,
    ctrl30: u8,
    ctrl34: u8,
    ctrl3c: u8,
    ctrl_seeds: [u8; 4],
    pins: [PinControl; 4],
    ldn30_bar: u32,
    xfer_delay_ns: u64,
    in_flight: Option<PostedWrite>,
    overlaps: u64,
    stale_reads: u64,
    last_read: u8,
    reset_cancels: u64,
}

impl Default for EcspiBridge {
    fn default() -> Self {
        Self {
            index_lo: 0,
            index_hi: 0,
            ctrl20: 0,
            ctrl30: 0,
            ctrl34: 0,
            ctrl3c: 0,
            ctrl_seeds: [0; 4],
            pins: [PinControl::new(0); 4],
            ldn30_bar: LDN30_BAR_POR,
            xfer_delay_ns: 0,
            in_flight: None,
            overlaps: 0,
            stale_reads: 0,
            last_read: 0,
            reset_cancels: 0,
        }
    }
}

impl EcspiBridge {
    const fn selected_index(&self) -> u16 {
        ((self.index_hi as u16) << 8) | (self.index_lo as u16)
    }

    fn pins_muxed(&self) -> bool {
        self.pins.iter().all(|pin| pin.mux() == PinMux::Func2)
    }

    fn controller_enabled(&self) -> bool {
        (self.ctrl20 & 0x03) == 0x03
            && (self.ctrl30 & 0x03) == 0x03
            && (self.ctrl34 & 0x02) == 0x02
            && (self.ctrl3c & 0x0c) == 0x0c
    }

    fn bus_active(&self) -> bool {
        self.pins_muxed() && self.controller_enabled()
    }

    fn set_ctrl_seeds(&mut self, seeds: [u8; 4]) {
        self.ctrl_seeds = seeds;
        self.ctrl20 = seeds[0];
        self.ctrl30 = seeds[1];
        self.ctrl34 = seeds[2];
        self.ctrl3c = seeds[3];
    }

    fn warm_reset(&mut self) {
        if self.in_flight.take().is_some() {
            self.reset_cancels = self.reset_cancels.saturating_add(1);
        }
        self.index_lo = 0;
        self.index_hi = 0;
        self.last_read = 0;
        self.ctrl20 = self.ctrl_seeds[0];
        self.ctrl30 = self.ctrl_seeds[1];
        self.ctrl34 = self.ctrl_seeds[2];
        self.ctrl3c = self.ctrl_seeds[3];
        self.pins = [PinControl::new(0); 4];
        self.ldn30_bar = LDN30_BAR_POR;
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum RegKind {
    ReadWrite,
    ReadOnlyGaid,
    ReadOnlyRev,
    LiveStatus52,
    W1c(u8),
    Unmodeled,
}

/// External ThinkEngine-2 indexed register bank (`0x000..=0x3ff`).
#[derive(Clone, Debug, Eq, PartialEq)]
struct ThinkEngine {
    link: CompanionLink,
    retention: RetentionPolicy,
    gaid: u8,
    rev: u8,
    absent_byte: u8,
    idx52_base: u8,
    regs: [u8; 1024],
    /// Opt-in trace of every value committed to `0x101` (power path).
    record_history: bool,
    path_writes: Vec<(u64, u8)>,
}

impl Default for ThinkEngine {
    fn default() -> Self {
        let mut te = Self {
            link: CompanionLink::Responding,
            retention: RetentionPolicy::Retain,
            gaid: DEFAULT_GAID,
            // Measured on t480-arthur through PMH7 (stock N24HT37W, 2026-12-15).
            rev: 0x12,
            absent_byte: DEFAULT_ABSENT_BYTE,
            idx52_base: DEFAULT_IDX52,
            regs: [0; 1024],
            record_history: false,
            path_writes: Vec::new(),
        };
        te.apply_por_defaults();
        te
    }
}

impl ThinkEngine {
    fn apply_por_defaults(&mut self) {
        self.regs.fill(0);
        self.regs[0x020] = 0x81;
        self.regs[0x021] = 0xf2;
        self.regs[0x105] = 0xa0;
    }

    const fn classify(index: u16) -> RegKind {
        match index {
            0x020 | 0x021 | 0x040 | 0x041 | 0x042 | 0x043 | 0x046 | 0x047 | 0x04c | 0x05b
            | 0x060 | 0x061 | 0x101 | 0x105 => RegKind::ReadWrite,
            0x044 => RegKind::W1c(0x08),
            0x049 | 0x04a => RegKind::W1c(0xff),
            0x052 => RegKind::LiveStatus52,
            0x05a => RegKind::W1c(0x03),
            0x0c2 => RegKind::ReadOnlyGaid,
            0x0c3 => RegKind::ReadOnlyRev,
            _ => RegKind::Unmodeled,
        }
    }

    const fn live_idx52(&self, vsys: bool) -> u8 {
        if vsys {
            self.idx52_base
        } else {
            self.idx52_base & !0x04
        }
    }

    fn inspect(&self, index: u16, vsys: bool) -> u8 {
        if index >= 1024 {
            return 0;
        }
        match Self::classify(index) {
            RegKind::ReadOnlyGaid => self.gaid,
            RegKind::ReadOnlyRev => self.rev,
            RegKind::LiveStatus52 => self.live_idx52(vsys),
            RegKind::ReadWrite | RegKind::W1c(_) => self.regs[usize::from(index)],
            RegKind::Unmodeled => 0,
        }
    }

    fn write(&mut self, index: u16, value: u8, now_ns: u64) {
        if self.link != CompanionLink::Responding || index >= 1024 {
            return;
        }
        let slot = usize::from(index);
        if self.record_history && index == 0x101 {
            self.path_writes.push((now_ns, value));
        }
        match Self::classify(index) {
            RegKind::ReadWrite => {
                self.regs[slot] = value;
            }
            RegKind::W1c(w1c_mask) => {
                let old = self.regs[slot];
                let cleared_w1c = (old & w1c_mask) & !value;
                let rw_bits = value & !w1c_mask;
                self.regs[slot] = cleared_w1c | rw_bits;
            }
            RegKind::ReadOnlyGaid | RegKind::ReadOnlyRev | RegKind::LiveStatus52 => {}
            RegKind::Unmodeled => unreachable!("index rejected before transaction"),
        }
    }

    fn latch_wake(&mut self, idx49: u8, idx4a: u8) {
        self.regs[0x049] |= idx49;
        self.regs[0x04a] |= idx4a;
    }

    const fn mon_requested(&self) -> bool {
        !matches!(self.link, CompanionLink::Absent)
            && (self.regs[0x101] & 0x80) != 0
            && (self.regs[0x040] & 0x20) == 0
    }

    fn warm_reset(&mut self) {
        if self.retention == RetentionPolicy::ClearOnWarmReset {
            self.apply_por_defaults();
        }
    }
}

/// Main regulator state (`M_ON` -> `MPWRG`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum MainRail {
    Off,
    Settling { due_ns: u64 },
    Good,
}

impl MainRail {
    const fn is_good(self) -> bool {
        matches!(self, Self::Good)
    }
}

/// Valid PCH sleep signal combinations (`SLP_S4#` gates `SLP_S3#`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum PchSleep {
    Off,
    Suspend,
    Awake,
}

impl PchSleep {
    const fn from_lines(s3_n: bool, s4_n: bool) -> Self {
        if !s4_n {
            Self::Off
        } else if !s3_n {
            Self::Suspend
        } else {
            Self::Awake
        }
    }

    const fn slp_s3_n(self) -> bool {
        matches!(self, Self::Awake)
    }

    const fn slp_s4_n(self) -> bool {
        matches!(self, Self::Suspend | Self::Awake)
    }
}

/// Downstream system rail and `BPWRG` state (`A_ON`, `B_ON`, `CPUCORE_ON`, `BPWRG`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum SystemPower {
    Off,
    SuspendAon,
    SettlingBpwrg { aon: bool, due_ns: u64 },
    Good,
}

impl SystemPower {
    const fn aon(self) -> bool {
        match self {
            Self::Off => false,
            Self::SuspendAon | Self::Good => true,
            Self::SettlingBpwrg { aon, .. } => aon,
        }
    }

    const fn bpwrg(self) -> bool {
        matches!(self, Self::Good)
    }
}

/// Stateful MEC1653 ECSPI, ThinkEngine-2, GPIO, VBAT BGPO, and T480 power plant.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Power {
    now_ns: u64,
    ecspi: EcspiBridge,
    thinkengine: ThinkEngine,
    /// BGPO0..5 wire levels driven by the VBAT domain (`timing`).
    bgpo_levels: [Option<bool>; 6],

    gpio_sci: PinControl,
    gpio_sus1: PinControl,
    gpio_sus2: PinControl,
    gpio_pwrsw: PinControl,
    gpio_rsmrst: PinControl,

    ac_present: bool,
    batt_present: bool,
    lid_open: bool,
    ac_initial: bool,
    ac_history: Vec<(u64, bool)>,
    /// Power button held. NM-B501 sheet 65: R665 pulls `-PWRSW` up to
    /// VCC3M and the button pulls it low through D1.
    button: bool,

    rail_delay_ns: u64,
    pch_delay_ns: u64,
    bpwrg_delay_ns: u64,

    fault_bpwrg: bool,
    bpwrg_dropped: bool,
    stuck_s3: bool,
    stuck_s4: bool,

    main_rail: MainRail,
    sus1: bool,
    sus2: bool,
    rsmrst: bool,
    pwrsw_low: bool,
    sci_low: bool,
    pch_wake_due: Option<u64>,
    pch_sleep: PchSleep,
    system_power: SystemPower,

    presses: u64,
    sci_pulses: u64,

    /// PMC `AG3_PP_EN` (GEN_PMCON_A bit 28). RTC well, reset by RTCRST#.
    ag3_pp_en: bool,
    /// The PCH has reached S0 since this G3 exit.
    reached_s0: bool,
}

impl Default for Power {
    fn default() -> Self {
        Self {
            now_ns: 0,
            ecspi: EcspiBridge::default(),
            thinkengine: ThinkEngine::default(),
            bgpo_levels: [None; 6],
            gpio_sci: PinControl::new(GPIO_POR_ALT_FUNC1),
            gpio_sus1: PinControl::new(0),
            gpio_sus2: PinControl::new(0),
            gpio_pwrsw: PinControl::new(GPIO_POR_ALT_FUNC1),
            gpio_rsmrst: PinControl::new(0),
            ac_present: true,
            batt_present: true,
            lid_open: true,
            ac_initial: true,
            ac_history: Vec::new(),
            button: false,
            rail_delay_ns: DEFAULT_RAIL_DELAY_NS,
            pch_delay_ns: DEFAULT_PCH_DELAY_NS,
            bpwrg_delay_ns: DEFAULT_BPWRG_DELAY_NS,
            fault_bpwrg: false,
            bpwrg_dropped: false,
            stuck_s3: false,
            stuck_s4: false,
            main_rail: MainRail::Off,
            sus1: false,
            sus2: false,
            rsmrst: false,
            pwrsw_low: false,
            sci_low: false,
            pch_wake_due: None,
            pch_sleep: PchSleep::Off,
            system_power: SystemPower::Off,
            presses: 0,
            sci_pulses: 0,
            ag3_pp_en: false,
            reached_s0: false,
        }
    }
}

impl Power {
    /// Construct a powered T480 EC power plant with default board inputs.
    pub fn new() -> Self {
        Self::default()
    }

    /// Read a modeled register by absolute MEC1653 address and access width in bytes.
    /// Returns `None` for unmodeled addresses or unsupported widths.
    /// External GPIO input level driven by power/PCH signals (`None` if not modeled here).
    pub(crate) fn gpio_input_pin(&self, pin: u32) -> Option<bool> {
        match pin {
            0o000 => Some(self.lid_open),
            0o001 => Some(!self.ac_present),
            0o043 => self.slp_wlan_n(),
            0o110 => Some(self.pch_sleep.slp_s3_n()),
            0o111 => Some(self.pch_sleep.slp_s4_n()),
            0o127 => Some(!self.button),
            0o135 => self.slp_lan_n(),
            0o140 => self.slp_sus_n(),
            0o172 => Some(self.rsmrst),
            _ => None,
        }
    }

    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        if (ECSPI_BASE..=ECSPI_END).contains(&addr) {
            return self.read_ecspi(addr, size);
        }
        match addr {
            LDN30_BAR_ADDR if size == 4 => Some(self.ecspi.ldn30_bar),
            PIN_ECSPI_CLK if size == 4 => Some(self.ecspi.pins[0].raw()),
            PIN_ECSPI_MOSI if size == 4 => Some(self.ecspi.pins[1].raw()),
            PIN_ECSPI_MISO if size == 4 => Some(self.ecspi.pins[2].raw()),
            PIN_ECSPI_CS if size == 4 => Some(self.ecspi.pins[3].raw()),
            PIN_GPIO100_SCI if size == 4 => Some(self.gpio_sci.raw()),
            PIN_GPIO101_SUS1 if size == 4 => Some(self.gpio_sus1.raw()),
            PIN_GPIO102_SUS2 if size == 4 => Some(self.gpio_sus2.raw()),
            PIN_GPIO106_PWRSW if size == 4 => Some(self.gpio_pwrsw.raw()),
            PIN_GPIO172_RSMRST if size == 4 => Some(self.gpio_rsmrst.raw()),
            GPIO_BANK0 | GPIO_BANK4 | GPIO_BANK9 | GPIO_BANK10 | GPIO_BANK11 | GPIO_BANK12
            | GPIO_BANK15
                if size == 1 =>
            {
                Some(sample_input_bank(addr, |pin| self.gpio_input_pin(pin)).0)
            }
            _ => None,
        }
    }

    /// Write a modeled register by absolute MEC1653 address and access width in bytes.
    /// Returns `false` for unmodeled addresses, read-only registers, invalid widths, or reserved bits.
    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        if (ECSPI_BASE..=ECSPI_END).contains(&addr) {
            return self.write_ecspi(addr, size, value);
        }
        match addr {
            LDN30_BAR_ADDR if size == 4 => {
                self.ecspi.ldn30_bar = value;
                true
            }
            PIN_ECSPI_CLK if size == 4 => self.write_ecspi_pin(0, value),
            PIN_ECSPI_MOSI if size == 4 => self.write_ecspi_pin(1, value),
            PIN_ECSPI_MISO if size == 4 => self.write_ecspi_pin(2, value),
            PIN_ECSPI_CS if size == 4 => self.write_ecspi_pin(3, value),
            PIN_GPIO100_SCI if size == 4 => {
                let Some(pin) = PinControl::parse_board(value) else {
                    return false;
                };
                self.gpio_sci = pin;
                let low = pin.drives_open_drain_low();
                if !self.sci_low && low {
                    self.sci_pulses = self.sci_pulses.saturating_add(1);
                }
                self.sci_low = low;
                true
            }
            PIN_GPIO101_SUS1 if size == 4 => {
                let Some(pin) = PinControl::parse_board(value) else {
                    return false;
                };
                self.gpio_sus1 = pin;
                self.recompute_causality();
                true
            }
            PIN_GPIO102_SUS2 if size == 4 => {
                let Some(pin) = PinControl::parse_board(value) else {
                    return false;
                };
                self.gpio_sus2 = pin;
                self.recompute_causality();
                true
            }
            PIN_GPIO106_PWRSW if size == 4 => {
                let Some(pin) = PinControl::parse_board(value) else {
                    return false;
                };
                self.gpio_pwrsw = pin;
                self.recompute_causality();
                true
            }
            PIN_GPIO172_RSMRST if size == 4 => {
                let Some(pin) = PinControl::parse_board(value) else {
                    return false;
                };
                self.gpio_rsmrst = pin;
                self.recompute_causality();
                true
            }
            _ => false,
        }
    }

    /// Advance virtual time to `now_ns`, committing due ECSPI writes and rail/PCH deadlines in order.
    pub fn tick(&mut self, now_ns: u64) {
        if now_ns < self.now_ns {
            return;
        }
        while let Some(due) = self.earliest_deadline() {
            if due > now_ns {
                break;
            }
            self.now_ns = due;
            if let Some(write) = self.ecspi.in_flight
                && write.deadline_ns <= due
            {
                self.ecspi.in_flight = None;
                self.thinkengine.write(write.index, write.value, due);
                self.recompute_causality();
            }
            if let MainRail::Settling { due_ns } = self.main_rail
                && due_ns <= due
            {
                self.main_rail = MainRail::Good;
                self.recompute_causality();
            }
            if let Some(due_ns) = self.pch_wake_due
                && due_ns <= due
            {
                self.pch_wake_due = None;
                self.fire_pch_wake();
            }
            if let SystemPower::SettlingBpwrg { due_ns, .. } = self.system_power
                && due_ns <= due
            {
                self.system_power = SystemPower::Good;
                self.recompute_causality();
            }
        }
        self.now_ns = now_ns;
    }

    /// Warm EC reset (`nSYS_RST` / WDT / external): resets VTR-domain ECSPI, LDN 30,
    /// and GPIO controls, cancels any in-flight ECSPI transfer, applies BGPO and
    /// ThinkEngine retention policies, and re-evaluates board power causality.
    pub fn reset(&mut self, now_ns: u64) {
        self.tick(now_ns);
        self.ecspi.warm_reset();
        self.thinkengine.warm_reset();
        self.gpio_sci = PinControl::new(GPIO_POR_ALT_FUNC1);
        self.gpio_sus1 = PinControl::new(0);
        self.gpio_sus2 = PinControl::new(0);
        self.gpio_pwrsw = PinControl::new(GPIO_POR_ALT_FUNC1);
        self.gpio_rsmrst = PinControl::new(0);
        self.sci_low = false;
        self.recompute_causality();
    }

    /// Live `BPWRG` (`VCC_PWRGD`) level for PCR status bit 1.
    pub fn bpwrg(&self) -> bool {
        self.system_power.bpwrg()
    }

    /// Update external AC adapter presence (`-EXTPWR` on `GPIO001` and `VSYS`).
    pub fn set_ac(&mut self, on: bool) {
        if self.thinkengine.record_history {
            self.ac_history.push((self.now_ns, on));
        } else {
            self.ac_initial = on;
        }
        self.ac_present = on;
        self.recompute_causality();
    }

    /// Enable opt-in recording of ThinkEngine `0x101` writes and AC changes.
    pub fn enable_history(&mut self) {
        self.ac_initial = self.ac_present;
        self.ac_history.clear();
        self.thinkengine.record_history = true;
    }

    /// Every value committed to ThinkEngine `0x101` with its time, oldest first.
    pub fn path_writes(&self) -> &[(u64, u8)] {
        &self.thinkengine.path_writes
    }

    /// External adapter present.
    pub fn ac(&self) -> bool {
        self.ac_present
    }

    /// Whether the adapter was present at `ns` (AC at boot unless changed).
    pub fn ac_at(&self, ns: u64) -> bool {
        self.ac_history
            .iter()
            .rev()
            .find(|&&(t, _)| t <= ns)
            .map_or(self.ac_initial, |h| h.1)
    }

    /// Update lid switch state (`-LID_CLOSE` on `GPIO000`, `true` when open).
    pub fn set_lid(&mut self, open: bool) {
        self.lid_open = open;
    }

    /// Hold or release the power button as seen on EC `GPIO127`.
    pub fn set_button(&mut self, pressed: bool) {
        self.button = pressed;
    }

    /// Set posted ECSPI write delay in nanoseconds (`0` commits synchronously).
    pub fn set_delay(&mut self, ns: u64) {
        self.ecspi.xfer_delay_ns = ns;
    }

    /// Latch wake-event bits into ThinkEngine W1C registers `0x049` and `0x04a`.
    pub fn wake(&mut self, idx49: u8, idx4a: u8) {
        self.thinkengine.latch_wake(idx49, idx4a);
    }

    /// Drive PCH sleep inputs (`-PCH_SLP_S3`, `-PCH_SLP_S4`) when PCH suspend/reset rails hold.
    pub fn set_sleep(&mut self, s3_n: bool, s4_n: bool) {
        let eff_s4 = s4_n && !self.stuck_s4;
        let eff_s3 = s3_n && eff_s4 && !self.stuck_s3;
        self.pch_sleep = PchSleep::from_lines(eff_s3, eff_s4);
        self.recompute_causality();
    }

    /// Inspect a committed ThinkEngine register by 10-bit index (`0x000..=0x3ff`).
    pub fn register(&self, index: u16) -> u8 {
        self.thinkengine.inspect(index, self.vsys())
    }

    /// Live modeled board rails `(SUS_ON1, SUS_ON2, -RSMRST)`.
    pub fn rails(&self) -> (bool, bool, bool) {
        (self.sus1, self.sus2, self.rsmrst)
    }

    /// Count of valid open-drain `-PWRSW_EC` assertion edges observed since cold boot.
    pub fn presses(&self) -> u64 {
        self.presses
    }

    /// Count of overlapping posted ECSPI writes that cancelled an earlier in-flight write.
    pub fn overlaps(&self) -> u64 {
        self.ecspi.overlaps
    }

    /// Update battery supply presence (`VSYS = ac || battery`).
    pub fn set_battery(&mut self, present: bool) {
        self.batt_present = present;
        self.recompute_causality();
    }

    /// Configure ThinkEngine companion link visibility.
    pub fn set_companion(&mut self, link: CompanionLink) {
        self.thinkengine.link = link;
        self.recompute_causality();
    }

    /// Configure ThinkEngine GAID (`0x0c2`) read-only identity byte.
    pub fn set_gaid(&mut self, gaid: u8) {
        self.thinkengine.gaid = gaid;
    }

    /// Configure byte returned on ECSPI reads when bus is inactive or companion is silent.
    pub fn set_absent_byte(&mut self, byte: u8) {
        self.thinkengine.absent_byte = byte;
    }

    /// Configure ThinkEngine warm-reset retention behavior.
    pub fn set_retention(&mut self, policy: RetentionPolicy) {
        self.thinkengine.retention = policy;
    }

    /// Configure ECSPI control register POR seeds (`[ctrl20, ctrl30, ctrl34, ctrl3c]`)
    /// and load them into the controller immediately.
    pub fn set_ctrl_seeds(&mut self, seeds: [u8; 4]) {
        self.ecspi.set_ctrl_seeds(seeds);
    }

    /// Configure `M_ON` to `MPWRG` settling delay in nanoseconds.
    pub fn set_rail_delay(&mut self, ns: u64) {
        self.rail_delay_ns = ns;
    }

    /// Configure `-PWRSW_EC` hold to PCH wake delay in nanoseconds.
    pub fn set_pch_delay(&mut self, ns: u64) {
        self.pch_delay_ns = ns;
    }

    /// Configure PCH wake / `SLP_S3#` rise to `BPWRG` settling delay in nanoseconds.
    pub fn set_bpwrg_delay(&mut self, ns: u64) {
        self.bpwrg_delay_ns = ns;
    }

    /// Configure base value of ThinkEngine status register `0x052` (bit 2 still gated by `VSYS`).
    pub fn set_idx52_base(&mut self, val: u8) {
        self.thinkengine.idx52_base = val;
    }

    /// Inject or clear transient `BPWRG` drop.
    pub fn set_bpwrg_dropped(&mut self, dropped: bool) {
        self.bpwrg_dropped = dropped;
        self.recompute_causality();
    }

    /// Inject permanent `BPWRG` failure or stuck PCH sleep lines.
    pub fn set_faults(&mut self, fault_bpwrg: bool, stuck_s3: bool, stuck_s4: bool) {
        self.fault_bpwrg = fault_bpwrg;
        self.stuck_s3 = stuck_s3;
        self.stuck_s4 = stuck_s4;
        if self.stuck_s4 {
            self.pch_sleep = PchSleep::Off;
        } else if self.stuck_s3 && self.pch_sleep == PchSleep::Awake {
            self.pch_sleep = PchSleep::Suspend;
        }
        self.recompute_causality();
    }

    /// Live `VSYS` presence (`ac || battery`).
    pub fn vsys(&self) -> bool {
        self.ac_present || self.batt_present
    }

    /// Live `MPWRG` main power-good rail state.
    pub fn mpwrg(&self) -> bool {
        self.main_rail.is_good()
    }

    /// RTC-backed PMC `AG3_PP_EN` left by earlier host firmware. The default
    /// is its RTCRST# value, i.e. a board whose RTC well was cleared.
    pub fn set_pch_ag3_pp_en(&mut self, enabled: bool) {
        self.ag3_pp_en = enabled;
    }

    /// PCH `SLP_LAN#` and `SLP_WLAN#`, or `None` where the PCH datasheet
    /// leaves them to CSME policy. NM-B501 sheet 16 feeds the DSW well from
    /// VCC3M_PCH, the EC's own supply, and sheet 13 ties DSW_PWROK to MPWRG,
    /// so these pins are powered whenever the EC runs. Intel 200-series PCH
    /// datasheet vol. 1 (335192) Tables 21-3 and 27-x: driven low during and
    /// right after DSW reset. §27.7.10.5/6: high in S0. Before the first S0
    /// after G3 they stay low unless an RTC-backed policy bit says otherwise.
    /// CSME can change them only once it has power, after RSMRST#.
    fn phy_power(&self, rtc_policy: bool) -> Option<bool> {
        if !self.mpwrg() {
            Some(false)
        } else if self.pch_sleep == PchSleep::Awake {
            Some(true)
        } else if !self.reached_s0 && !self.rsmrst && !rtc_policy {
            Some(false)
        } else {
            None
        }
    }

    /// `SLP_LAN#`. Figure 27-1: after G3 high only with `AG3_PP_EN`.
    pub fn slp_lan_n(&self) -> Option<bool> {
        self.phy_power(self.ag3_pp_en)
    }

    /// `SLP_WLAN#`. Its host policy bit `HOST_WLAN_PP_EN` (vol. 2, 335193)
    /// resets on DSW_PWROK, so no earlier boot can have set it.
    pub fn slp_wlan_n(&self) -> Option<bool> {
        self.phy_power(false)
    }

    /// `SLP_SUS#`. Table 27-x: low during DSW reset, high right after it and
    /// in S0/S3/S4/S5, low only in Deep Sx, which host firmware must enable.
    pub fn slp_sus_n(&self) -> Option<bool> {
        if !self.mpwrg() {
            Some(false)
        } else if self.pch_sleep == PchSleep::Awake || !self.reached_s0 {
            Some(true)
        } else {
            None
        }
    }

    /// Bits of an input register read that no model drives. The machine
    /// fills them with a selectable constant and the caller must prove the
    /// guest's behavior does not depend on it.
    pub fn undetermined(&self, addr: u32) -> u32 {
        match addr {
            GPIO_BANK0 | GPIO_BANK4 | GPIO_BANK9 | GPIO_BANK10 | GPIO_BANK11 | GPIO_BANK12
            | GPIO_BANK15 => sample_input_bank(addr, |pin| self.gpio_input_pin(pin)).1,
            ECSPI_DATA
                if self.ecspi.bus_active()
                    && self.thinkengine.link == CompanionLink::Responding
                    && self.ecspi.in_flight.is_none()
                    && ThinkEngine::classify(self.ecspi.selected_index()) == RegKind::Unmodeled =>
            {
                0xff
            }
            _ => 0,
        }
    }

    /// Count of ECSPI reads that occurred while a posted write was still in flight.
    pub fn stale_reads(&self) -> u64 {
        self.ecspi.stale_reads
    }

    /// Count of in-flight posted ECSPI writes cancelled by warm reset.
    pub fn reset_cancels(&self) -> u64 {
        self.ecspi.reset_cancels
    }

    /// Current host LPC LDN 30 BAR value.
    pub fn ldn30_bar(&self) -> u32 {
        self.ecspi.ldn30_bar
    }

    /// Count of valid open-drain `-EC_SCI` assertion edges observed on `GPIO100`.
    pub fn sci_pulses(&self) -> u64 {
        self.sci_pulses
    }

    fn read_ecspi(&mut self, addr: u32, size: u8) -> Option<u32> {
        if size != 1 {
            return None;
        }
        match addr {
            ECSPI_INDEX_LO => Some(u32::from(self.ecspi.index_lo)),
            ECSPI_INDEX_HI => Some(u32::from(self.ecspi.index_hi)),
            ECSPI_DATA => {
                if !self.ecspi.bus_active() || self.thinkengine.link != CompanionLink::Responding {
                    return Some(u32::from(self.thinkengine.absent_byte));
                }
                if self.ecspi.in_flight.is_some() {
                    self.ecspi.stale_reads = self.ecspi.stale_reads.saturating_add(1);
                    self.ecspi.overlaps = self.ecspi.overlaps.saturating_add(1);
                    return Some(u32::from(self.ecspi.last_read));
                }
                let index = self.ecspi.selected_index();
                if ThinkEngine::classify(index) == RegKind::Unmodeled {
                    // No evidence for this companion register; see `undetermined`.
                    self.ecspi.last_read = 0;
                    return Some(0);
                }
                self.ecspi.last_read = self.thinkengine.inspect(index, self.vsys());
                Some(u32::from(self.ecspi.last_read))
            }
            ECSPI_CTRL20 => Some(u32::from(self.ecspi.ctrl20)),
            ECSPI_CTRL30 => Some(u32::from(self.ecspi.ctrl30)),
            ECSPI_CTRL34 => Some(u32::from(self.ecspi.ctrl34)),
            ECSPI_CTRL3C => Some(u32::from(self.ecspi.ctrl3c)),
            _ => None,
        }
    }

    fn write_ecspi(&mut self, addr: u32, size: u8, value: u32) -> bool {
        if size != 1 {
            return false;
        }
        let byte = (value & 0xff) as u8;
        match addr {
            ECSPI_INDEX_LO => {
                self.ecspi.index_lo = byte;
                true
            }
            ECSPI_INDEX_HI => {
                self.ecspi.index_hi = byte & 0x03;
                true
            }
            ECSPI_DATA => {
                if !self.ecspi.bus_active() || self.thinkengine.link != CompanionLink::Responding {
                    return true;
                }
                let index = self.ecspi.selected_index();
                if ThinkEngine::classify(index) == RegKind::Unmodeled {
                    return false;
                }
                if self.ecspi.xfer_delay_ns == 0 {
                    self.thinkengine.write(index, byte, self.now_ns);
                    self.recompute_causality();
                } else {
                    if self.ecspi.in_flight.is_some() {
                        self.ecspi.overlaps = self.ecspi.overlaps.saturating_add(1);
                    }
                    self.ecspi.in_flight = Some(PostedWrite {
                        index,
                        value: byte,
                        deadline_ns: self.now_ns.saturating_add(self.ecspi.xfer_delay_ns),
                    });
                }
                true
            }
            ECSPI_CTRL20 => {
                self.ecspi.ctrl20 = byte;
                true
            }
            ECSPI_CTRL30 => {
                self.ecspi.ctrl30 = byte;
                true
            }
            ECSPI_CTRL34 => {
                self.ecspi.ctrl34 = byte;
                true
            }
            ECSPI_CTRL3C => {
                self.ecspi.ctrl3c = byte;
                true
            }
            _ => false,
        }
    }

    fn write_ecspi_pin(&mut self, slot: usize, value: u32) -> bool {
        let Some(pin) = PinControl::parse_ecspi(value) else {
            return false;
        };
        self.ecspi.pins[slot] = pin;
        true
    }

    /// Update VBAT BGPO0..5 ownership levels driven by `timing`.
    pub fn set_bgpo_levels(&mut self, levels: [Option<bool>; 6]) {
        if self.bgpo_levels != levels {
            self.bgpo_levels = levels;
            self.recompute_causality();
        }
    }

    fn pin_driven_high(&self, pin: BgpoPin) -> bool {
        if let Some(level) = self.bgpo_levels[pin as usize] {
            return level;
        }
        let gpio = match pin {
            BgpoPin::SusOn1 => self.gpio_sus1,
            BgpoPin::SusOn2 => self.gpio_sus2,
            BgpoPin::Rsmrst => self.gpio_rsmrst,
        };
        gpio.drives_push_pull_high()
    }

    fn earliest_deadline(&self) -> Option<u64> {
        let main_due = match self.main_rail {
            MainRail::Settling { due_ns } => Some(due_ns),
            MainRail::Off | MainRail::Good => None,
        };
        let bpwrg_due = match self.system_power {
            SystemPower::SettlingBpwrg { due_ns, .. } => Some(due_ns),
            SystemPower::Off | SystemPower::SuspendAon | SystemPower::Good => None,
        };
        [
            self.ecspi.in_flight.map(|w| w.deadline_ns),
            main_due,
            self.pch_wake_due,
            bpwrg_due,
        ]
        .into_iter()
        .flatten()
        .min()
    }

    fn wake_pch(&mut self) {
        let s4 = !self.stuck_s4;
        let s3 = s4 && !self.stuck_s3;
        self.pch_sleep = PchSleep::from_lines(s3, s4);
    }

    fn fire_pch_wake(&mut self) {
        if !(self.main_rail.is_good() && self.sus1 && self.sus2 && self.rsmrst && self.pwrsw_low) {
            return;
        }
        self.wake_pch();
        self.recompute_causality();
    }

    fn recompute_causality(&mut self) {
        self.propagate();
        // DSW_PWROK (MPWRG) low resets the DSW well: the next exit is after G3.
        self.reached_s0 = self.mpwrg() && (self.reached_s0 || self.pch_sleep == PchSleep::Awake);
    }

    fn propagate(&mut self) {
        let mon_wanted = self.vsys() && self.thinkengine.mon_requested();
        if !mon_wanted {
            self.main_rail = MainRail::Off;
        } else if self.main_rail == MainRail::Off {
            self.main_rail = if self.rail_delay_ns == 0 {
                MainRail::Good
            } else {
                MainRail::Settling {
                    due_ns: self.now_ns.saturating_add(self.rail_delay_ns),
                }
            };
        }

        let mpwrg = self.main_rail.is_good();
        self.sus1 = mpwrg && self.pin_driven_high(BgpoPin::SusOn1);
        self.sus2 = mpwrg && self.pin_driven_high(BgpoPin::SusOn2);
        self.rsmrst = mpwrg && self.pin_driven_high(BgpoPin::Rsmrst);

        let pch_powered = mpwrg && self.sus1 && self.sus2 && self.rsmrst;

        let new_pwrsw_low = self.gpio_pwrsw.drives_open_drain_low();
        let rising_press = !self.pwrsw_low && new_pwrsw_low;
        self.pwrsw_low = new_pwrsw_low;

        if rising_press {
            self.presses = self.presses.saturating_add(1);
            if pch_powered {
                if self.pch_delay_ns == 0 {
                    self.pch_wake_due = None;
                    self.wake_pch();
                } else {
                    self.pch_wake_due = Some(self.now_ns.saturating_add(self.pch_delay_ns));
                }
            }
        }
        if !self.pwrsw_low || !pch_powered {
            self.pch_wake_due = None;
        }

        if !pch_powered {
            self.pch_sleep = PchSleep::Off;
            self.system_power = SystemPower::Off;
            return;
        }

        let bpwrg_blocked = self.fault_bpwrg || self.bpwrg_dropped;
        match self.pch_sleep {
            PchSleep::Off => {
                self.system_power = SystemPower::Off;
            }
            PchSleep::Suspend => {
                self.system_power = if self.system_power.aon() {
                    SystemPower::SuspendAon
                } else {
                    SystemPower::Off
                };
            }
            PchSleep::Awake => {
                if bpwrg_blocked {
                    self.system_power = if self.system_power.aon() {
                        SystemPower::SuspendAon
                    } else {
                        SystemPower::Off
                    };
                } else if matches!(
                    self.system_power,
                    SystemPower::Off | SystemPower::SuspendAon
                ) {
                    let aon = self.system_power.aon();
                    self.system_power = if self.bpwrg_delay_ns == 0 {
                        SystemPower::Good
                    } else {
                        SystemPower::SettlingBpwrg {
                            aon,
                            due_ns: self.now_ns.saturating_add(self.bpwrg_delay_ns),
                        }
                    };
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GPIO_OUT_LOW: u32 = 0x0000_0200;
    const GPIO_OUT_HIGH: u32 = 0x0001_0200;
    const PWRSW_OD_LOW: u32 = 0x0000_0301;
    const PWRSW_OD_HIGH: u32 = 0x0001_0301;

    fn mux_ecspi_pins(p: &mut Power) {
        for addr in [PIN_ECSPI_CLK, PIN_ECSPI_MISO, PIN_ECSPI_MOSI, PIN_ECSPI_CS] {
            assert!(p.write(addr, 4, 0x2000));
        }
    }

    fn init_ecspi_stock_order(p: &mut Power) {
        let v20 = p.read(ECSPI_CTRL20, 1).unwrap() | 0x02;
        assert!(p.write(ECSPI_CTRL20, 1, v20));
        let v34 = p.read(ECSPI_CTRL34, 1).unwrap() | 0x02;
        assert!(p.write(ECSPI_CTRL34, 1, v34));
        assert!(p.write(ECSPI_CTRL30, 1, 0x03));
        let v3c = p.read(ECSPI_CTRL3C, 1).unwrap() | 0x0c;
        assert!(p.write(ECSPI_CTRL3C, 1, v3c));
        let v20_en = p.read(ECSPI_CTRL20, 1).unwrap() | 0x01;
        assert!(p.write(ECSPI_CTRL20, 1, v20_en));
    }

    fn init_ecspi_alt_order(p: &mut Power) {
        let v3c = p.read(ECSPI_CTRL3C, 1).unwrap() | 0x0c;
        assert!(p.write(ECSPI_CTRL3C, 1, v3c));
        assert!(p.write(ECSPI_CTRL30, 1, 0x03));
        let v34 = p.read(ECSPI_CTRL34, 1).unwrap() | 0x02;
        assert!(p.write(ECSPI_CTRL34, 1, v34));
        let v20 = p.read(ECSPI_CTRL20, 1).unwrap() | 0x03;
        assert!(p.write(ECSPI_CTRL20, 1, v20));
    }

    fn ecspi_write(p: &mut Power, index: u16, val: u8) {
        assert!(p.write(ECSPI_INDEX_LO, 1, u32::from(index & 0xff)));
        assert!(p.write(ECSPI_INDEX_HI, 1, u32::from((index >> 8) & 0x03)));
        assert!(p.write(ECSPI_DATA, 1, u32::from(val)));
    }

    fn ecspi_write_hi_first(p: &mut Power, index: u16, val: u8) {
        assert!(p.write(ECSPI_INDEX_HI, 1, u32::from((index >> 8) & 0x03)));
        assert!(p.write(ECSPI_INDEX_LO, 1, u32::from(index & 0xff)));
        assert!(p.write(ECSPI_DATA, 1, u32::from(val)));
    }

    fn ecspi_read(p: &mut Power, index: u16) -> u8 {
        assert!(p.write(ECSPI_INDEX_LO, 1, u32::from(index & 0xff)));
        assert!(p.write(ECSPI_INDEX_HI, 1, u32::from((index >> 8) & 0x03)));
        p.read(ECSPI_DATA, 1).unwrap() as u8
    }

    fn ecspi_read_hi_first(p: &mut Power, index: u16) -> u8 {
        assert!(p.write(ECSPI_INDEX_HI, 1, u32::from((index >> 8) & 0x03)));
        assert!(p.write(ECSPI_INDEX_LO, 1, u32::from(index & 0xff)));
        p.read(ECSPI_DATA, 1).unwrap() as u8
    }

    fn boot_to_s0(p: &mut Power, start_ns: u64) -> u64 {
        p.tick(start_ns);
        mux_ecspi_pins(p);
        init_ecspi_stock_order(p);
        assert!(p.write(LDN30_BAR_ADDR, 4, 0x15e0_801f));
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_HIGH));
        assert!(p.write(PIN_GPIO100_SCI, 4, 0x0001_0300));
        ecspi_write(p, 0x101, 0x90);
        let v105 = ecspi_read(p, 0x105) | 0x07;
        ecspi_write(p, 0x105, v105);
        ecspi_write(p, 0x05a, 0x80);
        ecspi_write(p, 0x061, 0x50);
        ecspi_write(p, 0x040, 0x02);
        assert!(p.write(PIN_GPIO101_SUS1, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO102_SUS2, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO172_RSMRST, 4, GPIO_OUT_HIGH));
        // Wait for 7 ms MPWRG settle.
        let t_mpwrg = start_ns + DEFAULT_RAIL_DELAY_NS;
        p.tick(t_mpwrg);
        assert_eq!(p.rails(), (true, true, true));
        // Assert PWRSW for 50 ms.
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        let t_s0 = t_mpwrg + DEFAULT_PCH_DELAY_NS + DEFAULT_BPWRG_DELAY_NS;
        p.tick(t_s0);
        assert!(p.bpwrg());
        let t_rel = t_mpwrg + 50_000_000;
        p.tick(t_rel);
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_HIGH));
        // Retain running rails in VBAT BGPO and mark S0 in 0x40/0x44.
        ecspi_write(p, 0x040, 0x00);
        p.set_bgpo_levels([None, Some(true), Some(true), Some(true), None, None]);
        ecspi_write(p, 0x044, 0x02);
        t_rel
    }

    #[test]
    fn defaults_and_strict_access_rules() {
        let mut p = Power::default();
        assert_eq!(p.register(0x0c2), 0x06);
        assert_eq!(p.register(0x052), 0xfc);
        assert_eq!(p.register(0x105), 0xa0);
        assert_eq!(p.register(0x020), 0x81);
        assert_eq!(p.register(0x021), 0xf2);
        assert!(!p.bpwrg());
        assert_eq!(p.rails(), (false, false, false));
        assert_eq!(p.presses(), 0);
        assert_eq!(p.overlaps(), 0);
        assert_eq!(p.read(GPIO_BANK0, 1), Some(0x01)); // lid open, AC present (active low)
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x00));
        assert_eq!(p.read(GPIO_BANK15, 1), Some(0x00));
        assert_eq!(p.read(PIN_GPIO100_SCI, 4), Some(0x1000));
        assert_eq!(p.read(PIN_GPIO106_PWRSW, 4), Some(0x1000));
        assert_eq!(p.read(LDN30_BAR_ADDR, 4), Some(LDN30_BAR_POR));

        // PCR 0xf0c808 belongs to the clock/reset block.
        assert_eq!(p.read(0xf0c808, 1), None);
        assert_eq!(p.read(0xf0c808, 4), None);
        assert!(!p.write(0xf0c808, 4, 0x21));

        // Invalid widths and unmodeled offsets rejected.
        assert_eq!(p.read(ECSPI_CTRL20, 4), None);
        assert_eq!(p.read(ECSPI_CTRL20, 2), None);
        assert!(!p.write(ECSPI_CTRL20, 4, 3));
        assert_eq!(p.read(0xffc104, 1), None);
        assert!(!p.write(0xffc104, 1, 0));
        assert_eq!(p.read(PIN_ECSPI_CLK, 2), None);
        assert!(!p.write(PIN_ECSPI_CLK, 4, 0x1000)); // mux 1 rejected
        assert!(!p.write(PIN_ECSPI_CLK, 4, 0x3000)); // mux 3 rejected
        assert!(!p.write(PIN_ECSPI_CLK, 4, 0x12000)); // bit 16 rejected
        assert_eq!(p.read(0xf0cc8c, 4), None);
        assert!(!p.write(0xf0cc8c, 2, 0x0040));
        assert!(!p.write(GPIO_BANK0, 1, 0));
        assert!(!p.write(GPIO_BANK9, 1, 0));
        assert!(!p.write(GPIO_BANK15, 1, 0));
        assert_eq!(p.read(GPIO_BANK9, 4), None);
        assert_eq!(p.read(0xf0c5d8, 4), None); // GPIO166 unmodeled
        assert!(!p.write(LDN30_BAR_ADDR, 2, 0));
    }

    #[test]
    fn ecspi_mux_gate_alt_order_seeds_and_reg_semantics() {
        let mut p = Power::default();
        p.set_ctrl_seeds([0x80, 0x00, 0x40, 0x20]);
        init_ecspi_alt_order(&mut p);

        // Before muxing pins, bus is inactive and returns absent byte.
        assert_eq!(ecspi_read_hi_first(&mut p, 0x0c2), 0xff);
        ecspi_write_hi_first(&mut p, 0x043, 0x55);
        assert_eq!(p.register(0x043), 0x00);

        mux_ecspi_pins(&mut p);
        assert_eq!(p.read(ECSPI_CTRL20, 1), Some(0x83));
        assert_eq!(p.read(ECSPI_CTRL34, 1), Some(0x42));
        assert_eq!(p.read(ECSPI_CTRL3C, 1), Some(0x2c));
        assert_eq!(ecspi_read_hi_first(&mut p, 0x0c2), 0x06);
        assert_eq!(ecspi_read_hi_first(&mut p, 0x105), 0xa0);

        // GAID is read-only; independent R/W storage works.
        ecspi_write_hi_first(&mut p, 0x0c2, 0x33);
        assert_eq!(ecspi_read_hi_first(&mut p, 0x0c2), 0x06);
        ecspi_write_hi_first(&mut p, 0x043, 0x01);
        ecspi_write_hi_first(&mut p, 0x044, 0x02);
        ecspi_write_hi_first(&mut p, 0x105, 0xa7);
        assert_eq!(ecspi_read(&mut p, 0x043), 0x01);
        assert_eq!(ecspi_read(&mut p, 0x044), 0x02);
        assert_eq!(ecspi_read(&mut p, 0x105), 0xa7);

        // Unknown indexed reads are wholly undriven: the machine rejects
        // them unless exploring. Reject a posted write before queuing it
        // rather than silently dropping it later.
        assert!(p.write(ECSPI_INDEX_LO, 1, 0xff));
        assert_eq!(p.undetermined(ECSPI_DATA), 0xff);
        p.set_delay(50_000);
        assert!(!p.write(ECSPI_DATA, 1, 0));
        p.set_delay(0);

        // Wake registers 0x49 and 0x4a are W1C.
        p.wake(0x10, 0x02);
        assert_eq!(ecspi_read(&mut p, 0x049), 0x10);
        assert_eq!(ecspi_read(&mut p, 0x04a), 0x02);
        ecspi_write(&mut p, 0x04a, 0x02);
        assert_eq!(ecspi_read(&mut p, 0x04a), 0x00);
        ecspi_write(&mut p, 0x049, 0x3e);
        assert_eq!(ecspi_read(&mut p, 0x049), 0x00);
    }

    #[test]
    fn posted_write_delay_overlap_stale_read_and_warm_reset_cancel() {
        let mut p = Power::default();
        p.set_delay(1_500_000);
        mux_ecspi_pins(&mut p);
        init_ecspi_alt_order(&mut p);

        // Immediate reads with no write in flight are not stale.
        assert_eq!(ecspi_read(&mut p, 0x0c2), 0x06);
        assert_eq!(ecspi_read(&mut p, 0x105), 0xa0);
        assert_eq!(p.stale_reads(), 0);

        // Commit 0x43 = 0x77 after 1.5 ms.
        ecspi_write(&mut p, 0x043, 0x77);
        p.tick(1_499_999);
        assert_eq!(p.register(0x043), 0x00);
        p.tick(1_500_000);
        assert_eq!(p.register(0x043), 0x77);

        // Overlapping write cancels 0x11 and schedules 0x22; immediate read is stale.
        ecspi_write(&mut p, 0x044, 0x11);
        p.tick(1_600_000);
        ecspi_write(&mut p, 0x044, 0x22);
        assert_eq!(p.overlaps(), 1);
        assert_eq!(ecspi_read(&mut p, 0x044), 0xa0); // previous 0x105, not fresh 0x044
        assert_eq!(p.stale_reads(), 1);
        assert_eq!(p.overlaps(), 2);
        p.tick(3_100_000);
        assert_eq!(ecspi_read(&mut p, 0x044), 0x22);

        // Start in-flight write 0x44 = 0x99 and warm-reset before completion.
        ecspi_write(&mut p, 0x044, 0x99);
        p.reset(4_000_000);
        assert_eq!(p.reset_cancels(), 1);
        // Controller reset -> reads return absent byte until re-initialized.
        assert_eq!(ecspi_read(&mut p, 0x043), 0xff);
        mux_ecspi_pins(&mut p);
        init_ecspi_alt_order(&mut p);
        // Under default RetentionPolicy::Retain, 0x43=0x77 and 0x44=0x22 survive (0x99 cancelled).
        assert_eq!(ecspi_read(&mut p, 0x043), 0x77);
        assert_eq!(ecspi_read(&mut p, 0x044), 0x22);

        // Under RetentionPolicy::ClearOnWarmReset, ThinkEngine clears to POR.
        p.set_retention(RetentionPolicy::ClearOnWarmReset);
        p.reset(5_000_000);
        mux_ecspi_pins(&mut p);
        init_ecspi_alt_order(&mut p);
        assert_eq!(ecspi_read(&mut p, 0x043), 0x00);
        assert_eq!(ecspi_read(&mut p, 0x044), 0x00);
        assert_eq!(ecspi_read(&mut p, 0x105), 0xa0);
    }

    #[test]
    fn rsmrst_clamp_and_pwrsw_electrical_controls() {
        let mut p = Power::default();
        mux_ecspi_pins(&mut p);
        init_ecspi_stock_order(&mut p);

        // Drive SUS1, SUS2, RSMRST before 0x101 (MPWRG=0): Q200/Q201 clamps RSMRST low.
        assert!(p.write(PIN_GPIO101_SUS1, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO102_SUS2, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO172_RSMRST, 4, GPIO_OUT_HIGH));
        assert_eq!(p.rails(), (false, false, false));
        assert_eq!(p.read(GPIO_BANK15, 1), Some(0x00));

        // Pulsing PWRSW while RSMRST is clamped must not wake PCH.
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        assert_eq!(p.presses(), 1);
        p.tick(200_000);
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_HIGH));
        p.tick(500_000);
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x00));
        assert!(!p.bpwrg());

        // Now enable M_ON via 0x101=0x90 and wait 7 ms for MPWRG.
        ecspi_write(&mut p, 0x101, 0x90);
        p.tick(7_499_999);
        assert_eq!(p.rails(), (false, false, false));
        p.tick(7_500_000);
        assert_eq!(p.rails(), (true, true, true));
        assert_eq!(p.read(GPIO_BANK15, 1), Some(0x04));

        // Invalid PWRSW encodings (push-pull, wrong mux, alt-source) must not assert button.
        for bad in [0x0000_0200, 0x0000_1301, 0x0000_0701] {
            assert!(p.write(PIN_GPIO106_PWRSW, 4, bad));
            p.tick(p.now_ns + 500_000);
            assert_eq!(p.presses(), 1);
            assert!(!p.bpwrg());
        }

        // Short pulse (< 100 us) increments press count but cancels before PCH wake.
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_HIGH));
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        assert_eq!(p.presses(), 2);
        p.tick(p.now_ns + 50_000);
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_HIGH));
        p.tick(p.now_ns + 500_000);
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x00));
        assert!(!p.bpwrg());

        // Proper >= 100 us open-drain pulse wakes PCH and settles BPWRG 200 us later.
        let t_press = p.now_ns;
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        assert_eq!(p.presses(), 3);
        p.tick(t_press + 100_000);
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x03));
        assert!(!p.bpwrg());
        p.tick(t_press + 300_000);
        assert!(p.bpwrg());
    }

    #[test]
    fn cold_s0_s3_resume_shutdown_and_warm_reset_retention() {
        let mut p = Power::default();
        let t_s0 = boot_to_s0(&mut p, 1_000_000);
        assert!(p.bpwrg());
        assert_eq!(p.rails(), (true, true, true));
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x03));
        assert_eq!(p.presses(), 1);

        // Warm reset while in S0 with BGPO=0x000e retains all rails and BPWRG.
        p.reset(t_s0 + 1_000_000);
        assert!(p.bpwrg());
        assert_eq!(p.rails(), (true, true, true));
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x03));
        assert_eq!(p.read(GPIO_BANK15, 1), Some(0x04));
        assert_eq!(p.read(0xf0cc8c, 2), None);

        // Enter S3: BPWRG drops immediately, rails and SLP_S4# stay high.
        p.set_sleep(false, true);
        assert!(!p.bpwrg());
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x02));
        assert_eq!(p.rails(), (true, true, true));

        // Warm reset in S3 keeps suspend rails and SLP_S4# high, BPWRG low.
        let t_s3_rst = p.now_ns + 1_000_000;
        p.reset(t_s3_rst);
        assert!(!p.bpwrg());
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x02));
        assert_eq!(p.rails(), (true, true, true));

        // Wake from S3 via PWRSW pulse -> BPWRG settles again.
        mux_ecspi_pins(&mut p);
        init_ecspi_stock_order(&mut p);
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_HIGH));
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        assert_eq!(p.presses(), 2);
        p.tick(t_s3_rst + 300_000);
        assert!(p.bpwrg());
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x03));
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_HIGH));

        // OS shutdown (SLP_S4# low) + BGPO low handoff + 0x40 |= 0x22 turns off M_ON.
        p.set_sleep(false, false);
        assert!(!p.bpwrg());
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x00));
        // Clearing GPIO172 while BGPO owns bit 3 does not drop RSMRST until BGPO_DATA clears bit 3.
        assert!(p.write(PIN_GPIO172_RSMRST, 4, GPIO_OUT_LOW));
        assert_eq!(p.rails(), (true, true, true));
        p.set_bgpo_levels([None, Some(true), Some(true), Some(false), None, None]);
        assert_eq!(p.rails(), (true, true, false));
        p.set_bgpo_levels([None, Some(false), Some(false), Some(false), None, None]);
        assert_eq!(p.rails(), (false, false, false));
        ecspi_write(&mut p, 0x040, 0x22);
        assert!(!p.mpwrg());
        assert_eq!(p.register(0x101), 0x90);

        // Second boot after clean shutdown: clearing 0x40 bit 5 re-enables M_ON
        // even though 0x101 stayed 0x90, and releasing BGPO hands control back to GPIO.
        let t_off = p.now_ns + 1_000_000;
        p.tick(t_off);
        p.wake(0x00, 0x02);
        assert_eq!(ecspi_read(&mut p, 0x04a), 0x02);
        ecspi_write(&mut p, 0x04a, 0x02);
        assert_eq!(ecspi_read(&mut p, 0x04a), 0x00);
        // 0x101 is still 0x90, but 0x40 bit 5 holds M_ON off until cleared.
        ecspi_write(&mut p, 0x101, 0x90);
        assert!(!p.mpwrg());
        ecspi_write(&mut p, 0x040, 0x02);
        p.set_bgpo_levels([None; 6]);
        assert!(p.write(PIN_GPIO101_SUS1, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO102_SUS2, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO172_RSMRST, 4, GPIO_OUT_HIGH));
        p.tick(t_off + DEFAULT_RAIL_DELAY_NS);
        assert!(p.mpwrg());
        assert_eq!(p.rails(), (true, true, true));
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        p.tick(t_off + DEFAULT_RAIL_DELAY_NS + 300_000);
        assert!(p.bpwrg());
        assert_eq!(p.presses(), 3);
    }

    #[test]
    fn bgpo_release_drops_rails_on_warm_reset() {
        let mut p = Power::default();
        let t_s0 = boot_to_s0(&mut p, 0);
        assert!(p.bpwrg());
        p.set_bgpo_levels([None; 6]);
        p.reset(t_s0 + 1_000_000);
        assert_eq!(p.rails(), (false, false, false));
        assert!(!p.bpwrg());
    }

    #[test]
    fn warm_reset_mid_pulse_without_bgpo_drops_host_rails() {
        let mut p = Power::default();
        mux_ecspi_pins(&mut p);
        init_ecspi_stock_order(&mut p);
        ecspi_write(&mut p, 0x101, 0x90);
        assert!(p.write(PIN_GPIO101_SUS1, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO102_SUS2, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO172_RSMRST, 4, GPIO_OUT_HIGH));
        p.tick(DEFAULT_RAIL_DELAY_NS);
        assert!(p.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        p.tick(DEFAULT_RAIL_DELAY_NS + 300_000);
        assert!(p.bpwrg());

        // Reset before BGPO retention was programmed: GPIO latches clear -> host collapses,
        // while ThinkEngine retains 0x101=0x90 (MPWRG remains high until 0x40 |= 0x22).
        p.reset(DEFAULT_RAIL_DELAY_NS + 1_000_000);
        assert!(p.mpwrg());
        assert_eq!(p.rails(), (false, false, false));
        assert_eq!(p.read(GPIO_BANK9, 1), Some(0x00));
        assert!(!p.bpwrg());
    }

    #[test]
    fn ac_lid_battery_vsys_loss_and_fault_modes() {
        let mut p = Power::default();
        p.set_lid(false);
        assert_eq!(p.read(GPIO_BANK0, 1), Some(0x00));
        p.set_ac(false);
        assert_eq!(p.read(GPIO_BANK0, 1), Some(0x02));
        assert!(p.vsys()); // battery still present

        let _t = boot_to_s0(&mut p, 0);
        assert!(p.bpwrg());
        assert_eq!(p.register(0x052), 0xfc);

        // Removing battery while AC is already absent collapses VSYS, rails, BPWRG, and idx52 bit 2.
        p.set_battery(false);
        assert!(!p.vsys());
        assert!(!p.mpwrg());
        assert!(!p.bpwrg());
        assert_eq!(p.rails(), (false, false, false));
        assert_eq!(p.register(0x052) & 0x04, 0);

        // Stuck SLP_S3# blocks CPUCORE_ON / BPWRG even with SLP_S4# high.
        let mut stuck = Power::default();
        stuck.set_faults(false, true, false);
        mux_ecspi_pins(&mut stuck);
        init_ecspi_stock_order(&mut stuck);
        ecspi_write(&mut stuck, 0x101, 0x90);
        assert!(stuck.write(PIN_GPIO101_SUS1, 4, GPIO_OUT_HIGH));
        assert!(stuck.write(PIN_GPIO102_SUS2, 4, GPIO_OUT_HIGH));
        assert!(stuck.write(PIN_GPIO172_RSMRST, 4, GPIO_OUT_HIGH));
        stuck.tick(DEFAULT_RAIL_DELAY_NS);
        assert!(stuck.write(PIN_GPIO106_PWRSW, 4, PWRSW_OD_LOW));
        stuck.tick(DEFAULT_RAIL_DELAY_NS + 1_000_000);
        assert_eq!(stuck.read(GPIO_BANK9, 1), Some(0x02));
        assert!(!stuck.bpwrg());

        // Transient BPWRG glitch drops immediately and re-settles after 200 us.
        let mut glitch = Power::default();
        let t_g = boot_to_s0(&mut glitch, 0);
        glitch.set_bpwrg_dropped(true);
        assert!(!glitch.bpwrg());
        glitch.set_bpwrg_dropped(false);
        glitch.tick(t_g + 199_999);
        assert!(!glitch.bpwrg());
        glitch.tick(t_g + 200_000);
        assert!(glitch.bpwrg());
    }

    #[test]
    fn coarse_tick_jump_chains_posted_write_to_mpwrg() {
        let mut p = Power::default();
        p.set_delay(500_000);
        mux_ecspi_pins(&mut p);
        init_ecspi_stock_order(&mut p);
        assert!(p.write(PIN_GPIO101_SUS1, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO102_SUS2, 4, GPIO_OUT_HIGH));
        assert!(p.write(PIN_GPIO172_RSMRST, 4, GPIO_OUT_HIGH));
        ecspi_write(&mut p, 0x101, 0x90);
        // Single jump past 500 us posted write + 7 ms rail delay.
        p.tick(7_499_999);
        assert_eq!(p.rails(), (false, false, false));
        p.tick(7_500_000);
        assert_eq!(p.rails(), (true, true, true));
        assert_eq!(p.register(0x101), 0x90);
    }
}
