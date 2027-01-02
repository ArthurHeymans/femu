//! MEC1653 timing, interrupt aggregator, watchdog, PCR, VBAT, PFR, and VBAT SRAM model.
//!
//! Covers:
//! - Watchdog Timer (`0xf00400..=0xf0040d`): MEC1632 Ch. 18 (33/32768 s tick).
//! - 16-bit Basic Timers 0..3 (`0xf00c00 + 0x80*i`): MEC1632 Ch. 20 (20.27 MHz nominal MCLK).
//! - Relocated 32-bit RTOS Timer (`0xf05000..=0xf0500b`): MEC142x Ch. 19 IP at stock base (32768 Hz).
//! - EC Interrupt Aggregator (`0xf0c000..=0xf0c207`): MEC1632 Ch. 17, 16 GIRQ groups (8..=23).
//! - PCR VTR controls & clock lock (`0xf0c800..=0xf0c837`): MEC1632 Ch. 7 + stock-observed bit 0.
//! - VBAT domain (`0xf0cc00`, `0xf0cc04`, `0xf0cc80..=0xf0cc95`): PFR, Clock Enable, Week Timer & split BGPO.
//! - VBAT SRAM (`0xf0cd00..=0xf0cd7f`): 128 bytes retained across warm resets.

use tock_registers::{LocalRegisterCopy, register_bitfields};

const NS_PER_SEC: u128 = crate::NS_PER_SEC as u128;
const MCLK_HZ: u128 = crate::MCLK_HZ as u128;
const CLOCK_32K_HZ: u128 = 32_768;
const WDT_TICKS_PER_STEP: u128 = 33;
const PCR_LOCK_DELAY_NS: u64 = 100_000;

register_bitfields![u16,
    T16_CTRL [
        ENABLE OFFSET(0) NUMBITS(1) [],
        RESET OFFSET(1) NUMBITS(1) [],
        RLOAD OFFSET(7) NUMBITS(1) [],
        FILTER_BYPASS OFFSET(8) NUMBITS(1) [],
        PD OFFSET(9) NUMBITS(1) [],
        RO11 OFFSET(11) NUMBITS(1) [],
        CLK_REQ OFFSET(12) NUMBITS(1) [],
    ],
    T16_CLK [
        TCLK OFFSET(0) NUMBITS(3) [],
        FCLK OFFSET(8) NUMBITS(3) [],
    ]
];

register_bitfields![u8,
    WDT_CTL [
        ENABLE OFFSET(0) NUMBITS(1) [],
        STATUS OFFSET(1) NUMBITS(1) [],
        /// Which events stop the count.
        STALL OFFSET(2) NUMBITS(3) [],
    ],
    VBAT_CLK_EN [
        CLK_32K OFFSET(1) NUMBITS(1) [],
        XTL_32K OFFSET(3) NUMBITS(1) [],
    ]
];

register_bitfields![u32,
    RTOS_CTRL [
        ENABLE OFFSET(0) NUMBITS(1) [],
        AUTO_RELOAD OFFSET(1) NUMBITS(1) [],
        START OFFSET(2) NUMBITS(1) [],
        FW_HALT OFFSET(4) NUMBITS(1) [],
    ],
    PCR_STS [
        BIT0 OFFSET(0) NUMBITS(1) [],
        VCC_PWRGD OFFSET(1) NUMBITS(1) [],
        IRESET_OUT OFFSET(4) NUMBITS(1) [],
        FREQ_LOCK OFFSET(5) NUMBITS(1) [],
    ],
    /// Power-fail and reset status.
    PFR [
        DET32K_IN OFFSET(0) NUMBITS(1) [],
        WDT OFFSET(5) NUMBITS(1) [],
        FLASH OFFSET(6) NUMBITS(1) [],
        VBAT_RST OFFSET(7) NUMBITS(1) [],
    ],
    WT_CTRL [
        ENABLE OFFSET(0) NUMBITS(1) [],
        RESOLUTION OFFSET(1) NUMBITS(2) [
            Minute = 0,
            Second = 1,
            Millisecond = 2,
        ],
        BGPO0 OFFSET(5) NUMBITS(1) [],
        WEEK_ALARM_EN OFFSET(6) NUMBITS(1) [],
        BGPO_5_1 OFFSET(8) NUMBITS(5) [],
        VTR_CTRL_5_1 OFFSET(16) NUMBITS(5) [],
    ]
];

use WT_CTRL::RESOLUTION::Value as WeekResolution;

fn active_bits(mut mask: u32) -> impl Iterator<Item = u8> {
    core::iter::from_fn(move || {
        if mask == 0 {
            None
        } else {
            let bit = mask.trailing_zeros() as u8;
            mask &= mask - 1;
            Some(bit)
        }
    })
}

const GIRQ_FIRST_GROUP: u8 = 8;
const GIRQ_GROUP_COUNT: usize = 16;
const GIRQ_BANK_STRIDE: u32 = 20;
const GIRQ_SOURCE_MASK: u32 = 0x7fff_ffff;
const GIRQ_NORM_BIT: u32 = 0x8000_0000;
const GIRQ_PRIO_B_MASK: u32 = 0x3fff_ffff;
const GIRQ_GROUP_SELECT_MASK: u32 = 0x00ff_ff00;
const GIRQ_IRQ_ENABLE_MASK: u32 = 0x00ff_fff8;
const GIRQ_GLOBAL_POR: u32 = 0x00ff_ff00;

const GIRQ23_GROUP: u8 = 23;
const GIRQ23_WEEK_ALARM_BIT: u32 = 1 << 7;
const GIRQ23_RTOS_BIT: u32 = 1 << 15;

const VBAT_SRAM_LEN: usize = 128;

// ---------------------------------------------------------------------------
// Address decoding
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum WdtReg {
    Load,
    Control,
    Kick,
    Count,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Timer16Reg {
    Control,
    Clock,
    Reload,
    Count,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RtosReg {
    Count,
    Preload,
    Control,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum GirqBankReg {
    Source,
    Enable,
    Result,
    PriorityA,
    PriorityB,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum GirqGlobalReg {
    GroupSelect,
    IrqEnable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PcrReg {
    ClkDiv,
    StatusControl,
    ClockControl,
    LpcSleepEn,
    EcSleepEn1,
    LpcClkReq,
    EcClkReq1,
    EcSleepEn2,
    EcClkReq2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum VbatReg {
    Pfr,
    ClockEnable,
    WeekControl,
    WeekReload,
    WeekData,
    BgpoData,
    BgpoPower,
    BgpoReset,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reg {
    Wdt(WdtReg),
    Timer16 { channel: usize, reg: Timer16Reg },
    Rtos32(RtosReg),
    GirqBank { group_idx: usize, reg: GirqBankReg },
    GirqGlobal(GirqGlobalReg),
    Pcr(PcrReg),
    Vbat(VbatReg),
    VbatSram { offset: usize },
}

fn decode_addr(addr: u32) -> Option<Reg> {
    match addr {
        // Watchdog Timer (0xf00400)
        0xf00400 => Some(Reg::Wdt(WdtReg::Load)),
        0xf00404 => Some(Reg::Wdt(WdtReg::Control)),
        0xf00408 => Some(Reg::Wdt(WdtReg::Kick)),
        0xf0040c => Some(Reg::Wdt(WdtReg::Count)),

        // Four 16-bit Basic Timers (0xf00c00 + 0x80 * ch)
        0xf00c00..=0xf00dff => {
            let rel = addr - 0xf00c00;
            let channel = (rel / 0x80) as usize;
            let reg = match rel % 0x80 {
                0x00 => Timer16Reg::Control,
                0x04 => Timer16Reg::Clock,
                0x08 => Timer16Reg::Reload,
                0x0c => Timer16Reg::Count,
                _ => return None,
            };
            Some(Reg::Timer16 { channel, reg })
        }

        // Relocated 32-bit RTOS Timer (0xf05000)
        0xf05000 => Some(Reg::Rtos32(RtosReg::Count)),
        0xf05004 => Some(Reg::Rtos32(RtosReg::Preload)),
        0xf05008 => Some(Reg::Rtos32(RtosReg::Control)),

        // EC Interrupt Aggregator (0xf0c000..=0xf0c13f, 0xf0c200, 0xf0c204)
        0xf0c000..=0xf0c13f => {
            let rel = addr - 0xf0c000;
            let group_idx = (rel / GIRQ_BANK_STRIDE) as usize;
            let reg = match rel % GIRQ_BANK_STRIDE {
                0x00 => GirqBankReg::Source,
                0x04 => GirqBankReg::Enable,
                0x08 => GirqBankReg::Result,
                0x0c => GirqBankReg::PriorityA,
                0x10 => GirqBankReg::PriorityB,
                _ => return None,
            };
            Some(Reg::GirqBank { group_idx, reg })
        }
        0xf0c200 => Some(Reg::GirqGlobal(GirqGlobalReg::GroupSelect)),
        0xf0c204 => Some(Reg::GirqGlobal(GirqGlobalReg::IrqEnable)),

        // PCR VTR registers (0xf0c800)
        0xf0c800 => Some(Reg::Pcr(PcrReg::ClkDiv)),
        0xf0c808 => Some(Reg::Pcr(PcrReg::StatusControl)),
        0xf0c80c => Some(Reg::Pcr(PcrReg::ClockControl)),
        0xf0c810 => Some(Reg::Pcr(PcrReg::LpcSleepEn)),
        0xf0c814 => Some(Reg::Pcr(PcrReg::EcSleepEn1)),
        0xf0c818 => Some(Reg::Pcr(PcrReg::LpcClkReq)),
        0xf0c81c => Some(Reg::Pcr(PcrReg::EcClkReq1)),
        0xf0c830 => Some(Reg::Pcr(PcrReg::EcSleepEn2)),
        0xf0c834 => Some(Reg::Pcr(PcrReg::EcClkReq2)),

        // VBAT registers (0xf0cc00..=0xf0cc94), including split BGPO words.
        0xf0cc00 => Some(Reg::Vbat(VbatReg::Pfr)),
        0xf0cc04 => Some(Reg::Vbat(VbatReg::ClockEnable)),
        0xf0cc80 => Some(Reg::Vbat(VbatReg::WeekControl)),
        0xf0cc84 => Some(Reg::Vbat(VbatReg::WeekReload)),
        0xf0cc88 => Some(Reg::Vbat(VbatReg::WeekData)),
        0xf0cc8c => Some(Reg::Vbat(VbatReg::BgpoData)),
        0xf0cc90 => Some(Reg::Vbat(VbatReg::BgpoPower)),
        0xf0cc94 => Some(Reg::Vbat(VbatReg::BgpoReset)),

        // VBAT SRAM (0xf0cd00..=0xf0cd7f)
        0xf0cd00..=0xf0cd7f => Some(Reg::VbatSram {
            offset: (addr - 0xf0cd00) as usize,
        }),

        _ => None,
    }
}

fn mask_to_width(value: u32, size: u8) -> Option<u32> {
    match size {
        1 => Some(value & 0xff),
        2 => Some(value & 0xffff),
        4 => Some(value),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// EC Interrupt Aggregator (GIRQ8..GIRQ23)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
struct GirqBank {
    source: u32,
    enable: u32,
    norm: bool,
    priority_a: u32,
    priority_b: u32,
}

impl GirqBank {
    fn priority_of(&self, bit: u8) -> u8 {
        if bit < 16 {
            ((self.priority_a >> (2 * bit)) & 0x3) as u8
        } else {
            ((self.priority_b >> (2 * (bit - 16))) & 0x3) as u8
        }
    }

    fn active_mask(&self) -> u32 {
        self.source & self.enable & GIRQ_SOURCE_MASK
    }

    fn max_active_priority(&self) -> Option<u8> {
        active_bits(self.active_mask())
            .map(|bit| self.priority_of(bit))
            .max()
    }

    fn bits_at_priority(&self, target_prio: u8) -> u32 {
        active_bits(self.active_mask())
            .filter(|&bit| self.priority_of(bit) == target_prio)
            .fold(0u32, |out, bit| out | (1u32 << bit))
    }
}

#[derive(Clone, Debug)]
struct Girq {
    banks: [GirqBank; GIRQ_GROUP_COUNT],
    group_select: u32,
    irq_enable: u32,
}

impl Default for Girq {
    fn default() -> Self {
        Self {
            banks: [GirqBank::default(); GIRQ_GROUP_COUNT],
            group_select: GIRQ_GLOBAL_POR,
            irq_enable: GIRQ_GLOBAL_POR,
        }
    }
}

impl Girq {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn group_enabled(&self, idx: usize) -> bool {
        let group = GIRQ_FIRST_GROUP as u32 + idx as u32;
        (self.group_select & (1u32 << group)) != 0
    }

    fn group_routed(&self, idx: usize) -> bool {
        let group = GIRQ_FIRST_GROUP as u32 + idx as u32;
        (self.irq_enable & (1u32 << group)) != 0
    }

    fn raise(&mut self, group: u8, bits: u32) {
        if !(GIRQ_FIRST_GROUP..GIRQ_FIRST_GROUP + GIRQ_GROUP_COUNT as u8).contains(&group) {
            return;
        }
        let idx = (group - GIRQ_FIRST_GROUP) as usize;
        self.banks[idx].source |= bits & GIRQ_SOURCE_MASK;
    }

    fn max_priority(&self, routed_only: bool) -> Option<u8> {
        self.banks
            .iter()
            .enumerate()
            .filter(|&(idx, _)| self.group_enabled(idx) && (!routed_only || self.group_routed(idx)))
            .filter_map(|(_, bank)| bank.max_active_priority())
            .max()
    }

    fn result_for(&self, idx: usize) -> u32 {
        let bank = &self.banks[idx];
        let norm_bit = if bank.norm { GIRQ_NORM_BIT } else { 0 };
        if !self.group_enabled(idx) {
            return norm_bit;
        }
        let Some(max_prio) = self.max_priority(false) else {
            return norm_bit;
        };
        norm_bit | bank.bits_at_priority(max_prio)
    }

    fn read_bank(&self, idx: usize, reg: GirqBankReg) -> u32 {
        let bank = &self.banks[idx];
        match reg {
            GirqBankReg::Source => bank.source,
            GirqBankReg::Enable => bank.enable,
            GirqBankReg::Result => self.result_for(idx),
            GirqBankReg::PriorityA => bank.priority_a,
            GirqBankReg::PriorityB => bank.priority_b,
        }
    }

    fn write_bank(&mut self, idx: usize, reg: GirqBankReg, value: u32) -> bool {
        let bank = &mut self.banks[idx];
        match reg {
            GirqBankReg::Source => {
                if (value & !GIRQ_SOURCE_MASK) != 0 {
                    return false;
                }
                bank.source &= !value;
                true
            }
            GirqBankReg::Enable => {
                if (value & !GIRQ_SOURCE_MASK) != 0 {
                    return false;
                }
                bank.enable = value;
                true
            }
            GirqBankReg::Result => {
                if (value & GIRQ_SOURCE_MASK) != 0 {
                    return false;
                }
                bank.norm = (value & GIRQ_NORM_BIT) != 0;
                true
            }
            GirqBankReg::PriorityA => {
                bank.priority_a = value;
                true
            }
            GirqBankReg::PriorityB => {
                if (value & !GIRQ_PRIO_B_MASK) != 0 {
                    return false;
                }
                bank.priority_b = value;
                true
            }
        }
    }

    fn read_global(&self, reg: GirqGlobalReg) -> u32 {
        match reg {
            GirqGlobalReg::GroupSelect => self.group_select,
            GirqGlobalReg::IrqEnable => self.irq_enable,
        }
    }

    fn write_global(&mut self, reg: GirqGlobalReg, value: u32) -> bool {
        match reg {
            GirqGlobalReg::GroupSelect => {
                if (value & !GIRQ_GROUP_SELECT_MASK) != 0 {
                    return false;
                }
                self.group_select = value;
                true
            }
            GirqGlobalReg::IrqEnable => {
                if (value & !GIRQ_IRQ_ENABLE_MASK) != 0 {
                    return false;
                }
                self.irq_enable = value;
                true
            }
        }
    }

    /// Deliver every routed group with an asserted RESULT. ARC level masks
    /// and vector priority are CPU state, not properties of the aggregator.
    fn pending_lines(&self) -> u32 {
        let Some(priority) = self.max_priority(true) else {
            return self.irq_enable & (1 << 3);
        };
        let mut lines = 0;
        for (idx, bank) in self.banks.iter().enumerate() {
            if self.group_enabled(idx)
                && self.group_routed(idx)
                && bank.bits_at_priority(priority) != 0
            {
                lines |= 1 << (GIRQ_FIRST_GROUP as usize + idx);
            }
        }
        if lines == 0 {
            self.irq_enable & (1 << 3)
        } else {
            lines
        }
    }
}

// ---------------------------------------------------------------------------
// 16-bit Basic Timer (MEC1632 Ch. 20)
// ---------------------------------------------------------------------------

const T16_CTRL_VALID_MASK: u16 = T16_CTRL::ENABLE::SET.value
    | T16_CTRL::RESET::SET.value
    | T16_CTRL::RLOAD::SET.value
    | T16_CTRL::FILTER_BYPASS::SET.value
    | T16_CTRL::PD::SET.value
    | T16_CTRL::RO11::SET.value
    | T16_CTRL::CLK_REQ::SET.value;
const T16_CLK_VALID_MASK: u16 = T16_CLK::TCLK::SET.value | T16_CLK::FCLK::SET.value;

#[derive(Clone, Copy, Debug)]
enum Timer16State {
    Stopped {
        count: u16,
        powered_down: bool,
    },
    Resetting {
        ready_at_ns: u64,
        prev_count: u16,
        enable_was_set: bool,
    },
    Running {
        epoch_ns: u64,
        consumed_ticks: u128,
        base_count: u16,
    },
}

#[derive(Clone, Copy, Debug)]
struct Timer16 {
    state: Timer16State,
    rload: bool,
    filter_bypass: bool,
    tclk: u8,
    fclk: u8,
    reload: u16,
}

impl Default for Timer16 {
    fn default() -> Self {
        Self {
            state: Timer16State::Stopped {
                count: u16::MAX,
                powered_down: true,
            },
            rload: false,
            filter_bypass: false,
            tclk: 0,
            fclk: 0,
            reload: u16::MAX,
        }
    }
}

impl Timer16 {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn reset_duration_ns(&self) -> u64 {
        let div = 1u128 << self.tclk;
        (div * NS_PER_SEC).div_ceil(MCLK_HZ) as u64
    }

    fn total_ticks_since(&self, epoch_ns: u64, now_ns: u64) -> u128 {
        let dt = now_ns.saturating_sub(epoch_ns) as u128;
        let div = 1u128 << self.tclk;
        (dt * MCLK_HZ) / (NS_PER_SEC * div)
    }

    fn clk_req(&self) -> bool {
        !matches!(
            self.state,
            Timer16State::Stopped {
                powered_down: true,
                ..
            }
        )
    }

    fn live_count(&self, now_ns: u64) -> u16 {
        match self.state {
            Timer16State::Stopped { count, .. } => count,
            Timer16State::Resetting { prev_count, .. } => prev_count,
            Timer16State::Running {
                epoch_ns,
                consumed_ticks,
                base_count,
            } => {
                let total = self.total_ticks_since(epoch_ns, now_ns);
                let elapsed = total.saturating_sub(consumed_ticks);
                let first_span = base_count as u128 + 1;
                if elapsed < first_span {
                    base_count - elapsed as u16
                } else {
                    let next_base = if self.rload { self.reload } else { u16::MAX };
                    let period = next_base as u128 + 1;
                    let rem = (elapsed - first_span) % period;
                    next_base - rem as u16
                }
            }
        }
    }

    /// Advances timer state to `now_ns`; returns `true` if at least one underflow occurred.
    fn tick(&mut self, now_ns: u64) -> bool {
        match self.state {
            Timer16State::Stopped { .. } => false,
            Timer16State::Resetting { ready_at_ns, .. } => {
                if now_ns >= ready_at_ns {
                    self.state = Timer16State::Stopped {
                        count: self.reload,
                        powered_down: false,
                    };
                }
                false
            }
            Timer16State::Running {
                epoch_ns,
                mut consumed_ticks,
                mut base_count,
            } => {
                let total = self.total_ticks_since(epoch_ns, now_ns);
                let mut unprocessed = total.saturating_sub(consumed_ticks);
                let first_span = base_count as u128 + 1;
                if unprocessed < first_span {
                    return false;
                }
                unprocessed -= first_span;
                consumed_ticks += first_span;
                base_count = if self.rload { self.reload } else { u16::MAX };
                let period = base_count as u128 + 1;
                if unprocessed >= period {
                    let wraps = unprocessed / period;
                    consumed_ticks += wraps * period;
                }
                self.state = Timer16State::Running {
                    epoch_ns,
                    consumed_ticks,
                    base_count,
                };
                true
            }
        }
    }

    fn read(&self, reg: Timer16Reg, now_ns: u64) -> u16 {
        match reg {
            Timer16Reg::Control => {
                let mut reg = LocalRegisterCopy::<u16, T16_CTRL::Register>::new(0);
                match self.state {
                    Timer16State::Stopped {
                        powered_down: true, ..
                    } => {
                        reg.modify(T16_CTRL::PD::SET);
                    }
                    Timer16State::Stopped {
                        powered_down: false,
                        ..
                    } => {
                        reg.modify(T16_CTRL::CLK_REQ::SET);
                    }
                    Timer16State::Resetting { enable_was_set, .. } => {
                        reg.modify(T16_CTRL::RESET::SET + T16_CTRL::CLK_REQ::SET);
                        if enable_was_set {
                            reg.modify(T16_CTRL::ENABLE::SET);
                        }
                    }
                    Timer16State::Running { .. } => {
                        reg.modify(T16_CTRL::ENABLE::SET + T16_CTRL::CLK_REQ::SET);
                    }
                }
                if self.rload {
                    reg.modify(T16_CTRL::RLOAD::SET);
                }
                if self.filter_bypass {
                    reg.modify(T16_CTRL::FILTER_BYPASS::SET);
                }
                reg.get()
            }
            Timer16Reg::Clock => {
                (T16_CLK::TCLK.val(self.tclk.into()) + T16_CLK::FCLK.val(self.fclk.into())).value
            }
            Timer16Reg::Reload => self.reload,
            Timer16Reg::Count => self.live_count(now_ns),
        }
    }

    fn write(&mut self, reg: Timer16Reg, value: u16, now_ns: u64) -> bool {
        if matches!(self.state, Timer16State::Resetting { .. }) {
            return false;
        }
        match reg {
            Timer16Reg::Control => {
                if (value & !T16_CTRL_VALID_MASK) != 0 {
                    return false;
                }
                let reg = LocalRegisterCopy::<u16, T16_CTRL::Register>::new(value);
                let enable = reg.is_set(T16_CTRL::ENABLE);
                let reset = reg.is_set(T16_CTRL::RESET);
                let rload = reg.is_set(T16_CTRL::RLOAD);
                let filter_bypass = reg.is_set(T16_CTRL::FILTER_BYPASS);
                let pd = reg.is_set(T16_CTRL::PD);

                if pd && (reset || enable) {
                    return false;
                }
                match self.state {
                    Timer16State::Running { .. } => {
                        if reset || pd {
                            return false;
                        }
                        self.rload = rload;
                        self.filter_bypass = filter_bypass;
                        if !enable {
                            let frozen = self.live_count(now_ns);
                            self.state = Timer16State::Stopped {
                                count: frozen,
                                powered_down: false,
                            };
                        }
                        true
                    }
                    Timer16State::Stopped { count, .. } => {
                        self.rload = rload;
                        self.filter_bypass = filter_bypass;
                        if reset {
                            let ready_at_ns = now_ns.saturating_add(self.reset_duration_ns());
                            self.state = Timer16State::Resetting {
                                ready_at_ns,
                                prev_count: count,
                                enable_was_set: enable,
                            };
                        } else if enable {
                            self.state = Timer16State::Running {
                                epoch_ns: now_ns,
                                consumed_ticks: 0,
                                base_count: count,
                            };
                        } else {
                            self.state = Timer16State::Stopped {
                                count,
                                powered_down: pd,
                            };
                        }
                        true
                    }
                    Timer16State::Resetting { .. } => false,
                }
            }
            Timer16Reg::Clock => {
                if (value & !T16_CLK_VALID_MASK) != 0 {
                    return false;
                }
                if matches!(self.state, Timer16State::Running { .. }) {
                    return false;
                }
                let reg = LocalRegisterCopy::<u16, T16_CLK::Register>::new(value);
                self.tclk = reg.read(T16_CLK::TCLK) as u8;
                self.fclk = reg.read(T16_CLK::FCLK) as u8;
                true
            }
            Timer16Reg::Reload => {
                if value == 0 {
                    return false;
                }
                self.reload = value;
                true
            }
            Timer16Reg::Count => false,
        }
    }
}

// ---------------------------------------------------------------------------
// Relocated 32-bit RTOS Timer (MEC142x Ch. 19 IP at 0xf05000)
// ---------------------------------------------------------------------------

const RTOS_CTRL_VALID_MASK: u32 = RTOS_CTRL::ENABLE::SET.value
    | RTOS_CTRL::AUTO_RELOAD::SET.value
    | RTOS_CTRL::START::SET.value
    | RTOS_CTRL::FW_HALT::SET.value;

#[derive(Clone, Copy, Debug)]
enum RtosState {
    Disabled,
    Idle,
    Running {
        epoch_ns: u64,
        consumed_ticks: u128,
        base_count: u32,
    },
    Halted {
        count: u32,
    },
}

#[derive(Clone, Copy, Debug)]
struct Rtos32 {
    state: RtosState,
    preload: u32,
    auto_reload: bool,
    fw_halt: bool,
}

impl Default for Rtos32 {
    fn default() -> Self {
        Self {
            state: RtosState::Disabled,
            preload: 0,
            auto_reload: false,
            fw_halt: false,
        }
    }
}

impl Rtos32 {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn total_ticks_since(epoch_ns: u64, now_ns: u64) -> u128 {
        let dt = now_ns.saturating_sub(epoch_ns) as u128;
        (dt * CLOCK_32K_HZ) / NS_PER_SEC
    }

    fn live_count(&self, now_ns: u64) -> u32 {
        match self.state {
            RtosState::Disabled | RtosState::Idle => 0,
            RtosState::Halted { count } => count,
            RtosState::Running {
                epoch_ns,
                consumed_ticks,
                base_count,
            } => {
                let total = Self::total_ticks_since(epoch_ns, now_ns);
                let elapsed = total.saturating_sub(consumed_ticks);
                let span = base_count as u128;
                if elapsed < span {
                    base_count - elapsed as u32
                } else if self.auto_reload && self.preload != 0 {
                    let rem = (elapsed - span) % (self.preload as u128);
                    self.preload - rem as u32
                } else {
                    0
                }
            }
        }
    }

    /// Advances RTOS32 to `now_ns`; returns `true` if at least one expiry occurred.
    fn tick(&mut self, now_ns: u64) -> bool {
        let RtosState::Running {
            epoch_ns,
            mut consumed_ticks,
            base_count,
        } = self.state
        else {
            return false;
        };
        let total = Self::total_ticks_since(epoch_ns, now_ns);
        let mut unprocessed = total.saturating_sub(consumed_ticks);
        let first_span = base_count as u128;
        if unprocessed < first_span {
            return false;
        }
        unprocessed -= first_span;
        consumed_ticks += first_span;
        if self.auto_reload && self.preload != 0 {
            let period = self.preload as u128;
            if unprocessed >= period {
                let wraps = unprocessed / period;
                consumed_ticks += wraps * period;
            }
            self.state = RtosState::Running {
                epoch_ns,
                consumed_ticks,
                base_count: self.preload,
            };
        } else {
            self.state = RtosState::Idle;
        }
        true
    }

    fn read(&self, reg: RtosReg, now_ns: u64) -> u32 {
        match reg {
            RtosReg::Count => self.live_count(now_ns),
            RtosReg::Preload => self.preload,
            RtosReg::Control => {
                let en = !matches!(self.state, RtosState::Disabled);
                let start = matches!(
                    self.state,
                    RtosState::Running { .. } | RtosState::Halted { .. }
                );
                (RTOS_CTRL::ENABLE.val(u32::from(en))
                    + RTOS_CTRL::AUTO_RELOAD.val(u32::from(self.auto_reload))
                    + RTOS_CTRL::START.val(u32::from(start))
                    + RTOS_CTRL::FW_HALT.val(u32::from(self.fw_halt)))
                .value
            }
        }
    }

    fn write(&mut self, reg: RtosReg, value: u32, now_ns: u64) -> bool {
        match reg {
            RtosReg::Count => false,
            RtosReg::Preload => {
                let started = matches!(
                    self.state,
                    RtosState::Running { .. } | RtosState::Halted { .. }
                );
                if started && value == 0 {
                    return false;
                }
                self.preload = value;
                true
            }
            RtosReg::Control => {
                if (value & !RTOS_CTRL_VALID_MASK) != 0 {
                    return false;
                }
                let reg = LocalRegisterCopy::<u32, RTOS_CTRL::Register>::new(value);
                let en = reg.is_set(RTOS_CTRL::ENABLE);
                let auto_reload = reg.is_set(RTOS_CTRL::AUTO_RELOAD);
                let start = reg.is_set(RTOS_CTRL::START);
                let fw_halt = reg.is_set(RTOS_CTRL::FW_HALT);

                if !en {
                    if !matches!(self.state, RtosState::Disabled) {
                        // Falling edge of ENABLE resets all registers and logic.
                        self.reset();
                        return true;
                    }
                    if start {
                        return false;
                    }
                    self.auto_reload = auto_reload;
                    self.fw_halt = fw_halt;
                    return true;
                }

                self.auto_reload = auto_reload;
                self.fw_halt = fw_halt;

                if !start {
                    self.state = RtosState::Idle;
                    return true;
                }

                match self.state {
                    RtosState::Disabled | RtosState::Idle => {
                        if self.preload == 0 {
                            // Zero preload self-clears START without expiring.
                            self.state = RtosState::Idle;
                        } else if fw_halt {
                            self.state = RtosState::Halted {
                                count: self.preload,
                            };
                        } else {
                            self.state = RtosState::Running {
                                epoch_ns: now_ns,
                                consumed_ticks: 0,
                                base_count: self.preload,
                            };
                        }
                    }
                    RtosState::Running { .. } => {
                        if fw_halt {
                            let frozen = self.live_count(now_ns);
                            self.state = RtosState::Halted { count: frozen };
                        }
                    }
                    RtosState::Halted { count } => {
                        if !fw_halt {
                            self.state = RtosState::Running {
                                epoch_ns: now_ns,
                                consumed_ticks: 0,
                                base_count: count,
                            };
                        }
                    }
                }
                true
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Watchdog Timer (MEC1632 Ch. 18, 0xf00400)
// ---------------------------------------------------------------------------

const WDT_CTL_VALID_MASK: u8 =
    WDT_CTL::ENABLE::SET.value | WDT_CTL::STATUS::SET.value | WDT_CTL::STALL::SET.value;

#[derive(Clone, Copy, Debug)]
enum WdtState {
    Disabled,
    Armed { epoch_ns: u64, deadline_ns: u64 },
    Expired,
}

#[derive(Clone, Copy, Debug)]
struct Watchdog {
    load: u16,
    stall: u8,
    status: bool,
    state: WdtState,
    kicks: u64,
}

impl Default for Watchdog {
    fn default() -> Self {
        Self {
            load: u16::MAX,
            stall: 0,
            status: false,
            state: WdtState::Disabled,
            kicks: 0,
        }
    }
}

impl Watchdog {
    fn duration_ns(load: u16) -> u64 {
        let num = (load as u128) * WDT_TICKS_PER_STEP * NS_PER_SEC;
        num.div_ceil(CLOCK_32K_HZ) as u64
    }

    fn reset(&mut self, watchdog: bool) {
        self.load = u16::MAX;
        self.stall = 0;
        self.status = watchdog;
        self.state = WdtState::Disabled;
    }

    fn tick(&mut self, now_ns: u64) {
        if let WdtState::Armed { deadline_ns, .. } = self.state
            && now_ns >= deadline_ns
        {
            self.state = WdtState::Expired;
        }
    }

    fn expired(&self) -> bool {
        matches!(self.state, WdtState::Expired)
    }

    fn is_enabled(&self) -> bool {
        matches!(self.state, WdtState::Armed { .. } | WdtState::Expired)
    }

    fn remaining(&self, now_ns: u64) -> u16 {
        match self.state {
            WdtState::Disabled => self.load,
            WdtState::Expired => 0,
            WdtState::Armed {
                epoch_ns,
                deadline_ns,
            } => {
                if now_ns >= deadline_ns {
                    return 0;
                }
                let dt = now_ns.saturating_sub(epoch_ns) as u128;
                let elapsed = (dt * CLOCK_32K_HZ) / (WDT_TICKS_PER_STEP * NS_PER_SEC);
                self.load
                    .saturating_sub(elapsed.min(u16::MAX as u128) as u16)
            }
        }
    }

    fn read(&self, reg: WdtReg, size: u8, now_ns: u64) -> Option<u32> {
        match (reg, size) {
            (WdtReg::Load, 2) => Some(u32::from(self.load)),
            (WdtReg::Control, 1) => {
                let val = WDT_CTL::ENABLE.val(self.is_enabled().into())
                    + WDT_CTL::STATUS.val(self.status.into())
                    + WDT_CTL::STALL.val(self.stall);
                Some(u32::from(val.value))
            }
            (WdtReg::Kick, 1) => Some(0),
            (WdtReg::Count, 2) => Some(u32::from(self.remaining(now_ns))),
            _ => None,
        }
    }

    fn write(&mut self, reg: WdtReg, size: u8, value: u32, now_ns: u64) -> bool {
        match (reg, size) {
            (WdtReg::Load, 2) => {
                let load = value as u16;
                if load == 0 || self.is_enabled() {
                    return false;
                }
                self.load = load;
                true
            }
            (WdtReg::Control, 1) => {
                let byte = value as u8;
                if (byte & !WDT_CTL_VALID_MASK) != 0 {
                    return false;
                }
                let reg = LocalRegisterCopy::<u8, WDT_CTL::Register>::new(byte);
                if reg.is_set(WDT_CTL::STATUS) {
                    self.status = false;
                }
                self.stall = reg.read(WDT_CTL::STALL);
                let enable = reg.is_set(WDT_CTL::ENABLE);
                if !matches!(self.state, WdtState::Expired) {
                    if enable && !self.is_enabled() {
                        let deadline_ns = now_ns.saturating_add(Self::duration_ns(self.load));
                        self.state = WdtState::Armed {
                            epoch_ns: now_ns,
                            deadline_ns,
                        };
                    } else if !enable && self.is_enabled() {
                        self.state = WdtState::Disabled;
                    }
                }
                true
            }
            (WdtReg::Kick, 1) => {
                if matches!(self.state, WdtState::Armed { .. }) {
                    let deadline_ns = now_ns.saturating_add(Self::duration_ns(self.load));
                    self.state = WdtState::Armed {
                        epoch_ns: now_ns,
                        deadline_ns,
                    };
                    self.kicks = self.kicks.saturating_add(1);
                }
                true
            }
            (WdtReg::Count, _) => false,
            _ => false,
        }
    }
}

// ---------------------------------------------------------------------------
// PCR VTR Controls and Clock Lock (0xf0c800)
// ---------------------------------------------------------------------------

const PCR_STS_VALID_MASK: u32 = PCR_STS::BIT0::SET.value
    | PCR_STS::VCC_PWRGD::SET.value
    | PCR_STS::IRESET_OUT::SET.value
    | PCR_STS::FREQ_LOCK::SET.value;
const PCR_CLK_CTL_POR: u32 = 0x04;
const PCR_CLK_CTL_RW_MASK: u32 = 0xfe;

#[derive(Clone, Copy, Debug)]
enum ClockLock {
    Unlocked,
    Locking { ready_at_ns: u64 },
    Locked,
}

#[derive(Clone, Copy, Debug)]
struct Pcr {
    clk_div: u32,
    bit0_latch: bool,
    ireset_out: bool,
    bpwrg: bool,
    lock: ClockLock,
    clock_control: u32,
    lpc_sleep_en: u32,
    ec_sleep_en_1: u32,
    ec_sleep_en_2: u32,
}

impl Default for Pcr {
    fn default() -> Self {
        Self {
            clk_div: 1,
            bit0_latch: false,
            ireset_out: false,
            bpwrg: false,
            lock: ClockLock::Unlocked,
            clock_control: PCR_CLK_CTL_POR,
            lpc_sleep_en: 0,
            ec_sleep_en_1: 0,
            ec_sleep_en_2: 0,
        }
    }
}

impl Pcr {
    fn reset(&mut self, now_ns: u64, clock_source_enabled: bool) {
        let bpwrg = self.bpwrg;
        *self = Self::default();
        self.bpwrg = bpwrg;
        self.sync_clock_source(clock_source_enabled, now_ns);
    }

    fn sync_clock_source(&mut self, source_enabled: bool, now_ns: u64) {
        if !source_enabled {
            self.lock = ClockLock::Unlocked;
        } else if matches!(self.lock, ClockLock::Unlocked) {
            self.lock = ClockLock::Locking {
                ready_at_ns: now_ns.saturating_add(PCR_LOCK_DELAY_NS),
            };
        }
    }

    fn tick(&mut self, now_ns: u64, bpwrg: bool) {
        self.bpwrg = bpwrg;
        if let ClockLock::Locking { ready_at_ns } = self.lock
            && now_ns >= ready_at_ns
        {
            self.lock = ClockLock::Locked;
        }
    }

    fn status_word(&self) -> u32 {
        (PCR_STS::BIT0.val(u32::from(self.bit0_latch))
            + PCR_STS::VCC_PWRGD.val(u32::from(self.bpwrg))
            + PCR_STS::IRESET_OUT.val(u32::from(self.ireset_out))
            + PCR_STS::FREQ_LOCK.val(u32::from(matches!(self.lock, ClockLock::Locked))))
        .value
    }

    fn read(&self, reg: PcrReg, size: u8, timer_clk_req_mask: u32) -> Option<u32> {
        match (reg, size) {
            (PcrReg::StatusControl, 1) => Some(self.status_word() & 0xff),
            (PcrReg::StatusControl, 4) => Some(self.status_word()),
            (PcrReg::ClkDiv, 4) => Some(self.clk_div),
            (PcrReg::ClockControl, 4) => Some(self.clock_control),
            (PcrReg::LpcSleepEn, 4) => Some(self.lpc_sleep_en),
            (PcrReg::EcSleepEn1, 4) => Some(self.ec_sleep_en_1),
            (PcrReg::LpcClkReq, 4) => Some(0),
            (PcrReg::EcClkReq1, 4) => Some(timer_clk_req_mask),
            (PcrReg::EcSleepEn2, 4) => Some(self.ec_sleep_en_2),
            (PcrReg::EcClkReq2, 4) => Some(0),
            _ => None,
        }
    }

    fn write(&mut self, reg: PcrReg, size: u8, value: u32) -> bool {
        if size != 4 {
            return false;
        }
        match reg {
            PcrReg::ClkDiv => match value {
                0 => true, // Writing 0 has no effect (MEC1632 Table 7-36).
                1 | 2 => {
                    self.clk_div = value;
                    true
                }
                _ => false,
            },
            PcrReg::StatusControl => {
                if (value & !PCR_STS_VALID_MASK) != 0 {
                    return false;
                }
                let reg = LocalRegisterCopy::<u32, PCR_STS::Register>::new(value);
                self.bit0_latch = reg.is_set(PCR_STS::BIT0);
                self.ireset_out = reg.is_set(PCR_STS::IRESET_OUT);
                true
            }
            PcrReg::ClockControl => {
                if (value & !PCR_CLK_CTL_RW_MASK) != 0 {
                    return false;
                }
                self.clock_control = value;
                true
            }
            PcrReg::LpcSleepEn => {
                self.lpc_sleep_en = value;
                true
            }
            PcrReg::EcSleepEn1 => {
                self.ec_sleep_en_1 = value;
                true
            }
            PcrReg::EcSleepEn2 => {
                self.ec_sleep_en_2 = value;
                true
            }
            PcrReg::LpcClkReq | PcrReg::EcClkReq1 | PcrReg::EcClkReq2 => false,
        }
    }
}

// ---------------------------------------------------------------------------
// VBAT Domain: PFR (0xf0cc00), Clock Enable (0xf0cc04), Week Timer & BGPO (0xf0cc80..88),
// and 128-byte VBAT SRAM (0xf0cd00..7f). Excludes 0xf0cc8c/90/94 (owned by power).
// ---------------------------------------------------------------------------

const PFR_W1C_MASK: u32 = PFR::WDT::SET.value | PFR::FLASH::SET.value | PFR::VBAT_RST::SET.value;

const VBAT_CLK_EN_RW_MASK: u8 = 0x3f;

const WT_CTRL_BYTE0_RW_MASK: u32 = WT_CTRL::ENABLE::SET.value
    | WT_CTRL::RESOLUTION::SET.value
    | WT_CTRL::BGPO0::SET.value
    | WT_CTRL::WEEK_ALARM_EN::SET.value;
const WT_CTRL_WORD_RW_MASK: u32 =
    WT_CTRL_BYTE0_RW_MASK | WT_CTRL::BGPO_5_1::SET.value | WT_CTRL::VTR_CTRL_5_1::SET.value;
const WT_RELOAD_POR: u16 = 0x2760;

fn week_tick_ns(resolution: WeekResolution) -> u128 {
    match resolution {
        WeekResolution::Minute => 60 * NS_PER_SEC,
        WeekResolution::Second => NS_PER_SEC,
        WeekResolution::Millisecond => 1_000_000,
    }
}

#[derive(Clone, Copy, Debug)]
enum WeekTimerState {
    Stopped {
        count: u16,
    },
    Running {
        epoch_ns: u64,
        consumed_ticks: u128,
        base_count: u16,
    },
}

#[derive(Clone, Copy, Debug)]
struct WeekTimer {
    state: WeekTimerState,
    resolution: WeekResolution,
    week_alarm_en: bool,
    bgpo0: bool,
    bgpo_5_1: u8,
    vtr_ctrl_5_1: u8,
    reload: u16,
}

impl Default for WeekTimer {
    fn default() -> Self {
        Self {
            state: WeekTimerState::Running {
                epoch_ns: 0,
                consumed_ticks: 0,
                base_count: WT_RELOAD_POR,
            },
            resolution: WeekResolution::Minute,
            week_alarm_en: false,
            bgpo0: false,
            bgpo_5_1: 0,
            vtr_ctrl_5_1: 0,
            reload: WT_RELOAD_POR,
        }
    }
}

impl WeekTimer {
    fn span_for(reload: u16) -> u128 {
        if reload == 0 {
            65_536
        } else {
            reload as u128 + 1
        }
    }

    fn start_count_for(reload: u16) -> u16 {
        if reload == 0 { u16::MAX } else { reload }
    }

    fn is_enabled(&self) -> bool {
        matches!(self.state, WeekTimerState::Running { .. })
    }

    fn control_word(&self) -> u32 {
        (WT_CTRL::ENABLE.val(self.is_enabled().into())
            + WT_CTRL::RESOLUTION.val(self.resolution as u32)
            + WT_CTRL::BGPO0.val(self.bgpo0.into())
            + WT_CTRL::WEEK_ALARM_EN.val(self.week_alarm_en.into())
            + WT_CTRL::BGPO_5_1.val(self.bgpo_5_1.into())
            + WT_CTRL::VTR_CTRL_5_1.val(self.vtr_ctrl_5_1.into()))
        .value
    }

    fn live_count(&self, now_ns: u64) -> u16 {
        match self.state {
            WeekTimerState::Stopped { count } => count,
            WeekTimerState::Running {
                epoch_ns,
                consumed_ticks,
                base_count,
            } => {
                let dt = now_ns.saturating_sub(epoch_ns) as u128;
                let total = dt / week_tick_ns(self.resolution);
                let elapsed = total.saturating_sub(consumed_ticks);
                let first_span = base_count as u128 + 1;
                if elapsed < first_span {
                    base_count - elapsed as u16
                } else {
                    let next_start = Self::start_count_for(self.reload);
                    let period = Self::span_for(self.reload);
                    let rem = (elapsed - first_span) % period;
                    next_start - rem as u16
                }
            }
        }
    }

    fn tick(&mut self, now_ns: u64) -> bool {
        let WeekTimerState::Running {
            epoch_ns,
            mut consumed_ticks,
            mut base_count,
        } = self.state
        else {
            return false;
        };
        let dt = now_ns.saturating_sub(epoch_ns) as u128;
        let total = dt / week_tick_ns(self.resolution);
        let mut unprocessed = total.saturating_sub(consumed_ticks);
        let first_span = base_count as u128 + 1;
        if unprocessed < first_span {
            return false;
        }
        unprocessed -= first_span;
        consumed_ticks += first_span;
        base_count = Self::start_count_for(self.reload);
        let period = Self::span_for(self.reload);
        if unprocessed >= period {
            let wraps = unprocessed / period;
            consumed_ticks += wraps * period;
        }
        self.state = WeekTimerState::Running {
            epoch_ns,
            consumed_ticks,
            base_count,
        };
        true
    }

    fn write_control(&mut self, size: u8, value: u32, now_ns: u64) -> bool {
        let allowed = match size {
            1 => WT_CTRL_BYTE0_RW_MASK,
            4 => WT_CTRL_WORD_RW_MASK,
            _ => return false,
        };
        if (value & !allowed) != 0 {
            return false;
        }
        let reg = LocalRegisterCopy::<u32, WT_CTRL::Register>::new(value);
        let Some(new_res) = reg.read_as_enum(WT_CTRL::RESOLUTION) else {
            return false;
        };
        let new_en = reg.is_set(WT_CTRL::ENABLE);
        let was_en = self.is_enabled();
        if was_en && new_en && new_res != self.resolution {
            // MEC1632 Ch. 22: WT_ENABLE must be cleared before changing RESOLUTION.
            return false;
        }

        self.resolution = new_res;
        self.bgpo0 = reg.is_set(WT_CTRL::BGPO0);
        self.week_alarm_en = reg.is_set(WT_CTRL::WEEK_ALARM_EN);
        if size == 4 {
            self.bgpo_5_1 = reg.read(WT_CTRL::BGPO_5_1) as u8;
            self.vtr_ctrl_5_1 = reg.read(WT_CTRL::VTR_CTRL_5_1) as u8;
        }

        match (was_en, new_en) {
            (true, false) => {
                let frozen = self.live_count(now_ns);
                self.state = WeekTimerState::Stopped { count: frozen };
            }
            (false, true) => {
                self.state = WeekTimerState::Running {
                    epoch_ns: now_ns,
                    consumed_ticks: 0,
                    base_count: Self::start_count_for(self.reload),
                };
            }
            _ => {}
        }
        true
    }
}

const BGPO_VALID_MASK: u16 = 0x003f;

/// Split VBAT BGPO registers (`0xf0cc8c`, `0xf0cc90`, `0xf0cc94`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct VbatBgpo {
    data: u16,
    power: u16,
    reset: u16,
}

impl VbatBgpo {
    fn write_word(slot: &mut u16, value: u32) -> bool {
        if (value & !u32::from(BGPO_VALID_MASK)) != 0 {
            return false;
        }
        *slot = value as u16;
        true
    }

    fn warm_reset(&mut self) {
        self.data &= self.reset;
        self.power &= self.reset;
    }

    fn levels(&self) -> [Option<bool>; 6] {
        std::array::from_fn(|n| (self.power & (1 << n) != 0).then_some(self.data & (1 << n) != 0))
    }
}

#[derive(Clone, Debug)]
struct Vbat {
    pfr_w1c: u32,
    clock_enable: u8,
    week: WeekTimer,
    bgpo: VbatBgpo,
    sram: [u8; VBAT_SRAM_LEN],
}

impl Default for Vbat {
    fn default() -> Self {
        Self {
            pfr_w1c: PFR::VBAT_RST::SET.value,
            clock_enable: 0,
            week: WeekTimer::default(),
            bgpo: VbatBgpo::default(),
            sram: [0u8; VBAT_SRAM_LEN],
        }
    }
}

impl Vbat {
    fn clock_source_enabled(&self) -> bool {
        let enable = LocalRegisterCopy::<u8, VBAT_CLK_EN::Register>::new(self.clock_enable);
        enable.is_set(VBAT_CLK_EN::CLK_32K) || enable.is_set(VBAT_CLK_EN::XTL_32K)
    }

    fn note_warm_reset(&mut self, watchdog: bool) {
        if watchdog {
            self.pfr_w1c |= PFR::WDT::SET.value;
        }
        self.bgpo.warm_reset();
    }

    fn read_reg(&self, reg: VbatReg, size: u8, now_ns: u64) -> Option<u32> {
        match (reg, size) {
            (VbatReg::Pfr, 4) => Some(self.pfr_w1c | PFR::DET32K_IN::SET.value),
            (VbatReg::ClockEnable, 1) => Some(u32::from(self.clock_enable)),
            (VbatReg::WeekControl, 1) => Some(self.week.control_word() & 0xff),
            (VbatReg::WeekControl, 4) => Some(self.week.control_word()),
            (VbatReg::WeekReload, 2) => Some(u32::from(self.week.reload)),
            (VbatReg::WeekData, 2) => Some(u32::from(self.week.live_count(now_ns))),
            (VbatReg::BgpoData, 2) => Some(u32::from(self.bgpo.data)),
            (VbatReg::BgpoPower, 2) => Some(u32::from(self.bgpo.power)),
            (VbatReg::BgpoReset, 2) => Some(u32::from(self.bgpo.reset)),
            _ => None,
        }
    }

    fn write_reg(&mut self, reg: VbatReg, size: u8, value: u32, now_ns: u64) -> bool {
        match (reg, size) {
            (VbatReg::Pfr, 4) => {
                if (value & !PFR_W1C_MASK) != 0 {
                    return false;
                }
                self.pfr_w1c &= !value;
                true
            }
            (VbatReg::ClockEnable, 1) => {
                let byte = value as u8;
                if (byte & !VBAT_CLK_EN_RW_MASK) != 0 {
                    return false;
                }
                self.clock_enable = byte;
                true
            }
            (VbatReg::WeekControl, 1 | 4) => self.week.write_control(size, value, now_ns),
            (VbatReg::WeekReload, 2) => {
                if self.week.is_enabled() {
                    return false;
                }
                self.week.reload = value as u16;
                true
            }
            (VbatReg::BgpoData, 2) => VbatBgpo::write_word(&mut self.bgpo.data, value),
            (VbatReg::BgpoPower, 2) => VbatBgpo::write_word(&mut self.bgpo.power, value),
            (VbatReg::BgpoReset, 2) => VbatBgpo::write_word(&mut self.bgpo.reset, value),
            (VbatReg::WeekData, _) => false,
            _ => false,
        }
    }

    fn read_sram(&self, offset: usize, size: u8) -> Option<u32> {
        let len = usize::from(size);
        if !matches!(len, 1 | 2 | 4)
            || !offset.is_multiple_of(len)
            || offset + len > self.sram.len()
        {
            return None;
        }
        let mut bytes = [0u8; 4];
        bytes[..len].copy_from_slice(&self.sram[offset..offset + len]);
        Some(u32::from_le_bytes(bytes))
    }

    fn write_sram(&mut self, offset: usize, size: u8, value: u32) -> bool {
        let len = usize::from(size);
        if !matches!(len, 1 | 2 | 4)
            || !offset.is_multiple_of(len)
            || offset + len > self.sram.len()
        {
            return false;
        }
        let bytes = value.to_le_bytes();
        self.sram[offset..offset + len].copy_from_slice(&bytes[..len]);
        true
    }
}

// ---------------------------------------------------------------------------
// Public Timing & IRQ Subsystem
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Default)]
pub struct Timing {
    now_ns: u64,
    girq: Girq,
    timers: [Timer16; 4],
    rtos: Rtos32,
    wdt: Watchdog,
    pcr: Pcr,
    vbat: Vbat,
    reference_disconnected: bool,
}

impl Timing {
    pub(crate) fn set_reference_pin(&mut self, connected: bool) {
        self.reference_disconnected = !connected;
        self.pcr
            .sync_clock_source(connected && self.vbat.clock_source_enabled(), self.now_ns);
    }

    fn timer_clk_req_mask(&self) -> u32 {
        self.timers
            .iter()
            .enumerate()
            .fold(0u32, |mask, (ch, timer)| {
                if timer.clk_req() {
                    mask | (1u32 << ch)
                } else {
                    mask
                }
            })
    }

    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        let reg = decode_addr(addr)?;
        match reg {
            Reg::Wdt(r) => self.wdt.read(r, size, self.now_ns),
            Reg::Timer16 { channel, reg } => {
                if size != 2 {
                    return None;
                }
                Some(u32::from(self.timers[channel].read(reg, self.now_ns)))
            }
            Reg::Rtos32(r) => {
                if size != 4 {
                    return None;
                }
                Some(self.rtos.read(r, self.now_ns))
            }
            Reg::GirqBank { group_idx, reg } => {
                if size != 4 {
                    return None;
                }
                // Global priority relative to disabled groups is unresolved.
                if matches!(reg, GirqBankReg::Result)
                    && self.girq.banks.iter().enumerate().any(|(i, b)| {
                        !self.girq.group_enabled(i) && b.max_active_priority().is_some()
                    })
                {
                    return None;
                }
                Some(self.girq.read_bank(group_idx, reg))
            }
            Reg::GirqGlobal(r) => {
                if size != 4 {
                    return None;
                }
                Some(self.girq.read_global(r))
            }
            Reg::Pcr(r) => self.pcr.read(r, size, self.timer_clk_req_mask()),
            Reg::Vbat(r) => self.vbat.read_reg(r, size, self.now_ns),
            Reg::VbatSram { offset } => self.vbat.read_sram(offset, size),
        }
    }

    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        let Some(value) = mask_to_width(value, size) else {
            return false;
        };
        let Some(reg) = decode_addr(addr) else {
            return false;
        };
        match reg {
            Reg::Wdt(r) => self.wdt.write(r, size, value, self.now_ns),
            Reg::Timer16 { channel, reg } => {
                if size != 2 {
                    return false;
                }
                self.timers[channel].write(reg, value as u16, self.now_ns)
            }
            Reg::Rtos32(r) => {
                if size != 4 {
                    return false;
                }
                self.rtos.write(r, value, self.now_ns)
            }
            Reg::GirqBank { group_idx, reg } => {
                if size != 4 {
                    return false;
                }
                self.girq.write_bank(group_idx, reg, value)
            }
            Reg::GirqGlobal(r) => {
                if size != 4 {
                    return false;
                }
                self.girq.write_global(r, value)
            }
            Reg::Pcr(r) => self.pcr.write(r, size, value),
            Reg::Vbat(r) => {
                let ok = self.vbat.write_reg(r, size, value, self.now_ns);
                if ok && matches!(r, VbatReg::ClockEnable) {
                    self.pcr.sync_clock_source(
                        !self.reference_disconnected && self.vbat.clock_source_enabled(),
                        self.now_ns,
                    );
                }
                ok
            }
            Reg::VbatSram { offset } => self.vbat.write_sram(offset, size, value),
        }
    }

    pub fn tick(&mut self, now_ns: u64, bpwrg: bool) {
        if now_ns >= self.now_ns {
            self.now_ns = now_ns;
        }
        let t = self.now_ns;
        self.pcr.tick(t, bpwrg);

        for ch in 0..self.timers.len() {
            if self.timers[ch].tick(t) {
                self.girq.raise(GIRQ23_GROUP, 1u32 << ch);
            }
        }
        if self.rtos.tick(t) {
            self.girq.raise(GIRQ23_GROUP, GIRQ23_RTOS_BIT);
        }
        if self.vbat.week.tick(t) && self.vbat.week.week_alarm_en {
            self.girq.raise(GIRQ23_GROUP, GIRQ23_WEEK_ALARM_BIT);
        }
        self.wdt.tick(t);
    }

    pub fn raise(&mut self, group: u8, bits: u32) {
        self.girq.raise(group, bits);
    }

    pub fn pending_lines(&self) -> u32 {
        self.girq.pending_lines()
    }

    #[cfg(test)]
    fn irq(&self) -> Option<u8> {
        let lines = self.pending_lines();
        (lines != 0).then(|| 31 - lines.leading_zeros() as u8)
    }

    pub fn watchdog_expired(&self) -> bool {
        self.wdt.expired()
    }

    pub fn reset(&mut self, now_ns: u64, watchdog: bool) {
        self.now_ns = now_ns;
        self.girq.reset();
        for timer in &mut self.timers {
            timer.reset();
        }
        self.rtos.reset();
        self.wdt.reset(watchdog);
        self.vbat.note_warm_reset(watchdog);
        self.pcr.reset(
            now_ns,
            !self.reference_disconnected && self.vbat.clock_source_enabled(),
        );
    }

    /// A flash program or erase started (§14.4.4).
    pub fn note_flash_activity(&mut self) {
        self.vbat.pfr_w1c |= PFR::FLASH::SET.value;
    }

    /// EC_CLK_DIV: the EC clock is MCLK over this (DS00001592B §7.8.1).
    pub fn ec_clock_divider(&self) -> u32 {
        self.pcr.clk_div
    }

    pub fn kicks(&self) -> u64 {
        self.wdt.kicks
    }

    /// BGPO0..5 levels where the VBAT block owns the pin (`None` = follow GPIO).
    pub(crate) fn bgpo_levels(&self) -> [Option<bool>; 6] {
        self.vbat.bgpo.levels()
    }

    /// Read-only view of the 128-byte VBAT SRAM (`0xf0cd00..=0xf0cd7f`).
    pub(crate) fn vbat_sram(&self) -> &[u8] {
        &self.vbat.sram
    }
}

// ---------------------------------------------------------------------------
// Standalone tests (`rustc --edition 2024 --test crates/mec1653/src/timing.rs`)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stock_cold_startup_and_rtos_tick() {
        let mut t = Timing::default();

        // Stock reset entry checks WDT_CTL (cold = 0), enables VBAT 32kHz, waits for PCR FREQ_LOCK.
        assert_eq!(t.read(0xf00404, 1), Some(0));
        assert_eq!(t.read(0xf0cc04, 1), Some(0));
        assert!(t.write(0xf0cc04, 1, 0x0e));
        assert_eq!(t.read(0xf0c808, 4), Some(0));

        t.tick(99_999, false);
        assert_eq!(t.read(0xf0c808, 4), Some(0));
        t.tick(100_000, false);
        assert_eq!(t.read(0xf0c808, 4), Some(0x20));
        assert!(t.write(0xf0c808, 4, 0x21));
        assert_eq!(t.read(0xf0c808, 4), Some(0x21));

        // Stock clears all 16 GIRQ banks and configures global group/route masks.
        for i in 0..16u32 {
            assert!(t.write(0xf0c004 + i * 20, 4, 0));
            assert!(t.write(0xf0c000 + i * 20, 4, 0x7fff_ffff));
        }
        assert!(t.write(0xf0c200, 4, 0x00ff_ff00));
        assert!(t.write(0xf0c204, 4, 0x00ff_ff00));

        // Stock starts TIMER1 (MCLK/2) and RTOS32 (preload 33, auto-reload) -> GIRQ23:15.
        assert!(t.write(0xf00c84, 2, 1));
        assert!(t.write(0xf00c80, 2, 1));
        assert!(t.write(0xf05008, 4, 1));
        assert!(t.write(0xf05004, 4, 33));
        assert_eq!(t.read(0xf05008, 4), Some(1));
        assert!(t.write(0xf05008, 4, 7));
        assert!(t.write(0xf0c12c, 4, 0x8000));
        assert!(t.write(0xf0c130, 4, 0x8000));
        assert_eq!(t.irq(), None);

        // First RTOS32 expiry at ceil(33 * 1e9 / 32768) = 1_007_081 ns after start.
        t.tick(100_000 + 1_007_080, false);
        assert_eq!(t.irq(), None);
        t.tick(100_000 + 1_007_081, false);
        assert_eq!(t.irq(), Some(23));
        assert_eq!(t.read(0xf0c134, 4), Some(0x8000));
        assert!(t.write(0xf0c12c, 4, 0x8000));
        assert_eq!(t.read(0xf0c134, 4), Some(0));
        assert_eq!(t.irq(), None);

        // Stock reads 20 bytes of VBAT SRAM cold shadow and GIRQ12 SOURCE.
        for addr in 0xf0cd00..=0xf0cd13 {
            assert_eq!(t.read(addr, 1), Some(0));
        }
        assert_eq!(t.read(0xf0c050, 4), Some(0));
    }

    #[test]
    fn hardware_rust_cold_startup_and_bpwrg() {
        let mut t = Timing::default();

        // start.S clock lock sequence
        assert!(t.write(0xf0cc04, 1, 0x0e));
        t.tick(100_000, false);
        assert_eq!(t.read(0xf0c808, 4), Some(0x20));
        assert!(t.write(0xf0c808, 4, 0x21));

        // Watchdog::from_pac reads WDT_CTL (0) and PFR (0x81), clears VBAT_RST (0x80).
        assert_eq!(t.read(0xf00404, 1), Some(0));
        assert_eq!(t.read(0xf0cc00, 4), Some(0x81));
        assert!(t.write(0xf0cc00, 4, 0x80));
        assert_eq!(t.read(0xf0cc00, 4), Some(0x01));

        // VBAT boot counter at 0xf0cd20 (word read/write).
        assert_eq!(t.read(0xf0cd20, 4), Some(0));
        assert!(t.write(0xf0cd20, 4, 1));
        assert_eq!(t.read(0xf0cd20, 4), Some(1));

        // Arm WDT with load=5000 (0x1388), ctl=0x11, kick=1.
        assert!(t.write(0xf00400, 2, 0x1388));
        assert!(t.write(0xf00404, 1, 0x11));
        assert!(t.write(0xf00408, 1, 1));
        assert_eq!(t.kicks(), 1);

        // Configure Timer0 for 1 ms (reload 20269, async reset, then RLOAD|ENABLE).
        assert!(t.write(0xf00c04, 2, 0));
        assert!(t.write(0xf00c08, 2, 20269));
        assert!(t.write(0xf00c00, 2, 0x82));
        assert_eq!(t.read(0xf00c00, 2), Some(0x1082));
        t.tick(100_050, false); // 1 TCLK at 20.27 MHz = 50 ns
        assert_eq!(t.read(0xf00c00, 2), Some(0x1080));
        assert_eq!(t.read(0xf00c0c, 2), Some(20269));
        assert!(t.write(0xf00c00, 2, 0x81));

        // Enable GIRQ12:2, GIRQ16:3, GIRQ23:0 and route them.
        assert!(t.write(0xf0c050, 4, 4));
        assert!(t.write(0xf0c054, 4, 4));
        assert!(t.write(0xf0c0a0, 4, 8));
        assert!(t.write(0xf0c0a4, 4, 8));
        assert!(t.write(0xf0c12c, 4, 1));
        assert!(t.write(0xf0c130, 4, 1));
        assert!(t.write(0xf0c200, 4, 0x009f_1000));
        assert!(t.write(0xf0c204, 4, 0x009f_1000));

        // Timer0 fires at exact 1_000_000 ns period; byte read of PCR tracks live bpwrg.
        t.tick(100_050 + 999_999, false);
        assert_eq!(t.irq(), None);
        assert_eq!(t.read(0xf0c808, 1), Some(0x21));

        t.tick(100_050 + 1_000_000, true);
        assert_eq!(t.irq(), Some(23));
        assert_eq!(t.read(0xf0c808, 1), Some(0x23));
        assert_eq!(t.read(0xf0c12c, 4), Some(1));
        assert!(t.write(0xf0c12c, 4, 1));
        assert_eq!(t.irq(), None);

        // External peripheral IRQ via raise -> RESULT -> W1C.
        t.raise(12, 1 << 2);
        t.raise(16, 1 << 3);
        assert_eq!(t.pending_lines(), (1 << 12) | (1 << 16));
        assert_eq!(t.irq(), Some(16)); // default ARC level assignment
        assert_eq!(t.read(0xf0c0a8, 4), Some(1 << 3));
        assert!(t.write(0xf0c0a0, 4, 1 << 3));
        assert_eq!(t.irq(), Some(12));
        assert_eq!(t.read(0xf0c058, 4), Some(1 << 2));
        assert!(t.write(0xf0c050, 4, 1 << 2));
        assert_eq!(t.irq(), None);
    }

    #[test]
    fn girq_priority_gates_and_strict_rejections() {
        let mut t = Timing::default();

        // Group select and IRQ enable independently gate vector delivery.
        t.raise(23, 1);
        assert!(t.write(0xf0c130, 4, 1));
        assert!(t.write(0xf0c200, 4, 0));
        assert_eq!(t.irq(), None);
        assert_eq!(t.read(0xf0c134, 4), None); // masked active group: unsupported arbitration

        assert!(t.write(0xf0c200, 4, 1 << 23));
        assert!(t.write(0xf0c204, 4, 0));
        assert_eq!(t.irq(), None);
        assert_eq!(t.read(0xf0c134, 4), Some(1)); // IRQ_ENABLE does not mask RESULT

        assert!(t.write(0xf0c204, 4, 1 << 23));
        assert_eq!(t.irq(), Some(23));

        // Priority beats group number: give GIRQ8 bit 5 priority 3 vs GIRQ23 bit 0 priority 1.
        t.raise(8, 1 << 5);
        assert!(t.write(0xf0c004, 4, 1 << 5));
        assert!(t.write(0xf0c00c, 4, 3 << 10)); // GIRQ8 bit 5 -> prio 3
        assert!(t.write(0xf0c138, 4, 1)); // GIRQ23 bit 0 -> prio 1
        assert!(t.write(0xf0c200, 4, (1 << 8) | (1 << 23)));
        assert!(t.write(0xf0c204, 4, (1 << 8) | (1 << 23)));
        assert_eq!(t.irq(), Some(8));
        assert_eq!(t.read(0xf0c008, 4), Some(1 << 5));
        assert_eq!(t.read(0xf0c134, 4), Some(0));

        // Independent writable NORM bit 31 in RESULT.
        assert!(t.write(0xf0c008, 4, 0x8000_0000));
        assert_eq!(t.read(0xf0c008, 4), Some(0x8000_0020));
        assert!(!t.write(0xf0c008, 4, 1)); // RO data bits rejected

        // Strict reserved/width checks.
        assert!(!t.write(0xf0c000, 4, 0x8000_0000));
        assert!(!t.write(0xf0c004, 4, 0x8000_0000));
        assert!(!t.write(0xf0c010, 4, 0xc000_0000));
        assert!(!t.write(0xf0c200, 4, 1));
        assert!(!t.write(0xf0c204, 4, 1));
        assert!(t.write(0xf0c204, 4, 1 << 3)); // IRQ3 bit is valid
        assert_eq!(t.read(0xf0c000, 2), None);
        assert!(!t.write(0xf0c000, 1, 0));
    }

    #[test]
    fn wdt_lifecycle_expiry_and_warm_reset_retention() {
        let mut t = Timing::default();

        // Cold defaults & disabled kick is a no-op.
        assert_eq!(t.read(0xf00400, 2), Some(0xffff));
        assert_eq!(t.read(0xf00404, 1), Some(0));
        assert_eq!(t.read(0xf00408, 1), Some(0));
        assert_eq!(t.read(0xf0040c, 2), Some(0xffff));
        assert!(t.write(0xf00408, 1, 1));
        assert_eq!(t.kicks(), 0);

        // Negative controls: bad width, zero load, reserved ctl, RO count, load while enabled.
        assert!(!t.write(0xf00400, 1, 5));
        assert!(!t.write(0xf00404, 2, 1));
        assert!(!t.write(0xf00400, 2, 0));
        assert!(!t.write(0xf00404, 1, 0x80));
        assert!(!t.write(0xf0040c, 2, 1));
        assert!(!t.write(0xf0cc00, 4, 0x01)); // RO DET32K_IN rejected

        // Clear VBAT_RST, write VBAT SRAM and VBAT clock enable.
        assert!(t.write(0xf0cc00, 4, 0x80));
        assert!(t.write(0xf0cc04, 1, 0x0e));
        assert!(t.write(0xf0cd30, 4, 0xdead_beef));

        // Arm load=3 (ceil(3 * 33 * 1e9 / 32768) = 3_021_241 ns), verify countdown & kick.
        assert!(t.write(0xf00400, 2, 3));
        assert!(t.write(0xf00404, 1, 0x11));
        assert!(!t.write(0xf00400, 2, 4)); // load while enabled rejected

        t.tick(1_500_000, false);
        assert_eq!(t.read(0xf0040c, 2), Some(2));
        assert!(!t.watchdog_expired());
        assert!(t.write(0xf00408, 1, 1));
        assert_eq!(t.kicks(), 1);
        assert_eq!(t.read(0xf0040c, 2), Some(3));

        // Let WDT expire at 1_500_000 + 3_021_241 = 4_521_241 ns.
        t.tick(4_521_240, false);
        assert!(!t.watchdog_expired());
        t.tick(4_521_241, false);
        assert!(t.watchdog_expired());
        assert_eq!(t.read(0xf0040c, 2), Some(0));

        // WDT warm reset: VTR clears, WDT_STATUS=1, PFR.WDT=1, VBAT_RST stays 0, VBAT SRAM & clk retained.
        t.raise(12, 4);
        t.reset(4_521_241, true);
        assert!(!t.watchdog_expired());
        assert_eq!(t.read(0xf00400, 2), Some(0xffff));
        assert_eq!(t.read(0xf00404, 1), Some(0x02));
        assert_eq!(t.read(0xf0cc00, 4), Some(0x21));
        assert_eq!(t.read(0xf0cc04, 1), Some(0x0e));
        assert_eq!(t.read(0xf0cd30, 4), Some(0xdead_beef));
        assert_eq!(t.read(0xf0c050, 4), Some(0));
        assert_eq!(t.kicks(), 1);

        // WDT_STATUS is W1C (writing 0 keeps it set, writing 2 clears it).
        assert!(t.write(0xf00404, 1, 0));
        assert_eq!(t.read(0xf00404, 1), Some(0x02));
        assert!(t.write(0xf00404, 1, 0x02));
        assert_eq!(t.read(0xf00404, 1), Some(0x00));
        assert!(t.write(0xf0cc00, 4, 0x20));
        assert_eq!(t.read(0xf0cc00, 4), Some(0x01));

        // External warm reset clears WDT_STATUS, does not set PFR.WDT, retains VBAT SRAM.
        t.reset(5_000_000, false);
        assert_eq!(t.read(0xf00404, 1), Some(0x00));
        assert_eq!(t.read(0xf0cc00, 4), Some(0x01));
        assert_eq!(t.read(0xf0cd30, 4), Some(0xdead_beef));
    }

    #[test]
    fn timer16_and_rtos32_edge_cases() {
        let mut t = Timing::default();

        // Timer16 strict rejections: non-16-bit, zero reload, running clock change, PD/reset races.
        assert_eq!(t.read(0xf00c80, 4), None);
        assert!(!t.write(0xf00c80, 1, 0));
        assert!(!t.write(0xf00c88, 2, 0));
        assert!(!t.write(0xf00c8c, 2, 1));
        assert!(!t.write(0xf00c80, 2, 0x0202)); // PD + RESET
        assert!(!t.write(0xf00c84, 2, 8)); // reserved TCLK

        // Timer16 reset with div=7 (ceil(128e9 / 20_270_000) = 6315 ns) clears ENABLE+RESET and loads RELOAD.
        assert!(t.write(0xf00c84, 2, 7));
        assert!(t.write(0xf00c88, 2, 0x4321));
        assert!(t.write(0xf00c80, 2, 0x83));
        assert!(!t.write(0xf00c80, 2, 0)); // write during pending reset rejected
        t.tick(6314, false);
        assert_eq!(t.read(0xf00c80, 2), Some(0x1083));
        t.tick(6315, false);
        assert_eq!(t.read(0xf00c80, 2), Some(0x1080));
        assert_eq!(t.read(0xf00c8c, 2), Some(0x4321));

        // Running clock change and running reset rejected.
        assert!(t.write(0xf00c80, 2, 0x81));
        assert!(!t.write(0xf00c84, 2, 0));
        assert!(!t.write(0xf00c80, 2, 2));
        assert!(!t.write(0xf00c80, 2, 0x201));

        // RTOS32: zero start self-clears; FW_HALT freezes & rejects zero preload; falling ENABLE resets all.
        assert!(t.write(0xf05008, 4, 1));
        assert!(t.write(0xf05008, 4, 7));
        assert_eq!(t.read(0xf05008, 4), Some(3)); // START self-cleared on preload=0
        assert!(t.write(0xf05004, 4, 10));
        assert!(t.write(0xf05008, 4, 0x17)); // ENABLE|AUTO_RELOAD|START|FW_HALT
        assert!(!t.write(0xf05004, 4, 0)); // zero preload while started/halted rejected
        assert!(t.write(0xf05008, 4, 0x16)); // falling ENABLE dominates other bits
        assert_eq!(t.read(0xf05008, 4), Some(0));
        assert_eq!(t.read(0xf05004, 4), Some(0));
        assert_eq!(t.read(0xf05000, 4), Some(0));
        assert!(!t.write(0xf05008, 4, 4)); // START while disabled rejected
    }

    #[test]
    fn vbat_bgpo_ownership_and_excluded_ranges() {
        let mut t = Timing::default();

        // Timing owns split BGPO registers 0xf0cc8c/90/94 (halfword only, bits 5:0).
        assert!(t.write(0xf0cc8c, 2, 0x000e));
        assert!(t.write(0xf0cc90, 2, 0x000e));
        assert!(t.write(0xf0cc94, 2, 0x0002));
        assert_eq!(t.read(0xf0cc8c, 4), None);
        assert!(!t.write(0xf0cc8c, 2, 0x0040));
        assert_eq!(
            t.bgpo_levels(),
            [None, Some(true), Some(true), Some(true), None, None]
        );
        t.reset(0, false);
        assert_eq!(t.read(0xf0cc8c, 2), Some(0x0002));
        assert_eq!(t.read(0xf0cc90, 2), Some(0x0002));
        assert_eq!(t.bgpo_levels(), [None, Some(true), None, None, None, None]);

        // GPIO, VCI, and EEPROM are not owned here.
        for addr in [0xf0c400, 0xf0c5d4, 0xf0c700, 0xf0d000, 0xf0d008, 0xf02c00] {
            assert_eq!(t.read(addr, 4), None);
            assert!(!t.write(addr, 4, 0));
        }

        // MEC1632 Week Timer / BGPO at 0xf0cc80/84/88 works and survives warm reset.
        assert_eq!(t.read(0xf0cc80, 4), Some(0x01));
        assert_eq!(t.read(0xf0cc84, 2), Some(0x2760));
        assert_eq!(t.read(0xf0cc88, 2), Some(0x2760));
        assert!(!t.write(0xf0cc84, 2, 5)); // cannot write reload while WT_ENABLE=1

        // Disable week timer, program 1 ms resolution + reload=2, set BGPO0 & BGPO1 + VTR_CTRL1.
        assert!(t.write(0xf0cc80, 4, 0x0001_0120));
        assert!(t.write(0xf0cc84, 2, 2));
        assert!(t.write(0xf0cc80, 4, 0x0001_0165)); // WT_ENABLE | RES=10(1ms) | BGPO0 | WEEK_ALRM_EN | BGPO1 | VTR_CTRL1
        t.tick(3_000_000, false); // 3 ticks (2 -> 1 -> 0 -> underflow)
        assert_eq!(t.read(0xf0c12c, 4), Some(GIRQ23_WEEK_ALARM_BIT));

        // Warm reset retains Week Timer / BGPO state.
        t.reset(3_000_000, false);
        assert_eq!(t.read(0xf0cc80, 4), Some(0x0001_0165));
        assert_eq!(t.read(0xf0cc84, 2), Some(2));
    }

    #[test]
    fn pcr_clock_lock_cancellation_and_rearm() {
        let mut t = Timing::default();

        // Software cannot set RO FREQ_LOCK directly; reserved bits are rejected.
        assert!(t.write(0xf0c808, 4, 0x20));
        assert_eq!(t.read(0xf0c808, 4), Some(0));
        assert!(!t.write(0xf0c808, 4, 0x80));
        assert_eq!(t.read(0xf0cc04, 4), None); // VBAT clock enable is byte-only

        // Arm, cancel before deadline -> must not lock.
        assert!(t.write(0xf0cc04, 1, 0x02));
        t.tick(50_000, false);
        assert!(t.write(0xf0cc04, 1, 0x00));
        t.tick(200_000, false);
        assert_eq!(t.read(0xf0c808, 4), Some(0));

        // Re-arm -> locks 100 us later, disabling clears lock immediately.
        assert!(t.write(0xf0cc04, 1, 0x02));
        t.tick(299_999, false);
        assert_eq!(t.read(0xf0c808, 4), Some(0));
        t.tick(300_000, false);
        assert_eq!(t.read(0xf0c808, 4), Some(0x20));
        assert!(t.write(0xf0cc04, 1, 0x00));
        assert_eq!(t.read(0xf0c808, 4), Some(0));
    }

    #[test]
    fn rational_timer_epochs_and_pause_resume() {
        let mut t = Timing::default();

        // Timer0: 35 consecutive 1 ms periods (20270 ticks @ 20.27 MHz) with zero drift.
        assert!(t.write(0xf00c04, 2, 0));
        assert!(t.write(0xf00c08, 2, 20269));
        assert!(t.write(0xf00c00, 2, 0x82));
        t.tick(50, false);
        assert!(t.write(0xf00c00, 2, 0x81));
        assert!(t.write(0xf0c130, 4, 1));
        for n in 1..=35u64 {
            t.tick(50 + n * 1_000_000 - 1, false);
            assert_eq!(t.irq(), None, "early firing before period {n}");
            t.tick(50 + n * 1_000_000, false);
            assert_eq!(t.irq(), Some(23), "missed firing at period {n}");
            assert!(t.write(0xf0c12c, 4, 1));
            assert_eq!(t.irq(), None);
        }

        // Pause Timer0 before testing Timer2 independently.
        assert!(t.write(0xf00c00, 2, 0x80));

        // Timer2: freeze preserves count, deferred reload applies on underflow, all TCLK divisors.
        assert!(t.write(0xf00d04, 2, 3)); // MCLK / 8
        assert!(t.write(0xf00d08, 2, 10));
        assert!(t.write(0xf00d00, 2, 0x82));
        let reset_ns = (8 * NS_PER_SEC).div_ceil(MCLK_HZ) as u64;
        let base_t = 40_000_000u64;
        t.tick(base_t + reset_ns, false);
        assert_eq!(t.read(0xf00d0c, 2), Some(10));
        assert!(t.write(0xf00d00, 2, 0x81));
        t.tick(base_t + reset_ns + 2_000, false); // floor(2000 * 20_270_000 / 8e9) = 5 ticks
        let mid = t.read(0xf00d0c, 2).unwrap();
        assert_eq!(mid, 5);
        assert!(t.write(0xf00d00, 2, 0x80)); // pause
        t.tick(base_t + reset_ns + 50_000, false);
        assert_eq!(t.read(0xf00d0c, 2), Some(5)); // count frozen while stopped
        assert!(t.write(0xf00d08, 2, 20)); // reload update does not change frozen count
        assert_eq!(t.read(0xf00d0c, 2), Some(5));
        assert!(t.write(0xf00d00, 2, 0x81)); // resume with fresh phase (6 ticks to underflow)
        let six_ticks_ns = (6 * 8 * NS_PER_SEC).div_ceil(MCLK_HZ) as u64;
        t.tick(base_t + reset_ns + 50_000 + six_ticks_ns, false);
        assert_eq!(t.read(0xf0c12c, 4), Some(1 << 2));
        assert_eq!(t.read(0xf00d0c, 2), Some(20)); // reloaded new value

        // Pause Timer2 before testing RTOS32 independently.
        assert!(t.write(0xf00d00, 2, 0x80));

        // RTOS32: one-shot clears START on expiry; FW_HALT freezes and resumes without losing count.
        assert!(t.write(0xf0c12c, 4, 0x7fff_ffff));
        assert!(t.write(0xf05008, 4, 1));
        assert!(t.write(0xf05004, 4, 10));
        let rtos_t0 = base_t + reset_ns + 50_000 + six_ticks_ns;
        assert!(t.write(0xf05008, 4, 5)); // ENABLE | START (one-shot)
        let four_ticks_ns = (4 * NS_PER_SEC).div_ceil(CLOCK_32K_HZ) as u64;
        t.tick(rtos_t0 + four_ticks_ns, false);
        assert_eq!(t.read(0xf05000, 4), Some(6));
        assert!(t.write(0xf05008, 4, 0x15)); // FW_HALT
        t.tick(rtos_t0 + four_ticks_ns + 500_000, false);
        assert_eq!(t.read(0xf05000, 4), Some(6)); // frozen while halted
        assert_eq!(t.read(0xf0c12c, 4), Some(0));
        assert!(t.write(0xf05008, 4, 5)); // resume from 6 ticks
        let resume_t = rtos_t0 + four_ticks_ns + 500_000;
        let six_rtos_ns = (6 * NS_PER_SEC).div_ceil(CLOCK_32K_HZ) as u64;
        t.tick(resume_t + six_rtos_ns - 1, false);
        assert_eq!(t.read(0xf05000, 4), Some(1));
        assert_eq!(t.read(0xf0c12c, 4), Some(0));
        t.tick(resume_t + six_rtos_ns, false);
        assert_eq!(t.read(0xf0c12c, 4), Some(GIRQ23_RTOS_BIT));
        assert_eq!(t.read(0xf05008, 4), Some(1)); // START self-cleared
        assert_eq!(t.read(0xf05000, 4), Some(0));
    }
}
