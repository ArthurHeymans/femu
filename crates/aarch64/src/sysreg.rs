//! System registers and the generic timers.

use std::collections::BTreeMap;

use crate::cpu::{Cpu, Stop};
use crate::decode::Invalidate;
use crate::mmu::Kind;
use crate::{Env, Features, Model, Trap};

/// A system register by its encoding: `op0`, `op1`, `CRn`, `CRm`, `op2`.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct SysReg(pub u16);

impl SysReg {
    pub const fn new(op0: u16, op1: u16, crn: u16, crm: u16, op2: u16) -> Self {
        Self(op0 << 14 | op1 << 11 | crn << 7 | crm << 3 | op2)
    }

    pub const fn parts(self) -> (u16, u16, u16, u16, u16) {
        let bits = self.0;
        (
            bits >> 14,
            bits >> 11 & 7,
            bits >> 7 & 0xf,
            bits >> 3 & 0xf,
            bits & 7,
        )
    }

    /// From bits 20:5 of an instruction, where the top bit is always set for
    /// registers.
    const fn from_encoding(bits: u16) -> Self {
        Self(bits)
    }
}

impl std::fmt::Display for SysReg {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let (op0, op1, crn, crm, op2) = self.parts();
        write!(f, "S{op0}_{op1}_C{crn}_C{crm}_{op2}")
    }
}

/// The timers of a core, in the order of `TIMERS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Timer {
    /// `CNTP`, of EL1.
    Physical,
    /// `CNTV`.
    Virtual,
    /// `CNTHP`, of EL2.
    Hypervisor,
    /// `CNTPS`, of secure EL1 and EL3.
    Secure,
}

const TIMERS: [Timer; 4] = [
    Timer::Physical,
    Timer::Virtual,
    Timer::Hypervisor,
    Timer::Secure,
];

#[derive(Clone, Copy, Default)]
struct TimerState {
    enabled: bool,
    masked: bool,
    compare: u64,
    output: bool,
}

/// Bits of `SCTLR_EL1` that let EL0 do something itself.
pub(crate) mod sctlr {
    /// Change the interrupt masks.
    pub const UMA: u32 = 9;
    /// Clear blocks with `DC ZVA`.
    pub const DZE: u32 = 14;
    /// Maintain the caches.
    pub const UCI: u32 = 26;
}

/// The registers with a behaviour. Arrays are indexed by exception level.
#[derive(Default)]
pub(crate) struct SysRegs {
    model: Model,
    pub sctlr: [u64; 4],
    pub tcr: [u64; 4],
    pub ttbr0: [u64; 4],
    pub ttbr1: u64,
    pub vbar: [u64; 4],
    pub elr: [u64; 4],
    pub spsr: [u64; 4],
    pub esr: [u64; 4],
    pub far: [u64; 4],
    pub scr: u64,
    pub hcr: u64,
    pub cpacr: u64,
    pub cptr: [u64; 4],
    pub par: u64,
    tpidr: [u64; 4],
    tpidrro: u64,
    pub mpidr: u64,
    vmpidr: u64,
    vpidr: u64,
    frequency: u64,
    virtual_offset: u64,
    /// `CNTKCTL_EL1`: what EL0 may use of the timers.
    kernel_timers: u64,
    /// `CNTHCTL_EL2`: what EL1 may use of the physical timer.
    hypervisor_timers: u64,
    timers: [TimerState; 4],
    /// Registers that only keep their value.
    stored: BTreeMap<SysReg, u64>,
}

impl Model {
    /// `MIDR_EL1`
    fn midr(self) -> u64 {
        match self {
            Self::CortexA35 => 0x410f_d042,
            Self::CortexA53 => 0x410f_d034,
        }
    }

    /// Whether the GIC CPU interface is in system registers.
    fn gic_registers(self) -> bool {
        self == Self::CortexA35
    }
}

const SCTLR_RES1: u64 = 0x30c5_0830;
const SCTLR_EL1_RES1: u64 = 0x30d0_0800;

impl SysRegs {
    pub fn new(features: Features) -> Self {
        let mpidr = 1 << 31 | u64::from(features.core);
        let mut regs = Self {
            model: features.model,
            sctlr: [0, SCTLR_EL1_RES1, SCTLR_RES1, SCTLR_RES1],
            mpidr,
            vmpidr: mpidr,
            vpidr: features.model.midr(),
            hypervisor_timers: 3,
            ..Self::default()
        };
        // RVBAR_EL3
        regs.stored
            .insert(SysReg::new(3, 6, 12, 0, 1), features.reset_vector);
        regs
    }
}

/// Registers of the CPU that software may read but whose value is fixed.
fn identification(model: Model, reg: SysReg) -> Option<u64> {
    Some(match reg.parts() {
        (3, 0, 0, 0, 0) => model.midr(),
        (3, 0, 0, 0, 6) => 0,
        // PFR0: both states at EL0 to EL3, and maybe GICv3 system registers.
        // Entering AArch32 state stops the run.
        (3, 0, 0, 4, 0) => 0x2222 | u64::from(model.gic_registers()) << 24,
        // DFR0: debug v8, PMUv3 not implemented here, 6 breakpoints.
        (3, 0, 0, 5, 0) => 0x1030_5006,
        // ISAR0: AES with PMULL, SHA1, SHA256, CRC32.
        (3, 0, 0, 6, 0) => 0x0001_1120,
        // MMFR0: 40-bit physical addresses, 16-bit ASIDs, all granules.
        (3, 0, 0, 7, 0) => 0x0010_1122,
        // The rest of the feature space reads as zero.
        (3, 0, 0, 1..=7, _) => 0,
        // CCSIDR: 32 KiB, 4 ways, 64-byte lines. CLIDR: L1 and unified L2.
        (3, 1, 0, 0, 0) => 0x700f_e01a,
        (3, 1, 0, 0, 1) => 0x0a20_0023,
        (3, 1, 0, 0, 7) => 0,
        // CTR: 64-byte lines, VIPT. DCZID: DC ZVA clears 64 bytes.
        (3, 3, 0, 0, 1) => 0x8444_8004,
        _ => return None,
    })
}

impl Cpu {
    fn count(&self, env: &impl Env, timer: Timer) -> u64 {
        let offset = match timer {
            Timer::Virtual => self.sys.virtual_offset,
            _ => 0,
        };
        env.counter().wrapping_sub(offset)
    }

    /// Updates the timer interrupts to the time that has passed.
    pub fn update_timers(&mut self, env: &mut impl Env) {
        for timer in TIMERS {
            let count = self.count(env, timer);
            let state = &mut self.sys.timers[timer as usize];
            let output = state.enabled && !state.masked && count >= state.compare;
            if output != state.output {
                state.output = output;
                env.timer_output(timer, output);
            }
        }
    }

    /// The system count at which the next timer interrupt is due.
    pub fn next_timer(&self) -> Option<u64> {
        let due = TIMERS.into_iter().filter_map(|timer| {
            let state = &self.sys.timers[timer as usize];
            let offset = match timer {
                Timer::Virtual => self.sys.virtual_offset,
                _ => 0,
            };
            (state.enabled && !state.masked && !state.output)
                .then(|| state.compare.wrapping_add(offset))
        });
        due.min()
    }

    fn read_timer(&mut self, env: &mut impl Env, timer: Timer, register: u16) -> u64 {
        let count = self.count(env, timer);
        let state = self.sys.timers[timer as usize];
        match register {
            // The value counts down to the compare value in 32 bits.
            0 => state.compare.wrapping_sub(count) & 0xffff_ffff,
            1 => {
                let fired = state.enabled && count >= state.compare;
                u64::from(state.enabled) | u64::from(state.masked) << 1 | u64::from(fired) << 2
            }
            _ => state.compare,
        }
    }

    fn write_timer(&mut self, env: &mut impl Env, timer: Timer, register: u16, value: u64) {
        let count = self.count(env, timer);
        let state = &mut self.sys.timers[timer as usize];
        match register {
            0 => state.compare = count.wrapping_add(value as i32 as u64),
            1 => {
                state.enabled = value & 1 != 0;
                state.masked = value & 2 != 0;
            }
            _ => state.compare = value,
        }
        self.update_timers(env);
        self.recheck = true;
    }

    fn timer_register(reg: SysReg) -> Option<(Timer, u16)> {
        match reg.parts() {
            (3, 3, 14, 2, n @ 0..=2) => Some((Timer::Physical, n)),
            (3, 3, 14, 3, n @ 0..=2) => Some((Timer::Virtual, n)),
            (3, 4, 14, 2, n @ 0..=2) => Some((Timer::Hypervisor, n)),
            (3, 7, 14, 2, n @ 0..=2) => Some((Timer::Secure, n)),
            _ => None,
        }
    }

    /// Whether `reg` belongs to the GIC CPU interface.
    fn is_gic(reg: SysReg) -> bool {
        matches!(reg.parts(), (3, 0 | 4 | 6, 12, 8..=15, _) | (3, 0, 4, 6, 0))
    }

    /// The exception level that a register of the `EL1`, `EL2` or `EL3` group
    /// belongs to.
    fn bank(op1: u16) -> Option<usize> {
        match op1 {
            0 => Some(1),
            4 => Some(2),
            6 => Some(3),
            _ => None,
        }
    }

    /// Refuses accesses from too low an exception level.
    fn check_access(&self, reg: SysReg) -> Result<(), Box<Stop>> {
        let lowest = match reg.parts().1 {
            3 => 0,
            4 => 2,
            6 => 3,
            _ => 1,
        };
        if self.el < lowest {
            return Err(Stop::undefined());
        }
        Ok(())
    }

    /// The field behind registers that are plain values.
    fn plain(&mut self, reg: SysReg) -> Option<&mut u64> {
        let (op0, op1, crn, crm, op2) = reg.parts();
        let sys = &mut self.sys;
        if op0 != 3 {
            return None;
        }
        if let Some(el) = Self::bank(op1) {
            let field = match (crn, crm, op2) {
                (1, 0, 0) => Some(&mut sys.sctlr[el]),
                (2, 0, 0) => Some(&mut sys.ttbr0[el]),
                (2, 0, 2) => Some(&mut sys.tcr[el]),
                (4, 0, 0) => Some(&mut sys.spsr[el]),
                (4, 0, 1) => Some(&mut sys.elr[el]),
                (5, 2, 0) => Some(&mut sys.esr[el]),
                (6, 0, 0) => Some(&mut sys.far[el]),
                (12, 0, 0) => Some(&mut sys.vbar[el]),
                _ => None,
            };
            if field.is_some() {
                return field;
            }
        }
        Some(match (op1, crn, crm, op2) {
            (0, 2, 0, 1) => &mut sys.ttbr1,
            (0, 1, 0, 2) => &mut sys.cpacr,
            (4, 1, 1, 2) => &mut sys.cptr[2],
            (6, 1, 1, 2) => &mut sys.cptr[3],
            (4, 1, 1, 0) => &mut sys.hcr,
            (6, 1, 1, 0) => &mut sys.scr,
            (0, 7, 4, 0) => &mut sys.par,
            (3, 13, 0, 2) => &mut sys.tpidr[0],
            (0, 13, 0, 4) => &mut sys.tpidr[1],
            (4, 13, 0, 2) => &mut sys.tpidr[2],
            (6, 13, 0, 2) => &mut sys.tpidr[3],
            (3, 13, 0, 3) => &mut sys.tpidrro,
            (4, 0, 0, 0) => &mut sys.vpidr,
            (4, 0, 0, 5) => &mut sys.vmpidr,
            (3, 14, 0, 0) => &mut sys.frequency,
            (4, 14, 0, 3) => &mut sys.virtual_offset,
            (0, 14, 1, 0) => &mut sys.kernel_timers,
            (4, 14, 1, 0) => &mut sys.hypervisor_timers,
            _ => return None,
        })
    }

    /// Whether `SCTLR_EL1` lets EL0 use what `bit` stands for.
    pub(crate) fn el0_may(&self, bit: u32) -> bool {
        self.sys.sctlr[1] >> bit & 1 != 0
    }

    /// The level that keeps software here from a timer register or counter.
    fn timer_trap(&self, reg: SysReg) -> Result<Option<u8>, Box<Stop>> {
        // The enables in CNTKCTL_EL1 and CNTHCTL_EL2.
        let (el0, el1) = match reg.parts() {
            (3, 3, 14, 0, 1) => (0, Some(0)),
            (3, 3, 14, 0, 2) => (1, None),
            (3, 3, 14, 2, 0..=2) => (9, Some(1)),
            (3, 3, 14, 3, 0..=2) => (8, None),
            // CNTPS belongs to EL3, which can share it with secure EL1.
            (3, 7, 14, 2, 0..=2) => {
                return match self.el {
                    3 => Ok(None),
                    1 if self.secure() => Ok((self.sys.scr >> 11 & 1 == 0).then_some(3)),
                    _ => Err(Stop::undefined()),
                };
            }
            _ => return Ok(None),
        };
        if self.el == 0 && self.sys.kernel_timers >> el0 & 1 == 0 {
            return Ok(Some(1));
        }
        let kept = el1.is_some_and(|bit| self.sys.hypervisor_timers >> bit & 1 == 0);
        Ok((self.el <= 1 && !self.secure() && kept).then_some(2))
    }

    /// Whether EL3 keeps a register of the GIC CPU interface to itself, which
    /// it does with the interrupts that are routed to it.
    fn gic_trap(&self, reg: SysReg) -> bool {
        const IRQ: u64 = 1 << 1;
        const FIQ: u64 = 1 << 2;
        let routed = match reg.parts() {
            // Group 0
            (_, 0, 12, 8, _) | (_, 0, 12, 12, 6) => FIQ,
            // Group 1
            (_, 0, 12, 9, _) | (_, 0, 12, 12, 0..=3 | 7) => IRQ,
            // PMR, DIR, RPR, the SGIs and CTLR
            (_, 0, 4, 6, 0) | (_, 0, 12, 11, _) | (_, 0, 12, 12, 4) => IRQ | FIQ,
            _ => return false,
        };
        self.el < 3 && self.sys.scr & routed == routed
    }

    /// Whether this level may write `reg`, if it may read it.
    fn writable(&self, reg: SysReg) -> bool {
        match reg.parts() {
            // MPIDR, CurrentEL, DCZID, the counters and RVBAR
            (3, 0, 0, 0, 5)
            | (3, 0, 4, 2, 2)
            | (3, 3, 0, 0, 7)
            | (3, 3, 14, 0, 1 | 2)
            | (3, 6, 12, 0, 1) => false,
            // TPIDRRO
            (3, 3, 13, 0, 3) => self.el != 0,
            // CNTFRQ belongs to the highest level.
            (3, 3, 14, 0, 0) => self.el == 3,
            _ => identification(self.sys.model, reg).is_none(),
        }
    }

    /// Refuses or traps accesses that this level may not make.
    fn check_register(&self, reg: SysReg, rt: u8, read: bool) -> Result<(), Box<Stop>> {
        self.check_access(reg)?;
        if Self::is_gic(reg) && !self.sys.model.gic_registers() {
            return Err(Stop::undefined());
        }
        let trap = match reg.parts() {
            (3, 3, 4, 2, 1) if self.el == 0 && !self.el0_may(sctlr::UMA) => Some(1),
            (3, 3, 4, 4, 0 | 1) => return self.check_fp(),
            (3, _, 14, ..) => self.timer_trap(reg)?,
            _ if Self::is_gic(reg) && self.gic_trap(reg) => Some(3),
            _ => None,
        };
        match trap {
            Some(target) => Err(Stop::trapped(reg, rt, read, target)),
            None => Ok(()),
        }
    }

    pub(crate) fn read_sysreg(
        &mut self,
        env: &mut impl Env,
        bits: u16,
        rt: u8,
    ) -> Result<u64, Box<Stop>> {
        let reg = SysReg::from_encoding(bits);
        self.check_register(reg, rt, true)?;
        if let Some((timer, register)) = Self::timer_register(reg) {
            env.counter_polled();
            self.recheck = true;
            return Ok(self.read_timer(env, timer, register));
        }
        if Self::is_gic(reg) {
            let context = self.context();
            return env.read_gic(reg, context).ok_or_else(Stop::undefined);
        }
        Ok(match reg.parts() {
            (3, 0, 0, 0, 5) if self.el == 1 && !self.secure() => self.sys.vmpidr,
            (3, 0, 0, 0, 5) => self.sys.mpidr,
            // DCZID: DC ZVA may be prohibited for EL0.
            (3, 3, 0, 0, 7) => {
                let allowed = self.el != 0 || self.el0_may(sctlr::DZE);
                4 | u64::from(!allowed) << 4
            }
            (3, 0, 4, 2, 0) => u64::from(self.sp_select),
            (3, 0, 4, 2, 2) => u64::from(self.el) << 2,
            (3, 3, 4, 2, 0) => u64::from(self.nzcv) << 28,
            (3, 3, 4, 2, 1) => u64::from(self.daif) << 6,
            (3, 3, 4, 4, 0) => u64::from(self.fpcr),
            (3, 3, 4, 4, 1) => u64::from(self.fpsr),
            // SP_EL0, SP_EL1, SP_EL2
            (3, 0, 4, 1, 0) => self.stack_pointer(0),
            (3, 4, 4, 1, 0) => self.stack_pointer(1),
            (3, 6, 4, 1, 0) => self.stack_pointer(2),
            (3, 3, 14, 0, 1) => {
                env.counter_polled();
                self.recheck = true;
                env.counter()
            }
            (3, 3, 14, 0, 2) => {
                env.counter_polled();
                self.recheck = true;
                self.count(env, Timer::Virtual)
            }
            _ => {
                if let Some(value) = self.plain(reg) {
                    *value
                } else if let Some(value) = identification(self.sys.model, reg) {
                    value
                } else {
                    let value = self.sys.stored.get(&reg).copied();
                    if value.is_none() {
                        env.unmodelled(reg, false, 0);
                    }
                    value.unwrap_or(0)
                }
            }
        })
    }

    pub(crate) fn write_sysreg(
        &mut self,
        env: &mut impl Env,
        bits: u16,
        rt: u8,
        value: u64,
    ) -> Result<(), Box<Stop>> {
        let reg = SysReg::from_encoding(bits);
        // An instruction that does not exist cannot be trapped.
        if !self.writable(reg) {
            return Err(Stop::undefined());
        }
        self.check_register(reg, rt, false)?;
        // Anything here may change interrupts, translation or traps.
        self.recheck = true;
        if let Some((timer, register)) = Self::timer_register(reg) {
            self.write_timer(env, timer, register, value);
            return Ok(());
        }
        if Self::is_gic(reg) {
            let context = self.context();
            return env
                .write_gic(reg, value, context)
                .ok_or_else(Stop::undefined);
        }
        match reg.parts() {
            (3, 0, 4, 2, 0) => self.select_stack(value & 1 != 0),
            (3, 3, 4, 2, 0) => self.nzcv = (value >> 28) as u8 & 0xf,
            (3, 3, 4, 2, 1) => self.daif = (value >> 6) as u8 & 0xf,
            (3, 3, 4, 4, 0) => self.fpcr = value as u32,
            (3, 3, 4, 4, 1) => self.fpsr = value as u32,
            (3, 0, 4, 1, 0) => self.set_stack_pointer(0, value),
            (3, 4, 4, 1, 0) => self.set_stack_pointer(1, value),
            (3, 6, 4, 1, 0) => self.set_stack_pointer(2, value),
            (3, 4, 1, 1, 0) if value & 1 != 0 => {
                return Err(Trap::Unimplemented("stage 2 translation (HCR_EL2.VM)".into()).into());
            }
            _ => {
                if let Some(field) = self.plain(reg) {
                    *field = value;
                } else if self.sys.stored.insert(reg, value).is_none() {
                    env.unmodelled(reg, true, value);
                }
            }
        }
        self.context_changed();
        Ok(())
    }

    /// `SYS` instructions. Caches are coherent here, so their maintenance
    /// only has to check the address.
    pub(crate) fn system_op(
        &mut self,
        env: &mut impl Env,
        bits: u16,
        rt: u8,
        value: u64,
    ) -> Result<(), Box<Stop>> {
        let reg = SysReg::from_encoding(bits);
        self.check_access(reg)?;
        let (_, op1, crn, crm, op2) = reg.parts();
        if self.el == 0 {
            let enable = match (op1, crn, crm, op2) {
                (3, 7, 4, 1) => sctlr::DZE,
                (3, 7, 5 | 10 | 11 | 14, 1) => sctlr::UCI,
                _ => return Err(Stop::undefined()),
            };
            if !self.el0_may(enable) {
                return Err(Stop::trapped(reg, rt, false, 1));
            }
        }
        match (op1, crn, crm, op2) {
            // DC ZVA
            (3, 7, 4, 1) => return self.zero_block(env, value),
            // DC CVAC, CVAU, CIVAC
            (3, 7, 10 | 11 | 14, 1) => {}
            // IC IVAU
            (3, 7, 5, 1) => {
                let place = self.translate(env, value, Kind::Read, self.el == 0);
                let place = place.map_err(|fault| Stop::data_abort(fault, value, false))?;
                let page = Invalidate::Page(place.physical(env));
                self.invalidate.push(page);
                self.recheck = true;
            }
            // IC IALLUIS, IALLU
            (0, 7, 1 | 5, 0) => {
                self.invalidate.push(Invalidate::All);
                self.recheck = true;
            }
            // DC by set, way or address
            (0, 7, 6 | 10 | 14, _) => {}
            // AT S1E1R, S1E1W, S1E0R, S1E0W, S1E2x, S1E3x
            (0, 7, 8, 0..=3) => {
                let kind = if op2 & 1 == 0 {
                    Kind::Read
                } else {
                    Kind::Write
                };
                self.probe(env, value, 1, kind, op2 >= 2);
            }
            (4 | 6, 7, 8, 0 | 1) => {
                let kind = if op2 & 1 == 0 {
                    Kind::Read
                } else {
                    Kind::Write
                };
                self.probe(env, value, (op1 / 2) as u8, kind, false);
            }
            // TLBI. The inner shareable forms have CRm 0 to 3.
            (0 | 4 | 6, 8, _, _) => {
                self.tlb.flush();
                if crm < 4 {
                    env.broadcast_tlbi();
                }
                self.recheck = true;
            }
            _ => {
                return Err(Trap::Unimplemented(format!("system instruction {reg}")).into());
            }
        }
        Ok(())
    }

    /// Drops all translations, because another core asked for it.
    pub fn flush_tlb(&mut self) {
        self.tlb.flush();
    }
}
