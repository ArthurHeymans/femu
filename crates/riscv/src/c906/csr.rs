//! Control and status registers.

use std::collections::BTreeMap;
use std::fmt;

use super::pmp::Pmp;
use super::{Cpu, Env, Privilege, Stop, cause, interrupt};
use crate::insn::Insn;

/// Bits of `mstatus`.
pub(super) mod status {
    pub const SIE: u64 = 1 << 1;
    pub const MIE: u64 = 1 << 3;
    pub const SPIE: u64 = 1 << 5;
    pub const MPIE: u64 = 1 << 7;
    pub const SPP: u64 = 1 << 8;
    pub const MPP_SHIFT: u32 = 11;
    pub const MPP: u64 = 3 << MPP_SHIFT;
    pub const FS: u64 = 3 << 13;
    /// Where the C906 has the state of its vector unit.
    pub const VS: u64 = 3 << 23;
    pub const MPRV: u64 = 1 << 17;
    pub const SUM: u64 = 1 << 18;
    pub const MXR: u64 = 1 << 19;
    pub const TVM: u64 = 1 << 20;
    pub const TW: u64 = 1 << 21;
    pub const TSR: u64 = 1 << 22;
    /// Supervisor and user mode have 64 bits, always.
    pub const XLEN: u64 = 2 << 34 | 2 << 32;
    pub const DIRTY: u64 = 1 << 63;

    pub const SUPERVISOR: u64 = SIE | SPIE | SPP | FS | VS | SUM | MXR;
    pub const MACHINE: u64 = SUPERVISOR | MIE | MPIE | MPP | MPRV | TVM | TW | TSR;
}

/// RV64 with A, C, D, F, I, M, S, U, V and non-standard extensions.
const MISA: u64 = 2 << 62 | 0x00b4_112d;
const VENDOR: u64 = 0x5b7;

/// Exceptions and interrupts that can go to supervisor mode.
const DELEGABLE_EXCEPTIONS: u64 = 0xb3ff;
const SUPERVISOR_INTERRUPTS: u64 =
    interrupt::SUPERVISOR_SOFTWARE | interrupt::SUPERVISOR_TIMER | interrupt::SUPERVISOR_EXTERNAL;
const MACHINE_INTERRUPTS: u64 =
    interrupt::MACHINE_SOFTWARE | interrupt::MACHINE_TIMER | interrupt::MACHINE_EXTERNAL;

/// Bits of the T-Head `mxstatus`.
pub(super) mod extended {
    /// Misaligned accesses to memory work.
    pub const MISALIGNED: u64 = 1 << 15;
    /// The top bits of a page table entry are memory attributes.
    pub const PAGE_ATTRIBUTES: u64 = 1 << 21;
    /// The T-Head instructions exist.
    pub const INSTRUCTIONS: u64 = 1 << 22;
}

pub(super) struct Csrs {
    pub mstatus: u64,
    pub medeleg: u64,
    pub mideleg: u64,
    pub mie: u64,
    /// The bits of `mip` that software sets.
    pub software_pending: u64,
    vector: [u64; 2],
    counter_enable: [u64; 2],
    scratch: [u64; 2],
    epc: [u64; 2],
    cause: [u64; 2],
    value: [u64; 2],
    pub satp: u64,
    pub pmp: Pmp,
    /// Rounding mode and flags, which nothing here sets.
    fcsr: u64,
    pub mxstatus: u64,
    pub retired: u64,
    /// What software added to the cycle and instruction counters.
    offsets: [u64; 2],
    /// Registers that only keep their value.
    stored: BTreeMap<u16, u64>,
}

impl Default for Csrs {
    fn default() -> Self {
        Self {
            mstatus: status::XLEN,
            medeleg: 0,
            mideleg: 0,
            mie: 0,
            software_pending: 0,
            vector: [0; 2],
            counter_enable: [0; 2],
            scratch: [0; 2],
            epc: [0; 2],
            cause: [0; 2],
            value: [0; 2],
            satp: 0,
            pmp: Pmp::default(),
            fcsr: 0,
            mxstatus: extended::MISALIGNED,
            retired: 0,
            offsets: [0; 2],
            stored: BTreeMap::new(),
        }
    }
}

/// Where the supervisor and machine versions of a register are.
const S: usize = 0;
const M: usize = 1;

impl Csrs {
    pub fn interrupts_enabled(&self, level: Privilege) -> bool {
        let bit = match level {
            Privilege::Machine => status::MIE,
            _ => status::SIE,
        };
        self.mstatus & bit != 0
    }

    /// Saves the state for the handler at `target` and returns where it is.
    pub fn enter(
        &mut self,
        target: Privilege,
        from: Privilege,
        pc: u64,
        cause: u64,
        value: u64,
    ) -> u64 {
        let (bank, enable, previous) = match target {
            Privilege::Machine => (M, status::MIE, status::MPIE),
            _ => (S, status::SIE, status::SPIE),
        };
        let enabled = self.mstatus & enable != 0;
        self.mstatus &= !(enable | previous);
        if enabled {
            self.mstatus |= previous;
        }
        if target == Privilege::Machine {
            self.mstatus = self.mstatus & !status::MPP | (from as u64) << status::MPP_SHIFT;
        } else {
            self.mstatus &= !status::SPP;
            if from == Privilege::Supervisor {
                self.mstatus |= status::SPP;
            }
        }
        self.epc[bank] = pc;
        self.cause[bank] = cause;
        self.value[bank] = value;
        let base = self.vector[bank] & !3;
        let vectored = self.vector[bank] & 1 != 0 && cause >> 63 != 0;
        base + if vectored { 4 * (cause & 63) } else { 0 }
    }

    /// Restores the state from before the handler at `from`.
    pub fn leave(&mut self, from: Privilege) -> (u64, Privilege) {
        let machine = from == Privilege::Machine;
        let (bank, enable, previous) = if machine {
            (M, status::MIE, status::MPIE)
        } else {
            (S, status::SIE, status::SPIE)
        };
        let to = if machine {
            Privilege::from_bits(self.mstatus >> status::MPP_SHIFT)
        } else {
            Privilege::from_bits(u64::from(self.mstatus & status::SPP != 0))
        };
        let enabled = self.mstatus & previous != 0;
        self.mstatus &= !enable;
        if enabled {
            self.mstatus |= enable;
        }
        self.mstatus |= previous;
        self.mstatus &= !if machine { status::MPP } else { status::SPP };
        if to != Privilege::Machine {
            self.mstatus &= !status::MPRV;
        }
        (self.epc[bank], to)
    }

    fn shown_status(&self) -> u64 {
        let dirty = [status::FS, status::VS]
            .iter()
            .any(|&field| self.mstatus & field == field);
        self.mstatus | if dirty { status::DIRTY } else { 0 }
    }

    fn set_status(&mut self, value: u64, writable: u64) {
        let mut writable = writable;
        // There is no mode 2.
        if value >> status::MPP_SHIFT & 3 == 2 {
            writable &= !status::MPP;
        }
        self.mstatus = self.mstatus & !writable | value & writable;
    }
}

impl fmt::Display for Csrs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "mstatus={:x} mie={:x} mideleg={:x} medeleg={:x} satp={:x}\n\
             mepc={:x} mcause={:x} mtval={:x} mtvec={:x}\n\
             sepc={:x} scause={:x} stval={:x} stvec={:x}",
            self.shown_status(),
            self.mie,
            self.mideleg,
            self.medeleg,
            self.satp,
            self.epc[M],
            self.cause[M],
            self.value[M],
            self.vector[M],
            self.epc[S],
            self.cause[S],
            self.value[S],
            self.vector[S],
        )
    }
}

impl Cpu {
    /// Whether the performance counter `n` is open to this mode.
    fn counter_open(&self, n: u16) -> bool {
        let open = |bank: usize| self.csrs.counter_enable[bank] >> n & 1 != 0;
        match self.privilege {
            Privilege::Machine => true,
            Privilege::Supervisor => open(M),
            Privilege::User => open(M) && open(S),
        }
    }

    /// Registers that read as fixed values or only keep what is written: the
    /// performance monitors and the T-Head controls of caches and prediction.
    fn is_stored(csr: u16) -> bool {
        matches!(
            csr,
            0x320 | 0x323..=0x33f | 0xb03..=0xb1f | 0x7c1..=0x7c3 | 0x7c5..=0x7cb | 0x5c1..=0x5c5
        )
    }

    fn read_csr(&mut self, env: &mut impl Env, csr: u16) -> Option<u64> {
        // The top bits of the number say who may use it.
        if (self.privilege as u16) < csr >> 8 & 3 {
            return None;
        }
        let bank = usize::from(csr >> 8 & 3 == 3);
        let c = &self.csrs;
        Some(match csr {
            0x001 => c.fcsr & 0x1f,
            0x002 => c.fcsr >> 5,
            0x003 => c.fcsr,
            0x100 => c.shown_status() & (status::SUPERVISOR | status::DIRTY | 2 << 32),
            0x104 => c.mie & c.mideleg,
            0x105 | 0x305 => c.vector[bank],
            0x106 | 0x306 => c.counter_enable[bank],
            0x140 | 0x340 => c.scratch[bank],
            0x141 | 0x341 => c.epc[bank],
            0x142 | 0x342 => c.cause[bank],
            0x143 | 0x343 => c.value[bank],
            0x144 => (env.interrupts() | c.software_pending) & c.mideleg,
            0x180 if self.privilege == Privilege::Supervisor && c.mstatus & status::TVM != 0 => {
                return None;
            }
            0x180 => c.satp,
            0x300 => c.shown_status(),
            0x301 => MISA,
            0x302 => c.medeleg,
            0x303 => c.mideleg,
            0x304 => c.mie,
            0x344 => env.interrupts() | c.software_pending,
            0x3a0 => c.pmp.config(),
            0x3a2 => 0,
            0x3b0..=0x3bf => c.pmp.address(usize::from(csr - 0x3b0)),
            0xb00 | 0xb02 => c.retired.wrapping_add(c.offsets[usize::from(csr == 0xb02)]),
            0xc00 | 0xc02 if self.counter_open(csr - 0xc00) => {
                c.retired.wrapping_add(c.offsets[usize::from(csr == 0xc02)])
            }
            0xc01 if self.counter_open(1) => {
                env.time_read();
                self.recheck = true;
                env.time()
            }
            0xc03..=0xc1f if self.counter_open(csr - 0xc00) => {
                c.stored.get(&(csr - 0xc00 + 0xb00)).copied().unwrap_or(0)
            }
            0xf11 => VENDOR,
            0xf12..=0xf14 => 0,
            0x7c0 | 0x5c0 => c.mxstatus | (self.privilege as u64) << 30,
            0xfc1 => self.interrupt_base,
            _ if Self::is_stored(csr) => c.stored.get(&csr).copied().unwrap_or(0),
            _ => return None,
        })
    }

    fn write_csr(&mut self, csr: u16, value: u64) -> Option<()> {
        let bank = usize::from(csr >> 8 & 3 == 3);
        let c = &mut self.csrs;
        match csr {
            0x001 => c.fcsr = c.fcsr & !0x1f | value & 0x1f,
            0x002 => c.fcsr = c.fcsr & 0x1f | (value & 7) << 5,
            0x003 => c.fcsr = value & 0xff,
            0x100 => c.set_status(value, status::SUPERVISOR),
            0x104 => c.mie = c.mie & !c.mideleg | value & c.mideleg,
            0x105 | 0x305 => c.vector[bank] = value & !2,
            0x106 | 0x306 => c.counter_enable[bank] = value & 0xffff_ffff,
            0x140 | 0x340 => c.scratch[bank] = value,
            0x141 | 0x341 => c.epc[bank] = value & !1,
            0x142 | 0x342 => c.cause[bank] = value,
            0x143 | 0x343 => c.value[bank] = value,
            // Supervisor mode raises and clears only its software interrupt.
            0x144 => {
                let mine = interrupt::SUPERVISOR_SOFTWARE & c.mideleg;
                c.software_pending = c.software_pending & !mine | value & mine;
            }
            0x180 => {
                // A mode that does not exist leaves the register as it is.
                if matches!(value >> 60, 0 | 8) {
                    c.satp = value;
                    self.tlb.flush();
                }
            }
            0x300 => c.set_status(value, status::MACHINE),
            0x301 => {}
            0x302 => c.medeleg = value & DELEGABLE_EXCEPTIONS,
            0x303 => c.mideleg = value & SUPERVISOR_INTERRUPTS,
            0x304 => c.mie = value & (SUPERVISOR_INTERRUPTS | MACHINE_INTERRUPTS),
            0x344 => c.software_pending = value & SUPERVISOR_INTERRUPTS,
            0x3a0 => {
                c.pmp.set_config(value);
                self.tlb.flush();
            }
            0x3a2 => {}
            0x3b0..=0x3bf => {
                c.pmp.set_address(usize::from(csr - 0x3b0), value);
                self.tlb.flush();
            }
            0xb00 | 0xb02 => {
                c.offsets[usize::from(csr == 0xb02)] = value.wrapping_sub(c.retired);
            }
            0x7c0 => {
                c.mxstatus = value & !(3 << 30);
                self.tlb.flush();
            }
            _ if Self::is_stored(csr) => {
                c.stored.insert(csr, value);
            }
            _ => return None,
        }
        // Anything here may let an interrupt through.
        self.recheck = true;
        Some(())
    }

    /// The `Zicsr` instructions.
    pub(super) fn access_csr(&mut self, env: &mut impl Env, insn: Insn) -> Result<(), Stop> {
        let csr = insn.csr();
        let operand = match insn.funct3() & 4 {
            0 => self.x[insn.rs1()],
            _ => insn.rs1() as u64,
        };
        let operation = insn.funct3() & 3;
        // Setting or clearing with x0 or zero does not write.
        let writes = operation == 1 || insn.rs1() != 0;
        let illegal = || Stop::new(cause::ILLEGAL_INSTRUCTION, insn.0.into());
        let float = matches!(csr, 1..=3);
        if float && self.csrs.mstatus & status::FS == 0 {
            return Err(illegal());
        }
        let Some(old) = self.read_csr(env, csr) else {
            env.missing_csr(csr, writes, operand);
            return Err(illegal());
        };
        if writes {
            // Setting bits of `mip` or `sip` starts from what software wrote there.
            let base = match csr {
                0x144 | 0x344 => self.csrs.software_pending,
                _ => old,
            };
            let new = match operation {
                1 => operand,
                2 => base | operand,
                _ => base & !operand,
            };
            let read_only = csr >> 10 == 3;
            if read_only || self.write_csr(csr, new).is_none() {
                env.missing_csr(csr, true, new);
                return Err(illegal());
            }
            if float {
                self.csrs.mstatus |= status::FS;
            }
        }
        self.set(insn.rd(), old);
        Ok(())
    }
}
