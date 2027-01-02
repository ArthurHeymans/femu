//! Control and status registers.

use std::collections::BTreeMap;
use std::fmt;

use tock_registers::fields::Field;
use tock_registers::{LocalRegisterCopy, register_bitfields};

use super::pmp::Pmp;
use super::{Cpu, Env, Privilege, Stop, cause, interrupt};
use crate::insn::Insn;

register_bitfields![u64,
    /// `mstatus`, of which `sstatus` shows a part.
    pub(super) STATUS [
        SIE OFFSET(1) NUMBITS(1) [],
        MIE OFFSET(3) NUMBITS(1) [],
        SPIE OFFSET(5) NUMBITS(1) [],
        MPIE OFFSET(7) NUMBITS(1) [],
        SPP OFFSET(8) NUMBITS(1) [],
        MPP OFFSET(11) NUMBITS(2) [],
        FS OFFSET(13) NUMBITS(2) [Off = 0, Dirty = 3],
        MPRV OFFSET(17) NUMBITS(1) [],
        SUM OFFSET(18) NUMBITS(1) [],
        MXR OFFSET(19) NUMBITS(1) [],
        TVM OFFSET(20) NUMBITS(1) [],
        TW OFFSET(21) NUMBITS(1) [],
        TSR OFFSET(22) NUMBITS(1) [],
        /// Where the C906 has the state of its vector unit.
        VS OFFSET(23) NUMBITS(2) [Dirty = 3],
        UXL OFFSET(32) NUMBITS(2) [Rv64 = 2],
        SXL OFFSET(34) NUMBITS(2) [Rv64 = 2],
        SD OFFSET(63) NUMBITS(1) []
    ],
    /// The T-Head `mxstatus`.
    pub(super) EXTENDED [
        /// Misaligned accesses to memory work.
        MISALIGNED OFFSET(15) NUMBITS(1) [],
        /// The top bits of a page table entry are memory attributes.
        PAGE_ATTRIBUTES OFFSET(21) NUMBITS(1) [],
        /// The T-Head instructions exist.
        INSTRUCTIONS OFFSET(22) NUMBITS(1) [],
        PRIVILEGE OFFSET(30) NUMBITS(2) []
    ],
    pub(super) SATP [
        ROOT OFFSET(0) NUMBITS(44) [],
        MODE OFFSET(60) NUMBITS(4) [Bare = 0, Sv39 = 8]
    ]
];

type Status = LocalRegisterCopy<u64, STATUS::Register>;
type StatusField = Field<u64, STATUS::Register>;

/// What `sstatus` shows and software can change through it.
const SUPERVISOR_STATUS: [StatusField; 7] = [
    STATUS::SIE,
    STATUS::SPIE,
    STATUS::SPP,
    STATUS::FS,
    STATUS::VS,
    STATUS::SUM,
    STATUS::MXR,
];
/// What software can change through `mstatus` besides.
const MACHINE_STATUS: [StatusField; 7] = [
    STATUS::MIE,
    STATUS::MPIE,
    STATUS::MPP,
    STATUS::MPRV,
    STATUS::TVM,
    STATUS::TW,
    STATUS::TSR,
];

fn mask(fields: &[StatusField]) -> u64 {
    let bits = fields.iter().map(|field| field.mask << field.shift);
    bits.fold(0, |all, bits| all | bits)
}

/// A mode that handles traps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum TrapMode {
    Supervisor,
    Machine,
}

impl TrapMode {
    /// Whose version of a register `csr` is, for one that both have.
    fn of(csr: u16) -> Self {
        match csr >> 8 & 3 {
            3 => Self::Machine,
            _ => Self::Supervisor,
        }
    }

    pub fn privilege(self) -> Privilege {
        match self {
            Self::Supervisor => Privilege::Supervisor,
            Self::Machine => Privilege::Machine,
        }
    }

    /// Where `mstatus` has the interrupt enable of this mode, the enable from
    /// before the trap, and the privilege from before it.
    fn status(self) -> (StatusField, StatusField, StatusField) {
        match self {
            Self::Supervisor => (STATUS::SIE, STATUS::SPIE, STATUS::SPP),
            Self::Machine => (STATUS::MIE, STATUS::MPIE, STATUS::MPP),
        }
    }
}

/// The registers that each mode with trap handlers has of its own.
#[derive(Default)]
struct TrapBank {
    vector: u64,
    counter_enable: u64,
    scratch: u64,
    epc: u64,
    cause: u64,
    value: u64,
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

pub(super) struct Csrs {
    pub mstatus: Status,
    pub medeleg: u64,
    pub mideleg: u64,
    pub mie: u64,
    /// The bits of `mip` that software sets.
    pub software_pending: u64,
    supervisor: TrapBank,
    machine: TrapBank,
    pub satp: LocalRegisterCopy<u64, SATP::Register>,
    pub pmp: Pmp,
    /// Rounding mode and flags, which nothing here sets.
    fcsr: u64,
    pub mxstatus: LocalRegisterCopy<u64, EXTENDED::Register>,
    pub retired: u64,
    /// What software added to the cycle and instruction counters.
    offsets: [u64; 2],
    /// Registers that only keep their value.
    stored: BTreeMap<u16, u64>,
}

impl Default for Csrs {
    fn default() -> Self {
        // Supervisor and user mode have 64 bits, always.
        let xlen = STATUS::UXL::Rv64 + STATUS::SXL::Rv64;
        Self {
            mstatus: LocalRegisterCopy::new(xlen.value),
            medeleg: 0,
            mideleg: 0,
            mie: 0,
            software_pending: 0,
            supervisor: TrapBank::default(),
            machine: TrapBank::default(),
            satp: LocalRegisterCopy::new(0),
            pmp: Pmp::default(),
            fcsr: 0,
            mxstatus: LocalRegisterCopy::new(EXTENDED::MISALIGNED::SET.value),
            retired: 0,
            offsets: [0; 2],
            stored: BTreeMap::new(),
        }
    }
}

impl Csrs {
    fn bank(&self, mode: TrapMode) -> &TrapBank {
        match mode {
            TrapMode::Supervisor => &self.supervisor,
            TrapMode::Machine => &self.machine,
        }
    }

    fn bank_mut(&mut self, mode: TrapMode) -> &mut TrapBank {
        match mode {
            TrapMode::Supervisor => &mut self.supervisor,
            TrapMode::Machine => &mut self.machine,
        }
    }

    pub fn interrupts_enabled(&self, mode: TrapMode) -> bool {
        let (enable, ..) = mode.status();
        self.mstatus.is_set(enable)
    }

    /// Saves the state for the handler at `target` and returns where it is.
    pub fn enter(
        &mut self,
        target: TrapMode,
        from: Privilege,
        pc: u64,
        cause: u64,
        value: u64,
    ) -> u64 {
        let (enable, previous, privilege) = target.status();
        let enabled = self.mstatus.read(enable);
        self.mstatus
            .modify(enable.val(0) + previous.val(enabled) + privilege.val(from as u64));
        let bank = self.bank_mut(target);
        bank.epc = pc;
        bank.cause = cause;
        bank.value = value;
        let base = bank.vector & !3;
        let vectored = bank.vector & 1 != 0 && cause >> 63 != 0;
        base + if vectored { 4 * (cause & 63) } else { 0 }
    }

    /// Restores the state from before the handler at `from`.
    pub fn leave(&mut self, from: TrapMode) -> (u64, Privilege) {
        let (enable, previous, privilege) = from.status();
        let to = Privilege::from_bits(self.mstatus.read(privilege));
        let enabled = self.mstatus.read(previous);
        self.mstatus
            .modify(enable.val(enabled) + previous.val(1) + privilege.val(0));
        if to != Privilege::Machine {
            self.mstatus.modify(STATUS::MPRV::CLEAR);
        }
        (self.bank(from).epc, to)
    }

    fn shown_status(&self) -> u64 {
        let mut shown = self.mstatus;
        if shown.matches_all(STATUS::FS::Dirty) || shown.matches_all(STATUS::VS::Dirty) {
            shown.modify(STATUS::SD::SET);
        }
        shown.get()
    }

    fn set_status(&mut self, value: u64, writable: u64) {
        let old = self.mstatus;
        self.mstatus.set(old.get() & !writable | value & writable);
        // There is no mode 2.
        if self.mstatus.read(STATUS::MPP) == 2 {
            self.mstatus.modify(STATUS::MPP.val(old.read(STATUS::MPP)));
        }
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
            self.satp.get(),
            self.machine.epc,
            self.machine.cause,
            self.machine.value,
            self.machine.vector,
            self.supervisor.epc,
            self.supervisor.cause,
            self.supervisor.value,
            self.supervisor.vector,
        )
    }
}

impl Cpu {
    /// Whether the performance counter `n` is open to this mode.
    fn counter_open(&self, n: u16) -> bool {
        let open = |bank: &TrapBank| bank.counter_enable >> n & 1 != 0;
        let c = &self.csrs;
        match self.privilege {
            Privilege::Machine => true,
            Privilege::Supervisor => open(&c.machine),
            Privilege::User => open(&c.machine) && open(&c.supervisor),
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

    /// Whether machine mode wants to see what supervisor mode does here, which
    /// `field` of `mstatus` says.
    pub(super) fn supervisor_traps(&self, field: StatusField) -> bool {
        self.privilege == Privilege::Supervisor && self.csrs.mstatus.is_set(field)
    }

    fn read_csr(&mut self, env: &mut impl Env, csr: u16) -> Option<u64> {
        // The top bits of the number say who may use it.
        if (self.privilege as u16) < csr >> 8 & 3 {
            return None;
        }
        let c = &self.csrs;
        let bank = c.bank(TrapMode::of(csr));
        Some(match csr {
            0x001 => c.fcsr & 0x1f,
            0x002 => c.fcsr >> 5,
            0x003 => c.fcsr,
            0x100 => {
                let fixed = mask(&[STATUS::UXL, STATUS::SD]);
                c.shown_status() & (mask(&SUPERVISOR_STATUS) | fixed)
            }
            0x104 => c.mie & c.mideleg,
            0x105 | 0x305 => bank.vector,
            0x106 | 0x306 => bank.counter_enable,
            0x140 | 0x340 => bank.scratch,
            0x141 | 0x341 => bank.epc,
            0x142 | 0x342 => bank.cause,
            0x143 | 0x343 => bank.value,
            0x144 => (env.interrupts() | c.software_pending) & c.mideleg,
            0x180 if self.supervisor_traps(STATUS::TVM) => {
                return None;
            }
            0x180 => c.satp.get(),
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
            0x7c0 | 0x5c0 => {
                let mut shown = c.mxstatus;
                shown.modify(EXTENDED::PRIVILEGE.val(self.privilege as u64));
                shown.get()
            }
            0xfc1 => self.interrupt_base,
            _ if Self::is_stored(csr) => c.stored.get(&csr).copied().unwrap_or(0),
            _ => return None,
        })
    }

    fn write_csr(&mut self, csr: u16, value: u64) -> Option<()> {
        let c = &mut self.csrs;
        let bank = TrapMode::of(csr);
        match csr {
            0x001 => c.fcsr = c.fcsr & !0x1f | value & 0x1f,
            0x002 => c.fcsr = c.fcsr & 0x1f | (value & 7) << 5,
            0x003 => c.fcsr = value & 0xff,
            0x100 => c.set_status(value, mask(&SUPERVISOR_STATUS)),
            0x104 => c.mie = c.mie & !c.mideleg | value & c.mideleg,
            0x105 | 0x305 => c.bank_mut(bank).vector = value & !2,
            0x106 | 0x306 => c.bank_mut(bank).counter_enable = value & 0xffff_ffff,
            0x140 | 0x340 => c.bank_mut(bank).scratch = value,
            0x141 | 0x341 => c.bank_mut(bank).epc = value & !1,
            0x142 | 0x342 => c.bank_mut(bank).cause = value,
            0x143 | 0x343 => c.bank_mut(bank).value = value,
            // Supervisor mode raises and clears only its software interrupt.
            0x144 => {
                let mine = interrupt::SUPERVISOR_SOFTWARE & c.mideleg;
                c.software_pending = c.software_pending & !mine | value & mine;
            }
            0x180 => {
                // A mode that does not exist leaves the register as it is.
                let satp = LocalRegisterCopy::new(value);
                if satp.read_as_enum::<SATP::MODE::Value>(SATP::MODE).is_some() {
                    c.satp = satp;
                    self.tlb.flush();
                }
            }
            0x300 => c.set_status(value, mask(&SUPERVISOR_STATUS) | mask(&MACHINE_STATUS)),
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
                c.mxstatus.set(value);
                // Shows the mode that reads it.
                c.mxstatus.modify(EXTENDED::PRIVILEGE::CLEAR);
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
        if float && self.csrs.mstatus.matches_all(STATUS::FS::Off) {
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
                self.csrs.mstatus.modify(STATUS::FS::Dirty);
            }
        }
        self.set(insn.rd(), old);
        Ok(())
    }
}
