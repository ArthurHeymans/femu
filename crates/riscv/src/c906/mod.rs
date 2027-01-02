//! The T-Head C906: RV64IMAC with machine, supervisor and user mode, Sv39 and
//! the registers of a floating-point unit.
//!
//! Floating-point arithmetic and the vector unit are not modelled and stop the
//! run. Caches are coherent here, so the T-Head cache instructions do nothing.

mod csr;
mod exec;
mod machine;
mod mmu;
mod pmp;

use std::fmt;

use femu_bus::Width;

pub use machine::{Machine, Soc};

use crate::Trap;
use crate::compressed::expand64;
use crate::insn::Insn;
use csr::Csrs;
use mmu::Tlb;

/// The levels of privilege, as the registers encode them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Privilege {
    User = 0,
    Supervisor = 1,
    Machine = 3,
}

impl Privilege {
    fn from_bits(bits: u64) -> Self {
        match bits & 3 {
            0 => Self::User,
            1 => Self::Supervisor,
            _ => Self::Machine,
        }
    }
}

/// Interrupt inputs, in the bit positions of `mip`.
pub mod interrupt {
    pub const SUPERVISOR_SOFTWARE: u64 = 1 << 1;
    pub const MACHINE_SOFTWARE: u64 = 1 << 3;
    pub const SUPERVISOR_TIMER: u64 = 1 << 5;
    pub const MACHINE_TIMER: u64 = 1 << 7;
    pub const SUPERVISOR_EXTERNAL: u64 = 1 << 9;
    pub const MACHINE_EXTERNAL: u64 = 1 << 11;
}

/// What surrounds the hart.
pub trait Env {
    /// The main memory and its address. While there is none, it is empty and
    /// accesses go to [`Self::read`] and [`Self::write`].
    fn ram(&mut self) -> (u64, &mut [u8]);
    fn read(&mut self, addr: u64, width: Width) -> u64;
    fn write(&mut self, addr: u64, width: Width, value: u64);
    /// The next accesses have this privilege.
    fn set_privilege(&mut self, _privilege: Privilege) {}
    /// The 16-bit parcel at `addr` outside of the main memory.
    fn fetch(&mut self, addr: u64) -> Option<u16>;
    /// An entry of a page table outside of the main memory, or `None` if the bus
    /// answers with an error.
    fn read_table(&mut self, addr: u64) -> Option<u64>;
    /// The interrupt inputs, in the bit positions of `mip`.
    fn interrupts(&mut self) -> u64;
    /// What the `time` register counts.
    fn time(&self) -> u64;
    /// Software read the time, perhaps to wait.
    fn time_read(&mut self) {}
    /// Whether the hart should end its turn early.
    fn paused(&self) -> bool {
        false
    }
    /// The instruction at `pc` starts.
    fn begin(&mut self, _pc: u64) {}
    /// Software used a register that does not exist here, which raises an
    /// exception as on hardware.
    fn missing_csr(&mut self, _csr: u16, _write: bool, _value: u64) {}
    /// Supervisor software reached a device through a page that lets the hart
    /// reorder or cache accesses.
    fn weak_device_access(&mut self, _va: u64) {}
}

/// A synchronous exception: its number in `mcause` and what goes to `mtval`.
#[derive(Clone, Copy, Debug)]
struct Exception {
    cause: u64,
    value: u64,
}

mod cause {
    pub const ILLEGAL_INSTRUCTION: u64 = 2;
    pub const BREAKPOINT: u64 = 3;
    pub const LOAD_MISALIGNED: u64 = 4;
    pub const STORE_MISALIGNED: u64 = 6;
    /// From user mode; the other modes follow by their number.
    pub const ENVIRONMENT_CALL: u64 = 8;
}

/// Why an instruction did not simply end.
enum Stop {
    Exception(Exception),
    Trap(Trap),
}

impl Stop {
    fn new(cause: u64, value: u64) -> Self {
        Self::Exception(Exception { cause, value })
    }
}

/// Why [`Cpu::run`] came back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exit {
    /// The instructions it was given are used up, or the environment asked.
    Ready,
    /// Asleep until an interrupt.
    Sleeping,
}

pub struct Cpu {
    pub x: [u64; 32],
    /// Single-precision values have all upper bits set.
    f: [u64; 32],
    pub pc: u64,
    privilege: Privilege,
    csrs: Csrs,
    tlb: Tlb,
    /// The physical address that `LR` reserved.
    reservation: Option<u64>,
    sleeping: bool,
    /// What `mapbaddr` says: where the interrupt controllers are.
    interrupt_base: u64,
    /// Interrupts may be different since the last look.
    recheck: bool,
}

impl Cpu {
    /// A hart about to run at `entry` in machine mode, with its interrupt
    /// controllers at `interrupt_base`.
    pub fn new(entry: u64, interrupt_base: u64) -> Self {
        Self {
            x: [0; 32],
            f: [0; 32],
            pc: entry,
            privilege: Privilege::Machine,
            csrs: Csrs::default(),
            tlb: Tlb::default(),
            reservation: None,
            sleeping: false,
            interrupt_base,
            recheck: true,
        }
    }

    /// Drops all translations, because memory moved.
    pub fn flush_tlb(&mut self) {
        self.tlb.flush();
    }

    fn set(&mut self, rd: usize, value: u64) {
        self.x[rd] = value;
        self.x[0] = 0;
    }

    /// Runs up to `limit` instructions.
    pub fn run(&mut self, env: &mut impl Env, limit: u64) -> Result<Exit, Trap> {
        self.recheck = true;
        for _ in 0..limit {
            if self.recheck {
                if env.paused() {
                    break;
                }
                self.recheck = false;
                self.poll_interrupts(env);
                if self.sleeping {
                    return Ok(Exit::Sleeping);
                }
            }
            self.step(env)?;
        }
        // The last instruction may have been the one to sleep.
        if self.sleeping {
            self.poll_interrupts(env);
        }
        Ok(if self.sleeping {
            Exit::Sleeping
        } else {
            Exit::Ready
        })
    }

    fn step(&mut self, env: &mut impl Env) -> Result<(), Trap> {
        env.begin(self.pc);
        self.csrs.retired += 1;
        let result = self.fetch(env).and_then(|(insn, length)| {
            let next = self.pc.wrapping_add(length);
            self.execute(env, insn, next)
        });
        match result {
            Ok(next) => self.pc = next,
            Err(Stop::Exception(exception)) => self.take(exception.cause, exception.value),
            Err(Stop::Trap(trap)) => return Err(trap),
        }
        Ok(())
    }

    /// The next instruction in its 32-bit form, and its length.
    fn fetch(&mut self, env: &mut impl Env) -> Result<(Insn, u64), Stop> {
        let low = self.fetch_parcel(env, self.pc)?;
        if low & 3 == 3 {
            let high = self.fetch_parcel(env, self.pc.wrapping_add(2))?;
            return Ok((Insn(u32::from(high) << 16 | u32::from(low)), 4));
        }
        let word = expand64(low);
        let word = word.ok_or_else(|| Stop::new(cause::ILLEGAL_INSTRUCTION, low.into()))?;
        Ok((Insn(word), 2))
    }

    /// Takes a pending interrupt, or finds out that the hart may sleep on.
    fn poll_interrupts(&mut self, env: &mut impl Env) {
        use interrupt as i;
        let pending = (env.interrupts() | self.csrs.software_pending) & self.csrs.mie;
        if pending == 0 {
            return;
        }
        self.sleeping = false;
        let to_machine = pending & !self.csrs.mideleg;
        let to_supervisor = pending & self.csrs.mideleg;
        let taken = if self.interruptible(Privilege::Machine) && to_machine != 0 {
            to_machine
        } else if self.interruptible(Privilege::Supervisor) {
            to_supervisor
        } else {
            0
        };
        let order = [
            i::MACHINE_EXTERNAL,
            i::MACHINE_SOFTWARE,
            i::MACHINE_TIMER,
            i::SUPERVISOR_EXTERNAL,
            i::SUPERVISOR_SOFTWARE,
            i::SUPERVISOR_TIMER,
        ];
        if let Some(bit) = order.into_iter().find(|bit| taken & bit != 0) {
            self.take(1 << 63 | u64::from(bit.trailing_zeros()), 0);
        }
    }

    /// Whether interrupts for `target` get through now.
    fn interruptible(&self, target: Privilege) -> bool {
        self.privilege < target || self.privilege == target && self.csrs.interrupts_enabled(target)
    }

    /// Enters the handler for `cause`, which has its top bit set for an
    /// interrupt.
    fn take(&mut self, cause: u64, value: u64) {
        let interrupt = cause >> 63 != 0;
        let delegated = if interrupt {
            self.csrs.mideleg
        } else {
            self.csrs.medeleg
        };
        let to_supervisor =
            self.privilege <= Privilege::Supervisor && delegated >> (cause & 63) & 1 != 0;
        let target = if to_supervisor {
            Privilege::Supervisor
        } else {
            Privilege::Machine
        };
        self.pc = self
            .csrs
            .enter(target, self.privilege, self.pc, cause, value);
        self.privilege = target;
        self.reservation = None;
        self.sleeping = false;
        self.recheck = true;
    }

    /// `MRET` or `SRET`
    fn return_from(&mut self, from: Privilege) -> u64 {
        let (pc, privilege) = self.csrs.leave(from);
        self.privilege = privilege;
        self.reservation = None;
        self.recheck = true;
        pc
    }
}

impl fmt::Display for Cpu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, row) in self.x.chunks(4).enumerate() {
            write!(f, "x{:<2}", 4 * i)?;
            for value in row {
                write!(f, " {value:016x}")?;
            }
            writeln!(f)?;
        }
        write!(f, "pc={:016x} {:?} {}", self.pc, self.privilege, self.csrs)
    }
}
