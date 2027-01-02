//! Hart state and execution.

use std::fmt;

use femu_bus::Width;

use crate::compressed::expand;
use crate::csr::{CsrError, Csrs};
use crate::insn::{Insn, Major};
use crate::{Env, Trap};

/// Synchronous exceptions, numbered as in `mcause`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
enum Exception {
    IllegalInstruction = 2,
    Breakpoint = 3,
    EnvironmentCall = 11,
}

/// Why an instruction did not simply end.
enum Stop {
    Exception(Exception, u32),
    Trap(Trap),
}

impl From<Trap> for Stop {
    fn from(trap: Trap) -> Self {
        Self::Trap(trap)
    }
}

pub struct Cpu {
    pub x: [u32; 32],
    pub pc: u32,
    pub csrs: Csrs,
    /// Asleep in `wfi`.
    pub halted: bool,
}

impl Cpu {
    /// A hart about to run at `entry`. Its vectors start in the same place.
    pub fn new(entry: u32) -> Self {
        Self {
            x: [0; 32],
            pc: entry,
            csrs: Csrs::new(entry),
            halted: false,
        }
    }

    fn set(&mut self, rd: usize, value: u32) {
        if rd != 0 {
            self.x[rd] = value;
        }
    }

    /// Runs one instruction, or takes an interrupt.
    pub fn step(&mut self, env: &mut impl Env) -> Result<(), Trap> {
        let mip = env.interrupts();
        // `wfi` ends on an enabled interrupt even if mstatus.MIE is clear.
        self.halted &= mip & self.csrs.mie == 0;
        if self.halted {
            return Ok(());
        }
        if let Some(cause) = self.csrs.deliverable(mip) {
            self.pc = self.csrs.enter(self.pc, cause, true, 0);
        }

        let pc = self.pc;
        env.begin(pc);
        self.csrs.count();
        let low = env.fetch(pc).ok_or(Trap::FetchedUnmapped(pc.into()))?;
        let (word, length) = if low & 3 == 3 {
            let next = pc.wrapping_add(2);
            let high = env.fetch(next).ok_or(Trap::FetchedUnmapped(next.into()))?;
            (Some(u32::from(high) << 16 | u32::from(low)), 4)
        } else {
            (expand(low), 2)
        };
        let next = pc.wrapping_add(length);
        let result = match word {
            Some(word) => self.execute(env, Insn(word), next, mip),
            None => Err(Stop::Exception(
                Exception::IllegalInstruction,
                u32::from(low),
            )),
        };
        match result {
            Ok(target) => self.pc = target,
            Err(Stop::Exception(exception, value)) => {
                self.pc = self.csrs.enter(pc, exception as u32, false, value);
            }
            Err(Stop::Trap(trap)) => return Err(trap),
        }
        Ok(())
    }

    /// Executes `insn` and returns where to go on.
    fn execute(
        &mut self,
        env: &mut impl Env,
        insn: Insn,
        next: u32,
        mip: u32,
    ) -> Result<u32, Stop> {
        let illegal = Err(Stop::Exception(Exception::IllegalInstruction, insn.0));
        let a = self.x[insn.rs1()];
        let b = self.x[insn.rs2()];
        let Some(major) = insn.major() else {
            return illegal;
        };
        match major {
            Major::Lui => self.set(insn.rd(), insn.imm_u()),
            Major::Auipc => self.set(insn.rd(), self.pc.wrapping_add(insn.imm_u())),
            Major::Jal => {
                self.set(insn.rd(), next);
                return Ok(self.pc.wrapping_add(insn.imm_j()));
            }
            Major::Jalr => {
                self.set(insn.rd(), next);
                return Ok(a.wrapping_add(insn.imm_i()) & !1);
            }
            Major::Branch => {
                let taken = match insn.funct3() {
                    0 => a == b,
                    1 => a != b,
                    4 => (a as i32) < b as i32,
                    5 => a as i32 >= b as i32,
                    6 => a < b,
                    7 => a >= b,
                    _ => return illegal,
                };
                if taken {
                    return Ok(self.pc.wrapping_add(insn.imm_b()));
                }
            }
            Major::Load => {
                let addr = a.wrapping_add(insn.imm_i());
                let value = match insn.funct3() {
                    0 => load(env, addr, Width::B1) as i8 as u32,
                    1 => load(env, addr, Width::B2) as i16 as u32,
                    2 => load(env, addr, Width::B4),
                    4 => load(env, addr, Width::B1),
                    5 => load(env, addr, Width::B2),
                    _ => return illegal,
                };
                self.set(insn.rd(), value);
            }
            Major::Store => {
                let addr = a.wrapping_add(insn.imm_s());
                let width = match insn.funct3() {
                    0 => Width::B1,
                    1 => Width::B2,
                    2 => Width::B4,
                    _ => return illegal,
                };
                store(env, addr, width, b);
            }
            Major::OpImm => {
                let imm = insn.imm_i();
                let shift = imm & 0x1f;
                let value = match (insn.funct3(), insn.funct7()) {
                    (0, _) => a.wrapping_add(imm),
                    (1, 0) => a << shift,
                    (2, _) => u32::from((a as i32) < imm as i32),
                    (3, _) => u32::from(a < imm),
                    (4, _) => a ^ imm,
                    (5, 0) => a >> shift,
                    (5, 0x20) => (a as i32 >> shift) as u32,
                    (6, _) => a | imm,
                    (7, _) => a & imm,
                    _ => return illegal,
                };
                self.set(insn.rd(), value);
            }
            Major::Op => {
                let Some(value) = arithmetic(insn.funct7(), insn.funct3(), a, b) else {
                    return illegal;
                };
                self.set(insn.rd(), value);
            }
            // Harts see their own stores, and the instruction buffer is not
            // modelled: fences have nothing to wait for.
            Major::MiscMem => {}
            Major::System => return self.system(insn, next, mip),
        }
        Ok(next)
    }

    fn system(&mut self, insn: Insn, next: u32, mip: u32) -> Result<u32, Stop> {
        let illegal = Stop::Exception(Exception::IllegalInstruction, insn.0);
        if insn.funct3() & 3 == 0 {
            return match insn.0 {
                0x0000_0073 => Err(Stop::Exception(Exception::EnvironmentCall, 0)),
                0x0010_0073 => Err(Stop::Exception(Exception::Breakpoint, self.pc)),
                0x3020_0073 => Ok(self.csrs.leave()),
                0x1050_0073 => {
                    // An interrupt that waits already ends it at once.
                    self.halted = mip & self.csrs.mie == 0;
                    Ok(next)
                }
                _ => Err(illegal),
            };
        }
        let csr = insn.csr();
        let stop = |error| match error {
            CsrError::Illegal => Stop::Exception(Exception::IllegalInstruction, insn.0),
            CsrError::Unmodelled(what) => {
                Stop::Trap(Trap::Unimplemented(format!("CSR {csr:#05x}: {what}")))
            }
        };
        let old = self.csrs.read(csr, mip).map_err(stop)?;
        // The upper forms take the register number as the operand.
        let operand = if insn.funct3() & 4 != 0 {
            insn.rs1() as u32
        } else {
            self.x[insn.rs1()]
        };
        let new = match insn.funct3() & 3 {
            1 => Some(operand),
            2 if insn.rs1() != 0 => Some(old | operand),
            3 if insn.rs1() != 0 => Some(old & !operand),
            _ => None,
        };
        if let Some(new) = new {
            // The top two bits of the number mark read-only registers.
            if csr >> 10 == 3 {
                return Err(illegal);
            }
            self.csrs.write(csr, new).map_err(stop)?;
        }
        self.set(insn.rd(), old);
        Ok(next)
    }
}

/// The register-register instructions of RV32IM.
fn arithmetic(funct7: u32, funct3: u32, a: u32, b: u32) -> Option<u32> {
    let (sa, sb) = (a as i32, b as i32);
    Some(match (funct7, funct3) {
        (0x00, 0) => a.wrapping_add(b),
        (0x20, 0) => a.wrapping_sub(b),
        (0x00, 1) => a << (b & 0x1f),
        (0x00, 2) => u32::from(sa < sb),
        (0x00, 3) => u32::from(a < b),
        (0x00, 4) => a ^ b,
        (0x00, 5) => a >> (b & 0x1f),
        (0x20, 5) => (sa >> (b & 0x1f)) as u32,
        (0x00, 6) => a | b,
        (0x00, 7) => a & b,
        (0x01, 0) => a.wrapping_mul(b),
        (0x01, 1) => ((i64::from(sa) * i64::from(sb)) >> 32) as u32,
        (0x01, 2) => ((i64::from(sa) * i64::from(b)) >> 32) as u32,
        (0x01, 3) => ((u64::from(a) * u64::from(b)) >> 32) as u32,
        (0x01, 4) if b == 0 => u32::MAX,
        (0x01, 4) => sa.wrapping_div(sb) as u32,
        (0x01, 5) => a.checked_div(b).unwrap_or(u32::MAX),
        (0x01, 6) if b == 0 => a,
        (0x01, 6) => sa.wrapping_rem(sb) as u32,
        (0x01, 7) => a.checked_rem(b).unwrap_or(a),
        _ => return None,
    })
}

/// Ibex splits a misaligned access into aligned ones.
fn load(env: &mut impl Env, addr: u32, width: Width) -> u32 {
    let size = width.bytes() as u32;
    if addr.is_multiple_of(size) {
        return env.read(addr, width);
    }
    (0..size).fold(0, |value, i| {
        value | env.read(addr.wrapping_add(i), Width::B1) << (8 * i)
    })
}

fn store(env: &mut impl Env, addr: u32, width: Width, value: u32) {
    let size = width.bytes() as u32;
    if addr.is_multiple_of(size) {
        return env.write(addr, width, value & width.mask() as u32);
    }
    for i in 0..size {
        env.write(addr.wrapping_add(i), Width::B1, value >> (8 * i) & 0xff);
    }
}

impl fmt::Display for Cpu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, row) in self.x.chunks(8).enumerate() {
            write!(f, "x{:<2}", 8 * i)?;
            for value in row {
                write!(f, " {value:08x}")?;
            }
            writeln!(f)?;
        }
        write!(
            f,
            "pc={:08x} mepc={:08x} mcause={:08x} mtval={:08x} mie={:08x}{}",
            self.pc,
            self.csrs.mepc,
            self.csrs.mcause,
            self.csrs.mtval,
            self.csrs.mie,
            if self.halted { " (wfi)" } else { "" }
        )
    }
}
