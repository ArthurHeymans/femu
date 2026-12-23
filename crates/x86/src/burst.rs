//! Running many ordinary instructions between two looks at the machine.

use crate::cpu::{Cpu, Env};
use crate::decode::{DecodeCache, Effect};
use crate::seg;

/// An environment with only memory in it. It refuses everything else, and
/// from the first refusal on it changes nothing.
pub trait MemoryEnv: Env {
    /// The code at `addr`, if it is known to be plain memory.
    fn code(&mut self, addr: u64) -> Option<[u8; 16]>;

    /// Whether anything was refused.
    fn refused(&self) -> bool;
}

impl Cpu {
    /// Runs up to `budget` instructions that change only general registers,
    /// status flags, IP and memory, and returns how many ran. `seen` gets the
    /// CS:IP of each.
    ///
    /// It stops before an instruction that is not in `cache`, faults, or
    /// needs what `env` refuses. That instruction leaves no trace and is for
    /// [`Cpu::step_cached`] to run.
    pub fn burst(
        &mut self,
        env: &mut impl MemoryEnv,
        cache: &DecodeCache,
        budget: u64,
        mut seen: impl FnMut(u16, u64),
    ) -> u64 {
        debug_assert_eq!(self.features, cache.features);
        // None of these instructions can change the mode or CS.
        let (bitness, selector) = (self.bitness(), self.seg[seg::CS].selector);
        let mut page = None;
        for done in 0..budget {
            let pc = self.pc();
            let paddr = match page {
                Some((linear, physical)) if linear == pc >> 12 => physical | pc & 0xfff,
                _ => match self.translate(env, pc, false, true) {
                    Ok(paddr) => {
                        page = Some((pc >> 12, paddr & !0xfff));
                        paddr
                    }
                    Err(_) => return done,
                },
            };
            let Some(decoded) = env
                .code(paddr)
                .and_then(|code| cache.get(paddr, self.ip, bitness, code))
                .filter(|decoded| decoded.effect == Effect::Integer)
            else {
                return done;
            };
            let before = (self.gpr, self.flags, self.ip);
            self.ip = self.next_ip(&decoded.instr);
            if self.perform(env, &decoded.instr).is_err() || env.refused() {
                (self.gpr, self.flags, self.ip) = before;
                return done;
            }
            self.interrupt_shadow = false;
            self.last_io = None;
            seen(selector, before.2);
        }
        budget
    }
}
