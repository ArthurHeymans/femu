//! ARC600 ARCompact execution engine, ALU, delay slots, loops, AUX, and interrupts.

use crate::Bus;
use crate::decode::{
    AddrMode, AluOp, BranchCmpOp, FlagCompareOp, InsnKind, MemSize, SingleOp, SrcOperand,
    fetch_and_decode, peek_delay_slot_len,
};
use crate::regs::{CondCode, CoreReg, IrqLevel, Status32, aux};

const DEBUG_SH: u32 = 1 << 30;
const DEBUG_BH: u32 = 1 << 29;
const DEBUG_ZZ: u32 = 1 << 23;
const DEBUG_RA: u32 = 1 << 22;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DelaySlot {
    None,
    Pending {
        target: u32,
        restore_status: Option<IrqLevel>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Flow {
    Fallthrough,
    Jump {
        target: u32,
        restore_status: Option<IrqLevel>,
    },
    DelayedJump {
        target: u32,
        restore_status: Option<IrqLevel>,
    },
    Sleep,
}

/// Native ARC600 ARCompact (ARCv1) CPU interpreter.
#[derive(Debug, Clone)]
pub struct Cpu {
    pub pc: u32,
    pub regs: [u32; 64],
    status: Status32,
    status_l1: Status32,
    status_l2: Status32,
    delay_slot: DelaySlot,
    lp_start: u32,
    lp_end: u32,
    int_vector_base: u32,
    semaphore: u32,
    debug: u32,
    aux_macmode: u32,
    aux_irq_lv12: u32,
    aux_irq_lev: u32,
    aux_irq_hint: u32,
    icause1: u32,
    icause2: u32,
    /// Newly enabled interrupt levels wait for the following instruction.
    flag_holdoff: u32,
}

impl Default for Cpu {
    fn default() -> Self {
        Self::new()
    }
}

impl Cpu {
    /// Create a reset ARC600 CPU starting at PC `0`.
    pub fn new() -> Self {
        Self {
            pc: 0,
            regs: [0; 64],
            status: Status32::new(),
            status_l1: Status32::new(),
            status_l2: Status32::new(),
            delay_slot: DelaySlot::None,
            lp_start: 0,
            lp_end: 0,
            int_vector_base: 0,
            semaphore: 0,
            debug: DEBUG_RA,
            aux_macmode: 0,
            aux_irq_lv12: 0,
            aux_irq_lev: aux::DEFAULT_IRQ_LEV,
            aux_irq_hint: 0,
            icause1: 0,
            icause2: 0,
            flag_holdoff: 0,
        }
    }

    /// Return the architectural ARC600 `STATUS32` register value.
    #[inline]
    pub fn status32(&self) -> u32 {
        self.status.bits()
    }

    /// Deliver an external interrupt vector (`3..=31`) to the CPU.
    ///
    /// Respects `AUX_IRQ_LEV` (level 1 vs level 2, with level 1 default for IRQ3..5, 8..31
    /// and level 2 default for IRQ6..7), active interrupt masking (`E1`/`E2`), halt state,
    /// and pending branch delay slots.
    pub fn interrupt(&mut self, irq: u8) -> bool {
        if !(3..32).contains(&irq) {
            return false;
        }
        if self.status.is_halted() || self.delay_slot != DelaySlot::None {
            return false;
        }
        let level = if ((self.aux_irq_lev >> irq) & 1) != 0 {
            IrqLevel::Level2
        } else {
            IrqLevel::Level1
        };
        let enabled = match level {
            IrqLevel::Level1 => self.status.e1() && self.flag_holdoff & Status32::E1 == 0,
            IrqLevel::Level2 => self.status.e2() && self.flag_holdoff & Status32::E2 == 0,
        };
        if !enabled {
            return false;
        }
        self.enter_irq_vector(irq, level);
        true
    }

    /// Arbitrate software and external requests at one instruction boundary.
    /// Level 2 wins first. Within a level, IRQ7 wins, then higher vectors.
    pub fn accept_pending(&mut self, lines: u32) -> Option<u8> {
        let pending = (lines | (1 << self.aux_irq_hint)) & !7;
        if pending == 0 {
            return None;
        }
        for mask in [self.aux_irq_lev, !self.aux_irq_lev] {
            let set = pending & mask;
            if set == 0 {
                continue;
            }
            let irq = if set & (1 << 7) != 0 {
                7
            } else {
                31 - set.leading_zeros() as u8
            };
            if self.interrupt(irq) {
                return Some(irq);
            }
        }
        None
    }

    /// Standalone step including software IRQs. Board machines call
    /// `accept_pending` first so they can attribute the vector fetch correctly.
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<(), String> {
        self.accept_pending(0);
        self.execute_current(bus)
    }

    /// Stopped by SLEEP until the next interrupt.
    pub fn is_asleep(&self) -> bool {
        self.debug & DEBUG_ZZ != 0
    }

    /// Execute the instruction after arbitration without taking another IRQ.
    pub fn execute_current(&mut self, bus: &mut impl Bus) -> Result<(), String> {
        if self.status.is_halted() {
            return Err(format!("CPU halted at PC 0x{:08x}", self.pc));
        }

        if (self.debug & DEBUG_ZZ) != 0 {
            return Ok(());
        }

        let cur_pc = self.pc;
        let cur_pcl = cur_pc & !3;
        let active_delay = self.delay_slot;

        let decoded = fetch_and_decode(bus, cur_pc)?;
        if active_delay != DelaySlot::None
            && (decoded.has_limm || decoded.kind.is_illegal_in_delay_slot())
        {
            return Err(format!(
                "illegal instruction in delay slot at PC 0x{cur_pc:08x}"
            ));
        }

        let next_pc = cur_pc.wrapping_add(decoded.len);
        let old_status = self.status.bits();
        let flow = self.execute_insn(bus, decoded.kind, cur_pcl, next_pc)?;
        // PRM pp.309-310, no instruction-cache stalls in this model.
        self.flag_holdoff = if matches!(decoded.kind, InsnKind::Flag { .. }) {
            self.status.bits() & !old_status & (Status32::E1 | Status32::E2)
        } else {
            0
        };

        // Commit PC / delay slot / loop-end transitions.
        match active_delay {
            DelaySlot::Pending {
                target,
                restore_status,
            } => {
                self.delay_slot = DelaySlot::None;
                self.pc = target;
                if let Some(level) = restore_status {
                    self.restore_status_from_level(level);
                }
                debug_assert_eq!(flow, Flow::Fallthrough);
            }
            DelaySlot::None => {
                let is_loop_setup = matches!(decoded.kind, InsnKind::Loop { .. });
                let at_loop_end = !is_loop_setup && self.lp_end != 0 && next_pc == self.lp_end;
                match flow {
                    Flow::Jump {
                        target,
                        restore_status,
                    } => {
                        if at_loop_end {
                            let idx = CoreReg::LP_COUNT.index();
                            self.regs[idx] = self.regs[idx].wrapping_sub(1);
                        }
                        self.pc = target;
                        if let Some(level) = restore_status {
                            self.restore_status_from_level(level);
                        }
                    }
                    Flow::DelayedJump {
                        target,
                        restore_status,
                    } => {
                        self.pc = next_pc;
                        self.delay_slot = DelaySlot::Pending {
                            target,
                            restore_status,
                        };
                    }
                    Flow::Sleep => {
                        self.pc = next_pc;
                        self.debug |= DEBUG_ZZ;
                    }
                    Flow::Fallthrough => {
                        if at_loop_end {
                            let idx = CoreReg::LP_COUNT.index();
                            let old_count = self.regs[idx];
                            self.regs[idx] = old_count.wrapping_sub(1);
                            if old_count == 0 || old_count == 1 {
                                self.pc = next_pc;
                            } else {
                                self.pc = self.lp_start;
                            }
                        } else {
                            self.pc = next_pc;
                        }
                    }
                }
            }
        }

        Ok(())
    }

    fn enter_irq_vector(&mut self, vector: u8, level: IrqLevel) {
        self.debug &= !DEBUG_ZZ;
        let saved = Status32::from_link_bits(self.status.bits());
        match level {
            IrqLevel::Level1 => {
                self.regs[CoreReg::ILINK1.index()] = self.pc;
                self.status_l1 = saved;
                self.status.enter_irq(IrqLevel::Level1);
                self.aux_irq_lv12 |= 1 << 0;
                self.icause1 = vector as u32;
            }
            IrqLevel::Level2 => {
                self.regs[CoreReg::ILINK2.index()] = self.pc;
                self.status_l2 = saved;
                self.status.enter_irq(IrqLevel::Level2);
                self.aux_irq_lv12 |= 1 << 1;
                self.icause2 = vector as u32;
            }
        }
        self.pc = (self.int_vector_base & !0x3ff).wrapping_add((vector as u32) * 8);
    }

    #[inline]
    fn restore_status_from_level(&mut self, level: IrqLevel) {
        match level {
            IrqLevel::Level1 => self.status.restore_from_link(self.status_l1),
            IrqLevel::Level2 => self.status.restore_from_link(self.status_l2),
        }
    }

    #[inline]
    fn sat_flag(&self) -> bool {
        (self.aux_macmode & (aux::MACMODE_S1 | aux::MACMODE_S2)) != 0
    }

    #[inline]
    fn set_sat_both(&mut self) {
        self.aux_macmode |= aux::MACMODE_S1 | aux::MACMODE_S2;
    }

    #[inline]
    fn eval_cond(&self, cond: CondCode) -> bool {
        cond.eval(self.status, self.sat_flag())
    }

    #[inline]
    fn read_src(&self, src: SrcOperand, cur_pcl: u32) -> u32 {
        match src {
            SrcOperand::Imm(v) => v,
            SrcOperand::Reg(r) if r.is_pcl() => cur_pcl,
            SrcOperand::Reg(r) => self.regs[r.index()],
        }
    }

    #[inline]
    fn write_dst(&mut self, dst: Option<CoreReg>, val: u32) {
        if let Some(r) = dst {
            // MLO/MMID/MHI (r57..=r59) are read-only multiply result registers.
            if !(57..=59).contains(&r.index()) {
                self.regs[r.index()] = val;
            }
        }
    }

    fn execute_insn(
        &mut self,
        bus: &mut impl Bus,
        kind: InsnKind,
        cur_pcl: u32,
        next_pc: u32,
    ) -> Result<Flow, String> {
        match kind {
            InsnKind::Alu {
                op,
                dst,
                lhs,
                rhs,
                cond,
                set_flags,
            } => {
                if self.eval_cond(cond) {
                    let a = self.read_src(lhs, cur_pcl);
                    let b = self.read_src(rhs, cur_pcl);
                    self.exec_alu(op, dst, a, b, set_flags);
                }
                Ok(Flow::Fallthrough)
            }

            InsnKind::FlagCompare { op, lhs, rhs, cond } => {
                if self.eval_cond(cond) {
                    let a = self.read_src(lhs, cur_pcl);
                    let b = self.read_src(rhs, cur_pcl);
                    self.exec_flag_compare(op, a, b);
                }
                Ok(Flow::Fallthrough)
            }

            InsnKind::Single {
                op,
                dst,
                src,
                cond,
                set_flags,
            } => {
                if self.eval_cond(cond) {
                    let v = self.read_src(src, cur_pcl);
                    let res = self.exec_single(op, v, set_flags);
                    self.write_dst(dst, res);
                }
                Ok(Flow::Fallthrough)
            }

            InsnKind::Load {
                dst,
                base,
                writeback_base,
                offset,
                size,
                sign_extend,
                addr_mode,
            } => {
                let base_val = self.read_src(base, cur_pcl);
                let off_val = self.read_src(offset, cur_pcl);
                let (addr, new_base) = compute_mem_addr(base_val, off_val, size, addr_mode);
                let raw = bus.read(addr, size.bytes())?;
                let val = mask_and_extend_load(raw, size, sign_extend);
                if let Some(wb_reg) = writeback_base {
                    self.regs[wb_reg.index()] = new_base;
                }
                self.write_dst(dst, val);
                Ok(Flow::Fallthrough)
            }

            InsnKind::Store {
                value,
                base,
                writeback_base,
                offset,
                size,
                addr_mode,
            } => {
                let val = self.read_src(value, cur_pcl);
                let base_val = self.read_src(base, cur_pcl);
                let off_val = self.read_src(offset, cur_pcl);
                let (addr, new_base) = compute_mem_addr(base_val, off_val, size, addr_mode);
                let masked = match size {
                    MemSize::Byte => val & 0xff,
                    MemSize::Half => val & 0xffff,
                    MemSize::Word => val,
                };
                bus.write(addr, size.bytes(), masked)?;
                if let Some(wb_reg) = writeback_base {
                    self.regs[wb_reg.index()] = new_base;
                }
                Ok(Flow::Fallthrough)
            }

            InsnKind::Ex { reg, addr } => {
                let ea = self.read_src(addr, cur_pcl);
                let old_reg = self.regs[reg.index()];
                let mem_val = bus.read(ea, 4)?;
                bus.write(ea, 4, old_reg)?;
                self.regs[reg.index()] = mem_val;
                Ok(Flow::Fallthrough)
            }

            InsnKind::Branch {
                offset,
                cond,
                delay,
                link,
            } => {
                if !self.eval_cond(cond) {
                    return Ok(Flow::Fallthrough);
                }
                let target = cur_pcl.wrapping_add(offset as u32) & !1;
                if link {
                    let link_pc = if delay {
                        next_pc.wrapping_add(peek_delay_slot_len(bus, next_pc)?)
                    } else {
                        next_pc
                    };
                    self.regs[CoreReg::BLINK.index()] = link_pc;
                }
                Ok(if delay {
                    Flow::DelayedJump {
                        target,
                        restore_status: None,
                    }
                } else {
                    Flow::Jump {
                        target,
                        restore_status: None,
                    }
                })
            }

            InsnKind::BranchCmp {
                op,
                lhs,
                rhs,
                offset,
                delay,
            } => {
                let a = self.read_src(lhs, cur_pcl);
                let b = self.read_src(rhs, cur_pcl);
                let taken = match op {
                    BranchCmpOp::Eq => a == b,
                    BranchCmpOp::Ne => a != b,
                    BranchCmpOp::Lt => (a as i32) < (b as i32),
                    BranchCmpOp::Ge => (a as i32) >= (b as i32),
                    BranchCmpOp::Lo => a < b,
                    BranchCmpOp::Hs => a >= b,
                    BranchCmpOp::Bit0 => (a & (1u32 << (b & 31))) == 0,
                    BranchCmpOp::Bit1 => (a & (1u32 << (b & 31))) != 0,
                };
                if !taken {
                    return Ok(Flow::Fallthrough);
                }
                let target = cur_pcl.wrapping_add(offset as u32) & !1;
                Ok(if delay {
                    Flow::DelayedJump {
                        target,
                        restore_status: None,
                    }
                } else {
                    Flow::Jump {
                        target,
                        restore_status: None,
                    }
                })
            }

            InsnKind::Jump {
                target,
                restore_status,
                cond,
                delay,
                link,
            } => {
                if !self.eval_cond(cond) {
                    return Ok(Flow::Fallthrough);
                }
                let target_pc = self.read_src(target, cur_pcl) & !1;
                if link {
                    let link_pc = if delay {
                        next_pc.wrapping_add(peek_delay_slot_len(bus, next_pc)?)
                    } else {
                        next_pc
                    };
                    self.regs[CoreReg::BLINK.index()] = link_pc;
                }
                Ok(if delay {
                    Flow::DelayedJump {
                        target: target_pc,
                        restore_status,
                    }
                } else {
                    Flow::Jump {
                        target: target_pc,
                        restore_status,
                    }
                })
            }

            InsnKind::Loop { offset, cond } => {
                let target = cur_pcl.wrapping_add(offset as u32) & !1;
                if self.eval_cond(cond) {
                    self.lp_start = next_pc & !1;
                    self.lp_end = target;
                    Ok(Flow::Fallthrough)
                } else {
                    Ok(Flow::Jump {
                        target,
                        restore_status: None,
                    })
                }
            }

            InsnKind::Flag { src, cond } => {
                if self.eval_cond(cond) {
                    let v = self.read_src(src, cur_pcl);
                    if self.status.apply_flag(v) {
                        self.debug |= DEBUG_SH;
                    }
                }
                Ok(Flow::Fallthrough)
            }

            InsnKind::Lr { dst, aux: aux_op } => {
                let addr = self.read_src(aux_op, cur_pcl);
                let val = self.read_aux(addr, next_pc);
                self.write_dst(dst, val);
                Ok(Flow::Fallthrough)
            }

            InsnKind::Sr { value, aux: aux_op } => {
                let val = self.read_src(value, cur_pcl);
                let addr = self.read_src(aux_op, cur_pcl);
                self.write_aux(addr, val);
                Ok(Flow::Fallthrough)
            }

            InsnKind::Nop | InsnKind::Sync => Ok(Flow::Fallthrough),

            InsnKind::Sleep { src: _ } => Ok(Flow::Sleep),

            InsnKind::Swi => {
                // ARC600 SWI raises Instruction Error (vector 2, offset 0x10) using ILINK2/STATUS32_L2.
                let saved = Status32::from_link_bits(self.status.bits());
                self.regs[CoreReg::ILINK2.index()] = next_pc;
                self.status_l2 = saved;
                self.status.enter_irq(IrqLevel::Level2);
                self.aux_irq_lv12 |= 1 << 1;
                self.icause2 = 2;
                let target = (self.int_vector_base & !0x3ff).wrapping_add(0x10);
                Ok(Flow::Jump {
                    target,
                    restore_status: None,
                })
            }

            InsnKind::Trap { param } => Err(format!(
                "TRAP_S 0x{param:02x} executed at PC 0x{:08x}",
                self.pc
            )),

            InsnKind::Rtie => {
                // ARC600 uses J.F [ILINK1/2]; RTIE is ARC700-specific.
                Err(format!(
                    "RTIE is not supported on ARC600 at PC 0x{:08x}",
                    self.pc
                ))
            }

            InsnKind::Brk => {
                self.status.set_halted(true);
                self.debug |= DEBUG_BH;
                Ok(Flow::Fallthrough)
            }
        }
    }

    fn exec_alu(&mut self, op: AluOp, dst: Option<CoreReg>, a: u32, b: u32, set_flags: bool) {
        match op {
            AluOp::Add => {
                let (res, c, v) = add_with_flags(a, b, 0);
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, v);
                }
            }
            AluOp::Adc => {
                let (res, c, v) = add_with_flags(a, b, u32::from(self.status.c()));
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, v);
                }
            }
            AluOp::Sub => {
                let (res, c, v) = sub_with_flags(a, b, 0);
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, v);
                }
            }
            AluOp::Sbc => {
                let (res, c, v) = sub_with_flags(a, b, u32::from(self.status.c()));
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, v);
                }
            }
            AluOp::Rsub => {
                let (res, c, v) = sub_with_flags(b, a, 0);
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, v);
                }
            }
            AluOp::And => {
                let res = a & b;
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Or => {
                let res = a | b;
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Bic => {
                let res = a & !b;
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Xor => {
                let res = a ^ b;
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Max => {
                let (alu, _, v) = sub_with_flags(a, b, 0);
                let select_b = (b as i32) >= (a as i32);
                let res = if select_b { b } else { a };
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(alu == 0, msb(alu), select_b, v);
                }
            }
            AluOp::Min => {
                let (alu, _, v) = sub_with_flags(a, b, 0);
                let select_b = (b as i32) <= (a as i32);
                let res = if select_b { b } else { a };
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(alu == 0, msb(alu), select_b, v);
                }
            }
            AluOp::Bset => {
                let res = a | (1u32 << (b & 31));
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Bclr => {
                let res = a & !(1u32 << (b & 31));
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Bxor => {
                let res = a ^ (1u32 << (b & 31));
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Bmsk => {
                let mask = u32::MAX >> (31 - (b & 31));
                let res = a & mask;
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
            }
            AluOp::Add1 | AluOp::Add2 | AluOp::Add3 => {
                let shift = match op {
                    AluOp::Add1 => 1,
                    AluOp::Add2 => 2,
                    _ => 3,
                };
                let (res, c, v) = add_with_flags(a, b.wrapping_shl(shift), 0);
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, v);
                }
            }
            AluOp::Sub1 | AluOp::Sub2 | AluOp::Sub3 => {
                let shift = match op {
                    AluOp::Sub1 => 1,
                    AluOp::Sub2 => 2,
                    _ => 3,
                };
                let (res, c, v) = sub_with_flags(a, b.wrapping_shl(shift), 0);
                self.write_dst(dst, res);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, v);
                }
            }
            AluOp::Asl => {
                let s = b & 31;
                let res = a.wrapping_shl(s);
                self.write_dst(dst, res);
                if set_flags {
                    let c = if s == 0 {
                        false
                    } else {
                        ((a >> (32 - s)) & 1) != 0
                    };
                    self.status.set_znc(res == 0, msb(res), c);
                }
            }
            AluOp::Lsr => {
                let s = b & 31;
                let res = a.wrapping_shr(s);
                self.write_dst(dst, res);
                if set_flags {
                    let c = if s == 0 {
                        false
                    } else {
                        ((a >> (s - 1)) & 1) != 0
                    };
                    self.status.set_znc(res == 0, msb(res), c);
                }
            }
            AluOp::Asr => {
                let s = b & 31;
                let res = (a as i32).wrapping_shr(s) as u32;
                self.write_dst(dst, res);
                if set_flags {
                    let c = if s == 0 {
                        false
                    } else {
                        ((a >> (s - 1)) & 1) != 0
                    };
                    self.status.set_znc(res == 0, msb(res), c);
                }
            }
            AluOp::Ror => {
                let s = b & 31;
                let res = a.rotate_right(s);
                self.write_dst(dst, res);
                if set_flags {
                    let c = if s == 0 {
                        false
                    } else {
                        ((a >> (s - 1)) & 1) != 0
                    };
                    self.status.set_znc(res == 0, msb(res), c);
                }
            }
            AluOp::Mul64 => {
                let prod = ((a as i32 as i64) * (b as i32 as i64)) as u64;
                self.regs[CoreReg::MLO.index()] = prod as u32;
                self.regs[CoreReg::MMID.index()] = (prod >> 16) as u32;
                self.regs[CoreReg::MHI.index()] = (prod >> 32) as u32;
            }
            AluOp::Mulu64 => {
                let prod = (a as u64) * (b as u64);
                self.regs[CoreReg::MLO.index()] = prod as u32;
                self.regs[CoreReg::MMID.index()] = (prod >> 16) as u32;
                self.regs[CoreReg::MHI.index()] = (prod >> 32) as u32;
            }
            AluOp::Adds => {
                let sum = (a as i32 as i64) + (b as i32 as i64);
                let (res, sat) = sat32(sum);
                self.write_dst(dst, res);
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
            }
            AluOp::Subs => {
                let diff = (a as i32 as i64) - (b as i32 as i64);
                let (res, sat) = sat32(diff);
                self.write_dst(dst, res);
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
            }
            AluOp::Divaw => {
                let res = if a == 0 {
                    0
                } else {
                    let shifted = a.wrapping_shl(1);
                    if shifted >= b {
                        shifted.wrapping_sub(b) | 1
                    } else {
                        shifted
                    }
                };
                self.write_dst(dst, res);
            }
            AluOp::Asls => {
                let shift = b as i32;
                let (res, sat) = shift_left_sat32(a as i32, shift);
                self.write_dst(dst, res);
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
            }
            AluOp::Asrs => {
                let (res, sat) = shift_left_sat32(a as i32, (b as i32).saturating_neg());
                self.write_dst(dst, res);
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
            }
            AluOp::Addsdw => {
                let hi_sum = ((a >> 16) as i16 as i32) + ((b >> 16) as i16 as i32);
                let lo_sum = (a as i16 as i32) + (b as i16 as i32);
                let (hi, sat1) = sat16(hi_sum);
                let (lo, sat2) = sat16(lo_sum);
                let res = ((hi as u16 as u32) << 16) | (lo as u16 as u32);
                self.write_dst(dst, res);
                if sat1 {
                    self.aux_macmode |= aux::MACMODE_S1;
                }
                if sat2 {
                    self.aux_macmode |= aux::MACMODE_S2;
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat1 || sat2);
                }
            }
            AluOp::Subsdw => {
                let hi_diff = ((a >> 16) as i16 as i32) - ((b >> 16) as i16 as i32);
                let lo_diff = (a as i16 as i32) - (b as i16 as i32);
                let (hi, sat1) = sat16(hi_diff);
                let (lo, sat2) = sat16(lo_diff);
                let res = ((hi as u16 as u32) << 16) | (lo as u16 as u32);
                self.write_dst(dst, res);
                if sat1 {
                    self.aux_macmode |= aux::MACMODE_S1;
                }
                if sat2 {
                    self.aux_macmode |= aux::MACMODE_S2;
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat1 || sat2);
                }
            }
        }
    }

    fn exec_flag_compare(&mut self, op: FlagCompareOp, a: u32, b: u32) {
        match op {
            FlagCompareOp::Tst => {
                let res = a & b;
                self.status.set_zn(res == 0, msb(res));
            }
            FlagCompareOp::Cmp => {
                let (res, c, v) = sub_with_flags(a, b, 0);
                self.status.set_zncv(res == 0, msb(res), c, v);
            }
            FlagCompareOp::Rcmp => {
                let (res, c, v) = sub_with_flags(b, a, 0);
                self.status.set_zncv(res == 0, msb(res), c, v);
            }
            FlagCompareOp::Btst => {
                let res = a & (1u32 << (b & 31));
                self.status.set_zn(res == 0, msb(res));
            }
        }
    }

    fn exec_single(&mut self, op: SingleOp, v: u32, set_flags: bool) -> u32 {
        match op {
            SingleOp::Mov => {
                if set_flags {
                    self.status.set_zn(v == 0, msb(v));
                }
                v
            }
            SingleOp::Asl1 => {
                let (res, c, ov) = add_with_flags(v, v, 0);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, ov);
                }
                res
            }
            SingleOp::Asr1 => {
                let res = ((v as i32) >> 1) as u32;
                if set_flags {
                    self.status.set_znc(res == 0, msb(res), (v & 1) != 0);
                }
                res
            }
            SingleOp::Lsr1 => {
                let res = v >> 1;
                if set_flags {
                    self.status.set_znc(res == 0, msb(res), (v & 1) != 0);
                }
                res
            }
            SingleOp::Ror1 => {
                let res = v.rotate_right(1);
                if set_flags {
                    self.status.set_znc(res == 0, msb(res), (v & 1) != 0);
                }
                res
            }
            SingleOp::Rrc1 => {
                let old_c = u32::from(self.status.c());
                let res = (v >> 1) | (old_c << 31);
                if set_flags {
                    self.status.set_znc(res == 0, msb(res), (v & 1) != 0);
                }
                res
            }
            SingleOp::Rlc1 => {
                let old_c = u32::from(self.status.c());
                let res = (v << 1) | old_c;
                if set_flags {
                    self.status.set_znc(res == 0, msb(res), msb(v));
                }
                res
            }
            SingleOp::Sexb => {
                let res = (v as i8 as i32) as u32;
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
                res
            }
            SingleOp::Sexw => {
                let res = (v as i16 as i32) as u32;
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
                res
            }
            SingleOp::Extb => {
                let res = v & 0xff;
                if set_flags {
                    self.status.set_zn(res == 0, false);
                }
                res
            }
            SingleOp::Extw => {
                let res = v & 0xffff;
                if set_flags {
                    self.status.set_zn(res == 0, false);
                }
                res
            }
            SingleOp::Abs => {
                let neg = msb(v);
                let res = if neg { 0u32.wrapping_sub(v) } else { v };
                if set_flags {
                    let is_min = v == 0x8000_0000;
                    self.status.set_zncv(res == 0, is_min, neg, is_min);
                }
                res
            }
            SingleOp::Not => {
                let res = !v;
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
                res
            }
            SingleOp::Neg => {
                let (res, c, ov) = sub_with_flags(0, v, 0);
                if set_flags {
                    self.status.set_zncv(res == 0, msb(res), c, ov);
                }
                res
            }
            SingleOp::Swap => {
                let res = v.rotate_right(16);
                if set_flags {
                    self.status.set_zn(res == 0, msb(res));
                }
                res
            }
            SingleOp::Norm => {
                let res = if v == 0 || v == u32::MAX {
                    31
                } else if msb(v) {
                    (!v).leading_zeros() - 1
                } else {
                    v.leading_zeros() - 1
                };
                if set_flags {
                    self.status.set_zn(v == 0, msb(v));
                }
                res
            }
            SingleOp::Normw => {
                let w = v as i16;
                let res = if w == 0 || w == -1 {
                    15
                } else if w < 0 {
                    (!w).leading_zeros() - 1
                } else {
                    w.leading_zeros() - 1
                };
                if set_flags {
                    self.status.set_zn(w == 0, w < 0);
                }
                res
            }
            SingleOp::Sat16 => {
                let (s, sat) = sat16(v as i32);
                let res = (s as i32) as u32;
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
                res
            }
            SingleOp::Rnd16 => {
                let (res, sat) = if (0x7fff_8000..=0x7fff_ffff).contains(&v) {
                    (0x0000_7fff, true)
                } else {
                    ((((v.wrapping_add(0x0000_8000)) as i32) >> 16) as u32, false)
                };
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
                res
            }
            SingleOp::Abssw => {
                let w = v as i16;
                let (res, sat) = if w == i16::MIN {
                    (i16::MAX as i32 as u32, true)
                } else {
                    ((w.abs() as i32) as u32, false)
                };
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, false, sat);
                }
                res
            }
            SingleOp::Abss => {
                let s = v as i32;
                let (res, sat) = if s == i32::MIN {
                    (i32::MAX as u32, true)
                } else {
                    (s.unsigned_abs(), false)
                };
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, false, sat);
                }
                res
            }
            SingleOp::Negsw => {
                let w = v as i16;
                let (res, sat) = if w == i16::MIN {
                    (i16::MAX as i32 as u32, true)
                } else {
                    ((-(w as i32)) as u32, false)
                };
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
                res
            }
            SingleOp::Negs => {
                let s = v as i32;
                let (res, sat) = if s == i32::MIN {
                    (i32::MAX as u32, true)
                } else {
                    (0u32.wrapping_sub(v), false)
                };
                if sat {
                    self.set_sat_both();
                }
                if set_flags {
                    self.status.set_znv(res == 0, msb(res), sat);
                }
                res
            }
        }
    }

    fn read_aux(&self, addr: u32, next_pc: u32) -> u32 {
        let aux_pc = match self.delay_slot {
            DelaySlot::Pending { target, .. } => target & !1,
            DelaySlot::None => next_pc & !1,
        };
        match addr {
            aux::STATUS => self.status.legacy_status(aux_pc),
            aux::SEMAPHORE => self.semaphore & 0xf,
            aux::LP_START => self.lp_start & !1,
            aux::LP_END => self.lp_end & !1,
            aux::IDENTITY => aux::IDENTITY_ARC600_V2,
            aux::DEBUG => self.debug,
            aux::PC => aux_pc,
            aux::STATUS32 => self.status.bits(),
            aux::STATUS32_L1 => self.status_l1.link_bits(),
            aux::STATUS32_L2 => self.status_l2.link_bits(),
            aux::INT_VECTOR_BASE => self.int_vector_base & !0x3ff,
            aux::AUX_MACMODE => self.aux_macmode & (aux::MACMODE_S1 | aux::MACMODE_S2),
            aux::AUX_IRQ_LV12 => self.aux_irq_lv12 & 0x3,
            aux::BCR_VER => 0x02,
            aux::BTA_LINK_BUILD => 0x00,
            aux::EA_BUILD => 0x02,
            aux::VECBASE_AC_BUILD => 0x01,
            aux::RF_BUILD => 0x01,
            // MEC timers are external MMIO devices, not ARC core timers.
            aux::TIMER_BUILD => 0,
            aux::MULTIPLY_BUILD => 0x01,
            aux::SWAP_BUILD => 0x01,
            aux::NORM_BUILD => 0x02,
            aux::MINMAX_BUILD => 0x02,
            aux::BARREL_BUILD => 0x02,
            0x60..=0x7f | 0xc0..=0xff => 0,
            aux::AUX_IRQ_LEV => self.aux_irq_lev & !0x7,
            aux::AUX_IRQ_HINT => self.aux_irq_hint & 0x1f,
            aux::ICAUSE1 => self.icause1 & 0x1f,
            aux::ICAUSE2 => self.icause2 & 0x1f,
            // PRM p.47: non-existent extension AUX read on ARC 600 returns IDENTITY.
            _ => aux::IDENTITY_ARC600_V2,
        }
    }

    fn write_aux(&mut self, addr: u32, val: u32) {
        match addr {
            aux::SEMAPHORE => self.semaphore = val & 0xf,
            aux::LP_START => self.lp_start = val & !1,
            aux::LP_END => self.lp_end = val & !1,
            aux::STATUS32_L1 => self.status_l1 = Status32::from_link_bits(val),
            aux::STATUS32_L2 => self.status_l2 = Status32::from_link_bits(val),
            aux::MULHI => {
                self.regs[CoreReg::MHI.index()] = val;
                let mlo = self.regs[CoreReg::MLO.index()];
                self.regs[CoreReg::MMID.index()] = ((val & 0xffff) << 16) | (mlo >> 16);
            }
            aux::INT_VECTOR_BASE => self.int_vector_base = val & !0x3ff,
            aux::AUX_MACMODE => {
                if (val & aux::MACMODE_CS) != 0 {
                    self.aux_macmode &= !(aux::MACMODE_S1 | aux::MACMODE_S2);
                }
            }
            aux::AUX_IRQ_LV12 => {
                // W1C for sticky L1/L2 bits (PRM p.54).
                self.aux_irq_lv12 &= !(val & 0x3);
            }
            aux::AUX_IRQ_LEV => self.aux_irq_lev = val & !0x7,
            aux::AUX_IRQ_HINT => {
                if val == 0 || val > 31 {
                    self.aux_irq_hint = 0;
                } else if val >= 3 {
                    self.aux_irq_hint = val;
                }
            }
            aux::ICAUSE1 => self.icause1 = val & 0x1f,
            aux::ICAUSE2 => self.icause2 = val & 0x1f,
            // PRM p.47/63: writes to read-only or non-implemented AUX registers on ARC 600 are ignored.
            _ => {}
        }
    }
}

#[inline]
const fn msb(v: u32) -> bool {
    (v >> 31) != 0
}

#[inline]
const fn add_with_flags(a: u32, b: u32, cin: u32) -> (u32, bool, bool) {
    let sum_u = (a as u64) + (b as u64) + (cin as u64);
    let sum_s = (a as i32 as i64) + (b as i32 as i64) + (cin as i64);
    let res = sum_u as u32;
    let carry = sum_u > (u32::MAX as u64);
    let overflow = sum_s < (i32::MIN as i64) || sum_s > (i32::MAX as i64);
    (res, carry, overflow)
}

#[inline]
const fn sub_with_flags(a: u32, b: u32, borrow_in: u32) -> (u32, bool, bool) {
    let sub_u = (b as u64) + (borrow_in as u64);
    let diff_s = (a as i32 as i64) - (b as i32 as i64) - (borrow_in as i64);
    let res = a.wrapping_sub(b).wrapping_sub(borrow_in);
    let borrow = (a as u64) < sub_u;
    let overflow = diff_s < (i32::MIN as i64) || diff_s > (i32::MAX as i64);
    (res, borrow, overflow)
}

#[inline]
const fn sat32(v: i64) -> (u32, bool) {
    if v > (i32::MAX as i64) {
        (i32::MAX as u32, true)
    } else if v < (i32::MIN as i64) {
        (i32::MIN as u32, true)
    } else {
        (v as i32 as u32, false)
    }
}

#[inline]
const fn sat16(v: i32) -> (i16, bool) {
    if v > (i16::MAX as i32) {
        (i16::MAX, true)
    } else if v < (i16::MIN as i32) {
        (i16::MIN, true)
    } else {
        (v as i16, false)
    }
}

#[inline]
const fn shift_left_sat32(val: i32, shift: i32) -> (u32, bool) {
    if shift >= 0 {
        let s = shift as u32;
        if s == 0 {
            (val as u32, false)
        } else if s >= 32 {
            if val > 0 {
                (i32::MAX as u32, true)
            } else if val < 0 {
                (i32::MIN as u32, true)
            } else {
                (0, false)
            }
        } else {
            sat32((val as i64) << s)
        }
    } else {
        let r = shift.unsigned_abs();
        let res = if r >= 31 {
            if val < 0 { -1 } else { 0 }
        } else {
            val >> r
        };
        (res as u32, false)
    }
}

#[inline]
const fn compute_mem_addr(base: u32, offset: u32, size: MemSize, mode: AddrMode) -> (u32, u32) {
    match mode {
        AddrMode::Normal => {
            let ea = base.wrapping_add(offset);
            (ea, base)
        }
        AddrMode::PreInc => {
            let ea = base.wrapping_add(offset);
            (ea, ea)
        }
        AddrMode::PostInc => (base, base.wrapping_add(offset)),
        AddrMode::Scaled => {
            let scaled = match size {
                MemSize::Word => offset.wrapping_shl(2),
                MemSize::Half => offset.wrapping_shl(1),
                MemSize::Byte => offset,
            };
            (base.wrapping_add(scaled), base)
        }
    }
}

#[inline]
const fn mask_and_extend_load(raw: u32, size: MemSize, sign_extend: bool) -> u32 {
    match (size, sign_extend) {
        (MemSize::Byte, false) => raw & 0xff,
        (MemSize::Byte, true) => (raw as u8 as i8 as i32) as u32,
        (MemSize::Half, false) => raw & 0xffff,
        (MemSize::Half, true) => (raw as u16 as i16 as i32) as u32,
        (MemSize::Word, _) => raw,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn priority_is_by_level_before_vector_number() {
        let mut cpu = Cpu::new();
        cpu.status.apply_flag(6);
        cpu.write_aux(aux::AUX_IRQ_LEV, (1 << 7) | (1 << 16));
        assert_eq!(cpu.accept_pending(1 << 23), Some(23));
        assert_eq!(cpu.accept_pending((1 << 23) | (1 << 16)), Some(16));
        assert_eq!(cpu.regs[30], 23 * 8);
        assert_eq!(cpu.accept_pending(1 << 7), None);
        cpu.restore_status_from_level(IrqLevel::Level2);
        cpu.write_aux(aux::AUX_IRQ_HINT, 7);
        assert_eq!(cpu.accept_pending(1 << 16), Some(7));
    }

    #[test]
    fn saturating_shifts_observe_the_entire_signed_operand() {
        let mut cpu = Cpu::new();
        for (shift, left, right) in [
            (32, i32::MAX, 0),
            (33, i32::MAX, 0),
            (-33, 0, i32::MAX),
            (i32::MIN, 0, i32::MAX),
            (i32::MAX, i32::MAX, 0),
        ] {
            for (op, expected) in [(AluOp::Asls, left), (AluOp::Asrs, right)] {
                cpu.exec_alu(op, Some(CoreReg::R0), 1, shift as u32, true);
                assert_eq!(cpu.regs[0], expected as u32, "{op:?} by {shift}");
            }
        }
    }
}
