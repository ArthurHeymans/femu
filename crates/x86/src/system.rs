//! Segmentation, far control transfers and interrupt entry.

use femu_bus::Width;

use crate::alu::{IF, TF, ZF};
use crate::cpu::{Cpu, Env, Exec, Fault, Segment, unimplemented};
use crate::seg;

const NT: u32 = 1 << 14;
pub(crate) const RF: u32 = 1 << 16;
pub(crate) const VM: u32 = 1 << 17;
const RPL_MASK: u16 = 0b11;
const SELECTOR_INDEX_MASK: u16 = !RPL_MASK;
const TSS64_RSP0_OFFSET: u64 = 4;
const TSS64_IST1_OFFSET: u64 = 0x24;
const TSS64_ENTRY_SIZE: u64 = 8;

fn gate_selector(lo: u32) -> u16 {
    let [_, _, sel_lo, sel_hi] = lo.to_le_bytes();
    u16::from_le_bytes([sel_lo, sel_hi])
}

/// Flags a ring 0 POPF or IRET may change: the status and control flags, IOPL,
/// NT, AC and ID.
const WRITABLE: u32 = 0x0024_7fd5;

/// A code or data descriptor read from the GDT or LDT.
struct Descriptor {
    lo: u32,
    hi: u32,
}

impl Descriptor {
    fn present(&self) -> bool {
        self.hi & 1 << 15 != 0
    }

    fn dpl(&self) -> u16 {
        ((self.hi >> 13) & 3) as u16
    }

    /// Code or data, as opposed to a gate or a system segment.
    fn is_memory(&self) -> bool {
        self.hi & 1 << 12 != 0
    }

    fn is_code(&self) -> bool {
        self.hi & 1 << 11 != 0
    }

    /// Bit 9: readable for code, writable for data.
    fn rw(&self) -> bool {
        self.hi & 1 << 9 != 0
    }

    /// Bit 10 of a code segment: conforming.
    fn conforming(&self) -> bool {
        self.is_code() && self.hi & 1 << 10 != 0
    }

    fn system_type(&self) -> u32 {
        self.hi >> 8 & 0xf
    }

    fn segment(&self, selector: u16) -> Segment {
        let raw = self.lo & 0xffff | self.hi & 0xf_0000;
        let granular = self.hi & 1 << 23 != 0;
        Segment {
            selector,
            base: u64::from(self.lo >> 16 | (self.hi & 0xff) << 16 | self.hi & 0xff00_0000),
            limit: if granular { raw << 12 | 0xfff } else { raw },
            big: self.hi & 1 << 22 != 0,
            long: self.hi & 1 << 21 != 0,
        }
    }
}

impl Cpu {
    fn descriptor(&self, env: &mut impl Env, selector: u16) -> Exec<Descriptor> {
        let (base, limit) = if selector & 4 != 0 {
            (self.ldtr.base, self.ldtr.limit)
        } else {
            (self.gdtr.base, u32::from(self.gdtr.limit))
        };
        let index = u32::from(selector & !7);
        if index + 7 > limit {
            return Err(Fault::GeneralProtection(selector & !3).into());
        }
        let at = if self.long_mode() {
            base.wrapping_add(u64::from(index))
        } else {
            base.wrapping_add(u64::from(index)) & 0xffff_ffff
        };
        Ok(Descriptor {
            lo: self.read_supervisor_linear(env, at, Width::B4)? as u32,
            hi: self.read_supervisor_linear(env, at + 4, Width::B4)? as u32,
        })
    }

    /// VERR and VERW: ZF says whether the segment `selector` names can be
    /// read (or written) from the current privilege level. A selector past
    /// the table's limit clears ZF rather than faulting.
    pub(crate) fn verify_segment(
        &mut self,
        env: &mut impl Env,
        selector: u16,
        write: bool,
    ) -> Exec {
        let accessible = if selector & !3 == 0 {
            false
        } else {
            match self.descriptor(env, selector) {
                Ok(d) => {
                    let privileged = d.dpl() >= u16::from(self.cpl()) && d.dpl() >= selector & 3;
                    let usable = match (write, d.is_code()) {
                        (true, true) => false,
                        (true, false) => d.rw(),
                        (false, true) => d.rw(),
                        (false, false) => true,
                    };
                    d.present()
                        && d.is_memory()
                        && usable
                        && (privileged || (!write && d.conforming()))
                }
                Err(crate::cpu::Trap::Fault(Fault::GeneralProtection(_))) => false,
                Err(other) => return Err(other),
            }
        };
        self.set_flag(ZF, accessible);
        Ok(())
    }

    /// Loads a data or stack segment register.
    pub(crate) fn load_segment(&mut self, env: &mut impl Env, index: usize, selector: u16) -> Exec {
        debug_assert_ne!(index, seg::CS);
        if !self.protected() {
            // Real mode replaces the base and keeps the cached limit and
            // attributes, which is what "unreal mode" relies on.
            self.seg[index].selector = selector;
            self.seg[index].base = u64::from(selector) << 4;
            return Ok(());
        }
        let code = selector & !3;
        if code == 0 {
            // 64-bit mode takes a null SS below CPL 3 (Linux's startup_64
            // clears it), everything else faults on one.
            if index == seg::SS && !(self.long_mode() && self.cpl() < 3) {
                return Err(Fault::GeneralProtection(0).into());
            }
            self.seg[index] = Segment {
                selector,
                ..Segment::default()
            };
            return Ok(());
        }
        let d = self.descriptor(env, selector)?;
        let usable = if index == seg::SS {
            d.is_memory() && !d.is_code() && d.rw()
        } else {
            d.is_memory() && (!d.is_code() || d.rw())
        };
        if !usable {
            return Err(Fault::GeneralProtection(code).into());
        }
        if !d.present() {
            return Err(if index == seg::SS {
                Fault::StackSegment(code)
            } else {
                Fault::NotPresent(code)
            }
            .into());
        }
        self.seg[index] = d.segment(selector);
        Ok(())
    }

    /// Resolves a far transfer target without committing to it, so the caller
    /// can still push a return address onto the old stack.
    fn code_segment(&self, env: &mut impl Env, selector: u16) -> Exec<Segment> {
        if !self.protected() {
            return Ok(Segment {
                selector,
                base: u64::from(selector) << 4,
                ..self.seg[seg::CS]
            });
        }
        Ok(self.code_descriptor(env, selector)?.segment(selector))
    }

    fn code_descriptor(&self, env: &mut impl Env, selector: u16) -> Exec<Descriptor> {
        let code = selector & !3;
        if code == 0 {
            return Err(Fault::GeneralProtection(0).into());
        }
        let d = self.descriptor(env, selector)?;
        if !d.is_memory() {
            return unimplemented(format!(
                "far transfer through system descriptor type {:#x}",
                d.system_type()
            ));
        }
        if !d.is_code() {
            return Err(Fault::GeneralProtection(code).into());
        }
        if !d.present() {
            return Err(Fault::NotPresent(code).into());
        }
        Ok(d)
    }

    fn enter(&mut self, cs: Segment, offset: u64, width: Width) {
        self.seg[seg::CS] = cs;
        self.ip = offset & width.mask();
    }

    pub(crate) fn far_jump(
        &mut self,
        env: &mut impl Env,
        selector: u16,
        offset: u64,
        width: Width,
    ) -> Exec {
        let cs = self.code_segment(env, selector)?;
        self.enter(cs, offset, width);
        Ok(())
    }

    pub(crate) fn far_call(
        &mut self,
        env: &mut impl Env,
        selector: u16,
        offset: u64,
        width: Width,
    ) -> Exec {
        if self.long_mode() && (selector & !3) != 0 {
            let d = self.descriptor(env, selector)?;
            if !d.is_memory() && d.system_type() == 0xc {
                // 64-bit Call Gate (16-byte GDT/LDT descriptor).
                let old_cpl = self.seg[seg::CS].selector & 3;
                let rpl = selector & 3;
                if old_cpl > d.dpl() || rpl > d.dpl() {
                    return Err(Fault::GeneralProtection(selector & !3).into());
                }
                if !d.present() {
                    return Err(Fault::NotPresent(selector & !3).into());
                }
                let table_base = if selector & 4 != 0 {
                    self.ldtr.base
                } else {
                    self.gdtr.base
                };
                let at = table_base.wrapping_add(u64::from(selector & !7));
                let hi64 = self.read_supervisor_linear(env, at + 8, Width::B4)?;
                let target_offset =
                    u64::from((d.lo & 0xffff) | (d.hi & 0xffff_0000)) | (hi64 << 32);
                let target_cs = (d.lo >> 16) as u16;
                let target_desc = self.descriptor(env, target_cs)?;
                let new_cpl = target_desc.dpl();
                if new_cpl > old_cpl {
                    return Err(Fault::GeneralProtection(target_cs & !3).into());
                }
                let mut cs = self.code_segment(env, target_cs)?;
                cs.selector = (target_cs & !3) | new_cpl;
                let old_cs = u64::from(self.seg[seg::CS].selector);
                let old_ip = self.ip;
                let old_ss = u64::from(self.seg[seg::SS].selector);
                let old_sp = self.gpr[crate::gpr::SP];
                if new_cpl < old_cpl {
                    let rsp_off = 4 + 8 * u64::from(new_cpl);
                    let new_sp = self.read_supervisor_linear(
                        env,
                        self.tr.base.wrapping_add(rsp_off),
                        Width::B8,
                    )?;
                    self.seg[seg::SS] = Segment {
                        selector: new_cpl,
                        base: 0,
                        limit: u32::MAX,
                        big: true,
                        long: false,
                    };
                    self.gpr[crate::gpr::SP] = new_sp;
                }
                // Switch to target CS (entering target CPL) before pushing onto the new stack.
                self.enter(cs, target_offset, Width::B8);
                if new_cpl < old_cpl {
                    self.push(env, Width::B8, old_ss)?;
                    self.push(env, Width::B8, old_sp)?;
                }
                self.push(env, Width::B8, old_cs)?;
                self.push(env, Width::B8, old_ip)?;
                return Ok(());
            }
        }
        let cs = self.code_segment(env, selector)?;
        self.push(env, width, u64::from(self.seg[seg::CS].selector))?;
        self.push(env, width, self.ip)?;
        self.enter(cs, offset, width);
        Ok(())
    }

    fn check_return_target(
        &self,
        env: &mut impl Env,
        selector: u16,
        old_cpl: u16,
    ) -> Exec<Segment> {
        let target = self.code_descriptor(env, selector)?;
        let level = selector & RPL_MASK;
        if level < old_cpl
            || target.dpl() > level
            || (!target.conforming() && target.dpl() != level)
        {
            return Err(Fault::GeneralProtection(selector & SELECTOR_INDEX_MASK).into());
        }
        Ok(target.segment(selector))
    }

    fn check_return_stack(&self, env: &mut impl Env, selector: u16, level: u16) -> Exec {
        let index = selector & SELECTOR_INDEX_MASK;
        if index == 0
            || selector & RPL_MASK != level
            || self.descriptor(env, selector)?.dpl() != level
        {
            return Err(Fault::GeneralProtection(index).into());
        }
        Ok(())
    }

    /// RETF, releasing `release` further bytes of arguments.
    pub(crate) fn far_return(&mut self, env: &mut impl Env, width: Width, release: u64) -> Exec {
        let old_cpl = u16::from(self.cpl());
        let offset = self.pop(env, width)?;
        let selector = self.pop(env, width)? as u16;
        let cs = if self.protected() {
            self.check_return_target(env, selector, old_cpl)?
        } else {
            self.code_segment(env, selector)?
        };
        let sw = self.stack_width();
        self.set_stack_pointer(self.reg(crate::gpr::SP, sw).wrapping_add(release));
        let level = selector & RPL_MASK;
        if self.protected() && level > old_cpl {
            let new_sp = self.pop(env, width)?;
            let new_ss = self.pop(env, width)? as u16;
            self.check_return_stack(env, new_ss, level)?;
            self.load_segment(env, seg::SS, new_ss)?;
            self.enter(cs, offset, width);
            let new_sw = self.stack_width();
            self.set_stack_pointer(new_sp.wrapping_add(release) & new_sw.mask());
            return Ok(());
        }
        self.enter(cs, offset, width);
        Ok(())
    }

    /// LLDT and LTR: loads a system segment register from the GDT.
    pub(crate) fn load_system_segment(
        &mut self,
        env: &mut impl Env,
        selector: u16,
        task: bool,
    ) -> Exec<Segment> {
        let code = selector & !3;
        if code == 0 && !task {
            return Ok(Segment::default());
        }
        if code == 0 || selector & 4 != 0 {
            return Err(Fault::GeneralProtection(code).into());
        }
        let d = self.descriptor(env, selector)?;
        // LDT is type 2; an available TSS is type 1 (16-bit) or 9 (32-bit).
        let expected: &[u32] = if task { &[1, 9] } else { &[2] };
        if d.is_memory() || !expected.contains(&d.system_type()) {
            return Err(Fault::GeneralProtection(code).into());
        }
        if !d.present() {
            return Err(Fault::NotPresent(code).into());
        }
        let mut seg = d.segment(selector);
        // In 64-bit mode, TSS/LDT descriptors are 16 bytes with base[63:32] at +8.
        if self.long_mode() {
            let index = u32::from(selector & !7);
            if index + 15 > u32::from(self.gdtr.limit) {
                return Err(Fault::GeneralProtection(code).into());
            }
            let at = self.gdtr.base.wrapping_add(u64::from(index));
            let base_hi = self.read_supervisor_linear(env, at + 8, Width::B4)?;
            seg.base |= base_hi << 32;
        }
        if task {
            // Mark the loaded TSS descriptor busy (type 1 -> 3, 9 -> 11).
            let index = u32::from(selector & !7);
            let at = if self.long_mode() {
                self.gdtr.base.wrapping_add(u64::from(index))
            } else {
                self.gdtr.base.wrapping_add(u64::from(index)) & 0xffff_ffff
            };
            self.write_supervisor_linear(env, at + 4, Width::B4, u64::from(d.hi | (1 << 9)))?;
        }
        Ok(seg)
    }

    /// Pushes a return frame and jumps to the handler for `vector`.
    ///
    /// `software` is an INT n instruction, as opposed to a fault or an
    /// external interrupt; it changes the error code a bad IDT entry reports.
    pub(crate) fn enter_handler(
        &mut self,
        env: &mut impl Env,
        vector: u8,
        error_code: Option<u16>,
        software: bool,
    ) -> Exec {
        if !self.protected() {
            let entry = u64::from(vector) * 4;
            if entry + 3 > u64::from(self.idtr.limit) {
                return Err(Fault::GeneralProtection(0).into());
            }
            let at = self.idtr.base.wrapping_add(entry) & 0xffff_ffff;
            let offset = env.mem_read(at, Width::B2);
            let selector = env.mem_read(at + 2, Width::B2) as u16;
            let cs = self.code_segment(env, selector)?;
            self.push(env, Width::B2, u64::from(self.flags))?;
            self.push(env, Width::B2, u64::from(self.seg[seg::CS].selector))?;
            self.push(env, Width::B2, self.ip)?;
            self.flags &= !(IF | TF);
            self.enter(cs, offset, Width::B2);
            return Ok(());
        }

        // Bit 0 (EXT) marks an event the program did not ask for; bit 1 says
        // the selector index refers to the IDT.
        let bad_gate = u16::from(vector) << 3 | 2 | u16::from(!software);
        // In IA-32e mode (including compatibility mode where CS.L == 0), IDT
        // gates are always 16 bytes and use the 64-bit interrupt frame.
        if self.efer & crate::cpu::EFER_LMA != 0 {
            let entry = u64::from(vector) * 16;
            if entry + 15 > u64::from(self.idtr.limit) {
                return Err(Fault::GeneralProtection(bad_gate).into());
            }
            let at = self.idtr.base.wrapping_add(entry);
            let lo = self.read_supervisor_linear(env, at, Width::B4)? as u32;
            let hi = self.read_supervisor_linear(env, at + 4, Width::B4)? as u32;
            let hi64 = self.read_supervisor_linear(env, at + 8, Width::B4)?;
            let gate_type = hi >> 8 & 0x1f;
            if gate_type != 14 && gate_type != 15 {
                return Err(Fault::GeneralProtection(bad_gate).into());
            }
            if hi & 1 << 15 == 0 {
                return Err(Fault::NotPresent(bad_gate).into());
            }
            let gate = Descriptor { lo, hi };
            let old_cpl = u16::from(self.cpl());
            if software && old_cpl > gate.dpl() {
                return Err(Fault::GeneralProtection(bad_gate).into());
            }
            let selector = gate_selector(lo);
            let target = self.code_descriptor(env, selector)?;
            if target.dpl() > old_cpl {
                return Err(Fault::GeneralProtection(selector & SELECTOR_INDEX_MASK).into());
            }
            let new_cpl = if target.conforming() {
                old_cpl
            } else {
                target.dpl()
            };
            let cs = target.segment((selector & SELECTOR_INDEX_MASK) | new_cpl);
            let offset = u64::from(lo & 0xffff | hi & 0xffff_0000) | (hi64 << 32);
            let old_sp = self.gpr[crate::gpr::SP];
            let old_ss = u64::from(self.seg[seg::SS].selector);
            let old_cs = u64::from(self.seg[seg::CS].selector);
            let old_ip = self.ip;
            let old_flags = u64::from(self.flags);
            let ist = u64::from(hi & 7);
            let tss_slot = if ist != 0 {
                Some(TSS64_IST1_OFFSET + (ist - 1) * TSS64_ENTRY_SIZE)
            } else if new_cpl < old_cpl {
                Some(TSS64_RSP0_OFFSET + u64::from(new_cpl) * TSS64_ENTRY_SIZE)
            } else {
                None
            };
            if let Some(slot_off) = tss_slot {
                let last_byte = slot_off.saturating_add(TSS64_ENTRY_SIZE - 1);
                if last_byte > u64::from(self.tr.limit) {
                    return Err(Fault::InvalidTss(self.tr.selector & SELECTOR_INDEX_MASK).into());
                }
                let sp_addr = self.tr.base.wrapping_add(slot_off);
                self.gpr[crate::gpr::SP] = self.read_supervisor_linear(env, sp_addr, Width::B8)?;
                self.seg[seg::SS] = Segment::default();
            }
            // Switch to target CS (entering CPL 0) before pushing the frame.
            self.enter(cs, offset, Width::B8);
            // Align RSP to 16 bytes before pushing the 64-bit interrupt frame.
            self.gpr[crate::gpr::SP] &= !0xf;
            self.push(env, Width::B8, old_ss)?;
            self.push(env, Width::B8, old_sp)?;
            self.push(env, Width::B8, old_flags)?;
            self.push(env, Width::B8, old_cs)?;
            self.push(env, Width::B8, old_ip)?;
            if let Some(code) = error_code {
                self.push(env, Width::B8, u64::from(code))?;
            }
            let trap_gate = gate_type & 1 != 0;
            self.flags &= !(TF | NT | RF | if trap_gate { 0 } else { IF });
            return Ok(());
        }
        let entry = u64::from(vector) * 8;
        if entry + 7 > u64::from(self.idtr.limit) {
            return Err(Fault::GeneralProtection(bad_gate).into());
        }
        let at = self.idtr.base.wrapping_add(entry) & 0xffff_ffff;
        let lo = self.read_supervisor_linear(env, at, Width::B4)? as u32;
        let hi = self.read_supervisor_linear(env, at + 4, Width::B4)? as u32;
        // 6 and 7 are the 16-bit interrupt and trap gates, 14 and 15 the
        // 32-bit ones. Bit 0 set means trap: interrupts stay enabled.
        let (width, offset) = match hi >> 8 & 0x1f {
            6 | 7 => (Width::B2, lo & 0xffff),
            14 | 15 => (Width::B4, lo & 0xffff | hi & 0xffff_0000),
            5 => return unimplemented("interrupt through a task gate"),
            _ => return Err(Fault::GeneralProtection(bad_gate).into()),
        };
        if hi & 1 << 15 == 0 {
            return Err(Fault::NotPresent(bad_gate).into());
        }
        let old_cpl = u16::from(self.cpl());
        if software && old_cpl > ((hi >> 13) & 3) as u16 {
            return Err(Fault::GeneralProtection(bad_gate).into());
        }
        let selector = (lo >> 16) as u16;
        let target = self.code_descriptor(env, selector)?;
        if target.dpl() > old_cpl {
            return Err(Fault::GeneralProtection(selector & !3).into());
        }
        let cpl = if target.conforming() {
            old_cpl
        } else {
            target.dpl()
        };
        let cs = target.segment((selector & !3) | cpl);
        let old_cs = self.seg[seg::CS].selector;
        if cpl < old_cpl {
            // Legacy gates use SS:ESP from the TSS, not the interrupted user
            // stack. The TSS format is independent of the gate operand size.
            let tss = self.descriptor(env, self.tr.selector)?;
            let (slot, word) = match tss.system_type() {
                1 | 3 => (2 + 4 * u64::from(cpl), Width::B2),
                9 | 11 => (4 + 8 * u64::from(cpl), Width::B4),
                _ => return Err(Fault::InvalidTss(self.tr.selector & !3).into()),
            };
            if slot + word.bytes() + 1 > u64::from(self.tr.limit) {
                return Err(Fault::InvalidTss(self.tr.selector & !3).into());
            }
            let at = self.tr.base.wrapping_add(slot);
            let sp = self.read_supervisor_linear(env, at, word)?;
            let ss = self.read_supervisor_linear(env, at + word.bytes(), Width::B2)? as u16;
            let stack = self.descriptor(env, ss).map_err(|trap| match trap {
                crate::Trap::Fault(Fault::GeneralProtection(code)) => {
                    crate::Trap::Fault(Fault::InvalidTss(code))
                }
                other => other,
            })?;
            if ss & !3 == 0
                || ss & 3 != cpl
                || stack.dpl() != cpl
                || !stack.is_memory()
                || stack.is_code()
                || !stack.rw()
            {
                return Err(Fault::InvalidTss(ss & !3).into());
            }
            if !stack.present() {
                return Err(Fault::StackSegment(ss & !3).into());
            }
            let old_ss = self.seg[seg::SS].selector;
            let old_sp = self.gpr[crate::gpr::SP];
            self.seg[seg::SS] = stack.segment(ss);
            self.seg[seg::CS] = cs;
            self.set_stack_pointer(sp);
            self.push(env, width, u64::from(old_ss))?;
            self.push(env, width, old_sp)?;
        }
        self.push(env, width, u64::from(self.flags))?;
        self.push(env, width, u64::from(old_cs))?;
        self.push(env, width, self.ip)?;
        if let Some(code) = error_code {
            self.push(env, width, u64::from(code))?;
        }
        let trap_gate = hi >> 8 & 1 != 0;
        self.flags &= !(TF | NT | RF | if trap_gate { 0 } else { IF });
        self.enter(cs, u64::from(offset), width);
        Ok(())
    }

    pub(crate) fn interrupt_return(&mut self, env: &mut impl Env, width: Width) -> Exec {
        if self.protected() && self.flags & NT != 0 {
            return unimplemented("IRET to a nested task");
        }
        let offset = self.pop(env, width)?;
        let selector = self.pop(env, width)? as u16;
        let flags = self.pop(env, width)? as u32;
        if self.protected() && flags & VM != 0 {
            return unimplemented("IRET to virtual-8086 mode");
        }
        let old_cpl = self.cpl();
        let writable = self.writable_flags(old_cpl);
        // In IA-32e mode (including compatibility mode), IRET always pops SS:RSP.
        if self.efer & crate::cpu::EFER_LMA != 0 {
            let new_sp = self.pop(env, width)?;
            let new_ss = self.pop(env, width)? as u16;
            let cs = self.check_return_target(env, selector, u16::from(old_cpl))?;
            let level = selector & RPL_MASK;
            if new_ss & SELECTOR_INDEX_MASK != 0 {
                self.check_return_stack(env, new_ss, level)?;
                self.load_segment(env, seg::SS, new_ss)?;
            } else if level == RPL_MASK {
                return Err(Fault::GeneralProtection(0).into());
            } else {
                self.seg[seg::SS] = Segment {
                    selector: new_ss,
                    ..Segment::default()
                };
            }
            self.enter(cs, offset, width);
            self.set_flags(flags, width, writable | RF);
            self.gpr[crate::gpr::SP] = new_sp;
            return Ok(());
        }
        let cs = if self.protected() {
            let target = self.code_descriptor(env, selector)?;
            let level = selector & 3;
            if level < u16::from(self.cpl())
                || target.dpl() > level
                || (!target.conforming() && target.dpl() != level)
            {
                return Err(Fault::GeneralProtection(selector & !3).into());
            }
            target.segment(selector)
        } else {
            self.code_segment(env, selector)?
        };
        if self.protected() && selector & 3 > u16::from(self.cpl()) {
            let sp = self.pop(env, width)?;
            let ss = self.pop(env, width)? as u16;
            if ss & 3 != selector & 3 || self.descriptor(env, ss)?.dpl() != selector & 3 {
                return Err(Fault::GeneralProtection(ss & !3).into());
            }
            self.load_segment(env, seg::SS, ss)?;
            self.set_stack_pointer(sp);
        }
        self.enter(cs, offset, width);
        self.set_flags(flags, width, writable | RF);
        Ok(())
    }

    fn writable_flags(&self, cpl: u8) -> u32 {
        if !self.protected() || cpl == 0 {
            return WRITABLE;
        }
        let iopl = ((self.flags >> 12) & 3) as u8;
        if cpl <= iopl {
            WRITABLE & !(3 << 12)
        } else {
            WRITABLE & !((3 << 12) | IF)
        }
    }

    /// Replaces the low `width` bits of EFLAGS, limited to `writable`.
    pub(crate) fn set_flags(&mut self, value: u32, width: Width, writable: u32) {
        let mask = writable & width.mask() as u32;
        self.flags = self.flags & !mask | value & mask | 2;
    }

    pub(crate) fn pop_flags(&mut self, env: &mut impl Env, width: Width) -> Exec {
        let value = self.pop(env, width)? as u32;
        let writable = self.writable_flags(self.cpl());
        self.set_flags(value, width, writable);
        self.flags &= !RF;
        Ok(())
    }
}

/// Offsets in the state save area, which ends at SMBASE + FFFFh. The general
/// registers, segment selectors and control fields are where a 32-bit Intel
/// processor documents them. Descriptor caches, the table registers and CR4
/// sit in the area the documentation leaves reserved, in this model's own
/// layout: a handler has no business there.
mod save {
    use super::{Env, Width};

    pub const GDTR_UPPER_BASE: u64 = 0xfdd0;
    pub const LDTR_UPPER_BASE: u64 = 0xfdd4;
    pub const IDTR_UPPER_BASE: u64 = 0xfdd8;
    pub const HIDDEN_SEGMENTS: u64 = 0xfe00;
    pub const CR4_EM64T: u64 = 0xfe40;
    pub const GDTR: u64 = 0xfe48;
    pub const IDTR: u64 = 0xfe50;
    pub const CR4: u64 = 0xfe58;
    pub const EFER: u64 = 0xfe5c;
    pub const GDTR_BASE_EM64T: u64 = 0xfe8c;
    pub const IDTR_BASE_EM64T: u64 = 0xfe94;
    pub const LDTR_BASE_EM64T: u64 = 0xfe9c;
    pub const CS_BASE: u64 = 0xfee4;
    pub const IEDBASE: u64 = 0xfeec;

    pub const SEG_FLAG_BIG: u64 = 1;
    pub const SEG_FLAG_LONG: u64 = 2;

    pub fn lo_u32(value: u64) -> u32 {
        let [b0, b1, b2, b3, ..] = value.to_le_bytes();
        u32::from_le_bytes([b0, b1, b2, b3])
    }

    pub fn hi_u32(value: u64) -> u32 {
        let [_, _, _, _, b4, b5, b6, b7] = value.to_le_bytes();
        u32::from_le_bytes([b4, b5, b6, b7])
    }

    pub fn join_u64(lo: u32, hi: u32) -> u64 {
        let [l0, l1, l2, l3] = lo.to_le_bytes();
        let [h0, h1, h2, h3] = hi.to_le_bytes();
        u64::from_le_bytes([l0, l1, l2, l3, h0, h1, h2, h3])
    }

    pub fn read_u32(env: &mut impl Env, addr: u64) -> u32 {
        lo_u32(env.mem_read(addr, Width::B4))
    }

    pub fn read_u16(env: &mut impl Env, addr: u64) -> u16 {
        let [b0, b1, ..] = env.mem_read(addr, Width::B4).to_le_bytes();
        u16::from_le_bytes([b0, b1])
    }
    pub const SMBASE: u64 = 0xfef8;
    pub const REVISION: u64 = 0xfefc;
    pub const IO_RESTART: u64 = 0xff00;
    pub const AUTO_HALT_RESTART: u64 = 0xff02;
    pub const IO_EDI: u64 = 0xff04;
    pub const IO_ECX: u64 = 0xff08;
    pub const IO_ESI: u64 = 0xff0c;
    pub const IO_EIP: u64 = 0xff10;
    pub const GPR_EM64T: u64 = 0xff1c;
    pub const SELECTORS: u64 = 0xffa8;
    pub const LDTR_SEL: u64 = 0xffc0;
    pub const TR_SEL: u64 = 0xffc4;
    pub const DR7_EM64T: u64 = 0xffc8;
    pub const DR6_EM64T: u64 = 0xffd0;
    pub const RIP_EM64T: u64 = 0xffd8;
    pub const EFER_EM64T: u64 = 0xffe0;
    pub const RFLAGS_EM64T: u64 = 0xffe8;
    pub const CR3_EM64T: u64 = 0xfff0;
    pub const CR0_EM64T: u64 = 0xfff8;
    pub const DR7: u64 = 0xffc8;
    pub const DR6: u64 = 0xffcc;
    pub const GENERAL: u64 = 0xffd0;
    pub const EIP: u64 = 0xfff0;
    pub const EFLAGS: u64 = 0xfff4;
    pub const CR3: u64 = 0xfff8;
    pub const CR0: u64 = 0xfffc;
}

/// Intel 64 SMM save-state GPR order starting at `SMBASE + 0xff1c`:
/// `R15..=R8, RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI`.
const INTEL_EM64T_GPR_ORDER: [usize; 16] = [15, 14, 13, 12, 11, 10, 9, 8, 0, 1, 2, 3, 4, 5, 6, 7];

/// Revision 2 of the legacy 32-bit save map (P6 / Pentium M / Yonah), with
/// I/O restart (bit 16) and SMBASE relocation (bit 17).
const SMM_REVISION_LEGACY: u64 = 0x0003_0002;
const SMM_REVISION_EM64T100: u64 = 0x0003_0100;
const SMM_REVISION_EM64T101: u64 = 0x0003_0101;

impl Cpu {
    /// Takes a system management interrupt: saves the processor state below
    /// SMBASE + 10000h and starts the handler at SMBASE + 8000h in a flat
    /// 16-bit environment. A halted processor is woken for the duration.
    pub fn enter_smm(&mut self, env: &mut impl Env) {
        self.flush_tlb();
        let base = self.smbase;
        match self.smm_format {
            crate::SmmFormat::Amd64 => {
                // AMD64 APM Vol 2 Table 10-1 SMM State-Save Area (SMBASE + 0xfe00..0xffff).
                for (index, segment) in self.seg.iter().enumerate() {
                    let off = base + 0xfe00 + 16 * index as u64;
                    let base_type: u16 = if index == seg::CS { 0x009b } else { 0x0093 };
                    let attrib: u16 = base_type
                        | if segment.big { 1 << 14 } else { 0 }
                        | if segment.long { 1 << 13 } else { 0 };
                    env.mem_write(off, Width::B2, segment.selector.into());
                    env.mem_write(off + 2, Width::B2, attrib.into());
                    env.mem_write(off + 4, Width::B4, segment.limit.into());
                    env.mem_write(off + 8, Width::B8, segment.base);
                }
                // GDTR (+0xfe60), LDTR (+0xfe70), IDTR (+0xfe80), TR (+0xfe90).
                env.mem_write(base + 0xfe64, Width::B2, self.gdtr.limit.into());
                env.mem_write(base + 0xfe68, Width::B8, self.gdtr.base);
                env.mem_write(base + 0xfe70, Width::B2, self.ldtr.selector.into());
                env.mem_write(base + 0xfe72, Width::B2, 0x0082);
                env.mem_write(base + 0xfe74, Width::B4, self.ldtr.limit.into());
                env.mem_write(base + 0xfe78, Width::B8, self.ldtr.base);
                env.mem_write(base + 0xfe84, Width::B2, self.idtr.limit.into());
                env.mem_write(base + 0xfe88, Width::B8, self.idtr.base);
                env.mem_write(base + 0xfe90, Width::B2, self.tr.selector.into());
                env.mem_write(base + 0xfe92, Width::B2, 0x008b);
                env.mem_write(base + 0xfe94, Width::B4, self.tr.limit.into());
                env.mem_write(base + 0xfe98, Width::B8, self.tr.base);
                env.mem_write(base + 0xfec8, Width::B1, 0); // IO_RESTART
                env.mem_write(base + 0xfec9, Width::B1, self.halted.into()); // AUTO_HALT_RESTART
                env.mem_write(base + 0xfed0, Width::B8, self.efer);
                env.mem_write(base + 0xfefc, Width::B4, 0x0003_0064); // AMD64 SMM Revision ID
                env.mem_write(base + 0xff00, Width::B4, base);
                env.mem_write(base + 0xff48, Width::B8, self.cr4);
                env.mem_write(base + 0xff50, Width::B8, self.cr3);
                env.mem_write(base + 0xff58, Width::B8, self.cr0);
                env.mem_write(base + 0xff60, Width::B8, self.dr[7]);
                env.mem_write(base + 0xff68, Width::B8, self.dr[6]);
                env.mem_write(base + 0xff70, Width::B8, self.flags.into());
                env.mem_write(base + 0xff78, Width::B8, self.ip);
                for (index, value) in self.gpr.iter().enumerate() {
                    env.mem_write(base + 0xfff8 - 8 * index as u64, Width::B8, *value);
                }
            }
            crate::SmmFormat::Intel | crate::SmmFormat::IntelEm64t101 => {
                let use_em64t = self.smm_format == crate::SmmFormat::IntelEm64t101
                    || self.efer & crate::cpu::EFER_LME != 0;
                // Keep hidden descriptor/upper-base state outside guest SMRAM so
                // reserved regions (such as `0xfe60..0xfe84`) stay untouched.
                self.smm_upper = Some(crate::cpu::SmmUpper {
                    seg: self.seg,
                    gdtr: self.gdtr,
                    idtr: self.idtr,
                    cr3_hi: save::hi_u32(self.cr3),
                    ldtr: self.ldtr,
                    tr: self.tr,
                });
                let (io_edi, io_ecx, io_esi, io_eip) = match self.last_io {
                    Some(io) => (io.edi, io.ecx, io.esi, io.ip),
                    None => (0, 0, 0, 0),
                };
                env.mem_write(base + save::IO_EDI, Width::B4, io_edi);
                env.mem_write(base + save::IO_ECX, Width::B4, io_ecx);
                env.mem_write(base + save::IO_ESI, Width::B4, io_esi);
                env.mem_write(base + save::IO_EIP, Width::B4, io_eip);
                env.mem_write(base + save::IO_RESTART, Width::B2, 0);
                env.mem_write(
                    base + save::AUTO_HALT_RESTART,
                    Width::B2,
                    self.halted.into(),
                );
                env.mem_write(base + save::SMBASE, Width::B4, base);
                if self.smm_format == crate::SmmFormat::IntelEm64t101 {
                    env.mem_write(base + save::IEDBASE, Width::B4, self.iedbase.into());
                }
                let revision = if self.smm_format == crate::SmmFormat::IntelEm64t101 {
                    SMM_REVISION_EM64T101
                } else if use_em64t {
                    SMM_REVISION_EM64T100
                } else {
                    SMM_REVISION_LEGACY
                };
                env.mem_write(base + save::REVISION, Width::B4, revision);
                if use_em64t {
                    // Intel 64 SMM State-Save Area (EM64T rev 30100/30101).
                    env.mem_write(
                        base + save::GDTR_UPPER_BASE,
                        Width::B4,
                        u64::from(save::hi_u32(self.gdtr.base)),
                    );
                    env.mem_write(
                        base + save::LDTR_UPPER_BASE,
                        Width::B4,
                        u64::from(save::hi_u32(self.ldtr.base)),
                    );
                    env.mem_write(
                        base + save::IDTR_UPPER_BASE,
                        Width::B4,
                        u64::from(save::hi_u32(self.idtr.base)),
                    );
                    env.mem_write(base + save::CR4_EM64T, Width::B4, self.cr4);
                    env.mem_write(
                        base + save::GDTR_BASE_EM64T,
                        Width::B4,
                        u64::from(save::lo_u32(self.gdtr.base)),
                    );
                    env.mem_write(
                        base + save::IDTR_BASE_EM64T,
                        Width::B4,
                        u64::from(save::lo_u32(self.idtr.base)),
                    );
                    env.mem_write(
                        base + save::LDTR_BASE_EM64T,
                        Width::B4,
                        u64::from(save::lo_u32(self.ldtr.base)),
                    );
                    env.mem_write(
                        base + save::CS_BASE,
                        Width::B4,
                        u64::from(save::lo_u32(self.seg[seg::CS].base)),
                    );
                    for (slot, &reg) in INTEL_EM64T_GPR_ORDER.iter().enumerate() {
                        env.mem_write(
                            base + save::GPR_EM64T + 8 * slot as u64,
                            Width::B8,
                            self.gpr[reg],
                        );
                    }
                    for (index, segment) in self.seg.iter().enumerate() {
                        env.mem_write(
                            base + save::SELECTORS + 4 * index as u64,
                            Width::B4,
                            segment.selector.into(),
                        );
                    }
                    env.mem_write(base + save::LDTR_SEL, Width::B4, self.ldtr.selector.into());
                    env.mem_write(base + save::TR_SEL, Width::B4, self.tr.selector.into());
                    env.mem_write(base + save::DR7_EM64T, Width::B8, self.dr[7]);
                    env.mem_write(base + save::DR6_EM64T, Width::B8, self.dr[6]);
                    env.mem_write(base + save::RIP_EM64T, Width::B8, self.ip);
                    env.mem_write(base + save::EFER_EM64T, Width::B8, self.efer);
                    env.mem_write(base + save::RFLAGS_EM64T, Width::B8, self.flags.into());
                    env.mem_write(base + save::CR3_EM64T, Width::B8, self.cr3);
                    env.mem_write(base + save::CR0_EM64T, Width::B8, self.cr0);
                } else {
                    for (index, segment) in self.seg.iter().enumerate() {
                        let idx = u64::try_from(index).unwrap_or(0);
                        let hidden = save::HIDDEN_SEGMENTS + 12 * idx;
                        env.mem_write(
                            base + hidden,
                            Width::B4,
                            u64::from(save::lo_u32(segment.base)),
                        );
                        env.mem_write(base + hidden + 4, Width::B4, segment.limit.into());
                        let flags_bits = if segment.big { save::SEG_FLAG_BIG } else { 0 }
                            | if segment.long { save::SEG_FLAG_LONG } else { 0 };
                        env.mem_write(base + hidden + 8, Width::B4, flags_bits);
                        env.mem_write(
                            base + save::SELECTORS + 4 * idx,
                            Width::B4,
                            segment.selector.into(),
                        );
                    }
                    env.mem_write(
                        base + save::GDTR,
                        Width::B4,
                        u64::from(save::lo_u32(self.gdtr.base)),
                    );
                    env.mem_write(base + save::GDTR + 4, Width::B4, self.gdtr.limit.into());
                    env.mem_write(
                        base + save::IDTR,
                        Width::B4,
                        u64::from(save::lo_u32(self.idtr.base)),
                    );
                    env.mem_write(base + save::IDTR + 4, Width::B4, self.idtr.limit.into());
                    env.mem_write(base + save::CR4, Width::B4, self.cr4);
                    env.mem_write(base + save::EFER, Width::B4, self.efer);
                    env.mem_write(base + save::DR7, Width::B4, self.dr[7]);
                    env.mem_write(base + save::DR6, Width::B4, self.dr[6]);
                    for (index, value) in self.gpr[..8].iter().enumerate() {
                        env.mem_write(base + save::GENERAL + 4 * index as u64, Width::B4, *value);
                    }
                    env.mem_write(base + save::EIP, Width::B4, self.ip);
                    env.mem_write(base + save::EFLAGS, Width::B4, self.flags.into());
                    env.mem_write(base + save::CR3, Width::B4, self.cr3);
                    env.mem_write(base + save::CR0, Width::B4, self.cr0);
                }
            }
        }

        let flat = Segment {
            limit: 0xffff_ffff,
            ..Segment::default()
        };
        self.seg = [flat; 6];
        self.seg[seg::CS] = Segment {
            selector: (base >> 4) as u16,
            base,
            ..flat
        };
        self.ip = 0x8000;
        self.flags = 2;
        // Protection, emulation, task-switched and paging off.
        self.cr0 &= !0x8000_000d;
        self.cr4 = 0;
        self.efer &= !crate::cpu::EFER_LMA;
        self.dr[7] = 0x400;
        self.halted = false;
        self.interrupt_shadow = false;
        self.smm = true;
        env.cr0_written(self.cr0);
    }

    /// RSM: back to what the SMI interrupted, from the state save area as
    /// the handler left it. That includes a new SMBASE.
    pub(crate) fn resume_from_smm(&mut self, env: &mut impl Env) -> Exec {
        if !self.smm {
            return Err(Fault::InvalidOpcode.into());
        }
        let base = self.smbase;
        if self.smm_format == crate::SmmFormat::Amd64 {
            for (index, seg) in self.seg.iter_mut().enumerate() {
                let off = base + 0xfe00 + 16 * index as u64;
                let selector = env.mem_read(off, Width::B2) as u16;
                let attrib = env.mem_read(off + 2, Width::B2) as u16;
                let limit = env.mem_read(off + 4, Width::B4) as u32;
                let seg_base = env.mem_read(off + 8, Width::B8);
                *seg = Segment {
                    selector,
                    base: seg_base,
                    limit,
                    big: attrib & (1 << 14) != 0,
                    long: attrib & (1 << 13) != 0,
                };
            }
            self.gdtr = crate::Table {
                base: env.mem_read(base + 0xfe68, Width::B8),
                limit: env.mem_read(base + 0xfe64, Width::B2) as u16,
            };
            self.ldtr = Segment {
                selector: env.mem_read(base + 0xfe70, Width::B2) as u16,
                base: env.mem_read(base + 0xfe78, Width::B8),
                limit: env.mem_read(base + 0xfe74, Width::B4) as u32,
                big: false,
                long: false,
            };
            self.idtr = crate::Table {
                base: env.mem_read(base + 0xfe88, Width::B8),
                limit: env.mem_read(base + 0xfe84, Width::B2) as u16,
            };
            self.tr = Segment {
                selector: env.mem_read(base + 0xfe90, Width::B2) as u16,
                base: env.mem_read(base + 0xfe98, Width::B8),
                limit: env.mem_read(base + 0xfe94, Width::B4) as u32,
                big: false,
                long: false,
            };
            self.halted = env.mem_read(base + 0xfec9, Width::B1) & 1 != 0;
            self.efer = env.mem_read(base + 0xfed0, Width::B8);
            self.smbase = env.mem_read(base + 0xff00, Width::B4);
            self.cr4 = env.mem_read(base + 0xff48, Width::B8);
            self.cr3 = env.mem_read(base + 0xff50, Width::B8);
            self.cr0 = env.mem_read(base + 0xff58, Width::B8);
            self.dr[7] = env.mem_read(base + 0xff60, Width::B8);
            self.dr[6] = env.mem_read(base + 0xff68, Width::B8);
            self.flags = env.mem_read(base + 0xff70, Width::B8) as u32 | 2;
            self.ip = env.mem_read(base + 0xff78, Width::B8);
            for (index, reg) in self.gpr.iter_mut().enumerate() {
                *reg = env.mem_read(base + 0xfff8 - 8 * index as u64, Width::B8);
            }
            if self.cr0 & crate::cpu::CR0_PG != 0 && self.efer & crate::cpu::EFER_LME != 0 {
                self.efer |= crate::cpu::EFER_LMA;
            } else {
                self.efer &= !crate::cpu::EFER_LMA;
            }
            self.smm = false;
            self.flush_tlb();
            env.cr0_written(self.cr0);
            return Ok(());
        }
        let revision = env.mem_read(base + save::REVISION, Width::B4);
        let use_em64t = matches!(revision, SMM_REVISION_EM64T100 | SMM_REVISION_EM64T101);
        let upper = self.smm_upper.take();
        if use_em64t {
            for (slot, &reg) in INTEL_EM64T_GPR_ORDER.iter().enumerate() {
                self.gpr[reg] = env.mem_read(base + save::GPR_EM64T + 8 * slot as u64, Width::B8);
            }
            if let Some(upper) = upper {
                self.seg = upper.seg;
                self.gdtr = upper.gdtr;
                self.idtr = upper.idtr;
                self.ldtr = upper.ldtr;
                self.tr = upper.tr;
            }
            for (index, seg) in self.seg.iter_mut().enumerate() {
                let idx = u64::try_from(index).unwrap_or(0);
                seg.selector = save::read_u16(env, base + save::SELECTORS + 4 * idx);
                if index == seg::CS {
                    let cs_lo = save::read_u32(env, base + save::CS_BASE);
                    let cs_hi = upper.map_or(0, |u| save::hi_u32(u.seg[index].base));
                    seg.base = save::join_u64(cs_lo, cs_hi);
                }
            }
            self.gdtr.base = save::join_u64(
                save::read_u32(env, base + save::GDTR_BASE_EM64T),
                save::read_u32(env, base + save::GDTR_UPPER_BASE),
            );
            self.idtr.base = save::join_u64(
                save::read_u32(env, base + save::IDTR_BASE_EM64T),
                save::read_u32(env, base + save::IDTR_UPPER_BASE),
            );
            self.ldtr.selector = save::read_u16(env, base + save::LDTR_SEL);
            self.ldtr.base = save::join_u64(
                save::read_u32(env, base + save::LDTR_BASE_EM64T),
                save::read_u32(env, base + save::LDTR_UPPER_BASE),
            );
            self.tr.selector = save::read_u16(env, base + save::TR_SEL);
            self.cr4 = env.mem_read(base + save::CR4_EM64T, Width::B4);
            self.efer = env.mem_read(base + save::EFER_EM64T, Width::B8);
            self.cr3 = env.mem_read(base + save::CR3_EM64T, Width::B8);
            self.cr0 = env.mem_read(base + save::CR0_EM64T, Width::B8);
            self.dr[7] = env.mem_read(base + save::DR7_EM64T, Width::B8);
            self.dr[6] = env.mem_read(base + save::DR6_EM64T, Width::B8);
            self.flags = env.mem_read(base + save::RFLAGS_EM64T, Width::B8) as u32 | 2;
            let eip = env.mem_read(base + save::RIP_EM64T, Width::B8);
            let io_eip = env.mem_read(base + save::IO_EIP, Width::B4);
            self.ip = if env.mem_read(base + save::IO_RESTART, Width::B2) == 0xff {
                io_eip
            } else {
                eip
            };
        } else {
            for (index, reg) in self.gpr[..8].iter_mut().enumerate() {
                *reg = env.mem_read(
                    base + save::GENERAL + 4 * u64::try_from(index).unwrap_or(0),
                    Width::B4,
                );
            }
            for (index, seg) in self.seg.iter_mut().enumerate() {
                let idx = u64::try_from(index).unwrap_or(0);
                let hidden = save::HIDDEN_SEGMENTS + 12 * idx;
                let flags_bits = env.mem_read(base + hidden + 8, Width::B4);
                *seg = Segment {
                    selector: save::read_u16(env, base + save::SELECTORS + 4 * idx),
                    base: save::join_u64(
                        save::read_u32(env, base + hidden),
                        upper.map_or(0, |u| save::hi_u32(u.seg[index].base)),
                    ),
                    limit: save::read_u32(env, base + hidden + 4),
                    big: flags_bits & save::SEG_FLAG_BIG != 0,
                    long: flags_bits & save::SEG_FLAG_LONG != 0,
                };
            }
            self.gdtr = crate::Table {
                base: save::join_u64(
                    save::read_u32(env, base + save::GDTR),
                    upper.map_or(0, |u| save::hi_u32(u.gdtr.base)),
                ),
                limit: save::read_u16(env, base + save::GDTR + 4),
            };
            self.idtr = crate::Table {
                base: save::join_u64(
                    save::read_u32(env, base + save::IDTR),
                    upper.map_or(0, |u| save::hi_u32(u.idtr.base)),
                ),
                limit: save::read_u16(env, base + save::IDTR + 4),
            };
            self.cr4 = env.mem_read(base + save::CR4, Width::B4);
            self.efer = env.mem_read(base + save::EFER, Width::B4);
            self.dr[7] = env.mem_read(base + save::DR7, Width::B4);
            self.dr[6] = env.mem_read(base + save::DR6, Width::B4);
            let eip = env.mem_read(base + save::EIP, Width::B4);
            let io_eip = env.mem_read(base + save::IO_EIP, Width::B4);
            self.flags = env.mem_read(base + save::EFLAGS, Width::B4) as u32 | 2;
            self.cr3 = save::join_u64(
                save::read_u32(env, base + save::CR3),
                upper.map_or(0, |u| u.cr3_hi),
            );
            self.cr0 = env.mem_read(base + save::CR0, Width::B4);
            self.ip = if env.mem_read(base + save::IO_RESTART, Width::B2) == 0xff {
                io_eip
            } else {
                eip
            };
            if let Some(upper) = upper {
                self.ldtr = upper.ldtr;
                self.tr = upper.tr;
            }
        }
        self.smbase = env.mem_read(base + save::SMBASE, Width::B4);
        if self.smm_format == crate::SmmFormat::IntelEm64t101 {
            self.iedbase = env.mem_read(base + save::IEDBASE, Width::B4) as u32;
        }
        if self.cr0 & crate::cpu::CR0_PG != 0 && self.efer & crate::cpu::EFER_LME != 0 {
            self.efer |= crate::cpu::EFER_LMA;
        } else {
            self.efer &= !crate::cpu::EFER_LMA;
        }
        self.halted = env.mem_read(base + save::AUTO_HALT_RESTART, Width::B2) & 1 != 0;
        self.smm = false;
        self.flush_tlb();
        env.cr0_written(self.cr0);
        Ok(())
    }
}
