//! System management mode: SMI entry, RSM and the state save area.
//!
//! The processor saves its state below SMBASE + 10000h and RSM loads it back
//! as the handler left it. Each vendor has its own layout, and Intel's
//! depends on whether the processor has 64-bit registers to save.

use femu_bus::Width;

use crate::cpu::{
    CR0_PG, Cpu, EFER_LMA, EFER_LME, Env, Exec, Fault, Segment, SmmFormat, SmmHidden, Table,
};
use crate::{gpr, seg};

/// The state save area. Offsets are relative to SMBASE.
struct SaveArea<'a, E> {
    env: &'a mut E,
    base: u64,
}

impl<E: Env> SaveArea<'_, E> {
    /// Stores the low `width` bytes of `value`.
    fn put(&mut self, offset: u64, width: Width, value: impl Into<u64>) {
        let value = value.into() & width.mask();
        self.env.mem_write(self.base + offset, width, value);
    }

    fn get(&mut self, offset: u64, width: Width) -> u64 {
        self.env.mem_read(self.base + offset, width)
    }

    fn get_u16(&mut self, offset: u64) -> u16 {
        self.get(offset, Width::B2) as u16
    }

    fn get_u32(&mut self, offset: u64) -> u32 {
        self.get(offset, Width::B4) as u32
    }

    /// Stores a 64-bit value whose halves have separate slots.
    fn put_halves(&mut self, (low, high): (u64, u64), value: u64) {
        self.put(low, Width::B4, value);
        self.put(high, Width::B4, value >> 32);
    }

    fn get_halves(&mut self, (low, high): (u64, u64)) -> u64 {
        self.get(low, Width::B4) | self.get(high, Width::B4) << 32
    }
}

/// `value` with its low half replaced by what the save area holds.
fn with_low_half(value: u64, low: u32) -> u64 {
    value & !0xffff_ffff | u64::from(low)
}

/// Where an Intel layout keeps the state of the I/O instruction that an SMI
/// followed, for the handler to restart.
struct IoSlots {
    width: Width,
    rdi: u64,
    rip: u64,
    rcx: u64,
    rsi: u64,
}

/// What the Intel layouts have in common.
mod intel {
    pub const IEDBASE: u64 = 0xfeec;
    pub const SMBASE: u64 = 0xfef8;
    pub const REVISION: u64 = 0xfefc;
    pub const IO_RESTART: u64 = 0xff00;
    pub const AUTO_HALT_RESTART: u64 = 0xff02;
    pub const SELECTORS: u64 = 0xffa8;

    /// The handler writes this to `IO_RESTART` to run the I/O instruction
    /// again.
    pub const RESTART_IO: u16 = 0xff;

    /// I/O restart (bit 16) and SMBASE relocation (bit 17), map revision 2.
    pub const REVISION_LEGACY: u32 = 0x0003_0002;
    pub const REVISION_EM64T100: u32 = 0x0003_0100;
    pub const REVISION_EM64T101: u32 = 0x0003_0101;
}

/// The Intel 32-bit layout (P6, Pentium M, Yonah). The general registers,
/// selectors and control fields are where the SDM documents them. Descriptor
/// caches, the table registers and CR4 sit in the area the SDM leaves
/// reserved, in this model's own layout: a handler has no business there.
mod legacy {
    use super::{IoSlots, Width};

    pub const HIDDEN_SEGMENTS: u64 = 0xfe00;
    pub const GDTR: u64 = 0xfe48;
    pub const IDTR: u64 = 0xfe50;
    pub const CR4: u64 = 0xfe58;
    pub const EFER: u64 = 0xfe5c;
    pub const IO: IoSlots = IoSlots {
        width: Width::B4,
        rdi: 0xff04,
        rcx: 0xff08,
        rsi: 0xff0c,
        rip: 0xff10,
    };
    pub const DR7: u64 = 0xffc8;
    pub const DR6: u64 = 0xffcc;
    pub const GPRS: u64 = 0xffd0;
    pub const EIP: u64 = 0xfff0;
    pub const EFLAGS: u64 = 0xfff4;
    pub const CR3: u64 = 0xfff8;
    pub const CR0: u64 = 0xfffc;

    pub const SEG_BIG: u32 = 1;
    pub const SEG_LONG: u32 = 2;
}

/// The Intel 64 layout, revisions 30100h and 30101h.
mod em64t {
    use super::{IoSlots, Width};

    /// Low and high halves.
    pub const GDTR_BASE: (u64, u64) = (0xfe8c, 0xfdd0);
    pub const LDTR_BASE: (u64, u64) = (0xfe9c, 0xfdd4);
    pub const IDTR_BASE: (u64, u64) = (0xfe94, 0xfdd8);
    pub const IO: IoSlots = IoSlots {
        width: Width::B8,
        rdi: 0xfde0,
        rip: 0xfde8,
        rcx: 0xfdf0,
        rsi: 0xfdf8,
    };
    pub const CR4: u64 = 0xfe40;
    pub const CS_BASE: u64 = 0xfee4;
    /// R15 down to R8, then the others in encoding order.
    pub const GPRS: u64 = 0xff1c;
    pub const GPR_ORDER: [usize; 16] = [15, 14, 13, 12, 11, 10, 9, 8, 0, 1, 2, 3, 4, 5, 6, 7];
    pub const IO_MEM_ADDR: u64 = 0xff9c;
    pub const IO_MISC_INFO: u64 = 0xffa4;
    pub const LDTR_SELECTOR: u64 = 0xffc0;
    pub const TR_SELECTOR: u64 = 0xffc4;
    pub const DR7: u64 = 0xffc8;
    pub const DR6: u64 = 0xffd0;
    pub const RIP: u64 = 0xffd8;
    pub const EFER: u64 = 0xffe0;
    pub const RFLAGS: u64 = 0xffe8;
    pub const CR3: u64 = 0xfff0;
    pub const CR0: u64 = 0xfff8;
}

/// The AMD64 layout (APM Vol. 2 Table 10-1).
mod amd64 {
    /// 16 bytes each: selector, attributes, limit and base.
    pub const SEGMENTS: u64 = 0xfe00;
    pub const GDTR: u64 = 0xfe60;
    pub const LDTR: u64 = 0xfe70;
    pub const IDTR: u64 = 0xfe80;
    pub const TR: u64 = 0xfe90;
    pub const IO_RESTART: u64 = 0xfec8;
    pub const AUTO_HALT_RESTART: u64 = 0xfec9;
    pub const EFER: u64 = 0xfed0;
    pub const REVISION: u64 = 0xfefc;
    pub const SMBASE: u64 = 0xff00;
    pub const CR4: u64 = 0xff48;
    pub const CR3: u64 = 0xff50;
    pub const CR0: u64 = 0xff58;
    pub const DR7: u64 = 0xff60;
    pub const DR6: u64 = 0xff68;
    pub const RFLAGS: u64 = 0xff70;
    pub const RIP: u64 = 0xff78;
    /// RAX; the others follow downwards in encoding order.
    pub const RAX: u64 = 0xfff8;

    pub const REVISION_ID: u32 = 0x0003_0064;
    pub const ATTR_CODE: u16 = 0x009b;
    pub const ATTR_DATA: u16 = 0x0093;
    pub const ATTR_LDT: u16 = 0x0082;
    pub const ATTR_TSS: u16 = 0x008b;
    pub const ATTR_LONG: u16 = 1 << 13;
    pub const ATTR_BIG: u16 = 1 << 14;
}

impl Cpu {
    /// Takes a system management interrupt: saves the processor state below
    /// SMBASE + 10000h and starts the handler at SMBASE + 8000h in a flat
    /// 16-bit environment. A halted processor is woken for the duration.
    pub fn enter_smm(&mut self, env: &mut impl Env) {
        self.flush_tlb();
        let base = self.smbase;
        let mut area = SaveArea { env, base };
        match self.smm_format {
            SmmFormat::Amd64 => self.save_amd64(&mut area),
            SmmFormat::Intel if self.efer & EFER_LME == 0 => {
                self.save_intel(&mut area, intel::REVISION_LEGACY, &legacy::IO);
                self.save_legacy(&mut area);
            }
            SmmFormat::Intel => {
                self.save_intel(&mut area, intel::REVISION_EM64T100, &em64t::IO);
                self.save_em64t(&mut area);
            }
            SmmFormat::IntelEm64t101 => {
                self.save_intel(&mut area, intel::REVISION_EM64T101, &em64t::IO);
                self.save_em64t(&mut area);
                area.put(intel::IEDBASE, Width::B4, self.iedbase);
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
        self.efer &= !EFER_LMA;
        self.dr[7] = 0x400;
        self.halted = false;
        self.monitor = None;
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
        let mut area = SaveArea { env, base };
        match self.smm_format {
            SmmFormat::Amd64 => self.load_amd64(&mut area),
            SmmFormat::Intel | SmmFormat::IntelEm64t101 => self.load_intel(&mut area),
        }
        if self.cr0 & CR0_PG != 0 && self.efer & EFER_LME != 0 {
            self.efer |= EFER_LMA;
        } else {
            self.efer &= !EFER_LMA;
        }
        self.smm = false;
        self.flush_tlb();
        env.cr0_written(self.cr0);
        Ok(())
    }

    fn save_intel<E: Env>(&mut self, area: &mut SaveArea<E>, revision: u32, slots: &IoSlots) {
        self.smm_hidden = Some(SmmHidden {
            seg: self.seg,
            gdtr: self.gdtr,
            idtr: self.idtr,
            ldtr: self.ldtr,
            tr: self.tr,
            cr3: self.cr3,
        });
        let io = self.last_io.unwrap_or_default();
        area.put(slots.rdi, slots.width, io.rdi);
        area.put(slots.rip, slots.width, io.rip);
        area.put(slots.rcx, slots.width, io.rcx);
        area.put(slots.rsi, slots.width, io.rsi);
        area.put(intel::IO_RESTART, Width::B2, 0u32);
        area.put(intel::AUTO_HALT_RESTART, Width::B2, self.in_hlt());
        area.put(intel::SMBASE, Width::B4, area.base);
        area.put(intel::REVISION, Width::B4, revision);
        for (offset, segment) in (intel::SELECTORS..).step_by(4).zip(&self.seg) {
            area.put(offset, Width::B4, segment.selector);
        }
    }

    fn load_intel<E: Env>(&mut self, area: &mut SaveArea<E>) {
        // State the save area has no slot for, or only the low half.
        if let Some(hidden) = self.smm_hidden.take() {
            self.seg = hidden.seg;
            self.gdtr = hidden.gdtr;
            self.idtr = hidden.idtr;
            self.ldtr = hidden.ldtr;
            self.tr = hidden.tr;
            self.cr3 = hidden.cr3;
        }
        for (offset, segment) in (intel::SELECTORS..).step_by(4).zip(&mut self.seg) {
            segment.selector = area.get_u16(offset);
        }
        let slots = match area.get_u32(intel::REVISION) {
            intel::REVISION_EM64T100 | intel::REVISION_EM64T101 => {
                self.load_em64t(area);
                em64t::IO
            }
            _ => {
                self.load_legacy(area);
                legacy::IO
            }
        };
        if area.get_u16(intel::IO_RESTART) == intel::RESTART_IO {
            self.ip = area.get(slots.rip, slots.width);
            self.gpr[gpr::DI] = area.get(slots.rdi, slots.width);
            self.gpr[gpr::CX] = area.get(slots.rcx, slots.width);
            self.gpr[gpr::SI] = area.get(slots.rsi, slots.width);
        }
        self.halted = area.get(intel::AUTO_HALT_RESTART, Width::B2) & 1 != 0;
        self.smbase = area.get(intel::SMBASE, Width::B4);
        if self.smm_format == SmmFormat::IntelEm64t101 {
            self.iedbase = area.get_u32(intel::IEDBASE);
        }
    }

    fn save_legacy<E: Env>(&self, area: &mut SaveArea<E>) {
        for (offset, segment) in (legacy::HIDDEN_SEGMENTS..).step_by(12).zip(&self.seg) {
            let flags = if segment.big { legacy::SEG_BIG } else { 0 }
                | if segment.long { legacy::SEG_LONG } else { 0 };
            area.put(offset, Width::B4, segment.base);
            area.put(offset + 4, Width::B4, segment.limit);
            area.put(offset + 8, Width::B4, flags);
        }
        for (offset, table) in [(legacy::GDTR, self.gdtr), (legacy::IDTR, self.idtr)] {
            area.put(offset, Width::B4, table.base);
            area.put(offset + 4, Width::B4, table.limit);
        }
        for (offset, value) in (legacy::GPRS..).step_by(4).zip(&self.gpr[..8]) {
            area.put(offset, Width::B4, *value);
        }
        area.put(legacy::CR4, Width::B4, self.cr4);
        area.put(legacy::EFER, Width::B4, self.efer);
        area.put(legacy::DR7, Width::B4, self.dr[7]);
        area.put(legacy::DR6, Width::B4, self.dr[6]);
        area.put(legacy::EIP, Width::B4, self.ip);
        area.put(legacy::EFLAGS, Width::B4, self.flags);
        area.put(legacy::CR3, Width::B4, self.cr3);
        area.put(legacy::CR0, Width::B4, self.cr0);
    }

    fn load_legacy<E: Env>(&mut self, area: &mut SaveArea<E>) {
        for (offset, segment) in (legacy::HIDDEN_SEGMENTS..).step_by(12).zip(&mut self.seg) {
            segment.base = with_low_half(segment.base, area.get_u32(offset));
            segment.limit = area.get_u32(offset + 4);
            let flags = area.get_u32(offset + 8);
            segment.big = flags & legacy::SEG_BIG != 0;
            segment.long = flags & legacy::SEG_LONG != 0;
        }
        for (offset, table) in [
            (legacy::GDTR, &mut self.gdtr),
            (legacy::IDTR, &mut self.idtr),
        ] {
            table.base = with_low_half(table.base, area.get_u32(offset));
            table.limit = area.get_u16(offset + 4);
        }
        for (offset, reg) in (legacy::GPRS..).step_by(4).zip(&mut self.gpr[..8]) {
            *reg = area.get(offset, Width::B4);
        }
        self.cr4 = area.get(legacy::CR4, Width::B4);
        self.efer = area.get(legacy::EFER, Width::B4);
        self.dr[7] = area.get(legacy::DR7, Width::B4);
        self.dr[6] = area.get(legacy::DR6, Width::B4);
        self.ip = area.get(legacy::EIP, Width::B4);
        self.flags = area.get_u32(legacy::EFLAGS) | 2;
        self.cr3 = with_low_half(self.cr3, area.get_u32(legacy::CR3));
        self.cr0 = area.get(legacy::CR0, Width::B4);
    }

    fn save_em64t<E: Env>(&self, area: &mut SaveArea<E>) {
        for (offset, reg) in (em64t::GPRS..).step_by(8).zip(em64t::GPR_ORDER) {
            area.put(offset, Width::B8, self.gpr[reg]);
        }
        area.put_halves(em64t::GDTR_BASE, self.gdtr.base);
        area.put_halves(em64t::LDTR_BASE, self.ldtr.base);
        area.put_halves(em64t::IDTR_BASE, self.idtr.base);
        area.put(em64t::CS_BASE, Width::B4, self.seg[seg::CS].base);
        area.put(em64t::LDTR_SELECTOR, Width::B4, self.ldtr.selector);
        area.put(em64t::TR_SELECTOR, Width::B4, self.tr.selector);
        area.put(em64t::CR4, Width::B4, self.cr4);
        area.put(em64t::DR7, Width::B8, self.dr[7]);
        area.put(em64t::DR6, Width::B8, self.dr[6]);
        area.put(em64t::RIP, Width::B8, self.ip);
        area.put(em64t::EFER, Width::B8, self.efer);
        area.put(em64t::RFLAGS, Width::B8, self.flags);
        area.put(em64t::CR3, Width::B8, self.cr3);
        area.put(em64t::CR0, Width::B8, self.cr0);
        let io = self.last_io.unwrap_or_default();
        area.put(em64t::IO_MEM_ADDR, Width::B8, io.mem_addr);
        area.put(em64t::IO_MISC_INFO, Width::B4, io.misc_info);
    }

    fn load_em64t<E: Env>(&mut self, area: &mut SaveArea<E>) {
        for (offset, reg) in (em64t::GPRS..).step_by(8).zip(em64t::GPR_ORDER) {
            self.gpr[reg] = area.get(offset, Width::B8);
        }
        self.gdtr.base = area.get_halves(em64t::GDTR_BASE);
        self.ldtr.base = area.get_halves(em64t::LDTR_BASE);
        self.idtr.base = area.get_halves(em64t::IDTR_BASE);
        let cs = &mut self.seg[seg::CS];
        cs.base = with_low_half(cs.base, area.get_u32(em64t::CS_BASE));
        self.ldtr.selector = area.get_u16(em64t::LDTR_SELECTOR);
        self.tr.selector = area.get_u16(em64t::TR_SELECTOR);
        self.cr4 = area.get(em64t::CR4, Width::B4);
        self.dr[7] = area.get(em64t::DR7, Width::B8);
        self.dr[6] = area.get(em64t::DR6, Width::B8);
        self.ip = area.get(em64t::RIP, Width::B8);
        self.efer = area.get(em64t::EFER, Width::B8);
        self.flags = area.get_u32(em64t::RFLAGS) | 2;
        self.cr3 = area.get(em64t::CR3, Width::B8);
        self.cr0 = area.get(em64t::CR0, Width::B8);
    }

    fn save_amd64<E: Env>(&self, area: &mut SaveArea<E>) {
        let mut put_segment = |offset, segment: &Segment, attributes: u16| {
            area.put(offset, Width::B2, segment.selector);
            area.put(offset + 2, Width::B2, attributes);
            area.put(offset + 4, Width::B4, segment.limit);
            area.put(offset + 8, Width::B8, segment.base);
        };
        for (index, segment) in self.seg.iter().enumerate() {
            let kind = if index == seg::CS {
                amd64::ATTR_CODE
            } else {
                amd64::ATTR_DATA
            };
            let attributes = kind
                | if segment.big { amd64::ATTR_BIG } else { 0 }
                | if segment.long { amd64::ATTR_LONG } else { 0 };
            put_segment(amd64::SEGMENTS + 16 * index as u64, segment, attributes);
        }
        put_segment(amd64::LDTR, &self.ldtr, amd64::ATTR_LDT);
        put_segment(amd64::TR, &self.tr, amd64::ATTR_TSS);
        for (offset, table) in [(amd64::GDTR, self.gdtr), (amd64::IDTR, self.idtr)] {
            area.put(offset + 4, Width::B2, table.limit);
            area.put(offset + 8, Width::B8, table.base);
        }
        area.put(amd64::IO_RESTART, Width::B1, 0u32);
        area.put(amd64::AUTO_HALT_RESTART, Width::B1, self.in_hlt());
        area.put(amd64::EFER, Width::B8, self.efer);
        area.put(amd64::REVISION, Width::B4, amd64::REVISION_ID);
        area.put(amd64::SMBASE, Width::B4, area.base);
        area.put(amd64::CR4, Width::B8, self.cr4);
        area.put(amd64::CR3, Width::B8, self.cr3);
        area.put(amd64::CR0, Width::B8, self.cr0);
        area.put(amd64::DR7, Width::B8, self.dr[7]);
        area.put(amd64::DR6, Width::B8, self.dr[6]);
        area.put(amd64::RFLAGS, Width::B8, self.flags);
        area.put(amd64::RIP, Width::B8, self.ip);
        for (index, value) in self.gpr.iter().enumerate() {
            area.put(amd64::RAX - 8 * index as u64, Width::B8, *value);
        }
    }

    fn load_amd64<E: Env>(&mut self, area: &mut SaveArea<E>) {
        let mut get_segment = |offset| {
            let attributes = area.get_u16(offset + 2);
            Segment {
                selector: area.get_u16(offset),
                base: area.get(offset + 8, Width::B8),
                limit: area.get_u32(offset + 4),
                big: attributes & amd64::ATTR_BIG != 0,
                long: attributes & amd64::ATTR_LONG != 0,
            }
        };
        for (offset, segment) in (amd64::SEGMENTS..).step_by(16).zip(&mut self.seg) {
            *segment = get_segment(offset);
        }
        // Neither a TSS nor an LDT has a default operand size.
        let system = |segment| Segment {
            big: false,
            long: false,
            ..segment
        };
        self.ldtr = system(get_segment(amd64::LDTR));
        self.tr = system(get_segment(amd64::TR));
        let mut get_table = |offset| Table {
            base: area.get(offset + 8, Width::B8),
            limit: area.get_u16(offset + 4),
        };
        self.gdtr = get_table(amd64::GDTR);
        self.idtr = get_table(amd64::IDTR);
        self.halted = area.get(amd64::AUTO_HALT_RESTART, Width::B1) & 1 != 0;
        self.efer = area.get(amd64::EFER, Width::B8);
        self.smbase = area.get(amd64::SMBASE, Width::B4);
        self.cr4 = area.get(amd64::CR4, Width::B8);
        self.cr3 = area.get(amd64::CR3, Width::B8);
        self.cr0 = area.get(amd64::CR0, Width::B8);
        self.dr[7] = area.get(amd64::DR7, Width::B8);
        self.dr[6] = area.get(amd64::DR6, Width::B8);
        self.flags = area.get_u32(amd64::RFLAGS) | 2;
        self.ip = area.get(amd64::RIP, Width::B8);
        for (index, reg) in self.gpr.iter_mut().enumerate() {
            *reg = area.get(amd64::RAX - 8 * index as u64, Width::B8);
        }
    }
}
