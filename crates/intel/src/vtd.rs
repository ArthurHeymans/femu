//! Intel VT-d DMA remapping engine (Intel VT-d specification, the subset a
//! version 1.0 engine on Sandy Bridge implements).
//!
//! Modelled:
//! - the register file, with capability values read from an i5-2540M
//!   (ThinkPad X220);
//! - the protected memory regions (PMEN, PLMBASE/LIMIT, PHMBASE/LIMIT);
//! - DMA translation through the root and context tables and 3-level or
//!   4-level second-level page tables, with the CAP limits on address width
//!   and super pages enforced;
//! - primary fault recording (FSTS, FRCD, FECTL.IP) without the fault event
//!   interrupt;
//! - register-based context-cache and IOTLB invalidation, which complete at
//!   once, and the queued invalidation interface with wait descriptors;
//! - interrupt remapping of I/O APIC interrupts: remappable entries go
//!   through the interrupt remapping table with source-id checks, and
//!   compatibility format entries pass only while CFI is set.
//!
//! Not modelled: fault records for blocked interrupts (the last one shows
//! in the summary), interrupt remapping of MSIs (nothing on Sandy Bridge
//! sends them yet), caching (so a missing invalidation goes unnoticed), the
//! advanced fault log and device TLBs.
//!
//! The PMR checks apply to the final address, also with translation enabled.
//! The specification leaves room here; firmware (edk2's IntelVTdDxe) and
//! Linux turn the PMRs off right after enabling translation, as if they did.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use femu_bus::{Device, Memory, Ram, Width};
use femu_pc::lapic::Destination;
use femu_pci::Bdf;

/// Size of the register window an engine BAR maps.
pub const LEN: u64 = 0x1000;

const VER: u64 = 0x00;
const CAP: u64 = 0x08;
const ECAP: u64 = 0x10;
const GCMD: u64 = 0x18;
const GSTS: u64 = 0x1c;
const RTADDR: u64 = 0x20;
const CCMD: u64 = 0x28;
const FSTS: u64 = 0x34;
const FECTL: u64 = 0x38;
const PMEN: u64 = 0x64;
const PLMBASE: u64 = 0x68;
const PLMLIMIT: u64 = 0x6c;
const PHMBASE: u64 = 0x70;
const PHMLIMIT: u64 = 0x78;
const IQH: u64 = 0x80;
const IQT: u64 = 0x88;
const IQA: u64 = 0x90;
const ICS: u64 = 0x9c;
const IRTA: u64 = 0xb8;

/// GCMD commands and the GSTS status bits at the same positions.
const TE: u32 = 1 << 31;
const SRTP: u32 = 1 << 30;
const SFL: u32 = 1 << 29;
const EAFL: u32 = 1 << 28;
const QIE: u32 = 1 << 26;
const IRE: u32 = 1 << 25;
const SIRTP: u32 = 1 << 24;
const CFI: u32 = 1 << 23;
/// Enables that GSTS reports as long as GCMD keeps them set.
const LEVEL_ENABLES: u32 = TE | EAFL | QIE | IRE | CFI;

const PMEN_EPM: u32 = 1 << 31;
const PMEN_PRS: u32 = 1;

const FSTS_PFO: u32 = 1 << 0;
const FSTS_PPF: u32 = 1 << 1;
const FSTS_IQE: u32 = 1 << 4;
/// Status bits that software clears by writing 1 (PPF follows the records).
const FSTS_RW1C: u32 = FSTS_PFO | FSTS_IQE | 1 << 5 | 1 << 6;
const FECTL_IP: u32 = 1 << 30;
const ICS_IWC: u32 = 1;

/// Fault reasons (VT-d specification, appendix A).
pub mod reason {
    pub const ROOT_NOT_PRESENT: u8 = 0x1;
    pub const CONTEXT_NOT_PRESENT: u8 = 0x2;
    pub const CONTEXT_INVALID: u8 = 0x3;
    pub const BEYOND_ADDRESS_WIDTH: u8 = 0x4;
    pub const WRITE: u8 = 0x5;
    pub const READ: u8 = 0x6;
    pub const TABLE_ACCESS: u8 = 0x7;
    pub const ROOT_RESERVED: u8 = 0xa;
    pub const CONTEXT_RESERVED: u8 = 0xb;
    pub const PAGE_RESERVED: u8 = 0xc;
    pub const INTERRUPT_RESERVED: u8 = 0x20;
    pub const INTERRUPT_INDEX: u8 = 0x21;
    pub const IRTE_NOT_PRESENT: u8 = 0x22;
    pub const IRTE_ACCESS: u8 = 0x23;
    pub const IRTE_RESERVED: u8 = 0x24;
    pub const COMPATIBILITY_BLOCKED: u8 = 0x25;
    pub const SOURCE_ID: u8 = 0x26;
}

const ADDRESS_MASK: u64 = 0x000f_ffff_ffff_f000;

/// The fixed identification of an engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EngineCaps {
    pub ver: u32,
    pub cap: u64,
    pub ecap: u64,
    /// Low address bits the PMR base and limit registers hardwire to zero.
    /// Not documented for Sandy Bridge; firmware finds it by writing ones.
    pub pmr_align_bits: u32,
}

impl EngineCaps {
    /// The engine for the integrated graphics (GFXVTBAR).
    pub const SANDY_BRIDGE_GFX: Self = Self {
        ver: 0x10,
        cap: 0x00c0_0000_20e6_0262,
        ecap: 0x00f0_101a,
        pmr_align_bits: 21,
    };

    /// The engine for every other device (VTVC0BAR).
    pub const SANDY_BRIDGE_PCH: Self = Self {
        ver: 0x10,
        cap: 0x00c9_0080_2066_0262,
        ecap: 0x00f0_105a,
        pmr_align_bits: 21,
    };

    fn fault_record_offset(&self) -> u64 {
        (self.cap >> 24 & 0x3ff) * 16
    }

    fn fault_records(&self) -> u64 {
        (self.cap >> 40 & 0xff) + 1
    }

    fn iotlb_offset(&self) -> u64 {
        (self.ecap >> 8 & 0x3ff) * 16
    }

    fn sagaw(&self) -> u64 {
        self.cap >> 8 & 0x1f
    }

    fn mgaw(&self) -> u32 {
        (self.cap >> 16 & 0x3f) as u32 + 1
    }

    /// Super page sizes (bit 0: 2 MiB, bit 1: 1 GiB).
    fn sllps(&self) -> u64 {
        self.cap >> 34 & 0xf
    }

    fn pass_through(&self) -> bool {
        self.ecap & 1 << 6 != 0
    }
}

/// A DMA request the engine refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// A translation fault, recorded unless the context disables it.
    Fault {
        source: u16,
        address: u64,
        reason: u8,
        write: bool,
        record: bool,
    },
    /// The physical address is in a protected memory region.
    Protected {
        source: u16,
        address: u64,
        write: bool,
    },
}

/// What the translators of one tick need from the engine.
#[derive(Clone, Copy, Debug)]
struct State {
    caps: EngineCaps,
    translate: bool,
    root_table: u64,
    /// Protected ranges, inclusive.
    low: Option<(u64, u64)>,
    high: Option<(u64, u64)>,
}

/// One engine: a 4 KiB register window behind a BAR.
pub struct VtdEngine {
    caps: EngineCaps,
    regs: Box<[u8; LEN as usize]>,
    /// The root table address latched by SRTP.
    root_table: u64,
    /// IRTA as latched by SIRTP.
    interrupt_table: u64,
    /// The last interrupt the remapping unit blocked: index and reason.
    interrupt_blocked: Rc<Cell<Option<(u16, u8)>>>,
    refusals: Rc<RefCell<Vec<Refusal>>>,
    /// IQT moved: the queue runs at the next [`Self::service`].
    queue_pending: bool,
    /// The first refusals, recorded or not.
    pub refused: Vec<Refusal>,
    /// How many requests the engine refused.
    pub refusals_total: u64,
}

/// How many refusals [`VtdEngine::refused`] keeps.
const REFUSALS_KEPT: usize = 16;

impl VtdEngine {
    pub fn new(caps: EngineCaps) -> Self {
        let mut engine = Self {
            caps,
            regs: Box::new([0; LEN as usize]),
            root_table: 0,
            interrupt_table: 0,
            interrupt_blocked: Rc::default(),
            refusals: Rc::default(),
            queue_pending: false,
            refused: Vec::new(),
            refusals_total: 0,
        };
        engine.power_on();
        engine
    }

    fn power_on(&mut self) {
        self.regs.fill(0);
        self.root_table = 0;
        self.interrupt_table = 0;
        self.interrupt_blocked.set(None);
        self.queue_pending = false;
        self.store(VER, Width::B4, u64::from(self.caps.ver));
        self.store(CAP, Width::B8, self.caps.cap);
        self.store(ECAP, Width::B8, self.caps.ecap);
        // Fault events start masked.
        self.store(FECTL, Width::B4, 1 << 31);
        self.refusals.borrow_mut().clear();
    }

    fn load(&self, offset: u64, width: Width) -> u64 {
        let at = offset as usize;
        let len = width.bytes() as usize;
        let mut bytes = [0u8; 8];
        if let Some(src) = self.regs.get(at..at + len) {
            bytes[..len].copy_from_slice(src);
        }
        u64::from_le_bytes(bytes)
    }

    fn store(&mut self, offset: u64, width: Width, value: u64) {
        let at = offset as usize;
        let len = width.bytes() as usize;
        if let Some(dst) = self.regs.get_mut(at..at + len) {
            dst.copy_from_slice(&value.to_le_bytes()[..len]);
        }
    }

    fn load32(&self, offset: u64) -> u32 {
        self.load(offset, Width::B4) as u32
    }

    fn store32(&mut self, offset: u64, value: u32) {
        self.store(offset, Width::B4, u64::from(value));
    }

    fn load64(&self, offset: u64) -> u64 {
        self.load(offset, Width::B8)
    }

    fn store64(&mut self, offset: u64, value: u64) {
        self.store(offset, Width::B8, value);
    }

    /// Whether DMA through this engine is translated or checked at all.
    pub fn active(&self) -> bool {
        self.load32(GSTS) & TE != 0 || self.load32(PMEN) & PMEN_PRS != 0
    }

    pub fn translating(&self) -> bool {
        self.load32(GSTS) & TE != 0
    }

    pub fn protecting(&self) -> bool {
        self.load32(PMEN) & PMEN_PRS != 0
    }

    fn state(&self) -> State {
        let protect = self.protecting();
        let align = (1u64 << self.caps.pmr_align_bits) - 1;
        let range =
            |base: u64, limit: u64| (protect && base <= limit).then_some((base, limit | align));
        State {
            caps: self.caps,
            translate: self.translating(),
            root_table: self.root_table,
            low: range(
                u64::from(self.load32(PLMBASE)),
                u64::from(self.load32(PLMLIMIT)),
            ),
            high: range(self.load64(PHMBASE), self.load64(PHMLIMIT)),
        }
    }

    /// A translator source for this tick, or `None` while the engine lets
    /// every request through.
    pub fn source(&self) -> Option<VtdSource> {
        self.active().then(|| VtdSource {
            state: self.state(),
            refusals: self.refusals.clone(),
        })
    }

    /// The interrupt remapping unit, while software has it enabled.
    pub fn interrupt_remapper(&self) -> Option<InterruptRemapper> {
        let gsts = self.load32(GSTS);
        (gsts & IRE != 0).then(|| InterruptRemapper {
            table: self.interrupt_table & ADDRESS_MASK,
            entries: 2 << (self.interrupt_table & 0xf),
            x2apic: self.interrupt_table & 1 << 11 != 0 && self.caps.ecap & 1 << 4 != 0,
            compatibility: gsts & CFI != 0,
            blocked: self.interrupt_blocked.clone(),
        })
    }

    /// Records the faults of the last tick in the fault registers.
    pub fn collect(&mut self) {
        let refusals = std::mem::take(&mut *self.refusals.borrow_mut());
        for refusal in refusals {
            if let Refusal::Fault {
                source,
                address,
                reason,
                write,
                record: true,
            } = refusal
            {
                self.record_fault(source, address, reason, write);
            }
            self.refusals_total += 1;
            if self.refused.len() < REFUSALS_KEPT {
                self.refused.push(refusal);
            }
        }
    }

    fn record_fault(&mut self, source: u16, address: u64, reason: u8, write: bool) {
        let base = self.caps.fault_record_offset();
        let free = (0..self.caps.fault_records())
            .map(|index| base + index * 16)
            .find(|&record| self.load64(record + 8) & 1 << 63 == 0);
        let fsts = self.load32(FSTS);
        let Some(record) = free else {
            self.store32(FSTS, fsts | FSTS_PFO);
            return;
        };
        self.store64(record, address & !0xfff);
        // F, T (1: read), fault reason and source identifier.
        let high = 1 << 63 | u64::from(!write) << 62 | u64::from(reason) << 32 | u64::from(source);
        self.store64(record + 8, high);
        let index = (record - base) / 16;
        self.store32(FSTS, fsts & !(0xff << 8) | FSTS_PPF | (index as u32) << 8);
        let fectl = self.load32(FECTL);
        self.store32(FECTL, fectl | FECTL_IP);
    }

    fn update_pending_fault(&mut self) {
        let base = self.caps.fault_record_offset();
        let pending = (0..self.caps.fault_records())
            .any(|index| self.load64(base + index * 16 + 8) & 1 << 63 != 0);
        let fsts = self.load32(FSTS);
        self.store32(
            FSTS,
            if pending {
                fsts | FSTS_PPF
            } else {
                fsts & !FSTS_PPF
            },
        );
        if !pending {
            let fectl = self.load32(FECTL);
            self.store32(FECTL, fectl & !FECTL_IP);
        }
    }

    fn command(&mut self, command: u32) {
        let mut status = self.load32(GSTS) & !LEVEL_ENABLES | command & LEVEL_ENABLES;
        if command & SRTP != 0 {
            self.root_table = self.load64(RTADDR) & ADDRESS_MASK;
            status |= SRTP;
        }
        if command & SIRTP != 0 {
            self.interrupt_table = self.load64(IRTA);
            status |= SIRTP;
        }
        if command & SFL != 0 {
            status |= SFL;
        }
        let old = self.load32(GSTS);
        if old & QIE == 0 && status & QIE != 0 {
            self.store64(IQH, 0);
        }
        self.store32(GSTS, status);
    }

    /// Runs the invalidation queue from IQH to IQT.
    fn run_queue(&mut self, ram: &mut Ram) {
        if self.load32(GSTS) & QIE == 0 {
            return;
        }
        let iqa = self.load64(IQA);
        let base = iqa & ADDRESS_MASK;
        let size = 0x1000u64 << (iqa & 7);
        let tail = self.load64(IQT) & 0x7fff0;
        let mut head = self.load64(IQH) & 0x7fff0;
        while head != tail {
            let mut descriptor = [0u8; 16];
            if ram.load((base + head) as usize, &mut descriptor) != 16 {
                let fsts = self.load32(FSTS);
                self.store32(FSTS, fsts | FSTS_IQE);
                break;
            }
            let low = u64::from_le_bytes(descriptor[..8].try_into().unwrap());
            let high = u64::from_le_bytes(descriptor[8..].try_into().unwrap());
            match low & 0xf {
                // Context-cache, IOTLB, device-TLB and interrupt entry cache
                // invalidation: nothing is cached.
                1..=4 => {}
                5 => {
                    if low & 1 << 5 != 0 {
                        let data = (low >> 32) as u32;
                        ram.store((high & !3) as usize, &data.to_le_bytes());
                    }
                    if low & 1 << 4 != 0 {
                        let ics = self.load32(ICS);
                        self.store32(ICS, ics | ICS_IWC);
                    }
                }
                _ => {
                    let fsts = self.load32(FSTS);
                    self.store32(FSTS, fsts | FSTS_IQE);
                    break;
                }
            }
            head = (head + 16) % size;
        }
        self.store64(IQH, head);
    }

    /// Does the work that needs memory: runs the invalidation queue after
    /// software moved its tail.
    pub fn service(&mut self, ram: &mut Ram) {
        if std::mem::take(&mut self.queue_pending) {
            self.run_queue(ram);
        }
    }

    fn write_registers(&mut self, offset: u64, width: Width, value: u64) {
        let end = offset + width.bytes();
        let covers = |reg: u64, len: u64| offset < reg + len && end > reg;
        let iotlb = self.caps.iotlb_offset();
        let frcd = self.caps.fault_record_offset();
        let frcd_end = frcd + 16 * self.caps.fault_records();

        // Read-only registers.
        if covers(VER, 4) || covers(CAP, 8) || covers(ECAP, 8) || covers(IQH, 8) {
            return;
        }
        if covers(GCMD, 4) {
            let command = if offset <= GCMD {
                value >> (8 * (GCMD - offset))
            } else {
                value << (8 * (offset - GCMD))
            };
            self.command(command as u32);
            return;
        }
        if covers(GSTS, 4) {
            return;
        }
        if covers(FSTS, 4) {
            let fsts = self.load32(FSTS);
            self.store32(FSTS, fsts & !(value as u32 & FSTS_RW1C));
            return;
        }
        if covers(ICS, 4) {
            let ics = self.load32(ICS);
            self.store32(ICS, ics & !(value as u32 & ICS_IWC));
            return;
        }
        if offset >= frcd && end <= frcd_end {
            let record = frcd + (offset - frcd) / 16 * 16;
            // Only F (bit 127) is writable: write 1 to clear.
            let mut old = [0u8; 16];
            old.copy_from_slice(&self.regs[record as usize..record as usize + 16]);
            let mut new = old;
            let at = (offset - record) as usize;
            new[at..at + width.bytes() as usize]
                .copy_from_slice(&value.to_le_bytes()[..width.bytes() as usize]);
            if new[15] & 0x80 != 0 && old[15] & 0x80 != 0 {
                old[15] &= 0x7f;
            }
            self.regs[record as usize..record as usize + 16].copy_from_slice(&old);
            self.update_pending_fault();
            return;
        }

        self.store(offset, width, value);
        let align = !((1u64 << self.caps.pmr_align_bits) - 1);
        let address = (1u64 << self.caps.mgaw()) - 1;
        if covers(PMEN, 4) {
            let pmen = self.load32(PMEN) & PMEN_EPM;
            self.store32(PMEN, if pmen != 0 { pmen | PMEN_PRS } else { 0 });
        }
        if covers(PLMBASE, 4) {
            let v = u64::from(self.load32(PLMBASE)) & align;
            self.store32(PLMBASE, v as u32);
        }
        if covers(PLMLIMIT, 4) {
            let v = u64::from(self.load32(PLMLIMIT)) & align;
            self.store32(PLMLIMIT, v as u32);
        }
        if covers(PHMBASE, 8) {
            let v = self.load64(PHMBASE) & align & address;
            self.store64(PHMBASE, v);
        }
        if covers(PHMLIMIT, 8) {
            let v = self.load64(PHMLIMIT) & align & address;
            self.store64(PHMLIMIT, v);
        }
        if covers(RTADDR, 8) {
            let v = self.load64(RTADDR) & ADDRESS_MASK;
            self.store64(RTADDR, v);
        }
        if covers(IRTA, 8) {
            let v = self.load64(IRTA) & (ADDRESS_MASK | 1 << 11 | 0xf);
            self.store64(IRTA, v);
        }
        if covers(IQT, 8) {
            let v = self.load64(IQT) & 0x7fff0;
            self.store64(IQT, v);
            self.queue_pending = true;
        }
        if covers(CCMD + 4, 4) {
            // ICC: the context cache invalidates at once; CAIG = CIRG.
            let ccmd = self.load64(CCMD);
            if ccmd & 1 << 63 != 0 {
                let granularity = ccmd >> 61 & 3;
                self.store64(CCMD, ccmd & !(1 << 63 | 3 << 59) | granularity << 59);
            }
        }
        if covers(iotlb + 12, 4) {
            // IVT: the IOTLB invalidates at once; IAIG = IIRG.
            let reg = self.load64(iotlb + 8);
            if reg & 1 << 63 != 0 {
                let granularity = reg >> 60 & 3;
                self.store64(iotlb + 8, reg & !(1 << 63 | 3 << 57) | granularity << 57);
            }
        }
    }
}

impl Device for VtdEngine {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.load(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.write_registers(offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        let iotlb = self.caps.iotlb_offset();
        let frcd = self.caps.fault_record_offset();
        let name = match offset {
            VER => "ver",
            CAP => "cap",
            0x0c => "cap+4",
            ECAP => "ecap",
            0x14 => "ecap+4",
            GCMD => "gcmd",
            GSTS => "gsts",
            RTADDR => "rtaddr",
            0x24 => "rtaddr+4",
            CCMD => "ccmd",
            0x2c => "ccmd+4",
            FSTS => "fsts",
            FECTL => "fectl",
            0x3c => "fedata",
            0x40 => "feaddr",
            0x44 => "feuaddr",
            PMEN => "pmen",
            PLMBASE => "plmbase",
            PLMLIMIT => "plmlimit",
            PHMBASE => "phmbase",
            0x74 => "phmbase+4",
            PHMLIMIT => "phmlimit",
            0x7c => "phmlimit+4",
            IQH => "iqh",
            IQT => "iqt",
            IQA => "iqa",
            ICS => "ics",
            IRTA => "irta",
            o if o == iotlb => "iva",
            o if o == iotlb + 8 => "iotlb",
            o if o == iotlb + 12 => "iotlb+4",
            o if (frcd..frcd + 16 * self.caps.fault_records()).contains(&o) => "frcd",
            _ => return None,
        };
        Some(name.into())
    }

    fn reset(&mut self) {
        self.power_on();
    }
}

impl VtdEngine {
    /// The engine's state for the end-of-run report.
    pub fn summary(&self, label: &str) -> Vec<String> {
        let gsts = self.load32(GSTS);
        let mut lines = vec![format!(
            "vt-d {label}: translation {}, root table {:#x}, protected memory {}, \
             low {:#x}..{:#x}, high {:#x}..{:#x}, {} refused",
            if gsts & TE != 0 { "on" } else { "off" },
            self.root_table,
            if self.protecting() { "on" } else { "off" },
            self.load32(PLMBASE),
            self.load32(PLMLIMIT),
            self.load64(PHMBASE),
            self.load64(PHMLIMIT),
            self.refusals_total,
        )];
        if let Some(remapper) = self.interrupt_remapper() {
            lines.push(format!(
                "vt-d {label}: interrupt remapping on, table {:#x}, {} entries, \
                 compatibility format {}",
                remapper.table,
                remapper.entries,
                if remapper.compatibility {
                    "allowed"
                } else {
                    "blocked"
                },
            ));
        }
        if let Some((index, reason)) = self.interrupt_blocked.get() {
            lines.push(format!(
                "  last blocked interrupt: index {index}, fault reason {reason:#x}"
            ));
        }
        for refusal in &self.refused {
            let bdf = |source: u16| {
                format!(
                    "{:02x}:{:02x}.{}",
                    source >> 8,
                    source >> 3 & 0x1f,
                    source & 7
                )
            };
            let kind = |write: bool| if write { "write" } else { "read" };
            lines.push(match *refusal {
                Refusal::Fault {
                    source,
                    address,
                    reason,
                    write,
                    record,
                } => format!(
                    "  {} {} {address:#x}: fault reason {reason:#x}{}",
                    bdf(source),
                    kind(write),
                    if record { "" } else { " (not recorded)" }
                ),
                Refusal::Protected {
                    source,
                    address,
                    write,
                } => format!(
                    "  {} {} {address:#x}: protected memory",
                    bdf(source),
                    kind(write)
                ),
            });
        }
        lines
    }
}

/// Resolves interrupt requests through the interrupt remapping table.
pub struct InterruptRemapper {
    table: u64,
    entries: u64,
    /// EIME: destinations are 32-bit x2APIC IDs.
    x2apic: bool,
    /// CFIS: compatibility format interrupts pass unremapped.
    compatibility: bool,
    blocked: Rc<Cell<Option<(u16, u8)>>>,
}

/// Where a remapped interrupt goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InterruptTarget {
    pub vector: u8,
    pub destination: Destination,
    /// Whether `destination` is an x2APIC one.
    pub x2apic: bool,
}

impl InterruptTarget {
    /// Whether the local APIC `apic_id` takes the interrupt.
    pub fn reaches(&self, apic_id: u32) -> bool {
        self.destination.matches_apic(apic_id, self.x2apic)
    }
}

impl InterruptRemapper {
    /// The vector an I/O APIC redirection entry `rte` delivers, sent by the
    /// I/O APIC with requester ID `source`; `None` if the request is blocked.
    pub fn ioapic_vector(&self, ram: &Ram, source: u16, rte: u64) -> Option<u8> {
        self.ioapic_target(ram, source, rte)
            .map(|target| target.vector)
    }

    /// The vector `rte` delivers to the local APIC `apic_id`; `None` if the
    /// request is blocked or goes to other processors.
    pub fn ioapic_vector_for(&self, ram: &Ram, source: u16, rte: u64, apic_id: u32) -> Option<u8> {
        let target = self.ioapic_target(ram, source, rte)?;
        target.reaches(apic_id).then_some(target.vector)
    }

    /// Where `rte` goes; `None` if the request is blocked.
    pub fn ioapic_target(&self, ram: &Ram, source: u16, rte: u64) -> Option<InterruptTarget> {
        self.ioapic_entry(ram, source, rte)
            .inspect_err(|&(index, reason)| self.blocked.set(Some((index, reason))))
            .ok()
    }

    fn ioapic_entry(&self, ram: &Ram, source: u16, rte: u64) -> Result<InterruptTarget, (u16, u8)> {
        // Remappable format: bit 48 set, interrupt index 14:0 in bits 63:49
        // and index 15 in bit 11.
        if rte & 1 << 48 == 0 {
            return if self.compatibility {
                Ok(InterruptTarget {
                    vector: rte as u8,
                    destination: Destination::from_mode((rte >> 56) as u32, rte & 1 << 11 != 0),
                    x2apic: false,
                })
            } else {
                Err((0, reason::COMPATIBILITY_BLOCKED))
            };
        }
        let index = (rte >> 49 & 0x7fff | (rte >> 11 & 1) << 15) as u16;
        let fault = |reason| (index, reason);
        if u64::from(index) >= self.entries {
            return Err(fault(reason::INTERRUPT_INDEX));
        }
        let mut entry = [0u8; 16];
        if ram.load((self.table + u64::from(index) * 16) as usize, &mut entry) != 16 {
            return Err(fault(reason::IRTE_ACCESS));
        }
        let low = u64::from_le_bytes(entry[..8].try_into().unwrap());
        let high = u64::from_le_bytes(entry[8..].try_into().unwrap());
        if low & 1 == 0 {
            return Err(fault(reason::IRTE_NOT_PRESENT));
        }
        // Reserved: 14:12, IM (15, posted interrupts are not supported),
        // 31:24, 127:84, and delivery modes 3 and 6.
        let mode = low >> 5 & 7;
        if low & 0xff00_f000 != 0 || high >> 20 != 0 || mode == 3 || mode == 6 {
            return Err(fault(reason::IRTE_RESERVED));
        }
        let sid = high as u16;
        let sq = high >> 16 & 3;
        let valid = match high >> 18 & 3 {
            0 => true,
            // Compare the requester ID, ignoring function bits per SQ.
            1 => {
                let ignore = [0, 0b100, 0b110, 0b111][sq as usize];
                (source ^ sid) & !ignore == 0
            }
            // The requester's bus is within SID[15:8]..=SID[7:0].
            2 => ((sid >> 8)..=(sid & 0xff)).contains(&(source >> 8)),
            _ => return Err(fault(reason::IRTE_RESERVED)),
        };
        if !valid {
            return Err(fault(reason::SOURCE_ID));
        }
        // xAPIC: the destination is in bits 47:40; x2APIC: 63:32.
        let destination = if self.x2apic {
            (low >> 32) as u32
        } else {
            u32::from((low >> 40) as u8)
        };
        Ok(InterruptTarget {
            vector: (low >> 16) as u8,
            destination: Destination::from_mode(destination, low & 1 << 2 != 0),
            x2apic: self.x2apic,
        })
    }
}

/// Translates the DMA of the devices behind an engine for one tick.
pub struct VtdSource {
    state: State,
    refusals: Rc<RefCell<Vec<Refusal>>>,
}

fn read_entry(memory: &dyn Memory, address: u64) -> Option<u64> {
    memory.get(address, Width::B8)
}

impl VtdSource {
    /// Where DMA from `requester` to `iova` goes; `None` if the engine
    /// refuses it. `memory` holds the tables.
    pub fn translate(
        &self,
        requester: Bdf,
        memory: &dyn Memory,
        iova: u64,
        write: bool,
    ) -> Option<u64> {
        let source = u16::from(requester.bus) << 8
            | u16::from(requester.device) << 3
            | u16::from(requester.function);
        let address = if self.state.translate {
            match self.walk(memory, source, iova, write) {
                Ok(address) => address,
                Err((reason, record)) => {
                    self.refusals.borrow_mut().push(Refusal::Fault {
                        source,
                        address: iova,
                        reason,
                        write,
                        record,
                    });
                    return None;
                }
            }
        } else {
            iova
        };
        if self.protected(address) {
            self.refusals.borrow_mut().push(Refusal::Protected {
                source,
                address,
                write,
            });
            return None;
        }
        Some(address)
    }

    /// Walks the tables for `iova`. Errors carry the fault reason and whether
    /// to record it.
    fn walk(
        &self,
        memory: &dyn Memory,
        source: u16,
        iova: u64,
        write: bool,
    ) -> Result<u64, (u8, bool)> {
        let caps = &self.state.caps;
        let bus = u64::from(source >> 8);
        let devfn = u64::from(source & 0xff);

        let root = self.state.root_table + bus * 16;
        let root_low = read_entry(memory, root).ok_or((reason::TABLE_ACCESS, true))?;
        if root_low & 1 == 0 {
            return Err((reason::ROOT_NOT_PRESENT, true));
        }
        if root_low & 0xffe != 0 {
            return Err((reason::ROOT_RESERVED, true));
        }

        let context = (root_low & ADDRESS_MASK) + devfn * 16;
        let low = read_entry(memory, context).ok_or((reason::TABLE_ACCESS, true))?;
        let high = read_entry(memory, context + 8).ok_or((reason::TABLE_ACCESS, true))?;
        if low & 1 == 0 {
            return Err((reason::CONTEXT_NOT_PRESENT, true));
        }
        let record = low & 2 == 0;
        if low & 0xff0 != 0 || high & !0x00ff_ff7f != 0 {
            return Err((reason::CONTEXT_RESERVED, record));
        }
        match low >> 2 & 3 {
            0 => {}
            2 if caps.pass_through() => return Ok(iova),
            _ => return Err((reason::CONTEXT_INVALID, record)),
        }
        let width = high & 7;
        if caps.sagaw() >> width & 1 == 0 || width > 3 {
            return Err((reason::CONTEXT_INVALID, record));
        }
        let levels = width as u32 + 2;
        let covered = (12 + 9 * levels).min(caps.mgaw());
        if iova >> covered != 0 {
            return Err((reason::BEYOND_ADDRESS_WIDTH, record));
        }

        let mut table = low & ADDRESS_MASK;
        for level in (1..=levels).rev() {
            let shift = 12 + 9 * (level - 1);
            let entry = read_entry(memory, table + (iova >> shift & 0x1ff) * 8)
                .ok_or((reason::TABLE_ACCESS, record))?;
            if write && entry & 2 == 0 {
                return Err((reason::WRITE, record));
            }
            if !write && entry & 1 == 0 {
                return Err((reason::READ, record));
            }
            let super_page = level > 1 && entry & 1 << 7 != 0;
            if super_page {
                // Level 2: 2 MiB (SLLPS bit 0), level 3: 1 GiB (bit 1).
                if level > 3 || caps.sllps() >> (level - 2) & 1 == 0 {
                    return Err((reason::PAGE_RESERVED, record));
                }
            }
            if level == 1 || super_page {
                let page = (1u64 << shift) - 1;
                return Ok(entry & ADDRESS_MASK & !page | iova & page);
            }
            table = entry & ADDRESS_MASK;
        }
        unreachable!("the walk ends at level 1")
    }

    fn protected(&self, address: u64) -> bool {
        [self.state.low, self.state.high]
            .into_iter()
            .flatten()
            .any(|(base, limit)| (base..=limit).contains(&address))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AHCI: Bdf = Bdf::new(0, 0x1f, 2);

    fn engine() -> VtdEngine {
        VtdEngine::new(EngineCaps::SANDY_BRIDGE_PCH)
    }

    fn put(ram: &mut Ram, address: u64, value: u64) {
        ram.store(address as usize, &value.to_le_bytes());
    }

    fn translate(engine: &VtdEngine, ram: &mut Ram, iova: u64, write: bool) -> Option<u64> {
        let source = engine.source()?;
        source.translate(AHCI, &*ram, iova, write)
    }

    #[test]
    fn interrupt_remapping_resolves_ioapic_entries() {
        const IOAPIC: u16 = 0xf0f8;
        let mut e = engine();
        let mut ram = Ram::new(0x20000);
        assert!(e.interrupt_remapper().is_none());

        // A 4-entry table (S = 1) at 0x10000; x2APIC format.
        e.write(IRTA, Width::B8, 0x10000 | 1 << 11 | 1);
        e.write(GCMD, Width::B4, u64::from(SIRTP));
        assert_eq!(e.read(GSTS, Width::B4) as u32 & SIRTP, SIRTP);
        e.write(GCMD, Width::B4, u64::from(IRE));
        assert_eq!(e.read(GSTS, Width::B4) as u32 & IRE, IRE);

        // IRTE 0: vector 0x31, verify the full requester ID.
        put(&mut ram, 0x10000, 0x31 << 16 | 1);
        put(&mut ram, 0x10008, 1 << 18 | u64::from(IOAPIC));
        // IRTE 2: vector 0x42, any requester on bus 0xf0..=0xf1.
        put(&mut ram, 0x10020, 0x42 << 16 | 1 << 4 | 1);
        put(&mut ram, 0x10028, 2 << 18 | 0xf0f1);
        // IRTE 3: not present.
        put(&mut ram, 0x10030, 0x53 << 16);
        let remappable = |index: u64| 1 << 48 | (index & 0x7fff) << 49 | (index >> 15) << 11;

        let r = e.interrupt_remapper().unwrap();
        // The vector field of the entry is the pin, as Linux programs it.
        assert_eq!(r.ioapic_vector(&ram, IOAPIC, remappable(0) | 2), Some(0x31));
        assert_eq!(r.ioapic_vector(&ram, IOAPIC, remappable(2) | 9), Some(0x42));
        assert_eq!(r.ioapic_vector(&ram, 0xf100, remappable(2)), Some(0x42));
        assert_eq!(e.interrupt_blocked.get(), None);

        let blocked = |ram: &Ram, rte: u64, source: u16| {
            assert_eq!(r.ioapic_vector(ram, source, rte), None);
            e.interrupt_blocked.get().unwrap()
        };
        assert_eq!(
            blocked(&ram, remappable(0), 0xfaf8),
            (0, reason::SOURCE_ID),
            "another requester ID"
        );
        assert_eq!(blocked(&ram, remappable(2), 0xf200), (2, reason::SOURCE_ID));
        assert_eq!(
            blocked(&ram, remappable(3), IOAPIC),
            (3, reason::IRTE_NOT_PRESENT)
        );
        assert_eq!(
            blocked(&ram, remappable(4), IOAPIC),
            (4, reason::INTERRUPT_INDEX)
        );
        assert_eq!(
            blocked(&ram, remappable(0x8000), IOAPIC),
            (0x8000, reason::INTERRUPT_INDEX),
            "index bit 15 comes from bit 11"
        );
        assert_eq!(
            blocked(&ram, 0x30, IOAPIC),
            (0, reason::COMPATIBILITY_BLOCKED)
        );

        // Posted interrupts are reserved on Sandy Bridge.
        put(&mut ram, 0x10000, 1 << 15 | 0x31 << 16 | 1);
        assert_eq!(
            blocked(&ram, remappable(0), IOAPIC),
            (0, reason::IRTE_RESERVED)
        );

        // x2APIC format (EIME): a 32-bit destination; logical (DM) clusters.
        put(
            &mut ram,
            0x10000,
            0x0001_0004 << 32 | 1 << 2 | 0x31 << 16 | 1,
        );
        let target = r.ioapic_target(&ram, IOAPIC, remappable(0)).unwrap();
        assert_eq!(target.vector, 0x31);
        assert!(target.x2apic);
        assert!(target.reaches(0x12), "cluster 1, bit 2");
        assert!(!target.reaches(0x02));
        assert_eq!(
            r.ioapic_vector_for(&ram, IOAPIC, remappable(0), 0x12),
            Some(0x31)
        );
        assert_eq!(r.ioapic_vector_for(&ram, IOAPIC, remappable(0), 0), None);

        // CFI lets compatibility format entries through unremapped.
        e.write(GCMD, Width::B4, u64::from(IRE | CFI));
        let r = e.interrupt_remapper().unwrap();
        assert_eq!(r.ioapic_vector(&ram, IOAPIC, 0x30), Some(0x30));
        assert!(
            e.summary("vtvc0")
                .iter()
                .any(|l| l.contains("interrupt remapping on"))
        );

        e.reset();
        assert!(e.interrupt_remapper().is_none());
        assert_eq!(e.interrupt_blocked.get(), None);
    }

    #[test]
    fn identification_matches_the_x220() {
        let mut e = engine();
        assert_eq!(e.read(VER, Width::B4), 0x10);
        assert_eq!(e.read(CAP, Width::B8), 0x00c9_0080_2066_0262);
        assert_eq!(e.read(ECAP, Width::B4), 0x00f0_105a);
        e.write(CAP, Width::B4, 0);
        assert_eq!(e.read(CAP, Width::B4), 0x2066_0262);
        assert!(e.source().is_none());
    }

    #[test]
    fn pmr_registers_report_their_alignment_and_protect() {
        let mut e = engine();
        e.write(PLMLIMIT, Width::B4, 0xffff_ffff);
        let limit = e.read(PLMLIMIT, Width::B4);
        assert_eq!(limit, 0xffe0_0000, "2 MiB granularity");
        assert_eq!(!limit as u32 as u64 + 1, 1 << 21);
        e.write(PHMLIMIT, Width::B8, u64::MAX);
        assert_eq!(e.read(PHMLIMIT, Width::B8), 0x7f_ffe0_0000, "39-bit MGAW");

        e.write(PLMBASE, Width::B4, 0);
        e.write(PLMLIMIT, Width::B4, 0x1fff_ffff);
        e.write(PHMBASE, Width::B8, 1 << 32);
        e.write(PHMLIMIT, Width::B8, (5 << 30) - 1);
        let mut ram = Ram::new(0x1000);
        assert_eq!(
            translate(&e, &mut ram, 0x1000, false),
            None,
            "not enabled yet"
        );

        e.write(PMEN, Width::B4, u64::from(PMEN_EPM));
        assert_eq!(e.read(PMEN, Width::B4) as u32, PMEN_EPM | PMEN_PRS);
        assert_eq!(translate(&e, &mut ram, 0x1000, false), None);
        assert_eq!(translate(&e, &mut ram, 0x1fff_ffff, true), None);
        assert_eq!(
            translate(&e, &mut ram, 0x2000_0000, true),
            Some(0x2000_0000)
        );
        assert_eq!(translate(&e, &mut ram, 0x1_3fff_f000, true), None);
        assert_eq!(
            translate(&e, &mut ram, 0x1_4000_0000, true),
            Some(0x1_4000_0000)
        );
        e.collect();
        assert_eq!(e.refused.len(), 3);
        assert_eq!(e.read(FSTS, Width::B4), 0, "PMR hits are not faults");

        e.write(PMEN, Width::B4, 0);
        assert_eq!(e.read(PMEN, Width::B4), 0);
        assert!(e.source().is_none());
    }

    /// Builds root, context and 3-level tables mapping `iova` to `page` for
    /// AHCI, with a context entry of address width `width`.
    fn tables(ram: &mut Ram, iova: u64, entry: u64, width: u64) {
        let (root, context, l3, l2, l1) = (0x10000, 0x11000, 0x12000, 0x13000, 0x14000);
        put(ram, root, context | 1);
        let devfn = u64::from(AHCI.device) << 3 | u64::from(AHCI.function);
        put(ram, context + devfn * 16, l3 | 1);
        put(ram, context + devfn * 16 + 8, 5 << 8 | width);
        put(ram, l3 + (iova >> 30 & 0x1ff) * 8, l2 | 3);
        put(ram, l2 + (iova >> 21 & 0x1ff) * 8, l1 | 3);
        put(ram, l1 + (iova >> 12 & 0x1ff) * 8, entry);
    }

    fn enable_translation(e: &mut VtdEngine) {
        e.write(RTADDR, Width::B8, 0x10000);
        e.write(GCMD, Width::B4, u64::from(SRTP));
        assert_eq!(e.read(GSTS, Width::B4) as u32 & SRTP, SRTP);
        e.write(GCMD, Width::B4, u64::from(TE));
        assert_eq!(e.read(GSTS, Width::B4) as u32 & TE, TE);
    }

    #[test]
    fn translates_through_three_level_tables() {
        let mut ram = Ram::new(0x10_0000);
        let mut e = engine();
        tables(&mut ram, 0x4000_3000, 0x7000 | 1, 1);
        enable_translation(&mut e);
        assert_eq!(translate(&e, &mut ram, 0x4000_3010, false), Some(0x7010));
        assert_eq!(
            translate(&e, &mut ram, 0x4000_3010, true),
            None,
            "read only"
        );
        e.collect();
        assert_eq!(e.read(FSTS, Width::B4) as u32, FSTS_PPF);
        let frcd = EngineCaps::SANDY_BRIDGE_PCH.fault_record_offset();
        assert_eq!(e.read(frcd, Width::B8), 0x4000_3000);
        let high = e.read(frcd + 8, Width::B8);
        assert_eq!(high >> 63, 1);
        assert_eq!(high >> 62 & 1, 0, "a write");
        assert_eq!(high >> 32 & 0xff, u64::from(reason::WRITE));
        assert_eq!(high & 0xffff, 0xfa);
        assert_eq!(e.read(FECTL, Width::B4) as u32 & FECTL_IP, FECTL_IP);

        // A second fault finds no free record.
        assert_eq!(translate(&e, &mut ram, 0x1000, false), None);
        e.collect();
        assert_eq!(e.read(FSTS, Width::B4) as u32, FSTS_PPF | FSTS_PFO);

        e.write(frcd + 12, Width::B4, 1 << 31);
        e.write(FSTS, Width::B4, u64::from(FSTS_PFO));
        assert_eq!(e.read(FSTS, Width::B4), 0);
        assert_eq!(e.read(FECTL, Width::B4) as u32 & FECTL_IP, 0);
    }

    #[test]
    fn refuses_what_sandy_bridge_does_not_support() {
        let mut ram = Ram::new(0x10_0000);
        let mut e = engine();
        // 4-level tables: SAGAW has 3-level only.
        tables(&mut ram, 0x3000, 0x7000 | 3, 2);
        enable_translation(&mut e);
        assert_eq!(translate(&e, &mut ram, 0x3000, false), None);
        // A present 2 MiB page: SLLPS is 0.
        tables(&mut ram, 0x3000, 0x7000 | 3, 1);
        put(&mut ram, 0x13000, 0x20_0000 | 1 << 7 | 3);
        assert_eq!(translate(&e, &mut ram, 0x3000, false), None);
        // Above the 39-bit address width.
        assert_eq!(translate(&e, &mut ram, 1 << 39, false), None);
        e.collect();
        let reasons: Vec<u8> = e
            .refused
            .iter()
            .map(|r| match r {
                Refusal::Fault { reason, .. } => *reason,
                Refusal::Protected { .. } => 0,
            })
            .collect();
        assert_eq!(
            reasons,
            [
                reason::CONTEXT_INVALID,
                reason::PAGE_RESERVED,
                reason::BEYOND_ADDRESS_WIDTH
            ]
        );
    }

    #[test]
    fn pass_through_and_disabled_fault_recording() {
        let mut ram = Ram::new(0x10_0000);
        let mut e = engine();
        tables(&mut ram, 0x3000, 0, 1);
        let devfn = u64::from(AHCI.device) << 3 | u64::from(AHCI.function);
        put(&mut ram, 0x11000 + devfn * 16, 2 << 2 | 1);
        enable_translation(&mut e);
        assert_eq!(
            translate(&e, &mut ram, 0x1234_5678, true),
            Some(0x1234_5678)
        );

        // FPD: the fault refuses the request without a record.
        put(&mut ram, 0x11000 + devfn * 16, 0x12000 | 2 | 1);
        assert_eq!(translate(&e, &mut ram, 0x3000, false), None);
        e.collect();
        assert_eq!(e.read(FSTS, Width::B4), 0);
        assert_eq!(e.refused.len(), 1);

        // GFXVT has no pass-through.
        let mut g = VtdEngine::new(EngineCaps::SANDY_BRIDGE_GFX);
        put(&mut ram, 0x11000 + devfn * 16, 2 << 2 | 1);
        enable_translation(&mut g);
        assert_eq!(translate(&g, &mut ram, 0x3000, false), None);
    }

    #[test]
    fn register_invalidation_completes_at_once() {
        let mut e = engine();
        e.write(CCMD, Width::B8, 1 << 63 | 1 << 61);
        assert_eq!(e.read(CCMD, Width::B8), 1 << 61 | 1 << 59);
        let iotlb = EngineCaps::SANDY_BRIDGE_PCH.iotlb_offset() + 8;
        e.write(iotlb, Width::B4, 0);
        e.write(iotlb + 4, Width::B4, 1 << 31 | 1 << 28);
        assert_eq!(e.read(iotlb, Width::B8), 1 << 60 | 1 << 57);
    }

    #[test]
    fn queued_invalidation_runs_wait_descriptors() {
        let mut ram = Ram::new(0x10_0000);
        let mut e = engine();
        e.write(IQA, Width::B8, 0x20000);
        e.write(IQT, Width::B8, 0);
        e.write(GCMD, Width::B4, u64::from(QIE));
        assert_eq!(e.read(GSTS, Width::B4) as u32 & QIE, QIE);
        // An IOTLB invalidation, then a wait that writes 0xabcd and sets IWC.
        put(&mut ram, 0x20000, 2);
        put(&mut ram, 0x20010, 0xabcd << 32 | 1 << 5 | 1 << 4 | 5);
        put(&mut ram, 0x20018, 0x30000);
        e.write(IQT, Width::B8, 0x20);
        assert_eq!(e.read(IQH, Width::B8), 0, "runs at the next service");
        e.service(&mut ram);
        assert_eq!(e.read(IQH, Width::B8), 0x20);
        assert_eq!(read_entry(&ram, 0x30000).map(|v| v as u32), Some(0xabcd));
        assert_eq!(e.read(ICS, Width::B4), 1);
        e.write(ICS, Width::B4, 1);
        assert_eq!(e.read(ICS, Width::B4), 0);
    }
}
