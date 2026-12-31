//! Intel VT-d remapping engine: the subset of the Intel VT-d specification
//! (D51397, sections by revision 2.2) that a version 1.0 engine on Sandy Bridge implements.
//!
//! Modelled:
//! - the protected memory regions (PMEN, PLMBASE/LIMIT, PHMBASE/LIMIT);
//! - DMA translation through the root and context tables and second-level
//!   page tables, within what CAP and ECAP advertise;
//! - primary fault recording for DMA;
//! - register-based context-cache and IOTLB invalidation, which complete at
//!   once, and the queued invalidation interface with wait descriptors;
//! - interrupt remapping of I/O APIC interrupts and PCI messages.
//!
//! Not modelled:
//! - the fault and invalidation completion interrupts. FECTL.IP stays set
//!   instead, and programming their messages shows up as a gap;
//! - fault records for blocked interrupts. The last one is in the summary;
//! - caching, so a missing invalidation goes unnoticed.

use std::cell::{Cell, RefCell};
use std::ops::RangeInclusive;

use femu_bus::{Device, Latch, Memory, NextTick, Ram, Reg, Width};
use femu_pc::ioapic::IoApic;
use femu_pc::lapic::{Destination, msi_vector};
use femu_pci::Bdf;
use tock_registers::fields::FieldValue;
use tock_registers::register_bitfields;

/// Size of the register window an engine BAR maps.
pub const LEN: u64 = 0x1000;

register_bitfields![u32,
    /// GCMD, and GSTS with the status of each command at the same position.
    GLOBAL [
        /// Translation enable.
        TE OFFSET(31) NUMBITS(1) [],
        /// Set root table pointer.
        SRTP OFFSET(30) NUMBITS(1) [],
        /// Queued invalidation enable.
        QIE OFFSET(26) NUMBITS(1) [],
        /// Interrupt remapping enable.
        IRE OFFSET(25) NUMBITS(1) [],
        /// Set interrupt remapping table pointer.
        SIRTP OFFSET(24) NUMBITS(1) [],
        /// Compatibility format interrupts pass.
        CFI OFFSET(23) NUMBITS(1) []
    ],
    FSTS [
        /// Primary fault overflow.
        PFO OFFSET(0) NUMBITS(1) [],
        /// Primary pending fault: the F bit of the fault record.
        PPF OFFSET(1) NUMBITS(1) [],
        /// Invalidation queue error.
        IQE OFFSET(4) NUMBITS(1) []
    ],
    FECTL [
        /// Interrupt mask.
        IM OFFSET(31) NUMBITS(1) [],
        /// Interrupt pending.
        IP OFFSET(30) NUMBITS(1) []
    ],
    PMEN [
        /// Enable protected memory.
        EPM OFFSET(31) NUMBITS(1) [],
        /// Protected region status.
        PRS OFFSET(0) NUMBITS(1) []
    ],
    ICS [
        /// Invalidation wait descriptor complete.
        IWC OFFSET(0) NUMBITS(1) []
    ]
];

register_bitfields![u64,
    CAP [
        /// Domain IDs have 4 + 2 * ND bits.
        ND OFFSET(0) NUMBITS(3) [],
        SAGAW OFFSET(8) NUMBITS(5) [],
        /// Super pages: bit 0 for 2 MiB, bit 1 for 1 GiB.
        SLLPS OFFSET(34) NUMBITS(4) []
    ],
    ECAP [
        /// Pass-through contexts.
        PT OFFSET(6) NUMBITS(1) []
    ],
    CCMD [
        /// Invalidate the context cache.
        ICC OFFSET(63) NUMBITS(1) [],
        /// Granularity requested, and performed.
        CIRG OFFSET(61) NUMBITS(2) [],
        CAIG OFFSET(59) NUMBITS(2) []
    ],
    IOTLB [
        /// Invalidate the IOTLB.
        IVT OFFSET(63) NUMBITS(1) [],
        /// Granularity requested, and performed.
        IIRG OFFSET(60) NUMBITS(2) [],
        IAIG OFFSET(57) NUMBITS(2) []
    ],
    IQA [
        /// The queue has 1 << QS pages.
        QS OFFSET(0) NUMBITS(3) []
    ],
    IRTA [
        /// Extended interrupt mode: destinations are 32-bit x2APIC IDs.
        EIME OFFSET(11) NUMBITS(1) [],
        /// The table has 2 << S entries.
        S OFFSET(0) NUMBITS(4) []
    ],
    /// The upper half of the fault record.
    FRCD [
        F OFFSET(63) NUMBITS(1) [],
        /// The request was a read.
        T OFFSET(62) NUMBITS(1) [],
        FR OFFSET(32) NUMBITS(8) [],
        SID OFFSET(0) NUMBITS(16) []
    ],
    ROOT_ENTRY [
        P OFFSET(0) NUMBITS(1) []
    ],
    CONTEXT_LOW [
        P OFFSET(0) NUMBITS(1) [],
        /// Fault processing disable.
        FPD OFFSET(1) NUMBITS(1) [],
        /// Translation type.
        T OFFSET(2) NUMBITS(2) [
            Translated = 0,
            PassThrough = 2
        ]
    ],
    CONTEXT_HIGH [
        /// Address width: tables of AW + 2 levels.
        AW OFFSET(0) NUMBITS(3) []
    ],
    PAGE_ENTRY [
        R OFFSET(0) NUMBITS(1) [],
        W OFFSET(1) NUMBITS(1) [],
        /// Super page, above the last level.
        SP OFFSET(7) NUMBITS(1) []
    ],
    /// The lower half of an interrupt remapping table entry.
    IRTE_LOW [
        P OFFSET(0) NUMBITS(1) [],
        /// Destination mode: logical.
        DM OFFSET(2) NUMBITS(1) [],
        /// Delivery mode.
        DLM OFFSET(5) NUMBITS(3) [],
        VECTOR OFFSET(16) NUMBITS(8) [],
        DST OFFSET(32) NUMBITS(32) []
    ],
    /// The upper half: which requesters may use the entry.
    IRTE_HIGH [
        SID OFFSET(0) NUMBITS(16) [],
        /// Function bits of SID to ignore.
        SQ OFFSET(16) NUMBITS(2) [],
        /// Source validation type.
        SVT OFFSET(18) NUMBITS(2) [
            None = 0,
            RequesterId = 1,
            BusRange = 2
        ]
    ],
    /// An I/O APIC redirection entry in remappable format.
    REMAPPABLE [
        VECTOR OFFSET(0) NUMBITS(8) [],
        /// Bit 15 of the interrupt index.
        INDEX_HIGH OFFSET(11) NUMBITS(1) [],
        /// Set in this format, clear in compatibility format.
        FORMAT OFFSET(48) NUMBITS(1) [],
        INDEX OFFSET(49) NUMBITS(15) []
    ],
    /// The address of an interrupt message in remappable format.
    MESSAGE [
        /// Bit 15 of the handle.
        HANDLE_HIGH OFFSET(2) NUMBITS(1) [],
        /// The data has a subhandle to add to the handle.
        SHV OFFSET(3) NUMBITS(1) [],
        /// Set in this format, clear in compatibility format.
        FORMAT OFFSET(4) NUMBITS(1) [],
        HANDLE OFFSET(5) NUMBITS(15) [],
        /// FEEh, or it is no interrupt.
        IDENTIFIER OFFSET(20) NUMBITS(44) []
    ],
    /// The lower half of an invalidation queue descriptor.
    DESCRIPTOR [
        TYPE OFFSET(0) NUMBITS(4) [
            ContextCache = 1,
            Iotlb = 2,
            InterruptEntryCache = 4,
            Wait = 5
        ],
        /// Context cache and IOTLB: granularity, where 0 is reserved.
        G OFFSET(4) NUMBITS(2) [],
        /// Wait: set ICS.IWC.
        IF OFFSET(4) NUMBITS(1) [],
        /// Wait: write the status data.
        SW OFFSET(5) NUMBITS(1) [],
        STATUS_DATA OFFSET(32) NUMBITS(32) []
    ]
];

/// Bits of a register or table entry that hold the address of a page. The
/// processor has 36 address bits, and those above are reserved.
const PAGE_ADDRESS: u64 = 0xf_ffff_f000;
/// Bits 51:36 of a page table entry are reserved, and without ECAP.DT and
/// ECAP.SC so are TM (62) and SNP (11).
const PAGE_ENTRY_RESERVED: u64 = 1 << 62 | 0x000f_fff0_0000_0000 | 1 << 11;
/// Bits 14:12, 15 (posted interrupts) and 31:24 of an IRTE are reserved.
const IRTE_LOW_RESERVED: u64 = 0xff00_f000;
/// So are bits 127:84.
const IRTE_HIGH_RESERVED: u64 = !0xf_ffff;
/// Offset bits of IQH and IQT.
const QUEUE_OFFSET: u64 = 0x7_fff0;
/// The protected regions have a granularity of 2 MiB. That is a guess: it is
/// not documented for Sandy Bridge, and firmware finds it by writing ones.
const PMR_GRANULE: u64 = 2 << 20;
/// The highest address in the 39 bits of CAP.MGAW.
const HIGHEST_ADDRESS: u64 = (1 << 39) - 1;

/// Why the engine blocked a request (VT-d specification, appendix A).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reason {
    RootNotPresent = 0x1,
    ContextNotPresent = 0x2,
    ContextInvalid = 0x3,
    BeyondAddressWidth = 0x4,
    Write = 0x5,
    Read = 0x6,
    PageTableAccess = 0x7,
    RootTableAccess = 0x8,
    ContextTableAccess = 0x9,
    RootReserved = 0xa,
    ContextReserved = 0xb,
    PageTableReserved = 0xc,
    InterruptIndex = 0x21,
    IrteNotPresent = 0x22,
    IrteAccess = 0x23,
    IrteReserved = 0x24,
    CompatibilityBlocked = 0x25,
    SourceId = 0x26,
}

/// What an engine can do. Both have their registers at the same offsets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EngineCaps {
    cap: u64,
    ecap: u64,
}

impl EngineCaps {
    /// The engine for the integrated graphics (GFXVTBAR) of an i5-2540M.
    pub const SANDY_BRIDGE_GFX: Self = Self::new(0x00c0_0000_20e6_0262, 0x00f0_101a);
    /// Its engine for every other device (VTVC0BAR).
    pub const SANDY_BRIDGE_PCH: Self = Self::new(0x00c9_0080_2066_0262, 0x00f0_105a);

    const fn new(cap: u64, ecap: u64) -> Self {
        // CAP.FRO and NFR: one fault record, at 200h. ECAP.IRO: the IOTLB
        // registers are at 100h. CAP.MGAW: 39 bits.
        assert!(cap >> 24 & 0x3ff == 0x20 && cap >> 40 & 0xff == 0);
        assert!(ecap >> 8 & 0x3ff == 0x10);
        assert!(2 << (cap >> 16 & 0x3f) == HIGHEST_ADDRESS + 1);
        Self { cap, ecap }
    }
}

/// A DMA request the engine refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Refusal {
    pub source: Bdf,
    pub address: u64,
    pub write: bool,
    pub why: Why,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Why {
    /// A translation fault, recorded unless the context entry disables that.
    Fault { reason: Reason, record: bool },
    /// The physical address is in a protected memory region.
    Protected,
}

/// One engine: a 4 KiB register window behind a BAR.
#[derive(Device)]
#[device(reset = Self::after_reset)]
pub struct VtdEngine {
    #[reg(0x00, ro, reset = 0x10)]
    ver: Reg<u32>,
    #[reg(0x08, ro, reset = self.caps.cap)]
    cap: Reg<u64, CAP::Register>,
    #[reg(0x10, ro, reset = self.caps.ecap)]
    ecap: Reg<u64, ECAP::Register>,
    #[reg(0x18, write = Self::command)]
    gcmd: Reg<u32, GLOBAL::Register>,
    #[reg(0x1c, ro)]
    gsts: Reg<u32, GLOBAL::Register>,
    #[reg(0x20, mask = PAGE_ADDRESS)]
    rtaddr: Reg<u64>,
    #[reg(0x28, mask = !CCMD::CAIG::SET.value, write = Self::context_command)]
    ccmd: Reg<u64, CCMD::Register>,
    #[reg(0x34, mask = 0, w1c = (FSTS::PFO::SET + FSTS::IQE::SET).value, write = Self::fault_status_written)]
    fsts: Reg<u32, FSTS::Register>,
    #[reg(0x38, mask = FECTL::IM::SET.value, reset = FECTL::IM::SET.value)]
    fectl: Reg<u32, FECTL::Register>,
    #[reg(0x64, mask = PMEN::EPM::SET.value, write = Self::protection_written)]
    pmen: Reg<u32, PMEN::Register>,
    #[reg(0x68, mask = !(PMR_GRANULE as u32 - 1))]
    plmbase: Reg<u32>,
    #[reg(0x6c, mask = !(PMR_GRANULE as u32 - 1))]
    plmlimit: Reg<u32>,
    #[reg(0x70, mask = PAGE_ADDRESS & !(PMR_GRANULE - 1))]
    phmbase: Reg<u64>,
    #[reg(0x78, mask = PAGE_ADDRESS & !(PMR_GRANULE - 1))]
    phmlimit: Reg<u64>,
    #[reg(0x80, ro)]
    iqh: Reg<u64>,
    #[reg(0x88, mask = QUEUE_OFFSET)]
    iqt: Reg<u64>,
    #[reg(0x90, mask = PAGE_ADDRESS | IQA::QS::SET.value)]
    iqa: Reg<u64, IQA::Register>,
    #[reg(0x9c, mask = 0, w1c = ICS::IWC::SET.value)]
    ics: Reg<u32, ICS::Register>,
    #[reg(0xb8, mask = PAGE_ADDRESS | (IRTA::EIME::SET + IRTA::S::SET).value)]
    irta: Reg<u64, IRTA::Register>,
    #[reg(0x100)]
    iva: Reg<u64>,
    #[reg(0x108, mask = !IOTLB::IAIG::SET.value, write = Self::iotlb_command)]
    iotlb: Reg<u64, IOTLB::Register>,
    #[reg(0x200, ro)]
    fault_address: Reg<u64>,
    #[reg(0x208, mask = 0, w1c = FRCD::F::SET.value, write = Self::fault_record_written)]
    fault: Reg<u64, FRCD::Register>,
    /// The registers without a model, such as the interrupt messages.
    #[rest]
    rest: Latch<{ LEN as usize }>,

    caps: EngineCaps,
    /// RTADDR as latched by SRTP.
    root_table: u64,
    /// IRTA as latched by SIRTP.
    interrupt_table: Reg<u64, IRTA::Register>,
    /// What DMA was refused since the last [`Self::collect`].
    refusals: RefCell<Vec<Refusal>>,
    /// The first refusals of the run, and how many there were.
    pub refused: Vec<Refusal>,
    pub refusals_total: u64,
    /// The last interrupt that was blocked in the run, with its index.
    interrupt_blocked: Cell<Option<(u32, Reason)>>,
}

/// How many refusals [`VtdEngine::refused`] keeps.
const REFUSALS_KEPT: usize = 16;

/// A 16-byte table entry or descriptor.
fn load_pair(memory: &dyn Memory, address: u64) -> Option<[u64; 2]> {
    Some([
        memory.get(address, Width::B8)?,
        memory.get(address.checked_add(8)?, Width::B8)?,
    ])
}

fn requester_id(bdf: Bdf) -> u16 {
    u16::from_be_bytes([bdf.bus, bdf.device << 3 | bdf.function])
}

impl VtdEngine {
    pub fn new(caps: EngineCaps) -> Self {
        let mut engine = Self {
            ver: Reg::default(),
            cap: Reg::default(),
            ecap: Reg::default(),
            gcmd: Reg::default(),
            gsts: Reg::default(),
            rtaddr: Reg::default(),
            ccmd: Reg::default(),
            fsts: Reg::default(),
            fectl: Reg::default(),
            pmen: Reg::default(),
            plmbase: Reg::default(),
            plmlimit: Reg::default(),
            phmbase: Reg::default(),
            phmlimit: Reg::default(),
            iqh: Reg::default(),
            iqt: Reg::default(),
            iqa: Reg::default(),
            ics: Reg::default(),
            irta: Reg::default(),
            iva: Reg::default(),
            iotlb: Reg::default(),
            fault_address: Reg::default(),
            fault: Reg::default(),
            rest: Latch::default(),
            caps,
            root_table: 0,
            interrupt_table: Reg::default(),
            refusals: RefCell::default(),
            refused: Vec::new(),
            refusals_total: 0,
            interrupt_blocked: Cell::default(),
        };
        engine.reset();
        engine
    }

    fn after_reset(&mut self) {
        self.root_table = 0;
        self.interrupt_table = Reg::default();
    }

    pub fn translating(&self) -> bool {
        self.gsts.is_set(GLOBAL::TE)
    }

    pub fn protecting(&self) -> bool {
        self.pmen.is_set(PMEN::PRS)
    }

    pub fn remapping_interrupts(&self) -> bool {
        self.gsts.is_set(GLOBAL::IRE)
    }

    fn command(&mut self, _old: u32) {
        if self.gcmd.is_set(GLOBAL::SRTP) {
            self.root_table = self.rtaddr.get();
            self.gsts.modify(GLOBAL::SRTP::SET);
        }
        if self.gcmd.is_set(GLOBAL::SIRTP) {
            self.interrupt_table = self.irta;
            self.gsts.modify(GLOBAL::SIRTP::SET);
        }
        // Done, so that a write to another byte does not do it again.
        self.gcmd.modify(GLOBAL::SRTP::CLEAR + GLOBAL::SIRTP::CLEAR);
        // The rest is on for as long as software keeps it set. The write
        // buffer and the advanced fault log are not in CAP.
        self.gsts.modify(
            GLOBAL::TE.val(self.gcmd.read(GLOBAL::TE))
                + GLOBAL::QIE.val(self.gcmd.read(GLOBAL::QIE))
                + GLOBAL::IRE.val(self.gcmd.read(GLOBAL::IRE))
                + GLOBAL::CFI.val(self.gcmd.read(GLOBAL::CFI)),
        );
        if !self.gsts.is_set(GLOBAL::QIE) {
            self.iqh.set(0);
        }
    }

    /// Nothing is cached, so an invalidation is done at once, as asked for.
    fn context_command(&mut self, _old: u64) {
        if self.ccmd.is_set(CCMD::ICC) {
            let done = CCMD::CAIG.val(self.ccmd.read(CCMD::CIRG));
            self.ccmd.modify(CCMD::ICC::CLEAR + done);
        }
    }

    fn iotlb_command(&mut self, _old: u64) {
        if self.iotlb.is_set(IOTLB::IVT) {
            let done = IOTLB::IAIG.val(self.iotlb.read(IOTLB::IIRG));
            self.iotlb.modify(IOTLB::IVT::CLEAR + done);
        }
    }

    fn protection_written(&mut self, _old: u32) {
        let enabled = self.pmen.read(PMEN::EPM);
        self.pmen.modify(PMEN::PRS.val(enabled));
    }

    fn fault_record_written(&mut self, _old: u64) {
        self.fsts
            .modify(FSTS::PPF.val(self.fault.read(FRCD::F) as u32));
        self.fault_status_written(0);
    }

    /// The interrupt is no longer pending once software cleared its causes.
    fn fault_status_written(&mut self, _old: u32) {
        if self.fsts.get() == 0 {
            self.fectl.modify(FECTL::IP::CLEAR);
        }
    }

    /// Sets a cause of the fault interrupt. It is only sent for the first.
    fn raise_fault_event(&mut self, cause: FieldValue<u32, FSTS::Register>) {
        if self.fsts.get() == 0 {
            self.fectl.modify(FECTL::IP::SET);
        }
        self.fsts.modify(cause);
    }

    /// Accounts for the DMA that was refused since the last time.
    pub fn collect(&mut self) {
        for refusal in self.refusals.take() {
            if let Why::Fault {
                reason,
                record: true,
            } = refusal.why
            {
                self.record_fault(&refusal, reason);
            }
            self.refusals_total += 1;
            if self.refused.len() < REFUSALS_KEPT {
                self.refused.push(refusal);
            }
        }
    }

    fn record_fault(&mut self, refusal: &Refusal, reason: Reason) {
        // Until software clears the overflow, no fault is recorded.
        if self.fsts.is_set(FSTS::PFO) {
            return;
        }
        if self.fault.is_set(FRCD::F) {
            self.fsts.modify(FSTS::PFO::SET);
            return;
        }
        self.fault_address.set(refusal.address & !0xfff);
        self.fault.write(
            FRCD::F::SET
                + FRCD::T.val((!refusal.write).into())
                + FRCD::FR.val(reason as u64)
                + FRCD::SID.val(requester_id(refusal.source).into()),
        );
        self.raise_fault_event(FSTS::PPF::SET);
    }

    /// Whether the invalidation queue has a descriptor to run.
    fn queue_runs(&self) -> bool {
        self.gsts.is_set(GLOBAL::QIE)
            && !self.fsts.is_set(FSTS::IQE)
            && self.iqh.get() != self.iqt.get()
    }

    /// When [`service`](Self::service) or [`collect`](Self::collect) next has
    /// something to do. Both finish what software or DMA left them.
    pub fn next_tick(&self) -> NextTick {
        if self.queue_runs() || !self.refusals.borrow().is_empty() {
            NextTick::Every
        } else {
            NextTick::OnAccess
        }
    }

    /// Runs the invalidation queue. Does the work that needs memory, so
    /// that a register write does not have to.
    pub fn service(&mut self, ram: &mut Ram) {
        let base = self.iqa.get() & PAGE_ADDRESS;
        let len = 0x1000 << self.iqa.read(IQA::QS);
        while self.queue_runs() {
            let head = self.iqh.get();
            // The tail can be beyond the end of the queue.
            let descriptor = (self.iqt.get() < len)
                .then(|| load_pair(ram, base + head))
                .flatten();
            if descriptor.is_some_and(|descriptor| self.invalidate(ram, descriptor)) {
                self.iqh.set((head + 16) % len);
            } else {
                self.raise_fault_event(FSTS::IQE::SET);
            }
        }
    }

    /// Runs one descriptor, or returns false if it is not valid.
    fn invalidate(&mut self, ram: &mut Ram, [low, high]: [u64; 2]) -> bool {
        match DESCRIPTOR::TYPE.read_as_enum(low) {
            Some(DESCRIPTOR::TYPE::Value::ContextCache | DESCRIPTOR::TYPE::Value::Iotlb) => {
                DESCRIPTOR::G.read(low) != 0
            }
            Some(DESCRIPTOR::TYPE::Value::InterruptEntryCache) => true,
            Some(DESCRIPTOR::TYPE::Value::Wait) => {
                let data = DESCRIPTOR::STATUS_DATA.read(low) as u32;
                if DESCRIPTOR::SW.is_set(low)
                    && ram.store_at(high & !3, &data.to_le_bytes()).is_err()
                {
                    return false;
                }
                if DESCRIPTOR::IF.is_set(low) {
                    self.ics.modify(ICS::IWC::SET);
                }
                true
            }
            None => false,
        }
    }

    /// Where DMA from `source` to `iova` goes; `None` if the engine refuses
    /// it. `memory` holds the tables.
    pub fn translate(
        &self,
        source: Bdf,
        memory: &dyn Memory,
        iova: u64,
        write: bool,
    ) -> Option<u64> {
        let address = if self.translating() {
            self.walk(memory, source, iova, write)
        } else {
            Ok(iova)
        };
        let (address, why) = match address {
            Ok(address) if !self.protects(address) => return Some(address),
            Ok(address) => (address, Why::Protected),
            Err(why) => (iova, why),
        };
        self.refusals.borrow_mut().push(Refusal {
            source,
            address,
            write,
            why,
        });
        None
    }

    /// Whether `address` is in a protected region. With translation on, the
    /// specification only requires the check for pass-through contexts. This
    /// always checks the final address, so that firmware or an operating
    /// system that forgets to turn the regions off is noticed.
    fn protects(&self, address: u64) -> bool {
        self.protecting()
            && self
                .protected_regions()
                .iter()
                .any(|region| region.contains(&address))
    }

    /// PLMBASE to PLMLIMIT and PHMBASE to PHMLIMIT. A base above its limit
    /// makes a region empty.
    fn protected_regions(&self) -> [RangeInclusive<u64>; 2] {
        [
            (self.plmbase.get().into(), self.plmlimit.get().into()),
            (self.phmbase.get(), self.phmlimit.get()),
        ]
        .map(|(base, limit): (u64, u64)| base..=limit | (PMR_GRANULE - 1))
    }

    /// Walks the tables for `iova`.
    fn walk(&self, memory: &dyn Memory, source: Bdf, iova: u64, write: bool) -> Result<u64, Why> {
        let fault = |reason| Why::Fault {
            reason,
            record: true,
        };
        let [bus, devfn] = requester_id(source).to_be_bytes().map(u64::from);

        let [root, root_high] =
            load_pair(memory, self.root_table + bus * 16).ok_or(fault(Reason::RootTableAccess))?;
        if !ROOT_ENTRY::P.is_set(root) {
            return Err(fault(Reason::RootNotPresent));
        }
        if root & !PAGE_ADDRESS != ROOT_ENTRY::P::SET.value || root_high != 0 {
            return Err(fault(Reason::RootReserved));
        }

        let [low, high] = load_pair(memory, (root & PAGE_ADDRESS) + devfn * 16)
            .ok_or(fault(Reason::ContextTableAccess))?;
        // FPD counts whether or not the entry is present.
        let fault = |reason| Why::Fault {
            reason,
            record: !CONTEXT_LOW::FPD.is_set(low),
        };
        if !CONTEXT_LOW::P.is_set(low) {
            return Err(fault(Reason::ContextNotPresent));
        }
        // Only the lowest four bits next to the address have a meaning, and
        // above it AW, four ignored bits and the domain ID.
        let domains = (1 << (4 + 2 * self.cap.read(CAP::ND))) - 1;
        if low & !(PAGE_ADDRESS | 0xf) != 0 || high & !(domains << 8 | 0x7f) != 0 {
            return Err(fault(Reason::ContextReserved));
        }
        let width = CONTEXT_HIGH::AW.read(high);
        if self.cap.read(CAP::SAGAW) >> width & 1 == 0 {
            return Err(fault(Reason::ContextInvalid));
        }
        let levels = width as u32 + 2;
        let translated = match CONTEXT_LOW::T.read_as_enum(low) {
            Some(CONTEXT_LOW::T::Value::Translated) => true,
            Some(CONTEXT_LOW::T::Value::PassThrough) if self.ecap.is_set(ECAP::PT) => false,
            _ => return Err(fault(Reason::ContextInvalid)),
        };
        if iova > HIGHEST_ADDRESS || iova >> (12 + 9 * levels) != 0 {
            return Err(fault(Reason::BeyondAddressWidth));
        }
        if !translated {
            return Ok(iova);
        }

        let mut table = low & PAGE_ADDRESS;
        for level in (0..levels).rev() {
            let shift = 12 + 9 * level;
            let entry = memory
                .get(table + (iova >> shift & 0x1ff) * 8, Width::B8)
                .ok_or(fault(if level + 1 == levels {
                    Reason::ContextInvalid
                } else {
                    Reason::PageTableAccess
                }))?;
            // An entry that allows nothing is not present, and its other bits
            // do not matter. A reserved bit counts before the access rights.
            let present = PAGE_ENTRY::R.is_set(entry) || PAGE_ENTRY::W.is_set(entry);
            let super_page = level > 0 && PAGE_ENTRY::SP.is_set(entry);
            let unsupported = super_page && self.cap.read(CAP::SLLPS) >> (level - 1) & 1 == 0;
            if present && (entry & PAGE_ENTRY_RESERVED != 0 || unsupported) {
                return Err(fault(Reason::PageTableReserved));
            }
            if write && !PAGE_ENTRY::W.is_set(entry) {
                return Err(fault(Reason::Write));
            }
            if !write && !PAGE_ENTRY::R.is_set(entry) {
                return Err(fault(Reason::Read));
            }
            if level == 0 || super_page {
                let page = (1 << shift) - 1;
                return Ok(entry & PAGE_ADDRESS & !page | iova & page);
            }
            table = entry & PAGE_ADDRESS;
        }
        unreachable!("the walk ends at the last level")
    }

    /// The vector that the redirection entry `rte` of the I/O APIC with
    /// requester ID `source` raises on the processor with `apic_id`. `None`
    /// if it goes to others, or the engine blocks it.
    pub fn ioapic_vector_for(
        &self,
        memory: &dyn Memory,
        source: u16,
        rte: u64,
        apic_id: u32,
    ) -> Option<u8> {
        let index = REMAPPABLE::INDEX_HIGH.read(rte) << 15 | REMAPPABLE::INDEX.read(rte);
        let index = REMAPPABLE::FORMAT.is_set(rte).then_some(index as u32);
        let unremapped = IoApic::rte_matches_apic(rte, apic_id).then_some(rte as u8);
        let vector = self.vector_for(memory, source, index, unremapped, apic_id);
        vector.ok().flatten()
    }

    /// The vector that an interrupt message from `source` raises on the
    /// processor with `apic_id`. `None` if it goes to others, and an error if
    /// the engine blocks it.
    pub fn msi_vector_for(
        &self,
        memory: &dyn Memory,
        source: Bdf,
        address: u64,
        data: u16,
        apic_id: u32,
    ) -> Result<Option<u8>, Reason> {
        if MESSAGE::IDENTIFIER.read(address) != 0xfee {
            return Ok(None);
        }
        let handle = MESSAGE::HANDLE_HIGH.read(address) << 15 | MESSAGE::HANDLE.read(address);
        let subhandle = if MESSAGE::SHV.is_set(address) {
            data
        } else {
            0
        };
        let index = handle as u32 + u32::from(subhandle);
        let index = MESSAGE::FORMAT.is_set(address).then_some(index);
        let unremapped = msi_vector(address, data, apic_id);
        self.vector_for(memory, requester_id(source), index, unremapped, apic_id)
    }

    /// The vector that an interrupt from `source` raises on the processor
    /// with `apic_id`: through entry `index` of the interrupt remapping table,
    /// or `unremapped` if it has the compatibility format and that passes.
    fn vector_for(
        &self,
        memory: &dyn Memory,
        source: u16,
        index: Option<u32>,
        unremapped: Option<u8>,
        apic_id: u32,
    ) -> Result<Option<u8>, Reason> {
        let x2apic = self.interrupt_table.is_set(IRTA::EIME);
        let compatible = index.is_none() && self.gsts.is_set(GLOBAL::CFI) && !x2apic;
        if !self.remapping_interrupts() || compatible {
            return Ok(unremapped);
        }
        let entry = index.map_or(Err(Reason::CompatibilityBlocked), |index| {
            self.interrupt_entry(memory, source, index)
        });
        entry
            .map(|(vector, destination)| {
                destination.matches_apic(apic_id, x2apic).then_some(vector)
            })
            .inspect_err(|&reason| {
                let blocked = (index.unwrap_or(0), reason);
                self.interrupt_blocked.set(Some(blocked));
            })
    }

    /// The vector and destination in entry `index` of the interrupt
    /// remapping table, if `source` may use it.
    fn interrupt_entry(
        &self,
        memory: &dyn Memory,
        source: u16,
        index: u32,
    ) -> Result<(u8, Destination), Reason> {
        if u64::from(index) >= 2 << self.interrupt_table.read(IRTA::S) {
            return Err(Reason::InterruptIndex);
        }
        let table = self.interrupt_table.get() & PAGE_ADDRESS;
        let [low, high] =
            load_pair(memory, table + u64::from(index) * 16).ok_or(Reason::IrteAccess)?;
        if !IRTE_LOW::P.is_set(low) {
            return Err(Reason::IrteNotPresent);
        }
        let destination = IRTE_LOW::DST.read(low) as u32;
        // An xAPIC ID is in bits 15:8, and the others are reserved.
        let destination = if self.interrupt_table.is_set(IRTA::EIME) {
            destination
        } else if destination & !0xff00 == 0 {
            destination >> 8
        } else {
            return Err(Reason::IrteReserved);
        };
        if low & IRTE_LOW_RESERVED != 0
            || high & IRTE_HIGH_RESERVED != 0
            || matches!(IRTE_LOW::DLM.read(low), 3 | 6)
        {
            return Err(Reason::IrteReserved);
        }
        let allowed = IRTE_HIGH::SID.read(high) as u16;
        let valid = match IRTE_HIGH::SVT.read_as_enum(high) {
            Some(IRTE_HIGH::SVT::Value::None) => true,
            Some(IRTE_HIGH::SVT::Value::RequesterId) => {
                let ignored = [0, 0b100, 0b110, 0b111][IRTE_HIGH::SQ.read(high) as usize];
                (source ^ allowed) & !ignored == 0
            }
            Some(IRTE_HIGH::SVT::Value::BusRange) => {
                let [first, last] = allowed.to_be_bytes();
                (first..=last).contains(&source.to_be_bytes()[0])
            }
            None => return Err(Reason::IrteReserved),
        };
        if !valid {
            return Err(Reason::SourceId);
        }
        Ok((
            IRTE_LOW::VECTOR.read(low) as u8,
            Destination::from_mode(destination, IRTE_LOW::DM.is_set(low)),
        ))
    }

    /// What software uses the engine for and what it refused, for the report
    /// at the end of a run. Empty if there is nothing to say.
    pub fn summary(&self, label: &str) -> Vec<String> {
        let mut lines = Vec::new();
        if self.translating() {
            let table = self.root_table;
            lines.push(format!(
                "vt-d {label}: DMA remapping on, root table {table:#x}"
            ));
        }
        if self.protecting() {
            let [low, high] = self.protected_regions();
            lines.push(format!(
                "vt-d {label}: protected memory on, low {low:#x?}, high {high:#x?}"
            ));
        }
        if self.remapping_interrupts() {
            lines.push(format!(
                "vt-d {label}: interrupt remapping on, table {:#x}, {} entries",
                self.interrupt_table.get() & PAGE_ADDRESS,
                2 << self.interrupt_table.read(IRTA::S),
            ));
        }
        if let Some((index, reason)) = self.interrupt_blocked.get() {
            lines.push(format!(
                "vt-d {label}: last blocked interrupt: index {index}, {reason:?}"
            ));
        }
        if self.refusals_total > 0 {
            let total = self.refusals_total;
            lines.push(format!(
                "vt-d {label}: refused {total} DMA requests, first:"
            ));
        }
        lines.extend(self.refused.iter().map(|refusal| {
            let Refusal {
                source,
                address,
                write,
                why,
            } = refusal;
            let kind = if *write { "write" } else { "read" };
            format!("  {source} {kind} {address:#x}: {why:?}")
        }));
        lines
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AHCI: Bdf = Bdf::new(0, 0x1f, 2);
    const IOAPIC: u16 = 0xfaf8;
    /// Where [`tables`] has the context entry of [`AHCI`].
    const CONTEXT: u64 = 0x11000 + 0xfa * 16;
    const PRESENT: u64 = 1;
    const FPD: u64 = 1 << 1;
    const READ: u64 = 1;
    const WRITE: u64 = 1 << 1;

    fn engine() -> VtdEngine {
        VtdEngine::new(EngineCaps::SANDY_BRIDGE_PCH)
    }

    fn put(ram: &mut Ram, address: u64, value: u64) {
        ram.store(address as usize, &value.to_le_bytes());
    }

    /// Maps `iova` to `entry` for [`AHCI`] in tables of 3 levels.
    fn tables(ram: &mut Ram, iova: u64, entry: u64) {
        put(ram, 0x10000, 0x11000 | PRESENT);
        put(ram, CONTEXT, 0x12000 | PRESENT);
        put(ram, CONTEXT + 8, 5 << 8 | 1);
        put(ram, 0x12000 + (iova >> 30) * 8, 0x13000 | READ | WRITE);
        let index = |shift: u32| (iova >> shift & 0x1ff) * 8;
        put(ram, 0x13000 + index(21), 0x14000 | READ | WRITE);
        put(ram, 0x14000 + index(12), entry);
    }

    fn command(engine: &mut VtdEngine, command: FieldValue<u32, GLOBAL::Register>) {
        engine.write(0x18, Width::B4, command.value.into());
    }

    fn enable_translation(engine: &mut VtdEngine) {
        engine.write(0x20, Width::B8, 0x10000);
        command(engine, GLOBAL::SRTP::SET);
        command(engine, GLOBAL::TE::SET);
        assert!(engine.translating());
    }

    /// Why a read of `iova` by [`AHCI`] is refused.
    fn why(engine: &mut VtdEngine, ram: &Ram, iova: u64) -> Why {
        assert_eq!(engine.translate(AHCI, ram, iova, false), None);
        engine.collect();
        engine.refused.pop().unwrap().why
    }

    fn fault(reason: Reason) -> Why {
        Why::Fault {
            reason,
            record: true,
        }
    }

    #[test]
    fn protected_regions_report_their_granularity_and_block() {
        let mut e = engine();
        let ram = Ram::new(0);
        e.write(0x6c, Width::B4, 0xffff_ffff);
        assert_eq!(e.read(0x6c, Width::B4), 0xffe0_0000);
        // As firmware does on a 32-bit processor, in two halves.
        e.write(0x78, Width::B4, 0xffff_ffff);
        e.write(0x7c, Width::B4, 0xffff_ffff);
        assert_eq!(e.read(0x78, Width::B8), 0xf_ffe0_0000);

        e.write(0x68, Width::B4, 0);
        e.write(0x6c, Width::B4, 0x1fff_ffff);
        e.write(0x70, Width::B8, 1 << 32);
        e.write(0x78, Width::B8, (5 << 30) - 1);
        assert_eq!(e.translate(AHCI, &ram, 0x1000, true), Some(0x1000));
        e.write(0x64, Width::B4, 1 << 31);
        assert_eq!(e.read(0x64, Width::B4), 1 << 31 | 1);
        for (address, blocked) in [
            (0x1000, true),
            (0x1fff_ffff, true),
            (0x2000_0000, false),
            (0x1_3fff_f000, true),
            (0x1_4000_0000, false),
        ] {
            let through = (!blocked).then_some(address);
            assert_eq!(e.translate(AHCI, &ram, address, true), through);
        }
        e.collect();
        assert_eq!(e.refusals_total, 3);
        assert_eq!(e.read(0x34, Width::B4), 0, "these are not faults");

        // A base above the limit protects nothing.
        e.write(0x68, Width::B4, 0x4000_0000);
        assert_eq!(e.translate(AHCI, &ram, 0x1000, true), Some(0x1000));
    }

    #[test]
    fn translates_and_records_faults() {
        let mut ram = Ram::new(0x20000);
        let mut e = engine();
        tables(&mut ram, 0x4000_3000, 0x7000 | READ);
        enable_translation(&mut e);
        assert_eq!(e.translate(AHCI, &ram, 0x4000_3010, false), Some(0x7010));
        assert_eq!(e.translate(AHCI, &ram, 0x4000_3010, true), None);
        e.collect();
        assert_eq!(e.read(0x34, Width::B4), 2, "PPF");
        assert_eq!(e.read(0x38, Width::B4), 3 << 30, "masked and pending");
        assert_eq!(e.read(0x200, Width::B8), 0x4000_3000);
        assert_eq!(e.read(0x208, Width::B8), 1 << 63 | 5 << 32 | 0xfa);

        // There is one record. Until the overflow is cleared, a free one
        // does not help.
        assert_eq!(why(&mut e, &ram, 0x1000), fault(Reason::Read));
        assert_eq!(e.read(0x34, Width::B4), 3, "PPF and PFO");
        e.write(0x20c, Width::B4, 1 << 31);
        assert_eq!(why(&mut e, &ram, 0x1000), fault(Reason::Read));
        assert_eq!(e.read(0x34, Width::B4), 1, "PFO");
        // Unmasking does not touch the read-only pending bit.
        e.write(0x38, Width::B4, 0);
        assert_eq!(e.read(0x38, Width::B4), 1 << 30);
        e.write(0x34, Width::B4, 1);
        assert_eq!(e.read(0x34, Width::B4), 0);
        assert_eq!(e.read(0x38, Width::B4), 0);
    }

    #[test]
    fn refuses_what_sandy_bridge_does_not_support() {
        let mut ram = Ram::new(0x20000);
        let mut e = engine();
        tables(&mut ram, 0x3000, 0x7000 | READ);
        enable_translation(&mut e);
        let e = &mut e;
        assert_eq!(e.translate(AHCI, &ram, 0x3000, false), Some(0x7000));

        put(&mut ram, CONTEXT + 8, 5 << 8 | 2);
        assert_eq!(why(e, &ram, 0x3000), fault(Reason::ContextInvalid), "AW");
        put(&mut ram, CONTEXT + 8, 0x100 << 8 | 1);
        let nine_bits = "a domain ID has 8 bits";
        assert_eq!(
            why(e, &ram, 0),
            fault(Reason::ContextReserved),
            "{nine_bits}"
        );
        put(&mut ram, CONTEXT + 8, 5 << 8 | 1);
        assert_eq!(why(e, &ram, 1 << 39), fault(Reason::BeyondAddressWidth));
        put(&mut ram, 0x13000, 1 << 7 | READ);
        assert_eq!(why(e, &ram, 0x3000), fault(Reason::PageTableReserved));
        put(&mut ram, 0x13000, 0x14000 | 1 << 11);
        assert_eq!(why(e, &ram, 0x3000), fault(Reason::Read), "not present");
        put(&mut ram, 0x13000, 0x14000 | 1 << 11 | WRITE);
        let snoop = "no snoop control";
        assert_eq!(
            why(e, &ram, 0x3000),
            fault(Reason::PageTableReserved),
            "{snoop}"
        );

        // Tables that are not in memory, from the last to the first.
        put(&mut ram, 0x13000, 1 << 32 | READ);
        assert_eq!(why(e, &ram, 0x3000), fault(Reason::PageTableAccess));
        put(&mut ram, CONTEXT, 1 << 32 | PRESENT);
        assert_eq!(why(e, &ram, 0x3000), fault(Reason::ContextInvalid));
        put(&mut ram, 0x10000, 1 << 32 | PRESENT);
        assert_eq!(why(e, &ram, 0x3000), fault(Reason::ContextTableAccess));
        assert_eq!(why(e, &Ram::new(0), 0x3000), fault(Reason::RootTableAccess));
    }

    #[test]
    fn pass_through_and_disabled_fault_recording() {
        let mut ram = Ram::new(0x20000);
        tables(&mut ram, 0x3000, 0);
        put(&mut ram, CONTEXT, 2 << 2 | PRESENT);
        let mut e = engine();
        enable_translation(&mut e);
        assert_eq!(
            e.translate(AHCI, &ram, 0x1234_5678, true),
            Some(0x1234_5678)
        );
        let mut graphics = VtdEngine::new(EngineCaps::SANDY_BRIDGE_GFX);
        enable_translation(&mut graphics);
        let reason = fault(Reason::ContextInvalid);
        assert_eq!(why(&mut graphics, &ram, 0x3000), reason, "no ECAP.PT");

        // FPD holds in an entry that is not present, too.
        for (entry, reason) in [
            (0x12000 | FPD | PRESENT, Reason::Read),
            (FPD, Reason::ContextNotPresent),
        ] {
            put(&mut ram, CONTEXT, entry);
            let record = false;
            assert_eq!(why(&mut e, &ram, 0x3000), Why::Fault { reason, record });
        }
        assert_eq!(e.read(0x34, Width::B4), 0);
    }

    #[test]
    fn the_invalidation_queue_stops_at_an_error() {
        let mut ram = Ram::new(0x40000);
        let mut e = engine();
        e.write(0x90, Width::B8, 0x20000);
        command(&mut e, GLOBAL::QIE::SET);
        // A global IOTLB invalidation, a wait that writes 0xabcd and sets
        // IWC, and an invalidation without a granularity.
        put(&mut ram, 0x20000, 1 << 4 | 2);
        put(&mut ram, 0x20010, 0xabcd << 32 | 1 << 5 | 1 << 4 | 5);
        put(&mut ram, 0x20018, 0x30000);
        put(&mut ram, 0x20020, 1);
        e.write(0x88, Width::B8, 0x20);
        e.service(&mut ram);
        assert_eq!(e.read(0x80, Width::B8), 0x20);
        assert_eq!(ram.get(0x30000, Width::B4), Some(0xabcd));
        assert_eq!(e.read(0x9c, Width::B4), 1);

        e.write(0x88, Width::B8, 0x30);
        e.service(&mut ram);
        assert_eq!(e.read(0x80, Width::B8), 0x20, "the head stays there");
        assert_eq!(e.read(0x34, Width::B4), 1 << 4);
        // Software replaces it. The queue goes on once it cleared the error.
        put(&mut ram, 0x20020, 1 << 4 | 1);
        e.service(&mut ram);
        assert_eq!(e.read(0x80, Width::B8), 0x20);
        e.write(0x34, Width::B4, 1 << 4);
        e.service(&mut ram);
        assert_eq!(e.read(0x80, Width::B8), 0x30);

        // The queue has one page, which this tail is not in.
        e.write(0x88, Width::B8, 0x1000);
        e.service(&mut ram);
        assert_eq!(e.read(0x34, Width::B4), 1 << 4);
        command(&mut e, GLOBAL::QIE::CLEAR);
        assert_eq!(e.read(0x80, Width::B8), 0);
    }

    #[test]
    fn interrupt_remapping_checks_the_table() {
        let mut e = engine();
        let mut ram = Ram::new(0x20000);
        let vector =
            |e: &VtdEngine, ram: &Ram, rte, apic_id| e.ioapic_vector_for(ram, IOAPIC, rte, apic_id);
        let remappable = |index: u64| 1 << 48 | (index & 0x7fff) << 49 | (index >> 15) << 11;
        let to_apic_3 = 3 << 56 | 0x51;
        assert_eq!(vector(&e, &ram, to_apic_3, 3), Some(0x51), "still off");

        // A table of 4 entries, with xAPIC destinations.
        e.write(0xb8, Width::B8, 0x10000 | 1);
        command(&mut e, GLOBAL::SIRTP::SET);
        command(&mut e, GLOBAL::IRE::SET + GLOBAL::CFI::SET);
        assert_eq!(vector(&e, &ram, to_apic_3, 3), Some(0x51));
        command(&mut e, GLOBAL::IRE::SET);

        let entry = |vector: u64, destination: u64| destination << 32 | vector << 16 | PRESENT;
        let requester = 1 << 18 | u64::from(IOAPIC);
        put(&mut ram, 0x10000, entry(0x31, 2 << 8));
        put(&mut ram, 0x10008, requester);
        // The vector field of the redirection entry does not matter.
        assert_eq!(vector(&e, &ram, remappable(0) | 9, 2), Some(0x31));
        assert_eq!(vector(&e, &ram, remappable(0) | 9, 0), None);
        assert_eq!(e.interrupt_blocked.get(), None, "it goes elsewhere");
        // Any requester on the buses from F0h to FFh.
        put(&mut ram, 0x10008, 2 << 18 | 0xf0ff);
        assert_eq!(vector(&e, &ram, remappable(0), 2), Some(0x31));

        let blocked = |e: &VtdEngine, ram: &Ram, rte| {
            assert_eq!(vector(e, ram, rte, 2), None);
            e.interrupt_blocked.take().unwrap()
        };
        for (low, high, reason) in [
            (entry(0x31, 2 << 8), 1 << 18 | 0xf0f8, Reason::SourceId),
            (entry(0x31, 2 << 8), 2 << 18 | 0xfbff, Reason::SourceId),
            (entry(0x31, 2 << 8), 3 << 18, Reason::IrteReserved),
            (entry(0x31, 2), requester, Reason::IrteReserved),
            // A posted interrupt.
            (
                entry(0x31, 2 << 8) | 1 << 15,
                requester,
                Reason::IrteReserved,
            ),
            (0, requester, Reason::IrteNotPresent),
        ] {
            put(&mut ram, 0x10000, low);
            put(&mut ram, 0x10008, high);
            assert_eq!(blocked(&e, &ram, remappable(0)), (0, reason));
        }
        let index = |index| (index, Reason::InterruptIndex);
        assert_eq!(blocked(&e, &ram, remappable(4)), index(4));
        assert_eq!(blocked(&e, &ram, remappable(0x8000)), index(0x8000));
        let compatibility = (0, Reason::CompatibilityBlocked);
        assert_eq!(blocked(&e, &ram, to_apic_3), compatibility);

        // With x2APIC destinations, compatibility format never passes.
        e.write(0xb8, Width::B8, 0x10000 | 1 << 11 | 1);
        command(&mut e, GLOBAL::SIRTP::SET);
        command(&mut e, GLOBAL::IRE::SET + GLOBAL::CFI::SET);
        assert_eq!(blocked(&e, &ram, to_apic_3), compatibility);
        // Logical: bit 2 of cluster 1.
        put(&mut ram, 0x10000, entry(0x31, 0x0001_0004) | 1 << 2);
        assert_eq!(vector(&e, &ram, remappable(0), 0x12), Some(0x31));
        assert_eq!(vector(&e, &ram, remappable(0), 2), None);
    }

    #[test]
    fn messages_are_remapped_by_handle_and_subhandle() {
        let mut e = engine();
        let mut ram = Ram::new(0x20000);
        let vector = |e: &VtdEngine, ram: &Ram, address, data, apic_id| {
            e.msi_vector_for(ram, AHCI, address, data, apic_id)
        };
        let to_apic_2 = 0xfee0_2000;
        assert_eq!(vector(&e, &ram, to_apic_2, 0x51, 2), Ok(Some(0x51)), "off");

        // A table of 4 entries. Entry 3 has vector 0x41 for APIC 2.
        e.write(0xb8, Width::B8, 0x10000 | 1);
        command(&mut e, GLOBAL::SIRTP::SET);
        command(&mut e, GLOBAL::IRE::SET);
        put(&mut ram, 0x10030, 2 << 40 | 0x41 << 16 | PRESENT);
        put(&mut ram, 0x10038, 1 << 18 | 0xfa);
        let blocked = Err(Reason::CompatibilityBlocked);
        assert_eq!(vector(&e, &ram, to_apic_2, 0x51, 2), blocked);
        let remappable = |handle: u64| 0xfee0_0010 | handle << 5;
        const SHV: u64 = 1 << 3;
        for (address, data) in [
            (remappable(3), 9),
            (remappable(3) | SHV, 0),
            (remappable(1) | SHV, 2),
        ] {
            assert_eq!(vector(&e, &ram, address, data, 2), Ok(Some(0x41)));
            assert_eq!(vector(&e, &ram, address, data, 0), Ok(None));
        }
        // Handle bit 15, the end of the table, and a sum that does not wrap.
        for (address, data) in [
            (remappable(3) | 1 << 2, 0),
            (remappable(4), 0),
            (remappable(0x7fff) | 1 << 2 | SHV, 4),
        ] {
            let outside = Err(Reason::InterruptIndex);
            assert_eq!(vector(&e, &ram, address, data, 2), outside);
        }
        put(&mut ram, 0x10038, 1 << 18 | 0xfb);
        let foreign = Err(Reason::SourceId);
        assert_eq!(vector(&e, &ram, remappable(3), 0, 2), foreign);
    }
}
