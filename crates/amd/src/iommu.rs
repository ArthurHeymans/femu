//! AMD-Vi (IOMMU) MMIO model shared by Phoenix and Zeppelin chipsets.
//!
//! Implements Device Table translation, Command Buffer execution
//! (`COMPLETION_WAIT`), Control/Status/EFR registers, and IOAPIC Interrupt
//! Remapping Table Entry (IRTE) lookup for both 32-bit legacy and 128-bit
//! Guest Virtual APIC (GA) formats.

use femu_bus::{
    Device, DmaBus, DmaPort, DmaTranslator, DmaViolation, Fixed, Memory, Ram, Reg, Translated,
    Width,
};
use femu_pc::lapic::Destination;
use femu_pci::{CMD_BUS_MASTER, Header, PciDma, PciEndpoint};
use tock_registers::register_bitfields;

register_bitfields![u64,
    Efr [
        XT_SUP OFFSET(2) NUMBITS(1) [],
        IA_SUP OFFSET(6) NUMBITS(1) [],
        GA_SUP OFFSET(7) NUMBITS(1) [],
    ],
    Control [
        IOMMU_EN OFFSET(0) NUMBITS(1) [],
        EVT_LOG_EN OFFSET(2) NUMBITS(1) [],
        CMD_BUF_EN OFFSET(12) NUMBITS(1) [],
        GA_EN OFFSET(17) NUMBITS(1) [],
        XT_EN OFFSET(50) NUMBITS(1) [],
    ],
    Status [
        COM_WAIT_INT OFFSET(2) NUMBITS(1) [],
        EVT_LOG_RUN OFFSET(3) NUMBITS(1) [],
        CMD_BUF_RUN OFFSET(4) NUMBITS(1) [],
    ],
    Dte0 [
        VALID OFFSET(0) NUMBITS(1) [],
        TV OFFSET(1) NUMBITS(1) [],
        MODE OFFSET(9) NUMBITS(3) [],
        ROOT OFFSET(12) NUMBITS(40) [],
        IR OFFSET(61) NUMBITS(1) [],
        IW OFFSET(62) NUMBITS(1) [],
    ],
    Dte2 [
        IV OFFSET(0) NUMBITS(1) [],
        INT_TAB_LEN OFFSET(1) NUMBITS(4) [],
        INT_CTL OFFSET(60) NUMBITS(2) [
            Abort = 0,
            ForwardUnmapped = 1,
            Remap = 2,
        ],
    ],
    /// First quadword of a command buffer entry.
    Command [
        COMPLETION_STORE OFFSET(0) NUMBITS(1) [],
        COMPLETION_INT OFFSET(1) NUMBITS(1) [],
        OPCODE OFFSET(60) NUMBITS(4) [
            CompletionWait = 1,
        ],
    ],
    Pte [
        PRESENT OFFSET(0) NUMBITS(1) [],
        NEXT_LEVEL OFFSET(9) NUMBITS(3) [
            Page = 0,
            /// The low address bits encode the size of the page.
            SizedPage = 7,
        ],
    ],
    IrteGaLo [
        REMAP_EN OFFSET(0) NUMBITS(1) [],
        DEST_MODE OFFSET(6) NUMBITS(1) [],
        DEST_LO OFFSET(8) NUMBITS(24) [],
        DEST_LEGACY OFFSET(8) NUMBITS(8) [],
    ],
    IrteGaHi [
        VECTOR OFFSET(0) NUMBITS(8) [],
        DEST_HI OFFSET(56) NUMBITS(8) [],
    ],
];

register_bitfields![u32,
    Irte32 [
        REMAP_EN OFFSET(0) NUMBITS(1) [],
        DEST_MODE OFFSET(6) NUMBITS(1) [],
        DEST OFFSET(8) NUMBITS(8) [],
        VECTOR OFFSET(16) NUMBITS(8) [],
    ],
];

/// Bits 51:12, the address in table pointers, DTEs and PTEs.
const ADDRESS: u64 = 0x000f_ffff_ffff_f000;
/// Bits 51:3, where `COMPLETION_WAIT` stores its data.
const COMPLETION_ADDRESS: u64 = 0x000f_ffff_ffff_fff8;

/// Legacy Extended Feature Register (`0x0030`) default: `IASup=1` (bit 6,
/// `INVALIDATE_IOMMU_ALL`), `HATS=0` (4-level host page tables), `GATS=0`
/// (4-level guest page tables).
const EFR_DEFAULT: u64 = Efr::IA_SUP::SET.value;

/// Extended Feature Register bits for x2APIC interrupt remapping on SP5/Turin:
/// `XTSup=1` (bit 2), `IASup=1` (bit 6), `GASup=1` (bit 7).
pub const EFR_X2APIC: u64 =
    Efr::GA_SUP::SET.value | Efr::IA_SUP::SET.value | Efr::XT_SUP::SET.value;

/// Encode an MSI message `(addr, data)` into the 64-bit redirection-entry
/// format expected by [`AmdIommu::resolve_ioapic_vector_for`].
pub(crate) fn msi_rte(addr: u64, data: u16) -> u64 {
    ((addr >> 12) & 0xff) << 56 | (addr & 4) << 9 | u64::from(data & 0x7ff)
}

/// Resolves an endpoint's pending PCI MSI vector through an IOMMU lookup callback.
pub(crate) fn resolve_pci_msi(
    pci: &femu_pci::PcieFunction,
    ram: &mut Ram,
    dev_id: u16,
    apic_id: u32,
    resolve: impl FnOnce(&mut Ram, u16, u64, u32) -> Option<u8>,
) -> Option<u8> {
    if pci.header.command.get() & femu_pci::CMD_BUS_MASTER == 0 {
        return None;
    }
    let (addr, data) = pci.msi_message()?;
    if addr >> 20 != 0xfee {
        return None;
    }
    resolve(ram, dev_id, msi_rte(addr, data), apic_id)
}

/// Interrupt Remapping Table Entry format selected by Control `GAEn` (bit 17)
/// and `XTEn` (bit 50).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IrteFormat {
    /// 32-bit legacy IRTE (`GAEn=0`): `RemapEn` at bit 0, `Vector` at bits 23:16.
    Legacy32,
    /// 128-bit Guest Virtual APIC IRTE (`GAEn=1`, `XTEn=0`): 8-bit xAPIC destination.
    Ga128,
    /// 128-bit GA IRTE with x2APIC mode enabled (`GAEn=1`, `XTEn=1`): 32-bit destination.
    Ga128Xt,
}

enum IrteLookup {
    PassThrough,
    Blocked,
    Remapped {
        vector: u8,
        dest: Destination,
        x2apic: bool,
    },
}

/// Outcome of resolving an IOAPIC redirection entry through the AMD IOMMU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RemapResult {
    /// IOMMU disabled or DTE passes interrupts through unmapped.
    PassThrough,
    /// Interrupt remapped to the returned target vector.
    Remapped(u8),
    /// Interrupt aborted by DTE `IntCtl`, out-of-range index, or disabled IRTE.
    Blocked,
}

impl RemapResult {
    /// Returns the deliverable interrupt vector, or `None` when blocked.
    pub fn vector(self, raw_rte: u64) -> Option<u8> {
        match self {
            Self::PassThrough => Some((raw_rte & 0xff) as u8),
            Self::Remapped(v) => Some(v),
            Self::Blocked => None,
        }
    }
}

/// AMD IOMMU MMIO register bank.
pub struct AmdIommu {
    efr: u64,
    dev_tab_base: u64,
    cmd_buf_base: u64,
    evt_log_base: u64,
    control: u64,
    cmd_head: u64,
    cmd_tail: u64,
    evt_head: u64,
    evt_tail: u64,
    status: u64,
    /// It stopped at a command it could not read. CmdBufEn starts it again.
    halted: bool,
    /// For its own accesses: commands and their completions.
    dma: DmaBus,
}

impl Default for AmdIommu {
    fn default() -> Self {
        Self::with_efr(EFR_DEFAULT)
    }
}

impl AmdIommu {
    /// Creates an AMD IOMMU advertising the given Extended Feature Register (`0x0030`).
    pub fn with_efr(efr: u64) -> Self {
        Self {
            efr,
            dev_tab_base: 0,
            cmd_buf_base: 0,
            evt_log_base: 0,
            control: 0,
            cmd_head: 0,
            cmd_tail: 0,
            evt_head: 0,
            evt_tail: 0,
            status: 0,
            halted: false,
            dma: DmaBus::default(),
        }
    }

    fn reg_mut(&mut self, aligned: u64) -> Option<&mut u64> {
        match aligned {
            0x0000 => Some(&mut self.dev_tab_base),
            0x0008 => Some(&mut self.cmd_buf_base),
            0x0010 => Some(&mut self.evt_log_base),
            0x0018 => Some(&mut self.control),
            0x2000 => Some(&mut self.cmd_head),
            0x2008 => Some(&mut self.cmd_tail),
            0x2010 => Some(&mut self.evt_head),
            0x2018 => Some(&mut self.evt_tail),
            0x2020 => Some(&mut self.status),
            _ => None,
        }
    }

    fn control(&self) -> Reg<u64, Control::Register> {
        Reg::new(self.control)
    }

    fn iommu_enabled(&self) -> bool {
        self.control().is_set(Control::IOMMU_EN)
    }

    fn irte_format(&self) -> IrteFormat {
        let ctrl = self.control();
        let efr = Reg::<u64, Efr::Register>::new(self.efr);
        if ctrl.is_set(Control::GA_EN) {
            if ctrl.is_set(Control::XT_EN) && efr.is_set(Efr::XT_SUP) {
                IrteFormat::Ga128Xt
            } else {
                IrteFormat::Ga128
            }
        } else {
            IrteFormat::Legacy32
        }
    }

    fn lookup_irte(&self, ram: &mut Ram, dev_id: u16, rte: u64) -> IrteLookup {
        if !self.iommu_enabled() {
            return IrteLookup::PassThrough;
        }
        let dte_base = self.dev_tab_base & ADDRESS;
        if dte_base == 0 {
            return IrteLookup::PassThrough;
        }
        let dte2_raw = ram.read(dte_base + u64::from(dev_id) * 32 + 16, Width::B8);
        let dte2 = Reg::<u64, Dte2::Register>::new(dte2_raw);
        if !dte2.is_set(Dte2::IV) {
            // IV (Interrupt Valid) is clear: pass through raw vector.
            return IrteLookup::PassThrough;
        }
        match dte2.read_as_enum(Dte2::INT_CTL) {
            Some(Dte2::INT_CTL::Value::ForwardUnmapped) => return IrteLookup::PassThrough,
            Some(Dte2::INT_CTL::Value::Remap) => {}
            _ => return IrteLookup::Blocked,
        }
        let max_entries = 1u64 << dte2.read(Dte2::INT_TAB_LEN).min(11);
        // AMD IOMMU spec §2.2.5.1: IOAPIC RTE bits [10:0] carry the 11-bit IRTE index.
        let idx = rte & 0x7ff;
        let root = dte2_raw & 0x000f_ffff_ffff_ffc0;
        if idx >= max_entries || root == 0 {
            return IrteLookup::Blocked;
        }
        match self.irte_format() {
            IrteFormat::Legacy32 => {
                let irte =
                    Reg::<u32, Irte32::Register>::new(ram.read(root + idx * 4, Width::B4) as u32);
                if !irte.is_set(Irte32::REMAP_EN) {
                    return IrteLookup::Blocked;
                }
                IrteLookup::Remapped {
                    vector: irte.read(Irte32::VECTOR) as u8,
                    dest: Destination::from_mode(
                        irte.read(Irte32::DEST),
                        irte.is_set(Irte32::DEST_MODE),
                    ),
                    x2apic: false,
                }
            }
            fmt @ (IrteFormat::Ga128 | IrteFormat::Ga128Xt) => {
                let lo = Reg::<u64, IrteGaLo::Register>::new(ram.read(root + idx * 16, Width::B8));
                let hi =
                    Reg::<u64, IrteGaHi::Register>::new(ram.read(root + idx * 16 + 8, Width::B8));
                if !lo.is_set(IrteGaLo::REMAP_EN) {
                    return IrteLookup::Blocked;
                }
                let x2apic = fmt == IrteFormat::Ga128Xt;
                // Linux `struct irte_ga`: XT mode packs dest[23:0] in lo[31:8], dest[31:24] in hi[63:56].
                let dest = if x2apic {
                    (lo.read(IrteGaLo::DEST_LO) | (hi.read(IrteGaHi::DEST_HI) << 24)) as u32
                } else {
                    lo.read(IrteGaLo::DEST_LEGACY) as u32
                };
                IrteLookup::Remapped {
                    vector: hi.read(IrteGaHi::VECTOR) as u8,
                    dest: Destination::from_mode(dest, lo.is_set(IrteGaLo::DEST_MODE)),
                    x2apic,
                }
            }
        }
    }

    pub fn process_commands(&mut self, memory: &mut dyn Memory) {
        if !self.command_buffer_runs() {
            return;
        }
        let len_exp = ((self.cmd_buf_base >> 56) & 0xf).clamp(8, 15);
        // The pointers count commands of 16 bytes.
        let buf_mask = ((1u64 << len_exp) * 16) - 16;
        if (self.cmd_head & buf_mask) == (self.cmd_tail & buf_mask) {
            return;
        }
        let base = self.cmd_buf_base & ADDRESS;
        if base == 0 {
            self.cmd_head = self.cmd_tail;
            return;
        }
        for _ in 0..1024 {
            let head = self.cmd_head & buf_mask;
            let tail = self.cmd_tail & buf_mask;
            if head == tail {
                break;
            }
            let addr = base + head;
            let mut port = DmaPort::new(memory, true);
            let mut dma = self.dma.view(&mut port);
            let mut raw = [0; 16];
            if !dma.read_bytes("iommu command", addr, 16, &mut raw) {
                // 48882 2.5.7: it stops, and the head stays where it is.
                self.halted = true;
                break;
            }
            let raw = u128::from_le_bytes(raw);
            let command = Reg::<u64, Command::Register>::new(raw as u64);
            if command.matches_all(Command::OPCODE::CompletionWait) {
                if command.is_set(Command::COMPLETION_STORE) {
                    let store = command.get() & COMPLETION_ADDRESS;
                    dma.write_u64("iommu completion", store, 8, (raw >> 64) as u64);
                }
                if command.is_set(Command::COMPLETION_INT) {
                    self.status |= Status::COM_WAIT_INT::SET.value;
                }
            }
            self.cmd_head = (head + 16) & buf_mask;
        }
    }

    fn command_buffer_runs(&self) -> bool {
        self.iommu_enabled() && self.control().is_set(Control::CMD_BUF_EN) && !self.halted
    }

    /// Commands and completions that were not in memory.
    pub fn take_violations(&mut self) -> Vec<DmaViolation> {
        self.dma.take_violations()
    }

    /// Resolve an IOAPIC redirection-table entry through the AMD IOMMU
    /// Interrupt Remapping Table for `dev_id`.
    pub fn remap_ioapic_rte(&self, ram: &mut Ram, dev_id: u16, rte: u64) -> RemapResult {
        match self.lookup_irte(ram, dev_id, rte) {
            IrteLookup::PassThrough => RemapResult::PassThrough,
            IrteLookup::Blocked => RemapResult::Blocked,
            IrteLookup::Remapped { vector, .. } => RemapResult::Remapped(vector),
        }
    }

    /// Resolve an IOAPIC redirection-table entry directly to `Option<u8>` for `IoApic::*_with`.
    pub fn resolve_ioapic_vector(&self, ram: &mut Ram, dev_id: u16, rte: u64) -> Option<u8> {
        self.remap_ioapic_rte(ram, dev_id, rte).vector(rte)
    }

    /// Resolve an IOAPIC redirection-table entry targeted at `apic_id`.
    /// When interrupt remapping is active for `dev_id`, checks the IRTE's own
    /// destination and destination-mode fields; on pass-through, checks the raw RTE.
    pub fn resolve_ioapic_vector_for(
        &self,
        ram: &mut Ram,
        dev_id: u16,
        rte: u64,
        apic_id: u32,
    ) -> Option<u8> {
        match self.lookup_irte(ram, dev_id, rte) {
            IrteLookup::PassThrough => {
                femu_pc::ioapic::IoApic::rte_matches_apic(rte, apic_id).then_some(rte as u8)
            }
            IrteLookup::Blocked => None,
            IrteLookup::Remapped {
                vector,
                dest,
                x2apic,
            } => dest.matches_apic(apic_id, x2apic).then_some(vector),
        }
    }

    fn translate(&self, memory: &dyn Memory, dev_id: u16, iova: u64, write: bool) -> Option<u64> {
        if !self.iommu_enabled() {
            return Some(iova);
        }
        let dte_base = self.dev_tab_base & ADDRESS;
        if dte_base == 0 {
            return Some(iova);
        }
        let dw0_raw = memory.get(dte_base + u64::from(dev_id) * 32, Width::B8)?;
        let dw0 = Reg::<u64, Dte0::Register>::new(dw0_raw);
        let mode = dw0.read(Dte0::MODE) as u32;
        // 48882 Table 8: without V everything passes, without TV nothing that
        // needs a translation does.
        if !dw0.is_set(Dte0::VALID) {
            return Some(iova);
        }
        if !dw0.is_set(Dte0::TV) {
            return None;
        }
        // The entries on the way all have to permit it.
        let permission = if write { Dte0::IW::SET } else { Dte0::IR::SET }.value;
        if dw0_raw & permission == 0 {
            return None;
        }
        if mode == 0 {
            return Some(iova);
        }
        if mode > 6 {
            return None;
        }
        let mut table = dw0_raw & ADDRESS;
        let mut level = mode;
        for _ in 0..6 {
            let shift = 12 + (level - 1) * 9;
            let idx = (iova >> shift) & 0x1ff;
            let pte = Reg::<u64, Pte::Register>::new(memory.get(table + idx * 8, Width::B8)?);
            if !pte.is_set(Pte::PRESENT) || pte.get() & permission == 0 {
                return None;
            }
            let address = pte.get() & ADDRESS;
            let sized = pte.matches_all(Pte::NEXT_LEVEL::SizedPage);
            if sized || pte.matches_all(Pte::NEXT_LEVEL::Page) || level == 1 {
                // AMD-Vi size-encoded leaf: low address ones followed by a
                // zero encode the offset width. The queue page can span
                // multiple entries even at the last level (e.g. 16 KiB).
                let offset_bits = if sized {
                    let bits = 13 + (address >> 12).trailing_ones();
                    if bits <= shift || bits >= shift + 9 || bits > 51 {
                        return None;
                    }
                    bits
                } else {
                    shift
                };
                let page_mask = (1u64 << offset_bits) - 1;
                return Some((address & !page_mask) | (iova & page_mask));
            }
            table = address;
            level = pte.read(Pte::NEXT_LEVEL) as u32;
        }
        None
    }
}

/// The way from a PCI function up to memory, as it is now.
pub(crate) struct Route<'a> {
    /// Of the root bridge above it. Each has one, so without it nothing the
    /// function asks for is mapped.
    pub iommu: Option<&'a AmdIommu>,
    /// The bus it is on, from [`forwarding_bus`].
    pub bus: Option<u8>,
    pub function: u8,
}

/// The bus below a bridge that forwards DMA from it.
pub(crate) fn forwarding_bus(bridge: &Header) -> Option<u8> {
    let [_, secondary, ..] = bridge.bar[2].get().to_le_bytes();
    let forwards = bridge.command.get() & CMD_BUS_MASTER != 0;
    (forwards && secondary != 0).then_some(secondary)
}

impl Route<'_> {
    /// Runs device 0 function `function` of the bus, with its DMA behind the
    /// IOMMU and only if it and the bridge are bus masters.
    pub fn tick(self, endpoint: &mut (impl PciEndpoint + ?Sized), memory: &mut dyn Fixed) {
        let dev_id = self
            .bus
            .map(|bus| u16::from(bus) << 8 | u16::from(self.function));
        let master = dev_id.is_some() && endpoint.config().command.get() & CMD_BUS_MASTER != 0;
        let translator = Requester {
            iommu: self.iommu,
            dev_id,
        };
        let mut memory = Translated { memory, translator };
        endpoint.tick(&mut PciDma::new(&mut memory, master));
    }
}

struct Requester<'a> {
    iommu: Option<&'a AmdIommu>,
    dev_id: Option<u16>,
}

impl DmaTranslator for Requester<'_> {
    fn translate(&self, memory: &dyn Memory, iova: u64, write: bool) -> Option<u64> {
        self.iommu?.translate(memory, self.dev_id?, iova, write)
    }
}

impl Device for AmdIommu {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = offset & !7;
        let shift = (offset & 7) * 8;
        let val = match aligned {
            0x0030 => self.efr,
            0x2020 => {
                let mut st = Reg::<u64, Status::Register>::new(self.status);
                if self.iommu_enabled() {
                    let ctrl = self.control();
                    if ctrl.is_set(Control::EVT_LOG_EN) {
                        st.modify(Status::EVT_LOG_RUN::SET);
                    }
                }
                if self.command_buffer_runs() {
                    st.modify(Status::CMD_BUF_RUN::SET);
                }
                st.get()
            }
            _ => self.reg_mut(aligned).map_or(0, |r| *r),
        };
        (val >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = offset & !7;
        let shift = (offset & 7) * 8;
        let mask = width.mask() << shift;
        let shifted = (value << shift) & mask;
        if aligned == 0x2020 {
            self.status &= !shifted;
            return;
        }
        if let Some(reg) = self.reg_mut(aligned) {
            *reg = (*reg & !mask) | shifted;
        }
        match aligned {
            // 48882 2.4 and 2.5: a new base empties the buffer.
            0x0008 => (self.cmd_head, self.cmd_tail) = (0, 0),
            0x0010 => (self.evt_head, self.evt_tail) = (0, 0),
            // MMIO 2020h: a write of 1 starts it again, whatever it was.
            0x0018 if shifted & Control::CMD_BUF_EN::SET.value != 0 => self.halted = false,
            _ => {}
        }
    }

    fn reset(&mut self) {
        let dma = std::mem::take(&mut self.dma);
        *self = Self {
            dma,
            ..Self::with_efr(self.efr)
        };
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("amd_iommu[{offset:#x}]"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn iommu_translates_page_tables_commands_and_irte_formats() {
        const READ_WRITE: u64 = Dte0::IR::SET.value | Dte0::IW::SET.value;
        let mut ram = Ram::new(2 * 1024 * 1024);
        let mut iommu = AmdIommu::default();

        // Build a 2-level AMD IOMMU page table for dev_id 0x0100:
        // DTE at 0x1000 + 0x0100 * 32 = 0x3000: V=1, TV=1, Mode=2, Root=0x2000.
        let dev_id = 0x0100u16;
        ram.write(
            0x1000 + u64::from(dev_id) * 32,
            Width::B8,
            READ_WRITE | 0x2000 | (2 << 9) | 3,
        );
        // Level-2 PDE[0] -> Level-1 PT at 0x3000 (NextLevel=1, P=1).
        ram.write(0x2000, Width::B8, READ_WRITE | 0x3000 | (1 << 9) | 1);
        // Level-1 PTE[5] -> GPA 0x1_2000 (NextLevel=0, P=1), mapping IOVA 0x5000..0x5fff.
        ram.write(0x3000 + 5 * 8, Width::B8, READ_WRITE | 0x1_2000 | 1);
        // The next page can only be read.
        ram.write(
            0x3000 + 6 * 8,
            Width::B8,
            Dte0::IR::SET.value | 0x1_3000 | 1,
        );

        // Disabled IOMMU passes IOVA through and does not report CmdBufRun or run commands.
        assert_eq!(iommu.translate(&ram, dev_id, 0x5123, false), Some(0x5123));
        iommu.write(0x0000, Width::B8, 0x1000);
        iommu.write(0x0008, Width::B8, 0x4000 | (8u64 << 56));
        iommu.write(0x0018, Width::B8, Control::CMD_BUF_EN::SET.value); // IommuEn=0
        assert_eq!(
            iommu.read(0x2020, Width::B4) & Status::CMD_BUF_RUN::SET.value,
            0
        );

        // Queue a COMPLETION_WAIT targeting 0x6000; must not run while IommuEn=0.
        ram.write(0x4000, Width::B4, 0x6000 | 1);
        ram.write(0x4004, Width::B4, 1 << 28);
        ram.write(0x4008, Width::B4, 0xdead_beef);
        ram.write(0x400c, Width::B4, 0x1234_5678);
        iommu.write(0x2008, Width::B8, 16);
        iommu.process_commands(&mut ram);
        assert_eq!(iommu.read(0x2000, Width::B8), 0);

        // Enable IOMMU: translation + command execution + CmdBufRun become active.
        iommu.write(
            0x0018,
            Width::B8,
            (Control::IOMMU_EN::SET + Control::CMD_BUF_EN::SET).value,
        );
        assert_eq!(iommu.translate(&ram, dev_id, 0x5123, false), Some(0x1_2123));
        assert_eq!(iommu.translate(&ram, dev_id, 0x5123, true), Some(0x1_2123));
        assert_eq!(iommu.translate(&ram, dev_id, 0x6123, false), Some(0x1_3123));
        assert_eq!(iommu.translate(&ram, dev_id, 0x6123, true), None);
        assert_eq!(iommu.translate(&ram, dev_id, 0x7000, false), None);
        // AMD-Vi spec §2.2.2.1: an invalid DTE (V=0) passes DMA through untranslated.
        assert_eq!(iommu.translate(&ram, 0x0200, 0x5123, false), Some(0x5123));

        iommu.process_commands(&mut ram);
        assert_eq!(iommu.read(0x2000, Width::B8), 16);
        assert_eq!(ram.read(0x6000, Width::B4), 0xdead_beef);
        assert_eq!(ram.read(0x6004, Width::B4), 0x1234_5678);
        assert!(iommu.take_violations().is_empty());

        assert_ne!(
            iommu.read(0x2020, Width::B4) & Status::CMD_BUF_RUN::SET.value,
            0
        );
        assert_eq!(iommu.read(0x0030, Width::B8), EFR_DEFAULT);

        // Legacy 32-bit IRTE for FCH IOAPIC (dev_id=0x00a0): IntCtl=10b (Remap).
        let dte2_addr = 0x1000 + 0x00a0 * 32 + 16;
        ram.write(
            dte2_addr,
            Width::B8,
            (0b10u64 << 60) | 0x7000 | (4 << 1) | 1,
        );
        ram.write(0x7000, Width::B4, (0x30 << 16) | 1);
        assert_eq!(
            iommu.remap_ioapic_rte(&mut ram, 0x00a0, 0),
            RemapResult::Remapped(0x30)
        );
        // Disabled IRTE[1] and out-of-range IRTE[20] are blocked (not raw passthrough).
        assert_eq!(
            iommu.remap_ioapic_rte(&mut ram, 0x00a0, 1),
            RemapResult::Blocked
        );
        assert_eq!(
            iommu.remap_ioapic_rte(&mut ram, 0x00a0, 20),
            RemapResult::Blocked
        );

        // IntCtl=00b (Abort) blocks even a valid IRTE.
        ram.write(dte2_addr, Width::B8, 0x7000 | (4 << 1) | 1);
        assert_eq!(
            iommu.remap_ioapic_rte(&mut ram, 0x00a0, 0),
            RemapResult::Blocked
        );

        // IntCtl=01b passes through unmapped.
        ram.write(
            dte2_addr,
            Width::B8,
            (0b01u64 << 60) | 0x7000 | (4 << 1) | 1,
        );
        assert_eq!(
            iommu.remap_ioapic_rte(&mut ram, 0x00a0, 0x45),
            RemapResult::PassThrough
        );

        // 128-bit GA IRTE (`GAEn` = bit 17) with XTEn=0 still uses xAPIC 8-bit broadcast (0xff).
        let mut xt_iommu = AmdIommu::with_efr(EFR_X2APIC);
        xt_iommu.write(0x0000, Width::B8, 0x1000);
        ram.write(
            dte2_addr,
            Width::B8,
            (0b10u64 << 60) | 0x8000 | (4 << 1) | 1,
        );
        ram.write(0x8000, Width::B8, (0xffu64 << 8) | 1);
        ram.write(0x8008, Width::B8, 0x5a);
        xt_iommu.write(
            0x0018,
            Width::B8,
            (Control::IOMMU_EN::SET + Control::CMD_BUF_EN::SET + Control::GA_EN::SET).value,
        );
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x03),
            Some(0x5a)
        );
        // Enabling XTEn switches GA128 to 32-bit x2APIC destinations and cluster logical mode.
        xt_iommu.write(
            0x0018,
            Width::B8,
            (Control::IOMMU_EN::SET
                + Control::CMD_BUF_EN::SET
                + Control::GA_EN::SET
                + Control::XT_EN::SET)
                .value,
        );
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x03),
            None
        );
        ram.write(0x8000, Width::B8, (0x100u64 << 8) | 1); // physical Destination=0x100, RemapEn=1
        assert_eq!(
            xt_iommu.remap_ioapic_rte(&mut ram, 0x00a0, 0),
            RemapResult::Remapped(0x5a)
        );
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x100),
            Some(0x5a)
        );
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x000),
            None
        );
        // x2APIC cluster logical GA IRTE: cluster 0x10 (APIC IDs 0x100..0x10f), mask bit 4 -> 0x104.
        let cluster_dest = (0x10u64 << 16) | (1 << 4);
        ram.write(0x8000, Width::B8, (cluster_dest << 8) | (1 << 6) | 1);
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x104),
            Some(0x5a)
        );
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x103),
            None
        );
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x004),
            None
        );
        // Logical broadcast destination u32::MAX (low 24 bits in lo[31:8], high 8 in hi[63:56]).
        ram.write(0x8000, Width::B8, (0x00ff_ffffu64 << 8) | (1 << 6) | 1);
        ram.write(0x8008, Width::B8, (0xffu64 << 56) | 0x5a);
        assert_eq!(
            xt_iommu.resolve_ioapic_vector_for(&mut ram, 0x00a0, 0, 0x104),
            Some(0x5a)
        );
        // reset() preserves the SoC's configured EFR features.
        xt_iommu.reset();
        assert_eq!(xt_iommu.read(0x0030, Width::B8), EFR_X2APIC);
    }

    #[test]
    fn a_command_buffer_that_is_not_in_memory_stops_it_until_it_is_enabled_again() {
        let mut ram = Ram::new(0x2000);
        let mut iommu = AmdIommu::default();
        let running = |iommu: &mut AmdIommu| {
            iommu.read(0x2020, Width::B8) & Status::CMD_BUF_RUN::SET.value != 0
        };
        let enabled = (Control::IOMMU_EN::SET + Control::CMD_BUF_EN::SET).value;
        iommu.write(0x0008, Width::B8, 0x8000_0000 | 8 << 56);
        iommu.write(0x0018, Width::B8, enabled);
        iommu.write(0x2008, Width::B8, 32);
        assert!(running(&mut iommu));
        iommu.process_commands(&mut ram);
        iommu.process_commands(&mut ram);
        assert!(!running(&mut iommu));
        assert_eq!(iommu.read(0x2000, Width::B8), 0);
        assert_eq!(iommu.take_violations().len(), 1);

        iommu.write(0x0018, Width::B8, enabled);
        assert!(running(&mut iommu));
        iommu.write(0x0008, Width::B8, 0x1000 | 8 << 56);
        assert_eq!(iommu.read(0x2008, Width::B8), 0);
        iommu.write(0x2008, Width::B8, 16);
        iommu.process_commands(&mut ram);
        assert!(running(&mut iommu));
        assert_eq!(iommu.read(0x2000, Width::B8), 16);
    }
}
