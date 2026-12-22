//! AMD-Vi (IOMMU) MMIO model shared by Phoenix and Zeppelin chipsets.
//!
//! Implements Device Table translation, Command Buffer execution
//! (`COMPLETION_WAIT`), Control/Status/EFR registers, and IOAPIC Interrupt
//! Remapping Table Entry (IRTE) lookup for both 32-bit legacy and 128-bit
//! Guest Virtual APIC (GA) formats.

use femu_bus::{Device, DmaTranslator, Ram, Width};

/// Control register (`0x0018`) bit definitions (AMD I/O Virtualization spec).
const CTRL_IOMMU_EN: u64 = 1 << 0;
const CTRL_EVT_LOG_EN: u64 = 1 << 2;
const CTRL_CMD_BUF_EN: u64 = 1 << 12;
const CTRL_GA_EN: u64 = 1 << 17;

/// Status register (`0x2020`) bit definitions.
const STATUS_COM_WAIT_INT: u64 = 1 << 2;
const STATUS_EVT_LOG_RUN: u64 = 1 << 3;
const STATUS_CMD_BUF_RUN: u64 = 1 << 4;

/// Extended Feature Register (`0x0030`): `IASup=1` (bit 6, `INVALIDATE_IOMMU_ALL`),
/// `HATS=0` (4-level host page tables), `GATS=0` (4-level guest page tables).
const EFR_VALUE: u64 = 1 << 6;

/// Interrupt Remapping Table Entry format selected by Control `GAEn` (bit 17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IrteFormat {
    /// 32-bit legacy IRTE (`GAEn=0`): `RemapEn` at bit 0, `Vector` at bits 23:16.
    Legacy32,
    /// 128-bit Guest Virtual APIC IRTE (`GAEn=1`): `RemapEn` at bit 0,
    /// `Vector` at bits 71:64 (qword 1 bits 7:0).
    Ga128,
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
#[derive(Default)]
pub struct AmdIommu {
    dev_tab_base: u64,
    cmd_buf_base: u64,
    evt_log_base: u64,
    control: u64,
    cmd_head: u64,
    cmd_tail: u64,
    evt_head: u64,
    evt_tail: u64,
    status: u64,
}

impl AmdIommu {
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

    fn iommu_enabled(&self) -> bool {
        (self.control & CTRL_IOMMU_EN) != 0
    }

    fn irte_format(&self) -> IrteFormat {
        if (self.control & CTRL_GA_EN) != 0 {
            IrteFormat::Ga128
        } else {
            IrteFormat::Legacy32
        }
    }

    pub fn process_commands(&mut self, ram: &mut Ram) {
        if !self.iommu_enabled() || (self.control & CTRL_CMD_BUF_EN) == 0 {
            return;
        }
        let len_exp = ((self.cmd_buf_base >> 56) & 0xf).clamp(8, 15);
        let buf_mask = ((1u64 << len_exp) * 16) - 1;
        if (self.cmd_head & buf_mask) == (self.cmd_tail & buf_mask) {
            return;
        }
        let base = self.cmd_buf_base & 0x000f_ffff_ffff_f000;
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
            let dw0 = ram.read(addr, Width::B4) as u32;
            let dw1 = ram.read(addr + 4, Width::B4) as u32;
            let dw2 = ram.read(addr + 8, Width::B4) as u32;
            let dw3 = ram.read(addr + 12, Width::B4) as u32;
            let opcode = (dw1 >> 28) & 0xf;
            if opcode == 1 {
                // COMPLETION_WAIT
                if dw0 & 1 != 0 {
                    let store_addr = u64::from(dw0 & !7) | (u64::from(dw1 & 0x000f_ffff) << 32);
                    ram.write(store_addr, Width::B4, u64::from(dw2));
                    ram.write(store_addr + 4, Width::B4, u64::from(dw3));
                }
                if dw0 & 2 != 0 {
                    self.status |= STATUS_COM_WAIT_INT;
                }
            }
            self.cmd_head = (head + 16) & buf_mask;
        }
    }

    /// Resolve an IOAPIC redirection-table entry through the AMD IOMMU
    /// Interrupt Remapping Table for `dev_id`.
    pub fn remap_ioapic_rte(&self, ram: &mut Ram, dev_id: u16, rte: u64) -> RemapResult {
        if !self.iommu_enabled() {
            return RemapResult::PassThrough;
        }
        let dte_base = self.dev_tab_base & 0x000f_ffff_ffff_f000;
        if dte_base == 0 {
            return RemapResult::PassThrough;
        }
        let dte2 = ram.read(dte_base + u64::from(dev_id) * 32 + 16, Width::B8);
        if dte2 & 1 == 0 {
            // IV (Interrupt Valid) is clear: pass through raw vector.
            return RemapResult::PassThrough;
        }
        // DTE qword 2 bits [61:60]: IntCtl
        //   00b = Abort, 01b = Forward unmapped, 10b = Remap via IRT, 11b = Reserved.
        match (dte2 >> 60) & 3 {
            0b01 => return RemapResult::PassThrough,
            0b10 => {}
            _ => return RemapResult::Blocked,
        }
        let int_tab_len = ((dte2 >> 1) & 0xf) as u32;
        let max_entries = 1u64 << int_tab_len.min(11);
        // AMD IOMMU spec §2.2.5.1: IOAPIC RTE bits [10:0] carry the 11-bit IRTE index.
        let idx = rte & 0x7ff;
        let root = dte2 & 0x000f_ffff_ffff_ffc0;
        if idx >= max_entries || root == 0 {
            return RemapResult::Blocked;
        }
        match self.irte_format() {
            IrteFormat::Legacy32 => {
                let irte = ram.read(root + idx * 4, Width::B4) as u32;
                if irte & 1 != 0 {
                    RemapResult::Remapped(((irte >> 16) & 0xff) as u8)
                } else {
                    RemapResult::Blocked
                }
            }
            IrteFormat::Ga128 => {
                let lo = ram.read(root + idx * 16, Width::B8);
                let hi = ram.read(root + idx * 16 + 8, Width::B8);
                if lo & 1 != 0 {
                    RemapResult::Remapped((hi & 0xff) as u8)
                } else {
                    RemapResult::Blocked
                }
            }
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
        let dest_matches = |dest: u32, logical: bool| -> bool {
            if logical {
                (dest & (1u32 << (apic_id & 7))) != 0
            } else {
                dest == apic_id || dest == 0xff
            }
        };
        if !self.iommu_enabled() {
            return femu_pc::ioapic::IoApic::rte_matches_apic(rte, apic_id)
                .then_some((rte & 0xff) as u8);
        }
        let dte_base = self.dev_tab_base & 0x000f_ffff_ffff_f000;
        if dte_base == 0 {
            return femu_pc::ioapic::IoApic::rte_matches_apic(rte, apic_id)
                .then_some((rte & 0xff) as u8);
        }
        let dte2 = ram.read(dte_base + u64::from(dev_id) * 32 + 16, Width::B8);
        if dte2 & 1 == 0 || ((dte2 >> 60) & 3) == 0b01 {
            return femu_pc::ioapic::IoApic::rte_matches_apic(rte, apic_id)
                .then_some((rte & 0xff) as u8);
        }
        if ((dte2 >> 60) & 3) != 0b10 {
            return None;
        }
        let int_tab_len = ((dte2 >> 1) & 0xf) as u32;
        let max_entries = 1u64 << int_tab_len.min(11);
        let idx = rte & 0x7ff;
        let root = dte2 & 0x000f_ffff_ffff_ffc0;
        if idx >= max_entries || root == 0 {
            return None;
        }
        match self.irte_format() {
            IrteFormat::Legacy32 => {
                let irte = ram.read(root + idx * 4, Width::B4) as u32;
                if irte & 1 == 0 {
                    return None;
                }
                let logical = (irte & (1 << 6)) != 0;
                let dest = (irte >> 8) & 0xff;
                dest_matches(dest, logical).then_some(((irte >> 16) & 0xff) as u8)
            }
            IrteFormat::Ga128 => {
                let lo = ram.read(root + idx * 16, Width::B8);
                let hi = ram.read(root + idx * 16 + 8, Width::B8);
                if lo & 1 == 0 {
                    return None;
                }
                let logical = (lo & (1 << 6)) != 0;
                let dest = (((lo >> 8) & 0xff) | (((lo >> 32) & 0x00ff_ffff) << 8)) as u32;
                dest_matches(dest, logical).then_some((hi & 0xff) as u8)
            }
        }
    }

    pub fn translate(&self, ram: &mut Ram, dev_id: u16, iova: u64) -> Option<u64> {
        if !self.iommu_enabled() {
            return Some(iova);
        }
        let dte_base = self.dev_tab_base & 0x000f_ffff_ffff_f000;
        if dte_base == 0 {
            return Some(iova);
        }
        let dw0 = ram.read(dte_base + u64::from(dev_id) * 32, Width::B8);
        let valid = dw0 & 1 != 0;
        let tv = dw0 & 2 != 0;
        let mode = ((dw0 >> 9) & 7) as u32;
        if !valid {
            return None;
        }
        // Valid DTE with TV=0 or Mode=0 explicitly bypasses address translation.
        if !tv || mode == 0 {
            return Some(iova);
        }
        if mode > 6 {
            return None;
        }
        let mut table = dw0 & 0x000f_ffff_ffff_f000;
        let mut level = mode;
        for _ in 0..6 {
            let shift = 12 + (level - 1) * 9;
            let idx = (iova >> shift) & 0x1ff;
            let pte = ram.read(table + idx * 8, Width::B8);
            if pte & 1 == 0 {
                return None;
            }
            let next_level = ((pte >> 9) & 7) as u32;
            if next_level == 0 || next_level == 7 || level == 1 {
                // AMD-Vi size-encoded leaf: low address ones followed by a
                // zero encode the offset width. The queue page can span
                // multiple entries even at the last level (e.g. 16 KiB).
                let offset_bits = if next_level == 7 {
                    let bits = 13 + ((pte & 0x000f_ffff_ffff_f000) >> 12).trailing_ones();
                    if bits <= shift || bits >= shift + 9 || bits > 51 {
                        return None;
                    }
                    bits
                } else {
                    shift
                };
                let page_mask = (1u64 << offset_bits) - 1;
                return Some((pte & 0x000f_ffff_ffff_f000 & !page_mask) | (iova & page_mask));
            }
            table = pte & 0x000f_ffff_ffff_f000;
            level = next_level;
        }
        None
    }
}

/// Adapts [`AmdIommu`] for a single PCIe requester ID to [`DmaTranslator`].
pub struct IommuTranslator<'a> {
    pub iommu: &'a AmdIommu,
    pub dev_id: u16,
}

impl DmaTranslator for IommuTranslator<'_> {
    fn translate(&self, ram: &mut Ram, iova: u64, _write: bool) -> Option<u64> {
        self.iommu.translate(ram, self.dev_id, iova)
    }
}

impl Device for AmdIommu {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = offset & !7;
        let shift = (offset & 7) * 8;
        let val = match aligned {
            0x0030 => EFR_VALUE,
            0x2020 => {
                let mut st = self.status;
                if self.iommu_enabled() {
                    if self.control & CTRL_EVT_LOG_EN != 0 {
                        st |= STATUS_EVT_LOG_RUN;
                    }
                    if self.control & CTRL_CMD_BUF_EN != 0 {
                        st |= STATUS_CMD_BUF_RUN;
                    }
                }
                st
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
    }

    fn reset(&mut self) {
        *self = Self::default();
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
        let mut ram = Ram::new(2 * 1024 * 1024);
        let mut iommu = AmdIommu::default();

        // Build a 2-level AMD IOMMU page table for dev_id 0x0100:
        // DTE at 0x1000 + 0x0100 * 32 = 0x3000: V=1, TV=1, Mode=2, Root=0x2000.
        let dev_id = 0x0100u16;
        ram.write(
            0x1000 + u64::from(dev_id) * 32,
            Width::B8,
            0x2000 | (2 << 9) | 3,
        );
        // Level-2 PDE[0] -> Level-1 PT at 0x3000 (NextLevel=1, P=1).
        ram.write(0x2000, Width::B8, 0x3000 | (1 << 9) | 1);
        // Level-1 PTE[5] -> GPA 0x1_2000 (NextLevel=0, P=1), mapping IOVA 0x5000..0x5fff.
        ram.write(0x3000 + 5 * 8, Width::B8, 0x1_2000 | 1);

        // Disabled IOMMU passes IOVA through and does not report CmdBufRun or run commands.
        assert_eq!(iommu.translate(&mut ram, dev_id, 0x5123), Some(0x5123));
        iommu.write(0x0000, Width::B8, 0x1000);
        iommu.write(0x0008, Width::B8, 0x4000 | (8u64 << 56));
        iommu.write(0x0018, Width::B8, CTRL_CMD_BUF_EN); // IommuEn=0
        assert_eq!(iommu.read(0x2020, Width::B4) & STATUS_CMD_BUF_RUN, 0);

        // Queue a COMPLETION_WAIT targeting 0x6000; must not run while IommuEn=0.
        ram.write(0x4000, Width::B4, 0x6000 | 1);
        ram.write(0x4004, Width::B4, 1 << 28);
        ram.write(0x4008, Width::B4, 0xdead_beef);
        ram.write(0x400c, Width::B4, 0x1234_5678);
        iommu.write(0x2008, Width::B8, 16);
        iommu.process_commands(&mut ram);
        assert_eq!(iommu.read(0x2000, Width::B8), 0);

        // Enable IOMMU: translation + command execution + CmdBufRun become active.
        iommu.write(0x0018, Width::B8, CTRL_IOMMU_EN | CTRL_CMD_BUF_EN);
        assert_eq!(iommu.translate(&mut ram, dev_id, 0x5123), Some(0x1_2123));
        assert_eq!(iommu.translate(&mut ram, dev_id, 0x6000), None);
        assert_eq!(iommu.translate(&mut ram, 0x0200, 0x5123), None);

        iommu.process_commands(&mut ram);
        assert_eq!(iommu.read(0x2000, Width::B8), 16);
        assert_eq!(ram.read(0x6000, Width::B4), 0xdead_beef);
        assert_eq!(ram.read(0x6004, Width::B4), 0x1234_5678);
        assert_ne!(iommu.read(0x2020, Width::B4) & STATUS_CMD_BUF_RUN, 0);
        assert_eq!(iommu.read(0x0030, Width::B8), EFR_VALUE);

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

        // 128-bit GA IRTE (`GAEn` = bit 17): vector lives in qword 1 bits [7:0].
        ram.write(
            dte2_addr,
            Width::B8,
            (0b10u64 << 60) | 0x8000 | (4 << 1) | 1,
        );
        ram.write(0x8000, Width::B8, (0x99u64 << 16) | 1); // Destination=0x99, RemapEn=1
        ram.write(0x8008, Width::B8, 0x5a); // Vector=0x5a in qword 1 bits [7:0]
        iommu.write(
            0x0018,
            Width::B8,
            CTRL_IOMMU_EN | CTRL_CMD_BUF_EN | CTRL_GA_EN,
        );
        assert_eq!(
            iommu.remap_ioapic_rte(&mut ram, 0x00a0, 0),
            RemapResult::Remapped(0x5a)
        );
    }
}
