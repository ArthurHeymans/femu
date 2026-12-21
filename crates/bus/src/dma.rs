//! Checked DMA access over guest [`Ram`].
//!
//! Host controllers (USB, NVMe) use [`DmaBus`] instead of poking [`Ram`]
//! directly so tests can enforce alignment, 32-bit vs 64-bit addressing
//! limits, IOMMU page translation, and post-handoff quiesce invariants in one
//! place.

use std::fmt;

use crate::Ram;

const PAGE_SIZE: u64 = 0x1000;

/// Policy for a controller's DMA window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmaConfig {
    /// Highest valid device address (e.g. `u32::MAX as u64` when 64-bit
    /// addressing is unsupported, or `u64::MAX` for 64-bit capable DMA).
    pub max_addr: u64,
}

impl DmaConfig {
    pub const BIT32: Self = Self {
        max_addr: u32::MAX as u64,
    };

    pub const BIT64: Self = Self { max_addr: u64::MAX };
}

impl Default for DmaConfig {
    fn default() -> Self {
        Self::BIT64
    }
}

/// Translates a device IOVA to a physical [`Ram`] address, or returns `None`
/// on an IOMMU translation or permission fault.
///
/// [`DmaBus`] translates once per 4 KiB IOVA page and assumes the remainder of
/// that page maps contiguously in physical RAM.
pub trait DmaTranslator {
    fn translate(&self, ram: &mut Ram, iova: u64, write: bool) -> Option<u64>;
}

/// Identity pass-through translator for devices without an active IOMMU.
#[derive(Debug, Clone, Copy, Default)]
pub struct IdentityDma;

impl DmaTranslator for IdentityDma {
    fn translate(&self, _ram: &mut Ram, iova: u64, _write: bool) -> Option<u64> {
        Some(iova)
    }
}

/// A DMA contract violation observed during emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DmaViolation {
    AccessAfterHandoff {
        label: &'static str,
        addr: u64,
        len: usize,
        write: bool,
    },
    Misaligned {
        label: &'static str,
        addr: u64,
        align: u64,
    },
    AboveAddressLimit {
        label: &'static str,
        addr: u64,
        len: usize,
        max_addr: u64,
    },
    OutOfBounds {
        label: &'static str,
        addr: u64,
        len: usize,
        ram_len: usize,
    },
    TranslationFault {
        label: &'static str,
        addr: u64,
        len: usize,
        write: bool,
    },
}

impl fmt::Display for DmaViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::AccessAfterHandoff {
                label,
                addr,
                len,
                write,
            } => write!(
                f,
                "DMA {} after handoff ({label}): {addr:#x}..{:#x}",
                if write { "write" } else { "read" },
                addr.saturating_add(len as u64)
            ),
            Self::Misaligned { label, addr, align } => {
                write!(
                    f,
                    "misaligned DMA ({label}): {addr:#x} not {align}-byte aligned"
                )
            }
            Self::AboveAddressLimit {
                label,
                addr,
                len,
                max_addr,
            } => write!(
                f,
                "DMA above address limit ({label}): {addr:#x}..{:#x} exceeds {max_addr:#x}",
                addr.saturating_add(len as u64)
            ),
            Self::OutOfBounds {
                label,
                addr,
                len,
                ram_len,
            } => write!(
                f,
                "DMA out of RAM bounds ({label}): {addr:#x}..{:#x} (RAM {ram_len:#x})",
                addr.saturating_add(len as u64)
            ),
            Self::TranslationFault {
                label,
                addr,
                len,
                write,
            } => write!(
                f,
                "DMA {} IOMMU translation fault ({label}): {addr:#x}..{:#x}",
                if write { "write" } else { "read" },
                addr.saturating_add(len as u64)
            ),
        }
    }
}

/// Records DMA contract violations while reading and writing guest [`Ram`].
#[derive(Debug)]
pub struct DmaBus {
    config: DmaConfig,
    bme_enabled: bool,
    quiesced: bool,
    violations: Vec<DmaViolation>,
}

impl Default for DmaBus {
    fn default() -> Self {
        Self::new(DmaConfig::default())
    }
}

/// Borrowed DMA accessor binding a [`DmaBus`], guest [`Ram`], and a
/// [`DmaTranslator`] for the duration of a controller tick.
pub struct DmaView<'a, T: DmaTranslator> {
    bus: &'a mut DmaBus,
    ram: &'a mut Ram,
    xlat: &'a T,
}

impl<T: DmaTranslator> DmaView<'_, T> {
    pub fn read_bytes(
        &mut self,
        label: &'static str,
        addr: u64,
        align: u64,
        out: &mut [u8],
    ) -> bool {
        self.bus
            .read_bytes_translated(self.ram, self.xlat, label, addr, align, out)
    }

    pub fn write_bytes(&mut self, label: &'static str, addr: u64, align: u64, data: &[u8]) -> bool {
        self.bus
            .write_bytes_translated(self.ram, self.xlat, label, addr, align, data)
    }

    pub fn read_u32(&mut self, label: &'static str, addr: u64, align: u64) -> Option<u32> {
        let mut buf = [0u8; 4];
        self.read_bytes(label, addr, align, &mut buf)
            .then(|| u32::from_le_bytes(buf))
    }

    pub fn write_u32(&mut self, label: &'static str, addr: u64, align: u64, value: u32) -> bool {
        self.write_bytes(label, addr, align, &value.to_le_bytes())
    }

    pub fn read_u64(&mut self, label: &'static str, addr: u64, align: u64) -> Option<u64> {
        let mut buf = [0u8; 8];
        self.read_bytes(label, addr, align, &mut buf)
            .then(|| u64::from_le_bytes(buf))
    }

    pub fn write_u64(&mut self, label: &'static str, addr: u64, align: u64, value: u64) -> bool {
        self.write_bytes(label, addr, align, &value.to_le_bytes())
    }
}

impl DmaBus {
    pub fn new(config: DmaConfig) -> Self {
        Self {
            config,
            bme_enabled: true,
            quiesced: false,
            violations: Vec::new(),
        }
    }

    pub fn config(&self) -> DmaConfig {
        self.config
    }

    pub fn set_config(&mut self, config: DmaConfig) {
        self.config = config;
    }

    /// Gates whether upstream DMA transactions are permitted by PCI Bus Master
    /// Enable (endpoint + ancestor bridges). When `false`, DMA reads return
    /// `None` / all-ones and writes are dropped without touching [`Ram`].
    pub fn set_bme_enabled(&mut self, enabled: bool) {
        self.bme_enabled = enabled;
    }

    pub fn is_bme_enabled(&self) -> bool {
        self.bme_enabled
    }

    /// Marks the platform as handed off to the OS; any subsequent DMA access
    /// records [`DmaViolation::AccessAfterHandoff`].
    pub fn set_quiesced(&mut self, quiesced: bool) {
        self.quiesced = quiesced;
    }

    pub fn is_quiesced(&self) -> bool {
        self.quiesced
    }

    pub fn violations(&self) -> &[DmaViolation] {
        &self.violations
    }

    pub fn take_violations(&mut self) -> Vec<DmaViolation> {
        std::mem::take(&mut self.violations)
    }

    /// Creates a [`DmaView`] bound to `ram` and `xlat`.
    pub fn view<'a, T: DmaTranslator>(
        &'a mut self,
        ram: &'a mut Ram,
        xlat: &'a T,
    ) -> DmaView<'a, T> {
        DmaView {
            bus: self,
            ram,
            xlat,
        }
    }

    fn check_iova(
        &mut self,
        label: &'static str,
        addr: u64,
        len: usize,
        align: u64,
        write: bool,
    ) -> bool {
        if !self.bme_enabled {
            return false;
        }
        if self.quiesced {
            self.violations.push(DmaViolation::AccessAfterHandoff {
                label,
                addr,
                len,
                write,
            });
            return false;
        }
        if align > 1 && !addr.is_multiple_of(align) {
            self.violations
                .push(DmaViolation::Misaligned { label, addr, align });
            return false;
        }
        let Some(end) = len
            .checked_sub(1)
            .map(|last| addr.checked_add(last as u64))
            .unwrap_or(Some(addr))
        else {
            self.violations.push(DmaViolation::AboveAddressLimit {
                label,
                addr,
                len,
                max_addr: self.config.max_addr,
            });
            return false;
        };
        if len > 0 && end > self.config.max_addr {
            self.violations.push(DmaViolation::AboveAddressLimit {
                label,
                addr,
                len,
                max_addr: self.config.max_addr,
            });
            return false;
        }
        true
    }

    fn check_phys(&mut self, ram: &Ram, label: &'static str, paddr: u64, len: usize) -> bool {
        let ram_len = ram.len();
        let end = len
            .checked_sub(1)
            .and_then(|last| paddr.checked_add(last as u64));
        if len > 0
            && end.is_none_or(|last| usize::try_from(last).map_or(true, |last| last >= ram_len))
        {
            self.violations.push(DmaViolation::OutOfBounds {
                label,
                addr: paddr,
                len,
                ram_len,
            });
            return false;
        }
        true
    }

    fn page_chunks(addr: u64, total: usize) -> impl Iterator<Item = (u64, usize, usize)> {
        let mut cur_iova = addr;
        let mut offset = 0usize;
        std::iter::from_fn(move || {
            if offset >= total {
                return None;
            }
            let page_rem = (PAGE_SIZE - (cur_iova & (PAGE_SIZE - 1))) as usize;
            let chunk = page_rem.min(total - offset);
            let item = (cur_iova, offset, chunk);
            cur_iova = cur_iova.wrapping_add(u64::try_from(chunk).unwrap_or(0));
            offset += chunk;
            Some(item)
        })
    }

    pub fn read_bytes_translated(
        &mut self,
        ram: &mut Ram,
        xlat: &impl DmaTranslator,
        label: &'static str,
        addr: u64,
        align: u64,
        out: &mut [u8],
    ) -> bool {
        if !self.check_iova(label, addr, out.len(), align, false) {
            out.fill(0xff);
            return false;
        }
        if out.is_empty() {
            return true;
        }
        for (cur_iova, offset, chunk) in Self::page_chunks(addr, out.len()) {
            let Some(pa) = xlat.translate(ram, cur_iova, false) else {
                self.violations.push(DmaViolation::TranslationFault {
                    label,
                    addr: cur_iova,
                    len: chunk,
                    write: false,
                });
                out.fill(0xff);
                return false;
            };
            if !self.check_phys(ram, label, pa, chunk) {
                out.fill(0xff);
                return false;
            }
            let start = pa as usize;
            out[offset..offset + chunk].copy_from_slice(&ram.as_mut_slice()[start..start + chunk]);
        }
        true
    }

    pub fn write_bytes_translated(
        &mut self,
        ram: &mut Ram,
        xlat: &impl DmaTranslator,
        label: &'static str,
        addr: u64,
        align: u64,
        data: &[u8],
    ) -> bool {
        if !self.check_iova(label, addr, data.len(), align, true) {
            return false;
        }
        if data.is_empty() {
            return true;
        }
        let first_rem = (PAGE_SIZE - (addr & (PAGE_SIZE - 1))) as usize;
        // Fast path: single-page DMA translates once with no heap allocation.
        if data.len() <= first_rem {
            let Some(pa) = xlat.translate(ram, addr, true) else {
                self.violations.push(DmaViolation::TranslationFault {
                    label,
                    addr,
                    len: data.len(),
                    write: true,
                });
                return false;
            };
            if !self.check_phys(ram, label, pa, data.len()) {
                return false;
            }
            let start = pa as usize;
            ram.as_mut_slice()[start..start + data.len()].copy_from_slice(data);
            return true;
        }
        // Multi-page write: translate and validate every page once before copying
        // so a later-page fault never leaves partial writes behind.
        let mut segments = Vec::new();
        for (cur_iova, offset, chunk) in Self::page_chunks(addr, data.len()) {
            let Some(pa) = xlat.translate(ram, cur_iova, true) else {
                self.violations.push(DmaViolation::TranslationFault {
                    label,
                    addr: cur_iova,
                    len: chunk,
                    write: true,
                });
                return false;
            };
            if !self.check_phys(ram, label, pa, chunk) {
                return false;
            }
            segments.push((pa as usize, offset, chunk));
        }
        let bytes = ram.as_mut_slice();
        for (start, offset, chunk) in segments {
            bytes[start..start + chunk].copy_from_slice(&data[offset..offset + chunk]);
        }
        true
    }

    pub fn read_bytes(
        &mut self,
        ram: &mut Ram,
        label: &'static str,
        addr: u64,
        align: u64,
        out: &mut [u8],
    ) -> bool {
        self.read_bytes_translated(ram, &IdentityDma, label, addr, align, out)
    }

    pub fn write_bytes(
        &mut self,
        ram: &mut Ram,
        label: &'static str,
        addr: u64,
        align: u64,
        data: &[u8],
    ) -> bool {
        self.write_bytes_translated(ram, &IdentityDma, label, addr, align, data)
    }

    pub fn read_u32(
        &mut self,
        ram: &mut Ram,
        label: &'static str,
        addr: u64,
        align: u64,
    ) -> Option<u32> {
        let mut buf = [0u8; 4];
        self.read_bytes(ram, label, addr, align, &mut buf)
            .then(|| u32::from_le_bytes(buf))
    }

    pub fn write_u32(
        &mut self,
        ram: &mut Ram,
        label: &'static str,
        addr: u64,
        align: u64,
        value: u32,
    ) -> bool {
        self.write_bytes(ram, label, addr, align, &value.to_le_bytes())
    }

    pub fn read_u64(
        &mut self,
        ram: &mut Ram,
        label: &'static str,
        addr: u64,
        align: u64,
    ) -> Option<u64> {
        let mut buf = [0u8; 8];
        self.read_bytes(ram, label, addr, align, &mut buf)
            .then(|| u64::from_le_bytes(buf))
    }

    pub fn write_u64(
        &mut self,
        ram: &mut Ram,
        label: &'static str,
        addr: u64,
        align: u64,
        value: u64,
    ) -> bool {
        self.write_bytes(ram, label, addr, align, &value.to_le_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enforces_alignment_bounds_address_limit_and_quiesce() {
        let mut ram = Ram::new(4096);
        let mut dma = DmaBus::new(DmaConfig::BIT32);

        assert!(dma.write_u32(&mut ram, "qh", 0x40, 32, 0xdead_beef));
        assert_eq!(dma.read_u32(&mut ram, "qh", 0x40, 32), Some(0xdead_beef));
        // Zero-length DMA with unused pointer outside RAM must not panic.
        assert!(dma.read_bytes(&mut ram, "zlen", 0xffff_0000, 1, &mut []));
        assert!(dma.violations().is_empty());

        // Misaligned 32-byte structure.
        assert_eq!(dma.read_u32(&mut ram, "qtd", 0x50, 32), None);
        // Above 32-bit address limit.
        assert_eq!(dma.read_u32(&mut ram, "buf", 0x1_0000_0000, 4), None);
        // Out of RAM bounds (second 2-byte page chunk crosses 4096).
        assert_eq!(dma.read_u32(&mut ram, "oob", 4094, 1), None);

        // Post-handoff trap.
        dma.set_quiesced(true);
        assert!(!dma.write_u32(&mut ram, "late", 0x40, 4, 0));

        let violations = dma.take_violations();
        assert_eq!(
            violations,
            vec![
                DmaViolation::Misaligned {
                    label: "qtd",
                    addr: 0x50,
                    align: 32,
                },
                DmaViolation::AboveAddressLimit {
                    label: "buf",
                    addr: 0x1_0000_0000,
                    len: 4,
                    max_addr: u32::MAX as u64,
                },
                DmaViolation::OutOfBounds {
                    label: "oob",
                    addr: 4096,
                    len: 2,
                    ram_len: 4096,
                },
                DmaViolation::AccessAfterHandoff {
                    label: "late",
                    addr: 0x40,
                    len: 4,
                    write: true,
                },
            ]
        );
    }
}
