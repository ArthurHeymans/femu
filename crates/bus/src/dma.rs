//! Checked DMA access over guest [`Ram`].
//!
//! Host controllers (USB, NVMe) use [`DmaBus`] instead of poking [`Ram`]
//! directly so tests can enforce alignment, 32-bit vs 64-bit addressing
//! limits, and post-handoff quiesce invariants in one place.

use std::fmt;

use crate::{Device, Ram, Width};

/// Policy for a controller's DMA window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmaConfig {
    /// Highest valid physical address (e.g. `u32::MAX as u64` when 64-bit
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
                "DMA exceeds controller address limit ({label}): {addr:#x} len={len:#x} max={max_addr:#x}"
            ),
            Self::OutOfBounds {
                label,
                addr,
                len,
                ram_len,
            } => write!(
                f,
                "DMA out of RAM bounds ({label}): {addr:#x} len={len:#x} ram={ram_len:#x}"
            ),
        }
    }
}

/// Records DMA contract violations while reading and writing guest [`Ram`].
#[derive(Debug, Default)]
pub struct DmaBus {
    config: DmaConfig,
    quiesced: bool,
    violations: Vec<DmaViolation>,
}

impl DmaBus {
    pub fn new(config: DmaConfig) -> Self {
        Self {
            config,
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

    fn check(
        &mut self,
        ram: &Ram,
        label: &'static str,
        addr: u64,
        len: usize,
        align: u64,
        write: bool,
    ) -> bool {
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
        let ram_len = ram.len();
        if len > 0 && usize::try_from(end).map_or(true, |last| last >= ram_len) {
            self.violations.push(DmaViolation::OutOfBounds {
                label,
                addr,
                len,
                ram_len,
            });
            return false;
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
        if !self.check(ram, label, addr, out.len(), align, false) {
            out.fill(0xff);
            return false;
        }
        if out.is_empty() {
            return true;
        }
        if let Some(bytes) = ram.bytes() {
            let start = addr as usize;
            out.copy_from_slice(&bytes[start..start + out.len()]);
            return true;
        }
        for (i, slot) in out.iter_mut().enumerate() {
            *slot = ram.read(addr + i as u64, Width::B1) as u8;
        }
        true
    }

    pub fn write_bytes(
        &mut self,
        ram: &mut Ram,
        label: &'static str,
        addr: u64,
        align: u64,
        data: &[u8],
    ) -> bool {
        if !self.check(ram, label, addr, data.len(), align, true) {
            return false;
        }
        if data.is_empty() {
            return true;
        }
        for (i, &byte) in data.iter().enumerate() {
            ram.write(addr + i as u64, Width::B1, u64::from(byte));
        }
        true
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
        // Out of RAM bounds.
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
                    addr: 4094,
                    len: 4,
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
