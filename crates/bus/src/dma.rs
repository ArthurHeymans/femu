//! Checked DMA access to guest [`Memory`].
//!
//! Host controllers (USB, NVMe) use [`DmaBus`] instead of poking the memory
//! directly so tests can enforce alignment, 32-bit vs 64-bit addressing
//! limits, and post-handoff quiesce invariants in one place.

use std::fmt;

use zerocopy::{FromBytes, Immutable, IntoBytes};

use crate::{Memory, Refused};

/// What a device is lent for its DMA while it runs: memory as it reaches it,
/// and whether it may be a bus master now. Only a [`DmaBus`] gets through.
pub struct DmaPort<'a> {
    memory: &'a mut dyn Memory,
    master: bool,
}

impl<'a> DmaPort<'a> {
    /// `master` is whether the device and all bridges above it have Bus
    /// Master Enable set. Without it, reads return all ones and writes go
    /// nowhere, and that is no violation.
    pub fn new(memory: &'a mut dyn Memory, master: bool) -> Self {
        Self { memory, master }
    }

    /// Whether the device may start DMA now. A controller that takes work off
    /// a queue asks first, or the work is lost.
    pub fn is_master(&self) -> bool {
        self.master
    }
}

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
            Self::OutOfBounds { label, addr, len } => write!(
                f,
                "DMA outside of memory ({label}): {addr:#x}..{:#x}",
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

/// Records DMA contract violations while reading and writing guest [`Memory`].
#[derive(Debug)]
pub struct DmaBus {
    config: DmaConfig,
    quiesced: bool,
    violations: Vec<DmaViolation>,
}

impl Default for DmaBus {
    fn default() -> Self {
        Self::new(DmaConfig::default())
    }
}

/// A [`DmaBus`] and a [`DmaPort`] together, for the duration of a controller
/// tick.
pub struct DmaView<'a> {
    bus: &'a mut DmaBus,
    port: DmaPort<'a>,
}

impl DmaView<'_> {
    pub fn read_bytes(
        &mut self,
        label: &'static str,
        addr: u64,
        align: u64,
        out: &mut [u8],
    ) -> bool {
        self.bus.read_bytes(&mut self.port, label, addr, align, out)
    }

    pub fn write_bytes(&mut self, label: &'static str, addr: u64, align: u64, data: &[u8]) -> bool {
        self.bus
            .write_bytes(&mut self.port, label, addr, align, data)
    }

    /// As [`DmaBus::read_record`].
    pub fn read_record<T: FromBytes + IntoBytes>(
        &mut self,
        label: &'static str,
        addr: u64,
        align: u64,
    ) -> Option<T> {
        self.bus.read_record(&mut self.port, label, addr, align)
    }

    /// As [`DmaBus::write_record`].
    pub fn write_record<T: IntoBytes + Immutable>(
        &mut self,
        label: &'static str,
        addr: u64,
        align: u64,
        record: &T,
    ) -> bool {
        self.bus
            .write_record(&mut self.port, label, addr, align, record)
    }

    pub fn read_u32(&mut self, label: &'static str, addr: u64, align: u64) -> Option<u32> {
        self.read_record(label, addr, align).map(u32::from_le_bytes)
    }

    pub fn write_u32(&mut self, label: &'static str, addr: u64, align: u64, value: u32) -> bool {
        self.write_record(label, addr, align, &value.to_le_bytes())
    }

    pub fn read_u64(&mut self, label: &'static str, addr: u64, align: u64) -> Option<u64> {
        self.read_record(label, addr, align).map(u64::from_le_bytes)
    }

    pub fn write_u64(&mut self, label: &'static str, addr: u64, align: u64, value: u64) -> bool {
        self.write_record(label, addr, align, &value.to_le_bytes())
    }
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

    /// Creates a [`DmaView`] bound to `port`.
    pub fn view<'a>(&'a mut self, port: &'a mut DmaPort<'_>) -> DmaView<'a> {
        let port = DmaPort {
            memory: &mut *port.memory,
            master: port.master,
        };
        DmaView { bus: self, port }
    }

    fn check_iova(
        &mut self,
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
        true
    }

    fn refused(&mut self, label: &'static str, write: bool, why: Refused) {
        self.violations.push(match why {
            Refused::Untranslated { addr, len } => DmaViolation::TranslationFault {
                label,
                addr,
                len,
                write,
            },
            Refused::NotMemory { addr, len } => DmaViolation::OutOfBounds { label, addr, len },
        });
    }

    pub fn read_bytes(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
        out: &mut [u8],
    ) -> bool {
        let allowed = port.master && self.check_iova(label, addr, out.len(), align, false);
        if allowed && out.is_empty() {
            return true;
        }
        let read = allowed
            && port
                .memory
                .load_at(addr, out)
                .map_err(|why| self.refused(label, false, why))
                .is_ok();
        if !read {
            out.fill(0xff);
        }
        read
    }

    pub fn write_bytes(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
        data: &[u8],
    ) -> bool {
        if !port.master || !self.check_iova(label, addr, data.len(), align, true) {
            return false;
        }
        data.is_empty()
            || port
                .memory
                .store_at(addr, data)
                .map_err(|why| self.refused(label, true, why))
                .is_ok()
    }

    /// Reads a structure that the guest laid out in memory, if all of it can
    /// be read.
    pub fn read_record<T: FromBytes + IntoBytes>(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
    ) -> Option<T> {
        let mut record = T::new_zeroed();
        self.read_bytes(port, label, addr, align, record.as_mut_bytes())
            .then_some(record)
    }

    /// Writes a structure for the guest, or nothing if not all of it can be
    /// written. Returns whether it did.
    pub fn write_record<T: IntoBytes + Immutable>(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
        record: &T,
    ) -> bool {
        self.write_bytes(port, label, addr, align, record.as_bytes())
    }

    pub fn read_u32(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
    ) -> Option<u32> {
        self.read_record(port, label, addr, align)
            .map(u32::from_le_bytes)
    }

    pub fn write_u32(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
        value: u32,
    ) -> bool {
        self.write_record(port, label, addr, align, &value.to_le_bytes())
    }

    pub fn read_u64(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
    ) -> Option<u64> {
        self.read_record(port, label, addr, align)
            .map(u64::from_le_bytes)
    }

    pub fn write_u64(
        &mut self,
        port: &mut DmaPort<'_>,
        label: &'static str,
        addr: u64,
        align: u64,
        value: u64,
    ) -> bool {
        self.write_record(port, label, addr, align, &value.to_le_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Ram;

    #[test]
    fn enforces_alignment_bounds_address_limit_and_quiesce() {
        let mut ram = Ram::new(4096);
        let mut port = DmaPort::new(&mut ram, true);
        let mut dma = DmaBus::new(DmaConfig::BIT32);

        assert!(dma.write_u32(&mut port, "qh", 0x40, 32, 0xdead_beef));
        assert_eq!(dma.read_u32(&mut port, "qh", 0x40, 32), Some(0xdead_beef));
        // Zero-length DMA with unused pointer outside RAM must not panic.
        assert!(dma.read_bytes(&mut port, "zlen", 0xffff_0000, 1, &mut []));
        assert!(dma.violations().is_empty());

        // Misaligned 32-byte structure.
        assert_eq!(dma.read_u32(&mut port, "qtd", 0x50, 32), None);
        // Above 32-bit address limit.
        assert_eq!(dma.read_u32(&mut port, "buf", 0x1_0000_0000, 4), None);
        // Out of RAM bounds (second 2-byte page chunk crosses 4096).
        assert_eq!(dma.read_u32(&mut port, "oob", 4094, 1), None);

        // Post-handoff trap.
        dma.set_quiesced(true);
        assert!(!dma.write_u32(&mut port, "late", 0x40, 4, 0));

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
