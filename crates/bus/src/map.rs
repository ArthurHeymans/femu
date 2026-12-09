use std::fmt;

use crate::{Device, Width};

/// No device claims this address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unmapped;

/// A new region would overlap one that is already mapped.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Overlap {
    pub name: String,
    pub with: String,
}

impl fmt::Display for Overlap {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "region {} overlaps {}", self.name, self.with)
    }
}

impl std::error::Error for Overlap {}

struct Region {
    base: u64,
    /// Inclusive, so a region may end at the top of the address space.
    last: u64,
    name: String,
    device: Box<dyn Device>,
}

/// Routes addresses to non-overlapping device regions.
///
/// An access belongs to the region containing its first byte; the device
/// decides what the bytes past its end read as.
#[derive(Default)]
pub struct AddressMap {
    /// Sorted by base.
    regions: Vec<Region>,
}

impl AddressMap {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn map(
        &mut self,
        base: u64,
        len: u64,
        name: impl Into<String>,
        device: impl Device + 'static,
    ) -> Result<(), Overlap> {
        assert!(len > 0, "empty region");
        let last = base.checked_add(len - 1).expect("region wraps");
        let name = name.into();
        let at = self.regions.partition_point(|r| r.base < base);
        let clash = [at.checked_sub(1), Some(at)]
            .into_iter()
            .flatten()
            .filter_map(|i| self.regions.get(i))
            .find(|r| r.base <= last && base <= r.last);
        if let Some(clash) = clash {
            return Err(Overlap {
                name,
                with: clash.name.clone(),
            });
        }
        self.regions.insert(
            at,
            Region {
                base,
                last,
                name,
                device: Box::new(device),
            },
        );
        Ok(())
    }

    fn find(&mut self, addr: u64) -> Result<&mut Region, Unmapped> {
        let at = self.regions.partition_point(|r| r.base <= addr);
        let region = at.checked_sub(1).map(|i| &mut self.regions[i]);
        region.filter(|r| addr <= r.last).ok_or(Unmapped)
    }

    pub fn read(&mut self, addr: u64, width: Width) -> Result<u64, Unmapped> {
        let region = self.find(addr)?;
        Ok(region.device.read(addr - region.base, width) & width.mask())
    }

    pub fn write(&mut self, addr: u64, width: Width, value: u64) -> Result<(), Unmapped> {
        let region = self.find(addr)?;
        region
            .device
            .write(addr - region.base, width, value & width.mask());
        Ok(())
    }

    /// Copies plain memory starting at `addr` into `buf` and returns how many
    /// bytes it could supply without leaving the region or touching a device
    /// with side effects.
    pub fn peek(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        let Ok(region) = self.find(addr) else {
            return 0;
        };
        let offset = (addr - region.base) as usize;
        let Some(bytes) = region.device.bytes().and_then(|b| b.get(offset..)) else {
            return 0;
        };
        let len = bytes.len().min(buf.len());
        buf[..len].copy_from_slice(&bytes[..len]);
        len
    }

    /// The region that claims `addr`.
    pub fn region(&mut self, addr: u64) -> Option<RegionInfo<'_>> {
        let region = self.find(addr).ok()?;
        Some(RegionInfo {
            name: &region.name,
            memory: region.device.bytes().is_some(),
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegionInfo<'a> {
    pub name: &'a str,
    /// Plain memory, as opposed to a device whose accesses are worth tracing.
    pub memory: bool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Ram, Rom};

    #[test]
    fn routes_by_first_byte_and_reports_holes() {
        let mut map = AddressMap::new();
        map.map(0x1000, 0x10, "ram", Ram::new(0x10)).unwrap();
        map.write(0x100e, Width::B2, 0xbeef).unwrap();
        assert_eq!(map.read(0x100e, Width::B2), Ok(0xbeef));
        // The access starts inside the region; bytes past it are undriven.
        assert_eq!(map.read(0x100f, Width::B2), Ok(0xffbe));
        assert_eq!(map.read(0x1010, Width::B1), Err(Unmapped));
        assert_eq!(map.read(0xfff, Width::B1), Err(Unmapped));
    }

    #[test]
    fn rejects_overlap_and_allows_the_top_of_the_space() {
        let mut map = AddressMap::new();
        let rom = Rom::new(vec![0xaa; 0x100]);
        map.map(u64::MAX - 0xff, 0x100, "top", rom.clone()).unwrap();
        assert_eq!(map.read(u64::MAX, Width::B1), Ok(0xaa));
        map.map(0x20, 0x10, "a", rom.tail(0x10)).unwrap();
        for (base, len) in [(0x10, 0x11), (0x2f, 1), (0x28, 0x100), (0, 0x1000)] {
            let err = map.map(base, len, "b", Ram::new(1)).unwrap_err();
            assert_eq!(err.with, "a", "{base:#x}+{len:#x}");
        }
        map.map(0x30, 1, "c", Ram::new(1)).unwrap();
        map.map(0x1f, 1, "d", Ram::new(1)).unwrap();
    }
}
