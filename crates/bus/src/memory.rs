//! Memory as a bus master other than a processor reaches it.
//!
//! What stands between a device and main memory is a [`Memory`] in front of
//! another one. A device only ever sees the first, so it cannot go around.

use std::ops::Range;

use crate::{Ram, Width};

/// Memory that DMA goes to.
pub trait Memory {
    /// Whether DMA reaches memory at all of `len` bytes at `addr`.
    fn check(&self, addr: u64, len: usize, write: bool) -> Result<(), Refused>;

    /// Reads the bytes at `addr`. On an error, `buf` has those before it.
    fn load_at(&self, addr: u64, buf: &mut [u8]) -> Result<(), Refused>;

    /// Stores all of the bytes at `addr`, or none of them.
    fn store_at(&mut self, addr: u64, bytes: &[u8]) -> Result<(), Refused>;

    /// A value, if all of it is memory.
    fn get(&self, addr: u64, width: Width) -> Option<u64> {
        let mut bytes = [0; 8];
        self.load_at(addr, &mut bytes[..width.bytes() as usize])
            .ok()?;
        Some(u64::from_le_bytes(bytes))
    }
}

/// A [`Memory`] where what is at an address does not depend on what the
/// memory holds. A store can then not move the rest of itself, which behind
/// two IOMMUs it could.
pub trait Fixed: Memory {}

/// Where DMA did not get to memory: the first such bytes, at the address that
/// the asker used for them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// The IOMMU does not map this device address.
    Untranslated { addr: u64, len: usize },
    /// Nothing is at this address, or something that DMA does not reach.
    NotMemory { addr: u64, len: usize },
}

impl Refused {
    /// The same bytes at the address the device used, where `inner` in the
    /// memory behind is `addr` in the one in front.
    pub(crate) fn seen_from(self, addr: u64, inner: u64) -> Self {
        let outer = |at| addr + (at - inner);
        match self {
            Self::Untranslated { addr, len } => Self::Untranslated {
                addr: outer(addr),
                len,
            },
            Self::NotMemory { addr, len } => Self::NotMemory {
                addr: outer(addr),
                len,
            },
        }
    }
}

impl Fixed for Ram {}

impl Memory for Ram {
    fn check(&self, addr: u64, len: usize, _write: bool) -> Result<(), Refused> {
        let there = (self.len() as u64).saturating_sub(addr);
        match len.checked_sub(there.min(len as u64) as usize) {
            None | Some(0) => Ok(()),
            Some(missing) => Err(Refused::NotMemory {
                addr: addr.saturating_add((len - missing) as u64),
                len: missing,
            }),
        }
    }

    fn load_at(&self, addr: u64, buf: &mut [u8]) -> Result<(), Refused> {
        if let Ok(at) = usize::try_from(addr) {
            self.load(at, buf);
        }
        self.check(addr, buf.len(), false)
    }

    fn store_at(&mut self, addr: u64, bytes: &[u8]) -> Result<(), Refused> {
        self.check(addr, bytes.len(), true)?;
        if let Ok(at) = usize::try_from(addr) {
            self.store(at, bytes);
        }
        Ok(())
    }
}

/// Maps the addresses a device uses to those of the memory behind it.
pub trait DmaTranslator {
    /// Where `iova` is. This holds for the rest of its 4 KiB page. `memory`
    /// is where the tables are.
    fn translate(&self, memory: &dyn Memory, iova: u64, write: bool) -> Option<u64>;

    /// What went wrong if it is nowhere.
    fn refused(&self, addr: u64, len: usize) -> Refused {
        Refused::Untranslated { addr, len }
    }
}

impl DmaTranslator for &dyn DmaTranslator {
    fn translate(&self, memory: &dyn Memory, iova: u64, write: bool) -> Option<u64> {
        (**self).translate(memory, iova, write)
    }

    fn refused(&self, addr: u64, len: usize) -> Refused {
        (**self).refused(addr, len)
    }
}

/// Memory behind an IOMMU, or a host bridge that keeps DMA out of some of it.
pub struct Translated<'a, T> {
    pub memory: &'a mut dyn Fixed,
    pub translator: T,
}

impl<T: DmaTranslator> Translated<'_, T> {
    /// The parts of an access by page: where each is in memory, and which
    /// bytes of the access it is.
    fn pages(
        &self,
        addr: u64,
        len: usize,
        write: bool,
    ) -> impl Iterator<Item = Result<(u64, Range<usize>), Refused>> {
        const PAGE: u64 = 0x1000;
        let mut done = 0;
        std::iter::from_fn(move || {
            let left = len - done;
            let start = done;
            done = len;
            (left > 0).then(|| {
                let refused = |addr, len| self.translator.refused(addr, len);
                let iova = addr.checked_add(start as u64);
                let iova = iova.ok_or_else(|| refused(u64::MAX, left))?;
                let part = left.min((PAGE - iova % PAGE) as usize);
                done = start + part;
                let at = self.translator.translate(self.memory, iova, write);
                Ok((at.ok_or_else(|| refused(iova, part))?, start..done))
            })
        })
    }
}

impl<T: DmaTranslator> Memory for Translated<'_, T> {
    fn check(&self, addr: u64, len: usize, write: bool) -> Result<(), Refused> {
        self.pages(addr, len, write).try_for_each(|page| {
            let (at, bytes) = page?;
            let checked = self.memory.check(at, bytes.len(), write);
            checked.map_err(|why| why.seen_from(addr + bytes.start as u64, at))
        })
    }

    fn load_at(&self, addr: u64, buf: &mut [u8]) -> Result<(), Refused> {
        self.pages(addr, buf.len(), false).try_for_each(|page| {
            let (at, bytes) = page?;
            let iova = addr + bytes.start as u64;
            let loaded = self.memory.load_at(at, &mut buf[bytes]);
            loaded.map_err(|why| why.seen_from(iova, at))
        })
    }

    fn store_at(&mut self, addr: u64, bytes: &[u8]) -> Result<(), Refused> {
        // Look all of it up first: the bytes can land in the tables.
        let pages = self.pages(addr, bytes.len(), true).map(|page| {
            let (at, part) = page?;
            let checked = self.memory.check(at, part.len(), true);
            checked.map_err(|why| why.seen_from(addr + part.start as u64, at))?;
            Ok((at, part))
        });
        let pages: Vec<_> = pages.collect::<Result<_, _>>()?;
        for (at, part) in pages {
            self.memory.store_at(at, &bytes[part])?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Swaps the first two pages, and has the last one at the first.
    struct Swapped;

    impl DmaTranslator for Swapped {
        fn translate(&self, _: &dyn Memory, iova: u64, _write: bool) -> Option<u64> {
            match iova {
                0..0x2000 => Some(iova ^ 0x1000),
                _ => iova.checked_sub(u64::MAX - 0xfff),
            }
        }
    }

    #[test]
    fn a_store_lands_everywhere_or_nowhere() {
        let mut ram = Ram::new(0x1800);
        let mut behind = Translated {
            memory: &mut ram,
            translator: Swapped,
        };
        assert_eq!(
            behind.store_at(0xffe, &[1, 2, 3, 4]),
            Err(Refused::NotMemory {
                addr: 0xffe,
                len: 2
            })
        );
        assert_eq!(
            behind.store_at(0x1ffe, &[1, 2, 3, 4]),
            Err(Refused::Untranslated {
                addr: 0x2000,
                len: 2
            })
        );
        // Not on to address zero.
        assert!(behind.store_at(u64::MAX, &[1, 2]).is_err());
        assert_eq!(behind.store_at(0x7fe, &[1, 2]), Ok(()));
        assert_eq!(behind.get(0x7fe, Width::B2), Some(0x0201));
        assert_eq!(behind.get(0x7fe, Width::B4), None);
        let mut stored = vec![0; 0x1800];
        ram.load(0, &mut stored);
        assert_eq!(stored.iter().map(|&b| u32::from(b)).sum::<u32>(), 3);
    }
}
