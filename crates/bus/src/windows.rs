//! What each address reaches, as a list of windows in priority order.
//!
//! A platform lists its windows from its registers. The list is plain data:
//! two lists that compare equal route every access alike, so whatever was
//! remembered from the first still holds under the second. Looking something
//! up changes nothing.
//!
//! Index registers, such as PCI's CF8h, select a register behind a window.
//! They are not part of the list.

use std::marker::PhantomData;
use std::ops::{Range, RangeInclusive};

use crate::{Fixed, Memory, Refused};

/// The kinds of access that a platform decodes apart, such as a data read of
/// a processor in SMM or a write by DMA. An enum without fields.
pub trait Access: Copy + 'static {
    /// All of them, at most 64.
    const ALL: &'static [Self];

    /// Its place in [`Self::ALL`].
    fn index(self) -> usize;
}

/// Some of the kinds of access of a platform.
#[derive(Debug, PartialEq, Eq)]
pub struct Accesses<A>(u64, PhantomData<A>);

impl<A> Clone for Accesses<A> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<A> Copy for Accesses<A> {}

impl<A: Access> Accesses<A> {
    pub const ALL: Self = {
        assert!(!A::ALL.is_empty() && A::ALL.len() <= 64);
        Self(u64::MAX >> (64 - A::ALL.len()), PhantomData)
    };

    pub fn without(self, others: impl Into<Self>) -> Self {
        Self(self.0 & !others.into().0, PhantomData)
    }

    fn has(self, access: A) -> bool {
        self.0 >> access.index() & 1 != 0
    }
}

impl<A: Access, const N: usize> From<[A; N]> for Accesses<A> {
    fn from(of: [A; N]) -> Self {
        let bits = of.iter().fold(0, |bits, access| bits | 1 << access.index());
        Self(bits, PhantomData)
    }
}

/// What is behind a window, and which part of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Behind<W> {
    /// Nothing answers, also not a window further down.
    Nothing,
    /// The platform's main memory, from this address.
    Ram(u64),
    /// Memory that ignores writes, and may change by itself.
    Rom(u64),
    /// Registers, from this offset.
    Registers(W, u64),
}

impl<W> Behind<W> {
    fn offset(&self) -> u64 {
        match *self {
            Self::Nothing => 0,
            Self::Ram(offset) | Self::Rom(offset) | Self::Registers(_, offset) => offset,
        }
    }

    /// What is `distance` further on.
    fn further(self, distance: u64) -> Self {
        match self {
            Self::Nothing => Self::Nothing,
            Self::Ram(offset) => Self::Ram(offset + distance),
            Self::Rom(offset) => Self::Rom(offset + distance),
            Self::Registers(window, offset) => Self::Registers(window, offset + distance),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Window<W, A> {
    first: u64,
    last: u64,
    of: Accesses<A>,
    /// What `first` reaches.
    behind: Behind<W>,
}

/// What an address reaches, and the addresses around it with the same answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Found<W> {
    pub behind: Behind<W>,
    /// The first and last address this holds for, at the same distance.
    pub first: u64,
    pub last: u64,
}

impl<W> Found<W> {
    /// Whether it holds for all of `len` bytes at `addr`.
    pub fn covers(&self, addr: u64, len: u64) -> bool {
        (self.first..=self.last).contains(&addr) && len <= (self.last - addr).saturating_add(1)
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Windows<W, A>(Vec<Window<W, A>>);

impl<W, A> Default for Windows<W, A> {
    fn default() -> Self {
        Self(Vec::new())
    }
}

impl<W: Copy, A: Access> Windows<W, A> {
    pub fn clear(&mut self) {
        self.0.clear();
    }

    /// Adds a window below those there are, for some kinds of access. The
    /// others see what is further down.
    pub fn add(
        &mut self,
        range: RangeInclusive<u64>,
        of: impl Into<Accesses<A>>,
        behind: Behind<W>,
    ) {
        let of = of.into();
        if range.is_empty() || of.0 == 0 {
            return;
        }
        let (first, last) = range.into_inner();
        // Nothing is behind the part that is past the highest offset.
        let last = last.min(first.saturating_add(u64::MAX - behind.offset()));
        self.0.push(Window {
            first,
            last,
            of,
            behind,
        });
    }

    /// Adds registers for every access.
    pub fn registers(&mut self, base: u64, len: u64, window: W) {
        let last = len.checked_sub(1).and_then(|len| base.checked_add(len));
        if let Some(last) = last {
            self.add(base..=last, Accesses::ALL, Behind::Registers(window, 0));
        }
    }

    /// The first window at `addr` for this access, as far around it as no
    /// other one is ahead of it. Where there is none, the hole.
    pub fn find(&self, addr: u64, access: A) -> Found<W> {
        let (mut first, mut last) = (0, u64::MAX);
        for window in self.0.iter().filter(|w| w.of.has(access)) {
            if window.last < addr {
                first = first.max(window.last + 1);
            } else if window.first > addr {
                last = last.min(window.first - 1);
            } else {
                return Found {
                    behind: window.behind.further(addr - window.first),
                    first: first.max(window.first),
                    last: last.min(window.last),
                };
            }
        }
        Found {
            behind: Behind::Nothing,
            first,
            last,
        }
    }

    /// How much main memory the windows reach.
    pub fn ram_len(&self) -> u64 {
        let ends = self.0.iter().filter_map(|window| match window.behind {
            Behind::Ram(offset) => Some((offset + (window.last - window.first)).saturating_add(1)),
            _ => None,
        });
        ends.max().unwrap_or(0)
    }
}

/// Main memory as a bus master reaches it through the windows.
pub struct BehindWindows<'a, W, A> {
    pub windows: &'a Windows<W, A>,
    /// What its reads and its writes are.
    pub read: A,
    pub write: A,
    pub ram: &'a mut dyn Fixed,
}

impl<'a, W: Copy, A: Access> BehindWindows<'a, W, A> {
    /// The parts of an access that have one window each: where each is in
    /// main memory, and which bytes of the access it is.
    fn parts(
        &self,
        addr: u64,
        len: usize,
        write: bool,
    ) -> impl Iterator<Item = Result<(u64, Range<usize>), Refused>> + use<'a, W, A> {
        let access = if write { self.write } else { self.read };
        let windows = self.windows;
        let mut done = 0;
        std::iter::from_fn(move || {
            let left = len - done;
            let start = done;
            done = len;
            (left > 0).then(|| {
                let at = addr.checked_add(start as u64);
                let at = at.ok_or(Refused::NotMemory {
                    addr: u64::MAX,
                    len: left,
                })?;
                let found = windows.find(at, access);
                let more = usize::try_from(found.last - at).unwrap_or(usize::MAX);
                let len = left.min(more.saturating_add(1));
                done = start + len;
                match found.behind {
                    Behind::Ram(at) => Ok((at, start..done)),
                    _ => Err(Refused::NotMemory { addr: at, len }),
                }
            })
        })
    }
}

impl<W: Copy, A: Access> Fixed for BehindWindows<'_, W, A> {}

impl<W: Copy, A: Access> Memory for BehindWindows<'_, W, A> {
    fn check(&self, addr: u64, len: usize, write: bool) -> Result<(), Refused> {
        self.parts(addr, len, write).try_for_each(|part| {
            let (at, bytes) = part?;
            let checked = self.ram.check(at, bytes.len(), write);
            checked.map_err(|why| why.seen_from(addr + bytes.start as u64, at))
        })
    }

    fn load_at(&self, addr: u64, buf: &mut [u8]) -> Result<(), Refused> {
        self.parts(addr, buf.len(), false).try_for_each(|part| {
            let (at, bytes) = part?;
            let start = addr + bytes.start as u64;
            let loaded = self.ram.load_at(at, &mut buf[bytes]);
            loaded.map_err(|why| why.seen_from(start, at))
        })
    }

    fn store_at(&mut self, addr: u64, bytes: &[u8]) -> Result<(), Refused> {
        self.check(addr, bytes.len(), true)?;
        for part in self.parts(addr, bytes.len(), true) {
            let (at, part) = part?;
            self.ram.store_at(at, &bytes[part])?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Ram, Width};

    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Bus {
        Cpu,
        Smm,
        DmaRead,
        DmaWrite,
    }

    impl Access for Bus {
        const ALL: &'static [Self] = &[Self::Cpu, Self::Smm, Self::DmaRead, Self::DmaWrite];

        fn index(self) -> usize {
            self as usize
        }
    }

    /// Whoever remembers a [`Found`] relies on it for every address it
    /// covers, and on the hole around an address without a window. Compares
    /// that with looking up each address, for lists of windows at random
    /// places in the lowest and the highest addresses.
    #[test]
    fn what_is_found_holds_for_all_it_covers() {
        const SPACE: u64 = 40;
        let mut seed = 0x5eed_u64;
        let mut below = |n: u64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed % n
        };
        for base in [0, u64::MAX - (SPACE - 1)].repeat(1000) {
            let mut windows = Windows::default();
            let mut plain = Vec::new();
            for id in 0..6u64 {
                let (a, b) = (below(SPACE), below(SPACE));
                let range = base + a.min(b)..=base + a.max(b);
                let closed = Bus::ALL[below(4) as usize];
                let behind = match below(4) {
                    0 => Behind::Nothing,
                    _ => Behind::Registers(id, id),
                };
                let of = Accesses::ALL.without([closed]);
                windows.add(range.clone(), of, behind);
                plain.push((range, closed, behind));
            }
            let all = (0..SPACE).flat_map(|at| Bus::ALL.iter().map(move |&bus| (base + at, bus)));
            for (addr, access) in all {
                let expected = |addr: u64| {
                    let window = plain
                        .iter()
                        .find(|(range, closed, ..)| range.contains(&addr) && *closed != access);
                    window.map_or(Behind::Nothing, |(range, _, behind)| match *behind {
                        Behind::Registers(id, at) => {
                            Behind::Registers(id, at + (addr - range.start()))
                        }
                        nothing => nothing,
                    })
                };
                let found = windows.find(addr, access);
                assert!(found.covers(addr, 1));
                assert_eq!(found.behind, expected(addr));
                let (first, last) = (found.first.max(base), found.last.min(base + (SPACE - 1)));
                for other in first..=last {
                    let there = match found.behind {
                        Behind::Registers(id, at) => {
                            Behind::Registers(id, at.wrapping_add(other).wrapping_sub(addr))
                        }
                        nothing => nothing,
                    };
                    assert_eq!(there, expected(other));
                }
            }
        }
    }

    #[test]
    fn dma_lands_in_all_the_memory_it_spans_or_in_none() {
        let mut windows = Windows::default();
        // RAM that only SMM reaches, and registers.
        windows.add(0x400..=0x4ff, [Bus::Smm], Behind::Ram(0x400));
        windows.add(0x400..=0x4ff, Accesses::ALL, Behind::Nothing);
        windows.registers(0x800, 0x100, ());
        windows.add(0..=0xfff, Accesses::ALL, Behind::Ram(0));
        // Remapped, and longer than the memory is.
        windows.add(0x1000..=0x2fff, Accesses::ALL, Behind::Ram(0x1800));
        let mut ram = Ram::new(0x2000);
        let mut memory = BehindWindows {
            windows: &windows,
            read: Bus::DmaRead,
            write: Bus::DmaWrite,
            ram: &mut ram,
        };
        assert_eq!(memory.store_at(0xffe, &[1, 2, 3, 4]), Ok(()));
        assert_eq!(memory.get(0xffe, Width::B4), Some(0x0403_0201));
        let refused = |addr, len| Err(Refused::NotMemory { addr, len });
        assert_eq!(memory.store_at(0x3fe, &[5; 4]), refused(0x400, 2));
        assert_eq!(memory.store_at(0x7fe, &[5; 4]), refused(0x800, 2));
        // Past the end of the memory, and of all windows.
        assert_eq!(memory.store_at(0x17fe, &[5; 4]), refused(0x1800, 2));
        assert_eq!(memory.store_at(0x3000, &[5; 4]), refused(0x3000, 4));
        for untouched in [0x3fe, 0x7fe, 0x17fe] {
            assert_eq!(memory.get(untouched, Width::B2), Some(0));
        }
        (memory.read, memory.write) = (Bus::Smm, Bus::Smm);
        assert_eq!(memory.store_at(0x3fe, &[5; 4]), Ok(()));
        assert_eq!(ram.get(0x1800, Width::B2), Some(0x0403));
    }
}
