//! Cache-as-RAM.
//!
//! Before memory is initialised, firmware gets a stack by pointing a
//! write-back memory type range at addresses with no RAM behind them and
//! enabling the cache. The cache lines it then touches are never written
//! back, so they hold data.
//!
//! The model keeps exactly that: bytes for addresses inside a write-back
//! range, and only where the bus has nothing to write back to (nothing
//! decoded, or ROM). Where real RAM is decoded the cache is transparent and
//! this is not involved.
//!
//! As on the processor, lines are filled only while the cache is enabled
//! (CR0.CD clear) and the address is write-back, but once filled they stay
//! until INVD or WBINVD: setting CR0.CD or reprogramming a range register
//! stops new fills without dropping what the cache holds, and lines already
//! there keep serving accesses. Firmware relies on this when it sets CR0.CD
//! around an MTRR update in the middle of running from cache-as-RAM.

use std::collections::BTreeMap;

use crate::Access;

const PAGE: u64 = 0x1000;
const LINE: u64 = 64;
const CR0_CD: u64 = 1 << 30;
const MTRR_DEF_TYPE: u32 = 0x2ff;
const MTRR_ENABLE: u64 = 1 << 11;
const MASK_VALID: u64 = 1 << 11;
const WRITE_BACK: u64 = 6;
/// Address bits a range register compares, for 36-bit physical addresses.
const ADDRESS_BITS: u64 = 0xf_ffff_f000;

/// Whether `index` is a register that decides where the cache holds data.
pub fn is_range_register(index: u32) -> bool {
    index == MTRR_DEF_TYPE || (0x200..0x214).contains(&index)
}

struct Page {
    bytes: Box<[u8; PAGE as usize]>,
    /// By line, for reads and for writes: PAM can send the two to different
    /// places.
    unbacked: Box<[[Unbacked; (PAGE / LINE) as usize]; 2]>,
}

/// The addresses in a line, one bit each, that decoded to nothing the cache
/// could write back to. A device can be smaller than a line, so one address
/// says nothing about the next.
#[derive(Clone, Copy, Default)]
struct Unbacked {
    addresses: u64,
    /// The [`Pages::decode`](crate::pages::Pages::decode) they are from.
    decode: u64,
}

#[derive(Default)]
pub struct CacheAsRam {
    /// `(base, mask)` of each write-back range lines are filled in; empty
    /// while the cache is disabled.
    ranges: Vec<(u64, u64)>,
    /// The lines filled so far, kept until the cache is invalidated.
    pages: BTreeMap<u64, Page>,
}

impl CacheAsRam {
    /// Recomputes where lines are filled from CR0 and the memory type range
    /// registers, and says whether that changed. What the cache holds stays.
    pub fn update(&mut self, cr0: u64, msr: impl Fn(u32) -> u64) -> bool {
        let on = cr0 & CR0_CD == 0 && msr(MTRR_DEF_TYPE) & MTRR_ENABLE != 0;
        let ranges: Vec<_> = (0x200..0x214)
            .step_by(2)
            .map(|base| (msr(base), msr(base + 1)))
            .filter(|(base, mask)| on && mask & MASK_VALID != 0 && base & 0xff == WRITE_BACK)
            .map(|(base, mask)| (base & mask & ADDRESS_BITS, mask & ADDRESS_BITS))
            .collect();
        let changed = ranges != self.ranges;
        self.ranges = ranges;
        changed
    }

    /// INVD or WBINVD: the cache drops every line. There is nothing to
    /// write back to, so WBINVD loses the data as INVD does. Says whether
    /// there was any.
    pub fn invalidate(&mut self) -> bool {
        let held = !self.pages.is_empty();
        self.pages.clear();
        held
    }

    fn covered(ranges: &[(u64, u64)], addr: u64) -> bool {
        ranges.iter().any(|(base, mask)| addr & mask == *base)
    }

    /// Whether an access to `addr` is the cache's: a line already held, or
    /// one it would fill now.
    pub fn holds(&self, addr: u64) -> bool {
        self.pages.contains_key(&(addr & !(PAGE - 1))) || Self::covered(&self.ranges, addr)
    }

    /// Notes that `addr` decoded to nothing the cache could write back to.
    pub fn set_unbacked(&mut self, addr: u64, access: Access, decode: u64) {
        if let Some(page) = self.pages.get_mut(&(addr & !(PAGE - 1))) {
            let line = &mut page.unbacked[usize::from(access.write)][(addr % PAGE / LINE) as usize];
            if line.decode != decode {
                *line = Unbacked {
                    addresses: 0,
                    decode,
                };
            }
            line.addresses |= 1 << (addr % LINE);
        }
    }

    /// `len` bytes at `addr`, if the cache holds them all in one page and
    /// need not ask the chipset about `addr`.
    pub fn unbacked(
        &mut self,
        addr: u64,
        len: u64,
        access: Access,
        decode: u64,
    ) -> Option<&mut [u8]> {
        let page = self.pages.get_mut(&(addr & !(PAGE - 1)))?;
        let line = page.unbacked[usize::from(access.write)][(addr % PAGE / LINE) as usize];
        let at = (addr % PAGE) as usize;
        (line.decode == decode && line.addresses & 1 << (addr % LINE) != 0)
            .then(|| page.bytes.get_mut(at..at + len as usize))
            .flatten()
    }

    /// The byte at `addr` if a line holding it was filled (debug peek).
    pub fn peek(&self, addr: u64) -> Option<u8> {
        self.pages
            .get(&(addr & !(PAGE - 1)))
            .map(|p| p.bytes[(addr % PAGE) as usize])
    }

    /// The first and last address of each range, below 4 GiB.
    pub fn spans(&self) -> impl Iterator<Item = (u64, u64)> {
        let low = |value: u64| value & 0xffff_ffff;
        self.ranges
            .iter()
            .map(move |(base, mask)| (low(*base), low(base | !mask)))
    }

    /// The byte at `addr`, which the cache [`holds`](Self::holds). A line
    /// not yet in the cache is filled from `backing`, which is what the bus
    /// returns there.
    pub fn read(&mut self, addr: u64, backing: impl FnOnce(u64, &mut [u8])) -> u8 {
        self.page(addr, backing)[(addr % PAGE) as usize]
    }

    pub fn write(&mut self, addr: u64, value: u8, backing: impl FnOnce(u64, &mut [u8])) {
        self.page(addr, backing)[(addr % PAGE) as usize] = value;
    }

    fn page(
        &mut self,
        addr: u64,
        backing: impl FnOnce(u64, &mut [u8]),
    ) -> &mut [u8; PAGE as usize] {
        let base = addr & !(PAGE - 1);
        let page = self.pages.entry(base).or_insert_with(|| {
            let mut bytes = Box::new([0xff; PAGE as usize]);
            backing(base, &mut bytes[..]);
            Page {
                bytes,
                unbacked: Box::new([[Unbacked::default(); (PAGE / LINE) as usize]; 2]),
            }
        });
        &mut page.bytes
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAR_BASE: u64 = 0xfefe_0000;

    /// MTRR0 write-back over 128 KiB at `CAR_BASE`, MTRRs enabled.
    fn msr(index: u32) -> u64 {
        match index {
            MTRR_DEF_TYPE => MTRR_ENABLE,
            0x200 => CAR_BASE | WRITE_BACK,
            0x201 => 0xf_fffe_0000 | MASK_VALID,
            _ => 0,
        }
    }

    fn unbacked(_base: u64, _page: &mut [u8]) {}

    #[test]
    fn lines_survive_cache_disable_until_invalidated() {
        let mut car = CacheAsRam::default();
        assert!(car.update(0, msr));
        car.write(CAR_BASE + 0x58, 0, unbacked);

        // CR0.CD set: no new fills, but the line is still there.
        assert!(car.update(CR0_CD, msr));
        assert!(car.holds(CAR_BASE + 0x58));
        assert!(!car.holds(CAR_BASE + 0x1_0000));
        assert_eq!(car.read(CAR_BASE + 0x58, unbacked), 0);

        // Enabled again, then invalidated: the data is gone.
        assert!(car.update(0, msr));
        assert_eq!(car.read(CAR_BASE + 0x58, unbacked), 0);
        assert!(car.invalidate());
        assert_eq!(car.read(CAR_BASE + 0x58, unbacked), 0xff);
    }

    #[test]
    fn lines_survive_a_range_moving_away() {
        let mut car = CacheAsRam::default();
        car.update(0, msr);
        car.write(CAR_BASE, 0x12, unbacked);
        assert!(car.update(0, |_| 0));
        assert!(car.holds(CAR_BASE));
        assert_eq!(car.read(CAR_BASE, unbacked), 0x12);
        assert!(!car.holds(CAR_BASE + 0x1000));
    }
}
