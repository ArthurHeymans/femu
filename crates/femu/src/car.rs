//! Cache-as-RAM.
//!
//! Before memory is initialised, firmware gets a stack by pointing a
//! write-back memory type range at addresses with no RAM behind them and
//! enabling the cache. The cache lines it then touches are never written
//! back, so they hold data.
//!
//! The model keeps exactly that: bytes for addresses inside a write-back
//! range while the cache is on, and only where the bus has nothing to write
//! back to (nothing decoded, or ROM). Where real RAM is decoded the cache is
//! transparent and this is not involved.

use std::collections::{BTreeMap, HashMap};

const PAGE: u64 = 0x1000;
const CR0_CD: u64 = 1 << 30;
const MTRR_DEF_TYPE: u32 = 0x2ff;
const MTRR_ENABLE: u64 = 1 << 11;
const MASK_VALID: u64 = 1 << 11;
const WRITE_BACK: u64 = 6;
/// Address bits a range register compares, for 36-bit physical addresses.
const ADDRESS_BITS: u64 = 0xf_ffff_f000;

/// Whether `index` is a register that decides where the cache holds data.
pub fn is_range_register(index: u32) -> bool {
    index == MTRR_DEF_TYPE || (0x200..0x210).contains(&index)
}

#[derive(Default)]
pub struct CacheAsRam {
    /// `(base, mask)` of each active write-back range.
    ranges: Vec<(u64, u64)>,
    pages: HashMap<u64, Box<[u8; PAGE as usize]>>,
}

impl CacheAsRam {
    /// Recomputes the ranges from CR0 and the memory type range registers,
    /// and says whether they changed. Data outside the new ranges is gone,
    /// as it is when the cache is disabled or the range moved away.
    pub fn update(&mut self, cr0: u64, msrs: &BTreeMap<u32, u64>) -> bool {
        let msr = |index: u32| msrs.get(&index).copied().unwrap_or(0);
        let on = cr0 & CR0_CD == 0 && msr(MTRR_DEF_TYPE) & MTRR_ENABLE != 0;
        let ranges: Vec<_> = (0x200..0x210)
            .step_by(2)
            .map(|base| (msr(base), msr(base + 1)))
            .filter(|(base, mask)| on && mask & MASK_VALID != 0 && base & 0xff == WRITE_BACK)
            .map(|(base, mask)| (base & mask & ADDRESS_BITS, mask & ADDRESS_BITS))
            .collect();
        let changed = ranges != self.ranges;
        self.ranges = ranges;
        self.pages
            .retain(|page, _| Self::covered(&self.ranges, *page));
        changed
    }

    fn covered(ranges: &[(u64, u64)], addr: u64) -> bool {
        ranges.iter().any(|(base, mask)| addr & mask == *base)
    }

    pub fn covers(&self, addr: u64) -> bool {
        Self::covered(&self.ranges, addr)
    }

    /// The first and last address of each range, below 4 GiB.
    pub fn spans(&self) -> impl Iterator<Item = (u64, u64)> {
        let low = |value: u64| value & 0xffff_ffff;
        self.ranges
            .iter()
            .map(move |(base, mask)| (low(*base), low(base | !mask)))
    }

    /// The byte at `addr`. A line not yet in the cache is filled from
    /// `backing`, which is what the bus returns there.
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
        self.pages.entry(base).or_insert_with(|| {
            let mut page = Box::new([0xff; PAGE as usize]);
            backing(base, &mut page[..]);
            page
        })
    }
}
