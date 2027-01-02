//! Lays one bus access over the registers of a block. This is the runtime
//! half of `#[derive(Device)]`, and of devices that decode by hand.
//!
//! Registers behave as if the bus had byte enables: an access may cover part
//! of a register, all of it, or several registers at once.

use crate::{Device, Width};

/// The bytes shared by an access at `offset` and a register at `at`, as
/// `(first, count)` relative to the access.
pub fn overlap(offset: u64, width: Width, at: u64, len: u64) -> Option<(u64, u64)> {
    let start = u128::from(offset).max(u128::from(at));
    let end =
        (u128::from(offset) + u128::from(width.bytes())).min(u128::from(at) + u128::from(len));
    if start >= end {
        return None;
    }
    let first = u64::try_from(start - u128::from(offset)).ok()?;
    let count = u64::try_from(end - start).ok()?;
    Some((first, count))
}

/// Calls `each` with `(offset in the device, width)` for the part of an
/// access that falls inside a nested device at `at`.
fn forward(first: u64, count: u64, inner: u64, mut each: impl FnMut(u64, u64, Width)) {
    match Width::from_bytes(count as usize) {
        Some(width) => each(first, inner, width),
        // An odd number of bytes: the access straddles the edge of the block.
        None => (0..count).for_each(|i| each(first + i, inner + i, Width::B1)),
    }
}

pub struct Read {
    offset: u64,
    width: Width,
    value: u64,
    /// One bit per byte of the access that a register supplied.
    supplied: u8,
}

impl Read {
    pub fn new(offset: u64, width: Width) -> Self {
        Self {
            offset,
            width,
            value: 0,
            supplied: 0,
        }
    }

    pub fn touches(&self, at: u64, len: u64) -> bool {
        overlap(self.offset, self.width, at, len).is_some()
    }

    fn put(&mut self, first: u64, count: u64, bytes: u64) {
        let mask = u64::MAX >> (64 - 8 * count);
        self.value |= (bytes & mask) << (8 * first);
        self.supplied |= (((1u16 << count) - 1) << first) as u8;
    }

    /// Supplies the value of the register at `at`.
    pub fn supply(&mut self, at: u64, len: u64, value: u64) {
        if let Some((first, count)) = overlap(self.offset, self.width, at, len) {
            let skipped = self.offset + first - at;
            self.put(first, count, value >> (8 * skipped));
        }
    }

    /// Reads from a nested device at `at`.
    pub fn forward(&mut self, at: u64, len: u64, device: &mut dyn Device) {
        if let Some((first, count)) = overlap(self.offset, self.width, at, len) {
            let inner = self.offset + first - at;
            forward(first, count, inner, |first, inner, width| {
                let value = device.read(inner, width);
                self.put(first, width.bytes(), value);
            });
        }
    }

    /// The assembled value, with `fill` in the bytes no register claimed.
    pub fn finish(self, fill: u8) -> u64 {
        self.finish_over(u64::from_le_bytes([fill; 8]))
    }

    /// The assembled value, with the bytes of `background` where no register
    /// claimed them.
    pub fn finish_over(self, background: u64) -> u64 {
        (0..self.width.bytes())
            .filter(|byte| self.supplied & 1 << byte == 0)
            .fold(self.value, |value, byte| {
                value | background & 0xff << (8 * byte)
            })
    }
}

pub struct Write {
    offset: u64,
    width: Width,
    value: u64,
}

/// The part of a write that lands in one register.
pub struct Part {
    /// The register bits being written.
    bits: u64,
    /// The written value, positioned in the register.
    value: u64,
}

impl Write {
    pub fn new(offset: u64, width: Width, value: u64) -> Self {
        Self {
            offset,
            width,
            value,
        }
    }

    pub fn part(&self, at: u64, len: u64) -> Option<Part> {
        let (first, count) = overlap(self.offset, self.width, at, len)?;
        let shift = 8 * (self.offset + first - at);
        let mask = u64::MAX >> (64 - 8 * count);
        Some(Part {
            bits: mask << shift,
            value: (self.value >> (8 * first) & mask) << shift,
        })
    }

    /// The part that lands in the aligned dword where the write starts. The
    /// bytes after that dword are not in it.
    pub fn first_u32(&self) -> DwordPart {
        let part = self.part(self.offset & !3, 4);
        DwordPart(part.expect("a write covers the byte where it starts"))
    }

    /// Writes to a nested device at `at`.
    pub fn forward(&self, at: u64, len: u64, device: &mut dyn Device) {
        if let Some((first, count)) = overlap(self.offset, self.width, at, len) {
            let inner = self.offset + first - at;
            forward(first, count, inner, |first, inner, width| {
                device.write(inner, width, self.value >> (8 * first) & width.mask());
            });
        }
    }
}

impl Part {
    /// The register value after this write. Bits in `writable` take the
    /// written value; bits in `write_one_to_clear` are cleared by a one.
    pub fn apply(&self, old: u64, writable: u64, write_one_to_clear: u64) -> u64 {
        let plain = self.bits & writable & !write_one_to_clear;
        let cleared = self.bits & self.value & write_one_to_clear;
        (old & !plain | self.value & plain) & !cleared
    }
}

/// The part of a write that lands in one dword register.
pub struct DwordPart(Part);

impl DwordPart {
    /// The register with the written bytes replaced, for plain storage.
    pub fn merge(&self, old: u32) -> u32 {
        self.0.apply(old.into(), u32::MAX.into(), 0) as u32
    }

    /// The written bytes, with zeros in the others. This is for registers
    /// where a one is a command, such as write-one-to-clear: merging would
    /// repeat the ones that they read as.
    pub fn written(&self) -> u32 {
        self.0.value as u32
    }
}

/// Plain read-write storage, for the stretch of a block that firmware
/// programs but nothing in the model reacts to.
#[derive(Clone)]
pub struct Latch<const N: usize>([u8; N]);

impl<const N: usize> Default for Latch<N> {
    fn default() -> Self {
        Self([0; N])
    }
}

impl<const N: usize> Device for Latch<N> {
    fn storage_only(&self, _offset: u64) -> bool {
        true
    }

    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let byte = |i| {
            offset
                .checked_add(i)
                .and_then(|a| usize::try_from(a).ok())
                .and_then(|a| self.0.get(a))
                .copied()
                .unwrap_or(0)
        };
        (0..width.bytes()).fold(0, |value, i| value | u64::from(byte(i)) << (8 * i))
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        for i in 0..width.bytes() {
            let at = offset.checked_add(i).and_then(|a| usize::try_from(a).ok());
            if let Some(byte) = at.and_then(|a| self.0.get_mut(a)) {
                *byte = (value >> (8 * i)) as u8;
            }
        }
    }

    fn reset(&mut self) {
        self.0 = [0; N];
    }
}

/// Sparse byte-addressed register bank for large MMIO windows (e.g. Intel PCR,
/// PWRM, or Gen9 graphics apertures) without allocating megabytes up front.
#[derive(Clone, Debug, Default)]
pub struct SparseRegs(std::collections::BTreeMap<u32, u8>);

impl SparseRegs {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn get_u32(&self, offset: u32) -> u32 {
        let bytes = std::array::from_fn::<u8, 4, _>(|i| {
            self.0
                .get(&offset.wrapping_add(i as u32))
                .copied()
                .unwrap_or(0)
        });
        u32::from_le_bytes(bytes)
    }

    pub fn set_u32(&mut self, offset: u32, value: u32) {
        for (i, b) in value.to_le_bytes().into_iter().enumerate() {
            self.0.insert(offset.wrapping_add(i as u32), b);
        }
    }

    pub fn read_with(&self, offset: u64, width: Width, mut default: impl FnMut(u32) -> u8) -> u64 {
        let base = offset as u32;
        (0..width.bytes() as u32).fold(0u64, |acc, i| {
            let addr = base.wrapping_add(i);
            let b = self.0.get(&addr).copied().unwrap_or_else(|| default(addr));
            acc | (u64::from(b) << (i * 8))
        })
    }

    pub fn write_with(
        &mut self,
        offset: u64,
        width: Width,
        value: u64,
        mut writable: impl FnMut(u32) -> bool,
    ) {
        let base = offset as u32;
        for i in 0..width.bytes() as u32 {
            let addr = base.wrapping_add(i);
            if writable(addr) {
                self.0.insert(addr, ((value >> (i * 8)) & 0xff) as u8);
            }
        }
    }

    pub fn clear(&mut self) {
        self.0.clear();
    }
}

impl Device for SparseRegs {
    fn storage_only(&self, _offset: u64) -> bool {
        true
    }

    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.read_with(offset, width, |_| 0)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.write_with(offset, width, value, |_| true);
    }

    fn reset(&mut self) {
        self.clear();
    }
}
