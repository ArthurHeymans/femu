use std::rc::Rc;

use crate::{Device, Width};

/// The bytes of an access that is wholly inside the memory.
fn inside(offset: u64, width: Width, len: usize) -> Option<std::ops::Range<usize>> {
    let start = usize::try_from(offset).ok()?;
    let end = start.checked_add(width.bytes() as usize)?;
    (end <= len).then_some(start..end)
}

fn load(bytes: &[u8], offset: u64, width: Width) -> u64 {
    if let Some(range) = inside(offset, width, bytes.len()) {
        let bytes = &bytes[range];
        return match width {
            Width::B1 => bytes[0].into(),
            Width::B2 => u16::from_le_bytes(bytes.try_into().unwrap()).into(),
            Width::B4 => u32::from_le_bytes(bytes.try_into().unwrap()).into(),
            Width::B8 => u64::from_le_bytes(bytes.try_into().unwrap()),
        };
    }
    let mut value = 0;
    for i in 0..width.bytes() {
        let byte = offset
            .checked_add(i)
            .and_then(|a| usize::try_from(a).ok())
            .and_then(|at| bytes.get(at));
        // Past the end of the memory nothing drives the bus.
        value |= u64::from(*byte.unwrap_or(&0xff)) << (8 * i);
    }
    value
}

/// Read-write memory. Large ones are split into banks, since a 32-bit host
/// cannot allocate 2 GiB in one piece.
pub struct Ram(Vec<Vec<u8>>);

/// Size of every bank but the last. One bank holds it all on 64-bit hosts,
/// except in the tests of this crate.
const BANK: usize = if cfg!(test) {
    1 << 16
} else if cfg!(target_pointer_width = "32") {
    1 << 30
} else {
    usize::MAX
};

impl Ram {
    pub fn new(len: usize) -> Self {
        let mut banks: Vec<_> = (0..len / BANK).map(|_| vec![0; BANK]).collect();
        if !len.is_multiple_of(BANK) || banks.is_empty() {
            banks.push(vec![0; len % BANK]);
        }
        Self(banks)
    }

    pub fn len(&self) -> usize {
        self.0.iter().map(Vec::len).sum()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The whole memory, which must fit one bank.
    #[inline]
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        assert_eq!(self.0.len(), 1, "split memory has no single slice");
        &mut self.0[0]
    }

    /// The memory from `at` to the end of its bank; empty past the end.
    #[inline]
    fn bank_from(&self, at: usize) -> &[u8] {
        self.0
            .get(at / BANK)
            .and_then(|bank| bank.get(at % BANK..))
            .unwrap_or_default()
    }

    /// Fills `buf` from `at`, as far as there is memory. Returns how far.
    #[inline]
    pub fn load(&self, at: usize, buf: &mut [u8]) -> usize {
        // Nearly every load is within the first bank. Copying it in one
        // go lets a caller with a fixed size inline the copy, where the
        // loop below always calls memmove.
        if let Some(bank) = self.0.first()
            && let Some(source) = at.checked_add(buf.len()).and_then(|end| bank.get(at..end))
        {
            buf.copy_from_slice(source);
            return buf.len();
        }
        let mut done = 0;
        while done < buf.len() {
            let source = self.bank_from(at.saturating_add(done));
            if source.is_empty() {
                break;
            }
            let len = source.len().min(buf.len() - done);
            buf[done..done + len].copy_from_slice(&source[..len]);
            done += len;
        }
        done
    }

    /// Copies as much of `bytes` to `at` as there is memory.
    pub fn store(&mut self, mut at: usize, mut bytes: &[u8]) {
        while let Some(room) = self
            .0
            .get_mut(at / BANK)
            .and_then(|bank| bank.get_mut(at % BANK..))
            && !bytes.is_empty()
            && !room.is_empty()
        {
            let len = room.len().min(bytes.len());
            room[..len].copy_from_slice(&bytes[..len]);
            bytes = &bytes[len..];
            at += len;
        }
    }

    /// Zeroes the memory. Writes only to pages that hold something, so that
    /// memory nobody used stays free.
    pub fn clear(&mut self) {
        let pages = self.0.iter_mut().flat_map(|bank| bank.chunks_mut(4096));
        for page in pages.filter(|page| page.iter().any(|&byte| byte != 0)) {
            page.fill(0);
        }
    }

    /// Makes the memory at least `len` bytes long, keeping its contents.
    pub fn grow(&mut self, len: usize) {
        if len > self.len() {
            // A fresh zeroed allocation costs nothing until it is touched.
            let mut grown = Self::new(len);
            for (new, old) in grown.0.iter_mut().zip(&self.0) {
                new[..old.len()].copy_from_slice(old);
            }
            *self = grown;
        }
    }
}

impl Device for Ram {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let Ok(at) = usize::try_from(offset) else {
            return width.mask();
        };
        let bank = self.bank_from(at);
        if bank.len() as u64 >= width.bytes() {
            return load(bank, 0, width);
        }
        // Past the end of the memory nothing drives the bus.
        let mut bytes = [0xff; 8];
        self.load(at, &mut bytes[..width.bytes() as usize]);
        u64::from_le_bytes(bytes) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let Ok(at) = usize::try_from(offset) else {
            return;
        };
        if let Some(bank) = self.0.get_mut(at / BANK)
            && let Some(range) = inside((at % BANK) as u64, width, bank.len())
        {
            let bytes = &mut bank[range];
            match width {
                Width::B1 => bytes[0] = value as u8,
                Width::B2 => bytes.copy_from_slice(&(value as u16).to_le_bytes()),
                Width::B4 => bytes.copy_from_slice(&(value as u32).to_le_bytes()),
                Width::B8 => bytes.copy_from_slice(&value.to_le_bytes()),
            }
        } else {
            self.store(at, &value.to_le_bytes()[..width.bytes() as usize]);
        }
    }

    fn bytes(&self) -> Option<&[u8]> {
        match self.0.as_slice() {
            [bank] => Some(bank),
            _ => None,
        }
    }
}

/// Read-only memory. Writes are dropped.
///
/// The image is shared, so one flash part can be decoded at several addresses
/// (below 4 GiB and again below 1 MiB on a PC).
#[derive(Clone)]
pub struct Rom {
    image: Rc<[u8]>,
    start: usize,
    len: usize,
}

impl Rom {
    pub fn new(image: impl Into<Rc<[u8]>>) -> Self {
        let image = image.into();
        let len = image.len();
        Self {
            image,
            start: 0,
            len,
        }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// The last `len` bytes of this ROM, sharing the image.
    pub fn tail(&self, len: usize) -> Self {
        assert!(len <= self.len, "ROM tail is longer than the ROM");
        Self {
            image: Rc::clone(&self.image),
            start: self.start + self.len - len,
            len,
        }
    }
}

impl Device for Rom {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        load(
            &self.image[self.start..self.start + self.len],
            offset,
            width,
        )
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn bytes(&self) -> Option<&[u8]> {
        Some(&self.image[self.start..self.start + self.len])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accesses_cross_banks() {
        let mut ram = Ram::new(2 * BANK + 4);
        ram.write(BANK as u64 - 3, Width::B8, 0x0123_4567_89ab_cdef);
        assert_eq!(ram.read(BANK as u64 - 3, Width::B8), 0x0123_4567_89ab_cdef);

        let bytes: Vec<u8> = (0..=250).cycle().take(BANK + 100).collect();
        ram.store(BANK - 50, &bytes);
        let mut back = vec![0; bytes.len()];
        // The memory ends before the bytes do.
        assert_eq!(ram.load(BANK - 50, &mut back), BANK + 54);
        assert_eq!(back[..BANK + 54], bytes[..BANK + 54]);
    }

    #[test]
    fn grown_memory_keeps_its_contents() {
        let mut ram = Ram::new(BANK / 2);
        ram.write(0x100, Width::B4, 0x1234_5678);
        ram.grow(3 * BANK);
        assert_eq!(ram.len(), 3 * BANK);
        assert_eq!(ram.read(0x100, Width::B4), 0x1234_5678);
    }
}
