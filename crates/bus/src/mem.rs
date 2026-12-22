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

/// Read-write memory.
pub struct Ram(Vec<u8>);

impl Ram {
    pub fn new(len: usize) -> Self {
        Self(vec![0; len])
    }

    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut self.0
    }

    /// Makes the memory at least `len` bytes long, keeping its contents.
    pub fn grow(&mut self, len: usize) {
        if len > self.0.len() {
            // A fresh zeroed allocation costs nothing until it is touched.
            let mut grown = vec![0; len];
            grown[..self.0.len()].copy_from_slice(&self.0);
            self.0 = grown;
        }
    }
}

impl Device for Ram {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        load(&self.0, offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if let Some(range) = inside(offset, width, self.0.len()) {
            let bytes = &mut self.0[range];
            match width {
                Width::B1 => bytes[0] = value as u8,
                Width::B2 => bytes.copy_from_slice(&(value as u16).to_le_bytes()),
                Width::B4 => bytes.copy_from_slice(&(value as u32).to_le_bytes()),
                Width::B8 => bytes.copy_from_slice(&value.to_le_bytes()),
            }
            return;
        }
        for i in 0..width.bytes() {
            let at = offset.checked_add(i).and_then(|a| usize::try_from(a).ok());
            if let Some(byte) = at.and_then(|at| self.0.get_mut(at)) {
                *byte = (value >> (8 * i)) as u8;
            }
        }
    }

    fn bytes(&self) -> Option<&[u8]> {
        Some(&self.0)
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
