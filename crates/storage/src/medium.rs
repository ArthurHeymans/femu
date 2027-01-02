//! The bytes behind a disk: in memory, or a disk image file mapped in.
//!
//! A disk image is mapped read-only and never read as a whole: a read
//! touches only the pages it covers, which the kernel pages in on demand.
//! The file is never written while it is attached. What the guest writes
//! is kept in memory as a list of written ranges laid over the mapping, so
//! memory grows with what is written, not with the size of the disk. The
//! written image reaches a file only through [`Medium::write_to`].
//!
//! Only unix hosts map the file; elsewhere, such as on wasm, it is read into
//! memory when opened and otherwise treated the same.

#![cfg_attr(unix, allow(unsafe_code, reason = "maps disk image files with mmap"))]

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, Write};
use std::path::Path;

/// The contents of a disk.
pub struct Medium {
    backing: Backing,
}

enum Backing {
    Memory(Vec<u8>),
    Mapped {
        map: Mapping,
        /// What was written since the file was mapped: non-overlapping,
        /// non-adjacent ranges by their start offset.
        written: BTreeMap<usize, Vec<u8>>,
    },
}

impl Medium {
    /// Maps the disk image at `path` read-only, or reads it in on hosts
    /// other than unix.
    ///
    /// The file must not be truncated by anything else while it is
    /// mapped: reading a page past the end of the file raises SIGBUS.
    pub fn open(path: &Path) -> io::Result<Self> {
        Ok(Self {
            backing: Backing::Mapped {
                map: Mapping::open(path)?,
                written: BTreeMap::new(),
            },
        })
    }

    /// Whether the medium is a disk image file rather than bytes in memory.
    pub fn is_mapped(&self) -> bool {
        matches!(self.backing, Backing::Mapped { .. })
    }

    pub fn len(&self) -> usize {
        match &self.backing {
            Backing::Memory(bytes) => bytes.len(),
            Backing::Mapped { map, .. } => map.len,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// How many bytes written to a mapped file are held in memory.
    pub fn written_bytes(&self) -> usize {
        match &self.backing {
            Backing::Memory(_) => 0,
            Backing::Mapped { written, .. } => written.values().map(Vec::len).sum(),
        }
    }

    /// Fills `buf` with the bytes at `offset`.
    ///
    /// # Panics
    ///
    /// If the range does not lie within the medium.
    pub fn read(&self, offset: usize, buf: &mut [u8]) {
        let end = offset + buf.len();
        match &self.backing {
            Backing::Memory(bytes) => buf.copy_from_slice(&bytes[offset..end]),
            Backing::Mapped { map, written } => {
                buf.copy_from_slice(&map.bytes()[offset..end]);
                // Lay the written ranges that overlap the read over it.
                for (&start, data) in written.range(..end).rev() {
                    let stop = start + data.len();
                    if stop <= offset {
                        break;
                    }
                    let from = start.max(offset);
                    let to = stop.min(end);
                    buf[from - offset..to - offset]
                        .copy_from_slice(&data[from - start..to - start]);
                }
            }
        }
    }

    /// Writes `data` at `offset`.
    ///
    /// # Panics
    ///
    /// If the range does not lie within the medium.
    pub fn write(&mut self, offset: usize, data: &[u8]) {
        let end = offset + data.len();
        assert!(end <= self.len(), "write past the end of the medium");
        match &mut self.backing {
            Backing::Memory(bytes) => bytes[offset..end].copy_from_slice(data),
            Backing::Mapped { written, .. } => record(written, offset, data),
        }
    }

    /// Writes the whole medium, with what was written to it, to `out`.
    pub fn write_to(&self, out: &mut dyn Write) -> io::Result<()> {
        const PIECE: usize = 1 << 20;
        let mut buf = vec![0u8; PIECE];
        let mut offset = 0;
        while offset < self.len() {
            let len = PIECE.min(self.len() - offset);
            self.read(offset, &mut buf[..len]);
            out.write_all(&buf[..len])?;
            offset += len;
        }
        Ok(())
    }
}

/// Adds a write to `written`, merging it with the ranges it overlaps or
/// touches so that they stay non-overlapping and non-adjacent.
fn record(written: &mut BTreeMap<usize, Vec<u8>>, offset: usize, data: &[u8]) {
    let end = offset + data.len();
    // The ranges that start at or before `end` and stop at or after
    // `offset`, lowest first.
    let mut merged: Vec<usize> = written
        .range(..=end)
        .rev()
        .take_while(|(start, range)| *start + range.len() >= offset)
        .map(|(&start, _)| start)
        .collect();
    merged.reverse();
    let Some(&first) = merged.first() else {
        written.insert(offset, data.to_vec());
        return;
    };
    let start = first.min(offset);
    let stop = merged
        .iter()
        .map(|s| s + written[s].len())
        .fold(end, usize::max);
    // Grow the first range in place when the write does not start before
    // it, so a run of sequential writes does not copy what it has.
    let mut range = match first == start {
        true => written.remove(&first).unwrap_or_default(),
        false => Vec::new(),
    };
    range.resize(stop - start, 0);
    // The first range, if it was taken above, is no longer in the map.
    for s in merged {
        if let Some(other) = written.remove(&s) {
            range[s - start..s - start + other.len()].copy_from_slice(&other);
        }
    }
    range[offset - start..end - start].copy_from_slice(data);
    written.insert(start, range);
}

impl From<Vec<u8>> for Medium {
    fn from(bytes: Vec<u8>) -> Self {
        Self {
            backing: Backing::Memory(bytes),
        }
    }
}

/// A disk image file, opened read-only.
struct Mapping {
    #[cfg(unix)]
    ptr: std::ptr::NonNull<u8>,
    #[cfg(not(unix))]
    bytes: Vec<u8>,
    len: usize,
}

/// The length of the disk image `file`, which must not be empty.
fn image_len(file: &File) -> io::Result<usize> {
    let len = usize::try_from(file.metadata()?.len())
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "disk image too large"))?;
    if len == 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "disk image is empty",
        ));
    }
    Ok(len)
}

#[cfg(unix)]
impl Mapping {
    fn open(path: &Path) -> io::Result<Self> {
        use std::os::fd::AsRawFd;

        let file = File::open(path)?;
        let len = image_len(&file)?;
        // SAFETY: a new private read-only mapping of `len` bytes of a file we
        // hold open; the kernel picks the address, so no existing memory is
        // affected. The mapping stays valid after the file is closed.
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ,
                libc::MAP_PRIVATE,
                file.as_raw_fd(),
                0,
            )
        };
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        let ptr = std::ptr::NonNull::new(ptr.cast()).ok_or_else(io::Error::last_os_error)?;
        Ok(Self { ptr, len })
    }

    fn bytes(&self) -> &[u8] {
        // SAFETY: the mapping covers `len` readable bytes for as long as
        // `self` lives, and nothing writes through it.
        unsafe { std::slice::from_raw_parts(self.ptr.as_ptr(), self.len) }
    }
}

#[cfg(unix)]
impl Drop for Mapping {
    fn drop(&mut self) {
        // SAFETY: unmaps exactly what `open` mapped; no references outlive
        // `self`.
        unsafe {
            libc::munmap(self.ptr.as_ptr().cast(), self.len);
        }
    }
}

#[cfg(not(unix))]
impl Mapping {
    fn open(path: &Path) -> io::Result<Self> {
        use std::io::Read;

        let mut file = File::open(path)?;
        let len = image_len(&file)?;
        let mut bytes = Vec::with_capacity(len);
        file.read_to_end(&mut bytes)?;
        if bytes.len() != len {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "disk image changed size while read",
            ));
        }
        Ok(Self { bytes, len })
    }

    fn bytes(&self) -> &[u8] {
        &self.bytes
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(name: &str, bytes: &[u8]) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("femu-medium-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join(name);
        std::fs::write(&path, bytes).unwrap();
        path
    }

    fn read(medium: &Medium, offset: usize, len: usize) -> Vec<u8> {
        let mut buf = vec![0; len];
        medium.read(offset, &mut buf);
        buf
    }

    #[test]
    fn writes_stay_in_memory_until_saved() {
        let mut contents = vec![0u8; 3 * 4096];
        contents[4096] = 0x55;
        let path = image("rw.img", &contents);
        let mut medium = Medium::open(&path).unwrap();
        assert!(medium.is_mapped());
        assert_eq!(medium.len(), 3 * 4096);
        assert_eq!(read(&medium, 4096, 2), [0x55, 0]);

        medium.write(4096 - 2, &[1, 2, 3, 4]);
        assert_eq!(read(&medium, 4093, 6), [0, 1, 2, 3, 4, 0]);
        assert_eq!(medium.written_bytes(), 4);
        // The file is untouched.
        assert_eq!(std::fs::read(&path).unwrap(), contents);

        let mut saved = Vec::new();
        medium.write_to(&mut saved).unwrap();
        let mut expected = contents.clone();
        expected[4094..4098].copy_from_slice(&[1, 2, 3, 4]);
        assert_eq!(saved, expected);
        drop(medium);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn written_ranges_merge_when_they_overlap_or_touch() {
        let path = image("ranges.img", &[0; 64]);
        let mut medium = Medium::open(&path).unwrap();
        medium.write(10, &[1; 4]); // 10..14
        medium.write(20, &[2; 4]); // 20..24
        medium.write(14, &[3; 2]); // touches 10..14: 10..16
        medium.write(8, &[4; 4]); // overlaps 10..16 from below: 8..16
        medium.write(15, &[5; 6]); // joins 8..16 and 20..24: 8..24
        let Backing::Mapped { written, .. } = &medium.backing else {
            unreachable!()
        };
        assert_eq!(written.len(), 1);
        assert_eq!(written.keys().copied().collect::<Vec<_>>(), [8]);
        assert_eq!(
            read(&medium, 6, 20),
            [0, 0, 4, 4, 4, 4, 1, 1, 3, 5, 5, 5, 5, 5, 5, 2, 2, 2, 0, 0]
        );
        assert_eq!(medium.written_bytes(), 16);
        // A write inside a range replaces its bytes without growing it.
        medium.write(12, &[9]);
        assert_eq!(medium.written_bytes(), 16);
        assert_eq!(read(&medium, 12, 1), [9]);
        drop(medium);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn sequential_writes_grow_one_range() {
        let path = image("seq.img", &[0; 4096]);
        let mut medium = Medium::open(&path).unwrap();
        for i in 0..8 {
            medium.write(i * 512, &[i as u8 + 1; 512]);
        }
        let Backing::Mapped { written, .. } = &medium.backing else {
            unreachable!()
        };
        assert_eq!(written.len(), 1);
        assert_eq!(read(&medium, 511, 2), [1, 2]);
        assert_eq!(read(&medium, 4095, 1), [8]);
        drop(medium);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn matches_a_plain_buffer_under_random_writes() {
        const LEN: usize = 8192;
        let contents: Vec<u8> = (0..LEN).map(|i| (i * 7) as u8).collect();
        let path = image("random.img", &contents);
        let mut medium = Medium::open(&path).unwrap();
        let mut model = contents.clone();
        // A fixed xorshift sequence, so a failure can be replayed.
        let mut state = 0x2545_f491_4f6c_dd1du64;
        let mut next = |bound: usize| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state % bound as u64) as usize
        };
        for round in 0..4000 {
            let offset = next(LEN);
            let len = 1 + next(300.min(LEN - offset));
            let data: Vec<u8> = (0..len).map(|_| next(256) as u8).collect();
            medium.write(offset, &data);
            model[offset..offset + len].copy_from_slice(&data);
            let at = next(LEN);
            let n = next(LEN - at + 1);
            assert_eq!(read(&medium, at, n), model[at..at + n], "round {round}");
        }
        let Backing::Mapped { written, .. } = &medium.backing else {
            unreachable!()
        };
        // The ranges never overlap or touch.
        let mut last_stop = None;
        for (&start, range) in written {
            assert!(last_stop.is_none_or(|stop| stop < start));
            last_stop = Some(start + range.len());
        }
        let mut saved = Vec::new();
        medium.write_to(&mut saved).unwrap();
        assert_eq!(saved, model);
        drop(medium);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn refuses_an_empty_image() {
        let path = image("empty.img", &[]);
        assert!(Medium::open(&path).is_err());
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn memory_medium_behaves_alike() {
        let mut medium = Medium::from(vec![0u8; 16]);
        assert!(!medium.is_mapped());
        medium.write(4, &[9, 9]);
        assert_eq!(read(&medium, 3, 4), [0, 9, 9, 0]);
        let mut saved = Vec::new();
        medium.write_to(&mut saved).unwrap();
        assert_eq!(saved.len(), 16);
    }
}
