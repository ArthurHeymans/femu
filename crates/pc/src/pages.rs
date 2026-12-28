//! Which pages are plain memory, so that an access to one skips the address
//! decode of the chipset.
//!
//! Only a write that reaches a device, or a change of SMM or of a
//! model-specific register, can change what the chipset decodes as memory.
//! Each of those forgets every page, and the next access to a page decodes it
//! again. After a write, [`Chipset::moved`](crate::Chipset::moved) can say that
//! it did not. The contents of ROM can also change by themselves, when a program or
//! erase finishes, which shows in the revision of the ROM.

use crate::Access;

const PAGE: u64 = 0x1000;
const RAM_PAGES: usize = 256;
const ROM_PAGES: usize = 16;

/// Generation zero is never current.
#[derive(Clone, Copy, Default)]
struct RamPage {
    page: u64,
    generation: u64,
    offset: u64,
}

struct RomPage {
    page: u64,
    generation: u64,
    /// The [`Chipset::rom_revision`](crate::Chipset::rom_revision) copied.
    revision: u64,
    bytes: Box<[u8; PAGE as usize]>,
}

/// Direct-mapped tables by physical page.
pub(crate) struct Pages {
    read: Box<[RamPage; RAM_PAGES]>,
    write: Box<[RamPage; RAM_PAGES]>,
    fetch: Box<[RamPage; RAM_PAGES]>,
    /// Copies, because flash is in a cell its controller shares.
    rom: Vec<RomPage>,
    generation: u64,
    decode: u64,
}

impl Pages {
    pub fn new() -> Self {
        let table = || Box::new([RamPage::default(); RAM_PAGES]);
        Self {
            read: table(),
            write: table(),
            fetch: table(),
            rom: (0..ROM_PAGES)
                .map(|_| RomPage {
                    page: 0,
                    generation: 0,
                    revision: 0,
                    bytes: Box::new([0; PAGE as usize]),
                })
                .collect(),
            generation: 1,
            decode: 1,
        }
    }

    /// The chipset may decode addresses differently from now on.
    pub fn forget(&mut self) {
        self.generation += 1;
        self.devices_changed();
    }

    /// Devices may have started or stopped decoding addresses that are not
    /// memory, as a PCIe device does when its link comes up.
    pub fn devices_changed(&mut self) {
        self.decode += 1;
    }

    /// Changes whenever any address may decode differently.
    pub fn decode(&self) -> u64 {
        self.decode
    }

    /// The RAM offset of `len` bytes at `addr`, if they are known to be in
    /// one page of RAM.
    #[inline]
    pub fn ram(&self, addr: u64, len: u64, access: Access) -> Option<u64> {
        let table = match access {
            Access { fetch: true, .. } => &self.fetch,
            Access { write: true, .. } => &self.write,
            _ => &self.read,
        };
        let (page, low) = (addr / PAGE, addr % PAGE);
        let entry = &table[page as usize % RAM_PAGES];
        (entry.page == page && entry.generation == self.generation && low + len <= PAGE)
            .then_some(entry.offset + low)
    }

    /// Remembers that the page around `addr` is RAM, with `addr` at `offset`
    /// of `len` bytes. The last page of an odd size is not whole.
    pub fn add_ram(&mut self, addr: u64, offset: u64, len: usize, access: Access) {
        let whole = |start: &u64| start + PAGE <= len as u64;
        let Some(start) = offset.checked_sub(addr % PAGE).filter(whole) else {
            return;
        };
        let table = match access {
            Access { fetch: true, .. } => &mut self.fetch,
            Access { write: true, .. } => &mut self.write,
            _ => &mut self.read,
        };
        let page = addr / PAGE;
        table[page as usize % RAM_PAGES] = RamPage {
            page,
            generation: self.generation,
            offset: start,
        };
    }

    /// `len` bytes of code at `addr`, if they are in one known page of ROM
    /// that is still at `revision`.
    #[inline]
    pub fn rom(&self, addr: u64, len: usize, revision: u64) -> Option<&[u8]> {
        let (page, low) = (addr / PAGE, (addr % PAGE) as usize);
        let entry = &self.rom[page as usize % ROM_PAGES];
        (entry.page == page && entry.generation == self.generation && entry.revision == revision)
            .then(|| entry.bytes.get(low..low + len))
            .flatten()
    }

    /// Remembers the ROM page around `addr`, now at `revision`. `copy` fills
    /// a buffer from an address and returns how much it had.
    pub fn add_rom(
        &mut self,
        addr: u64,
        revision: u64,
        copy: impl FnOnce(u64, &mut [u8]) -> usize,
    ) {
        let page = addr / PAGE;
        let entry = &mut self.rom[page as usize % ROM_PAGES];
        let whole = copy(page * PAGE, &mut entry.bytes[..]) == entry.bytes.len();
        entry.page = page;
        entry.revision = revision;
        entry.generation = if whole { self.generation } else { 0 };
    }
}
