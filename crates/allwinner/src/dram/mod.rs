//! DRAM as its controller shows it.
//!
//! Firmware finds out how large the DRAM is by programming a large geometry
//! and looking for addresses that reach the same cell. So every access goes
//! through the geometry in the controller to a cell of the chips.

pub mod dw;
pub mod sun4i;

use femu_bus::{Device, Ram, Width};

/// How the chips on the bus are organized, or how the controller thinks they
/// are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    pub dual_rank: bool,
    pub row_bits: u32,
    pub bank_bits: u32,
    /// Bytes of a row over the whole width of the bus, a power of two.
    pub page: u64,
    /// Byte lanes of the bus.
    pub lanes: u32,
}

impl Geometry {
    fn rank_size(self) -> u64 {
        self.page << (self.row_bits + self.bank_bits)
    }

    pub fn size(self) -> u64 {
        self.rank_size() << u32::from(self.dual_rank)
    }

    /// Where the cell is in `chips` that this geometry has at `offset`. The
    /// chips do not see the address bits they have no pins for.
    fn cell(self, offset: u64, chips: Self) -> Option<u64> {
        let offset = offset % self.size();
        let column = offset % self.page % chips.page;
        let bank = (offset / self.page) % (1 << self.bank_bits) % (1 << chips.bank_bits);
        let row = ((offset / self.page) >> self.bank_bits) % (1 << self.row_bits);
        let row = row % (1 << chips.row_bits);
        let rank = offset / self.rank_size();
        let in_rank = (row << chips.bank_bits | bank) * chips.page + column;
        (rank == 0 || chips.dual_rank).then(|| rank * chips.rank_size() + in_rank)
    }
}

pub struct Dram {
    cells: Ram,
    chips: Geometry,
    /// What the controller runs them with, once it does.
    programmed: Option<Geometry>,
}

impl Dram {
    pub fn new(chips: Geometry) -> Self {
        Self {
            cells: Ram::new(chips.size() as usize),
            chips,
            programmed: None,
        }
    }

    /// The controller runs the chips with this geometry from now on.
    pub fn program(&mut self, geometry: Option<Geometry>) {
        // With lanes that are not there, half of every word is missing.
        self.programmed = geometry.filter(|geometry| geometry.lanes == self.chips.lanes);
    }

    pub fn answers(&self) -> bool {
        self.programmed.is_some()
    }

    /// All of it in order, once the controller has the geometry of the chips.
    pub fn window(&mut self) -> Option<&mut [u8]> {
        (self.programmed == Some(self.chips)).then(|| self.cells.as_mut_slice())
    }
}

impl Device for Dram {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let cell = self.programmed.and_then(|by| by.cell(offset, self.chips));
        cell.map_or(width.mask(), |cell| self.cells.read(cell, width))
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if let Some(cell) = self.programmed.and_then(|by| by.cell(offset, self.chips)) {
            self.cells.write(cell, width, value);
        }
    }
}
