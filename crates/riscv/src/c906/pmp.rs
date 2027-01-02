//! Physical memory protection in pages of 4 KiB, as in the RTL of the OpenC906.

use tock_registers::{LocalRegisterCopy, register_bitfields};

use super::mmu::Kind;

register_bitfields![u8,
    CONFIG [
        READ OFFSET(0) NUMBITS(1) [],
        WRITE OFFSET(1) NUMBITS(1) [],
        EXECUTE OFFSET(2) NUMBITS(1) [],
        MATCH OFFSET(3) NUMBITS(2) [
            Off = 0,
            /// From the address of the entry before up to this one
            TopOfRange = 1,
            /// Four bytes, which are less than a page and never match
            Na4 = 2,
            /// A power of two that the ones at the end of the address give
            Napot = 3
        ],
        /// Also holds for machine mode, and the entry stays until reset.
        LOCK OFFSET(7) NUMBITS(1) []
    ]
];

const ENTRIES: usize = 8;
const WRITABLE: u8 = 0x9f;
/// Address bits are those from bit 2 up. There are 38, and the lowest nine do
/// not exist.
const ADDRESS: u64 = 0x3f_ffff_fe00;
/// The one below a page, which only tells the size of a power of two.
const BELOW_PAGE: u64 = 0x200;

#[derive(Clone, Copy)]
struct Entry {
    config: LocalRegisterCopy<u8, CONFIG::Register>,
    address: u64,
}

impl Entry {
    fn locked(&self) -> bool {
        self.config.is_set(CONFIG::LOCK)
    }

    /// The end of a range that stops here.
    fn top(&self) -> u64 {
        (self.address & !BELOW_PAGE) << 2
    }

    /// Whether the entry covers the page at `page`. `below` is the entry
    /// before.
    fn covers(&self, page: u64, below: Option<&Self>) -> bool {
        match self.config.read_as_enum(CONFIG::MATCH) {
            Some(CONFIG::MATCH::Value::TopOfRange) => {
                (below.map_or(0, Self::top)..self.top()).contains(&page)
            }
            Some(CONFIG::MATCH::Value::Napot) => {
                let address = self.address | (BELOW_PAGE - 1);
                let size = 8 << address.trailing_ones();
                page & !(size - 1) == (address << 2) & !(size - 1)
            }
            _ => false,
        }
    }

    fn permits(&self, kind: Kind) -> bool {
        self.config.is_set(match kind {
            Kind::Load => CONFIG::READ,
            Kind::Store => CONFIG::WRITE,
            Kind::Fetch => CONFIG::EXECUTE,
        })
    }
}

pub(super) struct Pmp([Entry; ENTRIES]);

impl Default for Pmp {
    fn default() -> Self {
        Self(
            [Entry {
                config: LocalRegisterCopy::new(0),
                address: 0,
            }; ENTRIES],
        )
    }
}

impl Pmp {
    /// `pmpcfg0`
    pub fn config(&self) -> u64 {
        u64::from_le_bytes(self.0.map(|entry| entry.config.get()))
    }

    pub fn set_config(&mut self, value: u64) {
        for (entry, byte) in self.0.iter_mut().zip(value.to_le_bytes()) {
            if !entry.locked() {
                entry.config.set(byte & WRITABLE);
            }
        }
    }

    /// `pmpaddr`, whose low bits show the size of a page.
    pub fn address(&self, n: usize) -> u64 {
        let Some(entry) = self.0.get(n) else {
            return 0;
        };
        match entry.config.read_as_enum(CONFIG::MATCH) {
            Some(CONFIG::MATCH::Value::Na4 | CONFIG::MATCH::Value::Napot) => {
                entry.address | (BELOW_PAGE - 1)
            }
            _ => entry.address & !BELOW_PAGE,
        }
    }

    pub fn set_address(&mut self, n: usize, value: u64) {
        // A locked range also locks the address that it starts from.
        let starts_range = self.0.get(n + 1).is_some_and(|next| {
            next.locked() && next.config.matches_all(CONFIG::MATCH::TopOfRange)
        });
        if let Some(entry) = self.0.get_mut(n)
            && !entry.locked()
            && !starts_range
        {
            entry.address = value & ADDRESS;
        }
    }

    /// Whether any entry holds for machine mode too.
    pub fn binds_machine_mode(&self) -> bool {
        self.0.iter().any(Entry::locked)
    }

    /// Whether the page at `page` may be used like this. The first entry that
    /// covers it decides.
    pub fn allows(&self, page: u64, kind: Kind, machine_mode: bool) -> bool {
        let below = std::iter::once(None).chain(self.0.iter().map(Some));
        let mut entries = self.0.iter().zip(below);
        match entries.find(|(entry, below)| entry.covers(page, *below)) {
            Some((entry, _)) => entry.permits(kind) || machine_mode && !entry.locked(),
            None => machine_mode,
        }
    }
}
