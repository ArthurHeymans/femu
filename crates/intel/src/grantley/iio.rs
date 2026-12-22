//! The integrated I/O of Haswell-EP, on PCI bus 0 (E5 v3 vol. 2 §6).

use femu_bus::{Device, Latch, Reg};
use femu_pci::{Bdf, Identity};
use tock_registers::register_bitfields;

use super::uncore::{REVISION, system_peripheral};
use crate::ich::GIB4;

register_bitfields![u32,
    TOLM [
        /// The last 64 MiB granule of low memory.
        LAST_GRANULE OFFSET(26) NUMBITS(6) []
    ]
];

/// Address map and VT-d function.
pub const ADDRESS_MAP: Bdf = Bdf::new(0, 5, 0);
pub const ADDRESS_MAP_ID: Identity = system_peripheral(0x2f28);

/// Functions that hold what firmware writes.
pub const FUNCTIONS: [(Bdf, Identity); 8] = [
    (
        Bdf::new(0, 0, 0),
        Identity::intel(0x2f00, REVISION, 0x06_00_00, 0x00),
    ), // DMI2
    (Bdf::new(0, 1, 0), root_port(0x2f02)),         // PCIe 1A
    (Bdf::new(0, 2, 0), root_port(0x2f04)),         // PCIe 2A
    (Bdf::new(0, 3, 0), root_port(0x2f08)),         // PCIe 3A
    (Bdf::new(0, 4, 0), system_peripheral(0x2f20)), // CBDMA 0
    (Bdf::new(0, 5, 1), system_peripheral(0x2f29)), // Hot plug
    (Bdf::new(0, 5, 2), system_peripheral(0x2f2a)), // RAS
    (
        Bdf::new(0, 5, 4),
        Identity::intel(0x2f2c, REVISION, 0x08_00_20, 0x80),
    ), // IOAPIC
];

const fn root_port(device: u16) -> Identity {
    Identity::intel(device, REVISION, 0x06_04_00, 0x81)
}

const GRANULE_SHIFT: u32 = 26;

#[derive(Device, Default)]
pub struct AddressMap {
    #[reg(0xd0)]
    pub tolm: Reg<u32, TOLM::Register>,
    #[reg(0xd4)]
    pub tohm: Reg<u64>,
    #[rest]
    rest: Latch<0x1000>,
}

impl AddressMap {
    /// The end of memory below 4 GiB, once firmware has set it.
    pub fn low_top(&self) -> Option<u64> {
        let last = u64::from(self.tolm.read(TOLM::LAST_GRANULE));
        (self.tolm.get() != 0).then_some((last + 1) << GRANULE_SHIFT)
    }

    /// The end of memory above 4 GiB, or 4 GiB without any.
    pub fn high_top(&self) -> u64 {
        (((self.tohm.get() >> GRANULE_SHIFT) + 1) << GRANULE_SHIFT).max(GIB4)
    }
}
