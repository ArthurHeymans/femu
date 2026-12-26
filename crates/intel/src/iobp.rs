//! The I/O Bridge Port: sideband access to PHY registers through RCBA + 2330h.
//!
//! [`Iobp`] is the Lynx Point and Wellsburg interface, where setting
//! `IOBPS.BUSY` runs the transaction. [`CptIobp`] is the Cougar Point and
//! Panther Point one, where the access to `IOBPD` runs it.

use std::collections::BTreeMap;

use femu_bus::{Device, Reg, Width};
use tock_registers::register_bitfields;

register_bitfields![u16,
    pub IOBPS [
        BUSY OFFSET(0) NUMBITS(1) [],
        RESPONSE OFFSET(1) NUMBITS(2) [
            Successful = 0,
            Unsuccessful = 1
        ],
        OPCODE OFFSET(8) NUMBITS(8) [
            PciConfigRead = 4,
            PciConfigWrite = 5,
            Read = 6,
            Write = 7
        ]
    ],
    pub IOBPU [
        ROUTE OFFSET(0) NUMBITS(8) [],
        BYTE_ENABLES OFFSET(12) NUMBITS(4) []
    ]
];

/// Sideband registers hold what firmware writes, by route and address.
#[derive(Device, Default)]
#[device(reset = Self::forget)]
pub struct Iobp {
    #[reg(0x0)]
    pub address: Reg<u32>,
    #[reg(0x4)]
    pub data: Reg<u32>,
    /// Before `status`, so that one dword write sets the route first.
    #[reg(0xa)]
    pub route: Reg<u16, IOBPU::Register>,
    #[reg(0x8, write = Self::status_written)]
    pub status: Reg<u16, IOBPS::Register>,

    registers: BTreeMap<(u16, u32), u32>,
}

impl Iobp {
    pub const RCBA_OFFSET: u64 = 0x2330;
    pub const LEN: u64 = 0xc;

    fn forget(&mut self) {
        self.registers.clear();
    }

    /// Setting BUSY runs the transaction.
    fn status_written(&mut self, old: u16) {
        use IOBPS::OPCODE::Value as Opcode;

        if old & IOBPS::BUSY::SET.value != 0 || !self.status.is_set(IOBPS::BUSY) {
            return;
        }
        let register = self
            .registers
            .entry((self.route.read(IOBPU::ROUTE), self.address.get()))
            .or_default();
        let response = match self.status.read_as_enum(IOBPS::OPCODE) {
            Some(Opcode::Read | Opcode::PciConfigRead) => {
                self.data.set(*register);
                IOBPS::RESPONSE::Successful
            }
            Some(Opcode::Write | Opcode::PciConfigWrite) => {
                let enables = self.route.read(IOBPU::BYTE_ENABLES);
                let mask = (0..4)
                    .filter(|byte| enables & 1 << byte != 0)
                    .fold(0, |mask, byte| mask | 0xff << (8 * byte));
                *register = *register & !mask | self.data.get() & mask;
                IOBPS::RESPONSE::Successful
            }
            None => IOBPS::RESPONSE::Unsuccessful,
        };
        self.status.modify(IOBPS::BUSY::CLEAR + response);
    }
}

/// Cougar Point / Panther Point IOBP (B-step and later).
///
/// Firmware writes the port address to `IOBPIRI` (`+0`) and the opcode
/// `IOBPS_RW_BX` (`06h`) to `IOBPS[15:8]` (`+8`). Reading `IOBPD` (`+4`) then
/// reads the sideband register, writing it writes the register. A-step parts
/// used `07h` for reads, which this model also accepts. Transactions complete
/// at once, so `IOBPS.BUSY` and the error status read 0.
///
/// Registers nobody wrote read as 0: the reset values of the PHY registers are
/// not documented.
#[derive(Default)]
pub struct CptIobp {
    address: u32,
    data: u32,
    status: u32,
    registers: BTreeMap<u32, u32>,
}

impl CptIobp {
    pub const RCBA_OFFSET: u64 = 0x2330;
    pub const LEN: u64 = 0xc;
    /// `IOBPS_RW_BX`, also `IOBPS_WRITE_AX`.
    const OPCODE_RW: u32 = 0x06;
    /// `IOBPS_READ_AX`.
    const OPCODE_READ_AX: u32 = 0x07;

    fn opcode(&self) -> u32 {
        (self.status >> 8) & 0xff
    }

    /// What firmware has written to the sideband register at `address`.
    pub fn register(&self, address: u32) -> Option<u32> {
        self.registers.get(&address).copied()
    }
}

fn read_lanes(reg: u32, offset: u64, width: Width) -> u64 {
    (u64::from(reg) >> ((offset & 3) * 8)) & width.mask()
}

fn write_lanes(reg: u32, offset: u64, width: Width, value: u64) -> u32 {
    let shift = (offset & 3) * 8;
    let lanes = (width.mask() << shift) as u32;
    reg & !lanes | ((value << shift) as u32) & lanes
}

impl Device for CptIobp {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        match offset & !3 {
            0x0 => read_lanes(self.address, offset, width),
            0x4 => {
                if matches!(self.opcode(), Self::OPCODE_RW | Self::OPCODE_READ_AX) {
                    self.data = self.registers.get(&self.address).copied().unwrap_or(0);
                }
                read_lanes(self.data, offset, width)
            }
            0x8 => read_lanes(self.status & 0xff00, offset, width),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match offset & !3 {
            0x0 => self.address = write_lanes(self.address, offset, width, value),
            0x4 => {
                self.data = write_lanes(self.data, offset, width, value);
                if self.opcode() == Self::OPCODE_RW {
                    self.registers.insert(self.address, self.data);
                }
            }
            0x8 => self.status = write_lanes(self.status, offset, width, value) & 0xff00,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset & !3 {
            0x0 => "iobpiri".into(),
            0x4 => format!("iobpd[{:08x}]", self.address),
            0x8 => "iobps".into(),
            _ => return None,
        })
    }

    fn reset(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::Width;

    #[test]
    fn transactions_honour_byte_enables_and_reject_unknown_opcodes() {
        let mut iobp = Iobp::default();
        let mut run = |opcode: u64, route: u64, data: u64| {
            iobp.write(0x0, Width::B4, 0xea00_0800);
            iobp.write(0x4, Width::B4, data);
            iobp.write(0x8, Width::B4, route << 16 | opcode << 8 | 1);
            (iobp.read(0x8, Width::B2) & 7, iobp.read(0x4, Width::B4))
        };
        run(7, 0xf000, 0x1122_3344);
        run(7, 0x2000, 0xaabb_ccdd);
        assert_eq!(run(6, 0xf000, 0), (0, 0x1122_cc44));
        assert_eq!(run(6, 0xf001, 0), (0, 0), "another route");
        assert_eq!(run(0x99, 0xf000, 0).0, 1 << 1);
    }

    #[test]
    fn cougar_point_runs_transactions_on_data_access() {
        let mut iobp = CptIobp::default();
        // pch_iobp_update(0xea004001, 0x3fffffff, 0xc0000000) on a register
        // early_pch.c wrote 0x00008400 to.
        let rmw = |iobp: &mut CptIobp, address: u64, and: u32, or: u32| {
            iobp.write(0x0, Width::B4, address);
            iobp.write(0x8, Width::B4, 0x0600);
            assert_eq!(iobp.read(0x8, Width::B4) & 7, 0, "not busy, no error");
            let value = iobp.read(0x4, Width::B4) as u32 & and | or;
            iobp.write(0x8, Width::B4, 0x0600);
            iobp.write(0x4, Width::B4, value.into());
        };
        rmw(&mut iobp, 0xea00_4001, 0, 0x0000_8400);
        rmw(&mut iobp, 0xec00_4001, 0, 0x1111_1111);
        rmw(&mut iobp, 0xea00_4001, 0x3fff_ffff, 0xc000_0000);
        assert_eq!(iobp.register(0xea00_4001), Some(0xc000_8400));
        assert_eq!(iobp.register(0xec00_4001), Some(0x1111_1111));
        assert_eq!(iobp.name(0x4).as_deref(), Some("iobpd[ea004001]"));

        // early_pch.c: RCBA16(IOBPS) = (RCBA16(IOBPS) & 0x1ff) | 0x600.
        iobp.write(0x0, Width::B4, 0xea00_0050);
        let status = iobp.read(0x8, Width::B2);
        iobp.write(0x8, Width::B2, status & 0x1ff | 0x600);
        assert_eq!(iobp.read(0x4, Width::B4), 0, "never written");

        // Without an opcode, IOBPD is a plain latch.
        iobp.write(0x8, Width::B2, 0);
        iobp.write(0x4, Width::B4, 0x1234);
        assert_eq!(iobp.register(0xea00_0050), None);
        assert_eq!(iobp.read(0x4, Width::B4), 0x1234);

        iobp.reset();
        assert_eq!(iobp.register(0xea00_4001), None);
    }
}
