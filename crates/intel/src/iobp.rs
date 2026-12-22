//! The I/O Bridge Port of Lynx Point and Wellsburg: sideband access to PHY
//! registers through RCBA + 2330h.

use std::collections::BTreeMap;

use femu_bus::{Device, Reg};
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
}
