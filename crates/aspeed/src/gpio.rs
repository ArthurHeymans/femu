//! ASPEED AST2500 GPIO Controller (`0x1e78_0000`, 0x200 bytes).

use femu_bus::{Device, Reg};

#[derive(Device)]
pub struct Gpio {
    #[reg(0x00)]
    pub(crate) regs: [Reg<u32>; 0x80],
}

impl Default for Gpio {
    fn default() -> Self {
        Self {
            regs: std::array::from_fn(|_| Reg::new(0)),
        }
    }
}

impl Gpio {
    pub fn new() -> Self {
        Self::default()
    }
}
