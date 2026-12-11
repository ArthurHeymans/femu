//! Address spaces and the device interface.
//!
//! A [`Device`] sees offsets relative to its own base and nothing else. An
//! [`AddressMap`] routes absolute addresses to devices and reports addresses
//! nobody claims as [`Unmapped`], so each machine decides what an unclaimed
//! access means (open bus on x86, a bus fault elsewhere).
//!
//! # Writing a device
//!
//! A device is a struct. Fields marked `#[reg(offset)]` are its registers,
//! and `#[derive(Device)]` writes the bus interface, the reset and the names
//! the access log shows. Everything else in the struct is the model's own
//! state.
//!
//! ```
//! use femu_bus::{Device, Reg, Width};
//! use tock_registers::register_bitfields;
//!
//! register_bitfields![u8,
//!     LINE_STATUS [
//!         DATA_READY OFFSET(0) NUMBITS(1) [],
//!         TX_EMPTY OFFSET(5) NUMBITS(2) []
//!     ]
//! ];
//!
//! #[derive(Device, Default)]
//! struct Uart {
//!     /// Writing sends a byte.
//!     #[reg(0, write = Self::send)]
//!     data: Reg<u8>,
//!     #[reg(1, mask = 0x0f)]
//!     interrupt_enable: Reg<u8>,
//!     #[reg(5, ro, reset = 0x60)]
//!     line_status: Reg<u8, LINE_STATUS::Register>,
//!     #[reg(7)]
//!     scratch: Reg<u8>,
//!
//!     sent: Vec<u8>,
//! }
//!
//! impl Uart {
//!     fn send(&mut self, _old: u8) {
//!         self.sent.push(self.data.get());
//!     }
//! }
//!
//! let mut uart = Uart::default();
//! uart.reset();
//! uart.write(0, Width::B1, b'A'.into());
//! assert_eq!(uart.sent, b"A");
//! assert_eq!(uart.line_status.read(LINE_STATUS::TX_EMPTY), 3);
//! assert_eq!(uart.name(5).as_deref(), Some("line_status"));
//! ```
//!
//! An access may cover part of a register or several at once; each register
//! it touches is read or written once, as on a bus with byte enables.
//!
//! `#[reg(offset, ...)]` on a [`Reg`] or an array of them takes:
//!
//! | option | meaning |
//! |---|---|
//! | `reset = value` | value after reset (default 0); may read `self` |
//! | `mask = bits` | only these bits are writable |
//! | `ro` | nothing is writable |
//! | `w1c = bits` | these bits are cleared by writing a one |
//! | `lock = expr` | while the expression, which may read `self`, is true, writes are ignored |
//! | `read = path` | `fn(&mut self) -> T` supplies the value read |
//! | `write = path` | `fn(&mut self, old: T)` runs after a write is stored |
//!
//! `#[block(offset, len = bytes)]` places another device inside this one.
//! `#[device(fill = byte)]` on the struct sets what unclaimed bytes read as
//! (default 0), and `#[device(reset = path)]` runs `fn(&mut self)` after the
//! registers are reset.
//!
//! Two fields that claim the same byte do not compile.

#![forbid(unsafe_code)]

// Lets the derive macro name this crate from inside it.
extern crate self as femu_bus;

pub mod block;
mod dma;
mod map;
mod mem;
mod peripheral;
mod reg;
mod signal;

pub use block::Latch;
pub use dma::{DmaBus, DmaConfig, DmaTranslator, DmaView, DmaViolation, IdentityDma};
/// Implements [`Device`] for a struct from its `#[reg]` and `#[block]`
/// fields. See the [crate documentation](crate#writing-a-device).
pub use femu_derive::Device;
pub use map::{AddressMap, Overlap, Unmapped};
pub use mem::{Ram, Rom};
pub use peripheral::{DeviceViolation, DmaContext, IoPeripheral, MmioPeripheral};
pub use reg::{Reg, Register, Word};
pub use signal::{Clock, Hit, Line};

/// The size of one bus access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Width {
    B1 = 1,
    B2 = 2,
    B4 = 4,
    B8 = 8,
}

impl Width {
    pub const fn bytes(self) -> u64 {
        self as u64
    }

    pub const fn bits(self) -> u32 {
        self as u32 * 8
    }

    /// All-ones for this width, which is also what an undriven bus reads as.
    pub const fn mask(self) -> u64 {
        u64::MAX >> (64 - self.bits())
    }

    pub const fn sign_bit(self) -> u64 {
        1 << (self.bits() - 1)
    }

    pub const fn from_bytes(bytes: usize) -> Option<Self> {
        match bytes {
            1 => Some(Self::B1),
            2 => Some(Self::B2),
            4 => Some(Self::B4),
            8 => Some(Self::B8),
            _ => None,
        }
    }

    /// Sign-extends a value of this width to 64 bits.
    pub const fn sign_extend(self, value: u64) -> u64 {
        let shift = 64 - self.bits();
        (((value << shift) as i64) >> shift) as u64
    }
}

/// A peripheral or memory behind an [`AddressMap`].
///
/// Values are little-endian and occupy the low `width` bits. `read` takes
/// `&mut self` because reading a register can have side effects.
pub trait Device {
    fn read(&mut self, offset: u64, width: Width) -> u64;

    fn write(&mut self, offset: u64, width: Width, value: u64);

    /// The backing bytes of a plain memory, if this is one. Callers use it to
    /// fetch code without a dispatch per byte.
    fn bytes(&self) -> Option<&[u8]> {
        None
    }

    /// True for a passive latch. False does not imply full emulation.
    fn storage_only(&self, _offset: u64) -> bool {
        false
    }

    /// The name of the register at `offset`, for the access log.
    fn name(&self, _offset: u64) -> Option<String> {
        None
    }

    /// Returns to the state after power-on.
    fn reset(&mut self) {}
}
