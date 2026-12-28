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
//! | `name = path` | `fn(&self) -> String` names it in the access log |
//!
//! `#[block(offset, len = bytes)]` places another device inside this one. An
//! array of devices is laid out back to back, `len` bytes each.
//!
//! `#[rest]` names the device behind the bytes no other field claims, at the
//! same offsets. A [`Latch`] there suits a configuration space with a few
//! modelled registers among many that firmware only programs. It sees every
//! access, also to bytes that a register claims, so reads of it must not have
//! side effects.
//!
//! `#[device(fill = byte)]` on the struct sets what unclaimed bytes read as
//! (default 0), and `#[device(reset = path)]` runs `fn(&mut self)` after the
//! registers are reset.
//!
//! Two fields that claim the same byte do not compile.

#![forbid(unsafe_code)]

// Lets the derive macro name this crate from inside it.
extern crate self as femu_bus;

mod access;
pub mod block;
mod dma;
mod fault;
mod map;
mod mem;
mod memory;
mod peripheral;
mod reg;
mod signal;
pub mod windows;

pub use access::{Op, Platform, Response, Target, drive};
pub use block::{Latch, SparseRegs};
pub use dma::{DmaBus, DmaConfig, DmaPort, DmaView, DmaViolation};
pub use fault::{Fault, FaultSpace, Faults};
/// Implements [`Device`] for a struct from its `#[reg]` and `#[block]`
/// fields. See the [crate documentation](crate#writing-a-device).
pub use femu_derive::Device;
pub use map::{AddressMap, Overlap, Unmapped};
pub use mem::{Ram, Rom};
pub use memory::{DmaTranslator, Fixed, Memory, Refused, Translated};
pub use peripheral::{DeviceViolation, IoPeripheral, MmioPeripheral};
pub use reg::{Reg, Register, Word};
pub use signal::{Clock, Hit, HitKind, Line};

mod width;
pub use width::Width;

use std::cell::RefCell;
use std::rc::Rc;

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

/// A device that something besides the bus also holds, such as a UART the
/// host types into.
impl<T: Device> Device for Rc<RefCell<T>> {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.borrow_mut().read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.borrow_mut().write(offset, width, value);
    }

    fn storage_only(&self, offset: u64) -> bool {
        self.borrow().storage_only(offset)
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.borrow().name(offset)
    }

    fn reset(&mut self) {
        self.borrow_mut().reset();
    }
}
