//! Registers as fields of a device struct.

use std::fmt;
use std::ops::{Deref, DerefMut};

use tock_registers::{LocalRegisterCopy, RegisterLongName, UIntLike};

/// An integer a register can hold.
pub trait Word: UIntLike {
    const BYTES: u64;

    fn to_u64(self) -> u64;

    /// Keeps the low bits.
    fn from_u64(value: u64) -> Self;
}

macro_rules! word {
    ($($ty:ty),*) => {$(
        impl Word for $ty {
            const BYTES: u64 = size_of::<$ty>() as u64;

            fn to_u64(self) -> u64 {
                self.into()
            }

            fn from_u64(value: u64) -> Self {
                value as $ty
            }
        }
    )*};
}

word!(u8, u16, u32, u64);

/// One register of a device.
///
/// It dereferences to a `tock-registers` value, so a register declared with
/// bitfields is read and changed by field:
///
/// ```
/// use femu_bus::Reg;
/// use tock_registers::register_bitfields;
///
/// register_bitfields![u16,
///     CONTROL [
///         ENABLE OFFSET(0) NUMBITS(1) [],
///         MODE OFFSET(4) NUMBITS(3) []
///     ]
/// ];
///
/// let mut control: Reg<u16, CONTROL::Register> = Reg::new(0x31);
/// assert!(control.is_set(CONTROL::ENABLE));
/// assert_eq!(control.read(CONTROL::MODE), 3);
/// control.modify(CONTROL::MODE.val(5));
/// assert_eq!(control.get(), 0x51);
/// ```
#[derive(Clone, Copy)]
pub struct Reg<T: Word, R: RegisterLongName = ()>(LocalRegisterCopy<T, R>);

impl<T: Word, R: RegisterLongName> Reg<T, R> {
    pub fn new(value: T) -> Self {
        Self(LocalRegisterCopy::new(value))
    }
}

impl<T: Word, R: RegisterLongName> Default for Reg<T, R> {
    fn default() -> Self {
        Self::new(T::zero())
    }
}

impl<T: Word, R: RegisterLongName> Deref for Reg<T, R> {
    type Target = LocalRegisterCopy<T, R>;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl<T: Word, R: RegisterLongName> DerefMut for Reg<T, R> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl<T: Word, R: RegisterLongName> fmt::Debug for Reg<T, R> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:#x}", self.0.get().to_u64())
    }
}

/// What `#[derive(Device)]` needs from a `#[reg]` field.
pub trait Register {
    type Value: Word;

    fn load(&self) -> u64;

    fn store(&mut self, value: u64);
}

impl<T: Word, R: RegisterLongName> Register for Reg<T, R> {
    type Value = T;

    fn load(&self) -> u64 {
        self.0.get().to_u64()
    }

    fn store(&mut self, value: u64) {
        self.0.set(T::from_u64(value));
    }
}
