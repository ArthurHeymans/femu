//! Storage command responses shared by IDE, AHCI and USB mass storage, and
//! the media behind them.

// Only `medium`, which maps disk images on unix hosts, may use unsafe code.
#![deny(unsafe_code)]

use zerocopy::{FromBytes, IntoBytes, KnownLayout, Unaligned};

pub mod ata;
pub mod medium;
pub mod scsi;
pub mod tcg;

/// Populate the transport's final buffer in place, leaving unused fields zero.
fn response<T: FromBytes + IntoBytes + KnownLayout + Unaligned>(
    fill: impl FnOnce(&mut T),
) -> Vec<u8> {
    let mut bytes = vec![0; size_of::<T>()];
    fill(T::mut_from_bytes(&mut bytes).expect("exact-sized, unaligned wire format"));
    bytes
}
