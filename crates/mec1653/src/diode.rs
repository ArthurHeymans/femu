//! The remote-diode temperature monitor at 0xf04c00 (NM-B501 sheet 56, DP/DN
//! pins). No public manual covers it, so every read returns bits no model
//! drives, of registers the EC wrote too.

const BASE: u32 = 0xf04c00;
const LEN: u32 = 0x100;

/// Whether the block takes an access of `size` bytes at `addr`.
pub(crate) fn accepts(addr: u32, size: u8) -> bool {
    (BASE..BASE + LEN).contains(&addr) && size == 1
}
