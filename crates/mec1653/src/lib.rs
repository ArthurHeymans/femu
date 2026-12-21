//! Native ARC600 embedded controller peripherals for the ThinkPad T480.
#![forbid(unsafe_code)]
#![expect(
    dead_code,
    reason = "peripherals are wired into Machine in feat/t480-ec"
)]

mod board;
mod gpio;
pub mod host;
pub mod power;
mod thermal;
mod timing;

/// Nominal MEC1653 main clock in Hz (shared by `timing` and `thermal`).
pub(crate) const MCLK_HZ: u64 = 20_270_000;
pub(crate) const NS_PER_SEC: u64 = 1_000_000_000;

/// CRC-8 (polynomial `x^8 + x^2 + x + 1 = 0x07`, init `0x00`) shared by SMBus PEC and PECI.
pub(crate) fn crc8_update(crc: u8, byte: u8) -> u8 {
    (0..8).fold(crc ^ byte, |c, _| {
        if c & 0x80 != 0 {
            (c << 1) ^ 0x07
        } else {
            c << 1
        }
    })
}

pub(crate) fn crc8(bytes: &[u8]) -> u8 {
    bytes.iter().copied().fold(0u8, crc8_update)
}
