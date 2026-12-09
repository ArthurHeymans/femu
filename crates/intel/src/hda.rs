//! Minimal Intel High Definition Audio (HDA) controller MMIO block.
//!
//! Enough for firmware to reset the controller (`GCTL.CRST`) and probe codec
//! presence (`STATESTS`) without timing out.

use femu_bus::{Device, Latch, Reg};

/// HDA controller MMIO registers (16 KiB BAR 0).
#[derive(Device)]
pub struct Hda {
    /// Global Capabilities (`0x00`): 4 OSS, 4 ISS, 1 SDO, 64-bit OK.
    #[reg(0x00, ro, reset = 0x4401)]
    pub gcap: Reg<u16>,
    /// Minor Version (`0x02`).
    #[reg(0x02, ro, reset = 0x00)]
    pub vmin: Reg<u8>,
    /// Major Version (`0x03`).
    #[reg(0x03, ro, reset = 0x01)]
    pub vmaj: Reg<u8>,
    #[block(0x04, len = 4)]
    pub _low: Latch<4>,
    /// Global Control (`0x08`): bit 0 = CRST (controller reset).
    #[reg(0x08)]
    pub gctl: Reg<u32>,
    #[block(0x0c, len = 2)]
    pub _wake: Latch<2>,
    /// State Change Status (`0x0e`): W1C codec presence bits (0 = no codecs).
    #[reg(0x0e, mask = 0, w1c = 0x000f)]
    pub statests: Reg<u16>,
    #[block(0x10, len = 0x3ff0)]
    pub high: Latch<0x3ff0>,
}

impl Hda {
    pub const LEN: u64 = 16 * 1024;
}

impl Default for Hda {
    fn default() -> Self {
        let mut hda = Self {
            gcap: Reg::default(),
            vmin: Reg::default(),
            vmaj: Reg::default(),
            _low: Latch::default(),
            gctl: Reg::default(),
            _wake: Latch::default(),
            statests: Reg::default(),
            high: Latch::default(),
        };
        hda.reset();
        hda
    }
}
