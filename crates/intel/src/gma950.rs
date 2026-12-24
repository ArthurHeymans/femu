//! Minimal Intel GMA 950 (945GM) display MMIO model: GMBUS I2C with an EDID
//! EEPROM on the LVDS panel port, panel power sequencer status, and pipe
//! enable/state reflection.

use std::collections::BTreeMap;

use femu_bus::{Device, Width};

/// Display MMIO BAR 0 size on 945GM (512 KiB).
pub const MMIO_LEN: u64 = 0x8_0000;
/// Virtual offsets used by I945Ich7::port() for 00:02.0 BAR 1 (IOBAR index/data).
pub const IO_INDEX: u64 = 1 << 20;
pub const IO_DATA: u64 = IO_INDEX + 4;

const GMBUS0: u64 = 0x5100;
const GMBUS1: u64 = 0x5104;
const GMBUS2: u64 = 0x5108;
const GMBUS3: u64 = 0x510c;

const ADPA_HOTPLUG: u64 = 0x61110;
const PP_STATUS: u64 = 0x61200;
const PP_CONTROL: u64 = 0x61204;
const PIPEACONF: u64 = 0x70008;
const PIPEBCONF: u64 = 0x71008;

/// GMBUS0 pin pair 3 = LVDS panel DDC on 945GM.
const GMBUS_PORT_PANEL: u32 = 3;

const GMBUS1_SW_CLR_INT: u32 = 1 << 31;
const GMBUS1_SW_RDY: u32 = 1 << 30;
const GMBUS1_CYCLE_STOP: u32 = 4;

const GMBUS2_HW_WAIT: u32 = 1 << 14;
const GMBUS2_HW_RDY: u32 = 1 << 11;
const GMBUS2_NAK: u32 = 1 << 10;
const GMBUS2_ACTIVE: u32 = 1 << 9;

/// Standard 128-byte EDID 1.3 for a 1024x768@60Hz ThinkPad X60 LVDS panel.
pub fn x60_lvds_edid() -> [u8; 128] {
    let mut edid = [0u8; 128];
    // Header
    edid[0..8].copy_from_slice(&[0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00]);
    // Manufacturer ID "LEN" (L=12, E=5, N=14 -> 0x30ae big-endian)
    edid[8..10].copy_from_slice(&[0x30, 0xae]);
    // Product code + serial + week/year
    edid[10..12].copy_from_slice(&[0x00, 0x40]);
    edid[16] = 1; // week 1
    edid[17] = 16; // 2006
    // EDID 1.3
    edid[18] = 1;
    edid[19] = 3;
    // Digital input, 24x18 cm (~12.1" 4:3), gamma 2.2, RGB color, preferred timing
    edid[20] = 0x80;
    edid[21] = 24;
    edid[22] = 18;
    edid[23] = 120;
    edid[24] = 0x0a;
    // Established timings: 1024x768@60Hz
    edid[36] = 0x08;
    // Detailed timing descriptor #1 (offset 54): 1024x768 @ 60Hz, 65.00 MHz
    // Pixel clock = 6500 (0x1964) in 10 kHz units
    // H active = 1024 (0x400), H blank = 320 (0x140), H sync off = 24, H sync width = 136
    // V active = 768 (0x300), V blank = 38 (0x026), V sync off = 3, V sync width = 6
    let dtd = [
        0x64, 0x19, // 65.00 MHz
        0x00, 0x40, 0x41, // H active=1024, H blank=320
        0x00, 0x26, 0x30, // V active=768, V blank=38
        0x18, 0x88, 0x36, 0x00, // H sync off=24, width=136; V sync off=3, width=6
        0xf6, 0xb9, 0x00, // 246x185 mm
        0x00, 0x00, // borders
        0x18, // digital separate, -hsync -vsync
    ];
    edid[54..72].copy_from_slice(&dtd);
    // Descriptor #2 (offset 72): Monitor name "ThinkPad X60\n"
    let mut name = [0x20u8; 18];
    name[0..5].copy_from_slice(&[0x00, 0x00, 0x00, 0xfc, 0x00]);
    name[5..18].copy_from_slice(b"ThinkPad X60\n");
    edid[72..90].copy_from_slice(&name);
    // Checksum
    let sum = edid[..127].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    edid[127] = sum.wrapping_neg();
    edid
}

pub struct Gma950 {
    regs: BTreeMap<u64, u32>,
    edid: [u8; 128],
    io_index: u32,
    gmbus0: u32,
    gmbus1: u32,
    gmbus2: u32,
    edid_pos: usize,
    edid_remaining: usize,
    stop_after: bool,
}

impl Default for Gma950 {
    fn default() -> Self {
        Self::new(x60_lvds_edid())
    }
}

impl Gma950 {
    pub fn new(edid: [u8; 128]) -> Self {
        Self {
            regs: BTreeMap::new(),
            edid,
            io_index: 0,
            gmbus0: 0,
            gmbus1: 0,
            gmbus2: 0,
            edid_pos: 0,
            edid_remaining: 0,
            stop_after: false,
        }
    }

    /// Translates an aperture offset through the GM965 page table in the upper
    /// half of GTTMMADR. `None` if the page is not mapped.
    pub(crate) fn gm965_translate(&self, offset: u64) -> Option<u64> {
        const GTT: u64 = 0x8_0000;
        let pte = *self.regs.get(&(GTT + (offset >> 12) * 4))?;
        // Bits 10:4 carry physical address bits 38:32.
        let high = u64::from(pte >> 4 & 0x7f) << 32;
        (pte & 1 != 0).then_some(high | u64::from(pte & 0xffff_f000) | offset & 0xfff)
    }

    fn write_gmbus1(&mut self, value: u32) {
        self.gmbus1 = value;
        if value & GMBUS1_SW_CLR_INT != 0 {
            self.gmbus2 = 0;
            self.edid_remaining = 0;
            return;
        }
        if value & GMBUS1_SW_RDY == 0 {
            return;
        }
        let port = self.gmbus0 & 0x0f;
        let slave = (value >> 1) & 0x7f;
        let is_read = value & 1 != 0;
        let index = ((value >> 8) & 0xff) as usize;
        let count = ((value >> 16) & 0x1ff) as usize;
        let cycle = (value >> 25) & 0x7;
        // Bit 25 = WAIT, bit 26 = INDEX, bit 27 = STOP.
        let indexed = cycle & 2 != 0;
        self.stop_after = cycle & GMBUS1_CYCLE_STOP != 0;

        if port != GMBUS_PORT_PANEL || slave != 0x50 {
            self.gmbus2 = GMBUS2_NAK;
            self.edid_remaining = 0;
            return;
        }
        if indexed {
            self.edid_pos = index;
        }
        if is_read {
            self.edid_remaining = count;
            self.gmbus2 = if count > 0 {
                GMBUS2_ACTIVE | GMBUS2_HW_RDY
            } else if self.stop_after {
                0
            } else {
                GMBUS2_ACTIVE | GMBUS2_HW_WAIT
            };
        } else {
            // Write (e.g. setting EDID offset to 0): acknowledge immediately.
            self.edid_remaining = 0;
            self.gmbus2 = if self.stop_after {
                0
            } else {
                GMBUS2_ACTIVE | GMBUS2_HW_WAIT
            };
        }
    }

    fn read_gmbus3(&mut self) -> u32 {
        let mut word = 0u32;
        for byte_idx in 0..4 {
            if self.edid_remaining == 0 {
                break;
            }
            let byte = self.edid[self.edid_pos % self.edid.len()];
            word |= u32::from(byte) << (8 * byte_idx);
            self.edid_pos += 1;
            self.edid_remaining -= 1;
        }
        if self.edid_remaining == 0 {
            self.gmbus2 = if self.stop_after {
                0
            } else {
                GMBUS2_ACTIVE | GMBUS2_HW_WAIT
            };
        }
        word
    }

    fn read32(&mut self, reg: u64) -> u32 {
        match reg {
            GMBUS0 => self.gmbus0,
            GMBUS1 => self.gmbus1,
            GMBUS2 => self.gmbus2,
            GMBUS3 => self.read_gmbus3(),
            _ => self.regs.get(&reg).copied().unwrap_or(0),
        }
    }

    fn write32(&mut self, reg: u64, value: u32) {
        match reg {
            GMBUS0 => self.gmbus0 = value,
            GMBUS1 => self.write_gmbus1(value),
            GMBUS2 => {
                // INUSE (bit 15) is W1C.
                if value & (1 << 15) != 0 {
                    self.gmbus2 &= !(1 << 15);
                }
            }
            GMBUS3 => {
                // First data byte on a write cycle sets the EDID offset.
                self.edid_pos = (value & 0xff) as usize;
            }
            ADPA_HOTPLUG => {
                // Force-detect bit (bit 3) self-clears once CRT detection finishes.
                self.regs.insert(ADPA_HOTPLUG, value & !(1 << 3));
            }
            PP_CONTROL => {
                self.regs.insert(PP_CONTROL, value);
                let status = if value & 1 != 0 { 1 << 31 } else { 0 };
                self.regs.insert(PP_STATUS, status);
            }
            PIPEACONF | PIPEBCONF => {
                // Reflect ENABLE (bit 31) immediately into STATE (bit 30).
                let state = (value & (1 << 31)) >> 1;
                self.regs.insert(reg, (value & !(1 << 30)) | state);
            }
            _ => {
                self.regs.insert(reg, value);
            }
        }
    }
}

impl Device for Gma950 {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset >= IO_INDEX {
            return match offset - IO_INDEX {
                0..4 => (u64::from(self.io_index) >> ((offset & 3) * 8)) & width.mask(),
                4..8 => self.read(u64::from(self.io_index & 0x7_ffff) + (offset & 3), width),
                _ => width.mask(),
            };
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        (u64::from(self.read32(aligned)) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset >= IO_INDEX {
            match offset - IO_INDEX {
                0..4 => {
                    let shift = (offset & 3) * 8;
                    let mask = width.mask() << shift;
                    self.io_index = ((u64::from(self.io_index) & !mask)
                        | ((value & width.mask()) << shift))
                        as u32;
                }
                4..8 => self.write(
                    u64::from(self.io_index & 0x7_ffff) + (offset & 3),
                    width,
                    value,
                ),
                _ => {}
            }
            return;
        }
        let aligned = offset & !3;
        if width == Width::B4 && offset == aligned {
            self.write32(aligned, value as u32);
            return;
        }
        let shift = (offset & 3) * 8;
        let mask = width.mask() << shift;
        let cur = if aligned == GMBUS3 {
            0
        } else {
            u64::from(self.read32(aligned))
        };
        let next = (cur & !mask) | ((value & width.mask()) << shift);
        self.write32(aligned, next as u32);
    }

    fn name(&self, offset: u64) -> Option<String> {
        if offset >= IO_INDEX {
            return match offset - IO_INDEX {
                0..4 => Some("iobar.index".into()),
                4..8 => Some(format!("iobar.data[{:#x}]", self.io_index & 0x7_ffff)),
                _ => None,
            };
        }
        match offset & !3 {
            GMBUS0 => Some("gmbus0".into()),
            GMBUS1 => Some("gmbus1".into()),
            GMBUS2 => Some("gmbus2".into()),
            GMBUS3 => Some("gmbus3".into()),
            PP_STATUS => Some("pp_status".into()),
            PP_CONTROL => Some("pp_control".into()),
            PIPEACONF => Some("pipeaconf".into()),
            PIPEBCONF => Some("pipebconf".into()),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gmbus_reads_x60_edid_and_naks_other_ports() {
        let mut gma = Gma950::default();
        // Verify EDID checksum is valid.
        let sum = gma.edid.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        assert_eq!(sum, 0);

        // Select LVDS panel port (3) and read 8 bytes from slave 0x50 offset 0 (INDEX | STOP).
        gma.write(GMBUS0, Width::B4, u64::from(GMBUS_PORT_PANEL));
        let cmd = GMBUS1_SW_RDY | (6 << 25) | (8 << 16) | (0x50 << 1) | 1;
        gma.write(GMBUS1, Width::B4, u64::from(cmd));
        assert_ne!(gma.read(GMBUS2, Width::B4) & u64::from(GMBUS2_HW_RDY), 0);
        assert_eq!(gma.read(GMBUS3, Width::B4), 0xffff_ff00);
        assert_eq!(gma.read(GMBUS3, Width::B4), 0x00ff_ffff);
        assert_eq!(gma.read(GMBUS2, Width::B4), 0);

        // Indexed read from a non-zero offset (0x08: manufacturer ID "LEN").
        let idx_cmd = GMBUS1_SW_RDY | (6 << 25) | (4 << 16) | (0x08 << 8) | (0x50 << 1) | 1;
        gma.write(GMBUS1, Width::B4, u64::from(idx_cmd));
        let expected = u32::from_le_bytes(gma.edid[0x08..0x0c].try_into().unwrap());
        assert_eq!(gma.read(GMBUS3, Width::B4), u64::from(expected));

        // Unconnected port (2 = VGA) NAKs.
        gma.write(GMBUS0, Width::B4, 2);
        gma.write(GMBUS1, Width::B4, u64::from(cmd));
        assert_ne!(gma.read(GMBUS2, Width::B4) & u64::from(GMBUS2_NAK), 0);
    }

    #[test]
    fn panel_power_and_pipe_state_reflect_immediately() {
        let mut gma = Gma950::default();
        gma.write(PP_CONTROL, Width::B4, 1);
        assert_eq!(gma.read(PP_STATUS, Width::B4), 1 << 31);
        gma.write(PIPEACONF, Width::B4, 1 << 31);
        assert_eq!(gma.read(PIPEACONF, Width::B4), (1 << 31) | (1 << 30));
    }
}
