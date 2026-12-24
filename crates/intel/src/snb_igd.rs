//! Sandy Bridge integrated graphics MMIO (GTTMMADR): a RAM sink for the
//! registers and GTT, plus the handshakes firmware waits for. These are the
//! GT power-up acknowledgements coreboot's `gma.c` polls, and the
//! display-side status that libgfxinit polls: the PCH GMBUS with the panel's
//! EDID, LVDS presence, panel power, pipe and transcoder state, and FDI lock.

use femu_bus::{Device, Ram, Width};

use crate::gma950::Gma950;

/// GTTMMADR size: registers in the low 2 MiB, the GTT above.
pub const MMIO_LEN: u64 = 4 << 20;

/// Virtual offset past `MMIO_LEN` used by `SandyBridge::decode_port` to route
/// IGD `IOBAR` (`BAR4`: `+0` = `MMIO_INDEX`, `+4` = `MMIO_DATA`) into `SnbIgd`.
pub const IO_INDEX: u64 = MMIO_LEN;

/// Single-threaded force wake: writing bit 0 wakes the GT, acknowledged in
/// FORCEWAKE_ACK.
const FORCEWAKE: u64 = 0xa18c;
const FORCEWAKE_ACK: u64 = 0x13_0090;
/// Multi-threaded force wake: bits 31:16 mask the value bits 15:0.
const FORCEWAKE_MT: u64 = 0xa188;
const FORCEWAKE_MT_ACK: u64 = 0x13_0040;
/// GT clocking control (coreboot step 6a): bit 1 self-clears.
const GT_CLOCK_CONTROL: u64 = 0x941c;
/// Pcode mailbox: bit 31 (busy) clears once the PCU has taken the command.
const GT_MAILBOX: u64 = 0x13_8124;
const GT_MAILBOX_READY: u32 = 1 << 31;

/// The PCH GMBUS (GMBUS0..5), the same block as on 945GM at 5100h.
const PCH_GMBUS: u64 = 0xc_5100;
const PCH_GMBUS_LEN: u64 = 0x20;
const GMA950_GMBUS: u64 = 0x5100;

const PCH_PP_STATUS: u64 = 0xc_7200;
const PCH_PP_CONTROL: u64 = 0xc_7204;
const PP_STATUS_ON: u32 = 1 << 31;
const PP_CONTROL_TARGET_ON: u32 = 1 << 0;

/// Analog Display Port A (CRT DAC); bit 16 (`ADPA_CRT_HOTPLUG_FORCE_TRIGGER`)
/// self-clears once load-detect finishes.
const PCH_ADPA: u64 = 0xe_1100;
const ADPA_CRT_HOTPLUG_FORCE_TRIGGER: u32 = 1 << 16;

/// The LVDS port register; bit 1 is the "panel present" strap.
const PCH_LVDS: u64 = 0xe_1180;
const PCH_LVDS_PORT_DETECTED: u32 = 1 << 1;

/// CPU pipe and PCH transcoder configuration: bit 31 enables, bit 30 reports
/// the state.
const PIPE_CONF: [u64; 3] = [0x7_0008, 0x7_1008, 0x7_2008];
const TRANS_CONF: [u64; 3] = [0xf_0008, 0xf_1008, 0xf_2008];
const CONF_ENABLE: u32 = 1 << 31;
const CONF_STATE: u32 = 1 << 30;

/// FDI receiver interrupt status: bit and symbol lock (bits 8 and 9). The
/// link always trains at the first attempt.
const FDI_RX_IIR: [u64; 3] = [0xf_0014, 0xf_1014, 0xf_2014];
const FDI_RX_LOCK: u32 = 3 << 8;

pub struct SnbIgd {
    regs: Ram,
    gmbus: Gma950,
    edid: [u8; 128],
    io_index: u32,
}

impl SnbIgd {
    pub fn new(edid: [u8; 128]) -> Self {
        Self {
            regs: Ram::new(MMIO_LEN as usize),
            gmbus: Gma950::new(edid),
            edid,
            io_index: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.edid);
    }

    fn load(&mut self, reg: u64) -> u32 {
        self.regs.read(reg, Width::B4) as u32
    }

    fn store(&mut self, reg: u64, value: u32) {
        self.regs.write(reg, Width::B4, u64::from(value));
    }

    fn read32(&mut self, reg: u64) -> u32 {
        let value = self.load(reg);
        match reg {
            PCH_LVDS => value | PCH_LVDS_PORT_DETECTED,
            _ if FDI_RX_IIR.contains(&reg) => value | FDI_RX_LOCK,
            _ => value,
        }
    }

    fn write32(&mut self, reg: u64, value: u32) {
        let stored = match reg {
            FORCEWAKE => {
                self.store(FORCEWAKE_ACK, value & 1);
                value
            }
            FORCEWAKE_MT => {
                let mask = value >> 16;
                let ack = self.load(FORCEWAKE_MT_ACK);
                self.store(FORCEWAKE_MT_ACK, ack & !mask | value & mask & 0xffff);
                value
            }
            GT_CLOCK_CONTROL => value & !(1 << 1),
            GT_MAILBOX => value & !GT_MAILBOX_READY,
            PCH_ADPA => value & !ADPA_CRT_HOTPLUG_FORCE_TRIGGER,
            PCH_PP_CONTROL => {
                let on = if value & PP_CONTROL_TARGET_ON != 0 {
                    PP_STATUS_ON
                } else {
                    0
                };
                self.store(PCH_PP_STATUS, on);
                value
            }
            _ if PIPE_CONF.contains(&reg) || TRANS_CONF.contains(&reg) => {
                value & !CONF_STATE | (value & CONF_ENABLE) >> 1
            }
            _ => value,
        };
        self.store(reg, stored);
    }
}

fn gmbus_offset(offset: u64) -> Option<u64> {
    (PCH_GMBUS..PCH_GMBUS + PCH_GMBUS_LEN)
        .contains(&offset)
        .then(|| offset - PCH_GMBUS + GMA950_GMBUS)
}

/// Read from a graphics indirect `IOBASE` index/data pair mapped at `IO_INDEX`.
pub(crate) fn read_indirect_io<D: Device + ?Sized>(
    dev: &mut D,
    io_index: u32,
    rel: u64,
    mmio_len: u64,
    width: Width,
    oob: u64,
) -> u64 {
    match rel {
        0..4 => (u64::from(io_index) >> ((rel & 3) * 8)) & width.mask(),
        4..8 => {
            let target = (u64::from(io_index) & (mmio_len - 1)) + (rel & 3);
            if target + width.bytes() <= mmio_len {
                dev.read(target, width)
            } else {
                0
            }
        }
        _ => oob,
    }
}

/// Write to a graphics indirect `IOBASE` index/data pair mapped at `IO_INDEX`.
pub(crate) fn write_indirect_io<D: Device + ?Sized>(
    dev: &mut D,
    io_index: &mut u32,
    rel: u64,
    mmio_len: u64,
    width: Width,
    value: u64,
) {
    match rel {
        0..4 => {
            let shift = (rel & 3) * 8;
            let mask = width.mask() << shift;
            let merged = (u64::from(*io_index) & !mask) | ((value & width.mask()) << shift);
            *io_index = merged as u32;
        }
        4..8 => {
            let target = (u64::from(*io_index) & (mmio_len - 1)) + (rel & 3);
            if target + width.bytes() <= mmio_len {
                dev.write(target, width, value);
            }
        }
        _ => {}
    }
}

impl Device for SnbIgd {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset >= IO_INDEX {
            return read_indirect_io(
                self,
                self.io_index,
                offset - IO_INDEX,
                MMIO_LEN,
                width,
                width.mask(),
            );
        }
        if let Some(gmbus) = gmbus_offset(offset) {
            return self.gmbus.read(gmbus, width);
        }
        let aligned = offset & !3;
        if aligned + 4 < offset + width.bytes() {
            // Wider than one register (GTT entries): plain memory.
            return self.regs.read(offset, width);
        }
        u64::from(self.read32(aligned)) >> ((offset & 3) * 8) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset >= IO_INDEX {
            let mut idx = self.io_index;
            write_indirect_io(self, &mut idx, offset - IO_INDEX, MMIO_LEN, width, value);
            self.io_index = idx;
            return;
        }
        if let Some(gmbus) = gmbus_offset(offset) {
            return self.gmbus.write(gmbus, width, value);
        }
        let aligned = offset & !3;
        if aligned + 4 < offset + width.bytes() {
            return self.regs.write(offset, width, value);
        }
        let shift = (offset & 3) * 8;
        let mask = width.mask() << shift;
        let current = u64::from(self.load(aligned));
        let merged = current & !mask | (value & width.mask()) << shift;
        self.write32(aligned, merged as u32);
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset & !3 {
            FORCEWAKE => "forcewake",
            FORCEWAKE_ACK => "forcewake_ack",
            FORCEWAKE_MT => "forcewake_mt",
            FORCEWAKE_MT_ACK => "forcewake_mt_ack",
            GT_MAILBOX => "gt_mailbox",
            PCH_PP_STATUS => "pch_pp_status",
            PCH_PP_CONTROL => "pch_pp_control",
            PCH_ADPA => "pch_adpa",
            PCH_LVDS => "pch_lvds",
            reg if gmbus_offset(reg).is_some() => {
                return Some(format!("gmbus{}", (reg - PCH_GMBUS) / 4));
            }
            _ => return None,
        };
        Some(name.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn igd() -> SnbIgd {
        SnbIgd::new([0; 128])
    }

    #[test]
    fn gt_handshakes_complete_at_once() {
        let mut igd = igd();
        igd.write(FORCEWAKE, Width::B4, 1);
        assert_eq!(igd.read(FORCEWAKE_ACK, Width::B4), 1);
        igd.write(FORCEWAKE_MT, Width::B4, 0xffff_0001);
        assert_eq!(igd.read(FORCEWAKE_MT_ACK, Width::B4), 1);
        igd.write(GT_CLOCK_CONTROL, Width::B4, 0xf);
        assert_eq!(igd.read(GT_CLOCK_CONTROL, Width::B4), 0xd);
        igd.write(GT_MAILBOX, Width::B4, 0x8000_0004);
        assert_eq!(igd.read(GT_MAILBOX, Width::B4), 4);
    }

    #[test]
    fn display_status_follows_control() {
        let mut igd = igd();
        assert_ne!(
            igd.read(PCH_LVDS, Width::B4) & u64::from(PCH_LVDS_PORT_DETECTED),
            0
        );
        igd.write(
            PCH_ADPA,
            Width::B4,
            u64::from(ADPA_CRT_HOTPLUG_FORCE_TRIGGER),
        );
        assert_eq!(
            igd.read(PCH_ADPA, Width::B4) & u64::from(ADPA_CRT_HOTPLUG_FORCE_TRIGGER),
            0
        );
        igd.write(PCH_PP_CONTROL, Width::B4, 1);
        assert_eq!(igd.read(PCH_PP_STATUS, Width::B4), u64::from(PP_STATUS_ON));
        igd.write(PIPE_CONF[1], Width::B4, u64::from(CONF_ENABLE));
        assert_eq!(
            igd.read(PIPE_CONF[1], Width::B4),
            u64::from(CONF_ENABLE | CONF_STATE)
        );
        assert_eq!(igd.read(FDI_RX_IIR[0], Width::B4), u64::from(FDI_RX_LOCK));
        // Byte access to the high half of a register.
        igd.write(TRANS_CONF[0] + 3, Width::B1, 0x80);
        assert_eq!(
            igd.read(TRANS_CONF[0], Width::B4),
            u64::from(CONF_ENABLE | CONF_STATE)
        );
        // Indirect IOBAR (MMIO_INDEX / MMIO_DATA) routes to the same registers.
        igd.write(IO_INDEX, Width::B4, PCH_ADPA);
        igd.write(
            IO_INDEX + 4,
            Width::B4,
            u64::from(ADPA_CRT_HOTPLUG_FORCE_TRIGGER),
        );
        assert_eq!(igd.read(IO_INDEX + 4, Width::B4), 0);
        igd.write(IO_INDEX, Width::B4, PCH_LVDS);
        assert_ne!(
            igd.read(IO_INDEX + 4, Width::B4) & u64::from(PCH_LVDS_PORT_DETECTED),
            0
        );
    }
}
