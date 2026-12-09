//! Minimal Intel EHCI (USB 2.0) host controller MMIO block.
//!
//! Enough for firmware to read capability parameters, reset the controller
//! (`USBCMD.HCRESET`), start/stop schedules, and probe empty root hub ports
//! without spinning on unmapped `0xffff_ffff` reads.

use femu_bus::{Device, Latch, Reg};

/// EHCI host controller MMIO registers (1 KiB BAR 0).
#[derive(Device)]
pub struct Ehci {
    /// Capability Register Length (`0x00` = `0x20`) and HCI Version (`0x02` = `0x0100`).
    #[reg(0x00, ro, reset = 0x0100_0020)]
    pub caplength_hciversion: Reg<u32>,
    /// Structural Parameters (`0x04`): `N_PORTS` in bits 3:0, `PPC=1` (bit 4),
    /// `N_PCC=2` (bits 11:8), `N_CC` (bits 15:12), debug port 1 (bits 23:20).
    #[reg(0x04, ro, reset = 0x0010_0210 | (u32::from(self.companions) << 12) | u32::from(self.ports))]
    pub hcsparams: Reg<u32>,
    /// Capability Parameters (`0x08`): `EECP=0x68`, 32-bit addressing, programmable frame list.
    #[reg(0x08, ro, reset = 0x0000_6872)]
    pub hccparams: Reg<u32>,
    #[block(0x0c, len = 0x14)]
    pub _cap_rsvd: Latch<0x14>,
    /// USB Command (`0x20`): bit 0 = RS, bit 1 = HCRESET (self-clearing).
    #[reg(0x20, reset = 0x0008_0000, write = Self::usbcmd_written)]
    pub usbcmd: Reg<u32>,
    /// USB Status (`0x24`): W1C bits 5:0; HCHalted (bit 12), PSS (bit 14), ASS (bit 15).
    #[reg(0x24, mask = 0, w1c = 0x003f, read = Self::read_usbsts)]
    pub usbsts: Reg<u32>,
    /// USB Interrupt Enable (`0x28`).
    #[reg(0x28)]
    pub usbintr: Reg<u32>,
    /// Frame Index (`0x2c`): advances on read while `USBCMD.RS` is set.
    #[reg(0x2c, mask = 0x3fff, read = Self::read_frindex)]
    pub frindex: Reg<u32>,
    #[block(0x30, len = 0x30)]
    pub op_regs: Latch<0x30>,
    /// Configure Flag (`0x60`): bit 0 = CF.
    #[reg(0x60, mask = 1)]
    pub configflag: Reg<u32>,
    /// Port Status and Control (`0x64..0x7c`, up to 6 ports, empty & owned by companion).
    #[reg(0x64, mask = 0x007f_3100, w1c = 0x002a, reset = 0x0000_2000)]
    pub portsc: [Reg<u32>; 6],
    #[block(0x7c, len = 0x384)]
    pub high: Latch<0x384>,

    ports: u8,
    companions: u8,
}

impl Ehci {
    pub const LEN: u64 = 1024;

    pub fn new(ports: u8, companions: u8) -> Self {
        let mut ehci = Self {
            caplength_hciversion: Reg::default(),
            hcsparams: Reg::default(),
            hccparams: Reg::default(),
            _cap_rsvd: Latch::default(),
            usbcmd: Reg::default(),
            usbsts: Reg::default(),
            usbintr: Reg::default(),
            frindex: Reg::default(),
            op_regs: Latch::default(),
            configflag: Reg::default(),
            portsc: Default::default(),
            high: Latch::default(),
            ports,
            companions,
        };
        ehci.reset();
        ehci
    }

    fn usbcmd_written(&mut self, _old: u32) {
        let cmd = self.usbcmd.get();
        if cmd & 2 != 0 {
            // HCRESET: restore operational defaults and self-clear bit 1.
            self.usbcmd.set(0x0008_0000);
            self.usbsts.set(0);
            self.usbintr.set(0);
            self.frindex.set(0);
            self.configflag.set(0);
            for p in &mut self.portsc {
                p.set(0x0000_2000);
            }
        }
    }

    fn read_usbsts(&mut self) -> u32 {
        let cmd = self.usbcmd.get();
        let halted = u32::from(cmd & 1 == 0) << 12;
        let pss = u32::from(cmd & (1 << 4) != 0) << 14;
        let ass = u32::from(cmd & (1 << 5) != 0) << 15;
        (self.usbsts.get() & 0x003f) | halted | pss | ass
    }

    fn read_frindex(&mut self) -> u32 {
        let cur = self.frindex.get();
        if self.usbcmd.get() & 1 != 0 {
            self.frindex.set((cur + 1) & 0x3fff);
        }
        cur
    }
}

#[cfg(test)]
mod tests {
    use femu_bus::Width;

    use super::*;

    #[test]
    fn hcreset_self_clears_and_halted_and_frindex_follow_rs() {
        let mut ehci = Ehci::new(4, 2);
        assert_eq!(ehci.read(0x04, Width::B4), 0x0010_2214);
        // Initially halted (RS=0), FRINDEX stays at 0.
        assert_eq!(ehci.read(0x24, Width::B4) & (1 << 12), 1 << 12);
        assert_eq!(ehci.read(0x2c, Width::B4), 0);
        assert_eq!(ehci.read(0x2c, Width::B4), 0);

        // Start schedule (RS=1): HCHalted clears and FRINDEX advances on read.
        ehci.write(0x20, Width::B4, 0x0008_0001);
        assert_eq!(ehci.read(0x24, Width::B4) & (1 << 12), 0);
        assert_eq!(ehci.read(0x2c, Width::B4), 0);
        assert_eq!(ehci.read(0x2c, Width::B4), 1);

        // HCRESET self-clears and returns controller to halted state.
        ehci.write(0x60, Width::B4, 1);
        ehci.write(0x20, Width::B4, 0x0008_0002);
        assert_eq!(ehci.read(0x20, Width::B4) & 2, 0);
        assert_eq!(ehci.read(0x60, Width::B4), 0);
        assert_eq!(ehci.read(0x24, Width::B4) & (1 << 12), 1 << 12);
    }
}
