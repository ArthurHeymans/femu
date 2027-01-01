//! ASPEED AST2500 LPC Host Controller (`0x1e78_9000`, VIC IRQ 8).
//!
//! Wires KCS channel 3 (`IDR3`/`ODR3`/`STR3`) and channel 4 (`IDR4`/`ODR4`/`STR4`)
//! to a shared [`KcsBmcSide`] so host `0xca2`/`0xca3` traffic reaches the BMC firmware.

use std::cell::Cell;
use std::rc::Rc;

use femu_bus::{Device, Width};
use femu_core::KcsBmcSide;

use crate::com1;

/// The index of HICRA, the routes of the UARTs.
pub(crate) const HICRA: usize = 0x9c / 4;

pub struct Lpc {
    pub(crate) regs: [u32; 0x80],
    /// Live KCS channels linked to the host.
    pub(crate) kcs2: Option<KcsBmcSide>,
    pub(crate) kcs3: Option<KcsBmcSide>,
    pub(crate) kcs4: Option<KcsBmcSide>,
    /// HICRB bit 6, which the host's Super I/O looks at.
    pub(crate) ilpc2ahb_disabled: Rc<Cell<bool>>,
    events: Vec<String>,
}

impl Default for Lpc {
    fn default() -> Self {
        Self::new(None, None)
    }
}

impl Lpc {
    pub fn new(kcs3: Option<KcsBmcSide>, kcs4: Option<KcsBmcSide>) -> Self {
        let mut s = Self {
            regs: [0; 0x80],
            kcs2: None,
            kcs3,
            kcs4,
            ilpc2ahb_disabled: Rc::default(),
            events: Vec::new(),
        };
        s.reset();
        s
    }

    pub fn attach_kcs2(&mut self, kcs2: KcsBmcSide) {
        self.kcs2 = Some(kcs2);
    }

    pub fn attach_kcs3(&mut self, kcs3: KcsBmcSide) {
        self.kcs3 = Some(kcs3);
    }

    /// True while any attached KCS transaction is actively progressing.
    pub fn kcs_active(&self) -> bool {
        self.kcs2.as_ref().is_some_and(KcsBmcSide::is_active)
            || self.kcs3.as_ref().is_some_and(KcsBmcSide::is_active)
            || self.kcs4.as_ref().is_some_and(KcsBmcSide::is_active)
    }

    /// True while a KCS3 transaction is actively progressing (IBF set, or Read/Write state).
    pub fn kcs3_active(&self) -> bool {
        self.kcs_active()
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }

    /// Re-syncs what follows from `HICR2` and `HICRB`, the KCS2/KCS3/KCS4 IRQ
    /// enables and the iLPC2AHB lock (e.g. after snapshot load).
    pub(crate) fn sync_kcs_irq_enables(&mut self) {
        self.sync_ilpc2ahb();
        let ibfie2 = (self.regs[0x08 / 4] & (1 << 2)) != 0;
        if let Some(k) = &mut self.kcs2 {
            k.set_irq_enable(ibfie2);
        }
        let ibfie3 = (self.regs[0x08 / 4] & (1 << 3)) != 0;
        if let Some(k) = &mut self.kcs3 {
            k.set_irq_enable(ibfie3);
        }
        let ibfie4 = (self.regs[0x100 / 4] & (1 << 1)) != 0;
        if let Some(k) = &mut self.kcs4 {
            k.set_irq_enable(ibfie4);
        }
    }

    fn sync_ilpc2ahb(&self) {
        self.ilpc2ahb_disabled
            .set(self.regs[0x100 / 4] & 1 << 6 != 0);
    }
}

impl Device for Lpc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let off = (offset & !3) as usize;
        match off {
            // KCS2: IDR2 (+0x28), ODR2 (+0x34), STR2 (+0x40)
            0x28 => self
                .kcs2
                .as_mut()
                .map(|k| u64::from(k.read_idr()))
                .unwrap_or_else(|| u64::from(self.regs[off / 4])),
            0x40 => self
                .kcs2
                .as_ref()
                .map(|k| u64::from(k.read_str()))
                .unwrap_or_else(|| u64::from(self.regs[off / 4])),
            // KCS3: IDR3 (+0x2c), ODR3 (+0x38), STR3 (+0x44)
            0x2c => {
                let v = self
                    .kcs3
                    .as_mut()
                    .map(|k| u64::from(k.read_idr()))
                    .unwrap_or_else(|| u64::from(self.regs[off / 4]));
                self.events.push(format!("LPC bmc read IDR3 => {v:#04x}"));
                v
            }
            0x44 => self
                .kcs3
                .as_ref()
                .map(|k| u64::from(k.read_str()))
                .unwrap_or_else(|| u64::from(self.regs[off / 4])),
            // KCS4: IDR4 (+0x114), ODR4 (+0x118), STR4 (+0x11c)
            0x114 => self
                .kcs4
                .as_mut()
                .map(|k| u64::from(k.read_idr()))
                .unwrap_or_else(|| u64::from(self.regs[off / 4])),
            0x11c => self
                .kcs4
                .as_ref()
                .map(|k| u64::from(k.read_str()))
                .unwrap_or_else(|| u64::from(self.regs[off / 4])),
            _ => self.regs.get(off / 4).copied().map(u64::from).unwrap_or(0),
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let off = (offset & !3) as usize;
        let v = value as u32;
        if off == 0x84 {
            // HICR6 (+0x84): snoop write status bits [1:0] are write-1-to-clear (W1C).
            self.regs[0x84 / 4] &= !v;
            return;
        }
        if off / 4 < self.regs.len() {
            self.regs[off / 4] = v;
        }
        match off {
            // HICR2 (+0x08): bit 2 = IBFIE2, bit 3 = IBFIE3
            0x08 => {
                let en2 = (v & (1 << 2)) != 0;
                if let Some(k) = &mut self.kcs2 {
                    k.set_irq_enable(en2);
                }
                let en = (v & (1 << 3)) != 0;
                if let Some(k) = &mut self.kcs3 {
                    k.set_irq_enable(en);
                }
                self.events.push(format!(
                    "LPC HICR2 <= {v:#010x} (IBFIE2={en2}, IBFIE3={en})"
                ));
            }
            // ODR2 (+0x34), STR2 (+0x40)
            0x34 => {
                if let Some(k) = &mut self.kcs2 {
                    k.write_odr(v as u8);
                }
            }
            0x40 => {
                if let Some(k) = &mut self.kcs2 {
                    k.write_str(v as u8);
                }
            }
            // LADR3H (+0x14) / LADR3L (+0x18)
            0x14 | 0x18 => {
                let addr = ((self.regs[0x14 / 4] & 0xff) << 8) | (self.regs[0x18 / 4] & 0xff);
                self.events
                    .push(format!("LPC KCS3 host addr = {addr:#06x}"));
            }
            // ODR3 (+0x38), STR3 (+0x44)
            0x38 => {
                if let Some(k) = &mut self.kcs3 {
                    k.write_odr(v as u8);
                }
            }
            0x44 => {
                if let Some(k) = &mut self.kcs3 {
                    k.write_str(v as u8);
                }
            }
            // HICRA (+0x9c): the routes of the UARTs
            0x9c if com1::unknown_routes(v) => {
                self.events.push(format!(
                    "LPC HICRA <= {v:#010x} (a UART route that is not modelled)"
                ));
            }
            // HICRB (+0x100): bit 1 = IBFIE4, bit 6 = iLPC2AHB disable
            0x100 => {
                self.sync_ilpc2ahb();
                if let Some(k) = &mut self.kcs4 {
                    k.set_irq_enable((v & (1 << 1)) != 0);
                }
            }
            // LADR4 (+0x110)
            0x110 => {
                self.events.push(format!("LPC KCS4 host addr = {v:#010x}"));
            }
            // ODR4 (+0x118), STR4 (+0x11c)
            0x118 => {
                if let Some(k) = &mut self.kcs4 {
                    k.write_odr(v as u8);
                }
            }
            0x11c => {
                if let Some(k) = &mut self.kcs4 {
                    k.write_str(v as u8);
                }
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset & !3 {
            0x00 => "hicr0",
            0x08 => "hicr2",
            0x10 => "hicr4",
            0x14 => "ladr3h",
            0x18 => "ladr3l",
            0x28 => "idr2",
            0x2c => "idr3",
            0x34 => "odr2",
            0x38 => "odr3",
            0x40 => "str2",
            0x44 => "str3",
            0x98 => "hicr9_uart_route",
            0x9c => "hicra_uart_route",
            0xa0 => "lhcr0",
            0x100 => "hicrb",
            0x110 => "ladr4",
            0x114 => "idr4",
            0x118 => "odr4",
            0x11c => "str4",
            _ => return None,
        };
        Some(name.into())
    }

    fn reset(&mut self) {
        self.regs.fill(0);
        self.sync_ilpc2ahb();
        // Live MJ11 UART routing & LHCR0 defaults from sp4r2 capture.
        self.regs[0x98 / 4] = 0x0000_0a30;
        self.regs[0xa0 / 4] = 0x4040_ff00;
        if let Some(k) = &mut self.kcs2 {
            k.reset();
        }
        if let Some(k) = &mut self.kcs3 {
            k.reset();
        }
        if let Some(k) = &mut self.kcs4 {
            k.reset();
        }
    }
}
