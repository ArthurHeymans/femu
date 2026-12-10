//! Strict UHCI (USB 1.1) host controller model with I/O BAR4 and handoff checks.

use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaViolation, Ram, Width};
use femu_pci::{Function, Identity};

use crate::bus::{SetupPacket, TransferResult, UsbBus, UsbSpeed};

/// UHCI I/O BAR4 window size (32 bytes).
pub const UHCI_IO_LEN: u32 = 32;

/// Strict UHCI host controller attached to a [`UsbBus`].
pub struct UhciController {
    pub pci: Function,
    pub bus: UsbBus,
    clock: Clock,
    dma: DmaBus,

    usbcmd: u16,
    usbsts_w1c: u16,
    usbintr: u16,
    frnum: u16,
    frbaseadd: u32,
    sofmod: u8,
    port_reset_written: [bool; 2],
    pending_setup: Option<(u8, u8, SetupPacket)>,
}

impl UhciController {
    pub fn new(identity: Identity, clock: Clock) -> Self {
        let mut pci = Function::new(identity);
        pci.header.set_io_bar(4, UHCI_IO_LEN);
        // Intel ICH USBLEGSUP at 0xC0: PIRQ enable (0x2000) set at reset like real BIOS handoff.
        pci.write(0xc0, Width::B2, 0x2000);
        Self {
            pci,
            bus: UsbBus::new(2, true),
            clock,
            dma: DmaBus::new(DmaConfig::BIT32),
            usbcmd: 0,
            usbsts_w1c: 0,
            usbintr: 0,
            frnum: 0,
            frbaseadd: 0,
            sofmod: 0x40,
            port_reset_written: [false; 2],
            pending_setup: None,
        }
    }

    pub fn intel_ich9(clock: Clock) -> Self {
        Self::new(
            Identity {
                vendor: 0x8086,
                device: 0x2934,
                revision: 0x03,
                class: 0x0c_03_00,
                header_type: 0,
            },
            clock,
        )
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    pub fn take_violations(&mut self) -> Vec<DmaViolation> {
        self.dma.take_violations()
    }

    pub fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.usbcmd & 1 != 0 {
            errs.push("UHCI USBCMD.RS is still set after handoff".into());
        }
        if self.usbintr & 0x0f != 0 {
            errs.push(format!(
                "UHCI USBINTR={:#x} still has enabled interrupts after handoff",
                self.usbintr
            ));
        }
        if self.usbsts_w1c & 0x1f != 0 {
            errs.push(format!(
                "UHCI USBSTS={:#x} still has latched status bits after handoff",
                self.usbsts_w1c
            ));
        }
        let legsup = self.pci.read(0xc0, Width::B2) as u16;
        if legsup & 0x2000 != 0 {
            errs.push(format!(
                "UHCI USBLEGSUP={legsup:#x} still has PIRQ enabled after handoff"
            ));
        }
        for v in self.dma.violations() {
            errs.push(format!("UHCI {v}"));
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.bus.next_event_ns()
    }

    fn read_portsc(&self, index: usize) -> u16 {
        let port = &self.bus.ports[index];
        let mut val: u16 = 0x0080; // Bit 7 always 1 per UHCI spec
        if port.connected() {
            val |= 1 << 0; // CCS
            if let Some(dev) = port.device.as_ref()
                && dev.speed() == UsbSpeed::Low
            {
                val |= 1 << 8; // LSDA
            }
        }
        if port.connect_change {
            val |= 1 << 1; // CSC
        }
        if port.enabled {
            val |= 1 << 2; // PED
        }
        if port.enable_change {
            val |= 1 << 3; // PEDC
        }
        if port.resetting {
            val |= 1 << 9; // PR
        }
        val
    }

    fn write_portsc(&mut self, index: usize, val: u16) {
        let port = &mut self.bus.ports[index];
        if val & (1 << 1) != 0 {
            port.connect_change = false;
        }
        if val & (1 << 3) != 0 {
            port.enable_change = false;
        }
        let pr = val & (1 << 9) != 0;
        if pr {
            port.resetting = true;
            port.enabled = false;
            self.port_reset_written[index] = true;
        } else if self.port_reset_written[index] {
            self.port_reset_written[index] = false;
            port.resetting = false;
            if let Some(dev) = port.device.as_mut() {
                dev.reset();
            }
        }
        if !port.resetting {
            port.enabled = (val & (1 << 2) != 0) && port.connected();
        }
    }

    fn hcreset(&mut self) {
        self.usbcmd = 0;
        self.usbsts_w1c = 0;
        self.usbintr = 0;
        self.frnum = 0;
        self.frbaseadd = 0;
        self.sofmod = 0x40;
        self.port_reset_written = [false; 2];
        self.pending_setup = None;
        for port in &mut self.bus.ports {
            port.enabled = false;
            port.resetting = false;
            port.connect_change = port.connected();
        }
    }

    /// Processes the active UHCI frame list entry.
    pub fn process(&mut self, ram: &mut Ram) {
        self.bus.tick(self.clock.now());
        if self.usbcmd & 1 == 0 || self.frbaseadd == 0 {
            return;
        }
        let frame = u64::from(self.frnum & 0x3ff);
        self.frnum = (self.frnum + 1) & 0x7ff;
        let Some(mut link) =
            self.dma
                .read_u32(ram, "uhci_fl", u64::from(self.frbaseadd & !0xfff) + frame * 4, 4)
        else {
            return;
        };

        for _ in 0..64 {
            if link & 1 != 0 {
                break;
            }
            let addr = u64::from(link & !0xf);
            if link & 2 != 0 {
                // Queue Head
                let Some(hlink) = self.dma.read_u32(ram, "uhci_qh_h", addr, 16) else {
                    break;
                };
                let Some(mut elink) = self.dma.read_u32(ram, "uhci_qh_e", addr + 4, 4) else {
                    break;
                };
                for _ in 0..32 {
                    if elink & 1 != 0 || elink & 2 != 0 {
                        break;
                    }
                    let td_addr = u64::from(elink & !0xf);
                    let Some(next_td) = self.execute_td(ram, td_addr) else {
                        break;
                    };
                    elink = next_td;
                    self.dma.write_u32(ram, "uhci_qh_e_wb", addr + 4, 4, elink);
                }
                link = hlink;
            } else {
                // Standalone Transfer Descriptor
                let Some(next_td) = self.execute_td(ram, addr) else {
                    break;
                };
                link = next_td;
            }
        }
    }

    fn execute_td(&mut self, ram: &mut Ram, td_addr: u64) -> Option<u32> {
        let link = self.dma.read_u32(ram, "uhci_td_link", td_addr, 16)?;
        let ctrl_sts = self.dma.read_u32(ram, "uhci_td_cs", td_addr + 4, 4)?;
        let token = self.dma.read_u32(ram, "uhci_td_tok", td_addr + 8, 4)?;
        let buf = self.dma.read_u32(ram, "uhci_td_buf", td_addr + 12, 4)?;

        if ctrl_sts & (1 << 23) == 0 {
            return None; // Not active
        }

        let pid = (token & 0xff) as u8; // 0x2d=SETUP, 0x69=IN, 0xe1=OUT
        let dev_addr = ((token >> 8) & 0x7f) as u8;
        let endpoint = ((token >> 15) & 0x0f) as u8;
        let max_len_raw = (token >> 21) & 0x7ff;
        let max_len = if max_len_raw == 0x7ff {
            0
        } else {
            (max_len_raw + 1) as usize
        };

        let result = self.dispatch_td(ram, dev_addr, endpoint, pid, max_len, u64::from(buf));
        match result {
            TransferResult::Nak => None,
            TransferResult::Ack => {
                let act_len = if max_len == 0 {
                    0x7ff
                } else {
                    (max_len - 1) as u32
                };
                let new_cs = (ctrl_sts & !(0xff << 16) & !0x7ff) | act_len;
                self.dma.write_u32(ram, "uhci_td_wb", td_addr + 4, 4, new_cs);
                if ctrl_sts & (1 << 24) != 0 {
                    self.usbsts_w1c |= 1;
                }
                Some(link)
            }
            TransferResult::Data(data) => {
                let copied = data.len().min(max_len);
                if copied > 0 {
                    self.dma
                        .write_bytes(ram, "uhci_td_in", u64::from(buf), 1, &data[..copied]);
                }
                let act_len = if copied == 0 {
                    0x7ff
                } else {
                    (copied - 1) as u32
                };
                let new_cs = (ctrl_sts & !(0xff << 16) & !0x7ff) | act_len;
                self.dma.write_u32(ram, "uhci_td_wb", td_addr + 4, 4, new_cs);
                if ctrl_sts & (1 << 24) != 0 {
                    self.usbsts_w1c |= 1;
                }
                Some(link)
            }
            TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                let err = match result {
                    TransferResult::Stall => 1 << 22,
                    TransferResult::Babble => (1 << 22) | (1 << 20),
                    _ => (1 << 22) | (1 << 18),
                };
                let new_cs = (ctrl_sts & !(1 << 23)) | err;
                self.dma.write_u32(ram, "uhci_td_err", td_addr + 4, 4, new_cs);
                self.usbsts_w1c |= 2;
                None
            }
        }
    }

    fn dispatch_td(
        &mut self,
        ram: &mut Ram,
        dev_addr: u8,
        endpoint: u8,
        pid: u8,
        max_len: usize,
        buf: u64,
    ) -> TransferResult {
        if endpoint == 0 {
            match pid {
                0x2d => {
                    let mut raw = [0u8; 8];
                    self.dma.read_bytes(ram, "uhci_setup", buf, 1, &mut raw);
                    let Some(setup) = SetupPacket::from_bytes(&raw) else {
                        return TransferResult::TransactionError;
                    };
                    self.pending_setup = Some((dev_addr, endpoint, setup));
                    TransferResult::Ack
                }
                0x69 => {
                    let Some((s_addr, s_ep, setup)) = self.pending_setup else {
                        return TransferResult::TransactionError;
                    };
                    if s_addr != dev_addr || s_ep != endpoint {
                        return TransferResult::TransactionError;
                    }
                    if max_len == 0 && !setup.is_in() {
                        self.pending_setup = None;
                        let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                            return TransferResult::TransactionError;
                        };
                        return match dev.control(setup, &[]) {
                            TransferResult::Ack | TransferResult::Data(_) => {
                                TransferResult::Data(Vec::new())
                            }
                            other => other,
                        };
                    }
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    dev.control(setup, &[])
                }
                0xe1 => {
                    let Some((s_addr, s_ep, setup)) = self.pending_setup else {
                        return TransferResult::TransactionError;
                    };
                    if s_addr != dev_addr || s_ep != endpoint {
                        return TransferResult::TransactionError;
                    }
                    if max_len == 0 && setup.is_in() {
                        self.pending_setup = None;
                        return TransferResult::Ack;
                    }
                    let mut out = vec![0u8; max_len];
                    self.dma.read_bytes(ram, "uhci_ep0_out", buf, 1, &mut out);
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    let res = dev.control(setup, &out);
                    self.pending_setup = None;
                    res
                }
                _ => TransferResult::TransactionError,
            }
        } else {
            match pid {
                0x69 => {
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    dev.transfer_in(endpoint, max_len)
                }
                0xe1 => {
                    let mut out = vec![0u8; max_len];
                    self.dma.read_bytes(ram, "uhci_out", buf, 1, &mut out);
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    dev.transfer_out(endpoint, &out)
                }
                _ => TransferResult::TransactionError,
            }
        }
    }
}

impl Device for UhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let val: u32 = match offset {
            0x00 => u32::from(self.usbcmd),
            0x02 => u32::from((self.usbsts_w1c & 0x1f) | (u16::from(self.usbcmd & 1 == 0) << 5)),
            0x04 => u32::from(self.usbintr),
            0x06 => u32::from(self.frnum),
            0x08 => self.frbaseadd,
            0x0c => u32::from(self.sofmod),
            0x10 => u32::from(self.read_portsc(0)),
            0x12 => u32::from(self.read_portsc(1)),
            _ => 0,
        };
        u64::from(val) & width.mask()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match offset {
            0x00 => {
                let v = value as u16;
                if v & 0x06 != 0 {
                    self.hcreset();
                } else {
                    self.usbcmd = v;
                }
            }
            0x02 => self.usbsts_w1c &= !((value as u16) & 0x1f),
            0x04 => self.usbintr = (value as u16) & 0x0f,
            0x06 => self.frnum = (value as u16) & 0x7ff,
            0x08 => self.frbaseadd = (value as u32) & !0xfff,
            0x0c => self.sofmod = value as u8,
            0x10 => self.write_portsc(0, value as u16),
            0x12 => self.write_portsc(1, value as u16),
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.hcreset();
    }
}
