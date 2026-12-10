//! Strict OHCI (USB 1.1) host controller model (AMD FCH / generic PCI).

use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaViolation, Ram, Width};
use femu_pci::{Function, Identity};

use crate::bus::{SetupPacket, TransferResult, UsbBus, UsbSpeed};

/// OHCI MMIO BAR0 window size (4 KiB).
pub const OHCI_MMIO_LEN: u64 = 0x1000;

/// Strict OHCI host controller attached to a [`UsbBus`].
pub struct OhciController {
    pub pci: Function,
    pub bus: UsbBus,
    clock: Clock,
    dma: DmaBus,
    num_ports: u8,

    control: u32,
    cmd_status: u32,
    int_status: u32,
    int_enable: u32,
    hcca: u32,
    ctrl_head_ed: u32,
    bulk_head_ed: u32,
    fm_interval: u32,
    fm_number: u32,
    pending_setup: Option<(u8, u8, SetupPacket)>,
}

impl OhciController {
    pub fn new(identity: Identity, num_ports: u8, clock: Clock) -> Self {
        assert!((1..=15).contains(&num_ports));
        let mut pci = Function::new(identity);
        pci.header.set_mmio_bar(0, OHCI_MMIO_LEN as u32);
        Self {
            pci,
            bus: UsbBus::new(usize::from(num_ports), true),
            clock,
            dma: DmaBus::new(DmaConfig::BIT32),
            num_ports,
            control: 0,
            cmd_status: 0,
            int_status: 0,
            int_enable: 0,
            hcca: 0,
            ctrl_head_ed: 0,
            bulk_head_ed: 0,
            fm_interval: 0x0000_2edf,
            fm_number: 0,
            pending_setup: None,
        }
    }

    pub fn amd_fch(num_ports: u8, clock: Clock) -> Self {
        Self::new(
            Identity {
                vendor: 0x1022,
                device: 0x7807,
                revision: 0x11,
                class: 0x0c_03_10,
                header_type: 0,
            },
            num_ports,
            clock,
        )
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    pub fn take_violations(&mut self) -> Vec<DmaViolation> {
        self.dma.take_violations()
    }

    pub fn check_quiesced(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        let hcfs = (self.control >> 6) & 3;
        if hcfs == 2 {
            errs.push("OHCI HcControl.HCFS is still Operational after handoff".into());
        }
        if self.int_enable & 0x8000_0000 != 0 {
            errs.push(format!(
                "OHCI HcInterruptEnable={:#x} still has MIE set after handoff",
                self.int_enable
            ));
        }
        for v in self.dma.violations() {
            errs.push(format!("OHCI {v}"));
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.bus.next_event_ns()
    }

    fn read_port(&self, index: usize) -> u32 {
        let Some(port) = self.bus.ports.get(index) else {
            return 0;
        };
        let mut val = 0u32;
        if port.connected() {
            val |= 1 << 0; // CCS
            if let Some(dev) = port.device.as_ref()
                && dev.speed() == UsbSpeed::Low
            {
                val |= 1 << 9; // LSDA
            }
        }
        if port.enabled {
            val |= 1 << 1; // PES
        }
        if port.resetting {
            val |= 1 << 4; // PRS
        }
        if port.powered {
            val |= 1 << 8; // PPS
        }
        if port.connect_change {
            val |= 1 << 16; // CSC
        }
        if port.enable_change {
            val |= 1 << 17; // PESC
        }
        if port.reset_change {
            val |= 1 << 20; // PRSC
        }
        val
    }

    fn write_port(&mut self, index: usize, val: u32) {
        let Some(port) = self.bus.ports.get_mut(index) else {
            return;
        };
        if val & (1 << 0) != 0 {
            port.enabled = false; // ClearPortEnable
        }
        if val & (1 << 1) != 0 && port.connected() {
            port.enabled = true; // SetPortEnable
        }
        if val & (1 << 4) != 0 {
            port.finish_reset(); // SetPortReset
        }
        if val & (1 << 8) != 0 {
            port.set_power(true); // SetPortPower
        }
        if val & (1 << 9) != 0 {
            port.set_power(false); // ClearPortPower
        }
        if val & (1 << 16) != 0 {
            port.connect_change = false;
        }
        if val & (1 << 17) != 0 {
            port.enable_change = false;
        }
        if val & (1 << 20) != 0 {
            port.reset_change = false;
        }
    }

    fn hc_reset(&mut self) {
        self.control = 0;
        self.cmd_status = 0;
        self.int_status = 0;
        self.int_enable = 0;
        self.hcca = 0;
        self.ctrl_head_ed = 0;
        self.bulk_head_ed = 0;
        self.fm_number = 0;
        self.pending_setup = None;
        for port in &mut self.bus.ports {
            port.enabled = false;
            port.resetting = false;
            port.connect_change = port.connected();
        }
    }

    /// Processes active Control, Bulk, and Periodic ED lists when Operational.
    pub fn process(&mut self, ram: &mut Ram) {
        self.bus.tick(self.clock.now());
        if ((self.control >> 6) & 3) != 2 {
            return; // Not Operational
        }
        self.fm_number = self.fm_number.wrapping_add(1) & 0xffff;
        if self.hcca != 0 {
            self.dma
                .write_u32(ram, "ohci_hcca_fn", u64::from(self.hcca) + 0x80, 4, self.fm_number);
        }

        if self.control & (1 << 4) != 0 && self.ctrl_head_ed != 0 {
            self.process_ed_list(ram, u64::from(self.ctrl_head_ed));
        }
        if self.control & (1 << 5) != 0 && self.bulk_head_ed != 0 {
            self.process_ed_list(ram, u64::from(self.bulk_head_ed));
        }
        if self.control & (1 << 2) != 0 && self.hcca != 0 {
            let slot = u64::from(self.fm_number & 31);
            if let Some(head) = self.dma.read_u32(ram, "ohci_hcca_int", u64::from(self.hcca) + slot * 4, 4)
                && head != 0
            {
                self.process_ed_list(ram, u64::from(head));
            }
        }
    }

    fn process_ed_list(&mut self, ram: &mut Ram, mut ed_addr: u64) {
        for _ in 0..32 {
            if ed_addr == 0 {
                break;
            }
            let Some(flags) = self.dma.read_u32(ram, "ohci_ed_flags", ed_addr, 16) else {
                break;
            };
            let Some(tail_p) = self.dma.read_u32(ram, "ohci_ed_tail", ed_addr + 4, 4) else {
                break;
            };
            let Some(mut head_p) = self.dma.read_u32(ram, "ohci_ed_head", ed_addr + 8, 4) else {
                break;
            };
            let Some(next_ed) = self.dma.read_u32(ram, "ohci_ed_next", ed_addr + 12, 4) else {
                break;
            };

            let skip = flags & (1 << 14) != 0;
            let halted = head_p & 1 != 0;
            if !skip && !halted {
                let dev_addr = (flags & 0x7f) as u8;
                let endpoint = ((flags >> 7) & 0x0f) as u8;
                let ed_dir = (flags >> 11) & 3;
                let tail = tail_p & !0xf;

                for _ in 0..32 {
                    let td_addr = u64::from(head_p & !0xf);
                    if (head_p & !0xf) == tail || td_addr == 0 {
                        break;
                    }
                    let Some((next_td, halt)) =
                        self.execute_td(ram, td_addr, dev_addr, endpoint, ed_dir)
                    else {
                        break; // NAK
                    };
                    head_p = (next_td & !0xf) | (head_p & 2) | u32::from(halt);
                    self.dma.write_u32(ram, "ohci_ed_head_wb", ed_addr + 8, 4, head_p);
                    if halt {
                        break;
                    }
                }
            }
            ed_addr = u64::from(next_ed & !0xf);
        }
    }

    fn execute_td(
        &mut self,
        ram: &mut Ram,
        td_addr: u64,
        dev_addr: u8,
        endpoint: u8,
        ed_dir: u32,
    ) -> Option<(u32, bool)> {
        let ctrl = self.dma.read_u32(ram, "ohci_td_ctrl", td_addr, 16)?;
        let cbp = self.dma.read_u32(ram, "ohci_td_cbp", td_addr + 4, 4)?;
        let next_td = self.dma.read_u32(ram, "ohci_td_next", td_addr + 8, 4)?;
        let be = self.dma.read_u32(ram, "ohci_td_be", td_addr + 12, 4)?;

        let dp = if ed_dir == 1 || ed_dir == 2 {
            ed_dir
        } else {
            (ctrl >> 19) & 3 // 0=SETUP, 1=OUT, 2=IN
        };
        let len = if cbp == 0 {
            0
        } else {
            (be.wrapping_sub(cbp)).wrapping_add(1) as usize
        };

        let result = self.dispatch_td(ram, dev_addr, endpoint, dp, len, u64::from(cbp));
        match result {
            TransferResult::Nak => None,
            TransferResult::Ack => {
                let new_ctrl = ctrl & 0x0fff_ffff; // CC = 0 (NoError)
                self.dma.write_u32(ram, "ohci_td_wb", td_addr, 4, new_ctrl);
                self.dma.write_u32(ram, "ohci_td_cbp_wb", td_addr + 4, 4, 0);
                Some((next_td, false))
            }
            TransferResult::Data(data) => {
                let copied = data.len().min(len);
                if copied > 0 {
                    self.dma
                        .write_bytes(ram, "ohci_td_in", u64::from(cbp), 1, &data[..copied]);
                }
                let new_cbp = if copied == len {
                    0
                } else {
                    cbp.wrapping_add(copied as u32)
                };
                let new_ctrl = ctrl & 0x0fff_ffff;
                self.dma.write_u32(ram, "ohci_td_wb", td_addr, 4, new_ctrl);
                self.dma.write_u32(ram, "ohci_td_cbp_wb", td_addr + 4, 4, new_cbp);
                Some((next_td, false))
            }
            TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                let cc: u32 = match result {
                    TransferResult::Stall => 4,
                    TransferResult::Babble => 8,
                    _ => 5,
                };
                let new_ctrl = (ctrl & 0x0fff_ffff) | (cc << 28);
                self.dma.write_u32(ram, "ohci_td_err", td_addr, 4, new_ctrl);
                Some((next_td, true))
            }
        }
    }

    fn dispatch_td(
        &mut self,
        ram: &mut Ram,
        dev_addr: u8,
        endpoint: u8,
        dp: u32,
        len: usize,
        cbp: u64,
    ) -> TransferResult {
        if endpoint == 0 {
            match dp {
                0 => {
                    let mut raw = [0u8; 8];
                    self.dma.read_bytes(ram, "ohci_setup", cbp, 1, &mut raw);
                    let Some(setup) = SetupPacket::from_bytes(&raw) else {
                        return TransferResult::TransactionError;
                    };
                    self.pending_setup = Some((dev_addr, endpoint, setup));
                    TransferResult::Ack
                }
                2 => {
                    let Some((s_addr, s_ep, setup)) = self.pending_setup else {
                        return TransferResult::TransactionError;
                    };
                    if s_addr != dev_addr || s_ep != endpoint {
                        return TransferResult::TransactionError;
                    }
                    if len == 0 && !setup.is_in() {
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
                1 => {
                    let Some((s_addr, s_ep, setup)) = self.pending_setup else {
                        return TransferResult::TransactionError;
                    };
                    if s_addr != dev_addr || s_ep != endpoint {
                        return TransferResult::TransactionError;
                    }
                    if len == 0 && setup.is_in() {
                        self.pending_setup = None;
                        return TransferResult::Ack;
                    }
                    let mut out = vec![0u8; len];
                    self.dma.read_bytes(ram, "ohci_ep0_out", cbp, 1, &mut out);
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
            match dp {
                2 => {
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    dev.transfer_in(endpoint, len)
                }
                1 => {
                    let mut out = vec![0u8; len];
                    self.dma.read_bytes(ram, "ohci_out", cbp, 1, &mut out);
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

impl Device for OhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let val: u32 = match offset & !3 {
            0x00 => 0x10, // OHCI 1.0
            0x04 => self.control,
            0x08 => self.cmd_status,
            0x0c => self.int_status,
            0x10 | 0x14 => self.int_enable,
            0x18 => self.hcca,
            0x20 => self.ctrl_head_ed,
            0x28 => self.bulk_head_ed,
            0x34 => self.fm_interval,
            0x3c => self.fm_number,
            0x48 => u32::from(self.num_ports) | (0x02 << 24), // HcRhDescriptorA
            0x4c => 0,
            0x50 => 0,
            off if (0x54..0x54 + u64::from(self.num_ports) * 4).contains(&off) => {
                self.read_port(((off - 0x54) / 4) as usize)
            }
            _ => 0,
        };
        u64::from(val) & width.mask()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let val = value as u32;
        match offset & !3 {
            0x04 => self.control = val,
            0x08 => {
                if val & 1 != 0 {
                    self.hc_reset();
                } else {
                    self.cmd_status = val & !1;
                }
            }
            0x0c => self.int_status &= !val,
            0x10 => self.int_enable |= val,
            0x14 => self.int_enable &= !val,
            0x18 => self.hcca = val & !0xff,
            0x20 => self.ctrl_head_ed = val & !0xf,
            0x28 => self.bulk_head_ed = val & !0xf,
            0x34 => self.fm_interval = val,
            0x50 => {
                if val & (1 << 16) != 0 {
                    for port in &mut self.bus.ports {
                        port.set_power(true);
                    }
                }
            }
            off if (0x54..0x54 + u64::from(self.num_ports) * 4).contains(&off) => {
                self.write_port(((off - 0x54) / 4) as usize, val);
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.hc_reset();
    }
}
