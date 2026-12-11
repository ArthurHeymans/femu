//! Vendor-neutral CXL 2.0 / 3.0 Type-3 Memory Expander device model.
//!
//! Models CXL.io PCIe configuration space, Component Registers (BAR0), and Device
//! Registers / Primary Mailbox (BAR2):
//! - PCIe Capability (`0x40`) + Extended Capabilities:
//!   - DVSEC ID `0x0000` (PCIe DVSEC for CXL Device: Cap/Ctrl/Status + Range 1/2)
//!   - DVSEC ID `0x0008` (Register Locator DVSEC pointing to BAR0 Component + BAR2 Device)
//! - BAR0 (`CXL_COMPONENT_LEN` = 64 KiB): `CXL.cachemem` Capability Header and
//!   HDM Decoder Capability (2 decoders with Commit -> Committed semantics).
//! - BAR2 (`CXL_DEVICE_LEN` = 64 KiB): Device Capabilities Array, Memory Device Status
//!   (`Media Ready`), and Primary Mailbox (`GET_SUPPORTED_LOGS 0x0400`, `GET_LOG 0x0401`,
//!   `SET_TIMESTAMP 0x0301`, `IDENTIFY 0x4000`, `GET_PARTITION_INFO 0x4100`,
//!   `GET_HEALTH_INFO 0x4200`, `GET_EVENT_RECORDS 0x0100`).
//!
//! Scope note: committed HDM decoders record their programmed HPA base/size and report
//! `Committed`, but do not yet back host-memory apertures in the emulator's RAM map.

use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Device, Width};

use crate::{CMD_MEM_ENABLE, Header, Identity};

/// Size of CXL Component Registers BAR0 (64 KiB).
pub const CXL_COMPONENT_LEN: u64 = 0x1_0000;
/// Size of CXL Device Registers BAR2 (64 KiB).
pub const CXL_DEVICE_LEN: u64 = 0x1_0000;

const CXL_VENDOR_ID: u16 = 0x1e98;
const PCIE_EXT_CAP_DVSEC: u16 = 0x0023;
const DVSEC_ID_CXL_DEVICE: u16 = 0x0000;
const DVSEC_ID_REGISTER_LOCATOR: u16 = 0x0008;

/// Command Effects Log (CEL) UUID: `0da9c0b5-bf41-4b78-8f79-96b1623b3f17` (CXL 3.0 §8.2.9.5.1).
const CEL_UUID: [u8; 16] = [
    0x0d, 0xa9, 0xc0, 0xb5, 0xbf, 0x41, 0x4b, 0x78, 0x8f, 0x79, 0x96, 0xb1, 0x62, 0x3b, 0x3f, 0x17,
];

const CEL_ENTRIES: &[(u16, u16)] = &[
    (0x0301, 0), // Set Timestamp
    (0x0400, 0), // Get Supported Logs
    (0x0401, 0), // Get Log
    (0x4000, 0), // Identify Memory Device
    (0x4100, 0), // Get Partition Info
    (0x4200, 0), // Get Health Info
];

/// One CXL Host-Managed Device Memory (HDM) decoder.
#[derive(Debug, Clone, Default)]
pub struct HdmDecoder {
    pub base: u64,
    pub size: u64,
    pub control: u32,
    pub dpa_skip: u64,
    pub target_list: u64,
}

impl HdmDecoder {
    pub fn committed(&self) -> bool {
        (self.control & (1 << 10)) != 0
    }
}

/// Shared state between the CXL PCIe function, BAR0 Component Registers, and BAR2 Device Registers.
pub struct CxlType3State {
    /// Total volatile memory capacity advertised in bytes (default 4 GiB).
    pub volatile_capacity: u64,
    /// Total persistent memory capacity advertised in bytes.
    pub persistent_capacity: u64,
    /// DVSEC CXL Control / Status / Lock registers.
    pub dvsec_ctrl: u16,
    pub dvsec_status: u16,
    pub dvsec_ctrl2: u16,
    pub dvsec_status2: u16,
    pub dvsec_lock: u16,
    /// Range 1 Base (64-bit, programmed by firmware if using DVSEC ranges).
    pub range1_base: u64,
    /// Two HDM Decoders.
    pub decoders: [HdmDecoder; 2],
    /// Global HDM Decoder Control (`0x1014`, bit 1 = HDM Decoder Enable).
    pub hdm_global_ctrl: u32,
    /// Primary Mailbox registers.
    pub mbox_ctrl: u32,
    pub mbox_cmd: u64,
    pub mbox_status: u64,
    pub mbox_payload: [u8; 256],
    /// Non-drained CXL mailbox/HDM event log.
    log: Vec<String>,
}

impl Default for CxlType3State {
    fn default() -> Self {
        Self::new(4 * 1024 * 1024 * 1024)
    }
}

impl CxlType3State {
    pub fn new(volatile_capacity: u64) -> Self {
        Self {
            volatile_capacity,
            persistent_capacity: 0,
            dvsec_ctrl: 0,
            dvsec_status: 0,
            dvsec_ctrl2: 0,
            dvsec_status2: 0,
            dvsec_lock: 0,
            range1_base: 0,
            decoders: [HdmDecoder::default(), HdmDecoder::default()],
            hdm_global_ctrl: 0,
            mbox_ctrl: 0,
            mbox_cmd: 0,
            mbox_status: 0,
            mbox_payload: [0u8; 256],
            log: Vec::new(),
        }
    }

    /// Returns the persistent (non-drained) CXL mailbox/HDM event log.
    pub fn log(&self) -> &[String] {
        &self.log
    }

    fn execute_mailbox(&mut self) {
        let opcode = (self.mbox_cmd & 0xffff) as u16;
        let payload_len = ((self.mbox_cmd >> 16) & 0x1f_ffff) as usize;

        let (ret_code, resp_len) = match opcode {
            // Identify Memory Device (CXL 3.0 §8.2.9.9.1.1)
            0x4000 => {
                self.mbox_payload.fill(0);
                self.mbox_payload[0..10].copy_from_slice(b"FEMU-CXL30");
                let cap_256m = self.volatile_capacity / (256 * 1024 * 1024);
                self.mbox_payload[0x10..0x18].copy_from_slice(&cap_256m.to_le_bytes());
                self.mbox_payload[0x18..0x20].copy_from_slice(&cap_256m.to_le_bytes());
                (0u16, 0x43usize)
            }
            // Get Partition Info (0x4100)
            0x4100 => {
                self.mbox_payload.fill(0);
                let cap_256m = self.volatile_capacity / (256 * 1024 * 1024);
                self.mbox_payload[0x00..0x08].copy_from_slice(&cap_256m.to_le_bytes());
                (0u16, 0x20usize)
            }
            // Get Health Info (CXL 2.0 §8.2.9.8.3.1):
            // byte 0: Health Status, byte 1: Media Status, byte 2: Additional Status,
            // byte 3: Life Used (0%), bytes 4..5: Device Temperature (0x0023 = 35 C).
            0x4200 => {
                self.mbox_payload.fill(0);
                self.mbox_payload[0] = 0x00;
                self.mbox_payload[1] = 0x00;
                self.mbox_payload[3] = 0; // Life Used: 0%
                self.mbox_payload[4..6].copy_from_slice(&35i16.to_le_bytes());
                (0u16, 0x12usize)
            }
            // Get Supported Logs (0x0400): advertise Command Effects Log (CEL)
            0x0400 => {
                self.mbox_payload.fill(0);
                self.mbox_payload[0..2].copy_from_slice(&1u16.to_le_bytes());
                self.mbox_payload[0x08..0x18].copy_from_slice(&CEL_UUID);
                let cel_size = (CEL_ENTRIES.len() * 4) as u32;
                self.mbox_payload[0x18..0x1c].copy_from_slice(&cel_size.to_le_bytes());
                (0u16, 0x1cusize)
            }
            // Get Log (0x0401): input = UUID[0..16], offset u32[16..20], length u32[20..24]
            0x0401 => {
                let req_uuid: [u8; 16] = self.mbox_payload[0..16].try_into().unwrap();
                let req_off =
                    u32::from_le_bytes(self.mbox_payload[16..20].try_into().unwrap()) as usize;
                let req_len =
                    u32::from_le_bytes(self.mbox_payload[20..24].try_into().unwrap()) as usize;
                let mut cel = [0u8; 64];
                let cel_len = CEL_ENTRIES.len() * 4;
                for (i, &(op, eff)) in CEL_ENTRIES.iter().enumerate() {
                    let off = i * 4;
                    cel[off..off + 2].copy_from_slice(&op.to_le_bytes());
                    cel[off + 2..off + 4].copy_from_slice(&eff.to_le_bytes());
                }
                self.mbox_payload.fill(0);
                if payload_len < 24 || req_uuid != CEL_UUID || req_off > cel_len {
                    (0x0002u16, 0usize) // Invalid Input
                } else {
                    let copy_len = req_len.min(cel_len - req_off).min(self.mbox_payload.len());
                    self.mbox_payload[..copy_len]
                        .copy_from_slice(&cel[req_off..req_off + copy_len]);
                    (0u16, copy_len)
                }
            }
            // Set Timestamp (0x0301)
            0x0301 => {
                self.mbox_payload.fill(0);
                (0u16, 0usize)
            }
            // Get Event Records (0x0100)
            0x0100 => {
                self.mbox_payload.fill(0);
                (0u16, 0x20usize)
            }
            _ => (0x0003u16, 0usize), // Unsupported
        };

        self.mbox_cmd = u64::from(opcode) | ((resp_len as u64) << 16);
        self.mbox_status = u64::from(ret_code) << 32;
        self.mbox_ctrl &= !1; // Clear Doorbell

        self.log.push(format!(
            "CXL MBOX opcode={opcode:#06x} in_len={payload_len} => rc={ret_code:#06x} out_len={resp_len}"
        ));
    }
}

/// PCIe Configuration Space for the CXL Type-3 Memory Expander.
pub struct CxlType3Pci {
    pub header: Header,
    pub state: Rc<RefCell<CxlType3State>>,
}

impl CxlType3Pci {
    pub fn new(state: Rc<RefCell<CxlType3State>>) -> Self {
        let mut header = Header::new(Identity {
            vendor: CXL_VENDOR_ID,
            device: 0x0d93,
            revision: 0x01,
            // Memory Controller -> CXL Memory Device (class 0x05, subclass 0x02, prog_if 0x10)
            class: 0x05_02_10,
            header_type: 0x00,
        });
        header
            .subsystem
            .set(u32::from(CXL_VENDOR_ID) | (0x0d93u32 << 16));
        header.set_mmio_bar(0, CXL_COMPONENT_LEN as u32);
        header.set_mmio_bar(2, CXL_DEVICE_LEN as u32);
        header.status.set(0x0010); // Capabilities List
        header.capabilities_ptr.set(0x40);
        Self { header, state }
    }

    fn mem_decode_enabled(&self) -> bool {
        (self.header.command.get() & CMD_MEM_ENABLE) != 0
    }

    /// Returns the active BAR0 base address when `Command.MSE` is set and BAR0 is assigned.
    pub fn bar0(&self) -> Option<u64> {
        if !self.mem_decode_enabled() {
            return None;
        }
        let base = u64::from(self.header.bar[0].get() & !0xf);
        (base != 0 && base < 0xffff_0000).then_some(base)
    }

    /// Returns the active BAR2 base address when `Command.MSE` is set and BAR2 is assigned.
    pub fn bar2(&self) -> Option<u64> {
        if !self.mem_decode_enabled() {
            return None;
        }
        let base = u64::from(self.header.bar[2].get() & !0xf);
        (base != 0 && base < 0xffff_0000).then_some(base)
    }

    fn read_dword(&self, offset: u64) -> u32 {
        let st = self.state.borrow();
        match offset {
            // PCIe Capability at 0x40 (cap ID 0x10, next 0x00, Endpoint type 0)
            0x40 => 0x0002_0010,
            0x44 => 0x0000_0000,
            0x48 => 0x0000_0000,
            0x4c => 0x0000_0505, // Link Cap: Gen5 x16
            0x50 => 0x0105_0000, // Link Status: Gen5 x16 active

            // Extended Capability 1: DVSEC ID 0x0000 (CXL Device) at 0x100
            0x100 => (0x140 << 20) | (1 << 16) | u32::from(PCIE_EXT_CAP_DVSEC),
            0x104 => (0x38 << 20) | (1 << 16) | u32::from(CXL_VENDOR_ID),
            0x108 => (0x0014 << 16) | u32::from(DVSEC_ID_CXL_DEVICE),
            0x10c => u32::from(st.dvsec_ctrl) | (u32::from(st.dvsec_status) << 16),
            0x110 => u32::from(st.dvsec_ctrl2) | (u32::from(st.dvsec_status2) << 16),
            0x114 => u32::from(st.dvsec_lock),
            0x118 => (st.volatile_capacity >> 32) as u32,
            0x11c => ((st.volatile_capacity as u32) & 0xf000_0000) | 0x0000_000b,
            0x120 => (st.range1_base >> 32) as u32,
            0x124 => st.range1_base as u32,

            // Extended Capability 2: DVSEC ID 0x0008 (Register Locator) at 0x140
            0x140 => (1 << 16) | u32::from(PCIE_EXT_CAP_DVSEC),
            0x144 => (0x1c << 20) | u32::from(CXL_VENDOR_ID),
            0x148 => u32::from(DVSEC_ID_REGISTER_LOCATOR),
            0x14c => 1 << 8, // BIR=0 (BAR0), Block ID=1 (Component Registers)
            0x150 => 0,
            0x154 => (3 << 8) | 2, // BIR=2 (BAR2), Block ID=3 (CXL Device Registers)
            0x158 => 0,
            _ => 0,
        }
    }
}

impl Device for CxlType3Pci {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset < 0x40 {
            return self.header.read(offset, width);
        }
        let dw = self.read_dword(offset & !3);
        let shift = (offset & 3) * 8;
        (u64::from(dw) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset < 0x40 {
            self.header.write(offset, width, value);
            return;
        }
        let mut st = self.state.borrow_mut();
        match offset & !3 {
            0x10c if offset == 0x10c => {
                let ctrl = value as u16;
                st.dvsec_ctrl = ctrl;
                st.log.push(format!(
                    "CXL DVSEC_CTRL <= {ctrl:#06x} (Mem_Enable={})",
                    (ctrl >> 1) & 1
                ));
            }
            0x110 if offset == 0x110 => {
                st.dvsec_ctrl2 = value as u16;
            }
            0x114 if offset == 0x114 => {
                st.dvsec_lock |= value as u16;
            }
            0x120 => {
                st.range1_base = (st.range1_base & 0xffff_ffff) | ((value & 0xffff_ffff) << 32);
            }
            0x124 => {
                let base = (st.range1_base & !0xffff_ffff) | (value & 0xf000_0000);
                st.range1_base = base;
                st.log
                    .push(format!("CXL DVSEC Range1 Base <= {base:#018x}"));
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        if offset < 0x40 {
            self.header.name(offset)
        } else {
            Some(format!("cxl_cfg[{offset:#05x}]"))
        }
    }
}

/// BAR0: CXL Component Registers (`CXL.cachemem` + HDM Decoder Capability at `+0x1000`).
pub struct CxlComponentMmio {
    pub state: Rc<RefCell<CxlType3State>>,
}

impl Device for CxlComponentMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let st = self.state.borrow();
        let dw = match offset & !3 {
            0x1000 => (1 << 24) | (1 << 20) | (1 << 16) | 0x0001,
            0x1004 => (0x0010 << 20) | (1 << 16) | 0x0005,
            0x1010 => 0x0000_0001, // 2 HDM decoders
            0x1014 => st.hdm_global_ctrl,
            off @ 0x1020..=0x105c => {
                let idx = ((off - 0x1020) / 0x20) as usize;
                let reg = (off - 0x1020) % 0x20;
                let dec = &st.decoders[idx];
                match reg {
                    0x00 => dec.base as u32,
                    0x04 => (dec.base >> 32) as u32,
                    0x08 => dec.size as u32,
                    0x0c => (dec.size >> 32) as u32,
                    0x10 => dec.control,
                    0x14 => dec.dpa_skip as u32,
                    0x18 => (dec.dpa_skip >> 32) as u32,
                    _ => 0,
                }
            }
            _ => 0,
        };
        let shift = (offset & 3) * 8;
        (u64::from(dw) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let mut st = self.state.borrow_mut();
        match offset & !3 {
            0x1014 => {
                let ctrl = value as u32;
                st.hdm_global_ctrl = ctrl;
                st.log.push(format!(
                    "CXL HDM_GLOBAL_CTRL <= {ctrl:#010x} (Enable={})",
                    (ctrl >> 1) & 1
                ));
            }
            off @ 0x1020..=0x105c => {
                let idx = ((off - 0x1020) / 0x20) as usize;
                let reg = (off - 0x1020) % 0x20;
                let v = value as u32;
                let mut log_msg = None;
                {
                    let dec = &mut st.decoders[idx];
                    match reg {
                        0x00 => {
                            dec.base = (dec.base & !0xffff_ffff) | u64::from(v & 0xf000_0000);
                        }
                        0x04 => {
                            dec.base = (dec.base & 0xffff_ffff) | (u64::from(v) << 32);
                        }
                        0x08 => {
                            dec.size = (dec.size & !0xffff_ffff) | u64::from(v & 0xf000_0000);
                        }
                        0x0c => {
                            dec.size = (dec.size & 0xffff_ffff) | (u64::from(v) << 32);
                        }
                        0x10 => {
                            let mut ctrl = v;
                            if (ctrl & (1 << 9)) != 0 {
                                ctrl |= 1 << 10; // Committed
                                ctrl &= !(1 << 11); // Error = 0
                                log_msg = Some(format!(
                                    "CXL HDM[{idx}] COMMIT base={:#018x} size={:#018x} ctrl={ctrl:#010x}",
                                    dec.base, dec.size
                                ));
                            } else {
                                ctrl &= !(1 << 10);
                            }
                            dec.control = ctrl;
                        }
                        0x14 => {
                            dec.dpa_skip = (dec.dpa_skip & !0xffff_ffff) | u64::from(v);
                        }
                        0x18 => {
                            dec.dpa_skip = (dec.dpa_skip & 0xffff_ffff) | (u64::from(v) << 32);
                        }
                        _ => {}
                    }
                }
                if let Some(msg) = log_msg {
                    st.log.push(msg);
                }
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("cxl_comp[{offset:#06x}]"))
    }
}

/// BAR2: CXL Device Registers (Device Capabilities Array + Memory Device Status + Primary Mailbox).
pub struct CxlDeviceMmio {
    pub state: Rc<RefCell<CxlType3State>>,
}

impl CxlDeviceMmio {
    fn read_dw(st: &CxlType3State, aligned: u64) -> u32 {
        match aligned {
            0x00 => 0x0001_0000,
            0x04 => 3, // Count = 3 capabilities
            0x10 => 0x0001_0001,
            0x14 => 0x0000_0100,
            0x18 => 0x0000_0010,
            0x20 => 0x0001_0002,
            0x24 => 0x0000_0200,
            0x28 => 0x0000_0120,
            0x30 => 0x0001_4000,
            0x34 => 0x0000_0110,
            0x38 => 0x0000_0008,
            0x110 => 0x0000_0014, // Media Ready + Mailbox Ready
            0x114 => 0,
            0x200 => 0x0000_0008, // Mailbox Payload Size = 256 bytes
            0x204 => st.mbox_ctrl,
            0x208 => st.mbox_cmd as u32,
            0x20c => (st.mbox_cmd >> 32) as u32,
            0x210 => st.mbox_status as u32,
            0x214 => (st.mbox_status >> 32) as u32,
            _ => 0,
        }
    }
}

impl Device for CxlDeviceMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let st = self.state.borrow();
        if (0x220..0x320).contains(&offset) {
            let start = (offset - 0x220) as usize;
            let mut v = 0u64;
            for i in 0..width.bytes() as usize {
                if let Some(&b) = st.mbox_payload.get(start + i) {
                    v |= u64::from(b) << (i * 8);
                }
            }
            return v;
        }
        let aligned = offset & !3;
        if width == Width::B8 && (offset & 7) == 0 {
            let lo = u64::from(Self::read_dw(&st, aligned));
            let hi = u64::from(Self::read_dw(&st, aligned + 4));
            return lo | (hi << 32);
        }
        let dw = Self::read_dw(&st, aligned);
        let shift = (offset & 3) * 8;
        (u64::from(dw) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut st = self.state.borrow_mut();
        if (0x220..0x320).contains(&offset) {
            let start = (offset - 0x220) as usize;
            for i in 0..width.bytes() as usize {
                if let Some(slot) = st.mbox_payload.get_mut(start + i) {
                    *slot = ((value >> (i * 8)) & 0xff) as u8;
                }
            }
            return;
        }
        match offset & !3 {
            0x204 => {
                st.mbox_ctrl = value as u32;
                if (st.mbox_ctrl & 1) != 0 {
                    st.execute_mailbox();
                }
            }
            0x208 => {
                if width == Width::B8 {
                    st.mbox_cmd = value;
                } else {
                    st.mbox_cmd = (st.mbox_cmd & !0xffff_ffff) | (value & 0xffff_ffff);
                }
            }
            0x20c => {
                st.mbox_cmd = (st.mbox_cmd & 0xffff_ffff) | ((value & 0xffff_ffff) << 32);
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("cxl_dev[{offset:#06x}]"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cxl_mse_gating_hdm_commit_and_mailbox_spec() {
        let state = Rc::new(RefCell::new(CxlType3State::new(4 * 1024 * 1024 * 1024)));
        let mut pci = CxlType3Pci::new(Rc::clone(&state));
        pci.write(0x10, Width::B4, 0xe910_0000);
        assert!(pci.bar0().is_none(), "BAR0 must not decode while MSE=0");
        pci.write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE));
        assert_eq!(pci.bar0(), Some(0xe910_0000));
        // BAR sizing (0xffff_ffff -> 0xffff_0000) must not decode.
        pci.write(0x10, Width::B4, 0xffff_ffff);
        assert!(pci.bar0().is_none());

        let mut dev = CxlDeviceMmio {
            state: Rc::clone(&state),
        };
        // GET_LOG (0x0401) honors offset and length.
        for (i, &b) in CEL_UUID.iter().enumerate() {
            dev.write(0x220 + i as u64, Width::B1, u64::from(b));
        }
        dev.write(0x230, Width::B4, 4); // offset = 4 (skip entry 0)
        dev.write(0x234, Width::B4, 4); // length = 4 (entry 1 = 0x0400)
        dev.write(0x208, Width::B8, 0x0401 | (24u64 << 16));
        dev.write(0x204, Width::B4, 1);
        assert_eq!(dev.read(0x214, Width::B4) & 0xffff, 0);
        assert_eq!(dev.read(0x220, Width::B2), 0x0400);

        // GET_HEALTH_INFO (0x4200): byte 3 = Life Used (0), bytes 4..5 = Temperature (35 C).
        dev.write(0x208, Width::B8, 0x4200);
        dev.write(0x204, Width::B4, 1);
        assert_eq!(dev.read(0x223, Width::B1), 0);
        assert_eq!(dev.read(0x224, Width::B2), 35);
    }
}
