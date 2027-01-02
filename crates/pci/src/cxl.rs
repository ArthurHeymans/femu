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
//! - Sparse page-backed CXL.mem storage ([`CxlMemoryMmio`]): committed HDM decoders
//!   (when `HDM_GLOBAL_CTRL.Enable` is set) or DVSEC Range 1 (when `DVSEC_CTRL.Mem_Enable`
//!   is set) resolve host physical addresses (HPAs) to device physical addresses (DPAs)
//!   backed by on-demand 4 KiB pages.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use femu_bus::block::{Read as BlockRead, Write as BlockWrite};
use femu_bus::{Device, Hit, Width};

use crate::{CMD_MEM_ENABLE, Header, Identity, PCI_STATUS_CAP_LIST};

/// Size of CXL Component Registers BAR0 (64 KiB).
pub const CXL_COMPONENT_LEN: u64 = 0x1_0000;
/// Size of CXL Device Registers BAR2 (64 KiB).
pub const CXL_DEVICE_LEN: u64 = 0x1_0000;
/// Size of CXL Host Bridge Component Registers (CHBCR, 64 KiB).
pub const CXL_CHBCR_LEN: u64 = 0x1_0000;

/// CXL DVSEC Control Register bit 2: `Mem_Enable` (CXL 2.0/3.0 §8.1.3.2).
pub const DVSEC_CTRL_MEM_ENABLE: u16 = 1 << 2;
/// HDM Decoder Global Control bit 1: `HDM Decoder Enable` (CXL 2.0/3.0 §8.2.4.19.2).
pub const HDM_GLOBAL_ENABLE: u32 = 1 << 1;
/// HDM Decoder Control bit 8: `Lock On Commit`.
const HDM_CTRL_LOCK_ON_COMMIT: u32 = 1 << 8;
/// HDM Decoder Control bit 9: `Commit`.
const HDM_CTRL_COMMIT: u32 = 1 << 9;
/// HDM Decoder Control bit 10: `Committed`.
const HDM_CTRL_COMMITTED: u32 = 1 << 10;
/// HDM Decoder Control bit 11: `Error Not Committed`.
const HDM_CTRL_ERR: u32 = 1 << 11;

const CXL_VENDOR_ID: u16 = 0x1e98;
const PCIE_EXT_CAP_DVSEC: u16 = 0x0023;
const DVSEC_ID_CXL_DEVICE: u16 = 0x0000;
const DVSEC_ID_REGISTER_LOCATOR: u16 = 0x0008;
/// DVSEC CXL Lock bit 0: `CONFIG_LOCK` locks DVSEC Control and Range registers.
const DVSEC_LOCK_CONFIG: u16 = 1;
const DVSEC_CTRL_OFF: u64 = 0x10c;
const DVSEC_CTRL2_OFF: u64 = 0x110;
const DVSEC_LOCK_OFF: u64 = 0x114;
const DVSEC_RANGE1_BASE_HI_OFF: u64 = 0x120;
const DVSEC_RANGE1_BASE_LO_OFF: u64 = 0x124;

/// CXL `CXL.cachemem` and HDM Decoder Capability offsets (`+0x1000`).
const CXL_CAP_HEADER_OFF: u64 = 0x1000;
const HDM_CAP_HEADER_OFF: u64 = 0x1004;
const HDM_CAP_OFF: u64 = 0x1010;
const HDM_GLOBAL_CTRL_OFF: u64 = 0x1014;
const HDM_DECODER_BASE_OFF: u64 = 0x1020;
const HDM_DECODER_STRIDE: u64 = 0x20;
const HDM_REG_BASE_OFF: u64 = 0x00;
const HDM_REG_SIZE_OFF: u64 = 0x08;
const HDM_REG_CTRL_OFF: u64 = 0x10;
const HDM_REG_EXTRA_OFF: u64 = 0x14;
/// CXL Capability Header: CapID=0x0001, Version=1, CacheMemVersion=1, ArraySize=1.
const CXL_CAP_HEADER_VALUE: u32 = 0x0111_0001;
/// HDM Decoder Capability Header: CapID=0x0005, Version=1, Ptr=0x0010.
const HDM_CAP_HEADER_VALUE: u32 = 0x0101_0005;
/// Endpoint HDM Decoder Capability: 2 decoders (DecoderCount=1).
const HDM_CAP_ENDPOINT: u32 = 0x0000_0001;
/// Host-bridge HDM Decoder Capability: 2 decoders, TargetCount=2 (bits 7:4).
const HDM_CAP_HOST_BRIDGE: u32 = 0x0000_0021;
/// HDM decoder Base/Size and DVSEC Range Base are 256 MiB aligned.
const RANGE_ALIGN_MASK: u64 = 0xffff_ffff_f000_0000;

/// Primary Mailbox register offsets and control bits.
const MBOX_CTRL_OFF: u64 = 0x204;
const MBOX_CMD_OFF: u64 = 0x208;
const MBOX_CTRL_DOORBELL: u32 = 1;
/// Writable Primary Mailbox Control bits (Doorbell, BG Int En, Payload Int En).
const MBOX_CTRL_WRITABLE: u32 = 0x0000_0007;
/// Cap retained event log entries to keep memory bounded.
const MAX_CXL_LOG_ENTRIES: usize = 4096;
const CXL_CAP_GRANULARITY: u64 = 256 * 1024 * 1024;

/// Shared HDM Decoder Capability (`+0x1000`) read for both endpoints and host bridges.
fn hdm_read(
    decoders: &[HdmDecoder; 2],
    hdm_global_ctrl: u32,
    cap_reg: u32,
    is_host_bridge: bool,
    offset: u64,
    width: Width,
) -> u64 {
    let mut access = BlockRead::new(offset, width);
    access.supply(CXL_CAP_HEADER_OFF, 4, u64::from(CXL_CAP_HEADER_VALUE));
    access.supply(HDM_CAP_HEADER_OFF, 4, u64::from(HDM_CAP_HEADER_VALUE));
    access.supply(HDM_CAP_OFF, 4, u64::from(cap_reg));
    access.supply(HDM_GLOBAL_CTRL_OFF, 4, u64::from(hdm_global_ctrl));
    for (idx, dec) in decoders.iter().enumerate() {
        let base = HDM_DECODER_BASE_OFF + u64::try_from(idx).unwrap_or(0) * HDM_DECODER_STRIDE;
        let extra = if is_host_bridge {
            dec.target_list
        } else {
            dec.dpa_skip
        };
        access.supply(base + HDM_REG_BASE_OFF, 8, dec.base);
        access.supply(base + HDM_REG_SIZE_OFF, 8, dec.size);
        access.supply(base + HDM_REG_CTRL_OFF, 4, u64::from(dec.control));
        access.supply(base + HDM_REG_EXTRA_OFF, 8, extra);
    }
    access.finish(0)
}

/// Shared HDM Decoder Capability (`+0x1000`) write for both endpoints and host bridges.
///
/// Returns `Some((index, base, size, control))` when a decoder is committed.
fn hdm_write(
    decoders: &mut [HdmDecoder; 2],
    hdm_global_ctrl: &mut u32,
    is_host_bridge: bool,
    offset: u64,
    width: Width,
    value: u64,
) -> Option<(usize, u64, u64, u32)> {
    let access = BlockWrite::new(offset, width, value);
    if let Some(part) = access.part(HDM_GLOBAL_CTRL_OFF, 4) {
        *hdm_global_ctrl =
            u32::try_from(part.apply(u64::from(*hdm_global_ctrl), u64::MAX, 0)).unwrap_or(0);
    }
    let mut committed = None;
    for (idx, dec) in decoders.iter_mut().enumerate() {
        if dec.locked() {
            continue;
        }
        let base = HDM_DECODER_BASE_OFF + u64::try_from(idx).unwrap_or(0) * HDM_DECODER_STRIDE;
        if let Some(part) = access.part(base + HDM_REG_BASE_OFF, 8) {
            dec.base = part.apply(dec.base, RANGE_ALIGN_MASK, 0);
        }
        if let Some(part) = access.part(base + HDM_REG_SIZE_OFF, 8) {
            dec.size = part.apply(dec.size, RANGE_ALIGN_MASK, 0);
        }
        if let Some(part) = access.part(base + HDM_REG_CTRL_OFF, 4) {
            let next_ctrl =
                u32::try_from(part.apply(u64::from(dec.control), u64::MAX, 0)).unwrap_or(0);
            if (next_ctrl & HDM_CTRL_COMMIT) != 0 {
                dec.control = (next_ctrl | HDM_CTRL_COMMITTED) & !HDM_CTRL_ERR;
                committed = Some((idx, dec.base, dec.size, dec.control));
            } else {
                dec.control = next_ctrl & !HDM_CTRL_COMMITTED;
            }
        }
        let extra = if is_host_bridge {
            &mut dec.target_list
        } else {
            &mut dec.dpa_skip
        };
        if let Some(part) = access.part(base + HDM_REG_EXTRA_OFF, 8) {
            *extra = part.apply(*extra, u64::MAX, 0);
        }
    }
    committed
}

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
        (self.control & HDM_CTRL_COMMITTED) != 0
    }

    pub fn locked(&self) -> bool {
        self.committed() && (self.control & HDM_CTRL_LOCK_ON_COMMIT) != 0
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
    /// Sparse 4 KiB pages backing CXL.mem DPA space on demand.
    pages: BTreeMap<u64, Box<[u8; 4096]>>,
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
            pages: BTreeMap::new(),
            log: Vec::new(),
        }
    }

    /// Returns the bounded CXL mailbox/HDM event log.
    pub fn log(&self) -> &[String] {
        &self.log
    }

    fn push_log(&mut self, build: impl FnOnce() -> String) {
        if self.log.len() < MAX_CXL_LOG_ENTRIES {
            self.log.push(build());
        }
    }

    /// Resolves a host physical address (HPA) to `(dpa, remaining_bytes_in_window)`
    /// when either HDM decoding (`HDM_GLOBAL_ENABLE`) or DVSEC `Mem_Enable`
    /// (`DVSEC_CTRL_MEM_ENABLE`, bit 2) routes `addr` to this expander.
    ///
    /// Per CXL 2.0/3.0 §8.2.4.19.6, committed HDM decoders allocate DPA space
    /// sequentially: decoder `i` starts at `end(i - 1) + decoders[i].dpa_skip`.
    pub fn resolve_hpa_window(&self, addr: u64) -> Option<(u64, u64)> {
        if (self.hdm_global_ctrl & HDM_GLOBAL_ENABLE) != 0 {
            let mut dpa_cursor = 0u64;
            for dec in &self.decoders {
                if !dec.committed() || dec.size == 0 {
                    continue;
                }
                let dpa_base = dpa_cursor.saturating_add(dec.dpa_skip);
                let dpa_end = dpa_base.saturating_add(dec.size);
                let hpa_end = dec.base.saturating_add(dec.size);
                if addr >= dec.base && addr < hpa_end {
                    let off = addr - dec.base;
                    let dpa = dpa_base.saturating_add(off);
                    if dpa < self.volatile_capacity {
                        let win_rem = hpa_end - addr;
                        let cap_rem = self.volatile_capacity - dpa;
                        return Some((dpa, win_rem.min(cap_rem)));
                    }
                    return None;
                }
                dpa_cursor = dpa_end;
            }
            return None;
        }
        if (self.dvsec_ctrl & DVSEC_CTRL_MEM_ENABLE) != 0 && self.range1_base != 0 {
            let hpa_end = self.range1_base.saturating_add(self.volatile_capacity);
            if addr >= self.range1_base && addr < hpa_end {
                let dpa = addr - self.range1_base;
                return Some((dpa, hpa_end - addr));
            }
        }
        None
    }

    /// Resolves a host physical address (HPA) to a device physical address (DPA).
    pub fn resolve_hpa(&self, addr: u64) -> Option<u64> {
        self.resolve_hpa_window(addr).map(|(dpa, _)| dpa)
    }

    fn page_chunks(
        dpa: u64,
        len: usize,
        cap: u64,
    ) -> impl Iterator<Item = (u64, usize, usize, usize)> {
        let total = cap.saturating_sub(dpa).min(len as u64) as usize;
        let mut done = 0usize;
        std::iter::from_fn(move || {
            if done >= total {
                return None;
            }
            let cur = dpa + done as u64;
            let page_idx = cur >> 12;
            let page_off = (cur & 0xfff) as usize;
            let chunk = (4096 - page_off).min(total - done);
            let offset_in_buf = done;
            done += chunk;
            Some((page_idx, page_off, offset_in_buf, chunk))
        })
    }

    /// Reads bytes from CXL.mem DPA space into `buf`, returning bytes copied.
    pub fn read_mem(&self, dpa: u64, buf: &mut [u8]) -> usize {
        let mut total = 0;
        for (page_idx, page_off, dst, chunk) in
            Self::page_chunks(dpa, buf.len(), self.volatile_capacity)
        {
            if let Some(page) = self.pages.get(&page_idx) {
                buf[dst..dst + chunk].copy_from_slice(&page[page_off..page_off + chunk]);
            } else {
                buf[dst..dst + chunk].fill(0);
            }
            total += chunk;
        }
        total
    }

    /// Writes bytes to CXL.mem DPA space, allocating 4 KiB pages on demand.
    pub fn write_mem(&mut self, dpa: u64, buf: &[u8]) {
        for (page_idx, page_off, src, chunk) in
            Self::page_chunks(dpa, buf.len(), self.volatile_capacity)
        {
            let page = self
                .pages
                .entry(page_idx)
                .or_insert_with(|| Box::new([0u8; 4096]));
            page[page_off..page_off + chunk].copy_from_slice(&buf[src..src + chunk]);
        }
    }

    fn execute_mailbox(&mut self) {
        let opcode = (self.mbox_cmd & 0xffff) as u16;
        let payload_len = ((self.mbox_cmd >> 16) & 0x1f_ffff) as usize;

        let cap_256m = self.volatile_capacity / CXL_CAP_GRANULARITY;
        let (ret_code, resp_len) = match opcode {
            // Identify Memory Device (CXL 3.0 §8.2.9.9.1.1)
            0x4000 => {
                self.mbox_payload.fill(0);
                self.mbox_payload[0..10].copy_from_slice(b"FEMU-CXL30");
                self.mbox_payload[0x10..0x18].copy_from_slice(&cap_256m.to_le_bytes());
                self.mbox_payload[0x18..0x20].copy_from_slice(&cap_256m.to_le_bytes());
                (0u16, 0x43usize)
            }
            // Get Partition Info (0x4100)
            0x4100 => {
                self.mbox_payload.fill(0);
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

        self.push_log(|| {
            format!(
                "CXL MBOX opcode={opcode:#06x} in_len={payload_len} => rc={ret_code:#06x} out_len={resp_len}"
            )
        });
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
        header.set_mmio_bar(0, CXL_COMPONENT_LEN as u32);
        header.set_mmio_bar(2, CXL_DEVICE_LEN as u32);
        Self::initialize_header(&mut header);
        Self { header, state }
    }

    fn initialize_header(header: &mut Header) {
        let identity = header.identity();
        header
            .subsystem
            .set(u32::from(identity.vendor) | (u32::from(identity.device) << 16));
        header.status.set(PCI_STATUS_CAP_LIST);
        header.capabilities_ptr.set(0x40);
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
        let access = BlockWrite::new(offset, width, value);
        let mut st = self.state.borrow_mut();
        let locked = (st.dvsec_lock & DVSEC_LOCK_CONFIG) != 0;
        if !locked {
            if let Some(part) = access.part(DVSEC_CTRL_OFF, 2) {
                let next_ctrl =
                    u16::try_from(part.apply(u64::from(st.dvsec_ctrl), u64::MAX, 0)).unwrap_or(0);
                if next_ctrl != st.dvsec_ctrl {
                    st.dvsec_ctrl = next_ctrl;
                    st.push_log(|| {
                        format!(
                            "CXL DVSEC_CTRL <= {next_ctrl:#06x} (Mem_Enable={})",
                            (next_ctrl & DVSEC_CTRL_MEM_ENABLE) != 0
                        )
                    });
                }
            }
            let mut base_bytes = st.range1_base.to_le_bytes();
            let old_lo =
                u32::from_le_bytes([base_bytes[0], base_bytes[1], base_bytes[2], base_bytes[3]]);
            let old_hi =
                u32::from_le_bytes([base_bytes[4], base_bytes[5], base_bytes[6], base_bytes[7]]);
            if let Some(part) = access.part(DVSEC_RANGE1_BASE_HI_OFF, 4) {
                let new_hi = u32::try_from(part.apply(u64::from(old_hi), u64::MAX, 0)).unwrap_or(0);
                base_bytes[4..8].copy_from_slice(&new_hi.to_le_bytes());
                st.range1_base = u64::from_le_bytes(base_bytes);
            }
            if let Some(part) = access.part(DVSEC_RANGE1_BASE_LO_OFF, 4) {
                let new_lo =
                    u32::try_from(part.apply(u64::from(old_lo), RANGE_ALIGN_MASK, 0)).unwrap_or(0);
                base_bytes[0..4].copy_from_slice(&new_lo.to_le_bytes());
                let base = u64::from_le_bytes(base_bytes);
                st.range1_base = base;
                st.push_log(|| format!("CXL DVSEC Range1 Base <= {base:#018x}"));
            }
        }
        if let Some(part) = access.part(DVSEC_CTRL2_OFF, 2) {
            st.dvsec_ctrl2 =
                u16::try_from(part.apply(u64::from(st.dvsec_ctrl2), u64::MAX, 0)).unwrap_or(0);
        }
        if let Some(part) = access.part(DVSEC_LOCK_OFF, 2) {
            st.dvsec_lock |=
                u16::try_from(part.apply(u64::from(st.dvsec_lock), u64::MAX, 0)).unwrap_or(0);
        }
    }

    fn reset(&mut self) {
        self.header.reset();
        Self::initialize_header(&mut self.header);

        let mut st = self.state.borrow_mut();
        // This is a fundamental reset, not a hot reset or the CXL Reset
        // command. Clear CONFIG_LOCK and HDM programming (CXL 3.1
        // §§8.1.3.6, 8.2.4.20, 9.1.1).
        // Retaining volatile media is a model choice: CXL 3.1 §8.1.3.9
        // permits it when clearing is not required.
        *st = CxlType3State {
            persistent_capacity: st.persistent_capacity,
            pages: std::mem::take(&mut st.pages),
            log: std::mem::take(&mut st.log),
            ..CxlType3State::new(st.volatile_capacity)
        };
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
        hdm_read(
            &st.decoders,
            st.hdm_global_ctrl,
            HDM_CAP_ENDPOINT,
            false,
            offset,
            width,
        )
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut st = self.state.borrow_mut();
        let old_global = st.hdm_global_ctrl;
        let committed = {
            let st = &mut *st;
            hdm_write(
                &mut st.decoders,
                &mut st.hdm_global_ctrl,
                false,
                offset,
                width,
                value,
            )
        };
        if st.hdm_global_ctrl != old_global {
            let ctrl = st.hdm_global_ctrl;
            st.push_log(|| {
                format!(
                    "CXL HDM_GLOBAL_CTRL <= {ctrl:#010x} (Enable={})",
                    (ctrl >> 1) & 1
                )
            });
        }
        if let Some((idx, base, size, ctrl)) = committed {
            st.push_log(|| {
                format!(
                    "CXL HDM[{idx}] COMMIT base={base:#018x} size={size:#018x} ctrl={ctrl:#010x}"
                )
            });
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
        let access = BlockWrite::new(offset, width, value);
        if let Some(part) = access.part(MBOX_CMD_OFF, 8) {
            st.mbox_cmd = part.apply(st.mbox_cmd, u64::MAX, 0);
        }
        if let Some(part) = access.part(MBOX_CTRL_OFF, 4) {
            let next_ctrl = u32::try_from(part.apply(
                u64::from(st.mbox_ctrl),
                u64::from(MBOX_CTRL_WRITABLE),
                0,
            ))
            .unwrap_or(0);
            st.mbox_ctrl = next_ctrl;
            if (st.mbox_ctrl & MBOX_CTRL_DOORBELL) != 0 {
                st.execute_mailbox();
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("cxl_dev[{offset:#06x}]"))
    }
}

/// Sparse page-backed CXL.mem DPA memory aperture accessed via committed HDM decoders
/// or DVSEC Range 1.
pub struct CxlMemoryMmio {
    pub state: Rc<RefCell<CxlType3State>>,
}

impl Device for CxlMemoryMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut buf = [0u8; 8];
        let n = width.bytes() as usize;
        self.state.borrow().read_mem(offset, &mut buf[..n]);
        u64::from_le_bytes(buf) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let buf = value.to_le_bytes();
        let n = width.bytes() as usize;
        self.state.borrow_mut().write_mem(offset, &buf[..n]);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("cxl_mem[{offset:#010x}]"))
    }
}

/// Complete CXL 2.0/3.0 Type-3 Memory Expander bundling PCI config space,
/// BAR0 Component/HDM, BAR2 Device/Mailbox, and sparse CXL.mem HPA decoding.
pub struct CxlType3 {
    pub state: Rc<RefCell<CxlType3State>>,
    pub pci: CxlType3Pci,
    comp: CxlComponentMmio,
    dev: CxlDeviceMmio,
    mem: CxlMemoryMmio,
}

impl CxlType3 {
    pub fn new(volatile_capacity: u64) -> Self {
        let state = Rc::new(RefCell::new(CxlType3State::new(volatile_capacity)));
        Self {
            pci: CxlType3Pci::new(Rc::clone(&state)),
            comp: CxlComponentMmio {
                state: Rc::clone(&state),
            },
            dev: CxlDeviceMmio {
                state: Rc::clone(&state),
            },
            mem: CxlMemoryMmio {
                state: Rc::clone(&state),
            },
            state,
        }
    }

    /// Returns whether `addr` falls within BAR0 or BAR2 MMIO registers.
    pub fn decodes_bars(&self, addr: u64) -> bool {
        self.pci
            .bar0()
            .is_some_and(|b| (b..b + CXL_COMPONENT_LEN).contains(&addr))
            || self
                .pci
                .bar2()
                .is_some_and(|b| (b..b + CXL_DEVICE_LEN).contains(&addr))
    }

    /// Returns whether `addr` falls within a committed CXL.mem HPA range.
    pub fn decodes_mem(&self, addr: u64) -> bool {
        self.state.borrow().resolve_hpa(addr).is_some()
    }

    /// Returns whether `addr` falls within BAR0, BAR2, or a committed CXL.mem HPA range.
    pub fn decodes(&self, addr: u64) -> bool {
        self.decodes_bars(addr) || self.decodes_mem(addr)
    }

    /// Decodes an MMIO address against BAR0 (Component/HDM) or BAR2 (Device/Mailbox).
    pub fn bar_memory(&mut self, addr: u64) -> Option<Hit<'_>> {
        if let Some(bar0) = self.pci.bar0()
            && addr >= bar0
            && addr < bar0 + CXL_COMPONENT_LEN
        {
            return Some(Hit::new(&mut self.comp, addr - bar0, "cxl_comp"));
        }
        if let Some(bar2) = self.pci.bar2()
            && addr >= bar2
            && addr < bar2 + CXL_DEVICE_LEN
        {
            return Some(Hit::new(&mut self.dev, addr - bar2, "cxl_dev"));
        }
        None
    }

    /// Decodes a committed CXL.mem HPA address against sparse DPA storage.
    pub fn cxl_memory(&mut self, addr: u64) -> Option<Hit<'_>> {
        let dpa = self.state.borrow().resolve_hpa(addr)?;
        Some(Hit::new(&mut self.mem, dpa, "cxl_mem").quiet())
    }

    /// Decodes an MMIO/memory address against BAR0, BAR2, or committed CXL.mem HPA ranges.
    pub fn memory(&mut self, addr: u64) -> Option<Hit<'_>> {
        if self.decodes_bars(addr) {
            return self.bar_memory(addr);
        }
        self.cxl_memory(addr)
    }

    /// Non-mutating read from committed CXL.mem HPA space, clamped to the resolved HPA window.
    pub fn peek(&self, addr: u64, buf: &mut [u8]) -> usize {
        let st = self.state.borrow();
        let Some((dpa, avail)) = st.resolve_hpa_window(addr) else {
            return 0;
        };
        let len = (buf.len() as u64).min(avail) as usize;
        st.read_mem(dpa, &mut buf[..len])
    }
}

/// CXL Host Bridge Component Registers (CHBCR, 64 KiB, CXL 2.0/3.0 §8.2.4 / CEDT CHBS).
///
/// Models a 2-decoder host-bridge `CXL.cachemem` HDM Decoder Capability (`+0x1000`)
/// with target list registers (`+0x14`/`+0x18`), `Commit` -> `Committed`, and
/// `Lock On Commit` enforcement.
#[derive(Default)]
pub struct CxlHostBridge {
    pub decoders: [HdmDecoder; 2],
    pub hdm_global_ctrl: u32,
}

impl CxlHostBridge {
    /// Returns whether host-bridge HDM decoding is globally enabled.
    pub fn enabled(&self) -> bool {
        (self.hdm_global_ctrl & HDM_GLOBAL_ENABLE) != 0
    }

    /// Returns whether `addr` is routed by a committed host-bridge HDM decoder.
    pub fn decodes_hpa(&self, addr: u64) -> bool {
        if !self.enabled() {
            return false;
        }
        self.decoders.iter().any(|dec| {
            dec.committed()
                && dec.size > 0
                && addr >= dec.base
                && addr < dec.base.saturating_add(dec.size)
        })
    }
}

/// Paired CXL 2.0/3.0 Host Bridge (CHBCR) and Type-3 Memory Expander endpoint.
///
/// Enforces that CXL.mem HPA accesses (both MMIO and non-mutating `peek`) pass
/// through an enabled, committed host-bridge HDM decoder before reaching the
/// endpoint's HPA-to-DPA translation, while PCI BAR0/BAR2 MMIO remains routed
/// independently by the upstream PCIe root port.
pub struct CxlPort {
    pub host_bridge: CxlHostBridge,
    pub endpoint: CxlType3,
}

impl CxlPort {
    pub fn new(capacity_bytes: u64) -> Self {
        Self {
            host_bridge: CxlHostBridge::default(),
            endpoint: CxlType3::new(capacity_bytes),
        }
    }

    pub fn decodes_bars(&self, addr: u64) -> bool {
        self.endpoint.decodes_bars(addr)
    }

    pub fn bar_memory(&mut self, addr: u64) -> Option<Hit<'_>> {
        self.endpoint.bar_memory(addr)
    }

    pub fn decodes_mem(&self, addr: u64) -> bool {
        self.host_bridge.decodes_hpa(addr) && self.endpoint.decodes_mem(addr)
    }

    pub fn cxl_memory(&mut self, addr: u64) -> Option<Hit<'_>> {
        if !self.host_bridge.decodes_hpa(addr) {
            return None;
        }
        self.endpoint.cxl_memory(addr)
    }

    pub fn peek(&self, addr: u64, buf: &mut [u8]) -> usize {
        if !self.host_bridge.decodes_hpa(addr) {
            return 0;
        }
        self.endpoint.peek(addr, buf)
    }
}

impl Device for CxlHostBridge {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        hdm_read(
            &self.decoders,
            self.hdm_global_ctrl,
            HDM_CAP_HOST_BRIDGE,
            true,
            offset,
            width,
        )
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        hdm_write(
            &mut self.decoders,
            &mut self.hdm_global_ctrl,
            true,
            offset,
            width,
            value,
        );
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("cxl_chbcr[{offset:#06x}]"))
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

    #[test]
    fn cxl_type3_conventional_reset_clears_programming_but_retains_media() {
        let mut cxl = CxlType3::new(1 << 30);
        let bar0 = 0xe910_0000;
        let bar2 = bar0 + CXL_COMPONENT_LEN;
        let hpa = 0x10_0000_0000;
        let ctrl = u64::from(DVSEC_CTRL_MEM_ENABLE);
        let subsystem = cxl.pci.read(0x2c, Width::B4);
        let config = [(0x10, bar0), (0x18, bar2)];
        let assign_bars = |pci: &mut CxlType3Pci| {
            for (reg, base) in config {
                pci.write(reg, Width::B4, base);
            }
            pci.write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE));
        };
        assign_bars(&mut cxl.pci);
        cxl.pci
            .write(DVSEC_RANGE1_BASE_HI_OFF, Width::B4, hpa >> 32);
        cxl.pci.write(DVSEC_CTRL_OFF, Width::B2, ctrl);
        cxl.pci
            .write(DVSEC_LOCK_OFF, Width::B2, u64::from(DVSEC_LOCK_CONFIG));

        let comp = cxl.bar_memory(bar0).unwrap().device;
        comp.write(0x1024, Width::B4, hpa >> 32);
        comp.write(0x1028, Width::B4, 1 << 30);
        comp.write(
            0x1030,
            Width::B4,
            u64::from(HDM_CTRL_COMMIT | HDM_CTRL_LOCK_ON_COMMIT),
        );
        comp.write(HDM_GLOBAL_CTRL_OFF, Width::B4, u64::from(HDM_GLOBAL_ENABLE));
        let mem = cxl.cxl_memory(hpa).unwrap();
        mem.device.write(mem.offset, Width::B4, 0xdead_beef);
        let dev = cxl.bar_memory(bar2).unwrap().device;
        dev.write(MBOX_CMD_OFF, Width::B8, 0x4200); // Get Health Info
        dev.write(MBOX_CTRL_OFF, Width::B4, u64::from(MBOX_CTRL_DOORBELL));
        assert_eq!(dev.read(0x224, Width::B2), 35);

        cxl.pci.reset();

        assert_eq!(cxl.pci.read(0x04, Width::B4), 0x0010_0000); // Status keeps Capabilities List
        assert_eq!(cxl.pci.read(0x34, Width::B1), 0x40);
        assert_eq!(cxl.pci.read(0x2c, Width::B4), subsystem);
        for (reg, _) in config {
            assert_eq!(cxl.pci.read(reg, Width::B4), 0);
        }
        assert_eq!(cxl.pci.read(DVSEC_CTRL_OFF, Width::B2), 0);
        assert_eq!(cxl.pci.read(DVSEC_LOCK_OFF, Width::B2), 0);
        assert_eq!(cxl.pci.read(DVSEC_RANGE1_BASE_HI_OFF, Width::B4), 0);
        assert!(!cxl.decodes_mem(hpa));

        assign_bars(&mut cxl.pci);
        let comp = cxl.bar_memory(bar0).unwrap().device;
        assert_eq!(comp.read(HDM_GLOBAL_CTRL_OFF, Width::B4), 0);
        assert_eq!(comp.read(0x1030, Width::B4), 0); // committed decoder is unlocked
        let dev = cxl.bar_memory(bar2).unwrap().device;
        assert_eq!(dev.read(MBOX_CMD_OFF, Width::B8), 0);
        assert_eq!(dev.read(0x224, Width::B2), 0);

        cxl.pci
            .write(DVSEC_RANGE1_BASE_HI_OFF, Width::B4, hpa >> 32);
        cxl.pci.write(DVSEC_CTRL_OFF, Width::B2, ctrl);
        let mem = cxl.cxl_memory(hpa).unwrap();
        assert_eq!(mem.device.read(mem.offset, Width::B4), 0xdead_beef);
    }

    #[test]
    fn cxl_hdm_and_dvsec_back_sparse_memory_across_pages() {
        let state = Rc::new(RefCell::new(CxlType3State::new(4 * 1024 * 1024 * 1024)));
        let mut pci = CxlType3Pci::new(Rc::clone(&state));
        let mut comp = CxlComponentMmio {
            state: Rc::clone(&state),
        };
        let mut mem = CxlMemoryMmio {
            state: Rc::clone(&state),
        };

        let hpa_base: u64 = 0x10_0000_0000; // 64 GiB
        assert_eq!(state.borrow().resolve_hpa(hpa_base), None);

        // DVSEC Range 1 fallback requires Mem_Enable (bit 2), not IO_Enable (bit 1).
        pci.write(0x120, Width::B4, hpa_base >> 32);
        pci.write(0x124, Width::B4, hpa_base & 0xffff_ffff);
        pci.write(0x10c, Width::B2, 1 << 1); // IO_Enable only
        assert_eq!(state.borrow().resolve_hpa(hpa_base + 0x100), None);
        pci.write(0x10c, Width::B2, u64::from(DVSEC_CTRL_MEM_ENABLE));
        assert_eq!(state.borrow().resolve_hpa(hpa_base + 0x100), Some(0x100));

        // Program HDM decoder 0 at 0x20_0000_0000 (size 1 GiB, dpa_skip 0x1000) and commit.
        let hdm0_base: u64 = 0x20_0000_0000;
        let hdm0_size: u64 = 0x4000_0000;
        comp.write(0x1020, Width::B4, hdm0_base & 0xffff_ffff);
        comp.write(0x1024, Width::B4, hdm0_base >> 32);
        comp.write(0x1028, Width::B4, hdm0_size & 0xffff_ffff);
        comp.write(0x102c, Width::B4, hdm0_size >> 32);
        comp.write(0x1034, Width::B4, 0x1000); // dpa_skip
        comp.write(0x1030, Width::B4, u64::from(HDM_CTRL_COMMIT));
        assert!(state.borrow().decoders[0].committed());

        // Program HDM decoder 1 at 0x21_0000_0000 (size 1 GiB, dpa_skip 0x2000) and commit.
        // Its DPA base must follow decoder 0's end (0x4000_1000 + 0x2000 = 0x4000_3000).
        let hdm1_base: u64 = 0x21_0000_0000;
        let hdm1_size: u64 = 0x4000_0000;
        comp.write(0x1040, Width::B4, hdm1_base & 0xffff_ffff);
        comp.write(0x1044, Width::B4, hdm1_base >> 32);
        comp.write(0x1048, Width::B4, hdm1_size & 0xffff_ffff);
        comp.write(0x104c, Width::B4, hdm1_size >> 32);
        comp.write(0x1054, Width::B4, 0x2000); // dpa_skip
        comp.write(0x1050, Width::B4, u64::from(HDM_CTRL_COMMIT));
        assert!(state.borrow().decoders[1].committed());

        // Enable HDM global control (overrides DVSEC Range 1).
        comp.write(0x1014, Width::B4, u64::from(HDM_GLOBAL_ENABLE));
        assert_eq!(state.borrow().resolve_hpa(hpa_base), None);
        let dpa0 = state
            .borrow()
            .resolve_hpa(hdm0_base + 0xffc)
            .expect("committed HDM0 HPA must resolve");
        assert_eq!(dpa0, 0x1ffc);
        let dpa1 = state
            .borrow()
            .resolve_hpa(hdm1_base + 0xffc)
            .expect("committed HDM1 HPA must resolve");
        assert_eq!(dpa1, hdm0_size + 0x1000 + 0x2000 + 0xffc);

        // Cross-page 8-byte write & readback; decoder 0 and decoder 1 stay disjoint.
        let pattern0 = 0xdead_beef_cafe_babeu64;
        let pattern1 = 0x1122_3344_5566_7788u64;
        mem.write(dpa0, Width::B8, pattern0);
        mem.write(dpa1, Width::B8, pattern1);
        assert_eq!(mem.read(dpa0, Width::B8), pattern0);
        assert_eq!(mem.read(dpa1, Width::B8), pattern1);
        assert_eq!(mem.read(dpa0 + 4, Width::B4), 0xdead_beef);
        assert_eq!(mem.read(0x4000, Width::B8), 0);
    }

    #[test]
    fn cxl_chbcr_commits_routes_and_enforces_lock_on_commit() {
        let mut hb = CxlHostBridge::default();
        let base = 0x40_0000_0000u64;
        let size = 0x1_0000_0000u64;
        assert_eq!(hb.read(0x1000, Width::B4) & 0xffff, 0x0001);
        assert_eq!(hb.read(0x1004, Width::B4) & 0xffff, 0x0005);

        hb.write(0x1020, Width::B4, base & 0xffff_ffff);
        hb.write(0x1024, Width::B4, base >> 32);
        hb.write(0x1028, Width::B4, size & 0xffff_ffff);
        hb.write(0x102c, Width::B4, size >> 32);
        hb.write(0x1034, Width::B4, 0x0000_0001); // TargetListLo
        hb.write(
            0x1030,
            Width::B4,
            u64::from(HDM_CTRL_COMMIT | HDM_CTRL_LOCK_ON_COMMIT),
        );
        hb.write(0x1014, Width::B4, u64::from(HDM_GLOBAL_ENABLE));
        assert!(hb.decoders[0].committed());
        assert!(hb.decoders[0].locked());
        assert!(hb.decodes_hpa(base + 0x1000));
        assert!(!hb.decodes_hpa(base + size));

        // Lock-on-commit rejects subsequent mutations to decoder 0.
        hb.write(0x1020, Width::B4, 0x5000_0000);
        hb.write(0x1030, Width::B4, 0);
        assert_eq!(hb.decoders[0].base, base);
        assert!(hb.decoders[0].committed());
    }
}
