//! Intel 6-series PCH (Cougar Point, BD82x6x) devices that the ICH model
//! does not have: the Management Engine interface.
//!
//! The rest of the PCH (LPC, RCBA, SPI, SMBus, power management, legacy PC
//! devices) is [`IchSouthbridge`](crate::ich::IchSouthbridge) with
//! [`IchGeneration::Pch6`](crate::ich::IchGeneration::Pch6). The HPET wraps
//! [`femu_pc::hpet::Hpet`] with Intel PCH defaults.

use std::any::Any;
use std::collections::VecDeque;

use femu_bus::{Clock, Device, Latch, Reg, Width};
use femu_pci::{Bdf, Header, Identity, PciEndpoint};
use tock_registers::register_bitfields;

/// Intel HPET wrapper around [`femu_pc::hpet::Hpet`] preserving the Intel PCH
/// defaults (`0x8086`, 8 timers) on [`Hpet::new`].
#[derive(Debug)]
pub struct Hpet(femu_pc::hpet::Hpet);

impl Hpet {
    pub const BASE: u64 = femu_pc::hpet::Hpet::BASE;
    pub const LEN: u64 = femu_pc::hpet::Hpet::LEN;

    /// Intel 6-series PCH HPET (8 timers, vendor `0x8086`).
    pub fn new(clock: Clock) -> Self {
        Self::intel_pch(clock)
    }

    /// Intel ICH7 HPET (3 timers, vendor `0x8086`).
    pub fn ich7(clock: Clock) -> Self {
        Self(femu_pc::hpet::Hpet::ich7(clock))
    }

    /// Intel 6-series PCH HPET (8 timers, vendor `0x8086`).
    pub fn intel_pch(clock: Clock) -> Self {
        Self(femu_pc::hpet::Hpet::intel_pch(clock))
    }

    /// Legacy replacement poll for Intel ICH/PCH: `None` selects the PIT.
    pub fn legacy_irq0(&mut self) -> Option<bool> {
        self.0.legacy_irq0()
    }
}

impl Device for Hpet {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.0.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.0.write(offset, width, value);
    }

    fn reset(&mut self) {
        self.0.reset();
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.0.name(offset)
    }
}

/// Management Engine Interface #1 (HECI), device 22 function 0.
pub const MEI: Bdf = Bdf::new(0, 0x16, 0);

register_bitfields![u32,
    /// MEI offset 40h: Host Firmware Status, as the ME firmware reports it.
    pub ME_HFS [
        WORKING_STATE OFFSET(0) NUMBITS(4) [
            Reset = 0,
            Init = 1,
            Recovery = 2,
            Normal = 5
        ],
        FPT_BAD OFFSET(5) NUMBITS(1) [],
        OPERATION_STATE OFFSET(6) NUMBITS(3) [],
        FW_INIT_COMPLETE OFFSET(9) NUMBITS(1) [],
        ERROR_CODE OFFSET(12) NUMBITS(4) [],
        OPERATION_MODE OFFSET(16) NUMBITS(4) [],
        /// What the BIOS is to do after DRAM init done (7 = continue to boot).
        ACK_DATA OFFSET(25) NUMBITS(3) [
            ContinueToBoot = 7
        ],
        /// 1 once the ME acknowledged the DRAM init done message.
        BIOS_MSG_ACK OFFSET(28) NUMBITS(4) [
            DramAck = 1
        ]
    ],
    /// MEI offset 48h: General ME Status (firmware status 2).
    pub ME_GMES [
        ICC_PROG_STS OFFSET(1) NUMBITS(2) [],
        CPU_REPLACED_VALID OFFSET(8) NUMBITS(1) [],
        CURRENT_STATE OFFSET(16) NUMBITS(8) [],
        CURRENT_PMEVENT OFFSET(24) NUMBITS(4) [],
        PROGRESS_CODE OFFSET(28) NUMBITS(4) []
    ],
    /// MEI offset 4Ch: Host General Status, where the BIOS posts DRAM init done.
    pub ME_H_GS [
        UMA_BASE OFFSET(0) NUMBITS(16) [],
        STATUS OFFSET(24) NUMBITS(4) [],
        INIT_DONE OFFSET(28) NUMBITS(4) []
    ],
    /// HECI MMIO Control/Status register layout (shared by H_CSR and ME_CSR_HA).
    pub MEI_CSR [
        IE OFFSET(0) NUMBITS(1) [],
        IS OFFSET(1) NUMBITS(1) [],
        IG OFFSET(2) NUMBITS(1) [],
        RDY OFFSET(3) NUMBITS(1) [],
        RST OFFSET(4) NUMBITS(1) [],
        CBRP OFFSET(8) NUMBITS(8) [],
        CBWP OFFSET(16) NUMBITS(8) [],
        CBD OFFSET(24) NUMBITS(8) []
    ]
];

/// The firmware running on the Management Engine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MeFirmware {
    /// The client firmware of a 6-series PCH.
    #[default]
    Me7,
    /// Server Platform Services on a C610 PCH.
    Sps,
}

impl MeFirmware {
    /// Host Firmware Status in the normal working state, with initialisation
    /// complete and no errors.
    const fn hfs(self) -> u32 {
        match self {
            Self::Me7 => 0x0000_0245,
            // guess: SPS reports operation mode 0xf; no cited source.
            Self::Sps => 0x000f_0245,
        }
    }

    /// The memory the firmware asks the BIOS to reserve: bit 31 always set,
    /// bit 16 valid, bits 5:0 size in MiB.
    const fn uma(self) -> u32 {
        match self {
            Self::Me7 => 1 << 31 | 1 << 16 | 32,
            Self::Sps => 0,
        }
    }

    /// Code and recovery versions, as MKHI reports them.
    const fn versions(self) -> [u16; 8] {
        match self {
            // 7.1.21.1134.
            Self::Me7 => [1, 7, 1134, 21, 1, 7, 1134, 21],
            // guess: a 3.0 placeholder; no cited source.
            Self::Sps => [0, 3, 0, 0, 0, 3, 0, 0],
        }
    }
}

/// GMES as the X220's firmware reports it before DRAM init done (ICC
/// programmed, power-on PM event, progress code 3, CPU-replaced not valid).
const GMES_BEFORE_DID: u32 = 0x3900_0006;
/// The current-state the firmware moves to once DRAM init done arrived.
const GMES_STATE_AFTER_DID: u32 = 0x0b;

/// Management Engine Interface #1 configuration space.
///
/// The firmware side is reduced to the handshake the BIOS sees in PCI
/// configuration space: the UMA request, the firmware status registers and
/// the DRAM init done acknowledgement. The extend registers report no
/// measurement, so the BIOS does not go on to MKHI messaging.
#[derive(Device)]
pub struct Mei {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[reg(0x40, ro, reset = self.firmware.hfs())]
    pub hfs: Reg<u32, ME_HFS::Register>,
    #[reg(0x44, ro, reset = self.firmware.uma())]
    pub uma: Reg<u32>,
    #[reg(0x48, ro, reset = GMES_BEFORE_DID)]
    pub gmes: Reg<u32, ME_GMES::Register>,
    #[reg(0x4c, write = Self::h_gs_written)]
    pub h_gs: Reg<u32, ME_H_GS::Register>,
    #[block(0x50, len = 0xb0)]
    pub specific: Latch<0xb0>,
    firmware: MeFirmware,
}

impl Mei {
    fn new(identity: Identity, firmware: MeFirmware) -> Self {
        let mut header = Header::new(identity);
        header.set_mmio64_bar(0, HECI_MMIO_LEN as u32, false);
        let mut mei = Self {
            header,
            hfs: Reg::default(),
            uma: Reg::default(),
            gmes: Reg::default(),
            h_gs: Reg::default(),
            specific: Latch::default(),
            firmware,
        };
        mei.reset();
        mei
    }

    fn h_gs_written(&mut self, _old: u32) {
        if self.h_gs.read(ME_H_GS::INIT_DONE) == 1 {
            // DRAM init done: acknowledge it and ask the BIOS to continue.
            self.hfs
                .modify(ME_HFS::BIOS_MSG_ACK::DramAck + ME_HFS::ACK_DATA::ContinueToBoot);
            self.gmes
                .modify(ME_GMES::CURRENT_STATE.val(GMES_STATE_AFTER_DID));
        }
    }
}

/// HECI MMIO circular buffer interface (MEI BAR0, 16 bytes):
/// `H_CB_WW` (+0x00), `H_CSR` (+0x04), `ME_CB_RW` (+0x08), `ME_CSR_HA` (+0x0c).
#[derive(Device, Default)]
#[device(reset = Self::reset_state)]
pub struct MeiMmio {
    #[reg(0x00, write = Self::h_cb_ww_written)]
    pub h_cb_ww: Reg<u32>,
    #[reg(0x04, read = Self::read_h_csr, write = Self::h_csr_written)]
    pub h_csr: Reg<u32, MEI_CSR::Register>,
    #[reg(0x08, ro, read = Self::read_me_cb_rw)]
    pub me_cb_rw: Reg<u32>,
    #[reg(0x0c, ro, read = Self::read_me_csr_ha)]
    pub me_csr_ha: Reg<u32, MEI_CSR::Register>,

    host_ie: bool,
    host_is: bool,
    host_rdy: bool,
    host_rst: bool,
    h_cbrp: u8,
    h_cbwp: u8,
    me_cbrp: u8,
    me_cbwp: u8,
    rx_buf: Vec<u32>,
    tx_buf: VecDeque<u32>,
    firmware: MeFirmware,
}

impl MeiMmio {
    const CB_DEPTH: u8 = 0x80;
    const CLIENT_MKHI: u8 = 0x07;
    const MKHI_GROUP_FWCAPS: u8 = 0x03;
    const MKHI_GROUP_GEN: u8 = 0xff;
    const MKHI_FWCAPS_GET_RULE: u8 = 0x02;
    const MKHI_GEN_GET_FW_VERSION: u8 = 0x02;
    const MKHI_GEN_END_OF_POST: u8 = 0x0c;

    fn reset_state(&mut self) {
        self.host_ie = false;
        self.host_is = false;
        self.host_rdy = false;
        self.host_rst = false;
        self.h_cbrp = 0;
        self.h_cbwp = 0;
        self.me_cbrp = 0;
        self.me_cbwp = 0;
        self.rx_buf.clear();
        self.tx_buf.clear();
    }

    fn h_cb_ww_written(&mut self, _old: u32) {
        if self.rx_buf.len() < usize::from(Self::CB_DEPTH) {
            self.rx_buf.push(self.h_cb_ww.get());
            self.h_cbwp = self.h_cbwp.wrapping_add(1) % Self::CB_DEPTH;
        }
    }

    fn read_h_csr(&mut self) -> u32 {
        (MEI_CSR::IE.val(u32::from(self.host_ie))
            + MEI_CSR::IS.val(u32::from(self.host_is))
            + MEI_CSR::RDY.val(u32::from(self.host_rdy))
            + MEI_CSR::RST.val(u32::from(self.host_rst))
            + MEI_CSR::CBRP.val(u32::from(self.h_cbrp))
            + MEI_CSR::CBWP.val(u32::from(self.h_cbwp))
            + MEI_CSR::CBD.val(u32::from(Self::CB_DEPTH)))
        .value
    }

    fn read_me_csr_ha(&mut self) -> u32 {
        (MEI_CSR::IS.val(u32::from(!self.tx_buf.is_empty()))
            + MEI_CSR::RDY::SET
            + MEI_CSR::CBRP.val(u32::from(self.me_cbrp))
            + MEI_CSR::CBWP.val(u32::from(self.me_cbwp))
            + MEI_CSR::CBD.val(u32::from(Self::CB_DEPTH)))
        .value
    }

    fn read_me_cb_rw(&mut self) -> u32 {
        if let Some(word) = self.tx_buf.pop_front() {
            self.me_cbrp = self.me_cbrp.wrapping_add(1) % Self::CB_DEPTH;
            word
        } else {
            0
        }
    }

    fn h_csr_written(&mut self, _old: u32) {
        self.host_ie = self.h_csr.is_set(MEI_CSR::IE);
        if self.h_csr.is_set(MEI_CSR::IS) {
            self.host_is = false;
        }
        self.host_rdy = self.h_csr.is_set(MEI_CSR::RDY);
        self.host_rst = self.h_csr.is_set(MEI_CSR::RST);

        if self.host_rst {
            self.h_cbrp = 0;
            self.h_cbwp = 0;
            self.me_cbrp = 0;
            self.me_cbwp = 0;
            self.host_is = false;
            self.rx_buf.clear();
            self.tx_buf.clear();
            return;
        }

        if self.h_csr.is_set(MEI_CSR::IG) && !self.rx_buf.is_empty() {
            let mut offset = 0;
            while offset < self.rx_buf.len() {
                let hdr = self.rx_buf[offset];
                let byte_len = ((hdr >> 16) & 0x1ff) as usize;
                let total_dwords = 1 + byte_len.div_ceil(4);
                if offset + total_dwords > self.rx_buf.len() {
                    break;
                }
                let frame = self.rx_buf[offset..offset + total_dwords].to_vec();
                offset += total_dwords;
                if hdr & (1 << 31) != 0 {
                    self.handle_message(&frame);
                }
            }
            if offset > 0 {
                self.rx_buf.drain(..offset);
                self.h_cbrp = self.h_cbrp.wrapping_add(offset as u8) % Self::CB_DEPTH;
            }
        }
    }

    fn push_response(&mut self, client_addr: u8, host_addr: u8, payload: &[u8]) {
        let len = payload.len() as u32;
        let hdr = u32::from(client_addr)
            | (u32::from(host_addr) << 8)
            | ((len & 0x1ff) << 16)
            | (1 << 31);
        self.tx_buf.push_back(hdr);
        self.me_cbwp = self.me_cbwp.wrapping_add(1) % Self::CB_DEPTH;
        for chunk in payload.chunks(4) {
            let mut bytes = [0u8; 4];
            bytes[..chunk.len()].copy_from_slice(chunk);
            self.tx_buf.push_back(u32::from_le_bytes(bytes));
            self.me_cbwp = self.me_cbwp.wrapping_add(1) % Self::CB_DEPTH;
        }
        self.host_is = true;
    }

    fn handle_message(&mut self, msg: &[u32]) {
        let mei_hdr = msg[0];
        let client_addr = (mei_hdr & 0xff) as u8;
        let host_addr = ((mei_hdr >> 8) & 0xff) as u8;
        let body = &msg[1..];

        if client_addr == Self::CLIENT_MKHI && !body.is_empty() {
            let mkhi = body[0];
            let group_id = (mkhi & 0xff) as u8;
            let command = ((mkhi >> 8) & 0x7f) as u8;
            let rsp_mkhi = u32::from(group_id) | (u32::from(command | 0x80) << 8);
            let mut payload = rsp_mkhi.to_le_bytes().to_vec();

            match (group_id, command) {
                (Self::MKHI_GROUP_GEN, Self::MKHI_GEN_GET_FW_VERSION) => {
                    for val in self.firmware.versions() {
                        payload.extend_from_slice(&val.to_le_bytes());
                    }
                }
                (Self::MKHI_GROUP_FWCAPS, Self::MKHI_FWCAPS_GET_RULE) => {
                    let rule_id = body.get(1).copied().unwrap_or(0);
                    payload.extend_from_slice(&rule_id.to_le_bytes());
                    payload.push(4); // rule_data_len
                    payload.extend_from_slice(&0u32.to_le_bytes());
                }
                (Self::MKHI_GROUP_GEN, Self::MKHI_GEN_END_OF_POST) => {
                    payload.extend_from_slice(&0u32.to_le_bytes()); // action = continue
                }
                _ => {
                    // Unrecognized MKHI command: return non-zero failure status (result = byte 3 = 0xff)
                    // rather than silently faking success.
                    payload[3] = 0xff;
                    payload.extend_from_slice(&0u32.to_le_bytes());
                }
            }
            self.push_response(client_addr, host_addr, &payload);
        }
    }
}

/// Bytes behind BAR0.
const HECI_MMIO_LEN: u64 = 16;

/// One Host Embedded Controller Interface: its PCI function and the message
/// buffers behind BAR0.
pub struct Heci {
    /// Names the message buffers in the log and in snapshots.
    label: &'static str,
    function: Mei,
    mmio: MeiMmio,
}

impl Heci {
    pub fn new(label: &'static str, identity: Identity, firmware: MeFirmware) -> Self {
        Self {
            label,
            function: Mei::new(identity, firmware),
            mmio: MeiMmio {
                firmware,
                ..MeiMmio::default()
            },
        }
    }
}

impl PciEndpoint for Heci {
    fn label(&self) -> &'static str {
        self.label
    }

    fn config(&self) -> &Header {
        &self.function.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.function
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        Some((self.function.header.mmio64_base(0)?, HECI_MMIO_LEN))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(&mut self.mmio)
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::Width;

    #[test]
    fn mei_acknowledges_dram_init_done() {
        let id = Identity::intel(0x1c3a, 4, 0x07_80_00, 0x80);
        let mut mei = Mei::new(id, MeFirmware::Me7);
        assert_eq!(mei.read(0x40, Width::B4) & 0xf, 5);
        assert_ne!(mei.read(0x44, Width::B4) & 1 << 16, 0);
        mei.write(0x4c, Width::B4, 1 << 28 | 0x1fe0);
        let hfs = mei.read(0x40, Width::B4);
        assert_eq!(hfs >> 28, 1);
        assert_eq!(hfs >> 25 & 7, 7);
        assert_eq!(mei.read(0x48, Width::B4), 0x390b_0006);
        // BAR0 is a 16-byte 64-bit memory BAR.
        mei.write(0x10, Width::B4, 0xffff_ffff);
        assert_eq!(mei.read(0x10, Width::B4), 0xffff_fff4);
    }

    #[test]
    fn mei_mmio_serves_mkhi_get_fw_version_and_end_of_post() {
        let mut mmio = MeiMmio::default();
        // ME_CSR_HA reports ME_RDY_HRA = 1 and depth = 0x80.
        let me_csr = mmio.read(0x0c, Width::B4) as u32;
        assert_ne!(me_csr & (1 << 3), 0);
        assert_eq!(me_csr >> 24, 0x80);

        // Send MKHI GET_FW_VERSION (client 0x07, host 0x01, len 4, msg_complete).
        let hdr = 0x8004_0107u32;
        let mkhi = 0x0000_02ffu32; // group 0xff (GEN), cmd 0x02 (GET_FW_VERSION)
        mmio.write(0x00, Width::B4, u64::from(hdr));
        mmio.write(0x00, Width::B4, u64::from(mkhi));
        // Ring H_IG (bit 2) with H_RDY (bit 3).
        mmio.write(0x04, Width::B4, (1 << 3) | (1 << 2));

        let rsp_hdr = mmio.read(0x08, Width::B4) as u32;
        assert_eq!(rsp_hdr & 0xffff, 0x0107);
        assert_eq!((rsp_hdr >> 16) & 0x1ff, 20); // 4-byte MKHI + 16-byte version
        let rsp_mkhi = mmio.read(0x08, Width::B4) as u32;
        assert_eq!(rsp_mkhi, 0x0000_82ff); // response bit 7 set on command
        for _ in 0..4 {
            let _ = mmio.read(0x08, Width::B4);
        }

        // Send MKHI END_OF_POST (group 0xff, cmd 0x0c).
        mmio.write(0x00, Width::B4, u64::from(hdr));
        mmio.write(0x00, Width::B4, 0x0000_0cff);
        mmio.write(0x04, Width::B4, (1 << 3) | (1 << 2));
        let eop_hdr = mmio.read(0x08, Width::B4) as u32;
        assert_eq!((eop_hdr >> 16) & 0x1ff, 8);
        assert_eq!(mmio.read(0x08, Width::B4) as u32, 0x0000_8cff);
        assert_eq!(mmio.read(0x08, Width::B4) as u32, 0);
    }
}
