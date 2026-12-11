//! Intel 6-series PCH (Cougar Point, BD82x6x) devices that the ICH model
//! does not have: the Management Engine interface and the HPET.
//!
//! The rest of the PCH (LPC, RCBA, SPI, SMBus, power management, legacy PC
//! devices) is [`IchSouthbridge`](crate::ich::IchSouthbridge) with
//! [`IchGeneration::Pch6`](crate::ich::IchGeneration::Pch6).

use std::collections::VecDeque;

use femu_bus::{Clock, Device, Latch, Reg};
use femu_pci::{Bdf, Header, Identity};
use tock_registers::register_bitfields;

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

/// HFS of an ME 7 firmware in its normal working state with initialisation
/// complete and no errors.
const HFS_NORMAL: u32 = 0x0000_0245;
/// GMES as the X220's firmware reports it before DRAM init done (ICC
/// programmed, power-on PM event, progress code 3, CPU-replaced not valid).
const GMES_BEFORE_DID: u32 = 0x3900_0006;
/// The current-state the firmware moves to once DRAM init done arrived.
const GMES_STATE_AFTER_DID: u32 = 0x0b;
/// UMA the ME firmware asks the BIOS to reserve, in MiB.
const UMA_MIB: u32 = 32;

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
    #[reg(0x40, ro, reset = HFS_NORMAL)]
    pub hfs: Reg<u32, ME_HFS::Register>,
    /// UMA request: bit 31 always set, bit 16 valid, bits 5:0 size in MiB.
    #[reg(0x44, ro, reset = 1 << 31 | 1 << 16 | UMA_MIB)]
    pub uma: Reg<u32>,
    #[reg(0x48, ro, reset = GMES_BEFORE_DID)]
    pub gmes: Reg<u32, ME_GMES::Register>,
    #[reg(0x4c, write = Self::h_gs_written)]
    pub h_gs: Reg<u32, ME_H_GS::Register>,
    #[block(0x50, len = 0xb0)]
    pub specific: Latch<0xb0>,
}

impl Mei {
    pub fn new(identity: Identity) -> Self {
        let mut header = Header::new(identity);
        header.set_mmio64_bar(0, 16, false);
        let mut mei = Self {
            header,
            hfs: Reg::default(),
            uma: Reg::default(),
            gmes: Reg::default(),
            h_gs: Reg::default(),
            specific: Latch::default(),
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
#[derive(Device)]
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
}

impl Default for MeiMmio {
    fn default() -> Self {
        Self::new()
    }
}

impl MeiMmio {
    const CB_DEPTH: u8 = 0x80;
    const CLIENT_MKHI: u8 = 0x07;
    const MKHI_GROUP_FWCAPS: u8 = 0x03;
    const MKHI_GROUP_GEN: u8 = 0xff;
    const MKHI_FWCAPS_GET_RULE: u8 = 0x02;
    const MKHI_GEN_GET_FW_VERSION: u8 = 0x02;
    const MKHI_GEN_END_OF_POST: u8 = 0x0c;

    pub fn new() -> Self {
        let mut mmio = Self {
            h_cb_ww: Reg::default(),
            h_csr: Reg::default(),
            me_cb_rw: Reg::default(),
            me_csr_ha: Reg::default(),
            host_ie: false,
            host_is: false,
            host_rdy: false,
            host_rst: false,
            h_cbrp: 0,
            h_cbwp: 0,
            me_cbrp: 0,
            me_cbwp: 0,
            rx_buf: Vec::new(),
            tx_buf: VecDeque::new(),
        };
        mmio.reset();
        mmio
    }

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
                    // ME 7.1.21.1134 (code + recovery versions, 16 bytes).
                    for val in [1u16, 7, 1134, 21, 1, 7, 1134, 21] {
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
                    // Generic success with 4 zero bytes of data.
                    payload.extend_from_slice(&0u32.to_le_bytes());
                }
            }
            self.push_response(client_addr, host_addr, &payload);
        }
    }
}

/// High Precision Event Timer at 0xFED0_0000 (enabled by RCBA HPTC).
///
/// The main counter runs at 14.31818 MHz from the machine clock while
/// enabled. Timer 0 supports legacy IRQ0 replacement in 32-bit mode.
/// Other comparators retain programmed values without generating interrupts.
#[derive(Device)]
#[device(reset = Self::reset_state)]
pub struct Hpet {
    /// General capabilities: 69.841279 ns period, 64-bit, legacy
    /// replacement capable, Intel vendor ID.
    #[reg(0x00, ro, reset = 0x0429_b17f_8086_a701)]
    pub capabilities: Reg<u64>,
    #[block(0x08, len = 0x08)]
    pub reserved: Latch<0x08>,
    /// General configuration: bit 0 enables the main counter.
    #[reg(0x10, mask = 0x3, write = Self::configuration_written)]
    pub configuration: Reg<u64>,
    #[block(0x18, len = 0x08)]
    pub reserved_18: Latch<0x08>,
    #[reg(0x20, w1c = 0xff)]
    pub interrupt_status: Reg<u64>,
    #[block(0x28, len = 0xc8)]
    pub reserved_28: Latch<0xc8>,
    #[reg(0xf0, read = Self::read_counter, write = Self::counter_written)]
    pub counter: Reg<u64>,
    #[block(0xf8, len = 8)]
    reserved_f8: Latch<8>,
    #[reg(0x100, reset = 0x10, mask = 0x3f4e)]
    timer0: Reg<u32>,
    #[reg(0x108, reset = 0xffff_ffff, write = Self::timer0_written)]
    comparator: Reg<u32>,
    #[block(0x110, len = 0x2f0)]
    pub timers: Latch<0x2f0>,
    deadline: Option<u64>,
    period: u32,

    timer_count: u8,
    clock: Clock,
    /// Counter value at `since`, the clock time it was last started or set.
    base: u64,
    since: u64,
}

impl Hpet {
    pub const BASE: u64 = 0xfed0_0000;
    pub const LEN: u64 = 0x400;
    /// Counter ticks per second.
    const HZ: u128 = 14_318_180;

    pub fn new(clock: Clock) -> Self {
        Self::with_timers(clock, 8)
    }

    pub(crate) fn ich7(clock: Clock) -> Self {
        Self::with_timers(clock, 3)
    }

    fn with_timers(clock: Clock, timer_count: u8) -> Self {
        let mut hpet = Self {
            timer_count,
            capabilities: Reg::default(),
            reserved: Latch::default(),
            configuration: Reg::default(),
            reserved_18: Latch::default(),
            interrupt_status: Reg::default(),
            reserved_28: Latch::default(),
            counter: Reg::default(),
            reserved_f8: Latch::default(),
            timer0: Reg::default(),
            comparator: Reg::default(),
            deadline: None,
            period: 0,
            timers: Latch::default(),
            clock,
            base: 0,
            since: 0,
        };
        hpet.reset();
        hpet
    }

    fn enabled(&self) -> bool {
        self.configuration.get() & 1 != 0
    }

    fn reset_state(&mut self) {
        let count = u64::from(self.timer_count - 1);
        let caps = self.capabilities.get() & !0x1f00;
        self.capabilities.set(caps | count << 8);
        self.base = 0;
        self.since = 0;
        self.deadline = None;
        self.period = 0;
    }

    fn timer0_written(&mut self, _old: u32) {
        let cfg = self.timer0.get();
        let value = self.comparator.get();
        // In periodic mode SETVAL loads the initial absolute expiry. A
        // subsequent write changes the reload interval, not that expiry.
        if cfg & 8 == 0 || cfg & 0x40 != 0 {
            let now = self.now();
            self.deadline = Some(now.wrapping_add(u64::from(value.wrapping_sub(now as u32))));
            self.timer0.set(cfg & !0x40);
        }
        self.period = if cfg & 8 != 0 { value } else { 0 };
        if let Some(deadline) = self.deadline {
            self.comparator.set(deadline as u32);
        }
    }

    /// None selects the PIT. In legacy mode the comparator replaces the
    /// PIT even while its own interrupt output is masked.
    pub(crate) fn legacy_irq0(&mut self) -> Option<bool> {
        if self.configuration.get() & 2 == 0 {
            return None;
        }
        let now = self.now();
        if self.enabled()
            && let Some(at) = self.deadline
            && now >= at
        {
            let period = u64::from(self.period);
            self.deadline = if period == 0 {
                None
            } else {
                let next = now.wrapping_add(period - (now - at) % period);
                self.comparator.set(next as u32);
                Some(next)
            };
            return Some(self.timer0.get() & 4 != 0);
        }
        Some(false)
    }

    fn now(&self) -> u64 {
        if !self.enabled() {
            return self.base;
        }
        let elapsed = u128::from(self.clock.now().saturating_sub(self.since));
        self.base
            .wrapping_add((elapsed * Self::HZ / 1_000_000_000) as u64)
    }

    fn read_counter(&mut self) -> u64 {
        self.now()
    }

    fn counter_written(&mut self, _old: u64) {
        self.base = self.counter.get();
        self.since = self.clock.now();
    }

    fn configuration_written(&mut self, old: u64) {
        let was_enabled = old & 1 != 0;
        if was_enabled != self.enabled() {
            // Freeze or restart the counter where it is.
            let now = if was_enabled {
                let elapsed = u128::from(self.clock.now().saturating_sub(self.since));
                self.base
                    .wrapping_add((elapsed * Self::HZ / 1_000_000_000) as u64)
            } else {
                self.base
            };
            self.base = now;
            self.since = self.clock.now();
        }
    }
}

impl std::fmt::Debug for Hpet {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Hpet")
            .field("counter", &self.now())
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::Width;

    #[test]
    fn mei_acknowledges_dram_init_done() {
        let mut mei = Mei::new(Identity {
            vendor: 0x8086,
            device: 0x1c3a,
            revision: 4,
            class: 0x07_80_00,
            header_type: 0x80,
        });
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
        let mut mmio = MeiMmio::new();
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

    #[test]
    fn timer_zero_uses_the_first_deadline_then_the_period() {
        let clock = Clock::new();
        let mut hpet = Hpet::ich7(clock.clone());
        assert_eq!(hpet.legacy_irq0(), None);
        hpet.write(0x100, Width::B4, 0x14c); // enable periodic, SETVAL, 32-bit
        hpet.write(0x108, Width::B4, 2000);
        hpet.write(0x108, Width::B4, 1000);
        hpet.write(0x10, Width::B4, 3);
        clock.advance(100_000); // 1431 ticks
        assert_eq!(hpet.legacy_irq0(), Some(false));
        clock.advance(50_000); // 2147 ticks
        assert_eq!(hpet.legacy_irq0(), Some(true));
        assert_eq!(hpet.legacy_irq0(), Some(false));
        assert_eq!(hpet.read(0x108, Width::B4), 3000);
        clock.advance(100_000);
        assert_eq!(hpet.legacy_irq0(), Some(true));
        hpet.write(0x10, Width::B4, 1);
        assert_eq!(hpet.legacy_irq0(), None);
    }

    #[test]
    fn hpet_counts_only_while_enabled() {
        let clock = Clock::new();
        let mut hpet = Hpet::new(clock.clone());
        clock.advance(1_000_000);
        assert_eq!(hpet.read(0xf0, Width::B4), 0);
        hpet.write(0x10, Width::B4, 1);
        clock.advance(1_000_000); // 1 ms
        assert_eq!(hpet.read(0xf0, Width::B4), 14_318);
        hpet.write(0x10, Width::B4, 0);
        clock.advance(1_000_000);
        assert_eq!(hpet.read(0xf0, Width::B4), 14_318);
        hpet.reset();
        assert_eq!(hpet.read(0xf0, Width::B4), 0);
    }
}
