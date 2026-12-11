//! Intel 6-series PCH (Cougar Point, BD82x6x) devices that the ICH model
//! does not have: the Management Engine interface and the HPET.
//!
//! The rest of the PCH (LPC, RCBA, SPI, SMBus, power management, legacy PC
//! devices) is [`IchSouthbridge`](crate::ich::IchSouthbridge) with
//! [`IchGeneration::Pch6`](crate::ich::IchGeneration::Pch6).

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

/// High Precision Event Timer at 0xFED0_0000 (enabled by RCBA HPTC).
///
/// The main counter runs at 14.31818 MHz from the machine clock while
/// enabled. Comparators hold what firmware writes but do not interrupt.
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
    #[block(0xf8, len = 0x308)]
    pub timers: Latch<0x308>,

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
