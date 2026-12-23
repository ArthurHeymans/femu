//! Strict SDHCI host controller model over [`femu_bus::DmaBus`].

use std::any::Any;

use femu_bus::{
    Clock, Device, DeviceViolation, DmaBus, DmaConfig, DmaContext, MmioPeripheral, Ram, Reg, Width,
};
use femu_pci::{
    Bdf, EndpointViolation, Header, Identity, PciDma, PciEndpoint, PcieFunction, QuiesceIssue,
};

use tock_registers::fields::FieldValue;
use tock_registers::register_bitfields;

use crate::card::{Card, CardResponse};
use crate::violation::Violation;

/// Standard SDHCI MMIO window size (4 KiB, registers at 0x00..0x100).
pub const SDHCI_MMIO_LEN: u64 = 0x1000;

register_bitfields![u8,
    HostControl [
        DMA_SELECT OFFSET(3) NUMBITS(2) [
            Sdma = 0,
            Adma2 = 2,
            Adma2Bits64 = 3,
        ],
    ],
    PowerControl [
        BUS_POWER OFFSET(0) NUMBITS(1) [],
        VOLTAGE OFFSET(1) NUMBITS(3) [],
    ],
    SoftwareReset [
        ALL OFFSET(0) NUMBITS(1) [],
        CMD OFFSET(1) NUMBITS(1) [],
        DATA OFFSET(2) NUMBITS(1) [],
    ],
];

register_bitfields![u16,
    BlockSize [
        TRANSFER OFFSET(0) NUMBITS(12) [],
        SDMA_BOUNDARY OFFSET(12) NUMBITS(3) [],
    ],
    TransferMode [
        DMA_EN OFFSET(0) NUMBITS(1) [],
        BLOCK_COUNT_EN OFFSET(1) NUMBITS(1) [],
        AUTO_CMD12 OFFSET(2) NUMBITS(1) [],
        MULTI_BLOCK OFFSET(5) NUMBITS(1) [],
    ],
    Command [
        RESPONSE OFFSET(0) NUMBITS(2) [
            /// The card holds DAT0 low while it is busy.
            Short48Busy = 3,
        ],
        DATA_PRESENT OFFSET(5) NUMBITS(1) [],
        INDEX OFFSET(8) NUMBITS(6) [],
    ],
    ClockControl [
        INTERNAL_EN OFFSET(0) NUMBITS(1) [],
        INTERNAL_STABLE OFFSET(1) NUMBITS(1) [],
        SD_CLOCK_EN OFFSET(2) NUMBITS(1) [],
        /// Bits 9:8 of the version 3.00 divider.
        DIVIDER_HIGH OFFSET(6) NUMBITS(2) [],
        DIVIDER OFFSET(8) NUMBITS(8) [],
    ],
];

register_bitfields![u32,
    /// First word of an ADMA2 descriptor.
    AdmaDescriptor [
        VALID OFFSET(0) NUMBITS(1) [],
        END OFFSET(1) NUMBITS(1) [],
        ACTION OFFSET(4) NUMBITS(2) [
            Nop = 0,
            Transfer = 2,
            Link = 3,
        ],
        /// Zero means 64 KiB.
        LENGTH OFFSET(16) NUMBITS(16) [],
    ],
    PresentState [
        CMD_INHIBIT OFFSET(0) NUMBITS(1) [],
        DAT_INHIBIT OFFSET(1) NUMBITS(1) [],
        DAT_ACTIVE OFFSET(2) NUMBITS(1) [],
        WRITE_ACTIVE OFFSET(8) NUMBITS(1) [],
        READ_ACTIVE OFFSET(9) NUMBITS(1) [],
        BUFFER_WRITE_EN OFFSET(10) NUMBITS(1) [],
        BUFFER_READ_EN OFFSET(11) NUMBITS(1) [],
        CARD_INSERTED OFFSET(16) NUMBITS(1) [],
        CARD_STABLE OFFSET(17) NUMBITS(1) [],
        CARD_DETECT_PIN OFFSET(18) NUMBITS(1) [],
        WRITE_ENABLED OFFSET(19) NUMBITS(1) [],
        DAT_LEVEL OFFSET(20) NUMBITS(4) [],
    ],
    /// `INT_STATUS`. The enable registers have the same layout.
    Interrupt [
        CMD_COMPLETE OFFSET(0) NUMBITS(1) [],
        TRANSFER_COMPLETE OFFSET(1) NUMBITS(1) [],
        DMA OFFSET(3) NUMBITS(1) [],
        BUFFER_WRITE_READY OFFSET(4) NUMBITS(1) [],
        BUFFER_READ_READY OFFSET(5) NUMBITS(1) [],
        ERROR OFFSET(15) NUMBITS(1) [],
        /// Every error, which `ERROR` summarises.
        ERRORS OFFSET(16) NUMBITS(16) [],
        CMD_ERRORS OFFSET(16) NUMBITS(4) [],
        CMD_TIMEOUT OFFSET(16) NUMBITS(1) [],
        CMD_CRC OFFSET(17) NUMBITS(1) [],
        DATA_ERRORS OFFSET(20) NUMBITS(3) [],
        DATA_TIMEOUT OFFSET(20) NUMBITS(1) [],
        DATA_CRC OFFSET(21) NUMBITS(1) [],
        ADMA_ERROR OFFSET(25) NUMBITS(1) [],
    ],
];

// ADMA_ERROR (0x54) codes
const ADMA_ERR_ST_STOP: u8 = 0x01;
const ADMA_ERR_ST_FETCH: u8 = 0x03;
const ADMA_ERR_LENGTH_MISMATCH: u8 = 0x04;

// CAPABILITIES (0x40) bits
pub const CAP_SUPPORT_8BIT: u32 = 1 << 18;
pub const CAP_SUPPORT_ADMA2: u32 = 1 << 19;
pub const CAP_SUPPORT_HIGHSPEED: u32 = 1 << 21;
pub const CAP_SUPPORT_SDMA: u32 = 1 << 22;
pub const CAP_SUPPORT_3V3: u32 = 1 << 24;
pub const CAP_SUPPORT_3V0: u32 = 1 << 25;
pub const CAP_SUPPORT_1V8: u32 = 1 << 26;
pub const CAP_SUPPORT_64BIT: u32 = 1 << 28;

/// Controller bus attachment personality.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SdhciPersonality {
    /// PCI SDHCI controller (Class 0x08, Subclass 0x05, ProgIF 0x01).
    Pci { vendor: u16, device: u16 },
    /// Platform-described MMIO controller (e.g. AMD FCH `AMDI0040`/`AMDI0041` eMMC).
    Mmio,
}

/// Fault injection knobs for the SDHCI host controller itself.
#[derive(Debug, Clone, Default)]
pub struct HostFaults {
    /// Refuse to assert `INTERNAL_CLK_STABLE` when requested SD clock > 25 MHz.
    pub fail_high_speed_clock: bool,
    /// Number of upcoming commands that fail with `CMD_TIMEOUT` (leaving `CMD_INHIBIT` set).
    pub inject_cmd_timeout: u32,
    /// Number of upcoming commands that fail with `CMD_CRC`.
    pub inject_cmd_crc: u32,
    /// Number of upcoming data transfers that fail with `DATA_TIMEOUT` (leaving `DAT_INHIBIT` set).
    pub inject_data_timeout: u32,
    /// Number of upcoming data transfers that fail with `DATA_CRC`.
    pub inject_data_crc: u32,
}

/// Configuration for an [`SdhciController`].
#[derive(Debug, Clone)]
pub struct SdhciConfig {
    pub personality: SdhciPersonality,
    /// SDHCI spec version (`1` = v2.00, `2` = v3.00).
    pub spec_version: u8,
    pub vendor_version: u8,
    /// Base clock frequency in MHz (stored in `CAPABILITIES[15:8]`).
    pub base_clock_mhz: u8,
    /// Raw `CAPABILITIES` (0x40) flags above bit 15.
    pub capabilities_flags: u32,
    /// Raw `CAPABILITIES_1` (0x44).
    pub capabilities_1: u32,
    /// Whether `PRESENT_STATE.CARD_INSERTED`/`CARD_STABLE` reflect card presence.
    /// Non-removable eMMC controllers (like AMD FCH) often leave CD unwired (`false`).
    pub card_detect_wired: bool,
    /// Virtual-time delay for `INTERNAL_CLK_STABLE` after `INTERNAL_CLK_EN=1`.
    pub clock_stable_delay_ns: u64,
    /// Virtual-time delay for `SOFTWARE_RESET` bits to self-clear.
    pub reset_delay_ns: u64,
    /// Virtual-time latency for command completion.
    pub cmd_latency_ns: u64,
    /// Virtual-time latency for DMA transfer completion.
    pub data_latency_ns: u64,
    pub faults: HostFaults,
}

impl SdhciConfig {
    /// Standard PCI SDHCI v3.00 controller (e.g. QEMU/Intel/BayHub PCI SD reader).
    pub fn pci_v3() -> Self {
        Self {
            personality: SdhciPersonality::Pci {
                vendor: 0x1b36,
                device: 0x0007,
            },
            spec_version: 2, // SDHCI 3.00
            vendor_version: 0x01,
            base_clock_mhz: 200,
            capabilities_flags: CAP_SUPPORT_ADMA2
                | CAP_SUPPORT_HIGHSPEED
                | CAP_SUPPORT_SDMA
                | CAP_SUPPORT_3V3
                | CAP_SUPPORT_3V0
                | CAP_SUPPORT_1V8,
            capabilities_1: 0,
            card_detect_wired: true,
            clock_stable_delay_ns: 200_000, // 200 us
            reset_delay_ns: 50_000,         // 50 us
            cmd_latency_ns: 10_000,         // 10 us
            data_latency_ns: 50_000,        // 50 us
            faults: HostFaults::default(),
        }
    }

    /// Legacy PCI SDHCI v2.00 controller (8-bit power-of-2 divider, 50 MHz base clock).
    pub fn pci_v2() -> Self {
        Self {
            personality: SdhciPersonality::Pci {
                vendor: 0x1180, // Ricoh-style SDHCI 2.0
                device: 0xe822,
            },
            spec_version: 1, // SDHCI 2.00
            vendor_version: 0x02,
            base_clock_mhz: 50,
            capabilities_flags: CAP_SUPPORT_HIGHSPEED | CAP_SUPPORT_SDMA | CAP_SUPPORT_3V3,
            capabilities_1: 0,
            card_detect_wired: true,
            clock_stable_delay_ns: 250_000,
            reset_delay_ns: 50_000,
            cmd_latency_ns: 10_000,
            data_latency_ns: 50_000,
            faults: HostFaults::default(),
        }
    }

    /// AMD FCH MMIO eMMC controller (`AMDI0040` / `AMDI0041`, 1.8V + 3.3V, unwired card-detect).
    pub fn amd_fch_emmc() -> Self {
        Self {
            personality: SdhciPersonality::Mmio,
            spec_version: 2, // SDHCI 3.00
            vendor_version: 0x10,
            base_clock_mhz: 200,
            capabilities_flags: CAP_SUPPORT_8BIT
                | CAP_SUPPORT_ADMA2
                | CAP_SUPPORT_HIGHSPEED
                | CAP_SUPPORT_SDMA
                | CAP_SUPPORT_3V3
                | CAP_SUPPORT_1V8,
            capabilities_1: 0,
            card_detect_wired: false, // non-removable eMMC: CD pin not wired
            clock_stable_delay_ns: 200_000,
            reset_delay_ns: 50_000,
            cmd_latency_ns: 10_000,
            data_latency_ns: 50_000,
            faults: HostFaults::default(),
        }
    }

    fn capabilities_word(&self) -> u32 {
        // Timeout clock 50 MHz (bit 7 = MHz, bits 5:0 = 50), base clock in bits 15:8, max_block_len=0 (512B).
        let timeout_clk = (1u32 << 7) | 50u32;
        let base_clk = u32::from(self.base_clock_mhz) << 8;
        timeout_clk | base_clk | (self.capabilities_flags & 0xffff_0000)
    }
}

#[derive(Debug)]
enum TransferDir {
    Read {
        data: Vec<u8>,
        pos: usize,
    },
    Write {
        byte_offset: u64,
        buf: Vec<u8>,
        total: usize,
    },
}

#[derive(Debug)]
struct PendingCmd {
    cmd_idx: u8,
    arg: u32,
    has_data: bool,
    needs_dat: bool,
    complete_at_ns: u64,
}

/// State machine for the SDHCI CMD line (`PRESENT_STATE.CMD_INHIBIT` is derived
/// directly from `!matches!(self, Self::Idle)`).
#[derive(Debug, Default)]
enum CmdLineState {
    #[default]
    Idle,
    Pending(PendingCmd),
    /// Fault latched `CMD_INHIBIT` until `SOFTWARE_RESET.CMD` or `ALL`.
    FaultInhibited,
}

/// State machine for the SDHCI DAT line (`PRESENT_STATE.DAT_INHIBIT` is derived
/// directly from `!matches!(self, Self::Idle)`).
#[derive(Debug, Default)]
enum DataLineState {
    #[default]
    Idle,
    /// Reserved by an in-flight data or R1b command prior to data phase start.
    BusyForCommand,
    /// Waiting to run DMA (SDMA or ADMA2) at `ready_at_ns`.
    DmaScheduled {
        cmd: u8,
        dir: TransferDir,
        auto_cmd12: bool,
        ready_at_ns: u64,
    },
    /// SDMA paused at a buffer boundary; waiting for guest to rewrite `SDMA_ADDR`.
    SdmaBoundaryPaused {
        cmd: u8,
        dir: TransferDir,
        auto_cmd12: bool,
    },
    /// PIO transfer in progress via `BUFFER_DATA` (0x20).
    Pio {
        dir: TransferDir,
        block_size: usize,
        block_pos: usize,
        auto_cmd12: bool,
    },
    /// Fault latched `DAT_INHIBIT` until `SOFTWARE_RESET.DATA` or `ALL`.
    FaultInhibited,
}

/// The registers that a full reset clears.
#[derive(Default)]
struct Registers {
    sdma_addr: u32,
    block_size: Reg<u16, BlockSize::Register>,
    block_count: u16,
    argument: u32,
    transfer_mode: Reg<u16, TransferMode::Register>,
    command: Reg<u16, Command::Register>,
    response: [u32; 4],
    host_control: Reg<u8, HostControl::Register>,
    power_control: Reg<u8, PowerControl::Register>,
    block_gap_control: u8,
    wakeup_control: u8,
    clock_control: Reg<u16, ClockControl::Register>,
    timeout_control: u8,
    software_reset: Reg<u8, SoftwareReset::Register>,
    int_status: Reg<u32, Interrupt::Register>,
    int_enable: u32,
    signal_enable: u32,
    acmd_error: u16,
    host_control2: u16,
    adma_error: u8,
    adma_addr: u64,
}

/// Strict SDHCI controller with pluggable [`Card`] and [`DmaBus`].
pub struct SdhciController {
    pub config: SdhciConfig,
    pub pci: Option<PcieFunction>,
    clock: Clock,
    dma: DmaBus,
    card: Option<Card>,
    violations: Vec<Violation>,

    regs: Registers,

    // Separate CMD and DAT line state machines (CMD_INHIBIT / DAT_INHIBIT derived)
    cmd_state: CmdLineState,
    data_state: DataLineState,
    clock_stable_at_ns: Option<u64>,
    reset_clear_at_ns: Option<u64>,

    // Telemetry
    pub sdma_boundary_interrupts: u64,
    pub pio_bytes_transferred: u64,
    pub adma2_transfers: u64,
    pub resets_performed: u64,
}

impl SdhciController {
    pub fn new(config: SdhciConfig, clock: Clock, card: Option<Card>) -> Self {
        let pci = match config.personality {
            SdhciPersonality::Pci { vendor, device } => {
                let mut f = PcieFunction::new(Identity {
                    vendor,
                    device,
                    revision: 0x00,
                    class: 0x08_05_01, // Base System Peripheral / SD Host Controller / DMA
                    header_type: 0,
                });
                f.header.set_mmio_bar(0, SDHCI_MMIO_LEN as u32);
                Some(f)
            }
            SdhciPersonality::Mmio => None,
        };
        let dma_cfg = if config.capabilities_flags & CAP_SUPPORT_64BIT != 0 {
            DmaConfig::BIT64
        } else {
            DmaConfig::BIT32
        };
        Self {
            config,
            pci,
            clock,
            dma: DmaBus::new(dma_cfg),
            card,
            violations: Vec::new(),
            regs: Registers::default(),
            cmd_state: CmdLineState::Idle,
            data_state: DataLineState::Idle,
            clock_stable_at_ns: None,
            reset_clear_at_ns: None,
            sdma_boundary_interrupts: 0,
            pio_bytes_transferred: 0,
            adma2_transfers: 0,
            resets_performed: 0,
        }
    }

    pub fn card(&self) -> Option<&Card> {
        self.card.as_ref()
    }

    pub fn card_mut(&mut self) -> Option<&mut Card> {
        self.card.as_mut()
    }

    pub fn pci_command(&self) -> u16 {
        self.pci.as_ref().map_or(0, |f| f.header.command.get())
    }

    pub fn mmio_window(&self) -> Option<(u64, u64)> {
        let f = self.pci.as_ref()?;
        if f.header.command.get() & 0x02 == 0 {
            return None;
        }
        let base = u64::from(f.header.bar[0].get() & !0xf);
        (base != 0).then_some((base, SDHCI_MMIO_LEN))
    }

    pub fn assign_pci_bar(&mut self, next_mmio32: &mut u64) {
        if let Some(f) = &mut self.pci {
            let base = (*next_mmio32 + (SDHCI_MMIO_LEN - 1)) & !(SDHCI_MMIO_LEN - 1);
            *next_mmio32 = base + SDHCI_MMIO_LEN;
            f.write(0x10, Width::B4, base);
            // Enable MEM only; guest driver must enable BME (bit 2).
            f.write(0x04, Width::B2, 0x0002);
        }
    }

    pub fn take_violations(&mut self) -> Vec<Violation> {
        for v in self.dma.take_violations() {
            self.violations.push(Violation::Dma(v));
        }
        std::mem::take(&mut self.violations)
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    /// Derived `PRESENT_STATE.CMD_INHIBIT` from the CMD line state machine.
    pub fn cmd_inhibit(&self) -> bool {
        !matches!(self.cmd_state, CmdLineState::Idle)
    }

    /// Derived `PRESENT_STATE.DAT_INHIBIT` from the DAT line state machine.
    pub fn dat_inhibit(&self) -> bool {
        !matches!(self.data_state, DataLineState::Idle)
    }

    /// Audit that the controller is cleanly quiesced for OS handoff.
    pub fn check_quiesced(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.cmd_inhibit() {
            errs.push("command still active (CMD_INHIBIT=1)".to_string());
        }
        if self.dat_inhibit() {
            errs.push("data transfer still active (DAT_INHIBIT=1)".to_string());
        }
        if self.regs.signal_enable != 0 {
            errs.push(format!(
                "interrupt signals still enabled (SIGNAL_ENABLE={:#x})",
                self.regs.signal_enable
            ));
        }
        if self.regs.clock_control.is_set(ClockControl::SD_CLOCK_EN) {
            errs.push(format!(
                "SD clock still enabled (CLOCK_CONTROL={:#06x})",
                self.regs.clock_control.get()
            ));
        }
        if self.regs.power_control.is_set(PowerControl::BUS_POWER) {
            errs.push(format!(
                "SD bus power still enabled (POWER_CONTROL={:#04x})",
                self.regs.power_control.get()
            ));
        }
        if self.pci.is_some() && (self.pci_command() & 0x04 != 0) {
            errs.push(format!(
                "PCI bus mastering still enabled (COMMAND={:#06x})",
                self.pci_command()
            ));
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    /// Next virtual timestamp when a timer or async transfer completes.
    pub fn next_event_ns(&self) -> Option<u64> {
        let mut next: Option<u64> = None;
        let mut consider = |t: Option<u64>| {
            if let Some(ts) = t {
                next = Some(next.map_or(ts, |cur| cur.min(ts)));
            }
        };
        consider(self.reset_clear_at_ns);
        consider(self.clock_stable_at_ns);
        if let CmdLineState::Pending(c) = &self.cmd_state {
            consider(Some(c.complete_at_ns));
        }
        if let DataLineState::DmaScheduled { ready_at_ns, .. } = &self.data_state {
            consider(Some(*ready_at_ns));
        }
        next
    }

    /// Advance virtual-time state machines and execute scheduled DMA transfers.
    pub fn process(&mut self, ram: &mut Ram) {
        let now = self.clock.now();

        if let Some(t) = self.reset_clear_at_ns
            && now >= t
        {
            self.regs.software_reset.set(0);
            self.reset_clear_at_ns = None;
        }

        if let Some(t) = self.clock_stable_at_ns
            && now >= t
        {
            let clock = &mut self.regs.clock_control;
            if clock.is_set(ClockControl::INTERNAL_EN) {
                clock.modify(ClockControl::INTERNAL_STABLE::SET);
            }
            self.clock_stable_at_ns = None;
        }

        if matches!(&self.cmd_state, CmdLineState::Pending(c) if now >= c.complete_at_ns) {
            let CmdLineState::Pending(pending) =
                std::mem::replace(&mut self.cmd_state, CmdLineState::Idle)
            else {
                unreachable!();
            };
            self.complete_command(pending, now);
        }

        if matches!(&self.data_state, DataLineState::DmaScheduled { ready_at_ns, .. } if now >= *ready_at_ns)
        {
            self.step_dma(ram);
        }
    }

    /// Latches the interrupts in `bits` that `INT_ENABLE` lets through.
    fn set_int_bits(&mut self, bits: FieldValue<u32, Interrupt::Register>) {
        let status = self.regs.int_status.get() | (bits.value & self.regs.int_enable);
        self.regs.int_status.set(status);
        self.refresh_error_summary();
    }

    /// `INT_STATUS` is write 1 to clear, except for the error summary.
    fn clear_int_status(&mut self, bits: u32) {
        let status = self.regs.int_status.get() & !bits;
        self.regs.int_status.set(status);
        self.refresh_error_summary();
    }

    fn refresh_error_summary(&mut self) {
        let status = &mut self.regs.int_status;
        let any = status.read(Interrupt::ERRORS) != 0;
        status.modify(Interrupt::ERROR.val(any.into()));
    }

    fn present_state(&self) -> u32 {
        let active = |dir: &TransferDir| match dir {
            TransferDir::Read { .. } => PresentState::READ_ACTIVE::SET,
            TransferDir::Write { .. } => PresentState::WRITE_ACTIVE::SET,
        };
        let mut state = Reg::<u32, PresentState::Register>::default();
        state.write(
            PresentState::WRITE_ENABLED::SET
                + PresentState::DAT_LEVEL.val(0xf)
                + PresentState::CMD_INHIBIT.val(self.cmd_inhibit().into())
                + PresentState::DAT_INHIBIT.val(self.dat_inhibit().into())
                + PresentState::DAT_ACTIVE.val(self.dat_inhibit().into()),
        );
        match &self.data_state {
            DataLineState::DmaScheduled { dir, .. }
            | DataLineState::SdmaBoundaryPaused { dir, .. } => state.modify(active(dir)),
            DataLineState::Pio { dir, .. } => {
                let ready = match dir {
                    TransferDir::Read { .. } => PresentState::BUFFER_READ_EN::SET,
                    TransferDir::Write { .. } => PresentState::BUFFER_WRITE_EN::SET,
                };
                state.modify(active(dir) + ready);
            }
            DataLineState::Idle | DataLineState::BusyForCommand | DataLineState::FaultInhibited => {
            }
        }
        if self.config.card_detect_wired && self.card.is_some() {
            state.modify(
                PresentState::CARD_INSERTED::SET
                    + PresentState::CARD_STABLE::SET
                    + PresentState::CARD_DETECT_PIN::SET,
            );
        }
        state.get()
    }

    /// Compute the configured SD clock frequency (Hz) from `CLOCK_CONTROL`.
    pub fn configured_clock_hz(&self) -> u32 {
        let base_hz = u32::from(self.config.base_clock_mhz) * 1_000_000;
        let clock = self.regs.clock_control;
        if !clock.is_set(ClockControl::INTERNAL_EN) {
            return 0;
        }
        let low = u32::from(clock.read(ClockControl::DIVIDER));
        let n = if self.config.spec_version >= 2 {
            (u32::from(clock.read(ClockControl::DIVIDER_HIGH)) << 8) | low
        } else {
            low
        };
        if n == 0 { base_hz } else { base_hz / (2 * n) }
    }

    fn handle_clock_write(&mut self, val: u16) {
        let prev = self.regs.clock_control;
        // INTERNAL_CLK_STABLE (bit 1) is read-only.
        let mut next = Reg::<u16, ClockControl::Register>::new(val);
        next.modify(ClockControl::INTERNAL_STABLE.val(prev.read(ClockControl::INTERNAL_STABLE)));

        if !next.is_set(ClockControl::INTERNAL_EN) {
            next.modify(ClockControl::INTERNAL_STABLE::CLEAR);
            self.clock_stable_at_ns = None;
        } else {
            if self.config.spec_version < 2 {
                let raw_div = next.read(ClockControl::DIVIDER) as u8;
                if raw_div != 0 && !raw_div.is_power_of_two() {
                    self.violations
                        .push(Violation::InvalidV2ClockDivider { raw_div });
                }
            }
            let changed = |field| prev.read(field) != next.read(field);
            if !prev.is_set(ClockControl::INTERNAL_EN)
                || changed(ClockControl::DIVIDER)
                || changed(ClockControl::DIVIDER_HIGH)
            {
                // Re-stabilize whenever internal clock turns on or divider changes.
                next.modify(ClockControl::INTERNAL_STABLE::CLEAR);
                self.regs.clock_control = next;
                let freq = self.configured_clock_hz();
                if self.config.faults.fail_high_speed_clock && freq > 25_000_000 {
                    // Fault: refuse to stabilize high-speed clock.
                    self.clock_stable_at_ns = None;
                } else {
                    self.clock_stable_at_ns = Some(
                        self.clock
                            .now()
                            .saturating_add(self.config.clock_stable_delay_ns),
                    );
                }
            }
        }

        if next.is_set(ClockControl::SD_CLOCK_EN) && !next.is_set(ClockControl::INTERNAL_STABLE) {
            self.violations.push(Violation::SdClockEnabledBeforeStable);
        }

        self.regs.clock_control = next;
    }

    fn handle_power_write(&mut self, val: u8) {
        self.regs.power_control.set(val);
        if self.regs.power_control.is_set(PowerControl::BUS_POWER) {
            let v = self.regs.power_control.read(PowerControl::VOLTAGE);
            let caps = self.config.capabilities_word();
            let supported = match v {
                7 => caps & CAP_SUPPORT_3V3 != 0,
                6 => caps & CAP_SUPPORT_3V0 != 0,
                5 => caps & CAP_SUPPORT_1V8 != 0,
                _ => false,
            };
            if !supported {
                self.violations
                    .push(Violation::UnsupportedBusVoltage { voltage_field: v });
            }
        }
    }

    fn handle_software_reset(&mut self, val: u8) {
        // The other bits are reserved.
        let bits = Reg::<u8, SoftwareReset::Register>::new(val & 0x07);
        if bits.get() == 0 {
            return;
        }
        self.resets_performed = self.resets_performed.saturating_add(1);
        let now = self.clock.now();
        self.regs.software_reset = bits;
        self.reset_clear_at_ns = Some(now.saturating_add(self.config.reset_delay_ns));

        if bits.is_set(SoftwareReset::ALL) {
            self.regs = Registers {
                software_reset: self.regs.software_reset,
                ..Registers::default()
            };
            self.cmd_state = CmdLineState::Idle;
            self.data_state = DataLineState::Idle;
            self.clock_stable_at_ns = None;
            if let Some(card) = &mut self.card {
                card.abort_transfer();
            }
            return;
        }

        if bits.is_set(SoftwareReset::CMD) {
            self.cmd_state = CmdLineState::Idle;
            self.regs
                .int_status
                .modify(Interrupt::CMD_COMPLETE::CLEAR + Interrupt::CMD_ERRORS::CLEAR);
            self.refresh_error_summary();
        }
        if bits.is_set(SoftwareReset::DATA) {
            self.data_state = DataLineState::Idle;
            if let Some(card) = &mut self.card {
                card.abort_transfer();
            }
            self.regs.int_status.modify(
                Interrupt::TRANSFER_COMPLETE::CLEAR
                    + Interrupt::DMA::CLEAR
                    + Interrupt::BUFFER_READ_READY::CLEAR
                    + Interrupt::BUFFER_WRITE_READY::CLEAR
                    + Interrupt::DATA_ERRORS::CLEAR
                    + Interrupt::ADMA_ERROR::CLEAR,
            );
            self.refresh_error_summary();
        }
    }

    fn start_command(&mut self, cmd_reg: u16) {
        if self.regs.software_reset.get() != 0 {
            return;
        }
        let command = Reg::<u16, Command::Register>::new(cmd_reg);
        self.regs.command = command;
        let cmd_idx = command.read(Command::INDEX) as u8;
        let has_data = command.is_set(Command::DATA_PRESENT);
        let needs_dat = has_data || command.matches_all(Command::RESPONSE::Short48Busy);

        if self.cmd_inhibit() {
            self.violations
                .push(Violation::CommandWhileCmdInhibit { cmd: cmd_idx });
        }
        if needs_dat && self.dat_inhibit() {
            self.violations
                .push(Violation::CommandWhileDatInhibit { cmd: cmd_idx });
        }
        if !self.regs.power_control.is_set(PowerControl::BUS_POWER) {
            self.violations
                .push(Violation::CommandWithoutBusPower { cmd: cmd_idx });
        }
        if !self
            .regs
            .clock_control
            .matches_all(ClockControl::INTERNAL_STABLE::SET + ClockControl::SD_CLOCK_EN::SET)
        {
            self.violations
                .push(Violation::CommandWithoutSdClock { cmd: cmd_idx });
        }

        if needs_dat && matches!(self.data_state, DataLineState::Idle) {
            self.data_state = DataLineState::BusyForCommand;
        }

        let now = self.clock.now();
        self.cmd_state = CmdLineState::Pending(PendingCmd {
            cmd_idx,
            arg: self.regs.argument,
            has_data,
            needs_dat,
            complete_at_ns: now.saturating_add(self.config.cmd_latency_ns),
        });
    }

    fn release_busy_for_command(&mut self, needs_dat: bool) {
        if needs_dat && matches!(self.data_state, DataLineState::BusyForCommand) {
            self.data_state = DataLineState::Idle;
        }
    }

    fn complete_command(&mut self, pending: PendingCmd, now: u64) {
        // Host-injected command faults leave CMD_INHIBIT set until RESET_CMD!
        if self.config.faults.inject_cmd_timeout > 0 {
            self.config.faults.inject_cmd_timeout -= 1;
            self.cmd_state = CmdLineState::FaultInhibited;
            self.set_int_bits(Interrupt::CMD_TIMEOUT::SET);
            return;
        }
        if self.config.faults.inject_cmd_crc > 0 {
            self.config.faults.inject_cmd_crc -= 1;
            self.cmd_state = CmdLineState::FaultInhibited;
            self.set_int_bits(Interrupt::CMD_CRC::SET);
            return;
        }

        let blk_size = u32::from(self.regs.block_size.read(BlockSize::TRANSFER)).max(1);
        let blk_cnt = if self.regs.transfer_mode.is_set(TransferMode::BLOCK_COUNT_EN) {
            u32::from(self.regs.block_count).max(1)
        } else {
            1
        };

        let Some(card) = &mut self.card else {
            // Empty slot -> command timeout; latch CMD_INHIBIT until RESET_CMD.
            self.cmd_state = CmdLineState::FaultInhibited;
            self.set_int_bits(Interrupt::CMD_TIMEOUT::SET);
            return;
        };

        let eff_blk = card.effective_block_len(blk_size);
        let resp = card.handle_command(pending.cmd_idx, pending.arg, blk_cnt, blk_size, now);

        match resp {
            CardResponse::Timeout => {
                // Leave CMD_INHIBIT asserted until RESET_CMD.
                self.cmd_state = CmdLineState::FaultInhibited;
                self.set_int_bits(Interrupt::CMD_TIMEOUT::SET);
            }
            CardResponse::StateViolation { state } => {
                self.cmd_state = CmdLineState::FaultInhibited;
                self.violations.push(Violation::InvalidCardState {
                    cmd: pending.cmd_idx,
                    state,
                });
                self.set_int_bits(Interrupt::CMD_TIMEOUT::SET);
            }
            CardResponse::None => {
                self.release_busy_for_command(pending.needs_dat);
                self.set_int_bits(Interrupt::CMD_COMPLETE::SET);
            }
            CardResponse::Short { resp0, busy } => {
                self.regs.response[0] = resp0;
                self.release_busy_for_command(pending.needs_dat);
                self.set_int_bits(
                    Interrupt::CMD_COMPLETE::SET + Interrupt::TRANSFER_COMPLETE.val(busy.into()),
                );
            }
            CardResponse::Long(words) => {
                self.regs.response = words;
                self.release_busy_for_command(pending.needs_dat);
                self.set_int_bits(Interrupt::CMD_COMPLETE::SET);
            }
            CardResponse::DataRead { resp0, data } => {
                self.regs.response[0] = resp0;
                self.set_int_bits(Interrupt::CMD_COMPLETE::SET);
                if pending.has_data {
                    self.begin_data_transfer(
                        pending.cmd_idx,
                        TransferDir::Read { data, pos: 0 },
                        now,
                    );
                } else {
                    self.release_busy_for_command(pending.needs_dat);
                }
            }
            CardResponse::DataWrite { resp0, byte_offset } => {
                self.regs.response[0] = resp0;
                self.set_int_bits(Interrupt::CMD_COMPLETE::SET);
                if pending.has_data {
                    let write_cnt = if pending.cmd_idx == crate::card::cmd::WRITE_SINGLE_BLOCK {
                        1
                    } else {
                        blk_cnt
                    };
                    let total =
                        usize::try_from(u64::from(eff_blk).saturating_mul(u64::from(write_cnt)))
                            .unwrap_or(usize::MAX);
                    self.begin_data_transfer(
                        pending.cmd_idx,
                        TransferDir::Write {
                            byte_offset,
                            buf: Vec::with_capacity(total),
                            total,
                        },
                        now,
                    );
                } else {
                    self.release_busy_for_command(pending.needs_dat);
                }
            }
        }
    }

    fn begin_data_transfer(&mut self, cmd: u8, dir: TransferDir, now: u64) {
        let auto_cmd12 = self
            .regs
            .transfer_mode
            .matches_all(TransferMode::AUTO_CMD12::SET + TransferMode::MULTI_BLOCK::SET);

        // Host-injected data faults leave DAT_INHIBIT set until RESET_DATA!
        if self.config.faults.inject_data_timeout > 0 {
            self.config.faults.inject_data_timeout -= 1;
            self.data_state = DataLineState::FaultInhibited;
            self.set_int_bits(Interrupt::DATA_TIMEOUT::SET);
            return;
        }
        if self.config.faults.inject_data_crc > 0 {
            self.config.faults.inject_data_crc -= 1;
            self.data_state = DataLineState::FaultInhibited;
            self.set_int_bits(Interrupt::DATA_CRC::SET);
            return;
        }

        if self.regs.transfer_mode.is_set(TransferMode::DMA_EN) {
            let dma_sel = self.regs.host_control.read(HostControl::DMA_SELECT);
            let caps = self.config.capabilities_word();
            let supported = match self.regs.host_control.read_as_enum(HostControl::DMA_SELECT) {
                Some(HostControl::DMA_SELECT::Value::Sdma) => caps & CAP_SUPPORT_SDMA != 0,
                Some(HostControl::DMA_SELECT::Value::Adma2) => caps & CAP_SUPPORT_ADMA2 != 0,
                Some(HostControl::DMA_SELECT::Value::Adma2Bits64) => {
                    (caps & CAP_SUPPORT_ADMA2 != 0) && (caps & CAP_SUPPORT_64BIT != 0)
                }
                None => false,
            };
            if !supported {
                self.violations.push(Violation::UnsupportedDmaMode {
                    dma_select: dma_sel,
                });
            }
            if self.pci.is_some() && (self.pci_command() & 0x04 == 0) {
                self.violations.push(Violation::DmaWithoutBusMaster { cmd });
            }
            self.data_state = DataLineState::DmaScheduled {
                cmd,
                dir,
                auto_cmd12,
                ready_at_ns: now.saturating_add(self.config.data_latency_ns),
            };
        } else {
            let block_size = usize::from(self.regs.block_size.read(BlockSize::TRANSFER).max(1));
            let ready_bit = match &dir {
                TransferDir::Read { .. } => Interrupt::BUFFER_READ_READY::SET,
                TransferDir::Write { .. } => Interrupt::BUFFER_WRITE_READY::SET,
            };
            self.data_state = DataLineState::Pio {
                dir,
                block_size,
                block_pos: 0,
                auto_cmd12,
            };
            self.set_int_bits(ready_bit);
        }
    }

    fn sdma_boundary_bytes(&self) -> u64 {
        4096 << self.regs.block_size.read(BlockSize::SDMA_BOUNDARY)
    }

    fn step_dma(&mut self, ram: &mut Ram) {
        let prev = std::mem::replace(&mut self.data_state, DataLineState::Idle);
        let (cmd, mut dir, auto_cmd12) = match prev {
            DataLineState::DmaScheduled {
                cmd,
                dir,
                auto_cmd12,
                ..
            }
            | DataLineState::SdmaBoundaryPaused {
                cmd,
                dir,
                auto_cmd12,
            } => (cmd, dir, auto_cmd12),
            other => {
                self.data_state = other;
                return;
            }
        };

        use HostControl::DMA_SELECT::Value::{Adma2, Adma2Bits64};
        let mode = self.regs.host_control.read_as_enum(HostControl::DMA_SELECT);
        if let Some(mode @ (Adma2 | Adma2Bits64)) = mode {
            let is_64bit = matches!(mode, Adma2Bits64);
            self.execute_adma2(ram, &mut dir, is_64bit, auto_cmd12);
            return;
        }

        // SDMA (32-bit address, 4-byte aligned, respects SDMA_BOUNDARY).
        let boundary = self.sdma_boundary_bytes();
        let addr = u64::from(self.regs.sdma_addr);
        let to_boundary = (boundary - (addr & (boundary - 1))) as usize;

        match &mut dir {
            TransferDir::Read { data, pos } => {
                let remaining = data.len().saturating_sub(*pos);
                let chunk = remaining.min(to_boundary);
                let hit_boundary = chunk > 0 && chunk == to_boundary;
                if chunk > 0 {
                    let ok = self.dma.write_bytes(
                        ram,
                        "sdhci_sdma_read",
                        addr,
                        4,
                        &data[*pos..*pos + chunk],
                    );
                    if !ok {
                        if let Some(card) = &mut self.card {
                            card.abort_transfer();
                        }
                        self.set_int_bits(Interrupt::DATA_TIMEOUT::SET);
                        return;
                    }
                    *pos += chunk;
                    self.regs.sdma_addr = self.regs.sdma_addr.wrapping_add(chunk as u32);
                }
                if *pos < data.len() {
                    // Hit SDMA buffer boundary! Pause and raise DMA_INT.
                    self.sdma_boundary_interrupts = self.sdma_boundary_interrupts.saturating_add(1);
                    self.data_state = DataLineState::SdmaBoundaryPaused {
                        cmd,
                        dir,
                        auto_cmd12,
                    };
                    self.set_int_bits(Interrupt::DMA::SET);
                } else {
                    if hit_boundary {
                        // SDHCI §2.2.2 / §3.7.2.2: transfer finishing exactly on an SDMA
                        // boundary asserts TRANSFER_COMPLETE and DMA_INT simultaneously.
                        self.sdma_boundary_interrupts =
                            self.sdma_boundary_interrupts.saturating_add(1);
                    }
                    self.finish_transfer(dir, auto_cmd12, hit_boundary);
                }
            }
            TransferDir::Write { buf, total, .. } => {
                let remaining = total.saturating_sub(buf.len());
                let chunk = remaining.min(to_boundary);
                let hit_boundary = chunk > 0 && chunk == to_boundary;
                if chunk > 0 {
                    let mut tmp = vec![0u8; chunk];
                    let ok = self
                        .dma
                        .read_bytes(ram, "sdhci_sdma_write", addr, 4, &mut tmp);
                    if !ok {
                        if let Some(card) = &mut self.card {
                            card.abort_transfer();
                        }
                        self.set_int_bits(Interrupt::DATA_TIMEOUT::SET);
                        return;
                    }
                    buf.extend_from_slice(&tmp);
                    self.regs.sdma_addr = self.regs.sdma_addr.wrapping_add(chunk as u32);
                }
                if buf.len() < *total {
                    self.sdma_boundary_interrupts = self.sdma_boundary_interrupts.saturating_add(1);
                    self.data_state = DataLineState::SdmaBoundaryPaused {
                        cmd,
                        dir,
                        auto_cmd12,
                    };
                    self.set_int_bits(Interrupt::DMA::SET);
                } else {
                    if hit_boundary {
                        self.sdma_boundary_interrupts =
                            self.sdma_boundary_interrupts.saturating_add(1);
                    }
                    self.finish_transfer(dir, auto_cmd12, hit_boundary);
                }
            }
        }
    }

    fn execute_adma2(
        &mut self,
        ram: &mut Ram,
        dir: &mut TransferDir,
        is_64bit: bool,
        auto_cmd12: bool,
    ) {
        let mut desc_addr = self.regs.adma_addr;
        self.regs.adma_error = 0;
        let desc_size: u64 = if is_64bit { 16 } else { 8 };
        // SDMA may have moved a part of the data already.
        let expected_total = match &*dir {
            TransferDir::Read { data, pos } => data.len() - pos,
            TransferDir::Write { buf, total, .. } => total - buf.len(),
        };
        let mut desc_total = 0usize;
        let mut steps = 0usize;

        loop {
            if steps >= 1024 {
                self.fail_adma(ADMA_ERR_ST_STOP);
                return;
            }
            steps += 1;

            let Some(word0) = self.dma.read_u32(ram, "sdhci_adma2_desc", desc_addr, 4) else {
                self.fail_adma(ADMA_ERR_ST_STOP);
                return;
            };
            let desc = Reg::<u32, AdmaDescriptor::Register>::new(word0);
            let len = match desc.read(AdmaDescriptor::LENGTH) {
                0 => 65536,
                len => len as usize,
            };
            let target_addr = if is_64bit {
                let Some(a) = self
                    .dma
                    .read_u64(ram, "sdhci_adma2_addr64", desc_addr + 4, 4)
                else {
                    self.fail_adma(ADMA_ERR_ST_STOP);
                    return;
                };
                a
            } else {
                let Some(a) = self
                    .dma
                    .read_u32(ram, "sdhci_adma2_addr32", desc_addr + 4, 4)
                else {
                    self.fail_adma(ADMA_ERR_ST_STOP);
                    return;
                };
                u64::from(a)
            };

            if !desc.is_set(AdmaDescriptor::VALID) {
                self.violations.push(Violation::InvalidAdma2Descriptor {
                    addr: desc_addr,
                    attr: desc.get() as u16,
                });
                self.fail_adma(ADMA_ERR_ST_STOP);
                return;
            }

            match desc.read_as_enum(AdmaDescriptor::ACTION) {
                Some(AdmaDescriptor::ACTION::Value::Nop) => {
                    desc_addr = desc_addr.wrapping_add(desc_size);
                }
                Some(AdmaDescriptor::ACTION::Value::Transfer) => {
                    desc_total = desc_total.saturating_add(len);
                    if desc_total > expected_total {
                        // SDHCI §2.2.30: ADMA Length Mismatch Error (bit 2).
                        self.fail_adma(ADMA_ERR_LENGTH_MISMATCH);
                        return;
                    }
                    match dir {
                        TransferDir::Read { data, pos } => {
                            if !self.dma.write_bytes(
                                ram,
                                "sdhci_adma2_read",
                                target_addr,
                                4,
                                &data[*pos..*pos + len],
                            ) {
                                self.fail_adma(ADMA_ERR_ST_FETCH);
                                return;
                            }
                            *pos += len;
                        }
                        TransferDir::Write { buf, .. } => {
                            let mut tmp = vec![0u8; len];
                            if !self.dma.read_bytes(
                                ram,
                                "sdhci_adma2_write",
                                target_addr,
                                4,
                                &mut tmp,
                            ) {
                                self.fail_adma(ADMA_ERR_ST_FETCH);
                                return;
                            }
                            buf.extend_from_slice(&tmp);
                        }
                    }
                    desc_addr = desc_addr.wrapping_add(desc_size);
                }
                Some(AdmaDescriptor::ACTION::Value::Link) => {
                    desc_addr = target_addr;
                }
                None => {
                    self.violations.push(Violation::InvalidAdma2Descriptor {
                        addr: desc_addr,
                        attr: desc.get() as u16,
                    });
                    self.fail_adma(ADMA_ERR_ST_STOP);
                    return;
                }
            }

            if desc.is_set(AdmaDescriptor::END) {
                break;
            }
        }

        if desc_total != expected_total {
            // SDHCI §2.2.30: descriptor total length != programmed transfer length.
            self.fail_adma(ADMA_ERR_LENGTH_MISMATCH);
            return;
        }

        self.adma2_transfers = self.adma2_transfers.saturating_add(1);
        let finished = std::mem::replace(
            dir,
            TransferDir::Read {
                data: Vec::new(),
                pos: 0,
            },
        );
        self.finish_transfer(finished, auto_cmd12, false);
    }

    fn fail_adma(&mut self, code: u8) {
        if let Some(card) = &mut self.card {
            card.abort_transfer();
        }
        self.regs.adma_error = code;
        self.set_int_bits(Interrupt::ADMA_ERROR::SET);
    }

    /// `at_boundary` is whether an SDMA transfer ended on a buffer boundary.
    fn finish_transfer(&mut self, dir: TransferDir, auto_cmd12: bool, at_boundary: bool) {
        if let TransferDir::Write {
            byte_offset, buf, ..
        } = dir
            && let Some(card) = &mut self.card
        {
            card.commit_write(byte_offset, &buf);
        }
        if auto_cmd12 && let Some(card) = &mut self.card {
            self.regs.response[3] = card.finish_auto_cmd12();
        }
        if self.regs.transfer_mode.is_set(TransferMode::BLOCK_COUNT_EN) {
            self.regs.block_count = 0;
        }
        self.data_state = DataLineState::Idle;
        self.set_int_bits(
            Interrupt::TRANSFER_COMPLETE::SET + Interrupt::DMA.val(at_boundary.into()),
        );
    }

    fn pio_read_u32(&mut self) -> u32 {
        let prev = std::mem::replace(&mut self.data_state, DataLineState::Idle);
        let DataLineState::Pio {
            dir: TransferDir::Read { data, pos },
            block_size,
            block_pos,
            auto_cmd12,
        } = prev
        else {
            self.data_state = prev;
            self.violations
                .push(Violation::UnexpectedBufferPortAccess { write: false });
            return 0;
        };

        let mut bytes = [0u8; 4];
        let avail = data.len().saturating_sub(pos).min(4);
        bytes[..avail].copy_from_slice(&data[pos..pos + avail]);
        let new_pos = pos + avail;
        let mut new_block_pos = block_pos + avail;
        self.pio_bytes_transferred = self.pio_bytes_transferred.saturating_add(avail as u64);

        if new_pos >= data.len() {
            self.finish_transfer(TransferDir::Read { data, pos: new_pos }, auto_cmd12, false);
        } else {
            if new_block_pos >= block_size {
                new_block_pos = 0;
                self.set_int_bits(Interrupt::BUFFER_READ_READY::SET);
            }
            self.data_state = DataLineState::Pio {
                dir: TransferDir::Read { data, pos: new_pos },
                block_size,
                block_pos: new_block_pos,
                auto_cmd12,
            };
        }
        u32::from_le_bytes(bytes)
    }

    fn pio_write_u32(&mut self, value: u32) {
        let prev = std::mem::replace(&mut self.data_state, DataLineState::Idle);
        let DataLineState::Pio {
            dir:
                TransferDir::Write {
                    byte_offset,
                    mut buf,
                    total,
                },
            block_size,
            block_pos,
            auto_cmd12,
        } = prev
        else {
            self.data_state = prev;
            self.violations
                .push(Violation::UnexpectedBufferPortAccess { write: true });
            return;
        };

        let rem = total.saturating_sub(buf.len()).min(4);
        let bytes = value.to_le_bytes();
        buf.extend_from_slice(&bytes[..rem]);
        let mut new_block_pos = block_pos + rem;
        self.pio_bytes_transferred = self.pio_bytes_transferred.saturating_add(rem as u64);

        if buf.len() >= total {
            self.finish_transfer(
                TransferDir::Write {
                    byte_offset,
                    buf,
                    total,
                },
                auto_cmd12,
                false,
            );
        } else {
            if new_block_pos >= block_size {
                new_block_pos = 0;
                self.set_int_bits(Interrupt::BUFFER_WRITE_READY::SET);
            }
            self.data_state = DataLineState::Pio {
                dir: TransferDir::Write {
                    byte_offset,
                    buf,
                    total,
                },
                block_size,
                block_pos: new_block_pos,
                auto_cmd12,
            };
        }
    }

    fn read_dword(&mut self, aligned_off: u64) -> u32 {
        match aligned_off {
            0x00 => self.regs.sdma_addr,
            0x04 => {
                u32::from(self.regs.block_size.get()) | (u32::from(self.regs.block_count) << 16)
            }
            0x08 => self.regs.argument,
            0x0c => {
                u32::from(self.regs.transfer_mode.get())
                    | (u32::from(self.regs.command.get()) << 16)
            }
            0x10 => self.regs.response[0],
            0x14 => self.regs.response[1],
            0x18 => self.regs.response[2],
            0x1c => self.regs.response[3],
            0x20 => self.pio_read_u32(),
            0x24 => self.present_state(),
            0x28 => {
                u32::from(self.regs.host_control.get())
                    | (u32::from(self.regs.power_control.get()) << 8)
                    | (u32::from(self.regs.block_gap_control) << 16)
                    | (u32::from(self.regs.wakeup_control) << 24)
            }
            0x2c => {
                u32::from(self.regs.clock_control.get())
                    | (u32::from(self.regs.timeout_control) << 16)
                    | (u32::from(self.regs.software_reset.get()) << 24)
            }
            0x30 => self.regs.int_status.get(),
            0x34 => self.regs.int_enable,
            0x38 => self.regs.signal_enable,
            0x3c => u32::from(self.regs.acmd_error) | (u32::from(self.regs.host_control2) << 16),
            0x40 => self.config.capabilities_word(),
            0x44 => self.config.capabilities_1,
            0x48 => 0x0000_0001, // Max current
            0x54 => u32::from(self.regs.adma_error),
            0x58 => self.regs.adma_addr as u32,
            0x5c => (self.regs.adma_addr >> 32) as u32,
            0xfc => {
                let host_ver = u32::from(self.config.spec_version)
                    | (u32::from(self.config.vendor_version) << 8);
                host_ver << 16
            }
            _ => 0,
        }
    }
}

impl Device for SdhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if width == Width::B8 {
            let lo = u64::from(self.read_dword(offset & !3));
            let hi = u64::from(self.read_dword((offset & !3) + 4));
            return lo | (hi << 32);
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let dw = self.read_dword(aligned);
        let mask = match width {
            Width::B1 => 0xff,
            Width::B2 => 0xffff,
            Width::B4 => 0xffff_ffff,
            Width::B8 => unreachable!(),
        };
        u64::from((dw >> shift) & mask)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if width == Width::B8 {
            self.write(offset, Width::B4, value & 0xffff_ffff);
            self.write(offset + 4, Width::B4, value >> 32);
            return;
        }

        // Dispatch exact register writes (supporting 8/16/32-bit accesses cleanly).
        match (offset, width) {
            (0x00, Width::B4) => {
                self.regs.sdma_addr = value as u32;
                // Re-arming SDMA_ADDR resumes a boundary-paused SDMA transfer!
                if matches!(self.data_state, DataLineState::SdmaBoundaryPaused { .. }) {
                    let DataLineState::SdmaBoundaryPaused {
                        cmd,
                        dir,
                        auto_cmd12,
                    } = std::mem::replace(&mut self.data_state, DataLineState::Idle)
                    else {
                        unreachable!();
                    };
                    let now = self.clock.now();
                    self.data_state = DataLineState::DmaScheduled {
                        cmd,
                        dir,
                        auto_cmd12,
                        ready_at_ns: now.saturating_add(self.config.data_latency_ns),
                    };
                }
            }
            (0x04, Width::B2) => self.regs.block_size.set(value as u16),
            (0x06, Width::B2) => self.regs.block_count = value as u16,
            (0x04, Width::B4) => {
                self.regs.block_size.set(value as u16);
                self.regs.block_count = (value >> 16) as u16;
            }
            (0x08, Width::B4) => self.regs.argument = value as u32,
            (0x0c, Width::B2) => self.regs.transfer_mode.set(value as u16),
            (0x0e, Width::B2) => self.start_command(value as u16),
            (0x0c, Width::B4) => {
                self.regs.transfer_mode.set(value as u16);
                self.start_command((value >> 16) as u16);
            }
            (0x20, Width::B4) => self.pio_write_u32(value as u32),
            (0x28, Width::B1) => self.regs.host_control.set(value as u8),
            (0x29, Width::B1) => self.handle_power_write(value as u8),
            (0x2a, Width::B1) => self.regs.block_gap_control = value as u8,
            (0x2b, Width::B1) => self.regs.wakeup_control = value as u8,
            (0x28, Width::B2) => {
                self.regs.host_control.set(value as u8);
                self.handle_power_write((value >> 8) as u8);
            }
            (0x28, Width::B4) => {
                self.regs.host_control.set(value as u8);
                self.handle_power_write((value >> 8) as u8);
                self.regs.block_gap_control = (value >> 16) as u8;
                self.regs.wakeup_control = (value >> 24) as u8;
            }
            (0x2c, Width::B2) => self.handle_clock_write(value as u16),
            (0x2e, Width::B1) => self.regs.timeout_control = value as u8,
            (0x2f, Width::B1) => self.handle_software_reset(value as u8),
            (0x2c, Width::B4) => {
                self.handle_clock_write(value as u16);
                self.regs.timeout_control = (value >> 16) as u8;
                self.handle_software_reset((value >> 24) as u8);
            }
            (0x30, Width::B4) => {
                self.clear_int_status(value as u32);
            }
            (0x30, Width::B2) => self.clear_int_status(value as u32 & 0xffff),
            (0x32, Width::B2) => self.clear_int_status((value as u32) << 16),
            (0x34, Width::B4) => self.regs.int_enable = value as u32,
            (0x34, Width::B2) => {
                self.regs.int_enable =
                    (self.regs.int_enable & 0xffff_0000) | (value as u32 & 0xffff);
            }
            (0x36, Width::B2) => {
                self.regs.int_enable =
                    (self.regs.int_enable & 0x0000_ffff) | ((value as u32) << 16);
            }
            (0x38, Width::B4) => self.regs.signal_enable = value as u32,
            (0x38, Width::B2) => {
                self.regs.signal_enable =
                    (self.regs.signal_enable & 0xffff_0000) | (value as u32 & 0xffff);
            }
            (0x3a, Width::B2) => {
                self.regs.signal_enable =
                    (self.regs.signal_enable & 0x0000_ffff) | ((value as u32) << 16);
            }
            (0x3e, Width::B2) => self.regs.host_control2 = value as u16,
            (0x58, Width::B4) => {
                self.regs.adma_addr =
                    (self.regs.adma_addr & 0xffff_ffff_0000_0000) | (value & 0xffff_ffff);
            }
            (0x5c, Width::B4) => {
                self.regs.adma_addr = (self.regs.adma_addr & 0x0000_0000_ffff_ffff) | (value << 32);
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.regs = Registers::default();
        self.cmd_state = CmdLineState::Idle;
        self.data_state = DataLineState::Idle;
        self.clock_stable_at_ns = None;
        self.reset_clear_at_ns = None;
        self.dma.set_quiesced(false);
        if let Some(pci) = &mut self.pci {
            pci.reset();
        }
        if let Some(card) = &mut self.card {
            card.abort_transfer();
        }
    }
}

impl PciEndpoint for SdhciController {
    fn label(&self) -> &'static str {
        "sdhci"
    }

    fn config(&self) -> &Header {
        &self
            .pci
            .as_ref()
            .expect("PciEndpoint requires SdhciPersonality::Pci")
            .header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        self.pci
            .as_mut()
            .expect("PciEndpoint requires SdhciPersonality::Pci")
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        SdhciController::mmio_window(self)
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn assign_bars(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        self.assign_pci_bar(next_mmio32);
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.dma.set_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        SdhciController::next_event_ns(self)
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        EndpointViolation::from_device(bdf, "sdhci", SdhciController::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        QuiesceIssue::still_running(bdf, "sdhci", SdhciController::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

impl MmioPeripheral for SdhciController {
    fn label(&self) -> &'static str {
        "sdhci_mmio"
    }

    fn tick(&mut self, dma: &mut DmaContext<'_>) {
        self.dma.set_bme_enabled(true);
        self.process(dma.ram_mut());
    }

    fn next_event_ns(&self) -> Option<u64> {
        SdhciController::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        SdhciController::take_violations(self)
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self) -> Vec<String> {
        SdhciController::check_quiesced(self)
            .err()
            .unwrap_or_default()
    }
}
