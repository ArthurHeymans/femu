//! Strict SDHCI host controller model over [`femu_bus::DmaBus`].

use std::any::Any;

use femu_bus::{
    Clock, Device, DeviceViolation, DmaBus, DmaConfig, DmaContext, MmioPeripheral, Ram, Width,
};
use femu_pci::{
    Bdf, EndpointViolation, Header, Identity, PciDma, PciEndpoint, PcieFunction, QuiesceIssue,
};

use crate::card::{Card, CardResponse};
use crate::violation::Violation;

/// Standard SDHCI MMIO window size (4 KiB, registers at 0x00..0x100).
pub const SDHCI_MMIO_LEN: u64 = 0x1000;

// PRESENT_STATE (0x24) bits
const PS_CMD_INHIBIT: u32 = 1 << 0;
const PS_DAT_INHIBIT: u32 = 1 << 1;
const PS_DAT_ACTIVE: u32 = 1 << 2;
const PS_WRITE_ACTIVE: u32 = 1 << 8;
const PS_READ_ACTIVE: u32 = 1 << 9;
const PS_BUF_WRITE_EN: u32 = 1 << 10;
const PS_BUF_READ_EN: u32 = 1 << 11;
const PS_CARD_INSERTED: u32 = 1 << 16;
const PS_CARD_STABLE: u32 = 1 << 17;
const PS_CARD_DETECT_PIN: u32 = 1 << 18;
const PS_WRITE_PROTECT: u32 = 1 << 19; // 1 = not write-protected

// CLOCK_CONTROL (0x2C) bits
const CC_INT_CLK_EN: u16 = 1 << 0;
const CC_INT_CLK_STABLE: u16 = 1 << 1;
const CC_SD_CLK_EN: u16 = 1 << 2;

// SOFTWARE_RESET (0x2F) bits
const SR_ALL: u8 = 1 << 0;
const SR_CMD: u8 = 1 << 1;
const SR_DATA: u8 = 1 << 2;

// INT_STATUS (0x30) bits
const INT_CMD_COMPLETE: u32 = 1 << 0;
const INT_TRANSFER_COMPLETE: u32 = 1 << 1;
const INT_DMA_INT: u32 = 1 << 3;
const INT_BUF_WRITE_READY: u32 = 1 << 4;
const INT_BUF_READ_READY: u32 = 1 << 5;
const INT_ERROR: u32 = 1 << 15;
const INT_CMD_TIMEOUT: u32 = 1 << 16;
const INT_CMD_CRC: u32 = 1 << 17;
const INT_DATA_TIMEOUT: u32 = 1 << 20;
const INT_DATA_CRC: u32 = 1 << 21;
const INT_ADMA_ERROR: u32 = 1 << 25;

// TRANSFER_MODE (0x0C) bits
const TM_DMA_EN: u16 = 1 << 0;
const TM_BLKCNT_EN: u16 = 1 << 1;
const TM_AUTO_CMD12: u16 = 1 << 2;
const TM_MULTI_BLOCK: u16 = 1 << 5;

// COMMAND (0x0E) bits
const CMD_DATA_PRESENT: u16 = 1 << 5;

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
    /// Number of upcoming commands that fail with `INT_CMD_TIMEOUT` (leaving `CMD_INHIBIT` set).
    pub inject_cmd_timeout: u32,
    /// Number of upcoming commands that fail with `INT_CMD_CRC`.
    pub inject_cmd_crc: u32,
    /// Number of upcoming data transfers that fail with `INT_DATA_TIMEOUT` (leaving `DAT_INHIBIT` set).
    pub inject_data_timeout: u32,
    /// Number of upcoming data transfers that fail with `INT_DATA_CRC`.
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

/// Strict SDHCI controller with pluggable [`Card`] and [`DmaBus`].
pub struct SdhciController {
    pub config: SdhciConfig,
    pub pci: Option<PcieFunction>,
    clock: Clock,
    dma: DmaBus,
    card: Option<Card>,
    violations: Vec<Violation>,

    // Standard SDHCI registers (0x00..0x100)
    sdma_addr: u32,
    block_size: u16,
    block_count: u16,
    argument: u32,
    transfer_mode: u16,
    command: u16,
    response: [u32; 4],
    host_control: u8,
    power_control: u8,
    block_gap_control: u8,
    wakeup_control: u8,
    clock_control: u16,
    timeout_control: u8,
    software_reset: u8,
    int_status: u32,
    int_enable: u32,
    signal_enable: u32,
    acmd_error: u16,
    host_control2: u16,
    adma_error: u8,
    adma_addr: u64,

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
            sdma_addr: 0,
            block_size: 0,
            block_count: 0,
            argument: 0,
            transfer_mode: 0,
            command: 0,
            response: [0; 4],
            host_control: 0,
            power_control: 0,
            block_gap_control: 0,
            wakeup_control: 0,
            clock_control: 0,
            timeout_control: 0,
            software_reset: 0,
            int_status: 0,
            int_enable: 0,
            signal_enable: 0,
            acmd_error: 0,
            host_control2: 0,
            adma_error: 0,
            adma_addr: 0,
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
        if self.signal_enable != 0 {
            errs.push(format!(
                "interrupt signals still enabled (SIGNAL_ENABLE={:#x})",
                self.signal_enable
            ));
        }
        if self.clock_control & CC_SD_CLK_EN != 0 {
            errs.push(format!(
                "SD clock still enabled (CLOCK_CONTROL={:#06x})",
                self.clock_control
            ));
        }
        if self.power_control & 0x01 != 0 {
            errs.push(format!(
                "SD bus power still enabled (POWER_CONTROL={:#04x})",
                self.power_control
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
            self.software_reset = 0;
            self.reset_clear_at_ns = None;
        }

        if let Some(t) = self.clock_stable_at_ns
            && now >= t
        {
            if self.clock_control & CC_INT_CLK_EN != 0 {
                self.clock_control |= CC_INT_CLK_STABLE;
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

    fn set_int_bits(&mut self, bits: u32) {
        let masked = bits & self.int_enable;
        self.int_status |= masked;
        self.refresh_error_summary();
    }

    fn refresh_error_summary(&mut self) {
        if self.int_status & 0xffff_0000 != 0 {
            self.int_status |= INT_ERROR;
        } else {
            self.int_status &= !INT_ERROR;
        }
    }

    fn present_state(&self) -> u32 {
        let mut ps = PS_WRITE_PROTECT | (0xf << 20); // DAT[3:0] high, not write-protected
        if self.cmd_inhibit() {
            ps |= PS_CMD_INHIBIT;
        }
        if self.dat_inhibit() {
            ps |= PS_DAT_INHIBIT | PS_DAT_ACTIVE;
        }
        match &self.data_state {
            DataLineState::DmaScheduled { dir, .. }
            | DataLineState::SdmaBoundaryPaused { dir, .. } => match dir {
                TransferDir::Read { .. } => ps |= PS_READ_ACTIVE,
                TransferDir::Write { .. } => ps |= PS_WRITE_ACTIVE,
            },
            DataLineState::Pio { dir, .. } => match dir {
                TransferDir::Read { .. } => ps |= PS_READ_ACTIVE | PS_BUF_READ_EN,
                TransferDir::Write { .. } => ps |= PS_WRITE_ACTIVE | PS_BUF_WRITE_EN,
            },
            DataLineState::Idle | DataLineState::BusyForCommand | DataLineState::FaultInhibited => {
            }
        }
        if self.config.card_detect_wired && self.card.is_some() {
            ps |= PS_CARD_INSERTED | PS_CARD_STABLE | PS_CARD_DETECT_PIN;
        }
        ps
    }

    /// Compute the configured SD clock frequency (Hz) from `CLOCK_CONTROL`.
    pub fn configured_clock_hz(&self) -> u32 {
        let base_hz = u32::from(self.config.base_clock_mhz) * 1_000_000;
        if self.clock_control & CC_INT_CLK_EN == 0 {
            return 0;
        }
        let n = if self.config.spec_version >= 2 {
            let lo = u32::from((self.clock_control >> 8) & 0xff);
            let hi = u32::from((self.clock_control >> 6) & 0x03);
            (hi << 8) | lo
        } else {
            u32::from((self.clock_control >> 8) & 0xff)
        };
        if n == 0 { base_hz } else { base_hz / (2 * n) }
    }

    fn handle_clock_write(&mut self, val: u16) {
        let prev = self.clock_control;
        // INTERNAL_CLK_STABLE (bit 1) is read-only.
        let mut next = (val & !CC_INT_CLK_STABLE) | (prev & CC_INT_CLK_STABLE);

        if next & CC_INT_CLK_EN == 0 {
            next &= !CC_INT_CLK_STABLE;
            self.clock_stable_at_ns = None;
        } else {
            if self.config.spec_version < 2 {
                let raw_div = ((next >> 8) & 0xff) as u8;
                if raw_div != 0 && !raw_div.is_power_of_two() {
                    self.violations
                        .push(Violation::InvalidV2ClockDivider { raw_div });
                }
            }
            if prev & CC_INT_CLK_EN == 0 || (prev & 0xffc0) != (next & 0xffc0) {
                // Re-stabilize whenever internal clock turns on or divider changes.
                next &= !CC_INT_CLK_STABLE;
                self.clock_control = next;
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

        if (next & CC_SD_CLK_EN != 0) && (next & CC_INT_CLK_STABLE == 0) {
            self.violations.push(Violation::SdClockEnabledBeforeStable);
        }

        self.clock_control = next;
    }

    fn handle_power_write(&mut self, val: u8) {
        self.power_control = val;
        if val & 0x01 != 0 {
            let v = (val >> 1) & 0x07;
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
        let bits = val & (SR_ALL | SR_CMD | SR_DATA);
        if bits == 0 {
            return;
        }
        self.resets_performed = self.resets_performed.saturating_add(1);
        let now = self.clock.now();
        self.software_reset = bits;
        self.reset_clear_at_ns = Some(now.saturating_add(self.config.reset_delay_ns));

        if bits & SR_ALL != 0 {
            self.sdma_addr = 0;
            self.block_size = 0;
            self.block_count = 0;
            self.argument = 0;
            self.transfer_mode = 0;
            self.command = 0;
            self.response = [0; 4];
            self.host_control = 0;
            self.power_control = 0;
            self.block_gap_control = 0;
            self.wakeup_control = 0;
            self.clock_control = 0;
            self.timeout_control = 0;
            self.int_status = 0;
            self.int_enable = 0;
            self.signal_enable = 0;
            self.acmd_error = 0;
            self.host_control2 = 0;
            self.adma_error = 0;
            self.adma_addr = 0;
            self.cmd_state = CmdLineState::Idle;
            self.data_state = DataLineState::Idle;
            self.clock_stable_at_ns = None;
            if let Some(card) = &mut self.card {
                card.abort_transfer();
            }
            return;
        }

        if bits & SR_CMD != 0 {
            self.cmd_state = CmdLineState::Idle;
            self.int_status &= !(INT_CMD_COMPLETE | 0x000f_0000);
            self.refresh_error_summary();
        }
        if bits & SR_DATA != 0 {
            self.data_state = DataLineState::Idle;
            if let Some(card) = &mut self.card {
                card.abort_transfer();
            }
            self.int_status &= !(INT_TRANSFER_COMPLETE
                | INT_DMA_INT
                | INT_BUF_READ_READY
                | INT_BUF_WRITE_READY
                | 0x0270_0000);
            self.refresh_error_summary();
        }
    }

    fn start_command(&mut self, cmd_reg: u16) {
        if self.software_reset != 0 {
            return;
        }
        self.command = cmd_reg;
        let cmd_idx = ((cmd_reg >> 8) & 0x3f) as u8;
        let resp_type = cmd_reg & 0x03;
        let has_data = (cmd_reg & CMD_DATA_PRESENT) != 0;
        let needs_dat = has_data || resp_type == 3; // Short48Busy uses DAT0 busy line

        if self.cmd_inhibit() {
            self.violations
                .push(Violation::CommandWhileCmdInhibit { cmd: cmd_idx });
        }
        if needs_dat && self.dat_inhibit() {
            self.violations
                .push(Violation::CommandWhileDatInhibit { cmd: cmd_idx });
        }
        if self.power_control & 0x01 == 0 {
            self.violations
                .push(Violation::CommandWithoutBusPower { cmd: cmd_idx });
        }
        if (self.clock_control & (CC_INT_CLK_STABLE | CC_SD_CLK_EN))
            != (CC_INT_CLK_STABLE | CC_SD_CLK_EN)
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
            arg: self.argument,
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
            self.set_int_bits(INT_CMD_TIMEOUT);
            return;
        }
        if self.config.faults.inject_cmd_crc > 0 {
            self.config.faults.inject_cmd_crc -= 1;
            self.cmd_state = CmdLineState::FaultInhibited;
            self.set_int_bits(INT_CMD_CRC);
            return;
        }

        let blk_size = u32::from(self.block_size & 0x0fff).max(1);
        let blk_cnt = if self.transfer_mode & TM_BLKCNT_EN != 0 {
            u32::from(self.block_count).max(1)
        } else {
            1
        };

        let Some(card) = &mut self.card else {
            // Empty slot -> command timeout; latch CMD_INHIBIT until RESET_CMD.
            self.cmd_state = CmdLineState::FaultInhibited;
            self.set_int_bits(INT_CMD_TIMEOUT);
            return;
        };

        let eff_blk = card.effective_block_len(blk_size);
        let resp = card.handle_command(pending.cmd_idx, pending.arg, blk_cnt, blk_size, now);

        match resp {
            CardResponse::Timeout => {
                // Leave CMD_INHIBIT asserted until RESET_CMD.
                self.cmd_state = CmdLineState::FaultInhibited;
                self.set_int_bits(INT_CMD_TIMEOUT);
            }
            CardResponse::StateViolation { state } => {
                self.cmd_state = CmdLineState::FaultInhibited;
                self.violations.push(Violation::InvalidCardState {
                    cmd: pending.cmd_idx,
                    state,
                });
                self.set_int_bits(INT_CMD_TIMEOUT);
            }
            CardResponse::None => {
                self.release_busy_for_command(pending.needs_dat);
                self.set_int_bits(INT_CMD_COMPLETE);
            }
            CardResponse::Short { resp0, busy } => {
                self.response[0] = resp0;
                self.release_busy_for_command(pending.needs_dat);
                let mut bits = INT_CMD_COMPLETE;
                if busy {
                    bits |= INT_TRANSFER_COMPLETE;
                }
                self.set_int_bits(bits);
            }
            CardResponse::Long(words) => {
                self.response = words;
                self.release_busy_for_command(pending.needs_dat);
                self.set_int_bits(INT_CMD_COMPLETE);
            }
            CardResponse::DataRead { resp0, data } => {
                self.response[0] = resp0;
                self.set_int_bits(INT_CMD_COMPLETE);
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
                self.response[0] = resp0;
                self.set_int_bits(INT_CMD_COMPLETE);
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
        let auto_cmd12 =
            (self.transfer_mode & TM_AUTO_CMD12 != 0) && (self.transfer_mode & TM_MULTI_BLOCK != 0);

        // Host-injected data faults leave DAT_INHIBIT set until RESET_DATA!
        if self.config.faults.inject_data_timeout > 0 {
            self.config.faults.inject_data_timeout -= 1;
            self.data_state = DataLineState::FaultInhibited;
            self.set_int_bits(INT_DATA_TIMEOUT);
            return;
        }
        if self.config.faults.inject_data_crc > 0 {
            self.config.faults.inject_data_crc -= 1;
            self.data_state = DataLineState::FaultInhibited;
            self.set_int_bits(INT_DATA_CRC);
            return;
        }

        if self.transfer_mode & TM_DMA_EN != 0 {
            let dma_sel = (self.host_control >> 3) & 0x03;
            let caps = self.config.capabilities_word();
            let supported = match dma_sel {
                0 => caps & CAP_SUPPORT_SDMA != 0,
                2 => caps & CAP_SUPPORT_ADMA2 != 0,
                3 => (caps & CAP_SUPPORT_ADMA2 != 0) && (caps & CAP_SUPPORT_64BIT != 0),
                _ => false,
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
            let block_size = usize::from((self.block_size & 0x0fff).max(1));
            let ready_bit = match &dir {
                TransferDir::Read { .. } => INT_BUF_READ_READY,
                TransferDir::Write { .. } => INT_BUF_WRITE_READY,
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
        let arg = u32::from((self.block_size >> 12) & 0x07);
        4096u64 << arg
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

        let dma_sel = (self.host_control >> 3) & 0x03;
        if dma_sel == 2 || dma_sel == 3 {
            self.execute_adma2(ram, &mut dir, dma_sel == 3, auto_cmd12);
            return;
        }

        // SDMA (32-bit address, 4-byte aligned, respects SDMA_BOUNDARY).
        let boundary = self.sdma_boundary_bytes();
        let addr = u64::from(self.sdma_addr);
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
                        self.set_int_bits(INT_DATA_TIMEOUT);
                        return;
                    }
                    *pos += chunk;
                    self.sdma_addr = self.sdma_addr.wrapping_add(chunk as u32);
                }
                if *pos < data.len() {
                    // Hit SDMA buffer boundary! Pause and raise DMA_INT.
                    self.sdma_boundary_interrupts = self.sdma_boundary_interrupts.saturating_add(1);
                    self.data_state = DataLineState::SdmaBoundaryPaused {
                        cmd,
                        dir,
                        auto_cmd12,
                    };
                    self.set_int_bits(INT_DMA_INT);
                } else {
                    let extra_int = if hit_boundary {
                        // SDHCI §2.2.2 / §3.7.2.2: transfer finishing exactly on an SDMA
                        // boundary asserts TRANSFER_COMPLETE and DMA_INT simultaneously.
                        self.sdma_boundary_interrupts =
                            self.sdma_boundary_interrupts.saturating_add(1);
                        INT_DMA_INT
                    } else {
                        0
                    };
                    self.finish_transfer(dir, auto_cmd12, extra_int);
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
                        self.set_int_bits(INT_DATA_TIMEOUT);
                        return;
                    }
                    buf.extend_from_slice(&tmp);
                    self.sdma_addr = self.sdma_addr.wrapping_add(chunk as u32);
                }
                if buf.len() < *total {
                    self.sdma_boundary_interrupts = self.sdma_boundary_interrupts.saturating_add(1);
                    self.data_state = DataLineState::SdmaBoundaryPaused {
                        cmd,
                        dir,
                        auto_cmd12,
                    };
                    self.set_int_bits(INT_DMA_INT);
                } else {
                    let extra_int = if hit_boundary {
                        self.sdma_boundary_interrupts =
                            self.sdma_boundary_interrupts.saturating_add(1);
                        INT_DMA_INT
                    } else {
                        0
                    };
                    self.finish_transfer(dir, auto_cmd12, extra_int);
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
        let mut desc_addr = self.adma_addr;
        self.adma_error = 0;
        let desc_size: u64 = if is_64bit { 16 } else { 8 };
        let expected_total = match &*dir {
            TransferDir::Read { data, .. } => data.len(),
            TransferDir::Write { total, .. } => *total,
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
            let attr = (word0 & 0xffff) as u16;
            let raw_len = ((word0 >> 16) & 0xffff) as usize;
            let len = if raw_len == 0 { 65536 } else { raw_len };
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

            let valid = (attr & 0x01) != 0;
            let end = (attr & 0x02) != 0;
            let act = (attr >> 4) & 0x03;

            if !valid {
                self.violations.push(Violation::InvalidAdma2Descriptor {
                    addr: desc_addr,
                    attr,
                });
                self.fail_adma(ADMA_ERR_ST_STOP);
                return;
            }

            match act {
                0 => {
                    // NOP
                    desc_addr = desc_addr.wrapping_add(desc_size);
                }
                2 => {
                    // TRAN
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
                3 => {
                    // LINK
                    desc_addr = target_addr;
                }
                _ => {
                    self.violations.push(Violation::InvalidAdma2Descriptor {
                        addr: desc_addr,
                        attr,
                    });
                    self.fail_adma(ADMA_ERR_ST_STOP);
                    return;
                }
            }

            if end {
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
        self.finish_transfer(finished, auto_cmd12, 0);
    }

    fn fail_adma(&mut self, code: u8) {
        if let Some(card) = &mut self.card {
            card.abort_transfer();
        }
        self.adma_error = code;
        self.set_int_bits(INT_ADMA_ERROR);
    }

    fn finish_transfer(&mut self, dir: TransferDir, auto_cmd12: bool, extra_int: u32) {
        if let TransferDir::Write {
            byte_offset, buf, ..
        } = dir
            && let Some(card) = &mut self.card
        {
            card.commit_write(byte_offset, &buf);
        }
        if auto_cmd12 && let Some(card) = &mut self.card {
            self.response[3] = card.finish_auto_cmd12();
        }
        if self.transfer_mode & TM_BLKCNT_EN != 0 {
            self.block_count = 0;
        }
        self.data_state = DataLineState::Idle;
        self.set_int_bits(INT_TRANSFER_COMPLETE | extra_int);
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
            self.finish_transfer(TransferDir::Read { data, pos: new_pos }, auto_cmd12, 0);
        } else {
            if new_block_pos >= block_size {
                new_block_pos = 0;
                self.set_int_bits(INT_BUF_READ_READY);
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
                0,
            );
        } else {
            if new_block_pos >= block_size {
                new_block_pos = 0;
                self.set_int_bits(INT_BUF_WRITE_READY);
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
            0x00 => self.sdma_addr,
            0x04 => u32::from(self.block_size) | (u32::from(self.block_count) << 16),
            0x08 => self.argument,
            0x0c => u32::from(self.transfer_mode) | (u32::from(self.command) << 16),
            0x10 => self.response[0],
            0x14 => self.response[1],
            0x18 => self.response[2],
            0x1c => self.response[3],
            0x20 => self.pio_read_u32(),
            0x24 => self.present_state(),
            0x28 => {
                u32::from(self.host_control)
                    | (u32::from(self.power_control) << 8)
                    | (u32::from(self.block_gap_control) << 16)
                    | (u32::from(self.wakeup_control) << 24)
            }
            0x2c => {
                u32::from(self.clock_control)
                    | (u32::from(self.timeout_control) << 16)
                    | (u32::from(self.software_reset) << 24)
            }
            0x30 => self.int_status,
            0x34 => self.int_enable,
            0x38 => self.signal_enable,
            0x3c => u32::from(self.acmd_error) | (u32::from(self.host_control2) << 16),
            0x40 => self.config.capabilities_word(),
            0x44 => self.config.capabilities_1,
            0x48 => 0x0000_0001, // Max current
            0x54 => u32::from(self.adma_error),
            0x58 => self.adma_addr as u32,
            0x5c => (self.adma_addr >> 32) as u32,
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
                self.sdma_addr = value as u32;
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
            (0x04, Width::B2) => self.block_size = value as u16,
            (0x06, Width::B2) => self.block_count = value as u16,
            (0x04, Width::B4) => {
                self.block_size = value as u16;
                self.block_count = (value >> 16) as u16;
            }
            (0x08, Width::B4) => self.argument = value as u32,
            (0x0c, Width::B2) => self.transfer_mode = value as u16,
            (0x0e, Width::B2) => self.start_command(value as u16),
            (0x0c, Width::B4) => {
                self.transfer_mode = value as u16;
                self.start_command((value >> 16) as u16);
            }
            (0x20, Width::B4) => self.pio_write_u32(value as u32),
            (0x28, Width::B1) => self.host_control = value as u8,
            (0x29, Width::B1) => self.handle_power_write(value as u8),
            (0x2a, Width::B1) => self.block_gap_control = value as u8,
            (0x2b, Width::B1) => self.wakeup_control = value as u8,
            (0x28, Width::B2) => {
                self.host_control = value as u8;
                self.handle_power_write((value >> 8) as u8);
            }
            (0x28, Width::B4) => {
                self.host_control = value as u8;
                self.handle_power_write((value >> 8) as u8);
                self.block_gap_control = (value >> 16) as u8;
                self.wakeup_control = (value >> 24) as u8;
            }
            (0x2c, Width::B2) => self.handle_clock_write(value as u16),
            (0x2e, Width::B1) => self.timeout_control = value as u8,
            (0x2f, Width::B1) => self.handle_software_reset(value as u8),
            (0x2c, Width::B4) => {
                self.handle_clock_write(value as u16);
                self.timeout_control = (value >> 16) as u8;
                self.handle_software_reset((value >> 24) as u8);
            }
            (0x30, Width::B4) => {
                // W1C; bit 15 (ERROR) is read-only summary.
                self.int_status &= !((value as u32) & !INT_ERROR);
                self.refresh_error_summary();
            }
            (0x30, Width::B2) => {
                self.int_status &= !((value as u32) & 0x7fff);
                self.refresh_error_summary();
            }
            (0x32, Width::B2) => {
                self.int_status &= !((value as u32) << 16);
                self.refresh_error_summary();
            }
            (0x34, Width::B4) => self.int_enable = value as u32,
            (0x34, Width::B2) => {
                self.int_enable = (self.int_enable & 0xffff_0000) | (value as u32 & 0xffff);
            }
            (0x36, Width::B2) => {
                self.int_enable = (self.int_enable & 0x0000_ffff) | ((value as u32) << 16);
            }
            (0x38, Width::B4) => self.signal_enable = value as u32,
            (0x38, Width::B2) => {
                self.signal_enable = (self.signal_enable & 0xffff_0000) | (value as u32 & 0xffff);
            }
            (0x3a, Width::B2) => {
                self.signal_enable = (self.signal_enable & 0x0000_ffff) | ((value as u32) << 16);
            }
            (0x3e, Width::B2) => self.host_control2 = value as u16,
            (0x58, Width::B4) => {
                self.adma_addr = (self.adma_addr & 0xffff_ffff_0000_0000) | (value & 0xffff_ffff);
            }
            (0x5c, Width::B4) => {
                self.adma_addr = (self.adma_addr & 0x0000_0000_ffff_ffff) | (value << 32);
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.sdma_addr = 0;
        self.block_size = 0;
        self.block_count = 0;
        self.argument = 0;
        self.transfer_mode = 0;
        self.command = 0;
        self.response = [0; 4];
        self.host_control = 0;
        self.power_control = 0;
        self.block_gap_control = 0;
        self.wakeup_control = 0;
        self.clock_control = 0;
        self.timeout_control = 0;
        self.software_reset = 0;
        self.int_status = 0;
        self.int_enable = 0;
        self.signal_enable = 0;
        self.acmd_error = 0;
        self.host_control2 = 0;
        self.adma_error = 0;
        self.adma_addr = 0;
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
        SdhciController::take_violations(self)
            .into_iter()
            .map(|v| match v {
                Violation::Dma(violation) => EndpointViolation::Dma { bdf, violation },
                other => EndpointViolation::Device {
                    bdf,
                    label: "sdhci",
                    detail: Box::new(other),
                },
            })
            .collect()
    }

    fn arm_handoff(&mut self) {
        self.set_handoff_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        match SdhciController::check_quiesced(self) {
            Ok(()) => Vec::new(),
            Err(list) => list
                .into_iter()
                .map(|detail| QuiesceIssue::ControllerStillRunning {
                    bdf,
                    label: "sdhci",
                    detail,
                })
                .collect(),
        }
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
