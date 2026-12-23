//! Strict Synopsys DesignWare APB I2C controller (`AMDI0010`) matching
//! Linux `drivers/i2c/busses/i2c-designware-master.c` and `crabefi-hw/src/designware.rs`.

use std::collections::VecDeque;

use femu_bus::{Clock, Device, DeviceViolation, DmaContext, MmioPeripheral, Reg, Width};
use tock_registers::register_bitfields;

use crate::bus::{I2cAbort, I2cSpeed, SharedI2cBus};
use crate::violation::I2cViolation;

/// Standard DesignWare APB I2C MMIO window size (4 KiB).
pub const DESIGNWARE_MMIO_LEN: u64 = 0x1000;

/// `IC_COMP_TYPE` ("DW" 0x0140).
const IC_COMP_TYPE_VALUE: u32 = 0x4457_0140;
/// `IC_COMP_VERSION` ("121*").
const IC_COMP_VERSION_VALUE: u32 = 0x3132_312a;

// Register offsets
const REG_IC_CON: u64 = 0x00;
const REG_IC_TAR: u64 = 0x04;
const REG_IC_DATA_CMD: u64 = 0x10;
const REG_IC_SS_SCL_HCNT: u64 = 0x14;
const REG_IC_SS_SCL_LCNT: u64 = 0x18;
const REG_IC_FS_SCL_HCNT: u64 = 0x1c;
const REG_IC_FS_SCL_LCNT: u64 = 0x20;
const REG_IC_INTR_STAT: u64 = 0x2c;
const REG_IC_INTR_MASK: u64 = 0x30;
const REG_IC_RAW_INTR_STAT: u64 = 0x34;
const REG_IC_RX_TL: u64 = 0x38;
const REG_IC_TX_TL: u64 = 0x3c;
const REG_IC_CLR_INTR: u64 = 0x40;
const REG_IC_CLR_TX_ABRT: u64 = 0x54;
const REG_IC_CLR_STOP_DET: u64 = 0x60;
const REG_IC_ENABLE: u64 = 0x6c;
const REG_IC_STATUS: u64 = 0x70;
const REG_IC_TXFLR: u64 = 0x74;
const REG_IC_RXFLR: u64 = 0x78;
const REG_IC_SDA_HOLD: u64 = 0x7c;
const REG_IC_TX_ABRT_SOURCE: u64 = 0x80;
const REG_IC_ENABLE_STATUS: u64 = 0x9c;
const REG_IC_FS_SPKLEN: u64 = 0xa0;
const REG_IC_COMP_PARAM_1: u64 = 0xf4;
const REG_IC_COMP_VERSION: u64 = 0xf8;
const REG_IC_COMP_TYPE: u64 = 0xfc;

register_bitfields![u32,
    Con [
        MASTER_MODE OFFSET(0) NUMBITS(1) [],
        SPEED OFFSET(1) NUMBITS(2) [
            Standard = 1,
            Fast = 2,
        ],
        RESTART_EN OFFSET(5) NUMBITS(1) [],
        SLAVE_DISABLE OFFSET(6) NUMBITS(1) [],
    ],
    Tar [
        ADDRESS OFFSET(0) NUMBITS(7) [],
    ],
    DataCmd [
        DATA OFFSET(0) NUMBITS(8) [],
        READ OFFSET(8) NUMBITS(1) [],
        STOP OFFSET(9) NUMBITS(1) [],
        RESTART OFFSET(10) NUMBITS(1) [],
    ],
    /// `IC_INTR_STAT`, `IC_INTR_MASK` and `IC_RAW_INTR_STAT`.
    Interrupt [
        RX_FULL OFFSET(2) NUMBITS(1) [],
        TX_EMPTY OFFSET(4) NUMBITS(1) [],
        TX_ABRT OFFSET(6) NUMBITS(1) [],
        STOP_DET OFFSET(9) NUMBITS(1) [],
    ],
    Enable [
        ENABLE OFFSET(0) NUMBITS(1) [],
    ],
    Status [
        ACTIVITY OFFSET(0) NUMBITS(1) [],
        TX_NOT_FULL OFFSET(1) NUMBITS(1) [],
        TX_EMPTY OFFSET(2) NUMBITS(1) [],
        RX_NOT_EMPTY OFFSET(3) NUMBITS(1) [],
        RX_FULL OFFSET(4) NUMBITS(1) [],
        MASTER_ACTIVITY OFFSET(5) NUMBITS(1) [],
    ],
    AbortSource [
        ADDRESS_7BIT_NOACK OFFSET(0) NUMBITS(1) [],
        TX_DATA_NOACK OFFSET(3) NUMBITS(1) [],
        ARBITRATION_LOST OFFSET(12) NUMBITS(1) [],
    ],
    CompParam1 [
        APB_DATA_WIDTH OFFSET(0) NUMBITS(2) [
            Bits32 = 2,
        ],
        /// FIFO depths, minus one.
        RX_BUFFER_DEPTH OFFSET(8) NUMBITS(8) [],
        TX_BUFFER_DEPTH OFFSET(16) NUMBITS(8) [],
    ],
];

/// Configuration for a DesignWare APB I2C controller instance.
#[derive(Debug, Clone, Copy)]
pub struct DesignWareConfig {
    /// Expected bus speed (used to pre-configure `IC_CON` and SCL counts when
    /// `preconfigured` is true, and for shared-bus speed mismatch detection).
    pub speed: I2cSpeed,
    /// Whether coreboot has already configured `IC_CON`, SCL counts, `IC_SDA_HOLD`,
    /// and `IC_FS_SPKLEN` before payload handoff.
    pub preconfigured: bool,
    /// TX/RX FIFO depth (typically 16 or 32 on AMD FCH).
    pub fifo_depth: usize,
    /// Simulated delay between `IC_ENABLE = 0` and `IC_ENABLE_STATUS.IC_EN` clearing.
    pub disable_delay_ns: u64,
    /// Override per-byte wire time (defaults to `speed.byte_time_ns()` if `None`).
    pub byte_time_override_ns: Option<u64>,
    /// Optional initial `MST_ACTIVITY` busy window at boot (ns) to test idle wait.
    pub initial_busy_until_ns: u64,
}

impl DesignWareConfig {
    pub fn amd_fch(speed: I2cSpeed) -> Self {
        Self {
            speed,
            preconfigured: true,
            fifo_depth: 16,
            disable_delay_ns: 5_000, // 5 us delayed disable
            byte_time_override_ns: None,
            initial_busy_until_ns: 0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct TxCmd {
    data: u8,
    is_read: bool,
    stop: bool,
    restart: bool,
}

#[derive(Debug, Clone, Copy)]
enum InFlightOutcome {
    WriteOk { stop: bool },
    ReadOk { byte: u8, stop: bool },
    Abort(I2cAbort),
}

#[derive(Debug, Clone, Copy)]
struct InFlight {
    complete_at_ns: u64,
    outcome: InFlightOutcome,
}

/// Strict Synopsys DesignWare APB I2C controller (`AMDI0010`).
pub struct DesignWareI2c {
    config: DesignWareConfig,
    clock: Clock,
    pub bus: SharedI2cBus,

    // Registers
    ic_con: Reg<u32, Con::Register>,
    ic_tar: Reg<u32, Tar::Register>,
    ss_scl_hcnt: u32,
    ss_scl_lcnt: u32,
    fs_scl_hcnt: u32,
    fs_scl_lcnt: u32,
    intr_mask: u32,
    /// The latched interrupts. The FIFO levels add `RX_FULL` and `TX_EMPTY`.
    raw_intr_stat: Reg<u32, Interrupt::Register>,
    rx_tl: u32,
    tx_tl: u32,
    ic_enable: u32,
    enable_status: bool,
    disable_complete_ns: Option<u64>,
    sda_hold: u32,
    tx_abrt_source: Reg<u32, AbortSource::Register>,
    fs_spklen: u32,

    // FIFOs & bus state machine
    tx_fifo: VecDeque<TxCmd>,
    rx_fifo: VecDeque<u8>,
    bus_active: bool,
    current_dir_is_read: Option<bool>,
    in_flight: Option<InFlight>,

    violations: Vec<I2cViolation>,
}

impl DesignWareI2c {
    pub fn new(config: DesignWareConfig, clock: Clock, bus: SharedI2cBus) -> Self {
        let (ic_con, ss_h, ss_l, fs_h, fs_l, sda_hold, fs_spklen) = if config.preconfigured {
            let con = (Con::MASTER_MODE::SET
                + Con::SPEED.val(config.speed.ic_con_bits())
                + Con::RESTART_EN::SET
                + Con::SLAVE_DISABLE::SET)
                .value;
            match config.speed {
                I2cSpeed::Standard100k => (con, 600, 700, 0, 0, 45, 2),
                I2cSpeed::Fast400k => (con, 0, 0, 117, 245, 45, 2),
            }
        } else {
            (0, 0, 0, 0, 0, 0, 0)
        };

        Self {
            config,
            clock,
            bus,
            ic_con: Reg::new(ic_con),
            ic_tar: Reg::new(0x55),
            ss_scl_hcnt: ss_h,
            ss_scl_lcnt: ss_l,
            fs_scl_hcnt: fs_h,
            fs_scl_lcnt: fs_l,
            intr_mask: 0x242, // Typical coreboot/reset mask; polling driver must zero it
            raw_intr_stat: Reg::default(),
            rx_tl: 0,
            tx_tl: 0,
            ic_enable: 0,
            enable_status: false,
            disable_complete_ns: None,
            sda_hold,
            tx_abrt_source: Reg::default(),
            fs_spklen,
            tx_fifo: VecDeque::new(),
            rx_fifo: VecDeque::new(),
            bus_active: false,
            current_dir_is_read: None,
            in_flight: None,
            violations: Vec::new(),
        }
    }

    pub fn take_violations(&mut self) -> Vec<I2cViolation> {
        std::mem::take(&mut self.violations)
    }

    fn byte_time_ns(&self) -> u64 {
        if let Some(ov) = self.config.byte_time_override_ns {
            return ov;
        }
        if self.ic_con.matches_all(Con::SPEED::Standard) {
            I2cSpeed::Standard100k.byte_time_ns()
        } else {
            I2cSpeed::Fast400k.byte_time_ns()
        }
    }

    fn target_addr(&self) -> u8 {
        self.ic_tar.read(Tar::ADDRESS) as u8
    }

    /// Ends the transfer on the bus, if there is one.
    fn stop_bus(&mut self, now_ns: u64) {
        if self.bus_active {
            self.bus.borrow_mut().stop(self.target_addr(), now_ns);
            self.bus_active = false;
            self.current_dir_is_read = None;
        }
    }

    fn disable(&mut self, now_ns: u64) {
        self.enable_status = false;
        self.tx_fifo.clear();
        self.in_flight = None;
        self.stop_bus(now_ns);
    }

    fn record_abort(&mut self, abort: I2cAbort, now_ns: u64) {
        self.tx_abrt_source.modify(match abort {
            I2cAbort::AddressNack => AbortSource::ADDRESS_7BIT_NOACK::SET,
            I2cAbort::DataNack => AbortSource::TX_DATA_NOACK::SET,
            I2cAbort::ArbitrationLost => AbortSource::ARBITRATION_LOST::SET,
        });
        self.raw_intr_stat.modify(Interrupt::TX_ABRT::SET);
        self.tx_fifo.clear();
        self.stop_bus(now_ns);
    }

    /// Advance timed disable, in-flight byte transfers, and attached slaves.
    pub fn process(&mut self) {
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);

        // Complete pending delayed disable.
        if let Some(deadline) = self.disable_complete_ns
            && now >= deadline
        {
            self.disable_complete_ns = None;
            self.disable(now);
        }

        // Complete any finished in-flight byte transfer.
        loop {
            if let Some(flight) = self.in_flight {
                if now < flight.complete_at_ns {
                    break;
                }
                self.in_flight = None;
                match flight.outcome {
                    InFlightOutcome::WriteOk { stop } => {
                        if stop {
                            self.stop_bus(now);
                            self.raw_intr_stat.modify(Interrupt::STOP_DET::SET);
                        }
                    }
                    InFlightOutcome::ReadOk { byte, stop } => {
                        if self.rx_fifo.len() < self.config.fifo_depth {
                            self.rx_fifo.push_back(byte);
                        }
                        if stop {
                            self.stop_bus(now);
                            self.raw_intr_stat.modify(Interrupt::STOP_DET::SET);
                        }
                    }
                    InFlightOutcome::Abort(abort) => {
                        self.record_abort(abort, now);
                        break;
                    }
                }
            }

            // Start next queued TX FIFO command if enabled and not aborted.
            if !self.enable_status || self.raw_intr_stat.is_set(Interrupt::TX_ABRT) {
                break;
            }
            let Some(cmd) = self.tx_fifo.pop_front() else {
                break;
            };
            self.launch_cmd(cmd, now);
        }
    }

    fn launch_cmd(&mut self, cmd: TxCmd, now: u64) {
        let addr = self.target_addr();
        let need_start =
            !self.bus_active || cmd.restart || self.current_dir_is_read != Some(cmd.is_read);
        let mut total_stretch = 0u64;

        if need_start {
            // If restart is disabled while bus is active, issue STOP first.
            if !self.ic_con.is_set(Con::RESTART_EN) {
                self.stop_bus(now);
            }
            match self.bus.borrow_mut().start(addr, cmd.is_read, now) {
                Ok(stretch) => {
                    self.bus_active = true;
                    self.current_dir_is_read = Some(cmd.is_read);
                    total_stretch = total_stretch.saturating_add(stretch);
                }
                Err(abort) => {
                    self.in_flight = Some(InFlight {
                        complete_at_ns: now.saturating_add(self.byte_time_ns()),
                        outcome: InFlightOutcome::Abort(abort),
                    });
                    return;
                }
            }
        }

        if cmd.is_read {
            match self.bus.borrow_mut().read_byte(addr, now) {
                Ok((byte, stretch)) => {
                    total_stretch = total_stretch.saturating_add(stretch);
                    self.in_flight = Some(InFlight {
                        complete_at_ns: now
                            .saturating_add(self.byte_time_ns())
                            .saturating_add(total_stretch),
                        outcome: InFlightOutcome::ReadOk {
                            byte,
                            stop: cmd.stop,
                        },
                    });
                }
                Err(abort) => {
                    self.in_flight = Some(InFlight {
                        complete_at_ns: now.saturating_add(self.byte_time_ns()),
                        outcome: InFlightOutcome::Abort(abort),
                    });
                }
            }
        } else {
            match self.bus.borrow_mut().write_byte(addr, cmd.data, now) {
                Ok(stretch) => {
                    total_stretch = total_stretch.saturating_add(stretch);
                    self.in_flight = Some(InFlight {
                        complete_at_ns: now
                            .saturating_add(self.byte_time_ns())
                            .saturating_add(total_stretch),
                        outcome: InFlightOutcome::WriteOk { stop: cmd.stop },
                    });
                }
                Err(abort) => {
                    self.in_flight = Some(InFlight {
                        complete_at_ns: now.saturating_add(self.byte_time_ns()),
                        outcome: InFlightOutcome::Abort(abort),
                    });
                }
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let now = self.clock.now();
        let initial_busy =
            (self.config.initial_busy_until_ns > now).then_some(self.config.initial_busy_until_ns);
        let flight = self.in_flight.map(|f| f.complete_at_ns);
        let disable = self.disable_complete_ns;
        let slave = self.bus.borrow().next_event_ns();
        [initial_busy, flight, disable, slave]
            .into_iter()
            .flatten()
            .min()
    }

    /// Level of the controller's masked interrupt output (IC_INTR_STAT).
    pub fn interrupt_pending(&self) -> bool {
        self.compute_raw_intr().get() & self.intr_mask != 0
    }

    fn compute_raw_intr(&self) -> Reg<u32, Interrupt::Register> {
        let rx_full = self.rx_fifo.len() > self.rx_tl as usize;
        let tx_empty = self.enable_status && self.tx_fifo.len() <= self.tx_tl as usize;
        let mut raw = self.raw_intr_stat;
        raw.modify(
            Interrupt::RX_FULL.val(rx_full.into()) + Interrupt::TX_EMPTY.val(tx_empty.into()),
        );
        raw
    }

    fn compute_status(&self) -> u32 {
        let now = self.clock.now();
        let initial_busy = now < self.config.initial_busy_until_ns;
        let mst_activity =
            initial_busy || self.bus_active || self.in_flight.is_some() || !self.tx_fifo.is_empty();
        let tx_empty = self.tx_fifo.is_empty() && self.in_flight.is_none();
        (Status::ACTIVITY.val(mst_activity.into())
            + Status::MASTER_ACTIVITY.val(mst_activity.into())
            + Status::TX_NOT_FULL.val((self.tx_fifo.len() < self.config.fifo_depth).into())
            + Status::TX_EMPTY.val(tx_empty.into())
            + Status::RX_NOT_EMPTY.val((!self.rx_fifo.is_empty()).into())
            + Status::RX_FULL.val((self.rx_fifo.len() >= self.config.fifo_depth).into()))
        .value
    }

    fn check_disabled(&mut self, reg: &'static str, offset: u64, value: u32) -> bool {
        if self.enable_status {
            self.violations
                .push(I2cViolation::ConfigWhileEnabled { reg, offset, value });
            return false;
        }
        true
    }
}

impl Device for DesignWareI2c {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.process();
        let aligned = offset & !3;
        let word = match aligned {
            REG_IC_CON => self.ic_con.get(),
            REG_IC_TAR => self.ic_tar.get(),
            REG_IC_DATA_CMD => {
                if let Some(b) = self.rx_fifo.pop_front() {
                    u32::from(b)
                } else {
                    self.violations.push(I2cViolation::RxFifoUnderflow);
                    0
                }
            }
            REG_IC_SS_SCL_HCNT => self.ss_scl_hcnt,
            REG_IC_SS_SCL_LCNT => self.ss_scl_lcnt,
            REG_IC_FS_SCL_HCNT => self.fs_scl_hcnt,
            REG_IC_FS_SCL_LCNT => self.fs_scl_lcnt,
            REG_IC_INTR_STAT => self.compute_raw_intr().get() & self.intr_mask,
            REG_IC_INTR_MASK => self.intr_mask,
            REG_IC_RAW_INTR_STAT => self.compute_raw_intr().get(),
            REG_IC_RX_TL => self.rx_tl,
            REG_IC_TX_TL => self.tx_tl,
            REG_IC_CLR_INTR => {
                self.raw_intr_stat.set(0);
                self.tx_abrt_source.set(0);
                0
            }
            REG_IC_CLR_TX_ABRT => {
                self.raw_intr_stat.modify(Interrupt::TX_ABRT::CLEAR);
                self.tx_abrt_source.set(0);
                0
            }
            REG_IC_CLR_STOP_DET => {
                self.raw_intr_stat.modify(Interrupt::STOP_DET::CLEAR);
                0
            }
            REG_IC_ENABLE => self.ic_enable,
            REG_IC_STATUS => self.compute_status(),
            REG_IC_TXFLR => self.tx_fifo.len() as u32,
            REG_IC_RXFLR => self.rx_fifo.len() as u32,
            REG_IC_SDA_HOLD => self.sda_hold,
            REG_IC_TX_ABRT_SOURCE => self.tx_abrt_source.get(),
            REG_IC_ENABLE_STATUS => u32::from(self.enable_status),
            REG_IC_FS_SPKLEN => self.fs_spklen,
            REG_IC_COMP_PARAM_1 => {
                let depth = self.config.fifo_depth.saturating_sub(1) as u32;
                (CompParam1::APB_DATA_WIDTH::Bits32
                    + CompParam1::RX_BUFFER_DEPTH.val(depth)
                    + CompParam1::TX_BUFFER_DEPTH.val(depth))
                .value
            }
            REG_IC_COMP_VERSION => IC_COMP_VERSION_VALUE,
            REG_IC_COMP_TYPE => IC_COMP_TYPE_VALUE,
            _ => 0,
        };
        let shift = (offset & 3) * 8;
        (u64::from(word) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.process();
        let aligned = offset & !3;
        let Some(part) = femu_bus::block::Write::new(offset, width, value).part(aligned, 4) else {
            return;
        };
        let val = if aligned == REG_IC_DATA_CMD {
            part.apply(0, u32::MAX.into(), 0)
        } else {
            let cur = match aligned {
                REG_IC_CON => self.ic_con.get(),
                REG_IC_TAR => self.ic_tar.get(),
                REG_IC_SS_SCL_HCNT => self.ss_scl_hcnt,
                REG_IC_SS_SCL_LCNT => self.ss_scl_lcnt,
                REG_IC_FS_SCL_HCNT => self.fs_scl_hcnt,
                REG_IC_FS_SCL_LCNT => self.fs_scl_lcnt,
                REG_IC_INTR_MASK => self.intr_mask,
                REG_IC_RX_TL => self.rx_tl,
                REG_IC_TX_TL => self.tx_tl,
                REG_IC_ENABLE => self.ic_enable,
                REG_IC_SDA_HOLD => self.sda_hold,
                REG_IC_FS_SPKLEN => self.fs_spklen,
                _ => 0,
            };
            part.apply(u64::from(cur), u32::MAX.into(), 0)
        } as u32;
        match aligned {
            REG_IC_CON => {
                if self.check_disabled("IC_CON", offset, val) {
                    let con = Reg::<u32, Con::Register>::new(val);
                    let speed_bits = con.read(Con::SPEED);
                    if self.config.preconfigured
                        && speed_bits != 0
                        && speed_bits != self.config.speed.ic_con_bits()
                    {
                        let actual_hz = match speed_bits {
                            1 => 100_000,
                            2 => 400_000,
                            _ => 0,
                        };
                        self.violations.push(I2cViolation::SpeedMismatch {
                            expected_hz: self.config.speed.hz(),
                            actual_hz,
                        });
                    }
                    self.ic_con = con;
                }
            }
            REG_IC_TAR => {
                if self.check_disabled("IC_TAR", offset, val) {
                    self.ic_tar.set(val & 0x3fff);
                }
            }
            REG_IC_DATA_CMD => {
                if !self.enable_status {
                    self.violations
                        .push(I2cViolation::DataCmdWhileDisabled { value: val });
                    return;
                }
                if self.raw_intr_stat.is_set(Interrupt::TX_ABRT) {
                    self.violations
                        .push(I2cViolation::DataCmdWhileTxAbortPending { value: val });
                    return;
                }
                if self.tx_fifo.len() >= self.config.fifo_depth {
                    self.violations
                        .push(I2cViolation::TxFifoOverflow { value: val });
                    return;
                }
                let cmd = Reg::<u32, DataCmd::Register>::new(val);
                let cmd = TxCmd {
                    data: cmd.read(DataCmd::DATA) as u8,
                    is_read: cmd.is_set(DataCmd::READ),
                    stop: cmd.is_set(DataCmd::STOP),
                    restart: cmd.is_set(DataCmd::RESTART),
                };
                self.tx_fifo.push_back(cmd);
                self.process();
            }
            REG_IC_SS_SCL_HCNT => {
                if self.check_disabled("IC_SS_SCL_HCNT", offset, val) {
                    self.ss_scl_hcnt = val & 0xffff;
                }
            }
            REG_IC_SS_SCL_LCNT => {
                if self.check_disabled("IC_SS_SCL_LCNT", offset, val) {
                    self.ss_scl_lcnt = val & 0xffff;
                }
            }
            REG_IC_FS_SCL_HCNT => {
                if self.check_disabled("IC_FS_SCL_HCNT", offset, val) {
                    self.fs_scl_hcnt = val & 0xffff;
                }
            }
            REG_IC_FS_SCL_LCNT => {
                if self.check_disabled("IC_FS_SCL_LCNT", offset, val) {
                    self.fs_scl_lcnt = val & 0xffff;
                }
            }
            REG_IC_INTR_MASK => {
                self.intr_mask = val & 0x3fff;
            }
            REG_IC_RX_TL => {
                self.rx_tl = val & 0xff;
            }
            REG_IC_TX_TL => {
                self.tx_tl = val & 0xff;
            }
            REG_IC_ENABLE => {
                self.ic_enable = val & 0x3;
                if Reg::<u32, Enable::Register>::new(val).is_set(Enable::ENABLE) {
                    self.enable_status = true;
                    self.disable_complete_ns = None;
                } else if self.enable_status {
                    if self.config.disable_delay_ns == 0 {
                        self.disable(self.clock.now());
                    } else if self.disable_complete_ns.is_none() {
                        self.disable_complete_ns = Some(
                            self.clock
                                .now()
                                .saturating_add(self.config.disable_delay_ns),
                        );
                    }
                }
            }
            REG_IC_SDA_HOLD => {
                if self.check_disabled("IC_SDA_HOLD", offset, val) {
                    self.sda_hold = val & 0x00ff_ffff;
                }
            }
            REG_IC_FS_SPKLEN if self.check_disabled("IC_FS_SPKLEN", offset, val) => {
                self.fs_spklen = val & 0xff;
            }
            _ => {}
        }
    }
}

impl MmioPeripheral for DesignWareI2c {
    fn label(&self) -> &'static str {
        "designware_i2c"
    }

    fn tick(&mut self, _dma: &mut DmaContext<'_>) {
        self.process();
    }

    fn next_event_ns(&self) -> Option<u64> {
        DesignWareI2c::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        DesignWareI2c::take_violations(self)
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}
