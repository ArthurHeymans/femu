//! Native ARC600 machine for the ThinkPad T480 EC. Direct flash entry, not
//! silicon boot ROM. Both guest images use the same devices and clock.
#![forbid(unsafe_code)]

mod battery;
mod board;
mod charger;
mod diode;
mod flash;
mod gpio;
mod lpc;
pub mod pd;
pub use battery::{
    SBS_DISCHARGING, SBS_FULLY_CHARGED, SBS_FULLY_DISCHARGED, SBS_OVER_CHARGED_ALARM,
    SBS_OVER_TEMP_ALARM, SBS_TERMINATE_CHARGE_ALARM, SBS_TERMINATE_DISCHARGE_ALARM,
};
pub use charger::ChargerView;
pub mod host;
pub mod power;
mod ps2;
mod thermal;
mod timing;

/// Nominal MEC1653 main clock in Hz (shared by `timing` and `thermal`).
pub(crate) const MCLK_HZ: u64 = 20_270_000;
pub(crate) const NS_PER_SEC: u64 = 1_000_000_000;

/// CRC-8 (polynomial `x^8 + x^2 + x + 1 = 0x07`, init `0x00`) shared by SMBus PEC and PECI.
pub(crate) fn crc8_update(crc: u8, byte: u8) -> u8 {
    (0..8).fold(crc ^ byte, |c, _| {
        if c & 0x80 != 0 {
            (c << 1) ^ 0x07
        } else {
            c << 1
        }
    })
}

pub(crate) fn crc8(bytes: &[u8]) -> u8 {
    bytes.iter().copied().fold(0u8, crc8_update)
}

use battery::Battery;
use board::Board;
pub use board::LedState;
use femu_arc600::{Bus, Cpu};
use femu_bus::{Clock, Width};
use femu_core::{AccessEvent, Coverage, Pc, Runnable, StopReason, Trace};
use flash::Flash;
use host::Host;
use lpc::{KbcIrq, Lpc};
use power::Power;
use ps2::Ps2;
pub use ps2::Ps2Device;
use thermal::Thermal;
use timing::Timing;

const SRAM: u32 = 0x800000;
const SRAM_LEN: usize = 0x4000;
/// Where the EC runs code from SRAM (DS00001592B §16.4.2).
const SRAM_CODE: u32 = 0x60000;
/// AHB SRAM Configuration Register.
const SRAM_CONFIG: u32 = 0xf0fc00;
const FLASH_LIMIT: usize = 0x46000;

/// Value of input bits that no model drives.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Fill {
    /// Reject the read (strict, the default).
    Reject,
    Zeros,
    Ones,
    /// Fresh pseudo-random bits on every read (xorshift64, nonzero seed).
    Random(u64),
}

impl Fill {
    fn next(&mut self) -> Option<u32> {
        match self {
            Self::Reject => None,
            Self::Zeros => Some(0),
            Self::Ones => Some(u32::MAX),
            Self::Random(x) => {
                *x ^= *x << 13;
                *x ^= *x >> 7;
                *x ^= *x << 17;
                Some(*x as u32)
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Reset {
    External,
    Watchdog,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Access {
    pub pc: u32,
    pub addr: u32,
    pub size: u8,
    /// None denotes a read, not a supplied read value.
    pub write: Option<u32>,
}

#[derive(Clone, Copy)]
enum Target {
    Timing,
    Board,
    Power,
    Host,
    Battery,
    Thermal,
    Lpc,
    Ps2,
    Diodes,
    Flash,
    Unknown,
}

impl Target {
    fn decode(addr: u32) -> Self {
        match addr {
            0xf00400..=0xf0040f
            | 0xf00c00..=0xf00fff
            | 0xf05000..=0xf0500f
            | 0xf0c000..=0xf0c3ff
            | 0xf0c800..=0xf0cbff
            | 0xf0cc00..=0xf0cc95
            | 0xf0cd00..=0xf0cdff => Self::Timing,
            0xf0c408
            | 0xf0c660
            | 0xf0c664
            | 0xf0c66c
            | 0xf0c500
            | 0xf0c504
            | 0xf0c508
            | 0xf0c518
            | 0xf0c5e8
            | 0xff3394
            | 0xffc100..=0xffc1ff => Self::Power,
            0xf02000..=0xf020ff | 0xff0500..=0xff05ff | 0xff0730 | 0xff3368 => Self::Host,
            _ if Host::owns_acpi(addr) => Self::Host,
            0xf01800..=0xf019ff | 0xf02400..=0xf0253f => Self::Battery,
            0xf05800..=0xf06bff => Self::Thermal,
            0xf02c00..=0xf02c0f
            | 0xf0c400..=0xf0c7ff
            | 0xf0d000..=0xf0d023
            | 0xf08400..=0xf08514
            | 0xff4400..=0xff443f => Self::Board,
            0xf08800..=0xf0880f => Self::Ps2,
            0xf04c00..=0xf04cff => Self::Diodes,
            SRAM_CONFIG => Self::Flash,
            _ if Flash::owns(addr) => Self::Flash,
            _ if Lpc::owns(addr) => Self::Lpc,
            _ => Self::Unknown,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Timing => "mec.timing",
            Self::Board => "mec.board",
            Self::Power => "mec.power",
            Self::Host => "mec.host",
            Self::Battery => "mec.battery",
            Self::Thermal => "mec.thermal",
            Self::Lpc => "mec.lpc",
            Self::Ps2 => "mec.ps2",
            Self::Diodes => "mec.diodes",
            Self::Flash => "mec.flash",
            Self::Unknown => "mec.unknown",
        }
    }

    fn coverage(self, addr: u32) -> Coverage {
        match self {
            Self::Board => Board::coverage(addr),
            Self::Lpc => Lpc::coverage(addr),
            Self::Diodes => Coverage::StorageOnly,
            Self::Timing if addr == 0xf0c808 => Coverage::AssumedSuccess,
            Self::Timing
                if matches!(
                    addr,
                    0xf0c800 | 0xf0c80c | 0xf0c810 | 0xf0c814 | 0xf0c830 | 0xf0cc80
                ) =>
            {
                Coverage::StorageOnly
            }
            Self::Thermal if (0xf06800..0xf06c00).contains(&addr) => Coverage::AssumedSuccess,
            Self::Power if addr == 0xffc102 => Coverage::AssumedSuccess,
            Self::Unknown => Coverage::Unmapped,
            _ => Coverage::Decoded,
        }
    }
}

struct Devices {
    flash: Flash,
    /// RAM_Select: SRAM is also instruction memory (§16.9).
    ram_select: bool,
    ram: Box<[u8; SRAM_LEN]>,
    clock: Clock,
    timer: Timing,
    board: Board,
    host: Host,
    power: Power,
    battery: Battery,
    thermal: Thermal,
    lpc: Lpc,
    ps2: Ps2,
    trace: Trace,
    fault: Option<Access>,
    /// Part of the last EC clock cycle below 1 ns, in `1 / MCLK_HZ` ns.
    cycle_remainder: u64,
    last_mmio: Option<(Access, u32)>,
    /// What input bits that no model drives read as.
    fill: Fill,
    last_undetermined: u32,
    undetermined_reads: u64,
    pc: u32,
    mmio: u64,
}

impl Devices {
    /// The EC clock period in `1 / MCLK_HZ` ns: MCLK over EC_CLK_DIV
    /// (DS00001592B Table 7-37).
    fn cycle(&self) -> u64 {
        NS_PER_SEC * u64::from(self.timer.ec_clock_divider())
    }

    /// Time the next instruction takes. One cycle each is the best case:
    /// the multi-cycle instructions and stalls of the ARC625D are not modeled.
    fn instruction_ns(&self) -> u64 {
        (self.cycle() + self.cycle_remainder) / MCLK_HZ
    }

    /// `cycle` as it was when the instruction started: a new divider counts
    /// from the next one.
    fn advance_instruction(&mut self, cycle: u64) {
        let elapsed = cycle + self.cycle_remainder;
        self.cycle_remainder = elapsed % MCLK_HZ;
        self.clock.advance(elapsed / MCLK_HZ);
    }

    fn connect_pads(&mut self) {
        let bgpo = self.timer.bgpo_levels();
        self.board.bgpo = bgpo;
        self.power.set_bgpo_levels(bgpo);
        let pins = &self.board;
        self.timer.set_reference_pin(pins.function_one(0xf0c5d4));
        self.battery.set_mux(pins.smbus_mux());
        self.thermal.set_mux(
            pins.function_one(0xf0c4b0),
            pins.function_one(0xf0c4a0),
            pins.function_one(0xf0c488) && pins.function_one(0xf0c490),
        );
        // GPIO053: KBD_BL_PWM.
        self.thermal.set_backlight_mux(pins.function_one(0xf0c4ac));
        self.ps2.set_mux(pins.clickpad_mux());
        let (kso, ksi) = pins.matrix_mux();
        self.host.set_matrix_mux(kso, ksi);
    }

    fn external_gpio(&self, pin: u32) -> Option<bool> {
        self.power
            .gpio_input_pin(pin)
            .or_else(|| self.host.gpio_input_pin(pin))
    }

    fn tick(&mut self) {
        let now = self.clock.now();
        self.power.set_bgpo_levels(self.timer.bgpo_levels());
        self.power.tick(now);
        self.timer.tick(now, self.power.bpwrg());
        self.flash.tick(now);
        if self.flash.take_activity() {
            self.timer.note_flash_activity();
        }
        self.thermal.set_cpu_powered(self.power.bpwrg());
        self.thermal.tick(now);
        self.battery
            .set_supply(self.power.ac(), self.power.register(0x101));
        self.battery.tick(now, &mut self.ram[..]);
        self.board.bgpo = self.timer.bgpo_levels();
        self.board.pd_irq = self.battery.pd().irq();
        let level = |pin| self.external_gpio(pin).unwrap_or(true);
        let (hotkey_n, lid_close_n) = (level(0o161), level(0o000));
        self.board.set_vci_pins(hotkey_n, lid_close_n);
        let gpio22 = self.board.gpio_irqs();
        let [peci, tach] = self.thermal.take_irqs();
        let [peci_level, tach_level] = self.thermal.irq_levels();
        let [ksc, kbc, ec] = self.host.take_irqs();
        self.ps2.tick(now);
        for (group, bits) in [
            (12, self.battery.take_irqs()),
            (15, self.flash.error_irqs()),
            (16, peci | peci_level),
            (17, tach | tach_level),
            (18, ksc),
            (19, kbc | self.ps2.take_irqs()),
            (20, ec),
            (22, gpio22),
        ] {
            if bits != 0 {
                self.timer.raise(group, bits);
            }
        }
    }

    fn memory(&self, addr: u32) -> Option<&[u8]> {
        if addr < self.flash.len() as u32 {
            return self.flash.bytes().get(addr as usize..);
        }
        self.ram.get(self.sram_offset(addr)?..)
    }

    /// SRAM is at its data address, and with RAM_Select also where code runs.
    fn sram_offset(&self, addr: u32) -> Option<usize> {
        let at = |base: u32| {
            let offset = addr.checked_sub(base)? as usize;
            (offset < SRAM_LEN).then_some(offset)
        };
        at(SRAM).or_else(|| self.ram_select.then(|| at(SRAM_CODE))?)
    }

    /// Whether the EC can fetch an instruction at `pc`.
    fn fetchable(&self, pc: u32) -> Result<(), String> {
        let in_flash = (pc as usize) < self.flash.len();
        let in_sram = pc < SRAM && self.sram_offset(pc).is_some();
        if in_flash && self.flash.is_detached() {
            return Err(format!(
                "instruction fetch at {pc:#x} while the registers own the flash"
            ));
        }
        if !in_flash && !in_sram {
            return Err(format!(
                "instruction fetch outside flash and SRAM at {pc:#x}"
            ));
        }
        Ok(())
    }

    fn access(&mut self, addr: u32, size: u8, write: Option<u32>) -> Result<u32, String> {
        let width = Width::from_bytes(usize::from(size))
            .filter(|w| !matches!(w, Width::B8))
            .ok_or_else(|| format!("bad bus width: {size}"))?;
        let device = Target::decode(addr);
        if let Target::Board = device {
            self.board.bgpo = self.timer.bgpo_levels();
        }
        let without_effect = match (write, device) {
            (Some(_), Target::Board) => self.board.without_effect(addr),
            _ => 0,
        };
        let result = if !addr.is_multiple_of(u32::from(size)) {
            None
        } else if let Some(v) = write {
            let ok = match device {
                Target::Timing => self.timer.write(addr, size, v),
                Target::Board => self.board.write(addr, size, v),
                Target::Host => self.host.write(addr, size, v),
                Target::Power => self.power.write(addr, size, v),
                Target::Thermal => self.thermal.write(addr, size, v),
                Target::Battery => self.battery.write(addr, size, v),
                Target::Lpc => self.lpc.write(addr, size, v),
                Target::Ps2 => self.ps2.write(addr, size, v, self.clock.now()),
                Target::Diodes => diode::accepts(addr, size),
                Target::Flash if addr == SRAM_CONFIG => {
                    self.ram_select = v == 1;
                    size == 4 && v <= 1
                }
                Target::Flash => self.flash.write(addr, size, v, self.clock.now()),
                Target::Unknown => false,
            };
            if ok && (0xf0c400..0xf0c700).contains(&addr) {
                self.connect_pads();
            }
            if ok && matches!(addr, 0xf0cc8c | 0xf0cc90 | 0xf0cc94) {
                let bgpo = self.timer.bgpo_levels();
                self.board.bgpo = bgpo;
                self.power.set_bgpo_levels(bgpo);
            }
            ok.then_some(v)
        } else {
            let power = &self.power;
            let host = &self.host;
            let external = |pin| {
                power
                    .gpio_input_pin(pin)
                    .or_else(|| host.gpio_input_pin(pin))
            };
            match device {
                Target::Timing => self.timer.read(addr, size),
                Target::Board => self.board.read_with(addr, size, external),
                Target::Host => self.host.read(addr, size),
                Target::Power => self.power.read(addr, size),
                Target::Thermal => self.thermal.read(addr, size),
                Target::Battery => self.battery.read(addr, size),
                Target::Lpc => self.lpc.read(addr, size),
                Target::Ps2 => self.ps2.read(addr, size),
                Target::Diodes => diode::accepts(addr, size).then_some(0),
                Target::Flash if addr == SRAM_CONFIG => {
                    (size == 4).then_some(self.ram_select.into())
                }
                Target::Flash => self.flash.read(addr, size),
                Target::Unknown => None,
            }
        };
        let undetermined = match (write, device, result) {
            (None, Target::Board, Some(_)) => self
                .board
                .undetermined_with(addr, |pin| self.external_gpio(pin)),
            (None, Target::Power, Some(_)) => self.power.undetermined(addr),
            (None, Target::Diodes, Some(_)) => 0xff,
            _ => 0,
        };
        let result = match result {
            Some(v) if undetermined != 0 => self
                .fill
                .next()
                .map(|fill| v & !undetermined | fill & undetermined),
            result => result,
        };
        self.mmio += 1;
        let coverage = match result {
            None => Coverage::Unmodelled,
            Some(_) if undetermined != 0 => {
                self.undetermined_reads += 1;
                Coverage::AssumedSuccess
            }
            Some(_) => device.coverage(addr),
        };
        if let Some(audit) = &mut self.trace.audit {
            audit.record(AccessEvent {
                target: device.label(),
                offset: addr.into(),
                width,
                write: write.is_some(),
                value: result.or(write).unwrap_or_default().into(),
                coverage,
            });
        }
        let op = if write.is_some() { "write" } else { "read" };
        let access = Access {
            pc: self.pc,
            addr,
            size,
            write,
        };
        let Some(value) = result else {
            self.fault = Some(access);
            return Err(format!(
                "{} {op} {addr:#08x}/{size} at {:#08x} rejected",
                device.label(),
                self.pc
            ));
        };
        self.last_mmio = Some((access, value));
        self.last_undetermined = undetermined | without_effect;
        if self.trace.text_enabled() {
            self.trace
                .event(format_args!(
                    "{} {op} {addr:#08x}/{size} {value:#x} {coverage:?}",
                    device.label()
                ))
                .map_err(|e| e.to_string())?;
        }
        Ok(value)
    }
}

impl Bus for Devices {
    fn read(&mut self, addr: u32, size: u8) -> Result<u32, String> {
        if (addr as usize) < self.flash.len() && self.flash.is_detached() {
            return Err(format!(
                "read of {addr:#x} at {:#x} while the registers own the flash",
                self.pc
            ));
        }
        if let Some(bytes) = self.memory(addr) {
            let mut out = [0; 4];
            let n = usize::from(size);
            if !matches!(n, 1 | 2 | 4) || n > bytes.len() {
                return Err(format!("invalid memory read {addr:#x}/{size}"));
            }
            out[..n].copy_from_slice(&bytes[..n]);
            return Ok(u32::from_le_bytes(out));
        }
        self.access(addr, size, None)
    }

    fn write(&mut self, addr: u32, size: u8, value: u32) -> Result<(), String> {
        let v = match size {
            1 => value & 0xff,
            2 => value & 0xffff,
            4 => value,
            _ => return Err(format!("invalid memory write {addr:#x}/{size}")),
        };
        if let Some(offset) = self.sram_offset(addr) {
            let n = usize::from(size);
            let dst = self
                .ram
                .get_mut(offset..offset + n)
                .ok_or_else(|| format!("SRAM overrun {addr:#x}/{size}"))?;
            dst.copy_from_slice(&v.to_le_bytes()[..n]);
            return Ok(());
        }
        self.access(addr, size, Some(v)).map(|_| ())
    }
}

pub struct Machine {
    cpu: Cpu,
    dev: Devices,
    instructions: u64,
    asleep_ns: u64,
    resets: Vec<(u64, Reset)>,
    interrupts: [u64; 32],
}

impl Machine {
    pub fn new(flash: Vec<u8>) -> Result<Self, String> {
        Self::with_trace(flash, Trace::discard())
    }

    pub fn with_trace(flash: Vec<u8>, trace: Trace) -> Result<Self, String> {
        if !(8..=FLASH_LIMIT).contains(&flash.len()) || flash.starts_with(b"_EC\x01") {
            return Err("expected a raw ARC EC image (not an FL2 container)".into());
        }
        let mut machine = Self {
            cpu: Cpu::new(),
            dev: Devices {
                flash: Flash::new(flash),
                ram_select: false,
                ram: Box::new([0; SRAM_LEN]),
                clock: Clock::new(),
                timer: Timing::default(),
                board: Board::default(),
                host: Host::default(),
                power: Power::default(),
                battery: Battery::default(),
                thermal: Thermal::default(),
                lpc: Lpc::default(),
                ps2: Ps2::default(),
                trace,
                fault: None,
                cycle_remainder: 0,
                last_mmio: None,
                fill: Fill::Reject,
                last_undetermined: 0,
                undetermined_reads: 0,
                pc: 0,
                mmio: 0,
            },
            instructions: 0,
            asleep_ns: 0,
            resets: Vec::new(),
            interrupts: [0; 32],
        };
        machine.dev.connect_pads();
        Ok(machine)
    }

    /// Read-only CPU state for debugging and checks.
    pub fn cpu(&self) -> &Cpu {
        &self.cpu
    }
    pub fn now_ns(&self) -> u64 {
        self.dev.clock.now()
    }
    /// How long the CPU has slept (SLEEP instruction) since cold boot.
    pub fn asleep_ns(&self) -> u64 {
        self.asleep_ns
    }
    /// Time the next instruction takes at the programmed EC clock.
    pub fn instruction_ns(&self) -> u64 {
        self.dev.instruction_ns()
    }
    pub fn ec_ready(&self) -> bool {
        self.dev.host.ec_ready()
    }
    pub fn fault(&self) -> Option<Access> {
        self.dev.fault
    }
    pub fn resets(&self) -> &[(u64, Reset)] {
        &self.resets
    }
    /// Falling edges driven on `-EC_SCI` (GPIO100) since cold boot. The pin
    /// is pulsed, so the host side must latch edges, as a PCH GPE does.
    pub fn sci_pulses(&self) -> u64 {
        self.dev.power.sci_pulses()
    }
    pub fn keyboard_irqs(&self) -> (bool, bool) {
        let (keyboard, aux) = self.dev.host.kbc_host_irqs();
        (
            keyboard && self.dev.lpc.routes(KbcIrq::Keyboard),
            aux && self.dev.lpc.routes(KbcIrq::Aux),
        )
    }
    pub fn interrupts(&self) -> &[u64; 32] {
        &self.interrupts
    }
    /// Most recent completed bus operation and its transferred value. This
    /// does not read the register again (reads may acknowledge interrupts).
    pub fn last_mmio(&self) -> Option<(Access, u32)> {
        self.dev.last_mmio
    }
    /// Bits of the last completed access that do not matter: read bits no
    /// model drives, or written bits that cannot change device state.
    pub fn last_undetermined(&self) -> u32 {
        self.dev.last_undetermined
    }
    pub fn undetermined_reads(&self) -> u64 {
        self.dev.undetermined_reads
    }
    /// Exploration only: accept reads of input bits that no model drives
    /// and fill them as `fill` says. Matching runs under several fills show
    /// a path does not depend on those bits in the ways the fills vary them;
    /// they do not prove independence.
    pub fn explore_undetermined(&mut self, fill: Fill) {
        self.dev.fill = fill;
    }
    pub fn mmio_count(&self) -> u64 {
        self.dev.mmio
    }
    /// Read-only view of the 128-byte VBAT SRAM (`0xf0cd00..=0xf0cd7f`).
    pub fn vbat_sram(&self) -> &[u8] {
        self.dev.timer.vbat_sram()
    }
    /// Enable opt-in recording of charger, PD, ThinkEngine path, and AC histories.
    pub fn enable_history(&mut self) {
        self.dev.power.enable_history();
        self.dev.battery.enable_history();
    }
    pub fn kicks(&self) -> u64 {
        self.dev.timer.kicks()
    }
    pub fn power(&mut self) -> &mut Power {
        &mut self.dev.power
    }
    pub fn thermal(&mut self) -> &mut Thermal {
        &mut self.dev.thermal
    }
    pub fn battery(&mut self) -> &mut Battery {
        &mut self.dev.battery
    }
    /// The flash array as it is now.
    pub fn flash(&self) -> &[u8] {
        self.dev.flash.bytes()
    }
    /// Plug a PS/2 device into the ClickPad connector.
    pub fn attach_clickpad(&mut self, device: Box<dyn Ps2Device>) {
        self.dev.ps2.attach(device);
    }
    pub fn key(&mut self, col: u8, row: u8, down: bool) {
        self.dev.host.key(col, row, down);
    }
    /// Stored Pin Control value of an octal-numbered GPIO (e.g. `0o220`).
    pub fn pin_control(&self, pin: u32) -> u32 {
        self.dev.board.pin(pin)
    }

    /// The level a GPIO output is set to (octal GPIO number).
    pub fn output(&self, pin: u32) -> Option<bool> {
        self.dev.board.output(pin)
    }

    pub fn leds(&self) -> [LedState; 3] {
        self.dev.board.leds()
    }

    pub fn set_gpio036(&mut self, level: bool) {
        self.dev.board.gpio036 = level;
    }
    pub fn set_eeprom(&mut self, bytes: Box<[u8; 2048]>) {
        self.dev.board.set_eeprom(bytes);
    }
    /// VCI latch-reset writes that deasserted a latch.
    pub fn vci_effective_strobes(&self) -> u64 {
        self.dev.board.effective_strobes()
    }
    /// Returns the owning host interface label if an open LPC BAR uniquely claims `port`.
    pub fn claims_port(&self, port: u16) -> Option<&'static str> {
        if !self.dev.lpc.is_up() {
            return None;
        }
        self.dev.host.claims_port(port)
    }
    pub fn inb(&mut self, port: u16) -> Result<u8, String> {
        self.dev
            .lpc
            .is_up()
            .then(|| self.dev.host.inb(port))
            .flatten()
            .ok_or_else(|| format!("host read {port:#x} rejected"))
    }
    pub fn outb(&mut self, port: u16, value: u8) -> Result<(), String> {
        if self.dev.lpc.is_up() && self.dev.host.outb(port, value) {
            Ok(())
        } else {
            Err(format!("host write {port:#x} rejected"))
        }
    }

    /// Notifies the EC of a host platform reset (`PLTRST#`), resetting LPC host
    /// buffers without tearing down battery, thermal, or EC SRAM state.
    pub fn pltrst(&mut self) {
        self.dev.host.pltrst();
    }

    /// Next EC wake deadline in nanoseconds so a halted host CPU wakes for EC work.
    pub fn next_event_ns(&self) -> Option<u64> {
        Some(self.now_ns().saturating_add(1_000_000))
    }

    pub fn reset(&mut self, cause: Reset) {
        let now = self.now_ns();
        self.resets.push((now, cause));
        self.cpu = Cpu::new();
        self.dev.timer.reset(now, cause == Reset::Watchdog);
        self.dev.power.set_bgpo_levels(self.dev.timer.bgpo_levels());
        self.dev.power.reset(now);
        self.dev.timer.tick(now, self.dev.power.bpwrg());
        self.dev.board.warm_reset();
        self.dev.host.warm_reset();
        self.dev.battery.warm_reset(now);
        self.dev.thermal.warm_reset(now);
        self.dev.flash.reset();
        self.dev.ram_select = false;
        self.dev.lpc = Lpc::default();
        self.dev.ps2.warm_reset();
        self.dev.connect_pads();
        self.dev.fault = None;
    }

    /// Inject a CPU stall without stopping peripheral time or changing the
    /// watchdog load. End the stall on the first real expiry, or at the limit.
    pub fn stall_cpu(&mut self, budget_ns: u64) -> Result<(), String> {
        let end = self
            .now_ns()
            .checked_add(budget_ns)
            .ok_or("clock overflow")?;
        while self.now_ns() < end {
            self.dev.clock.advance((end - self.now_ns()).min(1000));
            self.dev.tick();
            if self.dev.timer.watchdog_expired() {
                self.reset(Reset::Watchdog);
                return Ok(());
            }
        }
        Err("no watchdog expiry during stall".into())
    }

    pub fn step_once(&mut self) -> Result<(), String> {
        if let Some(access) = self.fault() {
            return Err(format!("previous rejected access: {access:?}"));
        }
        self.dev.tick();
        if self.dev.timer.watchdog_expired() {
            self.reset(Reset::Watchdog);
        }
        if let Some(irq) = self.cpu.accept_pending(self.dev.timer.pending_lines()) {
            self.interrupts[irq as usize] += 1;
        }
        self.dev.pc = self.cpu.pc;
        self.dev.trace.at = self.pc();
        self.dev.fetchable(self.cpu.pc)?;
        if self.cpu.is_asleep() {
            self.asleep_ns += self.dev.instruction_ns();
        }
        let cycle = self.dev.cycle();
        self.cpu.execute_current(&mut self.dev)?;
        self.instructions += 1;
        self.dev.advance_instruction(cycle);
        Ok(())
    }

    /// Run to the last complete instruction at or before the host timestamp.
    pub fn advance_to(&mut self, ns: u64) -> Result<(), String> {
        if ns < self.now_ns() {
            return Err("cannot run the EC clock backwards".into());
        }
        while ns - self.now_ns() >= self.instruction_ns() {
            self.step_once()?;
        }
        Ok(())
    }
}

impl Runnable for Machine {
    fn step(&mut self) -> Result<(), StopReason> {
        self.step_once().map_err(StopReason::Fault)
    }
    fn pc(&self) -> Pc {
        Pc::Flat(self.cpu.pc.into())
    }
    fn disassemble(&mut self) -> String {
        match self.dev.memory(self.cpu.pc).and_then(|b| b.get(..2)) {
            Some(b) => format!("ARC halfword {:#06x}", u16::from_le_bytes([b[0], b[1]])),
            None => "unmapped".into(),
        }
    }
    fn instructions(&self) -> u64 {
        self.instructions
    }
    fn trace(&self) -> &Trace {
        &self.dev.trace
    }
    fn trace_mut(&mut self) -> &mut Trace {
        &mut self.dev.trace
    }
    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        let Some(bytes) = u32::try_from(addr).ok().and_then(|a| self.dev.memory(a)) else {
            return 0;
        };
        let len = bytes.len().min(buf.len());
        buf[..len].copy_from_slice(&bytes[..len]);
        len
    }
    fn report_gaps(&mut self) {}
    fn dump_state(&self) {
        eprintln!(
            "arc600 pc={:#08x} status32={:#010x} sp={:#08x} time={}ns mmio={} irq={:?} resets={:?}",
            self.cpu.pc,
            self.cpu.status32(),
            self.cpu.regs[28],
            self.now_ns(),
            self.dev.mmio,
            self.interrupts,
            self.resets
        );
    }
}
