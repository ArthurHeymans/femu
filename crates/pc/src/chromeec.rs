//! ChromeOS EC (NPCX/Zephyr) LPC/eSPI Host Command v3 and memory map device.
//!
//! Exposes the three standard LPC/eSPI I/O regions:
//! - Command/status ports (`0x200` data, `0x204` status)
//! - Host Command v3 256-byte packet buffer (`0x800..0x900`)
//! - 256-byte EC memory map (`0xe00..0xf00` on Framework, `0x900..0xa00` on Chromebooks)

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use femu_bus::{Clock, Device, Latch, Width};
use zerocopy::little_endian::{U16, U32};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

use crate::ucsi::{SYSTEM_FLAG_UCSI_EVENT, UcsiPpm, UsbCEvent};

const EC_LPC_STATUS_FROM_HOST: u8 = 0x02;
const EC_CMD_V3_TRIGGER: u8 = 0xda;

const EC_HOST_VERSION: u8 = 3;
const PACKET_LEN: usize = 256;
const EC_RES_SUCCESS: u16 = 0;
const EC_RES_INVALID_PARAM: u16 = 3;
const EC_IMAGE_RO: u32 = 1;

/// `struct ec_host_request`, followed by `data_len` bytes of parameters.
#[derive(Clone, Copy, FromBytes, Immutable, KnownLayout)]
#[repr(C)]
struct HostRequest {
    struct_version: u8,
    checksum: u8,
    command: U16,
    command_version: u8,
    _reserved: u8,
    data_len: U16,
}

/// `struct ec_host_response`, followed by `data_len` bytes of results.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct HostResponse {
    struct_version: u8,
    checksum: u8,
    result: U16,
    data_len: U16,
    _reserved: U16,
}

const MAX_DATA_LEN: usize = PACKET_LEN - size_of::<HostRequest>();

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct VersionResponse {
    ro: [u8; 32],
    rw: [u8; 32],
    _reserved: [u8; 32],
    current_image: U32,
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct ProtocolInfo {
    /// One bit per supported packet version.
    versions: U32,
    max_request: U16,
    max_response: U16,
    flags: U32,
}

/// The byte that makes `packet` sum to zero.
fn checksum(packet: &[u8]) -> u8 {
    packet
        .iter()
        .fold(0u8, |sum, &byte| sum.wrapping_add(byte))
        .wrapping_neg()
}

const EC_CMD_PROTO_VERSION: u16 = 0x0000;
const EC_CMD_HELLO: u16 = 0x0001;
const EC_CMD_GET_VERSION: u16 = 0x0002;
const EC_CMD_GET_PROTOCOL_INFO: u16 = 0x000b;
const EC_CMD_GET_FEATURES: u16 = 0x000d;

const EC_CMD_HOST_EVENT_GET_SCI_MASK: u16 = 0x89;
const EC_CMD_HOST_EVENT_SET_SCI_MASK: u16 = 0x8b;
const EC_CMD_NON_ACPI_NOTIFY: u16 = 0x3e07;
const EC_CMD_ACPI_NOTIFY: u16 = 0x3e10;
const READY_POLL_NS: u64 = 250_000_000;
const SCI_HALF_PERIOD_NS: u64 = 65_000;

// Lotus board_host_command.h SCI_HOST_EVENT_MASK. EC host events are
// numbered from one, unlike the zero-based GPE bits on the host.
const LOTUS_SCI_EVENTS: &[u8] = &[
    1, 2, 3, 4, 5, 6, 7, 8, // lid, power button, AC, battery
    17, 20, 21, // battery shutdown, hang detect/reboot
    57, 58, 59, 60, // STT, dGPU Type-C, UCSI, battery trip point
];

// SCI_HOST_WAKE_EVENT_MASK: lid, button, AC, battery, key and battery trip.
const LOTUS_WAKE_EVENTS: &[u8] = &[1, 2, 3, 4, 5, 8, 13, 60];

fn mask_for(events: &[u8]) -> u64 {
    events.iter().fold(0, |mask, &code| mask | event_mask(code))
}

fn event_mask(code: u8) -> u64 {
    1 << (code - 1)
}

/// The two lid host events are also the ACPI query codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Lid {
    Closed = 1,
    Open = 2,
}

/// Lotus's three F75303 probes followed by the AMD die sensor, in EC order.
#[derive(Clone, Copy, Debug)]
pub enum Sensor {
    Ambient,
    Charger,
    Apu,
    Die,
}

/// One EC temperature byte, excluding the reserved values 0xfc..=0xff.
#[derive(Clone, Copy, Debug)]
pub struct Temperature(u8);

impl Temperature {
    pub fn celsius(value: i16) -> Option<Self> {
        // EC_MEMMAP_TEMP_SENSOR holds whole kelvin minus 200.
        (-73..=178)
            .contains(&value)
            .then(|| Self((value + 73) as u8))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Charger {
    #[default]
    Connected,
    Disconnected,
}

/// An instantaneous fuel-gauge sample. No time-based charge integration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Battery {
    percent: u8,
    rate_ma: u16,
}

impl Battery {
    // Lotus ATL/NVT FRANDBAT01, 85 Wh at 15.48 V. Model an unworn pack.
    const FULL_MAH: u32 = 5490;
    const NOMINAL_MV: u32 = 15480;
    const LOW: u8 = 10;
    const CRITICAL: u8 = 4;

    pub fn new(percent: u8, rate_ma: u16) -> Option<Self> {
        (percent <= 100).then_some(Self { percent, rate_ma })
    }

    fn remaining(self) -> u32 {
        (Self::FULL_MAH * u32::from(self.percent) + 50) / 100
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Input {
    Lid(Lid),
    Charger(Charger),
    Battery(Option<Battery>),
    Temperature(Sensor, Temperature),
    UsbC(UsbCEvent),
}

#[derive(Default)]
struct Power {
    charger: Charger,
    battery: Option<Battery>,
}

tock_registers::register_bitfields![u8, BatteryFlags [
    AC OFFSET(0) NUMBITS(1) [], PRESENT OFFSET(1) NUMBITS(1) [],
    DISCHARGING OFFSET(2) NUMBITS(1) [], CHARGING OFFSET(3) NUMBITS(1) [],
    CRITICAL OFFSET(4) NUMBITS(1) []
]];

impl Power {
    fn publish(&self, map: &mut [u8; 256], ext: &mut Latch<256>) {
        let ac = self.charger == Charger::Connected;
        let mut flags = BatteryFlags::AC.val(u8::from(ac));
        // 0x48 is remaining capacity, not the AC-present flag at 0x4c.
        map[0x40..0x80].fill(0);
        map[0x24] = u8::from(self.battery.is_some());
        if let Some(pack) = self.battery {
            let full = pack.percent == 100;
            let charging = ac && !full && pack.rate_ma != 0;
            flags += BatteryFlags::PRESENT::SET
                + BatteryFlags::CHARGING.val(u8::from(charging))
                + BatteryFlags::DISCHARGING.val(u8::from(!ac))
                + BatteryFlags::CRITICAL.val(u8::from(pack.percent <= Battery::CRITICAL));
            let rate = if full && ac {
                0
            } else {
                u32::from(pack.rate_ma)
            };
            for (offset, value) in [
                (0x40, Battery::NOMINAL_MV),
                (0x44, rate),
                (0x48, pack.remaining().max(u32::from(!charging))),
                (0x50, Battery::FULL_MAH),
                (0x54, Battery::NOMINAL_MV),
                (0x58, Battery::FULL_MAH),
            ] {
                map[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
            }
            map[0x60..0x63].copy_from_slice(b"NVT");
            // Legacy EC strings have room for seven characters and a NUL.
            map[0x68..0x6f].copy_from_slice(b"FRANDBA");
            map[0x78..0x7c].copy_from_slice(b"LION");
            ext.write(6, Width::B1, u64::from(pack.percent));
            // Framework's BATT_STATUS: capacity in mAh, Li-ion, full.
            ext.write(7, Width::B1, 0x06 | u64::from(full));
        } else {
            ext.write(6, Width::B2, 0);
        }
        map[0x4c] = flags.value;
    }

    fn replace(&mut self, next: Option<Battery>, trip: u32) -> u64 {
        let old = std::mem::replace(&mut self.battery, next);
        match (old, next) {
            (None, None) => 0,
            (Some(old), Some(new)) => {
                let mut events = 0;
                for (limit, code) in [(Battery::LOW, 6), (Battery::CRITICAL, 7)] {
                    if old.percent > limit && new.percent <= limit {
                        events |= event_mask(code);
                    }
                }
                // Lotus battery.c: notify on a trip crossing, or report a
                // non-full sample when the OS has not programmed a trip.
                let (from, to) = (old.remaining(), new.remaining());
                if (trip == 0 && new.percent < 100)
                    || (from < trip && to > trip)
                    || (from > trip && to < trip)
                {
                    events |= event_mask(60);
                }
                events
            }
            _ => event_mask(8), // battery information changed
        }
    }
}

/// Host power indications observed by the EC, not SoC power residency.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum HostPower {
    #[default]
    Running,
    Standby,
}

tock_registers::register_bitfields![u8, PowerFlags [
    ENTER_S0IX OFFSET(6) NUMBITS(1) [], RESUME_S0IX OFFSET(7) NUMBITS(1) []
]];

fn next_period(now: u64, period: u64) -> u64 {
    now.saturating_add(period - now % period)
}

/// Lotus drives EC_SCI_L high for debounce, then low for one pulse.
#[derive(Default)]
enum Pulse {
    #[default]
    Idle,
    Debounce(u64),
    Low(u64),
}

/// Shared ChromeOS EC state backing the ACPI, host command and memmap ports.
pub struct ChromeEcState {
    packet: [u8; PACKET_LEN],
    memmap: [u8; 256],
    pub extended: Latch<256>,
    clock: Clock,
    lid: Lid,
    power: Power,
    ucsi: UcsiPpm,
    sensors: [Temperature; 4],
    sample_at: Option<u64>,
    scheduled: BTreeMap<u64, Vec<Input>>,
    pending: u64,
    runtime_mask: u64,
    host_power: HostPower,
    power_at: Option<u64>,
    check_ready: Option<u64>,
    pulse: Pulse,
    status: u8,
    pub commands: u64,
}

impl Default for ChromeEcState {
    fn default() -> Self {
        Self::new(Clock::new())
    }
}

impl ChromeEcState {
    pub fn new(clock: Clock) -> Self {
        let mut memmap = [0u8; 256];
        // temp_sensor_init publishes 296 K until the first sample, and
        // 0xff for absent channels. Never interpret empty RAM as 200 K.
        const RESET: Temperature = Temperature((296u16 - 200) as u8);
        memmap[..8].fill(RESET.0);
        memmap[8..16].fill(0xff);
        memmap[0x18..0x20].fill(0xff);
        memmap[0x23] = 2; // thermal version, second bank supported
        // EC_MEMMAP_ID ("EC"), version 1, Host Command v2+v3 flags.
        memmap[0x20] = b'E';
        memmap[0x21] = b'C';
        memmap[0x22] = 1;
        memmap[0x25] = 1; // EC_MEMMAP_SWITCHES_VERSION
        memmap[0x27] = 0x03;
        let power = Power::default();
        let ucsi = UcsiPpm::new();
        let mut extended = Latch::default();
        power.publish(&mut memmap, &mut extended);
        ucsi.publish(&mut extended);
        Self {
            packet: [0; PACKET_LEN],
            memmap,
            extended,
            clock,
            lid: Lid::Open,
            power,
            ucsi,
            sensors: [RESET; 4],
            sample_at: None,
            scheduled: BTreeMap::new(),
            pending: 0,
            runtime_mask: 0,
            host_power: HostPower::Running,
            power_at: None,
            check_ready: None,
            pulse: Pulse::Idle,
            status: 0,
            commands: 0,
        }
    }

    pub fn set_lid(&mut self, lid: Lid) {
        self.apply(Input::Lid(lid));
    }

    /// Establish the physical configuration before the host boots. A pack
    /// already fitted at power-on is not a hotplug event.
    pub fn with_inputs(clock: Clock, initial: &[Input]) -> Self {
        let mut ec = Self::new(clock);
        for &input in initial {
            ec.update(input, false);
        }
        ec
    }

    /// Schedule against the same virtual clock as EC sampling and SCI. A
    /// halted guest must still see this deadline in next_event_ns().
    pub fn schedule(&mut self, input: Input, delay_ms: u32) {
        if delay_ms == 0 {
            self.apply(input);
        } else {
            let at = self
                .clock
                .now()
                .saturating_add(u64::from(delay_ms) * 1_000_000);
            self.scheduled.entry(at).or_default().push(input);
        }
    }

    fn apply(&mut self, input: Input) {
        let events = self.update(input, true);
        if events & !self.pending != 0 {
            self.pending |= events;
            self.signal_pending();
        }
    }

    fn update(&mut self, input: Input, notify: bool) -> u64 {
        let events = match input {
            Input::Lid(lid) if self.lid != lid => {
                self.lid = lid;
                return event_mask(lid as u8);
            }
            Input::Charger(charger) if self.power.charger != charger => {
                self.power.charger = charger;
                event_mask(match charger {
                    Charger::Connected => 4,
                    Charger::Disconnected => 5,
                })
            }
            Input::Battery(pack) if self.power.battery != pack => {
                let trip = self.extended.read(8, Width::B2) as u32;
                self.power.replace(pack, trip)
            }
            Input::Temperature(sensor, temperature) => {
                self.sensors[sensor as usize] = temperature;
                // The EC samples on HOOK_SECOND. Changes within a period
                // coalesce, and a temperature change alone is not an SCI.
                self.sample_at = Some(next_period(self.clock.now(), 1_000_000_000));
                return 0;
            }
            Input::UsbC(event) => {
                let had_charger = self.ucsi.any_charger();
                let ucsi_notify = self.ucsi.set_port(event, notify, &mut self.extended);
                let has_charger = self.ucsi.any_charger();
                let mut events = if ucsi_notify { event_mask(59) } else { 0 };
                if had_charger != has_charger {
                    let next = if has_charger {
                        Charger::Connected
                    } else {
                        Charger::Disconnected
                    };
                    if self.power.charger != next {
                        self.power.charger = next;
                        events |= event_mask(match next {
                            Charger::Connected => 4,
                            Charger::Disconnected => 5,
                        });
                    }
                }
                events
            }
            _ => return 0,
        };
        self.power.publish(&mut self.memmap, &mut self.extended);
        events
    }

    pub(crate) fn mapped_byte(&self, offset: u8) -> u8 {
        match offset {
            0x30 => u8::from(self.lid == Lid::Open),
            0x34..=0x3b => self.pending.to_le_bytes()[usize::from(offset - 0x34)],
            _ => self.memmap[usize::from(offset)],
        }
    }

    pub fn host_power(&self) -> HostPower {
        self.host_power
    }

    fn sci_mask(&self) -> u64 {
        match self.host_power {
            HostPower::Running => self.runtime_mask,
            HostPower::Standby => mask_for(LOTUS_WAKE_EVENTS),
        }
    }

    fn sample_power_flags(&mut self) {
        // Lotus checks the host's S0ix indications on the NPCX HOOK_TICK.
        // Resume takes precedence if both were written between checks.
        let flags = self.extended.read(1, Width::B1) as u8;
        let next = if PowerFlags::RESUME_S0IX.is_set(flags) {
            HostPower::Running
        } else if PowerFlags::ENTER_S0IX.is_set(flags) {
            HostPower::Standby
        } else {
            return;
        };
        let clear = PowerFlags::ENTER_S0IX::CLEAR + PowerFlags::RESUME_S0IX::CLEAR;
        self.extended
            .write(1, Width::B1, clear.modify(flags).into());
        if self.host_power != next {
            self.host_power = next;
            self.signal_pending();
        }
    }

    pub(crate) fn sci_pending(&self) -> bool {
        self.pending & self.sci_mask() != 0
    }

    fn signal_pending(&mut self) {
        if self.sci_pending() {
            self.pulse = Pulse::Debounce(self.clock.now() + SCI_HALF_PERIOD_NS);
        }
    }

    pub(crate) fn query(&mut self) -> u8 {
        if self.pending == 0 {
            return 0;
        }
        let event = self.pending.trailing_zeros() as u8 + 1;
        self.pending &= self.pending - 1;
        self.signal_pending();
        event
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let edge = match self.pulse {
            Pulse::Idle => None,
            Pulse::Debounce(at) | Pulse::Low(at) => Some(at),
        };
        let input = self.scheduled.first_key_value().map(|(&at, _)| at);
        [edge, self.check_ready, self.sample_at, self.power_at, input]
            .into_iter()
            .flatten()
            .min()
    }

    /// Return the logical level of the active-low SCI pin, not SCI_EVT.
    pub fn tick(&mut self) -> bool {
        let now = self.clock.now();
        if self.power_at.is_some_and(|at| now >= at) {
            self.power_at = None;
            self.sample_power_flags();
        }
        while self
            .scheduled
            .first_key_value()
            .is_some_and(|(&at, _)| at <= now)
        {
            for input in self.scheduled.pop_first().unwrap().1 {
                self.apply(input);
            }
        }
        if self.sample_at.is_some_and(|at| now >= at) {
            self.memmap[..4].copy_from_slice(&self.sensors.map(|t| t.0));
            self.sample_at = None;
        }
        if let Some(at) = self.check_ready
            && now >= at
        {
            // Framework's deferred ACPI_NOTIFY handler waits for the OS to
            // set ACPI_DRIVER_READY at 0x100 before installing the SCI mask.
            if self.extended.read(0, Width::B1) & 1 != 0 {
                self.check_ready = None;
                self.runtime_mask = mask_for(LOTUS_SCI_EVENTS);
                self.signal_pending();
            } else {
                self.check_ready = Some(now + READY_POLL_NS);
            }
        }
        match self.pulse {
            Pulse::Debounce(at) if now >= at => self.pulse = Pulse::Low(now + SCI_HALF_PERIOD_NS),
            Pulse::Low(at) if now >= at => self.pulse = Pulse::Idle,
            _ => {}
        }
        matches!(self.pulse, Pulse::Low(_))
    }

    fn handle_v3_command(&mut self) {
        self.commands += 1;
        let (&request, data) = HostRequest::ref_from_prefix(&self.packet).unwrap();
        let (&parameter, _) = U32::ref_from_prefix(data).unwrap();
        let data_len = usize::from(request.data_len.get());
        if request.struct_version != EC_HOST_VERSION || data_len > MAX_DATA_LEN {
            self.write_v3_response(EC_RES_INVALID_PARAM, &[]);
            return;
        }
        match request.command.get() {
            EC_CMD_PROTO_VERSION => {
                self.write_v3_response(EC_RES_SUCCESS, &u32::from(EC_HOST_VERSION).to_le_bytes())
            }
            EC_CMD_HELLO => {
                let reply = U32::new(parameter.get().wrapping_add(0x0102_0304));
                self.write_v3_response(EC_RES_SUCCESS, reply.as_bytes());
            }
            EC_CMD_GET_VERSION => {
                let mut version = [0; 32];
                version[..10].copy_from_slice(b"lotus_v3.0");
                let response = VersionResponse {
                    ro: version,
                    rw: version,
                    _reserved: [0; 32],
                    current_image: EC_IMAGE_RO.into(),
                };
                self.write_v3_response(EC_RES_SUCCESS, response.as_bytes());
            }
            EC_CMD_GET_PROTOCOL_INFO => {
                let response = ProtocolInfo {
                    versions: (1 << EC_HOST_VERSION).into(),
                    max_request: (PACKET_LEN as u16).into(),
                    max_response: (PACKET_LEN as u16).into(),
                    flags: U32::ZERO,
                };
                self.write_v3_response(EC_RES_SUCCESS, response.as_bytes());
            }
            EC_CMD_GET_FEATURES => self.write_v3_response(EC_RES_SUCCESS, &[0u8; 8]),
            EC_CMD_HOST_EVENT_GET_SCI_MASK => {
                self.write_v3_response(EC_RES_SUCCESS, &(self.sci_mask() as u32).to_le_bytes())
            }
            EC_CMD_HOST_EVENT_SET_SCI_MASK => {
                if data_len != 4 {
                    self.write_v3_response(EC_RES_INVALID_PARAM, &[]);
                    return;
                }
                self.runtime_mask = parameter.get().into();
                self.signal_pending();
                self.write_v3_response(EC_RES_SUCCESS, &[]);
            }
            EC_CMD_NON_ACPI_NOTIFY => {
                self.check_ready = None;
                let flags = self.extended.read(0, Width::B1);
                self.extended.write(0, Width::B1, flags & !1);
                self.write_v3_response(EC_RES_SUCCESS, &[]);
            }
            EC_CMD_ACPI_NOTIFY => {
                self.check_ready = Some(self.clock.now() + READY_POLL_NS);
                self.write_v3_response(EC_RES_SUCCESS, &[]);
            }
            _ => self.write_v3_response(EC_RES_SUCCESS, &[]),
        }
    }

    fn write_v3_response(&mut self, result: u16, payload: &[u8]) {
        let payload = &payload[..payload.len().min(MAX_DATA_LEN)];
        let mut header = HostResponse {
            struct_version: EC_HOST_VERSION,
            checksum: 0,
            result: result.into(),
            data_len: (payload.len() as u16).into(),
            _reserved: U16::ZERO,
        };
        header.checksum = checksum(&[header.as_bytes(), payload].concat());
        let packet = [header.as_bytes(), payload].concat();
        self.packet.fill(0);
        self.packet[..packet.len()].copy_from_slice(&packet);
        self.status &= !EC_LPC_STATUS_FROM_HOST;
    }
}

/// Command/status window (`0x200..0x208`: `+0` host data, `+4` host cmd/status).
pub struct ChromeEcCmdPort(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcCmdPort {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let st = self.0.borrow();
        match offset {
            0 => 0,
            4 => u64::from(st.status),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        if offset == 4 && (value as u8) == EC_CMD_V3_TRIGGER {
            let mut st = self.0.borrow_mut();
            st.status |= EC_LPC_STATUS_FROM_HOST;
            st.handle_v3_command();
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("ec_data".into()),
            4 => Some("ec_cmd_sts".into()),
            _ => None,
        }
    }
}

/// 256-byte Host Command v3 packet buffer (`0x800..0x900`).
pub struct ChromeEcPacket(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcPacket {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let st = self.0.borrow();
        let mut out = 0u64;
        for i in 0..width.bytes() {
            let idx = (offset + i) as usize;
            if idx < st.packet.len() {
                out |= u64::from(st.packet[idx]) << (i * 8);
            }
        }
        out
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut st = self.0.borrow_mut();
        for i in 0..width.bytes() {
            let idx = (offset + i) as usize;
            if idx < st.packet.len() {
                st.packet[idx] = ((value >> (i * 8)) & 0xff) as u8;
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("ec_pkt[{offset:#04x}]"))
    }
}

/// 256-byte EC memory map (`0xe00..0xf00`).
pub struct ChromeEcMemmap(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcMemmap {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let st = self.0.borrow();
        let mut out = 0u64;
        for i in 0..width.bytes() {
            let idx = (offset + i) as usize;
            if idx < st.memmap.len() {
                out |= u64::from(st.mapped_byte(idx as u8)) << (i * 8);
            }
        }
        out
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("ec_mem[{offset:#04x}]"))
    }
}

/// Framework's second, host-writable page of the eSPI shared memory.
pub struct ChromeEcExtended(pub Rc<RefCell<ChromeEcState>>);

impl Device for ChromeEcExtended {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.0.borrow_mut().extended.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut ec = self.0.borrow_mut();
        ec.extended.write(offset, width, value);
        if offset == 0 && (value as u8) & SYSTEM_FLAG_UCSI_EVENT != 0 {
            let cleared = (ec.extended.read(0, Width::B1) as u8) & !SYSTEM_FLAG_UCSI_EVENT;
            ec.extended.write(0, Width::B1, u64::from(cleared));
            let ChromeEcState { ucsi, extended, .. } = &mut *ec;
            if ucsi.handle_doorbell(extended) {
                let ev = event_mask(59);
                if ev & !ec.pending != 0 {
                    ec.pending |= ev;
                    ec.signal_pending();
                }
            }
        }
        if offset <= 1 && offset + width.bytes() > 1 {
            ec.power_at = Some(next_period(ec.clock.now(), 200_000_000));
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        !matches!(offset, 0 | 1 | 6..=9 | 0x12..=0x3f | 0x71..=0x92)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standby_filters_the_runtime_mask_and_consumes_both_requests() {
        let clock = Clock::new();
        let state = Rc::new(RefCell::new(ChromeEcState::new(clock.clone())));
        let mut ext = ChromeEcExtended(state.clone());
        let mut ec = state.borrow_mut();
        ec.runtime_mask = event_mask(6); // only low battery while running
        ec.schedule(Input::Lid(Lid::Closed), 250);
        drop(ec);
        ext.write(1, Width::B1, 0x41); // S0ix entry plus an unrelated bit
        clock.advance(200_000_000);
        state.borrow_mut().tick();
        assert_eq!(ext.read(1, Width::B1), 1);
        clock.advance(50_000_000);
        state.borrow_mut().tick();
        assert!(state.borrow().sci_pending());
        assert_eq!(state.borrow_mut().query(), 1);
        ext.write(1, Width::B1, 0x81);
        clock.advance(150_000_000);
        state.borrow_mut().tick();
        assert_eq!(ext.read(1, Width::B1), 1);
        assert_eq!(state.borrow().sci_mask(), event_mask(6));
    }

    #[test]
    fn battery_crossings_publish_before_the_ec_query() {
        let sample = |percent| Input::Battery(Battery::new(percent, 1500));
        let mut ec = ChromeEcState::with_inputs(Clock::new(), &[sample(60)]);
        assert_eq!(ec.query(), 0);
        ec.apply(Input::Charger(Charger::Disconnected));
        assert_eq!(ec.query(), 5);
        ec.extended.write(8, Width::B2, 500); // trip in mAh
        ec.apply(sample(10));
        assert_eq!(ec.query(), 6);
        assert_eq!(ec.query(), 0);
        ec.apply(sample(4));
        assert!(BatteryFlags::CRITICAL.is_set(ec.mapped_byte(0x4c)));
        assert_eq!(ec.query(), 7);
        assert_eq!(ec.query(), 60);
        ec.apply(Input::Battery(None));
        assert_eq!(ec.mapped_byte(0x4c), 0);
        assert_eq!(ec.query(), 8);
        ec.apply(Input::Charger(Charger::Connected));
        assert_eq!(ec.mapped_byte(0x48), 0);
        assert_eq!(ec.mapped_byte(0x4c), 1);
    }

    #[test]
    fn lid_events_survive_the_sci_pulse_until_queried() {
        let clock = Clock::new();
        let ec = Rc::new(RefCell::new(ChromeEcState::new(clock.clone())));
        let mut acpi = crate::ec::AcpiEc::chrome(ec.clone());
        let mut mem = ChromeEcMemmap(ec.clone());
        ec.borrow_mut().runtime_mask = event_mask(1) | event_mask(2);
        ec.borrow_mut().set_lid(Lid::Closed);
        assert_eq!(mem.read(0x30, Width::B1), 0);
        assert!(!ec.borrow_mut().tick());
        clock.advance(65_000);
        assert!(ec.borrow_mut().tick());
        clock.advance(65_000);
        assert!(!ec.borrow_mut().tick());
        // Reopening before Linux queries the close must preserve both events.
        ec.borrow_mut().set_lid(Lid::Open);
        assert_eq!(mem.read(0x30, Width::B1), 1);
        assert_eq!(mem.read(0x34, Width::B4), 3);
        for event in [1, 2] {
            assert_eq!(acpi.read(4, Width::B1), 0x20);
            acpi.write(4, Width::B1, 0x84);
            assert_eq!(acpi.read(0, Width::B1), event);
        }
        assert_eq!(acpi.read(4, Width::B1), 0);
        assert_eq!(mem.read(0x34, Width::B4), 0);
    }

    #[test]
    fn v3_hello_and_memmap_id() {
        let state = Rc::new(RefCell::new(ChromeEcState::default()));
        let mut cmd = ChromeEcCmdPort(Rc::clone(&state));
        let mut pkt = ChromeEcPacket(Rc::clone(&state));
        let mut mem = ChromeEcMemmap(Rc::clone(&state));

        assert_eq!(mem.read(0x20, Width::B1), u64::from(b'E'));
        assert_eq!(mem.read(0x21, Width::B1), u64::from(b'C'));
        assert_eq!(cmd.read(4, Width::B1), 0);

        // Build v3 HELLO request (cmd=1, len=4, payload=0x1020_3040).
        let mut req = [0u8; 12];
        req[0] = 3;
        req[2..4].copy_from_slice(&EC_CMD_HELLO.to_le_bytes());
        req[6..8].copy_from_slice(&4u16.to_le_bytes());
        req[8..12].copy_from_slice(&0x1020_3040u32.to_le_bytes());
        let sum = req.iter().fold(0u8, |a, &b| a.wrapping_add(b));
        req[1] = sum.wrapping_neg();
        for (i, &b) in req.iter().enumerate() {
            pkt.write(i as u64, Width::B1, u64::from(b));
        }
        cmd.write(4, Width::B1, u64::from(EC_CMD_V3_TRIGGER));

        assert_eq!(pkt.read(0, Width::B1), 3);
        assert_eq!(pkt.read(2, Width::B2), 0); // EC_RES_SUCCESS
        assert_eq!(pkt.read(4, Width::B2), 4);
        assert_eq!(pkt.read(8, Width::B4), 0x1122_3344);
        // Verify checksum sums to 0.
        let csum: u8 = (0..12)
            .map(|i| pkt.read(i, Width::B1) as u8)
            .fold(0u8, |a, b| a.wrapping_add(b));
        assert_eq!(csum, 0);
    }
}
