//! Framework Laptop 16 (Lotus): AMD Ryzen 7040HS (Phoenix) + ChromeOS EC.

use std::cell::RefCell;
use std::error::Error;
use std::io::Write;
use std::rc::Rc;

use femu_amd::fabric::CoreCount;
use femu_amd::phoenix::{
    GeventSource, Phoenix, PhoenixConfig,
    pcie::{ClockPin, M2Slot},
};
use femu_amd::psp_boot;
use femu_amd::smn::AmdSoc;
use femu_bus::{Clock, Device, Width};
use femu_i2c::{HidI2cConfig, HidI2cDevice, SharedSlave, hid_i2c::Feature};
use femu_pc::Trace;
use femu_pc::chromeec::{
    Battery, Charger, ChromeEcCmdPort, ChromeEcExtended, ChromeEcMemmap, ChromeEcPacket,
    ChromeEcState, Input, Lid, Sensor, Temperature,
};
use femu_pc::ucsi::{Orientation, UsbCEvent, UsbCPartner};
use femu_pci::Bdf;

use crate::cli::Options;
use crate::phoenix;
use crate::setup::SpdEntry;

/// Lotus package lanes 16..19 and 8..11 map to PHY 24..27 and 16..19.
/// The expansion connector reverses the order of its eight PHY lanes.
const SOCKETS: &[M2Slot] = &[
    M2Slot::new("2280", Bdf::new(0, 2, 4), 24, 27).signals(ClockPin::Clk4, Some((78, 1))),
    M2Slot::new("2230", Bdf::new(0, 1, 2), 16, 19).signals(ClockPin::Clk1, None),
    M2Slot::new("bay1", Bdf::new(0, 1, 5), 7, 4).signals(ClockPin::Clk0, Some((138, 0))),
    M2Slot::new("bay2", Bdf::new(0, 1, 4), 3, 0).signals(ClockPin::Clk2, Some((156, 0))),
];

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Bay {
    #[default]
    Empty,
    DualX4,
    Gpu,
    GpuTimeout,
}

impl Bay {
    pub fn slots(self) -> &'static [M2Slot] {
        if self == Self::DualX4 {
            SOCKETS
        } else {
            &SOCKETS[..2]
        }
    }
}

#[derive(Clone, Copy)]
enum Action {
    Ec(Input, u32),
    Tap { x: u16, y: u16 },
}

#[derive(Default)]
pub struct EcScript {
    initial: Vec<Input>,
    actions: Vec<(Action, String)>,
}

impl EcScript {
    pub fn is_empty(&self) -> bool {
        self.initial.is_empty() && self.actions.is_empty()
    }

    pub fn parse(&mut self, option: &str, spec: &str) -> Result<(), String> {
        let (value, marker) = match spec.split_once('@') {
            Some((_, "")) => return Err(format!("empty serial marker for {option}")),
            Some((value, marker)) => (value, Some(marker)),
            None => (spec, None),
        };
        if option == "--fw16-touch" {
            let marker = marker.ok_or("expected x,y@text for --fw16-touch")?;
            let (x, y) = value
                .split_once(',')
                .ok_or("expected x,y@text for --fw16-touch")?;
            let x = x
                .parse()
                .ok()
                .filter(|&x| x <= 3841)
                .ok_or("touchpad X outside 0..3841")?;
            let y = y
                .parse()
                .ok()
                .filter(|&y| y <= 2392)
                .ok_or("touchpad Y outside 0..2392")?;
            self.actions.push((Action::Tap { x, y }, marker.to_owned()));
            return Ok(());
        }
        let (value, delay_ms) = match value.split_once('+') {
            Some((value, delay)) if marker.is_some() => {
                let ms = delay
                    .strip_suffix("ms")
                    .and_then(|n| n.parse().ok())
                    .ok_or("expected +<milliseconds>ms@text")?;
                (value, ms)
            }
            Some(_) => return Err("a delayed EC input needs a serial marker".into()),
            None => (value, 0),
        };
        let input = match (option, value) {
            ("--fw16-lid", "open") => Input::Lid(Lid::Open),
            ("--fw16-lid", "close") => Input::Lid(Lid::Closed),
            ("--fw16-charger", "connected") => Input::Charger(Charger::Connected),
            ("--fw16-charger", "disconnected") => Input::Charger(Charger::Disconnected),
            ("--fw16-battery", "absent") => Input::Battery(None),
            ("--fw16-battery", value) => {
                let (charge, rate) = value.split_once(':').unwrap_or((value, "0"));
                let rate = rate
                    .parse()
                    .map_err(|_| "battery rate must be in mA (0..65535)")?;
                let pack = charge
                    .parse()
                    .ok()
                    .and_then(|p| Battery::new(p, rate))
                    .ok_or("battery charge must be a percentage (0..100) or absent")?;
                Input::Battery(Some(pack))
            }
            ("--fw16-temp", value) => {
                let (sensor, temp) = value.split_once('=').ok_or("expected sensor=celsius")?;
                let sensor = match sensor {
                    "ambient" => Sensor::Ambient,
                    "charger" => Sensor::Charger,
                    "apu" => Sensor::Apu,
                    "die" => Sensor::Die,
                    _ => return Err(format!("unknown Lotus sensor {sensor}")),
                };
                let temp = temp
                    .parse()
                    .ok()
                    .and_then(Temperature::celsius)
                    .ok_or("EC temperature must be in -73..178 C")?;
                Input::Temperature(sensor, temp)
            }
            ("--fw16-usbc", value) => Input::UsbC(parse_usbc(value)?),
            _ => return Err(format!("invalid {option} setting: {value}")),
        };
        match marker {
            Some(text) => self
                .actions
                .push((Action::Ec(input, delay_ms), text.to_owned())),
            None => self.initial.push(input),
        }
        Ok(())
    }
}

fn parse_usbc(value: &str) -> Result<UsbCEvent, String> {
    let (port, spec) = value
        .split_once('=')
        .ok_or("expected <port>=<unplug|charger|device> for --fw16-usbc")?;
    let port: u8 = port
        .parse()
        .map_err(|_| format!("invalid USB-C port {port} (expected 1..4)"))?;
    let mut parts = spec.split(':');
    let kind = parts.next().unwrap_or("");
    let partner = match kind {
        "unplug" | "none" => {
            if parts.next().is_some() {
                return Err(format!("unexpected trailing fields in --fw16-usbc {value}"));
            }
            None
        }
        "charger" => {
            let mut voltage_mv = 20_000u16;
            let mut current_ma = 5_000u16;
            let mut orientation = Orientation::Normal;
            let mut nums = Vec::new();
            for part in parts {
                match part {
                    "rev" | "reverse" => orientation = Orientation::Reverse,
                    "norm" | "normal" => orientation = Orientation::Normal,
                    _ => nums.push(
                        part.parse::<u16>()
                            .map_err(|_| format!("invalid charger parameter {part}"))?,
                    ),
                }
            }
            match nums.as_slice() {
                [] => {}
                [mv, ma] if (5000..=28_000).contains(mv) && (500..=5000).contains(ma) => {
                    voltage_mv = *mv;
                    current_ma = *ma;
                }
                _ => {
                    return Err(
                        "charger expects optional mV:mA (5000..28000 mV, 500..5000 mA)".into(),
                    );
                }
            }
            Some(UsbCPartner::Charger {
                voltage_mv,
                current_ma,
                orientation,
            })
        }
        "device" => {
            let mut alt_mode = false;
            let mut orientation = Orientation::Normal;
            for part in parts {
                match part {
                    "alt" | "dp" => alt_mode = true,
                    "rev" | "reverse" => orientation = Orientation::Reverse,
                    "norm" | "normal" => orientation = Orientation::Normal,
                    _ => return Err(format!("unknown device option {part}")),
                }
            }
            Some(UsbCPartner::Device {
                alt_mode,
                orientation,
            })
        }
        _ => return Err(format!("unknown USB-C partner {kind}")),
    };
    UsbCEvent::new(port, partner).ok_or_else(|| format!("USB-C port {port} outside 1..4"))
}

// Framework 16 AMD 7040, libinput recording #1029, device 0, `hid`.
// Report 4: ID, buttons/contact count, scan time and five 5-byte contacts.
// HID-over-I2C prefixes the 29 bytes with a two-byte length.
fn pixa3854() -> HidI2cDevice {
    let mut pad = HidI2cDevice::new(HidI2cConfig {
        address: 0x2c,
        irq_pin: Some(8),
        hid_desc_reg: 0x20,
        vendor_id: 0x093a,
        product_id: 0x0274,
        version_id: 0x0100,
        max_input_length: 31,
        report_descriptor: include_bytes!("lotus-pixa3854.hid").to_vec(),
        reset_delay_ns: 5_000_000,
        clock_stretch_ns: 0,
        faults: Default::default(),
    });
    pad.add_feature(2, Feature::Constant(&[5])); // contact count maximum
    pad.add_feature(3, Feature::Writable(vec![0])); // input mode
    pad.add_feature(5, Feature::Writable(vec![3])); // surface and button switches
    pad.add_feature(6, Feature::Constant(&[0])); // clickpad
    pad.add_feature(7, Feature::Writable(vec![0, 0])); // latency mode
    pad
}

fn tap(pad: &mut HidI2cDevice, now_ns: u64, x: u16, y: u16) {
    if !pad.powered_on()
        || pad.feature(3) != Some(&[3])
        || !matches!(pad.feature(5), Some([switches]) if switches & 1 != 0)
    {
        return;
    }
    let mut report = vec![0; 29];
    report[0] = 4;
    report[1] = 1 << 4; // one contact
    let scan = (now_ns / 100_000) as u16;
    report[2..4].copy_from_slice(&scan.to_le_bytes());
    report[4] = 3; // confidence and tip, contact ID 0
    report[5..7].copy_from_slice(&x.to_le_bytes());
    report[7..9].copy_from_slice(&y.to_le_bytes());
    pad.push_report(report.clone());
    report[4] = 1; // release the same contact
    report[2..4].copy_from_slice(&scan.wrapping_add(1).to_le_bytes());
    pad.push_report(report);
}

struct LotusEc {
    state: Rc<RefCell<ChromeEcState>>,
    events: Rc<RefCell<Vec<String>>>,
}

impl GeventSource for LotusEc {
    fn tick(&mut self) -> bool {
        let mut ec = self.state.borrow_mut();
        let before = ec.host_power();
        let asserted = ec.tick();
        if ec.host_power() != before {
            self.events
                .borrow_mut()
                .push(format!("Lotus EC host power {:?}", ec.host_power()));
        }
        asserted
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.state.borrow().next_event_ns()
    }
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    cores: CoreCount,
    script: &EcScript,
    bay: Bay,
    phoenix_map: femu_amd::apob::PhoenixMap,
) -> Result<Phoenix, Box<dyn Error>> {
    let boot = psp_boot::load_psp_boot_image(&flash)?;
    eprintln!(
        "fw16: PSP loaded 0x62 ({:#x} bytes) at {:#010x}, CS.base={:#010x}, $BL2 at {:#010x}, APOB at {:?}, cores={}",
        boot.reset_image.len(),
        boot.reset_dst,
        boot.reset_cs_base,
        boot.bl2_ram_addr,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        cores.get(),
    );
    let ec = Rc::new(RefCell::new(ChromeEcState::with_inputs(
        clock.clone(),
        &script.initial,
    )));
    let inputs = Rc::clone(&ec);
    let touchpad = Rc::new(RefCell::new(pixa3854()));
    let pad = touchpad.clone();
    let time = clock.clone();
    let console = crate::runner::on_serial(
        console,
        script.actions.iter().cloned(),
        move |action| match action {
            Action::Ec(input, delay_ms) => inputs.borrow_mut().schedule(input, delay_ms),
            Action::Tap { x, y } => tap(&mut pad.borrow_mut(), time.now(), x, y),
        },
    );
    let mut phoenix = Phoenix::with_config(
        flash,
        boot,
        clock,
        console,
        PhoenixConfig {
            m2: bay.slots(),
            phoenix_map,
            cores,
            ..Default::default()
        },
    );
    // Keep FCH ACPI PM1/PM_TMR at 0x400..0x40c so it does not shadow ChromeOS EC 0x800..0x900.
    phoenix.set_acpi_pm_base(0x400);
    // 4.05 enables the I2C masters individually but never requests AMBA
    // power before using them. Unit 00516 has AOAC device 17 powered.
    phoenix.power_amba();
    // Lotus negotiates open-drain ALERT# with the NPCX EC.
    phoenix.enable_espi_open_drain_support();
    // Unit 00516 returns from S0i3 with window zero at COM1, even
    // when the OS console is the memory-mapped FCH UART.
    phoenix.set_resume_console(0x3f8);

    // The donor leaves CLKREQ0,1,2,4,6 enabled (unit 516 MISCx00
    // reads 0x11d3d055). Preserve only the clock modes, not other fields.
    phoenix.set_gpp_clocks(0x1055);
    // GPIO154 (DGPU_PWROK_Q) is sampled by firmware after driving GPIO9.
    // AmdGpio lines default to active low.
    if bay == Bay::Gpu {
        phoenix.gpio.connect_power_good(9, 154);
    } else {
        phoenix.gpio.set_line(154, true);
    }

    phoenix.attach_i2c(3, Box::new(SharedSlave(touchpad)));

    // ChromeOS EC (NPCX/Zephyr) on eSPI:
    //   0x62, 0x66: ACPI data / command
    //   0x200..0x208: host command / status
    //   0x800..0x900: v3 packet buffer
    //   0xe00..0xf00: EC memory map ("EC" at 0xe20)
    //   0xf00..0x1000: Framework extended memmap
    phoenix
        .io
        .map(0x62, 5, "ec_acpi", femu_pc::ec::AcpiEc::chrome(ec.clone()))?;
    phoenix
        .io
        .map(0x200, 8, "chromeec_cmd", ChromeEcCmdPort(Rc::clone(&ec)))?;
    phoenix
        .io
        .map(0x800, 256, "chromeec_pkt", ChromeEcPacket(Rc::clone(&ec)))?;
    phoenix
        .io
        .map(0xe00, 256, "chromeec_mem", ChromeEcMemmap(ec.clone()))?;
    // GPU_CONTROL[7:6] selects bifurcation, bit 3 indicates a GPU.
    let (control, module) = match bay {
        Bay::Empty => (0, 0),
        Bay::DualX4 => (0x40, 0),
        Bay::Gpu | Bay::GpuTimeout => (0x08, 5),
    };
    {
        let ext = &mut ec.borrow_mut().extended;
        ext.write(0x50, Width::B1, control);
        ext.write(0x57, Width::B1, module);
    }
    phoenix
        .io
        .map(0xf00, 256, "chromeec_ext", ChromeEcExtended(ec.clone()))?;
    phoenix.connect_gpio7(LotusEc {
        state: ec,
        events: phoenix.extra_events.clone(),
    });

    Ok(phoenix)
}

pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    spds: &[SpdEntry],
) -> Result<(), Box<dyn Error>> {
    phoenix::run(
        options,
        flash,
        trace,
        spds,
        AmdSoc::Phoenix,
        |flash, clock, cores| {
            chipset(
                flash,
                clock,
                options.console.writer(),
                cores,
                &options.ec_script,
                options.bay,
                options.phoenix_map,
            )
        },
    )
}
