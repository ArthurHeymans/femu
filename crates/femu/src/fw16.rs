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
use femu_bus::{Clock, Device, Width};
use femu_pc::chromeec::{
    Battery, Charger, ChromeEcCmdPort, ChromeEcExtended, ChromeEcMemmap, ChromeEcPacket,
    ChromeEcState, Input, Lid, Sensor, Temperature,
};
use femu_pci::Bdf;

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

#[derive(Default)]
pub struct EcScript {
    initial: Vec<Input>,
    actions: Vec<((Input, u32), String)>,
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
            _ => return Err(format!("invalid {option} setting: {value}")),
        };
        match marker {
            Some(text) => self.actions.push(((input, delay_ms), text.to_owned())),
            None => self.initial.push(input),
        }
        Ok(())
    }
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
    let console = crate::runner::on_serial(
        console,
        script.actions.iter().cloned(),
        move |(input, delay_ms)| {
            inputs.borrow_mut().schedule(input, delay_ms);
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
        // Framework EC UCSI 2.0 version at memmap 0x112..0x113 (I/O 0xf12..0xf13).
        ext.write(0x12, Width::B2, 0x0200);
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
