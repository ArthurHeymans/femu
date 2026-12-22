//! The Gigabyte MJ11 as a WebAssembly module: its EPYC host alone, or with
//! its BMC.
//!
//! The page owns the pace. It calls `run` with a budget, usually from a
//! worker, and reads what the serial ports printed.
#![forbid(unsafe_code)]

mod server;

use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

use femu::mj11::{self, Mj11Options};
use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::zeppelin::{self, Zeppelin};
use femu_bus::{Clock, Ram};
use femu_core::{KcsHostSide, Recent, Runnable, StopReason, Trace};
use femu_net::{LinkMode, LoopbackWire};
use femu_pc::Machine;
use femu_spi::NorFlash;
use femu_usb::{
    HidKeyboard, KeyboardProfile, PortPath, ps2_extended_to_hid_usage, ps2_set1_to_hid_usage,
};
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = console, js_name = error)]
    fn console_error(message: &str);
}

/// Reports a bug in the emulator on the browser console.
#[wasm_bindgen(start)]
fn start() {
    std::panic::set_hook(Box::new(|info| console_error(&info.to_string())));
}

/// What a serial port printed since the page last asked.
#[derive(Clone, Default)]
struct Console(Rc<RefCell<Vec<u8>>>);

impl Console {
    fn take(&self) -> Vec<u8> {
        std::mem::take(&mut self.0.borrow_mut())
    }

    fn print(&self, text: &str) {
        self.0.borrow_mut().extend_from_slice(text.as_bytes());
    }
}

impl Write for Console {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// One frame of a display.
#[wasm_bindgen]
pub struct Screen {
    pub width: u32,
    pub height: u32,
    rgba: Vec<u8>,
}

#[wasm_bindgen]
impl Screen {
    /// The pixels as `ImageData` takes them. Empties the frame.
    #[wasm_bindgen(js_name = takePixels)]
    pub fn take_pixels(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.rgba)
    }
}

type Host = Machine<Zeppelin>;

/// The port the host's USB keyboard is in.
const KEYBOARD_PORT: u8 = 1;

/// The parts of the board that a host finds again at its next power-on.
#[derive(Clone)]
struct HostParts {
    flash: NorFlash,
    clock: Clock,
    console: Console,
}

impl HostParts {
    fn new(flash: Vec<u8>, clock: Clock) -> Self {
        Self {
            flash: Zeppelin::flash_part(flash),
            clock,
            console: Console::default(),
        }
    }

    /// The host about to leave reset, in the memory of the last one.
    fn power_on(&self, recycled: Option<Ram>, kcs: Option<KcsHostSide>) -> Result<Host, String> {
        let options = Mj11Options {
            cores: CoreCount::ONE,
            sockets: SocketCount::One,
            slot: None,
            spi_locked: false,
            spi_protected_ranges: Vec::new(),
            nic: None,
            nic_link: LinkMode::default(),
        };
        let mut chipset = mj11::chipset(
            self.flash.clone(),
            recycled,
            self.clock.clone(),
            Box::new(self.console.clone()),
            &options,
            Box::new(LoopbackWire::new()),
        )
        .map_err(|error| error.to_string())?;
        if let Some(kcs) = kcs {
            chipset.attach_live_kcs(kcs);
        }
        chipset
            .xhci
            .bus
            .borrow_mut()
            .attach(
                &PortPath::root(KEYBOARD_PORT),
                Box::new(HidKeyboard::new(KeyboardProfile::default())),
            )
            .map_err(|error| format!("USB keyboard: {error}"))?;
        let reset_base = chipset.boot.reset_cs_base;
        let cpu = zeppelin::epyc_3151_with_cores(CoreCount::ONE);
        let mut host = Machine::new(chipset, cpu, self.clock.clone(), Trace::discard());
        host.set_reset_cs_base(reset_base);
        Ok(host)
    }
}

/// Types a set 1 scancode on the USB keyboard, which reports a press and its
/// release at once.
fn type_key(host: &Host, scancode: u16) {
    let [prefix, code] = scancode.to_be_bytes();
    let usage = match prefix {
        0xe0 => ps2_extended_to_hid_usage(code),
        0 => ps2_set1_to_hid_usage(code),
        _ => None,
    };
    if let Some(usage) = usage {
        let mut bus = host.system.chipset.xhci.bus.borrow_mut();
        bus.inject_key(&PortPath::root(KEYBOARD_PORT), 0, usage);
    }
}

fn screen(host: &Host) -> Option<Screen> {
    let (width, height, rgba) = host.system.chipset.ast2500_vga.screen()?;
    Some(Screen {
        width,
        height,
        rgba,
    })
}

/// Runs about `steps` steps, or fewer once `until` holds. Says why the machine
/// stopped, if it did.
fn run<M: Runnable>(machine: &mut M, steps: u32, until: impl Fn(&M) -> bool) -> Option<String> {
    let end = machine.instructions() + u64::from(steps);
    let mut recent = Recent::default();
    while machine.instructions() < end && !until(machine) {
        let mut ran = machine.burst(end, &mut recent);
        if ran.is_ok() && machine.instructions() < end {
            ran = machine.step();
        }
        if let Err(stop) = ran {
            return Some(describe(&stop));
        }
    }
    None
}

fn describe(stop: &StopReason) -> String {
    match stop {
        StopReason::Halted => "The processor halted.".into(),
        StopReason::Fault(fault) => format!("The processor stopped on {fault}."),
        StopReason::Unimplemented(what) => format!("femu does not implement {what}."),
        StopReason::FetchedUnmapped(addr) => {
            format!("The processor ran into unmapped memory at {addr:#x}.")
        }
        StopReason::Trace(error) => error.to_string(),
    }
}

/// The host without its BMC.
#[wasm_bindgen]
pub struct Emulator {
    parts: HostParts,
    host: Host,
    stopped: Option<String>,
}

#[wasm_bindgen]
impl Emulator {
    /// Powers on the host with `flash` as its flash part.
    #[wasm_bindgen(constructor)]
    pub fn new(flash: Vec<u8>) -> Result<Emulator, JsError> {
        let parts = HostParts::new(flash, Clock::new());
        let host = parts
            .power_on(None, None)
            .map_err(|error| JsError::new(&error))?;
        Ok(Self {
            parts,
            host,
            stopped: None,
        })
    }

    /// Runs about `steps` instructions. False once the machine stopped.
    pub fn run(&mut self, steps: u32) -> bool {
        if self.stopped.is_some() {
            return false;
        }
        let resets = |host: &Host| host.system.chipset.reset_pending();
        self.stopped = run(&mut self.host, steps, resets);
        if resets(&self.host) {
            let ram = std::mem::replace(&mut self.host.system.chipset.ram, Ram::new(0));
            match self.parts.power_on(Some(ram), None) {
                Ok(host) => self.host = host,
                Err(error) => self.stopped = Some(error),
            }
        }
        self.stopped.is_none()
    }

    /// The bytes the serial port printed since the last call.
    #[wasm_bindgen(js_name = takeOutput)]
    pub fn take_output(&mut self) -> Vec<u8> {
        self.parts.console.take()
    }

    /// Presses and releases a key on the USB keyboard: a PS/2 set 1 scancode,
    /// with the `E0` prefix some have in the high byte.
    pub fn key(&mut self, scancode: u16) {
        type_key(&self.host, scancode);
    }

    /// The display, once firmware has turned it on.
    pub fn screen(&self) -> Option<Screen> {
        screen(&self.host)
    }

    /// Instructions executed since the last reset.
    pub fn instructions(&self) -> f64 {
        self.host.instructions() as f64
    }

    /// Why the machine stopped.
    #[wasm_bindgen(js_name = stopReason)]
    pub fn stop_reason(&self) -> Option<String> {
        self.stopped.clone()
    }
}
