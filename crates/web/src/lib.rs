//! AMD server boards as a WebAssembly module: host alone (`Emulator`), or
//! host + BMC (`Server`).
//!
//! Supported boards:
//! - `mj11`: Gigabyte MJ11 (Zeppelin SP4r2 + AST2500)
//! - `s8030-rome` / `s8030-milan`: Tyan S8030 (SP3 Rome/Milan + AST2500)
//! - `s8040`: Tyan S8040 (SP6 Siena + AST2600)
//! - `s4056-genoa` / `s4056-turin`: MSI S4056 (SP5 Genoa/Turin + AST2600)
//!
//! The page owns the pace. It calls `run` with a budget, usually from a
//! worker, and reads what the serial ports printed.
#![forbid(unsafe_code)]

pub mod server;

use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

use femu::board::{KEYBOARD_PORT, ServerHost};
use femu::mj11::{self, Mj11Options};
use femu::s8030_board::{self, S8030LiveKcs, S8030Options};
use femu::sp5_board::{self, Sp5BoardOptions};
use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::phoenix::{self, Phoenix};
use femu_amd::psp_boot::Sp3Gen;
use femu_amd::smn::AmdSoc;
use femu_amd::sp3::{self, Sp3};
use femu_amd::zeppelin::{self, Zeppelin};
use femu_aspeed::Ilpc2Ahb;
use femu_aspeed::host::Ast2500SuperIo;
use femu_bus::{Clock, Ram};
use femu_core::{KcsHostSide, Recent, Runnable, StopReason, Trace};
use femu_net::{LinkMode, LoopbackWire};
use femu_pc::Machine;
use femu_spi::NorFlash;
use femu_usb::{HidKeyboard, KeyboardProfile, PortPath};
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

/// Server board identifier matching the `femu --machine` names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BoardKind {
    Mj11,
    S8030Rome,
    S8030Milan,
    S8040,
    S4056Genoa,
    S4056Turin,
    Turin2d24tm3,
}

impl BoardKind {
    pub(crate) fn parse(name: &str) -> Result<Self, String> {
        match name {
            "mj11" => Ok(Self::Mj11),
            "s8030-rome" | "s8030" => Ok(Self::S8030Rome),
            "s8030-milan" => Ok(Self::S8030Milan),
            "s8040" => Ok(Self::S8040),
            "s4056-genoa" | "s4056" => Ok(Self::S4056Genoa),
            "s4056-turin" => Ok(Self::S4056Turin),
            "turin2d24tm3" => Ok(Self::Turin2d24tm3),
            other => Err(format!(
                "unknown board {other:?}; expected one of: mj11, s8030-rome, s8030-milan, s8040, s4056-genoa, s4056-turin, turin2d24tm3"
            )),
        }
    }

    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Mj11 => "mj11",
            Self::S8030Rome => "s8030-rome",
            Self::S8030Milan => "s8030-milan",
            Self::S8040 => "s8040",
            Self::S4056Genoa => "s4056-genoa",
            Self::S4056Turin => "s4056-turin",
            Self::Turin2d24tm3 => "turin2d24tm3",
        }
    }
}

/// What a serial port printed since the page last asked.
#[derive(Clone, Default)]
pub(crate) struct Console(Rc<RefCell<Vec<u8>>>);

impl Console {
    pub(crate) fn take(&self) -> Vec<u8> {
        std::mem::take(&mut self.0.borrow_mut())
    }

    pub(crate) fn print(&self, text: &str) {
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

pub(crate) fn make_screen<H: ServerHost>(host: &Machine<H>) -> Option<Screen> {
    let (width, height, rgba) = host.system.chipset.vga_screen()?;
    Some(Screen {
        width,
        height,
        rgba,
    })
}

/// Runs about `steps` steps, or fewer once `until` holds. Says why the machine
/// stopped, if it did.
pub(crate) fn run<M: Runnable>(
    machine: &mut M,
    steps: u32,
    until: impl Fn(&M) -> bool,
) -> Option<String> {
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

pub(crate) fn describe(stop: &StopReason) -> String {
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

/// The parts of an MJ11 host that persist across resets.
#[derive(Clone)]
pub(crate) struct Mj11Parts {
    pub(crate) flash: NorFlash,
    pub(crate) clock: Clock,
    pub(crate) console: Console,
}

impl Mj11Parts {
    pub(crate) fn new(flash: Vec<u8>, clock: Clock) -> Self {
        Self {
            flash: Zeppelin::flash_part(flash),
            clock,
            console: Console::default(),
        }
    }

    pub(crate) fn power_on(
        &self,
        recycled: Option<Ram>,
        bmc: Option<(KcsHostSide, Ilpc2Ahb)>,
    ) -> Result<Machine<Zeppelin>, String> {
        let options = Mj11Options {
            dram: Default::default(),
            cores: CoreCount::ONE,
            sockets: SocketCount::One,
            slot: None,
            spi_locked: false,
            spi_protected_ranges: Vec::new(),
            nic: None,
            nic_link: LinkMode::default(),
        };
        let (kcs, super_io) = match bmc {
            Some((kcs, bridge)) => (Some(kcs), Ast2500SuperIo::wired(bridge)),
            None => (None, Ast2500SuperIo::default()),
        };
        let mut chipset = mj11::chipset(
            self.flash.clone(),
            recycled,
            self.clock.clone(),
            Box::new(self.console.clone()),
            &options,
            Box::new(LoopbackWire::new()),
            super_io,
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
        host.set_fast_forward(true);
        host.set_reset_cs_base(reset_base);
        Ok(host)
    }
}

/// The parts of an S8030 host that persist across resets.
#[derive(Clone)]
pub(crate) struct S8030Parts {
    pub(crate) generation: Sp3Gen,
    pub(crate) flash: NorFlash,
    pub(crate) clock: Clock,
    pub(crate) console: Console,
}

impl S8030Parts {
    pub(crate) fn new(generation: Sp3Gen, flash: Vec<u8>, clock: Clock) -> Self {
        Self {
            generation,
            flash: Sp3::flash_part(flash),
            clock,
            console: Console::default(),
        }
    }

    pub(crate) fn power_on(
        &self,
        recycled: Option<Ram>,
        live_kcs: Option<S8030LiveKcs>,
    ) -> Result<Machine<Sp3>, String> {
        let options = S8030Options {
            dram: Default::default(),
            generation: self.generation,
            sockets: SocketCount::One,
            cores: CoreCount::ONE,
            spi_locked: false,
            spi_protected_ranges: Vec::new(),
            nic: None,
            nic_link: LinkMode::default(),
        };
        let chipset = s8030_board::chipset(
            self.flash.clone(),
            recycled,
            self.clock.clone(),
            Box::new(self.console.clone()),
            &options,
            None,
            live_kcs,
        )
        .map_err(|error| error.to_string())?;
        let reset_base = chipset.boot.reset_cs_base;
        let cpu = match self.generation {
            Sp3Gen::Rome => sp3::epyc_7502p_with_sockets(SocketCount::One, CoreCount::ONE),
            Sp3Gen::Milan => sp3::epyc_7543p_with_sockets(SocketCount::One, CoreCount::ONE),
        };
        let mut host = Machine::new(chipset, cpu, self.clock.clone(), Trace::discard());
        host.set_fast_forward(true);
        host.set_reset_cs_base(reset_base);
        Ok(host)
    }
}

/// The parts of an SP5/SP6 (`s8040`, `s4056-*`) host that persist across resets.
#[derive(Clone)]
pub(crate) struct Sp5Parts {
    pub(crate) board: BoardKind,
    pub(crate) flash: NorFlash,
    pub(crate) clock: Clock,
    pub(crate) console: Console,
}

impl Sp5Parts {
    pub(crate) fn new(board: BoardKind, flash: Vec<u8>, clock: Clock) -> Self {
        Self {
            board,
            flash: Phoenix::flash_part(flash),
            clock,
            console: Console::default(),
        }
    }

    pub(crate) fn power_on(
        &self,
        recycled: Option<Ram>,
        live_kcs: Option<Vec<(u16, u16, KcsHostSide)>>,
    ) -> Result<Machine<Phoenix>, String> {
        let soc = match self.board {
            BoardKind::S8040 => AmdSoc::Siena,
            BoardKind::S4056Genoa => AmdSoc::Genoa,
            BoardKind::S4056Turin | BoardKind::Turin2d24tm3 => AmdSoc::Turin,
            _ => return Err("not an SP5/SP6 board".into()),
        };
        let sockets = if self.board == BoardKind::Turin2d24tm3 {
            SocketCount::Two
        } else {
            SocketCount::One
        };
        let cores = CoreCount::ONE;
        let opts = Sp5BoardOptions {
            dram: Default::default(),
            soc,
            sockets,
            cores,
            slot: None,
            spi_lock: false,
            spi_protected_ranges: Vec::new(),
            mmconf_base: None,
        };
        let console = self.console.clone();
        let writer = move || -> Box<dyn Write> { Box::new(console.clone()) };
        let chipset = match self.board {
            BoardKind::S8040 => sp5_board::tyan_s8040(
                self.flash.clone(),
                recycled,
                self.clock.clone(),
                &writer,
                opts,
                live_kcs,
            ),
            BoardKind::S4056Genoa | BoardKind::S4056Turin => sp5_board::msi_s4056(
                self.flash.clone(),
                recycled,
                self.clock.clone(),
                &writer,
                opts,
                live_kcs,
            ),
            BoardKind::Turin2d24tm3 => sp5_board::asrock_turin2d24tm3(
                self.flash.clone(),
                recycled,
                self.clock.clone(),
                &writer,
                opts,
                live_kcs,
            ),
            _ => unreachable!(),
        }
        .map_err(|error| error.to_string())?;
        chipset
            .xhci
            .bus
            .borrow_mut()
            .attach(
                &PortPath::root(KEYBOARD_PORT),
                Box::new(HidKeyboard::new(KeyboardProfile::default())),
            )
            .map_err(|error| format!("USB keyboard: {error}"))?;
        // Match the CLI's Phoenix reset setup; its runner is not available here.
        let mut cpu = phoenix::cpu_model_for_sockets(soc, sockets, cores);
        let mmconf = cpu
            .msrs
            .iter_mut()
            .find(|msr| msr.index == 0xc001_0058)
            .expect("AMD CPU model defines MSR_MMIO_CONF_BASE (0xc001_0058)");
        mmconf.reset = chipset.initial_mmconf_msr();
        chipset.boot.dram.set_msrs(&mut cpu);
        let reset_base = chipset.boot.reset_cs_base;
        let mut host = Machine::new(chipset, cpu, self.clock.clone(), Trace::discard());
        host.set_fast_forward(true);
        host.set_reset_cs_base(reset_base);
        Ok(host)
    }
}

trait HostRunner {
    fn run_steps(&mut self, steps: u32) -> Option<String>;
    fn take_output(&mut self) -> Vec<u8>;
    fn key(&mut self, scancode: u16);
    fn screen(&self) -> Option<Screen>;
    fn instructions(&self) -> u64;
}

struct TypedHost<H: ServerHost, F: FnMut(Option<Ram>) -> Result<Machine<H>, String>> {
    host: Machine<H>,
    console: Console,
    power_on: F,
}

impl<H: ServerHost, F: FnMut(Option<Ram>) -> Result<Machine<H>, String>> HostRunner
    for TypedHost<H, F>
{
    fn run_steps(&mut self, steps: u32) -> Option<String> {
        let resets = |host: &Machine<H>| host.system.chipset.reset_pending();
        let stopped = run(&mut self.host, steps, resets);
        if stopped.is_none() && resets(&self.host) {
            let ram = self.host.system.chipset.take_ram();
            match (self.power_on)(Some(ram)) {
                Ok(host) => self.host = host,
                Err(error) => return Some(error),
            }
        }
        stopped
    }

    fn take_output(&mut self) -> Vec<u8> {
        self.console.take()
    }

    fn key(&mut self, scancode: u16) {
        self.host.system.chipset.inject_usb_key(scancode);
    }

    fn screen(&self) -> Option<Screen> {
        make_screen(&self.host)
    }

    fn instructions(&self) -> u64 {
        self.host.instructions()
    }
}

/// The host without its BMC.
#[wasm_bindgen]
pub struct Emulator {
    board: BoardKind,
    runner: Box<dyn HostRunner>,
    stopped: Option<String>,
}

#[wasm_bindgen]
impl Emulator {
    /// Powers on an MJ11 host with `flash` as its flash part.
    #[wasm_bindgen(constructor)]
    pub fn new(flash: Vec<u8>) -> Result<Emulator, JsError> {
        Self::for_board("mj11", flash)
    }

    /// Powers on the named board (`mj11`, `s8030-rome`, `s8030-milan`, `s8040`,
    /// `s4056-genoa`, `s4056-turin`) with `flash` as its flash part.
    #[wasm_bindgen(js_name = forBoard)]
    pub fn for_board(board: &str, flash: Vec<u8>) -> Result<Emulator, JsError> {
        let kind = BoardKind::parse(board).map_err(|e| JsError::new(&e))?;
        let clock = Clock::new();
        let runner: Box<dyn HostRunner> = match kind {
            BoardKind::Mj11 => {
                let parts = Mj11Parts::new(flash, clock);
                let host = parts.power_on(None, None).map_err(|e| JsError::new(&e))?;
                let console = parts.console.clone();
                Box::new(TypedHost {
                    host,
                    console,
                    power_on: move |ram| parts.power_on(ram, None),
                })
            }
            BoardKind::S8030Rome | BoardKind::S8030Milan => {
                let generation = if kind == BoardKind::S8030Rome {
                    Sp3Gen::Rome
                } else {
                    Sp3Gen::Milan
                };
                let parts = S8030Parts::new(generation, flash, clock);
                let host = parts.power_on(None, None).map_err(|e| JsError::new(&e))?;
                let console = parts.console.clone();
                Box::new(TypedHost {
                    host,
                    console,
                    power_on: move |ram| parts.power_on(ram, None),
                })
            }
            BoardKind::S8040
            | BoardKind::S4056Genoa
            | BoardKind::S4056Turin
            | BoardKind::Turin2d24tm3 => {
                let parts = Sp5Parts::new(kind, flash, clock);
                let host = parts.power_on(None, None).map_err(|e| JsError::new(&e))?;
                let console = parts.console.clone();
                Box::new(TypedHost {
                    host,
                    console,
                    power_on: move |ram| parts.power_on(ram, None),
                })
            }
        };
        Ok(Self {
            board: kind,
            runner,
            stopped: None,
        })
    }

    /// Name of the emulated board.
    pub fn board(&self) -> String {
        self.board.name().into()
    }

    /// Runs about `steps` instructions. False once the machine stopped.
    pub fn run(&mut self, steps: u32) -> bool {
        if self.stopped.is_some() {
            return false;
        }
        self.stopped = self.runner.run_steps(steps);
        self.stopped.is_none()
    }

    /// The bytes the serial port printed since the last call.
    #[wasm_bindgen(js_name = takeOutput)]
    pub fn take_output(&mut self) -> Vec<u8> {
        self.runner.take_output()
    }

    /// Presses and releases a key on the USB keyboard: a PS/2 set 1 scancode,
    /// with the `E0` prefix some have in the high byte.
    pub fn key(&mut self, scancode: u16) {
        self.runner.key(scancode);
    }

    /// The display, once firmware has turned it on.
    pub fn screen(&self) -> Option<Screen> {
        self.runner.screen()
    }

    /// Instructions executed since the last reset.
    pub fn instructions(&self) -> f64 {
        self.runner.instructions() as f64
    }

    /// Why the machine stopped.
    #[wasm_bindgen(js_name = stopReason)]
    pub fn stop_reason(&self) -> Option<String> {
        self.stopped.clone()
    }
}
