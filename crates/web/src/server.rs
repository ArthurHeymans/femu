//! A server board: host + BMC running in lockstep in WebAssembly.

use femu::ast2600_sensors::Ast2600Sensors;
use femu::board::{BoardSurroundings, Gauges, ServerHost};
use femu::dual::DualMachine;
use femu::mj11_sensors::Sensors as Mj11Sensors;
use femu::s4056::S4056Board;
use femu::s8030_board::S8030LiveKcs;
use femu::s8030_sensors::S8030Sensors;
use femu_amd::psp_boot::Sp3Gen;
use femu_aspeed::ast2600::{Ast2600, Ast2600Config, GIC_BASE};
use femu_aspeed::{Ast2500, snapshot};
use femu_bus::Clock;
use femu_core::{KcsChannel, Trace};
use femu_net::{Connector, PxeConfig, UserWire};
use wasm_bindgen::prelude::*;

use crate::{
    BoardKind, Console, Mj11Parts, S8030Parts, Screen, Sp5Parts, describe, make_screen, run,
};

/// Instructions of a Cortex-A7 in the time the host takes for one. With fewer,
/// a busy BMC misses the host's IPMI timeouts.
const CORTEX_A7_STEPS: u32 = 10;
/// MJ11 configuration EEPROM location (I2C bus 7, address 0x51).
const MJ11_EEPROM: (usize, u8) = (7, 0x51);
/// S8030 FRU EEPROM location (I2C bus 2, address 0x50, AT24C256).
const S8030_EEPROM: (usize, u8) = (2, 0x50);
/// S8040 MB FRU EEPROM location (I2C bus 1, address 0x50).
const S8040_EEPROM: (usize, u8) = (1, 0x50);
/// S4056 DCMHS FRU EEPROM location (I2C bus 14, address 0x50).
const S4056_EEPROM: (usize, u8) = (14, 0x50);
/// ASRock Rack TURIN2D24TM3-2L+ MB FRU EEPROM location (I2C bus 7, address 0x50).
const TURIN2D24TM3_EEPROM: (usize, u8) = (7, 0x50);

trait ServerRunner {
    fn run_steps(&mut self, steps: u32) -> Option<String>;
    fn type_to_bmc(&mut self, bytes: &[u8]);
    fn key(&mut self, scancode: u16);
    fn screen(&self) -> Option<Screen>;
    fn powered(&self) -> bool;
    fn host_starts(&self) -> u32;
    fn host_stop_reason(&self) -> Option<String>;
    fn set_power(&mut self, on: bool);
    fn pause_host(&mut self, paused: bool);
    /// Sets how many steps the BMC gets for each one of the host.
    fn set_bmc_steps(&mut self, _steps: u32) {}
    fn set_load(&mut self, percent: u32);
    fn set_inlet(&mut self, celsius: u32);
    fn set_rail(&mut self, millivolts: u32);
    fn block_fan(&mut self, fan: usize, blocked: bool);
    fn gauges(&mut self) -> Gauges;
    /// Saves the state of the BMC, where that is supported.
    fn save(&self, _path: &std::path::Path) -> Result<(), String> {
        Err("no snapshots of this BMC".into())
    }
}

struct Ast2500Server<H: ServerHost, B: BoardSurroundings<Ast2500>> {
    machine: DualMachine<H, Ast2500, B>,
}

impl<H: ServerHost, B: BoardSurroundings<Ast2500>> ServerRunner for Ast2500Server<H, B> {
    fn run_steps(&mut self, steps: u32) -> Option<String> {
        run(&mut self.machine, steps, |_| false)
    }

    fn type_to_bmc(&mut self, bytes: &[u8]) {
        self.machine.bmc.soc.uart5.receive(bytes);
    }

    fn key(&mut self, scancode: u16) {
        self.machine.host.system.chipset.inject_usb_key(scancode);
    }

    fn screen(&self) -> Option<Screen> {
        self.powered()
            .then(|| make_screen(&self.machine.host))
            .flatten()
    }

    fn powered(&self) -> bool {
        self.machine
            .board()
            .expect("build fits it")
            .sensors
            .power_is_on()
    }

    fn host_starts(&self) -> u32 {
        self.machine.board().expect("build fits it").host_starts
    }

    fn host_stop_reason(&self) -> Option<String> {
        self.machine
            .board()
            .expect("build fits it")
            .host_stopped
            .as_ref()
            .map(describe)
    }

    fn set_power(&mut self, on: bool) {
        self.machine.set_power(on);
    }

    fn pause_host(&mut self, paused: bool) {
        self.machine.host_paused = paused;
    }

    fn set_load(&mut self, percent: u32) {
        self.machine
            .board_mut()
            .expect("build fits it")
            .sensors
            .set_load(percent);
    }

    fn set_inlet(&mut self, celsius: u32) {
        self.machine
            .board_mut()
            .expect("build fits it")
            .sensors
            .set_inlet(celsius);
    }

    fn set_rail(&mut self, millivolts: u32) {
        self.machine
            .board_mut()
            .expect("build fits it")
            .sensors
            .set_rail(millivolts);
    }

    fn block_fan(&mut self, fan: usize, blocked: bool) {
        self.machine.block_fan(fan, blocked);
    }

    fn gauges(&mut self) -> Gauges {
        self.machine.gauges().expect("build fits it")
    }
}

struct Ast2600Server<H: ServerHost, B: BoardSurroundings<Ast2600>> {
    machine: DualMachine<H, Ast2600, B>,
}

impl<H: ServerHost, B: BoardSurroundings<Ast2600>> ServerRunner for Ast2600Server<H, B> {
    fn run_steps(&mut self, steps: u32) -> Option<String> {
        run(&mut self.machine, steps, |_| false)
    }

    fn save(&self, path: &std::path::Path) -> Result<(), String> {
        snapshot::save_ast2600(&self.machine.bmc, path)
    }

    fn type_to_bmc(&mut self, bytes: &[u8]) {
        self.machine.bmc.soc.uart5.receive(bytes);
    }

    fn key(&mut self, scancode: u16) {
        self.machine.host.system.chipset.inject_usb_key(scancode);
    }

    fn screen(&self) -> Option<Screen> {
        self.powered()
            .then(|| make_screen(&self.machine.host))
            .flatten()
    }

    fn powered(&self) -> bool {
        self.machine
            .board()
            .expect("build fits it")
            .sensors
            .power_is_on()
    }

    fn host_starts(&self) -> u32 {
        self.machine.board().expect("build fits it").host_starts
    }

    fn host_stop_reason(&self) -> Option<String> {
        self.machine
            .board()
            .expect("build fits it")
            .host_stopped
            .as_ref()
            .map(describe)
    }

    fn set_power(&mut self, on: bool) {
        self.machine.set_power(on);
    }

    fn set_bmc_steps(&mut self, steps: u32) {
        self.machine.bmc_steps_per_host = steps.max(1);
    }

    fn pause_host(&mut self, paused: bool) {
        self.machine.host_paused = paused;
    }

    fn set_load(&mut self, percent: u32) {
        self.machine
            .board_mut()
            .expect("build fits it")
            .sensors
            .set_load(percent);
    }

    fn set_inlet(&mut self, celsius: u32) {
        self.machine
            .board_mut()
            .expect("build fits it")
            .sensors
            .set_inlet(celsius);
    }

    fn set_rail(&mut self, millivolts: u32) {
        self.machine
            .board_mut()
            .expect("build fits it")
            .sensors
            .set_rail(millivolts);
    }

    fn block_fan(&mut self, fan: usize, blocked: bool) {
        self.machine.block_fan(fan, blocked);
    }

    fn gauges(&mut self) -> Gauges {
        self.machine.gauges().expect("build fits it")
    }
}

#[wasm_bindgen]
pub struct Server {
    board: BoardKind,
    runner: Box<dyn ServerRunner>,
    host_console: Console,
    bmc_console: Console,
    network: Connector,
    clock: Clock,
    stopped: Option<String>,
}

#[wasm_bindgen]
impl Server {
    /// An MJ11 on standby power: its BMC runs, the host waits for its power
    /// button. `state` is a snapshot of the BMC to continue from.
    #[wasm_bindgen(constructor)]
    pub fn new(
        host_flash: Vec<u8>,
        bmc_flash: Vec<u8>,
        bmc_eeprom: Vec<u8>,
        state: Option<Vec<u8>>,
    ) -> Result<Server, JsError> {
        Self::for_board("mj11", host_flash, bmc_flash, bmc_eeprom, state)
    }

    /// Creates a host + BMC server for the named board (`mj11`, `s8030-rome`,
    /// `s8030-milan`, `s8040`, `s4056-genoa`, `s4056-turin`).
    #[wasm_bindgen(js_name = forBoard)]
    pub fn for_board(
        board: &str,
        host_flash: Vec<u8>,
        bmc_flash: Vec<u8>,
        bmc_eeprom: Vec<u8>,
        state: Option<Vec<u8>>,
    ) -> Result<Server, JsError> {
        let kind = BoardKind::parse(board).map_err(|e| JsError::new(&e))?;
        Self::build(kind, host_flash, bmc_flash, bmc_eeprom, state)
            .map_err(|error| JsError::new(&error))
    }

    /// Name of the emulated board.
    pub fn board(&self) -> String {
        self.board.name().into()
    }

    /// Runs about `steps` steps. False once the board stopped.
    pub fn run(&mut self, steps: u32) -> bool {
        if self.stopped.is_none() {
            self.stopped = self.runner.run_steps(steps);
        }
        self.stopped.is_none()
    }

    /// Seconds since power was applied, as the board counts them.
    pub fn seconds(&self) -> f64 {
        self.clock.now() as f64 / 1e9
    }

    #[wasm_bindgen(js_name = stopReason)]
    pub fn stop_reason(&self) -> Option<String> {
        self.stopped.clone()
    }

    #[wasm_bindgen(js_name = takeHostOutput)]
    pub fn take_host_output(&mut self) -> Vec<u8> {
        self.host_console.take()
    }

    #[wasm_bindgen(js_name = takeBmcOutput)]
    pub fn take_bmc_output(&mut self) -> Vec<u8> {
        self.bmc_console.take()
    }

    /// Types on the BMC's serial console.
    #[wasm_bindgen(js_name = typeToBmc)]
    pub fn type_to_bmc(&mut self, bytes: &[u8]) {
        self.runner.type_to_bmc(bytes);
    }

    /// Presses and releases a key of the host's USB keyboard.
    pub fn key(&mut self, scancode: u16) {
        self.runner.key(scancode);
    }

    /// The host's VGA output, which the BMC generates.
    pub fn screen(&self) -> Option<Screen> {
        self.runner.screen()
    }

    /// Whether the host has power.
    pub fn powered(&self) -> bool {
        self.runner.powered()
    }

    /// How often the host left reset, by its power, its reset button or itself.
    #[wasm_bindgen(js_name = hostStarts)]
    pub fn host_starts(&self) -> u32 {
        self.runner.host_starts()
    }

    /// Why the host stopped since it last left reset. Its BMC runs on.
    #[wasm_bindgen(js_name = hostStopReason)]
    pub fn host_stop_reason(&self) -> Option<String> {
        self.runner.host_stop_reason()
    }

    /// Switches the host's power as its front panel button does.
    #[wasm_bindgen(js_name = setPower)]
    pub fn set_power(&mut self, on: bool) {
        self.runner.set_power(on);
    }

    /// Sets how many steps the BMC gets for each one of the host, while both
    /// run. The host's firmware gives up on a BMC that answers too slowly.
    #[wasm_bindgen(js_name = setBmcSteps)]
    pub fn set_bmc_steps(&mut self, steps: u32) {
        self.runner.set_bmc_steps(steps);
    }

    /// Holds the host still, which gives the BMC the whole emulator.
    #[wasm_bindgen(js_name = pauseHost)]
    pub fn pause_host(&mut self, paused: bool) {
        self.runner.pause_host(paused);
    }

    /// Processor load in percent.
    #[wasm_bindgen(js_name = setLoad)]
    pub fn set_load(&mut self, percent: u32) {
        self.runner.set_load(percent);
    }

    /// Temperature of the air going in, in °C.
    #[wasm_bindgen(js_name = setInlet)]
    pub fn set_inlet(&mut self, celsius: u32) {
        self.runner.set_inlet(celsius);
    }

    /// The 12 V rail in millivolts.
    #[wasm_bindgen(js_name = setRail)]
    pub fn set_rail(&mut self, millivolts: u32) {
        self.runner.set_rail(millivolts);
    }

    /// Blocks or frees the rotor of a fan (0 is the processor's).
    #[wasm_bindgen(js_name = blockFan)]
    pub fn block_fan(&mut self, fan: usize, blocked: bool) {
        self.runner.block_fan(fan, blocked);
    }

    /// Names of the board's fans in the order returned by `gauges()`.
    #[wasm_bindgen(js_name = fanNames)]
    pub fn fan_names(&mut self) -> Vec<String> {
        self.runner
            .gauges()
            .fans
            .into_iter()
            .map(|f| f.name.into())
            .collect()
    }

    /// What the board really does now: processor temperature in °C, then the
    /// duty the BMC commands and the speed for each fan.
    pub fn gauges(&mut self) -> Vec<f64> {
        let g = self.runner.gauges();
        let mut out = Vec::with_capacity(1 + g.fans.len() * 2);
        out.push(g.cpu_celsius);
        for fan in g.fans {
            out.push(f64::from(fan.duty));
            out.push(f64::from(fan.rpm));
        }
        out
    }

    /// Opens a TCP connection to a port of the BMC.
    pub fn connect(&self, port: u16) -> u32 {
        self.network.connect(port)
    }

    pub fn send(&self, connection: u32, bytes: &[u8]) {
        self.network.send(connection, bytes);
    }

    /// What the BMC sent since the last call, or nothing once it closed the
    /// connection.
    pub fn receive(&self, connection: u32) -> Option<Vec<u8>> {
        self.network.receive(connection)
    }

    pub fn close(&self, connection: u32) {
        self.network.close(connection);
    }
}

impl Server {
    /// [`Server::for_board`] with an error a native program can show.
    pub fn named(
        board: &str,
        host_flash: Vec<u8>,
        bmc_flash: Vec<u8>,
        bmc_eeprom: Vec<u8>,
        state: Option<Vec<u8>>,
    ) -> Result<Self, String> {
        Self::build(
            BoardKind::parse(board)?,
            host_flash,
            bmc_flash,
            bmc_eeprom,
            state,
        )
    }

    /// Saves the state of the BMC, for programs that prepare a demo.
    pub fn save_bmc(&self, path: &std::path::Path) -> Result<(), String> {
        self.runner.save(path)
    }

    fn build(
        kind: BoardKind,
        host_flash: Vec<u8>,
        bmc_flash: Vec<u8>,
        bmc_eeprom: Vec<u8>,
        state: Option<Vec<u8>>,
    ) -> Result<Self, String> {
        let bmc_console = Console::default();
        let network = Connector::default();
        let clock = Clock::new();
        let lease = PxeConfig::new("", Vec::new());
        let wire = UserWire::with_host(lease, clock.clone(), Box::new(network.clone()));

        match kind {
            BoardKind::Mj11 => {
                let parts = Mj11Parts::new(host_flash, clock.clone());
                let mut soc = Ast2500::mj11(
                    bmc_flash,
                    Some(parts.flash.clone()),
                    clock.clone(),
                    Box::new(bmc_console.clone()),
                    None,
                    None,
                );
                soc.mac2.attach_wire(Box::new(wire));
                let (bus, address) = MJ11_EEPROM;
                if !bmc_eeprom.is_empty() {
                    soc.i2c
                        .attach_eeprom(bus.try_into()?, address.try_into()?, bmc_eeprom);
                }
                let kcs = KcsChannel::new(soc.lpc_irq_line());
                soc.lpc.attach_kcs3(kcs.bmc_side());
                let bridge = soc.ilpc2ahb();
                let sensors = Mj11Sensors::attach(&mut soc, clock.clone());

                let mut bmc = femu_arm::Machine::new(soc, clock.clone(), Trace::discard());
                if let Some(state) = state {
                    snapshot::restore(&mut bmc, &state)?;
                }

                let host_console = parts.console.clone();
                let host = parts.power_on(None, Some((kcs.host_side(), bridge.clone())))?;
                let mut machine = DualMachine::new(host, bmc, 0, None);
                machine.watch_kcs(kcs.clone());
                machine.fit_board(
                    sensors,
                    Box::new(move |ram| {
                        let host =
                            parts.power_on(Some(ram), Some((kcs.host_side(), bridge.clone())));
                        host.inspect_err(|error| parts.console.print(&format!("{error}\r\n")))
                            .ok()
                    }),
                );
                Ok(Self {
                    board: kind,
                    runner: Box::new(Ast2500Server { machine }),
                    host_console,
                    bmc_console,
                    network,
                    clock,
                    stopped: None,
                })
            }
            BoardKind::S8030Rome | BoardKind::S8030Milan => {
                let generation = if kind == BoardKind::S8030Rome {
                    Sp3Gen::Rome
                } else {
                    Sp3Gen::Milan
                };
                let parts = S8030Parts::new(generation, host_flash, clock.clone());
                let mut soc = Ast2500::s8030(
                    bmc_flash,
                    Some(parts.flash.clone()),
                    clock.clone(),
                    Box::new(bmc_console.clone()),
                    None,
                    None,
                );
                soc.mac2.attach_wire(Box::new(wire));
                let (bus, address) = S8030_EEPROM;
                if !bmc_eeprom.is_empty() {
                    soc.i2c
                        .attach_eeprom(bus.try_into()?, address.try_into()?, bmc_eeprom);
                }
                let kcs3 = KcsChannel::new(soc.kcs_irq_line(3));
                let kcs2 = KcsChannel::new(soc.kcs_irq_line(2));
                soc.lpc.attach_kcs3(kcs3.bmc_side());
                soc.lpc.attach_kcs2(kcs2.bmc_side());
                let sensors = S8030Sensors::attach(&mut soc, clock.clone());

                let mut bmc = femu_arm::Machine::new(soc, clock.clone(), Trace::discard());
                if let Some(state) = state {
                    snapshot::restore(&mut bmc, &state)?;
                }

                let host_console = parts.console.clone();
                let make_kcs = || S8030LiveKcs {
                    kcs3: kcs3.host_side(),
                    kcs2: Some(kcs2.host_side_spaced(4)),
                };
                let host = parts.power_on(None, Some(make_kcs()))?;
                let mut machine = DualMachine::new(host, bmc, 0, None);
                machine.watch_kcs(kcs3.clone());
                machine.watch_kcs(kcs2.clone());
                machine.fit_board(
                    sensors,
                    Box::new(move |ram| {
                        let host = parts.power_on(
                            Some(ram),
                            Some(S8030LiveKcs {
                                kcs3: kcs3.host_side(),
                                kcs2: Some(kcs2.host_side_spaced(4)),
                            }),
                        );
                        host.inspect_err(|error| parts.console.print(&format!("{error}\r\n")))
                            .ok()
                    }),
                );
                Ok(Self {
                    board: kind,
                    runner: Box::new(Ast2500Server { machine }),
                    host_console,
                    bmc_console,
                    network,
                    clock,
                    stopped: None,
                })
            }
            BoardKind::S8040
            | BoardKind::S4056Genoa
            | BoardKind::S4056Turin
            | BoardKind::Turin2d24tm3 => {
                let parts = Sp5Parts::new(kind, host_flash, clock.clone());
                let cfg = match kind {
                    BoardKind::S8040 => Ast2600Config::s8040(),
                    BoardKind::Turin2d24tm3 => Ast2600Config::turin2d24tm3(),
                    _ => Ast2600Config::s4056(),
                };
                let mut soc = Ast2600::new(
                    cfg,
                    bmc_flash,
                    Some(parts.flash.clone()),
                    clock.clone(),
                    Box::new(bmc_console.clone()),
                    None,
                    None,
                );
                match kind {
                    BoardKind::S8040 => soc.mac0.attach_wire(Box::new(wire)),
                    BoardKind::Turin2d24tm3 => soc.mac2.attach_wire(Box::new(wire)),
                    _ => soc.mac1.attach_wire(Box::new(wire)),
                }
                let kcs3 = KcsChannel::new(soc.kcs_irq_line(3));
                let kcs2 = KcsChannel::new(soc.kcs_irq_line(2));
                soc.lpc.attach_kcs3(kcs3.bmc_side());
                soc.lpc.attach_kcs2(kcs2.bmc_side());
                let sensors: Box<dyn BoardSurroundings<Ast2600>> = match kind {
                    BoardKind::S8040 => {
                        Box::new(Ast2600Sensors::attach_s8040(&mut soc, clock.clone()))
                    }
                    BoardKind::Turin2d24tm3 => {
                        Box::new(Ast2600Sensors::attach_turin2d24tm3(&mut soc, clock.clone()))
                    }
                    _ => Box::new(S4056Board::attach(&mut soc, clock.clone())),
                };
                // Attach any caller-supplied EEPROM after board setup so it
                // overrides built-in FRU images (e.g. S4056).
                let (bus, address) = match kind {
                    BoardKind::S8040 => S8040_EEPROM,
                    BoardKind::Turin2d24tm3 => TURIN2D24TM3_EEPROM,
                    _ => S4056_EEPROM,
                };
                if !bmc_eeprom.is_empty() {
                    soc.i2c
                        .attach_eeprom(bus.try_into()?, address.try_into()?, bmc_eeprom);
                }

                let mut bmc = femu_arm::Machine::new_cortex_a7(
                    soc,
                    clock.clone(),
                    Trace::discard(),
                    GIC_BASE,
                );
                bmc.soc.attach_cpu_timers(&mut bmc.cpu);
                if let Some(state) = state {
                    snapshot::restore_ast2600(&mut bmc, &state)?;
                }

                let host_console = parts.console.clone();
                let make_kcs = |k3: &KcsChannel, k2: &KcsChannel| {
                    vec![
                        (0x0ca2u16, 1u16, k3.host_side()),
                        (0x0ca8u16, 4u16, k2.host_side_spaced(4)),
                    ]
                };
                let host = parts.power_on(None, Some(make_kcs(&kcs3, &kcs2)))?;
                let mut machine = DualMachine::new(host, bmc, 0, None);
                machine.bmc_steps_per_host = CORTEX_A7_STEPS;
                machine.watch_kcs(kcs3.clone());
                machine.watch_kcs(kcs2.clone());
                machine.fit_board(
                    sensors,
                    Box::new(move |ram| {
                        let host = parts.power_on(Some(ram), Some(make_kcs(&kcs3, &kcs2)));
                        host.inspect_err(|error| parts.console.print(&format!("{error}\r\n")))
                            .ok()
                    }),
                );
                Ok(Self {
                    board: kind,
                    runner: Box::new(Ast2600Server { machine }),
                    host_console,
                    bmc_console,
                    network,
                    clock,
                    stopped: None,
                })
            }
        }
    }
}
