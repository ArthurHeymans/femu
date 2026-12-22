//! A server board: the Gigabyte MJ11 with its EPYC host and AST2500 BMC.

use femu::dual::{Board, DualMachine};
use femu::mj11_sensors::{CPU_FAN, SYSTEM_FANS, Sensors};
use femu_aspeed::{Ast2500, snapshot};
use femu_bus::Clock;
use femu_core::{KcsChannel, Trace};
use femu_net::{Connector, PxeConfig, UserWire};
use wasm_bindgen::prelude::*;

use crate::{Console, HostParts, Screen, describe, run, screen, type_key};

/// Where the board has its configuration EEPROM.
const EEPROM: (usize, u8) = (7, 0x51);

#[wasm_bindgen]
pub struct Server {
    machine: DualMachine,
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
        Self::build(host_flash, bmc_flash, bmc_eeprom, state).map_err(|error| JsError::new(&error))
    }

    /// Runs about `steps` steps. False once the board stopped.
    pub fn run(&mut self, steps: u32) -> bool {
        if self.stopped.is_none() {
            self.stopped = run(&mut self.machine, steps, |_| false);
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
        self.machine.bmc.soc.uart5.receive(bytes);
    }

    /// Presses and releases a key of the host's USB keyboard.
    pub fn key(&mut self, scancode: u16) {
        type_key(&self.machine.host, scancode);
    }

    /// The host's VGA output, which the BMC generates.
    pub fn screen(&self) -> Option<Screen> {
        self.powered().then(|| screen(&self.machine.host)).flatten()
    }

    /// Whether the host has power.
    pub fn powered(&self) -> bool {
        self.sensors().power.is_on()
    }

    /// How often the host left reset, by its power, its reset button or itself.
    #[wasm_bindgen(js_name = hostStarts)]
    pub fn host_starts(&self) -> u32 {
        self.board().host_starts
    }

    /// Why the host stopped since it last left reset. Its BMC runs on.
    #[wasm_bindgen(js_name = hostStopReason)]
    pub fn host_stop_reason(&self) -> Option<String> {
        self.board().host_stopped.as_ref().map(describe)
    }

    /// Switches the host's power as its front panel button does.
    #[wasm_bindgen(js_name = setPower)]
    pub fn set_power(&mut self, on: bool) {
        let DualMachine { board, bmc, .. } = &mut self.machine;
        if let Some(board) = board {
            board.sensors.power.set(&mut bmc.soc, on);
        }
    }

    /// Holds the host still, which gives the BMC the whole emulator.
    #[wasm_bindgen(js_name = pauseHost)]
    pub fn pause_host(&mut self, paused: bool) {
        self.machine.host_paused = paused;
    }

    /// Processor load in percent.
    #[wasm_bindgen(js_name = setLoad)]
    pub fn set_load(&mut self, percent: u32) {
        self.sensors_mut().load = percent.min(100);
    }

    /// Temperature of the air going in, in °C.
    #[wasm_bindgen(js_name = setInlet)]
    pub fn set_inlet(&mut self, celsius: u32) {
        self.sensors_mut().inlet = celsius.min(60);
    }

    /// The 12 V rail in millivolts.
    #[wasm_bindgen(js_name = setRail)]
    pub fn set_rail(&mut self, millivolts: u32) {
        self.sensors_mut().rail_12v = millivolts;
    }

    /// Blocks or frees the rotor of a fan: 0 is the processor's, 1 and 2 are
    /// the system's.
    #[wasm_bindgen(js_name = blockFan)]
    pub fn block_fan(&mut self, fan: usize, blocked: bool) {
        if let Some(fan) = FANS
            .get(fan)
            .and_then(|&n| self.machine.bmc.soc.fans.fan(n))
        {
            fan.stuck = blocked;
        }
    }

    /// What the board really does now: processor temperature in °C, then the
    /// duty the BMC commands and the speed for each fan.
    pub fn gauges(&mut self) -> Vec<f64> {
        let mut gauges = vec![self.sensors().cpu_celsius()];
        let fans = &mut self.machine.bmc.soc.fans;
        for output in FANS {
            gauges.push(fans.duty(output).into());
            gauges.push(fans.fan(output).map_or(0.0, |fan| fan.rpm().into()));
        }
        gauges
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

const FANS: [usize; 3] = [CPU_FAN, SYSTEM_FANS[0], SYSTEM_FANS[1]];

impl Server {
    fn board(&self) -> &Board {
        self.machine.board.as_ref().expect("build fits it")
    }

    fn sensors(&self) -> &Sensors {
        &self.board().sensors
    }

    fn sensors_mut(&mut self) -> &mut Sensors {
        let board = self.machine.board.as_mut().expect("build fits it");
        &mut board.sensors
    }

    fn build(
        host_flash: Vec<u8>,
        bmc_flash: Vec<u8>,
        bmc_eeprom: Vec<u8>,
        state: Option<Vec<u8>>,
    ) -> Result<Self, String> {
        let bmc_console = Console::default();
        let network = Connector::default();
        let clock = Clock::new();
        let parts = HostParts::new(host_flash, clock.clone());

        let mut soc = Ast2500::mj11(
            bmc_flash,
            Some(parts.flash.clone()),
            clock.clone(),
            Box::new(bmc_console.clone()),
            None,
            None,
        );
        let lease = PxeConfig::new("", Vec::new());
        let wire = UserWire::with_host(lease, clock.clone(), Box::new(network.clone()));
        soc.mac2.attach_wire(Box::new(wire));
        let (bus, address) = EEPROM;
        soc.i2c
            .attach_eeprom(bus.try_into()?, address.try_into()?, bmc_eeprom);
        let kcs = KcsChannel::new(soc.lpc_irq_line());
        soc.lpc.attach_kcs3(kcs.bmc_side());
        let sensors = Sensors::attach(&mut soc, clock.clone());

        let mut bmc = femu_arm::Machine::new(soc, clock.clone(), Trace::discard());
        if let Some(state) = state {
            snapshot::restore(&mut bmc, &state)?;
        }

        let host_console = parts.console.clone();
        let host = parts.power_on(None, Some(kcs.host_side()))?;
        let mut machine = DualMachine::new(host, bmc, 0, None);
        machine.fit_board(
            sensors,
            Box::new(move |ram| {
                let host = parts.power_on(Some(ram), Some(kcs.host_side()));
                // The BMC may have left the flash in a state that does not boot.
                host.inspect_err(|error| parts.console.print(&format!("{error}\r\n")))
                    .ok()
            }),
        );
        Ok(Self {
            machine,
            host_console,
            bmc_console,
            network,
            clock,
            stopped: None,
        })
    }
}
