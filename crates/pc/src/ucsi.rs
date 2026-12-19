//! USB Type-C Connector System Software Interface (UCSI 2.0) PPM and PD model.
//!
//! Models the Framework Lotus EC's UCSI 2.0 mailbox (`FWMM` / `USEC` offsets in
//! the extended eSPI shared memory `0xF00..0xFFF`) and four Type-C PD ports.

use femu_bus::{Device, Latch, Width};

/// UCSI 2.0 BCD version (`0x0200`).
pub const UCSI_VERSION: u16 = 0x0200;

/// Extended memmap offsets (`0xF00..0xFFF` on Framework Lotus).
pub const EXT_SYSTEM_FLAGS: u64 = 0x00;
pub const EXT_UCSI_VERSION: u64 = 0x12;
pub const EXT_UCSI_CCI: u64 = 0x14;
pub const EXT_UCSI_CONTROL: u64 = 0x18;
pub const EXT_UCSI_MSG_IN_V1: u64 = 0x20;
pub const EXT_UCSI_MSG_OUT: u64 = 0x30;
pub const EXT_UCSI_MSG_IN_V2: u64 = 0x71;

/// `SYSTEM_FLAGS` bit 2 (`UCEV`): written by ACPI `_DSM` fn 1 after `UMGO`/`UCTL`.
pub const SYSTEM_FLAG_UCSI_EVENT: u8 = 1 << 2;

/// Number of Type-C connectors on the Framework 16 mainboard (`CR01..CR04`).
pub const PORT_COUNT: usize = 4;

// UCSI command codes (CONTROL[7:0]).
const CMD_PPM_RESET: u8 = 0x01;
const CMD_CANCEL: u8 = 0x02;
const CMD_CONNECTOR_RESET: u8 = 0x03;
const CMD_ACK_CC_CI: u8 = 0x04;
const CMD_SET_NOTIFICATION_ENABLE: u8 = 0x05;
const CMD_GET_CAPABILITY: u8 = 0x06;
const CMD_GET_CONNECTOR_CAPABILITY: u8 = 0x07;
const CMD_SET_UOR: u8 = 0x09;
const CMD_SET_PDR: u8 = 0x0b;
const CMD_GET_ALTERNATE_MODES: u8 = 0x0c;
const CMD_GET_CURRENT_CAM: u8 = 0x0e;
const CMD_GET_PDOS: u8 = 0x10;
const CMD_GET_CABLE_PROPERTY: u8 = 0x11;
const CMD_GET_CONNECTOR_STATUS: u8 = 0x12;
const CMD_GET_ERROR_STATUS: u8 = 0x13;

// CCI flags.
const CCI_NOT_SUPPORTED: u32 = 1 << 25;
const CCI_CANCEL_COMPLETE: u32 = 1 << 26;
const CCI_RESET_COMPLETE: u32 = 1 << 27;
const CCI_ACK_COMPLETE: u32 = 1 << 29;
const CCI_ERROR: u32 = 1 << 30;
const CCI_COMMAND_COMPLETE: u32 = 1 << 31;

// ACK_CC_CI control bits.
const ACK_CONNECTOR_CHANGE: u64 = 1 << 16;
const ACK_COMMAND_COMPLETE: u64 = 1 << 17;

// SET_NOTIFICATION_ENABLE bits (in CONTROL[32:16]).
const NTFY_CMD_COMPLETE: u64 = 1 << 16;
const NTFY_CONNECTOR_CHANGE: u64 = 1 << 30;

// GET_ERROR_STATUS bits.
const ERR_UNRECOGNIZED_CMD: u16 = 1 << 0;
const ERR_INVALID_CON_NUM: u16 = 1 << 1;
const ERR_INVALID_CMD_ARG: u16 = 1 << 2;
const ERR_SWAP_REJECTED: u16 = 1 << 12;

// GET_CONNECTOR_STATUS change bits.
const CHG_EXT_SUPPLY: u16 = 1 << 1;
const CHG_POWER_OPMODE: u16 = 1 << 2;
const CHG_PDOS: u16 = 1 << 5;
const CHG_POWER_LEVEL: u16 = 1 << 6;
const CHG_PD_RESET_COMPLETE: u16 = 1 << 7;
const CHG_PARTNER: u16 = 1 << 11;
const CHG_POWER_DIR: u16 = 1 << 12;
const CHG_SINK_PATH: u16 = 1 << 13;
const CHG_CONNECT: u16 = 1 << 14;

// Power operation modes.
const OPMODE_PD: u64 = 3;
const OPMODE_TYPEC_1_5: u64 = 4;

// Partner types.
const PARTNER_DFP: u64 = 1;
const PARTNER_UFP: u64 = 2;

// USB PD Fixed Supply PDO flags.
const PDO_FIXED_DRP: u32 = 1 << 29;
const PDO_FIXED_USB_COMM: u32 = 1 << 26;
const PDO_FIXED_DRD: u32 = 1 << 25;

/// Plug orientation on a Type-C receptacle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Orientation {
    #[default]
    Normal,
    Reverse,
}

/// Power role of the local Lotus connector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerRole {
    Sink,
    Source,
}

/// Data role of the local Lotus connector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataRole {
    Host,
    Device,
}

/// USB-C partner attached to a Framework 16 port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UsbCPartner {
    /// USB-PD power adapter supplying up to `voltage_mv` at `current_ma`.
    Charger {
        voltage_mv: u16,
        current_ma: u16,
        orientation: Orientation,
    },
    /// USB-C expansion card or peripheral (UFP/Sink, 5V from host).
    Device {
        alt_mode: bool,
        orientation: Orientation,
    },
}

/// Desired physical attachment state of a single Type-C port (`1..=4`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UsbCEvent {
    pub port: u8,
    pub partner: Option<UsbCPartner>,
}

impl UsbCEvent {
    pub fn new(port: u8, partner: Option<UsbCPartner>) -> Option<Self> {
        (1..=PORT_COUNT as u8)
            .contains(&port)
            .then_some(Self { port, partner })
    }
}

/// Construct a 32-bit USB PD Fixed Supply PDO.
pub const fn fixed_pdo(voltage_mv: u16, current_ma: u16, flags: u32) -> u32 {
    let v = ((voltage_mv as u32) / 50) & 0x3ff;
    let i = ((current_ma as u32) / 10) & 0x3ff;
    flags | (v << 10) | i
}

/// Construct a 32-bit USB PD Fixed Supply RDO for 1-indexed `obj_pos`.
pub const fn fixed_rdo(obj_pos: u8, op_ma: u16, max_ma: u16) -> u32 {
    let op = ((op_ma as u32) / 10) & 0x3ff;
    let max = ((max_ma as u32) / 10) & 0x3ff;
    ((obj_pos as u32 & 0x7) << 28) | (op << 10) | max
}

/// Build the standard USB-PD Fixed Supply PDO ladder up to `(voltage_mv, current_ma)`.
fn charger_pdos(voltage_mv: u16, current_ma: u16) -> Vec<u32> {
    let mut pdos = Vec::with_capacity(5);
    for step_mv in [5000u16, 9000, 15000, 20000, 28000] {
        if step_mv < voltage_mv {
            pdos.push(fixed_pdo(step_mv, current_ma.min(3000), 0));
        }
    }
    pdos.push(fixed_pdo(voltage_mv, current_ma, 0));
    pdos
}

fn write_bits(buf: &mut [u8], bit_offset: usize, width: usize, value: u64) {
    for i in 0..width {
        if (value >> i) & 1 != 0 {
            let pos = bit_offset + i;
            buf[pos / 8] |= 1 << (pos % 8);
        }
    }
}

#[derive(Clone, Debug, Default)]
struct PortState {
    partner: Option<UsbCPartner>,
    power_role: Option<PowerRole>,
    data_role: Option<DataRole>,
    pending_changes: u16,
}

impl PortState {
    fn set_partner(&mut self, partner: Option<UsbCPartner>, record_change: bool) -> bool {
        if self.partner == partner {
            return false;
        }
        let was_connected = self.partner.is_some();
        self.partner = partner;
        match partner {
            None => {
                self.power_role = None;
                self.data_role = None;
            }
            Some(UsbCPartner::Charger { .. }) => {
                self.power_role = Some(PowerRole::Sink);
                self.data_role = Some(DataRole::Device);
            }
            Some(UsbCPartner::Device { .. }) => {
                self.power_role = Some(PowerRole::Source);
                self.data_role = Some(DataRole::Host);
            }
        }
        if record_change {
            let mut chg = CHG_POWER_OPMODE | CHG_POWER_LEVEL | CHG_PARTNER | CHG_POWER_DIR;
            if was_connected != partner.is_some() {
                chg |= CHG_CONNECT;
            }
            if matches!(partner, Some(UsbCPartner::Charger { .. })) || was_connected {
                chg |= CHG_PDOS | CHG_SINK_PATH | CHG_EXT_SUPPLY;
            }
            self.pending_changes |= chg;
        }
        true
    }

    fn is_charger(&self) -> bool {
        matches!(self.partner, Some(UsbCPartner::Charger { .. }))
    }

    fn partner_src_pdos(&self) -> Vec<u32> {
        match self.partner {
            Some(UsbCPartner::Charger {
                voltage_mv,
                current_ma,
                ..
            }) => charger_pdos(voltage_mv, current_ma),
            _ => Vec::new(),
        }
    }

    fn encode_status(&self) -> [u8; 19] {
        let mut buf = [0u8; 19];
        write_bits(&mut buf, 0, 16, u64::from(self.pending_changes));
        let Some(partner) = self.partner else {
            return buf;
        };
        write_bits(&mut buf, 19, 1, 1); // CONNECTED
        let pwr_dir = match self.power_role.unwrap_or(PowerRole::Source) {
            PowerRole::Sink => 0,
            PowerRole::Source => 1,
        };
        write_bits(&mut buf, 20, 1, pwr_dir);
        let partner_type = match self.data_role.unwrap_or(DataRole::Host) {
            DataRole::Host => PARTNER_UFP,
            DataRole::Device => PARTNER_DFP,
        };
        write_bits(&mut buf, 29, 3, partner_type);

        match partner {
            UsbCPartner::Charger {
                voltage_mv,
                current_ma,
                orientation,
            } => {
                let pdos = charger_pdos(voltage_mv, current_ma);
                let rdo = fixed_rdo(pdos.len() as u8, current_ma, current_ma);
                write_bits(&mut buf, 16, 3, OPMODE_PD);
                write_bits(&mut buf, 32, 32, u64::from(rdo));
                write_bits(&mut buf, 64, 2, 1); // BC nominal charging
                write_bits(&mut buf, 70, 16, 0x0310); // PD 3.1
                write_bits(
                    &mut buf,
                    86,
                    1,
                    u64::from(orientation == Orientation::Reverse),
                );
                write_bits(&mut buf, 87, 1, u64::from(pwr_dir == 0)); // SINK_PATH_ENABLED
            }
            UsbCPartner::Device {
                alt_mode,
                orientation,
            } => {
                write_bits(&mut buf, 16, 3, OPMODE_TYPEC_1_5);
                write_bits(&mut buf, 21, 1, 1); // PARTNER_FLAG_USB
                if alt_mode {
                    write_bits(&mut buf, 22, 1, 1); // PARTNER_FLAG_ALT_MODE
                }
                write_bits(
                    &mut buf,
                    86,
                    1,
                    u64::from(orientation == Orientation::Reverse),
                );
                write_bits(&mut buf, 87, 1, 0);
            }
        }
        buf
    }
}

/// UCSI 2.0 Platform Policy Manager (PPM) embedded in the Lotus EC.
pub struct UcsiPpm {
    ports: [PortState; PORT_COUNT],
    notifications: u64,
    active_change_port: Option<u8>,
    cci: u32,
    msg_in: [u8; 34],
    last_error: u16,
    /// Number of UCSI commands processed from the OPM.
    pub commands: u64,
}

impl Default for UcsiPpm {
    fn default() -> Self {
        Self::new()
    }
}

impl UcsiPpm {
    pub fn new() -> Self {
        Self {
            ports: std::array::from_fn(|_| PortState::default()),
            notifications: 0,
            active_change_port: None,
            cci: 0,
            msg_in: [0u8; 34],
            last_error: 0,
            commands: 0,
        }
    }

    /// Publish static version and current CCI/MESSAGE_IN into the EC's extended memmap.
    pub fn publish(&self, ext: &mut Latch<256>) {
        ext.write(EXT_UCSI_VERSION, Width::B2, u64::from(UCSI_VERSION));
        ext.write(EXT_UCSI_CCI, Width::B4, u64::from(self.cci));
        for (i, &byte) in self.msg_in.iter().enumerate() {
            ext.write(EXT_UCSI_MSG_IN_V2 + i as u64, Width::B1, u64::from(byte));
            if i < 16 {
                ext.write(EXT_UCSI_MSG_IN_V1 + i as u64, Width::B1, u64::from(byte));
            }
        }
    }

    /// Whether any Type-C port currently has a USB-PD charger attached.
    pub fn any_charger(&self) -> bool {
        self.ports.iter().any(PortState::is_charger)
    }

    /// Update a port's physical attachment state. Returns `true` if a UCSI SCI
    /// notification (host event 59 / `_Q3B`) should be raised.
    pub fn set_port(&mut self, event: UsbCEvent, notify: bool, ext: &mut Latch<256>) -> bool {
        let idx = usize::from(event.port - 1);
        if !self.ports[idx].set_partner(event.partner, notify) {
            return false;
        }
        if !notify || (self.notifications & NTFY_CONNECTOR_CHANGE) == 0 {
            return false;
        }
        if self.active_change_port.is_none() {
            self.active_change_port = Some(event.port);
            // Preserve any unconsumed completion/ack indicator (e.g. CCI_ACK_COMPLETE)
            // if a connector change arrives before the host reads the previous CCI.
            self.cci = (self.cci & !0xfe) | (u32::from(event.port) << 1);
            self.publish(ext);
            return true;
        }
        false
    }

    fn next_pending_port(&self) -> Option<u8> {
        self.ports
            .iter()
            .enumerate()
            .find_map(|(i, p)| (p.pending_changes != 0).then_some((i + 1) as u8))
    }

    fn connector_cci(&self) -> u32 {
        self.active_change_port
            .map_or(0, |port| u32::from(port) << 1)
    }

    fn fail(&mut self, err: u16) -> u32 {
        self.last_error = err;
        self.connector_cci() | CCI_ERROR | CCI_COMMAND_COMPLETE
    }

    fn handle_command(&mut self, control: u64) -> bool {
        self.commands += 1;
        self.msg_in.fill(0);
        let cmd = (control & 0xff) as u8;

        match cmd {
            CMD_PPM_RESET => {
                self.notifications = 0;
                self.active_change_port = None;
                self.last_error = 0;
                for port in &mut self.ports {
                    port.pending_changes = 0;
                }
                self.cci = CCI_RESET_COMPLETE;
                // PPM_RESET clears notification enable; OPM polls for RESET_COMPLETE.
                return false;
            }
            CMD_CANCEL => {
                self.cci = self.connector_cci() | CCI_CANCEL_COMPLETE;
            }
            CMD_ACK_CC_CI => {
                if control & ACK_CONNECTOR_CHANGE != 0
                    && let Some(port) = self.active_change_port.take()
                {
                    self.ports[usize::from(port - 1)].pending_changes = 0;
                }
                if self.active_change_port.is_none()
                    && (self.notifications & NTFY_CONNECTOR_CHANGE) != 0
                {
                    self.active_change_port = self.next_pending_port();
                }
                let mut cci = self.connector_cci();
                if control & (ACK_COMMAND_COMPLETE | ACK_CONNECTOR_CHANGE) != 0 {
                    cci |= CCI_ACK_COMPLETE;
                }
                self.cci = cci;
            }
            CMD_SET_NOTIFICATION_ENABLE => {
                self.notifications = control & !0xffff;
                if self.active_change_port.is_none()
                    && (self.notifications & NTFY_CONNECTOR_CHANGE) != 0
                {
                    self.active_change_port = self.next_pending_port();
                }
                self.cci = self.connector_cci() | CCI_COMMAND_COMPLETE;
            }
            CMD_GET_CAPABILITY => {
                // attributes: USB_PD | TYPEC_CURRENT | POWER_AC_SUPPLY | POWER_VBUS
                let attributes: u32 = (1 << 2) | (1 << 6) | (1 << 8) | (1 << 14);
                // features: SET_UOM | SET_PDM | PDO_DETAILS | CABLE_DETAILS
                //         | EXT_SUPPLY_NOTIFICATIONS | PD_RESET | NEGOTIATED_PWR_LEVEL_CHANGE
                let features: u16 =
                    (1 << 0) | (1 << 1) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 11);
                self.msg_in[0..4].copy_from_slice(&attributes.to_le_bytes());
                self.msg_in[4] = PORT_COUNT as u8;
                self.msg_in[5..7].copy_from_slice(&features.to_le_bytes());
                self.msg_in[10..12].copy_from_slice(&0x0120u16.to_le_bytes()); // BC 1.2
                self.msg_in[12..14].copy_from_slice(&0x0310u16.to_le_bytes()); // PD 3.1
                self.msg_in[14..16].copy_from_slice(&0x0210u16.to_le_bytes()); // Type-C 2.1
                self.cci = self.connector_cci() | (16 << 8) | CCI_COMMAND_COMPLETE;
            }
            CMD_GET_CONNECTOR_CAPABILITY => {
                let con = ((control >> 16) & 0x7f) as u8;
                if !(1..=PORT_COUNT as u8).contains(&con) {
                    self.cci = self.fail(ERR_INVALID_CON_NUM);
                } else {
                    // DFP | UFP | DRP | USB2 | USB3 (+ ALT_MODE on ports 1, 3, 4)
                    let mut cap: u32 = (1 << 0)
                        | (1 << 1)
                        | (1 << 2)
                        | (1 << 5)
                        | (1 << 6)
                        | (1 << 8)
                        | (1 << 9)
                        | (1 << 10)
                        | (1 << 11)
                        | (1 << 12)
                        | (1 << 13);
                    if matches!(con, 1 | 3 | 4) {
                        cap |= 1 << 7; // ALT_MODE
                    }
                    if matches!(con, 1 | 4) {
                        // USB4 Gen2 & Gen3 on JUSB1 (IP0) and JUSB6 (IP1)
                        cap |= (1 << 14) | (1 << 17);
                    }
                    self.msg_in[0..4].copy_from_slice(&cap.to_le_bytes());
                    self.cci = self.connector_cci() | (4 << 8) | CCI_COMMAND_COMPLETE;
                }
            }
            CMD_GET_CONNECTOR_STATUS => {
                let con = ((control >> 16) & 0x7f) as u8;
                if !(1..=PORT_COUNT as u8).contains(&con) {
                    self.cci = self.fail(ERR_INVALID_CON_NUM);
                } else {
                    let status = self.ports[usize::from(con - 1)].encode_status();
                    self.msg_in[..status.len()].copy_from_slice(&status);
                    self.cci =
                        self.connector_cci() | ((status.len() as u32) << 8) | CCI_COMMAND_COMPLETE;
                }
            }
            CMD_GET_PDOS => {
                let con = ((control >> 16) & 0x7f) as u8;
                if !(1..=PORT_COUNT as u8).contains(&con) {
                    self.cci = self.fail(ERR_INVALID_CON_NUM);
                } else {
                    let partner = ((control >> 23) & 1) != 0;
                    let offset = ((control >> 24) & 0xff) as usize;
                    let count = (((control >> 32) & 0x3) + 1) as usize;
                    let src = ((control >> 34) & 1) != 0;
                    let pdos = match (partner, src) {
                        (true, true) => self.ports[usize::from(con - 1)].partner_src_pdos(),
                        (true, false) => Vec::new(),
                        (false, true) => vec![fixed_pdo(
                            5000,
                            3000,
                            PDO_FIXED_DRP | PDO_FIXED_USB_COMM | PDO_FIXED_DRD,
                        )],
                        (false, false) => vec![
                            fixed_pdo(
                                5000,
                                3000,
                                PDO_FIXED_DRP | PDO_FIXED_USB_COMM | PDO_FIXED_DRD,
                            ),
                            fixed_pdo(9000, 3000, 0),
                            fixed_pdo(15000, 3000, 0),
                            fixed_pdo(20000, 5000, 0),
                        ],
                    };
                    let slice = pdos.get(offset..).unwrap_or(&[]);
                    let n = slice.len().min(count).min(4);
                    for (i, &pdo) in slice[..n].iter().enumerate() {
                        self.msg_in[i * 4..(i + 1) * 4].copy_from_slice(&pdo.to_le_bytes());
                    }
                    self.cci = self.connector_cci() | ((n as u32 * 4) << 8) | CCI_COMMAND_COMPLETE;
                }
            }
            CMD_GET_CABLE_PROPERTY => {
                let con = ((control >> 16) & 0x7f) as u8;
                if !(1..=PORT_COUNT as u8).contains(&con) {
                    self.cci = self.fail(ERR_INVALID_CON_NUM);
                } else {
                    // 20 Gbps capable, 5 A (100 * 50 mA), VBUS in cable, Type-C plug, PD 3.0.
                    self.msg_in[0..2].copy_from_slice(&0x0010u16.to_le_bytes());
                    self.msg_in[2] = 100;
                    self.msg_in[3] = 0x01 | (2 << 3) | (2 << 6);
                    self.msg_in[4] = 1;
                    self.cci = self.connector_cci() | (5 << 8) | CCI_COMMAND_COMPLETE;
                }
            }
            CMD_GET_ALTERNATE_MODES | CMD_GET_CURRENT_CAM => {
                self.cci = self.connector_cci() | CCI_COMMAND_COMPLETE;
            }
            CMD_CONNECTOR_RESET => {
                let con = ((control >> 16) & 0x7f) as u8;
                if !(1..=PORT_COUNT as u8).contains(&con) {
                    self.cci = self.fail(ERR_INVALID_CON_NUM);
                } else {
                    let port = &mut self.ports[usize::from(con - 1)];
                    if port.partner.is_some() {
                        port.pending_changes |= CHG_PD_RESET_COMPLETE;
                    }
                    self.cci = self.connector_cci() | CCI_COMMAND_COMPLETE;
                }
            }
            CMD_SET_UOR => {
                let con = ((control >> 16) & 0x7f) as u8;
                let role = (control >> 23) & 0x3;
                if !(1..=PORT_COUNT as u8).contains(&con) {
                    self.cci = self.fail(ERR_INVALID_CON_NUM);
                } else if !matches!(role, 1 | 2) {
                    self.cci = self.fail(ERR_INVALID_CMD_ARG);
                } else {
                    let port = &mut self.ports[usize::from(con - 1)];
                    if port.partner.is_none() {
                        self.cci = self.fail(ERR_SWAP_REJECTED);
                    } else {
                        let next = if role == 1 {
                            DataRole::Host
                        } else {
                            DataRole::Device
                        };
                        if port.data_role != Some(next) {
                            port.data_role = Some(next);
                            port.pending_changes |= CHG_PARTNER;
                            if self.active_change_port.is_none() {
                                self.active_change_port = Some(con);
                            }
                        }
                        self.cci = self.connector_cci() | CCI_COMMAND_COMPLETE;
                    }
                }
            }
            CMD_SET_PDR => {
                let con = ((control >> 16) & 0x7f) as u8;
                let role = (control >> 23) & 0x3;
                if !(1..=PORT_COUNT as u8).contains(&con) {
                    self.cci = self.fail(ERR_INVALID_CON_NUM);
                } else if !matches!(role, 1 | 2) {
                    self.cci = self.fail(ERR_INVALID_CMD_ARG);
                } else {
                    let port = &mut self.ports[usize::from(con - 1)];
                    if port.partner.is_none() {
                        self.cci = self.fail(ERR_SWAP_REJECTED);
                    } else {
                        let next = if role == 1 {
                            PowerRole::Source
                        } else {
                            PowerRole::Sink
                        };
                        if port.power_role != Some(next) {
                            port.power_role = Some(next);
                            port.pending_changes |= CHG_POWER_DIR | CHG_SINK_PATH;
                            if self.active_change_port.is_none() {
                                self.active_change_port = Some(con);
                            }
                        }
                        self.cci = self.connector_cci() | CCI_COMMAND_COMPLETE;
                    }
                }
            }
            CMD_GET_ERROR_STATUS => {
                self.msg_in[0..2].copy_from_slice(&self.last_error.to_le_bytes());
                self.last_error = 0;
                self.cci = self.connector_cci() | (16 << 8) | CCI_COMMAND_COMPLETE;
            }
            _ => {
                self.last_error = ERR_UNRECOGNIZED_CMD;
                self.cci = self.connector_cci() | CCI_NOT_SUPPORTED | CCI_COMMAND_COMPLETE;
            }
        }

        (self.notifications & NTFY_CMD_COMPLETE) != 0
    }

    /// Consume a host `UCEV` trigger from extended memmap, execute the command in
    /// `UCTL`, publish the reply, and return whether host event 59 should fire.
    pub fn handle_doorbell(&mut self, ext: &mut Latch<256>) -> bool {
        let lo = ext.read(EXT_UCSI_CONTROL, Width::B4);
        let hi = ext.read(EXT_UCSI_CONTROL + 4, Width::B4);
        let control = lo | (hi << 32);
        let notify = self.handle_command(control);
        self.publish(ext);
        notify
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn exec(ppm: &mut UcsiPpm, ext: &mut Latch<256>, control: u64) -> (bool, u32) {
        ext.write(EXT_UCSI_CONTROL, Width::B4, control & 0xffff_ffff);
        ext.write(EXT_UCSI_CONTROL + 4, Width::B4, control >> 32);
        let notify = ppm.handle_doorbell(ext);
        let cci = ext.read(EXT_UCSI_CCI, Width::B4) as u32;
        (notify, cci)
    }

    #[test]
    fn reset_capability_and_charger_hotplug() {
        let mut ext = Latch::<256>::default();
        let mut ppm = UcsiPpm::new();
        ppm.publish(&mut ext);
        assert_eq!(
            ext.read(EXT_UCSI_VERSION, Width::B2),
            u64::from(UCSI_VERSION)
        );

        // PPM_RESET sets RESET_COMPLETE without firing an SCI.
        let (notify, cci) = exec(&mut ppm, &mut ext, u64::from(CMD_PPM_RESET));
        assert!(!notify);
        assert_eq!(cci, CCI_RESET_COMPLETE);

        // Enabling CMD_COMPLETE + CONNECTOR_CHANGE notifies immediately.
        let (notify, cci) = exec(
            &mut ppm,
            &mut ext,
            u64::from(CMD_SET_NOTIFICATION_ENABLE) | NTFY_CMD_COMPLETE | NTFY_CONNECTOR_CHANGE,
        );
        assert!(notify);
        assert_eq!(cci, CCI_COMMAND_COMPLETE);

        // Hotplug a 20V/5A PD charger on port 1 (preserving unconsumed CMD_COMPLETE).
        let plug = UsbCEvent::new(
            1,
            Some(UsbCPartner::Charger {
                voltage_mv: 20_000,
                current_ma: 5_000,
                orientation: Orientation::Normal,
            }),
        )
        .unwrap();
        assert!(ppm.set_port(plug, true, &mut ext));
        assert_eq!(
            ext.read(EXT_UCSI_CCI, Width::B4) as u32,
            CCI_COMMAND_COMPLETE | (1 << 1)
        );

        // GET_CONNECTOR_STATUS reports connected PD sink with 4th PDO RDO.
        let (notify, cci) = exec(
            &mut ppm,
            &mut ext,
            u64::from(CMD_GET_CONNECTOR_STATUS) | (1 << 16),
        );
        assert!(notify);
        assert_eq!((cci >> 8) & 0xff, 19);
        assert_ne!(cci & CCI_COMMAND_COMPLETE, 0);
        let status_b2 = ext.read(EXT_UCSI_MSG_IN_V2 + 2, Width::B1) as u8;
        assert_eq!(status_b2 & 0x7, OPMODE_PD as u8);
        assert_ne!(status_b2 & (1 << 3), 0); // connected
        assert_eq!(status_b2 & (1 << 4), 0); // sink

        // GET_PDOS returns 4 fixed source PDOs (5V, 9V, 15V, 20V).
        let (_, cci) = exec(
            &mut ppm,
            &mut ext,
            u64::from(CMD_GET_PDOS) | (1 << 16) | (1 << 23) | (3 << 32) | (1 << 34),
        );
        assert_eq!((cci >> 8) & 0xff, 16);
        let pdo4 = ext.read(EXT_UCSI_MSG_IN_V2 + 12, Width::B4) as u32;
        assert_eq!(pdo4, fixed_pdo(20_000, 5_000, 0));

        // ACK_CC_CI clears the connector change indicator.
        let (notify, cci) = exec(
            &mut ppm,
            &mut ext,
            u64::from(CMD_ACK_CC_CI) | ACK_COMMAND_COMPLETE | ACK_CONNECTOR_CHANGE,
        );
        assert!(notify);
        assert_eq!(cci, CCI_ACK_COMPLETE);

        // A connector change arriving before the host reads ACK_COMPLETE must
        // preserve CCI_ACK_COMPLETE alongside the new connector number.
        let unplug = UsbCEvent::new(1, None).unwrap();
        assert!(ppm.set_port(unplug, true, &mut ext));
        assert_eq!(
            ext.read(EXT_UCSI_CCI, Width::B4) as u32,
            CCI_ACK_COMPLETE | (1 << 1)
        );
    }
}
