//! USB Type-C Connector System Software Interface (UCSI 2.0) PPM and PD model.
//!
//! Models the Framework Lotus EC's UCSI 2.0 mailbox (`FWMM` / `USEC` offsets in
//! the extended eSPI shared memory `0xF00..0xFFF`) and four Type-C PD ports.

use femu_bus::{Device, Latch, Reg, Width};
use tock_registers::fields::FieldValue;
use tock_registers::register_bitfields;
use zerocopy::little_endian::{U16, U32};
use zerocopy::{Immutable, IntoBytes};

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

const MESSAGE_IN_LEN: usize = 34;
/// USB PD 3.1 in BCD.
const PD_VERSION: u16 = 0x0310;

register_bitfields![u64,
    /// `CONTROL`. The meaning of the bits above the command depends on it.
    Control [
        COMMAND OFFSET(0) NUMBITS(8) [
            PpmReset = 0x01,
            Cancel = 0x02,
            ConnectorReset = 0x03,
            AckCcCi = 0x04,
            SetNotificationEnable = 0x05,
            GetCapability = 0x06,
            GetConnectorCapability = 0x07,
            SetUor = 0x09,
            SetPdr = 0x0b,
            GetAlternateModes = 0x0c,
            GetCurrentCam = 0x0e,
            GetPdos = 0x10,
            GetCableProperty = 0x11,
            GetConnectorStatus = 0x12,
            GetErrorStatus = 0x13,
        ],
        CONNECTOR OFFSET(16) NUMBITS(7) [],
    ],
    AckCcCi [
        CONNECTOR_CHANGE OFFSET(16) NUMBITS(1) [],
        COMMAND_COMPLETE OFFSET(17) NUMBITS(1) [],
    ],
    SetNotificationEnable [
        COMMAND_COMPLETE OFFSET(16) NUMBITS(1) [],
        CONNECTOR_CHANGE OFFSET(30) NUMBITS(1) [],
    ],
    /// `SET_UOR` and `SET_PDR`.
    SetRole [
        ROLE OFFSET(23) NUMBITS(2) [
            /// DFP or source.
            Provider = 1,
            /// UFP or sink.
            Consumer = 2,
        ],
    ],
    GetPdos [
        PARTNER OFFSET(23) NUMBITS(1) [],
        OFFSET OFFSET(24) NUMBITS(8) [],
        /// Minus one.
        COUNT OFFSET(32) NUMBITS(2) [],
        SOURCE OFFSET(34) NUMBITS(1) [],
    ],
];

register_bitfields![u32,
    Cci [
        CONNECTOR OFFSET(1) NUMBITS(7) [],
        DATA_LENGTH OFFSET(8) NUMBITS(8) [],
        NOT_SUPPORTED OFFSET(25) NUMBITS(1) [],
        CANCEL_COMPLETE OFFSET(26) NUMBITS(1) [],
        RESET_COMPLETE OFFSET(27) NUMBITS(1) [],
        ACK_COMPLETE OFFSET(29) NUMBITS(1) [],
        ERROR OFFSET(30) NUMBITS(1) [],
        COMMAND_COMPLETE OFFSET(31) NUMBITS(1) [],
    ],
    /// `bmAttributes` of `GET_CAPABILITY`.
    Attributes [
        USB_PD OFFSET(2) NUMBITS(1) [],
        TYPEC_CURRENT OFFSET(6) NUMBITS(1) [],
        POWER_AC_SUPPLY OFFSET(8) NUMBITS(1) [],
        POWER_VBUS OFFSET(14) NUMBITS(1) [],
    ],
    ConnectorCapability [
        DFP OFFSET(0) NUMBITS(1) [],
        UFP OFFSET(1) NUMBITS(1) [],
        DRP OFFSET(2) NUMBITS(1) [],
        USB2 OFFSET(5) NUMBITS(1) [],
        USB3 OFFSET(6) NUMBITS(1) [],
        ALT_MODE OFFSET(7) NUMBITS(1) [],
        PROVIDER OFFSET(8) NUMBITS(1) [],
        CONSUMER OFFSET(9) NUMBITS(1) [],
        SWAP_TO_DFP OFFSET(10) NUMBITS(1) [],
        SWAP_TO_UFP OFFSET(11) NUMBITS(1) [],
        SWAP_TO_SOURCE OFFSET(12) NUMBITS(1) [],
        SWAP_TO_SINK OFFSET(13) NUMBITS(1) [],
        USB4_GEN2 OFFSET(14) NUMBITS(1) [],
        USB4_GEN3 OFFSET(17) NUMBITS(1) [],
    ],
    /// Bits 95:64 of `GET_CONNECTOR_STATUS`.
    ConnectorPower [
        BATTERY_CHARGING OFFSET(0) NUMBITS(2) [
            Nominal = 1,
        ],
        PD_VERSION OFFSET(6) NUMBITS(16) [],
        REVERSED OFFSET(22) NUMBITS(1) [],
        SINK_PATH_ENABLED OFFSET(23) NUMBITS(1) [],
    ],
    /// USB PD fixed supply PDO.
    FixedPdo [
        /// In units of 10 mA.
        CURRENT OFFSET(0) NUMBITS(10) [],
        /// In units of 50 mV.
        VOLTAGE OFFSET(10) NUMBITS(10) [],
        DUAL_ROLE_DATA OFFSET(25) NUMBITS(1) [],
        USB_COMMUNICATION OFFSET(26) NUMBITS(1) [],
        DUAL_ROLE_POWER OFFSET(29) NUMBITS(1) [],
    ],
    /// USB PD fixed supply RDO.
    FixedRdo [
        MAX_CURRENT OFFSET(0) NUMBITS(10) [],
        CURRENT OFFSET(10) NUMBITS(10) [],
        OBJECT_POSITION OFFSET(28) NUMBITS(3) [],
    ],
];

register_bitfields![u16,
    /// `bmOptionalFeatures` of `GET_CAPABILITY`.
    Features [
        SET_UOM OFFSET(0) NUMBITS(1) [],
        SET_PDM OFFSET(1) NUMBITS(1) [],
        PDO_DETAILS OFFSET(4) NUMBITS(1) [],
        CABLE_DETAILS OFFSET(5) NUMBITS(1) [],
        EXT_SUPPLY_NOTIFICATIONS OFFSET(6) NUMBITS(1) [],
        PD_RESET OFFSET(7) NUMBITS(1) [],
        POWER_LEVEL_CHANGE OFFSET(11) NUMBITS(1) [],
    ],
    /// Changes that `GET_CONNECTOR_STATUS` reports.
    Change [
        EXT_SUPPLY OFFSET(1) NUMBITS(1) [],
        POWER_OPMODE OFFSET(2) NUMBITS(1) [],
        PDOS OFFSET(5) NUMBITS(1) [],
        POWER_LEVEL OFFSET(6) NUMBITS(1) [],
        PD_RESET_COMPLETE OFFSET(7) NUMBITS(1) [],
        PARTNER OFFSET(11) NUMBITS(1) [],
        POWER_DIRECTION OFFSET(12) NUMBITS(1) [],
        SINK_PATH OFFSET(13) NUMBITS(1) [],
        CONNECT OFFSET(14) NUMBITS(1) [],
    ],
    /// Bits 31:16 of `GET_CONNECTOR_STATUS`.
    ConnectorState [
        POWER_OPMODE OFFSET(0) NUMBITS(3) [
            PowerDelivery = 3,
            TypeC1500mA = 4,
        ],
        CONNECTED OFFSET(3) NUMBITS(1) [],
        SOURCE OFFSET(4) NUMBITS(1) [],
        PARTNER_USB OFFSET(5) NUMBITS(1) [],
        PARTNER_ALT_MODE OFFSET(6) NUMBITS(1) [],
        PARTNER_TYPE OFFSET(13) NUMBITS(3) [
            Dfp = 1,
            Ufp = 2,
        ],
    ],
];

register_bitfields![u8,
    CableFlags [
        VBUS_IN_CABLE OFFSET(0) NUMBITS(1) [],
        PLUG_TYPE OFFSET(3) NUMBITS(2) [
            TypeC = 2,
        ],
        /// Major revision.
        PD_REVISION OFFSET(6) NUMBITS(2) [],
    ],
];

/// Reply to `GET_CAPABILITY`. The versions are BCD.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct Capability {
    attributes: U32,
    connectors: u8,
    features: U16,
    _features_high: u8,
    alternate_modes: u8,
    _reserved: u8,
    battery_charging_version: U16,
    pd_version: U16,
    typec_version: U16,
}

/// Reply to `GET_CONNECTOR_STATUS`.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct ConnectorStatus {
    changes: U16,
    state: U16,
    request: U32,
    power: U32,
    _reserved: [u8; 7],
}

/// Reply to `GET_CABLE_PROPERTY`.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct CableProperty {
    speed: U16,
    /// In units of 50 mA.
    current: u8,
    flags: u8,
    latency: u8,
}

/// Reply to `GET_ERROR_STATUS`.
#[derive(IntoBytes, Immutable)]
#[repr(C)]
struct ErrorStatus {
    error: U16,
    _vendor: [u8; 14],
}

/// The bit that `GET_ERROR_STATUS` reports for a failed command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
enum Error {
    UnrecognizedCommand = 1 << 0,
    InvalidConnector = 1 << 1,
    InvalidArgument = 1 << 2,
    SwapRejected = 1 << 12,
}

/// How a command ends.
enum Outcome {
    /// `PPM_RESET`. It also disables the notifications, so the host polls.
    Reset,
    /// With this many bytes in `MESSAGE_IN`.
    Completed(usize),
    Cancelled,
    /// `ACK_CC_CI`. Whether it acknowledged anything.
    Acknowledged(bool),
}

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

fn fixed_pdo(voltage_mv: u16, current_ma: u16) -> Reg<u32, FixedPdo::Register> {
    let mut pdo = Reg::default();
    pdo.write(
        FixedPdo::VOLTAGE.val(u32::from(voltage_mv) / 50)
            + FixedPdo::CURRENT.val(u32::from(current_ma) / 10),
    );
    pdo
}

/// What the connectors of the board offer at 5 V, in either direction.
fn local_5v_pdo() -> Reg<u32, FixedPdo::Register> {
    let mut pdo = fixed_pdo(5000, 3000);
    pdo.modify(
        FixedPdo::DUAL_ROLE_POWER::SET
            + FixedPdo::USB_COMMUNICATION::SET
            + FixedPdo::DUAL_ROLE_DATA::SET,
    );
    pdo
}

/// Build the standard USB-PD Fixed Supply PDO ladder up to `(voltage_mv, current_ma)`.
fn charger_pdos(voltage_mv: u16, current_ma: u16) -> Vec<Reg<u32, FixedPdo::Register>> {
    [5000, 9000, 15000, 20000, 28000]
        .into_iter()
        .filter(|&step_mv| step_mv < voltage_mv)
        .map(|step_mv| fixed_pdo(step_mv, current_ma.min(3000)))
        .chain([fixed_pdo(voltage_mv, current_ma)])
        .collect()
}

/// A partner and the roles that the connector has towards it.
#[derive(Clone, Copy, Debug)]
struct Connection {
    partner: UsbCPartner,
    power_role: PowerRole,
    data_role: DataRole,
}

impl Connection {
    fn new(partner: UsbCPartner) -> Self {
        let (power_role, data_role) = match partner {
            UsbCPartner::Charger { .. } => (PowerRole::Sink, DataRole::Device),
            UsbCPartner::Device { .. } => (PowerRole::Source, DataRole::Host),
        };
        Self {
            partner,
            power_role,
            data_role,
        }
    }
}

#[derive(Clone, Debug, Default)]
struct PortState {
    connection: Option<Connection>,
    pending_changes: Reg<u16, Change::Register>,
}

impl PortState {
    fn set_partner(&mut self, partner: Option<UsbCPartner>, record_change: bool) -> bool {
        let previous = self.connection.map(|connection| connection.partner);
        if previous == partner {
            return false;
        }
        self.connection = partner.map(Connection::new);
        if record_change {
            self.pending_changes.modify(
                Change::POWER_OPMODE::SET
                    + Change::POWER_LEVEL::SET
                    + Change::PARTNER::SET
                    + Change::POWER_DIRECTION::SET,
            );
            if previous.is_some() != partner.is_some() {
                self.pending_changes.modify(Change::CONNECT::SET);
            }
            if self.is_charger() || previous.is_some() {
                self.pending_changes
                    .modify(Change::PDOS::SET + Change::SINK_PATH::SET + Change::EXT_SUPPLY::SET);
            }
        }
        true
    }

    fn is_charger(&self) -> bool {
        self.connection
            .is_some_and(|connection| matches!(connection.partner, UsbCPartner::Charger { .. }))
    }

    fn partner_src_pdos(&self) -> Vec<Reg<u32, FixedPdo::Register>> {
        match self.connection.map(|connection| connection.partner) {
            Some(UsbCPartner::Charger {
                voltage_mv,
                current_ma,
                ..
            }) => charger_pdos(voltage_mv, current_ma),
            _ => Vec::new(),
        }
    }

    fn status(&self) -> ConnectorStatus {
        let mut status = ConnectorStatus {
            changes: self.pending_changes.get().into(),
            state: U16::ZERO,
            request: U32::ZERO,
            power: U32::ZERO,
            _reserved: [0; 7],
        };
        let Some(connection) = self.connection else {
            return status;
        };
        let sink = connection.power_role == PowerRole::Sink;
        let partner_type = match connection.data_role {
            DataRole::Host => ConnectorState::PARTNER_TYPE::Ufp,
            DataRole::Device => ConnectorState::PARTNER_TYPE::Dfp,
        };
        let state = ConnectorState::CONNECTED::SET
            + ConnectorState::SOURCE.val((!sink).into())
            + partner_type;
        let reversed = |orientation| {
            ConnectorPower::REVERSED.val((orientation == Orientation::Reverse).into())
        };
        match connection.partner {
            UsbCPartner::Charger {
                voltage_mv,
                current_ma,
                orientation,
            } => {
                let current = u32::from(current_ma) / 10;
                let position = charger_pdos(voltage_mv, current_ma).len() as u32;
                let request = FixedRdo::OBJECT_POSITION.val(position)
                    + FixedRdo::CURRENT.val(current)
                    + FixedRdo::MAX_CURRENT.val(current);
                let power = ConnectorPower::BATTERY_CHARGING::Nominal
                    + ConnectorPower::PD_VERSION.val(PD_VERSION.into())
                    + reversed(orientation)
                    + ConnectorPower::SINK_PATH_ENABLED.val(sink.into());
                let state = state + ConnectorState::POWER_OPMODE::PowerDelivery;
                status.state = state.value.into();
                status.request = request.value.into();
                status.power = power.value.into();
            }
            UsbCPartner::Device {
                alt_mode,
                orientation,
            } => {
                let state = state
                    + ConnectorState::POWER_OPMODE::TypeC1500mA
                    + ConnectorState::PARTNER_USB::SET
                    + ConnectorState::PARTNER_ALT_MODE.val(alt_mode.into());
                status.state = state.value.into();
                status.power = reversed(orientation).value.into();
            }
        }
        status
    }
}

/// UCSI 2.0 Platform Policy Manager (PPM) embedded in the Lotus EC.
pub struct UcsiPpm {
    ports: [PortState; PORT_COUNT],
    notifications: Reg<u64, SetNotificationEnable::Register>,
    active_change_port: Option<u8>,
    cci: Reg<u32, Cci::Register>,
    msg_in: [u8; MESSAGE_IN_LEN],
    last_error: Option<Error>,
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
            notifications: Reg::default(),
            active_change_port: None,
            cci: Reg::default(),
            msg_in: [0; MESSAGE_IN_LEN],
            last_error: None,
            commands: 0,
        }
    }

    /// Publish static version and current CCI/MESSAGE_IN into the EC's extended memmap.
    pub fn publish(&self, ext: &mut Latch<256>) {
        ext.write(EXT_UCSI_VERSION, Width::B2, u64::from(UCSI_VERSION));
        ext.write(EXT_UCSI_CCI, Width::B4, u64::from(self.cci.get()));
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
        if !notify || !self.notifies_connector_change() {
            return false;
        }
        if self.active_change_port.is_none() {
            self.active_change_port = Some(event.port);
            // Preserve any unconsumed completion/ack indicator (e.g. ACK_COMPLETE)
            // if a connector change arrives before the host reads the previous CCI.
            self.cci.modify(Cci::CONNECTOR.val(event.port.into()));
            self.publish(ext);
            return true;
        }
        false
    }

    fn notifies_connector_change(&self) -> bool {
        self.notifications
            .is_set(SetNotificationEnable::CONNECTOR_CHANGE)
    }

    /// Moves on to the next connector with a change if none is being reported.
    fn report_next_change(&mut self) {
        if self.active_change_port.is_none() && self.notifies_connector_change() {
            self.active_change_port = (1..)
                .zip(&self.ports)
                .find_map(|(number, port)| (port.pending_changes.get() != 0).then_some(number));
        }
    }

    /// The number and state of the connector that `control` names.
    fn connector(
        &mut self,
        control: Reg<u64, Control::Register>,
    ) -> Result<(u8, &mut PortState), Error> {
        let number = control.read(Control::CONNECTOR) as u8;
        let port = usize::from(number)
            .checked_sub(1)
            .and_then(|index| self.ports.get_mut(index))
            .ok_or(Error::InvalidConnector)?;
        Ok((number, port))
    }

    /// `SET_UOR` and `SET_PDR`. `swap` changes the role and returns what
    /// changed, or `None` if the connector has the role already.
    fn swap_role(
        &mut self,
        control: Reg<u64, Control::Register>,
        swap: impl FnOnce(
            &mut Connection,
            SetRole::ROLE::Value,
        ) -> Option<FieldValue<u16, Change::Register>>,
    ) -> Result<Outcome, Error> {
        let (number, port) = self.connector(control)?;
        let role = Reg::<u64, SetRole::Register>::new(control.get())
            .read_as_enum(SetRole::ROLE)
            .ok_or(Error::InvalidArgument)?;
        let connection = port.connection.as_mut().ok_or(Error::SwapRejected)?;
        if let Some(change) = swap(connection, role) {
            port.pending_changes.modify(change);
            self.active_change_port.get_or_insert(number);
        }
        Ok(Outcome::Completed(0))
    }

    fn reply(&mut self, message: &(impl IntoBytes + Immutable + ?Sized)) -> Outcome {
        let bytes = message.as_bytes();
        self.msg_in[..bytes.len()].copy_from_slice(bytes);
        Outcome::Completed(bytes.len())
    }

    fn run_command(
        &mut self,
        command: Control::COMMAND::Value,
        control: Reg<u64, Control::Register>,
    ) -> Result<Outcome, Error> {
        use Control::COMMAND::Value as Command;
        Ok(match command {
            Command::PpmReset => {
                self.notifications.set(0);
                self.active_change_port = None;
                self.last_error = None;
                for port in &mut self.ports {
                    port.pending_changes.set(0);
                }
                Outcome::Reset
            }
            Command::Cancel => Outcome::Cancelled,
            Command::AckCcCi => {
                let ack = Reg::<u64, AckCcCi::Register>::new(control.get());
                let change = ack.is_set(AckCcCi::CONNECTOR_CHANGE);
                if change && let Some(port) = self.active_change_port.take() {
                    self.ports[usize::from(port - 1)].pending_changes.set(0);
                }
                self.report_next_change();
                Outcome::Acknowledged(change || ack.is_set(AckCcCi::COMMAND_COMPLETE))
            }
            Command::SetNotificationEnable => {
                self.notifications.set(control.get());
                self.report_next_change();
                Outcome::Completed(0)
            }
            Command::GetCapability => {
                let attributes = Attributes::USB_PD::SET
                    + Attributes::TYPEC_CURRENT::SET
                    + Attributes::POWER_AC_SUPPLY::SET
                    + Attributes::POWER_VBUS::SET;
                let features = Features::SET_UOM::SET
                    + Features::SET_PDM::SET
                    + Features::PDO_DETAILS::SET
                    + Features::CABLE_DETAILS::SET
                    + Features::EXT_SUPPLY_NOTIFICATIONS::SET
                    + Features::PD_RESET::SET
                    + Features::POWER_LEVEL_CHANGE::SET;
                self.reply(&Capability {
                    attributes: attributes.value.into(),
                    connectors: PORT_COUNT as u8,
                    features: features.value.into(),
                    _features_high: 0,
                    alternate_modes: 0,
                    _reserved: 0,
                    battery_charging_version: 0x0120.into(),
                    pd_version: PD_VERSION.into(),
                    typec_version: 0x0210.into(),
                })
            }
            Command::GetConnectorCapability => {
                let (number, _) = self.connector(control)?;
                // Ports 1 and 4 are JUSB1 (IP0) and JUSB6 (IP1).
                let usb4 = matches!(number, 1 | 4);
                let capability = ConnectorCapability::DFP::SET
                    + ConnectorCapability::UFP::SET
                    + ConnectorCapability::DRP::SET
                    + ConnectorCapability::USB2::SET
                    + ConnectorCapability::USB3::SET
                    + ConnectorCapability::ALT_MODE.val(matches!(number, 1 | 3 | 4).into())
                    + ConnectorCapability::PROVIDER::SET
                    + ConnectorCapability::CONSUMER::SET
                    + ConnectorCapability::SWAP_TO_DFP::SET
                    + ConnectorCapability::SWAP_TO_UFP::SET
                    + ConnectorCapability::SWAP_TO_SOURCE::SET
                    + ConnectorCapability::SWAP_TO_SINK::SET
                    + ConnectorCapability::USB4_GEN2.val(usb4.into())
                    + ConnectorCapability::USB4_GEN3.val(usb4.into());
                self.reply(&U32::new(capability.value))
            }
            Command::GetConnectorStatus => {
                let (_, port) = self.connector(control)?;
                let status = port.status();
                self.reply(&status)
            }
            Command::GetPdos => {
                let (_, port) = self.connector(control)?;
                let request = Reg::<u64, GetPdos::Register>::new(control.get());
                let pdos = match (
                    request.is_set(GetPdos::PARTNER),
                    request.is_set(GetPdos::SOURCE),
                ) {
                    (true, true) => port.partner_src_pdos(),
                    (true, false) => Vec::new(),
                    (false, true) => vec![local_5v_pdo()],
                    (false, false) => vec![
                        local_5v_pdo(),
                        fixed_pdo(9000, 3000),
                        fixed_pdo(15000, 3000),
                        fixed_pdo(20000, 5000),
                    ],
                };
                let pdos: Vec<U32> = pdos
                    .into_iter()
                    .skip(request.read(GetPdos::OFFSET) as usize)
                    .take(request.read(GetPdos::COUNT) as usize + 1)
                    .map(|pdo| pdo.get().into())
                    .collect();
                self.reply(pdos.as_slice())
            }
            Command::GetCableProperty => {
                self.connector(control)?;
                let flags = CableFlags::VBUS_IN_CABLE::SET
                    + CableFlags::PLUG_TYPE::TypeC
                    + CableFlags::PD_REVISION.val(2);
                self.reply(&CableProperty {
                    speed: 0x0010.into(),
                    current: 100, // 5 A
                    flags: flags.value,
                    latency: 1,
                })
            }
            Command::GetAlternateModes | Command::GetCurrentCam => Outcome::Completed(0),
            Command::ConnectorReset => {
                let (_, port) = self.connector(control)?;
                if port.connection.is_some() {
                    port.pending_changes.modify(Change::PD_RESET_COMPLETE::SET);
                }
                Outcome::Completed(0)
            }
            Command::SetUor => self.swap_role(control, |connection, role| {
                let role = match role {
                    SetRole::ROLE::Value::Provider => DataRole::Host,
                    SetRole::ROLE::Value::Consumer => DataRole::Device,
                };
                let old = std::mem::replace(&mut connection.data_role, role);
                (old != role).then_some(Change::PARTNER::SET)
            })?,
            Command::SetPdr => self.swap_role(control, |connection, role| {
                let role = match role {
                    SetRole::ROLE::Value::Provider => PowerRole::Source,
                    SetRole::ROLE::Value::Consumer => PowerRole::Sink,
                };
                let old = std::mem::replace(&mut connection.power_role, role);
                (old != role).then_some(Change::POWER_DIRECTION::SET + Change::SINK_PATH::SET)
            })?,
            Command::GetErrorStatus => {
                let error = self.last_error.take().map_or(0, |error| error as u16);
                self.reply(&ErrorStatus {
                    error: error.into(),
                    _vendor: [0; 14],
                })
            }
        })
    }

    /// Runs the command in `control`. Returns whether to notify the host.
    fn handle_command(&mut self, control: u64) -> bool {
        self.commands += 1;
        self.msg_in.fill(0);
        let control = Reg::<u64, Control::Register>::new(control);
        let result = match control.read_as_enum(Control::COMMAND) {
            Some(command) => self.run_command(command, control),
            None => Err(Error::UnrecognizedCommand),
        };
        let status = match result {
            Ok(Outcome::Reset) => Cci::RESET_COMPLETE::SET,
            Ok(Outcome::Completed(len)) => {
                Cci::COMMAND_COMPLETE::SET + Cci::DATA_LENGTH.val(len as u32)
            }
            Ok(Outcome::Cancelled) => Cci::CANCEL_COMPLETE::SET,
            Ok(Outcome::Acknowledged(any)) => Cci::ACK_COMPLETE.val(any.into()),
            Err(Error::UnrecognizedCommand) => Cci::COMMAND_COMPLETE::SET + Cci::NOT_SUPPORTED::SET,
            Err(_) => Cci::COMMAND_COMPLETE::SET + Cci::ERROR::SET,
        };
        if let Err(error) = result {
            self.last_error = Some(error);
        }
        let connector = self.active_change_port.unwrap_or(0);
        self.cci
            .write(status + Cci::CONNECTOR.val(connector.into()));
        self.notifications
            .is_set(SetNotificationEnable::COMMAND_COMPLETE)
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
        let (notify, cci) = exec(&mut ppm, &mut ext, Control::COMMAND::PpmReset.value);
        assert!(!notify);
        assert_eq!(cci, Cci::RESET_COMPLETE::SET.value);

        // Enabling CMD_COMPLETE + CONNECTOR_CHANGE notifies immediately.
        let (notify, cci) = exec(
            &mut ppm,
            &mut ext,
            Control::COMMAND::SetNotificationEnable.value
                | SetNotificationEnable::COMMAND_COMPLETE::SET.value
                | SetNotificationEnable::CONNECTOR_CHANGE::SET.value,
        );
        assert!(notify);
        assert_eq!(cci, Cci::COMMAND_COMPLETE::SET.value);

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
            Cci::COMMAND_COMPLETE::SET.value | (1 << 1)
        );

        // GET_CONNECTOR_STATUS reports connected PD sink with 4th PDO RDO.
        let (notify, cci) = exec(
            &mut ppm,
            &mut ext,
            Control::COMMAND::GetConnectorStatus.value | (1 << 16),
        );
        assert!(notify);
        assert_eq!((cci >> 8) & 0xff, 19);
        assert_ne!(cci & Cci::COMMAND_COMPLETE::SET.value, 0);
        let status_b2 = ext.read(EXT_UCSI_MSG_IN_V2 + 2, Width::B1) as u8;
        assert_eq!(
            status_b2 & 0x7,
            ConnectorState::POWER_OPMODE::PowerDelivery.value as u8
        );
        assert_ne!(status_b2 & (1 << 3), 0); // connected
        assert_eq!(status_b2 & (1 << 4), 0); // sink

        // GET_PDOS returns 4 fixed source PDOs (5V, 9V, 15V, 20V).
        let (_, cci) = exec(
            &mut ppm,
            &mut ext,
            Control::COMMAND::GetPdos.value | (1 << 16) | (1 << 23) | (3 << 32) | (1 << 34),
        );
        assert_eq!((cci >> 8) & 0xff, 16);
        let pdo4 = ext.read(EXT_UCSI_MSG_IN_V2 + 12, Width::B4) as u32;
        assert_eq!(pdo4, fixed_pdo(20_000, 5_000).get());

        // ACK_CC_CI clears the connector change indicator.
        let (notify, cci) = exec(
            &mut ppm,
            &mut ext,
            Control::COMMAND::AckCcCi.value
                | AckCcCi::COMMAND_COMPLETE::SET.value
                | AckCcCi::CONNECTOR_CHANGE::SET.value,
        );
        assert!(notify);
        assert_eq!(cci, Cci::ACK_COMPLETE::SET.value);

        // A connector change arriving before the host reads ACK_COMPLETE must
        // preserve ACK_COMPLETE alongside the new connector number.
        let unplug = UsbCEvent::new(1, None).unwrap();
        assert!(ppm.set_port(unplug, true, &mut ext));
        assert_eq!(
            ext.read(EXT_UCSI_CCI, Width::B4) as u32,
            Cci::ACK_COMPLETE::SET.value | (1 << 1)
        );
    }
}
