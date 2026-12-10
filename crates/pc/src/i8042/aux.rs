//! PS/2 AUX pointing devices: standard 3-byte mouse, IntelliMouse 4-byte wheel,
//! and Synaptics absolute 6-byte touchpad with TrackPoint pass-through.

use std::collections::VecDeque;

/// Configuration for a Synaptics PS/2 touchpad.
#[derive(Clone, Debug)]
pub struct SynapticsConfig {
    /// Major version reported in `SYN_QUE_IDENTIFY` (default 8).
    pub major: u8,
    /// Minor version reported in `SYN_QUE_IDENTIFY` (default 1).
    pub minor: u8,
    /// Number of extended capability queries (0..=7, stored in `cap[0]` bits 6..4).
    /// Setting this to 4 (`cap[0] = 0xC0`) tests that drivers read `SYN_CAP_PASS_THROUGH`
    /// from `cap[2]` bit 7 rather than `cap[0]` bit 5.
    pub ext_cap_requests: u8,
    /// Whether `SYN_CAP_PASS_THROUGH` (bit 7 of `cap[2]`) is advertised.
    pub has_passthrough: bool,
    /// Whether `SYN_CAP_CLICKPAD` (bit 4 of `ext[0]` in query `0x0C`) is advertised.
    pub clickpad: bool,
}

impl Default for SynapticsConfig {
    fn default() -> Self {
        Self {
            major: 8,
            minor: 1,
            ext_cap_requests: 4,
            has_passthrough: true,
            clickpad: false,
        }
    }
}

/// Fault injection parameters for an AUX device.
#[derive(Clone, Debug, Default)]
pub struct AuxFaults {
    /// Number of initial AUX commands that reply with `0xFE` (RESEND).
    pub resend_count: u32,
    /// If true, the AUX device never responds to commands (silent timeout).
    pub silent: bool,
    /// If true, the AUX device leaks a stale byte before responding to `0xF2`.
    pub spurious_byte_on_id: Option<u8>,
}

/// Which kind of PS/2 AUX device is attached to port 2.
#[derive(Clone, Debug)]
pub enum AuxDeviceKind {
    None,
    StandardMouse,
    /// PS/2 mouse supporting Microsoft IntelliMouse wheel knock (`200, 100, 80` -> ID `0x03`).
    IntelliMouse {
        /// If true, starts already in 4-byte wheel mode (ID `0x03`), as after a warm reset.
        start_in_wheel_mode: bool,
    },
    Synaptics(SynapticsConfig),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PendingAuxArg {
    SetSampleRate,
    SetResolution,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reporting {
    Disabled,
    Enabled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AuxMode {
    /// Standard 3-byte or IntelliMouse 4-byte relative packets.
    Relative,
    /// Synaptics 6-byte NEWABS absolute packets with optional TrackPoint pass-through.
    SynapticsAbsolute { passthrough: Reporting },
}

/// Emulated PS/2 AUX device state machine.
pub struct AuxDevice {
    kind: AuxDeviceKind,
    faults: AuxFaults,
    reporting: Reporting,
    mode: AuxMode,
    sample_rate: u8,
    resolution: u8,
    device_id: u8,
    pending_arg: Option<PendingAuxArg>,
    /// Last 3 sample rates written via `0xF3` for IntelliMouse knock detection.
    rate_history: [u8; 3],
    /// Synaptics sliced-command accumulator (4x `SET_RESOLUTION` pairs).
    sliced_byte: u8,
    sliced_nibbles: u8,
    /// Synaptics mode byte committed via `SET_SAMPLE_RATE(0x14)`.
    syn_mode: u8,
    /// Counters for verification.
    pub packets_emitted: u64,
    pub pt_packets_emitted: u64,
    pub commands_received: u64,
    pub resends_sent: u64,
    /// Staged packet bytes waiting to be delivered by the i8042 controller.
    pending_packets: VecDeque<u8>,
}

impl AuxDevice {
    pub fn new(kind: AuxDeviceKind, faults: AuxFaults) -> Self {
        let device_id = match kind {
            AuxDeviceKind::IntelliMouse {
                start_in_wheel_mode: true,
            } => 0x03,
            _ => 0x00,
        };
        Self {
            kind,
            faults,
            reporting: Reporting::Disabled,
            mode: AuxMode::Relative,
            sample_rate: 100,
            resolution: 2,
            device_id,
            pending_arg: None,
            rate_history: [0; 3],
            sliced_byte: 0,
            sliced_nibbles: 0,
            syn_mode: 0,
            packets_emitted: 0,
            pt_packets_emitted: 0,
            commands_received: 0,
            resends_sent: 0,
            pending_packets: VecDeque::new(),
        }
    }

    pub fn is_present(&self) -> bool {
        !matches!(self.kind, AuxDeviceKind::None)
    }

    pub fn reporting_enabled(&self) -> bool {
        self.reporting == Reporting::Enabled
    }

    pub fn is_synaptics_absolute(&self) -> bool {
        matches!(self.mode, AuxMode::SynapticsAbsolute { .. })
    }

    pub fn is_passthrough_enabled(&self) -> bool {
        matches!(
            self.mode,
            AuxMode::SynapticsAbsolute {
                passthrough: Reporting::Enabled
            }
        )
    }

    pub fn device_id(&self) -> u8 {
        self.device_id
    }

    pub fn synaptics_mode(&self) -> u8 {
        self.syn_mode
    }

    pub fn reset(&mut self) {
        self.reporting = Reporting::Disabled;
        self.mode = AuxMode::Relative;
        self.sample_rate = 100;
        self.resolution = 2;
        self.device_id = match self.kind {
            AuxDeviceKind::IntelliMouse {
                start_in_wheel_mode: true,
            } => 0x03,
            _ => 0x00,
        };
        self.pending_arg = None;
        self.rate_history = [0; 3];
        self.sliced_byte = 0;
        self.sliced_nibbles = 0;
        self.syn_mode = 0;
        self.pending_packets.clear();
    }

    /// Processes a byte written to the AUX port via i8042 command `0xD4`.
    /// Returns the immediate reply bytes to enqueue with `AUX_DATA` set.
    pub fn handle_byte(&mut self, byte: u8) -> Vec<u8> {
        if !self.is_present() || self.faults.silent {
            return Vec::new();
        }
        self.commands_received += 1;

        if self.faults.resend_count > 0 {
            self.faults.resend_count -= 1;
            self.resends_sent += 1;
            return vec![0xfe];
        }

        if let Some(arg_kind) = self.pending_arg.take() {
            return self.handle_arg(arg_kind, byte);
        }

        match byte {
            0xff => {
                // Reset: ACK + BAT (0xAA) + ID (0x00)
                self.reporting = Reporting::Disabled;
                self.mode = AuxMode::Relative;
                self.sample_rate = 100;
                self.resolution = 2;
                self.device_id = 0x00;
                self.rate_history = [0; 3];
                self.sliced_byte = 0;
                self.sliced_nibbles = 0;
                self.syn_mode = 0;
                vec![0xfa, 0xaa, 0x00]
            }
            0xf6 => {
                // Set Defaults: resets sample rate, resolution, and reporting;
                // preserves device ID (only 0xFF Reset resets protocol/ID to 0x00).
                self.sample_rate = 100;
                self.resolution = 2;
                self.rate_history = [0; 3];
                self.reporting = Reporting::Disabled;
                self.sliced_nibbles = 0;
                vec![0xfa]
            }
            0xf5 => {
                // Disable Data Reporting
                self.reporting = Reporting::Disabled;
                self.sliced_nibbles = 0;
                vec![0xfa]
            }
            0xf4 => {
                // Enable Data Reporting
                self.reporting = Reporting::Enabled;
                self.sliced_nibbles = 0;
                vec![0xfa]
            }
            0xf3 => {
                // Set Sample Rate (1 arg)
                self.pending_arg = Some(PendingAuxArg::SetSampleRate);
                vec![0xfa]
            }
            0xf2 => {
                // Get Device ID
                self.sliced_nibbles = 0;
                let mut out = Vec::with_capacity(3);
                if let Some(spurious) = self.faults.spurious_byte_on_id.take() {
                    out.push(spurious);
                }
                out.push(0xfa);
                out.push(self.device_id);
                out
            }
            0xe8 => {
                // Set Resolution (1 arg -- also Synaptics sliced command)
                self.pending_arg = Some(PendingAuxArg::SetResolution);
                vec![0xfa]
            }
            0xe9 => {
                // Status Request (also Synaptics query commit)
                let reply = self.handle_status_request();
                self.sliced_nibbles = 0;
                reply
            }
            0xe6 | 0xe7 | 0xea | 0xf0 => {
                // Scaling / Stream / Remote mode
                self.sliced_nibbles = 0;
                vec![0xfa]
            }
            _ => vec![0xfa],
        }
    }

    fn handle_arg(&mut self, kind: PendingAuxArg, arg: u8) -> Vec<u8> {
        match kind {
            PendingAuxArg::SetResolution => {
                self.resolution = arg & 0x03;
                if matches!(self.kind, AuxDeviceKind::Synaptics(_)) {
                    self.sliced_byte = (self.sliced_byte << 2) | (arg & 0x03);
                    self.sliced_nibbles = self.sliced_nibbles.saturating_add(1).min(4);
                }
                vec![0xfa]
            }
            PendingAuxArg::SetSampleRate => {
                self.sample_rate = arg;
                self.rate_history = [self.rate_history[1], self.rate_history[2], arg];

                if matches!(self.kind, AuxDeviceKind::IntelliMouse { .. })
                    && self.rate_history == [200, 100, 80]
                {
                    self.device_id = 0x03;
                }

                if let AuxDeviceKind::Synaptics(cfg) = &self.kind
                    && self.sliced_nibbles == 4
                {
                    match arg {
                        0x14 => {
                            // SYN_MODE_COMMIT_RATE
                            self.syn_mode = self.sliced_byte;
                            if (self.syn_mode & 0x80) != 0 {
                                let passthrough = match self.mode {
                                    AuxMode::SynapticsAbsolute { passthrough } => passthrough,
                                    AuxMode::Relative => Reporting::Disabled,
                                };
                                self.mode = AuxMode::SynapticsAbsolute { passthrough };
                            } else {
                                self.mode = AuxMode::Relative;
                            }
                        }
                        0xc8 if cfg.has_passthrough => {
                            // SYN_PT_COMMIT_RATE: forward sliced_byte to TrackPoint
                            if let AuxMode::SynapticsAbsolute { passthrough } = &mut self.mode {
                                if self.sliced_byte == 0xf4 {
                                    *passthrough = Reporting::Enabled;
                                } else if self.sliced_byte == 0xf5 {
                                    *passthrough = Reporting::Disabled;
                                }
                            }
                        }
                        _ => {}
                    }
                    self.sliced_nibbles = 0;
                }
                vec![0xfa]
            }
        }
    }

    fn handle_status_request(&self) -> Vec<u8> {
        if let AuxDeviceKind::Synaptics(cfg) = &self.kind
            && self.sliced_nibbles == 4
        {
            match self.sliced_byte {
                0x00 => {
                    // SYN_QUE_IDENTIFY: [minor, 0x47, 0x40 | major]
                    return vec![0xfa, cfg.minor, 0x47, 0x40 | (cfg.major & 0x0f)];
                }
                0x02 => {
                    // SYN_QUE_CAPABILITIES:
                    // cap[0]: bit 7 = extended, bits 6..4 = ext_cap_requests
                    // cap[1]: model sub-id (0x00)
                    // cap[2]: bit 7 = pass-through (SYN_CAP_PASS_THROUGH = BIT(7))
                    let cap0 = 0x80 | ((cfg.ext_cap_requests & 0x07) << 4);
                    let cap2 = if cfg.has_passthrough { 0x80 } else { 0x00 };
                    return vec![0xfa, cap0, 0x00, cap2];
                }
                0x0c => {
                    // SYN_QUE_EXT_CAPAB_0C: ext[0] bit 4 = ClickPad
                    let ext0 = if cfg.clickpad { 0x10 } else { 0x00 };
                    return vec![0xfa, ext0, 0x00, 0x00];
                }
                _ => {
                    return vec![0xfa, 0x00, 0x00, 0x00];
                }
            }
        }
        let status = if self.reporting == Reporting::Enabled {
            0x20
        } else {
            0x00
        };
        vec![0xfa, status, self.resolution, self.sample_rate]
    }

    /// Encodes and queues a standard 3-byte (or IntelliMouse 4-byte) relative mouse packet.
    /// `buttons`: bit 0 = left, bit 1 = right, bit 2 = middle.
    /// `dx`, `dy`: PS/2 relative deltas (Y-up). `dz`: wheel delta (8-bit signed, IntelliMouse only).
    pub fn push_relative_packet(&mut self, buttons: u8, dx: i16, dy: i16, dz: i8) {
        if self.reporting != Reporting::Enabled {
            return;
        }
        let mut b0 = 0x08 | (buttons & 0x07);
        if dx < 0 {
            b0 |= 0x10;
        }
        if dy < 0 {
            b0 |= 0x20;
        }
        let b1 = (dx as i8) as u8;
        let b2 = (dy as i8) as u8;
        self.pending_packets.push_back(b0);
        self.pending_packets.push_back(b1);
        self.pending_packets.push_back(b2);
        if self.device_id == 0x03 {
            self.pending_packets.push_back(dz as u8);
        }
        self.packets_emitted += 1;
    }

    /// Encodes and queues a 6-byte Synaptics NEWABS touchpad packet.
    ///
    /// - `x`, `y`: 12-bit (0..=4095) or 13-bit (0..=8191) absolute coordinates.
    /// - `z`: finger pressure (0..=255; >30 indicates contact).
    /// - `left`, `right`, `middle_or_clickpad`: button states.
    pub fn push_synaptics_abs(
        &mut self,
        x: u16,
        y: u16,
        z: u8,
        left: bool,
        right: bool,
        middle_or_clickpad: bool,
    ) {
        if self.reporting != Reporting::Enabled
            || !matches!(self.mode, AuxMode::SynapticsAbsolute { .. })
        {
            return;
        }
        let mut b0 = 0x80u8;
        let mut b3 = 0xc0u8;
        if left {
            b0 |= 0x01;
            b3 |= 0x01;
        }
        if right {
            b0 |= 0x02;
            b3 |= 0x02;
        }
        if middle_or_clickpad {
            // Synaptics encodes middle / ClickPad button as (b0 ^ b3) & 1 == 1.
            b3 ^= 0x01;
        }
        if (x & 0x1000) != 0 {
            b3 |= 0x10;
        }
        if (y & 0x1000) != 0 {
            b3 |= 0x20;
        }
        let b1 = (((y >> 8) as u8 & 0x0f) << 4) | ((x >> 8) as u8 & 0x0f);
        let b2 = z;
        let b4 = (x & 0xff) as u8;
        let b5 = (y & 0xff) as u8;
        for b in [b0, b1, b2, b3, b4, b5] {
            self.pending_packets.push_back(b);
        }
        self.packets_emitted += 1;
    }

    /// Encodes and queues a 6-byte Synaptics pass-through (TrackPoint) packet.
    pub fn push_synaptics_passthrough(&mut self, buttons: u8, dx: i16, dy: i16) {
        if self.reporting != Reporting::Enabled
            || !matches!(
                self.mode,
                AuxMode::SynapticsAbsolute {
                    passthrough: Reporting::Enabled
                }
            )
        {
            return;
        }
        let mut tp0 = 0x08 | (buttons & 0x07);
        if dx < 0 {
            tp0 |= 0x10;
        }
        if dy < 0 {
            tp0 |= 0x20;
        }
        let tp1 = (dx as i8) as u8;
        let tp2 = (dy as i8) as u8;
        // Linux synaptics_is_pt_packet(): (buf[0] & 0xFC) == 0x84 && (buf[3] & 0xCC) == 0xC4
        for b in [0x84, tp0, 0x00, 0xc4, tp1, tp2] {
            self.pending_packets.push_back(b);
        }
        self.packets_emitted += 1;
        self.pt_packets_emitted += 1;
    }

    pub fn take_pending_bytes(&mut self) -> Vec<u8> {
        self.pending_packets.drain(..).collect()
    }
}
