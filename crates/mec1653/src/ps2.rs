//! PS/2 port 0 (DS00001592B Ch. 37) and the ClickPad on PS2_0A (NM-B501
//! sheets 55, 59). Bytes move whole: the model has no clock or data lines,
//! so it raises no parity, framing or bit time-out errors, and accepts only
//! the standard framing.

use std::collections::VecDeque;

use femu_bus::Reg;
use tock_registers::register_bitfields;

const DATA: u32 = 0xf08800;
const CONTROL: u32 = 0xf08804;
const STATUS: u32 = 0xf08808;
/// PS2_ACT_0 (Table 17-53).
const GIRQ19_ACTIVITY: u32 = 1 << 13;
/// Eleven bits at 12.5 kHz, inside the 10 to 16.7 kHz a device may clock.
const BYTE_NS: u64 = 880_000;
/// A device that does not clock a byte out of the host (§37.10.4).
const START_TIMEOUT_NS: u64 = 25_000_000;

register_bitfields![u8,
    CTRL [
        TRANSMIT OFFSET(0) NUMBITS(1) [],
        ENABLE OFFSET(1) NUMBITS(1) [],
        PARITY OFFSET(2) NUMBITS(2) [],
        STOP OFFSET(4) NUMBITS(2) [],
    ],
    STAT [
        RDATA_RDY OFFSET(0) NUMBITS(1) [],
        REC_TIMEOUT OFFSET(1) NUMBITS(1) [],
        PE OFFSET(2) NUMBITS(1) [],
        FE OFFSET(3) NUMBITS(1) [],
        XMIT_IDLE OFFSET(4) NUMBITS(1) [],
        XMIT_TIMEOUT OFFSET(5) NUMBITS(1) [],
        RX_BUSY OFFSET(6) NUMBITS(1) [],
        XMIT_START_TIMEOUT OFFSET(7) NUMBITS(1) [],
    ],
];

/// What is plugged into the port.
pub trait Ps2Device {
    /// A byte from the host and the device's answer.
    fn command(&mut self, byte: u8) -> Vec<u8>;
    /// Unsolicited bytes, such as movement packets.
    fn poll(&mut self) -> Vec<u8>;
}

#[derive(Clone, Copy, Debug)]
enum Line {
    Idle,
    /// A byte from the EC; `None` with no device to clock it.
    Sending(Option<u8>, u64),
    Receiving(u8, u64),
}

pub(crate) struct Ps2 {
    control: Reg<u8, CTRL::Register>,
    /// Sticky error bits; the rest of the status follows the line.
    errors: Reg<u8, STAT::Register>,
    received: Option<u8>,
    line: Line,
    /// Bytes the device holds until the EC lets it clock them out.
    queued: VecDeque<u8>,
    device: Option<Box<dyn Ps2Device>>,
    /// The port is routed to the connector.
    muxed: bool,
    irq: bool,
}

impl Default for Ps2 {
    fn default() -> Self {
        Self {
            control: Reg::new(0),
            errors: Reg::new(0),
            received: None,
            line: Line::Idle,
            queued: VecDeque::new(),
            device: None,
            muxed: false,
            irq: false,
        }
    }
}

impl Ps2 {
    /// A reset of the EC; the device keeps its state and its power.
    pub fn warm_reset(&mut self) {
        *self = Self {
            queued: std::mem::take(&mut self.queued),
            device: self.device.take(),
            ..Self::default()
        };
    }

    pub fn attach(&mut self, device: Box<dyn Ps2Device>) {
        self.device = Some(device);
    }

    pub fn set_mux(&mut self, muxed: bool) {
        self.muxed = muxed;
        if muxed {
            return;
        }
        match self.line {
            Line::Receiving(byte, _) => {
                self.queued.push_front(byte);
                self.line = Line::Idle;
            }
            // The device's clock is gone: the byte times out.
            Line::Sending(Some(_), until) => {
                self.line = Line::Sending(None, until - BYTE_NS + START_TIMEOUT_NS);
            }
            _ => {}
        }
    }

    pub fn take_irqs(&mut self) -> u32 {
        if std::mem::take(&mut self.irq) {
            GIRQ19_ACTIVITY
        } else {
            0
        }
    }

    fn receiving(&self) -> bool {
        self.control.is_set(CTRL::ENABLE) && !self.control.is_set(CTRL::TRANSMIT)
    }

    fn status(&self) -> u8 {
        self.errors.get()
            | (STAT::RDATA_RDY.val(self.received.is_some().into())
                + STAT::XMIT_IDLE.val((!matches!(self.line, Line::Sending(..))).into())
                + STAT::RX_BUSY.val(matches!(self.line, Line::Receiving(..)).into()))
            .value
    }

    pub fn tick(&mut self, now: u64) {
        match self.line {
            Line::Sending(byte, until) if now >= until => {
                match byte.zip(self.device.as_mut()) {
                    Some((byte, device)) => self.queued.extend(device.command(byte)),
                    None => self
                        .errors
                        .modify(STAT::XMIT_TIMEOUT::SET + STAT::XMIT_START_TIMEOUT::SET),
                }
                self.control.modify(CTRL::TRANSMIT::CLEAR);
                self.line = Line::Idle;
                self.irq = true;
            }
            Line::Receiving(byte, until) if now >= until => {
                self.received = Some(byte);
                self.line = Line::Idle;
                self.irq = true;
            }
            // CLK is held low until the EC reads the last byte (§37.10.2).
            Line::Idle if self.muxed && self.receiving() && self.received.is_none() => {
                if self.queued.is_empty()
                    && let Some(device) = &mut self.device
                {
                    self.queued.extend(device.poll());
                }
                if let Some(byte) = self.queued.pop_front() {
                    self.line = Line::Receiving(byte, now + BYTE_NS);
                }
            }
            _ => {}
        }
    }

    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        if size != 1 {
            return None;
        }
        let value = match addr {
            DATA => self.received.take().unwrap_or(0xff),
            CONTROL => self.control.get(),
            STATUS => {
                let status = self.status();
                self.errors.modify(STAT::REC_TIMEOUT::CLEAR);
                status
            }
            _ => return None,
        };
        Some(value.into())
    }

    pub fn write(&mut self, addr: u32, size: u8, value: u32, now: u64) -> bool {
        let (1, Ok(value)) = (size, u8::try_from(value)) else {
            return false;
        };
        match addr {
            // Ignored unless the channel is set up to transmit (§37.10.1).
            DATA => {
                let ready = self.control.is_set(CTRL::ENABLE)
                    && self.control.is_set(CTRL::TRANSMIT)
                    && self.received.is_none()
                    && matches!(self.line, Line::Idle);
                if ready {
                    self.line = match self.device {
                        Some(_) if self.muxed => Line::Sending(Some(value), now + BYTE_NS),
                        _ => Line::Sending(None, now + START_TIMEOUT_NS),
                    };
                }
            }
            CONTROL => {
                // Odd parity and a high stop bit, as the device sends them.
                if value & !3 != 0 {
                    return false;
                }
                self.control.set(value);
                match self.line {
                    // The device sends an interrupted byte again.
                    Line::Receiving(byte, _) if !self.receiving() => {
                        self.queued.push_front(byte);
                        self.line = Line::Idle;
                    }
                    Line::Sending(..) if value & 3 != 3 => {
                        self.line = Line::Idle;
                        self.irq = true;
                    }
                    _ => {}
                }
            }
            STATUS => {
                let left = self.errors.get() & !value;
                self.errors.set(left);
            }
            _ => return false,
        }
        true
    }
}
