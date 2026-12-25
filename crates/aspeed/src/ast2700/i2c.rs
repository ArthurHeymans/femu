//! The 16 I2C controllers (`0x14c0_f000`), driven in packet mode: one command
//! carries the address and up to a buffer or a DMA block of data. Only the
//! controller side is modelled, not the target side. The registers differ too
//! much from those of the older chips to share [`crate::i2c`].

use femu_bus::{Device, Line, Width};
use femu_i2c::I2cBus;

pub const BUSES: usize = 16;

mod reg {
    pub const TIMING: usize = 1;
    pub const LINES: usize = 0x08 / 4;
    pub const IRQ_ENABLE: usize = 0x10 / 4;
    pub const IRQ_STATUS: usize = 0x14 / 4;
    pub const COMMAND: usize = 0x18 / 4;
    pub const LENGTH: usize = 0x1c / 4;
    pub const TX_DMA: usize = 0x30 / 4;
    pub const RX_DMA: usize = 0x34 / 4;
    pub const DONE_LENGTH: usize = 0x48 / 4;
    pub const TX_DMA_HIGH: usize = 0x60 / 4;
    pub const RX_DMA_HIGH: usize = 0x64 / 4;
    pub const LAST_BYTE: usize = 0x84 / 4;
    pub const MODE: usize = 0x94 / 4;
}

/// Bit of [`reg::MODE`]: DMA goes to memory, instead of to the buffer.
const DMA_TO_MEMORY: u32 = 1 << 2;
/// The buffer of a controller, after its registers.
const BUFFER: std::ops::Range<usize> = 0xc0..0x100;

mod command {
    pub const START: u32 = 1 << 0;
    pub const TX: u32 = 1 << 1;
    pub const RX: u32 = 1 << 3;
    pub const STOP: u32 = 1 << 5;
    pub const TX_DMA: u32 = 1 << 8;
    pub const RX_DMA: u32 = 1 << 9;
    pub const PACKET: u32 = 1 << 16;
}

mod event {
    pub const TX_ACK: u32 = 1 << 0;
    pub const TX_NAK: u32 = 1 << 1;
    pub const RX_DONE: u32 = 1 << 2;
    pub const STOPPED: u32 = 1 << 4;
    pub const PACKET_DONE: u32 = 1 << 16;
    pub const PACKET_ERROR: u32 = 1 << 17;
}

/// The clock and data lines are high.
const LINES_IDLE: u32 = 1 << 18 | 1 << 17;

struct Controller {
    regs: [u32; BUFFER.start / 4],
    buffer: [u8; BUFFER.end - BUFFER.start],
    irq: Line,
    /// What the board has on the bus.
    parts: I2cBus,
    /// The part that a transfer is open to.
    active: Option<u8>,
    queued: bool,
}

/// How DMA reaches memory: the bytes at a bus address.
pub trait Memory {
    fn bytes(&mut self, addr: u64, len: usize) -> Option<&mut [u8]>;
}

impl Controller {
    fn word(&self, register: usize) -> u32 {
        match self.regs.get(register) {
            Some(value) => *value,
            None => u32::from_le_bytes(self.buffer.as_chunks().0[register - self.regs.len()]),
        }
    }

    fn set_word(&mut self, register: usize, value: u32) {
        let after = register.checked_sub(self.regs.len());
        match after {
            None => self.regs[register] = value,
            Some(n) => self.buffer.as_chunks_mut().0[n] = value.to_le_bytes(),
        }
    }

    /// Where DMA goes: to memory, or to the buffer, which it addresses from 0.
    fn block<'a>(
        &'a mut self,
        [low, high]: [usize; 2],
        len: usize,
        memory: &'a mut impl Memory,
    ) -> Option<&'a mut [u8]> {
        let addr = u64::from(self.regs[high]) << 32 | u64::from(self.regs[low]);
        if self.regs[reg::MODE] & DMA_TO_MEMORY != 0 {
            return memory.bytes(addr, len);
        }
        let start = usize::try_from(addr).ok()?;
        self.buffer.get_mut(start..start.checked_add(len)?)
    }

    fn outgoing(&mut self, command: u32, memory: &mut impl Memory) -> Option<Vec<u8>> {
        if command & command::TX == 0 {
            return Some(Vec::new());
        }
        if command & command::TX_DMA == 0 {
            return Some(vec![self.regs[reg::LINES] as u8]);
        }
        let len = (self.regs[reg::LENGTH] & 0xfff) as usize + 1;
        let block = self.block([reg::TX_DMA, reg::TX_DMA_HIGH], len, memory)?;
        Some(block.to_vec())
    }

    fn incoming(&mut self, command: u32, data: &[u8], memory: &mut impl Memory) -> Option<()> {
        let last = u32::from(data.last().copied().unwrap_or(0));
        self.regs[reg::LAST_BYTE] = last;
        if command & command::RX_DMA != 0 {
            self.block([reg::RX_DMA, reg::RX_DMA_HIGH], data.len(), memory)?
                .copy_from_slice(data);
        } else {
            self.regs[reg::LINES] = self.regs[reg::LINES] & !0xff00 | last << 8;
        }
        Some(())
    }

    /// Runs a packet. Returns its events, or `None` if nobody acknowledged.
    fn packet(&mut self, command: u32, memory: &mut impl Memory) -> Option<u32> {
        let mut events = 0;
        let receive = command & command::RX != 0;
        if command & command::START != 0 {
            let address = (command >> 24 & 0x7f) as u8;
            self.parts.start(address, receive, 0).ok()?;
            self.active = Some(address);
        }
        let address = self.active?;
        let data = self.outgoing(command, memory)?;
        for &byte in &data {
            self.parts.write_byte(address, byte, 0).ok()?;
        }
        if !data.is_empty() {
            events |= event::TX_ACK;
        }
        let mut received = 0;
        if receive {
            received = if command & command::RX_DMA != 0 {
                (self.regs[reg::LENGTH] >> 16 & 0xfff) as usize + 1
            } else {
                1
            };
            let data: Vec<u8> = (0..received)
                .map(|_| {
                    self.parts
                        .read_byte(address, 0)
                        .map_or(0xff, |(byte, _)| byte)
                })
                .collect();
            self.incoming(command, &data, memory)?;
            events |= event::RX_DONE;
        }
        self.regs[reg::DONE_LENGTH] = data.len() as u32 | (received as u32) << 16;
        Some(events)
    }

    fn service(&mut self, memory: &mut impl Memory) {
        if !std::mem::take(&mut self.queued) {
            return;
        }
        let command = self.regs[reg::COMMAND];
        let result = self.packet(command, memory);
        let mut events = result.unwrap_or(event::PACKET_ERROR | event::TX_NAK);
        if command & command::STOP != 0 || result.is_none() {
            self.parts.stop(self.active.take().unwrap_or(0), 0);
            events |= event::STOPPED;
        }
        self.regs[reg::IRQ_STATUS] |= events | event::PACKET_DONE;
        self.regs[reg::COMMAND] &= !0xffff;
        self.update();
    }

    fn update(&self) {
        let pending = self.regs[reg::IRQ_STATUS] & self.regs[reg::IRQ_ENABLE];
        // Packet events come with their details whether those are enabled or
        // not.
        self.irq.set(pending != 0);
    }
}

pub struct I2c {
    global: [u32; 0x100 / 4],
    controllers: Vec<Controller>,
}

impl I2c {
    pub const SIZE: u64 = 0x100 * (1 + BUSES as u64);

    pub fn new(irqs: impl IntoIterator<Item = Line>) -> Self {
        let controller = |irq| Controller {
            regs: [0; BUFFER.start / 4],
            buffer: [0; BUFFER.end - BUFFER.start],
            irq,
            parts: I2cBus::new(),
            active: None,
            queued: false,
        };
        Self {
            global: [0; 0x100 / 4],
            controllers: irqs.into_iter().map(controller).collect(),
        }
    }

    /// The wires of `bus`, to attach the board's parts to.
    pub fn bus(&mut self, bus: usize) -> Option<&mut I2cBus> {
        self.controllers.get_mut(bus).map(|c| &mut c.parts)
    }

    /// Runs the packets that software started.
    pub fn service(&mut self, memory: &mut impl Memory) {
        for controller in &mut self.controllers {
            controller.service(memory);
        }
    }
}

impl Device for I2c {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let register = (offset % 0x100 / 4) as usize;
        let word = match (offset / 0x100).checked_sub(1) {
            None => self.global[register],
            Some(n) => match self.controllers.get(n as usize) {
                Some(controller) if register == reg::LINES => {
                    controller.regs[register] | LINES_IDLE
                }
                Some(controller) => controller.word(register),
                None => 0,
            },
        };
        u64::from(word) >> (8 * (offset & 3)) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let register = (offset % 0x100 / 4) as usize;
        let shift = 8 * (offset & 3);
        let mask = (width.mask() << shift) as u32;
        let value = (value << shift) as u32;
        let merge = |old: u32| old & !mask | value & mask;
        let Some(n) = (offset / 0x100).checked_sub(1) else {
            self.global[register] = merge(self.global[register]);
            return;
        };
        let Some(controller) = self.controllers.get_mut(n as usize) else {
            return;
        };
        match register {
            reg::IRQ_STATUS => controller.regs[register] &= !value,
            reg::DONE_LENGTH | reg::LAST_BYTE => {}
            reg::COMMAND => {
                controller.regs[register] = value;
                controller.queued = value & command::PACKET != 0
                    && value & (command::START | command::TX | command::RX | command::STOP) != 0;
            }
            _ => controller.set_word(register, merge(controller.word(register))),
        }
        controller.update();
    }

    fn storage_only(&self, offset: u64) -> bool {
        offset < 0x100 || offset as usize % 0x100 / 4 == reg::TIMING
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match (offset / 0x100).checked_sub(1) {
            None => format!("i2c.global+{offset:#04x}"),
            Some(n) => format!("i2c{n}+{:#04x}", offset % 0x100),
        })
    }

    fn reset(&mut self) {
        self.global = [0; 0x100 / 4];
        for controller in &mut self.controllers {
            controller
                .parts
                .stop(controller.active.take().unwrap_or(0), 0);
            controller.regs = [0; BUFFER.start / 4];
            controller.buffer.fill(0);
            controller.queued = false;
            controller.update();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::rc::Rc;

    use femu_i2c::server::{RegisterSlave, Tmp75};

    use super::*;

    struct NoMemory;

    impl Memory for NoMemory {
        fn bytes(&mut self, _: u64, _: usize) -> Option<&mut [u8]> {
            None
        }
    }

    /// What ASPEED's drivers do by default, for the read of a sensor.
    #[test]
    fn a_read_goes_through_the_buffer() {
        let mut i2c = I2c::new([Line::new()]);
        let sensor = Tmp75::new(Rc::new(Cell::new(25_500)));
        let sensor = RegisterSlave::new(0x48, sensor);
        i2c.bus(0).unwrap().attach(Box::new(sensor));
        let packet = command::PACKET | 0x48 << 24 | command::START;
        let steps = [
            // The register number, from the start of the buffer
            (0xc0, 0),
            (0x1c, 0),
            (0x18, packet | command::TX | command::TX_DMA),
            // Two bytes to 0x10 in it
            (0x34, 0x10),
            (0x1c, 1 << 16),
            (0x18, packet | command::RX | command::RX_DMA | command::STOP),
        ];
        for (offset, value) in steps {
            i2c.write(0x100 + offset, Width::B4, value.into());
            i2c.service(&mut NoMemory);
        }
        let events = i2c.read(0x114, Width::B4) as u32;
        assert_eq!(events & (event::PACKET_ERROR | event::TX_NAK), 0);
        assert_eq!(i2c.read(0x1d0, Width::B2), 0x8019);
    }
}
