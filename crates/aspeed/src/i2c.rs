//! ASPEED AST2500 14-bus I2C controller (`0x1e78_a000`, VIC IRQ 12).

use femu_bus::{Clock, Device, Line, Width};
use femu_i2c::I2cBus;
use femu_i2c::server::Eeprom16;

use crate::snapshot::{r32, w32};

const INTR_TX_ACK: u32 = 1 << 0;
const INTR_TX_NAK: u32 = 1 << 1;
const INTR_RX_DONE: u32 = 1 << 2;
const INTR_NORMAL_STOP: u32 = 1 << 4;
const INTR_ABNORMAL: u32 = 1 << 6;

const CMD_M_START: u32 = 1 << 0;
const CMD_M_TX: u32 = 1 << 1;
const CMD_M_RX: u32 = 1 << 3;
const CMD_M_STOP: u32 = 1 << 5;
const CMD_TX_DMA: u32 = 1 << 8;
const CMD_RX_DMA: u32 = 1 << 9;
/// Idle SDA/SCL lines high (bits 18:17 on AST2500 CMD_STS).
const CMD_IDLE_LINES: u32 = (1 << 17) | (1 << 18);

#[derive(Clone, Copy)]
struct DmaOp {
    is_rx: bool,
    stop: bool,
}

#[derive(Default)]
struct BusState {
    fun_ctrl: u32,
    ac_timing1: u32,
    ac_timing2: u32,
    intr_ctrl: u32,
    intr_sts: u32,
    cmd_sts: u32,
    byte_buf: u32,
    dma_addr: u32,
    dma_len: u32,
    pending_dma: Option<DmaOp>,
    in_flight: Option<InFlight>,
    /// What the board has on the bus.
    parts: I2cBus,
    /// The part that acknowledged the last START.
    active: Option<u8>,
}

impl BusState {
    fn start(&mut self, address: u8, is_read: bool) -> bool {
        let found = self.parts.start(address, is_read, 0).is_ok();
        self.active = found.then_some(address);
        found
    }

    /// Whether a part took the byte.
    fn send(&mut self, byte: u8) -> bool {
        self.active
            .is_some_and(|address| self.parts.write_byte(address, byte, 0).is_ok())
    }

    /// A byte from the active part. Nobody drives the bus without one.
    fn receive(&mut self) -> u8 {
        self.active
            .and_then(|address| self.parts.read_byte(address, 0).ok())
            .map_or(0xff, |(byte, _)| byte)
    }

    fn stop(&mut self) {
        // Switches act on a STOP after a transaction that nobody answered too.
        self.parts.stop(self.active.take().unwrap_or(0), 0);
    }
}

/// Nine bits at 100 kHz, the speed board device trees choose.
const BYTE_NS: u64 = 90_000;

/// A command whose bytes are still on the wire.
#[derive(Clone, Copy)]
struct InFlight {
    done_ns: u64,
    status: u32,
}

const AST2500_BUS_COUNT: usize = 14;
const MAX_BUS_COUNT: usize = 16;

/// Valid ASPEED I2C bus index (`0..14` on AST2500, `0..16` on AST2600).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct I2cBusId(u8);

impl I2cBusId {
    pub const fn get(self) -> usize {
        self.0 as usize
    }
}

impl TryFrom<usize> for I2cBusId {
    type Error = String;

    fn try_from(bus: usize) -> Result<Self, Self::Error> {
        if bus < MAX_BUS_COUNT {
            Ok(Self(bus as u8))
        } else {
            Err(format!(
                "I2C bus {bus} out of range (expected 0..{MAX_BUS_COUNT})"
            ))
        }
    }
}

/// Valid 7-bit I2C slave address (`0x00..0x80`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Addr7(u8);

impl Addr7 {
    pub const fn get(self) -> u8 {
        self.0
    }
}

impl TryFrom<u8> for Addr7 {
    type Error = String;

    fn try_from(addr: u8) -> Result<Self, Self::Error> {
        if addr < 0x80 {
            Ok(Self(addr))
        } else {
            Err(format!(
                "I2C address {addr:#x} is not a 7-bit address (expected < 0x80)"
            ))
        }
    }
}

pub struct AspeedI2c {
    buses: Vec<BusState>,
    shared_irq: Option<Line>,
    bus_irqs: Vec<Line>,
    /// The time bytes take on the wire is counted with this. Without it a
    /// command completes at once.
    clock: Option<Clock>,
    ast2600: bool,
    global_ctrl: u32,
    global_clk_div: u32,
}

impl AspeedI2c {
    /// AST2500 14-bus I2C controller with a single shared VIC IRQ.
    pub fn new(irq: Line) -> Self {
        Self {
            buses: (0..AST2500_BUS_COUNT)
                .map(|_| BusState::default())
                .collect(),
            shared_irq: Some(irq),
            bus_irqs: Vec::new(),
            clock: None,
            ast2600: false,
            global_ctrl: 0,
            global_clk_div: 0,
        }
    }

    /// AST2600 16-bus I2C controller (`0x080 + bus * 0x80`) with per-bus GIC IRQs.
    ///
    /// Linux asks for the next byte before it acknowledges the last one, so the
    /// next one must not be there already.
    pub fn new_ast2600(bus_irqs: [Line; 16], clock: Clock) -> Self {
        Self {
            buses: (0..MAX_BUS_COUNT).map(|_| BusState::default()).collect(),
            shared_irq: None,
            bus_irqs: bus_irqs.to_vec(),
            clock: Some(clock),
            ast2600: true,
            global_ctrl: 0,
            global_clk_div: 0,
        }
    }

    /// Attaches a 16-bit-addressed 24Cxx EEPROM at 7-bit `addr` on `bus`.
    pub fn attach_eeprom(&mut self, bus: I2cBusId, addr: Addr7, data: Vec<u8>) {
        self.bus(bus)
            .attach(Box::new(Eeprom16::new(addr.get(), data)));
    }

    /// The wires of `bus`, to attach the board's parts to.
    pub fn bus(&mut self, bus: I2cBusId) -> &mut I2cBus {
        &mut self.buses[bus.get()].parts
    }

    /// Services any queued AST2500 I2C DMA transfers against SDRAM.
    pub fn service_dma(&mut self, sdram_base: u32, sdram: &mut [u8]) {
        let mut any = false;
        for b in &mut self.buses {
            let Some(op) = b.pending_dma.take() else {
                continue;
            };
            any = true;
            let len = b.dma_len as usize;
            let Some(base) = b
                .dma_addr
                .checked_sub(sdram_base)
                .map(|off| off as usize)
                .filter(|&off| off.checked_add(len).is_some_and(|end| end <= sdram.len()))
            else {
                // Out-of-range DMA: raise abnormal status instead of silently dropping bytes.
                b.intr_sts |= INTR_ABNORMAL;
                if !op.is_rx {
                    b.intr_sts |= INTR_TX_NAK;
                }
                if op.stop {
                    b.stop();
                    b.intr_sts |= INTR_NORMAL_STOP;
                }
                continue;
            };
            let mut sts = 0u32;
            if op.is_rx {
                for slot in &mut sdram[base..base + len] {
                    *slot = b.receive();
                }
                b.dma_len = 0;
                sts |= INTR_RX_DONE;
            } else if sdram[base..base + len].iter().all(|&byte| b.send(byte)) && b.active.is_some()
            {
                b.dma_len = 0;
                sts |= INTR_TX_ACK;
            } else {
                sts |= INTR_TX_NAK;
            }
            if op.stop {
                b.stop();
                sts |= INTR_NORMAL_STOP;
            }
            b.intr_sts |= sts;
        }
        if any {
            self.update_irq();
        }
    }

    /// Completes the commands whose bytes are through by now.
    pub fn tick(&mut self) {
        let Some(now) = self.clock.as_ref().map(Clock::now) else {
            return;
        };
        let mut any = false;
        for bus in &mut self.buses {
            if let Some(done) = bus.in_flight.take_if(|command| command.done_ns <= now) {
                bus.intr_sts |= done.status;
                bus.cmd_sts = 0;
                any = true;
            }
        }
        if any {
            self.update_irq();
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let commands = self.buses.iter().filter_map(|bus| bus.in_flight);
        commands.map(|command| command.done_ns).min()
    }

    /// A command that is still on the wire is saved as completed.
    pub(crate) fn save_state(&self, out: &mut Vec<u8>) {
        for b in &self.buses {
            let done = b.in_flight.map_or(0, |command| command.status);
            let cmd_sts = if b.in_flight.is_some() { 0 } else { b.cmd_sts };
            for v in [
                b.fun_ctrl,
                b.ac_timing1,
                b.ac_timing2,
                b.intr_ctrl,
                b.intr_sts | done,
                cmd_sts,
                b.byte_buf,
                b.dma_addr,
                b.dma_len,
            ] {
                out.extend_from_slice(&v.to_le_bytes());
            }
        }
    }

    /// Drivers remember how they set up the parts and switches.
    pub(crate) fn save_parts(&self, out: &mut Vec<u8>) {
        for bus in &self.buses {
            let registers = bus.parts.registers();
            w32(out, registers.len() as u32);
            out.extend(registers);
        }
    }

    /// The board must have its parts attached already.
    pub(crate) fn load_parts(&mut self, data: &mut &[u8]) -> Result<(), String> {
        for bus in &mut self.buses {
            let len = r32(data)? as usize;
            let (registers, rest) = data
                .split_at_checked(len)
                .ok_or("snapshot ends in the I2C parts")?;
            bus.parts.restore(&mut registers.iter().copied());
            *data = rest;
        }
        Ok(())
    }

    pub(crate) fn load_state(&mut self, data: &mut &[u8]) -> Result<(), String> {
        let r32 = crate::snapshot::r32;
        for b in &mut self.buses {
            b.fun_ctrl = r32(data)?;
            b.ac_timing1 = r32(data)?;
            b.ac_timing2 = r32(data)?;
            b.intr_ctrl = r32(data)?;
            b.intr_sts = r32(data)?;
            b.cmd_sts = r32(data)?;
            b.byte_buf = r32(data)?;
            b.dma_addr = r32(data)?;
            b.dma_len = r32(data)?;
            b.pending_dma = None;
            b.in_flight = None;
            b.active = None;
        }
        self.update_irq();
        Ok(())
    }

    fn global_status(&self) -> u32 {
        let mut bits = 0u32;
        for (i, b) in self.buses.iter().enumerate() {
            if (b.intr_sts & b.intr_ctrl) != 0 {
                bits |= 1 << i;
            }
        }
        bits
    }

    fn update_irq(&self) {
        if let Some(irq) = &self.shared_irq {
            irq.set(self.global_status() != 0);
        }
        for (b, line) in self.buses.iter().zip(&self.bus_irqs) {
            line.set((b.intr_sts & b.intr_ctrl) != 0);
        }
    }

    fn decode_bus(&self, offset: u64) -> Option<(usize, u64)> {
        let off = offset & !3;
        if self.ast2600 {
            if (0x080..0x880).contains(&off) {
                let idx = ((off - 0x080) / 0x80) as usize;
                Some((idx, off & 0x7f))
            } else {
                None
            }
        } else if (0x040..0x200).contains(&off) {
            let idx = ((off - 0x040) / 0x40) as usize;
            Some((idx, off & 0x3f))
        } else if (0x300..0x4c0).contains(&off) {
            let idx = 7 + ((off - 0x300) / 0x40) as usize;
            Some((idx, off & 0x3f))
        } else {
            None
        }
    }
}

impl Device for AspeedI2c {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let off = offset & !3;
        if off == 0x00 {
            return u64::from(self.global_status());
        }
        if self.ast2600 {
            if off == 0x0c {
                return u64::from(self.global_ctrl);
            }
            if off == 0x10 {
                return u64::from(self.global_clk_div);
            }
        }
        let Some((idx, reg)) = self.decode_bus(off) else {
            return 0;
        };
        let b = &self.buses[idx];
        let v = match reg {
            0x00 => b.fun_ctrl,
            0x04 => b.ac_timing1,
            0x08 => b.ac_timing2,
            0x0c => b.intr_ctrl,
            0x10 => b.intr_sts,
            0x14 => b.cmd_sts | CMD_IDLE_LINES,
            0x20 => b.byte_buf,
            0x24 => b.dma_addr,
            0x28 => b.dma_len,
            _ => 0,
        };
        u64::from(v)
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let off = offset & !3;
        let v = value as u32;
        if self.ast2600 {
            if off == 0x0c {
                self.global_ctrl = v;
                return;
            }
            if off == 0x10 {
                self.global_clk_div = v;
                return;
            }
        }
        let Some((idx, reg)) = self.decode_bus(off) else {
            return;
        };
        let b = &mut self.buses[idx];
        match reg {
            0x00 => b.fun_ctrl = v,
            0x04 => b.ac_timing1 = v,
            0x08 => b.ac_timing2 = v,
            0x0c => b.intr_ctrl = v,
            0x10 => b.intr_sts &= !v, // W1C
            0x14 => {
                let mut sts = 0u32;
                let mut defer_stop = false;
                if v & CMD_M_START != 0 {
                    let tx = (b.byte_buf & 0xff) as u8;
                    let addr = tx >> 1;
                    let is_read = (tx & 1) != 0;
                    if b.start(addr, is_read) {
                        if (v & (CMD_TX_DMA | CMD_RX_DMA)) == 0 {
                            sts |= INTR_TX_ACK;
                            if is_read && (v & CMD_M_RX != 0) {
                                let rx = b.receive();
                                b.byte_buf = (b.byte_buf & !0xff00) | (u32::from(rx) << 8);
                                sts |= INTR_RX_DONE;
                            }
                        }
                    } else {
                        sts |= INTR_TX_NAK;
                    }
                }
                if v & CMD_TX_DMA != 0 {
                    b.pending_dma = Some(DmaOp {
                        is_rx: false,
                        stop: (v & CMD_M_STOP) != 0,
                    });
                    defer_stop = true;
                } else if v & CMD_RX_DMA != 0 {
                    b.pending_dma = Some(DmaOp {
                        is_rx: true,
                        stop: (v & CMD_M_STOP) != 0,
                    });
                    defer_stop = true;
                } else if (v & CMD_M_START == 0) && (v & CMD_M_TX != 0) {
                    let byte = (b.byte_buf & 0xff) as u8;
                    sts |= if b.send(byte) {
                        INTR_TX_ACK
                    } else {
                        INTR_TX_NAK
                    };
                } else if (v & CMD_M_START == 0) && (v & CMD_M_RX != 0) {
                    let rx = b.receive();
                    b.byte_buf = (b.byte_buf & !0xff00) | (u32::from(rx) << 8);
                    sts |= INTR_RX_DONE;
                }
                if !defer_stop && (v & CMD_M_STOP != 0) {
                    b.stop();
                    sts |= INTR_NORMAL_STOP;
                }
                if let Some(clock) = self.clock.as_ref().filter(|_| !defer_stop) {
                    // START sends the address.
                    let bytes = [CMD_M_START, CMD_M_RX].map(|bit| u64::from(v & bit != 0));
                    let bytes = bytes.iter().sum::<u64>().max(1);
                    b.in_flight = Some(InFlight {
                        done_ns: clock.now() + bytes * BYTE_NS,
                        status: sts,
                    });
                    b.cmd_sts = v & 0xff;
                } else {
                    b.intr_sts |= sts;
                    b.cmd_sts = 0;
                }
            }
            0x20 => b.byte_buf = (b.byte_buf & !0xff) | (v & 0xff),
            0x24 => b.dma_addr = v,
            0x28 => b.dma_len = v,
            _ => {}
        }
        self.update_irq();
    }

    fn name(&self, offset: u64) -> Option<String> {
        let off = offset & !3;
        if off == 0x00 {
            return Some("i2c_global_irq".into());
        }
        let (idx, reg) = self.decode_bus(off)?;
        let r = match reg {
            0x00 => "fun_ctrl",
            0x0c => "intr_ctrl",
            0x10 => "intr_sts",
            0x14 => "cmd_sts",
            0x20 => "byte_buf",
            _ => return Some(format!("i2c{idx}+{reg:#x}")),
        };
        Some(format!("i2c{idx}.{r}"))
    }

    fn reset(&mut self) {
        for b in &mut self.buses {
            b.stop();
            let parts = std::mem::take(&mut b.parts);
            *b = BusState {
                parts,
                ..BusState::default()
            };
        }
        self.update_irq();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The order in which `i2c-aspeed.c` of Linux reads more than one byte.
    #[test]
    fn a_byte_arrives_after_the_last_one_is_acknowledged() {
        let clock = Clock::new();
        let lines = std::array::from_fn(|_| Line::default());
        let mut i2c = AspeedI2c::new_ast2600(lines, clock.clone());
        let bus = I2cBusId::try_from(14).unwrap();
        i2c.attach_eeprom(bus, Addr7::try_from(0x50).unwrap(), vec![0x11, 0x22]);
        let at = 0x80 + 14 * 0x80;
        i2c.write(at + 0x20, Width::B4, 0xa1);
        let start = CMD_M_START | CMD_M_TX | CMD_M_RX;
        i2c.write(at + 0x14, Width::B4, start.into());
        assert_eq!(i2c.read(at + 0x10, Width::B4), 0);
        for (byte, next) in [(0x11, CMD_M_RX), (0x22, CMD_M_STOP)] {
            clock.advance(2 * BYTE_NS);
            i2c.tick();
            let status = i2c.read(at + 0x10, Width::B4) as u32;
            assert_ne!(status & INTR_RX_DONE, 0);
            assert_eq!(i2c.read(at + 0x20, Width::B4) >> 8, byte);
            i2c.write(at + 0x14, Width::B4, next.into());
            i2c.write(at + 0x10, Width::B4, status.into());
        }
    }

    #[test]
    fn dma_16bit_eeprom_read_on_bus7() {
        let irq = Line::new();
        let mut i2c = AspeedI2c::new(irq.clone());
        let mut eeprom = vec![0u8; 4096];
        let payload = [0x10u8, 0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87];
        eeprom[0x0010..0x0018].copy_from_slice(&payload);
        i2c.attach_eeprom(
            I2cBusId::try_from(7).unwrap(),
            Addr7::try_from(0x51).unwrap(),
            eeprom,
        );

        let base = 0x300u64; // bus 7
        i2c.write(base + 0x0c, Width::B4, 0x1f);

        let mut sdram = vec![0u8; 0x1000];
        // 2-byte big-endian offset 0x0010 at SDRAM +0x100
        sdram[0x100] = 0x00;
        sdram[0x101] = 0x10;

        // START + write addr 0x51
        i2c.write(base + 0x20, Width::B4, 0x51 << 1);
        i2c.write(base + 0x14, Width::B4, u64::from(CMD_M_START | CMD_M_TX));
        assert_eq!(
            i2c.read(base + 0x10, Width::B4) & u64::from(INTR_TX_ACK),
            u64::from(INTR_TX_ACK)
        );
        i2c.write(base + 0x10, Width::B4, u64::from(INTR_TX_ACK));

        // TX DMA 2 offset bytes
        i2c.write(base + 0x24, Width::B4, 0x8000_0100);
        i2c.write(base + 0x28, Width::B4, 2);
        i2c.write(base + 0x14, Width::B4, u64::from(CMD_TX_DMA | CMD_M_TX));
        i2c.service_dma(0x8000_0000, &mut sdram);
        assert_eq!(i2c.read(base + 0x28, Width::B4), 0);
        assert_eq!(
            i2c.read(base + 0x10, Width::B4) & u64::from(INTR_TX_ACK),
            u64::from(INTR_TX_ACK)
        );
        i2c.write(base + 0x10, Width::B4, u64::from(INTR_TX_ACK));

        // Repeated START + read addr 0x51
        i2c.write(base + 0x20, Width::B4, (0x51 << 1) | 1);
        i2c.write(base + 0x14, Width::B4, u64::from(CMD_M_START | CMD_M_TX));
        i2c.write(base + 0x10, Width::B4, u64::from(INTR_TX_ACK));

        // RX DMA 8 bytes + STOP into SDRAM +0x200
        i2c.write(base + 0x24, Width::B4, 0x8000_0200);
        i2c.write(base + 0x28, Width::B4, 8);
        i2c.write(base + 0x14, Width::B4, 0x238);
        i2c.service_dma(0x8000_0000, &mut sdram);

        assert_eq!(i2c.read(base + 0x28, Width::B4), 0);
        assert_eq!(&sdram[0x200..0x208], &payload);
        assert_eq!(i2c.read(0x00, Width::B4), 1 << 7);
    }
}
