//! ASPEED AST2500 14-bus I2C controller (`0x1e78_a000`, VIC IRQ 12) with optional
//! 16-bit-addressed 24Cxx EEPROM slaves (e.g. MJ11 board SKU EEPROM on `i2c-7 @ 0x51`).

use femu_bus::{Device, Line, Width};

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

/// 16-bit-addressed 24Cxx I2C EEPROM slave.
struct Eeprom24c {
    addr_7bit: u8,
    data: Vec<u8>,
    ptr: usize,
    addr_bytes: u8,
}

impl Eeprom24c {
    fn new(addr_7bit: u8, data: Vec<u8>) -> Self {
        Self {
            addr_7bit,
            data,
            ptr: 0,
            addr_bytes: 0,
        }
    }

    fn read_byte(&mut self) -> u8 {
        if self.data.is_empty() {
            return 0xff;
        }
        let b = self.data[self.ptr % self.data.len()];
        self.ptr = (self.ptr + 1) % self.data.len();
        b
    }

    fn write_byte(&mut self, b: u8) {
        if self.addr_bytes == 0 {
            self.ptr = (b as usize) << 8;
            self.addr_bytes = 1;
        } else if self.addr_bytes == 1 {
            self.ptr |= b as usize;
            self.addr_bytes = 2;
        } else if !self.data.is_empty() {
            let idx = self.ptr % self.data.len();
            self.data[idx] = b;
            self.ptr = (self.ptr + 1) % self.data.len();
        }
    }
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
    eeprom: Option<Eeprom24c>,
    active_eeprom: bool,
}

const BUS_COUNT: usize = 14;

/// Valid AST2500 I2C bus index (`0..14`).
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
        if bus < BUS_COUNT {
            Ok(Self(bus as u8))
        } else {
            Err(format!(
                "I2C bus {bus} out of range (expected 0..{BUS_COUNT})"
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
    buses: [BusState; BUS_COUNT],
    irq: Line,
}

impl AspeedI2c {
    pub fn new(irq: Line) -> Self {
        Self {
            buses: std::array::from_fn(|_| BusState::default()),
            irq,
        }
    }

    /// Attaches a 16-bit-addressed 24Cxx EEPROM at 7-bit `addr` on `bus`.
    pub fn attach_eeprom(&mut self, bus: I2cBusId, addr: Addr7, data: Vec<u8>) {
        self.buses[bus.get()].eeprom = Some(Eeprom24c::new(addr.get(), data));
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
                    b.active_eeprom = false;
                    b.intr_sts |= INTR_NORMAL_STOP;
                }
                continue;
            };
            let mut sts = 0u32;
            if op.is_rx {
                for slot in &mut sdram[base..base + len] {
                    *slot = if b.active_eeprom
                        && let Some(ee) = &mut b.eeprom
                    {
                        ee.read_byte()
                    } else {
                        0xff
                    };
                }
                b.dma_len = 0;
                sts |= INTR_RX_DONE;
            } else if b.active_eeprom
                && let Some(ee) = &mut b.eeprom
            {
                for &byte in &sdram[base..base + len] {
                    ee.write_byte(byte);
                }
                b.dma_len = 0;
                sts |= INTR_TX_ACK;
            } else {
                sts |= INTR_TX_NAK;
            }
            if op.stop {
                b.active_eeprom = false;
                sts |= INTR_NORMAL_STOP;
            }
            b.intr_sts |= sts;
        }
        if any {
            self.update_irq();
        }
    }

    pub(crate) fn save_state(&self, out: &mut Vec<u8>) {
        for b in &self.buses {
            for v in [
                b.fun_ctrl,
                b.ac_timing1,
                b.ac_timing2,
                b.intr_ctrl,
                b.intr_sts,
                b.cmd_sts,
                b.byte_buf,
                b.dma_addr,
                b.dma_len,
            ] {
                out.extend_from_slice(&v.to_le_bytes());
            }
        }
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
            b.active_eeprom = false;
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
        self.irq.set(self.global_status() != 0);
    }

    fn decode_bus(offset: u64) -> Option<(usize, u64)> {
        let off = offset & !3;
        if (0x040..0x200).contains(&off) {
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
        let Some((idx, reg)) = Self::decode_bus(off) else {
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
        let Some((idx, reg)) = Self::decode_bus(off) else {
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
                    if let Some(ee) = &mut b.eeprom
                        && ee.addr_7bit == addr
                    {
                        b.active_eeprom = true;
                        if !is_read {
                            ee.addr_bytes = 0;
                        }
                        if (v & (CMD_TX_DMA | CMD_RX_DMA)) == 0 {
                            sts |= INTR_TX_ACK;
                            if is_read && (v & CMD_M_RX != 0) {
                                let rx = ee.read_byte();
                                b.byte_buf = (b.byte_buf & !0xff00) | (u32::from(rx) << 8);
                                sts |= INTR_RX_DONE;
                            }
                        }
                    } else {
                        b.active_eeprom = false;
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
                    if b.active_eeprom
                        && let Some(ee) = &mut b.eeprom
                    {
                        ee.write_byte((b.byte_buf & 0xff) as u8);
                        sts |= INTR_TX_ACK;
                    } else {
                        sts |= INTR_TX_NAK;
                    }
                } else if (v & CMD_M_START == 0) && (v & CMD_M_RX != 0) {
                    if b.active_eeprom
                        && let Some(ee) = &mut b.eeprom
                    {
                        let rx = ee.read_byte();
                        b.byte_buf = (b.byte_buf & !0xff00) | (u32::from(rx) << 8);
                        sts |= INTR_RX_DONE;
                    } else {
                        b.byte_buf |= 0xff00;
                        sts |= INTR_RX_DONE;
                    }
                }
                if !defer_stop && (v & CMD_M_STOP != 0) {
                    b.active_eeprom = false;
                    sts |= INTR_NORMAL_STOP;
                }
                b.intr_sts |= sts;
                b.cmd_sts = 0;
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
        let (idx, reg) = Self::decode_bus(off)?;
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
            let mut eeprom = b.eeprom.take();
            if let Some(ee) = &mut eeprom {
                ee.ptr = 0;
                ee.addr_bytes = 0;
            }
            *b = BusState::default();
            b.eeprom = eeprom;
        }
        self.update_irq();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
