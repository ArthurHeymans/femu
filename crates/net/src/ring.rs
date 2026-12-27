//! Unified RX/TX descriptor ring state and DMA walk for Intel GbE.

use std::collections::VecDeque;

use femu_bus::{Device, DmaBus, DmaPort, Width};

use crate::regs::{
    RXD_ERR_RXE, RXD_STAT_DD, RXD_STAT_EOP, RxWriteback, TXD_CMD_EOP, TXD_CMD_IFCS, TXD_STAT_DD,
    TxDesc,
};
use crate::violation::NetViolation;

const MAX_TX_FRAME_BYTES: usize = 16 * 1024;
const MAX_RX_BACKLOG: usize = 64;
const MIN_ETH_FRAME_BYTES: usize = 60;

/// Ring direction label for diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Engine {
    Rx,
    Tx,
}

impl Engine {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Rx => "RX",
            Self::Tx => "TX",
        }
    }
}

/// Hardware descriptor ring registers (`0x2800` for RX, `0x3800` for TX).
#[derive(Debug, Clone)]
pub struct Ring {
    engine: Engine,
    pub dbal: u32,
    pub dbah: u32,
    pub dlen: u32,
    /// IGB Split and Replication Receive Control (`SRRCTL`, offset `0x0C`).
    pub srrctl: u32,
    pub dh: u32,
    pub dt: u32,
    /// Optional RX/TX interrupt delay registers (`0x2820`/`0x282C` or `0x3820`/`0x382C`).
    pub delay_timer: u32,
    pub adv_timer: u32,
    pub dctl: u32,
    pending_violations: Vec<NetViolation>,
}

impl Ring {
    pub const fn new(engine: Engine) -> Self {
        Self {
            engine,
            dbal: 0,
            dbah: 0,
            dlen: 0,
            srrctl: 0,
            dh: 0,
            dt: 0,
            delay_timer: 0,
            adv_timer: 0,
            dctl: 0x0100_0000,
            pending_violations: Vec::new(),
        }
    }

    pub fn take_violations(&mut self) -> Vec<NetViolation> {
        std::mem::take(&mut self.pending_violations)
    }

    pub fn base(&self) -> u64 {
        u64::from(self.dbal) | (u64::from(self.dbah) << 32)
    }

    pub fn num_entries(&self) -> u32 {
        self.dlen / 16
    }

    /// Validate ring geometry before performing descriptor DMA.
    pub fn validate(&self) -> Result<(u64, u32), NetViolation> {
        let base = self.base();
        if base & 0xF != 0 {
            return Err(NetViolation::UnalignedRingBase {
                engine: self.engine.name(),
                base,
            });
        }
        if self.dlen == 0 || !self.dlen.is_multiple_of(128) {
            return Err(NetViolation::InvalidRingLength {
                engine: self.engine.name(),
                len: self.dlen,
            });
        }
        if base.checked_add(u64::from(self.dlen)).is_none() {
            return Err(NetViolation::UnalignedRingBase {
                engine: self.engine.name(),
                base,
            });
        }
        let entries = self.num_entries();
        if self.dh >= entries {
            return Err(NetViolation::InvalidRingIndex {
                engine: self.engine.name(),
                which: "head",
                index: self.dh,
                entries,
            });
        }
        if self.dt >= entries {
            return Err(NetViolation::InvalidRingIndex {
                engine: self.engine.name(),
                which: "tail",
                index: self.dt,
                entries,
            });
        }
        Ok((base, entries))
    }

    pub fn read_reg(&self, offset: u64) -> u32 {
        match offset {
            0x00 => self.dbal,
            0x04 => self.dbah,
            0x08 => self.dlen,
            0x0C => self.srrctl,
            0x10 => self.dh,
            0x18 => self.dt,
            0x20 => self.delay_timer,
            0x28 => self.dctl,
            0x2C => self.adv_timer,
            _ => 0,
        }
    }

    pub fn write_reg(&mut self, offset: u64, val: u32) {
        match offset {
            0x00 => {
                if val & 0xF != 0 {
                    self.pending_violations
                        .push(NetViolation::UnalignedRingBase {
                            engine: self.engine.name(),
                            base: u64::from(val) | (u64::from(self.dbah) << 32),
                        });
                    return;
                }
                self.dbal = val;
            }
            0x04 => self.dbah = val,
            0x08 => {
                if val != 0 && !val.is_multiple_of(128) {
                    self.pending_violations
                        .push(NetViolation::InvalidRingLength {
                            engine: self.engine.name(),
                            len: val,
                        });
                }
                self.dlen = val & 0x000F_FFF0;
            }
            0x0C => self.srrctl = val,
            0x10 => {
                let idx = val & 0xFFFF;
                let entries = self.num_entries();
                if entries > 0 && idx >= entries {
                    self.pending_violations
                        .push(NetViolation::InvalidRingIndex {
                            engine: self.engine.name(),
                            which: "head",
                            index: idx,
                            entries,
                        });
                    return;
                }
                self.dh = idx;
            }
            0x18 => {
                let idx = val & 0xFFFF;
                let entries = self.num_entries();
                if entries > 0 && idx >= entries {
                    self.pending_violations
                        .push(NetViolation::InvalidRingIndex {
                            engine: self.engine.name(),
                            which: "tail",
                            index: idx,
                            entries,
                        });
                    // Do not retain an out-of-range tail.
                    return;
                }
                self.dt = idx;
            }
            0x20 => self.delay_timer = val,
            0x28 => self.dctl = val,
            0x2C => self.adv_timer = val,
            _ => {}
        }
    }
}

impl Device for Ring {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        u64::from(self.read_reg(offset))
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        self.write_reg(offset, value as u32);
    }

    fn reset(&mut self) {
        self.dbal = 0;
        self.dbah = 0;
        self.dlen = 0;
        self.srrctl = 0;
        self.dh = 0;
        self.dt = 0;
        self.delay_timer = 0;
        self.adv_timer = 0;
        self.dctl = 0x0100_0000;
    }
}

/// Outcome of one TX ring processing pass.
#[derive(Debug, Default)]
pub struct TxPassResult {
    pub frames: Vec<Vec<u8>>,
    pub txdw: bool,
    pub txqe: bool,
}

/// Bounded TX packet assembler.
#[derive(Debug, Default)]
pub struct TxAssembler {
    buf: Vec<u8>,
    aborted: bool,
}

impl TxAssembler {
    pub fn clear(&mut self) {
        self.buf.clear();
        self.aborted = false;
    }

    pub fn process(
        &mut self,
        ring: &mut Ring,
        pad_short: bool,
        dma: &mut DmaBus,
        port: &mut DmaPort<'_>,
        violations: &mut Vec<NetViolation>,
    ) -> TxPassResult {
        let mut res = TxPassResult::default();
        if ring.dh == ring.dt {
            return res;
        }
        let (base, entries) = match ring.validate() {
            Ok(g) => g,
            Err(v) => {
                violations.push(v);
                return res;
            }
        };

        let mut budget = entries;
        while ring.dh != ring.dt && budget > 0 {
            budget -= 1;
            let desc_addr = base + u64::from(ring.dh) * 16;
            let mut raw = [0u8; 16];
            if !dma.read_bytes(port, "tx-desc", desc_addr, 16, &mut raw) {
                break;
            }

            let desc = TxDesc::parse(raw);
            let mut writeback_dd = true;

            match desc {
                TxDesc::Legacy { addr, len, cmd } => {
                    self.append_segment(addr, len, dma, port, violations);
                    if cmd & TXD_CMD_EOP != 0
                        && let Some(frame) = self.finish_frame(pad_short, cmd & TXD_CMD_IFCS != 0)
                    {
                        res.frames.push(frame);
                    }
                }
                TxDesc::ExtendedData {
                    addr,
                    len,
                    dcmd,
                    popts,
                } => {
                    if popts != 0 {
                        violations.push(NetViolation::UnsupportedTxOffload {
                            dtyp: 1,
                            flags: popts,
                        });
                        self.aborted = true;
                    } else {
                        self.append_segment(addr, len, dma, port, violations);
                    }
                    if dcmd & TXD_CMD_EOP != 0
                        && let Some(frame) = self.finish_frame(pad_short, dcmd & TXD_CMD_IFCS != 0)
                    {
                        res.frames.push(frame);
                    }
                }
                TxDesc::Context { tse, cmd } => {
                    if tse {
                        violations.push(NetViolation::UnsupportedTxOffload {
                            dtyp: 0,
                            flags: cmd,
                        });
                        self.aborted = true;
                    }
                }
                TxDesc::Unsupported { dtyp, dcmd } => {
                    violations.push(NetViolation::UnsupportedTxOffload { dtyp, flags: dcmd });
                    self.aborted = true;
                    writeback_dd = false;
                }
            }

            if writeback_dd && desc.wants_rs() {
                raw[12] |= TXD_STAT_DD;
                if dma.write_bytes(port, "tx-desc-wb", desc_addr, 16, &raw) {
                    res.txdw = true;
                }
            }

            ring.dh = (ring.dh + 1) % entries;
        }

        if ring.dh == ring.dt && res.txdw {
            res.txqe = true;
        }
        res
    }

    fn append_segment(
        &mut self,
        addr: u64,
        len: usize,
        dma: &mut DmaBus,
        port: &mut DmaPort<'_>,
        violations: &mut Vec<NetViolation>,
    ) {
        if self.aborted || len == 0 {
            return;
        }
        if self.buf.len().saturating_add(len) > MAX_TX_FRAME_BYTES {
            violations.push(NetViolation::MalformedTxFrame {
                reason: "TX frame exceeds 16 KiB limit",
            });
            self.aborted = true;
            return;
        }
        let start = self.buf.len();
        self.buf.resize(start + len, 0);
        if !dma.read_bytes(port, "tx-buf", addr, 1, &mut self.buf[start..start + len]) {
            violations.push(NetViolation::MalformedTxFrame {
                reason: "TX buffer DMA read failed",
            });
            self.aborted = true;
        }
    }

    fn finish_frame(&mut self, pad_short: bool, _ifcs: bool) -> Option<Vec<u8>> {
        let aborted = self.aborted;
        self.aborted = false;
        let mut frame = std::mem::take(&mut self.buf);
        if aborted || frame.is_empty() {
            return None;
        }
        if pad_short && frame.len() < MIN_ETH_FRAME_BYTES {
            frame.resize(MIN_ETH_FRAME_BYTES, 0);
        }
        Some(frame)
    }
}

/// Outcome of one RX ring delivery pass.
#[derive(Debug, Default)]
pub struct RxPassResult {
    pub rxt0: bool,
    pub rxo: bool,
    pub delivered: usize,
}

/// Bounded RX backlog + multi-descriptor delivery engine.
#[derive(Debug, Default)]
pub struct RxEngine {
    backlog: VecDeque<Vec<u8>>,
}

impl RxEngine {
    pub fn clear(&mut self) {
        self.backlog.clear();
    }

    pub fn enqueue(&mut self, frame: Vec<u8>) -> bool {
        if self.backlog.len() >= MAX_RX_BACKLOG {
            return false;
        }
        self.backlog.push_back(frame);
        true
    }

    pub fn process(
        &mut self,
        ring: &mut Ring,
        buf_size: usize,
        extended_rx: bool,
        dma: &mut DmaBus,
        port: &mut DmaPort<'_>,
        violations: &mut Vec<NetViolation>,
    ) -> RxPassResult {
        let mut res = RxPassResult::default();
        if self.backlog.is_empty() {
            return res;
        }
        let buf_size = buf_size.max(1);
        let (base, entries) = match ring.validate() {
            Ok(g) => g,
            Err(v) => {
                violations.push(v);
                return res;
            }
        };

        while let Some(frame) = self.backlog.front() {
            let needed = u32::try_from(frame.len().div_ceil(buf_size)).unwrap_or(u32::MAX);
            let available = if ring.dt >= ring.dh {
                ring.dt - ring.dh
            } else {
                entries - ring.dh + ring.dt
            };
            if available == 0 {
                // Drop one frame and assert RXO once instead of spinning forever.
                self.backlog.pop_front();
                res.rxo = true;
                break;
            }

            let frame = self.backlog.pop_front().unwrap();
            let mut offset = 0usize;
            let mut segs = 0u32;
            let mut truncated = false;

            while offset < frame.len() {
                if segs >= available {
                    truncated = true;
                    break;
                }
                let desc_addr = base + u64::from(ring.dh) * 16;
                let mut raw = [0u8; 16];
                if !dma.read_bytes(port, "rx-desc", desc_addr, 16, &mut raw) {
                    truncated = true;
                    break;
                }
                let buf_addr = u64::from_le_bytes(raw[0..8].try_into().unwrap());
                let chunk_len = (frame.len() - offset).min(buf_size);
                if !dma.write_bytes(
                    port,
                    "rx-buf",
                    buf_addr,
                    1,
                    &frame[offset..offset + chunk_len],
                ) {
                    truncated = true;
                    break;
                }
                offset += chunk_len;
                segs += 1;

                let is_last = offset >= frame.len();
                let is_trunc_last = !is_last && segs >= available;
                let mut status = RXD_STAT_DD;
                let mut errors = 0u8;
                if is_last || is_trunc_last {
                    status |= RXD_STAT_EOP;
                }
                if is_trunc_last {
                    errors |= RXD_ERR_RXE;
                    truncated = true;
                }

                let wb = if extended_rx {
                    RxWriteback::Extended {
                        len: chunk_len as u16,
                        status,
                        errors,
                    }
                } else {
                    RxWriteback::Legacy {
                        len: chunk_len as u16,
                        status,
                        errors,
                    }
                };
                let encoded = wb.encode(raw);
                if !dma.write_bytes(port, "rx-desc-wb", desc_addr, 16, &encoded) {
                    truncated = true;
                    break;
                }
                ring.dh = (ring.dh + 1) % entries;

                if is_trunc_last {
                    break;
                }
            }

            if truncated {
                res.rxo = true;
            } else {
                res.delivered += 1;
            }
            res.rxt0 = true;
            if needed > available {
                break;
            }
        }

        res
    }
}
