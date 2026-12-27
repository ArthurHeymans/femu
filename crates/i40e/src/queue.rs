//! Paged HMC translation and the PF's single LAN queue pair.
use crate::{Fault, I40e, Result, admin::HANDLE};
use femu_bus::{DmaBus, DmaPort};

#[derive(Default)]
pub(crate) struct Hmc {
    pub low: u32,
    pub high: u32,
    pub segment: u64,
    pub tx_base: u32,
    pub tx_count: u32,
    pub rx_base: u32,
    pub rx_count: u32,
}

#[derive(Default)]
pub(crate) struct Queue {
    pub request: bool,
    pub tail: u32,
    pub head: u32,
    pub ring: Option<Ring>,
}

pub(crate) struct Ring {
    base: u64,
    len: u32,
    capacity: usize,
}

impl Queue {
    pub fn status(&self) -> u32 {
        u32::from(self.request) | (u32::from(self.ring.is_some()) << 2)
    }
    fn next(&self) -> Result<Option<u64>> {
        let Some(r) = &self.ring else { return Ok(None) };
        if self.tail >= r.len || self.head >= r.len {
            return Err("queue index outside HMC ring");
        }
        if self.tail == self.head {
            return Ok(None);
        }
        Ok(Some(r.base + u64::from(self.head) * 16))
    }
    fn advance(&mut self) {
        self.head = (self.head + 1) % self.ring.as_ref().unwrap().len;
    }
}

fn bits(data: &[u8], start: usize, width: usize) -> u64 {
    (0..width).fold(0, |v, i| {
        let p = start + i;
        v | (u64::from(data[p / 8] >> (p % 8) & 1) << i)
    })
}

impl Hmc {
    fn load(&self, dma: &mut DmaBus, port: &mut DmaPort<'_>, tx: bool) -> Result<Ring> {
        let (base, count, size) = if tx {
            (self.tx_base, self.tx_count, 128)
        } else {
            (self.rx_base, self.rx_count, 32)
        };
        if count == 0 || self.segment & 3 != 1 {
            return Err("missing paged HMC segment or LAN object");
        }
        let offset = u64::from(base) * 512;
        let page = offset / 4096;
        if page >= ((self.segment >> 2) & 0x3ff) || page >= 512 {
            return Err("HMC object outside segment");
        }
        let table = self.segment & !4095;
        let pde = dma
            .read_u64(port, "HMC PD", table + page * 8, 8)
            .ok_or("HMC page lookup failed")?;
        if pde & 1 == 0 {
            return Err("absent HMC backing page");
        }
        let mut context = [0; 128];
        if !dma.read_bytes(
            port,
            "HMC LAN context",
            (pde & !4095) + (offset % 4096),
            512,
            &mut context[..size],
        ) {
            return Err("HMC context DMA failed");
        }
        let base = bits(&context, 32, 57) << 7;
        let len = bits(&context, if tx { 161 } else { 89 }, 13) as u32;
        if base == 0
            || len < 32
            || !len.is_multiple_of(32)
            || base.checked_add(u64::from(len) * 16).is_none()
        {
            return Err("invalid LAN queue base or length");
        }
        let capacity = if tx {
            if bits(&context, 980, 10) != u64::from(HANDLE) || bits(&context, 30, 1) == 0 {
                return Err("invalid TX scheduler handle or stale context");
            }
            16383
        } else {
            if bits(&context, 114, 3) != 0 {
                return Err("only 16-byte single-buffer RX is supported");
            }
            let buffer = bits(&context, 102, 7) * 128;
            let max = bits(&context, 174, 14);
            if max < 64 || buffer < max {
                return Err("invalid single-buffer RX capacity");
            }
            max as usize
        };
        Ok(Ring {
            base,
            len,
            capacity,
        })
    }
}

impl I40e {
    pub(crate) fn queue_tick(&mut self, port: &mut DmaPort<'_>) -> Result<()> {
        for tx in [true, false] {
            let q = if tx { &self.pf.tx } else { &self.pf.rx };
            if q.request == q.ring.is_some() {
                continue;
            }
            if !q.request {
                if self.inject(if tx {
                    Fault::TxDisable
                } else {
                    Fault::RxDisable
                }) {
                    continue;
                }
                let q = if tx { &mut self.pf.tx } else { &mut self.pf.rx };
                q.ring = None;
                continue;
            }
            if !port.is_master() || self.inject(if tx { Fault::TxEnable } else { Fault::RxEnable })
            {
                continue;
            }
            if !self.pf.aq.mapped || (tx && (self.pf.tx_ctl & 0x3f != 2 || !self.pf.tx_allowed)) {
                return Err("queue enabled without PF ownership or VSI mapping");
            }
            let ring = self.pf.hmc.load(&mut self.dma, port, tx)?;
            let q = if tx { &mut self.pf.tx } else { &mut self.pf.rx };
            q.ring = Some(ring);
        }
        if !port.is_master() {
            return Ok(());
        }
        if let Some(addr) = self.pf.tx.next()?
            && !self.inject(Fault::TxStall)
        {
            let buf = self
                .dma
                .read_u64(port, "TX descriptor", addr, 16)
                .ok_or("TX descriptor DMA")?;
            let cmd = self
                .dma
                .read_u64(port, "TX command", addr + 8, 8)
                .ok_or("TX command DMA")?;
            let len = ((cmd >> 34) & 0x3fff) as usize;
            if cmd & 0x1f != 0x10 || len < 14 {
                return Err("unsupported TX type, segmentation or length");
            }
            let mut packet = vec![0; len];
            if !self.dma.read_bytes(port, "TX packet", buf, 1, &mut packet) {
                return Err("TX payload DMA");
            }
            if self.wire.link_up() && self.fault != Fault::NoLink {
                self.wire.on_tx(&packet);
                self.stats.tx += 1;
            }
            if cmd & 0x20 != 0 && !self.dma.write_u64(port, "TX DD", addr + 8, 8, cmd | 15) {
                return Err("TX completion DMA");
            }
            self.pf.tx.advance();
        }
        if let Some(addr) = self.pf.rx.next()?
            && self.wire.link_up()
            && self.fault != Fault::NoLink
            && let Some(packet) = self.wire.poll_rx()
        {
            let Some(dst) = packet.get(..6) else {
                return Ok(());
            };
            let mask = if dst == [255; 6] {
                4
            } else if dst[0] & 1 != 0 {
                2
            } else {
                1
            };
            if self.pf.aq.promisc & mask == 0 && !self.pf.aq.station.is_some_and(|mac| mac == dst) {
                return Ok(());
            }
            if packet.len() > self.pf.rx.ring.as_ref().unwrap().capacity {
                return Ok(());
            }
            let buf = self
                .dma
                .read_u64(port, "RX descriptor", addr, 16)
                .ok_or("RX descriptor DMA")?;
            if !self.dma.write_bytes(port, "RX packet", buf, 1, &packet) {
                return Err("RX payload DMA");
            }
            let rxe = u64::from(self.inject(Fault::RxError)) << 19;
            let status = 3 | rxe | ((packet.len() as u64) << 38);
            if !self.dma.write_u64(port, "RX DD", addr + 8, 8, status) {
                return Err("RX completion DMA");
            }
            self.stats.rx += 1;
            self.pf.rx.advance();
        }
        Ok(())
    }
}
