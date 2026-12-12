//! PF Admin Send Queue. One command is consumed per PCI tick.
use crate::{Fault, I40e, Result};
use femu_bus::Ram;

pub(crate) const ENABLE: u32 = 1 << 31;
const BUF: u16 = 1 << 12;
const RD: u16 = 1 << 10;
const LARGE: u16 = 1 << 9;
const DD_CMP: u16 = 3;
const ERR: u16 = 4;
const VSI: u16 = 0x143;
pub(crate) const HANDLE: u16 = 0x15a;

#[derive(Default)]
pub(crate) struct Admin {
    pub low: u32,
    pub high: u32,
    pub len: u32,
    pub head: u32,
    pub tail: u32,
    pub mapped: bool,
    pub station: Option<[u8; 6]>,
    pub promisc: u16,
    pub stalled: bool,
}

fn word(bytes: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([bytes[i], bytes[i + 1]])
}
fn put(bytes: &mut [u8], i: usize, v: u16) {
    bytes[i..i + 2].copy_from_slice(&v.to_le_bytes());
}

impl I40e {
    pub(crate) fn admin_tick(&mut self, ram: &mut Ram) -> Result<()> {
        let aq = &self.pf.aq;
        if aq.len & ENABLE == 0 || aq.head == aq.tail || aq.stalled {
            return Ok(());
        }
        let count = aq.len & 0x3ff;
        if aq.head >= count || aq.tail >= count {
            return Err("ATQ index outside configured ring");
        }
        let base = (u64::from(aq.high) << 32) | u64::from(aq.low);
        if base == 0 || base & 0x7f != 0 {
            return Err("invalid ATQ base");
        }
        let addr = base
            .checked_add(u64::from(aq.head) * 32)
            .ok_or("ATQ address overflow")?;
        let mut d = [0u8; 32];
        if !self.dma.read_bytes(ram, "ATQ", addr, 32, &mut d) {
            return Err("ATQ descriptor read failed");
        }
        let flags = word(&d, 0);
        let opcode = word(&d, 2);
        let len = usize::from(word(&d, 4));
        if flags & 7 != 0
            || len > 4096
            || (flags & BUF != 0) != (len != 0)
            || (flags & LARGE != 0) != (len > 512)
        {
            return Err("invalid ATQ buffer or completion flags");
        }
        let input = flags & RD != 0;
        let buf = (u64::from(u32::from_le_bytes(d[24..28].try_into().unwrap())) << 32)
            | u64::from(u32::from_le_bytes(d[28..32].try_into().unwrap()));
        let mut data = vec![0; len];
        if len != 0 && buf == 0 {
            return Err("indirect AQ command has no buffer");
        }
        if input && !self.dma.read_bytes(ram, "AQ input", buf, 1, &mut data) {
            return Err("AQ input DMA failed");
        }
        self.stats.commands += 1;
        let seid = word(&d, 16);
        let mut retval = 0;
        match opcode {
            0x0003 | 0x0110 if len == 0 => {}
            0x0200 if !input && len >= 48 => {
                if self.inject(Fault::AdminTimeout) {
                    self.pf.aq.stalled = true;
                    return Ok(());
                }
                if self.inject(Fault::AdminError) {
                    retval = 5;
                } else {
                    // A MAC precedes the default VSI. The driver must walk the list.
                    let elements = if self.inject(Fault::MissingVsi) { 1 } else { 2 };
                    put(&mut data, 0, elements);
                    put(&mut data, 2, elements);
                    data[16] = 1;
                    put(&mut data, 18, 1);
                    if elements == 2 {
                        data[32] = 19;
                        put(&mut data, 34, VSI);
                        put(&mut data, 36, 1);
                    }
                }
            }
            0x0212 if !input && seid == VSI && len == 128 => {
                data[96..112].fill(0xff);
                // A failed refresh must not cause reuse of the pre-update handle.
                if !self.pf.aq.mapped {
                    put(&mut data, 96, 7);
                } else if !self.inject(Fault::InvalidHandle) {
                    put(&mut data, 96, HANDLE);
                }
            }
            0x0211 if input && seid == VSI && len == 128 => {
                if self.inject(Fault::RejectMapping) {
                    retval = 5;
                } else if word(&data, 0) & 0x40 == 0
                    || word(&data, 28) != 0
                    || word(&data, 30) != 0
                    || word(&data, 62) != 0
                {
                    return Err("unsupported VSI queue map");
                } else {
                    self.pf.aq.mapped = true;
                }
            }
            0x0250 if input && seid == 1 && word(&d, 18) == (0x8000 | VSI) && len == 16 => {
                if self.inject(Fault::NoFilterSpace) {
                    data[12] = 0xff;
                } else {
                    self.pf.aq.station = Some(data[..6].try_into().unwrap());
                    data[12] = 0;
                }
            }
            0x0254 if len == 0 && word(&d, 20) == VSI => {
                if self.inject(Fault::RejectPromisc) {
                    retval = 5;
                } else {
                    let mask = word(&d, 18);
                    self.pf.aq.promisc = (self.pf.aq.promisc & !mask) | (seid & mask);
                }
            }
            0x0607 if len == 0 => {
                if self.wire.link_up() && !self.inject(Fault::NoLink) {
                    d[19] = match self.pci.device.get() {
                        0x1583..=0x1585 => 16,
                        0x158a | 0x158b | 0xd58 => 64,
                        0xdd2 | 0x37d1 => 4,
                        0x101f => 128,
                        _ => 8,
                    };
                    d[20] = 0x41;
                    d[21] = 1;
                }
            }
            _ => return Err("unsupported AQ opcode, buffer direction, length or SEID"),
        }
        if len != 0
            && retval == 0
            && (!input || opcode == 0x0250)
            && !self.dma.write_bytes(ram, "AQ output", buf, 1, &data)
        {
            return Err("AQ response DMA failed");
        }
        put(&mut d, 6, retval);
        put(
            &mut d,
            0,
            flags | DD_CMP | if retval != 0 { ERR } else { 0 },
        );
        if !self.dma.write_bytes(ram, "ATQ completion", addr, 32, &d) {
            return Err("ATQ completion failed");
        }
        self.pf.aq.head = (self.pf.aq.head + 1) % count;
        Ok(())
    }
}
