//! TI TPS65988 dual-port USB-PD controller (NM-B501 sheet 33, U207).
//!
//! Its I2C1 port reaches the EC as SMB05 (GPIO141/142, sheet 56) with one
//! unique address per USB-C port: `0x23` for the Thunderbolt port and `0x27`
//! for the USB-C port (sheet 33 address table). `-PD_I2C_INT` (I2C1_IRQ#)
//! goes to GPIO220, low while an unmasked IntEvent1 bit is set.
//!
//! Register protocol, SLVUBH2B §1.3.1: a write is `reg, count, data...`; a
//! read is `reg`, a repeated start, then `count, data...`. Register lengths
//! and bit fields follow SLVUBH2B (TPS65988DH). The T480's part predates that
//! manual, so lengths a stock driver relies on are checked against its reads.
//!
//! Modeled: Mode, VID, IntEvent1/IntMask1/IntClear1, Status, Power Status,
//! Active Contract PDO/RDO, RX Source Capabilities and 4CC commands on Cmd1
//! (completing at once). Unmodeled registers read back their TRM length of
//! zeros and are counted.

use tock_registers::{LocalRegisterCopy, register_bitfields};

register_bitfields![u32,
    /// Bits 31:0 of the Status register.
    STATUS [
        PLUG_PRESENT OFFSET(0) NUMBITS(1) [],
        CONNECTION OFFSET(1) NUMBITS(3) [
            /// Connected, without Ra seen before.
            Connected = 0b110,
        ],
        VBUS OFFSET(20) NUMBITS(2) [
            /// 4.75 V to 5.5 V, SLVUBH2B Table 3-4.
            Safe5V = 0b01,
            /// At another level of a PD contract.
            Negotiated = 0b10,
        ],
        USB_HOST OFFSET(22) NUMBITS(2) [
            /// A PD source without USB data.
            PdNoUsb = 0b01,
        ],
    ],
    /// USB PD fixed supply PDO.
    FIXED_PDO [
        /// In units of 10 mA.
        CURRENT OFFSET(0) NUMBITS(10) [],
        /// In units of 50 mV.
        VOLTAGE OFFSET(10) NUMBITS(10) [],
        /// Peak current, role and capability bits.
        FLAGS OFFSET(20) NUMBITS(10) [],
        /// Zero for a fixed supply.
        SUPPLY OFFSET(30) NUMBITS(2) [],
    ],
    /// USB PD fixed supply RDO.
    FIXED_RDO [
        MAX_CURRENT OFFSET(0) NUMBITS(10) [],
        CURRENT OFFSET(10) NUMBITS(10) [],
        OBJECT_POSITION OFFSET(28) NUMBITS(3) [],
    ]
];

register_bitfields![u16,
    POWER_STATUS [
        CONNECTED OFFSET(0) NUMBITS(1) [],
        /// The connection provides power, so the port is a sink.
        SINK OFFSET(1) NUMBITS(1) [],
        CURRENT OFFSET(2) NUMBITS(2) [
            PdContract = 0b11,
        ],
    ]
];

/// 8-bit SMBus addresses of the two ports on SMB05.
pub const PD_ADDR8: [u8; 2] = [0x46, 0x4e];
/// SMBus port of the EC's I2C1 link to the TPS65988.
pub const PD_SMB_PORT: u8 = 5;

const REG_MODE: u8 = 0x03;
const REG_CMD1: u8 = 0x08;
const REG_DATA1: u8 = 0x09;
const REG_INT_EVENT1: u8 = 0x14;
const REG_INT_MASK1: u8 = 0x16;
const REG_INT_CLEAR1: u8 = 0x18;
const REG_STATUS: u8 = 0x1a;
const REG_RX_SOURCE_CAPS: u8 = 0x30;
const REG_ACTIVE_PDO: u8 = 0x34;
const REG_ACTIVE_RDO: u8 = 0x35;
const REG_POWER_STATUS: u8 = 0x3f;

/// IntEvent1 bits, SLVUBH2B Table 3-2.
pub const INT_PLUG: u64 = 1 << 3;
pub const INT_NEW_CONTRACT_AS_CONS: u64 = 1 << 12;
pub const INT_SOURCE_CAP_READY: u64 = 1 << 14;
pub const INT_POWER_STATUS: u64 = 1 << 24;
pub const INT_STATUS: u64 = 1 << 26;
pub const INT_CMD1_COMPLETE: u64 = 1 << 30;

/// Register lengths, SLVUBH2B Table 1-1. Zero: not allocated.
const fn reg_len(reg: u8) -> usize {
    match reg {
        0x00..=0x04 => 4,
        0x05 => 16,
        0x06 => 8,
        0x08 | 0x10 => 4,
        0x09 | 0x11 => 64,
        0x0f => 4,
        0x14..=0x19 => 11,
        0x1a => 8,
        0x20 => 1,
        0x21 => 49,
        0x26 => 8,
        0x27 => 14,
        0x28 => 8,
        0x29 => 4,
        0x2d => 12,
        0x2e => 49,
        0x2f => 47,
        0x30 | 0x31 => 29,
        0x32 => 64,
        0x33 => 57,
        0x34 => 6,
        0x35..=0x36 => 4,
        0x37 => 20,
        0x38 => 16,
        0x3f => 2,
        0x40..=0x42 => 4,
        0x43 => 9,
        0x47 => 49,
        0x48 | 0x49 => 28,
        0x4a => 64,
        0x4e | 0x4f => 29,
        0x50 | 0x51 => 6,
        0x52 => 7,
        // Reserved in SLVUBH2B; TI VID Configuration in the older SLVUAN1A
        // (TPS65981/2/6), which stock reads. A guess for this part.
        0x54 => 8,
        0x57 => 2,
        0x58 => 37,
        0x59 => 9,
        0x5c => 64,
        0x5d => 4,
        0x5f => 5,
        0x60 | 0x61 => 29,
        0x62 => 12,
        0x64 => 16,
        0x69 => 4,
        0x6b => 9,
        0x6c => 60,
        0x70 => 1,
        0x71 => 26,
        0x72 => 8,
        0x73 => 26,
        0x74 | 0x75 => 4,
        0x76 | 0x77 => 24,
        0x78 | 0x79 => 7,
        0x7a | 0x7b => 32,
        0x7c => 9,
        0x7d => 63,
        0x7e | 0x7f => 26,
        _ => 0,
    }
}

fn modeled(reg: u8) -> bool {
    matches!(
        reg,
        0x00 | REG_MODE
            | REG_CMD1
            | REG_DATA1
            | REG_INT_EVENT1
            | REG_INT_MASK1
            | REG_INT_CLEAR1
            | REG_STATUS
            | REG_RX_SOURCE_CAPS
            | REG_ACTIVE_PDO
            | REG_ACTIVE_RDO
            | REG_POWER_STATUS
    )
}

/// A USB-PD source on one port.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Adapter {
    /// Source PDOs as sent in Source_Capabilities.
    pub pdos: Vec<u32>,
    /// Index of the PDO the sink requested.
    pub selected: usize,
}

impl Adapter {
    /// Fixed-supply PDO: 50 mV and 10 mA units (USB PD r3.0 Table 6-9).
    pub const fn fixed(mv: u32, ma: u32) -> u32 {
        let (voltage, current) = (mv / 50, ma / 10);
        assert!(voltage < 1 << 10 && current < 1 << 10, "PDO out of range");
        FIXED_PDO::VOLTAGE.val(voltage).value | FIXED_PDO::CURRENT.val(current).value
    }

    /// A 20 V source with the usual 5/9/15/20 V ladder.
    pub fn watts(w: u32) -> Self {
        let ma20 = w * 1000 / 20;
        Self {
            pdos: vec![
                Self::fixed(5_000, 3_000),
                Self::fixed(9_000, 3_000),
                Self::fixed(15_000, 3_000),
                Self::fixed(20_000, ma20),
            ],
            selected: 3,
        }
    }
}

/// One thing the EC did to the controller.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PdEvent {
    Read {
        ns: u64,
        port: usize,
        reg: u8,
    },
    Write {
        ns: u64,
        port: usize,
        reg: u8,
        data: Vec<u8>,
    },
    Command {
        ns: u64,
        port: usize,
        cmd: [u8; 4],
        data: Vec<u8>,
    },
}

const REG_COUNT: usize = 0x80;
const REG_LAYOUT: ([(usize, usize); REG_COUNT], usize) = {
    let mut table = [(0usize, 0usize); REG_COUNT];
    let mut off = 0usize;
    let mut r = 0usize;
    while r < REG_COUNT {
        let len = reg_len(r as u8);
        table[r] = (off, len);
        off += len;
        r += 1;
    }
    (table, off)
};
const REG_FILE_LEN: usize = REG_LAYOUT.1;

#[derive(Clone, Debug)]
enum PortContract {
    Detached,
    AwaitingSrdy(Adapter),
    Sinking(Adapter),
}

impl PortContract {
    fn adapter(&self) -> Option<&Adapter> {
        match self {
            Self::Detached => None,
            Self::AwaitingSrdy(a) | Self::Sinking(a) => Some(a),
        }
    }

    fn is_sinking(&self) -> bool {
        matches!(self, Self::Sinking(_))
    }
}

#[derive(Clone, Debug)]
struct Port {
    /// Single flat backing store indexed by `REG_LAYOUT` (zero per-register heap allocs).
    regs: Box<[u8; REG_FILE_LEN]>,
    contract: PortContract,
}

impl Port {
    fn new() -> Self {
        let mut regs = Box::new([0u8; REG_FILE_LEN]);
        let (off, len) = REG_LAYOUT.0[0x00];
        regs[off..off + len].copy_from_slice(&0x0451u32.to_le_bytes());
        let (off, len) = REG_LAYOUT.0[usize::from(REG_MODE)];
        regs[off..off + len].copy_from_slice(b"APP ");
        // Every event unmasked until the host says otherwise; the real POR
        // mask comes from the application customization (not known).
        let (off, len) = REG_LAYOUT.0[usize::from(REG_INT_MASK1)];
        regs[off..off + len].fill(0xff);
        Self {
            regs,
            contract: PortContract::Detached,
        }
    }

    fn reg(&self, reg: u8) -> &[u8] {
        let (off, len) = REG_LAYOUT.0[usize::from(reg)];
        &self.regs[off..off + len]
    }

    fn reg_mut(&mut self, reg: u8) -> Option<&mut [u8]> {
        let &(off, len) = REG_LAYOUT.0.get(usize::from(reg))?;
        Some(&mut self.regs[off..off + len])
    }

    fn word(&self, reg: u8) -> u64 {
        let r = self.reg(reg);
        let mut b = [0u8; 8];
        let n = r.len().min(8);
        b[..n].copy_from_slice(&r[..n]);
        u64::from_le_bytes(b)
    }

    fn set_word(&mut self, reg: u8, v: u64) {
        let r = self.reg_mut(reg).expect("valid register");
        let n = r.len().min(8);
        r[..n].copy_from_slice(&v.to_le_bytes()[..n]);
    }

    fn raise(&mut self, bits: u64) {
        let ev = self.word(REG_INT_EVENT1) | bits;
        self.set_word(REG_INT_EVENT1, ev);
    }

    fn irq(&self) -> bool {
        self.word(REG_INT_EVENT1) & self.word(REG_INT_MASK1) != 0
    }
}

#[derive(Clone, Debug)]
pub struct Tps65988 {
    ports: [Port; 2],
    /// Opt-in trace of controller reads, writes, and 4CC commands.
    record_history: bool,
    log: Vec<PdEvent>,
    /// Sink switches wait for the host's SRDY (Global System Configuration
    /// PPxconfig 011b). Lenovo's setting is not known.
    pub wait_srdy: bool,
}

impl Default for Tps65988 {
    fn default() -> Self {
        Self {
            ports: [Port::new(), Port::new()],
            record_history: false,
            log: Vec::new(),
            wait_srdy: false,
        }
    }
}

impl Tps65988 {
    pub fn enable_history(&mut self) {
        self.record_history = true;
    }

    /// Port index for an 8-bit address.
    pub fn port_of(addr8: u8) -> Option<usize> {
        PD_ADDR8.iter().position(|&a| a == addr8 & 0xfe)
    }

    pub fn log(&self) -> &[PdEvent] {
        &self.log
    }

    /// I2C1_IRQ# asserted (active low on the wire).
    pub fn irq(&self) -> bool {
        self.ports.iter().any(Port::irq)
    }

    /// Some port is sinking from an attached source.
    pub fn sinking(&self) -> bool {
        self.ports.iter().any(|p| p.contract.is_sinking())
    }

    pub fn adapter(&self, port: usize) -> Option<&Adapter> {
        self.ports[port].contract.adapter()
    }

    /// Attach a source, negotiate its selected PDO as sink, and raise the
    /// events a real attach raises.
    pub fn attach(&mut self, port: usize, adapter: Adapter) {
        assert!(
            !adapter.pdos.is_empty() && adapter.pdos.len() <= 7,
            "USB-PD Source_Capabilities carries 1..=7 PDOs"
        );
        assert!(
            adapter.selected < adapter.pdos.len(),
            "selected PDO index out of range"
        );
        let p = &mut self.ports[port];
        let pdo =
            LocalRegisterCopy::<u32, FIXED_PDO::Register>::new(adapter.pdos[adapter.selected]);
        assert_eq!(
            pdo.read(FIXED_PDO::SUPPLY),
            0,
            "the contract is modeled for a fixed supply only"
        );
        let vbus = match pdo.read(FIXED_PDO::VOLTAGE) * 50 {
            4_750..=5_500 => STATUS::VBUS::Safe5V,
            _ => STATUS::VBUS::Negotiated,
        };
        // The data role bits stay clear: UFP.
        let status = STATUS::PLUG_PRESENT::SET
            + STATUS::CONNECTION::Connected
            + vbus
            + STATUS::USB_HOST::PdNoUsb;
        p.set_word(REG_STATUS, status.value.into());
        let power = POWER_STATUS::CONNECTED::SET
            + POWER_STATUS::SINK::SET
            + POWER_STATUS::CURRENT::PdContract;
        p.set_word(REG_POWER_STATUS, power.value.into());
        let caps = p.reg_mut(REG_RX_SOURCE_CAPS).unwrap();
        caps.fill(0);
        caps[0] = adapter.pdos.len() as u8;
        for (i, d) in adapter.pdos.iter().enumerate() {
            caps[1 + 4 * i..5 + 4 * i].copy_from_slice(&d.to_le_bytes());
        }
        let active = p.reg_mut(REG_ACTIVE_PDO).unwrap();
        active[..4].copy_from_slice(&pdo.get().to_le_bytes());
        let first = LocalRegisterCopy::<u32, FIXED_PDO::Register>::new(adapter.pdos[0]);
        let flags = first.read(FIXED_PDO::FLAGS) as u16;
        active[4..].copy_from_slice(&flags.to_le_bytes());
        let current = pdo.read(FIXED_PDO::CURRENT);
        let rdo = FIXED_RDO::OBJECT_POSITION.val(adapter.selected as u32 + 1)
            + FIXED_RDO::CURRENT.val(current)
            + FIXED_RDO::MAX_CURRENT.val(current);
        p.set_word(REG_ACTIVE_RDO, rdo.value.into());
        p.contract = if self.wait_srdy {
            PortContract::AwaitingSrdy(adapter)
        } else {
            PortContract::Sinking(adapter)
        };
        p.raise(
            INT_PLUG
                | INT_STATUS
                | INT_POWER_STATUS
                | INT_SOURCE_CAP_READY
                | INT_NEW_CONTRACT_AS_CONS,
        );
    }

    pub fn detach(&mut self, port: usize) {
        let p = &mut self.ports[port];
        for reg in [
            REG_STATUS,
            REG_POWER_STATUS,
            REG_ACTIVE_PDO,
            REG_ACTIVE_RDO,
            REG_RX_SOURCE_CAPS,
        ] {
            p.reg_mut(reg).unwrap().fill(0);
        }
        p.contract = PortContract::Detached;
        p.raise(INT_PLUG | INT_STATUS | INT_POWER_STATUS);
    }

    /// Read `reg`: the byte count, then the data.
    pub fn read(&mut self, port: usize, reg: u8, ns: u64) -> Vec<u8> {
        let reg = reg & 0x7f;
        if self.record_history {
            self.log.push(PdEvent::Read { ns, port, reg });
        }
        let r = self.ports[port].reg(reg);
        let mut out = Vec::with_capacity(r.len() + 1);
        out.push(r.len() as u8);
        out.extend_from_slice(r);
        out
    }

    /// Write `bytes` (`count, data...`) to `reg`.
    pub fn write(&mut self, port: usize, reg: u8, bytes: &[u8], ns: u64) {
        let data = bytes.get(1..).unwrap_or_default();
        let n = usize::from(bytes.first().copied().unwrap_or(0)).min(data.len());
        let data = &data[..n];
        if self.record_history {
            self.log.push(PdEvent::Write {
                ns,
                port,
                reg,
                data: data.to_vec(),
            });
        }
        let p = &mut self.ports[port];
        let Some(r) = p.reg_mut(reg) else {
            return;
        };
        match reg {
            // Read-only: the write is logged and has no effect.
            REG_MODE | REG_INT_EVENT1 | REG_STATUS | REG_RX_SOURCE_CAPS | REG_ACTIVE_PDO
            | REG_ACTIVE_RDO | REG_POWER_STATUS => {}
            REG_INT_CLEAR1 => {
                let mut b = [0u8; 8];
                b[..data.len().min(8)].copy_from_slice(&data[..data.len().min(8)]);
                let ev = p.word(REG_INT_EVENT1) & !u64::from_le_bytes(b);
                p.set_word(REG_INT_EVENT1, ev);
            }
            REG_CMD1 => {
                let len = r.len().min(data.len());
                r[..len].copy_from_slice(&data[..len]);
                self.command(port, ns);
            }
            _ => {
                let len = r.len().min(data.len());
                r[..len].copy_from_slice(&data[..len]);
            }
        }
    }

    /// Run the 4CC in Cmd1 to completion.
    fn command(&mut self, port: usize, ns: u64) {
        let p = &mut self.ports[port];
        let cmd: [u8; 4] = p.reg(REG_CMD1)[..4].try_into().unwrap();
        if self.record_history {
            let data = p.reg(REG_DATA1)[..8].to_vec();
            self.log.push(PdEvent::Command {
                ns,
                port,
                cmd,
                data,
            });
        }
        let result: Option<u8> = match &cmd {
            b"SRDY" => match std::mem::replace(&mut p.contract, PortContract::Detached) {
                PortContract::Detached => Some(3),
                PortContract::AwaitingSrdy(a) | PortContract::Sinking(a) => {
                    p.contract = PortContract::Sinking(a);
                    Some(0)
                }
            },
            b"SRYR" => {
                if let PortContract::Sinking(a) =
                    std::mem::replace(&mut p.contract, PortContract::Detached)
                {
                    p.contract = PortContract::AwaitingSrdy(a);
                }
                Some(0)
            }
            // Accepted with no modeled effect.
            [0, 0, 0, 0] => return,
            _ => None,
        };
        match result {
            Some(code) => {
                p.reg_mut(REG_DATA1).unwrap()[0] = code;
                p.reg_mut(REG_CMD1).unwrap().fill(0);
            }
            None => p.reg_mut(REG_CMD1).unwrap().copy_from_slice(b"!CMD"),
        }
        p.raise(INT_CMD1_COMPLETE);
    }

    /// Reads of registers this model leaves at zero.
    pub fn unmodeled_reads(&self) -> Vec<(usize, u8)> {
        let mut v: Vec<(usize, u8)> = self
            .log
            .iter()
            .filter_map(|e| match *e {
                PdEvent::Read { port, reg, .. } if !modeled(reg) => Some((port, reg)),
                _ => None,
            })
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attach_publishes_contract_and_srdy_closes_switch() {
        let mut pd = Tps65988 {
            wait_srdy: true,
            ..Tps65988::default()
        };
        pd.write(
            1,
            REG_INT_MASK1,
            &[11, 0, 0, 0, 0x01, 0, 0, 0, 0, 0, 0, 0],
            0,
        );
        assert!(!pd.irq());
        pd.attach(1, Adapter::watts(65));
        assert!(pd.irq() && !pd.sinking());
        let r = pd.read(1, REG_ACTIVE_PDO, 0);
        assert_eq!(r[0], 6);
        let pdo = u32::from_le_bytes(r[1..5].try_into().unwrap());
        assert_eq!((pdo & 0x3ff) * 10, 3250);
        assert_eq!(((pdo >> 10) & 0x3ff) * 50, 20_000);
        pd.write(
            1,
            REG_INT_CLEAR1,
            &[11, 0, 0, 0, 0x01, 0, 0, 0, 0, 0, 0, 0],
            0,
        );
        assert!(!pd.irq());
        pd.write(1, REG_DATA1, &[1, 0], 0);
        pd.write(1, REG_CMD1, &[4, b'S', b'R', b'D', b'Y'], 0);
        assert!(pd.sinking());
        assert_eq!(pd.read(1, REG_CMD1, 0), vec![4, 0, 0, 0, 0]);
        pd.write(1, REG_CMD1, &[4, b'X', b'X', b'X', b'X'], 0);
        assert_eq!(&pd.read(1, REG_CMD1, 0)[1..], b"!CMD");
    }

    #[test]
    fn status_tells_a_5v_contract_from_a_higher_one() {
        let vbus = |mv| {
            let mut pd = Tps65988::default();
            let pdos = vec![Adapter::fixed(mv, 3_000)];
            pd.attach(0, Adapter { pdos, selected: 0 });
            let status = pd.read(0, REG_STATUS, 0);
            // VbusStatus is bits 21:20, after the byte count.
            status[3] >> 4 & 0b11
        };
        assert_eq!([4_750, 5_000, 5_500].map(vbus), [0b01; 3]);
        assert_eq!([5_550, 20_000].map(vbus), [0b10; 2]);
    }
}
