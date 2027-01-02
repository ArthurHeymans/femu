//! LPC interface configuration (LDN 0Ch) and the activation of the logical
//! devices behind it (DS00001592B Ch. 5, 6). The ACPI ECs and the 8042 have their own
//! models; a BAR here only records where the EC put a device. Nothing
//! answers the host there.

use femu_core::Coverage;

const LPC_BUS_MONITOR: u32 = 0xff3104;
const EC_SERIRQ: u32 = 0xff310c;
const EC_CLOCK_CONTROL: u32 = 0xff3110;
const ACTIVATE: u32 = 0xff3330;
const SIRQ: u32 = 0xff3340;
/// Device Mode (§6.9): bit 2 enables SERIRQ.
const DEVICE_MODE: u32 = 0xffff24;

/// A logical device whose BAR the EC programs: BAR address, its reset value
/// (Table 5-6) and the
/// device's Activate register, if it has one.
struct Ldn {
    bar: u32,
    reset: u32,
    control: Option<u32>,
}

const LDNS: [Ldn; 5] = [
    Ldn {
        bar: 0xff3360,
        reset: 0x002e_0c01,
        control: None,
    },
    Ldn {
        bar: 0xff3364,
        reset: 0x0000_0001,
        control: None,
    },
    Ldn {
        bar: 0xff3398,
        reset: 0x0000_2000,
        control: Some(0xff8330),
    },
    Ldn {
        bar: 0xff339c,
        reset: 0x0000_2100,
        control: Some(0xff8730),
    },
    Ldn {
        bar: 0xff33a0,
        reset: 0x0000_111f,
        control: None,
    },
];
/// The frame (bits 13:8) and the mask are read-only.
const BAR_WRITABLE: u32 = 0xffff_8000;
/// EC Clock Control.
const HANDSHAKE: u8 = 1 << 2;
/// SIRQ Interrupt Configuration: the 8042's frame, and its second interrupt.
const KBC_FRAME: u8 = 1;
const SIRQ_SELECT: u8 = 1 << 7;

#[derive(Clone, Copy, Debug)]
pub(crate) enum KbcIrq {
    Keyboard,
    Aux,
}

pub(crate) struct Lpc {
    bars: [u32; LDNS.len()],
    controls: [bool; LDNS.len()],
    active: bool,
    serirq: bool,
    ec_irq: bool,
    clock_control: u8,
    /// SIRQ Interrupt Configuration, FFh: none (Table 5-9).
    sirq: [u8; 16],
}

impl Default for Lpc {
    fn default() -> Self {
        Self {
            bars: LDNS.map(|l| l.reset),
            controls: [false; LDNS.len()],
            active: false,
            serirq: false,
            ec_irq: false,
            clock_control: 0,
            sirq: [0xff; 16],
        }
    }
}

impl Lpc {
    pub fn owns(addr: u32) -> bool {
        matches!(
            addr,
            LPC_BUS_MONITOR | EC_SERIRQ | EC_CLOCK_CONTROL | ACTIVATE | DEVICE_MODE
        ) || (SIRQ..SIRQ + 16).contains(&addr)
            || LDNS
                .iter()
                .any(|l| l.bar == addr || l.control == Some(addr))
    }

    pub fn coverage(addr: u32) -> Coverage {
        match addr {
            LPC_BUS_MONITOR => Coverage::AssumedSuccess,
            _ => Coverage::StorageOnly,
        }
    }

    /// The interface answers the host: activated (§6.9), and with the
    /// handshake that the T480's 24 MHz LPC clock needs (§6.10.4).
    pub fn is_up(&self) -> bool {
        self.active && self.clock_control & HANDSHAKE != 0
    }

    /// Whether the 8042's interrupt `line` reaches the host's IRQ 1 or 12
    /// over SERIRQ (§5.7).
    pub fn routes(&self, line: KbcIrq) -> bool {
        let (irq, source) = match line {
            KbcIrq::Keyboard => (1, KBC_FRAME),
            KbcIrq::Aux => (12, SIRQ_SELECT | KBC_FRAME),
        };
        self.is_up() && self.serirq && self.sirq[irq] == source
    }

    /// The enable bit at `addr`, for the one-bit registers.
    fn flag(&mut self, addr: u32) -> Option<&mut bool> {
        match addr {
            ACTIVATE => Some(&mut self.active),
            _ => {
                let i = LDNS.iter().position(|l| l.control == Some(addr))?;
                Some(&mut self.controls[i])
            }
        }
    }

    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        if let Some(i) = LDNS.iter().position(|l| l.bar == addr) {
            return (size == 4).then_some(self.bars[i]);
        }
        match (addr, size) {
            // LRESET# and LPCPD# high: the board gives the EC its rails and
            // the host's reset together (not modeled apart).
            (LPC_BUS_MONITOR, 4) => Some(0),
            (EC_SERIRQ, 4) => Some(self.ec_irq.into()),
            (EC_CLOCK_CONTROL, 4) => Some(self.clock_control.into()),
            (DEVICE_MODE, 1) => Some(u32::from(self.serirq) << 2),
            (_, 1) if (SIRQ..SIRQ + 16).contains(&addr) => {
                Some(self.sirq[(addr - SIRQ) as usize].into())
            }
            (_, 1) => self.flag(addr).map(|f| u32::from(*f)),
            _ => None,
        }
    }

    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        if let Some(i) = LDNS.iter().position(|l| l.bar == addr) {
            if size == 4 {
                self.bars[i] = value & BAR_WRITABLE | LDNS[i].reset & !BAR_WRITABLE;
            }
            return size == 4;
        }
        match (addr, size) {
            (EC_SERIRQ, 4) if value <= 1 => self.ec_irq = value == 1,
            (EC_CLOCK_CONTROL, 4) if value <= 7 => self.clock_control = value as u8,
            (DEVICE_MODE, 1) if value & !4 == 0 => self.serirq = value != 0,
            (_, 1) if (SIRQ..SIRQ + 16).contains(&addr) => {
                self.sirq[(addr - SIRQ) as usize] = value as u8;
            }
            (_, 1) if value <= 1 => match self.flag(addr) {
                Some(flag) => *flag = value == 1,
                None => return false,
            },
            _ => return false,
        }
        true
    }
}
