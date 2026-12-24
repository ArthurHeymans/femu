//! Shared dual-ended IPMI KCS hardware channel linking a host LPC I/O port
//! pair (e.g. `0xca2`/`0xca3`) to a BMC LPC KCS register block (IDR/ODR/STR).

use std::cell::RefCell;
use std::rc::Rc;

use femu_bus::{Device, Line, Width};

/// Status register bits shared by host and BMC (IPMI 2.0 §9.2 / AST2500 LPC STR).
pub const KCS_STR_OBF: u8 = 1 << 0;
pub const KCS_STR_IBF: u8 = 1 << 1;
pub const KCS_STR_SMS_ATN: u8 = 1 << 2;
pub const KCS_STR_CMD_DATA: u8 = 1 << 3;

/// IPMI KCS interface state encoded in STR bits `[7:6]` (S1:S0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KcsState {
    Idle = 0,
    Read = 1,
    Write = 2,
    Error = 3,
}

impl KcsState {
    pub fn from_str_reg(str_reg: u8) -> Self {
        match (str_reg >> 6) & 0x3 {
            0 => Self::Idle,
            1 => Self::Read,
            2 => Self::Write,
            _ => Self::Error,
        }
    }
}

struct KcsInner {
    /// Input Data Register (written by host, read by BMC).
    idr: u8,
    /// Output Data Register (written by BMC, read by host).
    odr: u8,
    /// Status register (OBF, IBF, SMS_ATN, C/D, OEM1, OEM2, S0, S1).
    str_reg: u8,
    /// Whether BMC has enabled IBF interrupt delivery.
    bmc_irq_enable: bool,
    /// Interrupt line to the BMC's LPC controller.
    bmc_irq: Line,
    /// High-level trace events for host/BMC interaction debugging.
    events: Vec<String>,
}

const MAX_KCS_EVENTS: usize = 4096;

impl KcsInner {
    fn update_bmc_irq(&self) {
        let pending = self.bmc_irq_enable && (self.str_reg & KCS_STR_IBF != 0);
        self.bmc_irq.set(pending);
    }

    fn push_event(&mut self, build: impl FnOnce() -> String) {
        if self.events.len() < MAX_KCS_EVENTS {
            self.events.push(build());
        }
    }

    fn reset(&mut self) {
        self.idr = 0;
        self.odr = 0;
        self.str_reg = 0;
        self.bmc_irq_enable = false;
        self.events.clear();
        self.update_bmc_irq();
    }
}

/// Shared handle to a KCS channel; split into [`KcsHostSide`] and [`KcsBmcSide`].
#[derive(Clone)]
pub struct KcsChannel {
    inner: Rc<RefCell<KcsInner>>,
}

impl KcsChannel {
    pub fn new(bmc_irq: Line) -> Self {
        Self {
            inner: Rc::new(RefCell::new(KcsInner {
                idr: 0,
                odr: 0,
                str_reg: 0,
                bmc_irq_enable: false,
                bmc_irq,
                events: Vec::new(),
            })),
        }
    }

    pub fn host_side(&self) -> KcsHostSide {
        KcsHostSide {
            inner: Rc::clone(&self.inner),
            spacing: 1,
        }
    }

    pub fn host_side_spaced(&self, spacing: u64) -> KcsHostSide {
        KcsHostSide {
            inner: Rc::clone(&self.inner),
            spacing,
        }
    }

    pub fn bmc_side(&self) -> KcsBmcSide {
        KcsBmcSide {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn is_active(&self) -> bool {
        let s = self.inner.borrow();
        (s.str_reg & KCS_STR_IBF) != 0 || (s.str_reg & 0xc0) == 0x40 || (s.str_reg & 0xc0) == 0x80
    }
}

/// Host-side KCS I/O port device: offset 0 = Data (ODR/IDR), offset `spacing` = Cmd/Status.
pub struct KcsHostSide {
    inner: Rc<RefCell<KcsInner>>,
    spacing: u64,
}

impl KcsHostSide {
    pub fn with_spacing(mut self, spacing: u64) -> Self {
        self.spacing = spacing;
        self
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.inner.borrow_mut().events)
    }
}

impl Device for KcsHostSide {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let mut s = self.inner.borrow_mut();
        if offset == 0 {
            let v = s.odr;
            s.str_reg &= !KCS_STR_OBF;
            u64::from(v)
        } else if offset == self.spacing {
            u64::from(s.str_reg)
        } else {
            0xff
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let mut s = self.inner.borrow_mut();
        let byte = value as u8;
        if offset == 0 {
            s.idr = byte;
            s.str_reg = (s.str_reg & !KCS_STR_CMD_DATA) | KCS_STR_IBF;
            s.push_event(|| format!("KCS host->bmc DATA {byte:#04x}"));
            s.update_bmc_irq();
        } else if offset == self.spacing {
            s.idr = byte;
            s.str_reg |= KCS_STR_CMD_DATA | KCS_STR_IBF;
            s.push_event(|| format!("KCS host->bmc CMD  {byte:#04x}"));
            s.update_bmc_irq();
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        if offset == 0 {
            Some("kcs_data".into())
        } else if offset == self.spacing {
            Some("kcs_cmd_status".into())
        } else {
            None
        }
    }

    fn reset(&mut self) {
        self.inner.borrow_mut().reset();
    }
}

/// BMC-side KCS register handle (used by AST2500 LPC controller).
pub struct KcsBmcSide {
    inner: Rc<RefCell<KcsInner>>,
}

impl KcsBmcSide {
    /// Reading IDR clears IBF and deasserts the BMC IBF interrupt.
    pub fn read_idr(&mut self) -> u8 {
        let mut s = self.inner.borrow_mut();
        let v = s.idr;
        s.str_reg &= !KCS_STR_IBF;
        s.update_bmc_irq();
        v
    }

    /// Writing ODR sets OBF so the host can read the response byte.
    pub fn write_odr(&mut self, byte: u8) {
        let mut s = self.inner.borrow_mut();
        s.odr = byte;
        s.str_reg |= KCS_STR_OBF;
        s.push_event(|| format!("KCS bmc->host ODR  {byte:#04x}"));
    }

    pub fn read_str(&self) -> u8 {
        self.inner.borrow().str_reg
    }

    /// BMC updates status bits (S1:S0, OEM1/2, SMS_ATN).
    ///
    /// Hardware-managed bits (`OBF`, `IBF`, `C/D`) are preserved so a BMC read-modify-write
    /// of STR cannot re-assert `OBF` after the host has already consumed `ODR`.
    pub fn write_str(&mut self, byte: u8) {
        let mut s = self.inner.borrow_mut();
        let hw_mask = KCS_STR_OBF | KCS_STR_IBF | KCS_STR_CMD_DATA;
        s.str_reg = (s.str_reg & hw_mask) | (byte & !hw_mask);
        s.update_bmc_irq();
    }

    pub fn state(&self) -> KcsState {
        KcsState::from_str_reg(self.inner.borrow().str_reg)
    }

    /// True while a host-BMC transaction is actively progressing (IBF set, or Read/Write state).
    /// Deliberately false in `Error` state so a stuck error never throttles the host.
    pub fn is_active(&self) -> bool {
        let str_reg = self.inner.borrow().str_reg;
        (str_reg & KCS_STR_IBF != 0)
            || matches!(
                KcsState::from_str_reg(str_reg),
                KcsState::Read | KcsState::Write
            )
    }

    pub fn set_irq_enable(&mut self, enable: bool) {
        let mut s = self.inner.borrow_mut();
        s.bmc_irq_enable = enable;
        s.update_bmc_irq();
    }

    pub fn save_state(&self, out: &mut Vec<u8>) {
        let s = self.inner.borrow();
        out.extend_from_slice(&[s.idr, s.odr, s.str_reg, u8::from(s.bmc_irq_enable)]);
    }

    pub fn load_state(&mut self, data: &mut &[u8]) -> Result<(), String> {
        if data.len() < 4 {
            return Err("truncated KCS state in snapshot".into());
        }
        let mut s = self.inner.borrow_mut();
        s.idr = data[0];
        s.odr = data[1];
        s.str_reg = data[2];
        s.bmc_irq_enable = data[3] != 0;
        *data = &data[4..];
        s.update_bmc_irq();
        Ok(())
    }

    pub fn reset(&mut self) {
        self.inner.borrow_mut().reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bmc_str_rmw_cannot_reassert_obf_after_host_reads_odr() {
        let ch = KcsChannel::new(Line::new());
        let mut host = ch.host_side();
        let mut bmc = ch.bmc_side();

        bmc.write_odr(0x2c);
        let snap = bmc.read_str();
        assert_ne!(snap & KCS_STR_OBF, 0);

        // Host reads ODR, clearing OBF, before BMC writes back modified STR.
        assert_eq!(host.read(0, Width::B1), 0x2c);
        assert_eq!(host.read(1, Width::B1) as u8 & KCS_STR_OBF, 0);

        // BMC updates S1:S0 using its pre-read snapshot; OBF must remain clear.
        bmc.write_str((snap & 0x3f) | ((KcsState::Read as u8) << 6));
        assert_eq!(host.read(1, Width::B1) as u8 & KCS_STR_OBF, 0);
        assert_eq!(bmc.state(), KcsState::Read);
    }
}
