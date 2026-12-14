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

impl KcsInner {
    fn update_bmc_irq(&self) {
        let pending = self.bmc_irq_enable && (self.str_reg & KCS_STR_IBF != 0);
        self.bmc_irq.set(pending);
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
        }
    }

    pub fn bmc_side(&self) -> KcsBmcSide {
        KcsBmcSide {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn take_events(&self) -> Vec<String> {
        std::mem::take(&mut self.inner.borrow_mut().events)
    }
}

/// Host-side KCS I/O port device: offset 0 = Data (ODR/IDR), offset 1 = Cmd/Status.
pub struct KcsHostSide {
    inner: Rc<RefCell<KcsInner>>,
}

impl KcsHostSide {
    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.inner.borrow_mut().events)
    }
}

impl Device for KcsHostSide {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let mut s = self.inner.borrow_mut();
        match offset {
            0 => {
                let v = s.odr;
                s.str_reg &= !KCS_STR_OBF;
                u64::from(v)
            }
            1 => u64::from(s.str_reg),
            _ => 0xff,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let mut s = self.inner.borrow_mut();
        let byte = value as u8;
        match offset {
            0 => {
                s.idr = byte;
                s.str_reg = (s.str_reg & !KCS_STR_CMD_DATA) | KCS_STR_IBF;
                s.events.push(format!("KCS host->bmc DATA {byte:#04x}"));
                s.update_bmc_irq();
            }
            1 => {
                s.idr = byte;
                s.str_reg |= KCS_STR_CMD_DATA | KCS_STR_IBF;
                s.events.push(format!("KCS host->bmc CMD  {byte:#04x}"));
                s.update_bmc_irq();
            }
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("kcs_data".into()),
            1 => Some("kcs_cmd_status".into()),
            _ => None,
        }
    }

    fn reset(&mut self) {
        let mut s = self.inner.borrow_mut();
        s.idr = 0;
        s.odr = 0;
        s.str_reg = 0;
        s.update_bmc_irq();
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
        s.events.push(format!("KCS bmc->host ODR  {byte:#04x}"));
    }

    pub fn read_str(&self) -> u8 {
        self.inner.borrow().str_reg
    }

    /// BMC updates status bits (typically S1:S0, OEM1/2, SMS_ATN; OBF/IBF/C_D are hardware-managed,
    /// though AST2500 allows BMC software to write S1:S0/SMS_ATN/OEM bits and clear/set OBF if needed).
    pub fn write_str(&mut self, byte: u8) {
        let mut s = self.inner.borrow_mut();
        // Preserve hardware IBF and C/D bits; allow BMC to set S1, S0, OEM2, OEM1, SMS_ATN, OBF.
        let hw_mask = KCS_STR_IBF | KCS_STR_CMD_DATA;
        s.str_reg = (s.str_reg & hw_mask) | (byte & !hw_mask);
        s.update_bmc_irq();
    }

    pub fn set_irq_enable(&mut self, enable: bool) {
        let mut s = self.inner.borrow_mut();
        s.bmc_irq_enable = enable;
        s.update_bmc_irq();
    }

    pub fn ibf_pending(&self) -> bool {
        self.inner.borrow().str_reg & KCS_STR_IBF != 0
    }
}
