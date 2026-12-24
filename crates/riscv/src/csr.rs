//! Machine-mode control and status registers of the Ibex.

/// Interrupt inputs, numbered as in `mcause`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interrupt {
    Software,
    Timer,
    External,
    /// One of the fifteen fast local interrupts.
    Fast(u8),
}

impl Interrupt {
    pub const fn code(self) -> u32 {
        match self {
            Self::Software => 3,
            Self::Timer => 7,
            Self::External => 11,
            Self::Fast(n) => 16 + n as u32,
        }
    }
}

/// The interrupts `mie` can enable: software, timer, external and fast.
const MIE_MASK: u32 = 0x7fff_0888;

const MSTATUS_MIE: u32 = 1 << 3;
const MSTATUS_MPIE: u32 = 1 << 7;
/// `MPP` reads as machine mode: nothing runs in user mode here.
const MSTATUS_MPP: u32 = 3 << 11;

/// RV32IMC with user mode.
const MISA: u32 = 1 << 30 | 1 << 20 | 1 << 12 | 1 << 8 | 1 << 2;
/// The open-source architecture ID of Ibex.
const MARCHID_IBEX: u32 = 22;

const PMP_ENTRIES: usize = 16;

pub struct Csrs {
    mie_global: bool,
    mpie: bool,
    pub mie: u32,
    mtvec: u32,
    mscratch: u32,
    pub mepc: u32,
    pub mcause: u32,
    pub mtval: u32,
    mcountinhibit: u32,
    cpuctrl: u32,
    pmpcfg: [u32; PMP_ENTRIES / 4],
    pmpaddr: [u32; PMP_ENTRIES],
    /// `mcycle` and `minstret`. Ibex retires close to one instruction per
    /// cycle, so both count instructions.
    cycles: u64,
    retired: u64,
}

/// What went wrong with a CSR access.
pub enum CsrError {
    /// The core has no such register: an illegal instruction.
    Illegal,
    /// The register exists, but this model does not act on the value.
    Unmodelled(&'static str),
}

impl Csrs {
    pub fn new(vectors: u32) -> Self {
        Self {
            mie_global: false,
            mpie: false,
            mie: 0,
            mtvec: vectors & !0xff,
            mscratch: 0,
            mepc: 0,
            mcause: 0,
            mtval: 0,
            mcountinhibit: 0,
            cpuctrl: 0,
            pmpcfg: [0; PMP_ENTRIES / 4],
            pmpaddr: [0; PMP_ENTRIES],
            cycles: 0,
            retired: 0,
        }
    }

    /// Counts an instruction, unless `mcountinhibit` stops the counters.
    pub fn count(&mut self) {
        self.cycles += u64::from(self.mcountinhibit & 1 << 0 == 0);
        self.retired += u64::from(self.mcountinhibit & 1 << 2 == 0);
    }

    /// The interrupt to take now, given the inputs in `mip`.
    pub fn deliverable(&self, mip: u32) -> Option<u32> {
        let ready = mip & self.mie;
        if !self.mie_global || ready == 0 {
            return None;
        }
        // Fast interrupts come first, lowest number first, then external,
        // software and timer.
        let fast = ready & 0x7fff_0000;
        if fast != 0 {
            return Some(fast.trailing_zeros());
        }
        [Interrupt::External, Interrupt::Software, Interrupt::Timer]
            .into_iter()
            .map(Interrupt::code)
            .find(|code| ready & 1 << code != 0)
    }

    /// Enters a handler and returns its address.
    pub fn enter(&mut self, pc: u32, cause: u32, interrupt: bool, value: u32) -> u32 {
        self.mepc = pc;
        self.mcause = cause | u32::from(interrupt) << 31;
        self.mtval = value;
        self.mpie = self.mie_global;
        self.mie_global = false;
        self.mtvec + if interrupt { 4 * cause } else { 0 }
    }

    /// `mret`. Returns the address to go on at.
    pub fn leave(&mut self) -> u32 {
        self.mie_global = self.mpie;
        self.mpie = true;
        self.mepc
    }

    pub fn read(&self, csr: u16, mip: u32) -> Result<u32, CsrError> {
        Ok(match csr {
            0x300 => {
                MSTATUS_MPP
                    | if self.mie_global { MSTATUS_MIE } else { 0 }
                    | if self.mpie { MSTATUS_MPIE } else { 0 }
            }
            0x301 => MISA,
            0x304 => self.mie,
            // Ibex has vectored mode only.
            0x305 => self.mtvec | 1,
            // mcounteren, menvcfg, mstatush, menvcfgh, mseccfg and mseccfgh
            0x306 | 0x30a | 0x310 | 0x31a | 0x747 | 0x757 => 0,
            0x320 => self.mcountinhibit,
            // Event selectors and counters of the unused performance monitors
            0x323..=0x33f | 0xb03..=0xb1f | 0xb83..=0xb9f => 0,
            0x340 => self.mscratch,
            0x341 => self.mepc,
            0x342 => self.mcause,
            0x343 => self.mtval,
            0x344 => mip,
            0x3a0..=0x3a3 => self.pmpcfg[usize::from(csr - 0x3a0)],
            0x3b0..=0x3bf => self.pmpaddr[usize::from(csr - 0x3b0)],
            0x7c0 => self.cpuctrl,
            0x7c1 => 0,
            0xb00 | 0xc00 => self.cycles as u32,
            0xb02 | 0xc02 => self.retired as u32,
            0xb80 | 0xc80 => (self.cycles >> 32) as u32,
            0xb82 | 0xc82 => (self.retired >> 32) as u32,
            0xf11 | 0xf13 | 0xf14 | 0xf15 => 0,
            0xf12 => MARCHID_IBEX,
            _ => return Err(CsrError::Illegal),
        })
    }

    pub fn write(&mut self, csr: u16, value: u32) -> Result<(), CsrError> {
        match csr {
            0x300 => {
                self.mie_global = value & MSTATUS_MIE != 0;
                self.mpie = value & MSTATUS_MPIE != 0;
                if value & MSTATUS_MPP != MSTATUS_MPP {
                    return Err(CsrError::Unmodelled("user mode through mstatus.MPP"));
                }
            }
            0x304 => self.mie = value & MIE_MASK,
            0x305 => self.mtvec = value & !0xff,
            0x320 => self.mcountinhibit = value,
            0x340 => self.mscratch = value,
            0x341 => self.mepc = value & !1,
            0x342 => self.mcause = value,
            0x343 => self.mtval = value,
            0x3a0..=0x3a3 => {
                // Every entry has its address-matching mode in bits 4:3.
                if value & 0x1818_1818 != 0 {
                    return Err(CsrError::Unmodelled("an active PMP entry"));
                }
                self.pmpcfg[usize::from(csr - 0x3a0)] = value;
            }
            0x3b0..=0x3bf => self.pmpaddr[usize::from(csr - 0x3b0)] = value,
            0x7c0 => self.cpuctrl = value,
            0xb00 => set_low(&mut self.cycles, value),
            0xb02 => set_low(&mut self.retired, value),
            0xb80 => set_high(&mut self.cycles, value),
            0xb82 => set_high(&mut self.retired, value),
            0x301 | 0x306 | 0x30a | 0x310 | 0x31a | 0x323..=0x33f | 0x344 => {}
            0x747 | 0x757 | 0x7c1 | 0xb03..=0xb1f | 0xb83..=0xb9f => {}
            _ => return Err(CsrError::Illegal),
        }
        Ok(())
    }
}

fn set_low(counter: &mut u64, value: u32) {
    *counter = *counter & !0xffff_ffff | u64::from(value);
}

fn set_high(counter: &mut u64, value: u32) {
    *counter = *counter & 0xffff_ffff | u64::from(value) << 32;
}
