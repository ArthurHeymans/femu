//! ARM GIC-400 (GICv2) interrupt controller for the ASPEED AST2600 (`0x4046_0000`).
//!
//! Distributor (`GICD`) lives at `+0x1000`; CPU interface (`GICC`) at `+0x2000`.
//! Supports 256 interrupt IDs: SGIs (0..16), PPIs (16..32), and SPIs (32..256).

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use femu_bus::{Device, Line, Width};

/// Total interrupt IDs supported (8 × 32 = 256).
pub const NUM_IRQS: usize = 256;
const WORDS: usize = NUM_IRQS / 32;
const SPURIOUS_IRQ: u32 = 1023;

/// ARMv7 Generic Timer PPI numbers on Cortex-A7.
pub const PPI_VIRT_TIMER: u32 = 27;
pub const PPI_PHYS_TIMER: u32 = 30;

/// AST2600 GIC SPI numbers (offset by +32 for GIC INTID).
pub const SPI_BASE: u32 = 32;
pub const IRQ_HACE: u32 = SPI_BASE + 4;
pub const IRQ_MAC1: u32 = SPI_BASE + 2;
pub const IRQ_MAC2: u32 = SPI_BASE + 3;
pub const IRQ_MAC3: u32 = SPI_BASE + 32;
pub const IRQ_MAC4: u32 = SPI_BASE + 33;
pub const IRQ_LPC: u32 = SPI_BASE + 35;
pub const IRQ_GPIO0: u32 = SPI_BASE + 40;
pub const IRQ_GPIO1: u32 = SPI_BASE + 11;
pub const IRQ_UART1: u32 = SPI_BASE + 47;
pub const IRQ_UART2: u32 = SPI_BASE + 48;
pub const IRQ_UART3: u32 = SPI_BASE + 49;
pub const IRQ_UART4: u32 = SPI_BASE + 50;
pub const IRQ_UART5: u32 = SPI_BASE + 8;
pub const IRQ_TIMER1: u32 = SPI_BASE + 16;
pub const IRQ_TIMER2: u32 = SPI_BASE + 17;
pub const IRQ_TIMER3: u32 = SPI_BASE + 18;
pub const IRQ_I2C_BASE: u32 = SPI_BASE + 110;
pub const IRQ_KCS1: u32 = SPI_BASE + 138;
pub const IRQ_KCS2: u32 = SPI_BASE + 139;
pub const IRQ_KCS3: u32 = SPI_BASE + 140;
pub const IRQ_KCS4: u32 = SPI_BASE + 141;

struct GicInner {
    /// A line or register changed since `best` was found.
    changed: Rc<Cell<bool>>,
    /// The interrupt the processor would get.
    best: Option<u32>,
    lines: Vec<Line>,
    wired: [u32; WORDS],
    dist_ctrl: u32,
    cpu_ctrl: u32,
    pmr: u32,
    bpr: u32,
    enable: [u32; WORDS],
    pending: [u32; WORDS],
    active: [u32; WORDS],
    group: [u32; WORDS],
    priority: [u8; NUM_IRQS],
    targets: [u8; NUM_IRQS],
    config: [u32; NUM_IRQS / 16],
}

impl GicInner {
    fn new() -> Self {
        let changed = Rc::new(Cell::new(true));
        let mut s = Self {
            lines: (0..NUM_IRQS)
                .map(|_| Line::with_flag(changed.clone()))
                .collect(),
            changed,
            best: None,
            wired: [0; WORDS],
            dist_ctrl: 0,
            cpu_ctrl: 0,
            pmr: 0,
            bpr: 0,
            enable: [0; WORDS],
            pending: [0; WORDS],
            active: [0; WORDS],
            group: [0; WORDS],
            priority: [0; NUM_IRQS],
            targets: [1; NUM_IRQS],
            config: [0; NUM_IRQS / 16],
        };
        s.reset();
        s
    }

    fn reset(&mut self) {
        self.changed.set(true);
        self.dist_ctrl = 0;
        self.cpu_ctrl = 0;
        self.pmr = 0;
        self.bpr = 0;
        self.enable = [0; WORDS];
        // SGIs (0..16) are always enabled in GICv2.
        self.enable[0] = 0x0000_ffff;
        self.pending = [0; WORDS];
        self.active = [0; WORDS];
        self.group = [0; WORDS];
        self.priority = [0; NUM_IRQS];
        self.targets = [1; NUM_IRQS];
        self.config = [0; NUM_IRQS / 16];
    }

    fn is_edge(&self, intid: usize) -> bool {
        if intid < 16 {
            return true;
        }
        let reg = self.config[intid / 16];
        ((reg >> ((intid % 16) * 2 + 1)) & 1) != 0
    }

    fn sample_lines(&mut self) {
        for word in 0..WORDS {
            let mut mask = self.wired[word];
            while mask != 0 {
                let bit_idx = mask.trailing_zeros() as usize;
                let bit = 1u32 << bit_idx;
                mask ^= bit;
                let intid = word * 32 + bit_idx;
                let line = &self.lines[intid];
                if self.is_edge(intid) {
                    if line.take_edge() {
                        self.pending[word] |= bit;
                    }
                } else if line.level() {
                    self.pending[word] |= bit;
                } else {
                    self.pending[word] &= !bit;
                }
            }
        }
    }

    fn highest_pending(&mut self) -> Option<u32> {
        if self.changed.replace(false) {
            self.best = self.find_highest_pending();
        }
        self.best
    }

    fn find_highest_pending(&mut self) -> Option<u32> {
        if (self.dist_ctrl & 3) == 0 || (self.cpu_ctrl & 3) == 0 {
            return None;
        }
        self.sample_lines();
        let mut best: Option<(u8, u32)> = None;
        let running_prio = self.running_priority();
        for word in 0..WORDS {
            let mut ready = self.pending[word] & self.enable[word] & !self.active[word];
            while ready != 0 {
                let bit_idx = ready.trailing_zeros() as usize;
                ready ^= 1u32 << bit_idx;
                let intid = word * 32 + bit_idx;
                if intid >= 32 && (self.targets[intid] & 1) == 0 {
                    continue;
                }
                let prio = self.priority[intid];
                if u32::from(prio) < self.pmr
                    && prio < running_prio
                    && best.is_none_or(|(bp, _)| prio < bp)
                {
                    best = Some((prio, intid as u32));
                }
            }
        }
        best.map(|(_, id)| id)
    }

    fn running_priority(&self) -> u8 {
        let mut best = 0xffu8;
        for word in 0..WORDS {
            let mut act = self.active[word];
            while act != 0 {
                let bit_idx = act.trailing_zeros() as usize;
                act ^= 1u32 << bit_idx;
                best = best.min(self.priority[word * 32 + bit_idx]);
            }
        }
        best
    }
}

/// Shared handle to a GIC-400 controller.
#[derive(Clone)]
pub struct Gic400 {
    inner: Rc<RefCell<GicInner>>,
}

impl Default for Gic400 {
    fn default() -> Self {
        Self::new()
    }
}

impl Gic400 {
    pub fn new() -> Self {
        Self {
            inner: Rc::new(RefCell::new(GicInner::new())),
        }
    }

    pub fn line(&self, intid: u32) -> Line {
        let idx = intid as usize;
        assert!(idx < NUM_IRQS, "GIC-400 INTID {intid} out of range");
        let mut g = self.inner.borrow_mut();
        g.wired[idx / 32] |= 1u32 << (idx % 32);
        g.lines[idx].clone()
    }

    pub fn distributor(&self) -> Gicd {
        Gicd {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn cpu_interface(&self) -> Gicc {
        Gicc {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn irq_pending(&self) -> bool {
        self.inner.borrow_mut().highest_pending().is_some()
    }

    pub fn reset(&self) {
        self.inner.borrow_mut().reset();
    }

    pub(crate) fn save_state(&self, out: &mut Vec<u8>) {
        use crate::snapshot::w32;
        let g = self.inner.borrow();
        w32(out, g.dist_ctrl);
        w32(out, g.cpu_ctrl);
        w32(out, g.pmr);
        w32(out, g.bpr);
        for arr in [&g.enable, &g.pending, &g.active, &g.group] {
            for &w in arr {
                w32(out, w);
            }
        }
        out.extend_from_slice(&g.priority);
        out.extend_from_slice(&g.targets);
        for &w in &g.config {
            w32(out, w);
        }
    }

    pub(crate) fn load_state(&self, data: &mut &[u8]) -> Result<(), String> {
        use crate::snapshot::r32;
        let mut g = self.inner.borrow_mut();
        g.changed.set(true);
        g.dist_ctrl = r32(data)?;
        g.cpu_ctrl = r32(data)?;
        g.pmr = r32(data)?;
        g.bpr = r32(data)?;
        for w in &mut g.enable {
            *w = r32(data)?;
        }
        for w in &mut g.pending {
            *w = r32(data)?;
        }
        for w in &mut g.active {
            *w = r32(data)?;
        }
        for w in &mut g.group {
            *w = r32(data)?;
        }
        if data.len() < NUM_IRQS * 2 {
            return Err("truncated GIC-400 priority/targets in snapshot".into());
        }
        g.priority.copy_from_slice(&data[..NUM_IRQS]);
        *data = &data[NUM_IRQS..];
        g.targets.copy_from_slice(&data[..NUM_IRQS]);
        *data = &data[NUM_IRQS..];
        for w in &mut g.config {
            *w = r32(data)?;
        }
        Ok(())
    }
}

/// GIC-400 Distributor MMIO device (`0x4046_1000`, 4 KiB).
pub struct Gicd {
    inner: Rc<RefCell<GicInner>>,
}

impl Device for Gicd {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut g = self.inner.borrow_mut();
        let aligned = (offset & !3) as usize;
        let word: u32 = match aligned {
            0x000 => g.dist_ctrl,
            // ITLinesNumber = 7 (256 IRQs), CPUNumber = 0 (1 CPU), SecurityExtn = 0
            0x004 => (WORDS as u32 - 1) & 0x1f,
            0x008 => 0x0200_143b, // ARM GIC-400 r0p1
            0x080..=0x09c => g.group[(aligned - 0x080) / 4],
            0x100..=0x11c | 0x180..=0x19c => g.enable[(aligned & 0x1c) / 4],
            0x200..=0x21c | 0x280..=0x29c => {
                g.sample_lines();
                g.pending[(aligned & 0x1c) / 4]
            }
            0x300..=0x31c | 0x380..=0x39c => g.active[(aligned & 0x1c) / 4],
            0x400..=0x4fc => {
                let base = aligned - 0x400;
                u32::from_le_bytes([
                    g.priority[base],
                    g.priority[base + 1],
                    g.priority[base + 2],
                    g.priority[base + 3],
                ])
            }
            0x800..=0x8fc => {
                let base = aligned - 0x800;
                u32::from_le_bytes([
                    g.targets[base],
                    g.targets[base + 1],
                    g.targets[base + 2],
                    g.targets[base + 3],
                ])
            }
            0xc00..=0xc3c => g.config[(aligned - 0xc00) / 4],
            // Peripheral ID2: ArchRev = 2 (GICv2)
            0xfe8 => 0x20,
            _ => 0,
        };
        let shift = (offset & 3) * 8;
        (u64::from(word) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut g = self.inner.borrow_mut();
        g.changed.set(true);
        let aligned = (offset & !3) as usize;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() << shift) as u32;
        let v = ((value << shift) as u32) & mask;
        match aligned {
            0x000 => g.dist_ctrl = (g.dist_ctrl & !mask) | (v & 3),
            0x080..=0x09c => {
                let idx = (aligned - 0x080) / 4;
                g.group[idx] = (g.group[idx] & !mask) | v;
            }
            0x100..=0x11c => {
                let idx = (aligned - 0x100) / 4;
                g.enable[idx] |= v;
            }
            0x180..=0x19c => {
                let idx = (aligned - 0x180) / 4;
                let clr = if idx == 0 { v & !0xffff } else { v };
                g.enable[idx] &= !clr;
            }
            0x200..=0x21c => {
                let idx = (aligned - 0x200) / 4;
                g.pending[idx] |= v;
            }
            0x280..=0x29c => {
                let idx = (aligned - 0x280) / 4;
                g.pending[idx] &= !v;
            }
            0x300..=0x31c => {
                let idx = (aligned - 0x300) / 4;
                g.active[idx] |= v;
            }
            0x380..=0x39c => {
                let idx = (aligned - 0x380) / 4;
                g.active[idx] &= !v;
            }
            0x400..=0x4fc => {
                let base = offset as usize - 0x400;
                for i in 0..width.bytes() as usize {
                    if base + i < NUM_IRQS {
                        g.priority[base + i] = ((value >> (i * 8)) & 0xf8) as u8;
                    }
                }
            }
            0x800..=0x8fc => {
                let base = offset as usize - 0x800;
                for i in 0..width.bytes() as usize {
                    if base + i >= 32 && base + i < NUM_IRQS {
                        g.targets[base + i] = ((value >> (i * 8)) & 0xff) as u8;
                    }
                }
            }
            0xc00..=0xc3c => {
                let idx = (aligned - 0xc00) / 4;
                if idx > 0 {
                    g.config[idx] = (g.config[idx] & !mask) | v;
                }
            }
            0xf00 => {
                // GICD_SGIR: TargetListFilter [25:24]: 0 = CPUTargetList [23:16], 1 = others, 2 = self
                let filter = (value >> 24) & 3;
                let target_list = (value >> 16) & 0xff;
                let targets_cpu0 = match filter {
                    0 => (target_list & 1) != 0,
                    2 => true,
                    _ => false,
                };
                if targets_cpu0 {
                    let intid = (value & 0xf) as usize;
                    g.pending[0] |= 1u32 << intid;
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.inner.borrow_mut().reset();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset & !3 {
            0x000 => "gicd_ctlr".into(),
            0x004 => "gicd_typer".into(),
            0x008 => "gicd_iidr".into(),
            0x100..=0x11c => format!("gicd_isenabler[{}]", (offset - 0x100) / 4),
            0x180..=0x19c => format!("gicd_icenabler[{}]", (offset - 0x180) / 4),
            _ => format!("gicd_{:#x}", offset & !3),
        })
    }
}

/// GIC-400 CPU Interface MMIO device (`0x4046_2000`, 8 KiB).
pub struct Gicc {
    inner: Rc<RefCell<GicInner>>,
}

impl Device for Gicc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let mut g = self.inner.borrow_mut();
        match offset & !3 {
            0x000 => u64::from(g.cpu_ctrl),
            0x004 => u64::from(g.pmr),
            0x008 => u64::from(g.bpr),
            0x00c => {
                // GICC_IAR: acknowledge highest-priority pending IRQ
                if let Some(intid) = g.highest_pending() {
                    g.changed.set(true);
                    let idx = intid as usize;
                    g.active[idx / 32] |= 1u32 << (idx % 32);
                    if g.is_edge(idx) {
                        g.pending[idx / 32] &= !(1u32 << (idx % 32));
                    }
                    u64::from(intid)
                } else {
                    u64::from(SPURIOUS_IRQ)
                }
            }
            0x014 => u64::from(g.running_priority()),
            0x018 => u64::from(g.highest_pending().unwrap_or(SPURIOUS_IRQ)),
            0x0fc => 0x0202_143b,
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let mut g = self.inner.borrow_mut();
        g.changed.set(true);
        let v = value as u32;
        match offset & !3 {
            0x000 => g.cpu_ctrl = v & 0x3,
            0x004 => g.pmr = v & 0xf8,
            0x008 => g.bpr = v & 0x7,
            0x010 => {
                // GICC_EOIR: clear active bit
                let intid = (v & 0x3ff) as usize;
                if intid < NUM_IRQS {
                    g.active[intid / 32] &= !(1u32 << (intid % 32));
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {}

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset & !3 {
            0x000 => "gicc_ctlr".into(),
            0x004 => "gicc_pmr".into(),
            0x00c => "gicc_iar".into(),
            0x010 => "gicc_eoir".into(),
            _ => format!("gicc_{:#x}", offset & !3),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spi_acknowledge_and_eoi_round_trip() {
        let gic = Gic400::new();
        let mut gicd = gic.distributor();
        let mut gicc = gic.cpu_interface();
        let line = gic.line(IRQ_UART5);

        gicd.write(0x000, Width::B4, 1); // enable GICD
        gicc.write(0x004, Width::B4, 0xf0); // PMR = 0xf0
        gicc.write(0x000, Width::B4, 1); // enable GICC
        let word = (IRQ_UART5 / 32) as u64;
        let bit = 1u64 << (IRQ_UART5 % 32);
        gicd.write(0x100 + word * 4, Width::B4, bit);

        assert!(!gic.irq_pending());
        line.set(true);
        assert!(gic.irq_pending());
        assert_eq!(gicc.read(0x00c, Width::B4), u64::from(IRQ_UART5));
        assert!(!gic.irq_pending()); // active, so masked until EOI
        line.set(false);
        gicc.write(0x010, Width::B4, u64::from(IRQ_UART5));
        assert!(!gic.irq_pending());
        assert_eq!(gicc.read(0x00c, Width::B4), u64::from(SPURIOUS_IRQ));
    }
}
