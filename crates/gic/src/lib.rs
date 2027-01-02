//! ARM GIC-400 (GICv2) interrupt controller.
//!
//! Distributor (`GICD`) lives at `+0x1000`; CPU interface (`GICC`) at `+0x2000`.
//! Supports 256 interrupt IDs: SGIs (0..16), PPIs (16..32), and SPIs (32..256).

#![forbid(unsafe_code)]

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use femu_bus::{Device, Line, Width};

/// Total interrupt IDs supported (8 × 32 = 256).
pub const NUM_IRQS: usize = 256;
const WORDS: usize = NUM_IRQS / 32;
const SPURIOUS_IRQ: u32 = 1023;
/// The interrupt ID of the first shared peripheral interrupt.
pub const SPI_BASE: u32 = 32;

/// PPI numbers of the Generic Timer of a Cortex-A core.
pub const PPI_VIRT_TIMER: u32 = 27;
pub const PPI_PHYS_TIMER: u32 = 30;

/// What software gets to see through a set of registers.
#[derive(Clone, Copy, PartialEq, Eq)]
enum View {
    /// Built without the Security Extensions, or nobody uses them: everyone
    /// sees all interrupts.
    Everything,
    Secure,
    NonSecure,
}

impl View {
    /// Whether this is non-secure software, which sees less.
    fn restricted(self) -> bool {
        self == Self::NonSecure
    }

    fn has_security(self) -> bool {
        self != Self::Everything
    }

    /// What non-secure software sees where this is what secure software does.
    fn without_secure(self) -> Self {
        match self {
            Self::Everything => Self::Everything,
            Self::Secure | Self::NonSecure => Self::NonSecure,
        }
    }

    /// A priority as software sees it. Non-secure software has the lower half
    /// of the range and sees it as all of it.
    fn shown_priority(self, priority: u8) -> u8 {
        match self.restricted() {
            true if priority < 0x80 => 0,
            true => priority << 1,
            false => priority,
        }
    }

    fn stored_priority(self, shown: u8) -> u8 {
        let kept = shown & 0xf8;
        if self.restricted() {
            0x80 | kept >> 1
        } else {
            kept
        }
    }

    /// `GICD_CTLR` or `GICC_CTLR` as software sees it: non-secure software finds
    /// the enable of group 1 at bit 0.
    fn shown_control(self, value: u32) -> u32 {
        if self.restricted() {
            value >> 1 & 1 | (value & SPLIT_END_NON_SECURE) >> 1
        } else {
            value
        }
    }

    fn merged_control(self, old: u32, written: u32) -> u32 {
        if self.restricted() {
            let mine = ENABLE_GROUP1 | SPLIT_END_NON_SECURE;
            old & !mine | (written & 1) << 1 | (written & SPLIT_END_SECURE) << 1
        } else {
            written
        }
    }
}

/// What the CPU interface asks the processor for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Signals {
    pub irq: bool,
    pub fiq: bool,
}

/// Enables in `GICD_CTLR` and `GICC_CTLR`, as secure software sees them.
const ENABLE_GROUP0: u32 = 1 << 0;
const ENABLE_GROUP1: u32 = 1 << 1;
/// `GICC_CTLR`: secure software acknowledges group 1 like group 0.
const ACKNOWLEDGE_GROUP1: u32 = 1 << 2;
/// `GICC_CTLR`: group 0 interrupts are FIQs.
const FIQ_ENABLE: u32 = 1 << 3;
/// `GICC_CTLR`: the end of an interrupt leaves it active, for each view.
const SPLIT_END_SECURE: u32 = 1 << 9;
const SPLIT_END_NON_SECURE: u32 = 1 << 10;
/// What non-secure software reads for an interrupt that is not for it, and
/// secure software for one that it has to take as non-secure.
const GROUP1_PENDING: u32 = 1022;

struct GicInner {
    /// Built with the Security Extensions.
    has_security: bool,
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
    /// Active ones whose priority no longer counts.
    dropped: [u32; WORDS],
    group: [u32; WORDS],
    priority: [u8; NUM_IRQS],
    targets: [u8; NUM_IRQS],
    config: [u32; NUM_IRQS / 16],
}

impl GicInner {
    fn new(has_security: bool) -> Self {
        let changed = Rc::new(Cell::new(true));
        let mut s = Self {
            has_security,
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
            dropped: [0; WORDS],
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
        self.dropped = [0; WORDS];
        self.group = [0; WORDS];
        self.priority = [0; NUM_IRQS];
        self.targets = [1; NUM_IRQS];
        self.config = [0; NUM_IRQS / 16];
    }

    fn is_group1(&self, intid: usize) -> bool {
        self.group[intid / 32] >> (intid % 32) & 1 != 0
    }

    /// The interrupts of `word` that `view` has.
    fn visible(&self, view: View, word: usize) -> u32 {
        if view.restricted() {
            self.group[word]
        } else {
            u32::MAX
        }
    }

    /// Whether `view` has interrupt `intid`.
    fn sees(&self, view: View, intid: usize) -> bool {
        !view.restricted() || self.is_group1(intid)
    }

    /// The same for `word` of the configuration, with two bits for each.
    fn visible_config(&self, view: View, word: usize) -> u32 {
        (0..16)
            .filter(|n| self.sees(view, 16 * word + n))
            .fold(0, |bits, n| bits | 3 << (2 * n))
    }

    /// Whether the group of an interrupt is on at both ends.
    fn group_enabled(&self, intid: usize) -> bool {
        let both = self.dist_ctrl & self.cpu_ctrl;
        match self.has_security {
            false => self.dist_ctrl & 3 != 0 && self.cpu_ctrl & 3 != 0,
            true if self.is_group1(intid) => both & ENABLE_GROUP1 != 0,
            true => both & ENABLE_GROUP0 != 0,
        }
    }

    fn signals(&mut self) -> Signals {
        let Some(intid) = self.highest_pending() else {
            return Signals::default();
        };
        let fiq =
            self.has_security && !self.is_group1(intid as usize) && self.cpu_ctrl & FIQ_ENABLE != 0;
        Signals { irq: !fiq, fiq }
    }

    /// What an acknowledge register shows of the highest pending interrupt.
    fn acknowledgeable(&mut self, view: View) -> Result<u32, u32> {
        let intid = self.highest_pending().ok_or(SPURIOUS_IRQ)?;
        match (view, self.is_group1(intid as usize)) {
            (View::NonSecure, false) => Err(SPURIOUS_IRQ),
            (View::Secure, true) if self.cpu_ctrl & ACKNOWLEDGE_GROUP1 == 0 => Err(GROUP1_PENDING),
            _ => Ok(intid),
        }
    }

    /// Whether the end of an interrupt leaves it active until `GICC_DIR`.
    fn splits_end(&self, view: View) -> bool {
        let bit = match view {
            View::NonSecure => SPLIT_END_NON_SECURE,
            _ => SPLIT_END_SECURE,
        };
        self.cpu_ctrl & bit != 0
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
        self.sample_lines();
        let mut best: Option<(u8, u32)> = None;
        let running_prio = self.running_priority();
        for word in 0..WORDS {
            let mut ready = self.pending[word] & self.enable[word] & !self.active[word];
            while ready != 0 {
                let bit_idx = ready.trailing_zeros() as usize;
                ready ^= 1u32 << bit_idx;
                let intid = word * 32 + bit_idx;
                if intid >= 32 && (self.targets[intid] & 1) == 0 || !self.group_enabled(intid) {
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
            let mut act = self.active[word] & !self.dropped[word];
            while act != 0 {
                let bit_idx = act.trailing_zeros() as usize;
                act ^= 1u32 << bit_idx;
                best = best.min(self.priority[word * 32 + bit_idx]);
            }
        }
        best
    }
}

fn w32(out: &mut Vec<u8>, word: u32) {
    out.extend_from_slice(&word.to_le_bytes());
}

fn r32(data: &mut &[u8]) -> Result<u32, String> {
    let (word, rest) = data
        .split_first_chunk()
        .ok_or("truncated GIC-400 state in snapshot")?;
    *data = rest;
    Ok(u32::from_le_bytes(*word))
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
            inner: Rc::new(RefCell::new(GicInner::new(false))),
        }
    }

    /// A controller with the Security Extensions.
    pub fn with_security() -> Self {
        let inner = GicInner::new(true);
        Self {
            inner: Rc::new(RefCell::new(inner)),
        }
    }

    /// What secure software sees, or everyone without the Security Extensions.
    fn full_view(&self) -> View {
        match self.inner.borrow().has_security {
            true => View::Secure,
            false => View::Everything,
        }
    }

    pub fn signals(&self) -> Signals {
        self.inner.borrow_mut().signals()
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
            view: self.full_view(),
        }
    }

    pub fn cpu_interface(&self) -> Gicc {
        Gicc {
            inner: Rc::clone(&self.inner),
            view: self.full_view(),
        }
    }

    pub fn irq_pending(&self) -> bool {
        self.inner.borrow_mut().highest_pending().is_some()
    }

    pub fn reset(&self) {
        self.inner.borrow_mut().reset();
    }

    pub fn save_state(&self, out: &mut Vec<u8>) {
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

    pub fn load_state(&self, data: &mut &[u8]) -> Result<(), String> {
        let mut g = self.inner.borrow_mut();
        g.changed.set(true);
        // Not in the snapshot: only a controller with security has any.
        g.dropped = [0; WORDS];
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

/// GIC-400 Distributor MMIO device.
pub struct Gicd {
    inner: Rc<RefCell<GicInner>>,
    view: View,
}

impl Gicd {
    /// The same registers as non-secure software sees them.
    pub fn into_non_secure(self) -> Self {
        let view = self.view.without_secure();
        Self { view, ..self }
    }
}

impl Device for Gicd {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let view = self.view;
        let mut g = self.inner.borrow_mut();
        let aligned = (offset & !3) as usize;
        let word: u32 = match aligned {
            0x000 => view.shown_control(g.dist_ctrl) & 3,
            // ITLinesNumber = 7 (256 IRQs), CPUNumber = 0 (1 CPU), SecurityExtn
            0x004 => (WORDS as u32 - 1) & 0x1f | u32::from(view.has_security()) << 10,
            0x008 => 0x0200_143b, // ARM GIC-400 r0p1
            0x080..=0x09c if view.restricted() => 0,
            0x080..=0x09c => g.group[(aligned - 0x080) / 4],
            0x100..=0x11c | 0x180..=0x19c => {
                let n = (aligned & 0x1c) / 4;
                g.enable[n] & g.visible(view, n)
            }
            0x200..=0x21c | 0x280..=0x29c => {
                g.sample_lines();
                let n = (aligned & 0x1c) / 4;
                g.pending[n] & g.visible(view, n)
            }
            0x300..=0x31c | 0x380..=0x39c => {
                let n = (aligned & 0x1c) / 4;
                g.active[n] & g.visible(view, n)
            }
            0x400..=0x4fc => {
                let base = aligned - 0x400;
                u32::from_le_bytes(std::array::from_fn(|i| match g.sees(view, base + i) {
                    true => view.shown_priority(g.priority[base + i]),
                    false => 0,
                }))
            }
            0x800..=0x8fc => {
                let base = aligned - 0x800;
                u32::from_le_bytes(std::array::from_fn(|i| match g.sees(view, base + i) {
                    true => g.targets[base + i],
                    false => 0,
                }))
            }
            0xc00..=0xc3c => {
                let n = (aligned - 0xc00) / 4;
                g.config[n] & g.visible_config(view, n)
            }
            // Peripheral ID2: ArchRev = 2 (GICv2)
            0xfe8 => 0x20,
            _ => 0,
        };
        let shift = (offset & 3) * 8;
        (u64::from(word) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let view = self.view;
        let mut g = self.inner.borrow_mut();
        g.changed.set(true);
        let aligned = (offset & !3) as usize;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() << shift) as u32;
        let v = ((value << shift) as u32) & mask;
        match aligned {
            0x000 => g.dist_ctrl = view.merged_control(g.dist_ctrl, v) & 3,
            0x080..=0x09c if view.restricted() => {}
            0x080..=0x09c => {
                let idx = (aligned - 0x080) / 4;
                g.group[idx] = (g.group[idx] & !mask) | v;
            }
            0x100..=0x11c => {
                let idx = (aligned - 0x100) / 4;
                g.enable[idx] |= v & g.visible(view, idx);
            }
            0x180..=0x19c => {
                let idx = (aligned - 0x180) / 4;
                let clr = if idx == 0 { v & !0xffff } else { v };
                g.enable[idx] &= !(clr & g.visible(view, idx));
            }
            0x200..=0x21c => {
                let idx = (aligned - 0x200) / 4;
                g.pending[idx] |= v & g.visible(view, idx);
            }
            0x280..=0x29c => {
                let idx = (aligned - 0x280) / 4;
                g.pending[idx] &= !(v & g.visible(view, idx));
            }
            0x300..=0x31c => {
                let idx = (aligned - 0x300) / 4;
                g.active[idx] |= v & g.visible(view, idx);
            }
            0x380..=0x39c => {
                let idx = (aligned - 0x380) / 4;
                g.active[idx] &= !(v & g.visible(view, idx));
                g.dropped[idx] &= g.active[idx];
            }
            0x400..=0x4fc => {
                let base = offset as usize - 0x400;
                for i in 0..width.bytes() as usize {
                    if base + i < NUM_IRQS && g.sees(view, base + i) {
                        g.priority[base + i] = view.stored_priority((value >> (i * 8)) as u8);
                    }
                }
            }
            0x800..=0x8fc => {
                let base = offset as usize - 0x800;
                for i in 0..width.bytes() as usize {
                    if base + i >= 32 && base + i < NUM_IRQS && g.sees(view, base + i) {
                        g.targets[base + i] = ((value >> (i * 8)) & 0xff) as u8;
                    }
                }
            }
            0xc00..=0xc3c => {
                let idx = (aligned - 0xc00) / 4;
                let mask = mask & g.visible_config(view, idx);
                if idx > 0 {
                    g.config[idx] = (g.config[idx] & !mask) | v & mask;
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
                    // Secure software says which group it means in NSATT.
                    let meant = value >> 15 & 1 != 0;
                    let goes = match view {
                        View::Everything => true,
                        View::Secure => g.is_group1(intid) == meant,
                        View::NonSecure => g.is_group1(intid),
                    };
                    g.pending[0] |= u32::from(goes) << intid;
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

/// `GICC_DIR`
const DEACTIVATE: u64 = 0x1000;

/// GIC-400 CPU Interface MMIO device.
pub struct Gicc {
    inner: Rc<RefCell<GicInner>>,
    view: View,
}

impl Gicc {
    /// The same registers as non-secure software sees them.
    pub fn into_non_secure(self) -> Self {
        let view = self.view.without_secure();
        Self { view, ..self }
    }
}

impl Device for Gicc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let view = self.view;
        let mut g = self.inner.borrow_mut();
        match offset & !3 {
            0x000 => u64::from(view.shown_control(g.cpu_ctrl)),
            0x004 => u64::from(view.shown_priority(g.pmr as u8)),
            0x008 => u64::from(g.bpr),
            0x020 if view.restricted() => 0,
            0x00c | 0x020 => {
                // GICC_IAR: acknowledge highest-priority pending IRQ
                let shown = match offset & !3 {
                    0x00c => g.acknowledgeable(view),
                    // GICC_AIAR: the same for group 1, from any software
                    _ => g
                        .highest_pending()
                        .filter(|&intid| g.is_group1(intid as usize))
                        .ok_or(SPURIOUS_IRQ),
                };
                let intid = shown.unwrap_or_else(|nothing| nothing);
                if shown.is_ok() {
                    g.changed.set(true);
                    let idx = intid as usize;
                    g.active[idx / 32] |= 1u32 << (idx % 32);
                    if g.is_edge(idx) {
                        g.pending[idx / 32] &= !(1u32 << (idx % 32));
                    }
                }
                u64::from(intid)
            }
            0x014 => {
                match g.running_priority() {
                    // Idle looks the same to everyone.
                    0xff => 0xff,
                    running => view.shown_priority(running).into(),
                }
            }
            0x018 => u64::from(g.acknowledgeable(view).unwrap_or_else(|nothing| nothing)),
            0x0fc => 0x0202_143b,
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let view = self.view;
        let mut g = self.inner.borrow_mut();
        g.changed.set(true);
        let v = value as u32;
        match offset & !3 {
            0x000 if view.has_security() => g.cpu_ctrl = view.merged_control(g.cpu_ctrl, v) & 0x7ff,
            0x000 => g.cpu_ctrl = v & 3,
            // Non-secure software cannot move a mask in the secure half.
            0x004 if view.restricted() && g.pmr < 0x80 => {}
            0x004 => g.pmr = view.stored_priority(v as u8).into(),
            0x008 => g.bpr = v & 0x7,
            // GICC_EOIR and GICC_AEOIR end the priority, and the interrupt with
            // it unless GICC_DIR does.
            0x010 | 0x024 | DEACTIVATE => {
                let intid = (v & 0x3ff) as usize;
                let mine = match offset & !3 {
                    _ if !view.has_security() => true,
                    // Secure software ends group 1 through its own register.
                    0x010 if !view.restricted() && g.cpu_ctrl & ACKNOWLEDGE_GROUP1 == 0 => {
                        intid < NUM_IRQS && !g.is_group1(intid)
                    }
                    0x024 => intid < NUM_IRQS && !view.restricted() && g.is_group1(intid),
                    _ => true,
                };
                if intid < NUM_IRQS && mine && g.sees(view, intid) {
                    let bit = 1u32 << (intid % 32);
                    if offset & !3 != DEACTIVATE && g.splits_end(view) {
                        g.dropped[intid / 32] |= bit;
                    } else {
                        g.active[intid / 32] &= !bit;
                        g.dropped[intid / 32] &= !bit;
                    }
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
            DEACTIVATE => "gicc_dir".into(),
            _ => format!("gicc_{:#x}", offset & !3),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const IRQ_UART5: u32 = SPI_BASE + 8;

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

    /// As TF-A hands an interrupt to Linux at EL2, which splits its end.
    #[test]
    fn non_secure_software_only_gets_group_1() {
        const TIMER: u32 = PPI_VIRT_TIMER;
        const SECURE_SGI: u32 = 8;
        let gic = Gic400::with_security();
        let (mut gicd, mut gicc) = (gic.distributor(), gic.cpu_interface());
        let mut their_gicd = gic.distributor().into_non_secure();
        let mut their_gicc = gic.cpu_interface().into_non_secure();
        let line = gic.line(TIMER);
        gicd.write(0x080, Width::B4, 1 << TIMER);
        gicd.write(0x000, Width::B4, 3);
        gicc.write(0x004, Width::B4, 0xff);
        gicc.write(
            0x000,
            Width::B4,
            (ENABLE_GROUP0 | ENABLE_GROUP1 | FIQ_ENABLE).into(),
        );

        their_gicd.write(0x100, Width::B4, 1 << TIMER);
        their_gicd.write(0x400 + u64::from(TIMER), Width::B1, 0xa0);
        their_gicc.write(0x000, Width::B4, (1 | SPLIT_END_SECURE).into());
        line.set(true);
        assert_eq!(
            gic.signals(),
            Signals {
                irq: true,
                fiq: false
            }
        );
        assert_eq!(gicc.read(0x00c, Width::B4), GROUP1_PENDING.into());
        assert_eq!(their_gicc.read(0x00c, Width::B4), TIMER.into());

        // Its priority is over, but it stays away until it is deactivated.
        their_gicc.write(0x010, Width::B4, TIMER.into());
        assert_eq!(their_gicc.read(0x014, Width::B4), 0xff);
        assert_eq!(gic.signals(), Signals::default());
        their_gicc.write(DEACTIVATE, Width::B4, TIMER.into());
        assert_eq!(
            gic.signals(),
            Signals {
                irq: true,
                fiq: false
            }
        );
        line.set(false);

        // Group 0 goes to the secure side as a FIQ, and only there.
        gicd.write(0xf00, Width::B4, (2 << 24 | SECURE_SGI).into());
        assert_eq!(
            gic.signals(),
            Signals {
                irq: false,
                fiq: true
            }
        );
        assert_eq!(their_gicc.read(0x00c, Width::B4), SPURIOUS_IRQ.into());
        assert_eq!(gicc.read(0x00c, Width::B4), SECURE_SGI.into());
    }
}
