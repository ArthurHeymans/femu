//! The local APIC of a P6-family processor: its registers, so far.
//!
//! An interrupt command completes at once, so the delivery status bit never
//! reads pending; the machine carries out INIT and start-up commands. The
//! timer counts on the machine's clock at [`TIMER_HZ`] before the divider,
//! in one-shot and periodic mode, and interrupts through the IRR. When
//! `CPUID.01H:ECX[24]` is set, the APIC also supports TSC-deadline mode
//! (SDM Vol. 3A 11.5.4.1), comparing `IA32_TSC_DEADLINE` against the core's
//! live unsigned TSC.

use std::num::NonZeroU64;

use femu_bus::{Clock, Device, Reg};
use tock_registers::register_bitfields;

register_bitfields![u64,
    pub ApicBase [
        BSP OFFSET(8) NUMBITS(1) [],
        EXTD OFFSET(10) NUMBITS(1) [],
        EN OFFSET(11) NUMBITS(1) []
    ]
];

/// Operating mode selected by `IA32_APIC_BASE` (`EN` bit 11, `EXTD` bit 10).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApicMode {
    Disabled,
    XApic,
    X2Apic,
}

impl ApicMode {
    pub fn from_msr(msr: u64) -> Self {
        let reg = Reg::<u64, ApicBase::Register>::new(msr);
        match (reg.is_set(ApicBase::EN), reg.is_set(ApicBase::EXTD)) {
            (true, true) => Self::X2Apic,
            (true, false) => Self::XApic,
            (false, _) => Self::Disabled,
        }
    }
}

/// Shared APIC interrupt destination matcher for LAPIC, IOAPIC, and AMD-Vi IRTEs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Destination {
    Physical(u32),
    Logical(u32),
}

impl Destination {
    pub fn from_mode(dest: u32, logical: bool) -> Self {
        if logical {
            Self::Logical(dest)
        } else {
            Self::Physical(dest)
        }
    }

    /// True if this destination addresses `apic_id` using `flat_ldr` in xAPIC logical mode.
    pub fn matches(self, apic_id: u32, flat_ldr: u8, x2apic: bool) -> bool {
        match (self, x2apic) {
            (Self::Physical(dest), true) => dest == apic_id || dest == u32::MAX,
            (Self::Physical(dest), false) => dest == apic_id || dest == 0xff,
            (Self::Logical(dest), true) => {
                if dest == u32::MAX {
                    return true;
                }
                let cluster = apic_id >> 4;
                let mask = 1u32 << (apic_id & 0xf);
                (dest >> 16) == cluster && (dest & mask) != 0
            }
            (Self::Logical(dest), false) => (u32::from(flat_ldr) & dest & 0xff) != 0,
        }
    }

    /// True if this destination addresses `apic_id` (assuming flat logical ID `1 << (apic_id & 7)`).
    pub fn matches_apic(self, apic_id: u32, x2apic: bool) -> bool {
        self.matches(apic_id, 1u8 << (apic_id & 7), x2apic)
    }
}

/// The vector that a PCI interrupt message raises on the processor with
/// `apic_id`, without an IOMMU on the way.
pub fn msi_vector(address: u64, data: u16, apic_id: u32) -> Option<u8> {
    let [vector, mode] = data.to_le_bytes();
    let destination = (address >> 12 & 0xff) as u32;
    // Fixed or lowest priority, and no exception vector.
    let interrupt = address >> 20 == 0xfee && mode & 7 <= 1 && vector >= 16;
    (interrupt
        && Destination::from_mode(destination, address & 4 != 0).matches_apic(apic_id, false))
    .then_some(vector)
}

register_bitfields![u32,
    pub ICR [
        VECTOR OFFSET(0) NUMBITS(8) [],
        DELIVERY_MODE OFFSET(8) NUMBITS(3) [
            Fixed = 0,
            LowestPriority = 1,
            Smi = 2,
            Nmi = 4,
            Init = 5,
            StartUp = 6
        ],
        LOGICAL OFFSET(11) NUMBITS(1) [],
        /// Read-only: an IPI is still being sent.
        PENDING OFFSET(12) NUMBITS(1) [],
        ASSERT OFFSET(14) NUMBITS(1) [],
        LEVEL_TRIGGERED OFFSET(15) NUMBITS(1) [],
        SHORTHAND OFFSET(18) NUMBITS(2) [
            None = 0,
            ToSelf = 1,
            All = 2,
            AllButSelf = 3
        ]
    ]
];

register_bitfields![u32,
    pub LvtTimer [
        VECTOR OFFSET(0) NUMBITS(8) [],
        MASKED OFFSET(16) NUMBITS(1) [],
        MODE OFFSET(17) NUMBITS(2) [
            OneShot = 0,
            Periodic = 1,
            TscDeadline = 2
        ]
    ]
];

/// A local vector table entry is masked after reset.
const MASKED: u32 = 1 << 16;
/// Writable bits in the low 32-bit interrupt command register.
const ICR_WRITABLE_MASK: u32 = 0x000c_cfff;

/// Active local APIC timer state; countdown and TSC-deadline cannot coexist.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum TimerState {
    #[default]
    Stopped,
    /// When the current count was last the initial count, in nanoseconds.
    Countdown { start_ns: u64 },
    /// Armed `IA32_TSC_DEADLINE` value.
    TscDeadline(NonZeroU64),
}

/// The timer's input clock. AMD's PPR (57019 §2.1.9) has it at 2×CLKIN
/// without saying what CLKIN is; 100 MHz is an assumption.
pub const TIMER_HZ: u64 = 100_000_000;

/// The 4 KiB register page at the address in IA32_APIC_BASE.
#[derive(Device, Default)]
#[device(reset = Self::reset_state)]
pub struct LocalApic {
    #[reg(0x20, mask = 0xff00_0000)]
    pub id: Reg<u32>,
    /// Version 14h with six local vector table entries; an AMD APIC is
    /// version 10h with extended APIC space and directed EOI (PPR APICx030).
    #[reg(0x30, ro, reset = if self.extended.present { 0x8105_0010u32 } else { 0x0005_0014 })]
    pub version: Reg<u32>,
    #[reg(0x80, mask = 0xff)]
    pub task_priority: Reg<u32>,
    /// Writing any value signals end-of-interrupt for the highest in-service
    /// vector.
    #[reg(0xb0, write = Self::eoi_written)]
    pub eoi: Reg<u32>,
    #[reg(0xd0, mask = 0xff00_0000)]
    pub logical_destination: Reg<u32>,
    #[reg(0xe0, mask = 0xf000_0000, reset = 0xffff_ffff)]
    pub destination_format: Reg<u32>,
    #[reg(0xf0, mask = 0x3ff, reset = 0xff)]
    pub spurious_vector: Reg<u32>,
    /// Writing the low half sends the interprocessor interrupt.
    #[reg(0x300, mask = ICR_WRITABLE_MASK, write = Self::command_written)]
    pub interrupt_command: Reg<u32, ICR::Register>,
    #[reg(0x310, mask = 0xff00_0000)]
    pub interrupt_destination: Reg<u32>,
    /// Bit 18 (TSC-deadline mode) is writable only when `CPUID.01H:ECX[24]` is set.
    #[reg(0x320, mask = if self.tsc_deadline_capable { 0x0007_00ff } else { 0x0003_00ff }, reset = MASKED, write = Self::lvt_timer_written)]
    pub lvt_timer: Reg<u32, LvtTimer::Register>,
    #[reg(0x330, mask = 0x0001_07ff, reset = MASKED)]
    pub lvt_thermal: Reg<u32>,
    #[reg(0x340, mask = 0x0001_07ff, reset = MASKED)]
    pub lvt_performance: Reg<u32>,
    #[reg(0x350, mask = 0x0001_a7ff, reset = MASKED)]
    pub lvt_lint0: Reg<u32>,
    #[reg(0x360, mask = 0x0001_a7ff, reset = MASKED)]
    pub lvt_lint1: Reg<u32>,
    #[reg(0x370, mask = 0x0001_00ff, reset = MASKED)]
    pub lvt_error: Reg<u32>,
    /// Ignored in TSC-deadline mode.
    #[reg(0x380, write = Self::timer_armed)]
    pub timer_initial_count: Reg<u32>,
    #[reg(0x390, ro, read = Self::timer_count)]
    pub timer_current_count: Reg<u32>,
    #[reg(0x3e0, mask = 0xb, write = Self::timer_divided)]
    pub timer_divide: Reg<u32>,
    /// AMD's extended APIC space, APIC400 to APIC53F.
    #[block(0x400, len = 0x140)]
    pub extended: ExtendedApic,

    clock: Clock,
    /// Whether `CPUID.01H:ECX[24]` advertises TSC-deadline timer support.
    tsc_deadline_capable: bool,
    timer: TimerState,

    /// An interrupt command written and not yet carried out by the machine.
    command: Option<u32>,
    /// Pending interrupts (IRR), 256 vectors.
    irr: [u32; 8],
    /// In-service interrupts (ISR), 256 vectors.
    isr: [u32; 8],
    /// Last vector acknowledged via EOI, waiting to be broadcast to the chipset's I/O APICs.
    pending_eoi: Option<u8>,
    /// Full 32-bit x2APIC ID for this processor.
    x2apic_id: u32,
    /// Destination APIC ID captured on the last ICR write (32-bit in x2APIC, 8-bit in xAPIC).
    pending_destination: u32,
}

/// AMD's extended APIC registers (PPR 57019 APICx400-APICx530): the feature
/// and control registers, the interrupt enables, and the four extended
/// local vector table entries (IBS, error thresholding, deferred errors).
/// Nothing raises interrupts through them yet. Without `present` the space
/// is reserved, as on Intel.
#[derive(Default)]
pub struct ExtendedApic {
    present: bool,
    control: u32,
    interrupt_enable: [u32; 8],
    lvt: [u32; 4],
}

impl ExtendedApic {
    /// ExtLvtCount 4, extended APIC ID, SEOI and IER capable.
    const FEATURE: u32 = 0x0004_0007;
    const LVT_WRITABLE: u32 = 0x0001_07ff;

    fn register(&mut self, offset: u64) -> Option<(&mut u32, u32)> {
        match offset & !0xf {
            0x10 => Some((&mut self.control, 0x7)),
            0x80..=0xf0 => Some((
                &mut self.interrupt_enable[(offset as usize - 0x80) / 0x10],
                !0,
            )),
            0x100..=0x130 => Some((
                &mut self.lvt[(offset as usize - 0x100) / 0x10],
                Self::LVT_WRITABLE,
            )),
            _ => None,
        }
    }
}

impl Device for ExtendedApic {
    fn read(&mut self, offset: u64, width: femu_bus::Width) -> u64 {
        if !self.present || offset & 0xf != 0 {
            return 0;
        }
        let value = match offset {
            0x00 => Self::FEATURE,
            _ => self.register(offset).map_or(0, |(value, _)| *value),
        };
        u64::from(value) & width.mask()
    }

    fn write(&mut self, offset: u64, _width: femu_bus::Width, value: u64) {
        if !self.present || offset & 0xf != 0 {
            return;
        }
        if let Some((register, writable)) = self.register(offset) {
            *register = *register & !writable | value as u32 & writable;
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset & !0xf {
            0x00 => "feature".into(),
            0x10 => "control".into(),
            0x20 => "specific_eoi".into(),
            o @ 0x80..=0xf0 => format!("interrupt_enable[{}]", (o - 0x80) / 0x10),
            o @ 0x100..=0x130 => format!("extended_lvt[{}]", (o - 0x100) / 0x10),
            _ => return None,
        };
        Some(name)
    }

    fn reset(&mut self) {
        self.control = 0;
        self.interrupt_enable = [!0; 8];
        self.lvt = [MASKED; 4];
    }
}

impl LocalApic {
    pub const LEN: u64 = 0x1000;

    /// The local APIC of the processor with this APIC ID, timed by `clock`;
    /// `amd` adds AMD's extended APIC space.
    pub fn new(id: u32, clock: Clock, amd: bool) -> Self {
        let mut apic = Self {
            clock,
            extended: ExtendedApic {
                present: amd,
                ..ExtendedApic::default()
            },
            x2apic_id: id,
            ..Self::default()
        };
        apic.reset();
        apic.id.set((id & 0xff) << 24);
        apic
    }

    /// Enables or disables TSC-deadline mode (`CPUID.01H:ECX[24]`).
    pub fn with_tsc_deadline(mut self, enabled: bool) -> Self {
        self.tsc_deadline_capable = enabled;
        self
    }

    /// Full 32-bit x2APIC ID (returned by MSR `0x802`).
    pub fn x2apic_id(&self) -> u32 {
        self.x2apic_id
    }

    /// Read-only x2APIC Logical Destination Register (MSR `0x80d`):
    /// cluster ID (`x2apic_id[31:4]`) in bits `[31:16]`, bitmask `1 << (id & 0xf)` in `[15:0]`.
    pub fn x2apic_ldr(&self) -> u32 {
        ((self.x2apic_id & !0xf) << 12) | (1u32 << (self.x2apic_id & 0xf))
    }

    /// True if `dest` matches this APIC ID in logical mode (x2APIC cluster or xAPIC flat).
    pub fn matches_logical(&self, dest: u32, x2apic: bool) -> bool {
        let flat_ldr = (self.logical_destination.get() >> 24) as u8;
        Destination::Logical(dest).matches(self.x2apic_id, flat_ldr, x2apic)
    }

    /// Reads the 64-bit x2APIC ICR (MSR `0x830`).
    pub fn read_x2apic_icr(&self) -> u64 {
        u64::from(self.interrupt_command.get()) | (u64::from(self.pending_destination) << 32)
    }

    /// Writes the 64-bit x2APIC ICR (MSR `0x830`) with a full 32-bit destination.
    pub fn write_x2apic_icr(&mut self, value: u64) {
        let [l0, l1, l2, l3, h0, h1, h2, h3] = value.to_le_bytes();
        let dest = u32::from_le_bytes([h0, h1, h2, h3]);
        self.pending_destination = dest;
        self.interrupt_destination
            .set(u32::from_le_bytes([0, 0, 0, h0]));
        let masked = u32::from_le_bytes([l0, l1, l2, l3]) & ICR_WRITABLE_MASK;
        self.interrupt_command.set(masked);
        self.command = Some(masked);
    }

    fn reset_state(&mut self) {
        self.timer = TimerState::Stopped;
        self.command = None;
        self.irr = [0; 8];
        self.isr = [0; 8];
        self.pending_eoi = None;
        self.pending_destination = 0;
    }

    /// Nanoseconds per count with divide configuration `bits`.
    fn count_ns(bits: u32) -> f64 {
        let code = (bits & 3) | (bits >> 1 & 4);
        let divide = if code == 7 { 1 } else { 2u64 << code };
        1e9 * divide as f64 / TIMER_HZ as f64
    }

    fn timer_mode(&self) -> Option<LvtTimer::MODE::Value> {
        self.lvt_timer.read_as_enum(LvtTimer::MODE)
    }

    fn tsc_deadline_mode(&self) -> bool {
        self.timer_mode() == Some(LvtTimer::MODE::Value::TscDeadline)
    }

    fn timer_armed(&mut self, old: u32) {
        if self.tsc_deadline_mode() {
            // Writes to Initial Count are ignored in TSC-deadline mode (SDM Vol. 3A 11.5.4.1).
            self.timer_initial_count.set(old);
            return;
        }
        self.timer = if self.timer_initial_count.get() != 0 {
            TimerState::Countdown {
                start_ns: self.clock.now(),
            }
        } else {
            TimerState::Stopped
        };
    }

    /// Transitions into or out of TSC-deadline mode disarm the timer and clear
    /// the initial count; one-shot/periodic switches leave an active count running.
    fn lvt_timer_written(&mut self, old: u32) {
        let was_deadline = Reg::<u32, LvtTimer::Register>::new(old).read_as_enum(LvtTimer::MODE)
            == Some(LvtTimer::MODE::Value::TscDeadline);
        if was_deadline != self.tsc_deadline_mode() {
            self.timer = TimerState::Stopped;
            self.timer_initial_count.set(0);
        }
    }

    /// Whether the APIC has TSC-deadline mode (`CPUID.01H:ECX[24]`).
    pub fn has_tsc_deadline(&self) -> bool {
        self.tsc_deadline_capable
    }

    /// `IA32_TSC_DEADLINE`: zero once the timer fired or while disarmed.
    pub fn tsc_deadline(&self) -> u64 {
        match self.timer {
            TimerState::TscDeadline(deadline) => deadline.get(),
            TimerState::Stopped | TimerState::Countdown { .. } => 0,
        }
    }

    /// A write to `IA32_TSC_DEADLINE`. Outside TSC-deadline mode the write is
    /// ignored; zero disarms the timer.
    pub fn write_tsc_deadline(&mut self, value: u64) {
        if !self.tsc_deadline_mode() {
            return;
        }
        self.timer = NonZeroU64::new(value).map_or(TimerState::Stopped, TimerState::TscDeadline);
    }

    /// A new divider keeps the counts already done.
    fn timer_divided(&mut self, old: u32) {
        let TimerState::Countdown { start_ns } = self.timer else {
            return;
        };
        let now = self.clock.now();
        let done = (now - start_ns) as f64 / Self::count_ns(old);
        self.timer = TimerState::Countdown {
            start_ns: now - (done * Self::count_ns(self.timer_divide.get())) as u64,
        };
    }

    /// Counts done since the timer started.
    fn timer_done(&self, start: u64) -> u64 {
        ((self.clock.now() - start) as f64 / Self::count_ns(self.timer_divide.get())) as u64
    }

    fn timer_count(&mut self) -> u32 {
        let TimerState::Countdown { start_ns } = self.timer else {
            return 0;
        };
        let initial = u64::from(self.timer_initial_count.get());
        let done = self.timer_done(start_ns);
        let left = if self.timer_mode() == Some(LvtTimer::MODE::Value::Periodic) {
            initial - done % initial
        } else {
            initial.saturating_sub(done)
        };
        left as u32
    }

    /// When the timer expires next, in clock nanoseconds.
    pub fn next_event_ns(&self, tsc_to_ns: impl FnOnce(u64) -> u64) -> Option<u64> {
        match self.timer {
            TimerState::Stopped => None,
            TimerState::TscDeadline(deadline) => Some(tsc_to_ns(deadline.get())),
            TimerState::Countdown { start_ns } => {
                let initial = u64::from(self.timer_initial_count.get());
                let period = initial as f64 * Self::count_ns(self.timer_divide.get());
                let mut deadline = start_ns + period as u64;
                if self.timer_mode() == Some(LvtTimer::MODE::Value::Periodic)
                    && deadline <= self.clock.now()
                {
                    let periods = (self.clock.now() - start_ns) as f64 / period;
                    deadline = start_ns + ((periods.floor() + 1.0) * period) as u64;
                }
                Some(deadline)
            }
        }
    }

    /// Raises the timer interrupt if the countdown reached zero or `tsc`
    /// reached the armed deadline. A periodic timer starts over; one-shot and
    /// TSC-deadline timers stop.
    pub fn tick(&mut self, tsc: u64) {
        match self.timer {
            TimerState::Stopped => {}
            TimerState::TscDeadline(deadline) => {
                if tsc >= deadline.get() {
                    self.timer = TimerState::Stopped;
                    if !self.lvt_timer.is_set(LvtTimer::MASKED) {
                        self.raise(self.lvt_timer.read(LvtTimer::VECTOR) as u8);
                    }
                }
            }
            TimerState::Countdown { start_ns } => {
                let initial = u64::from(self.timer_initial_count.get());
                let done = self.timer_done(start_ns);
                if done < initial {
                    return;
                }
                if !self.lvt_timer.is_set(LvtTimer::MASKED) {
                    self.raise(self.lvt_timer.read(LvtTimer::VECTOR) as u8);
                }
                self.timer = if self.timer_mode() == Some(LvtTimer::MODE::Value::Periodic) {
                    let periods = done / initial * initial;
                    TimerState::Countdown {
                        start_ns: start_ns
                            + (periods as f64 * Self::count_ns(self.timer_divide.get())) as u64,
                    }
                } else {
                    TimerState::Stopped
                };
            }
        }
    }

    fn command_written(&mut self, _old: u32) {
        self.pending_destination = self.interrupt_destination.get() >> 24;
        self.command = Some(self.interrupt_command.get());
    }

    fn eoi_written(&mut self, _old: u32) {
        self.eoi.set(0);
        if let Some(vector) = Self::highest(&self.isr) {
            self.isr[usize::from(vector / 32)] &= !(1 << (vector % 32));
            self.pending_eoi = Some(vector);
        }
    }

    /// Marks an externally delivered interrupt `vector` as in-service so the
    /// subsequent LAPIC EOI write can broadcast it back to the I/O APICs.
    pub fn mark_in_service(&mut self, vector: u8) {
        if vector >= 16 {
            self.isr[usize::from(vector / 32)] |= 1 << (vector % 32);
        }
    }

    /// Consumes the vector of the last EOI write, for broadcast to I/O APICs.
    pub fn take_eoi(&mut self) -> Option<u8> {
        self.pending_eoi.take()
    }

    /// Latches `vector` in the interrupt request register.
    pub fn raise(&mut self, vector: u8) {
        if vector >= 16 {
            self.irr[usize::from(vector / 32)] |= 1 << (vector % 32);
        }
    }

    /// Takes the highest-priority pending vector if its priority exceeds both
    /// TPR and the highest in-service vector, moving it from IRR to ISR.
    pub fn next_vector(&mut self) -> Option<u8> {
        let vector = self.pending_vector()?;
        let word = usize::from(vector / 32);
        let bit = 1 << (vector % 32);
        self.irr[word] &= !bit;
        self.isr[word] |= bit;
        Some(vector)
    }

    pub(crate) fn pending_vector(&self) -> Option<u8> {
        let vector = Self::highest(&self.irr)?;
        let priority = vector >> 4;
        let tpr = (self.task_priority.get() as u8) >> 4;
        let in_service = Self::highest(&self.isr).map_or(0, |v| v >> 4);
        (priority > tpr && priority > in_service).then_some(vector)
    }

    fn highest(bits: &[u32; 8]) -> Option<u8> {
        for word in (0..8).rev() {
            let value = bits[word];
            if value != 0 {
                let bit = 31 - value.leading_zeros();
                return Some((word as u8) * 32 + bit as u8);
            }
        }
        None
    }

    /// The interrupt command just written, with its 32-bit destination APIC ID.
    pub fn take_command(&mut self) -> Option<(Reg<u32, ICR::Register>, u32)> {
        Some((Reg::new(self.command.take()?), self.pending_destination))
    }
}

#[cfg(test)]
mod tests {
    use femu_bus::Width;

    use super::*;

    #[test]
    fn an_interrupt_command_is_never_left_pending() {
        let mut apic = LocalApic::new(0, Clock::new(), false);
        // INIT to all but self, with every reserved and read-only bit set.
        apic.write(0x300, Width::B4, 0xfff3_3000 | 0x000c_4500);
        let command = &apic.interrupt_command;
        assert!(!command.is_set(ICR::PENDING));
        assert_eq!(
            command.read_as_enum(ICR::DELIVERY_MODE),
            Some(ICR::DELIVERY_MODE::Value::Init)
        );
        assert_eq!(apic.read(0x320, Width::B4), u64::from(MASKED));
        assert_eq!(apic.name(0x300).as_deref(), Some("interrupt_command"));
    }

    #[test]
    fn x2apic_preserves_32bit_id_and_icr_destination() {
        let mut apic = LocalApic::new(0x104, Clock::new(), true);
        assert_eq!(apic.x2apic_id(), 0x104);
        assert_eq!(apic.x2apic_ldr(), (0x10u32 << 16) | (1u32 << 4));
        assert!(apic.matches_logical((0x10u32 << 16) | 0x0011, true));
        assert!(!apic.matches_logical((0x11u32 << 16) | 0x0010, true));
        assert!(apic.matches_logical(u32::MAX, true));
        assert_eq!(apic.read(0x20, Width::B4) >> 24, 0x04);
        apic.write_x2apic_icr((0x180u64 << 32) | 0x0000_4608);
        assert_eq!(apic.read_x2apic_icr(), (0x180u64 << 32) | 0x0000_4608);
        let (cmd, dest) = apic.take_command().unwrap();
        assert_eq!(dest, 0x180);
        assert_eq!(cmd.read(ICR::VECTOR), 0x08);
    }

    #[test]
    fn the_tsc_deadline_timer_interrupts_once_at_the_deadline() {
        let clock = Clock::new();
        let mut apic = LocalApic::new(0, clock, false).with_tsc_deadline(true);
        let lvt = (LvtTimer::MODE::TscDeadline + LvtTimer::VECTOR.val(0x41)).value;
        apic.write(0x320, Width::B4, u64::from(lvt));
        apic.write(0x380, Width::B4, 1000);
        assert_eq!(apic.read(0x380, Width::B4), 0, "initial count is ignored");
        assert_eq!(apic.next_event_ns(|d| d), None);
        apic.write_tsc_deadline(5_000);
        assert_eq!(apic.next_event_ns(|d| d), Some(5_000));
        apic.tick(4_999);
        assert_eq!(apic.next_vector(), None);
        apic.tick(5_000);
        assert_eq!(apic.next_vector(), Some(0x41));
        assert_eq!(apic.tsc_deadline(), 0, "disarmed after it fired");
        assert_eq!(apic.next_event_ns(|d| d), None);
        apic.write_tsc_deadline(9_000);
        apic.write(0x320, Width::B4, 0x41);
        assert_eq!(apic.next_event_ns(|d| d), None, "a mode change disarms it");
        assert_eq!(apic.tsc_deadline(), 0);
    }

    #[test]
    fn an_apic_without_tsc_deadline_masks_bit_18() {
        let mut apic = LocalApic::new(0, Clock::new(), false);
        let lvt = (LvtTimer::MODE::TscDeadline + LvtTimer::VECTOR.val(0x41)).value;
        apic.write(0x320, Width::B4, u64::from(lvt));
        assert_eq!(apic.read(0x320, Width::B4), 0x41);
        assert!(!apic.has_tsc_deadline());
    }

    #[test]
    fn the_periodic_timer_counts_down_and_interrupts_every_period() {
        let clock = Clock::new();
        let mut apic = LocalApic::new(0, clock.clone(), false);
        apic.write(0x3e0, Width::B4, 0xb); // divide by 1: 10 ns a count
        let lvt = (LvtTimer::MODE::Periodic + LvtTimer::VECTOR.val(0x40)).value;
        apic.write(0x320, Width::B4, u64::from(lvt));
        apic.write(0x380, Width::B4, 1000);
        clock.advance(4_000);
        assert_eq!(apic.read(0x390, Width::B4), 600);
        apic.tick(0);
        assert_eq!(apic.next_vector(), None);
        clock.advance(6_000);
        apic.tick(0);
        assert_eq!(apic.next_vector(), Some(0x40));
        assert_eq!(apic.read(0x390, Width::B4), 1000, "started over");
    }

    #[test]
    fn an_amd_apic_has_four_extended_lvt_entries_masked_after_reset() {
        let mut amd = LocalApic::new(0, Clock::new(), true);
        assert_eq!(amd.read(0x30, Width::B4) >> 31, 1, "extended APIC space");
        assert_eq!(amd.read(0x400, Width::B4) >> 16 & 0xff, 4);
        assert_eq!(amd.read(0x500, Width::B4), u64::from(MASKED));
        amd.write(0x500, Width::B4, 0x0400);
        assert_eq!(amd.read(0x500, Width::B4), 0x0400, "NMI, unmasked");
        let mut intel = LocalApic::new(0, Clock::new(), false);
        assert_eq!(intel.read(0x400, Width::B4), 0);
        intel.write(0x500, Width::B4, 0x0400);
        assert_eq!(intel.read(0x500, Width::B4), 0);
    }
}
