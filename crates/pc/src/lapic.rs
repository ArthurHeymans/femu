//! The local APIC of a P6-family processor: its registers, so far.
//!
//! An interrupt command completes at once, so the delivery status bit never
//! reads pending; the machine carries out INIT and start-up commands. The
//! timer counts on the machine's clock at [`TIMER_HZ`] before the divider,
//! in one-shot and periodic mode, and interrupts through the IRR.

use femu_bus::{Clock, Device, Reg};
use tock_registers::register_bitfields;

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

/// A local vector table entry is masked after reset.
const MASKED: u32 = 1 << 16;
/// LVT timer mode bits 18:17: periodic is 01b.
const TIMER_PERIODIC: u32 = 1 << 17;

/// The timer's input clock. AMD's APIC timer runs on the 100 MHz reference
/// clock (an assumption for Zen; there is no CPUID for it).
pub const TIMER_HZ: u64 = 100_000_000;

/// The 4 KiB register page at the address in IA32_APIC_BASE.
#[derive(Device, Default)]
pub struct LocalApic {
    #[reg(0x20, mask = 0xff00_0000)]
    pub id: Reg<u32>,
    /// Version 14h with six local vector table entries.
    #[reg(0x30, ro, reset = 0x0005_0014)]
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
    #[reg(0x300, mask = 0x000c_cfff, write = Self::command_written)]
    pub interrupt_command: Reg<u32, ICR::Register>,
    #[reg(0x310, mask = 0xff00_0000)]
    pub interrupt_destination: Reg<u32>,
    #[reg(0x320, mask = 0x0003_00ff, reset = MASKED)]
    pub lvt_timer: Reg<u32>,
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
    #[reg(0x380, write = Self::timer_armed)]
    pub timer_initial_count: Reg<u32>,
    #[reg(0x390, ro, read = Self::timer_count)]
    pub timer_current_count: Reg<u32>,
    #[reg(0x3e0, mask = 0xb, write = Self::timer_divided)]
    pub timer_divide: Reg<u32>,

    clock: Clock,
    /// When the current count was last the initial count, in nanoseconds;
    /// `None` while the timer is stopped.
    timer_start: Option<u64>,

    /// An interrupt command written and not yet carried out by the machine.
    command: Option<u32>,
    /// Pending interrupts (IRR), 256 vectors.
    irr: [u32; 8],
    /// In-service interrupts (ISR), 256 vectors.
    isr: [u32; 8],
}

impl LocalApic {
    pub const LEN: u64 = 0x1000;

    /// The local APIC of the processor with this APIC ID, timed by `clock`.
    pub fn new(id: u8, clock: Clock) -> Self {
        let mut apic = Self {
            clock,
            ..Self::default()
        };
        apic.reset();
        apic.id.set(u32::from(id) << 24);
        apic
    }

    /// Nanoseconds per count with divide configuration `bits`.
    fn count_ns(bits: u32) -> f64 {
        let code = (bits & 3) | (bits >> 1 & 4);
        let divide = if code == 7 { 1 } else { 2u64 << code };
        1e9 * divide as f64 / TIMER_HZ as f64
    }

    fn timer_armed(&mut self, _old: u32) {
        self.timer_start = (self.timer_initial_count.get() != 0).then(|| self.clock.now());
    }

    /// A new divider keeps the counts already done.
    fn timer_divided(&mut self, old: u32) {
        let Some(start) = self.timer_start else {
            return;
        };
        let now = self.clock.now();
        let done = (now - start) as f64 / Self::count_ns(old);
        self.timer_start = Some(now - (done * Self::count_ns(self.timer_divide.get())) as u64);
    }

    /// Counts done since the timer started.
    fn timer_done(&self, start: u64) -> u64 {
        ((self.clock.now() - start) as f64 / Self::count_ns(self.timer_divide.get())) as u64
    }

    fn timer_count(&mut self) -> u32 {
        let Some(start) = self.timer_start else {
            return 0;
        };
        let initial = u64::from(self.timer_initial_count.get());
        let done = self.timer_done(start);
        let left = if self.lvt_timer.get() & TIMER_PERIODIC != 0 {
            initial - done % initial
        } else {
            initial.saturating_sub(done)
        };
        left as u32
    }

    /// When the timer reaches zero next, in clock nanoseconds.
    pub fn next_event_ns(&self) -> Option<u64> {
        let start = self.timer_start?;
        let initial = u64::from(self.timer_initial_count.get());
        let period = initial as f64 * Self::count_ns(self.timer_divide.get());
        let mut deadline = start + period as u64;
        if self.lvt_timer.get() & TIMER_PERIODIC != 0 && deadline <= self.clock.now() {
            let periods = (self.clock.now() - start) as f64 / period;
            deadline = start + ((periods.floor() + 1.0) * period) as u64;
        }
        Some(deadline)
    }

    /// Raises the timer interrupt if the count reached zero since the last
    /// call. A periodic timer starts over; a one-shot timer stops.
    pub fn tick(&mut self) {
        let Some(start) = self.timer_start else {
            return;
        };
        let initial = u64::from(self.timer_initial_count.get());
        let done = self.timer_done(start);
        if done < initial {
            return;
        }
        let lvt = self.lvt_timer.get();
        if lvt & MASKED == 0 {
            self.raise(lvt as u8);
        }
        self.timer_start = (lvt & TIMER_PERIODIC != 0).then(|| {
            let periods = done / initial * initial;
            start + (periods as f64 * Self::count_ns(self.timer_divide.get())) as u64
        });
    }

    fn command_written(&mut self, _old: u32) {
        self.command = Some(self.interrupt_command.get());
    }

    fn eoi_written(&mut self, _old: u32) {
        self.eoi.set(0);
        if let Some(vector) = Self::highest(&self.isr) {
            self.isr[usize::from(vector / 32)] &= !(1 << (vector % 32));
        }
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
        let vector = Self::highest(&self.irr)?;
        let priority = vector >> 4;
        let tpr = (self.task_priority.get() as u8) >> 4;
        let in_service = Self::highest(&self.isr).map_or(0, |v| v >> 4);
        if priority <= tpr || priority <= in_service {
            return None;
        }
        let word = usize::from(vector / 32);
        let bit = 1 << (vector % 32);
        self.irr[word] &= !bit;
        self.isr[word] |= bit;
        Some(vector)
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

    /// The interrupt command just written, with its destination APIC ID.
    pub fn take_command(&mut self) -> Option<(Reg<u32, ICR::Register>, u8)> {
        let destination = (self.interrupt_destination.get() >> 24) as u8;
        Some((Reg::new(self.command.take()?), destination))
    }
}

#[cfg(test)]
mod tests {
    use femu_bus::Width;

    use super::*;

    #[test]
    fn an_interrupt_command_is_never_left_pending() {
        let mut apic = LocalApic::new(0, Clock::new());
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
    fn the_periodic_timer_counts_down_and_interrupts_every_period() {
        let clock = Clock::new();
        let mut apic = LocalApic::new(0, clock.clone());
        apic.write(0x3e0, Width::B4, 0xb); // divide by 1: 10 ns a count
        apic.write(0x320, Width::B4, u64::from(TIMER_PERIODIC) | 0x40);
        apic.write(0x380, Width::B4, 1000);
        clock.advance(4_000);
        assert_eq!(apic.read(0x390, Width::B4), 600);
        apic.tick();
        assert_eq!(apic.next_vector(), None);
        clock.advance(6_000);
        apic.tick();
        assert_eq!(apic.next_vector(), Some(0x40));
        assert_eq!(apic.read(0x390, Width::B4), 1000, "started over");
    }
}
