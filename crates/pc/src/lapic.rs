//! The local APIC of a P6-family processor: its registers, so far.
//!
//! An interrupt command completes at once, so the delivery status bit never
//! reads pending; the machine carries out INIT and start-up commands. No
//! interrupt reaches the processor through this model yet and the timer does
//! not count.

use femu_bus::{Device, Reg};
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
    #[reg(0x380)]
    pub timer_initial_count: Reg<u32>,
    #[reg(0x390, ro)]
    pub timer_current_count: Reg<u32>,
    #[reg(0x3e0, mask = 0xb)]
    pub timer_divide: Reg<u32>,

    /// An interrupt command written and not yet carried out by the machine.
    command: Option<u32>,
    /// Pending interrupts (IRR), 256 vectors.
    irr: [u32; 8],
    /// In-service interrupts (ISR), 256 vectors.
    isr: [u32; 8],
}

impl LocalApic {
    pub const LEN: u64 = 0x1000;

    /// The local APIC of the processor with this APIC ID.
    pub fn new(id: u8) -> Self {
        let mut apic = Self::default();
        apic.reset();
        apic.id.set(u32::from(id) << 24);
        apic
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
        let mut apic = LocalApic::new(0);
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
}
