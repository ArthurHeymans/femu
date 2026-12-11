//! The x86 PC around a chipset: the processor-side machine and the devices
//! every PC has, whoever made the chipset.
//!
//! A platform implements [`Chipset`]; [`Machine`] supplies the rest: the
//! access log, cache-as-RAM, the local APIC page, model-specific registers
//! and interrupt delivery to the processor.

#![forbid(unsafe_code)]

pub mod acpi;
pub mod ata;
mod audit;
mod car;
pub mod chromeec;
pub mod cmos;
pub mod coreboot;
pub mod ec;
pub mod i8042;
pub mod ioapic;
pub mod lapic;
mod machine;
pub mod msr;
// Keep the original module path available to external boards.
pub use femu_nvme as nvme;
pub mod pic;
pub mod pit;
pub mod superio;
pub mod test_board;
pub mod tpm;
mod trace;
pub mod uart;

use femu_bus::{Hit, Width};

pub use audit::Audit;
pub use femu_x86::SmmFormat;
pub use machine::{Machine, Stop, System};
pub use msr::{MsrBank, MsrScope, MsrSpec, MsrWrite};
pub use trace::Trace;

/// Nanoseconds of machine time per instruction executed. Time only moves
/// with instructions, which keeps a run reproducible.
pub const NANOSECONDS_PER_INSTRUCTION: u64 = 10;

/// Nanoseconds of machine time for a legacy port I/O cycle (~1 µs on LPC/ISA).
pub const NANOSECONDS_PER_IO: u64 = 1_000;

/// Attributes of a memory transaction from a processor to the chipset.
#[derive(Clone, Copy, Debug, Default)]
pub struct Access {
    pub write: bool,
    /// An instruction fetch rather than a data read.
    pub fetch: bool,
    /// The processor is executing in system management mode.
    pub smm: bool,
}

/// Kind of reset requested by the chipset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetKind {
    /// CPU-only INIT# (e.g. 8042 `0xFE` with a non-zero CMOS shutdown status
    /// for `0040:0067` resume): resets processors and leaves chipset state intact.
    CpuInit,
    /// Full platform reset (`PLTRST#`, e.g. `0xCF9` or ThinkPad H8 EC reboot via
    /// `0x64 <= 0xFE` with CMOS shutdown status `0x00`): resets chipset and CPUs.
    Platform,
}

/// What is outside the processor: the address decoder and the devices
/// behind it.
pub trait Chipset {
    /// The device a memory access reaches. `access` carries direction and
    /// processor mode, which matter for shadowed ROM and SMRAM windows.
    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>>;

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>>;

    /// Copies plain memory at `addr` for an instruction fetch or cache fill
    /// and returns how many bytes it had.
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize;

    /// Lets devices catch up with the clock. Called every few instructions.
    fn tick(&mut self) {}

    /// Earliest machine timestamp in nanoseconds at which a device has a
    /// scheduled event. Used when clock fast-forwarding is enabled.
    fn next_event_ns(&self) -> Option<u64> {
        None
    }

    /// Whether the interrupt controller is requesting the processor.
    fn interrupt_pending(&mut self) -> bool {
        false
    }

    /// Whether the chipset asserted SMI# since the last call. The pin goes
    /// to every processor.
    fn take_smi(&mut self) -> bool {
        false
    }

    /// Returns the kind of reset requested by the chipset since the last call, if any.
    fn take_reset(&mut self) -> Option<ResetKind> {
        None
    }

    /// Performs a warm platform reset, clearing volatile chipset registers while
    /// preserving battery-backed state (CMOS, SMBus EEPROMs, flash, disks).
    fn warm_reset(&mut self) {}

    /// The interrupt acknowledge cycle: the vector to deliver.
    fn acknowledge_interrupt(&mut self) -> u8 {
        unreachable!("no interrupt controller requested an interrupt")
    }

    /// Broadcasts a local APIC EOI for `vector` to chipset I/O APICs.
    fn eoi(&mut self, _vector: u8) {}

    /// Notifies the chipset when software writes an MSR (e.g. AMD MMIO_CONF_BASE).
    fn msr_written(&mut self, _index: u32, _value: u64) {}

    /// Add device-specific gaps once at the end of each boot, before reset.
    fn report_gaps(&self, _audit: &mut Audit) {}

    /// Drains high-level chipset trace events (such as decoded mailbox
    /// doorbells and buffer summaries) to be written to the machine trace log.
    fn take_trace_events(&mut self) -> Vec<String> {
        Vec::new()
    }

    /// Returns a bitmask of AP cores released from reset by the platform
    /// (e.g. AMD SMU `THREAD_ENABLE` at SMN `0x0005_a818`) since the last call.
    fn take_released_cores(&mut self) -> u64 {
        0
    }
}

/// CPU vendor architecture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CpuVendor {
    Intel,
    Amd,
}

/// Per-core topology passed to [`CpuModel::cpuid`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CpuTopology {
    /// Initial APIC ID of the executing logical processor.
    pub apic_id: u8,
    /// Total number of logical processors in the machine.
    pub cores: usize,
}

/// The processor a board is fitted with.
pub struct CpuModel {
    /// CPU vendor (drives LAPIC extended features and microcode MSR rules).
    pub vendor: CpuVendor,
    /// Family, model and stepping, left in EDX at reset.
    pub signature: u32,
    /// Returns `[EAX, EBX, ECX, EDX]` for `(leaf, subleaf, topology)`.
    pub cpuid: fn(leaf: u32, subleaf: u32, topology: CpuTopology) -> [u32; 4],
    /// The model-specific registers that exist, with their scopes, write
    /// masks, lock bits and reset values.
    pub msrs: Vec<MsrSpec>,
    /// Processors, each with its own local APIC and per-core MSRs.
    pub cores: usize,
    /// Time-stamp counter ticks per microsecond.
    pub tsc_mhz: u64,
    /// SMM state-save layout for every core of this processor.
    pub smm_format: SmmFormat,
}
