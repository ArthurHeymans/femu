//! The x86 PC around a chipset: the processor-side machine and the devices
//! every PC has, whoever made the chipset.
//!
//! A platform implements [`Chipset`]; [`Machine`] supplies the rest: the
//! access log, cache-as-RAM, the local APIC page, model-specific registers
//! and interrupt delivery to the processor.

#![forbid(unsafe_code)]

pub mod acpi;
pub mod ata;
mod burst;
mod car;
pub mod chromeec;
pub mod cmos;
pub mod coreboot;
pub mod ec;
pub mod hpet;
pub mod i8042;
pub mod ioapic;
pub mod lapic;
mod machine;
pub mod msr;
mod pages;
pub mod pic;
pub mod pit;
pub mod superio;
pub mod test_board;
pub mod tpm;
pub mod uart;
pub mod ucsi;

use femu_bus::{Hit, NextTick, Ram, Width};

pub use femu_core::{AccessEvent, Audit, Coverage, Pc, Runnable, StopReason, Trace};
pub use femu_x86::isa::{Extension, Mismatch};
pub use femu_x86::{CpuVendor, SmmFormat};
pub use machine::{Machine, Stop, System};
pub use msr::{MsrBank, MsrScope, MsrSpec, MsrWrite};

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

/// What may be somewhere else than before.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Moved {
    Nothing,
    /// Registers, but no RAM or ROM.
    Devices,
    Memory,
}

/// What is outside the processor: the address decoder and the devices
/// behind it.
pub trait Chipset {
    /// Whether [`tick`](Self::tick) can make a device start or stop decoding
    /// addresses, as a PCIe link that comes up does. It costs speed to say
    /// so. Debug builds catch a wrong `false` when it matters.
    const TICK_REMAPS_DEVICES: bool = true;

    /// The memory behind every hit marked [`Hit::ram`]. It never shrinks.
    fn ram(&mut self) -> &mut Ram;

    /// Differs from an earlier value if the contents of the memory behind a
    /// hit marked [`Hit::rom`] changed since.
    fn rom_revision(&self) -> u64;

    /// The device a memory access reaches. `access` carries direction and
    /// processor mode, which matter for shadowed ROM and SMRAM windows.
    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>>;

    /// What a write to a device since the last call may have moved. Anything
    /// less than [`Moved::Memory`] saves the machine from asking again where
    /// everything is. Debug builds catch a wrong answer when it matters.
    fn moved(&mut self) -> Moved {
        Moved::Memory
    }

    /// Is this address the vendor ID register in an enabled PCIe configuration
    /// window? Only consulted for unanswered word and dword memory reads.
    fn is_ecam_vendor_id(&self, _addr: u64) -> bool {
        false
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>>;

    /// Copies plain memory at `addr` for an instruction fetch or cache fill
    /// and returns how many bytes it had.
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize;

    /// Lets devices catch up with the clock. Called every few instructions.
    /// This must not change which addresses are RAM or ROM: the machine asks
    /// again only after a write to a device or a model-specific register, a
    /// reset or a change of SMM. Reading a register must not change it either.
    fn tick(&mut self) {}

    /// Whether a deep AMD C-state request should park its issuing CPU.
    fn cc6_requested(&self) -> bool {
        false
    }

    /// All released processors have halted with at least one wakeable core.
    /// Devices may see repeated calls before the first interrupt.
    fn package_idle(&mut self, _now_ns: u64) {}

    /// Restore package state before a halted processor takes an interrupt.
    fn wake_cpu(&mut self, _clock: &femu_bus::Clock) {}

    /// Earliest machine timestamp in nanoseconds at which a device has a
    /// scheduled event. Used when clock fast-forwarding is enabled.
    fn next_event_ns(&self) -> Option<u64> {
        None
    }

    /// When [`tick`](Self::tick) next has something to do. Before that
    /// [`package_idle`](Self::package_idle) changes nothing either, and the
    /// interrupt, message, SMI and reset queries keep their answers. The
    /// machine leaves out the ticks before while every processor sleeps.
    /// Debug builds run them and check that none wakes a processor. They do
    /// not see a store to memory that wakes nobody.
    fn next_tick(&self) -> NextTick {
        NextTick::Every
    }

    /// Consume a message-signalled interrupt targeting this local APIC.
    fn take_msi(&mut self, _apic_id: u32) -> Option<u8> {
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
    /// [`Machine`] then resets in place through [`Chipset::warm_reset`]. A chipset
    /// that its board rebuilds instead keeps the default and reports a pending
    /// reset to the board runner.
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

    /// Whether an external interrupt is pending for the CPU with `apic_id`.
    /// Defaults to routing all chipset interrupts to APIC ID 0 (BSP).
    fn interrupt_pending_for(&mut self, apic_id: u32) -> bool {
        apic_id == 0 && self.interrupt_pending()
    }

    /// Whether an interrupt request waits for no more than an entry in RAM,
    /// such as an IOMMU's remapping table, to let it through. It may say so
    /// for any other request too.
    fn interrupt_held_back(&self) -> bool {
        false
    }

    /// Acknowledges and returns the highest-priority pending vector for `apic_id`.
    fn acknowledge_interrupt_for(&mut self, _apic_id: u32) -> u8 {
        self.acknowledge_interrupt()
    }

    /// Broadcasts a local APIC EOI for `vector` to chipset I/O APICs.
    fn eoi(&mut self, _vector: u8) {}

    /// Optional dynamic MSR read override (e.g. Haswell-EP MSR 0x300 mirroring UBOX CPUBUSNO).
    fn msr_read(&mut self, _index: u32) -> Option<u64> {
        None
    }

    /// Notifies the chipset when software writes an MSR (e.g. AMD MMIO_CONF_BASE).
    fn msr_written(&mut self, _index: u32, _value: u64) {}

    /// Add device-specific gaps once at the end of each boot, before reset.
    fn report_gaps(&self, _audit: &mut Audit) {}

    /// Lines about the chipset's state for the end-of-run report.
    fn summary(&self) -> Vec<String> {
        Vec::new()
    }

    /// Drains high-level chipset trace events (such as decoded mailbox
    /// doorbells and buffer summaries) to be written to the machine trace log.
    fn take_trace_events(&mut self) -> Vec<String> {
        Vec::new()
    }

    /// Appends logical CPU indices released from reset by the platform
    /// (e.g. AMD SMU `THREAD_ENABLE` at SMN `0x0005_a818`) since the last call.
    fn drain_released_cores(&mut self, _out: &mut Vec<usize>) {}
}

/// Per-core topology passed to [`CpuModel::cpuid`] and stored per logical CPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CpuTopology {
    /// Initial / extended (x2APIC) APIC ID of the executing logical processor.
    pub apic_id: u32,
    /// Total number of logical processors in the machine.
    pub cores: usize,
    /// SMT threads per core (`1..`).
    pub threads_per_core: u8,
    /// Socket (package) index of this logical processor (`0..sockets`).
    pub socket: u8,
    /// Die/node index within the socket (`0..dies_per_socket`).
    pub die: u8,
    /// Total sockets in the machine (`1..`).
    pub sockets: u8,
    /// Total dies per socket (`1..`).
    pub dies_per_socket: u8,
    /// Bit position of the socket field in `apic_id` (0 for flat 1P).
    pub apic_socket_shift: u8,
}

impl CpuTopology {
    /// Flat single-socket, single-die topology for `apic_id` out of `cores`.
    pub const fn flat(apic_id: u32, cores: usize) -> Self {
        Self {
            apic_id,
            cores,
            threads_per_core: 1,
            socket: 0,
            die: 0,
            sockets: 1,
            dies_per_socket: 1,
            apic_socket_shift: 0,
        }
    }

    /// Logical processors per package (socket).
    pub const fn cores_per_socket(&self) -> u32 {
        let s = if self.sockets == 0 {
            1
        } else {
            self.sockets as usize
        };
        let c = self.cores / s;
        if c == 0 { 1 } else { c as u32 }
    }

    /// Package-local APIC / core ID with the socket bits masked off.
    pub const fn local_apic_id(&self) -> u32 {
        if self.apic_socket_shift == 0 || self.apic_socket_shift >= 32 {
            self.apic_id
        } else {
            self.apic_id & ((1u32 << self.apic_socket_shift) - 1)
        }
    }

    /// System-unique NUMA/die node ID (`socket * dies_per_socket + die`).
    pub const fn node_id(&self) -> u8 {
        let dps = if self.dies_per_socket == 0 {
            1
        } else {
            self.dies_per_socket
        };
        self.socket.saturating_mul(dps).saturating_add(self.die)
    }

    /// Bit width of the package-local APIC ID space (`0xb` subleaf 1 / `0x8000_0008`).
    pub const fn package_shift(&self) -> u32 {
        if self.apic_socket_shift > 0 {
            self.apic_socket_shift as u32
        } else {
            let per = self.cores_per_socket();
            if per <= 1 {
                0
            } else {
                per.next_power_of_two().trailing_zeros()
            }
        }
    }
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
    /// Optional explicit per-CPU topology table (must have `cores` entries when
    /// non-empty). When empty, [`Machine`] uses [`CpuTopology::flat`] for `0..cores`.
    pub topology: Vec<CpuTopology>,
    /// Time-stamp counter ticks per microsecond.
    pub tsc_mhz: u64,
    /// SMM state-save layout for every core of this processor.
    pub smm_format: SmmFormat,
}

impl CpuModel {
    /// The topology of every core: [`CpuModel::topology`], or flat when it is empty.
    pub fn topologies(&self) -> Vec<CpuTopology> {
        if self.topology.is_empty() {
            (0..self.cores)
                .map(|id| CpuTopology::flat(id as u32, self.cores))
                .collect()
        } else {
            self.topology.clone()
        }
    }

    /// What is wrong with some core's CPUID: extensions the interpreter
    /// does not implement, missing prerequisites, or a leaf 0xd that
    /// disagrees with the rest. [`Machine::new`] refuses a model with any.
    pub fn cpuid_mismatches(&self) -> Vec<Mismatch> {
        let mut found = Vec::new();
        for topology in self.topologies() {
            for m in
                femu_x86::isa::mismatches(|leaf, subleaf| (self.cpuid)(leaf, subleaf, topology))
            {
                if !found.contains(&m) {
                    found.push(m);
                }
            }
        }
        found
    }
}
