//! The processor and everything it can reach, with every access that
//! reaches a device, or nothing, written to the access log.

use std::io;

use femu_bus::{Clock, Device, FaultSpace, Faults, Hit, HitKind, Loans, NextTick, Width};
use femu_core::{AccessEvent, Coverage, Pc, Recent, Runnable, StopReason, Trace};
use femu_x86::{Cpu, DecodeCache, Env, Outcome, Segment, Trap, seg};

use crate::Moved;
use crate::car::{self, CacheAsRam};
use crate::lapic::{ApicMode, Destination, ICR, LocalApic};
use crate::msr::{MsrBank, MsrWrite};
use crate::pages::Pages;
use crate::{
    Access, Chipset, CpuModel, CpuTopology, CpuVendor, NANOSECONDS_PER_INSTRUCTION,
    NANOSECONDS_PER_IO,
};

/// Devices catch up with the clock, and interrupts are looked for, once per
/// this many instructions.
pub(crate) const QUANTUM: u64 = 64;
const QUANTUM_NS: u64 = QUANTUM * NANOSECONDS_PER_INSTRUCTION;
/// Longest sleep in MWAIT. The machine sees a changed line, not a store of the
/// same value, so a wake it misses must not last.
const MWAIT_LIMIT_NS: u64 = 1_000_000;
const IA32_APIC_BASE: u32 = 0x1b;
/// Arms the local APIC timer in TSC-deadline mode.
const IA32_TSC_DEADLINE: u32 = 0x6e0;
const IA32_BIOS_UPDT_TRIG: u32 = 0x79;
const IA32_BIOS_SIGN_ID: u32 = 0x8b;
/// AMD's microcode patch loader (MSR C001_0020).
const AMD_PATCH_LOADER: u32 = 0xc001_0020;
const AMD_SMM_BASE: u32 = 0xc001_0111;

fn suffix(width: Width) -> char {
    match width {
        Width::B1 => 'b',
        Width::B2 => 'w',
        Width::B4 => 'l',
        Width::B8 => 'q',
    }
}

#[derive(Clone, Copy)]
enum Space {
    Memory,
    Io,
}

impl From<Space> for FaultSpace {
    fn from(space: Space) -> Self {
        match space {
            Space::Memory => Self::Memory,
            Space::Io => Self::Io,
        }
    }
}

enum Target<'a> {
    Device(Hit<'a>),
    AbsentPciFunction,
    Unmapped,
}

/// Why a machine cannot go on.
#[derive(Debug)]
pub enum Stop {
    /// HLT with interrupts disabled: nothing can wake the processor.
    Halted,
    Trap(Trap),
    /// The processor fetched code from an address nothing decodes.
    FetchedUnmapped(u64),
    Trace(io::Error),
}

/// What a step of the whole machine came to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    /// Every processor slept through it, and none was woken for the next.
    Asleep,
    /// An instruction ran, the machine was reset, or time was skipped.
    Active,
}

pub struct Machine<C: Chipset> {
    /// The boot processor first.
    pub cpus: Vec<Cpu>,
    /// Processors that were reset by INIT and wait for a start-up command.
    pub(crate) waiting: Vec<bool>,
    /// When every processor still in MWAIT is woken.
    mwait_deadline: u64,
    /// Processors with a system management interrupt to take.
    pub(crate) smi: Vec<bool>,
    /// CPU that originated the pending chipset SMI (so only it reports a
    /// synchronous I/O SMI in `io_misc_info`).
    smi_origin: Option<usize>,
    /// The state RESET# and INIT leave a processor in, with the model's
    /// signature, vendor, SMM format, XSAVE layout, and ISA features.
    reset_state: Cpu,
    /// The MSR bank state restored by a platform reset (`RESET#`).
    reset_msrs: MsrBank,
    /// Initial `CS.base` for cores released at the reset vector (default `0xffff_0000`,
    /// overridden on AMD PSP platforms where the reset image is loaded in RAM).
    reset_cs_base: u64,
    pub(crate) decode_cache: DecodeCache,
    jitter: Option<Jitter>,
    pub system: System<C>,
}

/// Per-core state outside the instruction interpreter.
pub(crate) struct CoreState {
    pub topology: CpuTopology,
    pub lapic: LocalApic,
    cr0: u64,
    cache: CacheAsRam,
    /// Revision of the microcode update loaded on this core; zero for none.
    microcode_revision: u64,
    /// A C-state I/O read waits for a wake signal, even with IF clear.
    pub cc6: bool,
    /// A parked AP can be back in wait-for-SIPI after firmware ran on it.
    /// Like the routing MSRs, this survives an INIT IPI.
    started: bool,
    tsc_offset: u64,
}

impl CoreState {
    fn new(topology: CpuTopology, clock: Clock, amd: bool, tsc_deadline: bool) -> Self {
        Self {
            lapic: LocalApic::new(topology.apic_id, clock, amd).with_tsc_deadline(tsc_deadline),
            topology,
            // Caches are off after reset.
            cr0: 0x6000_0010,
            cache: CacheAsRam::default(),
            microcode_revision: 0,
            cc6: false,
            started: false,
            tsc_offset: 0,
        }
    }
}

/// Everything outside the processor core.
pub struct System<C: Chipset> {
    pub chipset: C,
    /// Per-core state (local APIC, CR0, CAR, microcode revision).
    pub(crate) cores: Vec<CoreState>,
    /// The processor whose instruction is being executed.
    pub(crate) current: usize,
    /// Whether the current processor is in system management mode.
    pub(crate) smm: bool,
    pages: Pages,
    cpuid: fn(u32, u32, CpuTopology) -> [u32; 4],
    vendor: CpuVendor,
    msrs: MsrBank,
    tsc_mhz: u64,
    pub(crate) clock: Clock,
    pub trace: Trace,
    /// Instructions executed, counting the time spent halted as if it had
    /// been spent executing.
    pub instructions: u64,
    fast_forward: bool,
    /// Waiting may move the clock no further than this.
    skip_limit_ns: u64,
    idle_time_reads: u32,
    /// Whether processors besides the current one execute instructions.
    others_run: bool,
    fetched_unmapped: Option<u64>,
    /// WRMSR wrote `SMM_BASE`, which the processor holds a copy of.
    smbase_written: bool,
    trace_error: Option<io::Error>,
    /// Registers that are broken.
    pub faults: Faults,
    /// Memory that belongs to a device for now. Loads and stores to RAM then
    /// take the slow way. Code fetches are not checked, because the processor
    /// reads past the code it executes.
    loans: Option<Loans>,
}

impl<C: Chipset> System<C> {
    /// Watches RAM loads and stores against `loans`, dropping cached fast-path
    /// page entries so existing mappings cannot bypass the check.
    pub fn set_loans(&mut self, loans: Loans) {
        self.loans = Some(loans);
        self.pages.forget();
    }
}

/// Stalls of single processors at random, as cache misses, SMIs and different
/// clocks cause them. Without, all run in step and a race always ends the
/// same way.
struct Jitter {
    /// The xorshift generator's state, never 0.
    state: u64,
    /// Steps each processor still sits out.
    stalled: Vec<u32>,
}

impl Jitter {
    /// A processor stalls once in this many steps on average.
    const EVERY: u64 = 1 << 9;
    /// The longest stall is two to this power of steps.
    const LONGEST: u64 = 14;

    fn next(&mut self) -> u64 {
        self.state ^= self.state << 13;
        self.state ^= self.state >> 7;
        self.state ^= self.state << 17;
        self.state
    }

    fn stalls(&mut self, index: usize) -> bool {
        if self.stalled[index] == 0 && self.next().is_multiple_of(Self::EVERY) {
            let length = 1 << (self.next() % (Self::LONGEST + 1));
            self.stalled[index] = (self.next() % length) as u32 + 1;
        }
        let stalls = self.stalled[index] != 0;
        self.stalled[index] = self.stalled[index].saturating_sub(1);
        stalls
    }
}

impl<C: Chipset> Machine<C> {
    /// `clock` is the one the chipset's devices were built with.
    pub fn new(chipset: C, model: CpuModel, clock: Clock, trace: Trace) -> Self {
        if !model.topology.is_empty() {
            assert_eq!(
                model.topology.len(),
                model.cores,
                "CpuModel::topology length must match CpuModel::cores"
            );
        }
        let mismatches = model.cpuid_mismatches();
        assert!(
            mismatches.is_empty(),
            "CPUID disagrees with the interpreter or itself: {mismatches:?}"
        );
        let topologies = model.topologies();
        let core_sockets: Vec<u8> = topologies.iter().map(|t| t.socket).collect();
        let mut msrs = MsrBank::new_with_sockets(&model.msrs, &core_sockets);
        // Only the boot processor has the BSP flag (bit 8) in IA32_APIC_BASE.
        if let Some(apic_base) = msrs.read(0, IA32_APIC_BASE) {
            msrs.set_raw(0, IA32_APIC_BASE, apic_base | (1 << 8));
            for core in 1..model.cores {
                msrs.set_raw(core, IA32_APIC_BASE, apic_base & !(1 << 8));
            }
        }
        let is_amd = model.vendor == CpuVendor::Amd;
        let boot = model.topologies()[0];
        let has_tsc_deadline = ((model.cpuid)(1, 0, boot)[2] & (1 << 24)) != 0;
        let mut reset_state = Cpu::reset(model.signature);
        reset_state.smm_format = model.smm_format;
        reset_state.vendor = model.vendor;
        reset_state.xsave = femu_x86::isa::XsaveLayout::from_cpuid(|leaf, subleaf| {
            (model.cpuid)(leaf, subleaf, boot)
        });
        reset_state.features = femu_x86::isa::FeatureSet::from_cpuid(|leaf, subleaf| {
            (model.cpuid)(leaf, subleaf, boot)
        });
        reset_state.counters =
            femu_x86::isa::PerfCounters::from_cpuid(model.vendor, |leaf, subleaf| {
                (model.cpuid)(leaf, subleaf, boot)
            });
        let cpus = vec![reset_state.clone(); model.cores];
        let decode_cache = DecodeCache::new(reset_state.features);
        Self {
            cpus,
            // Only the boot processor runs from the reset vector.
            waiting: (0..model.cores).map(|index| index != 0).collect(),
            smi: vec![false; model.cores],
            smi_origin: None,
            reset_state,
            reset_msrs: msrs.clone(),
            reset_cs_base: 0xffff_0000,
            decode_cache,
            jitter: None,
            mwait_deadline: 0,
            system: System {
                chipset,
                cores: topologies
                    .into_iter()
                    .map(|topo| CoreState::new(topo, clock.clone(), is_amd, has_tsc_deadline))
                    .collect(),
                current: 0,
                smm: false,
                pages: Pages::new(),
                cpuid: model.cpuid,
                vendor: model.vendor,
                msrs,
                tsc_mhz: model.tsc_mhz,
                clock,
                trace,
                instructions: 0,
                fast_forward: false,
                skip_limit_ns: u64::MAX,
                idle_time_reads: 0,
                others_run: false,
                fetched_unmapped: None,
                smbase_written: false,
                trace_error: None,
                faults: Faults::default(),
                loans: None,
            },
        }
    }

    /// Enables or disables spin-wait and halt clock fast-forwarding.
    ///
    /// When enabled, repeated `rdtsc` polls without device writes and
    /// interruptible `HLT` states advance the virtual clock toward
    /// [`Chipset::next_event_ns`] (or in up to 1 ms steps) so multi-second
    /// firmware timeouts finish in milliseconds of wall time.
    pub fn set_fast_forward(&mut self, enabled: bool) {
        self.system.fast_forward = enabled;
        self.system.idle_time_reads = 0;
    }

    /// Stalls single processors at random from now on. A seed always gives the
    /// same stalls.
    pub fn set_jitter(&mut self, seed: u64) {
        self.jitter = Some(Jitter {
            state: seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1,
            stalled: vec![0; self.cpus.len()],
        });
    }

    /// Lets fast-forwarding and skipped sleep move the clock up to
    /// `limit_ns`, when something else that shares the clock has to run. A
    /// limit in the past suspends them.
    pub fn limit_fast_forward(&mut self, limit_ns: u64) {
        self.system.skip_limit_ns = limit_ns;
    }

    /// Runs one instruction on every running processor, advances the shared
    /// clock, and delivers interrupts to any processor that has one pending.
    pub fn step(&mut self) -> Result<(), Stop> {
        self.step_all().map(|_| ())
    }

    /// Does what [`step`](Self::step) does, and tells whether anything ran.
    fn step_all(&mut self) -> Result<Step, Stop> {
        let all_halted = self
            .cpus
            .iter()
            .enumerate()
            .filter(|(i, _)| !self.waiting[*i])
            .all(|(i, cpu)| cpu.halted || self.system.cores[i].cc6);
        if all_halted || self.system.instructions.is_multiple_of(QUANTUM) {
            self.system.tick_chipset();
            self.drain_chipset_events();
            let clock_ticks = self.system.clock_ticks();
            for core in &mut self.system.cores {
                if let Some(vector) = self.system.chipset.take_msi(core.topology.apic_id) {
                    core.lapic.raise(vector);
                }
                core.lapic.tick(clock_ticks.wrapping_add(core.tsc_offset));
            }
            // Devices store to memory in the tick above, so nothing is missed by
            // looking at the lines processors sleep on only this often.
            let now = self.system.clock.now();
            let expired = now >= self.mwait_deadline;
            if expired {
                self.mwait_deadline = now + MWAIT_LIMIT_NS;
            }
            for index in 0..self.cpus.len() {
                if expired {
                    self.cpus[index].end_mwait();
                } else if self.cpus[index].in_mwait() {
                    self.system.current = index;
                    self.cpus[index].poll_monitor(&mut self.system);
                }
            }
        }

        let running = (self.waiting.iter().zip(&self.cpus))
            .zip(&self.system.cores)
            .filter(|((waiting, cpu), core)| !**waiting && !cpu.halted && !core.cc6)
            .count();
        self.system.others_run = running > 1;
        let mut any_retired = false;
        let mut any_interruptible_halt = false;
        let mut all_asleep = true;
        for index in 0..self.cpus.len() {
            if self.waiting[index] {
                continue;
            }
            if let Some(jitter) = &mut self.jitter
                && !self.cpus[index].halted
                && jitter.stalls(index)
            {
                any_retired = true;
                continue;
            }
            let outcome = self.step_cpu(index)?;
            all_asleep &= outcome == Outcome::Asleep;
            match outcome {
                Outcome::Retired => any_retired = true,
                Outcome::Halted | Outcome::Asleep
                    if self.cpus[index].interruptible()
                        || self.cpus[index].in_mwait()
                        || self.system.cores[index].cc6 =>
                {
                    any_interruptible_halt = true;
                }
                Outcome::Halted | Outcome::Asleep => {}
            }
        }

        if let Some(kind) = self.system.chipset.take_reset() {
            self.drain_chipset_events();
            self.reset(kind);
            return Ok(Step::Active);
        }

        if any_retired {
            self.system.instructions += 1;
            self.system.clock.advance(NANOSECONDS_PER_INSTRUCTION);
            return Ok(Step::Active);
        } else if any_interruptible_halt {
            self.system.chipset.package_idle(self.system.clock.now());
            self.system.pages.devices_changed();
            if self.system.fast_forward {
                let now = self.system.clock.now();
                if let Some(next) = self.system.next_event_ns()
                    && let next = next.min(self.system.skip_limit_ns)
                    && next > now
                {
                    self.system.instructions += QUANTUM;
                    self.system.clock.advance(next - now);
                    return Ok(Step::Active);
                }
            }
            self.system.instructions += QUANTUM;
            self.system.clock.advance(QUANTUM_NS);
        } else {
            return Err(Stop::Halted);
        }
        Ok(if all_asleep && !self.smi.contains(&true) {
            Step::Asleep
        } else {
            Step::Active
        })
    }

    /// Runs the steps in which every processor sleeps, up to `limit`
    /// instructions or until one wakes. After the first of them, those in
    /// which no tick has anything to do are the same and only take their
    /// time. Debug builds run them all the same, to see that this is so.
    fn sleep(&mut self, limit: u64, recent: &mut Recent) -> Result<(), Stop> {
        let asleep = (self.cpus.iter().zip(&self.waiting)).all(|(cpu, wait)| cpu.halted || *wait);
        let room = limit.saturating_sub(self.system.instructions);
        // A step alone gains nothing over the caller's own.
        if !asleep || room < 2 * QUANTUM || self.system.next_tick() == NextTick::Every {
            return Ok(());
        }
        let at = self.pc();
        if self.step_all()? == Step::Active {
            recent.push(at);
            return Ok(());
        }
        let steps = self.steps_without_work(limit);
        if cfg!(debug_assertions) {
            for _ in 0..steps {
                let step = self.step_all();
                assert!(
                    matches!(step, Ok(Step::Asleep)),
                    "a tick had work it did not announce: {step:?}"
                );
            }
        } else {
            self.system.instructions += steps * QUANTUM;
            self.system.clock.advance(steps * QUANTUM_NS);
        }
        Ok(())
    }

    /// How many steps from now on fit below `limit` and begin at least a
    /// quantum before a tick has something to do, MWAIT ends, or something
    /// else that shares the clock has to run.
    fn steps_without_work(&self, limit: u64) -> u64 {
        let others = self.mwait_deadline.min(self.system.skip_limit_ns);
        let next = self.system.next_tick().min(NextTick::At(others));
        let until = next.deadline().unwrap_or(0);
        let by_time = until.saturating_sub(self.system.clock.now()) / QUANTUM_NS;
        let by_count = limit.saturating_sub(self.system.instructions) / QUANTUM;
        by_time.min(by_count)
    }

    /// Sets the reset vector `CS.base` used for the BSP and any AP released
    /// from reset by the platform (e.g. AMD PSP RAM reset vector).
    ///
    /// Assumption: on Phoenix, APs released via `SMU::THREAD_ENABLE` start at
    /// the same PSP-loaded RAM reset view (`reset_cs_base`) as the BSP.
    pub fn set_reset_cs_base(&mut self, base: u64) {
        self.reset_cs_base = base;
        self.cpus[0].seg[seg::CS].base = base;
    }

    fn drain_chipset_events(&mut self) {
        for event in self.system.chipset.take_trace_events() {
            let _ = self.system.trace.firmware_event(format_args!("{event}"));
        }
        let mut released = Vec::new();
        self.system.chipset.drain_released_cores(&mut released);
        for target in released {
            if target > 0 && target < self.cpus.len() && self.waiting[target] {
                self.cpus[target] = self.reset_state.clone();
                self.cpus[target].seg[seg::CS].base = self.reset_cs_base;
                self.waiting[target] = false;
                self.system.cores[target].started = true;
                let apic_id = self.system.cores[target].topology.apic_id;
                self.system.log(format_args!(
                    "AP {target} (apic={apic_id:#x}) released at reset vector CS.base={:#010x}",
                    self.reset_cs_base
                ));
            }
        }
    }

    fn reset(&mut self, kind: crate::ResetKind) {
        if kind == crate::ResetKind::Platform {
            self.system.chipset.warm_reset();
            self.system.msrs = self.reset_msrs.clone();
        }
        self.system.pages.forget();
        for (index, cpu) in self.cpus.iter_mut().enumerate() {
            *cpu = self.reset_state.clone();
            if index == 0 {
                cpu.seg[seg::CS].base = self.reset_cs_base;
            }
            self.waiting[index] = index != 0;
            self.smi[index] = false;
            if self.smi_origin == Some(index) {
                self.smi_origin = None;
            }
            let topology = self.system.cores[index].topology;
            let has_tsc_deadline = self.system.cores[index].lapic.has_tsc_deadline();
            self.system.cores[index] = CoreState::new(
                topology,
                self.system.clock.clone(),
                self.system.vendor == CpuVendor::Amd,
                has_tsc_deadline,
            );
        }
        self.system.set_smm(false);
    }

    fn step_cpu(&mut self, index: usize) -> Result<Outcome, Stop> {
        let (cpu, system) = (&mut self.cpus[index], &mut self.system);
        system.current = index;
        system.set_smm(cpu.smm);
        system.trace.cpu = index;
        system.trace.at = Pc::Segmented(cpu.seg[seg::CS].selector, cpu.ip);
        if self.smi[index] && !cpu.smm {
            self.smi[index] = false;
            if self.smi_origin == Some(index) {
                self.smi_origin = None;
            } else {
                cpu.clear_last_io();
            }
            system.set_smm(true);
            system.log(format_args!("SMI"));
            cpu.enter_smm(system);
            system.trace.at = Pc::Segmented(cpu.seg[seg::CS].selector, cpu.ip);
        }
        let apic_id = system.cores[index].topology.apic_id;
        if system.cores[index].cc6 {
            // Wake does not acknowledge the interrupt. The normal delivery
            // path below takes it once the guest enables interrupts.
            if system.chipset.cc6_requested()
                && !system.smm
                && system.cores[index].lapic.pending_vector().is_none()
                && !system.chipset.interrupt_pending_for(apic_id)
            {
                return Ok(Outcome::Halted);
            }
            system.cores[index].cc6 = false;
            system.chipset.wake_cpu(&system.clock);
            system.pages.devices_changed();
        }
        if cpu.interruptible() {
            let vector = system.cores[index].lapic.next_vector().or_else(|| {
                system.chipset.interrupt_pending_for(apic_id).then(|| {
                    let vec = system.chipset.acknowledge_interrupt_for(apic_id);
                    system.cores[index].lapic.mark_in_service(vec);
                    vec
                })
            });
            if let Some(vector) = vector {
                if cpu.halted {
                    system.chipset.wake_cpu(&system.clock);
                    system.pages.devices_changed();
                }
                system.idle_time_reads = 0;
                system.log(format_args!("INT {vector:02x}"));
                cpu.interrupt(system, vector).map_err(Stop::Trap)?;
                system.trace.at = Pc::Segmented(cpu.seg[seg::CS].selector, cpu.ip);
            }
        }
        let is_amd_smm = cpu.smm_format == femu_x86::SmmFormat::Amd64;
        let prev_smbase = cpu.smbase;
        let outcome = cpu.step_cached(system, &mut self.decode_cache);
        if is_amd_smm {
            if cpu.smbase != prev_smbase {
                system.msrs.set_raw(index, AMD_SMM_BASE, cpu.smbase);
            } else if std::mem::take(&mut system.smbase_written)
                && let Some(base) = system.msrs.read(index, AMD_SMM_BASE)
            {
                cpu.smbase = base & 0xffff_ffff;
            }
        }
        // Checked first: what was fetched there is not an instruction, so
        // whatever the processor made of it means nothing.
        if let Some(addr) = system.fetched_unmapped.take() {
            return Err(Stop::FetchedUnmapped(addr));
        }
        if let Some(error) = system.trace_error.take() {
            return Err(Stop::Trace(error));
        }
        let outcome = match outcome {
            Ok(outcome) => outcome,
            // Protected-mode kernels also need to handle demand paging and
            // exception-table fixups. Keep the pre-paging firmware stop policy.
            Err(Trap::Fault(fault)) if cpu.long_mode() || cpu.paging() => {
                system.log(format_args!("FAULT {fault:?}"));
                cpu.deliver(system, fault)
                    .map_err(|_| Stop::Trap(Trap::Fault(fault)))?;
                Outcome::Retired
            }
            Err(trap) => return Err(Stop::Trap(trap)),
        };
        if system.chipset.take_smi() {
            self.smi.fill(true);
            self.smi_origin = Some(index);
        }
        if let Some(vector) = system.cores[index].lapic.take_eoi() {
            system.chipset.eoi(vector);
        }
        if let Some((command, destination)) = system.cores[index].lapic.take_command() {
            self.interprocessor_interrupt(index, command, destination);
        }
        Ok(outcome)
    }

    /// Carries out an interrupt command. INIT puts a processor back into its
    /// reset state, waiting; a start-up command then starts it in real mode
    /// at the page the vector names. Other delivery modes are logged only.
    fn interprocessor_interrupt(
        &mut self,
        from: usize,
        command: femu_bus::Reg<u32, ICR::Register>,
        destination: u32,
    ) {
        use ICR::DELIVERY_MODE::Value as Mode;
        use ICR::SHORTHAND::Value as Shorthand;

        let vector = command.read(ICR::VECTOR);
        let mode = command.read_as_enum(ICR::DELIVERY_MODE);
        let shorthand = command.read_as_enum(ICR::SHORTHAND);
        // An INIT that de-asserts a level only resynchronises arbitration.
        let deassert = !command.is_set(ICR::ASSERT) && command.is_set(ICR::LEVEL_TRIGGERED);
        let logical = command.is_set(ICR::LOGICAL);
        let dest = Destination::from_mode(destination, logical);
        let from_x2apic =
            ApicMode::from_msr(self.system.msrs.read(from, IA32_APIC_BASE).unwrap_or(0))
                == ApicMode::X2Apic;
        for target in 0..self.cpus.len() {
            let x2apic =
                ApicMode::from_msr(self.system.msrs.read(target, IA32_APIC_BASE).unwrap_or(0))
                    == ApicMode::X2Apic;
            let addressed = match shorthand {
                Some(Shorthand::ToSelf) => target == from,
                Some(Shorthand::All) => true,
                Some(Shorthand::AllButSelf) => target != from,
                _ if logical => self.system.cores[target]
                    .lapic
                    .matches_logical(destination, x2apic),
                _ => {
                    let target_id = self.system.cores[target].topology.apic_id;
                    dest.matches(target_id, 0, from_x2apic)
                }
            };
            if !addressed {
                continue;
            }
            match mode {
                Some(Mode::Fixed | Mode::LowestPriority) => {
                    self.system.cores[target].lapic.raise(vector as u8);
                }
                Some(Mode::Init) if !deassert => {
                    // INIT keeps SMBASE and SMM format.
                    let smbase = self.cpus[target].smbase;
                    let iedbase = self.cpus[target].iedbase;
                    self.cpus[target] = self.reset_state.clone();
                    self.cpus[target].smbase = smbase;
                    self.cpus[target].iedbase = iedbase;
                    self.system.cores[target].cr0 = 0x6000_0010;
                    self.waiting[target] = true;
                }
                Some(Mode::Smi) => {
                    self.smi[target] = true;
                    if self.smi_origin == Some(target) {
                        self.smi_origin = None;
                    }
                }
                Some(Mode::StartUp) if self.waiting[target] => {
                    let cpu = &mut self.cpus[target];
                    cpu.seg[seg::CS] = Segment {
                        selector: (vector << 8) as u16,
                        base: u64::from(vector) << 12,
                        ..cpu.seg[seg::CS]
                    };
                    cpu.ip = 0;
                    self.waiting[target] = false;
                    self.system.cores[target].started = true;
                }
                _ => {}
            }
        }
        let what = format_args!("IPI {:08x} to {destination:02x}", command.get());
        self.system.log(what);
    }

    /// The next instruction as text.
    pub fn disassemble(&mut self) -> String {
        self.system.current = 0;
        self.system.set_smm(self.cpus[0].smm);
        self.cpus[0].disassemble(&mut self.system)
    }
}

/// The page of a processor's local APIC, unless it is disabled.
fn apic_page(msrs: &MsrBank, core: usize) -> Option<u64> {
    let base = msrs.read(core, IA32_APIC_BASE)?;
    (base & 1 << 11 != 0).then_some(base & 0xf_ffff_f000)
}

impl<C: Chipset> System<C> {
    /// The earliest scheduled event of the chipset and the local APIC
    /// timers, for clock fast-forwarding.
    fn clock_ticks(&self) -> u64 {
        (u128::from(self.clock.now()) * u128::from(self.tsc_mhz) / 1000) as u64
    }

    fn core_tsc(&self, core: usize) -> u64 {
        self.clock_ticks().wrapping_add(self.cores[core].tsc_offset)
    }

    fn tsc(&self) -> u64 {
        self.core_tsc(self.current)
    }

    /// The first nanosecond at which `core`'s TSC reaches `deadline`; a
    /// deadline already reached gives the present.
    fn tsc_deadline_ns(&self, core: usize, deadline: u64) -> u64 {
        let now_tsc = self.core_tsc(core);
        if deadline <= now_tsc {
            return self.clock.now();
        }
        let ticks = u128::from(self.clock_ticks()) + u128::from(deadline - now_tsc);
        let ns = (ticks * 1000).div_ceil(u128::from(self.tsc_mhz));
        u64::try_from(ns).unwrap_or(u64::MAX)
    }

    /// When the first local APIC timer expires.
    fn next_timer_ns(&self) -> Option<u64> {
        let timers = self.cores.iter().enumerate().filter_map(|(i, core)| {
            core.lapic
                .next_event_ns(|deadline| self.tsc_deadline_ns(i, deadline))
        });
        timers.min()
    }

    /// When a tick of the chipset or of a local APIC timer next has something
    /// to do.
    fn next_tick(&self) -> NextTick {
        self.chipset
            .next_tick()
            .min(NextTick::at_deadline(self.next_timer_ns()))
    }

    fn next_event_ns(&self) -> Option<u64> {
        let events = [self.chipset.next_event_ns(), self.next_timer_ns()];
        events.into_iter().flatten().min()
    }

    fn log(&mut self, what: std::fmt::Arguments<'_>) {
        if let Err(error) = self.trace.event(what) {
            self.trace_error.get_or_insert(error);
        }
    }

    /// The RAM offset of `len` bytes at `addr`, if the chipset need not be
    /// asked. Debug builds ask it anyway.
    #[inline]
    fn known_ram(&mut self, addr: u64, len: u64, access: Access) -> Option<u64> {
        let offset = self.pages.ram(addr, len, access)?;
        debug_assert!(
            self.chipset
                .memory(addr, access)
                .is_some_and(|hit| hit.kind == HitKind::Ram && hit.offset == offset),
            "{addr:#x} is no longer RAM at {offset:#x}"
        );
        Some(offset)
    }

    /// Fills `buf` with the code at `addr` if that needs no decode. Debug
    /// builds compare it with what the chipset has there.
    #[inline]
    pub(crate) fn known_code(&mut self, addr: u64, buf: &mut [u8]) -> bool {
        let access = Access {
            write: false,
            fetch: true,
            smm: self.smm,
        };
        if let Some(offset) = self.known_ram(addr, buf.len() as u64, access) {
            self.chipset.ram().load(offset as usize, buf);
            return true;
        }
        let revision = self.chipset.rom_revision();
        let Some(code) = self.pages.rom(addr, buf.len(), revision) else {
            return false;
        };
        buf.copy_from_slice(code);
        if cfg!(debug_assertions) {
            let mut now = vec![0; buf.len()];
            let len = self.chipset.peek(addr, access, &mut now);
            assert_eq!(&now[..len], buf, "{addr:#x} is stale");
        }
        true
    }

    fn tick_chipset(&mut self) {
        self.chipset.tick();
        if C::TICK_REMAPS_DEVICES {
            self.pages.devices_changed();
        }
    }

    /// `len` bytes of cache-as-RAM at `addr`, under the same terms.
    #[inline]
    fn known_cached(&mut self, addr: u64, len: u64, access: Access) -> Option<&mut [u8]> {
        let bytes =
            self.cores[self.current]
                .cache
                .unbacked(addr, len, access, self.pages.decode())?;
        debug_assert!(
            self.chipset
                .memory(addr, access)
                .is_none_or(|hit| hit.kind == HitKind::Rom),
            "{addr:#x} is no longer the cache's"
        );
        Some(bytes)
    }

    /// Reads memory that needs no decode.
    #[inline]
    pub(crate) fn read_known(&mut self, addr: u64, width: Width, access: Access) -> Option<u64> {
        if let Some(offset) = self.known_ram(addr, width.bytes(), access) {
            return Some(self.chipset.ram().read(offset, width));
        }
        let bytes = self.known_cached(addr, width.bytes(), access)?;
        let mut value = [0; 8];
        value[..bytes.len()].copy_from_slice(bytes);
        Some(u64::from_le_bytes(value))
    }

    /// Writes memory that needs no decode, or says that `addr` is not that.
    #[inline]
    pub(crate) fn write_known(
        &mut self,
        addr: u64,
        width: Width,
        value: u64,
        access: Access,
    ) -> bool {
        if let Some(offset) = self.known_ram(addr, width.bytes(), access) {
            self.chipset.ram().write(offset, width, value);
        } else if let Some(bytes) = self.known_cached(addr, width.bytes(), access) {
            bytes.copy_from_slice(&value.to_le_bytes()[..bytes.len()]);
        } else {
            return false;
        }
        true
    }

    /// SMRAM decodes differently in SMM, and devices that check for SMM learn
    /// of it from the next access the chipset decodes.
    pub(crate) fn set_smm(&mut self, smm: bool) {
        if self.smm != smm {
            self.smm = smm;
            self.pages.forget();
        }
    }

    /// Re-evaluates cache-as-RAM after CR0 or a range register changed.
    fn update_cache(&mut self) {
        let current = self.current;
        let msrs = &self.msrs;
        let core = &mut self.cores[current];
        if core
            .cache
            .update(core.cr0, |index| msrs.read(current, index).unwrap_or(0))
        {
            let spans: Vec<_> = self.cores[current].cache.spans().collect();
            match spans.as_slice() {
                [] => self.log(format_args!("CAR off")),
                spans => {
                    for (first, last) in spans {
                        self.log(format_args!("CAR {first:08x}..={last:08x}"));
                    }
                }
            }
        }
    }

    /// An access to memory the cache holds because the bus cannot.
    fn cached(&mut self, addr: u64, width: Width, write: Option<u64>) -> u64 {
        let chipset = &mut self.chipset;
        let cache = &mut self.cores[self.current].cache;
        let access = Access {
            write: false,
            fetch: false,
            smm: self.smm,
        };
        let mut value = write.unwrap_or(0);
        for i in 0..width.bytes() {
            // Bytes the bus does not supply stay all ones.
            let backing = |base: u64, page: &mut [u8]| {
                chipset.peek(base, access, page);
            };
            match write {
                Some(written) => {
                    cache.write(addr + i, (written >> (8 * i)) as u8, backing);
                }
                None => value |= u64::from(cache.read(addr + i, backing)) << (8 * i),
            }
        }
        value & width.mask()
    }

    /// One read (`write` is `None`) or write.
    fn access(&mut self, space: Space, addr: u64, width: Width, write: Option<u64>) -> u64 {
        let (value, wrote_device) = self.carry_out(space, addr, width, write);
        if wrote_device {
            match self.chipset.moved() {
                Moved::Nothing => {}
                Moved::Devices => self.pages.devices_changed(),
                Moved::Memory => self.pages.forget(),
            }
        }
        value
    }

    /// The value, and whether this wrote to a device. An access nothing decodes
    /// reads all ones, as an undriven bus does.
    fn carry_out(
        &mut self,
        space: Space,
        addr: u64,
        width: Width,
        write: Option<u64>,
    ) -> (u64, bool) {
        // The local APIC is part of the processor: IA32_APIC_BASE places and
        // enables its page, ahead of anything the chipset decodes.
        let apic_offset = apic_page(&self.msrs, self.current)
            .and_then(|page| addr.checked_sub(page))
            .filter(|offset| *offset < LocalApic::LEN);
        let cache_covers =
            matches!(space, Space::Memory) && self.cores[self.current].cache.holds(addr);
        let access = Access {
            write: write.is_some(),
            fetch: false,
            smm: self.smm,
        };
        let cores = self.cores.len();
        let hit = match (space, apic_offset) {
            (Space::Memory, Some(offset)) => {
                let apic = &mut self.cores[self.current].lapic;
                Some(Hit::new(apic, offset, "lapic"))
            }
            (Space::Memory, None) => self.chipset.memory(addr, access),
            (Space::Io, _) => self.chipset.port(addr as u16, width),
        };
        let written_back = hit.as_ref().is_some_and(|hit| hit.kind != HitKind::Rom);
        if cache_covers && !written_back {
            let value = self.cached(addr, width, write);
            let cache = &mut self.cores[self.current].cache;
            cache.set_unbacked(addr, access, self.pages.decode());
            return (value, false);
        }
        let (name, digits) = match space {
            Space::Memory => ("MEM", 8),
            Space::Io => ("IO ", 4),
        };
        let mut lost = false;
        let mut wrote_device = false;
        let (value, target) = match hit {
            Some(hit) => {
                match (hit.kind, write) {
                    (HitKind::Ram, _) => {
                        let len = hit.device.bytes().map_or(0, <[u8]>::len);
                        if let Some(loans) = &self.loans {
                            let (cpu, at) = (self.current, &self.trace.at);
                            loans.check(addr..addr + width.bytes(), access.write, || {
                                format!("CPU {cpu} at {at}")
                            });
                        }
                        // Another processor may have its local APIC there.
                        let page = Some(addr & !0xfff);
                        if self.loans.is_none()
                            && (0..cores).all(|core| apic_page(&self.msrs, core) != page)
                        {
                            self.pages.add_ram(addr, hit.offset, len, access);
                        }
                    }
                    (HitKind::Register | HitKind::Quiet | HitKind::Rom, None) => {}
                    (HitKind::Register | HitKind::Quiet | HitKind::Rom, Some(_)) => {
                        wrote_device = true;
                    }
                }
                let value = match write {
                    Some(value) => {
                        lost = hit.kind != HitKind::Ram && self.faults.loses(space.into(), addr);
                        if !lost {
                            hit.device.write(hit.offset, width, value & width.mask());
                        }
                        value
                    }
                    None if hit.kind == HitKind::Ram => hit.device.read(hit.offset, width),
                    None => {
                        let value = hit.device.read(hit.offset, width);
                        self.faults.read(space.into(), addr, value)
                    }
                };
                if hit.kind != HitKind::Register {
                    return (value & width.mask(), wrote_device);
                }
                if write.is_some() {
                    self.idle_time_reads = 0;
                }
                (value, Target::Device(hit))
            }
            None => {
                let target = if matches!(space, Space::Memory)
                    && write.is_none()
                    && matches!(width, Width::B2 | Width::B4)
                    && self.chipset.is_ecam_vendor_id(addr)
                {
                    Target::AbsentPciFunction
                } else {
                    Target::Unmapped
                };
                (write.unwrap_or(width.mask()), target)
            }
        };
        let value = value & width.mask();
        if let Some(audit) = &mut self.trace.audit {
            let (target, offset, coverage) = match &target {
                Target::Device(h) => (
                    h.label.as_ref(),
                    h.offset,
                    // A gap in any byte is a gap, also next to a register
                    // with a model.
                    if (0..width.bytes()).any(|byte| h.device.storage_only(h.offset + byte)) {
                        Coverage::StorageOnly
                    } else {
                        Coverage::Decoded
                    },
                ),
                Target::AbsentPciFunction => {
                    audit.absent_pci_probes += 1;
                    (name.trim(), addr, Coverage::Decoded)
                }
                Target::Unmapped => (name.trim(), addr, Coverage::Unmapped),
            };
            audit.record(AccessEvent {
                target,
                offset,
                width,
                write: write.is_some(),
                value,
                coverage,
            });
        }
        if !self.trace.text_enabled() {
            self.trace.events += 1;
            return (value, wrote_device);
        }
        let target = match target {
            Target::Device(hit) => match hit.device.name(hit.offset) {
                Some(register) => format!("{} {register}", hit.label),
                None => format!("{} +{:x}", hit.label, hit.offset),
            },
            Target::AbsentPciFunction => "(absent PCI function)".to_owned(),
            Target::Unmapped => "(unmapped)".to_owned(),
        };
        let (op, arrow) = if write.is_some() {
            ("write", "<=")
        } else {
            ("read", "=>")
        };
        let op = format!("{op}{}", suffix(width));
        let value_digits = width.bytes() as usize * 2;
        let note = if lost { "  (lost)" } else { "" };
        self.log(format_args!(
            "{name} {op:6} {addr:0digits$x} {arrow} {value:0value_digits$x}  {target}{note}"
        ));
        (value, wrote_device)
    }
}

impl<C: Chipset> Env for System<C> {
    fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
        let access = Access {
            smm: self.smm,
            ..Access::default()
        };
        self.read_known(addr, width, access)
            .unwrap_or_else(|| self.access(Space::Memory, addr, width, None))
    }

    fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
        let access = Access {
            write: true,
            fetch: false,
            smm: self.smm,
        };
        if !self.write_known(addr, width, value, access) {
            self.access(Space::Memory, addr, width, Some(value));
        }
    }

    fn fetch(&mut self, addr: u64, buf: &mut [u8]) {
        let access = Access {
            write: false,
            fetch: true,
            smm: self.smm,
        };
        if self.known_code(addr, buf) {
            return;
        }
        let mut done = 0;
        while done < buf.len() {
            let got = self
                .chipset
                .peek(addr + done as u64, access, &mut buf[done..]);
            if got == 0 {
                break;
            }
            done += got;
        }
        if done == 0 {
            self.fetched_unmapped = Some(addr);
        }
        buf[done..].fill(0xff);
        match self
            .chipset
            .memory(addr, access)
            .map(|hit| (hit.kind, hit.offset))
        {
            Some((HitKind::Ram, offset)) => {
                let len = self.chipset.ram().len();
                self.pages.add_ram(addr, offset, len, access);
            }
            Some((HitKind::Rom, _)) => {
                let chipset = &mut self.chipset;
                let revision = chipset.rom_revision();
                self.pages.add_rom(addr, revision, |base, page| {
                    chipset.peek(base, access, page)
                });
            }
            _ => {}
        }
    }

    fn peek(&mut self, addr: u64, buf: &mut [u8]) -> bool {
        let access = Access {
            write: false,
            fetch: false,
            smm: self.smm,
        };
        // Stores to anything else may stay in the cache that runs as RAM.
        let is_ram = self
            .chipset
            .memory(addr, access)
            .is_some_and(|hit| hit.kind == HitKind::Ram);
        is_ram && self.chipset.peek(addr, access, buf) == buf.len()
    }

    fn io_read(&mut self, port: u16, width: Width) -> u64 {
        self.clock.advance(NANOSECONDS_PER_IO);
        if self.vendor == CpuVendor::Amd
            && width == Width::B1
            && let Some(base) = self.msrs.read(self.current, 0xc001_0073)
            && base != 0
            && u64::from(port) == base + 2
            && self.chipset.cc6_requested()
        {
            self.cores[self.current].cc6 = true;
            return 0;
        }
        self.access(Space::Io, port.into(), width, None)
    }

    fn io_write(&mut self, port: u16, width: Width, value: u64) {
        self.clock.advance(NANOSECONDS_PER_IO);
        self.access(Space::Io, port.into(), width, Some(value));
    }

    fn cpuid(&mut self, leaf: u32, subleaf: u32) -> [u32; 4] {
        let topology = self.cores[self.current].topology;
        let mut regs = (self.cpuid)(leaf, subleaf, topology);
        if leaf == 1 {
            if self.vendor == CpuVendor::Intel {
                // Intel CPUID leaf 1 loads the microcode revision into bits 63:32
                // of IA32_BIOS_SIGN_ID (which software zeroes first). AMD's
                // PATCH_LEVEL holds the patch ID in bits 31:0 and CPUID leaves it alone.
                let rev = self.cores[self.current].microcode_revision;
                self.msrs
                    .set_raw(self.current, IA32_BIOS_SIGN_ID, rev << 32);
            }
            // Initial APIC ID is owned by System (matching CoreState::new(topology)).
            regs[1] = (regs[1] & 0x00ff_ffff) | ((topology.apic_id & 0xff) << 24);
        }
        if (leaf == 0xb || leaf == 0x8000_0026) && regs[1] != 0 {
            // Extended topology reports the processor's own x2APIC ID.
            regs[3] = topology.apic_id;
        }
        let [a, b, c, d] = regs;
        self.log(format_args!(
            "CPUID {leaf:08x}.{subleaf:x} => {a:08x} {b:08x} {c:08x} {d:08x}"
        ));
        regs
    }

    fn rdmsr(&mut self, index: u32) -> Option<u64> {
        if (0x800..=0x83f).contains(&index) {
            let apic_base = self.msrs.read(self.current, IA32_APIC_BASE).unwrap_or(0);
            // x2APIC MSRs require IA32_APIC_BASE.EN (bit 11) and EXTD (bit 10).
            if ApicMode::from_msr(apic_base) != ApicMode::X2Apic {
                return None;
            }
            let lapic = &mut self.cores[self.current].lapic;
            let value = match index {
                0x802 => u64::from(lapic.x2apic_id()),
                0x80d => u64::from(lapic.x2apic_ldr()),
                0x830 => lapic.read_x2apic_icr(),
                0x83f => return None, // write-only Self IPI MSR
                _ => lapic.read(u64::from(index - 0x800) << 4, Width::B4),
            };
            self.log(format_args!(
                "MSR read   {index:08x} => {value:016x}  (x2apic)"
            ));
            return Some(value);
        }
        // A register the model does not know reads as zero and is flagged,
        // rather than faulting: firmware written for this processor only
        // touches registers that exist, so the gap is ours.
        let lapic = &self.cores[self.current].lapic;
        let (value, note) = if index == IA32_TSC_DEADLINE && lapic.has_tsc_deadline() {
            (lapic.tsc_deadline(), "")
        } else if let Some(value) = self.chipset.msr_read(index) {
            (value, "")
        } else {
            match self.msrs.read(self.current, index) {
                _ if index == 0x10 => (self.tsc(), ""),
                Some(value) => (value, ""),
                None => {
                    if let Some(audit) = &mut self.trace.audit {
                        audit.msr(self.current, index, false, 0, Coverage::Unmodelled);
                    }
                    (0, "  (unmodelled)")
                }
            }
        };
        let value = self.faults.read(FaultSpace::Msr, index.into(), value);
        self.log(format_args!("MSR read   {index:08x} => {value:016x}{note}"));
        Some(value)
    }

    fn wrmsr(&mut self, index: u32, value: u64) -> Option<()> {
        self.pages.forget();
        if self.faults.loses(FaultSpace::Msr, index.into()) {
            self.log(format_args!(
                "MSR write  {index:08x} <= {value:016x}  (lost)"
            ));
            return Some(());
        }
        if (0x800..=0x83f).contains(&index) {
            let apic_base = self.msrs.read(self.current, IA32_APIC_BASE).unwrap_or(0);
            if ApicMode::from_msr(apic_base) != ApicMode::X2Apic {
                return None;
            }
            let lapic = &mut self.cores[self.current].lapic;
            match index {
                0x80d => return None, // read-only Logical Destination Register
                0x830 => lapic.write_x2apic_icr(value),
                0x83f if value >> 8 != 0 => return None, // bits [63:8] are reserved
                0x83f => lapic.raise(value as u8),
                _ => {
                    lapic.write(
                        u64::from(index - 0x800) << 4,
                        Width::B4,
                        value & 0xffff_ffff,
                    );
                }
            }
            if let Some(audit) = &mut self.trace.audit {
                audit.msr(self.current, index, true, value, Coverage::Decoded);
            }
            self.log(format_args!(
                "MSR write  {index:08x} <= {value:016x}  (x2apic)"
            ));
            self.idle_time_reads = 0;
            return Some(());
        }
        let result = if index == 0x10 {
            // IA32_TIME_STAMP_COUNTER changes this core's epoch, not device time.
            self.cores[self.current].tsc_offset = value.wrapping_sub(self.clock_ticks());
            MsrWrite::Written
        } else if index == IA32_TSC_DEADLINE && self.cores[self.current].lapic.has_tsc_deadline() {
            self.cores[self.current].lapic.write_tsc_deadline(value);
            MsrWrite::Written
        } else {
            self.smbase_written |= index == AMD_SMM_BASE;
            self.msrs.write(self.current, index, value)
        };
        let (coverage, note) = match result {
            MsrWrite::Written => (Coverage::Decoded, ""),
            MsrWrite::Locked => (Coverage::Locked, "  (locked)"),
            MsrWrite::ReadOnly => (Coverage::ReadOnly, "  (read-only)"),
            MsrWrite::Unmodelled => (Coverage::Unmodelled, "  (unmodelled)"),
        };
        if let Some(audit) = &mut self.trace.audit {
            let status = match index {
                AMD_PATCH_LOADER | IA32_BIOS_UPDT_TRIG => Coverage::AssumedSuccess,
                0x250 | 0x258..=0x259 | 0x268..=0x26f if coverage == Coverage::Decoded => {
                    Coverage::StorageOnly
                }
                _ => coverage,
            };
            audit.msr(self.current, index, true, value, status);
        }
        self.log(format_args!("MSR write  {index:08x} <= {value:016x}{note}"));
        if car::is_range_register(index) {
            self.update_cache();
        }
        if index == AMD_PATCH_LOADER {
            // The value is the patch's address; its header has the patch ID
            // at +4, which PATCH_LEVEL (8Bh) reports in bits 31:0. The patch
            // is not checked or applied.
            let revision = self.access(Space::Memory, value + 4, Width::B4, None);
            self.msrs.set_raw(self.current, IA32_BIOS_SIGN_ID, revision);
        }
        if index == IA32_BIOS_UPDT_TRIG && value >= 48 {
            // The value points at the update's data, 48 bytes into it; the
            // header has the revision. The update is not checked or applied.
            let revision = self.access(Space::Memory, value - 48 + 4, Width::B4, None);
            self.cores[self.current].microcode_revision = revision;
        }
        self.idle_time_reads = 0;
        self.chipset.msr_written(index, value);
        Some(())
    }

    fn rdtsc(&mut self) -> u64 {
        let now = self.clock.now();
        // The time another processor needs for its work must not be skipped.
        if !self.fast_forward || self.others_run || self.skip_limit_ns <= now {
            self.clock.advance(NANOSECONDS_PER_IO);
        } else {
            self.idle_time_reads = self.idle_time_reads.saturating_add(1);
            let max_step = match self.idle_time_reads {
                0..=15 => NANOSECONDS_PER_IO,
                16..=31 => 10_000,
                32..=63 => 100_000,
                _ => 1_000_000,
            }
            .min(self.skip_limit_ns - now);
            match self.next_event_ns() {
                Some(next) if next <= now => {
                    self.tick_chipset();
                    self.clock.advance(NANOSECONDS_PER_IO);
                }
                Some(next) => {
                    let step = (next - now).min(max_step);
                    self.clock.advance(step);
                    if step > NANOSECONDS_PER_IO {
                        self.tick_chipset();
                    }
                }
                None => {
                    self.clock.advance(max_step);
                    if max_step > NANOSECONDS_PER_IO {
                        self.tick_chipset();
                    }
                }
            }
        }
        self.tsc()
    }

    fn cr0_written(&mut self, cr0: u64) {
        self.cores[self.current].cr0 = cr0;
        self.update_cache();
    }

    fn cache_invalidated(&mut self) {
        if self.cores[self.current].cache.invalidate() {
            self.log(format_args!("CAR invalidated"));
        }
    }
}

impl From<Stop> for StopReason {
    fn from(stop: Stop) -> Self {
        match stop {
            Stop::Halted => Self::Halted,
            Stop::Trap(Trap::Fault(fault)) => Self::Fault(format!("{fault:?}")),
            Stop::Trap(Trap::Unimplemented(what)) => Self::Unimplemented(what),
            Stop::FetchedUnmapped(addr) => Self::FetchedUnmapped(addr),
            Stop::Trace(err) => Self::Trace(err),
        }
    }
}

impl<C: Chipset> Runnable for Machine<C> {
    fn burst(&mut self, limit: u64, recent: &mut Recent) -> Result<(), StopReason> {
        let before = self.system.instructions;
        self.run_burst(limit, recent);
        if self.system.instructions == before {
            self.sleep(limit, recent)?;
        }
        Ok(())
    }

    fn step(&mut self) -> Result<(), StopReason> {
        Machine::step(self).map_err(StopReason::from)
    }

    fn pc(&self) -> Pc {
        Pc::Segmented(self.cpus[0].seg[seg::CS].selector, self.cpus[0].ip)
    }

    fn disassemble(&mut self) -> String {
        Machine::disassemble(self)
    }

    fn instructions(&self) -> u64 {
        self.system.instructions
    }

    fn trace(&self) -> &Trace {
        &self.system.trace
    }

    fn trace_mut(&mut self) -> &mut Trace {
        &mut self.system.trace
    }

    fn peek_memory(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        if self.system.cores[0].cache.peek(addr).is_some() {
            for (i, b) in buf.iter_mut().enumerate() {
                *b = self.system.cores[0]
                    .cache
                    .peek(addr + i as u64)
                    .unwrap_or(0xff);
            }
            return buf.len();
        }
        self.system.chipset.peek(
            addr,
            Access {
                write: false,
                fetch: false,
                smm: false,
            },
            buf,
        )
    }

    fn report_gaps(&mut self) {
        if let Some(audit) = &mut self.system.trace.audit {
            self.system.chipset.report_gaps(audit);
            if self.system.vendor != CpuVendor::Amd {
                return;
            }
            // AMD C-state reads terminate at the CPU, before a peripheral
            // can respond. Check the programmed port on each core against
            // the chipset's current decode without issuing an I/O read.
            let msrs = &self.system.msrs;
            for cpu in 0..self.cpus.len() {
                if let Some(base) = msrs.read(cpu, 0xc001_0073).filter(|&v| v != 0)
                    && let Some(hit) = self.system.chipset.port(base as u16, Width::B1)
                {
                    let gap = format!(
                        "FirmwareGap CStateBaseAddr {base:#x} overlaps {}",
                        hit.label
                    );
                    *audit.gaps.entry(gap).or_default() += 1;
                }
                // Compare only cores firmware has initialized, not APs
                // still held at reset. Ignore transient MTRR edit access.
                if cpu == 0
                    || !self.system.cores[cpu].started
                    || self.system.cores[cpu].topology.socket
                        != self.system.cores[0].topology.socket
                {
                    continue;
                }
                for (index, mask, name) in [
                    (0xc001_0010, 0x74_0000, "SYSCFG DRAM routing"),
                    (0xc001_001a, u64::MAX, "TOP_MEM"),
                    (0xc001_001d, u64::MAX, "TOP_MEM2"),
                    (0xc001_0058, u64::MAX, "MMIO_CFG_BASE"),
                ] {
                    if let (Some(bsp), Some(ap)) = (msrs.read(0, index), msrs.read(cpu, index))
                        && (bsp ^ ap) & mask != 0
                    {
                        let gap = format!(
                            "FirmwareGap cpu{cpu} {name} {ap:#x} differs from BSP {bsp:#x}"
                        );
                        *audit.gaps.entry(gap).or_default() += 1;
                    }
                }
            }
        }
    }

    fn dump_state(&self) {
        eprintln!("{}", self.cpus[0]);
        for (index, cpu) in self.cpus.iter().enumerate().skip(1) {
            let state = if self.waiting[index] {
                "waiting for SIPI"
            } else if cpu.in_mwait() {
                "in MWAIT"
            } else if cpu.halted {
                "halted"
            } else {
                "running"
            };
            let (cs, ip) = (cpu.seg[seg::CS].selector, cpu.ip);
            eprintln!("cpu{index}: {cs:04x}:{ip:08x} {state}");
        }
        if let Some(cpu) = self.cpus.get(1) {
            eprintln!("cpu1:\n{cpu}");
        }
    }
}

#[cfg(test)]
mod tests {
    use femu_bus::{Line, Ram, Rom};
    use iced_x86::IcedError;
    use iced_x86::code_asm::{
        CodeAssembler, ah, al, ax, byte_ptr, ds, dword_ptr, eax, ecx, edi, edx, sp, ss, word_ptr,
    };

    use super::*;
    use crate::lapic::LvtTimer;
    use crate::pic::Pic;
    use crate::pit::Pit;

    const CAR: u64 = 0xfef0_0000;
    const FLASH: u64 = 0xfffe_0000;

    /// A register with a model, and one that only stores.
    #[derive(Device, Default)]
    struct HalfModelled {
        #[reg(0)]
        modelled: femu_bus::Reg<u16>,
        #[block(2, len = 2)]
        stored: femu_bus::Latch<2>,
    }

    /// Flash below 4 GiB, low RAM, and the timer on the interrupt
    /// controller: the least a PC can be.
    struct Minimal {
        flash: Rom,
        ram: femu_bus::Ram,
        pic: Pic,
        pit: Pit,
        half_modelled: HalfModelled,
        /// Whether it tells when its timer fires next, so that sleep can be
        /// skipped up to then.
        tells: bool,
    }

    impl Minimal {
        /// The flash is decoded below 4 GiB and again below 1 MiB.
        fn flash_offset(addr: u64) -> Option<u64> {
            match addr {
                0xe_0000..0x10_0000 => Some(addr - 0xe_0000),
                FLASH..0x1_0000_0000 => Some(addr - FLASH),
                _ => None,
            }
        }
    }

    impl Chipset for Minimal {
        fn ram(&mut self) -> &mut Ram {
            &mut self.ram
        }

        fn rom_revision(&self) -> u64 {
            0
        }
        fn memory(&mut self, addr: u64, _access: Access) -> Option<Hit<'_>> {
            if let Some(offset) = Self::flash_offset(addr) {
                return Some(Hit::new(&mut self.flash, offset, "flash").rom());
            }
            (addr < 0x1_0000).then(|| Hit::new(&mut self.ram, addr, "ram").ram())
        }

        fn port(&mut self, port: u16, _width: Width) -> Option<Hit<'_>> {
            let offset = u64::from(port & 3);
            match port {
                0x20..0x22 => Some(Hit::new(&mut self.pic.master, offset, "pic")),
                0x40..0x44 => Some(Hit::new(&mut self.pit, offset, "pit")),
                0x80..0x84 => Some(Hit::new(&mut self.half_modelled, offset, "half")),
                _ => None,
            }
        }

        fn peek(&mut self, addr: u64, _access: Access, buf: &mut [u8]) -> usize {
            let bytes = match Self::flash_offset(addr) {
                Some(offset) => &self.flash.bytes().expect("a ROM has bytes")[offset as usize..],
                None if addr < 0x1_0000 => {
                    &self.ram.bytes().expect("RAM has bytes")[addr as usize..]
                }
                None => return 0,
            };
            let len = bytes.len().min(buf.len());
            buf[..len].copy_from_slice(&bytes[..len]);
            len
        }

        fn tick(&mut self) {
            self.pit.tick();
        }

        fn next_tick(&self) -> NextTick {
            if self.tells {
                NextTick::at_deadline(self.pit.next_event_ns())
            } else {
                NextTick::Every
            }
        }

        fn interrupt_pending(&mut self) -> bool {
            self.pic.pending()
        }

        fn acknowledge_interrupt(&mut self) -> u8 {
            self.pic.acknowledge()
        }
    }

    /// A machine whose flash holds each `(offset in segment F000h, bytes)`
    /// and starts executing at the first of them.
    fn machine_with_cores(code: &[(u16, &[u8])], cores: usize) -> Machine<Minimal> {
        let mut flash: Vec<u8> = (0..0x2_0000u32).map(|i| i as u8).collect();
        for (at, bytes) in code {
            let base = 0x1_0000 + usize::from(*at);
            flash[base..base + bytes.len()].copy_from_slice(bytes);
        }
        // A near jump from the reset vector at f000:fff0.
        let entry = code.first().map_or(0, |(at, _)| *at);
        flash[0x1_fff0] = 0xe9;
        flash[0x1_fff1..0x1_fff3].copy_from_slice(&entry.wrapping_sub(0xfff3).to_le_bytes());
        let (clock, irq0) = (Clock::new(), Line::new());
        let mut lines: [Line; 16] = std::array::from_fn(|_| Line::new());
        lines[0] = irq0.clone();
        let chipset = Minimal {
            flash: Rom::new(flash),
            ram: femu_bus::Ram::new(0x1_0000),
            pic: Pic::new(lines),
            pit: Pit::new(clock.clone(), irq0),
            half_modelled: HalfModelled::default(),
            tells: false,
        };
        let mut msrs: Vec<_> = (0x200..0x210)
            .chain([0x2ff])
            .map(|index| crate::MsrSpec::rw(index, 0))
            .collect();
        msrs.push(crate::MsrSpec::rw(IA32_APIC_BASE, 0xfee0_0800));
        let model = CpuModel {
            vendor: CpuVendor::Intel,
            signature: 0x6e8,
            // MONITOR and MWAIT.
            cpuid: |leaf, _, _| [u32::from(leaf == 0), 0, u32::from(leaf == 1) << 3, 0],
            msrs,
            cores,
            topology: Vec::new(),
            tsc_mhz: 1000,
            smm_format: femu_x86::SmmFormat::Intel,
        };
        Machine::new(chipset, model, clock, Trace::new(Box::new(io::sink())))
    }

    fn machine(code: &[(u16, &[u8])]) -> Machine<Minimal> {
        machine_with_cores(code, 1)
    }

    /// Assembles a real-mode program for offset `at` of the flash.
    fn assemble(
        at: u16,
        program: impl FnOnce(&mut CodeAssembler) -> Result<(), IcedError>,
    ) -> (u16, Vec<u8>) {
        let mut a = CodeAssembler::new(16).unwrap();
        program(&mut a).unwrap();
        (at, a.assemble(at.into()).unwrap())
    }

    /// What wakes the processor in [`sleeper`].
    #[derive(Debug, Clone, Copy, PartialEq)]
    enum Waker {
        PeriodicPit,
        OneShotPit,
        PeriodicApic,
    }

    const TICKS: u32 = 0x500;
    const COUNTS: u32 = 0x502;
    const STACK: u32 = 0x7000;
    const APIC_EOI: u64 = 0xfee0_00b0;

    /// Starts counter 0 to end in half a millisecond, before MWAIT does.
    fn start_pit(a: &mut CodeAssembler, waker: Waker) -> Result<(), IcedError> {
        a.mov(
            al,
            if waker == Waker::OneShotPit {
                0x30
            } else {
                0x34
            },
        )?;
        a.out(0x43, al)?;
        for byte in 597u16.to_le_bytes() {
            a.mov(al, u32::from(byte))?;
            a.out(0x40, al)?;
        }
        Ok(())
    }

    /// Halts between interrupts. The handler counts them, and adds up the
    /// counts of the PIT that it finds, which tell when they came.
    fn sleeper(waker: Waker) -> [(u16, Vec<u8>); 2] {
        const HANDLER: u16 = 0x200;
        let main = assemble(0x100, |a| {
            a.cli()?;
            a.xor(ax, ax)?;
            a.mov(ds, ax)?;
            a.mov(ss, ax)?;
            a.mov(sp, STACK)?;
            a.mov(word_ptr(0x20 * 4), u32::from(HANDLER))?;
            a.mov(word_ptr(0x20 * 4 + 2), 0xf000u32)?;
            let mask = if waker == Waker::PeriodicApic {
                0xff
            } else {
                0xfe
            };
            // Interrupts from vector 20h, and at most IRQ0 of them.
            for (port, value) in [
                (0x20, 0x11),
                (0x21, 0x20),
                (0x21, 4),
                (0x21, 1),
                (0x21, mask),
            ] {
                a.mov(al, value)?;
                a.out(port, al)?;
            }
            start_pit(a, waker)?;
            let mut idle = a.create_label();
            a.set_label(&mut idle)?;
            a.sti()?;
            a.hlt()?;
            a.jmp(idle)
        });
        let handler = assemble(HANDLER, |a| {
            a.inc(word_ptr(TICKS))?;
            a.xor(ax, ax)?;
            a.out(0x43, al)?;
            a.in_(al, 0x40)?;
            a.mov(ah, al)?;
            a.in_(al, 0x40)?;
            a.xchg(al, ah)?;
            a.add(word_ptr(COUNTS), ax)?;
            match waker {
                Waker::PeriodicPit => {}
                Waker::OneShotPit => start_pit(a, waker)?,
                Waker::PeriodicApic => {
                    a.mov(edi, APIC_EOI as u32)?;
                    a.mov(dword_ptr(edi).es(), 0u32)?;
                }
            }
            a.mov(al, 0x20u32)?;
            a.out(0x20, al)?;
            a.iret()
        });
        [main, handler]
    }

    /// Runs to `limit` instructions or until nothing can wake the machine.
    /// Returns how many times it had to be asked.
    fn run_to(machine: &mut Machine<Minimal>, limit: u64) -> u64 {
        let mut recent = Recent::default();
        let mut calls = 0;
        while machine.system.instructions < limit {
            let before = machine.system.instructions;
            let mut ran = Runnable::burst(machine, limit, &mut recent);
            assert!(machine.system.instructions <= limit);
            if ran.is_ok() && machine.system.instructions == before {
                ran = Runnable::step(machine);
            }
            match ran {
                Ok(()) => {}
                Err(StopReason::Halted) => break,
                Err(stop) => panic!("{stop:?}"),
            }
            calls += 1;
        }
        calls
    }

    /// Skipped sleep ends as stepping through it would: at the same time, with
    /// the same interrupts taken.
    #[test]
    fn skipped_sleep_ends_where_stepping_would() {
        for waker in [Waker::PeriodicPit, Waker::OneShotPit, Waker::PeriodicApic] {
            let code = sleeper(waker);
            let code = code.each_ref().map(|(at, bytes)| (*at, &bytes[..]));
            let [(stepped, all_calls), (skipped, fewer_calls)] = [false, true].map(|tells| {
                let mut machine = machine(&code);
                machine.system.chipset.tells = tells;
                if waker == Waker::PeriodicApic {
                    machine.cpus[0].seg[seg::ES].limit = u32::MAX;
                    let lapic = &mut machine.system.cores[0].lapic;
                    let timer = LvtTimer::MODE::Periodic + LvtTimer::VECTOR.val(0x20);
                    lapic.write(0xf0, Width::B4, 0x1ff);
                    lapic.write(0x320, Width::B4, timer.value.into());
                    lapic.write(0x380, Width::B4, 70_001);
                }
                // A tenth of a second, and not a whole quantum at the end.
                let calls = run_to(&mut machine, 10_000_001);
                let ram = &mut machine.system.chipset.ram;
                let ticks = ram.read(TICKS.into(), Width::B2);
                let counts = ram.read(COUNTS.into(), Width::B2);
                let time = (machine.system.instructions, machine.system.clock.now());
                ((ticks, counts, time, machine.cpus[0].gpr), calls)
            });
            assert_eq!(skipped, stepped, "{waker:?}");
            assert!(stepped.0 > 50, "{waker:?}: {} interrupts", stepped.0);
            assert!(
                fewer_calls * 20 < all_calls,
                "{waker:?}: {fewer_calls} of {all_calls} calls"
            );
        }
    }

    /// An interrupt that is taken wakes whoever watches the stack, even if the
    /// processor that takes it halts again at once.
    #[test]
    fn a_push_by_an_interrupt_ends_mwait_on_time() {
        const WATCHER: u16 = 0x300;
        const WOKEN_AT: u32 = 0x506;
        let [main, _] = sleeper(Waker::PeriodicPit);
        let handler = assemble(0x200, |a| a.hlt());
        let watcher = assemble(WATCHER, |a| {
            a.xor(ax, ax)?;
            a.mov(ds, ax)?;
            a.xor(ecx, ecx)?;
            a.xor(edx, edx)?;
            a.mov(ax, STACK - 2)?;
            a.monitor()?;
            a.xor(eax, eax)?;
            a.mwait()?;
            a.out(0x43, al)?;
            a.in_(al, 0x40)?;
            a.mov(byte_ptr(WOKEN_AT), al)?;
            a.in_(al, 0x40)?;
            a.mov(byte_ptr(WOKEN_AT + 1), al)?;
            a.cli()?;
            a.hlt()
        });
        let code = [&main, &handler, &watcher].map(|(at, bytes)| (*at, &bytes[..]));
        let [stepped, skipped] = [false, true].map(|tells| {
            let mut machine = machine_with_cores(&code, 2);
            machine.system.chipset.tells = tells;
            // MONITOR watches cached memory only.
            for core in 0..2 {
                machine.system.current = core;
                enable(&mut machine.system, 0, 0x1_0000);
            }
            machine.waiting[1] = false;
            machine.cpus[1].ip = WATCHER.into();
            machine.cpus[1].seg[seg::CS].base = 0xf_0000;
            run_to(&mut machine, 1_000_000);
            assert!(!machine.cpus[1].in_mwait() && machine.cpus[1].halted);
            let ram = &mut machine.system.chipset.ram;
            (
                ram.read(WOKEN_AT.into(), Width::B2),
                machine.system.clock.now(),
            )
        });
        assert_ne!(stepped.0, 0, "the watcher woke");
        assert_eq!(skipped, stepped);
    }

    #[test]
    fn lent_memory_is_watched_on_every_access() {
        let mut system = machine(&[]).system;
        let loans = Loans::default();
        system.set_loans(loans.clone());
        // The first access to a page would let later ones skip the chipset.
        system.mem_write(0x1000, Width::B4, 0);
        loans.lend(0, "buffer", 0x1100..0x1200, femu_bus::LoanUse::Writes);
        system.mem_write(0x10fe, Width::B4, 0);
        system.mem_read(0x11ff, Width::B1);
        system.mem_read(0x1200, Width::B4);
        let found: Vec<_> = loans.take_violations();
        let found: Vec<_> = found.iter().map(|v| (v.addr, v.write)).collect();
        assert_eq!(found, [(0x10fe, true), (0x11ff, false)]);
    }

    #[test]
    fn an_access_that_reaches_a_storage_only_byte_is_a_gap() {
        let mut system = machine(&[]).system;
        system.trace.audit = Some(crate::Audit::new(None));
        system.io_read(0x80, Width::B2);
        system.io_read(0x80, Width::B4);
        system.io_read(0x82, Width::B2);
        let gaps = system.trace.audit.unwrap().gaps;
        let gaps: Vec<&str> = gaps.keys().map(String::as_str).collect();
        let expected = [
            "StorageOnly read half+00000000/4",
            "StorageOnly read half+00000002/2",
        ];
        assert_eq!(gaps, expected);
    }

    #[test]
    fn resetting_the_tsc_does_not_rewind_devices_or_other_cores() {
        let mut system = machine_with_cores(&[], 2).system;
        system.clock.advance(500);
        system.wrmsr(0x10, 0).unwrap();
        assert_eq!(system.rdmsr(0x10), Some(0));
        assert_eq!(system.rdtsc(), NANOSECONDS_PER_IO);
        system.current = 1;
        assert_eq!(system.rdmsr(0x10), Some(500 + NANOSECONDS_PER_IO));
    }

    /// The sequence firmware uses: a write-back range, ranges on, cache on.
    fn enable(system: &mut System<Minimal>, base: u64, len: u64) {
        system.wrmsr(0x200, base | 6);
        system.wrmsr(0x201, !(len - 1) & 0xf_ffff_f000 | 1 << 11);
        system.wrmsr(0x2ff, 1 << 11);
        system.cr0_written(0x0000_0011);
    }

    #[test]
    fn a_write_back_range_over_nothing_holds_data() {
        let mut system = machine(&[]).system;
        system.mem_write(CAR, Width::B4, 0x1234_5678);
        assert_eq!(system.mem_read(CAR, Width::B4), 0xffff_ffff, "no cache yet");

        enable(&mut system, CAR, 0x8_0000);
        assert_eq!(system.mem_read(CAR + 0x10, Width::B4), 0xffff_ffff);
        system.mem_write(CAR + 0x7_fffc, Width::B4, 0x1234_5678);
        system.mem_write(CAR + 0xffe, Width::B4, 0xaabb_ccdd); // across two pages
        assert_eq!(system.mem_read(CAR + 0x7_fffc, Width::B4), 0x1234_5678);
        assert_eq!(system.mem_read(CAR + 0xffe, Width::B4), 0xaabb_ccdd);
        // One byte past the range is still open bus.
        system.mem_write(CAR + 0x8_0000, Width::B1, 0);
        assert_eq!(system.mem_read(CAR + 0x8_0000, Width::B1), 0xff);

        // Disabling the cache stops new fills but keeps the lines it holds.
        system.cr0_written(0x4000_0011);
        assert_eq!(system.mem_read(CAR + 0x7_fffc, Width::B4), 0x1234_5678);
        assert_eq!(system.mem_read(CAR + 0x1_0000, Width::B4), 0xffff_ffff);
        system.mem_write(CAR + 0x1_0000, Width::B4, 0);
        assert_eq!(system.mem_read(CAR + 0x1_0000, Width::B4), 0xffff_ffff);
        system.cr0_written(0x0000_0011);
        assert_eq!(system.mem_read(CAR + 0x7_fffc, Width::B4), 0x1234_5678);

        // INVD drops them.
        system.cache_invalidated();
        assert_eq!(system.mem_read(CAR + 0x7_fffc, Width::B4), 0xffff_ffff);
    }

    #[test]
    fn a_write_back_range_over_flash_reads_it_and_keeps_writes() {
        let mut system = machine(&[]).system;
        let top = 0xffff_e000;
        enable(&mut system, top, 0x1000);
        assert_eq!(system.mem_read(top + 0x123, Width::B1), 0x23);
        system.mem_write(top + 0x123, Width::B1, 0x99);
        assert_eq!(system.mem_read(top + 0x123, Width::B1), 0x99);
        assert_eq!(system.mem_read(top + 0x124, Width::B1), 0x24);
        // Flash outside the range is still read-only.
        system.mem_write(top - 0x1000, Width::B1, 0x99);
        assert_eq!(system.mem_read(top - 0x1000, Width::B1), 0x00);
    }

    #[test]
    fn x2apic_msr_permissions_and_cluster_broadcast_ipis() {
        let mut m = machine_with_cores(&[], 2);
        // Enable x2APIC (EN | EXTD) on both cores and assign distinct cluster IDs.
        m.system.msrs.write(0, IA32_APIC_BASE, 0xfee0_0c00);
        m.system.msrs.write(1, IA32_APIC_BASE, 0xfee0_0c00);
        m.system.cores[0].lapic = LocalApic::new(0x000, m.system.clock.clone(), true);
        m.system.cores[0].topology.apic_id = 0x000;
        m.system.cores[1].lapic = LocalApic::new(0x104, m.system.clock.clone(), true);
        m.system.cores[1].topology.apic_id = 0x104;

        m.system.current = 1;
        assert_eq!(m.system.rdmsr(0x80d), Some((0x10 << 16) | (1 << 4)));
        assert_eq!(m.system.wrmsr(0x80d, 0), None, "LDR is read-only");
        assert_eq!(m.system.rdmsr(0x83f), None, "SELF_IPI is write-only");
        assert_eq!(m.system.wrmsr(0x83f, 0x141), None, "reserved bits #GP");

        // Self-IPI via MSR 0x83f delivers to the issuing core only.
        assert_eq!(m.system.wrmsr(0x83f, 0x41), Some(()));
        assert_eq!(m.system.cores[1].lapic.next_vector(), Some(0x41));
        assert_eq!(m.system.cores[0].lapic.next_vector(), None);

        // Cluster logical IPI (bit 11 = logical, dest = cluster 0x10 | mask bit 4).
        m.system.current = 0;
        let cmd = ((0x10u64 << 16 | (1 << 4)) << 32) | (1 << 11) | 0x52;
        m.system.wrmsr(0x830, cmd).unwrap();
        let (icr, dest) = m.system.cores[0].lapic.take_command().unwrap();
        m.interprocessor_interrupt(0, icr, dest);
        assert_eq!(m.system.cores[1].lapic.next_vector(), Some(0x52));
        assert_eq!(m.system.cores[0].lapic.next_vector(), None);

        // Logical broadcast (u32::MAX) delivers to all x2APIC cores.
        let bcast = (u64::from(u32::MAX) << 32) | (1 << 11) | 0x63;
        m.system.wrmsr(0x830, bcast).unwrap();
        let (icr, dest) = m.system.cores[0].lapic.take_command().unwrap();
        m.interprocessor_interrupt(0, icr, dest);
        assert_eq!(m.system.cores[0].lapic.next_vector(), Some(0x63));
        assert_eq!(m.system.cores[1].lapic.next_vector(), Some(0x63));
    }

    /// Firmware marks RAM write-back, which is the type of cache-as-RAM too.
    #[test]
    fn mwait_can_watch_write_back_ram_but_not_cache_as_ram() {
        let mut system = machine_with_cores(&[], 1).system;
        enable(&mut system, 0, 0x1_0000);
        system.mem_write(0x4000, Width::B1, 0x5a);
        let mut line = [0; 64];
        assert!(system.peek(0x4000, &mut line));
        assert_eq!(line[0], 0x5a);

        enable(&mut system, CAR, 0x1000);
        assert!(!system.peek(CAR, &mut line));
        assert!(!system.peek(FLASH, &mut line));
    }

    #[test]
    fn real_ram_and_other_range_types_are_left_alone() {
        let mut system = machine(&[]).system;
        // Over RAM the cache is transparent: the write reaches the RAM.
        enable(&mut system, 0, 0x1_0000);
        system.mem_write(0x100, Width::B2, 0xbeef);
        assert_eq!(system.chipset.ram.read(0x100, Width::B2), 0xbeef);
        // A write-protect range holds nothing.
        enable(&mut system, CAR, 0x8_0000);
        system.wrmsr(0x200, CAR | 5);
        system.mem_write(CAR, Width::B1, 0x12);
        assert_eq!(system.mem_read(CAR, Width::B1), 0xff);
    }

    #[test]
    fn tsc_deadline_tracks_live_unsigned_tsc() {
        let mut system = machine(&[]).system;
        // Default test model has CPUID.1:ECX[24] = 0, so TSC-deadline stays disabled.
        assert!(!system.cores[0].lapic.has_tsc_deadline());

        system.cores[0].lapic =
            LocalApic::new(0, system.clock.clone(), false).with_tsc_deadline(true);
        // Select TSC-deadline mode (bits 18:17 = 10b), vector 0x41, unmasked.
        system.mem_write(0xfee0_0320, Width::B4, (2 << 17) | 0x41);
        system.mem_write(0xfee0_0380, Width::B4, 1234);
        assert_eq!(system.mem_read(0xfee0_0380, Width::B4), 0);

        // Far-future deadline (>= 2^63) must not fire immediately at TSC 0.
        let far = 0x8000_0000_0000_0000;
        system.wrmsr(IA32_TSC_DEADLINE, far).unwrap();
        let now = system.clock.now();
        assert!(system.next_event_ns().unwrap() > now);
        let tsc = system.tsc();
        system.cores[0].lapic.tick(tsc);
        assert_eq!(system.cores[0].lapic.next_vector(), None);

        // Moving IA32_TIME_STAMP_COUNTER past the armed deadline makes it due immediately.
        system.wrmsr(0x10, far).unwrap();
        assert_eq!(system.next_event_ns(), Some(now));
        let tsc = system.tsc();
        system.cores[0].lapic.tick(tsc);
        assert_eq!(system.cores[0].lapic.next_vector(), Some(0x41));
        assert_eq!(system.rdmsr(IA32_TSC_DEADLINE), Some(0));

        // Near u64::MAX, a small unsigned deadline is already in the past.
        system.wrmsr(0x10, u64::MAX - 10).unwrap();
        system.wrmsr(IA32_TSC_DEADLINE, 5).unwrap();
        assert_eq!(system.next_event_ns(), Some(system.clock.now()));
    }
}
