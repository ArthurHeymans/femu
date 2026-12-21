// SPDX-License-Identifier: MIT OR Apache-2.0
//! Native `femu` x86-64 host exercise against `femu_mec1653::Machine`.
//!
//! Compiles `crates/mec1653/host-guest/src/main.rs` with `rustc` for
//! `x86_64-unknown-none`, loads its ELF64 `PT_LOAD` segments into a
//! [`femu_pc::test_board::TestBoard`], mounts `femu_mec1653::Machine` as a
//! native [`femu_bus::IoPeripheral`] on EC0 ports `0x62` and `0x66` synchronized
//! to [`femu_bus::Clock`], and executes real x86-64 instructions performing EC0
//! startup drain, `fstart`-adapted H8 identity reads, and ACPI EC commands.
//!
//! Usage:
//! `cargo run -p femu-mec1653 --example ec0_host_exercise -- --flash <t480-ec.bin>`
//!
//! Prerequisite toolchain target for compiling `host-guest`:
//! `rustup target add x86_64-unknown-none`

#![forbid(unsafe_code)]

use std::any::Any;
use std::cell::RefCell;
use std::env;
use std::fmt;
use std::fs::{self, File};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
use std::rc::Rc;

use femu_bus::{Clock, Device, DeviceViolation, DmaContext, IoPeripheral, Line, Width};
use femu_mec1653::Machine as Mec1653Machine;
use femu_pc::coreboot::test_cpu_model;
use femu_pc::test_board::TestBoard;
use femu_pc::{Machine as PcMachine, Stop, Trace};
use femu_x86::{Segment, Table, gpr, seg};
use zerocopy::{FromBytes, Immutable, KnownLayout, Unaligned};

const RAM_BYTES: usize = 2 * 1024 * 1024;
const GDT_ADDR: u64 = 0x0000_0500;
const PML4_ADDR: u64 = 0x0000_1000;
const PDPT_ADDR: u64 = 0x0000_2000;
const PD_ADDR: u64 = 0x0000_3000;
const REPORT_ADDR: usize = 0x0000_8000;
const GUEST_IMAGE_BASE: u64 = 0x0001_0000;
const STACK_TOP: u64 = 0x001f_0000;

const EC0_DATA_PORT: u16 = 0x0062;
const EC0_STATUS_CMD_PORT: u16 = 0x0066;
const KBC_DATA_PORT: u16 = 0x0060;
const KBC_STATUS_CMD_PORT: u16 = 0x0064;
/// Test fixture, not hardware: the guest asks the harness for a physical
/// event (1/2 key 0,0 down/up, 3/4 AC off/on) at its current time.
const STIMULUS_PORT: u16 = 0x00e0;
/// One general-purpose event standing in for the PCH GPE that `-EC_SCI`
/// reaches: status latches on each SCI pulse and clears on write-one,
/// SCI (IRQ9) is status AND enable (ACPI 6.5 §4.8.4.1). Ports are not the
/// Sunrise Point PMBASE layout.
const GPE_STS_PORT: u16 = 0x00e4;
const GPE_EN_PORT: u16 = 0x00e5;
const SCI_IRQ: u8 = 9;
/// MEC1653 BIOS Debug Port 1, which fstart's early init writes. The EC
/// model has no BIOS Debug Port, so writes are recorded as unclaimed.
const BIOS_DEBUG_PORT1: u16 = 0x0086;
const IRQ_REPORT_ADDR: usize = 0x0000_8100;
const IRQ_REPORT_MAGIC: u32 = 0x3151_5249; // "IRQ1"

const DEFAULT_EC_BOOT_BUDGET_NS: u64 = 2_000_000_000;
const EC_BOOT_STEP_NS: u64 = 100_000;
const DEFAULT_MAX_STEPS: u64 = 60_000_000;

const REPORT_MAGIC: u32 = 0x4543_3052;
const REPORT_VERSION: u32 = 1;
const REPORT_SIZE: usize = 84;
const BUILD_ID_LEN: usize = 8;
const OEM_LEN: usize = 54;
const H8_USB_POWER_ENABLE_BIT: u8 = 1 << 4;

struct Config {
    flash_path: PathBuf,
    guest_elf: Option<PathBuf>,
    /// A guest with its own protocol: COM1 output and isa-debug-exit.
    external_guest: bool,
    expect_build_id: Option<[u8; BUILD_ID_LEN]>,
    ec_boot_budget_ns: u64,
    max_steps: u64,
    trace_stderr: bool,
    trace_file: Option<PathBuf>,
    /// Value of EC input bits that no model drives.
    fill: femu_mec1653::Fill,
}

impl Config {
    fn parse(args: impl IntoIterator<Item = String>) -> Result<Self, String> {
        let mut iter = args.into_iter().skip(1);
        let mut flash_path: Option<PathBuf> = None;
        let mut guest_elf: Option<PathBuf> = None;
        let mut expect_build_id: Option<[u8; BUILD_ID_LEN]> = None;
        let mut ec_boot_budget_ns = DEFAULT_EC_BOOT_BUDGET_NS;
        let mut max_steps = DEFAULT_MAX_STEPS;
        let mut trace_stderr = false;
        let mut trace_file: Option<PathBuf> = None;
        let mut fill = femu_mec1653::Fill::Zeros;
        let mut external_guest = false;

        while let Some(arg) = iter.next() {
            match arg.as_str() {
                "--flash" => {
                    let value = iter.next().ok_or("--flash requires a path")?;
                    flash_path = Some(PathBuf::from(value));
                }
                "--external-guest" => {
                    let value = iter.next().ok_or("--external-guest requires a path")?;
                    guest_elf = Some(PathBuf::from(value));
                    external_guest = true;
                }
                "--guest-elf" => {
                    let value = iter.next().ok_or("--guest-elf requires a path")?;
                    guest_elf = Some(PathBuf::from(value));
                }
                "--expect-build-id" => {
                    let value = iter
                        .next()
                        .ok_or("--expect-build-id requires an 8-byte ASCII string")?;
                    let bytes: [u8; BUILD_ID_LEN] = value
                        .as_bytes()
                        .try_into()
                        .map_err(|_| "--expect-build-id must be exactly 8 ASCII bytes")?;
                    expect_build_id = Some(bytes);
                }
                "--ec-boot-budget-ms" => {
                    let value = iter.next().ok_or("--ec-boot-budget-ms requires a number")?;
                    let ms: u64 = value
                        .parse()
                        .map_err(|_| format!("invalid --ec-boot-budget-ms: {value}"))?;
                    ec_boot_budget_ns = ms
                        .checked_mul(1_000_000)
                        .ok_or("--ec-boot-budget-ms overflowed nanoseconds")?;
                }
                "--fill" => {
                    fill = match iter.next().as_deref() {
                        Some("zeros") => femu_mec1653::Fill::Zeros,
                        Some("ones") => femu_mec1653::Fill::Ones,
                        _ => return Err("--fill requires zeros or ones".into()),
                    };
                }
                "--max-steps" => {
                    let value = iter.next().ok_or("--max-steps requires a number")?;
                    max_steps = value
                        .parse()
                        .map_err(|_| format!("invalid --max-steps: {value}"))?;
                }
                "--trace" => {
                    trace_stderr = true;
                }
                "--trace-file" => {
                    let value = iter.next().ok_or("--trace-file requires a path")?;
                    trace_file = Some(PathBuf::from(value));
                }
                "-h" | "--help" => {
                    return Err(usage());
                }
                other if !other.starts_with('-') && flash_path.is_none() => {
                    flash_path = Some(PathBuf::from(other));
                }
                other => {
                    return Err(format!("unknown argument: {other}\n\n{}", usage()));
                }
            }
        }

        let flash_path =
            flash_path.ok_or_else(|| format!("missing --flash <path>\n\n{}", usage()))?;
        Ok(Self {
            flash_path,
            guest_elf,
            external_guest,
            expect_build_id,
            ec_boot_budget_ns,
            max_steps,
            trace_stderr,
            trace_file,
            fill,
        })
    }
}

fn usage() -> String {
    "Usage: ec0_host_exercise --flash <mec1653-image.bin> [options]\n\
     Options:\n\
       --guest-elf <path>          Use a prebuilt copy of the built-in guest\n\
       --external-guest <path>     Run another guest; pass = EC0 I/O and exit 0\n\
       --expect-build-id <8chars>  Assert exact 8-byte EC build ID (e.g. T480RS01)\n\
       --ec-boot-budget-ms <ms>    Bounded virtual-time budget for EC boot (default: 2000)\n\
       --fill zeros|ones           Undriven EC input bits (default: zeros)\n\
       --max-steps <n>             Bounded x86 instruction budget (default: 60000000)\n\
       --trace                     Write femu I/O trace to stderr\n\
       --trace-file <path>         Write femu I/O trace to a file"
        .to_owned()
}

/// Private output directory created exclusively for this run.
struct TempFile(PathBuf);

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = fs::remove_file(self.0.join("host.elf"));
        let _ = fs::remove_dir(&self.0);
    }
}

/// Compile `crates/mec1653/host-guest/src/main.rs` via `rustc` into a static
/// `x86_64-unknown-none` ELF64 binary (no Python, no shell scripts).
fn compile_host_guest(source: &Path) -> Result<(Vec<u8>, TempFile), String> {
    if !source.is_file() {
        return Err(format!("host guest source not found: {}", source.display()));
    }
    let dir = env::temp_dir().join(format!("femu-mec1653-host-guest-{}", std::process::id()));
    fs::create_dir(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let out_path = dir.join("host.elf");
    let guard = TempFile(dir);

    let rustc = env::var_os("RUSTC").unwrap_or_else(|| "rustc".into());
    let output = Command::new(&rustc)
        .args([
            "--edition=2024",
            "--target",
            "x86_64-unknown-none",
            "--crate-type",
            "bin",
            "-C",
            "opt-level=2",
            "-C",
            "panic=abort",
            "-C",
            "relocation-model=static",
            "-C",
            "code-model=small",
            "-C",
            "link-arg=-e_start",
            "-C",
            &format!("link-arg=--image-base={GUEST_IMAGE_BASE:#x}"),
            "-C",
            "link-arg=--gc-sections",
            "-o",
        ])
        .arg(&out_path)
        .arg(source)
        .output()
        .map_err(|e| format!("failed to spawn {:?}: {e}", rustc))?;

    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "rustc failed compiling {} for x86_64-unknown-none (ensure `rustup target add x86_64-unknown-none`):\n{stderr}",
            source.display()
        ));
    }

    let bytes = fs::read(&out_path).map_err(|e| {
        format!(
            "failed reading compiled guest ELF {}: {e}",
            out_path.display()
        )
    })?;
    Ok((bytes, guard))
}

struct ElfSegment<'a> {
    vaddr: u64,
    data: &'a [u8],
    memsz: usize,
}

struct ParsedElf<'a> {
    entry: u64,
    segments: Vec<ElfSegment<'a>>,
}

#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Elf64Ehdr {
    e_ident: [u8; 16],
    e_type: [u8; 2],
    e_machine: [u8; 2],
    _e_version: [u8; 4],
    e_entry: [u8; 8],
    e_phoff: [u8; 8],
    _e_shoff: [u8; 8],
    _e_flags: [u8; 4],
    _e_ehsize: [u8; 2],
    e_phentsize: [u8; 2],
    e_phnum: [u8; 2],
    _rest: [u8; 6],
}

#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Elf64Phdr {
    p_type: [u8; 4],
    _p_flags: [u8; 4],
    p_offset: [u8; 8],
    p_vaddr: [u8; 8],
    _p_paddr: [u8; 8],
    p_filesz: [u8; 8],
    p_memsz: [u8; 8],
    _p_align: [u8; 8],
}

/// Minimal safe ELF64 static executable parser (`PT_LOAD` segments + entry point).
fn parse_elf64(bytes: &[u8]) -> Result<ParsedElf<'_>, String> {
    let (ehdr, _) =
        Elf64Ehdr::ref_from_prefix(bytes).map_err(|_| "guest image is not an ELF file")?;
    if &ehdr.e_ident[0..4] != b"\x7fELF" {
        return Err("guest image is not an ELF file".into());
    }
    if ehdr.e_ident[4] != 2 || ehdr.e_ident[5] != 1 {
        return Err("guest ELF must be 64-bit little-endian".into());
    }
    let e_type = u16::from_le_bytes(ehdr.e_type);
    let e_machine = u16::from_le_bytes(ehdr.e_machine);
    if e_type != 2 || e_machine != 0x3e {
        return Err(format!(
            "guest ELF must be static x86-64 ET_EXEC (got type={e_type}, machine={e_machine:#x})"
        ));
    }
    let entry = u64::from_le_bytes(ehdr.e_entry);
    let phoff =
        usize::try_from(u64::from_le_bytes(ehdr.e_phoff)).map_err(|_| "e_phoff overflow")?;
    let phentsize = usize::from(u16::from_le_bytes(ehdr.e_phentsize));
    let phnum = usize::from(u16::from_le_bytes(ehdr.e_phnum));
    if phentsize < size_of::<Elf64Phdr>() {
        return Err(format!("unexpected ELF64 phentsize={phentsize}"));
    }

    if phoff > bytes.len() || phnum > (bytes.len() - phoff) / phentsize {
        return Err("ELF program header table exceeds file length".into());
    }
    let mut segments = Vec::new();
    for i in 0..phnum {
        let base = phoff
            .checked_add(i * phentsize)
            .ok_or("ELF program header table overflow")?;
        let (phdr, _) = Elf64Phdr::ref_from_prefix(&bytes[base..])
            .map_err(|_| format!("ELF truncated at program header {i}"))?;
        if u32::from_le_bytes(phdr.p_type) != 1 {
            continue;
        }
        let p_offset =
            usize::try_from(u64::from_le_bytes(phdr.p_offset)).map_err(|_| "p_offset")?;
        let p_vaddr = u64::from_le_bytes(phdr.p_vaddr);
        let p_filesz =
            usize::try_from(u64::from_le_bytes(phdr.p_filesz)).map_err(|_| "p_filesz")?;
        let p_memsz = usize::try_from(u64::from_le_bytes(phdr.p_memsz)).map_err(|_| "p_memsz")?;
        if p_filesz > p_memsz {
            return Err(format!(
                "PT_LOAD segment {i} has filesz ({p_filesz:#x}) > memsz ({p_memsz:#x})"
            ));
        }
        let end = p_offset
            .checked_add(p_filesz)
            .ok_or("PT_LOAD file range overflow")?;
        let data = bytes
            .get(p_offset..end)
            .ok_or_else(|| format!("PT_LOAD segment {i} exceeds ELF file length"))?;
        let seg_end = p_vaddr
            .checked_add(p_memsz as u64)
            .ok_or("PT_LOAD vaddr overflow")?;
        if p_vaddr < GUEST_IMAGE_BASE || seg_end >= STACK_TOP {
            return Err(format!(
                "PT_LOAD segment {i} ({p_vaddr:#x}..{seg_end:#x}) outside guest window {GUEST_IMAGE_BASE:#x}..{STACK_TOP:#x}"
            ));
        }
        segments.push(ElfSegment {
            vaddr: p_vaddr,
            data,
            memsz: p_memsz,
        });
    }
    if segments.is_empty() {
        return Err("guest ELF has no PT_LOAD segments".into());
    }
    let entry_mapped = segments
        .iter()
        .any(|s| entry >= s.vaddr && entry < s.vaddr.saturating_add(s.memsz as u64));
    if !entry_mapped {
        return Err(format!(
            "guest ELF entry point {entry:#x} is not inside any PT_LOAD segment"
        ));
    }
    Ok(ParsedElf { entry, segments })
}

/// Typed violation raised by [`Mec1653Ec0Port`] when host access or peer sync fails.
#[derive(Debug, Clone)]
enum Ec0Violation {
    UnsupportedWidth {
        port: u16,
        width: Width,
    },
    UnexpectedOffset {
        port: u16,
        offset: u64,
    },
    HostClockRegression {
        previous_ns: u64,
        observed_ns: u64,
    },
    EcClockRegression {
        previous_ns: u64,
        observed_ns: u64,
    },
    AdvanceFailed {
        target_ns: u64,
        detail: String,
    },
    ReadFailed {
        port: u16,
        detail: String,
    },
    WriteFailed {
        port: u16,
        value: u8,
        detail: String,
    },
}

impl fmt::Display for Ec0Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedWidth { port, width } => {
                write!(f, "non-byte access ({width:?}) on EC0 port {port:#06x}")
            }
            Self::UnexpectedOffset { port, offset } => {
                write!(f, "unexpected offset {offset:#x} on EC0 port {port:#06x}")
            }
            Self::HostClockRegression {
                previous_ns,
                observed_ns,
            } => write!(
                f,
                "host clock moved backwards: {observed_ns} ns < {previous_ns} ns"
            ),
            Self::EcClockRegression {
                previous_ns,
                observed_ns,
            } => write!(
                f,
                "MEC1653 clock moved backwards: {observed_ns} ns < {previous_ns} ns"
            ),
            Self::AdvanceFailed { target_ns, detail } => {
                write!(f, "MEC1653 advance_to({target_ns} ns) failed: {detail}")
            }
            Self::ReadFailed { port, detail } => {
                write!(f, "MEC1653 inb({port:#06x}) failed: {detail}")
            }
            Self::WriteFailed {
                port,
                value,
                detail,
            } => write!(
                f,
                "MEC1653 outb({port:#06x}, {value:#04x}) failed: {detail}"
            ),
        }
    }
}

impl DeviceViolation for Ec0Violation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// Shared state synchronizing [`femu_mec1653::Machine`] to [`femu_bus::Clock`].
struct Ec0Peer {
    ec: Mec1653Machine,
    unclaimed_debug: Vec<u8>,
    clock: Clock,
    /// ISA IRQ1, IRQ12 and the SCI line into the host PIC.
    irq1: Line,
    irq12: Line,
    sci: Line,
    gpe_sts: bool,
    gpe_en: bool,
    seen_sci_pulses: u64,
    stimuli: u64,
    last_host_ns: u64,
    last_ec_ns: u64,
    io_reads: u64,
    io_writes: u64,
    ticks: u64,
    first_fault: Option<Ec0Violation>,
    violations: Vec<Ec0Violation>,
}

impl Ec0Peer {
    fn new(ec: Mec1653Machine, clock: Clock, irq1: Line, irq12: Line, sci: Line) -> Self {
        let host_ns = clock.now();
        let ec_ns = ec.now_ns();
        Self {
            seen_sci_pulses: ec.sci_pulses(),
            unclaimed_debug: Vec::new(),
            ec,
            clock,
            irq1,
            irq12,
            sci,
            gpe_sts: false,
            gpe_en: false,
            stimuli: 0,
            last_host_ns: host_ns,
            last_ec_ns: ec_ns,
            io_reads: 0,
            io_writes: 0,
            ticks: 0,
            first_fault: None,
            violations: Vec::new(),
        }
    }

    fn record_violation(&mut self, violation: Ec0Violation) {
        if self.first_fault.is_none() {
            self.first_fault = Some(violation.clone());
        }
        self.violations.push(violation);
    }

    fn sync_to_clock(&mut self) -> bool {
        if self.first_fault.is_some() {
            return false;
        }
        let host_ns = self.clock.now();
        if host_ns < self.last_host_ns {
            self.record_violation(Ec0Violation::HostClockRegression {
                previous_ns: self.last_host_ns,
                observed_ns: host_ns,
            });
            return false;
        }
        self.last_host_ns = host_ns;

        let ec_ns = self.ec.now_ns();
        if ec_ns < self.last_ec_ns {
            self.record_violation(Ec0Violation::EcClockRegression {
                previous_ns: self.last_ec_ns,
                observed_ns: ec_ns,
            });
            return false;
        }
        self.last_ec_ns = ec_ns;

        // Strictly monotonic forward sync: never ask the EC to time-travel backwards.
        if host_ns > ec_ns {
            if let Err(detail) = self.ec.advance_to(host_ns) {
                self.record_violation(Ec0Violation::AdvanceFailed {
                    target_ns: host_ns,
                    detail,
                });
                return false;
            }
            let after_ns = self.ec.now_ns();
            if after_ns < ec_ns {
                self.record_violation(Ec0Violation::EcClockRegression {
                    previous_ns: ec_ns,
                    observed_ns: after_ns,
                });
                return false;
            }
            self.last_ec_ns = after_ns;
        }
        self.drive_lines();
        true
    }

    /// EC outputs to the host after each sync: KBC KIRQ/MIRQ levels and
    /// SCI pulses latched into the GPE status.
    fn drive_lines(&mut self) {
        let pulses = self.ec.sci_pulses();
        if pulses != self.seen_sci_pulses {
            self.seen_sci_pulses = pulses;
            self.gpe_sts = true;
        }
        self.sci.set(self.gpe_sts && self.gpe_en);
        let (kirq, mirq) = self.ec.keyboard_irqs();
        self.irq1.set(kirq);
        self.irq12.set(mirq);
    }

    fn stimulus(&mut self, code: u8) -> Result<(), String> {
        match code {
            1 | 2 => self.ec.key(0, 0, code == 1),
            3 | 4 => self.ec.power().set_ac(code == 4),
            _ => return Err(format!("unknown stimulus {code}")),
        }
        self.stimuli += 1;
        Ok(())
    }

    fn read_port(&mut self, port: u16, offset: u64, width: Width) -> u64 {
        if offset != 0 {
            self.record_violation(Ec0Violation::UnexpectedOffset { port, offset });
            return 0xff;
        }
        if width != Width::B1 {
            self.record_violation(Ec0Violation::UnsupportedWidth { port, width });
            return width.mask();
        }
        if !self.sync_to_clock() {
            return 0xff;
        }
        self.io_reads += 1;
        match port {
            GPE_STS_PORT => return u64::from(self.gpe_sts),
            GPE_EN_PORT => return u64::from(self.gpe_en),
            _ => {}
        }
        let read = self.ec.inb(port);
        // A data read can drain OBF; publish the falling KIRQ now so the
        // next refill is a fresh edge.
        self.drive_lines();
        match read {
            Ok(byte) => u64::from(byte),
            Err(detail) => {
                self.record_violation(Ec0Violation::ReadFailed { port, detail });
                0xff
            }
        }
    }

    fn write_port(&mut self, port: u16, offset: u64, width: Width, value: u64) {
        if offset != 0 {
            self.record_violation(Ec0Violation::UnexpectedOffset { port, offset });
            return;
        }
        if width != Width::B1 {
            self.record_violation(Ec0Violation::UnsupportedWidth { port, width });
            return;
        }
        if !self.sync_to_clock() {
            return;
        }
        self.io_writes += 1;
        let byte = value as u8;
        let result = match port {
            BIOS_DEBUG_PORT1 => {
                self.unclaimed_debug.push(byte);
                Ok(())
            }
            STIMULUS_PORT => self.stimulus(byte),
            GPE_STS_PORT => {
                self.gpe_sts &= byte & 1 == 0;
                Ok(())
            }
            GPE_EN_PORT => {
                self.gpe_en = byte & 1 != 0;
                Ok(())
            }
            _ => self.ec.outb(port, byte),
        };
        self.drive_lines();
        if let Err(detail) = result {
            self.record_violation(Ec0Violation::WriteFailed {
                port,
                value: byte,
                detail,
            });
        }
    }

    fn tick(&mut self) {
        self.ticks += 1;
        let _ = self.sync_to_clock();
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        self.violations
            .drain(..)
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}

#[derive(Clone, Copy)]
enum Ec0Channel {
    Data,
    StatusCommand,
    KbcData,
    KbcStatusCommand,
    Stimulus,
    GpeStatus,
    GpeEnable,
    BiosDebug,
}

impl Ec0Channel {
    const ALL: [Self; 8] = [
        Self::Data,
        Self::StatusCommand,
        Self::KbcData,
        Self::KbcStatusCommand,
        Self::Stimulus,
        Self::GpeStatus,
        Self::GpeEnable,
        Self::BiosDebug,
    ];

    const fn port(self) -> u16 {
        match self {
            Self::Data => EC0_DATA_PORT,
            Self::StatusCommand => EC0_STATUS_CMD_PORT,
            Self::KbcData => KBC_DATA_PORT,
            Self::KbcStatusCommand => KBC_STATUS_CMD_PORT,
            Self::Stimulus => STIMULUS_PORT,
            Self::GpeStatus => GPE_STS_PORT,
            Self::GpeEnable => GPE_EN_PORT,
            Self::BiosDebug => BIOS_DEBUG_PORT1,
        }
    }

    const fn reg_name(self) -> &'static str {
        match self {
            Self::Data => "data",
            Self::StatusCommand => "status_cmd",
            Self::KbcData => "kbc_data",
            Self::KbcStatusCommand => "kbc_status_cmd",
            Self::Stimulus => "stimulus",
            Self::GpeStatus => "gpe_sts",
            Self::GpeEnable => "gpe_en",
            Self::BiosDebug => "bios_debug_unclaimed",
        }
    }
}

/// Native [`IoPeripheral`] adapter wiring one EC0 port (`0x62` or `0x66`) to [`Ec0Peer`].
struct Mec1653Ec0Port {
    channel: Ec0Channel,
    peer: Rc<RefCell<Ec0Peer>>,
}

impl Mec1653Ec0Port {
    fn new(channel: Ec0Channel, peer: Rc<RefCell<Ec0Peer>>) -> Self {
        Self { channel, peer }
    }
}

impl Device for Mec1653Ec0Port {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.peer
            .borrow_mut()
            .read_port(self.channel.port(), offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.peer
            .borrow_mut()
            .write_port(self.channel.port(), offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        (offset == 0).then(|| self.channel.reg_name().to_owned())
    }
}

impl IoPeripheral for Mec1653Ec0Port {
    fn label(&self) -> &'static str {
        "mec1653.ec0"
    }

    fn tick(&mut self, _dma: &mut DmaContext<'_>) {
        if matches!(self.channel, Ec0Channel::StatusCommand) {
            self.peer.borrow_mut().tick();
        }
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        if matches!(self.channel, Ec0Channel::StatusCommand) {
            self.peer.borrow_mut().take_violations()
        } else {
            Vec::new()
        }
    }
}

/// Decoded guest report written at [`REPORT_ADDR`].
struct DecodedReport {
    exit_code: u8,
    startup_byte: u8,
    boot_seed_8e: u8,
    spec_major: u8,
    spec_minor: u8,
    build_id: [u8; BUILD_ID_LEN],
    usb_ctrl_before: u8,
    usb_ctrl_after: u8,
    burst_ack: u8,
    burst_seed_8e: u8,
    query_status_before: u8,
    query_code: u8,
    oem_valid: bool,
    oem_string: [u8; OEM_LEN],
}

#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct RawExerciseReport {
    magic: [u8; 4],
    version: [u8; 4],
    exit_code: u8,
    startup_byte: u8,
    boot_seed_8e: u8,
    spec_major: u8,
    spec_minor: u8,
    build_id: [u8; BUILD_ID_LEN],
    usb_ctrl_before: u8,
    usb_ctrl_after: u8,
    burst_ack: u8,
    burst_seed_8e: u8,
    query_status_before: u8,
    query_code: u8,
    oem_valid: u8,
    oem_string: [u8; OEM_LEN],
    _pad: [u8; 2],
}

impl DecodedReport {
    fn decode(ram: &[u8]) -> Result<Self, String> {
        let buf = ram
            .get(REPORT_ADDR..REPORT_ADDR + REPORT_SIZE)
            .ok_or("guest RAM too small for ExerciseReport")?;
        let raw = RawExerciseReport::ref_from_bytes(buf)
            .map_err(|_| "guest ExerciseReport layout mismatch")?;
        let magic = u32::from_le_bytes(raw.magic);
        let version = u32::from_le_bytes(raw.version);
        if magic != REPORT_MAGIC {
            return Err(format!(
                "guest did not publish ExerciseReport (magic={magic:#010x}, expected {REPORT_MAGIC:#010x})"
            ));
        }
        if version != REPORT_VERSION {
            return Err(format!(
                "unsupported ExerciseReport version {version} (expected {REPORT_VERSION})"
            ));
        }
        Ok(Self {
            exit_code: raw.exit_code,
            startup_byte: raw.startup_byte,
            boot_seed_8e: raw.boot_seed_8e,
            spec_major: raw.spec_major,
            spec_minor: raw.spec_minor,
            build_id: raw.build_id,
            usb_ctrl_before: raw.usb_ctrl_before,
            usb_ctrl_after: raw.usb_ctrl_after,
            burst_ack: raw.burst_ack,
            burst_seed_8e: raw.burst_seed_8e,
            query_status_before: raw.query_status_before,
            query_code: raw.query_code,
            oem_valid: raw.oem_valid != 0,
            oem_string: raw.oem_string,
        })
    }
}

fn exit_status_name(code: u8) -> &'static str {
    match code {
        0 => "Pass",
        1 => "StartupTimeout",
        2 => "UnexpectedStartupByte",
        3 => "IdentityReadFailed",
        4 => "InvalidOemString",
        5 => "BootSeedReadFailed",
        6 => "AcpiWriteFailed",
        7 => "AcpiReadbackMismatch",
        8 => "BurstEnableFailed",
        9 => "UnexpectedBurstAck",
        10 => "BurstReadFailed",
        11 => "BurstReadMismatch",
        12 => "BurstDisableFailed",
        13 => "QueryFailed",
        14 => "InterruptPhaseFailed",
        0xff => "Panic",
        _ => "Unknown",
    }
}

/// Decoded interrupt-phase report written at [`IRQ_REPORT_ADDR`].
struct IrqReport {
    status: u8,
    kbd_irqs: u8,
    sci_irqs: u8,
    unexpected: u8,
    sci_redelivered: bool,
    kbd: Vec<u8>,
    events: Vec<u8>,
}

#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct RawIrqReport {
    magic: [u8; 4],
    status: u8,
    kbd_irqs: u8,
    kbd_len: u8,
    sci_irqs: u8,
    events_len: u8,
    unexpected: u8,
    sci_phase: u8,
    _pad: u8,
    kbd: [u8; 8],
    events: [u8; 8],
}

impl IrqReport {
    fn decode(ram: &[u8]) -> Result<Self, String> {
        let r = ram
            .get(IRQ_REPORT_ADDR..IRQ_REPORT_ADDR + size_of::<RawIrqReport>())
            .ok_or("interrupt report outside RAM")?;
        let raw =
            RawIrqReport::ref_from_bytes(r).map_err(|_| "interrupt report layout mismatch")?;
        if u32::from_le_bytes(raw.magic) != IRQ_REPORT_MAGIC {
            return Err("interrupt report missing".into());
        }
        Ok(Self {
            status: raw.status,
            kbd_irqs: raw.kbd_irqs,
            sci_irqs: raw.sci_irqs,
            unexpected: raw.unexpected,
            sci_redelivered: raw.sci_phase == 2,
            kbd: raw.kbd[..usize::from(raw.kbd_len.min(8))].to_vec(),
            events: raw.events[..usize::from(raw.events_len.min(8))].to_vec(),
        })
    }
}

impl fmt::Display for IrqReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "step={} irq1={} kbd={:02x?} sci={} level_redelivered={} events={:02x?} unexpected={}",
            self.status,
            self.kbd_irqs,
            self.kbd,
            self.sci_irqs,
            self.sci_redelivered,
            self.events,
            self.unexpected
        )
    }
}

/// Advance the MEC1653 peer in bounded slices until `ec_ready()` is true.
fn boot_ec_until_ready(
    ec: &mut Mec1653Machine,
    boot_budget_ns: u64,
    step_ns: u64,
) -> Result<u64, String> {
    let start_ns = ec.now_ns();
    let deadline_ns = start_ns.saturating_add(boot_budget_ns);
    while !ec.ec_ready() {
        let now = ec.now_ns();
        if now >= deadline_ns {
            return Err(format!(
                "MEC1653 EC0 did not become ready within {boot_budget_ns} ns (now={now} ns)"
            ));
        }
        let next = now.saturating_add(step_ns).min(deadline_ns);
        ec.advance_to(next)
            .map_err(|e| format!("MEC1653 advance_to({next} ns) failed during EC boot: {e}"))?;
        let after = ec.now_ns();
        if after < now {
            return Err(format!(
                "MEC1653 clock moved backwards during boot: {after} ns < {now} ns"
            ));
        }
        if after == now {
            return Err(format!(
                "MEC1653 advance_to({next} ns) made no virtual-time progress (stuck at {now} ns)"
            ));
        }
    }
    Ok(ec.now_ns())
}

/// Populate 64-bit GDT, 2 MiB identity page tables, and ELF64 segments in guest RAM,
/// then configure the BSP of `machine` to enter 64-bit long mode at `elf.entry`.
fn build_long_mode_machine(
    mut board: TestBoard,
    clock: Clock,
    elf: &ParsedElf<'_>,
    trace: Trace,
) -> PcMachine<TestBoard> {
    // Minimal 64-bit GDT: 0x00 null, 0x08 64-bit code, 0x10 flat data.
    let gdt: [u64; 3] = [0, 0x00af_9a00_0000_ffff, 0x00cf_9200_0000_ffff];
    for (i, &desc) in gdt.iter().enumerate() {
        board.ram.write(GDT_ADDR + (i as u64) * 8, Width::B8, desc);
    }

    // Identity-map 0..2 MiB with a single 2 MiB leaf PDE (Present | Writable | PS).
    const PTE_PRESENT_WRITABLE: u64 = 0x03;
    const PDE_2M_PAGE: u64 = 0x80;
    board
        .ram
        .write(PML4_ADDR, Width::B8, PDPT_ADDR | PTE_PRESENT_WRITABLE);
    board
        .ram
        .write(PDPT_ADDR, Width::B8, PD_ADDR | PTE_PRESENT_WRITABLE);
    board
        .ram
        .write(PD_ADDR, Width::B8, PTE_PRESENT_WRITABLE | PDE_2M_PAGE);

    for seg_info in &elf.segments {
        for (i, &byte) in seg_info.data.iter().enumerate() {
            board
                .ram
                .write(seg_info.vaddr + i as u64, Width::B1, u64::from(byte));
        }
        for i in seg_info.data.len()..seg_info.memsz {
            board.ram.write(seg_info.vaddr + i as u64, Width::B1, 0);
        }
    }

    let mut machine = PcMachine::new(board, test_cpu_model(), clock, trace);
    let bsp = &mut machine.cpus[0];
    bsp.cr0 = 0x8005_0033; // PG | AM | WP | NE | ET | MP | PE
    bsp.cr3 = PML4_ADDR;
    bsp.cr4 = 0x0000_0020; // PAE
    bsp.efer = 0x0000_0500; // LME | LMA
    bsp.gdtr = Table {
        base: GDT_ADDR,
        limit: 23,
    };
    bsp.seg[seg::CS] = Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    let data_seg = Segment {
        selector: 0x10,
        base: 0,
        limit: 0xffff_ffff,
        big: true,
        long: false,
    };
    for s in [seg::DS, seg::ES, seg::FS, seg::GS, seg::SS] {
        bsp.seg[s] = data_seg;
    }
    // SysV entry state: as if `call _start` had pushed a return address.
    bsp.gpr[gpr::SP] = STACK_TOP - 8;
    bsp.ip = elf.entry;
    bsp.flags = 0x2;
    machine
}

fn open_trace(config: &Config) -> Result<Trace, String> {
    if let Some(path) = &config.trace_file {
        let file = File::create(path)
            .map_err(|e| format!("failed to create trace file {}: {e}", path.display()))?;
        Ok(Trace::new(Box::new(file)))
    } else if config.trace_stderr {
        Ok(Trace::new(Box::new(std::io::stderr())))
    } else {
        Ok(Trace::discard())
    }
}

fn run(config: Config) -> Result<(), String> {
    let flash = fs::read(&config.flash_path)
        .map_err(|e| format!("failed reading flash {}: {e}", config.flash_path.display()))?;

    let _temp_elf_guard: Option<TempFile>;
    let guest_bytes = if let Some(elf_path) = &config.guest_elf {
        _temp_elf_guard = None;
        fs::read(elf_path)
            .map_err(|e| format!("failed reading guest ELF {}: {e}", elf_path.display()))?
    } else {
        let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("host-guest/src/main.rs");
        let (bytes, guard) = compile_host_guest(&source)?;
        _temp_elf_guard = Some(guard);
        bytes
    };
    let elf = parse_elf64(&guest_bytes)?;

    let mut ec = Mec1653Machine::new(flash)
        .map_err(|e| format!("femu_mec1653::Machine::new failed: {e}"))?;
    // Strict mode would reject the EC's first read of an unmodeled pad.
    ec.explore_undetermined(config.fill);
    let ready_ns = boot_ec_until_ready(&mut ec, config.ec_boot_budget_ns, EC_BOOT_STEP_NS)?;

    // Start the x86 host at the exact virtual timestamp where EC0 became ready.
    let clock = Clock::new();
    if ready_ns > 0 {
        clock.advance(ready_ns);
    }

    let mut board = TestBoard::new(RAM_BYTES, clock.clone());
    board.install_pic();
    let peer = Rc::new(RefCell::new(Ec0Peer::new(
        ec,
        clock.clone(),
        board.irq_line(1),
        board.irq_line(12),
        board.irq_line(SCI_IRQ),
    )));
    for channel in Ec0Channel::ALL {
        let port = channel.port();
        board
            .add_io(
                port..port + 1,
                Box::new(Mec1653Ec0Port::new(channel, Rc::clone(&peer))),
            )
            .map_err(|overlap| format!("{} port overlap: {overlap:#x?}", channel.reg_name()))?;
    }

    let trace = open_trace(&config)?;
    let mut machine = build_long_mode_machine(board, clock.clone(), &elf, trace);

    let mut halted = false;
    for step in 0..config.max_steps {
        match machine.step() {
            Ok(()) => {}
            Err(Stop::Halted) => {
                halted = true;
                break;
            }
            Err(stop) => {
                return Err(format!(
                    "x86 host stopped unexpectedly at step {step} (RIP={:#x}): {stop:?}",
                    machine.cpus[0].ip
                ));
            }
        }
        if let Some(fault) = peer.borrow().first_fault.clone() {
            return Err(format!(
                "EC0 bridge fault at step {step} (RIP={:#x}, t={} ns): {fault}",
                machine.cpus[0].ip,
                clock.now()
            ));
        }
    }
    if !halted {
        return Err(format!(
            "x86 host exceeded step budget ({} instructions, RIP={:#x}, t={} ns)",
            config.max_steps,
            machine.cpus[0].ip,
            clock.now()
        ));
    }

    // Bring EC to the final host timestamp before reading out final state.
    if !peer.borrow_mut().sync_to_clock() {
        let fault = peer
            .borrow()
            .first_fault
            .clone()
            .map_or_else(|| "unknown sync fault".into(), |f| f.to_string());
        return Err(format!("final EC sync failed: {fault}"));
    }

    let violations = machine.system.chipset.take_violations();
    if !violations.is_empty() {
        let details: Vec<String> = violations.iter().map(ToString::to_string).collect();
        return Err(format!(
            "TestBoard recorded violations: {}",
            details.join("; ")
        ));
    }

    // An external guest (`--external-guest`, e.g. fstart's EC code) reports
    // through COM1 and isa-debug-exit only.
    if config.external_guest {
        let code = machine.system.chipset.debug_exit_code();
        let serial = machine.system.chipset.serial.text();
        let stats = peer.borrow();
        if code != Some(0)
            || !stats.ec.resets().is_empty()
            || stats.io_reads == 0
            || stats.io_writes == 0
        {
            return Err(format!(
                "external guest failed: debug_exit={code:?}, serial={:?}",
                serial.trim()
            ));
        }
        println!("External guest passed");
        println!(
            "  x86_instructions={}, ec0_reads={}, ec0_writes={}, end={} ns",
            machine.system.instructions,
            stats.io_reads,
            stats.io_writes,
            clock.now()
        );
        if !stats.unclaimed_debug.is_empty() {
            println!(
                "  unclaimed BIOS debug port {BIOS_DEBUG_PORT1:#x} writes: {:02x?}",
                stats.unclaimed_debug
            );
        }
        for line in serial.lines() {
            println!("  serial: {line}");
        }
        return Ok(());
    }

    let ram = machine
        .system
        .chipset
        .ram
        .bytes()
        .ok_or("TestBoard RAM has no backing slice")?;
    let report = DecodedReport::decode(ram)?;
    let irq = IrqReport::decode(ram)?;
    let debug_exit = machine.system.chipset.debug_exit_code();
    let serial = machine.system.chipset.serial.text();

    if debug_exit != Some(0) || report.exit_code != 0 {
        return Err(format!(
            "host guest reported failure: debug_exit={debug_exit:?}, report.exit_code={} ({}), {irq}, \
             startup={:#04x}, build_id={:?}, burst_ack={:#04x}, serial={:?}",
            report.exit_code,
            exit_status_name(report.exit_code),
            report.startup_byte,
            String::from_utf8_lossy(&report.build_id),
            report.burst_ack,
            serial.trim(),
        ));
    }
    if report.startup_byte != 0x55 {
        return Err(format!(
            "unexpected EC0 startup byte: {:#04x} (expected 0x55)",
            report.startup_byte
        ));
    }
    if !report.oem_valid || !report.build_id.iter().all(|b| (0x21..0x7f).contains(b)) {
        return Err(format!(
            "invalid EC0 build ID / OEM string: {:02x?}",
            report.build_id
        ));
    }
    if let Some(expected) = config.expect_build_id
        && report.build_id != expected
    {
        return Err(format!(
            "EC0 build ID mismatch: got {:?}, expected {:?}",
            String::from_utf8_lossy(&report.build_id),
            String::from_utf8_lossy(&expected)
        ));
    }
    let expected_usb_after = report.usb_ctrl_before | H8_USB_POWER_ENABLE_BIT;
    if report.usb_ctrl_after != expected_usb_after {
        return Err(format!(
            "EC0 USB_CONTROL (0x3b) readback mismatch: before={:#04x}, after={:#04x}, expected={:#04x}",
            report.usb_ctrl_before, report.usb_ctrl_after, expected_usb_after
        ));
    }
    if report.burst_ack != 0x90 || report.burst_seed_8e != report.boot_seed_8e {
        return Err(format!(
            "EC0 burst check mismatch: ack={:#04x}, seed={:#04x}, burst_seed={:#04x}",
            report.burst_ack, report.boot_seed_8e, report.burst_seed_8e
        ));
    }

    let stats = peer.borrow();
    if stats.io_reads == 0
        || stats.io_writes == 0
        || stats.ec.interrupts()[20] == 0
        || !stats.ec.resets().is_empty()
    {
        return Err("missing live EC0 traffic or unexpected EC reset".into());
    }
    if clock.now().abs_diff(stats.ec.now_ns()) >= femu_mec1653::INSTRUCTION_NS {
        return Err("host and EC clocks diverged".into());
    }
    // Interrupt phase: EC events only through SCI, keys only through IRQ1.
    if irq.unexpected != 0
        || irq.kbd != [0x0e, 0xf0, 0x0e]
        || irq.kbd_irqs as usize != irq.kbd.len()
        || !irq.events.contains(&0x27)
        || !irq.sci_redelivered
        || stats.stimuli != 3
    {
        return Err(format!("interrupt phase mismatch: {irq}"));
    }
    let build_id = String::from_utf8_lossy(&report.build_id);
    let oem = String::from_utf8_lossy(&report.oem_string);
    println!("EC0 host exercise passed");
    println!(
        "  virtual time: ec_ready={} ns, host_end={} ns, ec_end={} ns",
        ready_ns,
        clock.now(),
        stats.ec.now_ns()
    );
    println!(
        "  execution: x86_instructions={}, ec0_reads={}, ec0_writes={}, board_ticks={}",
        machine.system.instructions, stats.io_reads, stats.io_writes, stats.ticks
    );
    println!(
        "  identity: startup={:#04x}, build_id={}, spec={}.{}, seed_8e={:#04x}",
        report.startup_byte, build_id, report.spec_major, report.spec_minor, report.boot_seed_8e
    );
    println!("  oem: {oem}");
    println!(
        "  acpi: usb_ctrl_3b={:#04x}->{:#04x}, burst_ack={:#04x}, burst_seed_8e={:#04x}, query_status={:#04x}, query_code={:#04x}",
        report.usb_ctrl_before,
        report.usb_ctrl_after,
        report.burst_ack,
        report.burst_seed_8e,
        report.query_status_before,
        report.query_code
    );
    println!("  interrupts: {irq}, sci_pulses={}", stats.ec.sci_pulses());
    if !serial.trim().is_empty() {
        println!("  serial: {}", serial.trim());
    }
    Ok(())
}

fn main() -> ExitCode {
    let config = match Config::parse(env::args()) {
        Ok(cfg) => cfg,
        Err(msg) => {
            eprintln!("{msg}");
            return ExitCode::from(2);
        }
    };
    match run(config) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("error: {err}");
            ExitCode::FAILURE
        }
    }
}
