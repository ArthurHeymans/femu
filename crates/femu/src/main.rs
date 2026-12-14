//! Runs a firmware image from the reset vector and logs what it touches.

mod fw16;
mod k11;
mod linux;
mod md25_cg0;
mod mj11;
mod s8030;
mod sp5;
mod thinkpad;
mod x220;
mod x60;
mod x61;

mod report;
mod runner;
use std::error::Error;
use std::fs::File;
use std::io;
use std::ops::DerefMut;
use std::path::PathBuf;
use std::process::ExitCode;

use femu_amd::phoenix::CoreCount;
use femu_amd::psp_boot::PspBootSlot;
use femu_amd::smn::AmdSoc;
use femu_bus::Clock;
use femu_intel::ich::IchSouthbridge;
use femu_intel::{merom, model_206ax, yonah};
use femu_net::{
    IntelGbE, IntelGbEConfig, LinkMode, LoopbackWire, MacFamily, MeMode, PxeConfig, PxeWire,
    UlpBoot, WireBackend,
};
use femu_pc::ata::AtaDrive;
use femu_pc::{Chipset, CpuModel, Machine, Trace};
use femu_pci::Bdf;
use femu_smbus::Eeprom;

const USAGE: &str = "\
usage: femu [options] <flash image>

The image is the machine's flash part (or BIOS region), mapped below 4 GiB.

options:
  --machine <x60|x61|x220|k11|fw16|mj11|s8030-rome|s8030-milan|md25-cg0|s8040|s4056-genoa|s4056-turin>
                           machine to emulate (default x60)
  --cores <n>              CPU core count on AMD boards (1..=8, 1..=16 on md25-cg0; default 1)
  --slot <auto|a|b>        PSP A/B recovery slot selection on AMD SP5/SP6 boards
  --save-flash <file>      save the (possibly modified) SPI flash image after the run
  --event-log <file>       write decoded firmware events (SMU/PSP/MPIO/SPI/IPMI/POST/PXE)
                           to a file (works even with --no-trace)
  --max-instructions <n>   stop after n instructions (default 100000000)
  --trace <file>           write the access log to a file instead of stdout;
                           the serial console always goes to stderr
  --no-trace               discard the access log
  --coverage               count observable gaps even without tracing
  --strict                 fail on unaccepted gaps
  --allow-gaps <file>      exact gap keys, one per line (implies --strict)
  --snapshot <file>        save last attempted writes by device, offset and width
  --compare <file>         show differences against an earlier snapshot
  --expect-write <key=hex> stop at the first matching snapshot write
  --expect-serial <text>   stop successfully only when the console prints text
  --x60-preamble <n>       DDR2 preamble delay in quarter steps (1..=51, default 8)
  --x60-ahci               attach disk to ICH7-M SATA port 0 instead of IDE
  --x60-tpm                attach an Atmel TPM 1.2 TIS on X60 (default absent)
  --spd <address>=<file>   put a memory module's SPD EEPROM on the SMBus, for
                           example 0x50=dimm.bin; without one the slots are empty
  --disk <file>            attach a raw disk image (ATA HDD0 on X60/X61, AHCI
                           port 0 on X220, NVMe on AMD boards); writes stay in memory
  --cmos <file>            preload 256 bytes of CMOS NVRAM from a file
  --save-cmos <file>       save 256 bytes of CMOS NVRAM to a file after the run
  --dump <addr>+<len>=<file>  save guest memory to a file after the run (repeatable)
  --key <hex>@<n>          inject PS/2 set-1 scancode <hex> after <n> instructions
  --kernel <bzImage>       boot a Linux bzImage directly (skips firmware)
  --initrd <file>          attach an initramfs image for --kernel
  --cmdline <string>       kernel command line for --kernel
  --pxe <file>             serve <file> over in-process DHCP+ARP+TFTP (x220/AMD server boards)
  --boot-slot <a|b>        select preferred AMD PSP A/B firmware slot (mj11/md25-cg0)
  --spi-lock               start SPI100 write-protected (mj11/s8030/md25-cg0, approx LockSpi)
  --spi-protect <start>+<len>  protect hex flash range from SPI writes (mj11/s8030)
  --mailbox-log <file>     write structured SMU/MPIO/PSP/CXL/PXE log (md25-cg0)
  --cxl                    attach a 4 GiB CXL 2.0/3.0 Type-3 expander on AMD SP5/SP6 boards
  --tpm <crb|tis>          attach a TPM 2.0 (CRB or TIS at 0xFED4_0000) on AMD boards
  --instructions           also log every instruction executed
  --routes                 after the run, print where the chipset routes the
                           interrupt pins of its functions";

#[derive(Clone, Copy)]
enum TpmKind {
    Crb,
    Tis,
}

#[derive(Clone, Copy)]
enum Board {
    X60,
    X61,
    X220,
    K11,
    Fw16,
    Mj11,
    S8030Rome,
    S8030Milan,
    Md25Cg0,
    S8040,
    S4056Genoa,
    S4056Turin,
}

struct Options {
    report: report::Report,
    console: runner::Console,
    board: Board,
    cores: usize,
    spi_lock: bool,
    save_flash: Option<PathBuf>,
    event_log: Option<PathBuf>,
    image: Option<PathBuf>,
    kernel: Option<PathBuf>,
    initrd: Option<PathBuf>,
    cmdline: String,
    max_instructions: u64,
    trace: Option<PathBuf>,
    no_trace: bool,
    x60_tpm: bool,
    x60_ahci: bool,
    x60_preamble: Option<u8>,
    instructions: bool,
    routes: bool,
    /// SMBus address and contents of each SPD EEPROM.
    spd: Vec<(u8, PathBuf)>,
    /// Optional raw disk image attached as primary ATA master.
    disk: Option<PathBuf>,
    /// Optional 256-byte CMOS NVRAM image.
    cmos: Option<PathBuf>,
    /// Optional path to save the 256-byte CMOS NVRAM image after the run.
    save_cmos: Option<PathBuf>,
    dumps: Vec<(u64, usize, PathBuf)>,
    /// Scheduled PS/2 set-1 scancode injections `(instruction_count, scancode)`.
    keys: Vec<(u64, u8)>,
    /// Optional Intel GbE NIC attached (loopback or PXE wire).
    nic: Option<(MacFamily, Option<u16>)>,
    /// Link speed/state for `--nic`.
    nic_link: LinkMode,
    /// Optional PXE bootfile served over in-process DHCP+ARP+TFTP (`--pxe <file>` / `--pxe-file <file>`).
    pxe: Option<PathBuf>,
    /// Optional preferred AMD PSP A/B slot (`--boot-slot <a|b>`).
    boot_slot: Option<PspBootSlot>,
    /// Optional SPI100 write-protected flash byte ranges (`--spi-protect <start>+<len>`).
    spi_protect: Vec<(String, std::ops::Range<u32>)>,
    /// Optional structured SMU/MPIO/PSP/CXL/PXE mailbox log output (`--mailbox-log <file>`).
    mailbox_log: Option<PathBuf>,
    /// Attach a 4 GiB CXL 2.0/3.0 Type-3 Memory Expander on AMD SP5/SP6 boards.
    cxl: bool,
    /// Optional TPM 2.0 interface (CRB or TIS) on AMD boards.
    tpm: Option<TpmKind>,
}

fn parse_nic(arg: &str, ulp: bool) -> Result<(MacFamily, Option<u16>), String> {
    let ulp_boot = if ulp {
        UlpBoot::Active
    } else {
        UlpBoot::Disabled
    };
    match arg {
        "82573l" => Ok((MacFamily::Discrete82573L, None)),
        "82574l" => Ok((MacFamily::Discrete82574L, None)),
        "i210" => Ok((MacFamily::DiscreteI210, None)),
        "82566mm" => Ok((MacFamily::Ich8, None)),
        "82567lm" => Ok((MacFamily::Ich9, None)),
        "82577lm" => Ok((MacFamily::Pch, None)),
        "82579lm" => Ok((MacFamily::Pch2, None)),
        "i217lm" => Ok((MacFamily::Lpt, None)),
        "i219lm" => Ok((
            MacFamily::Spt {
                ulp: ulp_boot,
                me: MeMode::Absent,
            },
            Some(0x156F),
        )),
        "i219v" => Ok((
            MacFamily::Spt {
                ulp: ulp_boot,
                me: MeMode::Absent,
            },
            Some(0x1570),
        )),
        other => Err(format!(
            "unknown --nic {other} (expected 82573l, 82574l, 82566mm, 82567lm, 82577lm, 82579lm, i217lm, i219lm, or i219v)"
        )),
    }
}

fn parse_nic_link(arg: &str) -> Result<LinkMode, String> {
    match arg {
        "down" => Ok(LinkMode::Down),
        "10" => Ok(LinkMode::Speed10Full),
        "100" => Ok(LinkMode::Speed100Full),
        "1000" => Ok(LinkMode::Speed1000Full),
        other => Err(format!(
            "unknown --nic-link {other} (expected down, 10, 100, or 1000)"
        )),
    }
}

fn parse_key(arg: &str) -> Result<(u64, u8), String> {
    let (code, at) = arg
        .split_once('@')
        .ok_or("--key takes <scancode>@<instruction>")?;
    let digits = code
        .strip_prefix("0x")
        .or_else(|| code.strip_prefix("0X"))
        .unwrap_or(code);
    let scancode = u8::from_str_radix(digits, 16).map_err(|e| format!("--key {code}: {e}"))?;
    let when = at.parse().map_err(|e| format!("--key {at}: {e}"))?;
    Ok((when, scancode))
}

fn parse_dump(arg: &str) -> Result<(u64, usize, PathBuf), String> {
    let usage = || "--dump takes <addr>+<len>=<file>".to_string();
    let (range, file) = arg.split_once('=').ok_or_else(usage)?;
    let (addr, len) = range.split_once('+').ok_or_else(usage)?;
    let number = |text: &str| {
        let text = text.trim_start_matches("0x");
        u64::from_str_radix(text, 16).map_err(|e| format!("--dump {arg}: {e}"))
    };
    Ok((number(addr)?, number(len)? as usize, PathBuf::from(file)))
}

fn parse_spd(arg: &str) -> Result<(u8, PathBuf), String> {
    let (address, file) = arg.split_once('=').ok_or("--spd takes <address>=<file>")?;
    let digits = address.strip_prefix("0x").unwrap_or(address);
    let address = u8::from_str_radix(digits, 16).map_err(|e| format!("--spd {address}: {e}"))?;
    if address >= 0x80 {
        return Err(format!("--spd {address:#x}: SMBus addresses have 7 bits"));
    }
    Ok((address, file.into()))
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Options, String> {
    let mut board = Board::X60;
    let mut cores: usize = 1;
    let mut spi_lock = false;
    let mut save_flash = None;
    let mut event_log = None;
    let mut image = None;
    let mut kernel = None;
    let mut initrd = None;
    let mut cmdline = String::from("console=ttyS0 earlyprintk=serial,0x3f8,115200");
    let mut max_instructions = 100_000_000;
    let mut trace = None;
    let mut no_trace = false;
    let mut report = report::Report::default();
    let mut expect = None;
    let mut x60_tpm = false;
    let mut x60_ahci = false;
    let mut x60_preamble = None;
    let mut instructions = false;
    let mut spd = Vec::new();
    let mut disk = None;
    let mut cmos = None;
    let mut save_cmos = None;
    let mut dumps = Vec::new();
    let mut keys = Vec::new();
    let mut routes = false;
    let mut nic_arg: Option<String> = None;
    let mut nic_ulp = false;
    let mut nic_link = LinkMode::Speed1000Full;
    let mut pxe = None;
    let mut boot_slot = None;
    let mut spi_protect = Vec::new();
    let mut mailbox_log = None;
    let mut cxl = false;
    let mut tpm = None;
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or(format!("{arg} needs a value"));
        match arg.as_str() {
            "--machine" => {
                board = match value()?.as_str() {
                    "x60" => Board::X60,
                    "x61" => Board::X61,
                    "x220" => Board::X220,
                    "k11" => Board::K11,
                    "fw16" => Board::Fw16,
                    "mj11" => Board::Mj11,
                    "s8030-rome" => Board::S8030Rome,
                    "s8030-milan" => Board::S8030Milan,
                    "md25-cg0" => Board::Md25Cg0,
                    "s8040" => Board::S8040,
                    "s4056-genoa" => Board::S4056Genoa,
                    "s4056-turin" => Board::S4056Turin,
                    other => {
                        return Err(format!(
                            "unknown machine {other} (expected x60, x61, x220, k11, fw16, mj11, s8030-rome, s8030-milan, md25-cg0, s8040, s4056-genoa, or s4056-turin)"
                        ));
                    }
                };
            }
            "--slot" => {
                boot_slot = match value()?.as_str() {
                    "auto" => None,
                    "a" | "A" => Some(PspBootSlot::SlotA),
                    "b" | "B" => Some(PspBootSlot::SlotB),
                    other => {
                        return Err(format!("unknown --slot {other} (expected auto, a, or b)"));
                    }
                };
            }
            "--spi-lock" => spi_lock = true,
            "--save-flash" => save_flash = Some(PathBuf::from(value()?)),
            "--event-log" => event_log = Some(PathBuf::from(value()?)),
            "--cores" => {
                let n: usize = value()?.parse().map_err(|e| format!("{arg}: {e}"))?;
                if !(1..=16).contains(&n) {
                    return Err(format!("{arg}: must be between 1 and 16"));
                }
                cores = n;
            }
            "--max-instructions" => {
                max_instructions = value()?.parse().map_err(|e| format!("{arg}: {e}"))?;
            }
            "--trace" => trace = Some(PathBuf::from(value()?)),
            "--no-trace" => no_trace = true,
            "--coverage" => report.coverage = true,
            "--strict" => report.strict = true,
            "--allow-gaps" => {
                report.allow = Some(value()?.into());
                report.strict = true;
            }
            "--snapshot" => report.snapshot = Some(value()?.into()),
            "--compare" => report.compare = Some(value()?.into()),
            "--expect-write" => {
                let arg = value()?;
                let (key, hex) = arg.rsplit_once('=').ok_or("expected snapshot key=hex")?;
                let n = u64::from_str_radix(hex.trim_start_matches("0x"), 16)
                    .map_err(|_| "invalid write value")?;
                report.checkpoint = Some((key.to_owned(), n));
            }
            "--expect-serial" => expect = Some(value()?),
            "--x60-tpm" => x60_tpm = true,
            "--x60-ahci" => x60_ahci = true,
            "--x60-preamble" => {
                x60_preamble = Some(
                    value()?
                        .parse::<u8>()
                        .ok()
                        .filter(|n| (1..=51).contains(n))
                        .ok_or("expected preamble in 1..=51")?,
                )
            }
            "--instructions" => instructions = true,
            "--routes" => routes = true,
            "--spd" => spd.push(parse_spd(&value()?)?),
            "--disk" => disk = Some(PathBuf::from(value()?)),
            "--cmos" => cmos = Some(PathBuf::from(value()?)),
            "--save-cmos" => save_cmos = Some(PathBuf::from(value()?)),
            "--dump" => dumps.push(parse_dump(&value()?)?),
            "--key" => keys.push(parse_key(&value()?)?),
            "--kernel" => kernel = Some(PathBuf::from(value()?)),
            "--initrd" => initrd = Some(PathBuf::from(value()?)),
            "--cmdline" => cmdline = value()?,
            "--nic" => nic_arg = Some(value()?),
            "--nic-ulp" => nic_ulp = true,
            "--nic-link" => nic_link = parse_nic_link(&value()?)?,
            "--pxe" | "--pxe-file" => pxe = Some(PathBuf::from(value()?)),
            "--boot-slot" => {
                boot_slot = Some(match value()?.as_str() {
                    "a" | "A" => PspBootSlot::SlotA,
                    "b" | "B" => PspBootSlot::SlotB,
                    other => return Err(format!("unknown --boot-slot {other} (expected a or b)")),
                });
            }
            "--spi-protect" => {
                let raw = value()?;
                let (s, l) = raw
                    .split_once('+')
                    .ok_or("--spi-protect takes <hex_start>+<hex_len>")?;
                fn strip_hex(v: &str) -> &str {
                    v.strip_prefix("0x")
                        .or_else(|| v.strip_prefix("0X"))
                        .unwrap_or(v)
                }
                let start = u32::from_str_radix(strip_hex(s), 16)
                    .map_err(|e| format!("--spi-protect {raw}: {e}"))?;
                let len = u32::from_str_radix(strip_hex(l), 16)
                    .map_err(|e| format!("--spi-protect {raw}: {e}"))?;
                if len == 0 {
                    return Err(format!("--spi-protect {raw}: length must be non-zero"));
                }
                let idx = spi_protect.len();
                spi_protect.push((format!("range{idx}"), start..start.saturating_add(len)));
            }
            "--mailbox-log" => mailbox_log = Some(PathBuf::from(value()?)),
            "--cxl" => cxl = true,
            "--tpm" => {
                tpm = Some(match value()?.as_str() {
                    "crb" => TpmKind::Crb,
                    "tis" => TpmKind::Tis,
                    other => return Err(format!("unknown --tpm {other} (expected crb or tis)")),
                });
            }
            _ if arg.starts_with('-') => return Err(format!("unknown option {arg}")),
            _ if image.is_some() => return Err("more than one image".into()),
            _ => image = Some(PathBuf::from(arg)),
        }
    }
    if image.is_none() && kernel.is_none() {
        return Err("no image or --kernel given".into());
    }
    if matches!(board, Board::X220) && pxe.is_some() && nic_arg.is_some() {
        return Err("on --machine x220, --pxe cannot be combined with --nic".into());
    }
    if !matches!(
        board,
        Board::X220
            | Board::Mj11
            | Board::S8030Rome
            | Board::S8030Milan
            | Board::Md25Cg0
            | Board::S8040
            | Board::S4056Genoa
            | Board::S4056Turin
    ) && pxe.is_some()
    {
        return Err("option --pxe is only supported on x220 and AMD server boards".into());
    }
    if !matches!(
        board,
        Board::Mj11
            | Board::S8030Rome
            | Board::S8030Milan
            | Board::Md25Cg0
            | Board::S8040
            | Board::S4056Genoa
            | Board::S4056Turin
    ) && spi_lock
    {
        return Err("option --spi-lock is only supported on AMD server boards".into());
    }
    if !matches!(
        board,
        Board::S8040 | Board::S4056Genoa | Board::S4056Turin | Board::Md25Cg0
    ) && cxl
    {
        return Err("option --cxl is only supported on AMD SP5/SP6/SP7 server boards".into());
    }
    if !matches!(
        board,
        Board::K11
            | Board::Fw16
            | Board::S8040
            | Board::S4056Genoa
            | Board::S4056Turin
            | Board::Md25Cg0
    ) && tpm.is_some()
    {
        return Err("option --tpm is only supported on AMD Phoenix/SP5/SP6/SP7 boards".into());
    }
    if !matches!(board, Board::Mj11 | Board::S8030Rome | Board::S8030Milan)
        && !spi_protect.is_empty()
    {
        return Err("option --spi-protect is only supported on mj11/s8030".into());
    }
    if !matches!(
        board,
        Board::Mj11 | Board::Md25Cg0 | Board::S8040 | Board::S4056Genoa | Board::S4056Turin
    ) && boot_slot.is_some()
    {
        return Err("option --boot-slot/--slot is only supported on mj11/md25-cg0/sp5".into());
    }
    if !matches!(board, Board::Md25Cg0) && mailbox_log.is_some() {
        return Err("option --mailbox-log is only supported on --machine md25-cg0".into());
    }
    let nic = match nic_arg {
        Some(ref s) => Some(parse_nic(s, nic_ulp)?),
        None => None,
    };
    if expect.is_some() && report.checkpoint.is_some() {
        return Err("choose one of --expect-write or --expect-serial".into());
    }
    if (x60_ahci || x60_tpm || x60_preamble.is_some()) && !matches!(board, Board::X60) {
        return Err("X60 options require --machine x60".into());
    }
    Ok(Options {
        report,
        console: runner::Console::new(expect)?,
        board,
        cores,
        spi_lock,
        save_flash,
        event_log,
        image,
        kernel,
        initrd,
        cmdline,
        max_instructions,
        trace,
        no_trace,
        x60_tpm,
        x60_ahci,
        x60_preamble,
        instructions,
        routes,
        spd,
        disk,
        cmos,
        save_cmos,
        dumps,
        keys,
        nic,
        nic_link,
        pxe,
        boot_slot,
        spi_protect,
        mailbox_log,
        cxl,
        tpm,
    })
}

fn run_machine<C>(
    mut chipset: C,
    spds: Vec<(u8, Vec<u8>)>,
    cpu: CpuModel,
    clock: Clock,
    trace: Trace,
    options: &Options,
) -> Result<(), Box<dyn Error>>
where
    C: Chipset + DerefMut<Target = IchSouthbridge>,
{
    for (address, contents) in spds {
        chipset.smbus.bus.attach(address, Eeprom::new(contents));
    }
    if let Some(path) = &options.cmos {
        let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let image: [u8; 256] = data.try_into().map_err(|v: Vec<u8>| {
            format!("{}: expected 256 bytes, got {}", path.display(), v.len())
        })?;
        chipset.cmos.load(&image);
    }
    if let Some(path) = &options.disk
        && !chipset.pci_endpoints.contains_key(&Bdf::new(0, 0x1f, 2))
    {
        let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        chipset
            .ata_primary
            .attach(0, AtaDrive::new(data, "FEMU HDD"));
    }
    if let Some((family, dev_id)) = options.nic {
        let mut cfg = IntelGbEConfig::new(family)
            .with_mac([0x00, 0x16, 0x3E, 0x52, 0x54, 0x01])
            .with_link(options.nic_link)
            .with_bar0_base(0xE000_0000)
            .with_bar1_base(0xE002_0000)
            .with_interrupt_line(11);
        if let Some(id) = dev_id {
            cfg = cfg.with_device_id(id);
        }
        let nic_bdf = Bdf::new(0, 0x19, 0);
        let gbe = IntelGbE::new(cfg, Box::new(LoopbackWire::new()))
            .with_irq_line(chipset.endpoint_irq_line(nic_bdf));
        chipset.attach_pci_endpoint(nic_bdf, Box::new(gbe));
    }
    let mut machine = Machine::new(chipset, cpu, clock, trace);
    if let Some(path) = &options.kernel {
        let bzimage = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let initrd = match &options.initrd {
            Some(p) => Some(std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?),
            None => None,
        };
        linux::load_bzimage(
            &mut machine,
            &bzimage,
            initrd.as_deref(),
            &options.cmdline,
            256 << 20,
        )?;
    }
    let mut keys = options.keys.clone();
    keys.sort_by_key(|&(when, _)| when);
    let mut next_key = 0;
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |machine| {
        while next_key < keys.len() && machine.system.instructions >= keys[next_key].0 {
            machine.system.chipset.i8042.push_scancode(keys[next_key].1);
            next_key += 1;
        }
        false
    })?;
    if let Some(path) = &options.save_cmos {
        std::fs::write(path, machine.system.chipset.cmos.dump())
            .map_err(|e| format!("{}: {e}", path.display()))?;
    }
    let vga = machine.system.chipset.vga_text();
    if !vga.is_empty() {
        eprintln!("vga text:");
        for line in &vga {
            eprintln!("  {line}");
        }
    }
    for (&bdf, ep) in &mut machine.system.chipset.pci_endpoints {
        let violations = ep.take_violations(bdf);
        if !violations.is_empty() {
            eprintln!("pci endpoint {bdf} violations ({}):", violations.len());
            for v in &violations {
                eprintln!("  {v}");
            }
        }
    }
    if options.routes {
        let routes = machine.system.chipset.interrupt_routes();
        for route in &routes {
            eprintln!("route: {route}");
        }
        if let Some(prt) = femu_pc::acpi::read_prt_from_ram(machine.system.chipset.ram_bytes()) {
            let mismatches = femu_pc::acpi::verify_root_routes(&routes, &prt);
            eprintln!(
                "acpi _PRT: {} entries parsed, {} mismatches",
                prt.len(),
                mismatches.len()
            );
            for mismatch in mismatches {
                eprintln!("  mismatch: {mismatch:?}");
            }
        }
    }
    outcome.check(options, &machine.system.trace)
}

fn run(options: &Options) -> Result<(), Box<dyn Error>> {
    let flash = match &options.image {
        Some(path) => std::fs::read(path)?,
        None => vec![0xff; 64 * 1024],
    };
    let mut trace = if options.no_trace {
        Trace::discard()
    } else {
        match &options.trace {
            Some(path) if path == std::path::Path::new("/dev/null") => Trace::discard(),
            Some(path) => Trace::new(Box::new(File::create(path)?)),
            None => Trace::new(Box::new(io::stdout())),
        }
    };
    if let Some(path) = &options.event_log {
        trace.set_event_log(Box::new(File::create(path)?));
    }
    let clock = Clock::new();
    if options.report.enabled() {
        trace.audit = Some(femu_pc::Audit::new(options.report.checkpoint.clone()));
    }
    let mut spds = Vec::new();
    for (address, file) in &options.spd {
        let contents = std::fs::read(file).map_err(|e| format!("{}: {e}", file.display()))?;
        if contents.is_empty() {
            return Err(format!("{}: empty SPD image", file.display()).into());
        }
        spds.push((*address, contents));
    }
    match options.board {
        Board::X60 => {
            let mut chipset = x60::chipset(flash, clock.clone(), options.console.writer());
            if options.x60_ahci {
                let disk = options.disk.as_ref().map(std::fs::read).transpose()?;
                x60::attach_ahci(&mut chipset, clock.clone(), disk);
            }
            if options.x60_tpm {
                x60::attach_tpm(&mut chipset);
            }
            if options.kernel.is_some() {
                chipset.enable_direct_ram(256);
            } else {
                x60::configure_memory(&mut chipset, &spds, options.x60_preamble.unwrap_or(8))?;
            }
            run_machine(chipset, spds, yonah::t2400(), clock, trace, options)
        }
        Board::X61 => {
            let mut chipset = x61::chipset(flash, clock.clone(), options.console.writer());
            if options.kernel.is_some() {
                chipset.enable_direct_ram(256);
            }
            run_machine(chipset, spds, merom::t7300(), clock, trace, options)
        }
        Board::X220 => {
            let disk = match &options.disk {
                Some(p) => Some(std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?),
                None => None,
            };
            let pxe_payload = match &options.pxe {
                Some(p) => {
                    let data = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
                    let name = p
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("boot.efi")
                        .to_string();
                    Some((name, data))
                }
                None => None,
            };
            let mut chipset = x220::chipset(
                flash,
                clock.clone(),
                options.console.writer(),
                x220::X220Options {
                    disk,
                    pxe: pxe_payload,
                },
            );
            if options.kernel.is_some() {
                chipset.enable_direct_ram(256);
            }
            run_machine(
                chipset,
                spds,
                model_206ax::i5_2540m(),
                clock,
                trace,
                options,
            )
        }
        Board::K11 | Board::Fw16 | Board::S8040 | Board::S4056Genoa | Board::S4056Turin => {
            if options.kernel.is_some()
                || options.initrd.is_some()
                || !options.keys.is_empty()
                || options.routes
            {
                return Err(
                    "options --kernel/--initrd/--key/--routes are not supported on AMD boards"
                        .into(),
                );
            }
            let soc_kind = match options.board {
                Board::K11 | Board::Fw16 => AmdSoc::Phoenix,
                Board::S8040 => AmdSoc::Siena,
                Board::S4056Genoa => AmdSoc::Genoa,
                Board::S4056Turin => AmdSoc::Turin,
                _ => unreachable!(),
            };
            runner::rebooting(
                options,
                flash,
                trace,
                |current_flash, clock| {
                    let phoenix_cores = CoreCount::new(options.cores).ok_or_else(|| {
                        format!(
                            "--cores: {} supports 1..=8 cores (got {})",
                            match options.board {
                                Board::K11 => "k11",
                                _ => "fw16",
                            },
                            options.cores
                        )
                    })?;
                    let mut chipset = match options.board {
                        Board::K11 => k11::chipset(
                            current_flash,
                            clock.clone(),
                            options.console.writer(),
                            phoenix_cores,
                        )?,
                        Board::Fw16 => fw16::chipset(
                            current_flash,
                            clock.clone(),
                            options.console.writer(),
                            phoenix_cores,
                        )?,
                        Board::S8040 => sp5::tyan_s8040(
                            current_flash,
                            clock.clone(),
                            options.console.writer(),
                            phoenix_cores,
                            options.boot_slot,
                            options.spi_lock,
                        )?,
                        Board::S4056Genoa => sp5::msi_s4056(
                            AmdSoc::Genoa,
                            current_flash,
                            clock.clone(),
                            options.console.writer(),
                            phoenix_cores,
                            options.boot_slot,
                            options.spi_lock,
                        )?,
                        Board::S4056Turin => sp5::msi_s4056(
                            AmdSoc::Turin,
                            current_flash,
                            clock.clone(),
                            options.console.writer(),
                            phoenix_cores,
                            options.boot_slot,
                            options.spi_lock,
                        )?,
                        _ => unreachable!(),
                    };
                    if let Some((family, dev_id)) = options.nic {
                        let mut cfg = IntelGbEConfig::new(family)
                            .with_mac([0x00, 0x16, 0x3E, 0x52, 0x54, 0x01])
                            .with_link(options.nic_link)
                            .with_interrupt_line(11);
                        if let Some(id) = dev_id {
                            cfg = cfg.with_device_id(id);
                        }
                        let wire: Box<dyn WireBackend> = if let Some(path) = &options.pxe {
                            let data = std::fs::read(path)
                                .map_err(|e| format!("{}: {e}", path.display()))?;
                            let name = path
                                .file_name()
                                .map(|s| s.to_string_lossy().into_owned())
                                .unwrap_or_else(|| "bootx64.efi".into());
                            Box::new(PxeWire::new(PxeConfig::new(name, data)))
                        } else {
                            Box::new(LoopbackWire::new())
                        };
                        chipset.attach_nic(Box::new(IntelGbE::new(cfg, wire)));
                    }
                    if options.cxl {
                        chipset.attach_cxl(4 * 1024 * 1024 * 1024);
                    }
                    if let Some(kind) = options.tpm {
                        let dev = match kind {
                            TpmKind::Crb => femu_amd::fch::AmdTpm::crb(clock.clone()),
                            TpmKind::Tis => femu_amd::fch::AmdTpm::tis(clock.clone()),
                        };
                        chipset.attach_tpm(dev);
                    }
                    for &(addr, ref path) in &options.spd {
                        let data =
                            std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
                        if data.is_empty() {
                            return Err(format!("{}: SPD image is empty", path.display()).into());
                        }
                        chipset
                            .smbus
                            .bus
                            .attach(addr, femu_smbus::Eeprom::new(data));
                    }
                    Ok((
                        chipset,
                        femu_amd::phoenix::cpu_model_for(soc_kind, phoenix_cores),
                    ))
                },
                |machine| {
                    if let Some(nvme) = &machine.system.chipset.nvme {
                        eprintln!(
                            "nvme: {} reads, {} writes ({} dma violations)",
                            nvme.reads,
                            nvme.writes,
                            nvme.dma_violations().len()
                        );
                    }
                    let gpio_violations = machine.system.chipset.gpio.take_violations();
                    for v in &gpio_violations {
                        eprintln!("gpio violation: {v}");
                    }
                    let xhci_violations = machine.system.chipset.xhci.take_violations();
                    for v in &xhci_violations {
                        eprintln!("xhci violation: {v}");
                    }
                    if let Some(cxl) = machine.system.chipset.cxl_state() {
                        let cxl = cxl.borrow();
                        eprintln!(
                            "cxl(T3): dvsec_ctrl={:#06x} hdm0(base={:#x},size={:#x},committed={}) hdm1(base={:#x},size={:#x},committed={})",
                            cxl.dvsec_ctrl,
                            cxl.decoders[0].base,
                            cxl.decoders[0].size,
                            cxl.decoders[0].committed(),
                            cxl.decoders[1].base,
                            cxl.decoders[1].size,
                            cxl.decoders[1].committed(),
                        );
                    }
                },
            )
        }
        Board::Mj11 => {
            if options.kernel.is_some()
                || options.initrd.is_some()
                || !options.spd.is_empty()
                || !options.keys.is_empty()
                || options.routes
            {
                return Err(
                    "options --kernel/--initrd/--spd/--key/--routes are not supported on AMD MJ11"
                        .into(),
                );
            }
            let pxe_payload = match &options.pxe {
                Some(path) => {
                    let bytes =
                        std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
                    let name = path
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("bootx64.efi")
                        .to_string();
                    Some((name, bytes))
                }
                None => None,
            };
            let mj11_cores = CoreCount::new(options.cores).ok_or_else(|| {
                format!("--cores: mj11 supports 1..=8 cores (got {})", options.cores)
            })?;
            let mj11_opts = mj11::Mj11Options {
                cores: mj11_cores,
                slot: options.boot_slot,
                spi_locked: options.spi_lock,
                spi_protected_ranges: options.spi_protect.clone(),
                nic: options.nic,
                nic_link: options.nic_link,
                pxe_payload,
            };
            runner::rebooting(
                options,
                flash,
                trace,
                |current_flash, clock| {
                    let chipset = mj11::chipset(
                        current_flash,
                        clock.clone(),
                        options.console.writer(),
                        &mj11_opts,
                    )?;
                    Ok((
                        chipset,
                        femu_amd::zeppelin::epyc_3151_with_cores(mj11_cores),
                    ))
                },
                |machine| {
                    let spi_stats = machine.system.chipset.spi.stats();
                    eprintln!(
                        "spi100: {} cmds ({} reads, {} progs, {} 4k-erases, {} 64k-erases, {} illegal, locked={})",
                        spi_stats.commands,
                        spi_stats.reads,
                        spi_stats.programs,
                        spi_stats.erases_4k,
                        spi_stats.erases_64k,
                        spi_stats.illegal_accesses,
                        machine.system.chipset.spi.is_write_protected(),
                    );
                    for v in machine.system.chipset.spi.take_violations() {
                        eprintln!("spi100 violation: {v}");
                    }
                    if let Some(nic) = &mut machine.system.chipset.nic1 {
                        eprintln!(
                            "nic1: {} tx, {} rx, {} resets",
                            nic.tx_frames(),
                            nic.rx_frames(),
                            nic.resets(),
                        );
                        for v in nic.take_violations() {
                            eprintln!("nic1 violation: {v}");
                        }
                    }
                    if let Some(nvme) = &machine.system.chipset.nvme {
                        eprintln!(
                            "nvme: {} reads, {} writes ({} dma violations)",
                            nvme.reads,
                            nvme.writes,
                            nvme.dma_violations().len()
                        );
                    }
                    for v in machine.system.chipset.gpio.take_violations() {
                        eprintln!("gpio violation: {v}");
                    }
                },
            )
        }
        Board::S8030Rome | Board::S8030Milan => {
            let s8030_cores = CoreCount::new(options.cores).ok_or_else(|| {
                format!(
                    "--cores: s8030 supports 1..=8 cores (got {})",
                    options.cores
                )
            })?;
            let generation = match options.board {
                Board::S8030Rome => femu_amd::psp_boot::Sp3Gen::Rome,
                Board::S8030Milan => femu_amd::psp_boot::Sp3Gen::Milan,
                _ => unreachable!(),
            };
            let pxe_payload = match &options.pxe {
                Some(path) => {
                    let bytes = std::fs::read(path)?;
                    let name = path
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("bootx64.efi")
                        .to_string();
                    Some((name, bytes))
                }
                None => None,
            };
            let s8030_opts = s8030::S8030Options {
                generation,
                cores: s8030_cores,
                spi_locked: options.spi_lock,
                spi_protected_ranges: options.spi_protect.clone(),
                nic: options.nic,
                nic_link: options.nic_link,
                pxe_payload,
            };
            runner::rebooting(
                options,
                flash,
                trace,
                |current_flash, clock| {
                    let chipset = s8030::chipset(
                        current_flash,
                        clock.clone(),
                        options.console.writer(),
                        &s8030_opts,
                    )?;
                    Ok((
                        chipset,
                        match generation {
                            femu_amd::psp_boot::Sp3Gen::Rome => {
                                femu_amd::sp3::epyc_7502p(s8030_cores)
                            }
                            femu_amd::psp_boot::Sp3Gen::Milan => {
                                femu_amd::sp3::epyc_7543p(s8030_cores)
                            }
                        },
                    ))
                },
                |machine| {
                    let spi_stats = machine.system.chipset.spi.stats();
                    eprintln!(
                        "spi100: {} cmds ({} reads, {} progs, {} 4k-erases, {} 64k-erases, {} illegal, rom_page={}, locked={})",
                        spi_stats.commands,
                        spi_stats.reads,
                        spi_stats.programs,
                        spi_stats.erases_4k,
                        spi_stats.erases_64k,
                        spi_stats.illegal_accesses,
                        machine.system.chipset.spi.rom_page(),
                        machine.system.chipset.spi.is_write_protected(),
                    );
                    for v in machine.system.chipset.spi.take_violations() {
                        eprintln!("spi100 violation: {v}");
                    }
                    if let Some(nic) = &mut machine.system.chipset.nic {
                        eprintln!(
                            "nic: {} tx, {} rx, {} resets",
                            nic.tx_frames(),
                            nic.rx_frames(),
                            nic.resets(),
                        );
                        for v in nic.take_violations() {
                            eprintln!("nic violation: {v}");
                        }
                    }
                    if let Some(nvme) = &machine.system.chipset.nvme {
                        eprintln!(
                            "nvme: {} reads, {} writes ({} dma violations)",
                            nvme.reads,
                            nvme.writes,
                            nvme.dma_violations().len()
                        );
                    }
                    for v in machine.system.chipset.gpio.take_violations() {
                        eprintln!("gpio violation: {v}");
                    }
                },
            )
        }
        Board::Md25Cg0 => {
            let pxe_bootfile = match &options.pxe {
                Some(path) => {
                    Some(std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?)
                }
                None => None,
            };
            let mailbox_log_path = options.mailbox_log.clone();
            runner::rebooting(
                options,
                flash,
                trace,
                |current_flash, clock| {
                    let mut chipset = md25_cg0::chipset(
                        current_flash,
                        clock.clone(),
                        options.console.writer(),
                        &md25_cg0::Md25Cg0Options {
                            cores: options.cores,
                            slot: options.boot_slot,
                            spi_locked: options.spi_lock,
                            pxe_bootfile: pxe_bootfile.clone(),
                        },
                    )?;
                    if let Some(kind) = options.tpm {
                        let dev = match kind {
                            TpmKind::Crb => femu_amd::fch::AmdTpm::crb(clock),
                            TpmKind::Tis => femu_amd::fch::AmdTpm::tis(clock),
                        };
                        chipset.attach_tpm(dev);
                    }
                    for &(addr, ref path) in &options.spd {
                        let data =
                            std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
                        if data.is_empty() {
                            return Err(format!("{}: SPD image is empty", path.display()).into());
                        }
                        chipset
                            .smbus
                            .bus
                            .attach(addr, femu_smbus::Eeprom::new(data));
                    }
                    Ok((chipset, femu_amd::venice::venice_cpu(options.cores)))
                },
                |machine| {
                    let cs = &machine.system.chipset;
                    let spi = cs.spi.stats();
                    let mbox = cs.mailbox_log();
                    let smu_n = mbox.iter().filter(|e| e.target == "SMU").count();
                    let mpio_n = mbox.iter().filter(|e| e.target == "MPIO").count();
                    let psp_n = mbox.iter().filter(|e| e.target.starts_with("PSP")).count();
                    let (mm_en, mm_base, mm_len) = cs.mmconf();
                    eprintln!(
                        "venice: slot={:?} mmconf=({mm_en},{mm_base:#x}+{mm_len:#x}) spi(cmds={},rd={},wr={},e4k={},e64k={},illegal={},locked={}) mbox(smu={smu_n},mpio={mpio_n},psp={psp_n})",
                        cs.boot.boot_slot,
                        spi.commands,
                        spi.reads,
                        spi.programs,
                        spi.erases_4k,
                        spi.erases_64k,
                        spi.illegal_accesses,
                        cs.spi.is_write_protected(),
                    );
                    if let Some(ref nic) = cs.nic {
                        eprintln!(
                            "venice nic(82574L): tx_frames={} rx_frames={} resets={}",
                            nic.tx_frames(),
                            nic.rx_frames(),
                            nic.resets(),
                        );
                    }
                    if let Some(ref nvme) = cs.nvme {
                        eprintln!(
                            "venice nvme: {} reads, {} writes ({} dma violations)",
                            nvme.reads,
                            nvme.writes,
                            nvme.dma_violations().len()
                        );
                    }
                    if let Some((offers, acks, tftp_s, tftp_c)) = cs.pxe_stats()
                        && (offers | acks | tftp_s | tftp_c) != 0
                    {
                        eprintln!(
                            "venice pxe: dhcp_offers={offers} dhcp_acks={acks} tftp_started={tftp_s} tftp_completed={tftp_c}"
                        );
                    }
                    if let Some(cxl) = cs.cxl_state() {
                        let cxl = cxl.borrow();
                        eprintln!(
                            "venice cxl(T3): dvsec_ctrl={:#06x} hdm0(base={:#x},size={:#x},committed={}) hdm1(base={:#x},size={:#x},committed={})",
                            cxl.dvsec_ctrl,
                            cxl.decoders[0].base,
                            cxl.decoders[0].size,
                            cxl.decoders[0].committed(),
                            cxl.decoders[1].base,
                            cxl.decoders[1].size,
                            cxl.decoders[1].committed(),
                        );
                    }
                    if let Some(ref path) = mailbox_log_path
                        && let Err(e) = write_venice_mailbox_log(path, cs)
                    {
                        eprintln!("venice mailbox log error: {e}");
                    }
                    for v in machine.system.chipset.fch_gpio.take_violations() {
                        eprintln!("venice gpio violation: {v}");
                    }
                    for v in machine.system.chipset.xhci.take_violations() {
                        eprintln!("venice xhci violation: {v}");
                    }
                },
            )
        }
    }
}

fn write_venice_mailbox_log(
    path: &std::path::Path,
    cs: &femu_amd::venice::Venice,
) -> Result<(), String> {
    use std::fmt::Write as _;
    let mut out = String::new();
    for line in cs.boot_log() {
        let _ = writeln!(out, "[boot] {line}");
    }
    let mbox = cs.mailbox_log();
    for e in &mbox {
        let _ = writeln!(
            out,
            "[mbox] iod{} {:<6} op={:#05x} ({}) in=[{:#x},{:#x},{:#x},{:#x},{:#x},{:#x}] => resp={:#x} out0={:#x}",
            e.iod,
            e.target,
            e.opcode,
            e.name,
            e.args_in[0],
            e.args_in[1],
            e.args_in[2],
            e.args_in[3],
            e.args_in[4],
            e.args_in[5],
            e.response,
            e.args_out[0],
        );
    }
    if let Some(cxl) = cs.cxl_state() {
        for line in cxl.borrow().log() {
            let _ = writeln!(out, "[cxl] {line}");
        }
    }
    if let Some((offers, acks, tftp_s, tftp_c)) = cs.pxe_stats() {
        let _ = writeln!(
            out,
            "[pxe] dhcp_offers={offers} dhcp_acks={acks} tftp_started={tftp_s} tftp_completed={tftp_c}"
        );
    }
    std::fs::write(path, &out).map_err(|e| format!("{}: {e}", path.display()))?;
    eprintln!(
        "venice mailbox log: wrote {} entries to {}",
        mbox.len(),
        path.display()
    );
    Ok(())
}

fn main() -> ExitCode {
    let options = match parse(std::env::args().skip(1)) {
        Ok(options) => options,
        Err(message) => {
            eprintln!("femu: {message}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    match run(&options) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("femu: {error}");
            ExitCode::FAILURE
        }
    }
}
