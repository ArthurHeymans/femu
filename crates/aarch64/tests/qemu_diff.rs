//! Runs random instructions here and in `qemu-aarch64` and compares every
//! register afterwards.
//!
//! LLVM says which words are instructions of this core. A word that LLVM
//! knows and the decoder does not is a failure too. The tests need
//! `llvm-mc`, `ld.lld` and `qemu-aarch64` and are skipped without them.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use femu_aarch64::{
    CodeCache, Context, Cpu, Env, Exit, Features, Interrupts, Model, SysReg, Timer,
};
use femu_bus::Width;

/// Encoding classes: the bits that are fixed and their values.
const CLASSES: &[(&str, u32, u32)] = &[
    ("add immediate", 0x1f80_0000, 0x1100_0000),
    ("logical immediate", 0x1f80_0000, 0x1200_0000),
    ("move wide", 0x1f80_0000, 0x1280_0000),
    ("bitfield", 0x1f80_0000, 0x1300_0000),
    ("extract", 0x1f80_0000, 0x1380_0000),
    ("logical shifted", 0x1f00_0000, 0x0a00_0000),
    ("add shifted", 0x1f20_0000, 0x0b00_0000),
    ("add extended", 0x1f20_0000, 0x0b20_0000),
    ("add with carry", 0x1fe0_fc00, 0x1a00_0000),
    ("conditional compare", 0x1fe0_0000, 0x1a40_0000),
    ("conditional select", 0x1fe0_0000, 0x1a80_0000),
    ("two sources", 0x5fe0_0000, 0x1ac0_0000),
    ("one source", 0x5fff_0000, 0x5ac0_0000),
    ("multiply-add", 0x1f40_0000, 0x1b00_0000),
    ("multiply high", 0xff60_fc00, 0x9b40_7c00),
    ("fp two sources", 0xffa0_0c00, 0x1e20_0800),
    ("fp one source", 0xffa0_7c00, 0x1e20_4000),
    ("fp convert half", 0xffe0_7c00, 0x1ee0_4000),
    ("fp compare", 0xffa0_fc07, 0x1e20_2000),
    ("fp conditional compare", 0xffa0_0c00, 0x1e20_0400),
    ("fp select", 0xffa0_0c00, 0x1e20_0c00),
    ("fp immediate", 0xffa0_1fe0, 0x1e20_1000),
    ("fp multiply-add", 0xffa0_0000, 0x1f00_0000),
    ("fp integer", 0x7f20_fc00, 0x1e20_0000),
    ("fp fixed", 0x7fa0_0000, 0x1e00_0000),
    ("simd three same", 0x9f20_0400, 0x0e20_0400),
    ("simd three different", 0x9f20_0c00, 0x0e20_0000),
    ("simd two registers", 0x9f3e_0c00, 0x0e20_0800),
    ("simd across", 0x9f3e_0c00, 0x0e30_0800),
    ("simd copy", 0x9fe0_8400, 0x0e00_0400),
    ("simd table", 0xbfe0_8c00, 0x0e00_0000),
    ("simd permute", 0xbf20_8c00, 0x0e00_0800),
    ("simd extract", 0xbfe0_8400, 0x2e00_0000),
    ("simd shift and immediate", 0x9f80_0400, 0x0f00_0400),
    ("simd by element", 0x9f00_0400, 0x0f00_0000),
    ("scalar three same", 0xdf20_0400, 0x5e20_0400),
    ("scalar three different", 0xdf20_0c00, 0x5e20_0000),
    ("scalar two registers", 0xdf3e_0c00, 0x5e20_0800),
    ("scalar pairwise", 0xdf3e_0c00, 0x5e30_0800),
    ("scalar copy", 0xdfe0_8400, 0x5e00_0400),
    ("scalar shift", 0xdf80_0400, 0x5f00_0400),
    ("scalar by element", 0xdf00_0400, 0x5f00_0000),
    ("aes", 0xfffe_0c00, 0x4e28_0800),
    ("sha three", 0xffe0_8c00, 0x5e00_0000),
    ("sha two", 0xfffe_0c00, 0x5e28_0800),
];

/// Words tried per class, of which most are no instruction in some classes.
const TRIES: usize = 600;
/// The instructions of ARMv8.0-A with the extensions of the core.
const TARGET: [&str; 2] = ["-triple=aarch64", "-mattr=+v8a,+crc,+crypto,+neon"];

const BASE: u64 = 0x40_0000;
const RAM: usize = 64 << 20;
/// Registers 0 to 27 and 30, the flags and `FPSR`, and 32 vectors.
const STATE: usize = 32 * 8 + 32 * 16;
const INPUTS: usize = 16;

struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
}

struct Scratch(PathBuf);

impl Scratch {
    fn new() -> Self {
        let dir = std::env::temp_dir().join(format!("femu-aarch64-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn run(command: &mut Command, input: &[u8]) -> (Vec<u8>, String) {
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    let input = input.to_vec();
    let writer = std::thread::spawn(move || {
        // A tool that fails early closes its input.
        let _ = stdin.write_all(&input);
    });
    let output = child.wait_with_output().unwrap();
    writer.join().unwrap();
    let errors = String::from_utf8_lossy(&output.stderr).into_owned();
    (output.stdout, errors)
}

/// The words that are instructions, with their text.
fn disassemble(words: &[u32]) -> Vec<(u32, String)> {
    let hex: String = words
        .iter()
        .map(|word| {
            let [a, b, c, d] = word.to_le_bytes();
            format!("{a:#04x} {b:#04x} {c:#04x} {d:#04x}\n")
        })
        .collect();
    let mut command = Command::new("llvm-mc");
    command.arg("--disassemble").args(TARGET);
    let (text, errors) = run(&mut command, hex.as_bytes());
    // Diagnostics name the line of each word that is not one.
    let invalid: std::collections::BTreeSet<usize> = errors
        .lines()
        .filter(|line| line.contains("invalid instruction encoding"))
        .filter_map(|line| line.split(':').nth(1)?.parse().ok())
        .collect();
    let valid = words
        .iter()
        .enumerate()
        .filter(|(i, _)| !invalid.contains(&(i + 1)))
        .map(|(_, &word)| word);
    let text = String::from_utf8(text).unwrap();
    let lines = text
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('.'));
    let result: Vec<_> = valid.zip(lines.map(str::to_owned)).collect();
    assert_eq!(result.len(), words.len() - invalid.len());
    result
}

/// Whether the word keeps away from the registers that the harness needs.
fn usable(word: u32, text: &str) -> bool {
    let fields = [word & 31, word >> 5 & 31, word >> 10 & 31, word >> 16 & 31];
    !fields.iter().any(|&r| r == 28 || r == 29) && !text.contains("sp")
}

/// Loads the state at `x28`, or stores it at `x29`.
fn transfer(load: bool) -> String {
    let (op, base) = if load { ("ldp", "x28") } else { ("stp", "x29") };
    let mut text = String::new();
    for r in (0..32).step_by(2) {
        let at = 256 + 16 * r;
        text += &format!("{op} q{r}, q{}, [{base}, #{at}]\n", r + 1);
    }
    if load {
        text += "ldp x0, x1, [x28, #224]\nmsr nzcv, x0\nmsr fpsr, xzr\n";
    }
    for r in (0..28).step_by(2) {
        text += &format!("{op} x{r}, x{}, [{base}, #{}]\n", r + 1, 8 * r);
    }
    text += &if load {
        "ldr x30, [x28, #240]\n".to_owned()
    } else {
        format!("str x30, [x29, #240]\nmrs x0, nzcv\nmrs x1, fpsr\n{op} x0, x1, [x29, #224]\n")
    };
    text
}

fn program(tests: &[(u32, String)]) -> String {
    let mut text = ".globl _start\n_start:\nadrp x29, output\n".to_owned();
    for (i, (word, _)) in tests.iter().enumerate() {
        text += &format!("adrp x28, input\nadd x28, x28, #{}\n", STATE * (i % 4));
        text += &format!(
            "mov x0, #{}\nadd x28, x28, x0\n",
            STATE * 4 * (i / 4 % (INPUTS / 4))
        );
        text += &transfer(true);
        text += &format!(".inst {word:#010x}\n");
        text += &transfer(false);
        text += &format!("add x29, x29, #{STATE}\n");
    }
    let size = STATE * tests.len();
    text += "mov x0, #1\nadrp x1, output\nldr x2, =";
    text += &format!("{size}\nmov x8, #64\nsvc #0\nmov x8, #93\nmov x0, #0\nsvc #0\n");
    text += ".ltorg\n.data\n.balign 4096\ninput:\n";
    let mut random = Random(0x2700_a35a_1234_5677);
    // Numbers that floating point and saturation find interesting.
    let special: [u64; 12] = [
        0,
        1,
        u64::MAX,
        0x8000_0000_8000_0000,
        0x7fff_ffff_7fff_ffff,
        0x7f80_0000_ff80_0000,
        0x7ff0_0000_0000_0000,
        0x7fc0_0001_ffc0_0002,
        0x3f80_0000_bf80_0000,
        0x3ff0_0000_0000_0000,
        0x4170_0000_c2c8_0000,
        0xc059_0000_0000_0000,
    ];
    for input in 0..INPUTS {
        for word in 0..STATE / 8 {
            let value = match random.next() {
                r if input % 2 == 0 && r % 3 == 0 => special[(r >> 32) as usize % special.len()],
                // Floating-point numbers of moderate size
                r if input % 4 == 1 && word >= 32 => {
                    let double = ((r >> 40) as f64 / 1024.0 - 8192.0).to_bits();
                    let single = ((r >> 44) as f32 / 512.0 - 1024.0).to_bits();
                    if input % 8 == 1 {
                        double
                    } else {
                        u64::from(single) << 32 | u64::from(single ^ (r as u32 & 0x8000_0000))
                    }
                }
                r => r,
            };
            let value = if word == 28 {
                value & 0xf000_0000
            } else {
                value
            };
            text += &format!(".quad {value:#x}\n");
        }
    }
    text + &format!(".bss\n.balign 4096\noutput: .skip {size}\n")
}

fn build(dir: &Path, source: &str) -> PathBuf {
    let (object, elf) = (dir.join("test.o"), dir.join("test.elf"));
    let mut mc = Command::new("llvm-mc");
    mc.args(TARGET).args(["-filetype=obj", "-o"]).arg(&object);
    let (_, errors) = run(&mut mc, source.as_bytes());
    assert!(object.exists(), "llvm-mc: {errors}");
    let mut ld = Command::new("ld.lld");
    let image_base = format!("--image-base={BASE:#x}");
    ld.args(["-static", &image_base, "-o"])
        .arg(&elf)
        .arg(&object);
    let (_, errors) = run(&mut ld, &[]);
    assert!(elf.exists(), "ld.lld: {errors}");
    elf
}

struct Flat {
    ram: Vec<u8>,
    last: u32,
    stop: bool,
}

impl Env for Flat {
    fn ram(&mut self) -> (u64, &mut [u8]) {
        (0, &mut self.ram)
    }
    fn read(&mut self, _: u64, _: Width, _: Context) -> u64 {
        0
    }
    fn write(&mut self, _: u64, _: Width, _: u64, _: Context) {}
    fn fetch(&mut self, _: u64) -> Option<u32> {
        None
    }
    fn interrupts(&mut self, _: Context) -> Interrupts {
        Interrupts::default()
    }
    fn counter(&self) -> u64 {
        0
    }
    fn paused(&self) -> bool {
        self.stop
    }
    fn timer_output(&mut self, _: Timer, _: bool) {}
    fn read_gic(&mut self, _: SysReg, _: Context) -> Option<u64> {
        None
    }
    fn write_gic(&mut self, _: SysReg, _: u64, _: Context) -> Option<()> {
        None
    }
    fn begin(&mut self, pc: u64) {
        let at = pc as usize;
        self.last = u32::from_le_bytes(self.ram[at..at + 4].try_into().unwrap());
        // The system call that prints the output
        self.stop = self.last == 0xd400_0001;
    }
}

/// Runs the program here until it wants to print, and returns its output.
fn interpret(elf: &[u8], tests: &[(u32, String)]) -> Vec<u8> {
    let half = |at: usize| u16::from_le_bytes(elf[at..at + 2].try_into().unwrap());
    let long = |at: usize| u64::from_le_bytes(elf[at..at + 8].try_into().unwrap()) as usize;
    let mut env = Flat {
        ram: vec![0; RAM],
        last: 0,
        stop: false,
    };
    for header in 0..usize::from(half(56)) {
        let at = long(32) + header * usize::from(half(54));
        let (offset, address, size) = (long(at + 8), long(at + 16), long(at + 32));
        if elf[at] == 1 {
            env.ram[address..address + size].copy_from_slice(&elf[offset..offset + size]);
        }
    }
    let mut cpu = Cpu::new(Features {
        model: Model::CortexA35,
        core: 0,
        reset_vector: long(24) as u64,
    });
    let mut budget = 200 * tests.len() as u64 + 1000;
    let exit = cpu.run(&mut env, &mut CodeCache::default(), &mut budget);
    assert!(matches!(exit, Ok(Exit::Paused)), "{exit:?}\n{cpu}");
    let (start, len) = (cpu.x[1] as usize, cpu.x[2] as usize);
    env.ram[start..start + len].to_vec()
}

fn compare(tests: &[(u32, String)], ours: &[u8], theirs: &[u8]) -> Vec<String> {
    let mut failures = Vec::new();
    for (i, (word, text)) in tests.iter().enumerate() {
        let state = |bytes: &[u8]| -> Vec<u64> {
            bytes[STATE * i..STATE * (i + 1)]
                .chunks(8)
                .map(|b| u64::from_le_bytes(b.try_into().unwrap()))
                .collect()
        };
        let (a, b) = (state(ours), state(theirs));
        for (n, (a, b)) in a.into_iter().zip(b).enumerate() {
            // Of FPSR, only QC is modelled.
            let mask = match n {
                29 => 1 << 27,
                31 => 0,
                _ => u64::MAX,
            };
            if (a ^ b) & mask != 0 {
                let register = match n {
                    28 => "nzcv".into(),
                    29 => "fpsr".into(),
                    0..32 => format!("x{n}"),
                    _ => format!("v{}.d[{}]", (n - 32) / 2, n % 2),
                };
                failures.push(format!(
                    "{word:08x} {text} (input {}): {register} is {a:016x}, qemu has {b:016x}",
                    i % INPUTS
                ));
            }
        }
    }
    failures
}

#[test]
fn random_instructions_match_qemu() {
    let tools = ["llvm-mc", "ld.lld", "qemu-aarch64"];
    if let Some(missing) = tools.iter().find(|tool| {
        Command::new(tool)
            .arg("--version")
            .stdout(Stdio::null())
            .status()
            .is_err()
    }) {
        eprintln!("skipped: no {missing}");
        return;
    }
    let mut random = Random(0x9e37_79b9_7f4a_7c15);
    let mut failures = Vec::new();
    for &(class, mask, value) in CLASSES {
        let words: Vec<u32> = (0..TRIES)
            .map(|_| random.next() as u32 & !mask | value)
            .collect();
        let tests: Vec<_> = disassemble(&words)
            .into_iter()
            .filter(|(word, text)| usable(*word, text))
            .collect();
        let (known, unknown): (Vec<_>, Vec<_>) = tests
            .into_iter()
            .partition(|(word, _)| femu_aarch64::is_defined(*word));
        failures.extend(
            unknown
                .iter()
                .map(|(word, text)| format!("{word:08x} {text}: not decoded")),
        );
        let dir = Scratch::new();
        let elf = build(&dir.0, &program(&known));
        let image = std::fs::read(&elf).unwrap();
        let ours = interpret(&image, &known);
        let mut qemu = Command::new("qemu-aarch64");
        qemu.args(["-cpu", "cortex-a35"]).arg(&elf);
        let (theirs, errors) = run(&mut qemu, &[]);
        if theirs.len() != ours.len() {
            failures.push(format!("{class}: qemu stopped: {errors}"));
            continue;
        }
        let differences = compare(&known, &ours, &theirs);
        eprintln!(
            "{class}: {} instructions, {} differences",
            known.len(),
            differences.len()
        );
        failures.extend(differences);
    }
    assert!(
        failures.is_empty(),
        "{} failures:\n{}",
        failures.len(),
        failures.join("\n")
    );
}
