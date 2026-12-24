//! Runs random RV32IMC instructions here and in `qemu-riscv32` and compares
//! the registers afterwards. Needs `llvm-mc`, `ld.lld` and `qemu-riscv32`,
//! and is skipped without them.

use std::io::Write;
use std::process::{Command, Stdio};

use femu_bus::Width;
use femu_riscv::{Cpu, Env};

/// Encoding classes: the bits that are fixed, their values, and whether the
/// instruction is a compressed one.
const CLASSES: &[(&str, u32, u32, bool)] = &[
    ("op", 0xbe00_007f, 0x0000_0033, false),
    ("multiply and divide", 0xfe00_007f, 0x0200_0033, false),
    ("op-imm", 0x0000_007f, 0x0000_0013, false),
    ("lui", 0x0000_007f, 0x0000_0037, false),
    ("c.addi4spn", 0xe003, 0x0000, true),
    ("c.addi", 0xe003, 0x0001, true),
    ("c.li", 0xe003, 0x4001, true),
    ("c.lui, c.addi16sp", 0xe003, 0x6001, true),
    ("c arithmetic", 0xe003, 0x8001, true),
    ("c.slli", 0xf003, 0x0002, true),
    ("c.mv, c.add", 0xe003, 0x8002, true),
];
const TRIES: usize = 500;
/// `x30` points at the inputs and `x31` at the outputs.
const RESERVED: [u32; 2] = [30, 31];
const REGISTERS: usize = 32;
const INPUTS: usize = 16;
const BASE: u32 = 0x40_0000;

struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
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

/// The instructions of `words` that LLVM knows and that neither jump nor touch
/// the registers of the harness.
fn usable(words: &[u32], compressed: bool) -> Vec<u32> {
    let len = if compressed { 2 } else { 4 };
    let line = |word: &u32| {
        let bytes = word.to_le_bytes();
        let hex = bytes[..len].iter().map(|byte| format!("{byte:#04x}"));
        hex.collect::<Vec<_>>().join(" ") + "\n"
    };
    let input: String = words.iter().map(line).collect();
    let mut mc = Command::new("llvm-mc");
    mc.args(["--disassemble", "-triple=riscv32", "-mattr=+m,+c"]);
    mc.args(["-M", "no-aliases", "-M", "numeric"]);
    let (text, errors) = run(&mut mc, input.as_bytes());
    // Diagnostics name the line of each word that is not an instruction.
    let invalid: Vec<usize> = errors
        .lines()
        .filter(|line| line.contains("invalid instruction encoding"))
        .filter_map(|line| line.split(':').nth(1)?.parse().ok())
        .collect();
    let valid = (1..).zip(words).filter(|(n, _)| !invalid.contains(n));
    let text = String::from_utf8(text).unwrap();
    let lines: Vec<_> = text
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('.'))
        .collect();
    assert_eq!(lines.len(), words.len() - invalid.len());
    let harmless = |line: &str| {
        !line.split([' ', '\t', ',', '(', ')']).any(|name| {
            RESERVED.iter().any(|r| name == format!("x{r}"))
                || matches!(name, "c.jr" | "c.jalr" | "c.ebreak")
        })
    };
    valid
        .zip(lines)
        .filter(|(_, line)| harmless(line))
        .map(|((_, &word), _)| word)
        .collect()
}

fn program(tests: &[(u32, bool)]) -> String {
    let mut text = ".globl _start\n_start:\nla x31, output\n".to_owned();
    for (i, (word, compressed)) in tests.iter().enumerate() {
        text += &format!("la x30, input + {}\n", 4 * REGISTERS * (i % INPUTS));
        for r in 1..30 {
            text += &format!("lw x{r}, {}(x30)\n", 4 * r);
        }
        text += &if *compressed {
            format!(".half {word:#x}\n")
        } else {
            format!(".word {word:#x}\n")
        };
        for r in 1..30 {
            text += &format!("sw x{r}, {}(x31)\n", 4 * r);
        }
        text += &format!("addi x31, x31, {}\n", 4 * REGISTERS);
    }
    let size = 4 * REGISTERS * tests.len();
    text += &format!("li a0, 1\nla a1, output\nli a2, {size}\nli a7, 64\necall\n");
    text += "li a0, 0\nli a7, 93\necall\n.data\n.balign 4\ninput:\n";
    let mut random = Random(0x2700_1be7_1234_5677);
    let special = [
        0,
        1,
        u32::MAX,
        0x8000_0000,
        0x7fff_ffff,
        31,
        32,
        0xffff_8000,
    ];
    for _ in 0..INPUTS * REGISTERS {
        let value = match random.next() {
            r if r % 3 == 0 => special[(r >> 32) as usize % special.len()],
            r => r as u32,
        };
        text += &format!(".word {value:#x}\n");
    }
    text + &format!(".bss\n.balign 4\noutput: .skip {size}\n")
}

struct Flat(Vec<u8>);

impl Env for Flat {
    fn read(&mut self, addr: u32, width: Width) -> u32 {
        let at = addr as usize;
        let bytes = &self.0[at..at + width.bytes() as usize];
        bytes
            .iter()
            .rev()
            .fold(0, |value, &b| value << 8 | u32::from(b))
    }
    fn write(&mut self, addr: u32, width: Width, value: u32) {
        let (at, len) = (addr as usize, width.bytes() as usize);
        self.0[at..at + len].copy_from_slice(&value.to_le_bytes()[..len]);
    }
    fn fetch(&mut self, addr: u32) -> Option<u16> {
        let at = addr as usize;
        Some(u16::from_le_bytes(self.0.get(at..at + 2)?.try_into().ok()?))
    }
    fn interrupts(&mut self) -> u32 {
        0
    }
}

/// Runs the program until its first system call and returns the output.
fn interpret(elf: &[u8]) -> Vec<u8> {
    let half = |at: usize| u16::from_le_bytes(elf[at..at + 2].try_into().unwrap());
    let word = |at: usize| u32::from_le_bytes(elf[at..at + 4].try_into().unwrap());
    let mut env = Flat(vec![0; 16 << 20]);
    for header in 0..usize::from(half(44)) {
        let at = word(28) as usize + header * usize::from(half(42));
        let [offset, address, size] = [4, 8, 16].map(|field| word(at + field) as usize);
        if word(at) == 1 {
            env.0[address..address + size].copy_from_slice(&elf[offset..offset + size]);
        }
    }
    let mut cpu = Cpu::new(word(24));
    while env.read(cpu.pc, Width::B4) != 0x0000_0073 {
        let before = cpu.pc;
        cpu.step(&mut env).unwrap();
        assert_eq!(cpu.csrs.mcause, 0, "exception at {before:08x}\n{cpu}");
    }
    let (start, len) = (cpu.x[11] as usize, cpu.x[12] as usize);
    env.0[start..start + len].to_vec()
}

#[test]
fn random_instructions_match_qemu() {
    let tools = ["llvm-mc", "ld.lld", "qemu-riscv32"];
    let missing = tools.iter().find(|tool| {
        let mut command = Command::new(tool);
        command
            .arg("--version")
            .stdout(Stdio::null())
            .status()
            .is_err()
    });
    if let Some(missing) = missing {
        eprintln!("skipped: no {missing}");
        return;
    }
    let dir = std::env::temp_dir().join(format!("femu-riscv-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut random = Random(0x9e37_79b9_7f4a_7c15);
    let mut tests = Vec::new();
    for &(class, mask, value, compressed) in CLASSES {
        let words = (0..TRIES).map(|_| random.next() as u32 & !mask | value);
        let words = words.map(|word| if compressed { word & 0xffff } else { word });
        let words = usable(&words.collect::<Vec<_>>(), compressed);
        assert!(words.len() > 20, "{class}: too few instructions");
        tests.extend(words.into_iter().map(|word| (word, compressed)));
    }
    let (object, elf) = (dir.join("test.o"), dir.join("test.elf"));
    let mut mc = Command::new("llvm-mc");
    mc.args(["-triple=riscv32", "-mattr=+m,+c", "-filetype=obj", "-o"])
        .arg(&object);
    let (_, errors) = run(&mut mc, program(&tests).as_bytes());
    assert!(object.exists(), "llvm-mc: {errors}");
    let mut ld = Command::new("ld.lld");
    ld.args([
        "-static",
        "--no-relax",
        &format!("--image-base={BASE:#x}"),
        "-o",
    ]);
    let (_, errors) = run(ld.arg(&elf).arg(&object), &[]);
    assert!(elf.exists(), "ld.lld: {errors}");
    let ours = interpret(&std::fs::read(&elf).unwrap());
    let (theirs, errors) = run(Command::new("qemu-riscv32").arg(&elf), &[]);
    std::fs::remove_dir_all(&dir).unwrap();
    assert_eq!(ours.len(), theirs.len(), "qemu stopped: {errors}");

    let state = 4 * REGISTERS;
    let failures: Vec<String> = tests
        .iter()
        .zip(ours.chunks(state).zip(theirs.chunks(state)))
        .filter(|(_, (ours, theirs))| ours != theirs)
        .map(|((word, _), (ours, theirs))| {
            let differs = (0..REGISTERS).find(|r| ours[4 * r..][..4] != theirs[4 * r..][..4]);
            let r = differs.unwrap_or(0);
            format!(
                "{word:08x}: x{r} is {:02x?}, qemu has {:02x?}",
                &ours[4 * r..][..4],
                &theirs[4 * r..][..4]
            )
        })
        .collect();
    eprintln!("{} instructions compared", tests.len());
    assert!(
        failures.is_empty(),
        "{} failures:\n{}",
        failures.len(),
        failures.join("\n")
    );
}
