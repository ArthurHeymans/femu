//! Runs random RV32IMC and RV64IMAC instructions here and in QEMU and compares
//! the registers afterwards. Needs `llvm-mc`, `ld.lld` and the user mode
//! emulators of QEMU, and is skipped without them.

use std::io::Write;
use std::process::{Command, Stdio};

use femu_bus::Width;
use femu_riscv::{Cpu, Env, c906};

/// An encoding class: the bits that are fixed, their values, and whether the
/// instruction is a compressed one.
type Class = (&'static str, u32, u32, bool);

/// A processor to compare.
struct Target {
    qemu: &'static str,
    triple: &'static str,
    attributes: &'static str,
    /// Bytes of a register, and the instructions and directive for one.
    word: usize,
    load: &'static str,
    store: &'static str,
    directive: &'static str,
    classes: &'static [Class],
    interpret: fn(&Image) -> Vec<u8>,
}

const RV32: Target = Target {
    qemu: "qemu-riscv32",
    triple: "-triple=riscv32",
    attributes: "-mattr=+m,+c",
    word: 4,
    load: "lw",
    store: "sw",
    directive: ".word",
    classes: &[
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
    ],
    interpret: interpret_ibex,
};

const RV64: Target = Target {
    qemu: "qemu-riscv64",
    triple: "-triple=riscv64",
    attributes: "-mattr=+m,+a,+c",
    word: 8,
    load: "ld",
    store: "sd",
    directive: ".dword",
    classes: &[
        ("op", 0xbe00_007f, 0x0000_0033, false),
        ("multiply and divide", 0xfe00_007f, 0x0200_0033, false),
        ("op-imm", 0x0000_007f, 0x0000_0013, false),
        ("shift by immediate", 0xbc00_307f, 0x0000_1013, false),
        ("op-32", 0xbe00_007f, 0x0000_003b, false),
        ("multiply and divide 32", 0xfe00_007f, 0x0200_003b, false),
        ("op-imm-32", 0x0000_707f, 0x0000_001b, false),
        ("shift 32 by immediate", 0xbe00_307f, 0x0000_101b, false),
        ("lui", 0x0000_007f, 0x0000_0037, false),
        // On the memory that x31 points to, which the harness stores over.
        ("amo.w", 0x000f_f07f, 0x000f_a02f, false),
        ("amo.d", 0x000f_f07f, 0x000f_b02f, false),
        ("c.addi4spn", 0xe003, 0x0000, true),
        ("c.addi", 0xe003, 0x0001, true),
        ("c.addiw", 0xe003, 0x2001, true),
        ("c.li", 0xe003, 0x4001, true),
        ("c.lui, c.addi16sp", 0xe003, 0x6001, true),
        ("c arithmetic", 0xe003, 0x8001, true),
        ("c.slli", 0xe003, 0x0002, true),
        ("c.mv, c.add", 0xe003, 0x8002, true),
    ],
    interpret: interpret_c906,
};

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
fn usable(target: &Target, words: &[u32], compressed: bool) -> Vec<u32> {
    let len = if compressed { 2 } else { 4 };
    let line = |word: &u32| {
        let bytes = word.to_le_bytes();
        let hex = bytes[..len].iter().map(|byte| format!("{byte:#04x}"));
        hex.collect::<Vec<_>>().join(" ") + "\n"
    };
    let input: String = words.iter().map(line).collect();
    let mut mc = Command::new("llvm-mc");
    mc.args(["--disassemble", target.triple, target.attributes]);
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
        // The base of an atomic operation stays, and without a reservation a
        // conditional store may fail for other reasons.
        let line = line.strip_suffix("(x31)").unwrap_or(line);
        !line.starts_with("sc.")
            && !line.split([' ', '\t', ',', '(', ')']).any(|name| {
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

fn program(target: &Target, tests: &[(u32, bool)]) -> String {
    let (word, load, store) = (target.word, target.load, target.store);
    let mut text = ".globl _start\n_start:\nla x31, output\n".to_owned();
    for (i, (insn, compressed)) in tests.iter().enumerate() {
        text += &format!("la x30, input + {}\n", word * REGISTERS * (i % INPUTS));
        for r in 1..30 {
            text += &format!("{load} x{r}, {}(x30)\n", word * r);
        }
        text += &if *compressed {
            format!(".half {insn:#x}\n")
        } else {
            format!(".word {insn:#x}\n")
        };
        for r in 1..30 {
            text += &format!("{store} x{r}, {}(x31)\n", word * r);
        }
        text += &format!("addi x31, x31, {}\n", word * REGISTERS);
    }
    let size = word * REGISTERS * tests.len();
    text += &format!("li a0, 1\nla a1, output\nli a2, {size}\nli a7, 64\necall\n");
    text += "li a0, 0\nli a7, 93\necall\n.data\n.balign 8\ninput:\n";
    let mut random = Random(0x2700_1be7_1234_5677);
    let special = [
        0,
        1,
        u64::MAX,
        0x8000_0000,
        0xffff_ffff_8000_0000,
        0x8000_0000_0000_0000,
        0x7fff_ffff_ffff_ffff,
        0x7fff_ffff,
        31,
        32,
        0xffff_8000,
    ];
    for _ in 0..INPUTS * REGISTERS {
        let value = match random.next() {
            r if r % 3 == 0 => special[(r >> 32) as usize % special.len()],
            r => r,
        };
        let value = value & u64::MAX >> (64 - 8 * word);
        text += &format!("{} {value:#x}\n", target.directive);
    }
    text + &format!(".bss\n.balign 8\noutput: .skip {size}\n")
}

/// A linked program in memory from address zero.
struct Image {
    memory: Vec<u8>,
    entry: u64,
}

fn number(bytes: &[u8]) -> u64 {
    let low = bytes.iter().rev();
    low.fold(0, |value, &byte| value << 8 | u64::from(byte))
}

impl Image {
    /// Loads an ELF file with registers of `word` bytes.
    fn load(elf: &[u8], word: usize) -> Self {
        let field = |at: usize, len: usize| number(&elf[at..at + len]);
        let wide = word == 8;
        // Where the program headers are, and the fields in each.
        let (table, sizes) = if wide { (32, 54) } else { (28, 42) };
        let fields = if wide { [8, 16, 32] } else { [4, 8, 16] };
        let mut memory = vec![0; 16 << 20];
        for header in 0..field(sizes + 2, 2) {
            let at = (field(table, word) + header * field(sizes, 2)) as usize;
            let [offset, address, size] = fields.map(|from| field(at + from, word) as usize);
            if field(at, 4) == 1 {
                memory[address..address + size].copy_from_slice(&elf[offset..offset + size]);
            }
        }
        Self {
            memory,
            entry: field(24, word),
        }
    }
}

struct Flat(Vec<u8>);

impl Flat {
    fn get(&self, addr: u64, len: usize) -> u64 {
        number(&self.0[addr as usize..][..len])
    }

    fn output(&self, start: u64, len: u64) -> Vec<u8> {
        self.0[start as usize..][..len as usize].to_vec()
    }
}

const ECALL: u64 = 0x0000_0073;

impl Env for Flat {
    fn read(&mut self, addr: u32, width: Width) -> u32 {
        self.get(addr.into(), width.bytes() as usize) as u32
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

/// All of it is main memory for the C906.
impl c906::Env for Flat {
    fn ram(&mut self) -> (u64, &mut [u8]) {
        (0, &mut self.0)
    }
    fn read(&mut self, addr: u64, _width: Width, _privilege: c906::Privilege) -> u64 {
        panic!("read at {addr:x}")
    }
    fn write(&mut self, addr: u64, _width: Width, _value: u64, _privilege: c906::Privilege) {
        panic!("write at {addr:x}")
    }
    fn fetch(&mut self, _addr: u64) -> Option<u16> {
        None
    }
    fn read_table(&mut self, _addr: u64) -> Option<u64> {
        None
    }
    fn interrupts(&mut self) -> u64 {
        0
    }
    fn time(&self) -> u64 {
        0
    }
}

/// Runs the program until its first system call and returns the output.
fn interpret_ibex(image: &Image) -> Vec<u8> {
    let mut env = Flat(image.memory.clone());
    let mut cpu = Cpu::new(image.entry as u32);
    while env.get(cpu.pc.into(), 4) != ECALL {
        let before = cpu.pc;
        cpu.step(&mut env).unwrap();
        assert_eq!(cpu.csrs.mcause, 0, "exception at {before:08x}\n{cpu}");
    }
    env.output(cpu.x[11].into(), cpu.x[12].into())
}

fn interpret_c906(image: &Image) -> Vec<u8> {
    let mut env = Flat(image.memory.clone());
    let mut cpu = c906::Cpu::new(image.entry, 0);
    while env.get(cpu.pc, 4) != ECALL {
        let before = cpu.pc;
        cpu.run(&mut env, 1).unwrap();
        // The vector of exceptions is at zero.
        assert_ne!(cpu.pc, 0, "exception at {before:08x}\n{cpu}");
    }
    env.output(cpu.x[11], cpu.x[12])
}

#[test]
fn random_rv32_instructions_match_qemu() {
    compare(&RV32);
}

#[test]
fn random_rv64_instructions_match_qemu() {
    compare(&RV64);
}

fn compare(target: &Target) {
    let tools = ["llvm-mc", "ld.lld", target.qemu];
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
    let dir = std::env::temp_dir().join(format!("femu-{}-{}", target.qemu, std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut random = Random(0x9e37_79b9_7f4a_7c15);
    let mut tests = Vec::new();
    for &(class, mask, value, compressed) in target.classes {
        let words = (0..TRIES).map(|_| random.next() as u32 & !mask | value);
        let words = words.map(|word| if compressed { word & 0xffff } else { word });
        let words = usable(target, &words.collect::<Vec<_>>(), compressed);
        assert!(words.len() > 20, "{class}: too few instructions");
        tests.extend(words.into_iter().map(|word| (word, compressed)));
    }
    let (object, elf) = (dir.join("test.o"), dir.join("test.elf"));
    let mut mc = Command::new("llvm-mc");
    mc.args([target.triple, target.attributes, "-filetype=obj", "-o"])
        .arg(&object);
    let (_, errors) = run(&mut mc, program(target, &tests).as_bytes());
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
    let ours = (target.interpret)(&Image::load(&std::fs::read(&elf).unwrap(), target.word));
    let (theirs, errors) = run(Command::new(target.qemu).arg(&elf), &[]);
    std::fs::remove_dir_all(&dir).unwrap();
    assert_eq!(ours.len(), theirs.len(), "qemu stopped: {errors}");

    let word = target.word;
    let state = word * REGISTERS;
    let failures: Vec<String> = tests
        .iter()
        .zip(ours.chunks(state).zip(theirs.chunks(state)))
        .filter(|(_, (ours, theirs))| ours != theirs)
        .map(|((insn, _), (ours, theirs))| {
            let differs =
                (0..REGISTERS).find(|r| ours[word * r..][..word] != theirs[word * r..][..word]);
            let r = differs.unwrap_or(0);
            format!(
                "{insn:08x}: x{r} is {:02x?}, qemu has {:02x?}",
                &ours[word * r..][..word],
                &theirs[word * r..][..word]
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
