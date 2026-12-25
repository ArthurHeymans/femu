//! The Thumb-2 multiplies of the DSP extension, compared with `qemu-arm`.
//! Needs `llvm-mc`, `ld.lld` and `qemu-arm`, and is skipped without them.

use std::io::Write;
use std::process::{Command, Stdio};

use femu_arm::{Cpu, Env};
use femu_bus::Width;

const THREE: &str =
    "smulbb smulbt smultb smultt smulwb smulwt smuad smuadx smusd smusdx smmul smmulr usad8";
const FOUR: &str = "smlabb smlabt smlatb smlatt smlawb smlawt smlad smladx smlsd smlsdx smmla smmlar smmls smmlsr usada8";
const LONG: &str = "smlalbb smlalbt smlaltb smlaltt smlald smlaldx smlsld smlsldx umaal";
const VALUES: [u32; 9] = [
    0,
    1,
    0xffff_ffff,
    0x8000_8000,
    0x7fff_7fff,
    0x8000_0000,
    0x1234_fedc,
    0xfedc_1234,
    0x0001_8000,
];

fn program() -> (String, Vec<String>) {
    let mut text =
        ".syntax unified\n.thumb\n.globl _start\n.thumb_func\n_start:\nmovw r7, #:lower16:output\nmovt r7, #:upper16:output\n"
            .to_owned();
    let mut names = Vec::new();
    let three = THREE.split(' ').map(|name| format!("{name} r0, r1, r2"));
    let four = FOUR.split(' ').map(|name| format!("{name} r0, r1, r2, r3"));
    let long = LONG.split(' ').map(|name| format!("{name} r0, r3, r1, r2"));
    for instruction in three.chain(four).chain(long) {
        for (i, n) in VALUES.into_iter().enumerate() {
            for m in VALUES {
                let a = VALUES[(i * 5 + 2) % VALUES.len()];
                for (register, value) in [(0, !a), (1, n), (2, m), (3, a)] {
                    text += &format!("movw r{register}, #{}\n", value & 0xffff);
                    text += &format!("movt r{register}, #{}\n", value >> 16);
                }
                // Clears Q, which only the instruction may set.
                text += &format!("mov r4, #0\nmsr apsr_nzcvq, r4\n{instruction}\n");
                text += "mrs r4, apsr\nand r4, r4, #0x8000000\nstmia r7!, {r0, r3, r4}\n";
                names.push(format!("{instruction} with {n:08x}, {m:08x}, {a:08x}"));
            }
        }
    }
    let size = 12 * names.len();
    text += &format!(
        "mov r0, #1\nmovw r1, #:lower16:output\nmovt r1, #:upper16:output\nldr r2, ={size}\nmov r7, #4\nsvc #0\n"
    );
    text +=
        &format!("mov r0, #0\nmov r7, #1\nsvc #0\n.ltorg\n.bss\n.balign 4\noutput: .skip {size}\n");
    (text, names)
}

fn run(command: &mut Command, input: &str) -> (Vec<u8>, String) {
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // The tools read all their input before they write.
    let _ = child.stdin.take().unwrap().write_all(input.as_bytes());
    let output = child.wait_with_output().unwrap();
    (
        output.stdout,
        String::from_utf8_lossy(&output.stderr).into_owned(),
    )
}

struct Flat(Vec<u8>);

impl Env for Flat {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        let at = addr as usize;
        let bytes = &self.0[at..at + width.bytes() as usize];
        bytes
            .iter()
            .rev()
            .fold(0, |value, &b| value << 8 | u32::from(b))
    }
    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        let (at, len) = (addr as usize, width.bytes() as usize);
        self.0[at..at + len].copy_from_slice(&value.to_le_bytes()[..len]);
    }
    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        Some(self.read_phys(addr, width))
    }
}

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
    let mut cpu = Cpu::reset_cortex_a7(0);
    cpu.branch_exchange(word(24) | 1);
    while env.read_phys(cpu.r[15], Width::B2) != 0xdf00 {
        cpu.step(&mut env).unwrap();
    }
    let (start, len) = (cpu.r[1] as usize, cpu.r[2] as usize);
    env.0[start..start + len].to_vec()
}

#[test]
fn dsp_multiplies_match_qemu() {
    let tools = ["llvm-mc", "ld.lld", "qemu-arm"];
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
    let dir = std::env::temp_dir().join(format!("femu-arm-dsp-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (object, elf) = (dir.join("test.o"), dir.join("test.elf"));
    let (source, names) = program();
    let mut mc = Command::new("llvm-mc");
    mc.args(["-triple=thumbv7em-linux-gnueabihf", "-filetype=obj", "-o"])
        .arg(&object);
    let (_, errors) = run(&mut mc, &source);
    assert!(object.exists(), "llvm-mc: {errors}");
    let mut ld = Command::new("ld.lld");
    ld.args(["-static", "--image-base=0x400000", "-o"])
        .arg(&elf)
        .arg(&object);
    let (_, errors) = run(&mut ld, "");
    assert!(elf.exists(), "ld.lld: {errors}");
    let ours = interpret(&std::fs::read(&elf).unwrap());
    let mut qemu = Command::new("qemu-arm");
    let (theirs, errors) = run(qemu.args(["-cpu", "max"]).arg(&elf), "");
    std::fs::remove_dir_all(&dir).unwrap();
    assert_eq!(ours.len(), theirs.len(), "qemu stopped: {errors}");
    let failures: Vec<String> = names
        .iter()
        .zip(ours.chunks(12).zip(theirs.chunks(12)))
        .filter(|(_, (ours, theirs))| ours != theirs)
        .map(|(name, (ours, theirs))| format!("{name}: {ours:02x?}, qemu has {theirs:02x?}"))
        .collect();
    eprintln!("{} cases compared", names.len());
    assert!(
        failures.is_empty(),
        "{} failures:\n{}",
        failures.len(),
        failures[..failures.len().min(30)].join("\n")
    );
}
