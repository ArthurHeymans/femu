//! What the Cortex-M4 does with instructions that fail. Needs `llvm-mc` and
//! `ld.lld`, and is skipped without them.

use std::io::Write;
use std::process::{Command, Stdio};

use femu_arm::{CortexM, Env};
use femu_bus::Width;

/// Counts faults in r4 and returns past the instruction, which has 4 bytes.
/// Ends in a fault that its own handler repeats.
const PROGRAM: &str = "
.syntax unified
.thumb
.word 0x1000, start, 0, hard_fault
.thumb_func
start:
    movs r4, #0
    vadd.f32 s0, s1, s2
    ldr r0, =0xe000ed88
    mov r1, #0xf00000
    str r1, [r0]
    vadd.f32 s0, s1, s2
    vmov d0, r1, r1
    movs r5, #1
    vadd.f64 d0, d1, d2
    vcvt.f64.f32 d0, s0
    vadd.i32 q0, q1, q2
    mrc p15, 0, r0, c0, c0, 0
    cps.w #0x13
    mrs r0, spsr
    msr spsr_f, r0
    subs pc, lr, #4
    blx #8
    udf.w #0
    movs r5, #2
    udf.w #0
.thumb_func
hard_fault:
    adds r4, #1
    cmp r5, #2
    beq broken
    ldr r0, [sp, #24]
    adds r0, #4
    str r0, [sp, #24]
    bx lr
broken:
    udf.w #0
.ltorg
";

struct Memory(Vec<u8>);

impl Env for Memory {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        self.fetch_phys(addr, width).unwrap_or(0)
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        let (at, len) = (addr as usize, width.bytes() as usize);
        self.0[at..at + len].copy_from_slice(&value.to_le_bytes()[..len]);
    }

    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        let bytes = self.0.get(addr as usize..)?.get(..width.bytes() as usize)?;
        let value = bytes.iter().rev();
        Some(value.fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }
}

/// The program as it is in memory, or `None` without the tools.
fn assemble() -> Option<Vec<u8>> {
    let dir = std::env::temp_dir().join(format!("femu-arm-faults-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (object, binary) = (dir.join("test.o"), dir.join("test.bin"));
    let mut child = Command::new("llvm-mc")
        .args(["-triple=thumbv7a-none-eabihf", "-mattr=+neon,+vfp4"])
        .args(["-filetype=obj", "-o"])
        .arg(&object)
        .stdin(Stdio::piped())
        .spawn()
        .ok()?;
    let source = PROGRAM.as_bytes();
    child.stdin.take().unwrap().write_all(source).unwrap();
    assert!(child.wait().unwrap().success());
    let linked = Command::new("ld.lld")
        .args([
            "--image-base=0",
            "-Ttext=0",
            "--oformat=binary",
            "--entry=0",
            "-o",
        ])
        .arg(&binary)
        .arg(&object)
        .status()
        .ok()?;
    assert!(linked.success());
    let program = std::fs::read(&binary).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
    Some(program)
}

#[test]
fn faults_reach_their_handler_and_a_second_one_locks_up() {
    let Some(mut memory) = assemble().map(Memory) else {
        eprintln!("skipped: no llvm-mc or ld.lld");
        return;
    };
    memory.0.resize(0x1000, 0);
    let mut cpu = CortexM::reset(&mut memory, 1);
    for _ in 0..200 {
        cpu.step(&mut memory).unwrap();
    }
    let reports = cpu.take_reports();
    // The FPU while it is off, ten instructions that a Cortex-M4 lacks, and
    // the last one with its handler.
    assert_eq!(cpu.cpu.r[4], 12, "{reports:#?}");
    assert_eq!(reports.len(), 13, "{reports:#?}");
    assert!(cpu.sleeping(), "{reports:#?}");
}
