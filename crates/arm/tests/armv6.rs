//! Focused ARMv6 interpreter tests assembled with `llvm-mc` (real toolchain fixtures).

use std::process::Command;

use femu_arm::cp15::{SCTLR_M, SCTLR_XP};
use femu_arm::{Cpu, Env};
use femu_bus::Width;

struct FlatMem {
    ram: Vec<u8>,
    irq: bool,
}

impl FlatMem {
    fn new(size: usize) -> Self {
        Self {
            ram: vec![0; size],
            irq: false,
        }
    }

    fn load(&mut self, addr: u32, bytes: &[u8]) {
        let off = addr as usize;
        self.ram[off..off + bytes.len()].copy_from_slice(bytes);
    }

    fn write_u32(&mut self, addr: u32, val: u32) {
        self.load(addr, &val.to_le_bytes());
    }

    fn read_u32(&self, addr: u32) -> u32 {
        let off = addr as usize;
        u32::from_le_bytes(self.ram[off..off + 4].try_into().unwrap())
    }
}

impl Env for FlatMem {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        let off = addr as usize;
        match width {
            Width::B1 => u32::from(self.ram[off]),
            Width::B2 => u32::from(u16::from_le_bytes([self.ram[off], self.ram[off + 1]])),
            Width::B4 => self.read_u32(addr),
            Width::B8 => self.read_u32(addr),
        }
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        let off = addr as usize;
        match width {
            Width::B1 => self.ram[off] = value as u8,
            Width::B2 => self.ram[off..off + 2].copy_from_slice(&(value as u16).to_le_bytes()),
            Width::B4 | Width::B8 => self.ram[off..off + 4].copy_from_slice(&value.to_le_bytes()),
        }
    }

    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        let off = addr as usize;
        let len = width.bytes() as usize;
        if off + len <= self.ram.len() {
            Some(self.read_phys(addr, width))
        } else {
            None
        }
    }

    fn irq_pending(&mut self) -> bool {
        self.irq
    }
}

fn assemble(triple: &str, asm: &str) -> Vec<u8> {
    let id = std::process::id();
    static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let obj = std::env::temp_dir().join(format!("femu-arm-test-{id}-{n}.o"));
    let bin = std::env::temp_dir().join(format!("femu-arm-test-{id}-{n}.bin"));

    let out = Command::new("llvm-mc")
        .args(["-triple", triple, "-filetype=obj", "-o"])
        .arg(&obj)
        .stdin(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .and_then(|mut child| {
            use std::io::Write;
            child.stdin.as_mut().unwrap().write_all(asm.as_bytes())?;
            child.wait_with_output()
        })
        .expect("llvm-mc must be available");
    assert!(
        out.status.success(),
        "llvm-mc failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );

    let oc = Command::new("llvm-objcopy")
        .args(["-O", "binary"])
        .arg(&obj)
        .arg(&bin)
        .output()
        .expect("llvm-objcopy must be available");
    assert!(
        oc.status.success(),
        "objcopy failed: {}",
        String::from_utf8_lossy(&oc.stderr)
    );
    let bytes = std::fs::read(&bin).unwrap();
    let _ = std::fs::remove_file(&obj);
    let _ = std::fs::remove_file(&bin);
    bytes
}

#[test]
fn armv6_alu_branch_ldm_stm_and_rev() {
    let code = assemble(
        "armv6-none-eabi",
        r#"
        mov sp, #0x400
        mov r0, #10
        mov r1, #0
    loop:
        add r1, r1, r0
        subs r0, r0, #1
        bne loop
        stmfd sp!, {r1, r2}
        mov r1, #0
        ldmfd sp!, {r3, r4}
        rev r5, r3
        ldrex r6, [sp]
        strex r7, r5, [sp]
        "#,
    );
    let mut mem = FlatMem::new(0x1000);
    mem.load(0, &code);
    let mut cpu = Cpu::reset();
    for _ in 0..200 {
        if cpu.r[15] as usize >= code.len() {
            break;
        }
        cpu.step(&mut mem).unwrap();
    }
    assert_eq!(cpu.r[3], 55, "sum 1..=10");
    assert_eq!(cpu.r[5], 55u32.swap_bytes(), "rev");
    assert_eq!(cpu.r[7], 0, "strex succeeded");
    assert_eq!(mem.read_u32(0x400), 55u32.swap_bytes());
}

#[test]
fn armv6_svc_exception_and_return() {
    let main_code = assemble(
        "armv6-none-eabi",
        r#"
        b start
        nop
        b svc_handler
    start:
        mov r0, #7
        svc #0
        add r0, r0, #1
        b done
    svc_handler:
        add r0, r0, #40
        movs pc, lr
    done:
        nop
        "#,
    );
    let mut mem = FlatMem::new(0x1000);
    mem.load(0, &main_code);
    let mut cpu = Cpu::reset();
    for _ in 0..20 {
        cpu.step(&mut mem).unwrap();
    }
    assert_eq!(cpu.r[0], 48);
}

#[test]
fn armv6_mmu_section_translation_and_fault() {
    let code = assemble(
        "armv6-none-eabi",
        r#"
        ldr r1, [r0]
        str r2, [r0]
        str r2, [r3]
        "#,
    );
    let mut mem = FlatMem::new(0x20_0000);
    mem.load(0, &code);
    // Physical page at 0x0010_0000 holds 0xdead_beef
    mem.write_u32(0x0010_0000, 0xdead_beef);

    // L1 table at 0x0001_0000:
    // VA 0x0000_0000 -> PA 0x0000_0000 (1 MiB section, AP=0b11, domain 0)
    mem.write_u32(0x0001_0000, (3 << 10) | 0x2);
    // VA 0xC000_0000 (index 0xc00) -> PA 0x0010_0000 (1 MiB section, AP=0b11, domain 0)
    mem.write_u32(0x0001_0000 + 0xc00 * 4, 0x0010_0000 | (3 << 10) | 0x2);

    let mut cpu = Cpu::reset();
    cpu.cp15.ttbr0 = 0x0001_0000;
    cpu.cp15.dacr = 0x1; // domain 0 = Client
    cpu.cp15.sctlr |= SCTLR_M | SCTLR_XP;
    cpu.r[0] = 0xc000_0000;
    cpu.r[2] = 0x1234_5678;
    cpu.r[3] = 0xd000_0004; // unmapped section

    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[1], 0xdead_beef);
    cpu.step(&mut mem).unwrap();
    assert_eq!(mem.read_u32(0x0010_0000), 0x1234_5678);
    // Write to unmapped section triggers Data Abort with DFSR.WnR (bit 11) and section translation fault (0x5).
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x0000_0010); // Data Abort vector
    assert_eq!(cpu.cp15.dfar, 0xd000_0004);
    assert_eq!(
        cpu.cp15.dfsr & (1 << 11),
        1 << 11,
        "DFSR.WnR must be set on write fault"
    );
    assert_eq!(cpu.cp15.dfsr & 0x0f, 0x05, "section translation fault");
}
