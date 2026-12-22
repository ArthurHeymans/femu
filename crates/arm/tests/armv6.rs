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
            Width::B8 => unreachable!("ARMv6 Env::read_phys is 32-bit"),
        }
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        let off = addr as usize;
        match width {
            Width::B1 => self.ram[off] = value as u8,
            Width::B2 => self.ram[off..off + 2].copy_from_slice(&(value as u16).to_le_bytes()),
            Width::B4 => self.ram[off..off + 4].copy_from_slice(&value.to_le_bytes()),
            Width::B8 => unreachable!("ARMv6 Env::write_phys is 32-bit"),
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

struct TempFile(std::path::PathBuf);

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn assemble(triple: &str, asm: &str) -> Vec<u8> {
    let id = std::process::id();
    static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let obj = TempFile(std::env::temp_dir().join(format!("femu-arm-test-{id}-{n}.o")));
    let bin = TempFile(std::env::temp_dir().join(format!("femu-arm-test-{id}-{n}.bin")));

    let out = Command::new("llvm-mc")
        .args(["-triple", triple, "-filetype=obj", "-o"])
        .arg(&obj.0)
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
        .arg(&obj.0)
        .arg(&bin.0)
        .output()
        .expect("llvm-objcopy must be available");
    assert!(
        oc.status.success(),
        "objcopy failed: {}",
        String::from_utf8_lossy(&oc.stderr)
    );
    std::fs::read(&bin.0).unwrap()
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

#[test]
fn armv6_mmu_ttbcr_subpage_supersection_and_ifsr() {
    let code = assemble(
        "armv6-none-eabi",
        r#"
        ldr r1, [r0]
        ldr r2, [r3]
        ldr r4, [r5]
        "#,
    );
    let mut mem = FlatMem::new(0x20_0000);
    mem.load(0, &code);
    mem.write_u32(0x0010_0000, 0x1122_3344);
    mem.write_u32(0x0010_0400, 0x5566_7788);

    // TTBCR.N = 1 -> TTBR0 base is 8 KiB-aligned (0x0001_2000).
    let l1_base = 0x0001_2000;
    let l2_base = 0x0002_0000;
    // VA 0x0000_0000 -> identity section (domain 0, AP=0b11).
    mem.write_u32(l1_base, (3 << 10) | 0x2);
    // VA 0x0010_0000 -> coarse page table at l2_base (domain 0).
    mem.write_u32(l1_base + 4, l2_base | 0x1);
    // Small page (XP=0): subpage 0 AP=0b11 (RW), subpage 1 AP=0b00 (no access).
    mem.write_u32(l2_base, 0x0010_0000 | (0b11 << 4) | 0x2);
    // Supersection at VA 0x0100_0000 with bits [8:5] = 0b1010 (domain 10, unconfigured in DACR);
    // on ARMv6 supersections domain is implicitly 0 so this must succeed.
    mem.write_u32(
        l1_base + 0x10 * 4,
        (1 << 18) | (3 << 10) | (0b1010 << 5) | 0x2,
    );
    // Section at VA 0x0200_0000 in domain 10 (no-access in DACR) for IFSR domain-bit check.
    mem.write_u32(l1_base + 0x20 * 4, (3 << 10) | (10 << 5) | 0x2);

    let mut cpu = Cpu::reset();
    cpu.cp15.ttbr0 = l1_base;
    cpu.cp15.ttbcr = 1;
    cpu.cp15.dacr = 0x1; // only domain 0 = Client; all other domains fault
    cpu.cp15.sctlr |= SCTLR_M; // XP = 0
    cpu.r[0] = 0x0010_0000; // subpage 0 (allowed)
    cpu.r[3] = 0x0010_0400; // subpage 1 (permission fault; must not alias subpage 0 in TLB)
    cpu.r[5] = 0x0100_0000; // supersection (domain implicitly 0)

    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[1], 0x1122_3344);

    // Subpage 1 must take a permission fault (not hit subpage 0 in TLB).
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x0000_0010);
    assert_eq!(cpu.cp15.dfsr & 0x0f, 0x0f, "page permission fault");

    // Supersection read must not domain-fault on bits [8:5].
    const CPSR_F: u32 = 1 << 6;
    const CPSR_I: u32 = 1 << 7;
    cpu.write_cpsr(femu_arm::Mode::Svc as u32 | CPSR_I | CPSR_F);
    cpu.r[15] = 8;
    cpu.step(&mut mem).unwrap();
    assert_ne!(cpu.r[15], 0x0000_0010, "supersection must use domain 0");

    // Fetch from a domain-10 section raises a section domain fault (0x09)
    // and IFSR domain bits [7:4] must remain zero.
    cpu.r[15] = 0x0200_0000;
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x0000_000c);
    assert_eq!(cpu.cp15.ifsr & 0x0f, 0x09, "section domain fault");
    assert_eq!(cpu.cp15.ifsr & 0xf0, 0, "IFSR domain bits must be zero");
}

#[test]
fn armv6_smc_ssat_and_umaal() {
    let code = assemble(
        "armv6kz-none-eabi",
        r#"
        ssat r1, #8, r0, lsl #24
        bkpt #0
        smc #0
        .inst 0xe0521390
        "#,
    );
    let mut mem = FlatMem::new(0x1000);
    mem.load(0, &code);

    let mut cpu = Cpu::reset();
    // Shift is 32-bit: 0x100 << 24 wraps to 0 before saturation (verified on QEMU arm1176).
    cpu.r[0] = 0x100;
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[1], 0);
    const CPSR_Q: u32 = 1 << 27;
    const CPSR_F: u32 = 1 << 6;
    const CPSR_I: u32 = 1 << 7;
    assert_eq!(cpu.cpsr & CPSR_Q, 0);

    // BKPT -> PrefetchAbort (0x0c).
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x0c);

    // Privileged SMC -> Trap::Unimplemented (Monitor mode not modelled).
    cpu.write_cpsr(femu_arm::Mode::Svc as u32 | CPSR_I | CPSR_F);
    cpu.r[15] = 8;
    assert!(matches!(
        cpu.step(&mut mem),
        Err(femu_arm::Trap::Unimplemented(_))
    ));

    // User-mode SMC -> Undef (0x04).
    cpu.write_cpsr(femu_arm::Mode::User as u32 | CPSR_I | CPSR_F);
    cpu.r[15] = 8;
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x04);

    // UMAAL S=1 -> Undef (0x04).
    cpu.write_cpsr(femu_arm::Mode::Svc as u32 | CPSR_I | CPSR_F);
    cpu.r[15] = 12;
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x04);
}

#[test]
fn thumb_ldmia_and_pop_abort_leave_regs_intact() {
    const CPSR_T: u32 = 1 << 5;
    const CPSR_F: u32 = 1 << 6;
    const CPSR_I: u32 = 1 << 7;
    let code = assemble(
        "armv6-none-eabi",
        r#"
        .thumb
        ldmia r0!, {r1, r2}
        pop {r3, r4}
        "#,
    );
    let mut mem = FlatMem::new(0x20_0000);
    mem.load(0x100, &code);
    // Identity-map 0x0..0x000f_ffff, leave 0x0010_0000 unmapped so the 2nd word faults!
    let l1_base = 0x0001_0000;
    mem.write_u32(l1_base, (3 << 10) | 0x2);
    mem.write_u32(0x000f_fffc, 0xaaaa_bbbb);

    let mut cpu = Cpu::reset();
    cpu.cp15.ttbr0 = l1_base;
    cpu.cp15.dacr = 0x1;
    cpu.cp15.sctlr |= SCTLR_M | SCTLR_XP;
    cpu.write_cpsr(femu_arm::Mode::Svc as u32 | CPSR_T | CPSR_I | CPSR_F);
    cpu.r[15] = 0x100;
    cpu.r[0] = 0x000f_fffc;
    cpu.r[1] = 0x1111_1111;
    cpu.r[2] = 0x2222_2222;
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x10, "second word must data-abort");
    assert_eq!(cpu.r[0], 0x000f_fffc, "base reg unchanged on abort");
    assert_eq!(cpu.r[1], 0x1111_1111, "r1 must not be clobbered on abort");

    // Same for POP
    cpu.write_cpsr(femu_arm::Mode::Svc as u32 | CPSR_T | CPSR_I | CPSR_F);
    cpu.r[15] = 0x102;
    cpu.r[13] = 0x000f_fffc;
    cpu.r[3] = 0x3333_3333;
    cpu.r[4] = 0x4444_4444;
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[15], 0x10, "POP second word must data-abort");
    // Switch back to Svc mode to inspect the Svc-banked SP.
    cpu.write_cpsr(femu_arm::Mode::Svc as u32 | CPSR_I | CPSR_F);
    assert_eq!(cpu.r[13], 0x000f_fffc, "SP unchanged on abort");
    assert_eq!(cpu.r[3], 0x3333_3333, "r3 must not be clobbered on abort");
}

/// The first word is mapped and the second is not. The aborted instruction
/// must leave its registers alone, but a completed store stays written.
#[test]
fn second_word_abort_keeps_registers_and_the_first_store() {
    const CPSR_F: u32 = 1 << 6;
    const CPSR_I: u32 = 1 << 7;
    const LAST_WORD: u32 = 0x000f_fffc;
    let code = assemble(
        "armv6k-none-eabi",
        r#"
        ldrd r2, r3, [r0], #8
        strd r2, r3, [r0], #8
        ldmia r0!, {r2, r3}
        stmia r0!, {r2, r3}
        ldrexd r2, r3, [r0]
        strexd r4, r2, r3, [r0]
        "#,
    );
    for (index, is_store) in [false, true, false, true, false, true]
        .into_iter()
        .enumerate()
    {
        let mut mem = FlatMem::new(0x20_0000);
        mem.load(0x100, &code);
        // Identity-map the first megabyte only.
        mem.write_u32(0x0001_0000, (3 << 10) | 0x2);
        mem.write_u32(LAST_WORD, 0xaaaa_bbbb);

        let mut cpu = Cpu::reset();
        cpu.cp15.ttbr0 = 0x0001_0000;
        cpu.cp15.dacr = 0x1;
        cpu.cp15.sctlr |= SCTLR_M | SCTLR_XP;
        cpu.write_cpsr(femu_arm::Mode::Svc as u32 | CPSR_I | CPSR_F);
        cpu.r[15] = 0x100 + 4 * index as u32;
        cpu.r[0] = LAST_WORD;
        cpu.r[2..5].copy_from_slice(&[0x2222_2222, 0x3333_3333, 0x4444_4444]);
        // Let the store-exclusive reach memory.
        cpu.exclusive_addr = Some(LAST_WORD);
        cpu.step(&mut mem).unwrap();

        assert_eq!(cpu.r[15], 0x10, "instruction {index} must abort");
        assert_eq!(cpu.r[14], 0x108 + 4 * index as u32, "instruction {index}");
        assert_eq!(cpu.cp15.dfar, LAST_WORD + 4, "instruction {index}");
        assert_eq!(cpu.cp15.dfsr & (1 << 11) != 0, is_store);
        assert_eq!(cpu.r[0], LAST_WORD, "instruction {index} wrote back");
        assert_eq!(
            cpu.r[2..5],
            [0x2222_2222, 0x3333_3333, 0x4444_4444],
            "instruction {index}"
        );
        let first = if is_store { 0x2222_2222 } else { 0xaaaa_bbbb };
        assert_eq!(mem.read_u32(LAST_WORD), first, "instruction {index}");
    }
}
