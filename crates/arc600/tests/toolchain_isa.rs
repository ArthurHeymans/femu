//! ISA, delay-slot, zero-overhead loop, AUX, and ARC600 interrupt tests
//! assembled with the real ARC GNU toolchain (`arc-elf32-as` / `ld` / `objcopy`).

use femu_arc600::{Bus, Cpu};
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

static TEST_COUNTER: AtomicUsize = AtomicUsize::new(0);

fn tool_path(name: &str) -> PathBuf {
    let root = std::env::var_os("ARC_GNU_ROOT")
        .expect("set ARC_GNU_ROOT to the ARC cross-toolchain directory");
    let p = PathBuf::from(root).join("bin").join(name);
    assert!(p.is_file(), "missing {}", p.display());
    p
}

fn assemble_arc600(asm: &str) -> Vec<u8> {
    let as_bin = tool_path("arc-elf32-as");
    let ld_bin = tool_path("arc-elf32-ld");
    let objcopy_bin = tool_path("arc-elf32-objcopy");

    let id = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("femu-arc600-{}-{id}", std::process::id()));
    std::fs::create_dir(&dir).expect("create temp dir");

    let s_path = dir.join("prog.s");
    let o_path = dir.join("prog.o");
    let elf_path = dir.join("prog.elf");
    let bin_path = dir.join("prog.bin");

    std::fs::write(&s_path, asm).expect("write asm");

    let out = Command::new(as_bin)
        .args(["-mcpu=arc600", "-EL", "-o"])
        .arg(&o_path)
        .arg(&s_path)
        .output()
        .expect("run arc-elf32-as");
    assert!(
        out.status.success(),
        "arc-elf32-as failed:\n{}\nasm:\n{asm}",
        String::from_utf8_lossy(&out.stderr)
    );

    let out = Command::new(ld_bin)
        .args(["-Ttext=0x0", "-e", "_start", "-o"])
        .arg(&elf_path)
        .arg(&o_path)
        .output()
        .expect("run arc-elf32-ld");
    assert!(
        out.status.success(),
        "arc-elf32-ld failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );

    let out = Command::new(objcopy_bin)
        .args(["-O", "binary"])
        .arg(&elf_path)
        .arg(&bin_path)
        .output()
        .expect("run arc-elf32-objcopy");
    assert!(
        out.status.success(),
        "arc-elf32-objcopy failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );

    let bytes = std::fs::read(&bin_path).expect("read bin");
    let _ = std::fs::remove_dir_all(&dir);
    bytes
}

struct FlatBus {
    rom: Vec<u8>,
    ram: Vec<u8>,
    ram_base: u32,
}

impl FlatBus {
    fn new(rom: Vec<u8>) -> Self {
        Self {
            rom,
            ram: vec![0; 0x4000],
            ram_base: 0x0080_0000,
        }
    }

    fn read_slice(mem: &[u8], off: usize, size: u8, addr: u32) -> Result<u32, String> {
        let end = off
            .checked_add(size as usize)
            .ok_or_else(|| format!("address overflow at 0x{addr:08x}"))?;
        if end > mem.len() {
            return Err(format!("OOB read at 0x{addr:08x} size={size}"));
        }
        Ok(match size {
            1 => mem[off] as u32,
            2 => u16::from_le_bytes([mem[off], mem[off + 1]]) as u32,
            4 => u32::from_le_bytes([mem[off], mem[off + 1], mem[off + 2], mem[off + 3]]),
            _ => return Err(format!("invalid read size {size}")),
        })
    }

    fn write_slice(
        mem: &mut [u8],
        off: usize,
        size: u8,
        val: u32,
        addr: u32,
    ) -> Result<(), String> {
        let end = off
            .checked_add(size as usize)
            .ok_or_else(|| format!("address overflow at 0x{addr:08x}"))?;
        if end > mem.len() {
            return Err(format!("OOB write at 0x{addr:08x} size={size}"));
        }
        match size {
            1 => mem[off] = val as u8,
            2 => mem[off..off + 2].copy_from_slice(&(val as u16).to_le_bytes()),
            4 => mem[off..off + 4].copy_from_slice(&val.to_le_bytes()),
            _ => return Err(format!("invalid write size {size}")),
        }
        Ok(())
    }
}

impl Bus for FlatBus {
    fn read(&mut self, addr: u32, size: u8) -> Result<u32, String> {
        if (addr as usize) < self.rom.len() {
            Self::read_slice(&self.rom, addr as usize, size, addr)
        } else if addr >= self.ram_base && (addr - self.ram_base) < self.ram.len() as u32 {
            Self::read_slice(&self.ram, (addr - self.ram_base) as usize, size, addr)
        } else {
            Err(format!("unmapped read 0x{addr:08x} size={size}"))
        }
    }

    fn write(&mut self, addr: u32, size: u8, value: u32) -> Result<(), String> {
        if addr >= self.ram_base && (addr - self.ram_base) < self.ram.len() as u32 {
            Self::write_slice(
                &mut self.ram,
                (addr - self.ram_base) as usize,
                size,
                value,
                addr,
            )
        } else {
            Err(format!(
                "unmapped/RO write 0x{addr:08x} size={size} val=0x{value:08x}"
            ))
        }
    }
}

fn run_until_halt(cpu: &mut Cpu, bus: &mut FlatBus, max_steps: usize) -> usize {
    for step in 0..max_steps {
        if (cpu.status32() & 1) != 0 {
            return step;
        }
        cpu.step(bus)
            .unwrap_or_else(|e| panic!("step {step} failed at PC 0x{:08x}: {e}", cpu.pc));
    }
    panic!(
        "did not halt within {max_steps} steps (PC=0x{:08x})",
        cpu.pc
    );
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn alu_flags_shifts_bitops_and_multiply() {
    let bin = assemble_arc600(
        r#"
.global _start
_start:
    /* 64-bit add with carry: 0xffff_fffe + 5 = 0x1_0000_0003 */
    mov r0, 0xfffffffe
    add.f r1, r0, 5
    mov r2, 10
    adc.f r3, r2, 20          /* r3 = 31 */

    /* 64-bit sub with borrow: (5:2) - (1:5) = (3:0xffff_fffd) */
    mov r4, 2
    sub.f r5, r4, 5           /* borrow C=1, r5 = -3 */
    mov r6, 5
    sbc r7, r6, 1             /* r7 = 5 - 1 - 1 = 3 */

    /* Bit ops: bset, bclr, bxor, bmsk, btst */
    mov r8, 0
    bset r8, r8, 31
    bset r8, r8, 3
    bclr r8, r8, 3
    bxor r8, r8, 0            /* r8 = 0x8000_0001 */
    bmsk r9, r8, 31           /* full 32-bit mask = 0x8000_0001 */
    bmsk r10, r8, 7           /* low 8 bits = 1 */

    /* Scaled add/sub */
    mov r11, 100
    add1 r11, r11, 5          /* 110 */
    add2 r11, r11, 5          /* 130 */
    add3 r11, r11, 5          /* 170 */
    sub2 r11, r11, 10         /* 130 */

    /* Shifts, rotates, swap, norm, max, min, abs, sex/ext */
    mov r12, 0x80000001
    ror.f r13, r12            /* 0xc000_0000, C=1 */
    rlc r14, r13              /* 0x8000_0001 (shifted old C=1 into bit 0) */
    swap r15, r14             /* 0x0001_8000 */
    mov r16, 0x00000001
    norm r17, r16             /* 30 (0x1e) */
    mov r18, -5
    abs r19, r18              /* 5 */
    max r20, r18, 3           /* 3 */
    min r21, r18, 3           /* -5 */
    mov r22, 0x00000080
    sexb r23, r22             /* 0xffff_ff80 */
    extb r24, r23             /* 0x0000_0080 */

    /* MUL64 & MULU64 + MULHI restore */
    mov r25, 0x00010002
    mulu64 0, r25, 0x00020000 /* 0x2_0004_0000: MLO=0x40000, MHI=2, MMID=0x2_0004 */
    mov r26, mlo
    mov r27, mmid
    mov r28, mhi

    flag 1
    nop
    nop
    nop
"#,
    );

    let mut bus = FlatBus::new(bin);
    let mut cpu = Cpu::new();
    run_until_halt(&mut cpu, &mut bus, 200);

    assert_eq!(cpu.regs[1], 3);
    assert_eq!(cpu.regs[3], 31);
    assert_eq!(cpu.regs[5], (-3i32) as u32);
    assert_eq!(cpu.regs[7], 3);
    assert_eq!(cpu.regs[8], 0x8000_0001);
    assert_eq!(cpu.regs[9], 0x8000_0001);
    assert_eq!(cpu.regs[10], 1);
    assert_eq!(cpu.regs[11], 130);
    assert_eq!(cpu.regs[13], 0xc000_0000);
    assert_eq!(cpu.regs[14], 0x8000_0001);
    assert_eq!(cpu.regs[15], 0x0001_8000);
    assert_eq!(cpu.regs[17], 30);
    assert_eq!(cpu.regs[19], 5);
    assert_eq!(cpu.regs[20], 3);
    assert_eq!(cpu.regs[21], (-5i32) as u32);
    assert_eq!(cpu.regs[23], 0xffff_ff80);
    assert_eq!(cpu.regs[24], 0x80);
    assert_eq!(cpu.regs[26], 0x0004_0000);
    assert_eq!(cpu.regs[27], 0x0002_0004);
    assert_eq!(cpu.regs[28], 0x0000_0002);
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn delay_slots_bl_d_16bit_and_32bit_and_loops() {
    let bin = assemble_arc600(
        r#"
.global _start
_start:
    mov sp, 0x00803f00
    mov r0, 0
    mov r1, 0

    /* BL.D with 16-bit delay slot: BLINK must point right after the 16-bit slot! */
    bl.d add_ten
    mov_s r0, 5
    add r1, r0, 1             /* return target -> r1 = 16 */

    /* BL.D with 32-bit delay slot: BLINK must point right after the 32-bit slot! */
    bl.d add_ten
    add r0, r0, 2             /* 15 + 2 = 17, then +10 = 27 */
    add r2, r0, 3             /* return target -> r2 = 30 */

    /* Zero-overhead loop: sum 1..=5 via LP */
    mov r3, 0
    mov r4, 1
    mov lp_count, 5
    nop
    lp 1f
    add r3, r3, r4
    add r4, r4, 1
1:

    /* Conditional LPcc false: must skip loop body without modifying LP_START/LP_END */
    cmp r3, 15
    lpne 2f
    mov r3, 999
    nop
2:

    /* Stack push_s / pop_s + ld.ab / st.aw */
    mov r12, 0x12345678
    push_s r12
    mov r12, 0
    pop_s r13
    push_s blink
    pop_s r14

    flag 1
    nop
    nop
    nop

.balign 4
add_ten:
    j_s.d [blink]
    add_s r0, r0, 10
"#,
    );

    let mut bus = FlatBus::new(bin);
    let mut cpu = Cpu::new();
    run_until_halt(&mut cpu, &mut bus, 300);

    assert_eq!(cpu.regs[0], 27);
    assert_eq!(cpu.regs[1], 16);
    assert_eq!(cpu.regs[2], 30);
    assert_eq!(cpu.regs[3], 15);
    assert_eq!(cpu.regs[13], 0x1234_5678);
    assert_eq!(cpu.regs[14], cpu.regs[31]);
    assert_eq!(cpu.regs[28], 0x0080_3f00);
    assert_eq!(cpu.regs[60], 0);
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn arc600_irq_entry_nesting_delay_slot_holdoff_and_jfd_return() {
    // Vectors at 0x0000:
    //   vec 0  (0x00): reset
    //   vec 7  (0x38): level 2 IRQ7 (default level 2 in AUX_IRQ_LEV)
    //   vec 23 (0xb8): level 1 IRQ23
    // Exercises:
    //   1. Masked IRQ rejected when E1=0
    //   2. Delay-slot holdoff: cpu.interrupt(23) returns false while delay slot is pending
    //   3. Level 1 entry saves PC->ILINK1, STATUS32->STATUS32_L1, clears E1 (leaves E2=1)
    //   4. Active Level 1 masks another Level 1 IRQ, while Level 2 (IRQ7) nests cleanly
    //   5. J.F.D [ilink1] executes a flag-modifying delay slot BEFORE restoring STATUS32_L1
    let bin = assemble_arc600(
        r#"
.global _start
_start:
    b reset
    .balign 8
.rept 6
    b bad
    .balign 8
.endr
    /* Vector 7 (0x38): Level 2 */
    b isr_l2
    .balign 8
.rept 15
    b bad
    .balign 8
.endr
    /* Vector 23 (0xb8): Level 1 */
    b isr_l1
    .balign 8

.balign 4
reset:
    mov sp, 0x00803f00
    mov r0, 0
    sr r0, [0x25]             /* INT_VECTOR_BASE = 0 */
    mov r10, 0                /* l1 counter */
    mov r11, 0                /* l2 counter */
    /* Enable E1 and E2 (6), set Z flag (0x800) so we verify flag preservation */
    mov r8, 0
    mov r12, 0
    flag 0x806
    nop
    mov r8, 1
    /* Branch with delay slot so test can probe IRQ holdoff right between b.d and slot */
    b.d after_ds
    add r12, r12, 1
after_ds:
    /* Spin until both L1 and nested L2 have executed */
wait_loop:
    cmp r10, 1
    bne wait_loop
    /* Verify Z flag from pre-IRQ STATUS32=0x806 was restored AFTER j.f.d's sub.f! */
    mov r13, 0
    mov.eq r13, 0x55
    /* Trigger software IRQ via AUX_IRQ_HINT (vector 23) */
    mov r0, 23
    sr r0, [0x201]
    nop
    flag 1
    nop
    nop
    nop

.balign 4
isr_l1:
    add r10, r10, 1
    /* Clear AUX_IRQ_HINT in case we arrived via software hint */
    mov r0, 0
    sr r0, [0x201]
    /* Set up known flags before returning with J.F.D [ilink1] (0x2021_8740 in mixed halfwords) */
    /* Delay slot does `sub.f r9, r9, 1` (clears Z, sets N), which MUST be overwritten by STATUS32_L1! */
    mov r9, 0
    .short 0x2021
    .short 0x8740
    sub.f r9, r9, 1

.balign 4
isr_l2:
    add r11, r11, 1
    j.f [ilink2]

.balign 4
bad:
    mov r14, 0xdead
    flag 1
"#,
    );

    let mut bus = FlatBus::new(bin);
    let mut cpu = Cpu::new();

    // Step 0: vector 0 -> reset. At reset, E1=E2=0 so interrupt(23) must be rejected.
    cpu.step(&mut bus).unwrap();
    assert!(
        !cpu.interrupt(23),
        "masked IRQ23 must be rejected before FLAG 0x806"
    );

    // Run until right after `b.d after_ds` executes (delay slot pending!).
    let mut saw_delay_holdoff = false;
    for _ in 0..30 {
        let was_armed = cpu.regs[8] == 1;
        cpu.step(&mut bus).unwrap();
        // Right after `b.d` executes (started with r8 == 1, before `add r12, r12, 1`):
        if was_armed && cpu.regs[12] == 0 {
            assert!(
                !cpu.interrupt(23),
                "IRQ23 must be held off across pending delay slot"
            );
            saw_delay_holdoff = true;
            // Next step commits the delay slot; after that, IRQ23 must be accepted!
            cpu.step(&mut bus).unwrap();
            assert_eq!(cpu.regs[12], 1);
            assert!(
                cpu.interrupt(23),
                "IRQ23 must be accepted once delay slot commits"
            );
            break;
        }
    }
    assert!(saw_delay_holdoff, "must observe delay-slot IRQ holdoff");
    assert_eq!(cpu.pc, 23 * 8);
    assert_eq!(cpu.status32() & 0x6, 0x4, "L1 entry clears E1, keeps E2");

    // While inside Level 1 ISR: another Level 1 IRQ must be masked, Level 2 IRQ7 must nest!
    assert!(!cpu.interrupt(23), "active L1 must mask L1 IRQ23");
    assert!(cpu.interrupt(7), "L2 IRQ7 must preempt active L1 when E2=1");
    assert_eq!(cpu.pc, 7 * 8);
    assert_eq!(cpu.status32() & 0x6, 0x0, "L2 entry clears both E1 and E2");
    assert!(!cpu.interrupt(7), "active L2 must mask L2");

    // Run to halt (completes isr_l2 -> isr_l1 with j.f.d -> main checks Z -> AUX_IRQ_HINT fires isr_l1 again -> flag 1)
    run_until_halt(&mut cpu, &mut bus, 200);

    assert_eq!(cpu.regs[14], 0, "must not hit unexpected vector");
    assert_eq!(
        cpu.regs[10], 2,
        "L1 ISR must run twice (external + AUX_IRQ_HINT)"
    );
    assert_eq!(cpu.regs[11], 1, "nested L2 ISR must run once");
    assert_eq!(cpu.regs[9], u32::MAX, "J.F.D delay slot must execute");
    // Main checked `mov.eq` after wait_loop `cmp r10, 1; bne` (Z=1), and before wait_loop
    // when returning from isr_l1, STATUS32_L1 had Z=1. Verify software hint also preserved E1/E2.
    assert_eq!(cpu.regs[13], 0x55);
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn strict_unknown_and_illegal_opcode_errors() {
    // Emit PRM Table 73 UNIMP_S (0x79e0) and reserved major 0x06 (0x3000_0000) via GAS.
    let bin = assemble_arc600(
        r#"
.global _start
_start:
    .short 0x79e0
"#,
    );

    let mut bus = FlatBus::new(bin);
    let mut cpu = Cpu::new();
    let err = cpu.step(&mut bus).expect_err("UNIMP_S must return Err");
    assert!(err.contains("UNIMP_S"), "unexpected error: {err}");

    let bin_ext = assemble_arc600(
        r#"
.global _start
_start:
    .short 0x3000
    .short 0x0000
"#,
    );
    let mut bus_ext = FlatBus::new(bin_ext);
    let mut cpu_ext = Cpu::new();
    let err_ext = cpu_ext
        .step(&mut bus_ext)
        .expect_err("reserved major 0x06 must return Err");
    assert!(
        err_ext.contains("unknown 32-bit major opcode 0x06"),
        "unexpected error: {err_ext}"
    );

    // Also verify illegal instruction in a delay slot (16-bit b_s 0 = 0xf000 in delay slot) returns Err.
    let bin2 = assemble_arc600(
        r#"
.global _start
_start:
    b.d target
    .short 0xf000
target:
    flag 1
"#,
    );
    let mut bus2 = FlatBus::new(bin2);
    let mut cpu2 = Cpu::new();
    cpu2.step(&mut bus2).unwrap(); // executes b.d
    let err2 = cpu2
        .step(&mut bus2)
        .expect_err("branch in delay slot must return Err");
    assert!(err2.contains("delay slot"), "unexpected error: {err2}");
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn sleep_wake_swi_vector_base_and_16bit_memory_ops() {
    // Vectors placed at INT_VECTOR_BASE = 0x400 (1KB aligned!).
    //   0x410 (vec 2): SWI handler -> sets r10 = 0x571, returns via j.f [ilink2]
    //   0x4b8 (vec 23): IRQ23 handler -> wakes SLEEP, sets r11 = 0x23, returns via j.f [ilink1]
    let bin = assemble_arc600(
        r#"
.global _start
_start:
    mov sp, 0x00803f00
    mov gp, 0x00800800
    mov r0, 0x43f             /* low 10 bits must be ignored by INT_VECTOR_BASE! */
    sr r0, [0x25]
    lr r18, [0x25]            /* must read back 0x400 */

    /* Test 16-bit GP-rel, SP-rel, PCL-rel, offset load/store, EX, DIVAW, BCR */
    mov r2, 0x12345678
    st_s r2, [sp, 8]
    ld_s r3, [sp, 8]
    stb_s r2, [sp, 12]
    ldb_s r12, [sp, 12]       /* 0x78 */

    mov r0, 0xabcd
    sth r0, [gp, 4]
    ldw_s r0, [gp, 4]         /* r0 = 0xabcd */
    mov r13, r0
    mov r1, gp
    mov r0, 0x8001
    stw_s r0, [r1, 8]
    ldw_s.x r14, [r1, 8]      /* sign-extended 0xffff_8001 */

    /* Scaled load LD.AS + pre/post increment + DIVAW */
    mov r4, 0xdeadbeef
    st r4, [gp, 16]
    mov r5, 4
    ld.as r7, [gp, r5]        /* gp + (4 << 2) = gp + 16 -> 0xdead_beef */
    /* 15 iterations of DIVAW: 0x2000 / 0x4000 = 0.5 -> quotient 0x4000 */
    mov r5, 0x2000
    asl r5, r5, 15
    mov r6, 0x4000
    asl r6, r6, 15
    mov lp_count, 15
    nop
    lp 1f
    divaw r5, r5, r6
    nop
1:
    extw r5, r5               /* 0x4000 */

    /* BCR NORM_BUILD (0x7d) read like stock firmware does */
    lr r8, [0x7d]

    /* SWI -> vector 2 at 0x410 */
    flag 6
    nop
    mov r10, 0
    swi

    /* SLEEP -> stalls at next PC until external cpu.interrupt(23) wakes it */
    mov r11, 0
    sleep
    add r11, r11, 1           /* executes after IRQ23 returns -> r11 = 0x24 */

    /* Read AUX_IRQ_LV12 (0x43): both L1 and L2 bits must be set (3), then W1C clear */
    lr r15, [0x43]
    sr r15, [0x43]
    lr r16, [0x43]

    flag 1
    nop
    nop
    nop

.balign 1024
vec_table:
    /* vec 0 (0x400) */
    b bad
    .balign 8
    /* vec 1 (0x408) */
    b bad
    .balign 8
    /* vec 2 (0x410): SWI */
    b swi_handler
    .balign 8
.rept 20
    b bad
    .balign 8
.endr
    /* vec 23 (0x4b8): IRQ23 */
    b irq23_handler
    .balign 8

.balign 4
swi_handler:
    mov r10, 0x571
    j.f [ilink2]

.balign 4
irq23_handler:
    mov r11, 0x23
    j.f [ilink1]

.balign 4
bad:
    mov r17, 0xbad
    flag 1
"#,
    );

    let mut bus = FlatBus::new(bin);
    let mut cpu = Cpu::new();

    // Step until CPU enters sleep (PC stops advancing while not halted).
    let mut woke = false;
    let mut prev_pc = u32::MAX;
    for _ in 0..200 {
        if (cpu.status32() & 1) != 0 {
            break;
        }
        cpu.step(&mut bus).unwrap();
        if !woke && cpu.pc == prev_pc {
            // CPU is sleeping! Wake it with external IRQ23.
            assert!(cpu.interrupt(23), "IRQ23 must wake sleeping CPU");
            assert_eq!(cpu.pc, 0x400 + 23 * 8);
            woke = true;
        }
        prev_pc = cpu.pc;
    }

    assert!(woke, "CPU must enter SLEEP and wake on IRQ23");
    assert_ne!(cpu.status32() & 1, 0, "CPU must halt cleanly after wake");
    assert_eq!(cpu.regs[18], 0x400, "INT_VECTOR_BASE must be 1KB aligned");
    assert_eq!(cpu.regs[3], 0x1234_5678);
    assert_eq!(cpu.regs[12], 0x78);
    assert_eq!(cpu.regs[13], 0xabcd);
    assert_eq!(cpu.regs[14], 0xffff_8001);
    assert_eq!(cpu.regs[5], 0x4000, "15x DIVAW(0x2000/0x4000) == 0x4000");
    assert_eq!(cpu.regs[7], 0xdead_beef, "LD.AS [gp, 4] reads gp+16");
    assert_eq!(cpu.regs[8], 2, "NORM_BUILD version 2");
    assert_eq!(cpu.regs[10], 0x571, "SWI handler executed and returned");
    assert_eq!(
        cpu.regs[11], 0x24,
        "IRQ23 woke SLEEP and resumed at next instruction"
    );
    assert_eq!(cpu.regs[15], 0x3, "AUX_IRQ_LV12 saw both L1 and L2");
    assert_eq!(cpu.regs[16], 0x0, "AUX_IRQ_LV12 W1C cleared both bits");
    assert_eq!(cpu.regs[17], 0, "must not hit unexpected vector");
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn flag_sleep_defers_pending_hint_until_after_sleep() {
    let mut bus = FlatBus::new(assemble_arc600(
        r#"
.global _start
_start:
    mov r0, 23
    sr r0, [0x201]
    flag 6
    sleep
    nop
"#,
    ));
    let mut cpu = Cpu::new();
    for _ in 0..3 {
        cpu.step(&mut bus).unwrap();
    }
    let sleep_pc = cpu.pc;
    assert_eq!(cpu.accept_pending(1 << 7), None);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, sleep_pc + 4);
    assert_eq!(cpu.accept_pending(0), Some(23));
    assert_eq!(cpu.regs[29], sleep_pc + 4);
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn swi_in_slot_cannot_damage_saved_state() {
    let mut bus = FlatBus::new(assemble_arc600(
        r#"
.global _start
_start:
    b.d target
    swi
target:
    nop
"#,
    ));
    let mut cpu = Cpu::new();
    cpu.step(&mut bus).unwrap();
    let before = (cpu.pc, cpu.regs[30], cpu.status32());
    assert!(cpu.step(&mut bus).unwrap_err().contains("delay slot"));
    assert_eq!((cpu.pc, cpu.regs[30], cpu.status32()), before);
}
