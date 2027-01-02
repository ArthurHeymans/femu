//! What sets the ARM926EJ-S (ARMv5TE) apart from the ARM1176JZF-S, assembled with `llvm-mc`.

mod common;

use common::assemble;
use femu_arm::cp15::{SCTLR_A, SCTLR_B, SCTLR_M, SCTLR_R, SCTLR_S, SCTLR_U, SCTLR_XP};
use femu_arm::cpu::{CPSR_A, CPSR_E};
use femu_arm::{Cpu, Env, Mode};
use femu_bus::Width;

struct Ram {
    bytes: Vec<u8>,
    /// The CP15 accesses that are not modelled, as `(crn, crm, opc2, write)`.
    unmodelled: Vec<(u8, u8, u8, bool)>,
}

impl Ram {
    fn new(code: &[u8]) -> Self {
        let mut bytes = vec![0; 0x20000];
        bytes[CODE as usize..][..code.len()].copy_from_slice(code);
        Self {
            bytes,
            unmodelled: Vec::new(),
        }
    }
}

impl Env for Ram {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        let bytes = &self.bytes[addr as usize..][..width.bytes() as usize];
        bytes.iter().rev().fold(0, |v, &b| v << 8 | u32::from(b))
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        let bytes = &value.to_le_bytes()[..width.bytes() as usize];
        self.bytes[addr as usize..][..width.bytes() as usize].copy_from_slice(bytes);
    }

    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        Some(self.read_phys(addr, width))
    }

    fn cp15_unmodelled(&mut self, crn: u8, _opc1: u8, crm: u8, opc2: u8, write: bool, _val: u32) {
        self.unmodelled.push((crn, crm, opc2, write));
    }
}

const CODE: u32 = 0x8000;

fn arm(asm: &str) -> Ram {
    let code = assemble(
        "armv7-none-eabi",
        &format!(".syntax unified\n.arch_extension sec\n.arm\n{asm}\n"),
    );
    Ram::new(&code)
}

fn thumb(asm: &str) -> Ram {
    let code = assemble(
        "armv7-none-eabi",
        &format!(".syntax unified\n.thumb\n{asm}\n"),
    );
    Ram::new(&code)
}

/// Runs `count` instructions from `CODE` on `cpu`.
fn run(cpu: &mut Cpu, ram: &mut Ram, count: usize) {
    cpu.r[15] = CODE;
    for _ in 0..count {
        cpu.step(ram).unwrap();
    }
}

/// Runs the instructions of `asm`, a line each.
fn run_arm(cpu: &mut Cpu, asm: &str) -> Ram {
    let mut ram = arm(asm);
    run(cpu, &mut ram, asm.lines().count());
    ram
}

/// A processor that has run the first instruction of `asm`, with `r1` pointing into the RAM.
fn after(asm: &str) -> Cpu {
    let mut cpu = Cpu::reset_arm926();
    cpu.r[1] = 0x100;
    run(&mut cpu, &mut arm(asm), 1);
    cpu
}

#[test]
fn an_armv6_instruction_is_undefined() {
    for asm in [
        "ldrex r0, [r1]",
        "strex r2, r0, [r1]",
        "rev r0, r1",
        "uxtb r0, r1",
        "movw r0, #0xffff",
        "umaal r0, r1, r2, r3",
        "cpsid i",
        "dmb sy",
        "clrex",
        "smc #0",
        // pld with a register, but with bit 4 set
        ".inst 0xf7d1f010",
    ] {
        let cpu = after(asm);
        assert_eq!(cpu.mode(), Mode::Undef, "{asm}");
        assert_eq!((cpu.r[14], cpu.r[15]), (CODE + 4, 4), "{asm}");
    }

    // It is skipped like any other if its condition fails.
    assert_eq!(after("ldrexeq r0, [r1]").mode(), Mode::Svc);
}

#[test]
fn an_armv5_instruction_is_not_undefined() {
    for asm in [
        "swp r0, r2, [r1]",
        "mul r0, r1, r2",
        "umull r0, r3, r1, r2",
        "clz r0, r1",
        "blx r1",
        "blx 1f\n1:",
        "pld [r1]",
        "pld [r1, r2]",
        "ldrd r2, r3, [r1]",
        "msr cpsr_c, #0xd3",
        "smlabb r0, r1, r2, r0",
        "ldr r0, [r1, r2]",
        "mcr p15, 0, r0, c7, c0, 4",
        "bkpt #0",
    ] {
        assert_ne!(after(asm).mode(), Mode::Undef, "{asm}");
    }
}

#[test]
fn bxj_is_a_bx_without_jazelle() {
    for mut cpu in [Cpu::reset_arm926(), Cpu::reset()] {
        cpu.r[1] = 0x9000;
        run_arm(&mut cpu, "bxj r1");
        assert_eq!((cpu.r[15], cpu.mode()), (0x9000, Mode::Svc));
    }
}

#[test]
fn an_armv6_thumb_instruction_is_undefined() {
    for asm in [
        "rev r0, r0",
        "sxth r0, r0",
        "cpsie i",
        "cbz r0, 1f\n1:",
        "nop",
        "it eq\nmoveq r0, r0",
    ] {
        let mut cpu = Cpu::reset_arm926();
        cpu.branch_exchange(CODE | 1);
        cpu.step(&mut thumb(asm)).unwrap();
        assert_eq!(cpu.mode(), Mode::Undef, "{asm}");
    }
}

#[test]
fn only_cp15_waits_for_an_interrupt() {
    let mut cpu = Cpu::reset_arm926();
    run_arm(&mut cpu, "wfi"); // a move of nothing to the CPSR here
    assert!(!cpu.halted);
    run_arm(&mut cpu, "mcr p15, 0, r0, c7, c0, 4");
    assert!(cpu.halted);
}

#[test]
fn the_status_register_has_no_armv6_bits() {
    let mut cpu = Cpu::reset_arm926();
    cpu.r[0] = 0xffff_ffd3;
    run_arm(&mut cpu, "msr cpsr_fsxc, r0");
    assert_eq!(cpu.cpsr, 0xf800_00d3);
    assert_eq!(cpu.cpsr & (CPSR_A | CPSR_E), 0);
}

/// MSR writes J, T and IT to an SPSR only. The CPSR gets them from there.
#[test]
fn msr_does_not_change_the_execution_state() {
    for mut cpu in [
        Cpu::reset_arm926(),
        Cpu::reset(),
        Cpu::reset_cortex_a7(0x4046_0000),
    ] {
        let core = cpu.cp15.arch;
        run_arm(&mut cpu, "msr cpsr_c, #0xf3");
        assert_eq!(cpu.cpsr, 0xd3, "{core:?}");
        cpu.r[0] = 0xffff_fff3;
        run_arm(&mut cpu, "msr cpsr_fsxc, r0");
        assert_eq!(cpu.cpsr & 0x0700_fc20, 0, "{core:?}");

        cpu.r[14] = 0x9000;
        run_arm(&mut cpu, "msr spsr_c, #0xf3\nmovs pc, lr");
        assert!(cpu.is_thumb(), "{core:?}");
        assert_eq!(cpu.r[15], 0x9000, "{core:?}");
    }
}

#[test]
fn the_control_register_keeps_its_fixed_bits() {
    let mut cpu = Cpu::reset_arm926();
    cpu.r[0] = !SCTLR_M & !SCTLR_B;
    run_arm(&mut cpu, "mcr p15, 0, r0, c1, c0, 0");
    assert_eq!(cpu.cp15.sctlr, 0x0005_f37e);
    assert_eq!(cpu.cp15.sctlr & (SCTLR_U | SCTLR_XP), 0);
}

#[test]
fn big_endian_operation_is_reported_as_not_modelled() {
    let mut cpu = Cpu::reset_arm926();
    cpu.r[0] = SCTLR_B;
    let ram = run_arm(&mut cpu, "mcr p15, 0, r0, c1, c0, 0");
    assert_eq!(ram.unmodelled, [(1, 0, 0, true)]);
}

#[test]
fn what_only_the_arm1176_has_in_c15_is_not_there() {
    let mut cpu = Cpu::reset_arm926();
    cpu.r[0] = 0x1234_5678;
    let ram = run_arm(
        &mut cpu,
        "mcr p15, 0, r0, c15, c2, 4\nmrc p15, 0, r1, c15, c2, 4\nmcr p15, 0, r0, c15, c12, 0",
    );
    assert_eq!(cpu.r[1], 0);
    assert_eq!(
        ram.unmodelled,
        [(15, 2, 4, true), (15, 2, 4, false), (15, 12, 0, true)]
    );
}

#[test]
fn user_mode_has_no_access_to_cp15() {
    for asm in ["mrc p15, 0, r0, c13, c0, 3", "mcr p15, 0, r0, c7, c10, 4"] {
        let mut cpu = Cpu::reset_arm926();
        cpu.write_cpsr(Mode::User as u32);
        run_arm(&mut cpu, asm);
        assert_eq!(cpu.mode(), Mode::Undef, "{asm}");

        // The thread ID register and the barriers are for users of an ARMv6.
        let mut cpu = Cpu::reset();
        cpu.write_cpsr(Mode::User as u32);
        run_arm(&mut cpu, asm);
        assert_eq!(cpu.mode(), Mode::User, "{asm}");
    }
}

#[test]
fn unaligned_accesses_rotate_or_fault_by_the_alignment_bit() {
    let load = |bits: u32, asm: &str| {
        let mut cpu = Cpu::reset_arm926();
        cpu.cp15.sctlr |= bits;
        cpu.r[1] = 0x101;
        let mut ram = arm(asm);
        ram.write_phys(0x100, Width::B4, 0x4433_2211);
        ram.write_phys(0x104, Width::B4, 0x8877_6655);
        run(&mut cpu, &mut ram, 1);
        cpu
    };
    let cpu = load(0, "ldr r0, [r1]");
    assert_eq!(cpu.r[0], 0x1144_3322);
    // A load of multiple registers ignores the low bits.
    let cpu = load(0, "ldm r1, {r2, r3}");
    assert_eq!((cpu.r[2], cpu.r[3]), (0x4433_2211, 0x8877_6655));

    for asm in [
        "ldr r0, [r1]",
        "str r0, [r1]",
        "ldm r1, {r2, r3}",
        "stm r1, {r2, r3}",
    ] {
        let cpu = load(SCTLR_A, asm);
        assert_eq!(cpu.mode(), Mode::Abort, "{asm}");
        assert_eq!((cpu.cp15.dfsr, cpu.cp15.dfar), (0x01, 0x101), "{asm}");
    }
    // An aligned access is fine.
    let mut cpu = Cpu::reset_arm926();
    cpu.cp15.sctlr |= SCTLR_A;
    cpu.r[1] = 0x100;
    run_arm(&mut cpu, "ldr r0, [r1]");
    assert_eq!(cpu.mode(), Mode::Svc);
}

#[test]
fn the_system_and_rom_bits_open_pages_without_access() {
    // A section with AP 0, and a client of its domain.
    let read = |bits: u32, privileged: bool| {
        let mut ram = Ram::new(&[]);
        ram.write_phys(0x4000, Width::B4, 0x0000_0012);
        let mut cpu = Cpu::reset_arm926();
        cpu.cp15.ttbr0 = 0x4000;
        cpu.cp15.dacr = 1;
        cpu.cp15.sctlr |= SCTLR_M | bits;
        cpu.read_mem(&mut ram, 0x100, Width::B4, !privileged)
            .map_err(|fault| {
                cpu.data_abort(fault);
                cpu.cp15.dfsr
            })
    };
    assert_eq!(read(0, true), Err(0x0d));
    assert_eq!(read(SCTLR_S, true), Ok(0));
    assert_eq!(read(SCTLR_S, false), Err(0x0d));
    assert_eq!(read(SCTLR_R, false), Ok(0));
}

#[test]
fn a_failed_write_is_not_marked() {
    let mut ram = Ram::new(&[]);
    let mut cpu = Cpu::reset_arm926();
    cpu.cp15.ttbr0 = 0x4000;
    cpu.cp15.sctlr |= SCTLR_M;
    let fault = cpu.write_mem(&mut ram, 0x100, Width::B4, 1, false);
    cpu.data_abort(fault.unwrap_err());
    assert_eq!((cpu.cp15.dfsr, cpu.cp15.dfar), (0x05, 0x100));
    assert_eq!(cpu.cpsr & CPSR_A, 0);
}
