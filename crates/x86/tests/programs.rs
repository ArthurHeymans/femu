//! Small assembled programs that exercise what arithmetic alone does not:
//! operand decoding, the stack, string instructions, mode switches,
//! interrupts and faults.

use femu_x86::{CF, Cpu, Env, Fault, IF, Outcome, Trap, Width, ZF, gpr, seg};
use iced_x86::IcedError;
use iced_x86::code_asm::*;

/// Real-mode segment the programs are loaded and run at.
const CODE_SEGMENT: u16 = 0x1000;
const CODE_BASE: usize = 0x1_0000;

struct Flat {
    ram: Vec<u8>,
    port_writes: Vec<(u16, u64)>,
}

impl Env for Flat {
    fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
        let at = addr as usize;
        let mut bytes = [0u8; 8];
        bytes[..width.bytes() as usize].copy_from_slice(&self.ram[at..at + width.bytes() as usize]);
        u64::from_le_bytes(bytes)
    }

    fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
        let at = addr as usize;
        let bytes = value.to_le_bytes();
        self.ram[at..at + width.bytes() as usize].copy_from_slice(&bytes[..width.bytes() as usize]);
    }

    fn io_read(&mut self, port: u16, _width: Width) -> u64 {
        u64::from(port) + 1
    }

    fn io_write(&mut self, port: u16, _width: Width, value: u64) {
        self.port_writes.push((port, value));
    }

    fn cpuid(&mut self, leaf: u32, _subleaf: u32) -> [u32; 4] {
        [leaf, 1, 2, 3]
    }

    fn rdmsr(&mut self, index: u32) -> Option<u64> {
        (index == 0x10).then_some(0x1122_3344_5566_7788)
    }

    fn wrmsr(&mut self, _index: u32, _value: u64) -> Option<()> {
        None
    }

    fn rdtsc(&mut self) -> u64 {
        0
    }
}

type Assemble = fn(&mut CodeAssembler) -> Result<(), IcedError>;

fn assemble(bitness: u32, origin: u64, program: Assemble) -> Vec<u8> {
    let mut a = CodeAssembler::new(bitness).unwrap();
    program(&mut a).unwrap();
    a.assemble(origin).unwrap()
}

/// A machine with 2 MiB of RAM, the program at `CODE_SEGMENT:0` in real mode
/// and a stack below it.
fn machine(program: Assemble) -> (Cpu, Flat) {
    let mut env = Flat {
        ram: vec![0; 0x20_0000],
        port_writes: Vec::new(),
    };
    let code = assemble(16, 0, program);
    env.ram[CODE_BASE..CODE_BASE + code.len()].copy_from_slice(&code);
    let mut cpu = Cpu::reset(0);
    cpu.seg[seg::CS].selector = CODE_SEGMENT;
    cpu.seg[seg::CS].base = CODE_BASE as u64;
    cpu.ip = 0;
    cpu.gpr[gpr::SP] = 0x8000;
    (cpu, env)
}

/// Runs until HLT and returns the number of steps taken.
#[track_caller]
fn run_to_halt(cpu: &mut Cpu, env: &mut Flat) -> usize {
    for steps in 1..100_000 {
        match cpu.step(env) {
            Ok(Outcome::Retired) => {}
            Ok(Outcome::Halted) => return steps,
            Err(trap) => panic!("{trap:?} at {:04x}:{:x}", cpu.seg[seg::CS].selector, cpu.ip),
        }
    }
    panic!("no HLT");
}

fn reg32(cpu: &Cpu, index: usize) -> u32 {
    cpu.gpr[index] as u32
}

#[test]
fn operand_forms() {
    let (mut cpu, mut env) = machine(|a| {
        // High-byte registers are not registers 4 to 7.
        a.mov(ebx, 0x1122_3344u32)?;
        a.mov(ah, 0x7f)?;
        a.mov(al, 1)?;
        a.add(ah, al)?; // 0x80: overflow, no carry
        a.seto(cl)?;
        a.mov(ch, bh)?; // 0x33
        // Sign- and zero-extension, and an 8-bit immediate widened to 32.
        a.movsx(edx, ah)?; // 0xffffff80
        a.movzx(si, ah)?; // 0x0080
        a.add(edx, -2)?; // 0xffffff7e
        // 16-bit addressing wraps at 64 KiB and BP defaults to SS.
        a.mov(bp, 0xfffeu32)?;
        a.mov(di, 5)?;
        a.mov(word_ptr(bp + di), 0xbeefu32)?; // ss:0003
        a.lea(di, word_ptr(bp + di + 0x10))?; // 0x0013
        a.hlt()?;
        Ok(())
    });
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::AX) & 0xffff, 0x8001);
    assert_eq!(reg32(&cpu, gpr::CX) & 0xffff, 0x3301);
    assert_eq!(reg32(&cpu, gpr::DX), 0xffff_ff7e);
    assert_eq!(reg32(&cpu, gpr::SI), 0x80);
    assert_eq!(reg32(&cpu, gpr::DI), 0x13);
    assert_eq!(&env.ram[3..5], [0xef, 0xbe]);
    // The 16-bit writes left the upper half of EBX alone.
    assert_eq!(reg32(&cpu, gpr::BX), 0x1122_3344);
}

#[test]
fn stack_pointer_corner_cases() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(eax, 0xaabb_ccddu32)?;
        a.push(eax)?; // 32-bit push from 16-bit code
        a.push(sp)?; // pushes the value from before the push
        a.pop(bx)?;
        a.mov(bp, sp)?;
        a.push(0x1234)?;
        a.pop(word_ptr(esp))?; // addressed after SP moved back up
        a.pusha()?;
        a.mov(di, 0xffffu32)?;
        a.popa()?;
        a.pop(ecx)?;
        a.hlt()?;
        Ok(())
    });
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::BX), 0x7ffc);
    assert_eq!(reg32(&cpu, gpr::DI), 0);
    // POP [ESP] overwrote the low half of the EAX pushed first.
    assert_eq!(reg32(&cpu, gpr::CX), 0xaabb_1234);
    assert_eq!(reg32(&cpu, gpr::SP), 0x8000);
}

/// MMX registers as the scratch storage early firmware uses them for.
#[test]
fn mmx_registers_hold_values() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(eax, 0x8765_4321u32)?;
        a.movd(mm5, eax)?;
        a.movq(mm2, mm5)?;
        a.movq(qword_ptr(0x1000), mm2)?;
        a.mov(eax, 0)?;
        a.movd(ebx, mm2)?;
        a.movq(mm7, qword_ptr(0x1008))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1008..0x1010].copy_from_slice(&0x1122_3344_5566_7788u64.to_le_bytes());
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::BX), 0x8765_4321);
    assert_eq!(&env.ram[0x1000..0x1008], 0x8765_4321u64.to_le_bytes());
    assert_eq!(cpu.mm[7], 0x1122_3344_5566_7788);
}

/// CMPXCHG8B, which 32-bit code uses for 64-bit atomics.
#[test]
fn compare_and_exchange_eight_bytes() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(edx, 0x1122_3344u32)?;
        a.mov(eax, 0x5566_7788u32)?;
        a.mov(ecx, 0xaaaa_bbbbu32)?;
        a.mov(ebx, 0xcccc_ddddu32)?;
        a.cmpxchg8b(qword_ptr(0x1000))?; // equal: stores ECX:EBX
        a.setz(byte_ptr(0x1010))?;
        a.cmpxchg8b(qword_ptr(0x1000))?; // differs now: loads EDX:EAX
        a.setz(byte_ptr(0x1011))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1000..0x1008].copy_from_slice(&0x1122_3344_5566_7788u64.to_le_bytes());
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(
        &env.ram[0x1000..0x1008],
        0xaaaa_bbbb_cccc_ddddu64.to_le_bytes()
    );
    assert_eq!(&env.ram[0x1010..0x1012], [1, 0]);
    assert_eq!(
        (reg32(&cpu, gpr::DX), reg32(&cpu, gpr::AX)),
        (0xaaaa_bbbb, 0xcccc_dddd)
    );
}

/// An SMI and RSM: the handler runs at SMBASE + 8000h, relocates SMBASE
/// through the state save area, and everything else comes back as it was,
/// including the halt the SMI interrupted.
#[test]
fn system_management_mode_round_trip() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(ebx, 0x1234_5678u32)?;
        a.mov(esp, 0x7000)?;
        a.stc()?;
        a.hlt()?;
        Ok(())
    });
    let handler = assemble(16, 0x8000, |a| {
        a.mov(esi, 0x3_fef8u32)?;
        a.mov(dword_ptr(esi), 0x4_0000u32)?;
        a.mov(ebx, 0)?;
        a.rsm()?;
        Ok(())
    });
    env.ram[0x3_8000..0x3_8000 + handler.len()].copy_from_slice(&handler);
    run_to_halt(&mut cpu, &mut env);
    let mut expected = cpu.clone();

    cpu.enter_smm(&mut env);
    assert!(cpu.smm && !cpu.halted);
    assert_eq!(cpu.pc(), 0x3_8000);
    run_to_halt(&mut cpu, &mut env);
    expected.smbase = 0x4_0000;
    assert_eq!(cpu, expected);

    // Outside system management mode RSM is not an instruction.
    let (mut cpu, mut env) = machine(|a| a.rsm());
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode)));
}

/// From 16-bit code LOOP and JCXZ count in CX and ignore the rest of ECX.
#[test]
fn loop_counter_width() {
    let (mut cpu, mut env) = machine(|a| {
        let mut again = a.create_label();
        let mut skipped = a.create_label();
        a.mov(ecx, 0x0001_0003u32)?;
        a.set_label(&mut again)?;
        a.inc(ax)?;
        a.loop_(again)?;
        a.jcxz(skipped)?;
        a.mov(ax, 0xdeadu32)?;
        a.set_label(&mut skipped)?;
        a.hlt()?;
        Ok(())
    });
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::AX), 3);
    assert_eq!(reg32(&cpu, gpr::CX), 0x0001_0000);
}

#[test]
fn repeated_string_instructions() {
    let (mut cpu, mut env) = machine(|a| {
        // Copy forwards.
        a.mov(si, 0x1000)?;
        a.mov(di, 0x4000)?;
        a.mov(cx, 5000)?;
        a.rep().movsb()?;
        // Fill backwards.
        a.std()?;
        a.mov(di, 0x6002)?;
        a.mov(ax, 0xa5a5u32)?;
        a.mov(cx, 2)?;
        a.rep().stosw()?;
        a.cld()?;
        // Find a byte.
        a.mov(di, 0x1000)?;
        a.mov(al, 0x99u32)?;
        a.mov(cx, 0x100)?;
        a.repne().scasb()?;
        a.hlt()?;
        Ok(())
    });
    for (i, byte) in env.ram[0x1000..0x1000 + 5000].iter_mut().enumerate() {
        *byte = (i % 251) as u8;
    }
    env.ram[0x1000 + 0x40] = 0x99;
    let expected = env.ram[0x1000..0x1000 + 5000].to_vec();

    // A long repeat is restartable: one step does part of it and leaves the
    // instruction pointer on it, with the registers describing the rest.
    for _ in 0..3 {
        cpu.step(&mut env).unwrap();
    }
    let copy = cpu.ip;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.ip, copy);
    let left = reg32(&cpu, gpr::CX);
    assert!((1..5000).contains(&left), "{left} iterations left");
    assert_eq!(reg32(&cpu, gpr::SI), 0x1000 + 5000 - left);

    run_to_halt(&mut cpu, &mut env);
    assert_eq!(&env.ram[0x4000..0x4000 + 5000], &expected[..]);
    assert_eq!(&env.ram[0x6000..0x6004], [0xa5; 4]);
    assert_eq!(env.ram[0x5fff], 0);
    assert_eq!(env.ram[0x6004], 0);
    // SCASB stopped one past the match with ZF set.
    assert_eq!(reg32(&cpu, gpr::DI), 0x1041);
    assert_eq!(reg32(&cpu, gpr::CX), 0x100 - 0x41);
    assert_ne!(cpu.flags & ZF, 0);
}

#[test]
fn repeated_compare_stops_at_the_first_difference() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(si, 0x1000)?;
        a.mov(di, 0x2000)?;
        a.mov(cx, 100)?;
        a.repe().cmpsb()?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1000..0x1010].fill(0x11);
    env.ram[0x2000..0x2010].fill(0x11);
    env.ram[0x2007] = 0x12;
    run_to_halt(&mut cpu, &mut env);
    // Both pointers are past the differing byte, which compared below.
    assert_eq!(reg32(&cpu, gpr::SI), 0x1008);
    assert_eq!(reg32(&cpu, gpr::CX), 92);
    assert_eq!(cpu.flags & (ZF | CF), CF);
}

#[test]
fn bit_strings_and_table_lookup() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(bx, 0x1000)?;
        a.mov(ax, 35)?;
        a.bts(word_ptr(bx), ax)?; // bit 3 of the word at 0x1004
        a.mov(ax, -1)?;
        a.bts(word_ptr(bx), ax)?; // bit 15 of the word at 0x0ffe
        a.bt(word_ptr(bx), 35)?; // an immediate offset wraps: bit 3 at 0x1000
        a.setb(dl)?;
        a.mov(al, 2)?;
        a.xlatb()?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1002] = 0x5a;
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(env.ram[0x1004], 0x08);
    assert_eq!(env.ram[0x0fff], 0x80);
    assert_eq!(reg32(&cpu, gpr::DX) & 0xff, 0);
    assert_eq!(reg32(&cpu, gpr::AX) & 0xff, 0x5a);
}

/// Real mode to 32-bit protected mode and back, the way firmware does it.
#[test]
fn protected_mode_round_trip() {
    const GDT: usize = CODE_BASE + 0x800;
    const GDTR: u32 = 0x900;
    const FLAT_CODE: usize = 0x1_1000;
    const MARK: u32 = 0x0012_3456;

    let (mut cpu, mut env) = machine(|a| {
        a.mov(ax, u32::from(CODE_SEGMENT))?;
        a.mov(ds, ax)?;
        a.lgdt(ptr(GDTR))?;
        a.mov(eax, cr0)?;
        a.or(al, 1)?;
        a.mov(cr0, eax)?;
        // jmp far 0x08:FLAT_CODE with a 32-bit offset
        a.db(&[0x66, 0xea, 0x00, 0x10, 0x01, 0x00, 0x08, 0x00])?;
        Ok(())
    });
    let descriptors: [u64; 4] = [
        0,
        0x00cf_9a00_0000_ffff, // 0x08: flat 32-bit code
        0x00cf_9200_0000_ffff, // 0x10: flat data
        0x0000_9a01_0000_ffff, // 0x18: 16-bit code at CODE_BASE
    ];
    for (i, descriptor) in descriptors.iter().enumerate() {
        env.ram[GDT + i * 8..GDT + i * 8 + 8].copy_from_slice(&descriptor.to_le_bytes());
    }
    let gdtr = CODE_BASE + GDTR as usize;
    env.ram[gdtr..gdtr + 2].copy_from_slice(&0x1fu16.to_le_bytes());
    env.ram[gdtr + 2..gdtr + 6].copy_from_slice(&(GDT as u32).to_le_bytes());

    let flat = assemble(32, FLAT_CODE as u64, |a| {
        a.mov(ax, 0x10)?;
        a.mov(ds, ax)?;
        a.mov(ss, ax)?;
        a.mov(esp, 0x9000)?;
        a.mov(dword_ptr(MARK), 0xcafe_f00du32)?;
        a.push(0x55)?;
        // jmp far 0x18:0x0040
        a.db(&[0xea, 0x40, 0x00, 0x00, 0x00, 0x18, 0x00])?;
        Ok(())
    });
    env.ram[FLAT_CODE..FLAT_CODE + flat.len()].copy_from_slice(&flat);

    let leave = assemble(16, 0x40, |a| {
        a.mov(eax, cr0)?;
        a.and(al, 0xfeu32)?;
        a.mov(cr0, eax)?;
        // jmp far CODE_SEGMENT:0x0060
        a.db(&[0xea, 0x60, 0x00, 0x00, 0x10])?;
        Ok(())
    });
    env.ram[CODE_BASE + 0x40..CODE_BASE + 0x40 + leave.len()].copy_from_slice(&leave);

    let real = assemble(16, 0x60, |a| {
        a.mov(ax, 0x2000)?;
        a.mov(es, ax)?;
        a.mov(byte_ptr(5).es(), 0x77)?;
        // DS was not reloaded, so it still reaches above 1 MiB.
        a.mov(esi, MARK)?;
        a.mov(ebx, dword_ptr(esi))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[CODE_BASE + 0x60..CODE_BASE + 0x60 + real.len()].copy_from_slice(&real);

    run_to_halt(&mut cpu, &mut env);
    assert!(!cpu.protected());
    assert_eq!(cpu.bitness(), 16);
    assert_eq!(reg32(&cpu, gpr::BX), 0xcafe_f00d);
    assert_eq!(env.ram[0x2_0005], 0x77);
    assert_eq!(
        &env.ram[0x8ffc..0x9000],
        [0x55, 0, 0, 0],
        "the 32-bit stack was used"
    );
    assert_eq!(cpu.seg[seg::DS].base, 0);
    assert_eq!(cpu.seg[seg::DS].limit, 0xffff_ffff);
    assert_eq!(cpu.seg[seg::ES].base, 0x2_0000);
    assert_eq!(cpu.seg[seg::CS].base, CODE_BASE as u64);
}

#[test]
fn software_and_external_interrupts() {
    let (mut cpu, mut env) = machine(|a| {
        a.stc()?;
        a.sti()?;
        a.int(0x21)?;
        a.mov(dx, ax)?;
        a.hlt()?; // woken by vector 0x70
        a.mov(cx, bx)?;
        a.hlt()?;
        // The INT 21h handler.
        a.mov(ax, 0x4321)?;
        a.pushf()?;
        a.pop(si)?;
        a.clc()?;
        a.iret()?;
        // The external interrupt handler.
        a.mov(bx, 0x7070)?;
        a.iret()?;
        Ok(())
    });
    // Find the handlers by their first instruction: mov ax/bx, imm16.
    let code = &env.ram[CODE_BASE..CODE_BASE + 0x40];
    let handler = code
        .windows(3)
        .position(|w| w == [0xb8, 0x21, 0x43])
        .unwrap() as u16;
    let external = code
        .windows(3)
        .position(|w| w == [0xbb, 0x70, 0x70])
        .unwrap() as u16;
    for (vector, offset) in [(0x21, handler), (0x70, external)] {
        env.ram[vector * 4..vector * 4 + 2].copy_from_slice(&offset.to_le_bytes());
        env.ram[vector * 4 + 2..vector * 4 + 4].copy_from_slice(&CODE_SEGMENT.to_le_bytes());
    }

    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::DX), 0x4321);
    // Inside the handler interrupts were off; IRET brought back IF and CF.
    assert_eq!(reg32(&cpu, gpr::SI) & IF, 0);
    assert_eq!(cpu.flags & (IF | CF), IF | CF);
    assert_eq!(reg32(&cpu, gpr::SP), 0x8000);

    assert!(cpu.interruptible());
    cpu.interrupt(&mut env, 0x70).unwrap();
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::CX), 0x7070);
}

#[test]
fn a_fault_leaves_the_instruction_unexecuted() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(ax, 0x1234)?;
        a.mov(cx, 0)?;
        a.push(ax)?;
        a.div(cx)?;
        a.hlt()?;
        a.hlt()?;
        Ok(())
    });
    // The handler is the second HLT.
    let code = &env.ram[CODE_BASE..CODE_BASE + 0x20];
    let handler = code.windows(2).position(|w| w == [0xf4, 0xf4]).unwrap() as u16 + 1;
    env.ram[..2].copy_from_slice(&handler.to_le_bytes());
    env.ram[2..4].copy_from_slice(&CODE_SEGMENT.to_le_bytes());
    for _ in 0..3 {
        cpu.step(&mut env).unwrap();
    }
    let before = cpu.clone();
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::DivideError)));
    assert_eq!(cpu, before);

    // Delivered, the fault returns to the DIV itself.
    cpu.deliver(&mut env, Fault::DivideError).unwrap();
    assert_eq!(cpu.ip, u64::from(handler));
    let frame = cpu.gpr[gpr::SP] as usize;
    assert_eq!(&env.ram[frame..frame + 2], (before.ip as u16).to_le_bytes());

    // A faulting MSR access and an instruction without semantics.
    let (mut cpu, mut env) = machine(|a| {
        a.mov(ecx, 0x10)?;
        a.rdmsr()?;
        a.wrmsr()?;
        Ok(())
    });
    cpu.step(&mut env).unwrap();
    cpu.step(&mut env).unwrap();
    assert_eq!(
        (reg32(&cpu, gpr::DX), reg32(&cpu, gpr::AX)),
        (0x1122_3344, 0x5566_7788)
    );
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );

    let (mut cpu, mut env) = machine(|a| a.fld1());
    let before = cpu.clone();
    assert!(matches!(cpu.step(&mut env), Err(Trap::Unimplemented(what)) if what.contains("fld1")));
    assert_eq!(cpu, before);
}

#[test]
fn long_mode_page_fault_swapgs_and_syscall_sysret() {
    use femu_x86::{Segment, Table};

    let mut env = Flat {
        ram: vec![0; 0x20_000],
        port_writes: Vec::new(),
    };
    let put_u64 = |ram: &mut [u8], addr: usize, val: u64| {
        ram[addr..addr + 8].copy_from_slice(&val.to_le_bytes());
    };

    // Identity-map 0..2 MiB with 2 MiB leaf page (Present | Writable | User).
    put_u64(&mut env.ram, 0x1000, 0x2000 | 0x7); // PML4[0] -> PDPT
    put_u64(&mut env.ram, 0x2000, 0x3000 | 0x7); // PDPT[0] -> PD
    put_u64(&mut env.ram, 0x3000, 0x87); // PD[0] -> 2 MiB identity

    // Code at 0x4000 (64-bit):
    //   0x4000: swapgs                  (0f 01 f8)
    //   0x4003: sysretq                 (48 0f 07)
    //   0x4010: mov rax, [0x200000]     (48 8b 04 25 00 00 20 00) -> #PF!
    //   0x4018: syscall                 (0f 05)
    //   0x4020: hlt                     (f4)
    env.ram[0x4000..0x4006].copy_from_slice(&[0x0f, 0x01, 0xf8, 0x48, 0x0f, 0x07]);
    env.ram[0x4010..0x401a]
        .copy_from_slice(&[0x48, 0x8b, 0x04, 0x25, 0x00, 0x00, 0x20, 0x00, 0x0f, 0x05]);
    env.ram[0x4020] = 0xf4;

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8005_0033;
    cpu.cr3 = 0x1000;
    cpu.cr4 = 0x20;
    cpu.efer = 0x0501; // LME | LMA | SCE
    cpu.seg[seg::CS] = Segment {
        selector: 0x10,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    cpu.gdtr = Table {
        base: 0x5000,
        limit: 0x3f,
    };
    cpu.star = (0x0010u64 << 32) | (0x0018u64 << 48);
    cpu.lstar = 0x4020;
    cpu.fmask = 0x200;
    cpu.seg[seg::GS].base = 0x1111_2222;
    cpu.kernel_gs_base = 0xaaaa_bbbb;
    cpu.gpr[gpr::CX] = 0x4010; // SYSRET RIP
    cpu.gpr[11] = 0x202; // SYSRET RFLAGS (IF=1)
    cpu.ip = 0x4000;

    // SWAPGS exchanges GS.base and KERNEL_GS_BASE.
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.seg[seg::GS].base, 0xaaaa_bbbb);
    assert_eq!(cpu.kernel_gs_base, 0x1111_2222);

    // SYSRETQ transitions to ring 3 at RCX (0x4010) with CS=0x2b, SS=0x23.
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.cpl(), 3);
    assert_eq!(cpu.ip, 0x4010);
    assert_eq!(cpu.seg[seg::CS].selector, 0x2b);
    assert_eq!(cpu.seg[seg::SS].selector, 0x23);

    // Accessing unmapped 0x20_0000 in ring 3 raises #PF with error=4 (user read, not present).
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0x20_0000,
            error: 4,
        }))
    );

    // SYSCALL returns to ring 0 at LSTAR (0x4020) and masks IF via FMASK.
    cpu.ip = 0x4018;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.cpl(), 0);
    assert_eq!(cpu.ip, 0x4020);
    assert_eq!(cpu.gpr[gpr::CX], 0x401a);
    assert_eq!(cpu.flags & 0x200, 0);
}
