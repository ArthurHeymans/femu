//! Cortex-A7 (ARMv7-A), Thumb-2, and VFPv4-D16 interpreter tests assembled with `llvm-mc`.

use std::io::Write;
use std::process::{Command, Stdio};

use femu_arm::cp15::SCTLR_M;
use femu_arm::{Cpu, Env, Mode};
use femu_bus::Width;

fn assemble_v7(asm: &str, thumb: bool) -> Vec<u8> {
    let mut header = String::from(".syntax unified\n.arch armv7-a\n.fpu vfpv4-d16\n");
    if thumb {
        header.push_str(".thumb\n");
    } else {
        header.push_str(".arm\n");
    }
    header.push_str(asm);
    header.push('\n');

    let mut child = Command::new("llvm-mc")
        .args([
            "-triple=armv7a-none-eabi",
            "-show-encoding",
            "-filetype=asm",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("llvm-mc must be installed (use nix-shell -p llvm)");
    child
        .stdin
        .take()
        .unwrap()
        .write_all(header.as_bytes())
        .unwrap();
    let out = child.wait_with_output().unwrap();
    assert!(
        out.status.success(),
        "llvm-mc failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let mut bytes = Vec::new();
    for line in String::from_utf8_lossy(&out.stdout).lines() {
        if let Some(pos) = line.find("encoding: [") {
            let rest = &line[pos + 11..];
            if let Some(end) = rest.find(']') {
                for tok in rest[..end].split(',') {
                    let t = tok.trim();
                    if let Some(hex) = t.strip_prefix("0x") {
                        bytes.push(u8::from_str_radix(hex, 16).unwrap());
                    }
                }
            }
        }
    }
    bytes
}

struct FlatMem {
    ram: Vec<u8>,
}

impl FlatMem {
    fn new(size: usize) -> Self {
        Self { ram: vec![0; size] }
    }

    fn load(&mut self, addr: u32, bytes: &[u8]) {
        let off = addr as usize;
        self.ram[off..off + bytes.len()].copy_from_slice(bytes);
    }

    fn write_u32(&mut self, addr: u32, val: u32) {
        self.load(addr, &val.to_le_bytes());
    }
}

impl Env for FlatMem {
    fn read_phys(&mut self, addr: u32, width: Width) -> u32 {
        let off = addr as usize;
        match width {
            Width::B1 => u32::from(self.ram[off]),
            Width::B2 => u32::from(u16::from_le_bytes([self.ram[off], self.ram[off + 1]])),
            Width::B4 => u32::from_le_bytes(self.ram[off..off + 4].try_into().unwrap()),
            Width::B8 => unreachable!(),
        }
    }

    fn write_phys(&mut self, addr: u32, width: Width, value: u32) {
        let off = addr as usize;
        match width {
            Width::B1 => self.ram[off] = value as u8,
            Width::B2 => self.ram[off..off + 2].copy_from_slice(&(value as u16).to_le_bytes()),
            Width::B4 => self.ram[off..off + 4].copy_from_slice(&value.to_le_bytes()),
            Width::B8 => unreachable!(),
        }
    }

    fn fetch_phys(&mut self, addr: u32, width: Width) -> Option<u32> {
        let off = addr as usize;
        if off + width.bytes() as usize > self.ram.len() {
            return None;
        }
        Some(self.read_phys(addr, width))
    }
}

fn enable_vfp(cpu: &mut Cpu) {
    cpu.cp15.cpacr = 0x00f0_0000;
    cpu.vfp.fpexc = 1 << 30;
}

#[test]
fn vfp_vfnma_and_vfnms_match_arm_spec() {
    let code = assemble_v7(
        "
        vfnma.f64 d0, d1, d2
        vfnms.f64 d3, d1, d2
        ",
        false,
    );
    let mut mem = FlatMem::new(0x10000);
    mem.load(0x1000, &code);
    let mut cpu = Cpu::reset_cortex_a7(0x4046_0000);
    enable_vfp(&mut cpu);
    cpu.r[15] = 0x1000;
    cpu.vfp.set_f64(0, 10.0);
    cpu.vfp.set_f64(1, 2.0);
    cpu.vfp.set_f64(2, 3.0);
    cpu.vfp.set_f64(3, 10.0);

    cpu.step(&mut mem).unwrap();
    cpu.step(&mut mem).unwrap();

    // VFNMA: -(10 + 2*3) = -16; VFNMS: -10 + 2*3 = -4
    assert_eq!(cpu.vfp.f64(0), -16.0);
    assert_eq!(cpu.vfp.f64(3), -4.0);
}

#[test]
fn vfp_vldr_page_fault_takes_data_abort() {
    let code = assemble_v7("vldr d0, [r0]", false);
    let mut mem = FlatMem::new(0x20000);
    mem.load(0x1000, &code);
    // Identity-map section 0 (0x0000_0000..0x0010_0000) only; leave 0x1000_0000 unmapped.
    let l1 = 0x4000u32;
    mem.write_u32(l1, 0x0000_0c02); // Section 0, AP=RW, domain 0
    let mut cpu = Cpu::reset_cortex_a7(0x4046_0000);
    enable_vfp(&mut cpu);
    cpu.cp15.ttbr0 = l1;
    cpu.cp15.dacr = 0x3;
    cpu.cp15.sctlr |= SCTLR_M;
    cpu.r[0] = 0x1000_0000; // unmapped
    cpu.r[15] = 0x1000;

    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.mode(), Mode::Abort);
    assert_eq!(cpu.r[15], 0x0000_0010); // Data Abort vector
    assert_eq!(cpu.cp15.dfar, 0x1000_0000);
}

#[test]
fn thumb2_ldrex_strex_and_ldrd_post_index() {
    let code = assemble_v7(
        "
        ldrex r0, [r1]
        strex r2, r3, [r1]
        ldrd r4, r5, [r6], #-8
        ",
        true,
    );
    let mut mem = FlatMem::new(0x10000);
    mem.load(0x1000, &code);
    mem.write_u32(0x2000, 0x1122_3344);
    mem.write_u32(0x2010, 0xaaaa_bbbb);
    mem.write_u32(0x2014, 0xcccc_dddd);

    let mut cpu = Cpu::reset_cortex_a7(0x4046_0000);
    cpu.cpsr |= 1 << 5; // Thumb
    cpu.r[15] = 0x1000;
    cpu.r[1] = 0x2000;
    cpu.r[3] = 0x5566_7788;
    cpu.r[6] = 0x2010;

    for _ in 0..3 {
        cpu.step(&mut mem).unwrap();
    }
    assert_eq!(cpu.r[0], 0x1122_3344);
    assert_eq!(cpu.r[2], 0); // STREX succeeded
    assert_eq!(mem.read_phys(0x2000, Width::B4), 0x5566_7788);
    assert_eq!(cpu.r[4], 0xaaaa_bbbb);
    assert_eq!(cpu.r[5], 0xcccc_dddd);
    assert_eq!(cpu.r[6], 0x2008); // post-indexed by -8
}

#[test]
fn thumb2_msr_preserves_t_bit_and_cps_updates_masks() {
    let code = assemble_v7(
        "
        mrs r0, cpsr
        msr cpsr_c, r1
        cpsie i
        ",
        true,
    );
    let mut mem = FlatMem::new(0x10000);
    mem.load(0x1000, &code);
    let mut cpu = Cpu::reset_cortex_a7(0x4046_0000);
    cpu.cpsr |= 1 << 5; // Thumb
    cpu.r[15] = 0x1000;
    cpu.r[1] = 0x0000_00df; // System mode, I+F masked, T=0

    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.r[0] & (1 << 5), 0); // MRS reads T=0
    cpu.step(&mut mem).unwrap();
    assert!(cpu.is_thumb()); // MSR must not clear T
    assert_eq!(cpu.mode(), Mode::System);
    cpu.step(&mut mem).unwrap();
    assert_eq!(cpu.cpsr & (1 << 7), 0); // CPSIE I cleared I mask
}

#[test]
fn thumb2_ssat16_usat16_and_uadd8_sel() {
    let code = assemble_v7(
        "
        ssat16 r1, #8, r0
        usat16 r2, #8, r0
        uadd8 r4, r3, r5
        sel r6, r3, r5
        ",
        true,
    );
    let mut mem = FlatMem::new(0x10000);
    mem.load(0x1000, &code);
    let mut cpu = Cpu::reset_cortex_a7(0x4046_0000);
    cpu.cpsr |= 1 << 5;
    cpu.r[15] = 0x1000;
    cpu.r[0] = 0xfe00_0200; // hi = -512, lo = +512
    cpu.r[3] = 0x01_00_ff_02;
    cpu.r[5] = 0xff_01_02_03;

    for _ in 0..4 {
        cpu.step(&mut mem).unwrap();
    }
    // SSAT16 #8: hi -> -128 (0xff80), lo -> +127 (0x007f)
    assert_eq!(cpu.r[1], 0xff80_007f);
    // USAT16 #8: hi -> 0 (0x0000), lo -> 255 (0x00ff)
    assert_eq!(cpu.r[2], 0x0000_00ff);
    // UADD8: byte3=0x100 (GE3=1), byte2=0x01 (GE2=0), byte1=0x101 (GE1=1), byte0=0x05 (GE0=0)
    assert_eq!(cpu.r[4], 0x00_01_01_05);
    assert_eq!(cpu.r[6], 0x01_01_ff_03);
}

/// A kernel built as Thumb-2 sets `SCTLR.TE` and returns with both instructions.
#[test]
fn thumb2_kernel_takes_and_returns_from_exceptions() {
    let handler = assemble_v7("subs pc, lr, #0", true);
    let second = assemble_v7("rfeia sp!", true);
    let svc = assemble_v7("svc #0\nudf #0", true);
    let mut mem = FlatMem::new(0x10000);
    mem.load(0x1000, &svc);
    // The vectors of SVC and undefined instructions
    mem.load(0x08, &handler);
    mem.load(0x04, &second);
    let mut cpu = Cpu::reset_cortex_a7(0x4046_0000);
    cpu.cp15.sctlr |= femu_arm::cp15::SCTLR_TE;
    cpu.cpsr = cpu.cpsr & !0x1f | 0x1f | 1 << 5; // System mode, Thumb
    cpu.r[15] = 0x1000;

    cpu.step(&mut mem).unwrap();
    assert_eq!(
        (cpu.mode(), cpu.is_thumb(), cpu.r[15]),
        (Mode::Svc, true, 0x08)
    );
    // Linux returns to addresses with the Thumb bit set.
    cpu.r[14] |= 1;
    cpu.step(&mut mem).unwrap();
    assert_eq!((cpu.mode(), cpu.r[15]), (Mode::System, 0x1002));

    cpu.step(&mut mem).unwrap();
    assert_eq!((cpu.mode(), cpu.r[15]), (Mode::Undef, 0x04));
    mem.write_u32(0x2000, 0x1000);
    mem.write_u32(0x2004, cpu.spsr());
    cpu.r[13] = 0x2000;
    cpu.step(&mut mem).unwrap();
    assert_eq!(
        (cpu.mode(), cpu.is_thumb(), cpu.r[15]),
        (Mode::System, true, 0x1000)
    );
}
