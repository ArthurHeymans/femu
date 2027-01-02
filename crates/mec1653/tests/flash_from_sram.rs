//! The EC updates its own flash: the host sends the data through EC0, the EC
//! keeps it in SRAM, and a routine running from SRAM erases and programs a
//! page. The guest is assembled with the ARC GNU toolchain, as the tests of
//! `femu-arc600` are: `ARC_GNU_ROOT=... cargo test -p femu-mec1653 -- --include-ignored`.

use std::path::{Path, PathBuf};
use std::process::Command;

use femu_mec1653::{Machine, Reset};

const PAGE: usize = 0x20000;
const UPDATE: [u8; 16] = *b"update from host";
const MS: u64 = 1_000_000;

/// Takes 16 bytes from EC0, then runs `routine` at `RUN_AT` to put them at
/// `TARGET`, and answers with the first byte there and the error bits of the
/// flash status.
const GUEST: &str = r#"
 .global _start, routine
_start:
 b reset
 .balign 0x200
reset:
 flag 0
 nop
 mov r1,0xff3110           ; LPC: 24 MHz handshake, activate
 mov r0,5
 st.di r0,[r1]
 mov r1,0xff3330
 mov r0,1
 stb.di r0,[r1]
 mov r1,0xff336c           ; open EC0 at 0x62/0x66
 mov r0,0x00628004
 st.di r0,[r1]
 mov r4,0x800100
 mov r5,16
1:
 mov r1,0xff0904
 ldb.di r0,[r1]
 bbit0 r0,1,1b             ; IBF
 mov r1,0xff0908
 ldb.di r0,[r1]
 stb.ab r0,[r4,1]
 sub.f r5,r5,1
 bne 1b
 mov r0,routine
 mov r1,0x800200
 mov r2,routine_end
2:
 ld.ab r3,[r0,4]
 st.ab r3,[r1,4]
 cmp r0,r2
 blo 2b
 mov r1,0xf0fc00           ; RAM_Select
 mov r0,1
 st.di r0,[r1]
 mov r1,RUN_AT
 jl [r1]
 mov r1,TARGET
 ldb r0,[r1]
 mov r1,0xff0900
 stb.di r0,[r1]
3:
 ldb.di r0,[r1,4]
 bbit1 r0,0,3b             ; OBF
 stb.di r6,[r1]
7:
 b 7b

 .balign 4
routine:
 mov r1,0xff3900
 mov r0,5                  ; Reg_Ctl_En, Boot_Lock
 st.di r0,[r1,0x10]
 mov r0,0x103              ; Reg_Ctl, erase
 st.di r0,[r1,8]
 mov r0,TARGET
 st.di r0,[r1,4]
4:
 ld.di r0,[r1,0xc]
 bbit1 r0,0,4b             ; Busy
 mov r0,0x100
 st.di r0,[r1,8]
 mov r0,0x106              ; Reg_Ctl, burst, program
 st.di r0,[r1,8]
 mov r0,TARGET
 st.di r0,[r1,4]
 mov r4,0x800100
 mov r5,4
5:
 ld.di r0,[r1,0xc]
 bbit1 r0,1,5b             ; Data_Full
 ld.ab r0,[r4,4]
 st.di r0,[r1]
 sub.f r5,r5,1
 bne 5b
6:
 ld.di r0,[r1,0xc]
 bbit1 r0,0,6b
 lsr r6,r0,8               ; errors
 mov r0,0x100
 st.di r0,[r1,8]
 mov r0,4                  ; back to the EC, Boot_Lock stays
 st.di r0,[r1,0x10]
 j [blink]
 .balign 4
routine_end:
"#;

fn run(tool: &Path, args: &[&str]) {
    let out = Command::new(tool).args(args).output().expect("run tool");
    assert!(
        out.status.success(),
        "{}: {}",
        tool.display(),
        String::from_utf8_lossy(&out.stderr)
    );
}

/// The guest, padded to the size of a real image.
fn guest(name: &str, run_at: &str, target: usize) -> Vec<u8> {
    let root = std::env::var_os("ARC_GNU_ROOT").expect("set ARC_GNU_ROOT to the ARC toolchain");
    let bin = PathBuf::from(root).join("bin");
    let dir = std::env::temp_dir().join(format!("femu-mec1653-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    let file = |ext: &str| dir.join(format!("guest.{ext}")).display().to_string();
    let (source, object, elf, raw) = (file("s"), file("o"), file("elf"), file("bin"));
    std::fs::write(&source, GUEST).expect("write source");
    run(
        &bin.join("arc-elf32-as"),
        &[
            "-mcpu=arc600",
            "-EL",
            "--defsym",
            &format!("TARGET={target}"),
            "-o",
            &object,
            &source,
        ],
    );
    run(
        &bin.join("arc-elf32-ld"),
        &[
            "-Ttext=0",
            "--defsym",
            &format!("RUN_AT={run_at}"),
            "-e",
            "_start",
            "-o",
            &elf,
            &object,
        ],
    );
    run(
        &bin.join("arc-elf32-objcopy"),
        &["-O", "binary", &elf, &raw],
    );
    let mut image = std::fs::read(&raw).expect("read guest");
    std::fs::remove_dir_all(&dir).expect("remove temp dir");
    image.resize(0x46000, 0xff);
    // Old contents of the page under test.
    image[PAGE..PAGE + 2048].fill(0x5a);
    image
}

fn send_update(m: &mut Machine) {
    for byte in UPDATE {
        let next = m.now_ns() + MS / 10;
        m.advance_to(next).expect("guest runs");
        m.outb(0x62, byte).expect("EC0 takes the byte");
    }
}

/// The guest finished: the byte at its target, and the flash's errors.
fn answer(m: &mut Machine) -> (u8, u8) {
    let mut byte = || {
        for _ in 0..500 {
            if m.inb(0x66).expect("EC0 open") & 1 != 0 {
                return m.inb(0x62).expect("EC0 open");
            }
            m.advance_to(m.now_ns() + MS / 10).expect("guest runs");
        }
        panic!("no answer");
    };
    (byte(), byte())
}

/// PROTECT_ERR, bit 10 of the status.
const PROTECTED: u8 = 1 << 2;

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn the_ec_programs_an_update_while_running_from_sram() {
    let image = guest("update", "0x60200", PAGE);
    let mut m = Machine::new(image.clone()).expect("machine");
    send_update(&mut m);
    let sent = m.now_ns();
    assert_eq!(answer(&mut m), (UPDATE[0], 0));
    assert!(m.now_ns() - sent >= 5 * MS, "erase took no time");
    let mut want = image;
    want[PAGE..PAGE + 2048].fill(0xff);
    want[PAGE..PAGE + 16].copy_from_slice(&UPDATE);
    assert!(m.flash() == want, "flash differs outside the update");
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn the_same_routine_cannot_run_from_flash() {
    let mut m = Machine::new(guest("flash", "routine", PAGE)).expect("machine");
    send_update(&mut m);
    let error = m.advance_to(m.now_ns() + 50 * MS).expect_err("ran on");
    assert!(error.contains("registers own the flash"), "{error}");
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn a_reset_during_the_erase_ruins_only_that_page() {
    let image = guest("reset", "0x60200", PAGE);
    let mut m = Machine::new(image.clone()).expect("machine");
    send_update(&mut m);
    m.advance_to(m.now_ns() + 2 * MS).expect("guest runs");
    m.reset(Reset::External);
    let page = &m.flash()[PAGE..PAGE + 2048];
    assert!(page != &image[PAGE..PAGE + 2048] && page.iter().any(|b| *b != 0xff));
    assert!(m.flash()[..PAGE] == image[..PAGE]);
    assert!(m.flash()[PAGE + 2048..] == image[PAGE + 2048..]);
    // The code is intact, so the host can send the update again.
    send_update(&mut m);
    assert_eq!(answer(&mut m), (UPDATE[0], 0));
    assert_eq!(m.flash()[PAGE..PAGE + 16], UPDATE);
}

#[test]
#[ignore = "requires ARC_GNU_ROOT"]
fn boot_lock_keeps_the_first_4_kib() {
    let image = guest("boot", "0x60200", 0x800);
    let mut m = Machine::new(image.clone()).expect("machine");
    send_update(&mut m);
    assert_eq!(answer(&mut m), (image[0x800], PROTECTED));
    assert!(m.flash() == image);
}
