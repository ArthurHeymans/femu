// SPDX-License-Identifier: MIT OR Apache-2.0
//! Bare-metal x86-64 host guest exercising ThinkPad T480 EC0 (`0x62`/`0x66`)
//! startup drain, `fstart`-adapted H8 identity read, and ACPI EC commands.
//!
//! Compiled directly with `rustc --target x86_64-unknown-none` by the
//! `ec0_host_exercise` example and executed on `femu_pc::test_board::TestBoard`.
//! Inline assembly is restricted to x86 port I/O (`in`/`out`), `cli; hlt`,
//! `lidt`/`sti`/`cli`, and the interrupt entry stubs.

#![no_std]
#![no_main]

use core::arch::{asm, global_asm};
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicU8, Ordering};

/// Fixed identity-mapped guest RAM address where [`ExerciseReport`] is written.
const REPORT_ADDR: usize = 0x0000_8000;
/// Report header magic (`"EC0R"` in little-endian).
const REPORT_MAGIC: u32 = 0x4543_3052;
const REPORT_VERSION: u32 = 1;

/// QEMU-compatible `isa-debug-exit` port provided by `femu_pc::TestBoard`.
const DEBUG_EXIT_PORT: u16 = 0x00f4;
/// COM1 transmit holding register provided by `femu_pc::TestBoard`.
const COM1_DATA_PORT: u16 = 0x03f8;

/// Standard ACPI EC0 data (`0x62`) and command/status (`0x66`) ports.
const EC0_PORTS: EcPorts = EcPorts::new(0x0062, 0x0066);

/// Bounded poll iterations per EC status wait (~1 us LPC I/O cycle each in femu).
const POLL_LIMIT: u32 = 50_000;
/// Bounded drain iterations for [`Ec::clear_out_queue`].
const CLEAR_QUEUE_LIMIT: u32 = 64;

/// Expected power-on startup handshake byte published by T480 EC0.
const EXPECTED_STARTUP_BYTE: u8 = 0x55;
/// ACPI EC Burst Enable acknowledge byte (ACPI specification section 12.3).
const BURST_ACK_BYTE: u8 = 0x90;

/// H8 EC RAM addresses (adapted from `fstart/crates/driver-lenovo/src/h8.rs`).
const H8_REG_USB_CONTROL: u8 = 0x3b;
const H8_USB_POWER_ENABLE_BIT: u8 = 1 << 4;
const H8_REG_BOOT_SEED: u8 = 0x8e;
const H8_REG_FUNC_SPEC_MINOR: u8 = 0xeb;
const H8_REG_FUNC_SPEC_MAJOR: u8 = 0xef;
const H8_BUILD_ID_BASE: u8 = 0xf0;
const H8_BUILD_ID_LEN: usize = 8;

/// SMBIOS OEM string layout from `fstart/crates/driver-lenovo/src/h8.rs`.
const OEM_PREFIX: &[u8] = b"IBM ThinkPad Embedded Controller -[";
const OEM_FIELD_LEN: usize = 17;
const OEM_LEN: usize = OEM_PREFIX.len() + OEM_FIELD_LEN + 2;

/// Typed exit code written to [`DEBUG_EXIT_PORT`] and [`ExerciseReport::exit_code`].
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum ExitStatus {
    Pass = 0,
    StartupTimeout = 1,
    UnexpectedStartupByte = 2,
    IdentityReadFailed = 3,
    InvalidOemString = 4,
    BootSeedReadFailed = 5,
    AcpiWriteFailed = 6,
    AcpiReadbackMismatch = 7,
    BurstEnableFailed = 8,
    UnexpectedBurstAck = 9,
    BurstReadFailed = 10,
    BurstReadMismatch = 11,
    BurstDisableFailed = 12,
    QueryFailed = 13,
    InterruptPhaseFailed = 14,
    Panic = 0xff,
}

/// Fixed-layout report copied into guest RAM at [`REPORT_ADDR`].
#[repr(C)]
struct ExerciseReport {
    magic: u32,
    version: u32,
    exit_code: u8,
    startup_byte: u8,
    boot_seed_8e: u8,
    spec_major: u8,
    spec_minor: u8,
    build_id: [u8; H8_BUILD_ID_LEN],
    usb_ctrl_before: u8,
    usb_ctrl_after: u8,
    burst_ack: u8,
    burst_seed_8e: u8,
    query_status_before: u8,
    query_code: u8,
    oem_valid: u8,
    oem_string: [u8; OEM_LEN],
    _pad: [u8; 2],
}

const _: () = assert!(core::mem::size_of::<ExerciseReport>() == 84);

impl ExerciseReport {
    const fn empty() -> Self {
        Self {
            magic: REPORT_MAGIC,
            version: REPORT_VERSION,
            exit_code: ExitStatus::Panic as u8,
            startup_byte: 0,
            boot_seed_8e: 0,
            spec_major: 0,
            spec_minor: 0,
            build_id: [0; H8_BUILD_ID_LEN],
            usb_ctrl_before: 0,
            usb_ctrl_after: 0,
            burst_ack: 0,
            burst_seed_8e: 0,
            query_status_before: 0,
            query_code: 0,
            oem_valid: 0,
            oem_string: [b' '; OEM_LEN],
            _pad: [0; 2],
        }
    }

    fn publish(&self) {
        // SAFETY: `REPORT_ADDR` is identity-mapped writable RAM reserved by the runner.
        unsafe {
            core::ptr::write_volatile(REPORT_ADDR as *mut ExerciseReport, *self);
        }
    }
}

impl Copy for ExerciseReport {}
impl Clone for ExerciseReport {
    fn clone(&self) -> Self {
        *self
    }
}

/// Interrupt-phase results, written at [`IRQ_REPORT_ADDR`].
#[repr(C)]
#[derive(Clone, Copy)]
struct IrqReport {
    magic: u32,
    status: u8,
    kbd_irqs: u8,
    kbd_len: u8,
    sci_irqs: u8,
    events_len: u8,
    unexpected: u8,
    _pad: [u8; 2],
    kbd: [u8; 8],
    events: [u8; 8],
}

const IRQ_REPORT_ADDR: usize = 0x0000_8100;
const IRQ_REPORT_MAGIC: u32 = 0x3151_5249; // "IRQ1"
const IDT_ADDR: usize = 0x0000_9000;
const MASTER_VECTOR_BASE: u8 = 0x20;
const SLAVE_VECTOR_BASE: u8 = 0x28;
const KBC_DATA_PORT: u16 = 0x0060;
const KBC_STATUS_CMD_PORT: u16 = 0x0064;
const STIMULUS_PORT: u16 = 0x00e0;
const GPE_STS_PORT: u16 = 0x00e4;
const GPE_EN_PORT: u16 = 0x00e5;
const IRQ_WAIT_LIMIT: u32 = 2_000_000;

struct Log {
    bytes: [AtomicU8; 8],
    len: AtomicU8,
    irqs: AtomicU8,
}

impl Log {
    const fn new() -> Self {
        Self {
            bytes: [const { AtomicU8::new(0) }; 8],
            len: AtomicU8::new(0),
            irqs: AtomicU8::new(0),
        }
    }

    fn push(&self, byte: u8) {
        let n = self.len.load(Ordering::Relaxed);
        if usize::from(n) < self.bytes.len() {
            self.bytes[usize::from(n)].store(byte, Ordering::Relaxed);
            self.len.store(n + 1, Ordering::Relaxed);
        }
    }

    fn snapshot(&self) -> ([u8; 8], u8) {
        (
            core::array::from_fn(|i| self.bytes[i].load(Ordering::Relaxed)),
            self.len.load(Ordering::Relaxed),
        )
    }

    fn contains(&self, byte: u8) -> bool {
        let (bytes, len) = self.snapshot();
        bytes[..usize::from(len)].contains(&byte)
    }
}

static KBD: Log = Log::new();
static EVENTS: Log = Log::new();
static UNEXPECTED: AtomicU8 = AtomicU8::new(0);
/// 0: the next SCI is left asserted through EOI; 1: waiting for the level-
/// triggered redelivery; 2: redelivered.
static SCI_HOLD: AtomicU8 = AtomicU8::new(0);

// Each stub saves the caller-saved registers, calls its handler, and
// returns with `iretq`. Entry leaves RSP 8 mod 16; nine pushes realign it.
macro_rules! interrupt_stub {
    ($name:literal, $handler:path) => {
        global_asm!(
            concat!(".global ", $name),
            concat!($name, ":"),
            "push rax", "push rcx", "push rdx", "push rsi", "push rdi",
            "push r8", "push r9", "push r10", "push r11",
            "cld",
            "call {handler}",
            "pop r11", "pop r10", "pop r9", "pop r8",
            "pop rdi", "pop rsi", "pop rdx", "pop rcx", "pop rax",
            "iretq",
            handler = sym $handler,
        );
    };
}

interrupt_stub!("irq1_entry", irq1_handler);
interrupt_stub!("sci_entry", sci_handler);
interrupt_stub!("unexpected_entry", unexpected_handler);
// A request withdrawn before acknowledge yields input 7: no EOI, no work.
// From the slave, the master still put IR2 in service and needs its EOI.
global_asm!(".global spurious_entry", "spurious_entry:", "iretq");
global_asm!(
    ".global slave_spurious_entry",
    "slave_spurious_entry:",
    "push rax",
    "mov al, 0x20",
    "out 0x20, al",
    "pop rax",
    "iretq",
);

unsafe extern "C" {
    fn irq1_entry();
    fn sci_entry();
    fn unexpected_entry();
    fn spurious_entry();
    fn slave_spurious_entry();
}

extern "C" fn irq1_handler() {
    KBD.irqs.fetch_add(1, Ordering::Relaxed);
    // SAFETY: KBC data port and master PIC command port at CPL0.
    unsafe {
        KBD.push(inb(KBC_DATA_PORT));
        outb(0x20, 0x20);
    }
}

/// ACPI OSPM's EC GPE path: clear the status, then run `QR_EC` until the
/// EC has no more events (ACPI 6.5 §12.3.5).
extern "C" fn sci_handler() {
    EVENTS.irqs.fetch_add(1, Ordering::Relaxed);
    // The first SCI returns with the GPE still set. Only a level-triggered
    // IRQ9 is delivered again after the EOI.
    if SCI_HOLD.load(Ordering::Relaxed) == 0 {
        SCI_HOLD.store(1, Ordering::Relaxed);
        // SAFETY: EOI to both PICs.
        unsafe {
            outb(0xa0, 0x20);
            outb(0x20, 0x20);
        }
        return;
    }
    SCI_HOLD.store(2, Ordering::Relaxed);
    // SAFETY: GPE status is write-one-to-clear; the PICs take a final EOI.
    unsafe { outb(GPE_STS_PORT, 1) };
    let ec = Ec::new(EC0_PORTS);
    for _ in 0..8 {
        match ec.query_raw() {
            Some(0) | None => break,
            Some(event) => EVENTS.push(event),
        }
    }
    unsafe {
        outb(0xa0, 0x20);
        outb(0x20, 0x20);
    }
}

extern "C" fn unexpected_handler() {
    UNEXPECTED.store(1, Ordering::Relaxed);
    halt_forever();
}

/// 64-bit interrupt gates: every vector unexpected except IRQ1 (0x21),
/// the SCI on IRQ9 (0x29) and the two spurious vectors.
fn load_idt() {
    let gate = |handler: unsafe extern "C" fn()| -> [u64; 2] {
        let at = handler as usize as u64;
        let low = (at & 0xffff) | 0x08 << 16 | 0x8e00 << 32 | (at >> 16 & 0xffff) << 48;
        [low, at >> 32]
    };
    for vector in 0u16..256 {
        let handler = match vector {
            0x21 => irq1_entry,
            0x29 => sci_entry,
            0x27 => spurious_entry,
            0x2f => slave_spurious_entry,
            _ => unexpected_entry,
        };
        let [low, high] = gate(handler);
        // SAFETY: the IDT page is identity-mapped RAM reserved by the runner.
        unsafe {
            let entry = (IDT_ADDR + usize::from(vector) * 16) as *mut u64;
            core::ptr::write_volatile(entry, low);
            core::ptr::write_volatile(entry.add(1), high);
        }
    }
    let idtr: [u16; 5] = {
        let base = IDT_ADDR as u64;
        [
            0x0fff,
            base as u16,
            (base >> 16) as u16,
            (base >> 32) as u16,
            (base >> 48) as u16,
        ]
    };
    // SAFETY: `idtr` describes the table written above.
    unsafe { asm!("lidt [{}]", in(reg) &idtr, options(readonly, nostack)) };
}

/// PC/AT 8259 initialization: vectors 0x20/0x28, slave on IRQ2, only the
/// keyboard (IRQ1), cascade and SCI (IRQ9) unmasked; IRQ9 level-triggered.
fn init_pics() {
    // SAFETY: PIC and ELCR ports are decoded by the board.
    unsafe {
        for (cmd, data, base, wiring) in [
            (0x20, 0x21, MASTER_VECTOR_BASE, 4),
            (0xa0, 0xa1, SLAVE_VECTOR_BASE, 2),
        ] {
            outb(cmd, 0x11);
            outb(data, base);
            outb(data, wiring);
            outb(data, 0x01);
        }
        outb(0x21, !0x06);
        outb(0xa1, !0x02);
        outb(0x4d1, 0x02);
    }
}

fn wait_until(done: impl Fn() -> bool) -> bool {
    for _ in 0..IRQ_WAIT_LIMIT {
        if done() {
            return true;
        }
        core::hint::spin_loop();
    }
    false
}

fn kbc_command(byte: u8) -> bool {
    // SAFETY: KBC status/command port; IBF is bit 1.
    let ready = wait_until(|| unsafe { inb(KBC_STATUS_CMD_PORT) } & 2 == 0);
    unsafe { outb(KBC_STATUS_CMD_PORT, byte) };
    ready
}

fn stimulus(code: u8) {
    // SAFETY: harness fixture port.
    unsafe { outb(STIMULUS_PORT, code) };
}

/// Interrupt phase: EC events arrive as SCIs and keys as IRQ1, with no
/// polling of the EC status by the main flow. Returns a nonzero step on
/// failure.
fn interrupt_phase(ec: &Ec) -> u8 {
    // ThinkPad H8 event enables as in the femu `Inputs` scenario.
    for (addr, value) in [(0x00, 0x02), (0x14, 0xc0), (0x15, 0x0c)] {
        if !ec.write(addr, value) {
            return 1;
        }
    }
    load_idt();
    init_pics();
    // SAFETY: GPE enable port; interrupts on once handlers are installed.
    unsafe {
        outb(GPE_EN_PORT, 1);
        asm!("sti", options(nomem, nostack));
    }
    // Step 5's polling QR_EC already took the startup event, so a GPE
    // latched before the enable may find an empty queue. Only new events count.
    stimulus(3); // AC unplugged with the lid open
    if !wait_until(|| EVENTS.contains(0x27)) {
        return 3;
    }
    if !kbc_command(0xae) {
        return 4;
    }
    stimulus(1);
    if !wait_until(|| KBD.len.load(Ordering::Relaxed) >= 1) {
        return 5;
    }
    stimulus(2);
    if !wait_until(|| KBD.len.load(Ordering::Relaxed) >= 3) {
        return 6;
    }
    // SAFETY: end of the phase.
    unsafe { asm!("cli", options(nomem, nostack)) };
    0
}

fn publish_irq_report(status: u8) {
    let (kbd, kbd_len) = KBD.snapshot();
    let (events, events_len) = EVENTS.snapshot();
    let report = IrqReport {
        magic: IRQ_REPORT_MAGIC,
        status,
        kbd_irqs: KBD.irqs.load(Ordering::Relaxed),
        kbd_len,
        sci_irqs: EVENTS.irqs.load(Ordering::Relaxed),
        events_len,
        unexpected: UNEXPECTED.load(Ordering::Relaxed),
        _pad: [SCI_HOLD.load(Ordering::Relaxed), 0],
        kbd,
        events,
    };
    // SAFETY: identity-mapped RAM reserved by the runner.
    unsafe { core::ptr::write_volatile(IRQ_REPORT_ADDR as *mut IrqReport, report) };
}

/// Read one byte from an x86 I/O port.
#[inline(always)]
unsafe fn inb(port: u16) -> u8 {
    let value: u8;
    // SAFETY: caller selects a board-decoded I/O port at CPL0.
    unsafe {
        asm!(
            "in al, dx",
            in("dx") port,
            out("al") value,
            options(nomem, nostack, preserves_flags),
        );
    }
    value
}

/// Write one byte to an x86 I/O port.
#[inline(always)]
unsafe fn outb(port: u16, value: u8) {
    // SAFETY: caller selects a board-decoded I/O port at CPL0.
    unsafe {
        asm!(
            "out dx, al",
            in("dx") port,
            in("al") value,
            options(nomem, nostack, preserves_flags),
        );
    }
}

/// Disable interrupts and halt the processor (`Stop::Halted` in `femu_pc`).
fn halt_forever() -> ! {
    loop {
        // SAFETY: CPL0 halt loop terminates the direct-boot test guest cleanly.
        unsafe {
            asm!("cli; hlt", options(nomem, nostack));
        }
    }
}

/// Emit ASCII diagnostics to `TestBoard`'s COM1 UART.
fn serial_write(bytes: &[u8]) {
    for &byte in bytes {
        // SAFETY: port `0x3f8` is `TestBoard`'s COM1 THR.
        unsafe { outb(COM1_DATA_PORT, byte) };
    }
}

fn finish(report: &mut ExerciseReport, status: ExitStatus) -> ! {
    report.exit_code = status as u8;
    report.publish();
    // SAFETY: port `0xf4` is `TestBoard`'s `isa-debug-exit` sink.
    unsafe { outb(DEBUG_EXIT_PORT, status as u8) };
    halt_forever();
}

/// Typed EC0 status register snapshot (ACPI specification section 12.2.1).
#[derive(Clone, Copy)]
struct EcStatus(u8);

impl EcStatus {
    const OUTPUT_FULL: u8 = 1 << 0;
    const INPUT_FULL: u8 = 1 << 1;

    const fn raw(self) -> u8 {
        self.0
    }

    const fn output_full(self) -> bool {
        (self.0 & Self::OUTPUT_FULL) != 0
    }

    const fn input_full(self) -> bool {
        (self.0 & Self::INPUT_FULL) != 0
    }

    const fn satisfies(self, condition: WaitCondition) -> bool {
        match condition {
            WaitCondition::InputEmpty => !self.input_full(),
            WaitCondition::OutputFull => self.output_full(),
        }
    }
}

/// Status condition awaited during an ACPI EC0 handshake.
#[derive(Clone, Copy)]
enum WaitCondition {
    InputEmpty,
    OutputFull,
}

/// ACPI-defined EC command encodings (adapted from `fstart/crates/driver-lenovo/src/ec.rs`).
#[derive(Clone, Copy)]
#[repr(u8)]
enum EcCommand {
    Read = 0x80,
    Write = 0x81,
    BurstEnable = 0x82,
    BurstDisable = 0x83,
    Query = 0x84,
}

/// Command/data I/O port pair for one EC channel.
#[derive(Clone, Copy)]
struct EcPorts {
    data: u16,
    command: u16,
}

impl EcPorts {
    const fn new(data: u16, command: u16) -> Self {
        Self { data, command }
    }
}

/// ACPI EC command/data transport with bounded polling (adapted from `fstart`).
#[derive(Clone, Copy)]
struct Ec {
    ports: EcPorts,
}

impl Ec {
    const fn new(ports: EcPorts) -> Self {
        Self { ports }
    }

    fn status(&self) -> EcStatus {
        // SAFETY: `ports.command` is EC0 status/command port `0x66`.
        EcStatus(unsafe { inb(self.ports.command) })
    }

    fn read_data(&self) -> u8 {
        // SAFETY: `ports.data` is EC0 data port `0x62`.
        unsafe { inb(self.ports.data) }
    }

    fn write_command(&self, command: EcCommand) {
        // SAFETY: `ports.command` is EC0 status/command port `0x66`.
        unsafe { outb(self.ports.command, command as u8) };
    }

    fn write_data(&self, data: u8) {
        // SAFETY: `ports.data` is EC0 data port `0x62`.
        unsafe { outb(self.ports.data, data) };
    }

    fn wait(&self, condition: WaitCondition) -> bool {
        for _ in 0..POLL_LIMIT {
            if self.status().satisfies(condition) {
                return true;
            }
        }
        false
    }

    fn command(&self, command: EcCommand) -> bool {
        if !self.wait(WaitCondition::InputEmpty) {
            return false;
        }
        self.write_command(command);
        true
    }

    fn send(&self, data: u8) -> bool {
        if !self.wait(WaitCondition::InputEmpty) {
            return false;
        }
        self.write_data(data);
        true
    }

    fn receive(&self) -> Option<u8> {
        if !self.wait(WaitCondition::OutputFull) {
            return None;
        }
        Some(self.read_data())
    }

    /// Bounded drain of any stale output bytes (adapted from `fstart` `Ec::clear_out_queue`).
    fn clear_out_queue(&self) {
        for _ in 0..CLEAR_QUEUE_LIMIT {
            if !self.status().output_full() {
                return;
            }
            let _ = self.read_data();
        }
    }

    /// `RD_EC (0x80)` transaction returning one EC RAM byte.
    fn read(&self, addr: u8) -> Option<u8> {
        if !self.command(EcCommand::Read) || !self.send(addr) {
            return None;
        }
        self.receive()
    }

    /// `WR_EC (0x81)` transaction writing one EC RAM byte and waiting for EC acceptance.
    fn write(&self, addr: u8, data: u8) -> bool {
        self.command(EcCommand::Write)
            && self.send(addr)
            && self.send(data)
            && self.wait(WaitCondition::InputEmpty)
    }

    /// Enter ACPI burst mode via `BE_EC (0x82)`, returning the acknowledge byte
    /// and a typestate token that owns `BD_EC (0x83)`.
    fn enter_burst(&self) -> Option<(u8, BurstSession<'_>)> {
        if !self.command(EcCommand::BurstEnable) {
            return None;
        }
        let ack = self.receive()?;
        Some((ack, BurstSession { ec: self }))
    }

    /// Issue an explicit ACPI `QR_EC (0x84)` query and read the reply byte.
    fn query_raw(&self) -> Option<u8> {
        if !self.command(EcCommand::Query) {
            return None;
        }
        self.receive()
    }
}

/// Typestate representing an active ACPI EC burst session entered via `BE_EC (0x82)`.
struct BurstSession<'a> {
    ec: &'a Ec,
}

impl BurstSession<'_> {
    fn read(&self, addr: u8) -> Option<u8> {
        self.ec.read(addr)
    }

    /// Consume the session and exit burst mode via `BD_EC (0x83)`.
    fn exit(self) -> bool {
        self.ec.command(EcCommand::BurstDisable) && self.ec.wait(WaitCondition::InputEmpty)
    }
}

/// `IBM ThinkPad Embedded Controller -[<build id>-<major>.<minor>]-`,
/// adapted directly from `fstart/crates/driver-lenovo/src/h8.rs`.
struct EcOemString([u8; OEM_LEN]);

impl EcOemString {
    fn new(build_id: [u8; H8_BUILD_ID_LEN], major: u8, minor: u8) -> Option<Self> {
        if !build_id.iter().all(|byte| (0x21..0x7f).contains(byte)) {
            return None;
        }
        let mut string = [b' '; OEM_LEN];
        let (prefix, rest) = string.split_at_mut(OEM_PREFIX.len());
        let (field, suffix) = rest.split_at_mut(OEM_FIELD_LEN);
        prefix.copy_from_slice(OEM_PREFIX);
        suffix.copy_from_slice(b"]-");
        field[..H8_BUILD_ID_LEN].copy_from_slice(&build_id);
        let mut at = H8_BUILD_ID_LEN;
        for (separator, value) in [(b'-', major), (b'.', minor)] {
            field[at] = separator;
            at += 1;
            let digits = [value / 100, value / 10 % 10, value % 10];
            let skip = if value >= 100 {
                0
            } else if value >= 10 {
                1
            } else {
                2
            };
            for &digit in &digits[skip..] {
                field[at] = b'0' + digit;
                at += 1;
            }
        }
        Some(Self(string))
    }

    fn as_bytes(&self) -> &[u8; OEM_LEN] {
        &self.0
    }
}

/// ThinkPad H8 identity and register helpers adapted from `fstart`.
struct H8 {
    channel: Ec,
}

impl H8 {
    const fn new(channel: Ec) -> Self {
        Self { channel }
    }

    /// Read the 8-byte build ID (`0xf0..=0xf7`) and spec major/minor (`0xef`/`0xeb`)
    /// matching `fstart`'s `H8::smbios_oem_string()`.
    fn read_identity(&self) -> Option<([u8; H8_BUILD_ID_LEN], u8, u8)> {
        let mut build_id = [0u8; H8_BUILD_ID_LEN];
        for (slot, index) in build_id.iter_mut().zip(H8_BUILD_ID_BASE..) {
            *slot = self.channel.read(index)?;
        }
        let major = self.channel.read(H8_REG_FUNC_SPEC_MAJOR)?;
        let minor = self.channel.read(H8_REG_FUNC_SPEC_MINOR)?;
        Some((build_id, major, minor))
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    let mut report = ExerciseReport::empty();
    serial_write(b"EC0 host guest panic\n");
    finish(&mut report, ExitStatus::Panic);
}

#[unsafe(no_mangle)]
pub extern "C" fn _start() -> ! {
    let mut report = ExerciseReport::empty();
    let ec = Ec::new(EC0_PORTS);
    let h8 = H8::new(ec);

    // 1. EC0 startup handshake: drain the power-on `0x55` byte published by the EC.
    let Some(startup) = ec.receive() else {
        finish(&mut report, ExitStatus::StartupTimeout);
    };
    report.startup_byte = startup;
    if startup != EXPECTED_STARTUP_BYTE {
        finish(&mut report, ExitStatus::UnexpectedStartupByte);
    }
    ec.clear_out_queue();

    // 2. Identity read via `fstart`'s H8 `smbios_oem_string()` sequence (`RD_EC 0x80`).
    let Some((build_id, major, minor)) = h8.read_identity() else {
        finish(&mut report, ExitStatus::IdentityReadFailed);
    };
    report.build_id = build_id;
    report.spec_major = major;
    report.spec_minor = minor;
    let Some(oem) = EcOemString::new(build_id, major, minor) else {
        finish(&mut report, ExitStatus::InvalidOemString);
    };
    report.oem_valid = 1;
    report.oem_string = *oem.as_bytes();

    let Some(seed) = ec.read(H8_REG_BOOT_SEED) else {
        finish(&mut report, ExitStatus::BootSeedReadFailed);
    };
    report.boot_seed_8e = seed;

    // 3. ACPI `WR_EC (0x81)` + `RD_EC (0x80)` RMW matching `H8::early_usb_power`.
    let Some(usb_before) = ec.read(H8_REG_USB_CONTROL) else {
        finish(&mut report, ExitStatus::AcpiWriteFailed);
    };
    report.usb_ctrl_before = usb_before;
    let expected_usb_after = usb_before | H8_USB_POWER_ENABLE_BIT;
    if !ec.write(H8_REG_USB_CONTROL, expected_usb_after) {
        finish(&mut report, ExitStatus::AcpiWriteFailed);
    }
    let Some(usb_after) = ec.read(H8_REG_USB_CONTROL) else {
        finish(&mut report, ExitStatus::AcpiReadbackMismatch);
    };
    report.usb_ctrl_after = usb_after;
    if usb_after != expected_usb_after {
        finish(&mut report, ExitStatus::AcpiReadbackMismatch);
    }

    // 4. ACPI `BE_EC (0x82)` -> burst `RD_EC (0x80)` -> `BD_EC (0x83)`.
    let Some((burst_ack, burst)) = ec.enter_burst() else {
        finish(&mut report, ExitStatus::BurstEnableFailed);
    };
    report.burst_ack = burst_ack;
    if burst_ack != BURST_ACK_BYTE {
        let _ = burst.exit();
        finish(&mut report, ExitStatus::UnexpectedBurstAck);
    }
    let Some(burst_seed) = burst.read(H8_REG_BOOT_SEED) else {
        let _ = burst.exit();
        finish(&mut report, ExitStatus::BurstReadFailed);
    };
    report.burst_seed_8e = burst_seed;
    if !burst.exit() {
        finish(&mut report, ExitStatus::BurstDisableFailed);
    }
    if burst_seed != seed {
        finish(&mut report, ExitStatus::BurstReadMismatch);
    }

    // 5. ACPI `QR_EC (0x84)` query command.
    report.query_status_before = ec.status().raw();
    let Some(query_code) = ec.query_raw() else {
        finish(&mut report, ExitStatus::QueryFailed);
    };
    report.query_code = query_code;

    // 6. Interrupt-driven EC events and keyboard input.
    let step = interrupt_phase(&ec);
    publish_irq_report(step);
    if step != 0 {
        finish(&mut report, ExitStatus::InterruptPhaseFailed);
    }

    serial_write(b"EC0 OK: ");
    serial_write(oem.as_bytes());
    serial_write(b"\n");
    finish(&mut report, ExitStatus::Pass);
}
