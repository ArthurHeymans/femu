//! What the host and the user see of the keyboard, hotkeys, LEDs, backlight
//! and ClickPad in S0. The expectations are N24HT37W's behavior, and the
//! profile runs on any image, so stock passing it checks the expectations.

use std::cell::RefCell;
use std::rc::Rc;
use std::thread;

use femu_mec1653::pd::Adapter;
use femu_mec1653::{Fill, LedState, Machine, Ps2Device};
use femu_pc::i8042::{AuxDevice, AuxDeviceKind, AuxFaults, SynapticsConfig};

use crate::ec0::{ec_read, ec_write, next_event};
use crate::{BUTTON, MS, advance, exploring, in_s0, run_for, settle, settle_or};

/// Keyboard coordinate of `-HOTKEY`, the Fn key.
const FN: (u8, u8) = (15, 15);
/// EC RAM (coreboot src/ec/lenovo/h8/h8.h).
const CONFIG0: u8 = 0x00;
const CONFIG3: u8 = 0x03;
const LED_CONTROL: u8 = 0x0c;
const BACKLIGHT: u8 = 0x0d;
const EVENT_MASK: u8 = 0x10;
const VOLUME: u8 = 0x30;
const FN_LOCK: u8 = 0x3b;
/// H8_VOLUME_CONTROL_MUTE.
const MUTE: u8 = 0x40;
/// Config 3: the EC handles the mute key itself.
const EC_MUTE: u8 = 0x20;
/// As read from a T480 running fstart.
const CONFIG: [u8; 4] = [0xa6, 0x05, 0xa8, 0xc4];
/// Events that keys post. The EC posts others by itself, for the battery,
/// temperatures and more, which differ with the fill; they are not checked.
fn is_key_event(event: u8) -> bool {
    matches!(event, 0x13..=0x16 | 0x1f | 0x43 | 0x60..=0x6b | 0x74)
}

/// Octal GPIOs of NM-B501 sheet 55.
const LED_MICMUTE: u32 = 0o024;
const LED_FNLOCK: u32 = 0o034;
const LED_MUTE: u32 = 0o035;
const LED_CAPSLOCK: u32 = 0o221;
const LED_AC_CON: u32 = 0o225;
const LED_AC_CHG: u32 = 0o226;

/// An output: GPIO, net, and the level in S5, S3 and S0 (`None`: not driven).
type Output = (u32, &'static str, [Option<bool>; 3]);

/// What the board needs from the EC besides its rails, lid open and on a
/// USB-PD adapter. Nets are from NM-B501 sheets 55 to 57.
const OUTPUTS: [Output; 17] = {
    const LOW: Option<bool> = Some(false);
    const HIGH: Option<bool> = Some(true);
    [
        (0o015, "AOU_SEL1", [None, HIGH, HIGH]),
        (0o016, "AOU_SEL2", [None, LOW, LOW]),
        (0o022, "AC_PRESENT", [HIGH, HIGH, HIGH]),
        (0o052, "-LID_CLOSE_EC", [None, None, HIGH]),
        (0o056, "-USBC_USB2_BUS_EN", [LOW, LOW, LOW]),
        (0o133, "TP4_RESET", [None, None, LOW]),
        (0o134, "PAD_DISABLE", [None, None, LOW]),
        (0o144, "BACKLIGHT_ON", [None, None, HIGH]),
        (0o145, "BDC_ON", [LOW, LOW, LOW]),
        (0o147, "-WLAN_RF_KILL", [LOW, LOW, LOW]),
        (0o166, "-BEEP_ENABLE", [None, None, LOW]),
        (0o173, "USB_ON1", [HIGH, HIGH, HIGH]),
        (0o174, "USB_ON2", [LOW, HIGH, HIGH]),
        (0o210, "-TBT_USB2_BUS_EN", [LOW, LOW, LOW]),
        (0o215, "-TBT_RESET_EC", [HIGH, HIGH, HIGH]),
        (0o217, "-EC_SLP_LAN", [HIGH, HIGH, HIGH]),
        (LED_MUTE, "-LED_MUTE", [None, None, HIGH]),
    ]
};

/// A key, and what the host gets from it.
#[derive(Clone, Copy)]
struct Key {
    col: u8,
    row: u8,
    /// Port 0x60 on press and on release.
    make: &'static [u8],
    release: &'static [u8],
    events: &'static [u8],
}

const fn scan(col: u8, row: u8, make: &'static [u8], release: &'static [u8]) -> Key {
    Key {
        col,
        row,
        make,
        release,
        events: &[],
    }
}

const fn event(col: u8, row: u8, events: &'static [u8]) -> Key {
    Key {
        col,
        row,
        make: &[],
        release: &[],
        events,
    }
}

/// The F row without Fn.
const HOTKEYS: [Key; 12] = [
    scan(1, 0, &[0xe0, 0x23], &[0xe0, 0xf0, 0x23]), // F1 mute
    scan(2, 0, &[0xe0, 0x21], &[0xe0, 0xf0, 0x21]), // F2 volume down
    scan(2, 3, &[0xe0, 0x32], &[0xe0, 0xf0, 0x32]), // F3 volume up
    event(2, 5, &[0x6a]),                           // F4 microphone mute
    event(8, 5, &[0x15]),                           // F5 darker
    event(5, 5, &[0x14]),                           // F6 brighter
    event(6, 3, &[0x16]),                           // F7 displays
    event(6, 0, &[0x64]),                           // F8 wireless
    event(8, 0, &[0x66]),                           // F9 settings
    event(8, 1, &[0x60]),                           // F10
    event(10, 1, &[0x61]),                          // F11
    event(9, 1, &[0x62]),                           // F12
];

/// The F row with Fn: F1 to F12 in scan code set 2.
const F_KEYS: [Key; 12] = [
    scan(1, 0, &[0x05], &[0xf0, 0x05]),
    scan(2, 0, &[0x06], &[0xf0, 0x06]),
    scan(2, 3, &[0x04], &[0xf0, 0x04]),
    scan(2, 5, &[0x0c], &[0xf0, 0x0c]),
    scan(8, 5, &[0x03], &[0xf0, 0x03]),
    scan(5, 5, &[0x0b], &[0xf0, 0x0b]),
    scan(6, 3, &[0x83], &[0xf0, 0x83]),
    scan(6, 0, &[0x0a], &[0xf0, 0x0a]),
    scan(8, 0, &[0x01], &[0xf0, 0x01]),
    scan(8, 1, &[0x09], &[0xf0, 0x09]),
    scan(10, 1, &[0x78], &[0xf0, 0x78]),
    scan(9, 1, &[0x07], &[0xf0, 0x07]),
];

/// Other keys with Fn.
const FN_KEYS: [Key; 15] = [
    event(0, 3, &[0x63]),                                               // Tab
    event(2, 4, &[0x6b]),                                               // D
    event(3, 1, &[0x13]),                                               // 4: sleep
    event(8, 7, &[0x1f]),                                               // Space: backlight
    event(13, 1, &[0x65]),                                              // PrtSc
    scan(1, 4, &[0x11, 0x84], &[0xf0, 0x11, 0xf0, 0x84]),               // S: SysRq
    scan(3, 7, &[0x14, 0xe0, 0x7e, 0xe0, 0xf0, 0x7e, 0xf0, 0x14], &[]), // B: Break
    scan(5, 4, &[0x7e], &[0xf0, 0x7e]),                                 // K: ScrLk
    scan(7, 2, &[0xe1, 0x14, 0x77, 0xe1, 0xf0, 0x14, 0xf0, 0x77], &[]), // P: Pause
    scan(9, 7, &[0xe0, 0x69], &[0xe0, 0xf0, 0x69]),                     // Right: End
    scan(12, 1, &[0xe0, 0x70], &[0xe0, 0xf0, 0x70]),                    // End: Insert
    scan(12, 7, &[0xe0, 0x6c], &[0xe0, 0xf0, 0x6c]),                    // Left: Home
    scan(14, 3, &[0x12], &[0xf0, 0x12]),                                // Shift stays
    scan(0, 0, &[], &[]),                                               // nothing
    scan(4, 4, &[], &[]),                                               // nothing
];

/// The ClickPad, and the commands it got.
struct ClickPad(Rc<RefCell<AuxDevice>>);

impl Ps2Device for ClickPad {
    fn command(&mut self, byte: u8) -> Vec<u8> {
        self.0.borrow_mut().handle_byte(byte)
    }

    fn poll(&mut self) -> Vec<u8> {
        self.0.borrow_mut().take_pending_bytes()
    }
}

/// A pad that moves without a pause between F4 and F5.
struct Streaming(Rc<RefCell<Vec<u8>>>);

impl Ps2Device for Streaming {
    fn command(&mut self, byte: u8) -> Vec<u8> {
        self.0.borrow_mut().push(byte);
        vec![0xfa]
    }

    fn poll(&mut self) -> Vec<u8> {
        match self.0.borrow().last() {
            Some(0xf4) => vec![0x08, 0x01, 0x00],
            _ => Vec::new(),
        }
    }
}

fn aux_device(faults: AuxFaults) -> Rc<RefCell<AuxDevice>> {
    Rc::new(RefCell::new(AuxDevice::new(
        AuxDeviceKind::Synaptics(SynapticsConfig {
            clickpad: true,
            ..SynapticsConfig::default()
        }),
        faults,
    )))
}

pub fn run(flash: &[u8]) -> Result<(), String> {
    thread::scope(|scope| {
        let runs = [Fill::Zeros, Fill::Ones]
            .map(|fill| {
                [
                    ("S0", profile as fn(&[u8], Fill) -> Result<(), String>),
                    ("silent ClickPad", silent_clickpad),
                    ("streaming ClickPad", streaming_clickpad),
                    ("no backlight", no_backlight),
                    ("board outputs", outputs),
                ]
                .map(|(name, check)| (name, fill, scope.spawn(move || check(flash, fill))))
            })
            .into_iter()
            .flatten();
        for (name, fill, run) in runs {
            run.join()
                .map_err(|_| format!("{name} {fill:?} panicked"))?
                .map_err(|e| format!("{name} {fill:?}: {e}"))?;
        }
        Ok::<_, String>(())
    })?;
    println!("peripherals: keys, events, LEDs, backlight and ClickPad match stock");
    Ok(())
}

/// Power on and wait out stock's 2.5 s lamp test, then set up EC0 and the
/// 8042 as firmware does.
fn boot(flash: &[u8], fill: Fill, setup: impl FnOnce(&mut Machine)) -> Result<Machine, String> {
    let mut m = exploring(flash, fill)?;
    setup(&mut m);
    advance(&mut m, 40 * MS)?;
    m.power().wake(0, BUTTON);
    advance(&mut m, 2_700 * MS)?;
    ensure!(in_s0(&mut m), "not in S0");
    ensure_eq!(m.inb(0x62)?, 0x55, "EC0 greeting");
    for mask in EVENT_MASK..EVENT_MASK + 16 {
        ec_write(&mut m, mask, 0xff)?;
    }
    for (offset, value) in (0..).zip(CONFIG) {
        ec_write(&mut m, offset, value)?;
    }
    // Stock leaves a 0x55 here unasked.
    while m.inb(0x64)? & 1 != 0 {
        m.inb(0x60)?;
        run_for(&mut m, 5 * MS)?;
    }
    command(&mut m, 0xaa)?;
    // The controller answers this one without interrupts: they are still off.
    run_for(&mut m, 40 * MS)?;
    let mut replies = Vec::new();
    while m.inb(0x64)? & 1 != 0 {
        replies.push(m.inb(0x60)?);
        run_for(&mut m, 5 * MS)?;
    }
    ensure_eq!(replies, [0x55], "8042 self-test");
    // Both interrupts on, no translation; then the keyboard and aux ports.
    command(&mut m, 0x60)?;
    data(&mut m, 0x07)?;
    command(&mut m, 0xae)?;
    command(&mut m, 0xa8)?;
    read_port(&mut m, 40)?;
    data(&mut m, 0xf4)?;
    ensure_eq!(read_port(&mut m, 40)?, [0xfa], "keyboard enable");
    events(&mut m)?;
    Ok(m)
}

fn write_8042(m: &mut Machine, port: u16, value: u8) -> Result<(), String> {
    settle_or(
        m,
        20 * MS,
        |m| m.inb(0x64).is_ok_and(|s| s & 2 == 0),
        "8042 input buffer stays full",
    )?;
    m.outb(port, value)
}

fn command(m: &mut Machine, value: u8) -> Result<(), String> {
    write_8042(m, 0x64, value)
}

fn data(m: &mut Machine, value: u8) -> Result<(), String> {
    write_8042(m, 0x60, value)
}

/// Bytes from port 0x60 over `ms`, with whether each came from the ClickPad.
/// Each has to raise its own host interrupt, IRQ 1 or 12.
fn read_sources(m: &mut Machine, ms: u64) -> Result<Vec<(bool, u8)>, String> {
    let end = m.now_ns() + ms * MS;
    let mut bytes = Vec::new();
    while m.now_ns() < end {
        run_for(m, 50_000)?;
        let status = m.inb(0x64)?;
        if status & 1 != 0 {
            let aux = status & 0x20 != 0;
            ensure_eq!(m.keyboard_irqs(), (!aux, aux), "IRQ 1 and 12, AUX {aux}");
            bytes.push((aux, m.inb(0x60)?));
        }
    }
    Ok(bytes)
}

/// Bytes from the keyboard or the controller, none from the ClickPad.
fn read_port(m: &mut Machine, ms: u64) -> Result<Vec<u8>, String> {
    let bytes = read_sources(m, ms)?;
    ensure!(bytes.iter().all(|(aux, _)| !aux), "AUX byte: {bytes:x?}");
    Ok(bytes.into_iter().map(|(_, b)| b).collect())
}

/// A byte to the ClickPad and its answer.
fn clickpad(m: &mut Machine, value: u8) -> Result<Vec<u8>, String> {
    command(m, 0xd4)?;
    data(m, value)?;
    let reply = read_sources(m, 60)?;
    ensure!(
        reply.iter().all(|&(aux, _)| aux),
        "{value:#x} answered as keyboard data: {reply:x?}"
    );
    Ok(reply.into_iter().map(|(_, b)| b).collect())
}

/// Query events as Linux does, while SCI_EVT asks for it. The EC may take a
/// few milliseconds to offer the next one.
fn events(m: &mut Machine) -> Result<Vec<u8>, String> {
    let mut events = Vec::new();
    for _ in 0..64 {
        if !settle(m, 10 * MS, |m| m.inb(0x66).is_ok_and(|s| s & 0x20 != 0))? {
            return Ok(events);
        }
        let event = next_event(m)?;
        if is_key_event(event) {
            events.push(event);
        }
    }
    Err(format!("events do not end: {events:x?}"))
}

fn press(m: &mut Machine, with_fn: bool, key: Key) -> Result<(), String> {
    let Key { col, row, .. } = key;
    let what = format!("{}c{col} r{row}", if with_fn { "Fn+" } else { "" });
    if with_fn {
        m.key(FN.0, FN.1, true);
        ensure_eq!(read_port(m, 40)?, [], "{what}: Fn down");
    }
    let sci = m.sci_pulses();
    m.key(col, row, true);
    ensure_eq!(read_port(m, 50)?, key.make, "{what}: press");
    m.key(col, row, false);
    ensure_eq!(read_port(m, 50)?, key.release, "{what}: release");
    if with_fn {
        m.key(FN.0, FN.1, false);
        ensure_eq!(read_port(m, 40)?, [], "{what}: Fn up");
    }
    ensure!(
        key.events.is_empty() || m.sci_pulses() > sci,
        "{what}: no SCI"
    );
    ensure_eq!(events(m)?, key.events, "{what}: events");
    Ok(())
}

fn profile(flash: &[u8], fill: Fill) -> Result<(), String> {
    let pad = aux_device(AuxFaults::default());
    let device = ClickPad(Rc::clone(&pad));
    let mut m = boot(flash, fill, |m| m.attach_clickpad(Box::new(device)))?;
    let m = &mut m;
    // Back to back: the EC may not lose a byte written while it re-arms.
    for offset in (0xf0..=0xf7).cycle().take(80) {
        ec_read(m, offset)?;
    }
    leds(m)?;
    backlight(m)?;
    for key in &HOTKEYS {
        press(m, false, *key)?;
    }
    for key in F_KEYS.iter().chain(&FN_KEYS) {
        press(m, true, *key)?;
    }
    fn_lock(m)?;
    mute(m)?;
    // Without HOTKEY_ENABLE the event keys are dead.
    ec_write(m, CONFIG0, CONFIG[0] & !0x04)?;
    press(m, false, scan(8, 5, &[], &[]))?;
    ec_write(m, CONFIG0, CONFIG[0])?;
    // The ClickPad answers itself, and its packets arrive unasked.
    ensure_eq!(clickpad(m, 0xff)?, [0xfa, 0xaa, 0x00], "ClickPad reset");
    ensure_eq!(clickpad(m, 0xf2)?, [0xfa, 0x00], "ClickPad ID");
    ensure_eq!(clickpad(m, 0xf4)?, [0xfa], "ClickPad enable");
    ensure_eq!(pad.borrow().commands_received, 3, "ClickPad commands");
    // AUX off right after a command: one answer, and no resend beside it.
    command(m, 0xd4)?;
    data(m, 0xf4)?;
    command(m, 0xa7)?;
    let mut answer = read_sources(m, 60)?;
    command(m, 0xa8)?;
    answer.extend(read_sources(m, 60)?);
    ensure_eq!(answer, [(true, 0xfa)], "ClickPad with AUX off");
    for dx in [5, -7] {
        pad.borrow_mut().push_relative_packet(1, dx, -3, 0);
        let packet = read_sources(m, 40)?;
        ensure_eq!(packet.len(), 3, "movement packet {packet:x?}");
        ensure!(packet.iter().all(|&(aux, _)| aux), "{packet:x?}");
        ensure_eq!(packet[1].1, dx as u8, "movement");
    }
    Ok(())
}

fn leds(m: &mut Machine) -> Result<(), String> {
    // H8 LED_CONTROL: on 0x80, off 0x00; the GPIO LEDs for LED 1, 2, 6, 14.
    for (led, pin, lit) in [
        (0x1, LED_AC_CHG, true),
        (0x2, LED_AC_CON, true),
        (0x6, LED_FNLOCK, false),
        (0xe, LED_MICMUTE, false),
    ] {
        for (command, level) in [(0x80, lit), (0x00, !lit)] {
            ec_write(m, LED_CONTROL, command | led)?;
            run_for(m, 40 * MS)?;
            ensure_eq!(m.output(pin), Some(level), "LED {led:#x} {command:#x}");
        }
    }
    // Blink (0xc0): about 250 ms on, 250 ms off.
    ec_write(m, LED_CONTROL, 0xc6)?;
    run_for(m, 40 * MS)?;
    let mut lit = 0;
    for _ in 0..200 {
        run_for(m, 10 * MS)?;
        lit += u32::from(m.output(LED_FNLOCK) == Some(false));
    }
    ensure!((90..=110).contains(&lit), "blink: lit {lit}0 of 2000 ms");
    ec_write(m, LED_CONTROL, 0x06)?;
    // The LED blocks: power (LED1) and logo (LED0), on and breathing.
    use LedState::{Breathing, Off, On};
    for (command, leds) in [
        (0xa0, [On, Breathing, Off]),
        (0xaa, [Breathing, Breathing, Off]),
        (0x80, [Breathing, On, Off]),
        (0x0a, [Off, On, Off]),
        (0x8a, [On, On, Off]),
    ] {
        ec_write(m, LED_CONTROL, command)?;
        run_for(m, 40 * MS)?;
        ensure_eq!(m.leds(), leds, "LED command {command:#x}");
    }
    // Caps Lock follows the keyboard's LED command, not LED_CONTROL.
    for (state, level) in [(4, false), (0, true)] {
        data(m, 0xed)?;
        ensure_eq!(read_port(m, 20)?, [0xfa]);
        data(m, state)?;
        ensure_eq!(read_port(m, 40)?, [0xfa]);
        ensure_eq!(m.output(LED_CAPSLOCK), Some(level), "Caps Lock {state}");
    }
    Ok(())
}

/// Level in bits 7:6, duty in 500ths. Each change is a fade, and level 3
/// keeps the last one.
fn backlight(m: &mut Machine) -> Result<(), String> {
    let mut before = 0;
    for (level, duty) in [(1, 125), (2, 500), (3, 500), (0, 0), (3, 0), (0, 0)] {
        ec_write(m, BACKLIGHT, level << 6)?;
        run_for(m, 50 * MS)?;
        let fading = m.thermal().backlight_duty();
        run_for(m, 1_150 * MS)?;
        ensure_eq!(
            m.thermal().backlight_duty(),
            duty,
            "backlight level {level}"
        );
        ensure!(
            fading != duty || duty == before,
            "backlight level {level}: no fade"
        );
        ensure_eq!(ec_read(m, BACKLIGHT)? >> 6, level);
        before = duty;
    }
    Ok(())
}

/// Fn+Esc swaps the two layers of the F row.
fn fn_lock(m: &mut Machine) -> Result<(), String> {
    for (on, bit) in [(true, 0x08), (false, 0)] {
        press(m, true, event(0, 5, &[0x74]))?;
        ensure_eq!(ec_read(m, FN_LOCK)? & 0x08, bit, "Fn Lock bit");
        ensure_eq!(m.output(LED_FNLOCK), Some(!on), "Fn Lock LED");
        for i in [0, 3, 4, 11] {
            press(m, !on, F_KEYS[i])?;
            press(m, on, HOTKEYS[i])?;
        }
    }
    Ok(())
}

fn mute(m: &mut Machine) -> Result<(), String> {
    // The host owns mute: the bit drives the LED.
    for (value, level) in [(MUTE, false), (0, true)] {
        ec_write(m, VOLUME, value)?;
        run_for(m, 40 * MS)?;
        ensure_eq!(m.output(LED_MUTE), Some(level), "mute LED");
    }
    // The EC owns it: mute toggles, volume up unmutes.
    ec_write(m, CONFIG3, CONFIG[3] | EC_MUTE)?;
    for (key, muted) in [(0, true), (0, false), (0, true), (2, false)] {
        let key = Key {
            events: &[0x43],
            ..HOTKEYS[key]
        };
        press(m, false, key)?;
        ensure_eq!(ec_read(m, VOLUME)? & MUTE != 0, muted, "mute bit");
        ensure_eq!(m.output(LED_MUTE), Some(!muted), "mute LED");
    }
    ec_write(m, CONFIG3, CONFIG[3])
}

fn check_outputs(m: &Machine, state: usize) -> Result<(), String> {
    for (pin, net, levels) in OUTPUTS {
        let name = ["S5", "S3", "S0"][state];
        ensure_eq!(m.output(pin), levels[state], "{net} in {name}");
    }
    Ok(())
}

/// The adapter counts from its USB-PD contract on: `-EXTPWR` alone does not
/// raise AC_PRESENT.
fn outputs(flash: &[u8], fill: Fill) -> Result<(), String> {
    // With zeros stock never reaches its USB-PD driver (`stock-pd`), so it
    // does not see the adapter.
    if let Fill::Zeros = fill {
        return Ok(());
    }
    const AC_PRESENT: u32 = 0o022;
    let m = boot(flash, fill, |_| {})?;
    ensure_eq!(m.output(AC_PRESENT), Some(false), "no contract");
    let attach = |m: &mut Machine| m.battery().pd().attach(1, Adapter::watts(65));
    let mut m = exploring(flash, fill)?;
    attach(&mut m);
    advance(&mut m, 2_000 * MS)?;
    check_outputs(&m, 0)?;
    let mut m = boot(flash, fill, attach)?;
    check_outputs(&m, 2)?;
    m.power().set_sleep(false, true);
    run_for(&mut m, 1_500 * MS)?;
    check_outputs(&m, 1)
}

/// A ClickPad that does not answer must not hang the host's probe.
fn silent_clickpad(flash: &[u8], fill: Fill) -> Result<(), String> {
    let pad = aux_device(AuxFaults {
        silent: true,
        ..AuxFaults::default()
    });
    let mut m = boot(flash, fill, |m| m.attach_clickpad(Box::new(ClickPad(pad))))?;
    ensure_eq!(clickpad(&mut m, 0xff)?, [0xfe]);
    Ok(())
}

/// A command gets through to a ClickPad that never stops moving.
fn streaming_clickpad(flash: &[u8], fill: Fill) -> Result<(), String> {
    let commands = Rc::new(RefCell::new(Vec::new()));
    let pad = Streaming(Rc::clone(&commands));
    let mut m = boot(flash, fill, |m| m.attach_clickpad(Box::new(pad)))?;
    clickpad(&mut m, 0xf4)?;
    let moving = read_sources(&mut m, 60)?;
    ensure!(moving.len() > 20, "no movement: {moving:x?}");
    let reply = clickpad(&mut m, 0xf5)?;
    let last = commands.borrow().last().copied();
    ensure_eq!(last, Some(0xf5), "{reply:x?}");
    ensure_eq!(reply.last(), Some(&0xfa), "{reply:x?}");
    command(&mut m, 0x20)?;
    ensure_eq!(read_port(&mut m, 40)?.len(), 1, "8042 stuck");
    Ok(())
}

/// A keyboard without backlight (`-KBD_BL_DTCT` high) reports level 0.
fn no_backlight(flash: &[u8], fill: Fill) -> Result<(), String> {
    let mut m = boot(flash, fill, |m| m.set_gpio036(true))?;
    ec_write(&mut m, BACKLIGHT, 0x80)?;
    run_for(&mut m, 300 * MS)?;
    ensure_eq!(ec_read(&mut m, BACKLIGHT)? >> 6, 0);
    ensure_eq!(m.thermal().backlight_duty(), 0);
    Ok(())
}
