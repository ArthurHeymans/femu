//! How a machine passes time: bursts, and skipping a delay loop.

mod common;

use common::assemble;
use femu_arm::{Machine, MemAccess, Soc};
use femu_bus::{Clock, Device, Hit, Ram, Width};
use femu_core::{Recent, Runnable, Trace};

struct Board {
    ram: Ram,
    event_ns: Option<u64>,
    irq: bool,
}

impl Soc for Board {
    fn memory(&mut self, addr: u32, _: MemAccess) -> Option<Hit<'_>> {
        Some(Hit::new(&mut self.ram, addr.into(), "ram").quiet())
    }

    fn peek(&mut self, addr: u32, buf: &mut [u8]) -> usize {
        for (i, byte) in buf.iter_mut().enumerate() {
            *byte = self.ram.read(u64::from(addr) + i as u64, Width::B1) as u8;
        }
        buf.len()
    }

    fn irq_pending(&mut self) -> bool {
        self.irq
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.event_ns
    }
}

fn machine(asm: &str, event_ns: Option<u64>) -> Machine<Board> {
    let mut ram = Ram::new(0x1000);
    for (at, &byte) in assemble("armv6", asm).iter().enumerate() {
        ram.write(at as u64, Width::B1, byte.into());
    }
    let board = Board {
        ram,
        event_ns,
        irq: false,
    };
    Machine::new(board, Clock::new(), Trace::discard())
}

/// A board about to run a delay loop of 200 rounds, which sets r1 at its end.
fn delay(fast_forward: bool, event_ns: Option<u64>) -> Machine<Board> {
    let asm = "mov r0, #200\n1: subs r0, r0, #1\nbhi 1b\nmov r1, #1\nb .\n";
    let mut machine = machine(asm, event_ns);
    machine.fast_forward = fast_forward;
    machine
}

#[test]
fn a_skipped_delay_loop_takes_as_long_and_ends_the_same() {
    let run = |fast_forward| {
        let mut machine = delay(fast_forward, None);
        let steps = (1..)
            .find(|_| {
                machine.step().unwrap();
                machine.cpu.r[1] == 1
            })
            .unwrap();
        (steps, machine)
    };
    let ((slow, stepped), (fast, skipped)) = (run(false), run(true));
    assert_eq!(slow, 402);
    assert!(fast < 10, "{fast} steps");
    assert_eq!(stepped.clock.now(), skipped.clock.now());
    assert_eq!(stepped.cpu.r, skipped.cpu.r);
    assert_eq!(stepped.cpu.cpsr, skipped.cpu.cpsr);
    assert_eq!(stepped.cpu.cp15.ccnt, skipped.cpu.cp15.ccnt);
}

#[test]
fn a_skipped_delay_loop_stops_before_an_event() {
    // The skip starts at 20 ns, in the middle of a round of 20 ns.
    let mut machine = delay(true, Some(1010));
    for _ in 0..3 {
        machine.step().unwrap();
    }
    assert_eq!(machine.clock.now(), 1010);
    assert_eq!(machine.cpu.r[0], 200 - 1 - 49);
}

#[test]
fn a_burst_runs_what_steps_would() {
    let (mut steps, mut bursts) = (delay(false, None), delay(false, None));
    let mut recent = Recent::default();
    while bursts.instructions < 300 {
        bursts.burst(300, &mut recent).unwrap();
        if bursts.instructions < 300 {
            bursts.step().unwrap();
        }
    }
    for _ in 0..300 {
        steps.step().unwrap();
    }
    assert_eq!(steps.clock.now(), bursts.clock.now());
    assert_eq!(steps.cpu.r, bursts.cpu.r);
}

#[test]
fn an_interrupt_is_taken_right_after_it_is_unmasked() {
    let mut machine = machine("nop\ncpsie i\nmov r1, #1\nb .\n", None);
    machine.soc.irq = true;
    machine.step().unwrap();
    machine.burst(3, &mut Recent::default()).unwrap();
    machine.burst(3, &mut Recent::default()).unwrap();
    assert_eq!(
        machine.cpu.r[1], 0,
        "the instruction after cpsie did not run"
    );
    assert_eq!(machine.cpu.r[15], 0x18, "the IRQ vector");
    assert_eq!(machine.cpu.r[14], 0xc, "returns to the mov");
}
