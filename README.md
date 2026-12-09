# femu

A firmware emulator: enough of a machine to run its boot firmware from the
reset vector and see what the firmware does to the hardware.

It is not a virtual machine for running operating systems. The goal is to boot
a vendor image and our own image on the same model and compare what each does
to the chipset, so the effort goes into peripheral models and tracing rather
than speed.

## Running

```
cargo run --release -- <flash image> [--trace <file>] [--max-instructions <n>] [--instructions]
```

The image is mapped so it ends at 4 GiB, with its top 128 KiB repeated below
1 MiB. Nothing else exists yet: every other access is logged and answered as
an undriven bus would (all ones on a read), and model-specific registers the
processor model does not know are logged, read as zero and keep what is
written.

```
[f000:00009af5] IO  writel 00000cf8 <= 8000f8f0 (unmapped)
[f000:00009b00] IO  writel 00000cfc <= fed1c001 (unmapped)
[f000:00009b10] MEM readb  fed1f410 => ff (unmapped)
```

The run stops at an instruction limit, a HLT, a fault, code fetched from
unmapped memory, or an instruction the interpreter has no semantics for.

## Layout

- `crates/bus`: `Device`, `AddressMap`, RAM and ROM. A device sees offsets and
  widths and knows nothing about the machine it is in. An address nobody
  claims is an error the machine interprets, not a value.
- `crates/x86`: the processor. `iced-x86` decodes; this crate implements the
  semantics and reaches the outside only through the `Env` trait (memory,
  ports, CPUID, MSRs, TSC).
- `crates/femu`: the machine and the command line.

## The x86 interpreter

Covers what firmware runs before an operating system exists: real mode,
protected mode at ring 0 with 16- and 32-bit segments, the integer
instructions, and the system instructions used to move between modes.

Segment limits and privilege levels are not checked: firmware runs at ring 0
and a limit violation would be a firmware bug this tool is not looking for.
Paging, long mode, virtual-8086 mode, task switching, SMM, x87 and SIMD are
not implemented, and reaching one of them stops the run with the instruction
named; nothing is approximated silently.

A fault is reported to the caller with the processor state as it was before
the instruction, and the caller chooses whether to deliver it.

How it is checked:

- `tests/alu_native.rs` runs the arithmetic, shifts, rotates, multiplies and
  divides on the host processor and compares results and every defined flag.
  It needs an x86-64 host.
- `tests/programs.rs` assembles small programs for operand decoding, the
  stack, string instructions, the protected mode round trip, interrupts and
  faults.
