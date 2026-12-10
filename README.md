# femu

A firmware emulator: enough of a machine to run its boot firmware from the
reset vector and see what the firmware does to the hardware.

It is not a virtual machine for running operating systems. The goal is to boot
a vendor image and our own image on the same model and compare what each does
to the chipset, so the effort goes into peripheral models and tracing rather
than speed.

## Running

```
cargo run --release -- <flash image> [--machine <x60|x61|x220>] [--trace <file> | --no-trace] [--spd 0x50=<file>] [--disk <file>] [--cmos <file>] [--max-instructions <n>] [--instructions] [--routes]
```

The machine is a ThinkPad X60 (945GM, ICH7-M, Yonah) by default; `--machine`
picks an X61 (GM965, ICH8-M, Merom) or an X220 (Sandy Bridge i5-2540M, QM67).
The image is its flash part. Every access that reaches a device is logged with the register it hit;
an access nothing decodes is logged too and answered as an undriven bus would
(all ones on a read). What firmware prints on the serial port goes to stderr.

```
[f000:00009b4a] IO  writew 0cfc <= 1000  pci 00:1f.0 pmbase
[f000:00009be3] IO  writel 1180 <= 18481140  gpio +0
[f000:0000b010] IO  writeb 1104 <= b9  smbus slave_address
[f000:00009c91] IO  readb  1680 => ff  (unmapped)
```

Cache-as-RAM is modelled: bytes written inside a write-back memory type
range are kept while the cache is on, wherever the bus has no RAM to write
them back to. The log notes each time that area changes (`CAR ...`).

The run stops at an instruction limit, a HLT, a fault, code fetched from
unmapped memory, or an instruction the interpreter has no semantics for.

## Writing a device

A device is a struct whose registers are fields; `#[derive(Device)]` supplies
the bus interface, the reset and the register names in the log.

```rust
#[derive(Device, Default)]
pub struct Smbus {
    #[reg(0x00, mask = 0, w1c = 0xfe, read = Self::read_status)]
    pub status: Reg<u8, HST_STS::Register>,
    #[reg(0x02, write = Self::control_written)]
    pub control: Reg<u8, HST_CNT::Register>,
    #[reg(0x03)]
    pub command: Reg<u8>,

    pub bus: Bus,
}
```

`Reg` holds a `tock-registers` value, so hooks work on named bitfields. The
options are listed in the `femu-bus` crate documentation, and
`crates/intel/src/i801.rs` is a complete example.

A chipset is the address decoder: it owns its devices as typed fields and
decodes each access against the base and enable registers as they are at that
moment (`crates/intel/src/i945.rs`). Nothing is remapped when firmware moves
a window. RAM is decoded the same way: it exists only up to what the memory
controller's rank boundaries and top-of-memory register say.

Devices are connected by `Line`s (an interrupt request, with its edges) and
share one `Clock`, which advances a fixed amount per instruction so a run is
reproducible.

## Adding a platform

An x86 platform implements `femu_pc::Chipset` (decode memory, decode ports,
supply code bytes, tick, interrupt request and acknowledge) and provides a
`CpuModel` (CPUID, model-specific registers, TSC rate). `femu_pc::Machine`
does the rest: the access log, cache-as-RAM, one local APIC per processor,
INIT, start-up and SMI delivery, and the interrupt request to the boot
processor. A board picks the chipset, the processor and what is
plugged in (`crates/femu/src/x60.rs`).

### Sandy Bridge memory training

coreboot trains DDR3 on every X220 boot (native raminit), so the DRAM
controller cannot just accept writes. `snb_dram.rs` runs the IOSAV command
sequences firmware submits and answers them from a `Calibration`: the true
receive-enable, read DQS, write DQS/DQ and command timings of each lane and
rank. Receive enable, write leveling, read and write eye scans, and command
training are then decided against those timings, so training converges on
the calibrated values. The X220 board uses the values trained on a real
X220 (`crates/femu/src/x220.rs`). Pass `--spd 0x50=… --spd 0x51=…` with
the DIMMs' SPD images.

## Layout

- `crates/bus`: `Device`, `Reg`, `Latch`, `Line`, `Clock`, RAM and ROM.
- `crates/derive`: the `Device` derive macro.
- `crates/x86`: the processor. `iced-x86` decodes; this crate implements the
  semantics and reaches the outside only through the `Env` trait.
- `crates/pc`: what every PC has: the machine around a chipset, the 8259
  pair, the 8254, the I/O APIC and local APIC registers, 16550 UART, 8042
  keyboard controller, CMOS/RTC, ACPI EC, Super I/O, ATA/IDE PIO channel,
  and ACPI `_PRT` verification.
- `crates/pci`: configuration header, BAR sizing, generic function, mechanism #1.
- `crates/smbus`: the bus at protocol level and a serial EEPROM.
- `crates/intel`: 945GM and GM965 with ICH7/ICH8, GMA950 display/GMBUS EDID,
  the ICH SMBus host, Yonah and Merom; Sandy Bridge (`sandybridge.rs`) with a
  6-series PCH (`bd82x6x.rs`: ME interface, HPET), its DRAM controller with a
  memory-training model (`snb_dram.rs`), graphics MMIO (`snb_igd.rs`) and the
  i5-2540M (`model_206ax.rs`).
- `crates/femu`: the X60, X61 and X220 boards and the command line.

## The x86 interpreter

Covers what firmware runs before an operating system exists: real mode,
protected mode at ring 0 with 16- and 32-bit segments, the integer
instructions, the system instructions used to move between modes, x87 control
word and MMX/XMM register moves/bitwise ops used by firmware, and
`MONITOR`/`MWAIT`.

Segment limits and privilege levels are not checked: firmware runs at ring 0
and a limit violation would be a firmware bug this tool is not looking for.
System management mode is modelled: an SMI saves state below SMBASE and RSM
restores it (including I/O instruction restart). Paging, long mode,
virtual-8086 mode, task switching, and full floating-point/SIMD arithmetic are
not implemented, and reaching an unimplemented instruction stops the run with
the instruction named; nothing is approximated silently.

A fault is reported to the caller with the processor state as it was before
the instruction, and the caller chooses whether to deliver it.

How it is checked:

- `tests/alu_native.rs` runs the arithmetic, shifts, rotates, multiplies and
  divides on the host processor and compares results and every defined flag.
  It needs an x86-64 host.
- `tests/programs.rs` assembles small programs for operand decoding, the
  stack, string instructions, the protected mode round trip, interrupts and
  faults.
