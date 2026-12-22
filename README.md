# femu

A firmware emulator: enough of a machine to run its boot firmware from the
reset vector and see what the firmware does to the hardware.

It is not a virtual machine for running operating systems. The goal is to boot
a vendor image and our own image on the same model and compare what each does
to the chipset, so the effort goes into peripheral models and tracing rather
than speed.

## Running

```
cargo run --release -- <flash image> --machine x60 --spd 50=dimm.bin --no-trace --expect-serial 'postcar: entered'
```

The default is a ThinkPad X60. The image is its flash part. Omit `--no-trace`
to log device accesses other than quiet mappings such as RAM. By default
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

## Comparing firmware

Use the same hardware options for each image. Here both runs stop after the
first instruction that writes `0x48` to the SMBus control register. This
aligns a controller operation, not necessarily the same slave or boot stage.

```sh
cargo build --release
run() {
    target/release/femu "$@" --machine x60 --x60-tpm --spd 50=dimm.bin \
        --no-trace --coverage --expect-write 'smbus+00000002/1=48'
}
run vendor.rom --snapshot vendor.tsv
run fstart.rom --snapshot fstart.tsv --compare vendor.tsv
```

A snapshot stores the last **attempted write** at each device label, relative
hex offset and width in bytes. Values are hexadecimal. For unmapped addresses
the label is `IO` or `MEM` and the offset is absolute. MSRs include the CPU.
The report does not reconstruct final state, merge partial writes or distinguish
instances sharing a label. FIFO traffic, timers and write-one-to-clear registers
need the full trace. Differences go to stderr and do not fail a run.

`--expect-write` and `--expect-serial` are mutually exclusive. Missing the
milestone fails even on HLT or budget exhaustion. Without an expectation,
those two stops end exploration normally. Interpreter errors still fail.
Snapshots include partial runs, so check the exit code before comparing them.

`--coverage` counts uncompressed accesses including unmapped probes, passive
latches, unmodelled MSRs, ignored MSR writes and selected assumed mailbox
replies. `--strict` rejects any reported gap. `--allow-gaps path` implies
strict mode and accepts exact keys, one per line without the count, for example
`Unmapped write IO+00000080/1`. It does not check every device's internal
violations. A decoded access alone does not establish hardware fidelity.
On AMD, an unanswered 16- or 32-bit read of the vendor ID in an enabled
ECAM window is a PCI enumeration probe. It still returns all ones. The
trace labels it `(absent PCI function)` and coverage counts probes separately
from gaps. Writes and reads of other registers still count as unmapped.

Only `--snapshot` and `--compare` retain the last write at each address.
`--expect-write` matches the live access even without a snapshot. Reports
stop accepting new data at 65,536 combined entries and fail if truncated.

### Board assumptions

| Machine | Initial state and limits |
| --- | --- |
| `x60` | Yonah reset vector. Single-density DDR2 at `50` and `51`. The synthetic receive window moves with `--x60-preamble`. RAM is capped by installed capacity, not proof of JEDEC initialization. HPET timer 0 supports legacy IRQ0 replacement. Use `--x60-ahci` with `--disk` for native SATA. |
| `x61`, `x220` | Merom or Sandy Bridge reset vector. Legacy TIS. The X220 uses calibrated DDR3 training. |
| `k11`, `fw16`, `s8040`, `s4056-genoa`, `s4056-turin` | PSP handoff with preinitialized memory and synthetic platform data. Coverage counts assumed SMU, MPIO and PSP replies across both sockets. |
| `mj11`, `s8030-rome`, `s8030-milan` | PSP handoff. Selected SMU and PSP acknowledgements appear as `AssumedSuccess` in coverage. |
| `md25-cg0` | Venice model with a separate mailbox log. |

For example, `AssumedSuccess SMU(RS) 0x03` means femu acknowledged
`EnableSmuFeatures` on Siena or Genoa without applying the feature mask.
Use `--event-log` to see the arguments. For SMU writes outside the SoC's
primary mailbox, `SMU.nonprimary` groups assumed replies by register address
rather than message ID.

[ThinkWiki lists the X60 under Atmel 97SC3203](https://www.thinkwiki.org/wiki/Embedded_Security_Subsystem).
A probe at `fed40000` does not identify a particular machine's configuration.
Use `--x60-tpm` for a partial TPM 1.2 TIS with static PCRs or omit it to test
an absent TPM. The direct kernel boot path bypasses firmware raminit.

`bash tests/boot.sh` assembles a small public reset ROM with GNU binutils.
`bash tests/x60.sh roms` runs local `x60-fstart.rom`, `x60-vendor-full.rom`
and `x60/spd-50.bin` after a release build. It checks the missing-DIMM path,
postcar, a timing perturbation, HPET, SMBus and both TPM configurations.

### Testing Intel flash writes

A BIOS-only build padded with `ff` has no Intel Flash Descriptor. On an X61
or X220 the controller reports `FDV=0`, so firmware can boot but may refuse
writes such as saving memory training. Prefer a complete image from your
board. If you have only a padded build, the `with-ifd` example can supply
an **emulation-only** descriptor. Give the BIOS offset in hex, for example
`280000` on a stock 4 MiB X61, or `500000` on an 8 MiB X220.

```sh
cargo run --locked --release -p femu-spi --example with-ifd -- \
    lenovo-x61-4m.pflash 280000 > x61-test.rom
```

The example requires erased padding and describes only the descriptor and
BIOS regions. It does not reproduce the board's ME, GbE, straps or access
permissions. Never flash this image. Use `--save-flash after.rom` and boot
`after.rom` in a new process to test whether firmware reuses its data.

### M.2 sockets and the Framework 16 expansion bay

`--disk` still populates the primary socket. Use `--nvme slot=file` for a
specific drive. Slot names are `2280` and `2230` on Lotus, `m2-1` and
`m2-2` on S8040 and S4056, and `primary` on K11. The first is primary.
`--fw16-bay dual-x4` adds `bay1` and `bay2`. For example:

```sh
target/release/femu framework-lotus.rom --machine fw16 --cores 2 \
    --fw16-bay dual-x4 --disk system.img --nvme 2230=secondary.img \
    --nvme bay1=data.img --nvme bay2=recovery.img --nvme-fault bay2=x2 \
    --event-log links.log --no-trace --max-instructions 750000000
```

A socket has its own controller, serial number and disk contents. Writes
survive emulated resets but do not modify input files. `--save-disk out.img`
saves the primary disk. `--save-nvme bay2=out.img` saves a named drive.

The EC reports the module to firmware. `empty` is the default. `gpu` and
`gpu-timeout` exercise the x8 power sequence with a working or missing
power-good signal, not a graphics device. In `dual-x4` the bay's two groups
of package lanes map to reversed PHY lanes 7..4 and 3..0. Firmware must
submit a matching MPIO plan, map and configure it, release reset and train.
The model checks the board's known GPIO and reference clock connections at
training time and on release of PERST#. It does not simulate analog signal quality.

Use `--nvme-fault slot=no-power`, `reset` or `training` to keep a populated
socket down. `x1` and `x2` limit negotiated width. Inspect `MPIO NVMe` and
`S0i3 NVMe` in the event log for each slot. A drive behind a down link is
not reachable through configuration space, MMIO or DMA.

`bash tests/fw16-pcie.sh FSTART.rom LINUX.img VENDOR-4.05.rom` checks a
local vendor 4.05 image through MPIO and fstart through PID 1's serial
banner. It needs `mkfs.vfat` and an EFI disk with Linux serial output on
the Lotus UART. The optional fourth and fifth arguments select the femu
binary and the text printed by init, by default `VENICE LINUX USERSPACE UP`.
The script also checks failed links and GPU power timeout.

### Framework 16 hardware regressions

```sh
cargo build --release
bash tests/fw16.sh framework-lotus.rom disk.img
```

Use a local fstart Lotus image and a disk image to populate the NVMe slot.
The check stops at `starting the payload`. It requires a successful PSP
BootDone and checks the firmware settings that broke on unit 00516. It does
not run Linux or put the machine to sleep.

* Lotus has one populated CCD. The saved v24 APOB on unit 516 reserves
  eight CCD slots and two complexes per CCD in record 3/3. The default
  `fw16` model uses that layout with unused IDs set to `ff` and threads
  disabled. `tests/fw16.sh` uses `--fw16-compact-apob` to retain the
  26-byte single-CCD parser regression check. Both layouts describe the
  same cores; the emulator does not model SMT on Phoenix.
* `--coverage` reports `FirmwareGap` for inconsistent AMD CPU routing,
  C-state ports that overlap a device, missing FCH legacy timer setup,
  and unsafe fingerprint SPI access. The timer check compares the programmed
  fields, not interrupt delivery. BootDone returns an error where the real
  PSP stops with code `8072`.
* At BootDone, Phoenix compares the transferred power table with the live
  mux for pins 19 and 20, checks the S0i3 entry and MMHUB restore settings,
  and records the EC windows, SMU buffers and trained NVMe lane in
  `--event-log`. The board test requires the tools buffer, EC ports that
  survive the reassignment of window 0 to COM1, and no MPIO retraining of
  the powered-off SSD. The K11 does not require that last setting.

`AssumedSuccess` marks mailbox acknowledgements without a model of the
operation. The script does not reject these. Use `--strict` for that.

`bash tests/linux/fw16-gpe.sh LOTUS.rom LINUX.img` checks Linux's ACPI
event setup. For vendor 4.05, use the flash saved at the first reset and
pass its matching CMOS file as the third argument. The EFI disk must print
kernel messages on the Lotus UART. Set `INIT_MARKER` if PID 1 prints a
banner other than `VENICE LINUX USERSPACE UP`.

The test requires Linux to register the EC on GPE 0x0b and rejects unmapped
GPE0 ports or unhandled events. It checks register access only.

`bash tests/linux/fw16-s0i3.sh LOTUS.rom LINUX.img [CMOS]` goes past the
handoff checks. It requires the Linux AMD PMC and NVMe drivers. See the
[resume regression instructions](tests/linux/README.md#framework-16-s0i3).

Linux arms the Phoenix OS mailbox through the programmed SMU BAR. Once the
cores park, the model can enter S0i3. On wake Lotus restores the console
window at COM1 and the SMU restores the I2C3 pins from the transferred
power table. These writes change the live decoders. The EC's own standby
flag does not trigger a chipset restore.

The SSD loses its PCI configuration and queues when PERST# is asserted.
fstart does this in ACPI. The vendor path uses the uploaded SMU GPIO
policy and MPIO endpoint registration at S0i3 entry, and requires D3hot
on both sides of the link. Its namespace survives. The OS must release
training hold and reset before it can access the SSD. If firmware left
MPIO retraining enabled, the model adds 1.28 s to virtual resume time
while reset is asserted. This estimates the difference measured on unit
00516, not the total resume latency. The guest checks the same disk data
with direct reads before and after each cycle.

### Framework 16 touchpad

`--fw16-touch '1200,800@touchpad ready'` sends one contact and release
when the UART prints `touchpad ready`. Use X in 0..3841 and Y in 0..2392.
The pad must be powered on with the touch surface and precision touchpad
mode enabled. The reports reach the guest over I2C3 at 0x2c, with GPIO8
as the active-low interrupt. Losing the pad mux cuts off I2C transactions.

Lotus starts with the AMBA bridge powered. Firmware still has to power the
I2C controller. BIOS 4.05 writes the location of its FCH runtime table at
`0xfed80608`. The ACPI `I2CD._STA` method finds that pointer through the
alternate CMOS ports and checks the I2C3 enable bit.

`crates/femu/src/lotus-pixa3854.hid` contains the 658-byte `hid` field
from device 0 of [touchpad.yml](https://gitlab.freedesktop.org/api/v4/projects/147/uploads/ae87788d20b14fe826733ce584125988/touchpad.yml).
The [libinput report](https://gitlab.freedesktop.org/libinput/libinput/-/issues/1029)
identifies the machine as a Framework 16 AMD 7040 and the pad as `093a:0274`.
Descriptor SHA-256: `619bd7eb884753e3ac08c9e7fdfe27669873d895ec65d024ae69e7ccbed01546`.
No recorded input events are included. The model implements the Precision
Touchpad controls, not vendor commands or the certification blob. Linux may
warn about a feature report mismatch when it requests the latter.

### Framework 16 EC inputs

The lid starts open. `--fw16-lid 'close@lid listener ready'` moves the
switch when the UART prints `lid listener ready`. Repeat with
`--fw16-lid 'open@SW_LID=1'` to reopen it after Linux reports the close.
All EC inputs use the same ordered list of markers. A value without `@`
sets the initial state, even if it follows a marker on the command line.
`open+250ms@PM: suspend-to-idle` schedules the change 250 ms of guest time
after the message. Matching the next marker does not wait for that delay.

For example, start with a charging battery and remove external power when
the guest prints `unplug now`:

```sh
target/release/femu framework-lotus.rom --machine fw16 --cores 2 \
    --disk linux.img --fw16-battery 60:1500 --fw16-temp die=58 \
    --fw16-charger 'disconnected@unplug now' --no-trace --max-instructions 850000000
```

* `--fw16-charger connected` is the default. Use `disconnected` for battery power.
* `--fw16-battery absent` is the default. A sample is `percent[:mA]` for an
  unworn 85 Wh NVT pack at nominal voltage. The current is a magnitude and
  defaults to zero. The cable and charge level determine its direction.
  Charge stays fixed between samples. There is no battery chemistry or
  USB-C negotiation model.
* `--fw16-temp die=58` sets the AMD die temperature in whole degrees C.
  `ambient`, `charger` and `apu` select the three F75303 channels. The EC
  samples on whole virtual seconds. Unspecified channels retain the EC's
  296 K initialization value. A temperature sample alone does not raise an SCI.

The EC updates its memory map and pending host events. If the SCI mask
allows it, the EC pulses GPIO7. Firmware must route GEVENT11 to a GPE,
enable SCI and route it to the interrupt controller. Linux queries the EC
at ports 0x66 and 0x62, runs the firmware's ACPI method and reports the
switch through evdev. The model implements the host interface, not the
NPCX CPU. During Linux suspend-to-idle the EC checks the host's S0ix flags
on its 200 ms tick and selects the wake mask until resume. `--event-log`
records the EC's view of those transitions, not physical SoC residency.

`bash tests/linux/fw16-lid.sh LOTUS.rom LINUX.img [CMOS]` checks that path
on two cores. The test masks the GPE in Linux and closes the lid again.
It requires the chipset to latch the event without a third input report.
`bash tests/linux/fw16-power.sh LOTUS.rom LINUX.img [CMOS]` runs two
suspend and lid wake cycles, then checks the power supplies and thermal
zones. See [the Linux test instructions](tests/linux/README.md#framework-16-lid).

## ThinkPad T480 embedded controller

`t480-ec` is a standalone ARC600 machine. It takes the **raw EC flash payload**,
not the BIOS image, an FL2 update container, or an ELF. It starts at the flash
reset vector and does not implement the silicon boot ROM. The Rust execution
path needs no external emulator or scripting runtime. Use locally obtained
images; no firmware is distributed with femu.

```sh
cargo run --release -p femu -- --machine t480-ec --no-trace --coverage \
    --max-instructions 5000000 "$STOCK_EC"
cargo run --release -p femu -- --machine t480-ec --ec-button-ms 35 \
    --no-trace --max-instructions 10000000 "$RUST_EC"
cargo run --release -p femu-mec1653 --example verify -- stock "$STOCK_EC"
cargo run --release -p femu-mec1653 --example verify -- release "$RUST_EC"
# Also: stock-pd "$STOCK_EC"; random, charge, charge-long "$RUST_EC"
rustup target add x86_64-unknown-none
cargo run --release -p femu-mec1653 --example ec0_host_exercise -- \
    --flash "$RUST_EC" --expect-build-id T480RS01
```

The last example compiles a bare-metal Rust host guest and runs it in femu's
x86-64 TestBoard alongside the ARC600. Port accesses advance the EC to the
host clock with a sub-instruction remainder. The guest polls the real EC0
mailbox, reads the H8 identity, writes and reads back USB control, and issues
burst and query commands. This is not a complete T480 x86 chipset or a boot
of fstart. The built-in guest also receives EC SCI (IRQ9) and keyboard (IRQ1) interrupts through a latched GPE and the 8259 PICs.

For the optional instruction tests, set `ARC_GNU_ROOT` to a cross-toolchain
directory containing `bin/arc-elf32-{as,ld,objcopy}` and run
`cargo test -p femu-arc600 -- --include-ignored`.

The stock test requires N24HT37W. In strict mode it expects a stop at the
first read of bits no model drives, GPIO165's pad bits. With those bits
filled it checks the startup sum loop, timer interrupts, ThinkEngine and
EEPROM activity up to the VCI latch-reset read, and how far the fills leave
MMIO unchanged. A checkpoint is **not** a boot pass.
`stock-pd` checks stock's TPS65988 driver and the input limit it derives
from a USB-PD contract.

The release test exercises the hardware-layout `T480RS01` button-wake image
through host ports, modeled board signals and reset events. `random` runs
seeded host and board event sequences, `charge` the charging policy and
`charge-long` 70 s of charging (about 10 minutes). These expect a build that
charges BT0 first, as stock does. No PC or image hash selects a peripheral
response. These tests are not flash approval.

The stock frontier compares completed MMIO transactions with a frozen QEMU
reference hash for N24HT37W, not a transcript that supplies register values.
The test hashes each `read|write 0xaddr/width 0xvalue` line in order, in
lowercase hex with a trailing newline.

The EC uses a deterministic 16 ns per instruction, not a measured frequency.
Memory accesses outside modeled flash, SRAM or documented peripheral subsets
stop the run. `--coverage` also records partial models that do respond, including
pin storage, erased EEPROM and assumed board inputs. MMIO offsets in this
machine's snapshots are absolute. Use the full trace for FIFO and W1C order.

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
- `crates/core`: architecture-agnostic runtime primitives: access tracing,
  coverage auditing, generic runnable machine interface, 16550A UART, and
  host-BMC links.
- `crates/derive`: the `Device` derive macro.
- `crates/arc600`: the ARCompact processor, independent of board devices.
- `crates/mec1653`: the T480 EC machine, peripherals and board signals.
- `crates/x86`: the processor. `iced-x86` decodes; this crate implements the
  semantics and reaches the outside only through the `Env` trait.
- `crates/arm`: ARMv6 (`ARM1176JZF-S`) instruction interpreter, CP15, v6 MMU,
  and SoC machine loop.
- `crates/aspeed`: ASPEED AST2500 BMC SoC model implementing `femu_arm::Soc`.
- `crates/pc`: what every PC has: the machine around a chipset, the 8259
  pair, the 8254, the I/O APIC and local APIC registers, 16550 UART, 8042
  keyboard controller, CMOS/RTC, ACPI EC, Super I/O, ATA/IDE PIO channel,
  and ACPI `_PRT` verification.
- `crates/pci`: configuration header, BAR sizing, generic function, mechanism #1.
- `crates/smbus`: the bus at protocol level and a serial EEPROM.
- `crates/i2c`: DesignWare APB I2C controller, virtual `I2cBus`, HID-over-I2C
  slave, and native ELAN touchpad models.
- `crates/intel`: 945GM and GM965 with ICH7/ICH8, GMA950 display/GMBUS EDID,
  the ICH SMBus host, Yonah and Merom; Sandy Bridge (`sandybridge.rs`) with a
  6-series PCH (`bd82x6x.rs`: ME interface, HPET), its DRAM controller with a
  memory-training model (`snb_dram.rs`), graphics MMIO (`snb_igd.rs`) and the
  i5-2540M (`model_206ax.rs`).
- `crates/amd`: PSP image loading, SMN, FCH, BMC and Zen chipsets.
- `crates/storage`: storage command responses shared by IDE, AHCI and USB mass
  storage.
- `crates/i40e`: polled Intel 700-series PF model for firmware boot.
- `crates/nvme`, `ahci`, `sdhci`, `net`, `spi`, `usb`: peripheral models.
- `crates/femu`: board wiring, CLI, execution policy in `runner.rs` and comparison in `report.rs`.

## The x86 interpreter

Covers what firmware runs before an operating system exists: real mode,
protected mode at ring 0 with 16- and 32-bit segments, the integer
instructions, the system instructions used to move between modes, x87 control
word and MMX/XMM register moves/bitwise ops used by firmware, and
`MONITOR`/`MWAIT`.

The [X60 Linux boot test](tests/linux/README.md) runs fstart, SeaBIOS,
Syslinux and a 32-bit PAE Linux kernel through a userspace `int 0x80`.
The [AHCI variant](tests/linux/README.md#native-ahci-and-an-ext2-root) boots
without an initramfs and reads a file from the mounted ext2 root.
Protected-mode interrupt gates switch stacks through the TSS. Segment limit
and privilege checks remain incomplete.
System management mode is modelled: an SMI saves state below SMBASE and RSM
restores it (including I/O instruction restart). The interpreter supports
long mode and IA-32e paging. It does not implement full floating-point/SIMD
arithmetic. Unsupported instructions stop the run. Some device and CPU
operations are approximations, including microcode updates and cache timing.

A fault is reported to the caller with the processor state as it was before
the instruction, and the caller chooses whether to deliver it.

How it is checked:

- `tests/alu_native.rs` runs the arithmetic, shifts, rotates, multiplies and
  divides on the host processor and compares results and every defined flag.
  It needs an x86-64 host.
- `tests/programs.rs` assembles small programs for operand decoding, the
  stack, string instructions, the protected mode round trip, interrupts and
  faults.
