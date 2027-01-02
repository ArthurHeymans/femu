# Run and compare firmware

Run these commands from the repository root. For a first run without local
images, follow the [reset ROM example](../README.md#try-it-without-a-firmware-image).

## Boot published firmware

```sh
cargo build --release -p femu
bash tests/firmware.sh
```

This downloads about 700 MB: Libreboot for the ThinkPad X60 and X220, and ASPEED's
OpenBMC for the AST2500, AST2600 and AST2700. The X60 boots until SeaBIOS probes
the disks, the X220 until coreboot starts its payload, and the BMCs until Linux
finds its flash or, on the AST2700, all of its processors. CI runs it too.

A boot also fails if its model gaps are not those in `tests/firmware/*.gaps`, or
if devices report other violations than those in `*.violations`.
After a deliberate change to them, run it with `GAPS=save` and review the
difference: a register that is missing there may now go to the wrong device.

## Trace a ThinkPad X60 boot

Use an X60 fstart flash image and a dump of the DIMM's serial presence
detect (SPD) data. This run fails if the firmware never prints the marker:

```sh
cargo run --release -- x60-fstart.rom --machine x60 --spd 50=dimm.bin \
    --no-trace --expect-serial 'postcar: entered'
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
strict mode and takes the gaps to expect, one per line without the count, for
example `Unmapped write IO+00000080/1`, or for evenly spaced accesses
`Unmapped read BUS+00400000-0041ffff/1`. A listed gap that does not occur also
fails the run. `--save-gaps path` writes such a list if the run passes. It does not check every device's internal
violations. A decoded access alone does not establish hardware fidelity.
On AMD, an unanswered 16- or 32-bit read of the vendor ID in an enabled
ECAM window is a PCI enumeration probe. It still returns all ones. The
trace labels it `(absent PCI function)` and coverage counts probes separately
from gaps. Writes and reads of other registers still count as unmapped.

Only `--snapshot` and `--compare` retain the last write at each address.
`--expect-write` matches the live access even without a snapshot. Reports
stop accepting new data at 65,536 combined entries and fail if truncated.

## Board assumptions

Run `target/release/femu --help` for the full list of machines and options.
These examples show where execution starts and what a passing test can tell you.

| Machine | Initial state and limits |
| --- | --- |
| `x60` | Yonah reset vector. Single-density DDR2 at `50` and `51`. The synthetic receive window moves with `--x60-preamble`. RAM is capped by installed capacity, not proof of JEDEC initialization. HPET timer 0 supports legacy IRQ0 replacement. Use `--x60-ahci` with `--disk` for native SATA. |
| `x61`, `x220` | Merom or Sandy Bridge reset vector. Legacy TIS. The X220 uses calibrated DDR3 training. |
| `t430` | Ivy Bridge (i5-3320M) reset vector with a QM77 Panther Point PCH and xHCI. Legacy TIS. DDR3 training uses the X220 calibration. One flash part of the image size stands in for the 8 MiB + 4 MiB pair. |
| `k11`, `fw16`, `s8040`, `s8047`, `s4056-genoa`, `s4056-turin` | PSP handoff with preinitialized memory and synthetic platform data. Coverage counts assumed SMU, MPIO and PSP replies across both sockets. |
| `mj11`, `s8030-rome`, `s8030-milan` | PSP handoff. Selected SMU and PSP acknowledgements appear as `AssumedSuccess` in coverage. |
| `md25-cg0` | Venice model with a separate mailbox log. |
| `b450-*`, `ms7b90-*` | ASRock B450 Pro4 and MSI MS-7B90 (B450M-S01, BIOS of the B450M BAZOOKA PLUS). PSP handoff with preinitialized memory. `*-5950x` has two CCDs and takes `--cores 16 --smt` for the retail part; `--core-map` fuses off cores as other parts have it. The MSI BIOS halts at POST code `D6` without a display adapter, so a CPU without graphics needs `--vga`, or "VGA Detection" set to "Ignore" in Setup. |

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

## Breaking the hardware

A boot on a perfect machine says little about what firmware does when a
register, a link or a timer misbehaves. On AMD boards `--fault` breaks a
register for the guest. The addresses are those of a trace, where the host
bridge names the SMN register behind an access:

```sh
femu rom.bin --machine ms7b90-vermeer --no-trace --fast-forward \
    --expect-serial 'starting the payload' \
    --fault smn:3b1057c=ff          # the SMU refuses every message
    # mem:fed81e77=stuck            a status that never changes
    # msr:c0010015=lost             a write that doesn't arrive
    # io:4f=^ff@12+1                the 13th read inverted, the others right
```

The counts go on across resets. Firmware should reach its goal or stop with a message. To cover a boot, take
the registers it reads from one trace and run it once per register and effect:
without a trace file and with `--fast-forward` a boot of one core takes about
two seconds.

`--jitter <seed>` stalls single processors, which otherwise run in step and
always win or lose a race the same way. `--fast-forward` never skips time while
more than one processor runs. It is for firmware only: Linux hangs in its timer
check with it.

`--flash-cut <n>` cuts the power halfway through the nth program or erase of
the flash and stops there. `--save-flash` keeps what is left of it. Boot that
image to see what firmware makes of a half-written flash. A run that ends before
the nth write fails, so count up from 1 until it does to try them all:

```sh
femu board.rom --machine s8030-rome --no-trace --flash-cut 7:25 --save-flash torn.rom
femu torn.rom --machine s8030-rome --no-trace --expect-serial 'starting the payload'
```

## Checking who owns DMA memory

A SATA command normally ends before firmware can do anything wrong. With
`--check-dma <ns>` it takes that long, and femu reports when the processor
writes to the command's header, table or buffers meanwhile, or reads a buffer
that the disk still has to fill:

```sh
femu x60.rom --machine x60 --spd 50=ddr2.spd --x60-ahci --disk disk.img \
    --no-trace --max-instructions 4000000000 --check-dma 20000
```

The reports are with the violations of the PCI endpoint at the end of the run.
Each gives the address of the instruction. Only loads and stores count, not
running code from a buffer that is still being filled. femu looks at the table
and buffers of a new command up to 64 instructions after it is issued. This
does not show missing memory barriers or cache flushes, because femu has no
caches that DMA bypasses. The run takes about twice as long.

## Testing Intel flash writes

A BIOS-only build padded with `ff` has no Intel Flash Descriptor. On an X61
or X220 the controller reports `FDV=0`, so firmware can boot but may refuse
writes such as saving memory training. Prefer a complete image from your
board. If you have only a padded build, the `with-ifd` example can supply
an **emulation-only** descriptor. Give the BIOS offset in hex, for example
`280000` on a stock 4 MiB X61, or `500000` on an 8 MiB X220.

```sh
cargo run --release -p femu-spi --example with-ifd -- \
    lenovo-x61-4m.pflash 280000 > x61-test.rom
```

The example requires erased padding and describes only the descriptor and
BIOS regions. It does not reproduce the board's ME, GbE, straps or access
permissions. Never flash this image. Use `--save-flash after.rom` and boot
`after.rom` in a new process to test whether firmware reuses its data.

## Boot an Allwinner board

Pass the image of the whole SD card. fstart's build leaves the part that starts
8 KiB into the card:

```sh
truncate -s 8K sd.img && cat orangepi-r1.ffs >> sd.img
cargo run --release -- sd.img --machine orangepi-r1 --no-trace \
    --max-instructions 1000000000 --event-log events.log
```

The machines are `orangepi-r1`, `bananapi-m1`, `orangepi-pc2` and
`licheerv-dock`. [What they model](architecture.md#the-allwinner-socs) has its
limits. Look at the event log if the console stays silent: it says when the UART
sends at a rate or on pins that no terminal reads.

## Boot an AST2700 BMC

Pass the whole flash image (`.static.mtd`). The silicon revision, A1 or A2,
follows from its layout. UART12 is the console. Lines from the coprocessors
start with `[ssp]` or `[tsp]`.

```sh
cargo run --release -- obmc-phosphor-image-ast2700-dcscm.static.mtd \
    --machine ast2700 --no-trace --max-instructions 200000000000 \
    --expect-serial 'login:'
```
