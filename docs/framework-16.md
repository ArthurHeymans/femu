# Framework Laptop 16

The Framework Laptop 16 AMD 7040 board is called Lotus. Use `--machine fw16`.
Run the commands below from the repository root after `cargo build --release`.

To reproduce a failure seen on a laptop, start with the
[Linux resume test](../tests/linux/README.md#framework-16-s0i3). The archived
ROMs distinguish three failures: the embedded controller stops responding,
the touchpad loses its I2C pins, or firmware tries to retrain an SSD still
in reset. The last case delays wake even though disk reads succeed.

## M.2 sockets and the expansion bay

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

## Checks at firmware handoff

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
[resume regression instructions](../tests/linux/README.md#framework-16-s0i3).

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

## Touchpad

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

## Embedded controller inputs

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
  Charge stays fixed between samples. The model does not simulate battery
  chemistry. For USB-C negotiation, see the [Linux USB-C test](../tests/linux/README.md#framework-16-usb-c-pd-and-ucsi).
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
zones. See [the Linux test instructions](../tests/linux/README.md#framework-16-lid).
