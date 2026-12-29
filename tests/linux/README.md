# X60 reset-to-userspace check

Use an X60 flash image containing a BIOS payload. The `halt` payload used by
`tests/x60.sh` deliberately stops after ramstage. It cannot boot a disk.

## Firmware

In an fstart checkout with the X60 build prerequisites, build the board and
its SeaBIOS payload. This example uses fstart `d2a04c03d8` and the fstart
SeaBIOS 1.17.0 build. Use the resulting `lenovo-x60-2m.pflash` file, not the
`.ffs` file. No VGA option ROM is needed for the serial console.

```sh
nix build .#seabios
cargo fbuild assemble -b lenovo-x60 --release --payload coreboot \
  --kernel result/bios.bin.elf --payload-file etc/sercon-port=result/sercon-port
```

## Disk

Start with a clean Linux source tree and a new output directory. The supplied
configuration is for 32-bit x86 with PAE, not x86-64. The kernel uses an
initramfs as its root filesystem. Only the BIOS and Syslinux need disk access.
The host needs the Linux build dependencies including LZ4, GNU binutils,
dosfstools, mtools and BIOS Syslinux 6.04. Run these commands in FEMU:

```sh
linux=/path/to/linux  # tested with 7.1, commit 93d2e8cb2bda
build=$(mktemp -d)
cp tests/linux/defconfig "$build/.config"
make -C "$linux" ARCH=i386 O="$build" olddefconfig
make -C "$linux" ARCH=i386 O="$build" -j8 bzImage
bash tests/linux/disk.sh "$build" /usr/lib/syslinux/modules/bios "$build/x60.img"
```

The disk contains a Syslinux boot sector, bzImage and a separate initramfs.
The `/init` binary uses `int 0x80` to check its PID and write to the console.
To check just the disk independently, boot it under QEMU:

```sh
qemu-system-i386 -cpu coreduo -m 256 -display none -serial stdio \
  -drive file="$build/x60.img",format=raw,if=ide,snapshot=on
```

## FEMU

```sh
cargo build --release
bash tests/linux/boot.sh /path/to/lenovo-x60-2m.pflash /path/to/spd-50.bin "$build/x60.img"
```

The test uses the reset vector, one DDR2 SPD and an emulated ATA disk. It
does not pass a kernel, command line or initrd to FEMU. Only a serial message
from PID 1 satisfies the expectation. QEMU continues running after the marker;
FEMU stops on it. This does not test a Linux storage driver or a distribution.

The compatibility path can enumerate the same ATA drive twice. Use the
following test to exercise a SATA disk without an IDE alias.

## Native AHCI and an ext2 root

This variant uses the same firmware, but **no initramfs**. Linux must drive
ICH7-M SATA itself to mount the second partition. Start in FEMU with `linux`
set as above. The additional host tools are `sfdisk` and `mkfs.ext2`. Use
Syslinux's BIOS modules and its 440-byte `mbr.bin` from the same package.

```sh
build=$(mktemp -d)
cp tests/linux/defconfig "$build/.config"
"$linux/scripts/config" --file "$build/.config" \
  -d BLK_DEV_INITRD -e KALLSYMS -e X86_UP_APIC -e X86_UP_IOAPIC \
  -e ACPI -d ACPI_AC -d ACPI_BATTERY -d ACPI_PROCESSOR -d CPU_IDLE \
  -e BLOCK -e PCI -d PCI_MSI -e SCSI -e BLK_DEV_SD -e ATA -e SATA_AHCI \
  -d ATA_SFF -d INPUT -d VT -e EXT2_FS
make -C "$linux" ARCH=i386 O="$build" olddefconfig
make -C "$linux" ARCH=i386 O="$build" -j8 bzImage
bash tests/linux/ahci-disk.sh "$build" /usr/lib/syslinux/modules/bios \
  /usr/lib/syslinux/mbr/mbr.bin "$build/ahci.img"
cargo build --release
bash tests/linux/ahci-boot.sh /path/to/lenovo-x60-2m.pflash \
  /path/to/spd-50.bin "$build/ahci.img"
```

`--x60-ahci` connects the image to port 0. Firmware must switch PCI 00:1f.2
from IDE mode to AHCI, assign BAR5, enable the port and allow bus mastering.
The BIOS and Syslinux read the active FAT16 partition. Linux uses the ACPI
routing tables, I/O APIC and INTx instead of MSI. It mounts `/dev/sda2`
read-only. `/sbin/init` verifies its PID, opens `/etc/femu-id` and copies
its contents to the console. That file is the only source of the marker on
the disk. The test checks the kernel driver, partition and mount messages too.

SeaBIOS can report an AHCI sequencing violation in FEMU: it clears FRE and
ST together while stopping the command engine. The emulator records this
rather than suppressing it. This test does not cover NCQ or writes to the
root filesystem.

With `-e PCI_MSI` instead of `-d PCI_MSI` in the configuration, Linux takes
messages from the controller, as it does on a real X60. The `ata1` line in the
log then names an IRQ above 23.

## x86-64 on UEFI firmware

One disk boots every board whose UEFI firmware has its console on COM1. The
kernel has its initramfs and command line built in and drives no disk. PID 1
prints how many processors it may run on. The host needs the Linux build
dependencies including LZ4, GNU binutils, dosfstools, mtools and `sfdisk`.

```sh
linux=/path/to/linux  # tested with 7.3
build=$(mktemp -d)
bash tests/linux/esp-disk.sh "$linux" "$build" "$build/esp.img"
cargo build --release
bash tests/linux/esp-boot.sh msi-s4056-uefi.rom "$build/esp.img" s4056-genoa 4
bash tests/linux/esp-boot.sh tyan-s8040-uefi.rom "$build/esp.img" s8040 4
```

CrabEFI finds the kernel through `/loader/entries/femu.conf`. Other firmware
starts `/EFI/BOOT/BOOTX64.EFI`, which is the same file.

## Framework 16 lid

Use a Lotus ROM and a local EFI disk with its FAT partition at 1 MiB. The
bootloader must load `/vmlinuz` and `/initramfs.cpio` and send kernel
messages to the Lotus UART. The tested GRUB entry uses:

```text
linux /vmlinuz earlycon=uart8250,mmio32,0xfedc9000,115200n8 console=uart8250,mmio32,0xfedc9000,115200n8 rdinit=/init nokaslr
initrd /initramfs.cpio
```

The boot test disk used for PCIe checks may lack evdev. The configuration
below builds ACPI button, evdev, devtmpfs, sysfs and AMD interrupt remapping
into Linux 7.3. It is for emulation only. Use a clean kernel source tree,
the kernel build dependencies, LZ4, musl-gcc with Linux UAPI headers, cpio
and mtools. Set `CC` to override musl-gcc.

```sh
linux=/path/to/linux-7.3
build=$(mktemp -d)
cp tests/linux/fw16_defconfig "$build/.config"
make -C "$linux" ARCH=x86_64 O="$build" olddefconfig
make -C "$linux" ARCH=x86_64 O="$build" -j8 bzImage
cp LINUX.img "$build/lid.img"
mcopy -o -i "$build/lid.img@@1M" "$build/arch/x86/boot/bzImage" ::/vmlinuz
cargo build --release
bash tests/linux/fw16-lid.sh framework-lotus.rom "$build/lid.img"
```

For vendor 4.05, pass the flash saved at the first reset instead of the
fstart ROM and the matching CMOS file as argument three. `FEMU` selects
another binary. The script replaces the initramfs on a temporary disk copy.

PID 1 opens the evdev device that advertises `SW_LID` before it prints the
first marker. It requires close and open reports, then masks GPE 0x0b via
sysfs. The last close must set the chipset status bit without delivering a
switch event during the next 500 ms of guest time.

## Framework 16 power and suspend

Use the disk prepared above. If you built it before the suspend test was
added, rebuild the kernel with the current `fw16_defconfig`. The guest
needs `CONFIG_SUSPEND` and `CONFIG_PM_SLEEP_DEBUG` as well as ACPI battery,
AC adapter and thermal support. The test turns on PM debug messages and
keeps the console active while devices are suspended.

```sh
bash tests/linux/fw16-power.sh framework-lotus.rom "$build/lid.img"
```

The vendor flash and CMOS arguments work as in the lid test. PID 1 opens
the lid input device before suspend. Otherwise the Linux button driver
ignores the wake notification. On each of two cycles it waits for a close,
writes `freeze` to `/sys/power/state` and checks for the open on return.
The script opens the lid 250 ms after Linux reports `PM: suspend-to-idle`.
It checks for two IRQ 9 wakeups and two suspend exits.

After resume the guest checks the charger and battery via `power_supply`,
including a discharge below the low threshold and a return to charging.
It requires the EC GPE counter to advance on each change. The final check
reads the ACPI die temperature again after the next EC sampling interval.
The kernel boots from an initramfs. This test does not check SSD power
loss, PCIe retraining, touchpad or USB recovery, or AMD S0i3 residency.

## Framework 16 S0i3

This test needs a GPT disk with the same bootloader and UART setup as the
lid test. Enable storage, the AMD PMC and the I2C controller in its kernel.
The commands below assume Linux 7.3 and the tools listed above.

```sh
linux=/path/to/linux-7.3
build=$(mktemp -d)
cp tests/linux/fw16_defconfig "$build/.config"
"$linux/scripts/config" --file "$build/.config" -e BLOCK -e BLK_DEV_NVME \
    -e X86_PLATFORM_DEVICES -e AMD_PMC -d AMD_MP2_STB -e I2C_CHARDEV \
    -e I2C_DESIGNWARE_CORE -e I2C_DESIGNWARE_PLATFORM -e PINCTRL_AMD \
    -e HID_MULTITOUCH -e I2C_HID_ACPI -e DEBUG_FS
make -C "$linux" ARCH=x86_64 O="$build" olddefconfig
make -C "$linux" ARCH=x86_64 O="$build" -j8 bzImage
cp LINUX.img "$build/pm.img"
mcopy -o -i "$build/pm.img@@1M" "$build/arch/x86/boot/bzImage" ::/vmlinuz
cargo build --release
bash tests/linux/fw16-s0i3.sh framework-lotus.rom "$build/pm.img"
```

PID 1 reads the GPT header with `O_DIRECT` before suspend and after each
wake. It reads IOMUX 19 and 20 through the host bridge's SMN index and
data ports, then waits for a tap on the same evdev file descriptor. It
checks the PixArt I2C ID, both axis ranges, three distinct coordinate pairs
and contact press and release. Reporting the old coordinates or leaving a
stale input device registered cannot pass. The script requires the kernel's
`hid-multitouch` driver and the I2C and GPIO options above.

To check the archived images from unit 00516, run the same test with the
corresponding expected failure. `EXPECT` changes the test assertions only.

```sh
EXPECT=ec bash tests/linux/fw16-s0i3.sh cleanup.rom "$build/pm.img"
EXPECT=mux bash tests/linux/fw16-s0i3.sh exp1.rom "$build/pm.img"
EXPECT=retrain bash tests/linux/fw16-s0i3.sh iomux-fix.rom "$build/pm.img"
bash tests/linux/fw16-s0i3.sh per_port.rom "$build/pm.img"
```

The first ROM loses both ACPI EC ports when eSPI window 0 moves and Linux
cannot complete the wake query. The second keeps the EC but restores both
I2C pins to function zero. Linux must report `-121` on the PixArt resume,
as it did on unit 00516. The third fixes the pins but tries to retrain
an SSD still in reset. Disk reads must succeed in that case, just as on the
board. The final image uses MPIO action 3 for this link and skips the wait.

The default check requires an actual reset on both cycles. Vendor 4.05's
`PWDI` saves link settings without asserting GPIO78. `PWEN` only restores
the link when it sees that pin low. The model infers that power firmware
asserts reset on entry from the uploaded GPIO policy, MPIO command 0x25
and the endpoint and root port PMCSR values. The event log distinguishes
this case with `S0i3 PMFW`. A wrong wrapper, local port, function or PMCSR
offset does not qualify. fstart asserts reset directly in `_OFF`.

The virtual drive supports single-vector MSI and legacy INTA. With MSI
disabled the vendor AML selected NBIO input 18 while the bridge routed
INTA to 14. The legacy mismatch remains open.

The timing model covers the retrain penalty only. An idle interval in
femu is not a measurement of silicon residency or power consumption.

## Framework 16 USB-C PD and UCSI

Use the disk prepared above with `CONFIG_USB_SUPPORT`, `CONFIG_TYPEC`,
`CONFIG_TYPEC_UCSI`, `CONFIG_UCSI_ACPI` and `CONFIG_USB_ROLE_SWITCH`
enabled in Linux 7.3.

```sh
bash tests/linux/fw16-ucsi.sh framework-lotus.rom "$build/ucsi.img"
```

The vendor flash and CMOS arguments work as in the lid test. The test
boots with a 20 V / 5 A USB-PD charger on connector 1 and verifies all
four Type-C ports, the negotiated `ucsi-source-psy` voltage and current,
and AC online state. It then hotplugs a reverse-oriented USB-C device on
connector 2, completes one suspend-to-idle and lid-wake cycle (verifying
`ucsi_resume_work` re-enables notifications without error), unplugs
connector 1 (requiring AC offline), and plugs a 15 V / 3 A charger into
connector 4, requiring an EC GPE 0x0b interrupt for each change.

## A NIC behind the AMD IOMMU

Use an fstart image with a UEFI payload for the MSI S4056 or the Tyan S8040.
The kernel does not need a root filesystem. It asks for a DHCP lease with the
82574L driver before it looks for one. The host needs `sfdisk` and mtools.

```sh
build=$(mktemp -d)
make -C "$linux" ARCH=x86_64 O="$build" \
  KCONFIG_ALLCONFIG="$PWD/tests/linux/nic.config" tinyconfig
make -C "$linux" ARCH=x86_64 O="$build" -j8 bzImage
bash tests/linux/nic.sh msi-s4056-uefi.rom "$build/arch/x86/boot/bzImage"
```

The lease needs interrupts through the NBIO IOAPIC and DMA through page tables
in strict mode. The test fails if Linux turned the IOMMU off, or if the NIC or
the IOMMU reached for something that is not memory. The I210 model does not
have the descriptors that Linux uses.
