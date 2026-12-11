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
rather than suppressing it. This test does not cover MSI, NCQ or writes to
the root filesystem.
