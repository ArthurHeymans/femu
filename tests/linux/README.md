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

Known gaps in the X60 run: SeaBIOS times out probing USB controllers, and
both IDE and SATA enumerate the same emulated ATA drive. Although fstart
requests AHCI, this boot exercises the ATA compatibility path, not AHCI DMA.
Do not treat reaching userspace as verification of those controllers.
