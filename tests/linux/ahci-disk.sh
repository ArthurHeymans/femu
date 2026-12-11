#!/usr/bin/env bash
# MBR, active Syslinux FAT16 partition, and a separate Linux ext2 root.
set -euo pipefail
kernel=${1:?Linux build tree}
modules=${2:?Syslinux BIOS module directory}
mbr=${3:?Syslinux mbr.bin}
out=${4:?new disk image path}
[[ ! -e $out ]] || { echo "refusing to overwrite $out" >&2; exit 1; }
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
mkdir -p "$d/root"/{dev,etc,sbin}
as --32 -o "$d/init.o" "$(dirname "$0")/root-init.S"
ld -m elf_i386 -z noexecstack -o "$d/root/sbin/init" "$d/init.o"
echo 'FEMU: PID 1 read /etc/femu-id from ext2' >"$d/root/etc/femu-id"
mkfs.ext2 -q -F -b 1024 -d "$d/root" "$d/ext2" 16384
cat >"$d/syslinux.cfg" <<'CFG'
SERIAL 0 115200
DEFAULT linux
PROMPT 0
LABEL linux
  KERNEL bzImage
  APPEND root=/dev/sda2 rootfstype=ext2 ro console=ttyS0,115200 earlyprintk=serial,ttyS0,115200 loglevel=8
CFG
mkfs.fat -C -F 16 -h 2048 "$d/fat" 32768
syslinux --install "$d/fat"
if ! mdir -ai "$d/fat" ::ldlinux.c32 >/dev/null 2>&1; then
    mcopy -i "$d/fat" "$modules/ldlinux.c32" ::
fi
mcopy -i "$d/fat" "$d/syslinux.cfg" "$kernel/arch/x86/boot/bzImage" ::
truncate -s 49M "$d/disk"
sfdisk -q "$d/disk" <<'PT'
label: dos
start=2048, size=65536, type=6, bootable
start=67584, size=32768, type=83
PT
dd if="$mbr" of="$d/disk" bs=440 count=1 conv=notrunc status=none
dd if="$d/fat" of="$d/disk" bs=1M seek=1 conv=notrunc status=none
dd if="$d/ext2" of="$d/disk" bs=1M seek=33 conv=notrunc status=none
mv "$d/disk" "$out"
