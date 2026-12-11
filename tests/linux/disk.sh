#!/usr/bin/env bash
# Build a BIOS disk without root or loop devices. Pass the Linux build tree
# and the directory containing the matching BIOS Syslinux modules.
set -euo pipefail
kernel=${1:?Linux build tree}
modules=${2:?Syslinux BIOS module directory}
out=${3:?new disk image path}
[[ ! -e $out ]] || { echo "refusing to overwrite $out" >&2; exit 1; }
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
as --32 -o "$d/init.o" "$(dirname "$0")/init.S"
ld -m elf_i386 -z noexecstack -o "$d/init" "$d/init.o"
printf 'dir /dev 755 0 0\nnod /dev/console 600 0 0 c 5 1\nfile /init %s 755 0 0\n' "$d/init" >"$d/list"
"$kernel/usr/gen_init_cpio" "$d/list" >"$d/init.cpio"
cat >"$d/syslinux.cfg" <<'CFG'
SERIAL 0 115200
DEFAULT linux
PROMPT 0
LABEL linux
  KERNEL bzImage
  APPEND initrd=init.cpio console=ttyS0,115200 earlyprintk=serial,ttyS0,115200 loglevel=8
CFG
mkfs.fat -C -F 16 "$d/disk" 32768
syslinux --install "$d/disk"
if ! mdir -ai "$d/disk" ::ldlinux.c32 >/dev/null 2>&1; then
    mcopy -i "$d/disk" "$modules/ldlinux.c32" ::
fi
mcopy -i "$d/disk" "$d/syslinux.cfg" "$kernel/arch/x86/boot/bzImage" "$d/init.cpio" ::
mv "$d/disk" "$out"
