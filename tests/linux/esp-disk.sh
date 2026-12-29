#!/usr/bin/env bash
# Build an x86-64 kernel with init64.S as its built-in initramfs, then a GPT
# disk with one EFI system partition. CrabEFI boots it from
# /loader/entries/femu.conf; other UEFI firmware loads /EFI/BOOT/BOOTX64.EFI.
# Both are the same EFI stub kernel. Its built-in command line overrides
# whatever the loader passes, so every board boots the same way.
set -euo pipefail
linux=${1:?Linux source tree}
build=${2:?kernel build directory, created or reused}
out=${3:?new disk image path}
[[ ! -e $out ]] || { echo "refusing to overwrite $out" >&2; exit 1; }
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$build/femu-init"
build=$(cd "$build" && pwd)
as --64 -o "$build/femu-init/init.o" "$here/init64.S"
ld -m elf_x86_64 -z noexecstack -o "$build/femu-init/init" "$build/femu-init/init.o"
printf 'dir /dev 755 0 0\nnod /dev/console 600 0 0 c 5 1\nfile /init %s 755 0 0\n' \
    "$build/femu-init/init" >"$build/femu-init/list"
cp "$here/x86_64-defconfig" "$build/.config"
"$linux/scripts/config" --file "$build/.config" \
    --set-str INITRAMFS_SOURCE "$build/femu-init/list"
export KBUILD_BUILD_TIMESTAMP='1980-01-01 00:00:00 UTC' KBUILD_BUILD_USER=femu \
    KBUILD_BUILD_HOST=femu KBUILD_BUILD_VERSION=1
make -C "$linux" ARCH=x86_64 O="$build" olddefconfig
make -C "$linux" ARCH=x86_64 O="$build" -j"$(nproc)" bzImage
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
printf 'default femu.conf\ntimeout 0\n' >"$d/loader.conf"
printf 'title femu x86-64 PID 1\nlinux /EFI/BOOT/BOOTX64.EFI\n' >"$d/femu.conf"
cp "$build/arch/x86/boot/bzImage" "$d/BOOTX64.EFI"
touch -d '1980-01-01 00:00:00 UTC' "$d"/*
mkfs.fat --invariant -C -F 16 -n ESP -h 2048 "$d/esp" 32768
mmd -i "$d/esp" ::/EFI ::/EFI/BOOT ::/loader ::/loader/entries
mcopy -m -i "$d/esp" "$d/BOOTX64.EFI" ::/EFI/BOOT/
mcopy -m -i "$d/esp" "$d/loader.conf" ::/loader/
mcopy -m -i "$d/esp" "$d/femu.conf" ::/loader/entries/
truncate -s 34M "$d/disk"
sfdisk -q "$d/disk" <<'PT'
label: gpt
label-id: 4645D055-0000-4000-8000-000000000000
start=2048, size=65536, type=C12A7328-F81F-11D2-BA4B-00A0C93EC93B, uuid=4645D055-0000-4000-8000-000000000001, name="ESP"
PT
dd if="$d/esp" of="$d/disk" bs=1M seek=1 conv=notrunc status=none
mv "$d/disk" "$out"
