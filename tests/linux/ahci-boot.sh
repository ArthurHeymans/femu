#!/usr/bin/env bash
# Require the kernel's storage driver, partition scan, root mount and user read.
set -euo pipefail
rom=${1:?X60 firmware with SeaBIOS}
spd=${2:?DDR2 SPD}
disk=${3:?Syslinux + ext2 disk image}
femu=${4:-target/release/femu}
log=$(mktemp)
trap 'rm -f "$log"' EXIT
"$femu" "$rom" --machine x60 --spd "50=$spd" --x60-ahci --disk "$disk" \
    --no-trace --max-instructions 2500000000 \
    --expect-serial 'FEMU: PID 1 read /etc/femu-id from ext2' 2>&1 | tee "$log"
grep -Fq 'ahci 0000:00:1f.2:' "$log"
grep -Fq 'sda: sda1 sda2' "$log"
grep -Fq 'VFS: Mounted root (ext2 filesystem) readonly on device 8:2' "$log"
