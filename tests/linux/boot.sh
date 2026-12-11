#!/usr/bin/env bash
# This deliberately takes a flash image and a disk, not a host kernel.
set -euo pipefail
rom=${1:?X60 firmware with SeaBIOS}
spd=${2:?DDR2 SPD}
disk=${3:?Syslinux disk image}
femu=${4:-target/release/femu}
exec "$femu" "$rom" --machine x60 --spd "50=$spd" --disk "$disk" \
    --no-trace --max-instructions 2000000000 \
    --expect-serial 'FEMU: Linux PID 1 reached userspace'
