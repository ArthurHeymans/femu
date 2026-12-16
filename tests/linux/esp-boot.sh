#!/usr/bin/env bash
# UEFI firmware boots the disk from esp-disk.sh, and Linux starts every CPU.
set -euo pipefail
rom=${1:?usage: bash tests/linux/esp-boot.sh ROM DISK MACHINE [CORES]}
disk=${2:?missing disk image from esp-disk.sh}
machine=${3:?missing machine}
cores=${4:-1}
exec "${FEMU:-target/release/femu}" "$rom" --machine "$machine" --cores "$cores" \
    --disk "$disk" --no-trace --max-instructions 2000000000 \
    --expect-serial "FEMU: x86-64 PID 1 counts $cores online CPUs"
