#!/usr/bin/env bash
# Boot either fstart or the vendor image saved at its first reset.
set -euo pipefail
rom=${1:?usage: bash tests/linux/fw16-gpe.sh LOTUS.rom LINUX.img [CMOS]}
disk=${2:?missing EFI Linux disk}
cmos=()
if [[ -n ${3:-} ]]; then cmos=(--cmos "$3"); fi
log=$(mktemp)
trap 'rm -f "$log"' EXIT
if ! "${FEMU:-target/release/femu}" "$rom" --machine fw16 --cores 2 --disk "$disk" \
    "${cmos[@]}" --no-trace --coverage --max-instructions 3600000000 \
    --expect-serial "${INIT_MARKER:-VENICE LINUX USERSPACE UP}" 2>"$log"; then
    tail -30 "$log" >&2
    exit 1
fi

# Linux can reach init even if every status and enable byte reads as 0xff.
# Only the vendor AML produced spurious events. Check the I/O gaps on both.
if grep -E 'No handler or method for GPE|Unmapped (read|write) IO\+0000042[0-7]/' "$log" >&2; then
    exit 1
fi
if ! grep -Eq 'ACPI: EC: GPE=0x0?[bB]([[:space:]]|$)' "$log"; then
    echo 'Linux did not register the Lotus EC on GPE 0x0b' >&2
    exit 1
fi
