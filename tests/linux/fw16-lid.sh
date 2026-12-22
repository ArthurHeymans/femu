#!/usr/bin/env bash
# Boot a copy of the Lotus EFI disk with a PID 1 that reads Linux input events.
set -euo pipefail
rom=${1:?usage: bash tests/linux/fw16-lid.sh LOTUS.rom LINUX.img [CMOS]}
disk=${2:?missing EFI Linux disk}
cmos=()
if [[ -n ${3:-} ]]; then cmos=(--cmos "$3"); fi
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/root/dev"
"${CC:-musl-gcc}" -Os -static -s "$(dirname "$0")/fw16-lid.c" -o "$tmp/root/init"
(cd "$tmp/root"; printf 'dev\ninit\n' | cpio -o -H newc >../initramfs.cpio)
cp --reflink=auto "$disk" "$tmp/linux.img"
mcopy -o -i "$tmp/linux.img@@1M" "$tmp/initramfs.cpio" ::/initramfs.cpio
if ! "${FEMU:-target/release/femu}" "$rom" --machine fw16 --cores 2 "${cmos[@]}" \
    --disk "$tmp/linux.img" --max-instructions 3600000000 --no-trace \
    --event-log "$tmp/events" --fw16-lid 'close@lid listener ready' \
    --fw16-lid 'open@SW_LID=1' --fw16-lid 'close@lid GPE masked' \
    --expect-serial 'lid cycle passed' 2>"$tmp/log"; then
    grep -E 'lid |SW_LID|panic|stopped:|femu:' "$tmp/log" >&2 || tail -30 "$tmp/log" >&2
    exit 1
fi
grep -E 'lid listener|SW_LID|lid GPE|lid cycle' "$tmp/log"
# Prove the final close reached GPE 11 even though no event reached evdev.
# Other firmware may leave unrelated GPEs enabled.
grep -E 'GEVENT11 GPE0_STS=0x[[:xdigit:]]{5}[89a-f].. GPE0_EN=0x[[:xdigit:]]{5}[0-7]..$' "$tmp/events"
