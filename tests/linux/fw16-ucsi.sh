#!/usr/bin/env bash
# Exercise Linux ucsi_acpi + Type-C PD negotiation and hotplug on Lotus.
set -euo pipefail
rom=${1:?usage: bash tests/linux/fw16-ucsi.sh LOTUS.rom LINUX.img [CMOS]}
disk=${2:?missing EFI Linux disk}
cmos=()
if [[ -n ${3:-} ]]; then cmos=(--cmos "$3"); fi
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/root/dev"
"${CC:-musl-gcc}" -Os -static -s "$(dirname "$0")/fw16-ucsi.c" -o "$tmp/root/init"
(cd "$tmp/root"; printf 'dev\ninit\n' | cpio -o -H newc >../initramfs.cpio)
cp --reflink=auto "$disk" "$tmp/linux.img"
mcopy -o -i "$tmp/linux.img@@1M" "$tmp/initramfs.cpio" ::/initramfs.cpio

if ! "${FEMU:-target/release/femu}" "$rom" --machine fw16 --cores 2 "${cmos[@]}" \
    --disk "$tmp/linux.img" --max-instructions 4600000000 --no-trace --event-log "$tmp/events" \
    --fw16-usbc '1=charger:20000:5000' \
    --fw16-usbc '2=device:alt:rev@ucsi ready' \
    --fw16-lid 'close@close for suspend' --fw16-lid 'open+250ms@PM: suspend-to-idle' \
    --fw16-usbc '1=unplug@port1 device ready' \
    --fw16-usbc '4=charger:15000:3000@port0 unplugged' \
    --expect-serial 'ucsi test passed' 2>"$tmp/log"; then
    grep -E 'ucsi|USBC|typec|port[0-3]|suspend|wakeup|close for|timeout|unexpected|cannot|panic|stopped:|femu:' "$tmp/log" >&2 || tail -40 "$tmp/log" >&2
    grep -E 'GEVENT11|Lotus EC host power' "$tmp/events" >&2 || :
    exit 1
fi
grep -E 'PM: (suspend entry|Triggering wakeup|suspend exit)|ucsi|port1 device ready|port0 unplugged|ucsi test passed' "$tmp/log"
if grep -qE 'ACPI BIOS Error|AE_NOT_FOUND|failed to re-enable notifications|PPM init failed' "$tmp/log"; then
    grep -E 'ACPI BIOS Error|AE_NOT_FOUND|failed to re-enable notifications|PPM init failed' "$tmp/log" >&2
    exit 1
fi
if ! grep -q 'pci 0000:00:08.3: \[1022:14eb\]' "$tmp/log"; then
    echo 'Expected Internal Bus C USB4 bridge 0000:00:08.3' >&2
    exit 1
fi
if [[ $(awk '/Lotus EC host power/ {print $NF}' "$tmp/events") != $'Standby\nRunning' ]]; then
    echo 'Expected one complete EC standby cycle' >&2
    exit 1
fi
for marker in 'PM: suspend entry (s2idle)' 'PM: Triggering wakeup from IRQ 9' 'PM: suspend exit'; do
    if [[ $(grep -Fc "$marker" "$tmp/log") != 1 ]]; then
        echo "Expected one occurrence of $marker" >&2
        exit 1
    fi
done
