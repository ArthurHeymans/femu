#!/usr/bin/env bash
# Run real ACPI sleep, lid wake, power-supply and thermal drivers in one boot.
set -euo pipefail
rom=${1:?usage: bash tests/linux/fw16-power.sh LOTUS.rom LINUX.img [CMOS]}
disk=${2:?missing EFI Linux disk}
cmos=()
if [[ -n ${3:-} ]]; then cmos=(--cmos "$3"); fi
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/root/dev"
"${CC:-musl-gcc}" -Os -static -s "$(dirname "$0")/fw16-power.c" -o "$tmp/root/init"
(cd "$tmp/root"; printf 'dev\ninit\n' | cpio -o -H newc >../initramfs.cpio)
cp --reflink=auto "$disk" "$tmp/linux.img"
mcopy -o -i "$tmp/linux.img@@1M" "$tmp/initramfs.cpio" ::/initramfs.cpio

# Initial TZ00..TZ03 samples come from unit 00516 running fstart. The
# installed pack, cable changes and die temperature step are test inputs.
if ! "${FEMU:-target/release/femu}" "$rom" --machine fw16 --cores 2 "${cmos[@]}" \
    --disk "$tmp/linux.img" --max-instructions 4200000000 --no-trace --event-log "$tmp/events" \
    --fw16-battery 60:1500 --fw16-temp ambient=34 --fw16-temp charger=37 \
    --fw16-temp apu=40 --fw16-temp die=58 \
    --fw16-lid 'close@close for suspend 1' --fw16-lid 'open+250ms@PM: suspend-to-idle' \
    --fw16-lid 'close@close for suspend 2' --fw16-lid 'open+250ms@PM: suspend-to-idle' \
    --fw16-charger 'disconnected@AC=1 battery=60 Charging' \
    --fw16-battery '8:1500@AC=0 battery=60 Discharging' \
    --fw16-charger 'connected@AC=0 battery=8 Discharging' \
    --fw16-temp 'die=85@die initial=' --expect-serial 'power test passed' 2>"$tmp/log"; then
    grep -E 'suspend|wakeup|close for|AC=|die |cannot|panic|stopped:|femu:' "$tmp/log" >&2 || tail -30 "$tmp/log" >&2
    grep -E 'GEVENT11|Lotus EC host power' "$tmp/events" >&2 || :
    exit 1
fi
grep -E 'PM: (suspend entry|Triggering wakeup|suspend exit)|AC=|die |power test passed' "$tmp/log"
# A stale entry bit can let Linux resume twice while the EC never returns
# to its runtime mask. Require both EC transitions in each cycle.
grep -F 'Lotus EC host power' "$tmp/events"
if [[ $(awk '/Lotus EC host power/ {print $NF}' "$tmp/events") != $'Standby\nRunning\nStandby\nRunning' ]]; then
    echo 'Expected two complete EC standby cycles' >&2
    exit 1
fi
for marker in 'PM: suspend entry (s2idle)' 'PM: Triggering wakeup from IRQ 9' 'PM: suspend exit'; do
    if [[ $(grep -Fc "$marker" "$tmp/log") != 2 ]]; then
        echo "Expected two occurrences of $marker" >&2
        exit 1
    fi
done
