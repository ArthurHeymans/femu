#!/usr/bin/env bash
# Require the actual OS hint, package idle, physical restore and post-wake I/O.
# EXPECT selects the symptom required of an archived image, never emulator policy.
set -euo pipefail
rom=${1:?usage: bash tests/linux/fw16-s0i3.sh LOTUS.rom LINUX.img [CMOS]}
disk=${2:?missing EFI Linux disk}
cmos=()
if [[ -n ${3:-} ]]; then cmos=(--cmos "$3"); fi
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/root/dev"
"${CC:-musl-gcc}" -Os -static -s "$(dirname "$0")/fw16-s0i3.c" -o "$tmp/root/init"
(cd "$tmp/root"; printf 'dev\ninit\n' | cpio -o -H newc >../initramfs.cpio)
cp --reflink=auto "$disk" "$tmp/linux.img"
mcopy -o -i "$tmp/linux.img@@1M" "$tmp/initramfs.cpio" ::/initramfs.cpio

expect=${EXPECT:-ok}
marker='Lotus resume passed'
limit=4200000000
case $expect in
    ok|retrain) ;;
    mux) marker='touchpad pins lost';;
    ec) limit=700000000;; # Linux cannot finish the EC query on this image.
    *) echo 'EXPECT must be ok, ec, mux or retrain' >&2; exit 2;;
esac
rc=0
"${FEMU:-target/release/femu}" "$rom" --machine fw16 --cores 2 "${cmos[@]}" \
    --disk "$tmp/linux.img" --max-instructions "$limit" --no-trace --coverage \
    --event-log "$tmp/events" --expect-serial "$marker" \
    --fw16-touch '1200,800@touchpad mux 1,1' \
    --fw16-lid 'close@close for suspend 1' --fw16-lid 'open+650ms@PM: suspend-to-idle' \
    --fw16-touch '1500,1000@touchpad mux 1,1' \
    --fw16-lid 'close@close for suspend 2' --fw16-lid 'open+650ms@PM: suspend-to-idle' \
    --fw16-touch '1800,1200@touchpad mux 1,1' \
    2>"$tmp/log" || rc=$?
grep -E 'PIXA3854|touchpad |PixArt|NVMe direct|PM: (suspend entry|suspend exit|Triggering)|amd_pmc .*failed|stopped:|nvme:|femu:' "$tmp/log" || :
grep -E 'S0i3 (package|restore|PMFW)|PERST#|MPIO wait=' "$tmp/events"
grep -Fq 'hid-multitouch 0018:093A:0274' "$tmp/log"
grep -Fq 'touchpad mux 1,1' "$tmp/log"
grep -Fq 'S0i3 package wake' "$tmp/events"
if [[ $expect == ec ]]; then
    # An arbitrary timeout is not evidence that the decode disappeared.
    grep -Fq 'EC data=0x0 status=0x0' "$tmp/events"
    grep -Fq 'Unmapped read IO+00000066/1' "$tmp/log"
    grep -Fq 'PM: Triggering wakeup from IRQ 9' "$tmp/log"
    ! grep -Fq 'PM: suspend exit' "$tmp/log" || exit 1
    exit 0
fi
(( rc == 0 ))
grep -Fq '(0 dma violations) slot=2280' "$tmp/log"
if [[ $expect == mux ]]; then
    grep -Fq 'NVMe direct read OK after wake 1' "$tmp/log"
    grep -Fq 'touchpad mux 0,0' "$tmp/log"
    grep -Eq 'i2c-PIXA3854:.*failed to resume.*-121' "$tmp/log"
    exit 0
fi
wait=0
if [[ $expect == retrain ]]; then wait=1280000; fi
for event in 'PERST# asserted, link down' 'S0i3 package idle' 'S0i3 package wake' \
             "lane=24 held in reset, MPIO wait=$wait us" 'PERST# released, link up'; do
    if [[ $(grep -Fc "$event" "$tmp/events") != 2 ]]; then
        echo "Expected twice: $event" >&2
        exit 1
    fi
done
[[ $(grep -Fc 'NVMe direct read OK' "$tmp/log") == 2 ]]
[[ $(grep -Fc 'touchpad mux 1,1' "$tmp/log") == 3 ]]
