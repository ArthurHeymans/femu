#!/usr/bin/env bash
# Linux gets a DHCP lease over a NIC that interrupts and does DMA behind the
# AMD IOMMU. Pass an fstart image with a UEFI payload.
set -euo pipefail
rom=${1:?usage: bash tests/linux/nic.sh ROM BZIMAGE [s4056-genoa|s8040]}
kernel=${2:?missing bzImage}
machine=${3:-s4056-genoa}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
truncate -s 64M "$tmp/disk"
printf 'label: gpt\nstart=2048, type=C12A7328-F81F-11D2-BA4B-00A0C93EC93B\n' |
    sfdisk -q "$tmp/disk"
mformat -i "$tmp/disk@@1M" -T $((62 * 2048)) -h 64 -s 32 -F ::
mmd -i "$tmp/disk@@1M" ::/EFI ::/EFI/BOOT
mcopy -i "$tmp/disk@@1M" "$kernel" ::/EFI/BOOT/BOOTX64.EFI

# femu only answers DHCP with a file to serve. Nothing asks for it.
if ! "${FEMU:-target/release/femu}" "$rom" --machine "$machine" --usb-disk "$tmp/disk" \
    --nic 82574l --pxe-file "$kernel" --max-instructions 4000000000 \
    --trace >(grep 'write.* amd_iommu\[0x18\]$' >"$tmp/control") --expect-serial 'IP-Config: Complete' 2>"$tmp/log"; then
    grep -av 'violation' "$tmp/log" | tail -30 >&2
    grep -a 'violation' "$tmp/log" | sort | uniq -c | sort -rn | head >&2
    exit 1
fi
# grep may still be writing.
wait $! || true
# Linux goes on without translation if it does not like the IOMMU.
tail -n 1 "$tmp/control" | grep -Eq '<= [0-9a-f]*[13579bdf] ' ||
    { echo 'the IOMMU is off' >&2; exit 1; }
if grep -aE '(nic|iommu) violation' "$tmp/log" >&2; then exit 1; fi
grep -a 'IP-Config: Got' "$tmp/log"
