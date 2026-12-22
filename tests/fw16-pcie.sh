#!/usr/bin/env bash
# Real Lotus ROMs and a locally supplied EFI disk. Pass the marker printed
# by your init if it differs from the lab image's userspace banner.
# Neither flash nor any input disk is modified.
set -euo pipefail
rom=${1:?usage: bash tests/fw16-pcie.sh FSTART.rom LINUX.img VENDOR-4.05.rom [femu] [init-marker]}
disk=${2:?missing EFI disk}
stock=${3:?missing vendor image}
femu=${4:-target/release/femu}
marker=${5:-'VENICE LINUX USERSPACE UP'}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkfs.vfat -C -n DATA "$tmp/data.img" 32768 >/dev/null
run() {
    if ! "$femu" --machine fw16 --cores 2 --no-trace --event-log "$tmp/events" \
        --max-instructions 750000000 "$@" 2>"$tmp/log"; then
        tail -30 "$tmp/log" >&2
        return 1
    fi
}
# Test the donor through the end of MPIO, before the long DXE decompression.
# This exercises the EC ranges from the flash image's APCB, not fstart's setup.
run "$stock" --fw16-bay dual-x4 --nvme "bay1=$disk" --nvme "bay2=$tmp/data.img" \
    --expect-write post+00000000/4=b000a780
grep -Fq 'MPIO NVMe bay1 00:01.5 lane=4 up x4 Gen4' "$tmp/events"
grep -Fq 'MPIO NVMe bay2 00:01.4 lane=0 up x4 Gen4' "$tmp/events"
echo 'vendor: both bay links trained'

# Populate all four sockets. Only the second bay drive contains a bootloader.
run "$rom" --fw16-bay dual-x4 --disk "$tmp/data.img" --nvme "2230=$tmp/data.img" \
    --nvme "bay1=$tmp/data.img" --nvme "bay2=$disk" --nvme-fault 2230=x1 --nvme-fault bay2=x2 \
    --save-disk "$tmp/primary" --save-nvme "bay2=$tmp/secondary" --expect-serial "$marker"
grep -Fq 'PCIe 00:01.4 lanes 4-7 x2 Gen4' "$tmp/log"
grep -Fq 'PCIe 00:01.2 lanes 8-11 x1 Gen4' "$tmp/log"
[[ $(grep -c 'S0i3 NVMe .*retrain=false' "$tmp/events") == 4 ]]
[[ $(grep -Ec 'nvme: [1-9][0-9]* reads, .*\(0 dma violations\)' "$tmp/log") == 4 ]]
cmp "$tmp/primary" "$tmp/data.img"
cmp "$tmp/secondary" "$disk"
echo 'fstart: four drives, independent link widths, boot and save by physical socket'

# A physically installed drive cannot be discovered behind a failed link.
for fault in no-power reset training; do
    run "$rom" --fw16-bay dual-x4 --nvme "bay1=$disk" --nvme-fault "bay1=$fault" \
        --expect-serial 'No bootable media'
    grep -Fq 'MPIO NVMe bay1 00:01.5 lane=4 down' "$tmp/events"
    grep -Fq 'nvme: 0 reads, 0 writes' "$tmp/log"
    if grep -Fq 'binding NVMe driver' "$tmp/log"; then exit 1; fi
done
run "$rom" --fw16-bay gpu-timeout --disk "$disk" --expect-serial 'starting the payload'
grep -Fq 'dGPU PWROK timed out' "$tmp/log"
if grep -Fq 'MPIO lanes 0-7' "$tmp/log"; then exit 1; fi
grep -Fq 'S0i3 NVMe 00:02.4 lane=24 retrain=false' "$tmp/events"
echo 'fstart: failed links stay inaccessible, GPU power timeout leaves the onboard SSD up'
