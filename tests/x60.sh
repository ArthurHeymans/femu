#!/usr/bin/env bash
# Real, locally supplied images. No firmware or traces are uploaded.
set -euo pipefail
roms=${1:-roms}
femu=${2:-target/release/femu}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
common=(--machine x60 --no-trace --max-instructions 10000000)
spd=(--spd "50=$roms/x60/spd-50.bin")
run() {
    local image=$1; shift
    "$femu" "$roms/x60-$image.rom" "${common[@]}" "$@" 2>"$tmp/log" || {
        cat "$tmp/log" >&2
        return 1
    }
}
postcar=(--expect-serial 'postcar: entered')
if run fstart "${postcar[@]}" 2>/dev/null; then exit 1; fi
grep -q 'DRAM init failed' "$tmp/log"
grep -q 'missing serial milestone' "$tmp/log"
for delay in 8 12; do
    run fstart "${spd[@]}" "${postcar[@]}" --x60-preamble "$delay" --snapshot "$tmp/$delay"
    grep -Fxq $'hpet+00000010/4\t1' "$tmp/$delay"
done
coarse() {
    local value
    value=$(awk '$1=="mchbar+00000114/4" {print $2}' "$tmp/$1")
    echo $(((16#$value >> 24) & 15))
}
[[ $(coarse 12) -eq $(($(coarse 8) + 1)) ]]
# Align on the first byte-data transaction, not on equal instruction counts.
checkpoint=(--expect-write 'smbus+00000002/1=48' --x60-tpm)
run vendor-full "${spd[@]}" "${checkpoint[@]}" --snapshot "$tmp/vendor"
run fstart "${spd[@]}" "${checkpoint[@]}" --compare "$tmp/vendor" --snapshot "$tmp/fstart"
for image in vendor fstart; do
    grep -Fxq $'pci 00:1f.0+000000f0/4\tfed1c001' "$tmp/$image"
done
run vendor-full "${spd[@]}" --coverage
grep -q 'Unmapped read MEM+fed40000/1' "$tmp/log"
run vendor-full "${spd[@]}" --x60-tpm --expect-write 'tpm+00000018/1=20'
echo 'X60: postcar, missing SPD, HPET, training, SMBus and TPM checks passed'
