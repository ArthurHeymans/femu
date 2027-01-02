#!/usr/bin/env bash
# Boot published firmware to a milestone and check the model gaps on the way.
# The images are downloaded from their projects by checksum and kept in <cache>.
# With GAPS=save, replaces the lists in tests/firmware/ if all of them boot.
# usage: tests/firmware.sh [femu] [cache]
set -euo pipefail
femu=${1:-target/release/femu}
cache=${2:-target/firmware}
lists=$(dirname "$0")/firmware
command -v "$femu" >/dev/null || { echo "$femu: not found" >&2; exit 2; }
mkdir -p "$cache"
tmp=$(mktemp -d "$cache/tmp.XXXXXX")
trap 'kill $(jobs -p) 2>/dev/null || true; wait; rm -rf "$tmp"' EXIT

# image <name> <sha256> <path in the archive> <url>...
# Unpacks one file of a download as $tmp/<name>.
image() {
    local name=$1 sum=$2 path=$3 archive=$cache/$2 url
    shift 3
    check() { [[ -e $1 ]] && echo "$sum  $1" | sha256sum -c --status -; }
    for url in "$@"; do
        check "$archive" && break
        if curl -fsSL --retry 3 --retry-all-errors --connect-timeout 20 \
            --speed-limit 10000 --speed-time 30 "$url" -o "$tmp/download" && check "$tmp/download"; then
            mv "$tmp/download" "$archive"
            break
        fi
        echo "no good: $url" >&2
    done
    check "$archive" || { echo "$name: no download worked" >&2; return 1; }
    case $path in
        '') cp "$archive" "$tmp/$name" ;;
        *) tar xf "$archive" -O --wildcards "$path" >"$tmp/$name" ;;
    esac
}
libreboot() {
    local file=stable/26.11rev4/roms/libreboot-26.11rev4_lenovo_thinkpad_$3.tar.xz
    image "$1" "$2" '*.rom' "https://mirrors.mit.edu/libreboot/$file" \
        "https://www.mirrorservice.org/sites/libreboot.org/release/$file" \
        "https://mirror.math.princeton.edu/pub/libreboot/$file"
}
openbmc() {
    image "$1.mtd" "$2" "$1-default/image-bmc" \
        "https://github.com/AspeedTech-BMC/openbmc/releases/download/v09.08/$1-default-obmc.tar.gz"
}
# U-Boot of Debian 13 for a board, as the image of an SD card.
debian() {
    image "$1.deb" "$3" '' "https://snapshot.debian.org/file/$4"
    ar p "$tmp/$1.deb" data.tar.xz |
        tar xJO "./usr/lib/u-boot/$2/u-boot-sunxi-with-spl.bin" >"$tmp/$1.spl"
    truncate -s 8K "$tmp/$1.sd"
    cat "$tmp/$1.spl" >>"$tmp/$1.sd"
}
libreboot x60.rom f65fc66aa39f1243df6efd37ea5b06a79748a4ca041e1f11c09025a57520a27f x60_2mb
libreboot x220.rom a211a7751135bc764a10a24279ccea5202f182b17b2a11242b5142160148106b x220_8mb
# Not for a real X220: Libreboot appended a byte so that nobody flashes this
# image, which lacks the ME firmware. The emulated flash part has no room for it.
truncate -s 8M "$tmp/x220.rom"
image x220.hex 4eaa3c794b6fc149c7cdc5bfc95080e2ffd2ab452d59102ac45abb293c8b3a4e '' \
    https://raw.githubusercontent.com/coreboot/coreboot/26.09/src/mainboard/google/auron/variants/auron_paine/spd/Hynix_HMT425S6AFR6A.spd.hex
sed 's/#.*//' "$tmp/x220.hex" | xxd -r -p >"$tmp/x220.spd"
openbmc ast2500 c0a2ba169efd19be5eb77c50ec2a6afd9d826e196a0be3432f969fc72d4b7c0e
openbmc ast2600 a0414f14ad696550efe083c2156dbeda855c08cc9ae7f40fe1b41bf292295f82
openbmc ast2700 eac3dc409b7ea3cd4b03d4792d3cebd469792ad893cb51e1d15f0fc20bd1e2cd
# The Orange Pi Zero and the NanoPi NEO2 have the chips of these boards.
armhf=(c34a1e756612a10ba3fa2abe4bdc6c0dd685cc472628879b0fe153251073c36a 3d548b718a84b53d6635c0a628be779d17397302)
debian orangepi-r1 orangepi_zero "${armhf[@]}"
debian bananapi-m1 Bananapi "${armhf[@]}"
debian orangepi-pc2 nanopi_neo2 9d092a12efc2bac8502a5ee8380ab6f9afba756e47fa034636023aa54db4ca62 \
    8d0fd2b88de5fbd9ebc213e448b9abb973c06381

machines=()
pids=()
# boot <machine> <image> <option>...
boot() {
    local machine=$1 gaps=(--allow-gaps "$lists/$1.gaps")
    [[ ${GAPS:-} == save ]] && gaps=(--save-gaps "$tmp/$1.gaps")
    "$femu" "$tmp/$2" --machine "$machine" --no-trace --max-instructions 5000000000 \
        "${gaps[@]}" "${@:3}" 2>"$tmp/$machine.log" &
    machines+=("$machine")
    pids+=($!)
}
# The first ATA command that SeaBIOS sends.
boot x60 x60.rom --spd "50=$lists/kingston-9905293-014.spd" --expect-write 'ata1+00000003/1=aa'
# This image has no serial console. coreboot is about to start the payload.
boot x220 x220.rom --spd "50=$tmp/x220.spd" --expect-write 'IO+00000080/1=f8'
boot ast2500 ast2500.mtd --expect-serial 'spi-nor spi0.0: n25q512ax3'
boot ast2600 ast2600.mtd --expect-serial 'spi-nor spi0.0: n25q512ax3'
boot ast2700 ast2700.mtd --expect-serial 'smp: Brought up 1 node, 4 CPUs'
# U-Boot then turns on page tables with long descriptors, which are missing.
boot orangepi-r1 orangepi-r1.sd --expect-serial 'DRAM:  256 MiB'
boot bananapi-m1 bananapi-m1.sd --expect-serial 'DRAM:  1 GiB'
boot orangepi-pc2 orangepi-pc2.sd --expect-serial 'In:    serial'

failed=0
for i in "${!pids[@]}"; do
    machine=${machines[i]} log=$tmp/${machines[i]}.log
    if wait "${pids[i]}"; then
        echo "$machine: $(grep -a ' instructions, ' "$log")"
        # What a device model objects to does not fail femu.
        grep -aE ' violations?[ :]|^  [0-9a-f]{2}:[0-9a-f]{2}\.[0-7] ' "$log" >"$tmp/$machine.violations" || true
        [[ ${GAPS:-} == save ]] && continue
        known=$lists/$machine.violations
        [[ -e $known ]] || known=/dev/null
        diff "$known" "$tmp/$machine.violations" && continue
        echo "$machine: other violations than expected"
        failed=1
        continue
    fi
    failed=1
    echo "$machine: failed"
    sed '/^model gaps/,$d' "$log" | tail -n 60
    sed -n '/^model gaps/,$p' "$log" | sed '$d' | grep -av '\[allowed\]$' | head -n 60 || true
    tail -n 1 "$log"
done
if [[ ${GAPS:-} == save && $failed == 0 ]]; then
    rm -f "$lists"/*.violations
    find "$tmp" -name '*.gaps' -exec cp -t "$lists" {} +
    find "$tmp" -name '*.violations' -size +0 -exec cp -t "$lists" {} +
fi
exit $failed
