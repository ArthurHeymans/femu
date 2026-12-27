#!/usr/bin/env bash
# Assemble a reset-vector ROM so public CI can check the CLI without private images.
set -euo pipefail
femu=${1:-target/release/femu}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
as --32 -o "$tmp/boot.o" - <<'ASM'
.code16
start:
    mov $0x80, %al
    out %al, $0x80
    out %al, $0x80
    mov $0x3f8, %dx
    mov $'O', %al
    out %al, %dx
    mov $'K', %al
    out %al, %dx
    hlt
.org 0xfff0
    jmp start
.org 0x10000
ASM
objcopy -O binary -j .text "$tmp/boot.o" "$tmp/boot.rom"
run() {
    "$femu" "$tmp/boot.rom" --machine x60 --max-instructions 50 --no-trace "$@" 2>"$tmp/log" || {
        cat "$tmp/log" >&2
        return 1
    }
}
run --expect-serial OK --coverage --snapshot "$tmp/writes"
grep -Eq '^ +2 Unmapped write IO\+00000080/1$' "$tmp/log"
grep -Fxq $'IO+00000080/1\t80' "$tmp/writes"
if run --expect-serial LATE 2>/dev/null; then exit 1; fi
grep -q 'missing serial milestone' "$tmp/log"
if run --strict 2>/dev/null; then exit 1; fi
grep -q 'unexpected model gaps' "$tmp/log"
echo 'Unmapped write IO+00000080/1' >"$tmp/allow"
run --allow-gaps "$tmp/allow" --expect-write IO+00000080/1=80 --compare "$tmp/writes"
grep -q 'write milestone reached' "$tmp/log"
grep -q '^missing uart+' "$tmp/log"
run --expect-serial OK --save-gaps "$tmp/gaps"
run --expect-serial OK --allow-gaps "$tmp/gaps"
echo 'Unmapped read IO+00000080/1' >>"$tmp/gaps"
if run --expect-serial OK --allow-gaps "$tmp/gaps" 2>/dev/null; then exit 1; fi
grep -q '1 allowed ones did not occur' "$tmp/log"
# A run that fails must not become its own reference.
: >"$tmp/none"
if run --expect-serial OK --allow-gaps "$tmp/none" --save-gaps "$tmp/none" 2>/dev/null; then exit 1; fi
[ ! -s "$tmp/none" ]
"$femu" --help | grep -q 'usage: femu'
"$femu" --version | grep -Eq '^femu [0-9]+\.[0-9]+\.[0-9]+'
run --expect-serial OK --save-flash "$tmp/saved.rom" --save-cmos "$tmp/saved.cmos"
cmp -s "$tmp/boot.rom" "$tmp/saved.rom"
[ "$(wc -c <"$tmp/saved.cmos")" -eq 256 ]
dd if=/dev/zero of="$tmp/disk.img" bs=512 count=2 status=none
run --expect-serial OK --disk "$tmp/disk.img" --save-disk "$tmp/saved.img"
cmp -s "$tmp/disk.img" "$tmp/saved.img"
