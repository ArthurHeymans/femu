/* Assemble with `as --32` and extract .text with `objcopy -O binary -j .text`.
 * Package the resulting reset.bin as an amdfwtool fragment:
 *   amdfwtool --config turin.cfg --flashsize 1000000 --location 20000 \
 *     --spi-speed 0 --spi-read-mode 0 --spi-micron-flag 0 --apob-base 2000000 \
 *     --bios-bin reset.bin --bios-bin-uncomp --bios-bin-dest 80000 \
 *     --bios-uncomp-size 10000 --output turin-reset.bin
 * turin.cfg contains just `FIRMWARE_LOCATION .` and `SOC_NAME Turin`.
 */
.code16
/* AP startup vector 0x80 points to the start of this image. */
ap:
    mov $0x3f8, %dx
    mov $'A', %al
    out %al, %dx
    hlt

bsp:
    mov $0x7c00, %sp
    mov $0xc0010058, %ecx   /* MMIO_CONF_BASE */
    call print_msr
    mov $0xc0010010, %ecx   /* SYS_CFG */
    call print_msr
    mov $0xc001001a, %ecx   /* TOP_MEM */
    call print_msr
    mov $0xc001001d, %ecx   /* TOP_MEM2 */
    call print_msr

    mov $0x1b, %ecx        /* IA32_APIC_BASE */
    rdmsr
    or $0x400, %eax        /* Enable x2APIC. */
    wrmsr
    mov $0x830, %ecx       /* x2APIC ICR */
    xor %edx, %edx
    mov $0xc4500, %eax     /* INIT, all but self */
    wrmsr
    mov $0xc4680, %eax     /* SIPI, all but self, vector 0x80 */
    wrmsr
    hlt

/* Send EDX:EAX as eight little-endian bytes on COM1. */
print_msr:
    rdmsr
    mov %edx, %ebx
    mov $0x3f8, %dx
    call print_eax
    mov %ebx, %eax
print_eax:
    mov $4, %cx
1:
    out %al, %dx
    shr $8, %eax
    loop 1b
    ret

.org 0xfff0
    jmp bsp
.org 0x10000
