# i386 Linux PID 1. Only the initramfs contains the success marker.
.section .rodata
message:
    .ascii "FEMU: Linux PID 1 reached userspace\n"
.set length, . - message
.text
.global _start
_start:
    mov $20, %eax             # getpid
    int $0x80
    cmp $1, %eax
    jne park
    mov $4, %eax              # write(1, message, length)
    mov $1, %ebx
    mov $message, %ecx
    mov $length, %edx
    int $0x80
park:
    mov $29, %eax             # pause
    int $0x80
    jmp park
