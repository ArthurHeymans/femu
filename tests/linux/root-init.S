# PID 1 on the ext2 root. The success string is only in /etc/femu-id.
.section .rodata
path: .asciz "/etc/femu-id"
console: .asciz "/dev/console"
.bss
buf: .skip 128
.text
.global _start
_start:
    mov $20, %eax             # getpid
    int $0x80
    cmp $1, %eax
    jne park
    mov $5, %eax              # open(path, O_RDONLY)
    mov $path, %ebx
    xor %ecx, %ecx
    int $0x80
    mov %eax, %ebx
    mov $3, %eax              # read(fd, buf, 128)
    mov $buf, %ecx
    mov $128, %edx
    int $0x80
    test %eax, %eax
    jle park
    mov %eax, %esi
    mov $5, %eax              # open(console, O_WRONLY)
    mov $console, %ebx
    mov $1, %ecx
    int $0x80
    mov %eax, %ebx
    mov $4, %eax              # write(console_fd, buf, n)
    mov $buf, %ecx
    mov %esi, %edx
    int $0x80
park:
    mov $29, %eax             # pause
    int $0x80
    jmp park
