# x86-64 Linux PID 1. It prints how many CPUs it may run on, which
# sched_getaffinity limits to the active CPUs. The digits exist only at run
# time, so no firmware, boot loader or kernel message can contain the line.
.section .rodata
head:
    .ascii "FEMU: x86-64 PID 1 counts "
.set head_len, . - head
tail:
    .ascii " online CPUs\n"
.set tail_len, . - tail
.bss
mask: .skip 1024
line: .skip 64
.text
.global _start
_start:
    mov $39, %eax             # getpid
    syscall
    cmp $1, %eax
    jne park
    mov $204, %eax            # sched_getaffinity(0, sizeof mask, mask)
    xor %edi, %edi
    mov $1024, %esi
    lea mask(%rip), %rdx
    syscall
    test %rax, %rax
    jle park
    lea mask(%rip), %rsi      # count the set bits of the returned bytes
    lea (%rsi,%rax), %rcx
    xor %ebx, %ebx
next_byte:
    movzbl (%rsi), %eax
    inc %rsi
next_bit:
    shr %eax
    adc $0, %ebx
    test %eax, %eax
    jnz next_bit
    cmp %rcx, %rsi
    jb next_byte
    lea line(%rip), %rdi      # line = head, decimal count, tail
    lea head(%rip), %rsi
    mov $head_len, %ecx
    rep movsb
    lea line+63(%rip), %r8    # digits, written backwards
    mov %r8, %r9
    mov %ebx, %eax
    mov $10, %ecx
digit:
    xor %edx, %edx
    div %ecx
    add $'0', %dl
    dec %r9
    mov %dl, (%r9)
    test %eax, %eax
    jnz digit
    mov %r9, %rsi
    mov %r8, %rcx
    sub %r9, %rcx
    rep movsb
    lea tail(%rip), %rsi
    mov $tail_len, %ecx
    rep movsb
    lea line(%rip), %rsi      # write(1, line, end - line)
    mov %rdi, %rdx
    sub %rsi, %rdx
    mov $1, %eax
    mov $1, %edi
    syscall
park:
    mov $34, %eax             # pause
    syscall
    jmp park
