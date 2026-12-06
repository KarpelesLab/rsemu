@ tests/stm32u5_pka.rs: the PKA checks P-256's generator, doubles it and
@ does a textbook RSA exponentiation.
@
@ Turns on the PKA's clock (RCC_AHB2ENR1.PKAEN, bit 19), sets PKA_CR.EN and
@ waits for SR.INITOK, then follows RM0456 §53.3.6 for each operation: the
@ operands into the PKA RAM at the offsets of §53.4 (64-bit words, least
@ significant first, each operand followed by a zero word), MODE and START
@ in CR, a poll of SR.PROCENDF, the result out, PROCENDF cleared through
@ CLRFR.
@
@ * point on curve check (MODE 0x28, Table 510) of G on P-256, a = -3 as
@   sign 1 and magnitude 3: status word to results + 4;
@ * ECC scalar multiplication (MODE 0x20, Table 511) of 2 by G: the least
@   significant words of 2G's x and y to results + 12 and + 16;
@ * modular exponentiation (MODE 0x00, Table 500): 65^17 mod 3233 to
@   results + 8.
@
@ SR after EN goes to results + 0, and 0x600dcafe to + 20.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb pka.S -o pka.o
@ arm-none-eabi-objcopy -O binary -j .text pka.o pka.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r4, =0x46020c00       @ RCC
    mov.w r1, #0x00080000       @ AHB2ENR1.PKAEN
    str.w r1, [r4, #0x8c]
    ldr   r5, =0x420c2000       @ PKA
    movs  r1, #1
    str   r1, [r5, #0]          @ CR: EN
1:  ldr   r1, [r5, #4]
    tst.w r1, #1                @ SR.INITOK
    beq   1b
    str   r1, [r7, #0]

    @ Point on curve check.
    movw  r0, #0x408            @ modulus length
    movs  r1, #0
    movs  r2, #0x100
    bl    put64
    movw  r0, #0x410            @ a's sign: negative
    movs  r2, #1
    bl    put64
    movw  r0, #0x418            @ |a| = 3, then the zero words
    adr   r1, three
    bl    put_operand
    movw  r0, #0x520
    adr   r1, p256_b
    bl    put_operand
    movw  r0, #0x470
    adr   r1, p256_p
    bl    put_operand
    movw  r0, #0x578
    adr   r1, p256_gx
    bl    put_operand
    movw  r0, #0x5d0
    adr   r1, p256_gy
    bl    put_operand
    movs  r0, #0x28
    bl    run
    movw  r0, #0x680
    ldr   r1, [r5, r0]
    str   r1, [r7, #4]

    @ k·G, k = 2.
    movw  r0, #0x400            @ the order's length
    movs  r1, #0
    movs  r2, #0x100
    bl    put64
    movw  r0, #0x408            @ the modulus's length
    bl    put64
    movw  r0, #0x410
    movs  r2, #1
    bl    put64
    movw  r0, #0x418
    adr   r1, three
    bl    put_operand
    movw  r0, #0x520
    adr   r1, p256_b
    bl    put_operand
    movw  r0, #0x1088
    adr   r1, p256_p
    bl    put_operand
    movw  r0, #0x12a0           @ k = 2
    adr   r1, two
    bl    put_operand
    movw  r0, #0x578
    adr   r1, p256_gx
    bl    put_operand
    movw  r0, #0x470
    adr   r1, p256_gy
    bl    put_operand
    movw  r0, #0xf88
    adr   r1, p256_n
    bl    put_operand
    movs  r0, #0x20
    bl    run
    movw  r0, #0x578
    ldr   r1, [r5, r0]
    str   r1, [r7, #12]
    movw  r0, #0x5d0
    ldr   r1, [r5, r0]
    str   r1, [r7, #16]

    @ 65^17 mod 3233.
    movw  r0, #0x400            @ exponent length
    movs  r1, #0
    movs  r2, #5
    bl    put64
    movw  r0, #0x408            @ operand length
    movs  r2, #12
    bl    put64
    movw  r0, #0xc68
    movs  r2, #65
    bl    put64
    movw  r0, #0xc70
    movs  r2, #0
    bl    put64
    movw  r0, #0xe78
    movs  r2, #17
    bl    put64
    movw  r0, #0xe80
    movs  r2, #0
    bl    put64
    movw  r0, #0x1088
    movw  r2, #3233
    bl    put64
    movw  r0, #0x1090
    movs  r2, #0
    bl    put64
    movs  r0, #0x00
    bl    run
    movw  r0, #0x838
    ldr   r1, [r5, r0]
    str   r1, [r7, #8]

    ldr   r1, =0x600dcafe
    str   r1, [r7, #20]
1:  b     1b

@ The 64-bit word r1:r2 (high:low) at PKA offset r0.
put64:
    str   r2, [r5, r0]
    adds  r0, #4
    str   r1, [r5, r0]
    subs  r0, #4
    bx    lr

@ Ten words from r1 (a 256-bit operand and its zero word) at PKA offset r0.
put_operand:
    movs  r3, #10
    add   r0, r5
1:  ldr   r6, [r1], #4
    str   r6, [r0], #4
    subs  r3, #1
    bne   1b
    bx    lr

@ Start MODE r0 and wait for it.
run:
    lsls  r0, r0, #8
    orr   r0, r0, #3            @ EN | START
    str   r0, [r5, #0]
1:  ldr   r1, [r5, #4]
    tst.w r1, #0x20000          @ SR.PROCENDF
    beq   1b
    mov.w r1, #0x20000
    str   r1, [r5, #8]          @ CLRFR.PROCENDFC
    bx    lr

    .align 2
@ 256-bit operands, least significant word first, then the zero word.
three:
    .word 3, 0, 0, 0, 0, 0, 0, 0, 0, 0
two:
    .word 2, 0, 0, 0, 0, 0, 0, 0, 0, 0
p256_p:
    .word 0xffffffff, 0xffffffff, 0xffffffff, 0x00000000
    .word 0x00000000, 0x00000000, 0x00000001, 0xffffffff, 0, 0
p256_b:
    .word 0x27d2604b, 0x3bce3c3e, 0xcc53b0f6, 0x651d06b0
    .word 0x769886bc, 0xb3ebbd55, 0xaa3a93e7, 0x5ac635d8, 0, 0
p256_n:
    .word 0xfc632551, 0xf3b9cac2, 0xa7179e84, 0xbce6faad
    .word 0xffffffff, 0xffffffff, 0x00000000, 0xffffffff, 0, 0
p256_gx:
    .word 0xd898c296, 0xf4a13945, 0x2deb33a0, 0x77037d81
    .word 0x63a440f2, 0xf8bce6e5, 0xe12c4247, 0x6b17d1f2, 0, 0
p256_gy:
    .word 0x37bf51f5, 0xcbb64068, 0x6b315ece, 0x2bce3357
    .word 0x7c0f9e16, 0x8ee7eb4a, 0xfe1a7f9b, 0x4fe342e2, 0, 0
    .ltorg
results:
    .word 0x20001000
