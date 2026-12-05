@ tests/stm32u5_saes.rs: SAES against FIPS 197 Appendix C.1.
@
@ Turns on SAES's clock (RCC_AHB2ENR1.SAESEN, bit 20) and follows RM0456
@ §50.4.8's sequences with the polling method of §50.4.4:
@
@ * encryption: Mode 1, ECB, 128-bit key written KEYR0..KEYR3 (Table 480:
@   KEYR3 is KEY[127:96]), EN, four DINR writes (the most significant word
@   first), CCF, four DOUTR reads, CCF cleared through ICR;
@ * decryption: Mode 2 with EN -- key preparation, which clears EN by
@   itself -- CCF, then Mode 3, EN, the ciphertext back in, the plaintext
@   out.
@
@ The ciphertext goes to results + 0 .. + 12, the recovered plaintext to
@ + 16 .. + 28, SR after the key load to + 32, and 0x600dcafe to + 36.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb saes.S -o saes.o
@ arm-none-eabi-objcopy -O binary -j .text saes.o saes.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r4, =0x46020c00       @ RCC
    mov.w r1, #0x00100000       @ AHB2ENR1.SAESEN
    str.w r1, [r4, #0x8c]
    ldr   r5, =0x420c0c00       @ SAES
    movs  r1, #0
    str   r1, [r5, #0]          @ CR: Mode 1, ECB, 128-bit, normal key
    adr   r2, key               @ KEYR0..KEYR3: key words, least first
    ldm   r2, {r0, r1, r3, r6}
    str   r0, [r5, #0x10]
    str   r1, [r5, #0x14]
    str   r3, [r5, #0x18]
    str   r6, [r5, #0x1c]
    ldr   r1, [r5, #4]          @ SR: KEYVALID
    str   r1, [r7, #32]
    movs  r1, #1
    str   r1, [r5, #0]          @ CR: EN
    adr   r2, plain
    mov   r0, r7
    bl    one_block             @ ciphertext to results + 0

    movs  r1, #0x08             @ CR: Mode 2
    str   r1, [r5, #0]
    movs  r1, #0x09             @ Mode 2 | EN
    str   r1, [r5, #0]
1:  ldr   r1, [r5, #4]
    tst.w r1, #1                @ CCF: the decryption key is ready
    beq   1b
    movs  r1, #1
    str.w r1, [r5, #0x308]      @ ICR: CCF
    movs  r1, #0x10             @ CR: Mode 3
    str   r1, [r5, #0]
    movs  r1, #0x11             @ Mode 3 | EN
    str   r1, [r5, #0]
    mov   r2, r7                @ the ciphertext just written
    add.w r0, r7, #16
    bl    one_block             @ plaintext to results + 16

    ldr   r1, =0x600dcafe
    str   r1, [r7, #36]
1:  b     1b

@ Four words from r2 into DINR, wait for CCF, four words from DOUTR to r0,
@ clear CCF.
one_block:
    ldr   r1, [r2, #0]
    str   r1, [r5, #8]
    ldr   r1, [r2, #4]
    str   r1, [r5, #8]
    ldr   r1, [r2, #8]
    str   r1, [r5, #8]
    ldr   r1, [r2, #12]
    str   r1, [r5, #8]
1:  ldr   r1, [r5, #4]          @ SR
    tst.w r1, #1                @ CCF
    beq   1b
    ldr   r1, [r5, #0x0c]
    str   r1, [r0, #0]
    ldr   r1, [r5, #0x0c]
    str   r1, [r0, #4]
    ldr   r1, [r5, #0x0c]
    str   r1, [r0, #8]
    ldr   r1, [r5, #0x0c]
    str   r1, [r0, #12]
    movs  r1, #1
    str.w r1, [r5, #0x308]      @ ICR: CCF
    bx    lr

    .align 2
key:                            @ 000102030405060708090a0b0c0d0e0f
    .word 0x0c0d0e0f, 0x08090a0b, 0x04050607, 0x00010203
plain:                          @ 00112233445566778899aabbccddeeff
    .word 0x00112233, 0x44556677, 0x8899aabb, 0xccddeeff
    .ltorg
results:
    .word 0x20001000
