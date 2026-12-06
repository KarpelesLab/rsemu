@ tests/stm32l4_sd_scr.rs: the L4 HAL's polled SD_FindSCR on SDMMC1.
@
@ Turns on SDMMC1's clock (RCC_APB2ENR.SDMMC1EN, bit 10), powers the card
@ and walks the identification sequence at the 400 kHz identification clock
@ (CMD0, CMD8, CMD55/ACMD41 until the OCR says powered up, CMD2, CMD3,
@ CMD7), then reads the SCR the way ST's L4 HAL does: CMD16 8, DTIMER,
@ DLEN = 8, DCTRL = DTEN | DTDIR | DBLOCKSIZE 3, CMD55, ACMD51, and
@
@     while (!(STA & (RXOVERR | DCRCFAIL | DTIMEOUT | DBCKEND)))
@         if (STA & RXDAVL) scr[index++] = FIFO;
@
@ with a bound on the iterations. It stores the two SCR words at results
@ + 0 and + 4, STA at + 8, the word count at + 12, the iterations left at
@ + 16 and 0x600dcafe at + 20.
@
@ arm-none-eabi-as -mcpu=cortex-m4 -mthumb sdio-scr.S -o sdio-scr.o
@ arm-none-eabi-objcopy -O binary -j .text sdio-scr.o sdio-scr.bin

    .syntax unified
    .cpu cortex-m4
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r6, sdio
    ldr   r4, =0x40021000       @ RCC
    ldr   r1, [r4, #0x60]       @ APB2ENR
    orr   r1, r1, #0x400        @ SDMMC1EN
    str   r1, [r4, #0x60]
    movs  r1, #3
    str   r1, [r6, #0x00]       @ POWER: on
    movw  r1, #0x176            @ CLKCR: CLKEN | CLKDIV 118 (400 kHz)
    str   r1, [r6, #0x04]

    movw  r0, #0x400            @ CMD0, no response
    movs  r1, #0
    bl    cmd
    movw  r0, #0x448            @ CMD8, short response
    movw  r1, #0x1aa
    bl    cmd
acmd41:
    movw  r0, #0x477            @ CMD55
    movs  r1, #0
    bl    cmd
    movw  r0, #0x469            @ ACMD41 (R3: CCRCFAIL, not CMDREND)
    ldr   r1, =0x40ff8000
    bl    cmd
    ldr   r1, [r6, #0x14]       @ RESP1: the OCR
    tst   r1, #0x80000000       @ powered up
    beq   acmd41
    movw  r0, #0x4c2            @ CMD2, long response
    movs  r1, #0
    bl    cmd
    movw  r0, #0x443            @ CMD3
    movs  r1, #0
    bl    cmd
    ldr   r5, [r6, #0x14]
    lsrs  r5, r5, #16
    lsls  r5, r5, #16           @ RCA << 16
    movw  r0, #0x447            @ CMD7
    mov   r1, r5
    bl    cmd

    movw  r0, #0x450            @ CMD16 8
    movs  r1, #8
    bl    cmd
    mov.w r1, #0xffffffff
    str   r1, [r6, #0x24]       @ DTIMER
    movs  r1, #8
    str   r1, [r6, #0x28]       @ DLEN
    movs  r1, #0x33
    str   r1, [r6, #0x2c]       @ DCTRL: DTEN | DTDIR | 8-byte blocks
    movw  r0, #0x477            @ CMD55
    mov   r1, r5
    bl    cmd
    movw  r0, #0x473            @ ACMD51
    movs  r1, #0
    bl    cmd

    movs  r3, #0                @ index
    ldr   r2, =2000000          @ iterations left
    movw  r4, #0x042a           @ RXOVERR | DCRCFAIL | DTIMEOUT | DBCKEND
scr:
    ldr   r1, [r6, #0x34]       @ STA
    tst   r1, r4
    bne   done
    tst   r1, #0x00200000       @ RXDAVL
    beq   1f
    ldr   r0, [r6, #0x80]       @ FIFO
    str   r0, [r7, r3, lsl #2]
    adds  r3, r3, #1
1:  subs  r2, r2, #1
    bne   scr
done:
    ldr   r1, [r6, #0x34]
    str   r1, [r7, #8]
    str   r3, [r7, #12]
    str   r2, [r7, #16]
    ldr   r1, magic
    str   r1, [r7, #20]
park:
    b     park

@ cmd: clear the static flags, write ARG and CMD, wait for the CPSM's answer.
cmd:
    movw  r2, #0x7ff
    str   r2, [r6, #0x38]       @ ICR
    str   r1, [r6, #0x08]       @ ARG
    str   r0, [r6, #0x0c]       @ CMD
2:  ldr   r2, [r6, #0x34]
    tst   r2, #0xc5             @ CCRCFAIL | CTIMEOUT | CMDREND | CMDSENT
    beq   2b
    bx    lr

    .ltorg
    .balign 4
magic:   .word 0x600dcafe
results: .word 0x20001000
sdio:    .word 0x40012800
