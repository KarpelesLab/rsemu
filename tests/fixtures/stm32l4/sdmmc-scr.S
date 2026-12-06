@ tests/stm32l4_sd_scr.rs: the L4+ HAL's polled SD_FindSCR on the
@ stm32l4s5's SDMMC1 (the SDMMC v2 block, `stm32.sdmmc`).
@
@ Turns on SDMMC1's clock (RCC_AHB2ENR.SDMMC1EN, bit 22), powers the card
@ and walks the identification sequence at 400 kHz (CLKDIV 60 from the 48
@ MHz kernel clock), then reads the SCR the way ST's L4+ HAL does: DTIMER,
@ DLEN = 8, DCTRL = DTDIR | DBLOCKSIZE 3, CMD55, ACMD51 with CMDTRANS, and
@
@     while (!(STA & (RXOVERR | DCRCFAIL | DTIMEOUT | DBCKEND | DATAEND)))
@         if (!(STA & RXFIFOE) && index == 0) {
@             scr[0] = FIFO; scr[1] = FIFO; index++;
@         }
@
@ with a bound on the iterations. It stores the two SCR words at results
@ + 0 and + 4, STA at + 8, index at + 12, the iterations left at + 16 and
@ 0x600dcafe at + 20.
@
@ arm-none-eabi-as -mcpu=cortex-m4 -mthumb sdmmc-scr.S -o sdmmc-scr.o
@ arm-none-eabi-objcopy -O binary -j .text sdmmc-scr.o sdmmc-scr.bin

    .syntax unified
    .cpu cortex-m4
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r6, sdmmc
    ldr   r4, =0x40021000       @ RCC
    ldr   r1, [r4, #0x4c]       @ AHB2ENR
    orr   r1, r1, #0x400000     @ SDMMC1EN
    str   r1, [r4, #0x4c]
    movs  r1, #3
    str   r1, [r6, #0x00]       @ POWER: on
    movs  r1, #60
    str   r1, [r6, #0x04]       @ CLKCR: CLKDIV 60 (400 kHz)

    mov.w r0, #0x1000           @ CMD0, no response
    movs  r1, #0
    bl    cmd
    movw  r0, #0x1108           @ CMD8, short response
    movw  r1, #0x1aa
    bl    cmd
acmd41:
    movw  r0, #0x1137           @ CMD55
    movs  r1, #0
    bl    cmd
    movw  r0, #0x1229           @ ACMD41, short response without CRC (R3)
    ldr   r1, =0x40ff8000
    bl    cmd
    ldr   r1, [r6, #0x14]       @ RESP1R: the OCR
    tst   r1, #0x80000000       @ powered up
    beq   acmd41
    movw  r0, #0x1302           @ CMD2, long response
    movs  r1, #0
    bl    cmd
    movw  r0, #0x1103           @ CMD3
    movs  r1, #0
    bl    cmd
    ldr   r5, [r6, #0x14]
    lsrs  r5, r5, #16
    lsls  r5, r5, #16           @ RCA << 16
    movw  r0, #0x1107           @ CMD7
    mov   r1, r5
    bl    cmd

    mov.w r1, #0xffffffff
    str   r1, [r6, #0x24]       @ DTIMER
    movs  r1, #8
    str   r1, [r6, #0x28]       @ DLENR
    movs  r1, #0x32
    str   r1, [r6, #0x2c]       @ DCTRL: DTDIR | 8-byte blocks
    movw  r0, #0x1137           @ CMD55
    mov   r1, r5
    bl    cmd
    movw  r0, #0x1173           @ ACMD51 | CMDTRANS
    movs  r1, #0
    bl    cmd

    movs  r3, #0                @ index
    ldr   r2, =2000000          @ iterations left
    movw  r4, #0x052a           @ RXOVERR | DCRCFAIL | DTIMEOUT | DATAEND | DBCKEND
scr:
    ldr   r1, [r6, #0x34]       @ STAR
    tst   r1, r4
    bne   done
    tst   r1, #0x00080000       @ RXFIFOE
    bne   1f
    cbnz  r3, 1f
    ldr   r0, [r6, #0x80]       @ FIFOR
    str   r0, [r7, #0]
    ldr   r0, [r6, #0x80]
    str   r0, [r7, #4]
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

@ cmd: clear the static flags, write ARGR and CMDR, wait for the CPSM.
cmd:
    ldr   r2, =0x1fe00fff
    str   r2, [r6, #0x38]       @ ICR
    str   r1, [r6, #0x08]       @ ARGR
    str   r0, [r6, #0x0c]       @ CMDR
2:  ldr   r2, [r6, #0x34]
    tst   r2, #0xc5             @ CCRCFAIL | CTIMEOUT | CMDREND | CMDSENT
    beq   2b
    bx    lr

    .ltorg
    .balign 4
magic:   .word 0x600dcafe
results: .word 0x20001000
sdmmc:   .word 0x50062400
