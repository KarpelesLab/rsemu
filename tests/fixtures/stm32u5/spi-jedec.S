@ tests/stm32u5_spi.rs: SPI1 reads a NOR flash's JEDEC ID.
@
@ Turns on SPI1's clock (RCC_APB2ENR.SPI1EN, bit 12) and runs one
@ four-frame transfer as RM0456 §68.4.12 has a master do it: CFG1 with
@ eight-bit frames and MBR = /2, CFG2 MASTER with the hardware select
@ (SSOE), TSIZE = 4, SPE, then one 32-bit write to TXDR packing 9Fh and
@ three clocking bytes, CSTART, and a poll of SR.EOT. The word RXDR then
@ holds is stored at `results`, SR at + 4, and 0x600dcafe at + 8.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb spi-jedec.S -o spi-jedec.o
@ arm-none-eabi-objcopy -O binary -j .text spi-jedec.o spi-jedec.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r4, =0x46020c00       @ RCC
    mov.w r1, #0x1000           @ APB2ENR.SPI1EN
    str.w r1, [r4, #0xa4]
    ldr   r5, =0x40013000       @ SPI1
    movs  r1, #7
    str   r1, [r5, #8]          @ CFG1: DSIZE 8 bits, FTHLV 1, MBR /2
    ldr   r1, =0x20400000       @ CFG2: SSOE | MASTER
    str   r1, [r5, #0x0c]
    movs  r1, #4
    str   r1, [r5, #4]          @ CR2: TSIZE 4
    movs  r1, #1
    str   r1, [r5, #0]          @ CR1: SPE
    movs  r1, #0x9f
    str   r1, [r5, #0x20]       @ TXDR: 9Fh, 00h, 00h, 00h
    movw  r1, #0x201
    str   r1, [r5, #0]          @ CR1: SPE | CSTART
1:  ldr   r1, [r5, #0x14]       @ SR
    tst.w r1, #8                @ EOT
    beq   1b
    ldr   r2, [r5, #0x30]       @ RXDR: four frames
    str   r2, [r7, #0]
    str   r1, [r7, #4]
    ldr   r1, =0x600dcafe
    str   r1, [r7, #8]
1:  b     1b
    .ltorg
    .align 2
results:
    .word 0x20001000
