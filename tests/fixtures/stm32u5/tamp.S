@ tests/stm32u5_tamp.rs: TAMP's backup registers across a system reset and
@ a tamper event on TAMP_IN1 (PC13).
@
@ Turns on the RTC/TAMP APB clock (RCC_APB3ENR.RTCAPBEN, bit 21) and PWR's
@ (RCC_AHB3ENR.PWREN, bit 2), sets PWR_DBPR.DBP so the backup domain takes
@ writes (RM0456 §64.4.4), and looks at TAMP_BKP1R:
@
@ * Without the magic word there, this is the first boot: it writes the
@   magic to BKP1R and 0x5a to BKP2R, counts COUNT1R once, stores
@   0x11111111 at `results` and waits for the test to reset the machine.
@ * With it, the registers came through the reset: BKP1R, BKP2R and
@   COUNT1R go to results + 4, + 8 and + 12. It then enables tamper 1 --
@   edge detection, rising edge (TAMP1TRG = 0), confirmed mode -- with its
@   interrupt enable, makes PC13 a push-pull output and drives it high,
@   which is TAMP_IN1's rising edge. It polls TAMP_SR.TAMP1F and stores SR,
@   BKP1R (erased), SR after CTAMP1F and COUNT1R (not a backup register)
@   at + 16 .. + 28, and 0x600dcafe at + 32.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb tamp.S -o tamp.o
@ arm-none-eabi-objcopy -O binary -j .text tamp.o tamp.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r4, =0x46020c00       @ RCC
    mov.w r1, #0x00200000       @ APB3ENR.RTCAPBEN
    str.w r1, [r4, #0xa8]
    movs  r1, #4                @ AHB3ENR.PWREN
    str.w r1, [r4, #0x94]
    ldr   r5, =0x46020800       @ PWR
    movs  r1, #1
    str   r1, [r5, #0x28]       @ DBPR.DBP
    ldr   r6, =0x46007c00       @ TAMP
    ldr   r2, =0xb007c0de
    ldr   r1, [r6, #0x104]      @ BKP1R
    cmp   r1, r2
    beq   second
    str.w r2, [r6, #0x104]      @ BKP1R: the magic
    movs  r1, #0x5a
    str.w r1, [r6, #0x108]      @ BKP2R
    str   r1, [r6, #0x40]       @ COUNT1R: one write, one count
    ldr   r1, =0x11111111
    str   r1, [r7]
1:  b     1b

second:
    ldr.w r1, [r6, #0x104]
    str   r1, [r7, #4]
    ldr.w r1, [r6, #0x108]
    str   r1, [r7, #8]
    ldr   r1, [r6, #0x40]
    str   r1, [r7, #12]
    movs  r1, #4                @ AHB2ENR1.GPIOCEN
    str.w r1, [r4, #0x8c]
    ldr   r3, =0x42020800       @ GPIOC
    movs  r1, #1
    str   r1, [r6, #0x2c]       @ IER: TAMP1IE
    str   r1, [r6, #0]          @ CR1: TAMP1E
    ldr   r1, [r3, #0]          @ MODER
    bic   r1, r1, #0x0c000000
    orr   r1, r1, #0x04000000   @ PC13: output
    str   r1, [r3, #0]
    mov.w r1, #0x2000
    str   r1, [r3, #0x18]       @ BSRR: PC13 high
1:  ldr   r1, [r6, #0x30]       @ SR
    tst.w r1, #1                @ TAMP1F
    beq   1b
    str   r1, [r7, #16]
    ldr.w r1, [r6, #0x104]      @ BKP1R, after a confirmed tamper
    str   r1, [r7, #20]
    movs  r1, #1
    str   r1, [r6, #0x3c]       @ SCR: CTAMP1F
    ldr   r1, [r6, #0x30]
    str   r1, [r7, #24]
    ldr   r1, [r6, #0x40]
    str   r1, [r7, #28]
    ldr   r1, =0x600dcafe
    str   r1, [r7, #32]
1:  b     1b
    .ltorg
    .align 2
results:
    .word 0x20001000
