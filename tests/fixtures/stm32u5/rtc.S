@ tests/stm32u5_rtc.rs: the U5 RTC's calendar, alarm A and RTC_IRQn.
@
@ Turns on the RTC/TAMP APB clock (RCC_APB3ENR.RTCAPBEN, bit 21) and PWR's
@ (RCC_AHB3ENR.PWREN, bit 2), sets PWR_DBPR.DBP so the backup domain takes
@ writes, starts the LSE (RCC_BDCR.LSEON, polls LSERDY), selects it for the
@ RTC (RTCSEL = 01) and sets RTCEN (RM0456 §11.8, RCC_BDCR). Then, through
@ RTC_WPR's key, initialisation mode (RM0456 §63.3.11): PRER is set to
@ PREDIV_S = 31, PREDIV_A = 0 -- a calendar second of 32 RTCCLK cycles, so
@ the test runs in milliseconds -- in two writes as the manual asks, and the
@ calendar to 2024-02-28 23:59:58, a Wednesday. Alarm A matches seconds 01
@ with every other field masked, ALRAE and ALRAIE set. It polls RTC_SR.ALRAF
@ and stores SR, MISR, NVIC_ISPR0 (RTC_IRQn is interrupt 2 and is not
@ enabled, so it only pends), TR and DR (read in that order, as the
@ shadow-register lock wants) at `results` + 0 .. + 16, clears the flag
@ through RTC_SCR, stores SR again at + 20 and 0x600dcafe at + 24.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb rtc.S -o rtc.o
@ arm-none-eabi-objcopy -O binary -j .text rtc.o rtc.bin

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
    movs  r1, #1
    str.w r1, [r4, #0xf0]       @ BDCR.LSEON
1:  ldr.w r1, [r4, #0xf0]
    tst.w r1, #2                @ LSERDY
    beq   1b
    ldr   r1, =0x00008101       @ RTCEN | RTCSEL = LSE | LSEON
    str.w r1, [r4, #0xf0]

    ldr   r6, =0x46007800       @ RTC
    movs  r1, #0xca
    str   r1, [r6, #0x24]       @ WPR
    movs  r1, #0x53
    str   r1, [r6, #0x24]
    movs  r1, #0x80
    str   r1, [r6, #0x0c]       @ ICSR.INIT
1:  ldr   r1, [r6, #0x0c]
    tst.w r1, #0x40             @ INITF
    beq   1b
    movs  r1, #31
    str   r1, [r6, #0x10]       @ PRER: PREDIV_S first ...
    str   r1, [r6, #0x10]       @ ... then PREDIV_A = 0
    ldr   r1, =0x00235958
    str   r1, [r6, #0x00]       @ TR: 23:59:58
    ldr   r1, =0x00246228
    str   r1, [r6, #0x04]       @ DR: 2024-02-28, WDU = 3
    movs  r1, #0
    str   r1, [r6, #0x0c]       @ ICSR: leave initialisation mode
    ldr   r1, =0x80808001
    str   r1, [r6, #0x40]       @ ALRMAR: seconds 01, the rest masked
    mov.w r1, #0x1100
    str   r1, [r6, #0x18]       @ CR: ALRAE | ALRAIE

1:  ldr   r1, [r6, #0x50]       @ SR
    tst.w r1, #1                @ ALRAF
    beq   1b
    str   r1, [r7, #0]
    ldr   r1, [r6, #0x54]       @ MISR
    str   r1, [r7, #4]
    ldr   r2, =0xe000e200       @ NVIC_ISPR0
    ldr   r1, [r2]
    str   r1, [r7, #8]
    ldr   r1, [r6, #0x00]       @ TR
    str   r1, [r7, #12]
    ldr   r1, [r6, #0x04]       @ DR
    str   r1, [r7, #16]
    movs  r1, #1
    str   r1, [r6, #0x5c]       @ SCR: CALRAF
    ldr   r1, [r6, #0x50]
    str   r1, [r7, #20]
    ldr   r1, =0x600dcafe
    str   r1, [r7, #24]
1:  b     1b
    .ltorg
    .align 2
results:
    .word 0x20001000
