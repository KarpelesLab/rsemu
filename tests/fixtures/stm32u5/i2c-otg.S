@ tests/stm32u5_i2c_otg.rs: I2C1 reads a touch controller's ID, OTG_FS
@ answers with its core ID and takes a core soft reset.
@
@ Turns on I2C1's clock (RCC_APB1ENR1.I2C1EN, bit 21) and OTG_FS's
@ (RCC_AHB2ENR1.OTGEN, bit 14), then:
@
@ * I2C1 (RM0456 §65.4.9, master mode): TIMINGR, PE, a one-byte write of
@   the register pointer 0xA8 (FT6x06 FOCALTECH_ID) to 0x38 ending on TC,
@   then a one-byte read with AUTOEND; RXDR and, after STOPF, ISR are
@   stored at results + 0 and + 4.
@ * OTG_FS (RM0456 §72.15): CID, GUSBCFG, then GRSTCTL.CSRST, polled until
@   it clears with AHBIDL set, stored at + 8, + 12 and + 16.
@ * With `tz` non-zero (the TrustZone board) it makes I2C1 Secure in
@   GTZC1_TZSC_SECCFGR1 (bit 13, I2C1SEC), opens SAU region 0 over
@   0x40000000-0x4fffffff (the SAU makes everything Secure out of reset),
@   and reads TIMINGR once through the Non-secure alias -- now a
@   Non-secure transaction, which the gate refuses with zero -- and once
@   through the Secure alias: + 20 and + 24.
@
@ Last, 0x600dcafe at + 28. `results` and `tz` are the two words at the end
@ of the program, which the test patches for each board.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb i2c-otg.S -o i2c-otg.o
@ arm-none-eabi-objcopy -O binary -j .text i2c-otg.o i2c-otg.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r4, =0x46020c00       @ RCC
    mov.w r1, #0x00200000       @ APB1ENR1.I2C1EN
    str.w r1, [r4, #0x9c]
    mov.w r1, #0x4000           @ AHB2ENR1.OTGEN
    str.w r1, [r4, #0x8c]

    ldr   r5, =0x40005400       @ I2C1
    ldr   r1, =0x00000303       @ TIMINGR: SCLL = SCLH = 3
    str   r1, [r5, #0x10]
    movs  r1, #1
    str   r1, [r5, #0]          @ CR1: PE
    ldr   r1, =0x00012070       @ CR2: SADD 0x38, NBYTES 1, START
    str   r1, [r5, #4]
1:  ldr   r1, [r5, #0x18]       @ ISR
    tst.w r1, #2                @ TXIS
    beq   1b
    movs  r1, #0xa8
    str   r1, [r5, #0x28]       @ TXDR: the register pointer
1:  ldr   r1, [r5, #0x18]
    tst.w r1, #0x40             @ TC
    beq   1b
    ldr   r1, =0x02012470       @ CR2: SADD 0x38, RD_WRN, NBYTES 1, AUTOEND, START
    str   r1, [r5, #4]
1:  ldr   r1, [r5, #0x18]
    tst.w r1, #4                @ RXNE
    beq   1b
    ldr   r1, [r5, #0x24]       @ RXDR
    str   r1, [r7, #0]
1:  ldr   r1, [r5, #0x18]
    tst.w r1, #0x20             @ STOPF
    beq   1b
    str   r1, [r7, #4]
    movs  r1, #0x20
    str   r1, [r5, #0x1c]       @ ICR: STOPCF

    ldr   r6, =0x42040000       @ OTG_FS
    ldr   r1, [r6, #0x3c]       @ CID
    str   r1, [r7, #8]
    ldr   r1, [r6, #0x0c]       @ GUSBCFG
    str   r1, [r7, #12]
1:  ldr   r1, [r6, #0x10]       @ GRSTCTL
    cmp   r1, #0
    bge   1b                    @ until AHBIDL
    movs  r1, #1
    str   r1, [r6, #0x10]       @ CSRST
1:  ldr   r1, [r6, #0x10]
    tst.w r1, #1
    bne   1b
    str   r1, [r7, #16]

    ldr   r1, tz
    cbz   r1, done
    ldr   r2, =0x50032410       @ GTZC1_TZSC_SECCFGR1, Secure alias
    mov.w r1, #0x2000           @ I2C1SEC
    str   r1, [r2]
    ldr   r2, =0xe000edd0       @ SAU_CTRL: out of reset the SAU makes
    movs  r1, #0                @ everything Secure, so open one region
    str   r1, [r2, #8]          @ SAU_RNR = 0
    mov.w r1, #0x40000000
    str   r1, [r2, #12]         @ SAU_RBAR: the peripherals' NS alias
    ldr   r1, =0x4fffffe1
    str   r1, [r2, #16]         @ SAU_RLAR: up to 0x4fffffff, enabled
    movs  r1, #1
    str   r1, [r2]              @ SAU_CTRL.ENABLE
    dsb
    isb
    ldr   r1, [r5, #0x10]       @ TIMINGR, Non-secure alias
    str   r1, [r7, #20]
    ldr   r2, =0x50005400       @ I2C1, Secure alias
    ldr   r1, [r2, #0x10]
    str   r1, [r7, #24]
done:
    ldr   r1, =0x600dcafe
    str   r1, [r7, #28]
1:  b     1b
    .ltorg
    .align 2
results:
    .word 0x20001000
tz:
    .word 0
