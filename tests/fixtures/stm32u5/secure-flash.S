@ tests/stm32u5_secure_flash.rs: both halves of the flash interface on a
@ TZEN = 1 STM32U585.
@
@ .s_text runs Secure from 0x0C000100. It unlocks SECKEYR, keeps NSCR and
@ SECCR as it finds them at 0x30001000, programs a quad-word into page 4
@ (Secure, as every page is from the factory) through SECCR, keeps SECSR,
@ then opens bank 1 from page 8 up to the Non-secure world (SECWM1R1 =
@ pages 0-7) through the option registers, relocks NSCR, sets SAU_CTRL.ALLNS
@ and BLXNSes to .ns_text at 0x08020000.
@
@ .ns_text runs Non-secure. It unlocks NSKEYR, programs a quad-word into
@ page 20 (Non-secure) and then stores into page 5 (still Secure), which
@ NSSR.WRPERR refuses, and stops. It touches no SRAM: every block is Secure.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb secure-flash.S -o secure-flash.o
@ arm-none-eabi-objcopy -O binary -j .s_text  secure-flash.o s_text.bin
@ arm-none-eabi-objcopy -O binary -j .ns_text secure-flash.o ns_text.bin

    .syntax unified
    .cpu cortex-m33
    .thumb

    .equ KEY1,    0x45670123
    .equ KEY2,    0xcdef89ab
    .equ OPTKEY1, 0x08192a3b
    .equ OPTKEY2, 0x4c5d6e7f
    .equ NSKEYR,  0x08
    .equ SECKEYR, 0x0c
    .equ OPTKEYR, 0x10
    .equ NSSR,    0x20
    .equ SECSR,   0x24
    .equ NSCR,    0x28
    .equ SECCR,   0x2c
    .equ SECWM1R1, 0x50

    .section .s_text, "ax"
s_reset:
    ldr   r4, =0x50022000       @ FLASH, Secure alias
    ldr   r0, =0x30001000       @ results, SRAM1 (Secure)
    ldr   r1, =KEY1
    str   r1, [r4, #SECKEYR]
    ldr   r1, =KEY2
    str   r1, [r4, #SECKEYR]
    ldr   r1, [r4, #NSCR]       @ still locked: its own keys
    str   r1, [r0, #0]
    ldr   r1, [r4, #SECCR]      @ unlocked
    str   r1, [r0, #4]
    movs  r1, #1
    str   r1, [r4, #SECCR]      @ SECCR.PG
    ldr   r2, =0x0c008000       @ page 4, through the Secure alias
    ldr   r1, =0x5ec0de01
    str   r1, [r2, #0]
    ldr   r1, =0x5ec0de02
    str   r1, [r2, #4]
    ldr   r1, =0x5ec0de03
    str   r1, [r2, #8]
    ldr   r1, =0x5ec0de04
    str   r1, [r2, #12]
s_wait:
    ldr   r1, [r4, #SECSR]
    tst.w r1, #0x10000          @ BSY
    bne   s_wait
    str   r1, [r0, #8]
    ldr   r1, =0x80000000
    str   r1, [r4, #SECCR]      @ PG off, LOCK
    ldr   r1, =KEY1             @ the option registers want NSCR open
    str   r1, [r4, #NSKEYR]
    ldr   r1, =KEY2
    str   r1, [r4, #NSKEYR]
    ldr   r1, =OPTKEY1
    str   r1, [r4, #OPTKEYR]
    ldr   r1, =OPTKEY2
    str   r1, [r4, #OPTKEYR]
    ldr   r1, =0x00070000       @ SECWM1: pages 0-7 Secure
    str   r1, [r4, #SECWM1R1]
    ldr   r1, =0xc0000000
    str   r1, [r4, #NSCR]       @ LOCK | OPTLOCK
    ldr   r3, =0xe000edd0       @ SAU_CTRL
    movs  r1, #2                @ ALLNS
    str   r1, [r3]
    dsb
    isb
    ldr   r1, =0x08020000       @ bit 0 clear: a Non-secure target
    blxns r1
s_done:
    b     s_done
    .ltorg

    .section .ns_text, "ax"
ns_entry:
    ldr   r4, =0x40022000       @ FLASH, Non-secure alias
    ldr   r1, =KEY1
    str   r1, [r4, #NSKEYR]
    ldr   r1, =KEY2
    str   r1, [r4, #NSKEYR]
    movs  r1, #1
    str   r1, [r4, #NSCR]       @ NSCR.PG
    ldr   r2, =0x08028000       @ page 20: Non-secure
    ldr   r1, =0x0e5afe01
    str   r1, [r2, #0]
    ldr   r1, =0x0e5afe02
    str   r1, [r2, #4]
    ldr   r1, =0x0e5afe03
    str   r1, [r2, #8]
    ldr   r1, =0x0e5afe04
    str   r1, [r2, #12]
ns_wait:
    ldr   r1, [r4, #NSSR]
    tst.w r1, #0x10000          @ BSY
    bne   ns_wait
    ldr   r2, =0x0800a000       @ page 5: Secure
    ldr   r1, =0xbad0bad0
    str   r1, [r2, #0]          @ refused: NSSR.WRPERR
ns_done:
    b     ns_done
    .ltorg
