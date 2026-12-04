@ tests/stm32u5_dma2d.rs: a DMA2D register-to-memory fill, printed.
@
@ Turns on DMA2D's and USART1's clocks, has DMA2D fill two RGB888 pixels of
@ the colour 0x0a4b4f at 0x20001000 -- "OK\n" twice, blue byte first -- polls
@ ISR.TCIF and prints from SRAM up to the first NUL. Before that it stores
@ `sec_value` at `sec_addr` and sixteen bytes above it: two harmless SRAM
@ words as assembled, which the test patches to GTZC1_TZSC_SECCFGR3 and
@ PRIVCFGR3 (Secure alias) and bit 5, DMA2D, to make the accelerator a
@ Secure, privileged master on the TrustZone board.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb dma2d.S -o dma2d.o
@ arm-none-eabi-objcopy -O binary -j .text dma2d.o dma2d.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r4, =0x46020c00       @ RCC
    mov.w r1, #0x40000          @ AHB1ENR.DMA2DEN
    str.w r1, [r4, #0x88]
    movs  r1, #1
    lsls  r1, r1, #14
    str.w r1, [r4, #0xa4]       @ APB2ENR.USART1EN
    ldr   r5, =0x40013800       @ USART1
    movs  r1, #9
    str   r1, [r5, #0]          @ CR1: UE | TE
    ldr   r7, sec_addr          @ a harmless word, or GTZC1_TZSC_SECCFGR3
    ldr   r1, sec_value
    str   r1, [r7]
    str   r1, [r7, #0x10]       @ and PRIVCFGR3, sixteen bytes on
    ldr   r6, =0x4002b000       @ DMA2D
    ldr   r1, =0x000a4b4f       @ OCOLR: "OK\n" as RGB888, blue first
    str   r1, [r6, #0x38]
    movs  r1, #1
    str   r1, [r6, #0x34]       @ OPFCCR: RGB888
    ldr   r2, =0x20001000
    str   r2, [r6, #0x3c]       @ OMAR
    movs  r1, #0
    str   r1, [r6, #0x40]       @ OOR
    ldr   r1, =0x00020001       @ NLR: two pixels a line, one line
    str   r1, [r6, #0x44]
    ldr   r1, =0x00030001       @ CR: MODE = register-to-memory, START
    str   r1, [r6, #0]
wait:
    ldr   r1, [r6, #4]          @ ISR
    tst.w r1, #2                @ TCIF
    beq   wait
next:
    ldrb  r3, [r2]
    cbz   r3, done
txe:
    ldr   r1, [r5, #0x1c]       @ ISR
    tst.w r1, #0x80             @ TXE
    beq   txe
    str   r3, [r5, #0x28]       @ TDR
    adds  r2, #1
    b     next
done:
    b     done
    .balign 4
sec_addr:  .word 0x20002000
sec_value: .word 0
    .ltorg
