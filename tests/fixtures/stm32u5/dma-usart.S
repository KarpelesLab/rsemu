@ tests/stm32u5_i2c_otg.rs: GPDMA1 channel 0 paced by USART1's transmit
@ request.
@
@ Turns on GPDMA1's clock (RCC_AHB1ENR.GPDMA1EN, bit 0) and USART1's
@ (RCC_APB2ENR.USART1EN, bit 14), sets USART1_CR3.DMAT and enables the
@ transmitter, and programs channel 0 for a memory-to-peripheral transfer:
@ bytes from `msg`, source incrementing, into USART1_TDR, REQSEL = 25
@ (usart1_tx_dma, RM0456 Table 137) with DREQ set -- the destination is the
@ requester. Every beat waits for the USART to want a byte. It polls
@ C0SR.TCF, then USART1_ISR.TC, and stores 0x600dcafe at `results`.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb dma-usart.S -o dma-usart.o
@ arm-none-eabi-objcopy -O binary -j .text dma-usart.o dma-usart.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r4, =0x46020c00       @ RCC
    movs  r1, #1
    str.w r1, [r4, #0x88]       @ AHB1ENR.GPDMA1EN
    lsls  r1, r1, #14
    str.w r1, [r4, #0xa4]       @ APB2ENR.USART1EN
    ldr   r5, =0x40013800       @ USART1
    movs  r1, #0x80
    str   r1, [r5, #8]          @ CR3: DMAT
    movs  r1, #9
    str   r1, [r5, #0]          @ CR1: UE | TE
    ldr   r6, =0x40020000       @ GPDMA1
    movs  r1, #8
    str.w r1, [r6, #0x90]       @ C0TR1: bytes, SINC
    movw  r1, #0x419
    str.w r1, [r6, #0x94]       @ C0TR2: REQSEL 25, DREQ
    movs  r1, #msg_end - msg
    str.w r1, [r6, #0x98]       @ C0BR1
    adr   r1, msg
    str.w r1, [r6, #0x9c]       @ C0SAR
    add.w r1, r5, #0x28
    str.w r1, [r6, #0xa0]       @ C0DAR: USART1_TDR
    movs  r1, #1
    str   r1, [r6, #0x64]       @ C0CR: EN
1:  ldr   r1, [r6, #0x60]       @ C0SR
    tst.w r1, #0x100            @ TCF
    beq   1b
1:  ldr   r1, [r5, #0x1c]       @ ISR
    tst.w r1, #0x40             @ TC
    beq   1b
    ldr   r1, =0x600dcafe
    str   r1, [r7]
1:  b     1b
    .align 2
msg:
    .ascii "paced by usart1_tx_dma\n"
msg_end:
    .align 2
    .ltorg
results:
    .word 0x20001000
