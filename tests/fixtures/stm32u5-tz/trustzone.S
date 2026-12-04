        .syntax unified
        .cpu cortex-m33
        .thumb
        .equ RCC_S,      0x56020c00
        .equ USART1_S,   0x50013800
        .equ GTZC1_S,    0x50032400
        .equ SAU,        0xe000edd0
        .equ VTOR_NS,    0xe002ed08

        .section .text.secure, "ax"
        .thumb_func
        .global s_reset
s_reset:
        ldr   r4, =RCC_S
        movs  r1, #1
        lsls  r1, r1, #14               @ APB2ENR.USART1EN
        str.w r1, [r4, #0xa4]
        ldr   r5, =USART1_S
        movs  r1, #9                    @ CR1: UE | TE
        str   r1, [r5, #0]
        @ The two SRAM aliases are one SRAM.
        ldr   r1, =0x30000100
        ldr   r2, =0x5a5aa5a5
        str   r2, [r1]
        ldr   r1, =0x20000100
        ldr   r3, [r1]
        cmp   r2, r3
        ite   eq
        moveq r0, #'A'
        movne r0, #'a'
        bl    putc
        @ GTZC: SRAM1 super-block 10 (0x20028000-0x2002bfff) Non-secure and
        @ unprivileged; USART1 Secure; its illegal-access interrupt enabled.
        ldr   r6, =GTZC1_S
        movs  r1, #0
        str.w r1, [r6, #0xa28]          @ MPCBB1_PRIVCFGR10
        str.w r1, [r6, #0x928]          @ MPCBB1_SECCFGR10
        movs  r1, #8
        str   r1, [r6, #0x14]           @ TZSC_SECCFGR2.USART1SEC
        str.w r1, [r6, #0x404]          @ TZIC_IER2.USART1IE
        @ SAU: 0 = NS flash image, 1 = NS SRAM1 below the Secure stack,
        @ 2 = NSC veneers, 3 = NS peripherals.
        ldr   r4, =SAU
        movs  r1, #0
        str   r1, [r4, #8]              @ RNR
        ldr   r1, =0x08040000
        str   r1, [r4, #12]             @ RBAR
        ldr   r1, =0x0807ffe1
        str   r1, [r4, #16]             @ RLAR: enable
        movs  r1, #1
        str   r1, [r4, #8]
        ldr   r1, =0x20000000           @ the SAU says Non-secure up to
        str   r1, [r4, #12]             @ 0x2002BFFF; MPCBB1 opens only
        ldr   r1, =0x2002bfe1           @ the last 16 KiB of it
        str   r1, [r4, #16]
        movs  r1, #2
        str   r1, [r4, #8]
        ldr   r1, =0x0c03f000
        str   r1, [r4, #12]
        ldr   r1, =0x0c03ffe3
        str   r1, [r4, #16]             @ NSC | enable
        movs  r1, #3
        str   r1, [r4, #8]
        ldr   r1, =0x40000000
        str   r1, [r4, #12]
        ldr   r1, =0x4fffffe1
        str   r1, [r4, #16]
        movs  r1, #1
        str   r1, [r4, #0]              @ SAU_CTRL.ENABLE
        dsb
        isb
        @ The Non-secure world: its vector table, stack and entry.
        ldr   r1, =0x08040000
        ldr   r2, =VTOR_NS
        str   r1, [r2]
        ldr   r0, [r1, #0]
        msr   msp_ns, r0
        ldr   r0, [r1, #4]
        bics  r0, r0, #1                @ BLXNS wants bit 0 clear
        blxns r0
        @ Back in Secure state, with what Non-secure code read in r0.
        mov   r7, r0
        ldr.w r1, [r6, #0x414]          @ TZIC_SR2
        tst   r1, #8
        ite   ne
        movne r0, #'U'
        moveq r0, #'u'
        bl    putc
        ldr.w r1, [r6, #0x41c]          @ TZIC_SR4
        tst   r1, #(1 << 24)
        ite   ne
        movne r0, #'R'
        moveq r0, #'r'
        bl    putc
        ldr   r1, =0xe000e200           @ NVIC_ISPR0
        ldr   r1, [r1]
        tst   r1, #(1 << 8)             @ GTZC_IRQn, pending though disabled
        ite   ne
        movne r0, #'I'
        moveq r0, #'i'
        bl    putc
        cmp   r7, #0
        ite   eq
        moveq r0, #'0'
        movne r0, #'?'
        bl    putc
        movs  r0, #'\n'
        bl    putc
done:   b     done

        .thumb_func
putc:   ldr   r3, [r5, #0x1c]           @ ISR
        tst   r3, #0x80                 @ TXE
        beq   putc
        str   r0, [r5, #0x28]           @ TDR
        bx    lr

        @ Secure state again, called from Non-secure code through the
        @ veneer: its stack is the Secure one, in a block MPCBB1 still holds
        @ Secure.
        .thumb_func
service:
        push  {r5, lr}
        ldr   r5, =USART1_S
        movs  r0, #'G'
        bl    putc
        pop   {r5, lr}
        bxns  lr
        .ltorg

        @ The Non-secure-callable veneer, at 0x0C03F000.
        .section .text.nsc, "ax"
        .thumb_func
        .global veneer
veneer: sg
        b.w   service

        @ The Non-secure image, at 0x08040000.
        .section .ns_vectors, "a"
        .word 0x2002c000
        .word ns_entry + 1
        .section .text.ns, "ax"
        .thumb_func
ns_entry:
        push  {r4, lr}
        bl    veneer                    @ into Secure state through SG
        ldr   r1, =0x40013800           @ USART1, Non-secure alias
        movs  r2, #'X'
        str   r2, [r1, #0x28]           @ TDR: ignored
        ldr   r4, [r1, #0x1c]           @ ISR: reads zero
        ldr   r1, =0x20028000           @ Non-secure SRAM works
        str   r2, [r1]
        ldr   r3, [r1]
        cmp   r3, r2
        it    ne
        orrne r4, r4, #1
        ldr   r1, =0x20000000           @ a Secure block: reads zero
        ldr   r3, [r1]
        orr   r4, r4, r3
        mov   r0, r4
        pop   {r4, pc}                  @ FNC_RETURN
        .ltorg
