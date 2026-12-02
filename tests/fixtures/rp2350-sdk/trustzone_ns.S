@ The Non-secure half of trustzone.c: a position-fixed blob the Secure side
@ copies to NS_BASE and runs in Non-secure state. It calls nothing but the
@ gateway it is handed, because everything else in the image is Secure.

#define NS_BASE 0x20040000
#define NS(label) (NS_BASE + (label - ns_blob))
#define TIMER0 0x400b0000
#define TIMER1 0x400b8000

        .syntax unified
        .cpu cortex-m33
        .thumb

        .section .rodata.ns_blob, "a"
        .balign 32
        .global ns_blob, ns_blob_end, ns_main_offset, ns_denied_offset, ns_fault_offset
ns_blob:
        @ The Non-secure vector table.
        .word NS_BASE + 0x8000          @ MSP_NS
        .rept 15
        .word NS(ns_park) + 1
        .endr
        .word NS(ns_timer_irq) + 1      @ TIMER0_IRQ_0

ns_park:
        b .

        @ uint32_t ns_main(uint32_t (*log)(uint32_t, uint32_t))
ns_main:
        push {r4-r6, lr}
        mov r4, r0
        movs r0, #1
        movs r1, #0
        blx r4                          @ through the gateway
        @ Arm TIMER0's alarm 0 a little ahead and take its interrupt here.
        ldr r5, =TIMER0
        movs r0, #1
        str r0, [r5, #0x40]             @ INTE
        ldr r1, =0xe000e100
        str r0, [r1]                    @ NVIC_ISER0, the Non-secure view
        ldr r1, [r5, #0x28]             @ TIMERAWL
        adds r1, #200
        str r1, [r5, #0x10]             @ ALARM0
        ldr r6, ns_flag_address
1:      ldr r0, [r6]
        cbnz r0, 2f
        wfi
        b 1b
2:      movs r0, #2
        ldr r1, [r6]
        blx r4
        ldr r0, [r6]
        pop {r4-r6, pc}                 @ FNC_RETURN

ns_timer_irq:
        ldr r0, =TIMER0
        movs r1, #1
        str r1, [r0, #0x3c]             @ INTR, write one to clear
        ldr r0, ns_flag_address
        movw r1, #0x1234
        str r1, [r0]
        bx lr

        @ uint32_t ns_denied(uint32_t): read a peripheral ACCESSCTRL keeps
        @ Secure. The load is the 16-bit encoding: the Secure BusFault
        @ handler steps over two bytes and leaves its marker in r0.
ns_denied:
        ldr r0, =TIMER1
        adds r0, #0x28                  @ TIMERAWL
        ldr r0, [r0]
        bx lr

        @ uint32_t ns_fault(uint32_t): read Secure memory.
ns_fault:
        ldr r0, =0x20000100
        ldr r0, [r0]
        bx lr

        .ltorg
        .balign 4
ns_flag_address:
        .word NS(ns_flag)
ns_flag:
        .word 0
ns_blob_end:

        @ ---------------------------------------------------------------
        @ The Secure side of the gateway. The veneer has a 32-byte granule
        @ to itself, which is what the SAU marks Non-secure-callable.
        .section .text.secure_log_veneer, "ax"
        .balign 32
        .global secure_log_veneer
        .thumb_func
secure_log_veneer:
        sg
        b.w secure_log_entry
        .balign 32

        .thumb_func
secure_log_entry:
        @ SG cleared LR[0] if the caller was Non-secure.
        mvns r2, lr
        ands r2, r2, #1
        push {r4, lr}
        bl secure_log
        pop {r4, lr}
        @ Nothing Secure goes back but the result.
        movs r1, #0
        movs r2, #0
        movs r3, #0
        mov r12, r1
        msr apsr_nzcvq, r1
        bxns lr

        .section .rodata.ns_offsets, "a"
        .balign 4
ns_main_offset:
        .word ns_main - ns_blob
ns_denied_offset:
        .word ns_denied - ns_blob
ns_fault_offset:
        .word ns_fault - ns_blob
