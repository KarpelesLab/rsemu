@ The Non-secure half of ns_view.c: a position-independent blob the Secure
@ side copies to NS_BASE and calls, function by function, with BLXNS. Each
@ returns what it saw in r0. A load that may fault is the 16-bit encoding:
@ the Secure BusFault handler steps over two bytes and leaves 0xdead in r0.

#define SIO 0xd0000000
#define IO_BANK0 0x40028000
#define PADS_BANK0 0x40038000

        .syntax unified
        .cpu cortex-m33
        .thumb

        .section .rodata.ns_view_blob, "a"
        .balign 32
        .global ns_view_blob, ns_view_blob_end, ns_view_offsets
ns_view_blob:

        @ uint32_t ns_sio_set(void): set every GPIO_OUT bit through the
        @ SIO's SET alias, then read GPIO_OUT back.
ns_sio_set:
        ldr r1, =SIO
        movs r0, #0
        mvns r0, r0
        str r0, [r1, #0x18]             @ GPIO_OUT_SET
        ldr r0, [r1, #0x10]             @ GPIO_OUT
        bx lr

        @ uint32_t ns_gpioc_clear(void): put zero in both GPIO_OUT words with
        @ the coprocessor, then read the low one back with it.
ns_gpioc_clear:
        movs r0, #0
        movs r1, #0
        mcrr p0, #0, r0, r1, c0         @ gpioc_hilo_out_put
        mrc p0, #0, r0, c0, c0          @ gpioc_lo_out_get
        bx lr

        @ uint32_t ns_iobank(void): GPIO2_CTRL in the low byte, GPIO4_CTRL in
        @ the next; then try to take GPIO4 away from the SIO.
ns_iobank:
        ldr r1, =IO_BANK0
        ldr r0, [r1, #0x14]             @ GPIO2_CTRL
        ldr r2, [r1, #0x24]             @ GPIO4_CTRL
        lsls r2, r2, #8
        orrs r0, r2
        movs r3, #0x1f
        str r3, [r1, #0x24]
        bx lr

        @ uint32_t ns_pad2(void): PADS_BANK0.GPIO2.
ns_pad2:
        ldr r1, =PADS_BANK0
        ldr r0, [r1, #0x0c]
        bx lr

        @ uint32_t ns_bell(void): ring this core's own doorbell 0 and 2 —
        @ in the Non-secure SIO.
ns_bell:
        ldr r1, =SIO + 0x188            @ DOORBELL_IN_SET
        movs r0, #5
        str r0, [r1]
        ldr r0, [r1]
        bx lr

        @ uint32_t ns_load(uint32_t *p): one word.
ns_load:
        ldr r0, [r0]
        bx lr

        .ltorg
ns_view_blob_end:

        .section .rodata.ns_view_offsets, "a"
        .balign 4
ns_view_offsets:
        .word ns_sio_set - ns_view_blob
        .word ns_gpioc_clear - ns_view_blob
        .word ns_iobank - ns_view_blob
        .word ns_pad2 - ns_view_blob
        .word ns_bell - ns_view_blob
        .word ns_load - ns_view_blob
