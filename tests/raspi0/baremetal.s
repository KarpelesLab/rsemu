@ A bare-metal program for the `raspi0` board: what a Raspberry Pi Zero's
@ `kernel.img` from a bare-metal tutorial does, one peripheral at a time,
@ reporting each step on the PL011.
@
@ Assembled by scripts/gen-raspi0-tests.sh into tests/raspi0/baremetal_image.rs,
@ linked at 0x8000, where the firmware hand-off (`bcm2835.boot`) loads a
@ kernel. Every register offset is from Broadcom's *BCM2835 ARM Peripherals*:
@ the PL011 (ch. 13), the System Timer (ch. 12), the interrupt controller
@ (ch. 7), GPIO (ch. 6), the EMMC (ch. 5); the mailbox and its property tags
@ from the Raspberry Pi firmware wiki. The output, line by line:
@
@   raspi0 bare metal
@   TTT                      three system-timer interrupts, 1 ms apart
@   G10                      GPIO 47 driven high, then low, read back
@   F <base> <pitch>         a 64x48x32 framebuffer from the mailbox, drawn
@   S <word 0> <word 0x1fc>  sector 0 of the SD card through the EMMC
@   done

        .equ PERI,      0x20000000
        .equ ST,        PERI + 0x003000
        .equ IC,        PERI + 0x00b200
        .equ MBOX,      PERI + 0x00b880
        .equ GPIO,      PERI + 0x200000
        .equ UART,      PERI + 0x201000
        .equ EMMC,      PERI + 0x300000
        .equ PROP,      0x10000             @ the property buffer
        .equ SECTOR,    0x11000             @ where sector 0 is read to

        .text
        .global _start
_start:
        @ Stacks: IRQ mode at 0x4000, SVC at 0x8000.
        msr     cpsr_c, #0xd2               @ IRQ mode, interrupts masked
        mov     sp, #0x4000
        msr     cpsr_c, #0xd3               @ SVC mode
        mov     sp, #0x8000

        @ The vector table at 0: eight `ldr pc, [pc, #24]` and their targets.
        mov     r0, #0
        ldr     r1, =0xe59ff018
        mov     r2, #8
1:      str     r1, [r0], #4
        subs    r2, r2, #1
        bne     1b
        adr     r1, hang
        mov     r2, #8
1:      str     r1, [r0], #4
        subs    r2, r2, #1
        bne     1b
        adr     r1, irq
        str     r1, [r0, #-(8 * 4) + (6 * 4)]

        @ The UART: 115200 baud from 48 MHz (IBRD 26, FBRD 3), 8N1, FIFOs,
        @ transmit and receive enabled.
        ldr     r0, =UART
        mov     r1, #0
        str     r1, [r0, #0x30]
        mov     r1, #26
        str     r1, [r0, #0x24]
        mov     r1, #3
        str     r1, [r0, #0x28]
        mov     r1, #0x70
        str     r1, [r0, #0x2c]
        ldr     r1, =0x301
        str     r1, [r0, #0x30]

        adr     r0, banner
        bl      puts

@ ---- the system timer, through the interrupt controller ------------------
        ldr     r0, =ST
        ldr     r1, [r0, #0x04]             @ CLO
        add     r1, r1, #1000
        str     r1, [r0, #0x10]             @ C1 = now + 1 ms
        ldr     r0, =IC
        mov     r1, #2
        str     r1, [r0, #0x10]             @ enable IRQ 1 (timer match 1)
        cpsie   i
2:      mcr     p15, 0, r0, c7, c0, 4       @ wait for interrupt
        ldr     r1, ticks
        cmp     r1, #3
        blo     2b
        ldr     r0, =IC
        mov     r1, #2
        str     r1, [r0, #0x1c]             @ disable IRQ 1
        cpsid   i
        bl      newline

@ ---- GPIO 47, the ACT LED's pin --------------------------------------------
        ldr     r4, =GPIO
        ldr     r1, [r4, #0x10]             @ GPFSEL4
        bic     r1, r1, #(7 << 21)
        orr     r1, r1, #(1 << 21)          @ pin 47: output
        str     r1, [r4, #0x10]
        mov     r0, #'G'
        bl      putc
        mov     r5, #(1 << 15)
        str     r5, [r4, #0x20]             @ GPSET1
        ldr     r1, [r4, #0x38]             @ GPLEV1
        tst     r1, r5
        moveq   r0, #'0'
        movne   r0, #'1'
        bl      putc
        str     r5, [r4, #0x2c]             @ GPCLR1
        ldr     r1, [r4, #0x38]
        tst     r1, r5
        moveq   r0, #'0'
        movne   r0, #'1'
        bl      putc
        bl      newline

@ ---- the mailbox: a framebuffer ------------------------------------------
        ldr     r4, =PROP
        adr     r5, prop_template
        mov     r6, #(prop_end - prop_template)
3:      ldr     r1, [r5], #4
        str     r1, [r4], #4
        subs    r6, r6, #4
        bne     3b
        ldr     r0, =(PROP + 0x40000000 + 8)  @ the bus alias, channel 8
        bl      mbox_call
        ldr     r4, =PROP
        ldr     r7, [r4, #(fb_base - prop_template)]
        bic     r7, r7, #0xc0000000         @ a bus address to an ARM one
        ldr     r8, [r4, #(fb_pitch - prop_template)]
        mov     r0, #'F'
        bl      putc
        mov     r0, r7
        bl      puthex
        mov     r0, r8
        bl      puthex
        bl      newline
        @ Draw: pixel(x, y) = (x * 4) << 16 | (y * 5) << 8 | (x ^ y).
        mov     r9, #0                      @ y
4:      mov     r10, #0                     @ x
        mla     r11, r9, r8, r7             @ row
5:      mov     r1, r10, lsl #2
        mov     r1, r1, lsl #16
        add     r2, r9, r9, lsl #2
        orr     r1, r1, r2, lsl #8
        eor     r2, r10, r9
        orr     r1, r1, r2
        str     r1, [r11], #4
        add     r10, r10, #1
        cmp     r10, #64
        blo     5b
        add     r9, r9, #1
        cmp     r9, #48
        blo     4b

@ ---- the EMMC: sector 0 ---------------------------------------------------
        ldr     r4, =EMMC
        mov     r1, #(1 << 24)              @ CONTROL1.SRST_HC
        str     r1, [r4, #0x2c]
6:      ldr     r1, [r4, #0x2c]
        tst     r1, #(1 << 24)
        bne     6b
        ldr     r1, =0x000e0005             @ data timeout, CLK_EN, CLK_INTLEN
        str     r1, [r4, #0x2c]
7:      ldr     r1, [r4, #0x2c]
        tst     r1, #2                      @ CLK_STABLE
        beq     7b
        mvn     r1, #0
        str     r1, [r4, #0x34]             @ IRPT_MASK: report everything
        mov     r0, #0
        mov     r1, #0                      @ CMD0
        bl      sd_cmd
        ldr     r0, =0x1aa
        ldr     r1, =(8 << 24) | 0x00020000 @ CMD8, 48-bit response
        bl      sd_cmd
8:      mov     r0, #0
        ldr     r1, =(55 << 24) | 0x00020000
        bl      sd_cmd
        ldr     r0, =0x40ff8000
        ldr     r1, =(41 << 24) | 0x00020000
        bl      sd_cmd                      @ ACMD41
        ldr     r1, [r4, #0x10]
        tst     r1, #0x80000000             @ powered up?
        beq     8b
        mov     r0, #0
        ldr     r1, =(2 << 24) | 0x00010000 @ CMD2, 136-bit response
        bl      sd_cmd
        mov     r0, #0
        ldr     r1, =(3 << 24) | 0x00020000 @ CMD3
        bl      sd_cmd
        ldr     r0, [r4, #0x10]
        mov     r0, r0, lsr #16
        mov     r0, r0, lsl #16             @ RCA << 16
        ldr     r1, =(7 << 24) | 0x00030000 @ CMD7, 48-bit with busy
        bl      sd_cmd
        ldr     r1, =(1 << 16) | 512
        str     r1, [r4, #0x04]             @ BLKSIZECNT: one 512-byte block
        mov     r0, #0
        ldr     r1, =(17 << 24) | 0x00220010 @ CMD17, data, 48-bit, read
        bl      sd_cmd
9:      ldr     r1, [r4, #0x30]
        tst     r1, #(1 << 5)               @ READ_RDY
        beq     9b
        ldr     r5, =SECTOR
        mov     r6, #128
10:     ldr     r1, [r4, #0x20]             @ DATA
        str     r1, [r5], #4
        subs    r6, r6, #1
        bne     10b
11:     ldr     r1, [r4, #0x30]
        tst     r1, #(1 << 1)               @ DATA_DONE
        beq     11b
        mvn     r1, #0
        str     r1, [r4, #0x30]
        mov     r0, #'S'
        bl      putc
        ldr     r5, =SECTOR
        ldr     r0, [r5]
        bl      puthex
        ldr     r0, [r5, #0x1fc]
        bl      puthex
        bl      newline

        adr     r0, finished
        bl      puts
hang:   mcr     p15, 0, r0, c7, c0, 4
        b       hang

@ ---- subroutines -----------------------------------------------------------

@ The system timer's match-1 interrupt: acknowledge, re-arm 1 ms on, count.
irq:    sub     lr, lr, #4
        push    {r0-r3, r12, lr}
        ldr     r0, =ST
        mov     r1, #2
        str     r1, [r0]                    @ CS: clear M1
        ldr     r1, [r0, #0x04]
        add     r1, r1, #1000
        str     r1, [r0, #0x10]
        ldr     r1, ticks
        add     r1, r1, #1
        str     r1, ticks
        mov     r0, #'T'
        bl      putc
        ldm     sp!, {r0-r3, r12, pc}^

@ Send a command: r0 the argument, r1 CMDTM; wait for CMD_DONE.
sd_cmd: mvn     r2, #0
        str     r2, [r4, #0x30]             @ clear INTERRUPT
        str     r0, [r4, #0x08]             @ ARG1
        str     r1, [r4, #0x0c]             @ CMDTM
1:      ldr     r2, [r4, #0x30]
        tst     r2, #1
        beq     1b
        bx      lr

@ Post r0 to the property channel, wait for the answer.
mbox_call:
        ldr     r1, =MBOX
1:      ldr     r2, [r1, #0x38]             @ mailbox 1 status
        tst     r2, #0x80000000             @ full
        bne     1b
        str     r0, [r1, #0x20]
2:      ldr     r2, [r1, #0x18]             @ mailbox 0 status
        tst     r2, #0x40000000             @ empty
        bne     2b
        ldr     r2, [r1]
        and     r3, r2, #0xf
        cmp     r3, #8
        bne     2b
        bx      lr

putc:   ldr     r1, =UART
1:      ldr     r2, [r1, #0x18]
        tst     r2, #(1 << 5)               @ TXFF
        bne     1b
        str     r0, [r1]
        bx      lr

puts:   push    {r4, lr}
        mov     r4, r0
1:      ldrb    r0, [r4], #1
        cmp     r0, #0
        popeq   {r4, pc}
        bl      putc
        b       1b

@ A space, then r0 as eight hex digits.
puthex: push    {r4, r5, lr}
        mov     r4, r0
        mov     r0, #' '
        bl      putc
        mov     r5, #8
1:      mov     r0, r4, lsr #28
        cmp     r0, #10
        addlo   r0, r0, #'0'
        addhs   r0, r0, #('a' - 10)
        bl      putc
        mov     r4, r4, lsl #4
        subs    r5, r5, #1
        bne     1b
        pop     {r4, r5, pc}

newline:
        push    {lr}
        mov     r0, #'\r'
        bl      putc
        mov     r0, #'\n'
        bl      putc
        pop     {pc}

        .ltorg

ticks:  .word   0

banner: .asciz  "raspi0 bare metal\r\n"
finished:
        .asciz  "done\r\n"

        .balign 16
prop_template:
        .word   prop_end - prop_template    @ buffer size
        .word   0                           @ a request
        .word   0x48003, 8, 8, 64, 48       @ set physical size
        .word   0x48004, 8, 8, 64, 48       @ set virtual size
        .word   0x48005, 4, 4, 32           @ set depth
        .word   0x40001, 8, 4               @ allocate: alignment in, base out
fb_base:
        .word   16, 0
        .word   0x40008, 4, 0               @ get pitch
fb_pitch:
        .word   0
        .word   0                           @ end tag
prop_end:
