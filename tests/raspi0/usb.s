@ A bare-metal USB host for the `raspi0` board: the Pi's DesignWare OTG core
@ driven in buffer-DMA mode, polled, enumerating whatever is in the port the
@ way a bare-metal USB stack's first steps do.
@
@ Assembled by scripts/gen-raspi0-tests.sh into tests/raspi0/usb_image.rs,
@ linked at 0x8000. The PL011 and the System Timer are from Broadcom's *BCM2835
@ ARM Peripherals* (ch. 13, ch. 12). The OTG core's register offsets and bits
@ are from FreeBSD's dwc_otgreg.h (BSD-2-Clause) and ST's RM0090 (the same
@ Synopsys core, as the STM32F4's OTG_HS): GAHBCFG 0x008, GSNPSID 0x040, HFIR
@ 0x404, HPRT 0x440, and per channel HCCHAR/HCINT/HCTSIZ/HCDMA at 0x500/0x508/
@ 0x510/0x514. Buffer addresses are VideoCore bus addresses through the
@ uncached alias, 0xc0000000 (Peripherals §1.2.4). The output:
@
@   raspi0 usb
@   I <GSNPSID>
@   P <HPRT after the reset>          connected, enabled, the port's speed
@   D <bytes 0-3> <bytes 8-11>        the device descriptor, at address 0
@   A <HCINT0 of the status stage>    SET_ADDRESS 5
@   E <bytes 0-3> <bytes 8-11>        the device descriptor again, at 5
@   done

        .equ PERI,      0x20000000
        .equ ST,        PERI + 0x003000
        .equ UART,      PERI + 0x201000
        .equ OTG,       PERI + 0x980000
        .equ BUF,       0x20000             @ setup packets and data
        .equ BUS,       0xc0000000          @ uncached SDRAM alias

        .equ GAHBCFG,   0x008
        .equ GSNPSID,   0x040
        .equ HCFG,      0x400
        .equ HFIR,      0x404
        .equ HPRT,      0x440
        .equ HCCHAR0,   0x500
        .equ HCINT0,    0x508
        .equ HCTSIZ0,   0x510
        .equ HCDMA0,    0x514

        .equ PPWR,      1 << 12
        .equ PRST,      1 << 8
        .equ CHENA,     1 << 31
        .equ EPDIR,     1 << 15
        .equ CHH,       1 << 1
        .equ PKT1,      1 << 19             @ HCTSIZ: one packet
        .equ DATA1,     2 << 29
        .equ SETUP,     3 << 29

        .text
        .global _start
_start:
        mov     sp, #0x8000

        @ The UART: 115200 baud from 48 MHz, 8N1, FIFOs, TX and RX on.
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
        ldr     r0, =banner
        bl      puts

@ ---- which core ----------------------------------------------------------
        ldr     r4, =OTG
        mov     r0, #'I'
        bl      putc
        ldr     r0, [r4, #GSNPSID]
        bl      puthex
        bl      newline

@ ---- the root port: power, reset, enable ---------------------------------
        mov     r1, #0x21                   @ DMAEN, and the global mask
        str     r1, [r4, #GAHBCFG]
        mov     r1, #0
        str     r1, [r4, #HCFG]
        ldr     r1, =60000                  @ a 1 ms frame of the 60 MHz PHY
        str     r1, [r4, #HFIR]
        mov     r1, #PPWR
        str     r1, [r4, #HPRT]
        mov     r0, #2000
        bl      delay
        ldr     r1, =(PPWR | PRST)
        str     r1, [r4, #HPRT]
        ldr     r0, =10000                  @ USB 2.0 §7.1.7.5: 10 ms of reset
        bl      delay
        mov     r1, #PPWR
        str     r1, [r4, #HPRT]
        mov     r0, #2000
        bl      delay
        mov     r0, #'P'
        bl      putc
        ldr     r0, [r4, #HPRT]
        bl      puthex
        bl      newline

@ ---- GET_DESCRIPTOR(DEVICE) at address 0 ---------------------------------
        mov     r5, #0                      @ the device address
        bl      get_device
        mov     r0, #'D'
        bl      report

@ ---- SET_ADDRESS 5 -------------------------------------------------------
        ldr     r0, =BUF
        ldr     r1, =0x00050500             @ 00 05 0500: bmRequestType 0,
        str     r1, [r0]                    @ SET_ADDRESS, wValue 5
        mov     r1, #0
        str     r1, [r0, #4]
        mov     r0, #8
        ldr     r1, =SETUP
        mov     r2, #0
        ldr     r3, =BUF
        bl      xfer
        ldr     r1, =DATA1                  @ the status stage: IN, empty
        mov     r0, #0
        ldr     r2, =EPDIR
        ldr     r3, =BUF + 0x100
        bl      xfer
        mov     r6, r0
        mov     r0, #'A'
        bl      putc
        mov     r0, r6
        bl      puthex
        bl      newline

@ ---- and the descriptor again, at 5 --------------------------------------
        mov     r5, #5
        bl      get_device
        mov     r0, #'E'
        bl      report

        ldr     r0, =finished
        bl      puts
hang:   b       hang

@ The three stages of GET_DESCRIPTOR(DEVICE, 18) to the device at r5, the
@ descriptor landing at BUF + 0x100.
get_device:
        push    {lr}
        ldr     r0, =BUF + 0x100            @ scrub where it lands
        mov     r1, #0
        str     r1, [r0]
        str     r1, [r0, #8]
        ldr     r0, =BUF
        ldr     r1, =0x01000680             @ 80 06 0100: IN, GET_DESCRIPTOR,
        str     r1, [r0]                    @ wValue DEVICE
        ldr     r1, =0x00120000             @ wIndex 0, wLength 18
        str     r1, [r0, #4]
        mov     r0, #8
        ldr     r1, =SETUP
        mov     r2, #0
        ldr     r3, =BUF
        bl      xfer
        mov     r0, #18
        ldr     r1, =DATA1
        ldr     r2, =EPDIR
        ldr     r3, =BUF + 0x100
        bl      xfer
        mov     r0, #0                      @ the status stage: OUT, empty
        ldr     r1, =DATA1
        mov     r2, #0
        ldr     r3, =BUF
        bl      xfer
        pop     {pc}

@ One transfer on channel 0 to endpoint 0 of the device at r5: r0 bytes, r1
@ the PID bits of HCTSIZ, r2 EPDIR or 0, r3 the buffer's ARM address. Polls
@ for the channel to halt itself; returns HCINT0, then clears it.
xfer:   push    {r4, lr}
        ldr     r4, =OTG
        orr     r0, r0, r1
        orr     r0, r0, #PKT1
        str     r0, [r4, #HCTSIZ0]
        orr     r3, r3, #BUS
        str     r3, [r4, #HCDMA0]
        mov     r0, #64                     @ MPS, endpoint 0, control
        orr     r0, r0, r2
        orr     r0, r0, r5, lsl #22         @ the device address
        orr     r0, r0, #CHENA
        str     r0, [r4, #HCCHAR0]
1:      ldr     r0, [r4, #HCINT0]
        tst     r0, #CHH
        beq     1b
        ldr     r1, =0x7ff
        str     r1, [r4, #HCINT0]
        pop     {r4, pc}

@ r0 as a letter, then the descriptor's first and third words.
report: push    {lr}
        bl      putc
        ldr     r1, =BUF + 0x100
        ldr     r0, [r1]
        bl      puthex
        ldr     r1, =BUF + 0x100
        ldr     r0, [r1, #8]
        bl      puthex
        bl      newline
        pop     {pc}

@ Wait r0 microseconds on the system timer's free-running counter.
delay:  ldr     r1, =ST
        ldr     r2, [r1, #4]
1:      ldr     r3, [r1, #4]
        sub     r3, r3, r2
        cmp     r3, r0
        blo     1b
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

banner: .asciz  "raspi0 usb\r\n"
finished:
        .asciz  "done\r\n"
