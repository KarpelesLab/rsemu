    .syntax unified
    .cpu cortex-m0
    .thumb
@ Linked at 0x100100. Standby probe: a STABLE timer runs across a WFE with
@ SLEEPDEEP that a character on IO ends; results at 0x20001000.
    .org 0
start:
    ldr  r0, =0x40002b08        @ watchdog off
    movs r1, #2
    str  r1, [r0]
    ldr  r7, =0x20001000
    ldr  r0, =0x40005594        @ CLK_PARK: all running
    movs r1, #0
    str  r1, [r0]
    ldr  r0, =0x40002194        @ SEC_IO: IO_EN_OUT
    movs r1, #4
    str  r1, [r0]
    ldr  r0, =0x40002500        @ IART: RAM buffer, RX_SIZE 1, RUN
    movs r1, #4
    str  r1, [r0, #8]
    movs r1, #1
    str  r1, [r0, #0x24]
    movs r1, #0
    str  r1, [r0, #0x28]
    movs r1, #5
    str  r1, [r0, #8]
    ldr  r0, =0x40002000        @ TIM1 on STABLE, /1, load 0xffff, start
    ldr  r1, =0x200
    str  r1, [r0, #0x0c]
    ldr  r1, =0xffff
    str  r1, [r0, #4]
    movs r1, #1
    str  r1, [r0, #8]
    ldr  r1, [r0]               @ VAL before
    str  r1, [r7, #0]
    ldr  r2, =0xe000ed10        @ SCR.SLEEPDEEP
    movs r1, #4
    str  r1, [r2]
    sev                         @ clear the event register: SEV then WFE
    wfe
    wfe                         @ sleeps until the IART's start bit
    ldr  r1, [r0]               @ VAL after
    str  r1, [r7, #4]
    movs r1, #0
    str  r1, [r2]               @ SLEEPDEEP off
    ldr  r0, =0x40002780        @ STBY_STAT
    ldr  r1, [r0]
    str  r1, [r7, #8]
    ldr  r0, =0x40002500        @ wait for the byte, then record it
1:  ldr  r1, [r0, #0x28]
    cmp  r1, #0
    beq  1b
    ldr  r0, =0x4100c000
    ldrb r1, [r0]
    str  r1, [r7, #12]
    ldr  r1, =0x5ca1ab1e
    str  r1, [r7, #16]
    b    .
    .ltorg
