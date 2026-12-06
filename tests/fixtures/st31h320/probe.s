    .syntax unified
    .cpu cortex-m0
    .thumb
@ Linked at 0x100100. Stops the watchdog, then records what the core and a
@ few registers read into RAM at 0x20001000, and spins with a marker.
    .org 0
start:
    ldr  r0, =0x40002b08
    movs r1, #2
    str  r1, [r0]
    ldr  r7, =0x20001000
    ldr  r0, =0xe000e100      @ NVIC_ISER <- all ones, read back
    ldr  r1, =0xffffffff
    str  r1, [r0]
    ldr  r2, [r0]
    str  r2, [r7, #0]
    ldr  r0, =0xe000e180      @ NVIC_ICER <- all ones (disable again)
    str  r1, [r0]
    ldr  r0, =0xe000e400      @ IPR0 <- all ones
    str  r1, [r0]
    ldr  r2, [r0]
    str  r2, [r7, #4]
    ldr  r2, [r0, #8]         @ IPR2
    str  r1, [r0, #8]
    ldr  r2, [r0, #8]
    str  r2, [r7, #8]
    ldr  r0, =0xe000ed00      @ CPUID
    ldr  r2, [r0]
    str  r2, [r7, #12]
    ldr  r2, [r0, #8]         @ VTOR
    str  r2, [r7, #16]
    ldr  r2, [r0, #12]        @ AIRCR
    str  r2, [r7, #20]
    ldr  r2, [r0, #20]        @ CCR
    str  r2, [r7, #24]
    ldr  r0, =0xe000e01c      @ SYST_CALIB
    ldr  r2, [r0]
    str  r2, [r7, #28]
    ldr  r0, =0xe000ed90      @ MPU_TYPE
    ldr  r2, [r0]
    str  r2, [r7, #32]
    ldr  r0, =0xe000e008      @ ACTLR
    ldr  r2, [r0]
    str  r2, [r7, #36]
    ldr  r0, =0x40002180      @ reserved word in the SEC block
    ldr  r2, [r0]
    str  r2, [r7, #40]
    ldr  r2, [r0, #0x2c]      @ SEC_STEP_COUNT_INC
    str  r2, [r7, #44]
    ldr  r2, [r0, #0x18]      @ SEC_STAT
    str  r2, [r7, #48]
    ldr  r0, =0x40002880      @ SYS_DIS_IP, SYS_MEM_SIZE
    ldr  r2, [r0]
    str  r2, [r7, #52]
    ldr  r2, [r0, #4]
    str  r2, [r7, #56]
    ldr  r0, =0x40002b10      @ WDT_STAT after STOP
    ldr  r2, [r0]
    str  r2, [r7, #60]
    ldr  r0, =0x00800007      @ product ID bytes
    ldrb r2, [r0]
    ldrb r3, [r0, #1]
    lsls r2, r2, #8
    orrs r2, r3
    str  r2, [r7, #64]
    ldr  r1, =0x5ca1ab1e
    str  r1, [r7, #68]
    ldr  r0, =0x4000218c       @ SEC_ICR as found (0 at power-on)
    ldr  r2, [r0]
    str  r2, [r7, #72]
    @ Now a bad address: the chip must warm-reset with SEC_ICR.ADDR_ERR.
    @ Only on the first boot: SEC_ICR.WARM_RST (bits 7:6) marks the second.
    lsrs r3, r2, #6
    bne  done
    movs r1, #0x40
    str  r1, [r0]             @ WARM_RST = 01
    ldr  r0, =0x40003000
    ldr  r2, [r0]             @ bad address
    b    .
done:
    ldr  r1, =0x600df00d
    str  r1, [r7, #76]
    b    .
    .ltorg
