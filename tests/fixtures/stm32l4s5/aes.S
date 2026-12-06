@ tests/stm32l4s5_aes.rs: a register-script player, which runs the AES
@ known-answer sequences the test writes into flash.
@
@ The script starts at 0x08001000 and is a list of word records:
@
@   1, addr, value    store value at addr
@   2, addr, mask     spin until (*addr & mask) != 0
@   3, addr           load *addr and append it to the output at 0x20000000
@   0                 store 0x600dcafe at 0x20000ffc and stop
@
@ Every access is a 32-bit LDR/STR the core makes, so each one goes through
@ the bus exactly as firmware's own would.
@
@ arm-none-eabi-as -mcpu=cortex-m4 -mthumb aes.S -o aes.o
@ arm-none-eabi-objcopy -O binary -j .text aes.o aes.bin

    .syntax unified
    .cpu cortex-m4
    .thumb
    .text
    .global entry
entry:
    ldr   r4, =0x08001000       @ the script
    ldr   r5, =0x20000000       @ the output
next:
    ldr   r0, [r4], #4
    cmp   r0, #1
    beq   op_write
    cmp   r0, #2
    beq   op_poll
    cmp   r0, #3
    beq   op_read
    ldr   r1, =0x600dcafe
    ldr   r2, =0x20000ffc
    str   r1, [r2]
stop:
    b     stop
op_write:
    ldmia r4!, {r1, r2}
    str   r2, [r1]
    b     next
op_poll:
    ldmia r4!, {r1, r2}
spin:
    ldr   r3, [r1]
    tst   r3, r2
    beq   spin
    b     next
op_read:
    ldr   r1, [r4], #4
    ldr   r3, [r1]
    str   r3, [r5], #4
    b     next
    .ltorg
