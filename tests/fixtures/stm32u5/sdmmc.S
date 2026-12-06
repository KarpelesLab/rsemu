@ tests/stm32u5_sdmmc.rs: SDMMC1 brings up an SD card and reads two blocks
@ into two buffers through the internal DMA's linked list.
@
@ Turns on SDMMC1's clock (RCC_AHB2ENR1.SDMMC1EN, bit 27). With `tz`
@ non-zero (the TrustZone board) it first makes SDMMC1 Secure and
@ privileged in GTZC1's TZSC (SECCFGR3/PRIVCFGR3 bit 17, through the
@ TZSC's Secure alias): the controller's registers then answer only Secure
@ transactions -- `sdmmc` is their Secure alias there -- and its IDMA
@ reaches the Secure SRAM the results live in.
@
@ Then the identification sequence (CMD0, CMD8, CMD55/ACMD41 until the OCR
@ says powered up, CMD2, CMD3, CMD7), and a linked list (RM0456 §31.5.6):
@ the registers hold the first item -- 512 bytes at results + 0x200,
@ ULA | ULS | ABR, IDMALA = 0x40 -- and the item at IDMABAR + 0x40, results
@ + 0x40, is the last one -- ABR, 512 bytes at results + 0x400. CMD18 with
@ CMDTRANS moves DLEN = 1024 bytes from block 0; it polls STA.DATAEND,
@ stores STA, sends CMD12 with CMDSTOP, stores IDMALAR and IDMABASER (the
@ loaded item) at + 4 and + 8 and 0x600dcafe at + 12.
@
@ arm-none-eabi-as -mcpu=cortex-m33 -mthumb sdmmc.S -o sdmmc.o
@ arm-none-eabi-objcopy -O binary -j .text sdmmc.o sdmmc.bin

    .syntax unified
    .cpu cortex-m33
    .thumb
    .text
    .global entry
entry:
    ldr   r7, results
    ldr   r6, sdmmc
    ldr   r4, =0x46020c00       @ RCC
    ldr.w r1, [r4, #0x8c]       @ AHB2ENR1
    orr   r1, r1, #0x08000000   @ SDMMC1EN
    str.w r1, [r4, #0x8c]
    ldr   r1, tz
    cbz   r1, 1f
    ldr   r2, =0x50032400       @ GTZC1_TZSC, Secure alias
    mov.w r1, #0x00020000       @ bit 17: SDMMC1
    str   r1, [r2, #0x18]       @ SECCFGR3
    str   r1, [r2, #0x28]       @ PRIVCFGR3
1:  movs  r1, #3
    str   r1, [r6, #0x00]       @ POWER: on
    movs  r1, #250
    str   r1, [r6, #0x04]       @ CLKCR: identification speed

    mov.w r0, #0x1000           @ CMD0, no response
    movs  r1, #0
    bl    cmd
    movw  r0, #0x1108           @ CMD8, short response
    movw  r1, #0x1aa
    bl    cmd
acmd41:
    movw  r0, #0x1137           @ CMD55
    movs  r1, #0
    bl    cmd
    movw  r0, #0x1229           @ ACMD41, short response without CRC (R3)
    ldr   r1, =0x40ff8000
    bl    cmd
    ldr   r1, [r6, #0x14]       @ RESP1R: the OCR
    tst.w r1, #0x80000000       @ powered up
    beq   acmd41
    movw  r0, #0x1302           @ CMD2, long response
    movs  r1, #0
    bl    cmd
    movw  r0, #0x1103           @ CMD3
    movs  r1, #0
    bl    cmd
    ldr   r5, [r6, #0x14]       @ the RCA in RESP1R[31:16]
    lsrs  r5, r5, #16
    lsls  r5, r5, #16
    movw  r0, #0x1107           @ CMD7: select
    mov   r1, r5
    bl    cmd
    movs  r1, #4
    str   r1, [r6, #0x04]       @ CLKCR: transfer speed

    add   r3, r7, #0x40         @ the second, last item
    mov.w r1, #0x20000000       @ ABR; ULA = 0
    str   r1, [r3, #0]
    add   r1, r7, #0x400
    str   r1, [r3, #4]          @ its IDMABASER
    mov.w r1, #0x200
    str   r1, [r3, #8]          @ its IDMABSIZER: 512 bytes
    str   r7, [r6, #0x68]       @ IDMABAR
    ldr   r1, =0xe0000040       @ ULA | ULS | ABR, IDMALA = 0x40
    str   r1, [r6, #0x64]       @ IDMALAR
    add   r1, r7, #0x200
    str   r1, [r6, #0x58]       @ IDMABASER
    mov.w r1, #0x200
    str   r1, [r6, #0x54]       @ IDMABSIZER: 512 bytes
    movs  r1, #3
    str   r1, [r6, #0x50]       @ IDMACTRLR: IDMAEN | IDMABMODE
    ldr   r1, =0x00ffffff
    str   r1, [r6, #0x24]       @ DTIMER
    mov.w r1, #1024
    str   r1, [r6, #0x28]       @ DLENR: two blocks
    movs  r1, #0x92
    str   r1, [r6, #0x2c]       @ DCTRL: 512-byte blocks, card to host
    movw  r0, #0x1152           @ CMD18 | CMDTRANS, short response
    movs  r1, #0
    bl    cmd
1:  ldr   r1, [r6, #0x34]       @ STAR
    tst.w r1, #0x100            @ DATAEND
    beq   1b
    str   r1, [r7, #0]
    movw  r0, #0x118c           @ CMD12 | CMDSTOP, short response
    movs  r1, #0
    bl    cmd
    ldr   r1, [r6, #0x64]
    str   r1, [r7, #4]
    ldr   r1, [r6, #0x58]
    str   r1, [r7, #8]
    ldr   r1, =0x600dcafe
    str   r1, [r7, #12]
1:  b     1b

@ r0 = CMDR, r1 = ARGR. The command completes inside the CMDR write.
cmd:
    ldr   r2, =0x1fe00fff
    str   r2, [r6, #0x38]       @ ICR: every flag
    str   r1, [r6, #0x08]       @ ARGR
    str   r0, [r6, #0x0c]       @ CMDR
    bx    lr
    .ltorg
    .align 2
results:
    .word 0x20001000
sdmmc:
    .word 0x420c8000
tz:
    .word 0
