//! The `samd51j20a` board, end to end, with no corpus.
//!
//! * The clocks are switched — XOSC32K, DPLL0 at 120 MHz for the core, a
//!   generator dividing the DFLL to 1 MHz — and a TC interrupt toggles a pin
//!   every millisecond while the core sleeps in `WFI`.
//! * SERCOM0 echoes what it receives as a USART at 115200 baud.
//! * NVMCTRL loads the page buffer, writes a page, reads it back and erases
//!   its block.
//! * The TRNG's words are the seed's: the same seed gives the same words.
//! * A DMAC channel copies a block from flash to SRAM on a software trigger.
//! * The AES engine encrypts two blocks the DMAC feeds it and takes from it
//!   on its two DMA requests.
//! * The PUKCL, through the jump table of the stub ROM: SelfTest, then a
//!   P-256 scalar multiplication in the Crypto RAM.
//! * The USB device attaches, takes the host's reset, and answers the first
//!   request of an enumeration, GET_DESCRIPTOR(device).
//! * A snapshot taken mid-run restores to the same state hash.
//!
//! The programs are assembled by GNU as for `-mcpu=cortex-m4` from the
//! source written out beside the bytes, and linked at 0x400; `image` puts the
//! vector table in front of them. They boot straight from flash at zero, as
//! the part does.

#![cfg(feature = "machine-samd51j20a")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the programs are linked.
const ENTRY: usize = 0x400;

/// ```text
/// @ XOSC32K on; DPLL0 = XOSC32K x 3662 (119.996 MHz); generator 0 (CLK_CPU)
/// @ on DPLL0. Generator 1 = DFLL48M / 48 = 1 MHz, channel 9 (TC0) on it. TC0
/// @ in MFRQ with CC0 = 999 overflows every millisecond, and its interrupt
/// @ toggles PA15 and counts the overflows at 0x20001000. The core sleeps in
/// @ WFI.
///         .syntax unified
///         .thumb
///         .equ OSCCTRL,    0x40001000
///         .equ OSC32KCTRL, 0x40001400
///         .equ GCLK,       0x40001c00
///         .equ TC0,        0x40003800
///         .equ PORT,       0x41008000
///         .equ NVIC_ISER3, 0xe000e10c     @ IRQs 96-127: TC0 (107) is bit 11
/// reset:
///         ldr     r0, =OSC32KCTRL
///         movs    r1, #0x0e               @ ENABLE | XTALEN | EN32K
///         strh    r1, [r0, #0x14]         @ XOSC32K
/// 1:      ldr     r1, [r0, #0x0c]         @ STATUS
///         lsls    r1, r1, #31
///         beq     1b                      @ until XOSC32KRDY
///         ldr     r0, =OSCCTRL
///         movw    r1, #3661
///         str     r1, [r0, #0x34]         @ DPLL0RATIO: LDR = 3661
///         movs    r1, #0x20
///         str     r1, [r0, #0x38]         @ DPLL0CTRLB: REFCLK = XOSC32K
///         movs    r1, #2
///         strb    r1, [r0, #0x30]         @ DPLL0CTRLA: ENABLE
/// 2:      ldr     r1, [r0, #0x40]         @ DPLL0STATUS
///         cmp     r1, #3
///         bne     2b                      @ until LOCK | CLKRDY
///         ldr     r0, =GCLK
///         movw    r1, #0x0107             @ GENEN | SRC = DPLL0
///         str     r1, [r0, #0x20]         @ GENCTRL0
/// 3:      ldr     r1, [r0, #0x04]         @ SYNCBUSY
///         cmp     r1, #0
///         bne     3b
///         ldr     r1, =0x00300106         @ DIV = 48 | GENEN | SRC = DFLL
///         str     r1, [r0, #0x24]         @ GENCTRL1
///         movs    r1, #0x41               @ CHEN | GEN = 1
///         str     r1, [r0, #0xa4]         @ PCHCTRL9: TC0/TC1
///         ldr     r0, =PORT
///         mov     r1, #0x8000             @ PA15
///         str     r1, [r0, #0x08]         @ DIRSET
///         ldr     r0, =TC0
///         movs    r1, #1
///         strb    r1, [r0, #0x0c]         @ WAVE: MFRQ
///         movw    r1, #999
///         strh    r1, [r0, #0x1c]         @ CC0
///         movs    r1, #1
///         strb    r1, [r0, #0x09]         @ INTENSET: OVF
///         ldr     r1, =NVIC_ISER3
///         mov     r2, #0x800
///         str     r2, [r1]
///         movs    r1, #2
///         str     r1, [r0, #0x00]         @ CTRLA: ENABLE, COUNT16, /1
/// idle:   wfi
///         b       idle
///         .ltorg
/// isr_tc0:
///         ldr     r0, =TC0
///         movs    r1, #1
///         strb    r1, [r0, #0x0a]         @ INTFLAG: clear OVF
///         ldr     r0, =PORT
///         mov     r1, #0x8000
///         str     r1, [r0, #0x1c]         @ OUTTGL: PA15
///         ldr     r0, =0x20001000
///         ldr     r1, [r0]
///         adds    r1, #1
///         str     r1, [r0]                @ count it
///         bx      lr
///         .ltorg
/// ```
const BLINK: [u8; 164] = [
    0x18, 0x48, 0x0e, 0x21, 0x81, 0x82, 0xc1, 0x68, 0xc9, 0x07, 0xfc, 0xd0, 0x16, 0x48, 0x40, 0xf6,
    0x4d, 0x61, 0x41, 0x63, 0x20, 0x21, 0x81, 0x63, 0x02, 0x21, 0x80, 0xf8, 0x30, 0x10, 0x01, 0x6c,
    0x03, 0x29, 0xfc, 0xd1, 0x11, 0x48, 0x40, 0xf2, 0x07, 0x11, 0x01, 0x62, 0x41, 0x68, 0x00, 0x29,
    0xfc, 0xd1, 0x0f, 0x49, 0x41, 0x62, 0x41, 0x21, 0xc0, 0xf8, 0xa4, 0x10, 0x0d, 0x48, 0x4f, 0xf4,
    0x00, 0x41, 0x81, 0x60, 0x0c, 0x48, 0x01, 0x21, 0x01, 0x73, 0x40, 0xf2, 0xe7, 0x31, 0x81, 0x83,
    0x01, 0x21, 0x41, 0x72, 0x09, 0x49, 0x4f, 0xf4, 0x00, 0x62, 0x0a, 0x60, 0x02, 0x21, 0x01, 0x60,
    0x30, 0xbf, 0xfd, 0xe7, 0x00, 0x14, 0x00, 0x40, 0x00, 0x10, 0x00, 0x40, 0x00, 0x1c, 0x00, 0x40,
    0x06, 0x01, 0x30, 0x00, 0x00, 0x80, 0x00, 0x41, 0x00, 0x38, 0x00, 0x40, 0x0c, 0xe1, 0x00, 0xe0,
    0x05, 0x48, 0x01, 0x21, 0x81, 0x72, 0x05, 0x48, 0x4f, 0xf4, 0x00, 0x41, 0xc1, 0x61, 0x04, 0x48,
    0x01, 0x68, 0x01, 0x31, 0x01, 0x60, 0x70, 0x47, 0x00, 0x38, 0x00, 0x40, 0x00, 0x80, 0x00, 0x41,
    0x00, 0x10, 0x00, 0x20,
];
const BLINK_TC0: u32 = 0x480;

/// ```text
/// @ SERCOM0 as a USART at 115200 baud on generator 0 (the DFLL's 48 MHz):
/// @ every character received is sent back.
///         .syntax unified
///         .thumb
///         .equ GCLK,    0x40001c00
///         .equ SERCOM0, 0x40003000
/// reset:
///         ldr     r0, =GCLK
///         movs    r1, #0x40               @ CHEN | GEN = 0
///         str     r1, [r0, #0x9c]         @ PCHCTRL7: SERCOM0_CORE
///         ldr     r0, =SERCOM0
///         ldr     r1, =0x40100004         @ DORD | RXPO = 1 | MODE = USART, internal clock
///         str     r1, [r0, #0x00]         @ CTRLA
///         mov     r1, #0x30000            @ RXEN | TXEN
///         str     r1, [r0, #0x04]         @ CTRLB
///         movw    r1, #63019              @ 65536 x (1 - 16 x 115200 / 48 MHz)
///         strh    r1, [r0, #0x0c]         @ BAUD
///         ldr     r1, =0x40100006
///         str     r1, [r0, #0x00]         @ CTRLA: ENABLE
/// 1:      ldr     r1, [r0, #0x1c]         @ SYNCBUSY
///         cmp     r1, #0
///         bne     1b
/// loop:   ldrb    r1, [r0, #0x18]         @ INTFLAG
///         tst     r1, #4
///         beq     loop                    @ until RXC
///         ldrb    r2, [r0, #0x28]         @ DATA
/// 2:      ldrb    r1, [r0, #0x18]
///         tst     r1, #1
///         beq     2b                      @ until DRE
///         strb    r2, [r0, #0x28]
///         b       loop
///         .ltorg
/// ```
const ECHO: [u8; 80] = [
    0x0f, 0x48, 0x40, 0x21, 0xc0, 0xf8, 0x9c, 0x10, 0x0e, 0x48, 0x0f, 0x49, 0x01, 0x60, 0x4f, 0xf4,
    0x40, 0x31, 0x41, 0x60, 0x4f, 0xf2, 0x2b, 0x61, 0x81, 0x81, 0x0c, 0x49, 0x01, 0x60, 0xc1, 0x69,
    0x00, 0x29, 0xfc, 0xd1, 0x01, 0x7e, 0x11, 0xf0, 0x04, 0x0f, 0xfb, 0xd0, 0x90, 0xf8, 0x28, 0x20,
    0x01, 0x7e, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0, 0x80, 0xf8, 0x28, 0x20, 0xf2, 0xe7, 0x00, 0x00,
    0x00, 0x1c, 0x00, 0x40, 0x00, 0x30, 0x00, 0x40, 0x04, 0x00, 0x10, 0x40, 0x06, 0x00, 0x10, 0x40,
];

/// ```text
/// @ NVMCTRL in manual write mode: clear the page buffer, load the page at
/// @ 0x8000 with 0x12345678 + i, write it (WP), read it back, then erase its
/// @ block (EB). The results go to 0x20001000: the first and last words, the
/// @ INTFLAG after the write, the first word after the erase, and 0x600d.
///         .syntax unified
///         .thumb
///         .equ NVMCTRL, 0x41004000
/// reset:
///         ldr     r0, =NVMCTRL
///         movw    r1, #0xa515             @ CMDEX | PBC
///         strh    r1, [r0, #0x04]         @ CTRLB
///         bl      ready
///         mov     r2, #0x8000             @ the page
///         ldr     r3, =0x12345678
///         movs    r4, #0
/// 1:      str     r3, [r2, r4]            @ into the page buffer
///         adds    r3, #1
///         adds    r4, #4
///         cmp     r4, #512
///         bne     1b
///         movw    r1, #0xa503             @ CMDEX | WP
///         strh    r1, [r0, #0x04]
///         bl      ready
///         ldr     r7, =0x20001000
///         ldr     r5, [r2]
///         str     r5, [r7, #0]
///         ldr     r5, [r2, #508]
///         str     r5, [r7, #4]
///         ldrh    r5, [r0, #0x10]         @ INTFLAG
///         str     r5, [r7, #8]
///         str     r2, [r0, #0x14]         @ ADDR
///         movw    r1, #0xa501             @ CMDEX | EB
///         strh    r1, [r0, #0x04]
///         bl      ready
///         ldr     r5, [r2]
///         str     r5, [r7, #12]
///         movw    r5, #0x600d
///         str     r5, [r7, #16]
/// done:   b       done
/// ready:  ldrh    r1, [r0, #0x12]         @ STATUS
///         lsls    r1, r1, #31
///         beq     ready                   @ until READY
///         bx      lr
///         .ltorg
/// ```
const NVM: [u8; 104] = [
    0x16, 0x48, 0x4a, 0xf2, 0x15, 0x51, 0x81, 0x80, 0x00, 0xf0, 0x23, 0xf8, 0x4f, 0xf4, 0x00, 0x42,
    0x13, 0x4b, 0x00, 0x24, 0x13, 0x51, 0x01, 0x33, 0x04, 0x34, 0xb4, 0xf5, 0x00, 0x7f, 0xf9, 0xd1,
    0x4a, 0xf2, 0x03, 0x51, 0x81, 0x80, 0x00, 0xf0, 0x14, 0xf8, 0x0e, 0x4f, 0x15, 0x68, 0x3d, 0x60,
    0xd2, 0xf8, 0xfc, 0x51, 0x7d, 0x60, 0x05, 0x8a, 0xbd, 0x60, 0x42, 0x61, 0x4a, 0xf2, 0x01, 0x51,
    0x81, 0x80, 0x00, 0xf0, 0x06, 0xf8, 0x15, 0x68, 0xfd, 0x60, 0x46, 0xf2, 0x0d, 0x05, 0x3d, 0x61,
    0xfe, 0xe7, 0x41, 0x8a, 0xc9, 0x07, 0xfc, 0xd0, 0x70, 0x47, 0x00, 0x00, 0x00, 0x40, 0x00, 0x41,
    0x78, 0x56, 0x34, 0x12, 0x00, 0x10, 0x00, 0x20,
];

/// ```text
/// @ TRNG on: four words into 0x20001000, each read when DATARDY says so.
///         .syntax unified
///         .thumb
///         .equ TRNG, 0x42002800
/// reset:
///         ldr     r0, =TRNG
///         movs    r1, #2
///         strb    r1, [r0, #0x00]         @ CTRLA: ENABLE
///         ldr     r7, =0x20001000
///         movs    r4, #0
/// 1:      ldrb    r1, [r0, #0x0a]         @ INTFLAG
///         lsls    r1, r1, #31
///         beq     1b                      @ until DATARDY
///         ldr     r1, [r0, #0x20]         @ DATA
///         str     r1, [r7, r4]
///         adds    r4, #4
///         cmp     r4, #16
///         bne     1b
/// done:   b       done
///         .ltorg
/// ```
const TRNG: [u8; 36] = [
    0x06, 0x48, 0x02, 0x21, 0x01, 0x70, 0x06, 0x4f, 0x00, 0x24, 0x81, 0x7a, 0xc9, 0x07, 0xfc, 0xd0,
    0x01, 0x6a, 0x39, 0x51, 0x04, 0x34, 0x10, 0x2c, 0xf7, 0xd1, 0xfe, 0xe7, 0x00, 0x28, 0x00, 0x42,
    0x00, 0x10, 0x00, 0x20,
];

/// ```text
/// @ DMAC channel 0, software triggered, one block: sixteen words from a table
/// @ in flash to 0x20001000, then TCMPL polled and 0x600d at 0x20001100.
///         .syntax unified
///         .thumb
///         .equ DMAC, 0x4100a000
/// reset:
///         ldr     r0, =0x20000000         @ the descriptor section
///         ldr     r1, =0x20000100         @ the write-back section
///         ldr     r2, =0x00100e09         @ BTCNT 16 | DSTINC SRCINC, words, BLOCKACT INT, VALID
///         str     r2, [r0, #0]
///         ldr     r2, =table_end
///         str     r2, [r0, #4]            @ SRCADDR: the end of the source
///         ldr     r2, =0x20001040
///         str     r2, [r0, #8]            @ DSTADDR: the end of the destination
///         movs    r2, #0
///         str     r2, [r0, #12]           @ DESCADDR: the last block
///         ldr     r3, =DMAC
///         str     r0, [r3, #0x34]         @ BASEADDR
///         str     r1, [r3, #0x38]         @ WRBADDR
///         movs    r2, #2
///         strh    r2, [r3, #0x00]         @ CTRL: DMAENABLE
///         str     r2, [r3, #0x40]         @ CHCTRLA0: ENABLE, software trigger, block
///         movs    r2, #1
///         str     r2, [r3, #0x10]         @ SWTRIGCTRL: channel 0
/// 1:      ldrb    r2, [r3, #0x4e]         @ CHINTFLAG0
///         tst     r2, #2
///         beq     1b                      @ until TCMPL
///         ldr     r4, =0x20001100
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
///         .ltorg
///         .align  2
/// table:
///         .word   0x03020100, 0x07060504, 0x0b0a0908, 0x0f0e0d0c
///         .word   0x13121110, 0x17161514, 0x1b1a1918, 0x1f1e1d1c
///         .word   0x23222120, 0x27262524, 0x2b2a2928, 0x2f2e2d2c
///         .word   0x33323130, 0x37363534, 0x3b3a3938, 0x3f3e3d3c
/// table_end:
/// ```
const DMAC: [u8; 148] = [
    0x4f, 0xf0, 0x00, 0x50, 0x0d, 0x49, 0x0e, 0x4a, 0x02, 0x60, 0x0e, 0x4a, 0x42, 0x60, 0x0e, 0x4a,
    0x82, 0x60, 0x00, 0x22, 0xc2, 0x60, 0x0d, 0x4b, 0x58, 0x63, 0x99, 0x63, 0x02, 0x22, 0x1a, 0x80,
    0x1a, 0x64, 0x01, 0x22, 0x1a, 0x61, 0x93, 0xf8, 0x4e, 0x20, 0x12, 0xf0, 0x02, 0x0f, 0xfa, 0xd0,
    0x07, 0x4c, 0x46, 0xf2, 0x0d, 0x05, 0x25, 0x60, 0xfe, 0xe7, 0x00, 0x00, 0x00, 0x01, 0x00, 0x20,
    0x09, 0x0e, 0x10, 0x00, 0x94, 0x04, 0x00, 0x00, 0x40, 0x10, 0x00, 0x20, 0x00, 0xa0, 0x00, 0x41,
    0x00, 0x11, 0x00, 0x20, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b,
    0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b,
    0x1c, 0x1d, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x2b,
    0x2c, 0x2d, 0x2e, 0x2f, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x3b,
    0x3c, 0x3d, 0x3e, 0x3f,
];

/// ```text
/// @ The start of a USB device stack: endpoint 0's descriptors at 0x20002000,
/// @ attach, wait for the host's reset, then answer GET_DESCRIPTOR(device)
/// @ with 18 bytes. The setup packet is copied to 0x20001000 and 0x600d is
/// @ left at 0x20001008 once the data stage has gone.
///         .syntax unified
///         .thumb
///         .equ USB, 0x41000000
/// reset:
///         ldr     r0, =0x20002000         @ the endpoint descriptors
///         ldr     r1, =0x20002100
///         str     r1, [r0, #0]            @ EP0 bank 0 (OUT) ADDR
///         mov     r1, #0x30000000         @ PCKSIZE: 64-byte packets
///         str     r1, [r0, #4]
///         ldr     r1, =0x20002200
///         str     r1, [r0, #16]           @ EP0 bank 1 (IN) ADDR
///         mov     r1, #0x30000000
///         str     r1, [r0, #20]
///         ldr     r3, =USB
///         str     r0, [r3, #0x24]         @ DESCADD
///         movs    r1, #2
///         strb    r1, [r3, #0x00]         @ CTRLA: ENABLE, device mode
///         movs    r1, #0x11
///         strb    r1, [r3, #0x100]        @ EPCFG0: control, both banks
///         movs    r1, #0
///         strh    r1, [r3, #0x08]         @ CTRLB: attach
/// wait_reset:
///         ldrh    r1, [r3, #0x1c]         @ INTFLAG
///         tst     r1, #8
///         beq     wait_reset              @ until EORST
///         movs    r1, #8
///         strh    r1, [r3, #0x1c]
///         movs    r1, #0x11
///         strb    r1, [r3, #0x100]        @ EPCFG0 again, as a stack does
/// wait_setup:
///         ldrb    r1, [r3, #0x107]        @ EPINTFLAG0
///         tst     r1, #0x10
///         beq     wait_setup              @ until RXSTP
///         ldr     r4, =0x20002100
///         ldr     r5, =0x20001000
///         ldr     r1, [r4, #0]
///         str     r1, [r5, #0]            @ the setup packet, for the test
///         ldr     r1, [r4, #4]
///         str     r1, [r5, #4]
///         ldr     r6, =device
///         ldr     r7, =0x20002200
///         movs    r2, #0
/// 1:      ldrb    r1, [r6, r2]
///         strb    r1, [r7, r2]
///         adds    r2, #1
///         cmp     r2, #18
///         bne     1b
///         ldr     r1, =0x30000012         @ 64-byte packets, BYTE_COUNT 18
///         str     r1, [r0, #20]
///         movs    r1, #0x10
///         strb    r1, [r3, #0x107]        @ clear RXSTP
///         movs    r1, #0x40
///         strb    r1, [r3, #0x104]        @ EPSTATUSCLR: BK0RDY, for the status stage
///         movs    r1, #0x80
///         strb    r1, [r3, #0x105]        @ EPSTATUSSET: BK1RDY, the data is ready
/// wait_in:
///         ldrb    r1, [r3, #0x107]
///         tst     r1, #2
///         beq     wait_in                 @ until TRCPT1
///         movw    r1, #0x600d
///         str     r1, [r5, #8]
/// done:   b       done
///         .ltorg
/// device:
///         .byte   18, 1, 0x00, 0x02, 0, 0, 0, 64
///         .byte   0xd8, 0x03, 0x2b, 0x24, 0x00, 0x01, 1, 2, 3, 1
/// ```
const USB: [u8; 180] = [
    0x4f, 0xf0, 0x20, 0x20, 0x21, 0x49, 0x01, 0x60, 0x4f, 0xf0, 0x40, 0x51, 0x41, 0x60, 0x20, 0x49,
    0x01, 0x61, 0x4f, 0xf0, 0x40, 0x51, 0x41, 0x61, 0x4f, 0xf0, 0x82, 0x43, 0x58, 0x62, 0x02, 0x21,
    0x19, 0x70, 0x11, 0x21, 0x83, 0xf8, 0x00, 0x11, 0x00, 0x21, 0x19, 0x81, 0x99, 0x8b, 0x11, 0xf0,
    0x08, 0x0f, 0xfb, 0xd0, 0x08, 0x21, 0x99, 0x83, 0x11, 0x21, 0x83, 0xf8, 0x00, 0x11, 0x93, 0xf8,
    0x07, 0x11, 0x11, 0xf0, 0x10, 0x0f, 0xfa, 0xd0, 0x10, 0x4c, 0x12, 0x4d, 0x21, 0x68, 0x29, 0x60,
    0x61, 0x68, 0x69, 0x60, 0x10, 0x4e, 0x0e, 0x4f, 0x00, 0x22, 0xb1, 0x5c, 0xb9, 0x54, 0x01, 0x32,
    0x12, 0x2a, 0xfa, 0xd1, 0x0d, 0x49, 0x41, 0x61, 0x10, 0x21, 0x83, 0xf8, 0x07, 0x11, 0x40, 0x21,
    0x83, 0xf8, 0x04, 0x11, 0x80, 0x21, 0x83, 0xf8, 0x05, 0x11, 0x93, 0xf8, 0x07, 0x11, 0x11, 0xf0,
    0x02, 0x0f, 0xfa, 0xd0, 0x46, 0xf2, 0x0d, 0x01, 0xa9, 0x60, 0xfe, 0xe7, 0x00, 0x21, 0x00, 0x20,
    0x00, 0x22, 0x00, 0x20, 0x00, 0x10, 0x00, 0x20, 0xa0, 0x04, 0x00, 0x00, 0x12, 0x00, 0x00, 0x30,
    0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0xd8, 0x03, 0x2b, 0x24, 0x00, 0x01, 0x01, 0x02,
    0x03, 0x01, 0x00, 0xbf,
];

/// ```text
/// @ AES-128 ECB through the DMAC: channel 0 on AES_DMAC_ID_WR (81) feeds two
/// @ FIPS-197 C.1 blocks to INDATA four words a burst, channel 1 on
/// @ AES_DMAC_ID_RD (82) takes each result to 0x20001000; TCMPL on channel 1
/// @ polled, then 0x600d at 0x20001100.
///         .syntax unified
///         .thumb
///         .equ DMAC, 0x4100a000
///         .equ AES,  0x42002400
/// reset:
///         ldr     r0, =0x20000000         @ the descriptor section
///         ldr     r1, =0x20000100         @ the write-back section
///         ldr     r2, =0x00080609         @ BTCNT 8 | SRCINC, words, BLOCKACT INT, VALID
///         str     r2, [r0, #0]
///         ldr     r2, =plain_end
///         str     r2, [r0, #4]            @ SRCADDR: the end of the plaintext
///         ldr     r2, =AES + 0x38
///         str     r2, [r0, #8]            @ DSTADDR: INDATA
///         movs    r2, #0
///         str     r2, [r0, #12]           @ DESCADDR: the last block
///         ldr     r2, =0x00080a09         @ BTCNT 8 | DSTINC, words, BLOCKACT INT, VALID
///         str     r2, [r0, #16]
///         ldr     r2, =AES + 0x38
///         str     r2, [r0, #20]           @ SRCADDR: INDATA
///         ldr     r2, =0x20001020
///         str     r2, [r0, #24]           @ DSTADDR: the end of the result
///         movs    r2, #0
///         str     r2, [r0, #28]
///         ldr     r3, =DMAC
///         str     r0, [r3, #0x34]         @ BASEADDR
///         str     r1, [r3, #0x38]         @ WRBADDR
///         movs    r2, #2
///         strh    r2, [r3, #0x00]         @ CTRL: DMAENABLE
///         ldr     r2, =0x03205102         @ BURSTLEN 4, TRIGACT burst, TRIGSRC 81, ENABLE
///         str     r2, [r3, #0x40]         @ CHCTRLA0
///         ldr     r2, =0x03205202         @ the same on TRIGSRC 82
///         str     r2, [r3, #0x50]         @ CHCTRLA1
///         ldr     r4, =AES
///         ldr     r2, =0x03020100         @ the key 000102...0f
///         str     r2, [r4, #0x0c]
///         ldr     r2, =0x07060504
///         str     r2, [r4, #0x10]
///         ldr     r2, =0x0b0a0908
///         str     r2, [r4, #0x14]
///         ldr     r2, =0x0f0e0d0c
///         str     r2, [r4, #0x18]
///         movw    r2, #0x0c02             @ STARTMODE auto | CIPHER | ECB | ENABLE
///         str     r2, [r4, #0x00]
/// 1:      ldrb    r2, [r3, #0x5e]         @ CHINTFLAG1
///         tst     r2, #2
///         beq     1b                      @ until TCMPL
///         ldr     r4, =0x20001100
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
///         .ltorg
///         .align  2
/// plain:
///         .word   0x33221100, 0x77665544, 0xbbaa9988, 0xffeeddcc
///         .word   0x33221100, 0x77665544, 0xbbaa9988, 0xffeeddcc
/// plain_end:
/// ```
const AES_DMA: [u8; 192] = [
    0x4f, 0xf0, 0x00, 0x50, 0x17, 0x49, 0x18, 0x4a, 0x02, 0x60, 0x18, 0x4a, 0x42, 0x60, 0x18, 0x4a,
    0x82, 0x60, 0x00, 0x22, 0xc2, 0x60, 0x17, 0x4a, 0x02, 0x61, 0x15, 0x4a, 0x42, 0x61, 0x16, 0x4a,
    0x82, 0x61, 0x00, 0x22, 0xc2, 0x61, 0x15, 0x4b, 0x58, 0x63, 0x99, 0x63, 0x02, 0x22, 0x1a, 0x80,
    0x13, 0x4a, 0x1a, 0x64, 0x13, 0x4a, 0x1a, 0x65, 0x13, 0x4c, 0x14, 0x4a, 0xe2, 0x60, 0x14, 0x4a,
    0x22, 0x61, 0x14, 0x4a, 0x62, 0x61, 0x14, 0x4a, 0xa2, 0x61, 0x40, 0xf6, 0x02, 0x42, 0x22, 0x60,
    0x93, 0xf8, 0x5e, 0x20, 0x12, 0xf0, 0x02, 0x0f, 0xfa, 0xd0, 0x10, 0x4c, 0x46, 0xf2, 0x0d, 0x05,
    0x25, 0x60, 0xfe, 0xe7, 0x00, 0x01, 0x00, 0x20, 0x09, 0x06, 0x08, 0x00, 0xc0, 0x04, 0x00, 0x00,
    0x38, 0x24, 0x00, 0x42, 0x09, 0x0a, 0x08, 0x00, 0x20, 0x10, 0x00, 0x20, 0x00, 0xa0, 0x00, 0x41,
    0x02, 0x51, 0x20, 0x03, 0x02, 0x52, 0x20, 0x03, 0x00, 0x24, 0x00, 0x42, 0x00, 0x01, 0x02, 0x03,
    0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x00, 0x11, 0x00, 0x20,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff,
];

/// ```text
/// @ PUKCL through the stub ROM: SelfTest, then ZpEccMulFast 5G on P-256.
/// @ The parameter block is at 0x20001000; the operands go into the Crypto
/// @ RAM from a table: P at +0x000, a at +0x024, G (X, Y, Z) at +0x048,
/// @ K at +0x0B4, the Cns area at +0x100 and the workspace at +0x200.
/// @ The two statuses are stored at 0x20001100 and 0x20001104.
///         .syntax unified
///         .thumb
///         .equ CRAM,  0x02011000
///         .equ BLOCK, 0x20001000
/// reset:
///         ldr     r4, =BLOCK
///         movs    r1, #0x5b               @ SelfTest
///         str     r1, [r4, #0]
///         ldr     r1, =0xc001
///         str     r1, [r4, #8]
///         mov     r0, r4
///         ldr     r3, =0x02000055         @ the SelfTest slot, Thumb
///         blx     r3
///         ldrh    r1, [r4, #8]
///         ldr     r5, =0x20001100
///         str     r1, [r5, #0]
///         ldr     r0, =table              @ the table into the Crypto RAM
///         ldr     r1, =CRAM
///         movs    r2, #(table_end - table) / 4
/// 1:      ldr     r3, [r0], #4
///         str     r3, [r1], #4
///         subs    r2, #1
///         bne     1b
///         movs    r1, #0x65               @ ZpEccMulFast
///         str     r1, [r4, #0]
///         ldr     r1, =0xc001
///         str     r1, [r4, #8]
///         ldr     r1, =0x10001048         @ nu1PointBase 0x1048, nu1ModBase 0x1000
///         str     r1, [r4, #16]
///         ldr     r1, =0x10b41100         @ nu1CnsBase 0x1100, nu1KBase 0x10b4
///         str     r1, [r4, #20]
///         ldr     r1, =0x12001024         @ nu1ABase 0x1024, nu1Workspace 0x1200
///         str     r1, [r4, #24]
///         ldr     r1, =0x00200020         @ u2ModLength 32, u2KLength 32
///         str     r1, [r4, #28]
///         mov     r0, r4
///         ldr     r3, =0x02000041         @ the ZpEccMulFast slot
///         blx     r3
///         ldrh    r1, [r4, #8]
///         str     r1, [r5, #4]
/// done:   b       done
///         .ltorg
///         .align  2
/// table:
///         .word   0xffffffff, 0xffffffff, 0xffffffff, 0x00000000
///         .word   0x00000000, 0x00000000, 0x00000001, 0xffffffff
///         .word   0x00000000, 0xfffffffc, 0xffffffff, 0xffffffff
///         .word   0x00000000, 0x00000000, 0x00000000, 0x00000001
///         .word   0xffffffff, 0x00000000, 0xd898c296, 0xf4a13945
///         .word   0x2deb33a0, 0x77037d81, 0x63a440f2, 0xf8bce6e5
///         .word   0xe12c4247, 0x6b17d1f2, 0x00000000, 0x37bf51f5
///         .word   0xcbb64068, 0x6b315ece, 0x2bce3357, 0x7c0f9e16
///         .word   0x8ee7eb4a, 0xfe1a7f9b, 0x4fe342e2, 0x00000000
///         .word   0x00000001, 0x00000000, 0x00000000, 0x00000000
///         .word   0x00000000, 0x00000000, 0x00000000, 0x00000000
///         .word   0x00000000, 0x00000005, 0x00000000, 0x00000000
///         .word   0x00000000, 0x00000000, 0x00000000, 0x00000000
///         .word   0x00000000, 0x00000000
/// table_end:
/// ```
const PUKCC_CALLS: [u8; 336] = [
    0x14, 0x4c, 0x5b, 0x21, 0x21, 0x60, 0x4c, 0xf2, 0x01, 0x01, 0xa1, 0x60, 0x20, 0x46, 0x12, 0x4b,
    0x98, 0x47, 0x21, 0x89, 0x11, 0x4d, 0x29, 0x60, 0x11, 0x48, 0x12, 0x49, 0x5f, 0xf0, 0x36, 0x02,
    0x50, 0xf8, 0x04, 0x3b, 0x41, 0xf8, 0x04, 0x3b, 0x01, 0x3a, 0xf9, 0xd1, 0x65, 0x21, 0x21, 0x60,
    0x4c, 0xf2, 0x01, 0x01, 0xa1, 0x60, 0x0c, 0x49, 0x21, 0x61, 0x0c, 0x49, 0x61, 0x61, 0x0c, 0x49,
    0xa1, 0x61, 0x4f, 0xf0, 0x20, 0x11, 0xe1, 0x61, 0x20, 0x46, 0x0a, 0x4b, 0x98, 0x47, 0x21, 0x89,
    0x69, 0x60, 0xfe, 0xe7, 0x00, 0x10, 0x00, 0x20, 0x55, 0x00, 0x00, 0x02, 0x00, 0x11, 0x00, 0x20,
    0x78, 0x04, 0x00, 0x00, 0x00, 0x10, 0x01, 0x02, 0x48, 0x10, 0x00, 0x10, 0x00, 0x11, 0xb4, 0x10,
    0x24, 0x10, 0x00, 0x12, 0x41, 0x00, 0x00, 0x02, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0xfc, 0xff, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00,
    0x96, 0xc2, 0x98, 0xd8, 0x45, 0x39, 0xa1, 0xf4, 0xa0, 0x33, 0xeb, 0x2d, 0x81, 0x7d, 0x03, 0x77,
    0xf2, 0x40, 0xa4, 0x63, 0xe5, 0xe6, 0xbc, 0xf8, 0x47, 0x42, 0x2c, 0xe1, 0xf2, 0xd1, 0x17, 0x6b,
    0x00, 0x00, 0x00, 0x00, 0xf5, 0x51, 0xbf, 0x37, 0x68, 0x40, 0xb6, 0xcb, 0xce, 0x5e, 0x31, 0x6b,
    0x57, 0x33, 0xce, 0x2b, 0x16, 0x9e, 0x0f, 0x7c, 0x4a, 0xeb, 0xe7, 0x8e, 0x9b, 0x7f, 0x1a, 0xfe,
    0xe2, 0x42, 0xe3, 0x4f, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];

/// A flash image: the vector table — the stack, the reset vector at
/// `ENTRY`, and each `(irq, handler)` — then `program` at `ENTRY`.
fn image(program: &[u8], handlers: &[(usize, u32)]) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    for &(irq, handler) in handlers {
        let at = 4 * (16 + irq);
        image[at..at + 4].copy_from_slice(&(handler | 1).to_le_bytes());
    }
    image[ENTRY..].copy_from_slice(program);
    image
}

/// The core's execution engine for this run: the board's default, the
/// interpreter, unless `RSEMU_V7M_ENGINE` names another — which is how every
/// test in this file is run again under `engine = "jit"` and `"jit-host"`.
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

fn boot_seeded(firmware: Vec<u8>, seed: Option<u64>) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    if let Some(seed) = seed {
        options
            .resolve
            .params
            .push((String::from("seed"), seed.to_string()));
    }
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("samd51j20a does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "console").expect("SERCOM0 opened it");
    (machine, port)
}

fn boot(firmware: Vec<u8>) -> (Machine, Arc<CharPort>) {
    boot_seeded(firmware, None)
}

/// Run for `us` microseconds of virtual time. A run stops on the
/// scheduler's round boundaries, so up to one round of what was asked may
/// still be pending when this returns; the tests allow for it.
fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1000))
        .expect("it runs");
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("something answers")
}

/// PA15's level as `OUT` holds it.
fn pa15(m: &Machine) -> bool {
    peek(m, 0x4100_8010) >> 15 & 1 == 1
}

/// The rate of the clock object `name`, in hertz.
fn rate(m: &Machine, name: &str) -> (u64, u64) {
    let domain = m
        .device(name)
        .and_then(|d| d.domain())
        .unwrap_or_else(|| panic!("{name} has a domain"));
    let r = m.clocks().domain_frequency(domain).expect("a rate");
    (r.num(), r.den())
}

#[test]
fn the_clocks_switch_to_the_dpll_and_a_tc_interrupt_blinks_a_pin() {
    let (mut m, _port) = boot(image(&BLINK, &[(107, BLINK_TC0)]));
    assert_eq!(
        rate(&m, "cpuclk"),
        (48_000_000, 1),
        "out of reset: the DFLL"
    );
    run_us(&mut m, 1500);
    assert_eq!(rate(&m, "cpuclk"), (32_768 * 3662, 1), "CLK_CPU on DPLL0");
    assert_eq!(
        rate(&m, "gclk_tc01"),
        (1_000_000, 1),
        "generator 1: DFLL / 48"
    );
    let first = peek(&m, 0x2000_1000);
    let mut level = pa15(&m);
    for ms in 1..=8 {
        run_us(&mut m, 1000);
        assert_eq!(
            peek(&m, 0x2000_1000),
            first + ms,
            "one overflow a millisecond"
        );
        assert_ne!(pa15(&m), level, "and a toggle with each");
        level = pa15(&m);
    }
    assert_eq!(peek(&m, 0x4000_381c) & 0xffff, 999, "TC0 CC0");
}

#[test]
fn sercom0_echoes_as_a_usart() {
    let (mut m, port) = boot(image(&ECHO, &[]));
    run_us(&mut m, 200);
    assert!(port.drain().is_empty());
    port.feed(b"BitBox");
    // Six characters each way at 115200 baud: about a millisecond.
    run_us(&mut m, 5_000);
    assert_eq!(port.drain(), b"BitBox");
}

#[test]
fn nvmctrl_programs_a_page_reads_it_back_and_erases_it() {
    let (mut m, _port) = boot(image(&NVM, &[]));
    run_us(&mut m, 2_000);
    assert_eq!(peek(&m, 0x2000_1010), 0x600d, "the program ran to the end");
    assert_eq!(peek(&m, 0x2000_1000), 0x1234_5678, "the first word");
    assert_eq!(peek(&m, 0x2000_1004), 0x1234_5678 + 127, "the last word");
    assert_eq!(peek(&m, 0x2000_1008) & 0x0f, 1, "INTFLAG: DONE, no error");
    assert_eq!(peek(&m, 0x2000_100c), 0xffff_ffff, "erased");
    assert_eq!(peek(&m, 0x8000), 0xffff_ffff);
}

#[test]
fn the_trng_gives_the_seeds_words() {
    let words = |seed: u64| {
        let (mut m, _port) = boot_seeded(image(&TRNG, &[]), Some(seed));
        run_us(&mut m, 2_000);
        (0..4)
            .map(|i| peek(&m, 0x2000_1000 + 4 * i))
            .collect::<Vec<_>>()
    };
    let a = words(1);
    assert_eq!(a, words(1), "the same seed, the same words");
    assert_ne!(a, words(2));
    assert!(a.windows(2).all(|w| w[0] != w[1]));
}

#[test]
fn a_snapshot_mid_blink_restores_to_the_same_state() {
    let firmware = image(&BLINK, &[(107, BLINK_TC0)]);
    let (mut a, _) = boot(firmware.clone());
    run_us(&mut a, 2_500);
    let snapshot = a.save().expect("a snapshot");
    let hash = a.state_hash().expect("a hash");
    let (mut b, _) = boot(firmware);
    b.load(&snapshot).expect("it restores");
    assert_eq!(b.state_hash().expect("a hash"), hash);
    run_us(&mut a, 3_000);
    run_us(&mut b, 3_000);
    assert_eq!(
        b.state_hash().unwrap(),
        a.state_hash().unwrap(),
        "and runs on alike"
    );
    assert_eq!(pa15(&a), pa15(&b));
}

#[test]
fn a_dmac_channel_copies_flash_to_sram() {
    let (mut m, _port) = boot(image(&DMAC, &[]));
    run_us(&mut m, 2_000);
    assert_eq!(peek(&m, 0x2000_1100), 0x600d, "TCMPL came");
    for i in 0..16u64 {
        let b = 4 * i as u32;
        let expect = u32::from_le_bytes([b as u8, b as u8 + 1, b as u8 + 2, b as u8 + 3]);
        assert_eq!(peek(&m, 0x2000_1000 + 4 * i), u64::from(expect), "word {i}");
    }
    assert_eq!(peek(&m, 0x2000_1040), 0, "and nothing past the block");
    assert_eq!(peek(&m, 0x4100_a040) & 2, 0, "the channel disabled itself");
}

/// The device's answer to GET_DESCRIPTOR(device), as `usb.S` holds it.
const DEVICE_DESCRIPTOR: [u8; 18] = [
    18, 1, 0x00, 0x02, 0, 0, 0, 64, 0xd8, 0x03, 0x2b, 0x24, 0x00, 0x01, 1, 2, 3, 1,
];

#[test]
fn the_usb_device_is_reset_and_enumeration_starts() {
    use rsemu::bus::usb::{ControlTransfer, DeviceAddress, buses, host};

    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", image(&USB, &[]));
    let bus = buses::open(&options.realize.hosts, "usb", 1).expect("a USB bus");
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("samd51j20a does not realize: {e}"));

    assert!(!bus.connected(0), "detached out of reset");
    run_us(&mut m, 2_000);
    assert!(bus.connected(0), "the firmware attached");
    bus.reset_port(0);
    bus.set_enabled(0, true);
    run_us(&mut m, 2_000);

    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    for _ in 0..50 {
        if xfer.step(&bus, DeviceAddress::DEFAULT, 64).is_finished() {
            break;
        }
        run_us(&mut m, 1_000);
    }
    assert_eq!(xfer.failure(), None, "the control transfer completed");
    assert_eq!(xfer.data(), DEVICE_DESCRIPTOR, "the firmware's descriptor");
    assert_eq!(
        peek(&m, 0x2000_1000) | peek(&m, 0x2000_1004) << 32,
        u64::from_le_bytes([0x80, 6, 0, 1, 0, 0, 18, 0]),
        "the firmware saw the setup packet"
    );
    run_us(&mut m, 2_000);
    assert_eq!(peek(&m, 0x2000_1008), 0x600d, "and TRCPT1");
}

#[test]
fn the_dmac_feeds_the_aes_and_takes_its_results() {
    let (mut m, _port) = boot(image(&AES_DMA, &[]));
    run_us(&mut m, 2_000);
    assert_eq!(
        peek(&m, 0x2000_1100),
        0x600d,
        "TCMPL came on the read channel"
    );
    // FIPS-197 C.1: 69c4e0d86a7b0430d8cdb78070b4c55a, twice.
    let expect = [0xd8e0_c469, 0x3004_7b6a, 0x80b7_cdd8, 0x5ac5_b470];
    for i in 0..8u64 {
        assert_eq!(
            peek(&m, 0x2000_1000 + 4 * i),
            expect[i as usize % 4],
            "word {i}"
        );
    }
}

#[test]
fn the_pukcl_answers_through_the_stub_rom() {
    let (mut m, _port) = boot(image(&PUKCC_CALLS, &[]));
    run_us(&mut m, 2_000);
    assert_eq!(peek(&m, 0x2000_1100), 0, "SelfTest: PUKCL_OK");
    assert_eq!(peek(&m, 0x2000_1104), 0, "ZpEccMulFast: PUKCL_OK");
    // 5G on P-256, X then Y, little-endian in the Crypto RAM.
    let five_x: [u32; 8] = [
        0xc3d0_33ed,
        0x2155_4a0d,
        0x1f5b_e524,
        0xef8c_82fd,
        0x0866_8fdf,
        0xd784_c856,
        0x5151_40d2,
        0x5159_0b7a,
    ];
    let five_y: [u32; 8] = [
        0xfda1_6da4,
        0xd1d0_bb44,
        0xd4d8_0888,
        0x0d01_2f00,
        0xbf8a_7926,
        0x8ae1_bf36,
        0x904a_727d,
        0xe0c1_7da8,
    ];
    for i in 0..8u64 {
        assert_eq!(
            peek(&m, 0x0201_1048 + 4 * i),
            u64::from(five_x[i as usize]),
            "X word {i}"
        );
        assert_eq!(
            peek(&m, 0x0201_106c + 4 * i),
            u64::from(five_y[i as usize]),
            "Y word {i}"
        );
    }
}
