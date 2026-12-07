//! The `samd51j20a` board's storage controllers, end to end, with no corpus.
//!
//! * The QSPI in serial memory mode reads a W25Q's JEDEC ID through its
//!   memory window, programs a word, polls the status register, and reads the
//!   window as memory with a fast-read frame.
//! * SDHC0 brings a card up and reads its first block into SRAM by ADMA2.
//!
//! The programs are assembled by GNU as for `-mcpu=cortex-m4` from the
//! source written out beside the bytes, and linked at 0x400; `image` puts the
//! vector table in front of them.

#![cfg(feature = "machine-samd51j20a")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::machine::{BuildOptions, Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the programs are linked.
const ENTRY: usize = 0x400;

/// ```text
/// @ The QSPI in serial memory mode, on a W25Q at chip select 0: 9Fh read
/// @ through the window (TFRTYPE READ), 06h sent by the INSTRFRAME write, 02h
/// @ programming a word at 0x200 (WRITEMEMORY), 05h polled until BUSY clears,
/// @ then 0Bh with eight dummy cycles reading the window as memory (READMEMORY).
/// @ The results go to 0x20001000: the JEDEC ID's three bytes, sixteen bytes
/// @ from 0x100, the word at 0x200, and 0x600d.
///         .syntax unified
///         .thumb
///         .equ QSPI, 0x42003400
///         .equ MEM,  0x04000000
///         .equ OUT,  0x20001000
/// reset:
///         ldr     r0, =QSPI
///         movs    r1, #1                  @ MODE = MEMORY
///         str     r1, [r0, #0x04]         @ CTRLB
///         movs    r1, #2
///         str     r1, [r0, #0x00]         @ CTRLA: ENABLE
///         ldr     r4, =OUT
///         ldr     r5, =MEM
///         movs    r1, #0x9f
///         str     r1, [r0, #0x34]         @ INSTRCTRL
///         movs    r1, #0x90               @ INSTREN | DATAEN, TFRTYPE READ
///         str     r1, [r0, #0x38]         @ INSTRFRAME
///         ldr     r1, [r0, #0x38]         @ read back to synchronise
///         ldrb    r1, [r5]
///         strb    r1, [r4]
///         ldrb    r1, [r5]
///         strb    r1, [r4, #1]
///         ldrb    r1, [r5]
///         strb    r1, [r4, #2]
///         bl      lastxfer
///         movs    r1, #0x06               @ WREN
///         str     r1, [r0, #0x34]
///         movs    r1, #0x10               @ INSTREN alone: sent now
///         str     r1, [r0, #0x38]
///         bl      instrend
///         movs    r1, #0x02               @ page program
///         str     r1, [r0, #0x34]
///         movw    r1, #0x30b0             @ INSTREN|ADDREN|DATAEN, WRITEMEMORY
///         str     r1, [r0, #0x38]
///         ldr     r1, [r0, #0x38]
///         ldr     r2, =0xcafef00d
///         str     r2, [r5, #0x200]
///         bl      lastxfer
/// 1:      movs    r1, #0x05               @ read status register 1
///         str     r1, [r0, #0x34]
///         movs    r1, #0x90
///         str     r1, [r0, #0x38]
///         ldr     r1, [r0, #0x38]
///         ldrb    r3, [r5]
///         bl      lastxfer
///         lsls    r3, r3, #31             @ BUSY
///         bne     1b
///         movs    r1, #0x0b               @ fast read
///         str     r1, [r0, #0x34]
///         ldr     r1, =0x000810b0         @ INSTREN|ADDREN|DATAEN, READMEMORY, 8 dummy
///         str     r1, [r0, #0x38]
///         ldr     r1, [r0, #0x38]
///         ldr     r1, [r5, #0x100]
///         str     r1, [r4, #4]
///         ldr     r1, [r5, #0x104]
///         str     r1, [r4, #8]
///         ldr     r1, [r5, #0x108]
///         str     r1, [r4, #12]
///         ldr     r1, [r5, #0x10c]
///         str     r1, [r4, #16]
///         ldr     r1, [r5, #0x200]        @ not sequential: a frame of its own
///         str     r1, [r4, #20]
///         bl      lastxfer
///         movw    r1, #0x600d
///         str     r1, [r4, #24]
/// 2:      b       2b
///
/// @ End the frame, then wait for INSTREND and clear it and CSRISE.
/// lastxfer:
///         ldr     r1, =0x01000002         @ ENABLE | LASTXFER
///         str     r1, [r0, #0x00]
/// instrend:
///         ldr     r1, [r0, #0x1c]         @ INTFLAG
///         lsls    r1, r1, #21             @ INSTREND (bit 10) to the sign
///         bpl     instrend
///         mov     r1, #0x500
///         str     r1, [r0, #0x1c]
///         bx      lr
/// ```
#[cfg(feature = "dev-flash-spinor")]
const QSPI: [u8; 188] = [
    0x29, 0x48, 0x01, 0x21, 0x41, 0x60, 0x02, 0x21, 0x01, 0x60, 0x28, 0x4c, 0x4f, 0xf0, 0x80, 0x65,
    0x9f, 0x21, 0x41, 0x63, 0x90, 0x21, 0x81, 0x63, 0x81, 0x6b, 0x29, 0x78, 0x21, 0x70, 0x29, 0x78,
    0x61, 0x70, 0x29, 0x78, 0xa1, 0x70, 0x00, 0xf0, 0x35, 0xf8, 0x06, 0x21, 0x41, 0x63, 0x10, 0x21,
    0x81, 0x63, 0x00, 0xf0, 0x31, 0xf8, 0x02, 0x21, 0x41, 0x63, 0x43, 0xf2, 0xb0, 0x01, 0x81, 0x63,
    0x81, 0x6b, 0x1b, 0x4a, 0xc5, 0xf8, 0x00, 0x22, 0x00, 0xf0, 0x24, 0xf8, 0x05, 0x21, 0x41, 0x63,
    0x90, 0x21, 0x81, 0x63, 0x81, 0x6b, 0x2b, 0x78, 0x00, 0xf0, 0x1c, 0xf8, 0xdb, 0x07, 0xf5, 0xd1,
    0x0b, 0x21, 0x41, 0x63, 0x13, 0x49, 0x81, 0x63, 0x81, 0x6b, 0xd5, 0xf8, 0x00, 0x11, 0x61, 0x60,
    0xd5, 0xf8, 0x04, 0x11, 0xa1, 0x60, 0xd5, 0xf8, 0x08, 0x11, 0xe1, 0x60, 0xd5, 0xf8, 0x0c, 0x11,
    0x21, 0x61, 0xd5, 0xf8, 0x00, 0x12, 0x61, 0x61, 0x00, 0xf0, 0x04, 0xf8, 0x46, 0xf2, 0x0d, 0x01,
    0xa1, 0x61, 0xfe, 0xe7, 0x08, 0x49, 0x01, 0x60, 0xc1, 0x69, 0x49, 0x05, 0xfc, 0xd5, 0x4f, 0xf4,
    0xa0, 0x61, 0xc1, 0x61, 0x70, 0x47, 0x00, 0x00, 0x00, 0x34, 0x00, 0x42, 0x00, 0x10, 0x00, 0x20,
    0x0d, 0xf0, 0xfe, 0xca, 0xb0, 0x10, 0x08, 0x00, 0x02, 0x00, 0x00, 0x01,
];
/// ```text
/// @ SDHC0 bringing a card up (CMD0, CMD8, ACMD41 until ready, CMD2, CMD3,
/// @ CMD7) and reading block 0 into SRAM at 0x20002000 by ADMA2, through one
/// @ descriptor line (Valid | End | Tran, 512 bytes) at 0x20001100. The results
/// @ go to 0x20001000: EISTR after the transfer, and 0x600d.
///         .syntax unified
///         .thumb
///         .equ SDHC, 0x45000000
///         .equ BUF,  0x20002000
///         .equ DESC, 0x20001100
///         .equ OUT,  0x20001000
/// reset:
///         ldr     r0, =SDHC
///         movs    r1, #1
///         strb    r1, [r0, #0x2f]         @ SRR: SWRSTALL
///         movs    r1, #0x0f
///         strb    r1, [r0, #0x29]         @ PCR: 3.3 V, bus power on
///         movs    r1, #0x01
///         strh    r1, [r0, #0x2c]         @ CCR: INTCLKEN
/// 1:      ldrh    r1, [r0, #0x2c]
///         lsls    r1, r1, #30             @ INTCLKS
///         bpl     1b
///         movs    r1, #0x05
///         strh    r1, [r0, #0x2c]         @ and SDCLKEN
///         movw    r1, #0xffff
///         strh    r1, [r0, #0x34]         @ NISTER
///         strh    r1, [r0, #0x36]         @ EISTER
///         movs    r2, #0
///         movs    r3, #0                  @ CMD0, no response
///         bl      cmd
///         movw    r2, #0x1aa
///         movw    r3, #0x081a             @ CMD8, R7: index and CRC checked
///         bl      cmd
/// 2:      movs    r2, #0
///         movw    r3, #0x371a             @ CMD55
///         bl      cmd
///         ldr     r2, =0x40300000         @ HCS, 3.2-3.4 V
///         movw    r3, #0x2902             @ ACMD41, R3: nothing to check
///         bl      cmd
///         ldr     r1, [r0, #0x10]         @ RR0: the OCR
///         cmp     r1, #0
///         bge     2b                      @ until power-up is done (bit 31)
///         movs    r2, #0
///         movw    r3, #0x0209             @ CMD2, R2
///         bl      cmd
///         movs    r2, #0
///         movw    r3, #0x031a             @ CMD3, R6
///         bl      cmd
///         ldr     r2, [r0, #0x10]
///         lsrs    r2, r2, #16
///         lsls    r2, r2, #16             @ the RCA
///         movw    r3, #0x071b             @ CMD7, R1b
///         bl      cmd
///         ldr     r4, =DESC
///         ldr     r1, =0x02000023         @ 512 bytes, Tran | End | Valid
///         str     r1, [r4]
///         ldr     r1, =BUF
///         str     r1, [r4, #4]
///         str     r4, [r0, #0x58]         @ ASAR
///         movs    r1, #0x10               @ HC1R: DMASEL = ADMA2
///         strb    r1, [r0, #0x28]
///         mov     r1, #512
///         strh    r1, [r0, #0x04]         @ BSR
///         movs    r1, #0x11               @ TMR: DMAEN | DTDSEL (read)
///         strh    r1, [r0, #0x0c]
///         movw    r1, #0xffff
///         strh    r1, [r0, #0x30]         @ every normal flag clear
///         movs    r2, #0
///         movw    r3, #0x113a             @ CMD17, data present, R1
///         str     r2, [r0, #0x08]
///         strh    r3, [r0, #0x0e]
/// 3:      ldrh    r1, [r0, #0x30]
///         lsls    r1, r1, #30             @ TRFC
///         bpl     3b
///         ldr     r4, =OUT
///         ldrh    r1, [r0, #0x32]         @ EISTR
///         str     r1, [r4]
///         movw    r1, #0x600d
///         str     r1, [r4, #4]
/// 4:      b       4b
///
/// @ Send command r3 (CR) with argument r2; wait for CMDC or ERRINT, clear CMDC.
/// cmd:
///         str     r2, [r0, #0x08]         @ ARG1R
///         strh    r3, [r0, #0x0e]         @ CR: the upper byte issues it
///         movw    r5, #0x8001             @ ERRINT | CMDC
/// 5:      ldrh    r1, [r0, #0x30]
///         tst     r1, r5
///         beq     5b
///         movs    r1, #1
///         strh    r1, [r0, #0x30]
///         bx      lr
/// ```
const SDHC: [u8; 220] = [
    0x4f, 0xf0, 0x8a, 0x40, 0x01, 0x21, 0x80, 0xf8, 0x2f, 0x10, 0x0f, 0x21, 0x80, 0xf8, 0x29, 0x10,
    0x01, 0x21, 0x81, 0x85, 0x81, 0x8d, 0x89, 0x07, 0xfc, 0xd5, 0x05, 0x21, 0x81, 0x85, 0x4f, 0xf6,
    0xff, 0x71, 0x81, 0x86, 0xc1, 0x86, 0x00, 0x22, 0x00, 0x23, 0x00, 0xf0, 0x45, 0xf8, 0x40, 0xf2,
    0xaa, 0x12, 0x40, 0xf6, 0x1a, 0x03, 0x00, 0xf0, 0x3f, 0xf8, 0x00, 0x22, 0x43, 0xf2, 0x1a, 0x73,
    0x00, 0xf0, 0x3a, 0xf8, 0x21, 0x4a, 0x42, 0xf6, 0x02, 0x13, 0x00, 0xf0, 0x35, 0xf8, 0x01, 0x69,
    0x00, 0x29, 0xf2, 0xda, 0x00, 0x22, 0x40, 0xf2, 0x09, 0x23, 0x00, 0xf0, 0x2d, 0xf8, 0x00, 0x22,
    0x40, 0xf2, 0x1a, 0x33, 0x00, 0xf0, 0x28, 0xf8, 0x02, 0x69, 0x12, 0x0c, 0x12, 0x04, 0x40, 0xf2,
    0x1b, 0x73, 0x00, 0xf0, 0x21, 0xf8, 0x16, 0x4c, 0x16, 0x49, 0x21, 0x60, 0x4f, 0xf0, 0x20, 0x21,
    0x61, 0x60, 0x84, 0x65, 0x10, 0x21, 0x80, 0xf8, 0x28, 0x10, 0x4f, 0xf4, 0x00, 0x71, 0x81, 0x80,
    0x11, 0x21, 0x81, 0x81, 0x4f, 0xf6, 0xff, 0x71, 0x01, 0x86, 0x00, 0x22, 0x41, 0xf2, 0x3a, 0x13,
    0x82, 0x60, 0xc3, 0x81, 0x01, 0x8e, 0x89, 0x07, 0xfc, 0xd5, 0x0b, 0x4c, 0x41, 0x8e, 0x21, 0x60,
    0x46, 0xf2, 0x0d, 0x01, 0x61, 0x60, 0xfe, 0xe7, 0x82, 0x60, 0xc3, 0x81, 0x48, 0xf2, 0x01, 0x05,
    0x01, 0x8e, 0x29, 0x42, 0xfc, 0xd0, 0x01, 0x21, 0x01, 0x86, 0x70, 0x47, 0x00, 0x00, 0x30, 0x40,
    0x00, 0x11, 0x00, 0x20, 0x23, 0x00, 0x00, 0x02, 0x00, 0x10, 0x00, 0x20,
];
/// A flash image: the stack and the reset vector, then `program` at `ENTRY`.
fn image(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(program);
    image
}

/// The board's build options with `program` as the firmware, under the
/// engine `RSEMU_V7M_ENGINE` names, if it names one.
fn options(program: &[u8]) -> BuildOptions {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
    options.realize.media.insert("firmware", image(program));
    options
}

fn build(options: &BuildOptions) -> Machine {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, options)
        .unwrap_or_else(|e| panic!("samd51j20a does not realize: {e}"))
}

fn bytes(m: &Machine, addr: u64, len: usize) -> Vec<u8> {
    let mut b = vec![0u8; len];
    m.space("mem")
        .expect("the memory space")
        .read_bytes(addr, &mut b, MemAttrs::DEBUG)
        .expect("something answers");
    b
}

fn word(m: &Machine, addr: u64) -> u32 {
    let b = bytes(m, addr, 4);
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

#[cfg(feature = "dev-flash-spinor")]
#[test]
fn the_qspi_reads_programs_and_maps_a_serial_flash() {
    use rsemu::bus::spi::{ChipSelect, buses};
    use rsemu::core::props::Props;
    use rsemu::dev::flash::spinor::SpiNor;

    let options = options(&QSPI);
    let nor = SpiNor::new(&Props::new().with("size", 1u64 << 20)).expect("a flash");
    let contents: Vec<u8> = (0..0x200u32).map(|i| (i ^ 0x5a) as u8).collect();
    nor.load_image(0, &contents).expect("the image fits");
    buses::open(&options.realize.hosts, "qspi")
        .expect("the QSPI's bus")
        .attach(ChipSelect(0), nor.slave())
        .expect("chip select 0 is free");
    let mut m = build(&options);
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");

    assert_eq!(word(&m, 0x2000_1018), 0x600d, "the program finished");
    assert_eq!(bytes(&m, 0x2000_1000, 3), nor.jedec_id(), "9Fh");
    assert_eq!(
        bytes(&m, 0x2000_1004, 16),
        contents[0x100..0x110],
        "0Bh through the window"
    );
    assert_eq!(
        word(&m, 0x2000_1014),
        0xcafe_f00d,
        "the word programmed over erased flash reads back"
    );
    let mut programmed = [0u8; 4];
    nor.read_contents(0x200, &mut programmed).expect("in range");
    assert_eq!(
        u32::from_le_bytes(programmed),
        0xcafe_f00d,
        "and is in the array"
    );
    // A debugger reads the window from the array, with no frame.
    assert_eq!(bytes(&m, 0x0400_0100, 4), contents[0x100..0x104]);
}

#[test]
fn sdhc0_reads_a_block_by_adma2() {
    use rsemu::dev::sd::{BusMode, Identity, IdentityText, SdCard, slots};

    let options = options(&SDHC);
    let id = Identity::new(
        1 << 20,
        true,
        false,
        IdentityText {
            manufacturer: 3,
            oem: "RE",
            product: "RSEMU",
            revision: 0x10,
            serial: 7,
            year: 2024,
            month: 1,
        },
    )
    .expect("an identity");
    let card = Arc::new(SdCard::with_identity(id, BusMode::Sd, 1).expect("a card"));
    let block: Vec<u8> = (0..512u32).map(|i| (i * 13 + 5) as u8).collect();
    card.load_image(0, &block).expect("the image fits");
    slots::open(&options.realize.hosts, "sdhc0")
        .expect("the socket")
        .insert(Arc::clone(&card))
        .expect("the socket is empty");
    let mut m = build(&options);
    m.run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");

    assert_eq!(word(&m, 0x2000_1004), 0x600d, "the program finished");
    assert_eq!(word(&m, 0x2000_1000), 0, "no error");
    assert_eq!(bytes(&m, 0x2000_2000, 512), block, "block 0, by DMA");
}

#[test]
fn an_empty_socket_reads_no_card() {
    let mut m = build(&options(&[0xfe, 0xe7]));
    m.run_for(GlobalTime::from_nanos(10_000)).expect("it runs");
    assert_eq!(word(&m, 0x4500_0024) & 1 << 16, 0, "PSR.CARDINS clear");
    assert_eq!(word(&m, 0x4500_00fc) >> 16, 0x1802, "HCVR");
}

/// The door of the board's card socket.
fn socket_door(m: &Machine) -> rsemu::dev::medium::MediaPort {
    rsemu::dev::medium::attached_at(m, "sdcard").expect("the board's card socket")
}

#[test]
fn sdhc0_reads_a_32_mib_card_a_host_pushes_into_the_empty_socket() {
    // The socket starts empty (`sd-size` is 0). A socket has no size of its
    // own, so a 32 MiB image goes in through the door as a 32 MiB card, and
    // the program brings it up and reads block 0 by ADMA2.
    let options = options(&SDHC);
    let mut m = build(&options);
    let door = socket_door(&m);
    assert!(door.bay("card").expect("one bay").medium.is_none(), "empty");
    let mut image = vec![0u8; 32 << 20];
    let block: Vec<u8> = (0..512u32).map(|i| (i * 7 + 3) as u8).collect();
    image[..512].copy_from_slice(&block);
    door.insert("card", rsemu::dev::medium::from_bytes(&image), false)
        .expect("a card of any size goes in");
    let held = door.bay("card").unwrap().medium.expect("a card is in");
    assert_eq!(held.capacity, 32 << 20);

    m.run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");
    assert_eq!(word(&m, 0x2000_1004), 0x600d, "the program finished");
    assert_eq!(word(&m, 0x2000_1000), 0, "no error");
    assert_eq!(bytes(&m, 0x2000_2000, 512), block, "block 0, by DMA");
}

#[test]
fn sd_size_puts_a_blank_card_in_the_socket() {
    let mut options = options(&SDHC);
    options
        .resolve
        .params
        .push((String::from("sd-size"), String::from("32M")));
    let mut m = build(&options);
    let held = socket_door(&m)
        .bay("card")
        .unwrap()
        .medium
        .expect("a card is in");
    assert_eq!(held.capacity, 32 << 20);
    m.run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");
    assert_eq!(word(&m, 0x2000_1004), 0x600d, "the program finished");
    assert_eq!(word(&m, 0x2000_1000), 0, "no error");
    assert_eq!(bytes(&m, 0x2000_2000, 512), vec![0u8; 512], "a blank card");
}
