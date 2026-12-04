//! The `nrf52832` and `nrf52840` boards, end to end, with no corpus.
//!
//! * A TIMER compare toggles a GPIO through the PPI and GPIOTE while the core
//!   sleeps in `WFI`: the pin moves every millisecond and no instruction
//!   touches it.
//! * UARTE0 receives four bytes into RAM by EasyDMA and sends them back the
//!   same way.
//!
//! The programs are assembled by GNU as 2.45 for `-mcpu=cortex-m4`, from the
//! source written out beside the bytes so a reader can check each halfword
//! against its line. Both boot straight from flash: a two-word vector table
//! at zero, the code at 0x100.

#![cfg(all(feature = "machine-nrf52832", feature = "machine-nrf52840"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of the 52832's RAM.
const STACK: u32 = 0x2001_0000;
/// The programs' entry point.
const ENTRY: usize = 0x100;

/// TIMER0 at 1 MHz, `CC[0]` = 1000 with `COMPARE0_CLEAR`; GPIOTE channel 0 a
/// toggle task on P0.17; PPI channel 0 from the compare to the task. Then
/// `WFI` forever.
///
/// ```text
/// 100: 480e       ldr   r0, =0x40006000   @ GPIOTE
/// 102: 490f       ldr   r1, =0x00031103   @ task, P0.17, toggle, OUTINIT low
/// 104: f8c0 1510  str.w r1, [r0, #0x510]  @ CONFIG[0]
/// 108: 480e       ldr   r0, =0x40008000   @ TIMER0
/// 10a: 2104       movs  r1, #4
/// 10c: f8c0 1510  str.w r1, [r0, #0x510]  @ PRESCALER: 1 MHz
/// 110: 2103       movs  r1, #3
/// 112: f8c0 1508  str.w r1, [r0, #0x508]  @ BITMODE: 32 bits
/// 116: f240 31e8  movw  r1, #1000
/// 11a: f8c0 1540  str.w r1, [r0, #0x540]  @ CC[0]
/// 11e: 2101       movs  r1, #1
/// 120: f8c0 1200  str.w r1, [r0, #0x200]  @ SHORTS: COMPARE0_CLEAR
/// 124: 4a08       ldr   r2, =0x4001f000   @ PPI
/// 126: 4b09       ldr   r3, =0x40008140   @ TIMER0 EVENTS_COMPARE[0]
/// 128: f8c2 3510  str.w r3, [r2, #0x510]  @ CH[0].EEP
/// 12c: 4b03       ldr   r3, =0x40006000   @ GPIOTE TASKS_OUT[0]
/// 12e: f8c2 3514  str.w r3, [r2, #0x514]  @ CH[0].TEP
/// 132: f8c2 1504  str.w r1, [r2, #0x504]  @ CHENSET
/// 136: 6001       str   r1, [r0, #0]      @ TIMER0 TASKS_START
/// 138: bf30  idle: wfi
/// 13a: e7fd       b     idle
/// 13c: literal pool
/// ```
const PPI_PROGRAM: [u8; 0x50] = [
    0x0e, 0x48, 0x0f, 0x49, 0xc0, 0xf8, 0x10, 0x15, 0x0e, 0x48, 0x04, 0x21, 0xc0, 0xf8, 0x10, 0x15,
    0x03, 0x21, 0xc0, 0xf8, 0x08, 0x15, 0x40, 0xf2, 0xe8, 0x31, 0xc0, 0xf8, 0x40, 0x15, 0x01, 0x21,
    0xc0, 0xf8, 0x00, 0x12, 0x08, 0x4a, 0x09, 0x4b, 0xc2, 0xf8, 0x10, 0x35, 0x03, 0x4b, 0xc2, 0xf8,
    0x14, 0x35, 0xc2, 0xf8, 0x04, 0x15, 0x01, 0x60, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0x60, 0x00, 0x40,
    0x03, 0x11, 0x03, 0x00, 0x00, 0x80, 0x00, 0x40, 0x00, 0xf0, 0x01, 0x40, 0x40, 0x81, 0x00, 0x40,
];

/// UARTE0 at 115200 baud: receive four bytes into 0x20001000, wait for
/// `ENDRX`, send `RXD.AMOUNT` bytes back from the same buffer, wait for
/// `ENDTX`.
///
/// ```text
/// 100: 480f       ldr   r0, =0x40002000   @ UARTE0
/// 102: 2108       movs  r1, #8
/// 104: f8c0 1500  str.w r1, [r0, #0x500]  @ ENABLE = UARTE
/// 108: 490e       ldr   r1, =0x01d7e000
/// 10a: f8c0 1524  str.w r1, [r0, #0x524]  @ BAUDRATE = 115200
/// 10e: 4c0e       ldr   r4, =0x20001000
/// 110: f8c0 4534  str.w r4, [r0, #0x534]  @ RXD.PTR
/// 114: 2104       movs  r1, #4
/// 116: f8c0 1538  str.w r1, [r0, #0x538]  @ RXD.MAXCNT
/// 11a: 2101       movs  r1, #1
/// 11c: 6001       str   r1, [r0, #0]      @ TASKS_STARTRX
/// 11e: f8d0 2110  ldr.w r2, [r0, #0x110]  @ wait_rx: EVENTS_ENDRX
/// 122: 2a00       cmp   r2, #0
/// 124: d0fb       beq   wait_rx
/// 126: f8c0 4544  str.w r4, [r0, #0x544]  @ TXD.PTR
/// 12a: f8d0 253c  ldr.w r2, [r0, #0x53c]  @ RXD.AMOUNT
/// 12e: f8c0 2548  str.w r2, [r0, #0x548]  @ TXD.MAXCNT
/// 132: 6081       str   r1, [r0, #8]      @ TASKS_STARTTX
/// 134: f8d0 2120  ldr.w r2, [r0, #0x120]  @ wait_tx: EVENTS_ENDTX
/// 138: 2a00       cmp   r2, #0
/// 13a: d0fb       beq   wait_tx
/// 13c: e7fe       b     .
/// 140: literal pool
/// ```
const UARTE_PROGRAM: [u8; 0x4c] = [
    0x0f, 0x48, 0x08, 0x21, 0xc0, 0xf8, 0x00, 0x15, 0x0e, 0x49, 0xc0, 0xf8, 0x24, 0x15, 0x0e, 0x4c,
    0xc0, 0xf8, 0x34, 0x45, 0x04, 0x21, 0xc0, 0xf8, 0x38, 0x15, 0x01, 0x21, 0x01, 0x60, 0xd0, 0xf8,
    0x10, 0x21, 0x00, 0x2a, 0xfb, 0xd0, 0xc0, 0xf8, 0x44, 0x45, 0xd0, 0xf8, 0x3c, 0x25, 0xc0, 0xf8,
    0x48, 0x25, 0x81, 0x60, 0xd0, 0xf8, 0x20, 0x21, 0x00, 0x2a, 0xfb, 0xd0, 0xfe, 0xe7, 0x00, 0x00,
    0x00, 0x20, 0x00, 0x40, 0x00, 0xe0, 0xd7, 0x01, 0x00, 0x10, 0x00, 0x20,
];

/// A flash image: the vector table and `program` at `ENTRY`.
fn image(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0xffu8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(program);
    image
}

fn boot(board: &str, firmware: Vec<u8>) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "console").expect("UARTE0 opened it");
    (machine, port)
}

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

/// P0.17's level as `IN` reads it.
fn pin17(m: &Machine) -> bool {
    peek(m, 0x5000_0510) >> 17 & 1 == 1
}

#[test]
fn a_timer_compare_toggles_a_pin_through_the_ppi_while_the_core_sleeps() {
    for board in ["nrf52832", "nrf52840"] {
        let (mut m, _port) = boot(board, image(&PPI_PROGRAM));
        // Connect P0.17's input buffer so `IN` shows the pin, as a debugger
        // would; the firmware never touches the GPIO port.
        m.space("mem")
            .unwrap()
            .write(0x5000_0700 + 4 * 17, Width::U32, 0, MemAttrs::DEBUG)
            .unwrap();
        run_us(&mut m, 500);
        assert!(!pin17(&m), "{board}: OUTINIT is low");
        let mut levels = Vec::new();
        for _ in 0..8 {
            run_us(&mut m, 1000);
            levels.push(pin17(&m));
        }
        assert_eq!(
            levels,
            [true, false, true, false, true, false, true, false],
            "{board}: a toggle every millisecond"
        );
        // The timer is still the one doing it: CC[0] untouched, PPI channel 0
        // on.
        assert_eq!(peek(&m, 0x4000_8540), 1000);
        assert_eq!(peek(&m, 0x4001_f500), 1);
    }
}

#[test]
fn a_uarte_easydma_transfer_round_trips() {
    for board in ["nrf52832", "nrf52840"] {
        let (mut m, port) = boot(board, image(&UARTE_PROGRAM));
        run_us(&mut m, 200);
        assert!(port.drain().is_empty());
        port.feed(b"ping");
        // Four characters in and four out at 115200 baud: under a
        // millisecond; give it ten.
        run_us(&mut m, 10_000);
        assert_eq!(port.drain(), b"ping", "{board}");
        assert_eq!(
            peek(&m, 0x2000_1000),
            u64::from(u32::from_le_bytes(*b"ping"))
        );
        assert_eq!(peek(&m, 0x4000_253c), 4, "RXD.AMOUNT");
        assert_eq!(peek(&m, 0x4000_254c), 4, "TXD.AMOUNT");
    }
}

#[test]
fn the_factory_page_and_the_second_port_are_where_the_part_has_them() {
    let (m, _port) = boot("nrf52832", image(&PPI_PROGRAM));
    assert_eq!(peek(&m, 0x1000_0100), 0x52832, "FICR INFO.PART");
    assert_eq!(peek(&m, 0x1000_0014), 128, "CODESIZE in pages");
    assert!(
        m.space("mem")
            .unwrap()
            .read(0x5000_0804, Width::U32, MemAttrs::DEBUG)
            .is_err(),
        "a 52832 has no P1"
    );
    let (m, _port) = boot("nrf52840", image(&PPI_PROGRAM));
    assert_eq!(peek(&m, 0x1000_0100), 0x52840);
    assert_eq!(peek(&m, 0x1000_0014), 256);
    assert_eq!(peek(&m, 0x5000_0804), 0, "P1.OUT");
    assert_eq!(peek(&m, 0x1000_1000 + 0x208), 0xffff_ffff, "UICR erased");
}
