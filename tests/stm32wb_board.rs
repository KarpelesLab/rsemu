//! The `stm32wb55` and `stm32wb35` boards, end to end, with no corpus.
//!
//! `tests/stm32wb_ble.rs` runs ST's HAL and a mailbox client on these boards,
//! but only where someone has fetched and built it. This is what `cargo test`
//! always proves, by playing CPU1's half of the mailbox from the host over the
//! board's own bus — every access an ordinary, non-debug one, so the clock
//! gates, IPCC and PWR see exactly what firmware would do:
//!
//! * `PWR_CR4.C2BOOT` reaches CPU2 through `pwr.c2boot -> cpu2.boot`, and CPU2
//!   finds the reference table at the start of SRAM2a;
//! * its READY event lands on the system queue and occupies IPCC channel 2
//!   (that the line reaches NVIC position 44 is `tests/stm32wb_ble.rs`'s to
//!   prove: the NVIC is the core's, and not on the bus this test drives);
//! * `SHCI_C2_BLE_Init` on channel 2 and `HCI_Reset` on channel 1 are answered
//!   in the formats AN5185 §6.3 and the Core Specification give;
//! * IPCC is gated by RCC: without `AHB3ENR.IPCCEN` it answers nothing;
//! * USART1's receive request reaches DMA1 through DMAMUX1 (request 14), so
//!   the circular-buffer reception every Cube UART driver uses fills its ring;
//! * the CPU2-only top of flash is closed to CPU1, and the WB35 is the smaller
//!   part.
//!
//! The core runs `b .` throughout: [`IDLE`], a two-word vector table and one
//! branch to itself.

#![cfg(all(feature = "machine-stm32wb55", feature = "machine-stm32wb35"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const RCC_AHB3ENR: u64 = 0x5800_0050;
const PWR_CR4: u64 = 0x5800_040C;
const IPCC: u64 = 0x5800_0C00;
const C1CR: u64 = IPCC;
const C1MR: u64 = IPCC + 0x04;
const C1SCR: u64 = IPCC + 0x08;
const C1TOC2SR: u64 = IPCC + 0x0C;
const C2TOC1SR: u64 = IPCC + 0x1C;

/// The mailbox, laid out as `tests/fixtures/stm32wb-ble/main.c` does.
const REF_TABLE: u64 = 0x2003_0000;
const DIT: u64 = 0x2003_0100;
const BLE_TABLE: u64 = 0x2003_0140;
const SYS_TABLE: u64 = 0x2003_0150;
const MM_TABLE: u64 = 0x2003_0160;
const EVT_QUEUE: u64 = 0x2003_0180;
const SYS_QUEUE: u64 = 0x2003_0188;
const FREE_QUEUE: u64 = 0x2003_0190;
const BLE_CMD: u64 = 0x2003_0200;
const BLE_CS: u64 = 0x2003_0310;
const ACL: u64 = 0x2003_0320;
const SYS_CMD: u64 = 0x2003_0430;
const SPARE_BLE: u64 = 0x2003_0540;
const SPARE_SYS: u64 = 0x2003_0650;
const POOL: u64 = 0x2003_0800;
const POOL_SIZE: u64 = 8 * 268;

/// SP = the top of the WB35's SRAM1, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x80, 0x00, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

fn boot(board: &str) -> Machine {
    boot_with_console(board).0
}

/// The board and the far end of USART1, the console.
fn boot_with_console(board: &str) -> (Machine, Arc<CharPort>) {
    boot_image(board, &IDLE)
}

/// The board running `image` from the start of flash.
fn boot_image(board: &str, image: &[u8]) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "console").expect("USART1 opened it");
    (m, port)
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn try_rd(m: &Machine, addr: u64) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .ok()
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn wr8(m: &Machine, addr: u64, bytes: &[u8]) {
    let space = m.space("mem").expect("the memory space");
    for (i, b) in bytes.iter().enumerate() {
        space
            .write(addr + i as u64, Width::U8, u64::from(*b), MemAttrs::DEFAULT)
            .unwrap_or_else(|e| panic!("write {:#x}: {e:?}", addr + i as u64));
    }
}

fn rd8(m: &Machine, addr: u64, n: usize) -> Vec<u8> {
    let space = m.space("mem").expect("the memory space");
    (0..n)
        .map(|i| {
            space
                .read(addr + i as u64, Width::U8, MemAttrs::DEFAULT)
                .expect("SRAM2") as u8
        })
        .collect()
}

fn run_ms(m: &mut Machine, ms: u64) {
    m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
}

fn empty_queue(m: &Machine, head: u64) {
    wr(m, head, head);
    wr(m, head + 4, head);
}

/// Pop the first node of a queue, or `None` when it is empty.
fn pop(m: &Machine, head: u64) -> Option<u64> {
    let first = rd(m, head);
    if first == head {
        return None;
    }
    let next = rd(m, first);
    wr(m, head, next);
    wr(m, next + 4, head);
    Some(first)
}

/// Lay the mailbox out and hand CPU2 its reference table.
fn mailbox(m: &Machine) {
    for q in [EVT_QUEUE, SYS_QUEUE, FREE_QUEUE] {
        empty_queue(m, q);
    }
    for (i, w) in [BLE_CMD, BLE_CS, EVT_QUEUE, ACL].iter().enumerate() {
        wr(m, BLE_TABLE + 4 * i as u64, *w);
    }
    wr(m, SYS_TABLE, SYS_CMD);
    wr(m, SYS_TABLE + 4, SYS_QUEUE);
    for (i, w) in [SPARE_BLE, SPARE_SYS, POOL, POOL_SIZE, FREE_QUEUE, 0, 0]
        .iter()
        .enumerate()
    {
        wr(m, MM_TABLE + 4 * i as u64, *w);
    }
    for i in 0..10 {
        wr(m, REF_TABLE + 4 * i, 0);
    }
    wr(m, REF_TABLE, DIT);
    wr(m, REF_TABLE + 4, BLE_TABLE);
    wr(m, REF_TABLE + 12, SYS_TABLE);
    wr(m, REF_TABLE + 16, MM_TABLE);
}

fn bring_up(board: &str) -> Machine {
    let mut m = boot(board);
    // IPCC's clock (AHB3ENR.IPCCEN, bit 20), keeping the reset-on HSEM/FLASH bits.
    wr(&m, RCC_AHB3ENR, rd(&m, RCC_AHB3ENR) | 1 << 20);
    mailbox(&m);
    // RXOIE and TXFIE; receive channels 1 and 2 unmasked, every TX-free masked.
    wr(&m, C1CR, 1 | 1 << 16);
    wr(&m, C1MR, 0x003F_003F & !0b11);
    wr(&m, PWR_CR4, rd(&m, PWR_CR4) | 1 << 15);
    // CPU2's boot latency is 32000 ticks of HCLK2, 8 ms at the reset 4 MHz.
    run_ms(&mut m, 20);
    m
}

#[test]
fn c2boot_brings_cpu2_up_and_its_ready_event_arrives_on_channel_2() {
    for board in ["stm32wb55", "stm32wb35"] {
        let m = bring_up(board);
        assert_ne!(rd(&m, C2TOC1SR) & 0b10, 0, "{board}: channel 2 occupied");
        let node = pop(&m, SYS_QUEUE).expect("an event on the system queue");
        // type SYSEVT, evtcode 0xFF, plen 3, subevt 0x9200, 0 = wireless stack.
        assert_eq!(
            rd8(&m, node + 8, 6),
            [0x12, 0xFF, 3, 0x00, 0x92, 0x00],
            "{board}"
        );
        assert!(pop(&m, SYS_QUEUE).is_none());
        // The wireless-stack device information table was filled in.
        assert_ne!(rd(&m, DIT + 16), 0, "{board}: WirelessStackVersion");
    }
}

/// A system reset clears `C2BOOT` (RM0434 §5.6.4), so CPU2 is held again
/// until firmware sets it — whatever order the board lists `cpu2` and `pwr`
/// in. Both boards list `cpu2` first, which is the order that used to restart
/// CPU2 on the previous boot's `boot` level and the previous boot's tables.
#[test]
fn a_system_reset_holds_cpu2_until_c2boot_is_set_again() {
    for board in ["stm32wb55", "stm32wb35"] {
        let mut m = bring_up(board);
        assert!(pop(&m, SYS_QUEUE).is_some(), "{board}: the first READY");
        m.reset(rsemu::core::device::ResetKind::Warm);
        assert_eq!(rd(&m, PWR_CR4) & 1 << 15, 0, "{board}: C2BOOT cleared");
        // What firmware does on the way back up, short of releasing CPU2.
        wr(&m, RCC_AHB3ENR, rd(&m, RCC_AHB3ENR) | 1 << 20);
        mailbox(&m);
        wr(&m, C1CR, 1 | 1 << 16);
        wr(&m, C1MR, 0x003F_003F & !0b11);
        run_ms(&mut m, 40);
        assert!(pop(&m, SYS_QUEUE).is_none(), "{board}: CPU2 is held");
        assert_eq!(rd(&m, C2TOC1SR) & 0b10, 0, "{board}: nothing posted");
        wr(&m, PWR_CR4, rd(&m, PWR_CR4) | 1 << 15);
        run_ms(&mut m, 20);
        assert!(pop(&m, SYS_QUEUE).is_some(), "{board}: READY after C2BOOT");
    }
}

/// Firmware that resets itself once: unless `RCC_CSR.SFTRSTF` says it
/// already has, it sets `PWR_CR4.C2BOOT` and writes `AIRCR.SYSRESETREQ`.
///
/// ```text
/// 08: ldr  r0, =0x58000094   ; RCC_CSR
/// 0a: ldr  r1, [r0]
/// 0c: lsls r1, r1, #3        ; SFTRSTF (28) into N
/// 0e: bmi  done
/// 10: ldr  r0, =0x5800040c   ; PWR_CR4
/// 12: movs r1, #1
/// 14: lsls r1, r1, #15       ; C2BOOT
/// 16: str  r1, [r0]
/// 18: ldr  r0, =0xe000ed0c   ; AIRCR
/// 1a: ldr  r1, =0x05fa0004   ; VECTKEY | SYSRESETREQ
/// 1c: str  r1, [r0]
/// 1e: b    .                 ; done
/// ```
const RESET_ONCE: [u8; 48] = [
    0x00, 0x80, 0x00, 0x20, 0x09, 0x00, 0x00, 0x08, // SP, PC
    0x05, 0x48, 0x01, 0x68, 0xc9, 0x00, 0x06, 0xd4, //
    0x04, 0x48, 0x01, 0x21, 0xc9, 0x03, 0x01, 0x60, //
    0x03, 0x48, 0x04, 0x49, 0x01, 0x60, 0xfe, 0xe7, //
    0x94, 0x00, 0x00, 0x58, 0x0c, 0x04, 0x00, 0x58, //
    0x0c, 0xed, 0x00, 0xe0, 0x04, 0x00, 0xfa, 0x05, //
];

/// `NVIC_SystemReset()` on the board: the core's `sysresetreq` reaches
/// `rcc.sftrst`, the RCC latches the cause and resets the chip. Firmware
/// comes back up reading `SFTRSTF | PINRSTF` (RM0434 §6.1.2: every source
/// acts on the NRST pin) on top of the power-on `BORRSTF`, and finds the
/// peripherals reset with it — `C2BOOT`, which it had set, reads clear.
#[test]
fn a_software_reset_resets_the_chip_and_says_why_in_rcc_csr() {
    const RCC_CSR: u64 = 0x5800_0094;
    for board in ["stm32wb55", "stm32wb35"] {
        let (mut m, _console) = boot_image(board, &RESET_ONCE);
        assert_eq!(rd(&m, RCC_CSR) >> 24, 0x0c, "{board}: BORRSTF | PINRSTF");
        run_ms(&mut m, 5);
        assert_eq!(
            rd(&m, RCC_CSR) >> 24,
            0x1c,
            "{board}: SFTRSTF joins them, once"
        );
        assert_eq!(rd(&m, PWR_CR4) & 1 << 15, 0, "{board}: PWR was reset too");
    }
}

/// Firmware that records `RCC_CSR` as it found it, then shuts down with
/// `WKUP1` (PA0) enabled:
///
/// ```text
/// 08: ldr  r0, =0x58000094   ; RCC_CSR
/// 0a: ldr  r1, [r0]
/// 0c: ldr  r2, =0x20000100
/// 0e: str  r1, [r2, #4]      ; SRAM1 + 0x104 = RCC_CSR at boot
/// 10: ldr  r3, =0xa5a5a5a5
/// 12: str  r3, [r2]          ; SRAM1 + 0x100 = "I ran"
/// 14: ldr  r0, =0x58000400   ; PWR
/// 16: ldr  r1, [r0, #8]
/// 18: movs r3, #1
/// 1a: orrs r1, r3
/// 1c: str  r1, [r0, #8]      ; CR3 |= EWUP1
/// 1e: movs r1, #0x1f
/// 20: str  r1, [r0, #0x18]   ; SCR = CWUF1..5
/// 22: movs r1, #4
/// 24: ldr  r3, [r0]
/// 26: orrs r3, r1
/// 28: str  r3, [r0]          ; CR1.LPMS = 1xx, Shutdown
/// 2a: adds r0, #0x80
/// 2c: str  r1, [r0]          ; C2CR1.LPMS = 1xx
/// 2e: ldr  r0, =0xe000ed10   ; SCB->SCR
/// 30: str  r1, [r0]          ; SLEEPDEEP
/// 32: wfi
/// 34: b    .
/// ```
const SHUT_DOWN: [u8; 76] = [
    0x00, 0x80, 0x00, 0x20, 0x09, 0x00, 0x00, 0x08, //
    0x0b, 0x48, 0x01, 0x68, 0x0b, 0x4a, 0x51, 0x60, //
    0x0b, 0x4b, 0x13, 0x60, 0x0b, 0x48, 0x81, 0x68, //
    0x01, 0x23, 0x19, 0x43, 0x81, 0x60, 0x1f, 0x21, //
    0x81, 0x61, 0x04, 0x21, 0x03, 0x68, 0x0b, 0x43, //
    0x03, 0x60, 0x80, 0x30, 0x01, 0x60, 0x06, 0x48, //
    0x01, 0x60, 0x30, 0xbf, 0xfe, 0xe7, 0x00, 0xbf, //
    0x94, 0x00, 0x00, 0x58, 0x00, 0x01, 0x00, 0x20, //
    0xa5, 0xa5, 0xa5, 0xa5, 0x00, 0x04, 0x00, 0x58, //
    0x10, 0xed, 0x00, 0xe0, //
];

/// Drive the WKUP1 pad's net from outside the chip, as the button or the
/// PMIC on the other end of PA0 does. On a board that part is one more
/// source on the net `gpioa.p0` is on; here the test is that source.
fn drive_wkup1(m: &Machine, high: bool) {
    use rsemu::core::wire::{Level, WireId};
    let src = WireId::new(0x7000);
    let pwr = m.device("pwr").expect("the power controller").device();
    let pad = pwr.sink("wkup1", &[src]).expect("the WKUP1 input");
    pad.sink.set_level(src, pad.line, Level::from_bool(high));
}

/// Shutdown and back, on the board (RM0434 §5.4.11). `WFI` with `SLEEPDEEP`
/// set and `LPMS` = 1xx from both CPUs powers the core domain off; a rising
/// edge on PA0, `WKUP1`, ends it with a power-on reset. What firmware finds
/// on the way back up is a chip that lost its RAM and whose `RCC_CSR` reads
/// `BORRSTF | PINRSTF` — and no `WUF1`, which went with the power.
#[test]
fn shutdown_powers_the_core_off_until_a_wake_up_pin_powers_it_back_on() {
    const RCC_CSR: u64 = 0x5800_0094;
    const PWR_SR1: u64 = 0x5800_0410;
    const RAN: u64 = 0x2000_0100;
    const CSR_AT_BOOT: u64 = 0x2000_0104;
    const SCRATCH: u64 = 0x2000_0200;
    for board in ["stm32wb55", "stm32wb35"] {
        let (mut m, _console) = boot_image(board, &SHUT_DOWN);
        run_ms(&mut m, 5);
        assert_eq!(rd(&m, RAN), 0xa5a5_a5a5, "{board}: it ran");
        assert_eq!(rd(&m, CSR_AT_BOOT) >> 24, 0x0c, "{board}: a power-on");

        // Off. Whatever the bus is told now, the core is not there to see:
        // clear its marker and the reset flags, and leave something in RAM.
        wr(&m, RAN, 0);
        wr(&m, RCC_CSR, rd(&m, RCC_CSR) | 1 << 23);
        assert_eq!(rd(&m, RCC_CSR) >> 24, 0, "{board}: RMVF");
        wr(&m, SCRATCH, 0xdead_beef);
        run_ms(&mut m, 50);
        assert_eq!(rd(&m, RAN), 0, "{board}: held — nothing ran");
        assert_eq!(rd(&m, SCRATCH), 0xdead_beef);

        drive_wkup1(&m, true);
        run_ms(&mut m, 5);
        assert_eq!(rd(&m, RAN), 0xa5a5_a5a5, "{board}: it booted again");
        assert_eq!(
            rd(&m, CSR_AT_BOOT) >> 24,
            0x0c,
            "{board}: and found BORRSTF | PINRSTF"
        );
        assert_eq!(rd(&m, SCRATCH), 0, "{board}: SRAM went with the power");
        assert_eq!(rd(&m, PWR_SR1) & 0x1f, 0, "{board}: no WUF survives");
    }
}

#[test]
fn the_ble_stack_answers_through_the_mailbox() {
    let mut m = bring_up("stm32wb55");
    while let Some(_node) = pop(&m, SYS_QUEUE) {}
    wr(&m, C1SCR, 0b10);

    // SHCI_C2_BLE_Init with an all-zero parameter block ("not enforced").
    let mut cmd = vec![0x10, 0x66, 0xFC, 32];
    cmd.extend_from_slice(&[0u8; 32]);
    wr8(&m, SYS_CMD + 8, &cmd);
    wr(&m, C1SCR, 0b10 << 16);
    run_ms(&mut m, 5);
    assert_eq!(rd(&m, C1TOC2SR) & 0b10, 0, "CPU2 freed channel 2");
    // SYSRSP, Command Complete, plen 4, NumHCI 0xFF, opcode, status 0.
    assert_eq!(
        rd8(&m, SYS_CMD + 8, 7),
        [0x11, 0x0E, 4, 0xFF, 0x66, 0xFC, 0x00]
    );

    // HCI_Reset on channel 1.
    wr8(&m, BLE_CMD + 8, &[0x01, 0x03, 0x0C, 0]);
    wr(&m, C1SCR, 0b01 << 16);
    run_ms(&mut m, 5);
    assert_ne!(rd(&m, C2TOC1SR) & 0b01, 0, "channel 1 occupied");
    let node = pop(&m, EVT_QUEUE).expect("the reply on the event queue");
    // BLEEVT, Command Complete, plen 4, Num_HCI 1, 0x0C03, status 0.
    assert_eq!(rd8(&m, node + 8, 7), [0x04, 0x0E, 4, 1, 0x03, 0x0C, 0x00]);
}

#[test]
fn ipcc_is_gated_by_rcc() {
    let m = boot("stm32wb55");
    wr(&m, C1CR, 1);
    assert_eq!(rd(&m, C1CR), 0, "IPCCEN is clear out of reset");
    wr(&m, RCC_AHB3ENR, rd(&m, RCC_AHB3ENR) | 1 << 20);
    wr(&m, C1CR, 1);
    assert_eq!(rd(&m, C1CR), 1);
}

#[test]
fn the_secure_flash_is_cpu2s_and_the_parts_differ() {
    let m = boot("stm32wb55");
    // FLASH_SIZE in KiB, then the default secure start: page 0xD0 of 1M.
    let size = |m: &Machine| {
        m.space("mem")
            .unwrap()
            .read(0x1FFF_75E0, Width::U16, MemAttrs::DEFAULT)
            .unwrap()
    };
    assert_eq!(size(&m), 1024);
    assert_eq!(rd(&m, 0x5800_4080) & 0xFF, 0xD0, "FLASH_SFR.SFSA");
    assert_eq!(rd(&m, 0x080D_0000), 0, "secure flash reads zero for CPU1");
    assert!(try_rd(&m, 0x4800_0C00).is_some(), "the WB55 has GPIOD");

    let m = boot("stm32wb35");
    assert_eq!(size(&m), 512);
    assert_eq!(rd(&m, 0x5800_4080) & 0xFF, 0x5C, "FLASH_SFR.SFSA");
    assert!(try_rd(&m, 0x4800_0C00).is_none(), "the WB35 has no GPIOD");
    assert!(
        try_rd(&m, 0x2000_8000).is_none(),
        "the WB35's SRAM1 ends at 32 KiB"
    );
}

#[test]
fn usart1_receives_into_a_circular_dma_ring_through_dmamux() {
    const AHB1ENR: u64 = 0x5800_0048;
    const APB2ENR: u64 = 0x5800_0060;
    const DMAMUX_C0CR: u64 = 0x4002_0800;
    const DMA1: u64 = 0x4002_0000;
    const CCR1: u64 = DMA1 + 0x08;
    const CNDTR1: u64 = DMA1 + 0x0C;
    const CPAR1: u64 = DMA1 + 0x10;
    const CMAR1: u64 = DMA1 + 0x14;
    const USART1: u64 = 0x4001_3800;
    const RING: u64 = 0x2000_1000;

    for board in ["stm32wb55", "stm32wb35"] {
        let (mut m, port) = boot_with_console(board);
        // DMA1EN, DMAMUX1EN; USART1EN.
        wr(&m, AHB1ENR, rd(&m, AHB1ENR) | 1 | 1 << 2);
        wr(&m, APB2ENR, rd(&m, APB2ENR) | 1 << 14);
        // DMAMUX channel 0 (DMA1 channel 1) takes DMAREQ_ID 14, USART1_RX.
        wr(&m, DMAMUX_C0CR, 14);
        // Peripheral-to-memory, bytes, MINC, CIRC, 8 entries, from RDR.
        wr(&m, CPAR1, USART1 + 0x24);
        wr(&m, CMAR1, RING);
        wr(&m, CNDTR1, 8);
        wr(&m, CCR1, 1 << 7 | 1 << 5 | 1);
        // USART1: CR3.DMAR, then UE | RE | TE.
        wr(&m, USART1 + 0x08, 1 << 6);
        wr(&m, USART1, 1 | 1 << 2 | 1 << 3);

        port.feed(b"hello");
        run_ms(&mut m, 20);
        assert_eq!(rd8(&m, RING, 5), b"hello", "{board}");
        assert_eq!(rd(&m, CNDTR1), 3, "{board}: five of eight taken");

        // Five more wrap the ring: CIRC reloads CNDTR at zero.
        port.feed(b"abcde");
        run_ms(&mut m, 20);
        // h e l l o a b c, then d e over the first two.
        assert_eq!(rd8(&m, RING, 8), b"delloabc", "{board}");
        assert_eq!(rd(&m, CNDTR1), 6, "{board}: ten bytes into a ring of eight");
    }
}

#[test]
fn the_otp_area_reads_blank() {
    for board in ["stm32wb55", "stm32wb35"] {
        let m = boot(board);
        // Issue #47: firmware reading factory OTP got a BusFault.
        assert_eq!(rd(&m, 0x1FFF_7000), 0xFFFF_FFFF, "{board}");
        assert_eq!(rd(&m, 0x1FFF_73FC), 0xFFFF_FFFF, "{board}: the last word");
    }
}

#[test]
fn i2c_and_spi_are_placed_gated_and_take_an_init() {
    const APB1ENR1: u64 = 0x5800_0058;
    const APB2ENR: u64 = 0x5800_0060;
    const I2C1: u64 = 0x4000_5400;
    const I2C3: u64 = 0x4000_5C00;
    const SPI1: u64 = 0x4001_3000;
    const SPI2: u64 = 0x4000_3800;
    for board in ["stm32wb55", "stm32wb35"] {
        let m = boot(board);
        // Issue #48: HAL_I2C_Init's first access BusFaulted. Out of reset
        // the clocks are off, so the registers read zero and keep nothing.
        wr(&m, I2C1 + 0x10, 0x1090_9CEC);
        assert_eq!(rd(&m, I2C1 + 0x10), 0, "{board}: I2C1 is gated");
        wr(&m, APB1ENR1, rd(&m, APB1ENR1) | 1 << 21 | 1 << 23);
        wr(&m, APB2ENR, rd(&m, APB2ENR) | 1 << 12);
        // HAL_I2C_Init: PE off, TIMINGR, CR2, then PE on.
        for i2c in [I2C1, I2C3] {
            wr(&m, i2c, rd(&m, i2c) & !1);
            wr(&m, i2c + 0x10, 0x1090_9CEC);
            wr(&m, i2c + 0x04, 1 << 25 | 1 << 15);
            wr(&m, i2c, rd(&m, i2c) | 1);
            assert_eq!(rd(&m, i2c + 0x10), 0x1090_9CEC, "{board}: TIMINGR");
            assert_eq!(rd(&m, i2c) & 1, 1, "{board}: PE");
        }
        // HAL_SPI_Init's CR1/CR2 for a master, 8-bit frames.
        wr(&m, SPI1 + 0x04, 0x0700);
        wr(&m, SPI1, 1 << 2 | 1 << 9 | 1 << 8);
        assert_eq!(rd(&m, SPI1) & 0x304, 0x304, "{board}: SPI1 CR1");
        assert_eq!(
            try_rd(&m, SPI2).is_some(),
            board == "stm32wb55",
            "{board}: SPI2"
        );
    }
}

#[test]
fn the_usb_device_comes_onto_the_named_bus_and_hears_a_reset() {
    use rsemu::bus::usb::buses;
    const APB1ENR1: u64 = 0x5800_0058;
    const USB: u64 = 0x4000_6800;
    const CNTR: u64 = USB + 0x40;
    const ISTR: u64 = USB + 0x44;
    const BCDR: u64 = USB + 0x58;
    for board in ["stm32wb55", "stm32wb35"] {
        let entry = catalog::machine(board).expect("this build ships the board");
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        options.realize.media.insert("firmware", IDLE.to_vec());
        let registry = catalog::registry().expect("a registry");
        let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
        let bus = buses::get(&options.realize.hosts, "usb")
            .expect("the host table")
            .expect("the board opened the `usb` bus");
        assert!(!bus.connected(0), "{board}: no pull-up out of reset");
        // HAL_PCD_Init / USB_DevConnect: the clock, power up, leave reset,
        // unmask RESET, then the D+ pull-up.
        wr(&m, APB1ENR1, rd(&m, APB1ENR1) | 1 << 26);
        wr(&m, CNTR, 1); // FRES only: powered
        wr(&m, CNTR, 1 << 10); // RESETM, out of reset
        wr(&m, BCDR, 1 << 15); // DPPU
        assert!(bus.connected(0), "{board}: the device is on the bus");
        // The host resets the port: the guest's driver sees RESET.
        bus.reset_port(0);
        assert_ne!(rd(&m, ISTR) & 1 << 10, 0, "{board}: ISTR.RESET");
    }
}

#[test]
fn the_usb_frame_timer_runs_on_machine_time_and_a_host_resume_wakes_it() {
    use rsemu::bus::usb::buses;
    const APB1ENR1: u64 = 0x5800_0058;
    const USB: u64 = 0x4000_6800;
    const CNTR: u64 = USB + 0x40;
    const ISTR: u64 = USB + 0x44;
    const FNR: u64 = USB + 0x48;
    const BCDR: u64 = USB + 0x58;
    const ESOF: u64 = 1 << 8;
    const SUSP: u64 = 1 << 11;
    const WKUP: u64 = 1 << 12;
    for board in ["stm32wb55", "stm32wb35"] {
        let entry = catalog::machine(board).expect("this build ships the board");
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        options.realize.media.insert("firmware", IDLE.to_vec());
        let registry = catalog::registry().expect("a registry");
        let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
        let bus = buses::get(&options.realize.hosts, "usb")
            .expect("the host table")
            .expect("the board opened the `usb` bus");
        wr(&m, APB1ENR1, rd(&m, APB1ENR1) | 1 << 26);
        wr(&m, CNTR, 0);
        wr(&m, BCDR, 1 << 15);
        bus.reset_port(0);
        bus.start_of_frame(0x40);
        wr(&m, ISTR, 0);
        // No host sends SOFs: after a little over three milliseconds of
        // machine time the frame timer has missed three, and the bus is idle.
        run_ms(&mut m, 4);
        let istr = rd(&m, ISTR);
        assert_ne!(istr & ESOF, 0, "{board}: ESOF");
        assert_ne!(istr & SUSP, 0, "{board}: SUSP after 3 ms idle");
        assert_eq!(rd(&m, FNR) & 0x7ff, 0x40, "{board}: FN from the last SOF");
        assert_eq!(rd(&m, FNR) >> 11 & 3, 3, "{board}: LSOF counted three");
        // The driver suspends; the host resumes: WKUP. (USB_WAKEUP is wired to
        // EXTI line 28, a direct line with no pending bit to read back; that
        // the wire exists is what building the board checks.)
        wr(&m, CNTR, 1 << 3 | 1 << 2); // FSUSP, LP_MODE
        bus.resume_port(0);
        assert_ne!(rd(&m, ISTR) & WKUP, 0, "{board}: WKUP");
        assert_eq!(rd(&m, CNTR) & 1 << 2, 0, "{board}: LP_MODE cleared");
        assert_eq!(rd(&m, FNR) >> 14, 0b01, "{board}: a root resume");
    }
}

/// A machine restored from a snapshot saves the same bytes back.
///
/// The MSI oscillator is re-rated after some time has passed, so its tree
/// carries a conversion anchor that is not zero, which the clock chunk
/// records; a restore has to put it back, or the restored machine's chunk is
/// shorter than the one it was loaded from and the two are not the same
/// machine.
#[test]
fn a_restored_machine_saves_what_it_was_loaded_from() {
    const RCC_CR: u64 = 0x5800_0000;
    for board in ["stm32wb55", "stm32wb35"] {
        let mut m = boot(board);
        run_ms(&mut m, 3);
        // MSIRANGE (7:4) from its reset 4 MHz (0110) to 16 MHz (1000): the
        // MSI oscillator itself is re-rated, three milliseconds in.
        let before = m.save().expect("it saves").len();
        wr(&m, RCC_CR, rd(&m, RCC_CR) & !(0xf << 4) | 8 << 4);
        run_ms(&mut m, 5);
        assert_eq!(rd(&m, RCC_CR) >> 4 & 0xf, 8, "{board}: MSIRANGE");
        assert!(
            m.save().expect("it saves").len() > before,
            "{board}: the clock chunk records the re-rating"
        );

        let saved = m.save().expect("it saves");
        let mut fresh = boot(board);
        fresh.load(&saved).expect("it loads");
        let again = fresh.save().expect("it saves again");
        assert_eq!(saved.len(), again.len(), "{board}: the snapshot's length");
        assert!(saved == again, "{board}: the snapshot's bytes");
    }
}
