//! What a polling loop sees of time on the STM32L476 board.
//!
//! Firmware that waits on a peripheral by reading a status register in a
//! tight loop is measuring the peripheral with the core's own clock, and the
//! answer may not depend on how the scheduler happens to cut virtual time
//! into rounds. Each test here runs a small hand-assembled Thumb loop for a
//! fixed span at several quanta and asserts the count the hardware
//! manual's arithmetic gives.
//!
//! The clock is the MSI at range 11, 48 MHz, with every prescaler at one, so
//! a core clock is a `PCLK` tick and the numbers below are in both.
//!
//! Several cases are run twice: with the DMA controllers idle, and with one
//! channel enabled and waiting for a request that never comes. An enabled
//! channel makes `st.dma` a second runnable on the core's crystal, and the
//! scheduler then gives no device on that crystal a live view of the core's
//! position (`Scheduler::arm_live_cursors`, *Not on a shared crystal*) — a
//! device that wants an access placed where its maker stands has to ask
//! (`LazyHandle::writer_tick`). Firmware with a circular DMA ring behind its
//! console is in that state from the first millisecond.
#![cfg(feature = "machine-stm32l476")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

const RCC: u64 = 0x4002_1000;
const RCC_AHB1ENR: u64 = RCC + 0x48;
const RCC_AHB2ENR: u64 = RCC + 0x4C;
const RCC_APB1ENR1: u64 = RCC + 0x58;
const RCC_APB2ENR: u64 = RCC + 0x60;
const DMA1: u64 = 0x4002_0000;
const TIM2: u64 = 0x4000_0000;
const SPI1: u64 = 0x4001_3000;
const OTG_FS: u64 = 0x5000_0000;
/// Where the loops leave their counts, in SRAM1.
const RESULT: u64 = 0x2000_0100;

/// Core clocks a second, once [`boot`] has moved the MSI.
const HZ: u64 = 48_000_000;

/// The quanta every case is run at: the default millisecond, and two of a
/// few microseconds — 240 and 96 core clocks, either side of a nine-bit
/// frame at `BR` = 3.
const QUANTA_NS: [u64; 3] = [1_000_000, 5_000, 2_000];

/// The board running `image` at 48 MHz with rounds of `quantum_ns`, SPI1 on
/// the transactional link, and — if `dma` — a DMA channel enabled.
///
/// The board file wires its SPIs; the link is a property of the run being
/// tested here, so the one statement is rewritten rather than the board
/// copied.
fn boot(image: &[u8], quantum_ns: u64, dma: bool) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image.to_vec());
    options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
    let registry = catalog::registry().expect("a registry");
    let wired = "object spi1 \"stm32.spi\" { clock = pclk2, variant = \"f7\", link = \"wired\" }";
    assert!(
        entry.source.contains(wired),
        "the board still declares SPI1"
    );
    let source = entry.source.replace(
        wired,
        "object spi1 \"stm32.spi\" \
         { clock = pclk2, variant = \"f7\", link = \"transactional\", bus = \"spi1\" }",
    );
    let m = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    // RCC_CR: MSIRANGE = 11 ("1011: range 11 around 48 MHz") and MSIRGSEL,
    // so the range is taken from this register rather than from RCC_CSR
    // (RM0351 §6.4.1).
    wr(&m, RCC, rd(&m, RCC) & !0xf0 | 0xb0 | 1 << 3);
    if dma {
        // DMA1 channel 6, peripheral-to-memory, circular, listening to a
        // request line nothing raises.
        const CCR6: u64 = DMA1 + 0x08 + 0x14 * 5;
        wr(&m, RCC_AHB1ENR, rd(&m, RCC_AHB1ENR) | 1);
        wr(&m, CCR6 + 0x08, 0x4000_4424);
        wr(&m, CCR6 + 0x0C, 0x2000_1000);
        wr(&m, CCR6 + 0x04, 8);
        wr(&m, CCR6, 1 << 7 | 1 << 5 | 1);
    }
    m
}

/// A debug read: looking at the result must not move the device looked at.
fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

/// Run to `ms` milliseconds from reset and check the core counted them.
fn run_to(m: &mut Machine, ms: u64) {
    m.run_until(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
    let cpu = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    assert_eq!(
        m.clocks().ticks(cpu).expect("a tick count"),
        ms * HZ / 1_000,
        "the core is at 48 MHz"
    );
}

/// Which flag the SPI loop waits on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Wait {
    /// Until `TXE` is set: room for another frame.
    Txe,
    /// Until `BSY` is clear: nothing in flight and nothing queued.
    Bsy,
}

/// Write a word to `SPI1_DR`, wait on a flag in `SPI1_SR`, count it, again:
///
/// ```text
/// 08: 4c04       ldr  r4, =0x40013000   @ SPI1
/// 0a: 4e05       ldr  r6, =0x20000100
/// 0c: 2500       movs r5, #0
/// 0e: 81a5  next: strh r5, [r4, #0x0c]  @ DR: one half-word, one nine-bit frame
/// 10: 68a0  wait: ldr  r0, [r4, #0x08]  @ SR
/// 12: 0780       lsls r0, r0, #30       @ TXE (1) into N      | 0600  lsls #24: BSY (7)
/// 14: d5fc       bpl  wait              @ until it is set     | d4fc  bmi: until clear
/// 16: 3501       adds r5, #1
/// 18: 6035       str  r5, [r6]          @ words the loop has finished waiting for
/// 1a: e7f8       b    next
/// ```
fn spi_loop(wait: Wait) -> Vec<u8> {
    let (shift, branch): ([u8; 2], [u8; 2]) = match wait {
        Wait::Txe => ([0x80, 0x07], [0xfc, 0xd5]),
        Wait::Bsy => ([0x00, 0x06], [0xfc, 0xd4]),
    };
    let mut image = vec![
        0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, // SP, PC
        0x04, 0x4c, 0x05, 0x4e, 0x00, 0x25, 0xa5, 0x81, //
        0xa0, 0x68,
    ];
    image.extend_from_slice(&shift);
    image.extend_from_slice(&branch);
    image.extend_from_slice(&[
        0x01, 0x35, 0x35, 0x60, 0xf8, 0xe7, //
        0x00, 0x30, 0x01, 0x40, 0x00, 0x01, 0x00, 0x20,
    ]);
    image
}

/// How many words the loop got through in `ms` milliseconds.
fn words(br: u64, wait: Wait, quantum_ns: u64, dma: bool, ms: u64) -> u64 {
    let mut m = boot(&spi_loop(wait), quantum_ns, dma);
    wr(&m, RCC_APB2ENR, rd(&m, RCC_APB2ENR) | 1 << 12);
    // CR2.DS = 1000: nine-bit frames. Then MSTR, SSM | SSI, BR and SPE.
    wr(&m, SPI1 + 0x04, 0x0800);
    wr(&m, SPI1, 1 << 2 | 1 << 9 | 1 << 8 | br << 3 | 1 << 6);
    run_to(&mut m, ms);
    rd(&m, RESULT)
}

/// A nine-bit frame takes nine bit times of `PCLK / 2^(BR+1)` from the
/// instruction that started it, whatever the quantum and whoever else is
/// runnable.
///
/// RM0351 §42.6.1, `BR[2:0]`: "000: fPCLK/2 … 011: fPCLK/16". Nine bits are
/// 18 ticks at `BR` = 0 and 144 at `BR` = 3. In ten milliseconds, 480 000
/// ticks:
///
/// * **Waiting on `BSY`**, the loop does one word at a time: the frame, then
///   twelve core clocks of its own from the read that finds `BSY` clear to the
///   store that starts the next frame. A word is 30 ticks at `BR` = 0 and 156
///   at `BR` = 3 — the difference between them is the 126 ticks of frame and
///   nothing else — so 480 000 / 30 = 16 000 less the one in flight at the end,
///   and 480 000 / 156 = 3 076.
/// * **Waiting on `TXE`**, the loop keeps the Tx FIFO fed and the frames run
///   back to back (§42.4.10: "communication is continuous"): one word finished
///   per frame time, plus the two the FIFO lets the loop get ahead by. At
///   `BR` = 3 that is 480 000 / 144 = 3 333, and two; at `BR` = 0 the 26 666th
///   frame ends twelve ticks before the run does, which is not long enough for
///   the loop to have counted it, so 26 665 and two.
///
/// These were one word a *round* before a runnable could end its round at
/// an event that appeared inside it — `BSY` only fell when the round was
/// over, so a five-microsecond quantum gave about 2 000 words here at either
/// `BR` — and once the round did end on the frame's end, a frame written with a
/// DMA channel enabled was started at the round's start and so ended early
/// against the store that started it: 26 660 and 3 333 words on `BSY` at the
/// default quantum, and a different number at each quantum.
#[test]
fn a_spi_word_takes_its_bit_times_whatever_the_quantum_is() {
    const MS: u64 = 10;
    const TICKS: u64 = MS * HZ / 1_000;
    for dma in [false, true] {
        for quantum in QUANTA_NS {
            let what = format!("quantum {quantum} ns, DMA channel enabled: {dma}");
            assert_eq!(
                words(0, Wait::Bsy, quantum, dma, MS),
                TICKS / (18 + 12) - 1,
                "BSY, BR=0, {what}"
            );
            assert_eq!(
                words(3, Wait::Bsy, quantum, dma, MS),
                TICKS / (144 + 12),
                "BSY, BR=3, {what}"
            );
            assert_eq!(
                words(0, Wait::Txe, quantum, dma, MS),
                TICKS / 18 - 1 + 2,
                "TXE, BR=0, {what}"
            );
            assert_eq!(
                words(3, Wait::Txe, quantum, dma, MS),
                TICKS / 144 + 2,
                "TXE, BR=3, {what}"
            );
        }
    }
}

/// Read a register until a field of it changes, and keep count:
///
/// ```text
/// 08: 4c08       ldr  r4, =<register>
/// 0a: 4e09       ldr  r6, =0x20000100
/// 0c: 2500       movs r5, #0            @ reads
/// 0e: 2700       movs r7, #0            @ changes
/// 10: 6821       ldr  r1, [r4]
/// 12: b289       uxth r1, r1            @ the field      | 0e09  lsrs r1, r1, #24
/// 14: 6820  loop: ldr  r0, [r4]
/// 16: b280       uxth r0, r0            @                | 0e00  lsrs r0, r0, #24
/// 18: 3501       adds r5, #1
/// 1a: 4288       cmp  r0, r1
/// 1c: d0fa       beq  loop
/// 1e: 1c01       adds r1, r0, #0
/// 20: 3701       adds r7, #1
/// 22: 6035       str  r5, [r6]          @ reads made when it last changed
/// 24: 6077       str  r7, [r6, #4]      @ how many times it has changed
/// 26: 60b0       str  r0, [r6, #8]      @ what it changed to
/// 28: e7f4       b    loop
/// 2a: bf00       nop
/// ```
fn poll_loop(register: u32, top_byte: bool) -> Vec<u8> {
    let mut image = vec![
        0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, // SP, PC
        0x08, 0x4c, 0x09, 0x4e, 0x00, 0x25, 0x00, 0x27, //
        0x21, 0x68, 0x89, 0xb2, 0x20, 0x68, 0x80, 0xb2, //
        0x01, 0x35, 0x88, 0x42, 0xfa, 0xd0, 0x01, 0x1c, //
        0x01, 0x37, 0x35, 0x60, 0x77, 0x60, 0xb0, 0x60, //
        0xf4, 0xe7, 0x00, 0xbf,
    ];
    if top_byte {
        image[0x12..0x14].copy_from_slice(&[0x09, 0x0e]);
        image[0x16..0x18].copy_from_slice(&[0x00, 0x0e]);
    }
    image.extend_from_slice(&register.to_le_bytes());
    image.extend_from_slice(&(RESULT as u32).to_le_bytes());
    image
}

/// What the loop recorded: reads at the last change, changes, last value.
fn polled(m: &Machine) -> [u64; 3] {
    [rd(m, RESULT), rd(m, RESULT + 4), rd(m, RESULT + 8)]
}

/// A loop reading `TIM2_CNT` sees every count, at any quantum.
///
/// The prescaler is 99, so the counter moves every hundred timer clocks
/// (RM0351 §31.4.14: "The counter clock frequency CK_CNT is equal to
/// fCK_PSC / (PSC[15:0] + 1)"): 9 600 counts in twenty milliseconds, of which
/// the last has not been stored when the run ends on it. The loop is about
/// nine core clocks a read, so it cannot miss one — and it did, while a read
/// was answered from where the round began: a millisecond quantum showed it
/// nineteen values.
///
/// With a DMA channel enabled that is still what this board gives — the
/// timer is on the crystal two runnables then share and its counter is read
/// where the round began — so that case is not asserted here.
#[test]
fn a_loop_polling_a_running_timer_sees_every_count_at_any_quantum() {
    let mut seen = Vec::new();
    for quantum in QUANTA_NS {
        let mut m = boot(&poll_loop((TIM2 + 0x24) as u32, false), quantum, false);
        wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 1);
        wr(&m, TIM2 + 0x28, 99); // PSC
        wr(&m, TIM2 + 0x2C, 0xffff_ffff); // ARR: TIM2 is the 32-bit one
        wr(&m, TIM2 + 0x14, 1); // EGR.UG, which is what loads the prescaler
        wr(&m, TIM2, 1); // CEN
        run_to(&mut m, 20);
        let [reads, changes, value] = polled(&m);
        assert_eq!(changes, 20 * HZ / 1_000 / 100 - 1, "quantum {quantum} ns");
        assert_eq!(value, changes, "it counts from zero: quantum {quantum} ns");
        seen.push(reads);
    }
    assert!(
        seen.iter().all(|&reads| reads == seen[0]),
        "the same reads between the same counts at every quantum: {seen:?}"
    );
}

/// A loop reading `OTG_HFNUM` sees the frame time run down at the PHY's
/// 48 MHz, at any quantum.
///
/// `HFIR` is 48 000, a one-millisecond frame, and the loop watches the top
/// byte of `FTREM` — which "Indicates the amount of time remaining in the
/// current frame, in terms of PHY clocks. This field decrements on each PHY
/// clock" (RM0351 §47.15.25) — which steps every 256 PHY clocks. A frame of 48 000 is 187.5 such steps,
/// so 188 values a frame: 3 760 changes in twenty frames, less the one the
/// run ends on.
///
/// As for the timer, and for the same reason, the case with a DMA channel
/// enabled is not asserted.
#[test]
fn a_loop_polling_the_usb_frame_timer_sees_it_run_down_at_any_quantum() {
    let mut seen = Vec::new();
    for quantum in QUANTA_NS {
        let mut m = boot(&poll_loop((OTG_FS + 0x408) as u32, true), quantum, false);
        wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1 << 12);
        wr(&m, OTG_FS + 0x404, 48_000); // HFIR
        run_to(&mut m, 20);
        let [reads, changes, _] = polled(&m);
        assert_eq!(changes, 20 * 188 - 1, "quantum {quantum} ns");
        seen.push(reads);
    }
    assert!(
        seen.iter().all(|&reads| reads == seen[0]),
        "the same reads between the same values at every quantum: {seen:?}"
    );
}
