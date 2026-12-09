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
use rsemu::core::sched::ThreadingMode;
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
    boot_under(image, quantum_ns, dma, ThreadingMode::Deterministic)
}

/// [`boot`] with the rounds run under `mode`, and two workers for a
/// dispatched one, so that the core and the DMA controller really execute
/// at once.
fn boot_under(image: &[u8], quantum_ns: u64, dma: bool, mode: ThreadingMode) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image.to_vec());
    options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
    options.realize.threading = Some(mode);
    if mode == ThreadingMode::Parallel {
        options.realize.scheduler.workers = 2;
    }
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
/// The same with a DMA channel enabled, when the timer is on the crystal
/// two runnables then share: a read is answered where the reading core
/// stands (`st.tim`'s *Where an access happens*, `LazyLink::accessor_tick`),
/// not where the round began, so the loop sees the same counts between the
/// same reads as without one.
#[test]
fn a_loop_polling_a_running_timer_sees_every_count_at_any_quantum() {
    let mut seen = Vec::new();
    for dma in [false, true] {
        for quantum in QUANTA_NS {
            let what = format!("quantum {quantum} ns, DMA channel enabled: {dma}");
            let mut m = boot(&poll_loop((TIM2 + 0x24) as u32, false), quantum, dma);
            wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 1);
            wr(&m, TIM2 + 0x28, 99); // PSC
            wr(&m, TIM2 + 0x2C, 0xffff_ffff); // ARR: TIM2 is the 32-bit one
            wr(&m, TIM2 + 0x14, 1); // EGR.UG, which is what loads the prescaler
            wr(&m, TIM2, 1); // CEN
            run_to(&mut m, 20);
            let [reads, changes, value] = polled(&m);
            assert_eq!(changes, 20 * HZ / 1_000 / 100 - 1, "{what}");
            assert_eq!(value, changes, "it counts from zero: {what}");
            seen.push(reads);
        }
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
/// Unlike the timer's, this case holds with a DMA channel enabled too: the
/// block places an access where its maker stands (`LazyHandle::writer_tick`).
/// Before it did, `FTREM` was read from where the round began — and with
/// the rounds ending on the frames, that was always a frame's first tick —
/// so at a millisecond quantum the loop saw no change at all.
#[test]
fn a_loop_polling_the_usb_frame_timer_sees_it_run_down_at_any_quantum() {
    let mut seen = Vec::new();
    for dma in [false, true] {
        for quantum in QUANTA_NS {
            let what = format!("quantum {quantum} ns, DMA channel enabled: {dma}");
            let mut m = boot(&poll_loop((OTG_FS + 0x408) as u32, true), quantum, dma);
            wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1 << 12);
            wr(&m, OTG_FS + 0x404, 48_000); // HFIR
            run_to(&mut m, 20);
            let [reads, changes, _] = polled(&m);
            assert_eq!(changes, 20 * 188 - 1, "{what}");
            seen.push(reads);
        }
    }
    assert!(
        seen.iter().all(|&reads| reads == seen[0]),
        "the same reads between the same values at every quantum: {seen:?}"
    );
}

/// What [`sof_loop`] is told the frame interval is, in PHY clocks: 1 100, a
/// frame of 22.9 µs at 48 MHz. Not a multiple of the 240 core clocks a
/// five-microsecond round holds, so frame boundaries fall inside rounds.
const SOF_FRIVL: u64 = 1_100;

/// Turn the OTG clock on, spin, set `HFIR`, then count start-of-frames:
///
/// ```text
/// 08: 4c0f       ldr  r4, =0x50000000   @ OTG_FS
/// 0a: 4e10       ldr  r6, =0x20000100
/// 0c: 4910       ldr  r1, =0x4002104c   @ RCC_AHB2ENR
/// 0e: 6808       ldr  r0, [r1]
/// 10: 2201       movs r2, #1
/// 12: 0312       lsls r2, r2, #12
/// 14: 4310       orrs r0, r2
/// 16: 6008       str  r0, [r1]          @ OTGFSEN
/// 18: 23xx       movs r3, #<delay>
/// 1a: 009b       lsls r3, r3, #2
/// 1c: 3b01 spin: subs r3, #1
/// 1e: d1fd       bne  spin
/// 20: 490c       ldr  r1, =0x50000404   @ HFIR
/// 22: 480d       ldr  r0, =1100
/// 24: 6008       str  r0, [r1]          @ FRIVL
/// 26: 6848       ldr  r0, [r1, #4]      @ HFNUM, straight after
/// 28: 6070       str  r0, [r6, #4]
/// 2a: 2500       movs r5, #0            @ reads
/// 2c: 2700       movs r7, #0            @ SOFs
/// 2e: 6960 loop: ldr  r0, [r4, #0x14]   @ GINTSTS
/// 30: 3501       adds r5, #1
/// 32: 0700       lsls r0, r0, #28       @ SOF (3) into N
/// 34: d5fb       bpl  loop
/// 36: 2008       movs r0, #8
/// 38: 6160       str  r0, [r4, #0x14]   @ write 1 to clear SOF
/// 3a: 3701       adds r7, #1
/// 3c: 6037       str  r7, [r6]          @ SOFs seen
/// 3e: 00b9       lsls r1, r7, #2
/// 40: 310c       adds r1, #12
/// 42: 5075       str  r5, [r6, r1]      @ reads made when the k-th was seen,
/// 44: e7f3       b    loop              @ at 0x20000110 + 4 (k - 1)
/// 46: bf00       nop
/// ```
fn sof_loop(delay: u8) -> Vec<u8> {
    let mut image = vec![
        0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, // SP, PC
        0x0f, 0x4c, 0x10, 0x4e, 0x10, 0x49, 0x08, 0x68, //
        0x01, 0x22, 0x12, 0x03, 0x10, 0x43, 0x08, 0x60, //
        delay, 0x23, 0x9b, 0x00, 0x01, 0x3b, 0xfd, 0xd1, //
        0x0c, 0x49, 0x0d, 0x48, 0x08, 0x60, 0x48, 0x68, //
        0x70, 0x60, 0x00, 0x25, 0x00, 0x27, 0x60, 0x69, //
        0x01, 0x35, 0x00, 0x07, 0xfb, 0xd5, 0x08, 0x20, //
        0x60, 0x61, 0x01, 0x37, 0x37, 0x60, 0xb9, 0x00, //
        0x0c, 0x31, 0x75, 0x50, 0xf3, 0xe7, 0x00, 0xbf,
    ];
    for word in [
        OTG_FS as u32,
        RESULT as u32,
        RCC_AHB2ENR as u32,
        (OTG_FS + 0x404) as u32,
        SOF_FRIVL as u32,
    ] {
        image.extend_from_slice(&word.to_le_bytes());
    }
    image
}

/// A write to `HFIR` takes effect at the instruction that made it, and the
/// start-of-frames after it come where the new interval puts them, whatever
/// the quantum, however the embedder slices the run, and whether or not a
/// DMA channel shares the core's crystal.
///
/// `FRIVL` "specifies the interval between two consecutive SOFs (FS) … This
/// field contains the number of PHY clocks that constitute the required
/// frame interval", and `FTREM` "decrements on each PHY clock. When it
/// reaches zero, this field is reloaded with the value in the Frame interval
/// register and a new SOF is transmitted on the USB" (RM0351 §47.15.24 and
/// §47.15.25). The PHY clock is 48 MHz, the core's own rate here, so a PHY
/// clock is a core clock. This model's frames fall on the multiples of the
/// interval counted from the block's tick zero (`usb.dwc2`'s *Time*); the
/// manual leaves a run-time `FRIVL` write to `RLDCTRL`, and what is tested is
/// not that policy but that it is applied at the store's tick.
///
/// The loop's store lands between ticks 1 100 and 1 200 (its `HFNUM` read
/// straight after sees `FTREM` = 1 057: 43 PHY clocks into the frame that
/// began at 1 100), so the first SOF is at 2 200 and the last one in two
/// milliseconds is at 95 700: 86 of them. The loop sees each within a few
/// core clocks, so after every slice the embedder runs, the count it has
/// stored is the number of multiples of 1 100 from 2 200 below where the
/// core stands.
///
/// With a DMA channel enabled the block was caught up only to the round's
/// start, and the store was applied there. At a five-microsecond quantum the
/// round began at 960: `FTREM` read 140, the boundary at 1 100 — before the
/// store, on a grid nothing had asked for yet — delivered an 87th SOF, and
/// every slice from the seventh on counted one too many. At the millisecond
/// quantum the round did not end on the new interval's first frame, since
/// the block had not asked to have its writes placed: the SOFs of the first
/// millisecond all landed at its close, and the loop saw 45.
#[test]
fn a_usb_frame_interval_write_lands_where_the_core_made_it() {
    const DELAY: u8 = 70;
    const MS: u64 = 2;
    const SLICE_NS: u64 = 5_000;
    const END: u64 = MS * HZ / 1_000;
    let first = 2 * SOF_FRIVL;
    // Multiples of the interval in [first, tick).
    let sofs_below = |tick: u64| -> u64 {
        if tick <= first {
            0
        } else {
            (tick - 1) / SOF_FRIVL - 1
        }
    };
    let cpu_ticks = |m: &Machine| {
        let cpu = m
            .device("cpu")
            .and_then(|d| d.domain())
            .expect("the core has a clock domain");
        m.clocks().ticks(cpu).expect("a tick count")
    };
    let mut seen = Vec::new();
    for dma in [false, true] {
        for (quantum, sliced) in [(1_000_000, false), (SLICE_NS, true)] {
            let what = format!("quantum {quantum} ns, sliced {sliced}, DMA channel enabled: {dma}");
            let mut m = boot(&sof_loop(DELAY), quantum, dma);
            if sliced {
                // An embedder's loop: a short slice, look, again. A slice
                // may return short of its span (`Machine::run_for`), so the
                // count is checked against where the core actually stands.
                let mut slices = 0;
                while cpu_ticks(&m) < END {
                    m.run_for(GlobalTime::from_nanos(SLICE_NS))
                        .expect("it runs");
                    let at = cpu_ticks(&m);
                    assert_eq!(
                        rd(&m, RESULT),
                        sofs_below(at),
                        "SOFs seen by tick {at}: {what}"
                    );
                    slices += 1;
                }
                assert!(slices >= 300, "the run was sliced: {slices} slices, {what}");
            }
            run_to(&mut m, MS);
            let sofs = rd(&m, RESULT);
            assert_eq!(sofs, sofs_below(END), "{what}");
            assert_eq!(sofs, 86, "{what}");
            assert_eq!(
                rd(&m, RESULT + 4) >> 16,
                1_057,
                "FTREM read straight after the write: {what}"
            );
            let reads: Vec<u64> = (0..sofs).map(|k| rd(&m, RESULT + 16 + 4 * k)).collect();
            seen.push((what, reads));
        }
    }
    let (reference, reads) = &seen[0];
    for (what, other) in &seen[1..] {
        assert_eq!(
            other, reads,
            "the same reads before each SOF as with {reference}: {what}"
        );
    }
}

/// Thumb halfwords, from the encodings in the ARMv7-M Architecture Reference
/// Manual (DDI 0403, A7.7).
struct Thumb(Vec<u8>);

impl Thumb {
    fn op(&mut self, halfwords: &[u16]) {
        for h in halfwords {
            self.0.extend_from_slice(&h.to_le_bytes());
        }
    }

    /// `movw rd, #lo16` then `movt rd, #hi16` (T3 and T1, A7.7.76/A7.7.79).
    fn mov32(&mut self, rd: u16, value: u32) {
        for (op, imm) in [(0xf240u16, value & 0xffff), (0xf2c0, value >> 16)] {
            let imm = imm as u16;
            self.op(&[
                op | (imm >> 11 & 1) << 10 | imm >> 12,
                (imm >> 8 & 7) << 12 | rd << 8 | (imm & 0xff),
            ]);
        }
    }

    /// `ldr rt, [rn, #off]` (T1, A7.7.42).
    fn ldr(&mut self, rt: u16, rn: u16, off: u16) {
        self.op(&[0x6800 | (off / 4) << 6 | rn << 3 | rt]);
    }

    /// `str rt, [rn, #off]` (T1, A7.7.158).
    fn str(&mut self, rt: u16, rn: u16, off: u16) {
        self.op(&[0x6000 | (off / 4) << 6 | rn << 3 | rt]);
    }

    /// `subs r2, #1 ; bne .-2`, `trips` times round.
    fn burn(&mut self, trips: u32) {
        self.mov32(2, trips);
        self.op(&[0x3a01, 0xd1fd]);
    }
}

/// Turn the OTG clock on, set `HFIR` to [`SOF_FRIVL`], then take the clock
/// away for `gap` trips of a burn loop and give it back, reading `HFNUM`
/// before, straight after and [`GATE_SPAN`] clocks after:
///
/// ```text
///         r4 = OTG_FS, r6 = RESULT, r1 = RCC_AHB2ENR, r3 = OTG_HFIR
///         ldr  r0, [r1] ; r2 = 1 << 12 ; orrs r0, r2
///         str  r0, [r1]           @ OTGFSEN set
///         mov  r7, r0 ; bics r7, r2
///         r2 = 1100 ; str r2, [r3] @ FRIVL
///         <burn 300>
///         ldr  r5, [r3, #4]       @ HFNUM before the gap
///         str  r5, [r6, #0]
///         <burn 543>              @ past the frames at 1 100 and 2 200
///         str  r7, [r1]           @ OTGFSEN clear: frames stop
///         <burn gap>
///         str  r0, [r1]           @ OTGFSEN set: frames go on
///         ldr  r5, [r3, #4]       @ HFNUM straight after
///         str  r5, [r6, #4]
///         <burn 600>
///         ldr  r5, [r3, #4]       @ HFNUM at the end
///         str  r5, [r6, #8]
///         movs r5, #1 ; str r5, [r6, #12]
///         b    .
/// ```
fn gate_loop(gap: u32) -> Vec<u8> {
    let mut t = Thumb(vec![0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08]);
    t.mov32(4, OTG_FS as u32);
    t.mov32(6, RESULT as u32);
    t.mov32(1, RCC_AHB2ENR as u32);
    t.mov32(3, (OTG_FS + 0x404) as u32);
    t.ldr(0, 1, 0);
    t.mov32(2, 1 << 12);
    t.op(&[0x4310]); // orrs r0, r2
    t.str(0, 1, 0);
    t.op(&[0x4607, 0x4397]); // mov r7, r0 ; bics r7, r2
    t.mov32(2, SOF_FRIVL as u32);
    t.str(2, 3, 0);
    t.burn(300);
    t.ldr(5, 3, 4);
    t.str(5, 6, 0);
    t.burn(543);
    t.str(7, 1, 0);
    t.burn(gap);
    t.str(0, 1, 0);
    t.ldr(5, 3, 4);
    t.str(5, 6, 4);
    t.burn(600);
    t.ldr(5, 3, 4);
    t.str(5, 6, 8);
    t.op(&[0x2501]); // movs r5, #1
    t.str(5, 6, 12);
    t.op(&[0xe7fe]); // b .
    t.0
}

/// Core clocks between [`gate_loop`]'s last two `HFNUM` reads: 600 trips of
/// a four-clock burn loop, its `movw`/`movt` and the `str` before it.
const GATE_SPAN: u64 = 2_404;

/// `(FRNUM, FTREM)` out of an `OTG_HFNUM` value (RM0351 §47.15.25).
fn hfnum(value: u64) -> (u64, u64) {
    (value & 0xffff, value >> 16)
}

/// The OTG block's clock gate stops and restarts its frames on the
/// instructions that write `RCC_AHB2ENR.OTGFSEN`, at every quantum, with a
/// DMA channel enabled as without one.
///
/// RM0351 §6.4.17: "Bit 12 OTGFSEN: OTG full speed clock enable ... 0: USB
/// OTG full speed clock disabled 1: USB OTG full speed clock enabled". With
/// the clock away no frame starts, so `FRNUM` — "This field increments when
/// a new SOF is transmitted on the USB" (§47.15.25) — counts only the frames
/// that began while the block was clocked. This model's frames fall on the
/// multiples of `FRIVL` from the block's tick zero (`usb.dwc2`'s *Time*), a
/// PHY clock is a core clock here, and so, for each length of the gap:
///
/// * before it, the block is 125 clocks into its first frame: `FRNUM` 0,
///   `FTREM` 975;
/// * straight after it, `FRNUM` is 2, the frames at 1 100 and 2 200 that
///   began before the clock went away, and none of those the gap spans;
/// * a gap 25 trips (100 clocks) longer reads `FTREM` 100 lower then;
/// * [`GATE_SPAN`] clocks later `FRNUM` has counted the multiples of 1 100
///   crossed in between, and `FTREM` is that much further on.
///
/// Gaps from 1 300 to 1 600 trips put the returning edge at every phase of
/// a five-microsecond round. The gate arrives on a wire from `st.rcc`, which
/// carries no requester. The block took neither edge before it
/// (`Dwc2::reach_input`): at the millisecond quantum a gap read as clocked,
/// four frames after the gap where there are two. Then with a channel enabled
/// (`st.dma` shares the core's crystal) catch-up alone takes the block to
/// where the round began, and at the millisecond quantum it still read six:
/// `LazyHandle::input_tick` places each edge where the store stands.
///
/// The same holds in dispatched rounds, where the block may not be moved to
/// the store while the DMA controller executes beside the core: each edge
/// is recorded there and applied when the block's catch-up reaches it.
#[test]
fn the_usb_clock_gate_stops_frames_at_the_instruction_that_moved_it() {
    let mut first_ftrem = None;
    for (step, gap) in (1_300..=1_600).step_by(25).enumerate() {
        for (dma, mode) in [
            (false, ThreadingMode::Deterministic),
            (true, ThreadingMode::Deterministic),
            (true, ThreadingMode::Parallel),
        ] {
            for quantum in QUANTA_NS {
                let what = format!(
                    "gap {gap}, quantum {quantum} ns, DMA channel enabled: {dma}, {mode:?}"
                );
                let mut m = boot_under(&gate_loop(gap), quantum, dma, mode);
                run_to(&mut m, 1);
                if mode == ThreadingMode::Parallel {
                    // Workers, so a dispatched round's runnables may execute
                    // at once and the block may not be moved to an edge.
                    // Whether two `run` calls overlapped in a given round is
                    // the host's to decide, so that is not what is asserted.
                    // A build without `std` has the `single` backend, whose
                    // pool has no threads: its dispatched rounds run inline,
                    // which takes the same recording path.
                    let pool = m.scheduler().pool().expect("a dispatching mode has a pool");
                    assert_eq!(pool.requested_workers(), 2, "the pool asked for: {what}");
                    if cfg!(feature = "std") {
                        assert!(
                            pool.workers() > 0,
                            "the rounds were dispatched to workers: {what}"
                        );
                    }
                }
                assert_eq!(rd(&m, RESULT + 12), 1, "the program finished: {what}");
                assert_eq!(hfnum(rd(&m, RESULT)), (0, 975), "before the gap: {what}");
                let (frnum, ftrem) = hfnum(rd(&m, RESULT + 4));
                assert_eq!(frnum, 2, "frames straight after the gap: {what}");
                let first = *first_ftrem.get_or_insert(ftrem);
                assert_eq!(
                    (first + SOF_FRIVL - ftrem) % SOF_FRIVL,
                    100 * step as u64 % SOF_FRIVL,
                    "FTREM straight after the gap ({ftrem}; {first} at the first): {what}"
                );
                let into = SOF_FRIVL - ftrem;
                let crossed = (into + GATE_SPAN) / SOF_FRIVL;
                let left = SOF_FRIVL - (into + GATE_SPAN) % SOF_FRIVL;
                assert_eq!(
                    hfnum(rd(&m, RESULT + 8)),
                    (frnum + crossed, left),
                    "{GATE_SPAN} clocks after the gap: {what}"
                );
            }
        }
    }
}
