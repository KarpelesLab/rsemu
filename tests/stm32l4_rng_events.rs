//! `st.rng` takes no scheduler round per word while nothing needs the word
//! at its instant, and nothing the guest can see moves (#125).
//!
//! A word sets `SR.DRDY` and fills `DR`, and raises the interrupt only with
//! `CR.IE` set. With `IE` clear every observer of the word is a read, which
//! catches the block up to its reader first, so the block publishes the word
//! as the tick a read next changes (`Device::next_read_change_tick`, which
//! bounds an idle skip) and not as an event a round ends at. Before #125 it
//! published every word as an event; [`Rng::set_eager_events`] keeps that
//! behaviour, and every case here runs the two in step on the `stm32l476`
//! board:
//!
//! * the same state — every device, the core, RAM, clocks and virtual time;
//!   everything in the state hash but the round-robin's position, which
//!   counts rounds — and the same core `(cycles, pc)` at every round
//!   boundary both machines share — every millisecond, the grid both
//!   schedulers plan by — with idle skipping off and on, and under each
//!   v7-M engine the build has;
//! * the same words, the same entropy meter, and a snapshot of the one
//!   loading into the other;
//! * and, counted with [`Machine::run_quantum`], a round per word for the
//!   eager block and next to none for the lazy one.
//!
//! The cases: `DRDY` polled with `IE` clear; with `IE` set from the start,
//! where both publish; with `IE` set while a word is pending, which has to
//! republish it; and the first again with a DMA channel enabled, a second
//! runnable on the core's crystal, where an access is placed at its maker's
//! position rather than at the round's start (`LazyLink::accessor_tick`).
//!
//! Register addresses and bits from ST RM0351 Rev 11 (RCC, DMA, RNG). No
//! emulator source of any licence was consulted.

#![cfg(feature = "machine-stm32l476")]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::sched::Ended;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::{ArmV7m, Engine};
use rsemu::dev::stm32::rng::Rng;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

/// The engines every case runs, each held to the interpreter.
#[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
const ENGINES: &[Engine] = &[Engine::Interp, Engine::Jit, Engine::JitHost];
#[cfg(not(all(feature = "cpu-arm-v7m-lift", feature = "jit")))]
const ENGINES: &[Engine] = &[Engine::Interp];

const RCC_AHB1ENR: u32 = 0x4002_1048;
const RCC_AHB2ENR: u32 = 0x4002_104c;
/// `DMA1EN`, with `FLASHEN` (bit 8), which `AHB1ENR` resets with.
const AHB1ENR_DMA1: u32 = 0x101;
const AHB2ENR_RNG: u32 = 1 << 18;

const DMA1_CCR1: u32 = 0x4002_0008;
const DMA1_CNDTR1: u32 = 0x4002_000c;
const DMA1_CPAR1: u32 = 0x4002_0010;
const DMA1_CMAR1: u32 = 0x4002_0014;

const RNG_CR: u32 = 0x5006_0800;
const RNG_SR: u32 = 0x5006_0804;
const RNG_DR: u32 = 0x5006_0808;
const RNGEN: u32 = 1 << 2;
const IE: u32 = 1 << 3;
const DRDY: u32 = 1 << 0;

/// The board file's RNG, and the one the gated case puts in its place: a
/// word that takes longer than the firmware's first store, and falls due
/// inside the stores after it — so that the clock is gated with it pending
/// and the eager block's event lands while it is off.
const STOCK_RNG: &str = r#"object rng  "st.rng"  { clock = hse * 8000000 / hse-hz, seed = seed }"#;
const SLOW_RNG: &str =
    r#"object rng  "st.rng"  { clock = hse * 8000000 / hse-hz, seed = seed, latency = 200 }"#;

/// SRAM1: how many bytes the firmware has logged, where it has got to, and
/// the bytes.
const COUNT: u32 = 0x2000_0100;
const PHASE: u32 = 0x2000_0104;
const LOG: u64 = 0x2000_0110;
/// Where the script says it has finished.
const DONE: u32 = 9;

/// How many words each script draws: a few milliseconds' worth at the
/// board's 8 MHz `RNG_CLK` and 4 MHz core.
const WORDS: usize = 600;

/// The operation interpreter of `tests/stm32l4_usart_brr.rs` and
/// `tests/stm32l4_steady_polls.rs`: three words an operation — 1 store,
/// 2 poll until a bit of the value is set, 3 load and log the low byte,
/// 5 poll until the value's bits are clear, 0 stop.
const INTERPRETER: [u8; 0x5c] = [
    0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, 0x14, 0xa7, 0x13, 0x4b, //
    0x07, 0xcf, 0x01, 0x28, 0x0a, 0xd0, 0x02, 0x28, 0x0a, 0xd0, 0x03, 0x28, //
    0x10, 0xd0, 0x04, 0x28, 0x15, 0xd0, 0x05, 0x28, 0x08, 0xd0, 0x06, 0x28, //
    0x15, 0xd0, 0xfe, 0xe7, 0x0a, 0x60, 0xef, 0xe7, 0x0c, 0x68, 0x14, 0x42, //
    0xfc, 0xd0, 0xeb, 0xe7, 0x0c, 0x68, 0x14, 0x42, 0xfc, 0xd1, 0xe7, 0xe7, //
    0x0c, 0x68, 0x1d, 0x68, 0x5e, 0x19, 0x34, 0x74, 0x01, 0x35, 0x1d, 0x60, //
    0xe0, 0xe7, 0x0c, 0x68, 0x01, 0x3a, 0xfc, 0xd1, 0xdc, 0xe7, 0xbf, 0x1a, //
    0xda, 0xe7, 0x00, 0xbf, 0x00, 0x01, 0x00, 0x20, //
];

#[derive(Default)]
struct Script(Vec<u8>);

impl Script {
    fn op(&mut self, op: u32, addr: u32, value: u32) -> &mut Script {
        for word in [op, addr, value] {
            self.0.extend_from_slice(&word.to_le_bytes());
        }
        self
    }

    fn write(&mut self, addr: u32, value: u32) -> &mut Script {
        self.op(1, addr, value)
    }

    fn until_set(&mut self, addr: u32, mask: u32) -> &mut Script {
        self.op(2, addr, mask)
    }

    fn take(&mut self, addr: u32) -> &mut Script {
        self.op(3, addr, 0)
    }

    fn image(&self) -> Vec<u8> {
        let mut image = INTERPRETER.to_vec();
        image.extend_from_slice(&self.0);
        image.extend_from_slice(&[0; 12]);
        image
    }
}

/// What the firmware does with `CR.IE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ie {
    /// Never set: every word is polled.
    Clear,
    /// Set with `RNGEN`.
    Set,
    /// Set after the first word is taken, with the second pending.
    Late,
}

#[derive(Debug, Clone, Copy)]
struct Case {
    ie: Ie,
    /// A DMA channel enabled first: a second runnable on the core's crystal.
    dma: bool,
    /// `RCC_AHB2ENR.RNGEN` dropped for a while with the second word pending.
    gate: bool,
}

fn firmware(case: Case) -> Script {
    let mut s = Script::default();
    if case.dma {
        // A channel that is enabled and never requested: a second runnable
        // on the core's crystal for the rest of the run.
        s.write(RCC_AHB1ENR, AHB1ENR_DMA1)
            .write(DMA1_CNDTR1, 1)
            .write(DMA1_CPAR1, 0x4000_0024)
            .write(DMA1_CMAR1, 0x2000_1000)
            .write(DMA1_CCR1, 1);
    }
    s.write(RCC_AHB2ENR, AHB2ENR_RNG);
    s.write(
        RNG_CR,
        if case.ie == Ie::Set {
            RNGEN | IE
        } else {
            RNGEN
        },
    );
    for n in 0..WORDS {
        s.until_set(RNG_SR, DRDY).take(RNG_DR);
        if n == 0 && case.ie == Ie::Late {
            // The next word is pending and, until this write, nobody's
            // event.
            s.write(RNG_CR, RNGEN | IE);
        }
        if n == 0 && case.gate {
            // No `RNG_CLK` for a dozen stores, longer than the word's wait:
            // the wait stands still, and the block has to have counted the
            // periods before each edge under the clock they had.
            s.write(RCC_AHB2ENR, 0);
            for _ in 0..12 {
                s.write(PHASE, 1);
            }
            s.write(RCC_AHB2ENR, AHB2ENR_RNG);
            // Logged after the first word: `DRDY` is still clear here, the
            // wait having stood still for as long as the clock was off.
            s.take(RNG_SR);
        }
    }
    s.write(PHASE, DONE);
    s
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
}

fn boot(case: Case, eager: bool, skip: bool, engine: Engine) -> Board {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?.with_engine(engine));
        cpu.set_idle_skip(skip);
        kept.push(&cpu);
        Ok(cpu)
    });
    options.bindings.replace("st.rng", move |props| {
        let rng = Rng::new(props)?;
        rng.set_eager_events(eager);
        Ok(Arc::new(rng))
    });
    options
        .realize
        .media
        .insert("firmware", firmware(case).image());
    let registry = catalog::registry().expect("a registry");
    let source = if case.gate {
        let source = entry.source.replace(STOCK_RNG, SLOW_RNG);
        assert!(source.contains(SLOW_RNG), "the board file's RNG line");
        source
    } else {
        entry.source.to_owned()
    };
    let machine = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let cpu = cores.all().pop().expect("one core");
    Board { machine, cpu }
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("peek {addr:#x}: {e:?}"))
}

fn done(m: &Machine) -> bool {
    peek(m, u64::from(PHASE)) == u64::from(DONE)
}

fn logged(m: &Machine) -> Vec<u8> {
    (0..peek(m, u64::from(COUNT)))
        .map(|i| {
            m.space("mem")
                .expect("mem")
                .read(LOG + i, Width::U8, MemAttrs::DEBUG)
                .expect("SRAM1") as u8
        })
        .collect()
}

/// The state hash, less the scheduler's own chunk.
///
/// That chunk carries the round-robin's position, which moves on once a
/// round, and the eager block has a round per word: the two boards agree on
/// everything else and on nothing about how many rounds it took. Virtual
/// time, the one thing in the chunk the guest's clocks run off, is compared
/// beside it ([`Machine::now`]).
fn guest_hash(m: &Machine) -> (u64, GlobalTime) {
    let bytes = m.save().expect("a snapshot");
    let name = b"machine.sched";
    let at = bytes
        .windows(name.len())
        .position(|w| w == name)
        .expect("a scheduler chunk")
        + name.len();
    // The chunk's version (`u32`), its length (`u64`), then its payload.
    let len = u64::from_le_bytes(bytes[at + 4..at + 12].try_into().expect("eight bytes"));
    let end = at + 12 + usize::try_from(len).expect("a chunk that fits");
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes[..at].iter().chain(&bytes[end..]) {
        hash = (hash ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    (hash, m.now())
}

fn meter(m: &Machine) -> (u64, u64) {
    let meter = m.entropy_meter("rng").expect("the RNG has a meter");
    (meter.draws(), meter.delivered())
}

/// The slice both machines are compared after: the board's one-millisecond
/// quantum, so every comparison falls on a round boundary both have — the
/// lazy block's rounds are a subset of the eager one's, and inside a round
/// the two have legitimately executed to different places.
const SLICE_NS: u64 = 1_000_000;

/// Run `case` eager and lazy, skipping off and on, under every engine, in
/// step to the end of its script. Returns the lazy interpreter's board.
fn agree(case: Case) -> Board {
    let mut boards: Vec<(bool, bool, Engine, Board)> = Vec::new();
    for &engine in ENGINES {
        for skip in [false, true] {
            for eager in [true, false] {
                boards.push((eager, skip, engine, boot(case, eager, skip, engine)));
            }
        }
    }
    for n in 0.. {
        assert!(n < 100, "{case:?}: the script did not finish");
        // To the grid point itself, not by a span: `run_for` sums rounded
        // spans and can stop a hair short of a point and decline the round
        // that ends on it.
        let at = GlobalTime::from_nanos((n + 1) * SLICE_NS);
        for (.., b) in &mut boards {
            b.machine.run_until(at).expect("it runs");
        }
        let (_, _, _, first) = &boards[0];
        let want = (
            first.cpu.cycles(),
            first.cpu.pc(),
            guest_hash(&first.machine),
        );
        for (eager, skip, engine, b) in &boards[1..] {
            let got = (b.cpu.cycles(), b.cpu.pc(), guest_hash(&b.machine));
            assert_eq!(
                want, got,
                "{case:?}: (cycles, pc, state) after slice {n}: eager interp without \
                 skipping, and eager {eager} {engine:?} skip {skip}"
            );
        }
        if done(&first.machine) {
            break;
        }
    }
    let (_, _, _, first) = &boards[0];
    let words = logged(&first.machine);
    assert_eq!(
        words.len(),
        WORDS + usize::from(case.gate),
        "{case:?}: every word was taken"
    );
    let drawn = meter(&first.machine);
    assert_eq!(
        drawn,
        (WORDS as u64, 4 * WORDS as u64),
        "{case:?}: the meter"
    );
    let mut lazy = None;
    for (eager, skip, engine, b) in boards {
        assert_eq!(
            logged(&b.machine),
            words,
            "{case:?}: eager {eager} {engine:?} skip {skip}"
        );
        assert_eq!(
            meter(&b.machine),
            drawn,
            "{case:?}: eager {eager} {engine:?} skip {skip}"
        );
        if !eager && !skip && engine == Engine::Interp {
            lazy = Some(b);
        }
    }
    lazy.expect("the lazy interpreter ran")
}

/// Fewer words than the script draws over its first three milliseconds,
/// which spends the first on setting up: each one a round when it is an
/// event.
const ROUNDS_IN_3_MS: u64 = 200;

/// Rounds that ended on a lazily advanced device's event, over `millis` of
/// virtual time from boot.
fn lazy_rounds(case: Case, eager: bool, millis: u64) -> (u64, u64) {
    let mut b = boot(case, eager, false, Engine::Interp);
    let end = GlobalTime::from_nanos(millis * 1_000_000);
    let (mut lazy, mut all) = (0, 0);
    while b.machine.now() < end {
        let report = b.machine.run_quantum().expect("it runs");
        all += 1;
        if report.ended == Ended::LAZY {
            lazy += 1;
        }
    }
    (lazy, all)
}

#[test]
fn a_polled_rng_takes_the_same_words_on_the_same_ticks() {
    agree(Case {
        ie: Ie::Clear,
        dma: false,
        gate: false,
    });
}

#[test]
fn a_polled_rng_takes_no_round_per_word() {
    let case = Case {
        ie: Ie::Clear,
        dma: false,
        gate: false,
    };
    let (eager, eager_all) = lazy_rounds(case, true, 3);
    let (lazy, lazy_all) = lazy_rounds(case, false, 3);
    eprintln!(
        "rounds over 3 ms: eager {eager_all} ({eager} on a device's event), \
         lazy {lazy_all} ({lazy})"
    );
    // A word every forty periods of an 8 MHz `RNG_CLK` and a few cycles of
    // polling: about ninety a millisecond once the script is drawing, every
    // one a round when eager.
    assert!(eager >= ROUNDS_IN_3_MS, "eager: {eager} of {eager_all}");
    assert!(
        lazy * 50 < eager,
        "lazy: {lazy} of {lazy_all}, eager {eager}"
    );
}

#[test]
fn an_interrupting_rng_fires_on_the_same_ticks() {
    for ie in [Ie::Set, Ie::Late] {
        agree(Case {
            ie,
            dma: false,
            gate: false,
        });
        // With `IE` set the word is an event again, round and all.
        let (eager, _) = lazy_rounds(
            Case {
                ie,
                dma: false,
                gate: false,
            },
            true,
            3,
        );
        let (lazy, _) = lazy_rounds(
            Case {
                ie,
                dma: false,
                gate: false,
            },
            false,
            3,
        );
        // Bar the words drawn before `IE` is set, which only the eager
        // block took a round for.
        let before = if ie == Ie::Late { 2 } else { 0 };
        assert!(
            lazy <= eager && eager - lazy <= before && lazy >= ROUNDS_IN_3_MS,
            "{ie:?}: a round per interrupt either way: lazy {lazy}, eager {eager}"
        );
    }
}

#[test]
fn a_polled_rng_beside_a_dma_channel_answers_where_the_core_stands() {
    // A second runnable on the core's crystal takes the core's live view
    // away: the block is caught up only to the round's start, and with no
    // event to end the round at, a word would be seen a round late. An
    // access is placed where the core stands instead.
    agree(Case {
        ie: Ie::Clear,
        dma: true,
        gate: false,
    });
}

#[test]
fn a_polled_rng_whose_clock_is_gated_mid_word_resumes_on_the_same_tick() {
    // With no event the block can stand well behind an edge of its clock
    // gate, so the edge catches it up first (`Gated::gate_enable`). On the
    // core's own crystal that is to the instant of the write; on one it
    // shares, to the round's start, as `st.tim`'s edges are placed — the
    // wire carries no writer to place it by — so that case is not here.
    let b = agree(Case {
        ie: Ie::Clear,
        dma: false,
        gate: true,
    });
    assert_eq!(
        logged(&b.machine)[1] & DRDY as u8,
        0,
        "the word came with the clock off"
    );
}

#[test]
fn a_lazy_rng_snapshot_resumes_on_an_eager_one() {
    // Nothing about when a word is published is in the snapshot, so a lazy
    // block saved with a word pending resumes on an eager one — or on a lazy
    // one — in step with the run that was not interrupted.
    let case = Case {
        ie: Ie::Clear,
        dma: false,
        gate: false,
    };
    let mut lazy = boot(case, false, false, Engine::Interp);
    // Into the run, and on to a round's end with a word pending.
    lazy.machine
        .run_until(GlobalTime::from_nanos(SLICE_NS))
        .expect("it runs");
    let rng = Arc::clone(lazy.machine.device("rng").expect("an RNG").device());
    while rng.next_read_change_tick().is_none() {
        lazy.machine.run_quantum().expect("it runs");
    }
    assert!(rng.next_event_tick().is_none(), "the word is no event");
    let snapshot = lazy.machine.save().expect("a snapshot");
    let mut eager = boot(case, true, false, Engine::Interp);
    eager.machine.load(&snapshot).expect("it loads");
    assert_eq!(
        eager.machine.save().expect("a snapshot"),
        snapshot,
        "the same bytes, eager or lazy"
    );
    for n in 2..5 {
        let at = GlobalTime::from_nanos(n * SLICE_NS);
        lazy.machine.run_until(at).expect("it runs");
        eager.machine.run_until(at).expect("it runs");
        assert_eq!(
            (lazy.cpu.cycles(), guest_hash(&lazy.machine)),
            (eager.cpu.cycles(), guest_hash(&eager.machine)),
            "at {n} ms"
        );
    }
}
