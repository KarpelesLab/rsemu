//! Two Cortex-M33 cores on one crystal, and how long what one does takes to
//! reach the other: a `SEV` into the other's `WFE`, an inter-core FIFO write
//! into the other's interrupt handler, an interrupt a shared peripheral
//! raises because of one core's register write and routes to the other's
//! NVIC, a word in RAM the other is polling.
//!
//! The deterministic scheduler gives each core one turn a round, a
//! millisecond by default, so uncoupled these land at an end of the round:
//! at its start, *before* the sender acted, when the sender's turn came
//! first, and up to a round late when it came second. With the cores'
//! `interleave` property set (`core::sched::TickCursor::couple`) a core
//! that is asleep is woken on the cycle of the signal, and two cores both
//! executing are never further apart than the slice.
//!
//! Both cores' SysTicks are started together and count the one processor
//! clock, so they are one time base: the sender logs its SysTick just
//! before it signals, the receiver logs its own as soon as it notices, and
//! the difference is the latency in cycles — negative, which is to say
//! enormous modulo 2^24, when the receiver noticed before the sender acted.
//!
//! The machine is written inline: it is a statement about the seam, not a
//! board. The programs are assembled by hand (Armv8-M Architecture Reference
//! Manual, DDI 0553, for the encodings; the RP2350 datasheet §3.1 for the
//! SIO's FIFO and §12.8 for the timer). No emulator source of any licence
//! was consulted.

#![cfg(all(feature = "cpu-arm-v8m", feature = "dev-rp2350"))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = r#"
machine "rp2350-crosscore" {
  osc xosc = 12000000 Hz
  space mem { width = 32 }

  object clk_sys     "clock" { clock = xosc * 25 / 2 }
  object tick_timer0 "clock" { clock = xosc / 12 }

  object cpu0 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
    @CPU@
  }
  object cpu1 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
    @CPU@
  }

  object sram   "ram"      { size = 64K }
  object timer0 "rp.timer" { clock = tick_timer0 }
  object sio    "rp.sio"   { processors = [cpu0, cpu1] }
  map mem 0x00000000 size 64K     = sram
  map mem 0x400b0000 size 0x4000  = timer0
  map mem 0xd0000000 size 0x20000 = sio

  wire cpu0.txev -> cpu1.rxev
  wire cpu1.txev -> cpu0.rxev
  wire timer0.irq0 -> cpu0.irq0
  wire timer0.irq0 -> cpu1.irq0
  wire sio.fifo_irq0 -> cpu0.irq25
  wire sio.fifo_irq1 -> cpu1.irq25
}
"#;

/// The slice the coupled board runs two awake cores at, in cycles: what
/// `machines/rp2350a.machine` uses, two microseconds at 150 MHz.
const SLICE: u32 = 300;

const SENDER: u32 = 0x1000;
const RECEIVER: u32 = 0x2000;
const FAULT: u32 = 0x3000;
const TIMER_HANDLER: u32 = 0x3100;
const FIFO_HANDLER: u32 = 0x3200;
const SENT: u32 = 0x4000;
const SEEN: u32 = 0x5000;
const FLAG: u32 = 0x6000;

const SIO: u32 = 0xd000_0000;
const TIMER0: u32 = 0x400b_0000;
const SYST_CSR: u32 = 0xe000_e010;
const NVIC_ISER0: u32 = 0xe000_e100;
const TIMER_INTE: u64 = 0x400b_0040;

/// How many times the sender signals.
const ROUNDS: u32 = 8;

/// What the sender does to the receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Signal {
    /// `sev`, into the receiver's `rxev`.
    Sev,
    /// A write to the inter-core FIFO: `SIO_IRQ_FIFO` on the other core.
    Fifo,
    /// A write to the timer's `INTF`: an interrupt of a peripheral both
    /// cores are wired to, caused by this core and enabled on the other.
    Timer,
    /// A word stored in RAM.
    Flag,
}

/// What the receiver is doing when it arrives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Waiting {
    /// Asleep in `wfe` (for [`Signal::Sev`]) or `wfi` (for an interrupt).
    Asleep,
    /// Executing: `b .` under an interrupt, a polling loop for a flag.
    Busy,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Setup {
    /// The `interleave` property on both cores.
    coupled: bool,
    /// The `idle-skip` property on both cores.
    skip: bool,
}

const COUPLED: Setup = Setup {
    coupled: true,
    skip: true,
};

fn board(setup: Setup) -> (Machine, [Arc<ArmV7m>; 2]) {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings);
    let registry = catalog::registry().expect("a registry");
    let mut props = format!("idle-skip = {}", setup.skip);
    if setup.coupled {
        props.push_str(&format!(", interleave = {SLICE}"));
    }
    let source = BOARD.replace("@CPU@", &props);
    let machine = rsemu::machine::build("rp2350-crosscore.machine", &source, &registry, &options)
        .unwrap_or_else(|e| panic!("the fixture does not realize: {e}"));
    let all = cores.all();
    assert_eq!(all.len(), 2);
    (machine, [Arc::clone(&all[0]), Arc::clone(&all[1])])
}

fn load(cpu: &ArmV7m, addr: u32, code: &[u16]) {
    let space = cpu.space().expect("a bound core has a space");
    for (i, half) in code.iter().enumerate() {
        space
            .write_bytes(
                u64::from(addr) + 2 * i as u64,
                &half.to_le_bytes(),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .expect("RAM");
    }
}

fn word(cpu: &ArmV7m, addr: u32, value: u32) {
    cpu.space()
        .unwrap()
        .write_bytes(
            u64::from(addr),
            &value.to_le_bytes(),
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("RAM");
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("mem")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .expect("a word read") as u32
}

/// `b` from halfword `from` to halfword `to` of one program.
fn b(from: usize, to: usize) -> u16 {
    0xe000 | ((to as i32 - from as i32 - 2) as u16 & 0x7ff)
}

/// `bne` likewise.
fn bne(from: usize, to: usize) -> u16 {
    0xd100 | ((to as i32 - from as i32 - 2) as u16 & 0xff)
}

/// `beq` likewise.
fn beq(from: usize, to: usize) -> u16 {
    0xd000 | ((to as i32 - from as i32 - 2) as u16 & 0xff)
}

/// The sender: `ROUNDS` times, burn `r3` iterations, log SysTick, signal.
///
/// `r0` SIO, `r1` SysTick, `r3` the burn count, `r5` the rounds left (and
/// the value sent), `r6` the log, `r7` the timer or the flag.
fn sender(signal: Signal) -> Vec<u16> {
    let mut code = vec![
        0x1c1a,    // 0: adds r2, r3, #0
        0x3a01,    // 1: subs r2, #1
        bne(2, 1), // 2: bne  1
        0x688c,    // 3: ldr  r4, [r1, #8]     ; SYST_CVR
        0xc610,    // 4: stmia r6!, {r4}
    ];
    match signal {
        Signal::Sev => code.push(0xbf40),               // sev
        Signal::Fifo => code.push(0x6545),              // str r5, [r0, #0x54] ; FIFO_WR
        Signal::Timer => code.extend([0x2401, 0x647c]), // movs r4, #1 ; str r4, [r7, #0x44] ; INTF
        Signal::Flag => code.push(0x603d),              // str r5, [r7]
    }
    code.push(0x3d01); // subs r5, #1
    let at = code.len();
    code.push(bne(at, 0));
    code.push(0xe7fe); // b .
    code
}

/// The receiver's main program.
fn receiver(signal: Signal, waiting: Waiting) -> Vec<u16> {
    match (signal, waiting) {
        // wfe ; ldr r4, [r1, #8] ; stmia r6!, {r4} ; b 0
        (Signal::Sev, _) => vec![0xbf20, 0x688c, 0xc610, b(3, 0)],
        // 0: ldr r4, [r7] ; cmp r4, r5 ; beq 0 ; adds r5, r4, #0
        // 4: ldr r4, [r1, #8] ; stmia r6!, {r4} ; b 0
        (Signal::Flag, _) => vec![0x683c, 0x42ac, beq(2, 0), 0x1c25, 0x688c, 0xc610, b(6, 0)],
        (_, Waiting::Asleep) => vec![0xbf30, b(1, 0)], // wfi ; b 0
        (_, Waiting::Busy) => vec![0xe7fe],            // b .
    }
}

/// The board with both programs loaded and both cores about to start:
/// core `from` signalling the other `ROUNDS` times, `burn` iterations apart.
fn start(
    signal: Signal,
    waiting: Waiting,
    from: usize,
    burn: u32,
    setup: Setup,
) -> (Machine, [Arc<ArmV7m>; 2]) {
    let (machine, cpus) = board(setup);
    let (tx, rx) = (&cpus[from], &cpus[1 - from]);
    let cpu0 = &cpus[0];
    word(cpu0, 0, 0x8000);
    word(cpu0, 4, SENDER | 1);
    for n in 2..16 {
        word(cpu0, n * 4, FAULT | 1);
    }
    word(cpu0, 16 * 4, TIMER_HANDLER | 1);
    word(cpu0, (16 + 25) * 4, FIFO_HANDLER | 1);
    load(cpu0, FAULT, &[0xe7fe]);
    // The handlers log to r6, which exception entry does not stack.
    //   ldr r4, [r1, #8] ; stmia r6!, {r4} ; movs r5, #0 ; str r5, [r7, #0x44] ; bx lr
    load(
        cpu0,
        TIMER_HANDLER,
        &[0x688c, 0xc610, 0x2500, 0x647d, 0x4770],
    );
    //   ldr r4, [r1, #8] ; stmia r6!, {r4} ; ldr r5, [r0, #0x58] ; bx lr   ; FIFO_RD
    load(cpu0, FIFO_HANDLER, &[0x688c, 0xc610, 0x6d85, 0x4770]);
    load(cpu0, SENDER, &sender(signal));
    load(cpu0, RECEIVER, &receiver(signal, waiting));
    for (cpu, at, sp, log) in [(tx, SENDER, 0x8000, SENT), (rx, RECEIVER, 0x7000, SEEN)] {
        cpu.step();
        cpu.set_pc(at);
        cpu.set_reg(13, sp);
        cpu.set_reg(0, SIO);
        cpu.set_reg(1, SYST_CSR);
        cpu.set_reg(6, log);
        cpu.set_reg(7, if signal == Signal::Flag { FLAG } else { TIMER0 });
        cpu.with_sys(|s| {
            // `SYST_RVR`, `SYST_CVR`, then `SYST_CSR` = ENABLE | CLKSOURCE.
            assert!(s.write_word(SYST_CSR + 4, 0x00ff_ffff));
            assert!(s.write_word(SYST_CSR + 8, 0));
            assert!(s.write_word(SYST_CSR, 0b101));
        });
    }
    tx.set_reg(3, burn);
    tx.set_reg(5, ROUNDS);
    rx.set_reg(5, 0);
    match signal {
        Signal::Timer => {
            rx.with_sys(|s| assert!(s.write_word(NVIC_ISER0, 1)));
            // `INTS` is `(INTR | INTF) & INTE`.
            machine
                .space("mem")
                .expect("mem")
                .write(
                    TIMER_INTE,
                    Width::U32,
                    1,
                    MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
                )
                .expect("INTE");
        }
        Signal::Fifo => rx.with_sys(|s| assert!(s.write_word(NVIC_ISER0, 1 << 25))),
        Signal::Sev | Signal::Flag => {}
    }
    (machine, cpus)
}

/// Run `signal` from core `from` to the other, and return the latency of
/// each of the `ROUNDS` signals in cycles, with the machine as it ended.
fn run(
    signal: Signal,
    waiting: Waiting,
    from: usize,
    burn: u32,
    setup: Setup,
) -> (Vec<u32>, Machine) {
    let (mut machine, cpus) = start(signal, waiting, from, burn, setup);
    let tx = &cpus[from];
    // Each round is at most four cycles an iteration of the burn.
    let nanos = u64::from(ROUNDS + 1) * u64::from(burn) * 4 * 1_000 / 150 + 3_000_000;
    machine
        .run_for(GlobalTime::from_nanos(nanos))
        .expect("it runs");
    let what = format!("{signal:?} from core {from} to one {waiting:?}, {setup:?}");
    assert_eq!(tx.reg(5), 0, "{what}: the sender finished");
    // What the receiver logged. A `SEV` is logged twice: the event that
    // ends a `WFE` sleep leaves the Event Register set, so the next `WFE`
    // returns at once (DDI 0553, "WFE wake-up events").
    let per_signal = if signal == Signal::Sev { 2 } else { 1 };
    let seen: Vec<u32> = (0..ROUNDS * per_signal + 1)
        .map(|n| peek(&machine, SEEN + 4 * n))
        .take_while(|v| *v != 0)
        .collect();
    assert!(
        seen.len() <= (ROUNDS * per_signal) as usize,
        "{what}: {} wake-ups for {ROUNDS} signals",
        seen.len()
    );
    // An uncoupled board may run two signals together, or leave the last
    // one for a round that has not run; a coupled one may not.
    if setup.coupled {
        assert_eq!(seen.len(), (ROUNDS * per_signal) as usize, "{what}");
    }
    // Each signal's latency is to the first thing the receiver logged at
    // or after it — SysTick counts down — and a signal with nothing logged
    // after it was seen early or not at all, which is `u32::MAX` here.
    let latencies = (0..ROUNDS)
        .map(|n| {
            let sent = peek(&machine, SENT + 4 * n);
            if signal == Signal::Flag {
                // A poller is not *signalled*: it reads memory wherever it
                // stands, which may be behind the store. One sighting a
                // store, in order, and the difference modulo SysTick's 24
                // bits — just below 2^24 for a sighting that came first.
                return seen
                    .get(n as usize)
                    .map_or(u32::MAX, |at| sent.wrapping_sub(*at) & 0x00ff_ffff);
            }
            seen.iter()
                .filter(|at| **at <= sent)
                .map(|at| sent - at)
                .min()
                .unwrap_or(u32::MAX)
        })
        .collect();
    (latencies, machine)
}

/// Burn counts that put the signals at phases all over a round: a round is
/// 150 000 cycles and an iteration three, so these step a signal by 0.47,
/// 0.21 and 1.3 rounds each time.
const BURNS: [u32; 3] = [23_457, 10_501, 65_003];

/// Every latency of `signal` to a receiver `waiting`, from each core to the
/// other, at every burn.
fn all(signal: Signal, waiting: Waiting, setup: Setup) -> Vec<u32> {
    let mut out = Vec::new();
    for from in [0, 1] {
        for burn in BURNS {
            out.extend(run(signal, waiting, from, burn, setup).0);
        }
    }
    out
}

fn worst(latencies: &[u32]) -> u32 {
    latencies.iter().copied().max().unwrap_or(0)
}

/// Whether some signal arrived before it was sent, or a tenth of a round
/// or more after: what an uncoupled board does to most of them.
fn loose(latencies: &[u32]) -> bool {
    worst(latencies) > 15_000
}

/// The cycles from the sender's SysTick read to the receiver's that are
/// not latency: the sender's `stmia` and the signalling instruction, the
/// receiver's wake and its own read.
const OVERHEAD: u32 = 16;

/// Exception entry on top of that, and the handler's read.
const ENTRY: u32 = 24;

#[test]
fn sev_wakes_a_sleeping_core_on_its_cycle() {
    let seen = all(Signal::Sev, Waiting::Asleep, COUPLED);
    println!("sev -> wfe, coupled: {seen:?}");
    assert!(worst(&seen) <= OVERHEAD, "{seen:?}");
    let uncoupled = all(
        Signal::Sev,
        Waiting::Asleep,
        Setup {
            coupled: false,
            skip: true,
        },
    );
    println!("sev -> wfe, uncoupled: {uncoupled:?}");
    assert!(
        loose(&uncoupled),
        "this test measures nothing: {uncoupled:?}"
    );
}

#[test]
fn a_fifo_write_interrupts_a_sleeping_core_on_its_cycle() {
    let seen = all(Signal::Fifo, Waiting::Asleep, COUPLED);
    println!("fifo -> wfi, coupled: {seen:?}");
    assert!(worst(&seen) <= OVERHEAD + ENTRY, "{seen:?}");
    let uncoupled = all(
        Signal::Fifo,
        Waiting::Asleep,
        Setup {
            coupled: false,
            skip: true,
        },
    );
    println!("fifo -> wfi, uncoupled: {uncoupled:?}");
    assert!(
        loose(&uncoupled),
        "this test measures nothing: {uncoupled:?}"
    );
}

#[test]
fn a_shared_peripherals_interrupt_reaches_a_sleeping_core_on_its_cycle() {
    let seen = all(Signal::Timer, Waiting::Asleep, COUPLED);
    println!("timer INTF -> wfi, coupled: {seen:?}");
    assert!(worst(&seen) <= OVERHEAD + ENTRY, "{seen:?}");
}

/// A receiver that is executing is at most a slice from the sender, so
/// that is the bound — and no signal arrives before it was sent.
#[test]
fn a_busy_core_is_interrupted_within_a_slice() {
    for signal in [Signal::Fifo, Signal::Timer] {
        let seen = all(signal, Waiting::Busy, COUPLED);
        println!("{signal:?} -> b ., coupled: {seen:?}");
        assert!(
            worst(&seen) <= SLICE + OVERHEAD + ENTRY,
            "{signal:?}: {seen:?}"
        );
        let uncoupled = all(
            signal,
            Waiting::Busy,
            Setup {
                coupled: false,
                skip: true,
            },
        );
        println!("{signal:?} -> b ., uncoupled: {uncoupled:?}");
        assert!(
            loose(&uncoupled),
            "this test measures nothing: {uncoupled:?}"
        );
    }
}

/// What no input rule reaches: a word in RAM one core stores and the other
/// polls. The poller sees it within a slice of the store, in either
/// direction of time — it may stand up to a slice *behind* the storing
/// core when it reads, which is the price of taking turns.
#[test]
fn a_polled_flag_is_seen_within_a_slice() {
    let seen = all(Signal::Flag, Waiting::Busy, COUPLED);
    println!("flag -> poll, coupled: {seen:?}");
    for latency in seen {
        let early = 0x0100_0000u32.wrapping_sub(latency) & 0x00ff_ffff;
        assert!(
            latency <= SLICE + OVERHEAD || early <= SLICE,
            "{latency} cycles"
        );
    }
}

/// The same inputs give the same machine, and idle skipping changes only
/// what the run costs: the rounds a coupled board takes are decided by
/// machine state, not by how a core gets through a sleep.
#[test]
fn a_coupled_run_is_deterministic_and_skipping_does_not_change_it() {
    for (signal, waiting) in [
        (Signal::Sev, Waiting::Asleep),
        (Signal::Fifo, Waiting::Asleep),
        (Signal::Fifo, Waiting::Busy),
        (Signal::Timer, Waiting::Busy),
        (Signal::Flag, Waiting::Busy),
    ] {
        for from in [0, 1] {
            let (first, a) = run(signal, waiting, from, BURNS[0], COUPLED);
            let (second, b) = run(signal, waiting, from, BURNS[0], COUPLED);
            let (stepped, c) = run(
                signal,
                waiting,
                from,
                BURNS[0],
                Setup {
                    coupled: true,
                    skip: false,
                },
            );
            let hash = |m: &Machine| m.state_hash().expect("deterministic");
            assert_eq!(first, second, "{signal:?} {waiting:?} from {from}");
            assert_eq!(hash(&a), hash(&b), "{signal:?} {waiting:?} from {from}");
            assert_eq!(first, stepped, "{signal:?} {waiting:?} from {from}");
            assert_eq!(
                hash(&a),
                hash(&c),
                "{signal:?} {waiting:?} from {from}: skipping changed the machine"
            );
        }
    }
}

/// A machine restored from a snapshot goes on exactly as the one it was
/// saved from, wherever the snapshot was taken: every decision a coupled
/// round makes — who is asleep, who goes first, where it ends — is made
/// from state a snapshot carries, and what is held back or told to stop
/// lasts no longer than the round it happened in.
///
/// The snapshots fall at instants a few tens of microseconds apart that
/// drift across the rounds: with both cores awake and a slice apart, with
/// one asleep, in the rounds a signal or a core going to sleep cut short,
/// with a wake-up let go at the last close and not yet taken. After each,
/// the restored machine and the one never stopped are compared at every
/// slice for a millisecond and a half.
#[test]
fn a_coupled_machine_resumes_from_a_snapshot_taken_anywhere() {
    let hash = |m: &Machine| m.state_hash().expect("deterministic");
    for (signal, waiting, from) in [
        (Signal::Sev, Waiting::Asleep, 0),
        (Signal::Sev, Waiting::Asleep, 1),
        (Signal::Fifo, Waiting::Asleep, 1),
        (Signal::Fifo, Waiting::Busy, 0),
        (Signal::Timer, Waiting::Busy, 1),
        (Signal::Flag, Waiting::Busy, 0),
    ] {
        // A signal every 47 µs or so, so that every snapshot has some near.
        let burn = 2_357;
        let (mut straight, cpus) = start(signal, waiting, from, burn, COUPLED);
        if waiting == Waiting::Asleep && signal == Signal::Sev && from == 1 {
            // This receiver sets its own Event Register and sleeps in `wfi`
            // instead: a `SEV` then latches an edge that does not wake it,
            // which a snapshot writes as taken and a restored core never
            // had. (The scheduler is told the same of both — `parked` in
            // `cpu::arm::v7m` — but nothing on this board turns a round's
            // length into state, so this covers the path, not that rule.)
            //   sev ; wfi ; b 1
            load(&cpus[0], RECEIVER, &[0xbf40, 0xbf30, b(2, 1)]);
        }
        for n in 0..24u64 {
            let what = format!("{signal:?} to one {waiting:?} from core {from}, snapshot {n}");
            straight
                .run_for(GlobalTime::from_nanos(31_000 + 7_300 * n))
                .expect("it runs");
            let (mut resumed, _cpus) = board(COUPLED);
            resumed
                .load(&straight.save().expect("it saves"))
                .expect("it loads");
            assert_eq!(hash(&straight), hash(&resumed), "{what}: as saved");
            for later in 0..8 {
                for m in [&mut straight, &mut resumed] {
                    m.run_for(GlobalTime::from_nanos(187_300)).expect("it runs");
                }
                assert_eq!(hash(&straight), hash(&resumed), "{what}: {later} slices on");
            }
        }
    }
}
