//! A timer a `riscv-virt` hart arms inside a scheduler round fires on its own
//! tick, not at the end of that round.
//!
//! A round's end is fixed before any runnable executes, from the events the
//! machine's lazily-advanced devices have at that moment. A guest write to
//! `mtimecmp` gives the CLINT an event the round was not bounded by, and the
//! CLINT drives `mtip` when it is caught up: at an access to it, or at the
//! round's close. A hart that arms its timer and then runs out of RAM touches
//! nothing that would catch the CLINT up, so before the hart asked the
//! scheduler whether an access had moved the end of its budget in
//! (`core::sched::TickCursor::settle`), the interrupt arrived wherever the
//! round happened to end — a millisecond late on the default quantum, which
//! is twenty times the interval armed here.
//!
//! The program reads `mtime`, arms `mtimecmp` 500 ticks of the 10 MHz timer
//! ahead — 50 000 cycles of the 1 GHz core — and counts in a register until
//! the interrupt. The handler records `mcycle`. The assertion is that the
//! cycle the handler runs on is the same on a quantum far shorter than the
//! interval (where the event is known when the round that holds it begins,
//! so it was always exact) and on one far longer (where it is not), and that
//! it is the interval after the arming store.
//!
//! *The RISC-V Instruction Set Manual*, Volume II, "Machine Timer Registers
//! (mtime and mtimecmp)": "A machine timer interrupt becomes pending whenever
//! mtime contains a value greater than or equal to mtimecmp". Encodings from
//! Volume I, chapter 2 and the "Zicsr" chapter.

#![cfg(feature = "machine-riscv-virt")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// Where the handler leaves its record: `[armed, seen, counted, taken]`, one
/// doubleword each, a page above the program.
const RECORD: u64 = 0x8000_1000;

/// Turns of a two-instruction spin before arming.
const SPIN: i32 = 1_234;

/// The interval armed, in ticks of the board's 10 MHz `osc rtc`.
const ALARM: i32 = 500;
/// The same interval in cycles of its 1 GHz `osc core`.
const ALARM_CYCLES: u64 = 50_000;

// Registers.
const T0: u32 = 5;
const T1: u32 = 6;
const T2: u32 = 7;
const S0: u32 = 8;
const S1: u32 = 9;
const A1: u32 = 11;
const A2: u32 = 12;
const S2: u32 = 18;

// CSRs.
const MSTATUS: u32 = 0x300;
const MIE: u32 = 0x304;
const MTVEC: u32 = 0x305;
const MCYCLE: u32 = 0xb00;

fn i_type(imm: i32, rs1: u32, funct3: u32, rd: u32, opcode: u32) -> u32 {
    ((imm as u32 & 0xfff) << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | opcode
}
fn s_type(imm: i32, rs2: u32, rs1: u32, funct3: u32, opcode: u32) -> u32 {
    let imm = imm as u32 & 0xfff;
    ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (funct3 << 12) | ((imm & 0x1f) << 7) | opcode
}
fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(imm, rs1, 0, rd, 0x13)
}
fn lui(rd: u32, imm20: u32) -> u32 {
    (imm20 << 12) | (rd << 7) | 0x37
}
fn auipc(rd: u32, imm20: u32) -> u32 {
    (imm20 << 12) | (rd << 7) | 0x17
}
fn ld(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(imm, rs1, 3, rd, 0x03)
}
fn sd(rs2: u32, rs1: u32, imm: i32) -> u32 {
    s_type(imm, rs2, rs1, 3, 0x23)
}
/// `csrrw x0, csr, rs1`.
fn csrw(csr: u32, rs1: u32) -> u32 {
    (csr << 20) | (rs1 << 15) | (1 << 12) | 0x73
}
/// `csrrs x0, csr, rs1`.
fn csrs(csr: u32, rs1: u32) -> u32 {
    (csr << 20) | (rs1 << 15) | (2 << 12) | 0x73
}
/// `csrrs rd, csr, x0`.
fn csrr(rd: u32, csr: u32) -> u32 {
    (csr << 20) | (2 << 12) | (rd << 7) | 0x73
}
/// `bne rs1, rs2, offset`, for offsets within ±4 KiB.
fn bne(rs1: u32, rs2: u32, offset: i32) -> u32 {
    let o = offset as u32;
    (((o >> 12) & 1) << 31)
        | (((o >> 5) & 0x3f) << 25)
        | (rs2 << 20)
        | (rs1 << 15)
        | (1 << 12)
        | (((o >> 1) & 0xf) << 8)
        | (((o >> 11) & 1) << 7)
        | 0x63
}
/// `jal x0, offset`, for offsets within ±1 MiB.
fn j(offset: i32) -> u32 {
    let o = offset as u32;
    (((o >> 20) & 1) << 31)
        | (((o >> 1) & 0x3ff) << 21)
        | (((o >> 11) & 1) << 20)
        | (((o >> 12) & 0xff) << 12)
        | 0x6f
}
const MRET: u32 = 0x3020_0073;

/// The program, at `0x8000_0000`, arming the timer `alarm` ticks ahead.
///
/// The arming store is the first instruction of the counting loop's block, so
/// under a translating engine it is a store *inside* a block, with the chain
/// that follows running on past the event unless the end of the budget moved
/// in under it.
fn program(alarm: i32) -> Vec<u8> {
    // Offsets are in instructions; the handler sits at a fixed slot so the
    // `mtvec` set-up does not depend on the arming sequence's length.
    const HANDLER: i32 = 32;
    let mut p = vec![
        auipc(A1, 1), // a1 = RECORD, a page above this instruction
        auipc(T0, 0), // t0 = 0x8000_0004
        addi(T0, T0, HANDLER * 4 - 4),
        csrw(MTVEC, T0),
        // Land the arming store well inside a round on either quantum: on
        // the long one, a few microseconds past the start of the first.
        addi(T0, 0, SPIN),
        addi(T0, T0, -1),
        bne(T0, 0, -4),
        lui(T1, 0x02004), // t1 = mtimecmp0
        addi(T0, 0, -1),  // disarmed, so the enables below raise nothing
        sd(T0, T1, 0),
        addi(T0, 0, 0x80), // MTIE
        csrs(MIE, T0),
        addi(T0, 0, 0x8), // MIE
        csrs(MSTATUS, T0),
        lui(A2, 0x0200c),    // a2 = 0x0200_c000
        addi(A2, A2, -8),    //    = mtime
        ld(T2, A2, 0),       // t2 = mtime
        addi(T2, T2, alarm), // the deadline
        csrr(S1, MCYCLE),    // the cycle it is armed on
        sd(T2, T1, 0),       // arm
        addi(S0, S0, 1),     // loop: count
        j(-4),
    ];
    p.resize(HANDLER as usize, addi(0, 0, 0));
    p.extend([
        csrr(S2, MCYCLE),
        sd(S1, A1, 0),
        sd(S2, A1, 8),
        sd(S0, A1, 16),
        ld(T0, A1, 24),
        addi(T0, T0, 1),
        sd(T0, A1, 24),
        addi(T0, 0, -1), // and disarm
        sd(T0, T1, 0),
        MRET,
    ]);
    // `auipc a1, 1` above is the first instruction, so it names the page
    // after the program's: RECORD.
    assert_eq!(RECORD, 0x8000_0000 + 0x1000);
    p.iter().flat_map(|w| w.to_le_bytes()).collect()
}

fn board(engine: &str, quantum_ns: u64, alarm: i32) -> Machine {
    let firmware = program(alarm);
    let entry = catalog::machine("riscv-virt").expect("this build ships riscv-virt");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("firmware", firmware.as_slice());
    for slot in ["flash0", "flash1", "disk", "initrd"] {
        options.realize.media.insert(slot, &[][..]);
    }
    options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
    let tag = format!("test.midround.{engine}.{quantum_ns}");
    for (key, value) in [
        ("ram", "16M"),
        ("engine", engine),
        ("console", &tag),
        ("power", &tag),
    ] {
        options
            .resolve
            .params
            .push((String::from(key), String::from(value)));
    }
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("riscv-virt does not build with engine={engine}: {e}"))
}

/// What the handler recorded after three milliseconds on `engine` with
/// rounds of `quantum_ns` and the timer armed `alarm` ticks ahead, and the
/// machine's state hash there.
fn fired(engine: &str, quantum_ns: u64, alarm: i32) -> (Fired, u64) {
    let mut m = board(engine, quantum_ns, alarm);
    m.run_for(GlobalTime::from_nanos(3_000_000))
        .expect("the machine runs");
    let mem = m.space("mem").expect("the memory space");
    let peek = |at: u64| {
        mem.read(RECORD + at, Width::U64, MemAttrs::DEBUG)
            .expect("a mapped doubleword")
    };
    let out = Fired {
        taken: peek(24),
        armed: peek(0),
        seen: peek(8),
        counted: peek(16),
    };
    println!(
        "-- engine {engine}, quantum {quantum_ns} ns, alarm {alarm}: taken {}, armed at \
         cycle {}, handler at cycle {} ({} after arming), {} turns counted",
        out.taken,
        out.armed,
        out.seen,
        out.seen.wrapping_sub(out.armed),
        out.counted
    );
    (out, m.state_hash().expect("a deterministic machine hashes"))
}

/// What the handler recorded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Fired {
    /// How many times it ran.
    taken: u64,
    /// `mcycle` just before the arming store.
    armed: u64,
    /// `mcycle` at the handler's first instruction.
    seen: u64,
    /// Turns of the counting loop before the interrupt.
    counted: u64,
}

fn engines() -> Vec<&'static str> {
    let mut out = vec!["interp"];
    if cfg!(all(feature = "cpu-riscv-lift", feature = "jit")) {
        out.extend(["jit", "jit-host"]);
    }
    out
}

/// The handler runs on the same cycle whatever the quantum, and that cycle is
/// the interval after the arming store.
///
/// Measured before the hart asked, under the interpreter: on the default
/// millisecond the handler ran at cycle 1 000 002 — the first instruction
/// after the round's end — against 54 902 on rounds of five microseconds, the
/// arming store having been made at cycle 4 983. The test below failed the
/// same way, at cycle 1 000 002 against 5 102.
#[test]
fn a_timer_armed_mid_round_fires_on_its_own_tick_whatever_the_quantum() {
    for engine in engines() {
        let (short, _) = fired(engine, 5_000, ALARM);
        let (long, _) = fired(engine, 1_000_000, ALARM);
        assert_eq!(short.taken, 1, "{engine}: the interrupt was taken once");
        let latency = short.seen - short.armed;
        assert!(
            (ALARM_CYCLES - 100..=ALARM_CYCLES + 100).contains(&latency),
            "{engine}: on five-microsecond rounds the handler ran {latency} cycles \
             after the arming store, not about {ALARM_CYCLES}"
        );
        assert_eq!(
            long, short,
            "{engine}: on one-millisecond rounds the timer fired elsewhere than on \
             five-microsecond ones — at the end of the round it was armed in"
        );
    }
}

/// Every engine stops on the same instruction when the end of its budget
/// moves in a few instructions ahead, inside the chain of translated blocks
/// that made the arming store.
///
/// The interval is two ticks of the timer — at most two hundred cycles — so
/// the event falls inside the run of blocks the arming store began, and a
/// translated hart that only lowered its allowance once that run returned
/// would count on past it and take the interrupt turns later than the
/// interpreter. Measured with the block's own lowering taken out
/// (`engine::Host::settled`): `jit` took it at cycle 7 034 after 512 turns,
/// the interpreter at 5 102 after 29.
#[test]
fn every_engine_stops_where_a_timer_armed_inside_a_block_fires() {
    let (want, want_hash) = fired("interp", 1_000_000, 2);
    let (short, _) = fired("interp", 5_000, 2);
    assert_eq!(want.taken, 1, "the interrupt was taken once");
    assert_eq!(want, short, "the quantum moved the interrupt");
    assert!(
        want.seen - want.armed <= 300,
        "the handler ran {} cycles after a store that armed the timer two ticks ahead",
        want.seen - want.armed
    );
    for engine in engines().into_iter().skip(1) {
        let (got, hash) = fired(engine, 1_000_000, 2);
        assert_eq!(
            got, want,
            "`engine = \"{engine}\"` took the interrupt elsewhere than the interpreter"
        );
        assert_eq!(
            hash, want_hash,
            "`engine = \"{engine}\"` and the interpreter part company where a round \
             ends at the event the hart armed"
        );
    }
}
