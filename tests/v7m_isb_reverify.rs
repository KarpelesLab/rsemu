//! An `ISB` makes a translated v7-M core re-check the bytes behind its
//! blocks rather than throw them all away (issue #219), and code another bus
//! master wrote is still what runs after one.
//!
//! The architecture's rule is that an `ISB` is where code written by
//! anything is fetched afresh (DDI 0403E.b A3.7.3), and a DMA controller's
//! writes reach no store watch a core keeps — so until #219 the engine
//! emptied its whole cache at every `ISB`, and a firmware that disables an
//! interrupt (`STR`, `DSB`, `ISB`) around every SPI transfer relifted its
//! whole working set twelve thousand times a second. Now each page a block
//! was lifted from is compared, at its first entry after the barrier, with
//! the bytes it was lifted from, and only a page whose bytes moved loses its
//! blocks.
//!
//! The firmware (`stm32f407`, GNU as `-mcpu=cortex-m4 -mthumb`, linked at
//! `0x0800_0000`) copies `work` into SRAM at `0x2000_1000` and then
//!
//! * **1** calls it three hundred times, with `DSB; ISB` after each call and
//!   nothing written;
//! * **2** writes a different `work` over it with the CPU, `DSB; ISB`, and
//!   calls it;
//! * **3** eight times has DMA2 stream 0 copy one `work` or the other over
//!   it, memory to memory (RM0090 §10.3.11), then `DSB; ISB` and a call;
//! * **4** calls it forever, counting, with a barrier after each call.
//!
//! ```text
//! reset @ 0x100:  ldr r4,=OUT
//!                 ldr r0,=tmpl_a; ldr r1,=CODE; ldr r2,=tmpl_end
//! copy:           ldr r3,[r0],#4; str r3,[r1],#4; cmp r0,r2; bne copy
//!                 dsb; isb
//!                 movw r8,#300; movs r9,#0
//! p1:             ldr r7,=CODE+1; blx r7; add r9,r0; dsb; isb
//!                 subs r8,#1; bne p1; str r9,[r4,#0]
//!                 ldr r0,=tmpl_b; ldr r1,=CODE; ldr r2,=tmpl_b_end
//! copy2:          ldr r3,[r0],#4; str r3,[r1],#4; cmp r0,r2; bne copy2
//!                 dsb; isb; ldr r7,=CODE+1; blx r7; str r0,[r4,#4]
//!                 movs r10,#8; movs r9,#0
//! p3:             tst r10,#1; ite eq; ldreq r0,=tmpl_a; ldrne r0,=tmpl_b
//!                 bl dma_copy; dsb; isb; ldr r7,=CODE+1; blx r7
//!                 add r9,r9,r0,lsl #1; eor r9,r9,r9,ror #5
//!                 subs r10,#1; bne p3; str r9,[r4,#8]
//! forever:        ldr r7,=CODE+1; blx r7; ldr r1,[r4,#12]; adds r1,#1
//!                 str r1,[r4,#12]; str r0,[r4,#16]; dsb; isb; b forever
//! dma_copy:       ldr r1,=DMA2; movs r2,#0; str r2,[r1,#0x10]       @ S0CR
//!                 movs r2,#0x3d; str r2,[r1,#0x08]                  @ LIFCR
//!                 str r0,[r1,#0x18]; ldr r2,=CODE; str r2,[r1,#0x1c] @ PAR, M0AR
//!                 movs r2,#4; str r2,[r1,#0x14]                     @ NDTR
//!                 movs r2,#7; str r2,[r1,#0x24]                     @ FCR
//!                 ldr r2,=0x5681; str r2,[r1,#0x10]   @ words, MINC, PINC, M2M, EN
//! wait:           ldr r2,[r1]; tst r2,#(1<<5); beq wait; bx lr      @ TCIF0
//! fault:          b fault
//! tmpl_a @ 0x1f4: movs r0,#1; movs r1,#50
//!             1:  adds r0,r0,r1; eor r0,r0,r0,ror #7; subs r1,#1; bne 1b; bx lr
//! tmpl_b @ 0x204: movs r0,#2; movs r1,#50
//!             1:  subs r0,r0,r1; eor r0,r0,r0,ror #3; subs r1,#1; bne 1b; bx lr
//! ```
//!
//! `OUT` is `0x2000_8000`, `CODE` `0x2000_1000` and `DMA2` `0x4002_6400`;
//! the stream registers and bits are RM0090 §10.5. The encodings are the
//! assembler's.

#![cfg(feature = "machine-stm32f407")]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::{Machine, catalog};

/// The image, as `(offset, halfwords)`: the vector table, then `reset`
/// through the two templates.
const IMAGE: &[(usize, &[u16])] = &[
    (
        0,
        &[
            0x0000, 0x2001, 0x0101, 0x0800, 0x01d1, 0x0800, 0x01d1, 0x0800, //
            0x01d1, 0x0800, 0x01d1, 0x0800, 0x01d1, 0x0800, 0x01d1, 0x0800, //
            0x01d1, 0x0800, 0x01d1, 0x0800, 0x01d1, 0x0800, 0x01d1, 0x0800, //
            0x01d1, 0x0800, 0x01d1, 0x0800, 0x01d1, 0x0800, 0x01d1, 0x0800, //
        ],
    ),
    (
        0x100,
        &[
            0x4c34, 0x4835, 0x4935, 0x4a36, 0xf850, 0x3b04, 0xf841, 0x3b04, //
            0x4290, 0xd1f9, 0xf3bf, 0x8f4f, 0xf3bf, 0x8f6f, 0xf240, 0x182c, //
            0xf05f, 0x0900, 0x4f2f, 0x47b8, 0x4481, 0xf3bf, 0x8f4f, 0xf3bf, //
            0x8f6f, 0xf1b8, 0x0801, 0xd1f5, 0xf8c4, 0x9000, 0x482a, 0x4927, //
            0x4a2a, 0xf850, 0x3b04, 0xf841, 0x3b04, 0x4290, 0xd1f9, 0xf3bf, //
            0x8f4f, 0xf3bf, 0x8f6f, 0x4f23, 0x47b8, 0x6060, 0xf05f, 0x0a08, //
            0xf05f, 0x0900, 0xf01a, 0x0f01, 0xbf0c, 0x481b, 0x481e, 0xf000, //
            0xf81a, 0xf3bf, 0x8f4f, 0xf3bf, 0x8f6f, 0x4f1a, 0x47b8, 0xeb09, //
            0x0940, 0xea89, 0x1979, 0xf1ba, 0x0a01, 0xd1eb, 0xf8c4, 0x9008, //
            0x4f14, 0x47b8, 0x68e1, 0x3101, 0x60e1, 0x6120, 0xf3bf, 0x8f4f, //
            0xf3bf, 0x8f6f, 0xe7f4, 0x4912, 0x2200, 0x610a, 0x223d, 0x608a, //
            0x6188, 0x4a0a, 0x61ca, 0xf05f, 0x0204, 0x614a, 0x2207, 0x624a, //
            0xf245, 0x6281, 0x610a, 0x680a, 0xf012, 0x0f20, 0xd0fb, 0x4770, //
            0xe7fe, 0x0000, 0x8000, 0x2000, 0x01f4, 0x0800, 0x1000, 0x2000, //
            0x0204, 0x0800, 0x1001, 0x2000, 0x0204, 0x0800, 0x0214, 0x0800, //
            0x6400, 0x4002, 0x2001, 0x2132, 0x1840, 0xea80, 0x10f0, 0x3901, //
            0xd1fa, 0x4770, 0x2002, 0x2132, 0x1a40, 0xea80, 0x00f0, 0x3901, //
            0xd1fa, 0x4770, //
        ],
    ),
];

/// Where the firmware stores what it computed.
const OUT: u64 = 0x2000_8000;

fn image(parts: &[(usize, &[u16])]) -> Vec<u8> {
    let len = parts
        .iter()
        .map(|(at, words)| at + 2 * words.len())
        .max()
        .unwrap_or(0);
    let mut image = vec![0u8; len];
    for (at, words) in parts {
        for (i, h) in words.iter().enumerate() {
            image[at + 2 * i..at + 2 * i + 2].copy_from_slice(&h.to_le_bytes());
        }
    }
    image
}

/// The engines this build has: the interpreter, and the translated ones.
const ENGINES: &[&str] = if cfg!(all(feature = "cpu-arm-v7m-lift", feature = "jit")) {
    &["interp", "jit", "jit-host"]
} else {
    &["interp"]
};

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
}

fn boot(board: &str, engine: &str, firmware: Vec<u8>) -> Board {
    let captured: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&captured);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    let requested = engine.to_string();
    bindings.replace("cpu.arm.v7m", move |props| {
        // The engine as named: `jit` from a machine file is the interpreter
        // (`Engine::effective`), and this is about the translated engines.
        let cpu = ArmV7m::from_props(props)?;
        #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
        let cpu = cpu.with_engine(match requested.as_str() {
            "jit" => rsemu::cpu::arm::v7m::Engine::Jit,
            "jit-host" => rsemu::cpu::arm::v7m::Engine::JitHost,
            _ => rsemu::cpu::arm::v7m::Engine::Interp,
        });
        #[cfg(not(all(feature = "cpu-arm-v7m-lift", feature = "jit")))]
        let _ = &requested;
        let cpu = Arc::new(cpu);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings);
    options
        .resolve
        .params
        .push((String::from("engine"), String::from(engine)));
    options.realize.media.insert("firmware", firmware);
    let entry = catalog::machine(board).expect("this build ships the board");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let mut cpus = captured.all();
    assert_eq!(cpus.len(), 1);
    Board {
        machine,
        cpu: cpus.remove(0),
    }
}

/// What the firmware stored: phases 1, 2 and 3, phase 4's count and its
/// last result.
fn out(m: &Machine) -> [u64; 5] {
    let mem = m.space("mem").expect("the memory space");
    core::array::from_fn(|i| {
        mem.read(OUT + 4 * i as u64, Width::U32, MemAttrs::DEBUG)
            .expect("SRAM")
    })
}

/// Slice lengths, in nanoseconds: none a multiple of the scheduler's round,
/// so the engines are compared inside rounds as well as at their ends.
const SLICE_NS: [u64; 4] = [271_000, 1_000, 1_233_000, 97_300];

/// Boot every engine, run them in lockstep for `slices` slices, and hold
/// each translated one to the interpreter's state hash, PC, cycle count and
/// results after every slice. Returns the boards, the interpreter's first.
fn lockstep(board: &str, firmware: &[u8], slices: usize) -> Vec<(&'static str, Board)> {
    let mut boards: Vec<(&str, Board)> = ENGINES
        .iter()
        .map(|&e| (e, boot(board, e, firmware.to_vec())))
        .collect();
    let mut at = 0u64;
    for n in 0..slices {
        let slice = SLICE_NS[n % SLICE_NS.len()];
        at += slice;
        for (_, b) in &mut boards {
            b.machine
                .run_for(GlobalTime::from_nanos(slice))
                .expect("it runs");
        }
        let trace = |b: &Board| {
            (
                b.cpu.pc(),
                b.cpu.cycles(),
                out(&b.machine),
                b.machine.state_hash().expect("hash"),
            )
        };
        let want = trace(&boards[0].1);
        for (engine, b) in &boards[1..] {
            assert_eq!(
                want,
                trace(b),
                "{engine} parts from the interpreter at {at} ns"
            );
        }
    }
    boards
}

#[test]
fn code_dma_and_the_cpu_rewrite_runs_after_an_isb_on_every_engine() {
    let boards = lockstep("stm32f407", &image(IMAGE), 80);
    let (_, oracle) = &boards[0];
    let [one, two, three, count, last] = out(&oracle.machine);
    assert!(one != 0 && two != 0 && three != 0, "{one} {two} {three}");
    assert!(
        count > 10,
        "the firmware did not reach its last loop: {count}"
    );
    // Phase 3's last copy (`r10 = 1`) was template B, which phase 2 ran.
    assert_eq!(last, two, "phase 4 does not run what DMA last wrote");
    #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
    for (engine, b) in &boards[1..] {
        let stats = b.cpu.jit_stats().expect("a translated core ran");
        if std::env::var("RSEMU_V7M_JIT_STATS").is_ok() {
            eprintln!("{engine}: {stats:?}");
        }
        assert!(
            stats.retired > 20 * stats.interpreted,
            "{engine} ran the firmware on the interpreter: {stats:?}"
        );
        // The CPU's own copy, and every DMA copy that changed the bytes.
        assert!(
            stats.invalidated >= 8,
            "{engine} dropped too little of what was rewritten: {stats:?}"
        );
    }
}

/// Only phase 1, for ever: `work` called with `DSB; ISB` after every call,
/// and nothing ever written over it. Every block is lifted once.
#[test]
fn an_isb_with_nothing_written_relifts_nothing() {
    // `subs r8, #1; bne p1` becomes `b p1`: phase 1 never ends.
    let mut firmware = image(IMAGE);
    let at = 0x100 + 2 * 25;
    assert_eq!(&firmware[at..at + 6], &[0xb8, 0xf1, 0x01, 0x08, 0xf5, 0xd1]);
    firmware[at..at + 6].copy_from_slice(&[0x00, 0xbf, 0x00, 0xbf, 0xf5, 0xe7]);
    let boards = lockstep("stm32f407", &firmware, 40);
    #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
    for (engine, b) in &boards[1..] {
        let stats = b.cpu.jit_stats().expect("a translated core ran");
        if std::env::var("RSEMU_V7M_JIT_STATS").is_ok() {
            eprintln!("{engine}: {stats:?}");
        }
        // The copy loop, `p1`'s pieces and `work`'s three blocks: a few
        // dozen lifts at most, against thousands of barriers.
        assert!(stats.blocks > 10_000, "{engine} hardly ran: {stats:?}");
        assert!(
            stats.lifted < 64,
            "{engine} relifted blocks no store had touched: {stats:?}"
        );
        assert_eq!(
            stats.invalidated, 0,
            "{engine} dropped blocks no store had touched: {stats:?}"
        );
    }
    let _ = boards;
}

/// What issue #219 measured, in miniature, on the `stm32h753`: a loop that
/// disables an interrupt (`STR ICER0; DSB; ISB`), polls a GPIO, calls two
/// functions on two other flash pages, re-enables it and invalidates the
/// instruction cache — three barriers a pass. Host time and the engine's
/// statistics per engine. `cargo test --release --features full --test
/// v7m_isb_reverify -- --ignored --nocapture`.
///
/// ```text
/// reset @ 0x100:  ldr r4,=0x20000100; movs r1,#1; movs r6,#0
/// loop:           ldr r0,=ICER0; str r1,[r0]; dsb; isb
///                 ldr r2,=GPIOA_IDR; movs r3,#64
/// poll:           ldr r5,[r2]; add r6,r5; subs r3,#1; bne poll
///                 bl far1; bl far2
///                 ldr r0,=ISER0; str r1,[r0]; dsb; isb
///                 ldr r0,=ICIALLU; str r1,[r0]; dsb; isb
///                 ldr r0,[r4]; adds r0,#1; str r0,[r4]; b loop
/// far1 @ 0x1000:  movs r3,#32
///             1:  add r6,r6,r3; eor r6,r6,r6,ror #5; subs r3,#1; bne 1b; bx lr
/// far2 @ 0x2000:  push {r4,lr}; movs r3,#32
///             1:  ldr r4,=0x20000140; str r6,[r4,r3,lsl #2]
///                 ldr r5,[r4,r3,lsl #2]; add r6,r5,r6,lsr #3
///                 subs r3,#1; bne 1b; pop {r4,pc}
/// ```
#[cfg(feature = "machine-stm32h753")]
#[test]
#[ignore = "a measurement, not a check"]
fn host_time() {
    const H7: &[(usize, &[u16])] = &[
        (0, &[0x0000, 0x2002, 0x0101, 0x0800]),
        (
            0x100,
            &[
                0x4c11, 0x2101, 0x2600, 0x4811, 0x6001, 0xf3bf, 0x8f4f, 0xf3bf, //
                0x8f6f, 0x4a0f, 0x2340, 0x6815, 0x442e, 0x3b01, 0xd1fb, 0xf000, //
                0xff6f, 0xf001, 0xff6d, 0x480b, 0x6001, 0xf3bf, 0x8f4f, 0xf3bf, //
                0x8f6f, 0x4809, 0x6001, 0xf3bf, 0x8f4f, 0xf3bf, 0x8f6f, 0x6820, //
                0x3001, 0x6020, 0xe7df, 0x0000, 0x0100, 0x2000, 0xe180, 0xe000, //
                0x0010, 0x5802, 0xe100, 0xe000, 0xef50, 0xe000, //
            ],
        ),
        (
            0x1000,
            &[0x2320, 0x441e, 0xea86, 0x1676, 0x3b01, 0xd1fa, 0x4770],
        ),
        (
            0x2000,
            &[
                0xb510, 0x2320, 0x4c04, 0xf844, 0x6023, 0xf854, 0x5023, 0xeb05, //
                0x06d6, 0x3b01, 0xd1f6, 0xbd10, 0x0140, 0x2000, //
            ],
        ),
    ];
    let guest_ms: u64 = std::env::var("RSEMU_ISB_MS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(200);
    for &engine in ENGINES {
        let mut b = boot("stm32h753", engine, image(H7));
        let start = std::time::Instant::now();
        b.machine
            .run_for(GlobalTime::from_nanos(guest_ms * 1_000_000))
            .expect("it runs");
        let took = start.elapsed();
        let passes = b
            .machine
            .space("mem")
            .expect("the memory space")
            .read(0x2000_0100, Width::U32, MemAttrs::DEBUG)
            .expect("DTCM");
        #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
        let stats = b.cpu.jit_stats();
        #[cfg(not(all(feature = "cpu-arm-v7m-lift", feature = "jit")))]
        let stats: Option<()> = None;
        eprintln!(
            "{engine}: {guest_ms} guest ms in {took:?}, {} cycles, {passes} passes, {stats:?}",
            b.cpu.cycles()
        );
    }
}
