//! Code run through the `stm32f469`'s boot alias with `SYSCFG_MEMRMP`
//! pointing it at SRAM — what a boot loader that copies itself into SRAM and
//! remaps does (issue #220) — comes out of every engine the same.
//!
//! The firmware starts in flash, copies a routine to `0x2000_0400`, sets
//! `MEM_MODE = 11` (SRAM1 at zero, RM0386 §9.2.1) and branches to `0x401`,
//! the routine through the alias. There it
//!
//! * **A** runs `work` — a loop of ALU, a load and a store — eight times,
//!   rewriting `work`'s `MOVS r5, #imm` through the SRAM address between
//!   calls: a block translated at zero whose bytes change at `0x2000_0472`;
//! * **B** rewrites, a hundred times, the instruction that *follows* the
//!   store in the same block, through the SRAM address;
//! * **C** sets `MEM_MODE = 00` in the middle of the routine, so the next
//!   fetch is flash's — where `work` still says `#1` — calls `work` twice,
//!   and sets `11` again;
//! * **E** calls `work` at its SRAM address, rewrites it through the alias at
//!   zero, and calls it there again: the other direction;
//! * **D** calls `work` at zero forever, counting.
//!
//! Every engine the build has runs it in lockstep with the interpreter, which
//! is the oracle (`ROADMAP.md` §0): the whole machine's state hash and what
//! the routine stored are compared after every slice. A translated core is
//! then held to having run the routine in blocks — the alias is plain SRAM
//! behind a decoder that says so (`core::space`'s `passage`), so nothing
//! about it is the interpreter's alone.
//!
//! The listing (GNU as, `-mcpu=cortex-m4 -mthumb`, linked at zero):
//!
//! ```text
//! reset @ 0x100:  ldr r0,=RCC_APB2ENR; ldr r1,[r0]; orr r1,#(1<<14); str r1,[r0]
//!                 ldr r0,=0x08000400; ldr r1,=0x20000400; ldr r2,=0x080004a0
//! copy:           ldr r3,[r0],#4; str r3,[r1],#4; cmp r0,r2; bne copy
//!                 dsb; isb; ldr r0,=SYSCFG_MEMRMP; movs r1,#3; str r1,[r0]
//!                 dsb; isb; ldr r0,=0x401; bx r0
//! routine @ 0x400: ldr r4,=0x20008000; movs r0,#0; mov.w r11,#8
//! passA:          bl work; ldr r1,=0x20000000+siteA; movw r2,#0x2502
//!                 add r2,r11; strh r2,[r1]; subs.w r11,#1; bne passA
//!                 str r0,[r4,#0]
//!                 mov.w r6,#100; ldr r1,=0x20000000+siteB
//! innerB:         and.w r2,r6,#0x7f; orr.w r2,#0x2700; strh r2,[r1]
//! siteB:          movs r7,#0; adds r0,r7; subs r6,#1; bne innerB
//!                 str r0,[r4,#4]
//!                 ldr r1,=SYSCFG_MEMRMP; movs r2,#0; str r2,[r1]
//!                 bl work; bl work; str r0,[r4,#12]
//!                 movs r2,#3; str r2,[r1]; bl work; str r0,[r4,#16]
//!                 ldr r7,=0x20000000+work+1; blx r7
//!                 ldr r1,=siteA; movw r2,#0x2533; strh r2,[r1]; blx r7
//!                 str r0,[r4,#20]
//! forever:        bl work; ldr r1,[r4,#24]; adds r1,#1; str r1,[r4,#24]; b forever
//! work @ 0x46e:   mov.w r6,#200
//! siteA @ 0x472:  movs r5,#1; adds r0,r5; eor.w r0,r0,r0,ror #7
//!                 ldr r3,[r4,#8]; add r3,r0; str r3,[r4,#8]
//!                 subs r6,#1; bne siteA; bx lr
//! ```
//!
//! `RCC_APB2ENR` is `0x4002_3844` (`SYSCFGEN`, bit 14) and `SYSCFG_MEMRMP`
//! `0x4001_3800` (`stm32f469xx.h`, cmsis-device-f4, Apache-2.0; RM0386
//! §6.3.14 and §9.2.1). The encodings are the assembler's, checked against
//! DDI 0403E.b A7.7.

#![cfg(feature = "machine-stm32f469")]

use std::sync::Arc;
use std::time::Instant;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32f469";

/// The vector table: the stack at the top of SRAM3, reset at `0x0800_0100`,
/// every other vector at a `B .` at `0x0800_0180`.
const VECTORS: &[u16] = &[
    0x0000, 0x2005, 0x0101, 0x0800, 0x0181, 0x0800, 0x0181, 0x0800, //
    0x0181, 0x0800, 0x0181, 0x0800, 0x0181, 0x0800, 0x0181, 0x0800, //
    0x0181, 0x0800, 0x0181, 0x0800, 0x0181, 0x0800, 0x0181, 0x0800, //
    0x0181, 0x0800, 0x0181, 0x0800, 0x0181, 0x0800, 0x0181, 0x0800, //
];

/// `reset`, at `0x100`, and its literal pool.
const RESET: &[u16] = &[
    0x480d, 0x6801, 0xf441, 0x4180, 0x6001, 0x480c, 0x490c, 0x4a0d, //
    0xf850, 0x3b04, 0xf841, 0x3b04, 0x4290, 0xd1f9, 0xf3bf, 0x8f4f, //
    0xf3bf, 0x8f6f, 0x4808, 0x2103, 0x6001, 0xf3bf, 0x8f4f, 0xf3bf, //
    0x8f6f, 0x4806, 0x4700, 0x0000, 0x3844, 0x4002, 0x0400, 0x0800, //
    0x0400, 0x2000, 0x04a0, 0x0800, 0x3800, 0x4001, 0x0401, 0x0000, //
];

/// `routine`, at `0x400`, through `work` and its literal pool.
const ROUTINE: &[u16] = &[
    0x4c21, 0x2000, 0xf04f, 0x0b08, 0xf000, 0xf831, 0x491f, 0xf242, //
    0x5202, 0x445a, 0x800a, 0xf1bb, 0x0b01, 0xd1f5, 0x6020, 0xf04f, //
    0x0664, 0x491b, 0xf006, 0x027f, 0xf442, 0x521c, 0x800a, 0x2700, //
    0x19c0, 0x3e01, 0xd1f6, 0x6060, 0x4916, 0x2200, 0x600a, 0xf000, //
    0xf816, 0xf000, 0xf814, 0x60e0, 0x2203, 0x600a, 0xf000, 0xf80f, //
    0x6120, 0x4f11, 0x47b8, 0x4911, 0xf242, 0x5233, 0x800a, 0x47b8, //
    0x6160, 0xf000, 0xf804, 0x69a1, 0x3101, 0x61a1, 0xe7f9, 0xf04f, //
    0x06c8, 0x2501, 0x1940, 0xea80, 0x10f0, 0x68a3, 0x4403, 0x60a3, //
    0x3e01, 0xd1f6, 0x4770, 0x0000, 0x8000, 0x2000, 0x0472, 0x2000, //
    0x042e, 0x2000, 0x3800, 0x4001, 0x046f, 0x2000, 0x0472, 0x0000, //
];

/// Where the routine stores what it computed.
const OUT: u32 = 0x2000_8000;

fn image() -> Vec<u8> {
    let mut image = vec![0u8; 0x400 + ROUTINE.len() * 2];
    for (at, words) in [(0, VECTORS), (0x100, RESET), (0x400, ROUTINE)] {
        for (i, h) in words.iter().enumerate() {
            image[at + 2 * i..at + 2 * i + 2].copy_from_slice(&h.to_le_bytes());
        }
    }
    // `fault`: `B .`.
    image[0x180..0x182].copy_from_slice(&0xe7feu16.to_le_bytes());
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

fn boot(engine: &str, firmware: Vec<u8>, qspi: Option<Vec<u8>>) -> Board {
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
    if let Some(qspi) = qspi {
        options.realize.media.insert("qspi", qspi);
    }
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let mut cpus = captured.all();
    assert_eq!(cpus.len(), 1);
    Board {
        machine,
        cpu: cpus.remove(0),
    }
}

/// What the routine stored: phases A, B, the running sum `work` keeps, C
/// in flash, C back in SRAM, E, and D's count.
fn out(m: &Machine) -> [u64; 7] {
    let mem = m.space("mem").expect("the memory space");
    core::array::from_fn(|i| {
        mem.read(u64::from(OUT) + 4 * i as u64, Width::U32, MemAttrs::DEBUG)
            .expect("SRAM")
    })
}

fn trace(b: &Board) -> (u32, u64, [u64; 7]) {
    (b.cpu.pc(), b.cpu.cycles(), out(&b.machine))
}

/// What builds an image for a media slot.
type Image = fn() -> Vec<u8>;

/// Slice lengths, in nanoseconds: none a multiple of the scheduler's round,
/// so the engines are compared inside rounds as well as at their ends.
const SLICE_NS: [u64; 4] = [271_000, 1_000, 1_233_000, 97_300];

/// Boot every engine on `firmware` (and `qspi`), run them in lockstep for
/// `slices` slices, and hold each translated one to the interpreter's state
/// hash and trace after every slice. Returns the boards, the interpreter's
/// first.
fn lockstep(
    firmware: Image,
    qspi: Option<Image>,
    slices: usize,
) -> Vec<(&'static str, Board)> {
    let mut boards: Vec<(&str, Board)> = ENGINES
        .iter()
        .map(|&e| (e, boot(e, firmware(), qspi.map(|q| q()))))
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
        let (_, oracle) = &boards[0];
        let want = (trace(oracle), oracle.machine.state_hash().expect("hash"));
        for (engine, b) in &boards[1..] {
            assert_eq!(
                want,
                (trace(b), b.machine.state_hash().expect("hash")),
                "{engine} parts from the interpreter at {at} ns"
            );
        }
    }
    boards
}

#[test]
fn code_through_the_sram_alias_is_the_interpreters_on_every_engine() {
    let boards = lockstep(image, None, 32);
    let (_, oracle) = &boards[0];
    let [a, b, _, c_flash, c_sram, e, d] = out(&oracle.machine);
    assert!(a != 0 && b != 0 && c_flash != 0 && c_sram != 0 && e != 0);
    assert!(d > 10, "the routine did not get round its last loop: {d}");
    #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
    for (engine, b) in &boards[1..] {
        let stats = b.cpu.jit_stats().expect("a translated core ran");
        if std::env::var("RSEMU_V7M_JIT_STATS").is_ok() {
            eprintln!("{engine}: {stats:?}");
        }
        // Blocks through the alias: it is plain SRAM behind a decoder that
        // says so (`core::space`'s `passage`).
        assert!(
            stats.retired > 20 * stats.interpreted,
            "{engine} ran the routine at zero on the interpreter: {stats:?}"
        );
        // And the rewrites through the other address reached them.
        assert!(
            stats.invalidated > 0,
            "{engine} dropped nothing the routine rewrote: {stats:?}"
        );
    }
}

/// The second image: a boot that maps the QUADSPI's NOR flash at
/// `0x9000_0000` and jumps there, and the code it runs from it — `work` and
/// `forever` of the listing above, at the bottom of the NOR array.
///
/// ```text
/// reset @ 0x100:  ldr r0,=RCC_AHB3ENR; ldr r1,[r0]; orr r1,#3; str r1,[r0]
///                 ldr r0,=QUADSPI; mov.w r1,#(23<<16); str r1,[r0,#4]   @ DCR.FSIZE
///                 movs r1,#1; str r1,[r0]                                @ CR.EN
///                 ldr r1,=0x0d20250b; str r1,[r0,#0x14]  @ CCR: memory-mapped 0Bh
///                 ldr r0,=0x90000001; bx r0
/// xip @ 0:        ldr r4,=0x20008000; movs r0,#0
/// forever:        bl work; ldr r1,[r4,#24]; adds r1,#1; str r1,[r4,#24]; b forever
/// work:           (as above)
/// ```
///
/// The window is the QUADSPI's own region, a device answering every fetch
/// (RM0386 §13.3.2, memory-mapped mode), so no block can run there: what it
/// measures is what a refused page costs.
fn xip_boot() -> Vec<u8> {
    const BOOT: &[u16] = &[
        0x4807, 0x6801, 0xf041, 0x0103, 0x6001, 0x4806, 0xf44f, 0x11b8, //
        0x6041, 0x2101, 0x6001, 0x4904, 0x6141, 0x4804, 0x4700, 0x0000, //
        0x3838, 0x4002, 0x1000, 0xa000, 0x250b, 0x0d20, 0x0001, 0x9000, //
    ];
    let mut image = vec![0u8; 0x100 + BOOT.len() * 2];
    image[0..4].copy_from_slice(&0x2005_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    for (i, h) in BOOT.iter().enumerate() {
        image[0x100 + 2 * i..0x102 + 2 * i].copy_from_slice(&h.to_le_bytes());
    }
    image
}

fn xip_code() -> Vec<u8> {
    const XIP: &[u16] = &[
        0x4c09, 0x2000, 0xf000, 0xf804, 0x69a1, 0x3101, 0x61a1, 0xe7f9, //
        0xf04f, 0x06c8, 0x2501, 0x1940, 0xea80, 0x10f0, 0x68a3, 0x4403, //
        0x60a3, 0x3e01, 0xd1f6, 0x4770, 0x8000, 0x2000, //
    ];
    XIP.iter().flat_map(|h| h.to_le_bytes()).collect()
}

#[test]
fn code_on_a_device_page_is_the_interpreters_on_every_engine() {
    let boards = lockstep(xip_boot, Some(xip_code), 12);
    let (_, oracle) = &boards[0];
    let [.., d] = out(&oracle.machine);
    assert!(d > 0, "the code in the NOR flash did not go round: {d}");
    #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
    for (engine, b) in &boards[1..] {
        let stats = b.cpu.jit_stats().expect("a translated core ran");
        assert!(
            stats.interpreted > stats.retired,
            "{engine} ran blocks from a device: {stats:?}"
        );
    }
}

/// What issue #220 measured: host time and the engine's statistics for a
/// stretch of guest time spent at zero, and the same for code on a page no
/// block can run on. `cargo test --release --test stm32f469_sram_remap --
/// --ignored --nocapture`.
#[test]
#[ignore = "a measurement, not a check"]
fn host_time() {
    let guest_ms: u64 = std::env::var("RSEMU_REMAP_MS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(2000);
    let cases: [(&str, Image, Option<Image>); 2] = [
        ("sram at zero", image, None),
        ("nor flash", xip_boot, Some(xip_code)),
    ];
    // `RSEMU_REMAP_ONLY=zero/jit-host` (any part of `case/engine`) narrows it,
    // for a profiler.
    let only = std::env::var("RSEMU_REMAP_ONLY").ok();
    for (case, firmware, qspi) in cases {
        for &engine in ENGINES {
            if only
                .as_deref()
                .is_some_and(|o| !format!("{case}/{engine}").contains(o))
            {
                continue;
            }
            let mut b = boot(engine, firmware(), qspi.map(|q| q()));
            let start = Instant::now();
            b.machine
                .run_for(GlobalTime::from_nanos(guest_ms * 1_000_000))
                .expect("it runs");
            let took = start.elapsed();
            let [.., d] = out(&b.machine);
            #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
            let stats = b.cpu.jit_stats();
            #[cfg(not(all(feature = "cpu-arm-v7m-lift", feature = "jit")))]
            let stats: Option<()> = None;
            eprintln!(
                "{case}, {engine}: {guest_ms} guest ms in {took:?}, {} cycles, {d} passes, \
                 {stats:?}",
                b.cpu.cycles()
            );
        }
    }
}
