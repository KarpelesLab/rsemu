//! Idle skipping changes what an STM32L476 firmware's status polls cost the
//! host and **nothing else** (issue #87).
//!
//! The firmware is `benches/l4_status_polls.rs`'s, which documents it: on the
//! catalog `stm32l476` at 80 MHz, with `st.firewall` enabled, it polls the RNG
//! (`SR.DRDY`), SPI1 (`SR.TXE`, `SR.BSY`, `SR.RXNE`) and UART4 (`ISR.TC`, then
//! `ISR.RXNE` until two SysTicks have passed). Each of those registers
//! answers [`MemOps::steady_read`](rsemu::core::space::MemOps::steady_read),
//! so the polls are idle loops `core::idle` may skip.
//!
//! Each case runs the same board twice, idle skipping off and on, in step,
//! a slice of guest time at a time — slices that fall inside scheduling
//! rounds as well as on them — and after every slice requires the same
//! state hash (the whole machine: core, every device, RAM, clocks,
//! scheduler) and the same trace of what the guest did (program counter,
//! cycles, and the firmware's own counters). Then it checks that the run was
//! not vacuous: the firmware went round, and the skipping machine skipped.
//!
//! The cases are the core on the memory map and behind the firewall's bus
//! filter, each workload alone and together, and UART4 in both of
//! `st.usart`'s timing models: `tick`, the catalog's, and `brr`, where a
//! frame in flight has an end the skip must stop short of.
//!
//! In a build with the ARMv7-M frontend and `jit`, every case also runs the
//! translated engines — `engine = "jit"` and `"jit-host"`, skipping off and
//! on — in the same lockstep, and holds them to the interpreter's hash and
//! trace after every slice: a block leaves where an access moved an input,
//! where SysTick pends, where the scheduler's round moved in, and where the
//! idle tracker needs the registers, or one of those columns parts company.

#![cfg(all(
    feature = "machine-stm32l476",
    feature = "dev-stm32-firewall",
    feature = "cpu-arm-v7m"
))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::{Machine, catalog};

/// The bench's firmware, as halfwords (`benches/l4_status_polls.rs` has the
/// listing it was assembled from).
const IMAGE: &[u16] = &[
    0x8000, 0x2001, 0x0053, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, 0x0047, 0x0800, //
    0x0007, 0x0000, 0xe7fe, 0xf04f, 0x5000, 0x6801, 0x3101, 0x6001, //
    0x4770, 0x484a, 0x6801, 0xf021, 0x0107, 0xf041, 0x0104, 0x6001, //
    0x4847, 0x4948, 0x60c1, 0x6801, 0xf041, 0x7180, 0x6001, 0x6801, //
    0xf011, 0x7f00, 0xd0fb, 0x6881, 0xf041, 0x0103, 0x6081, 0x6881, //
    0xf001, 0x010c, 0x290c, 0xd1fa, 0x6cc1, 0xf441, 0x2180, 0x64c1, //
    0x6d81, 0xf441, 0x2100, 0x6581, 0x6e01, 0xf241, 0x0281, 0x4311, //
    0x6601, 0x4839, 0xf44f, 0x21e0, 0x6001, 0xf44f, 0x7180, 0x6041, //
    0xf44f, 0x21e2, 0x6081, 0x60c1, 0xf44f, 0x4100, 0x6101, 0xf44f, //
    0x6180, 0x6141, 0x4831, 0x6801, 0xf021, 0x0101, 0x6001, 0x4830, //
    0x4930, 0x6041, 0x2100, 0x6081, 0x2107, 0x6001, 0x4c2e, 0x2104, //
    0x6021, 0x4d2e, 0xf241, 0x7100, 0x6069, 0xf240, 0x315c, 0x6029, //
    0x4e2b, 0x210d, 0x6031, 0xf04f, 0x5700, 0x482a, 0xf8d0, 0x8000, //
    0xf018, 0x0f01, 0xd00a, 0x2208, 0x6861, 0xf011, 0x0f01, 0xd0fb, //
    0x68a1, 0x68bb, 0x404b, 0x60bb, 0x3a01, 0xd1f5, 0xf018, 0x0f02, //
    0xd011, 0x2210, 0x68a9, 0xf011, 0x0f02, 0xd0fb, 0x732a, 0x3a01, //
    0xd1f8, 0x68a9, 0xf011, 0x0f80, 0xd1fb, 0x68a9, 0xf011, 0x0f01, //
    0xd001, 0x7b29, 0xe7f9, 0xf018, 0x0f04, 0xd013, 0x2155, 0x62b1, //
    0x69f1, 0xf011, 0x0f40, 0xd0fb, 0x683a, 0x3202, 0x69f1, 0xf011, //
    0x0f20, 0xd106, 0x6839, 0x4291, 0xd1f8, 0x68f9, 0x3101, 0x60f9, //
    0xe000, 0x6a71, 0x6879, 0x3101, 0x6079, 0xe7c1, 0x2000, 0x4002, //
    0x1000, 0x4002, 0x2801, 0x0100, 0x1c00, 0x4001, 0x0004, 0x4001, //
    0xe010, 0xe000, 0x387f, 0x0001, 0x0800, 0x5006, 0x3000, 0x4001, //
    0x4c00, 0x4000, 0x0040, 0x0800,
];

/// Where the workload bits sit in the image: 1 RNG, 2 SPI, 4 UART.
const MODE: usize = 0x40;

/// The firmware's counters: milliseconds, passes, the RNG's running XOR,
/// UART timeouts.
const COUNTERS: u32 = 0x2000_0000;

/// `UART4_BRR`.
const UART4_BRR: u64 = 0x4000_4c0c;

/// 115 200 baud off an 80 MHz kernel clock: a frame is 6 940 of them, so a
/// byte's `TC` and a reply's `RXNE` are waits of many poll iterations.
const BRR_115200: u64 = 694;

/// Where the core sits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Bus {
    /// On `mem`, beside a firewall that filters nothing.
    Mem,
    /// Behind `fw.bus`, as the part has it.
    Fw,
}

/// One case.
#[derive(Debug, Clone, Copy)]
struct Case {
    bus: Bus,
    mode: u32,
    /// UART4 under `timing = "brr"` rather than the catalog's `tick`.
    brr: bool,
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
}

/// The catalog board, with the firewall placed as the bench places it.
fn source(case: Case) -> String {
    let entry = catalog::machine("stm32l476").expect("this build ships the board");
    let mut text = entry.source.to_owned();
    if case.bus == Bus::Fw {
        let cpu = "    space         = mem\n    part          = \"cortex-m4f\"\n";
        assert!(text.contains(cpu), "the catalog board's core moved");
        text = text.replacen(
            cpu,
            "    space         = cpubus\n    part          = \"cortex-m4f\"\n",
            1,
        );
    }
    if case.brr {
        // The catalog's USARTs count characters on an 11 520 Hz tick; a timed
        // one counts kernel clocks, which on the part is `PCLK1` unless
        // `RCC_CCIPR.UART4SEL` says otherwise (RM0351 §6.4.28).
        let uart =
            "object uart4   \"st.usart\" { clock = uartclk, variant = \"f7\", port = \"uart4\" }";
        assert!(text.contains(uart), "the catalog board's UART4 moved");
        text = text.replacen(
            uart,
            "object uart4 \"st.usart\" { clock = pclk1, variant = \"f7\", port = \"uart4\", \
             timing = \"brr\" }",
            1,
        );
    }
    let end = text.rfind('}').expect("a machine block");
    let mut extra = String::from(
        "  object fw \"st.firewall\" { space = mem }\n\
         \x20 map mem 0x40011c00 size 0x24 = fw\n\
         \x20 wire syscfg.fwdis -> fw.fwdis\n\
         \x20 wire rcc.apb2en7  -> fw.clken\n\
         \x20 wire fw.reset     -> rcc.fwrst\n",
    );
    if case.bus == Bus::Fw {
        extra.push_str("  space cpubus { width = 32 }\n  map cpubus 0 size 4G = fw.bus\n");
    }
    text.insert_str(end, &extra);
    text
}

/// The engines every case runs: the interpreter, and the translated ones the
/// build has.
const ENGINES: &[&str] = if cfg!(all(feature = "cpu-arm-v7m-lift", feature = "jit")) {
    &["interp", "jit", "jit-host"]
} else {
    &["interp"]
};

fn boot(case: Case, skip: bool, engine: &str) -> Board {
    let captured: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&captured);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    let requested = engine.to_string();
    bindings.replace("cpu.arm.v7m", move |props| {
        // The engine as named, not as the property resolves it: `jit` is the
        // interpreter from a machine file (`Engine::effective`), and this
        // test is about the translated engines leaving the guest where the
        // interpreter does.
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
        cpu.set_idle_skip(skip);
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
    let mut image: Vec<u8> = IMAGE.iter().flat_map(|h| h.to_le_bytes()).collect();
    image[MODE..MODE + 4].copy_from_slice(&case.mode.to_le_bytes());
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build("stm32l476", &source(case), &registry, &options)
        .unwrap_or_else(|e| panic!("{case:?}: the board does not realize: {e}"));
    let mut cpus = captured.all();
    assert_eq!(cpus.len(), 1);
    Board {
        machine,
        cpu: cpus.remove(0),
    }
}

fn counters(m: &Machine) -> [u64; 4] {
    let mem = m.space("mem").expect("the memory space");
    [0, 4, 8, 12].map(|o| {
        mem.read(u64::from(COUNTERS + o), Width::U32, MemAttrs::DEBUG)
            .expect("SRAM")
    })
}

/// What the guest is seen to have done, after a slice.
fn trace(b: &Board) -> (u32, u64, [u64; 4]) {
    (b.cpu.pc(), b.cpu.cycles(), counters(&b.machine))
}

/// Slice lengths, in nanoseconds: none a multiple of the one-millisecond
/// round, so the machines are compared inside rounds as well as at their
/// ends, and one longer than a round.
const SLICE_NS: [u64; 4] = [271_000, 1_000, 1_233_000, 97_300];
const SLICES: usize = 24;

/// Where `BRR` is written, by slice: the firmware has the PLL up and UART4
/// enabled well before.
const BRR_AT_SLICE: usize = 4;

/// Run `case` with idle skipping off and on, in step; require the two to
/// agree after every slice. Returns how many skips the skipping core made.
fn agree(case: Case) -> u64 {
    let mut off = boot(case, false, "interp");
    let mut on = boot(case, true, "interp");
    // The translated engines, skipping off and on, held to the interpreter.
    let mut others: Vec<(&str, bool, Board)> = ENGINES[1..]
        .iter()
        .flat_map(|&e| {
            [
                (e, false, boot(case, false, e)),
                (e, true, boot(case, true, e)),
            ]
        })
        .collect();
    let mut at = 0u64;
    for n in 0..SLICES {
        if case.brr && n == BRR_AT_SLICE {
            for b in [&off, &on]
                .into_iter()
                .chain(others.iter().map(|(_, _, b)| b))
            {
                b.machine
                    .space("mem")
                    .expect("mem")
                    .write(UART4_BRR, Width::U32, BRR_115200, MemAttrs::DEFAULT)
                    .expect("BRR");
            }
        }
        let slice = SLICE_NS[n % SLICE_NS.len()];
        at += slice;
        for b in [&mut off, &mut on]
            .into_iter()
            .chain(others.iter_mut().map(|(_, _, b)| b))
        {
            b.machine
                .run_for(GlobalTime::from_nanos(slice))
                .expect("it runs");
        }
        assert_eq!(
            trace(&off),
            trace(&on),
            "{case:?}: (pc, cycles, counters) at {at} ns, off and on"
        );
        let want = off.machine.state_hash().expect("deterministic");
        assert_eq!(
            want,
            on.machine.state_hash().expect("deterministic"),
            "{case:?}: the state hash at {at} ns, slice {n}"
        );
        for (engine, skip, b) in &others {
            assert_eq!(
                trace(&off),
                trace(b),
                "{case:?}: (pc, cycles, counters) at {at} ns, interp and {engine} skip {skip}"
            );
            assert_eq!(
                want,
                b.machine.state_hash().expect("deterministic"),
                "{case:?}: the state hash at {at} ns, slice {n}, interp and {engine} skip {skip}"
            );
        }
    }
    #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
    for (engine, skip, b) in &others {
        let stats = b.cpu.jit_stats().expect("a translated core ran");
        if std::env::var("RSEMU_V7M_JIT_STATS").is_ok() {
            eprintln!("{case:?} {engine} skip {skip}: {stats:?}");
        }
        // Behind the firewall's filter too: the filter publishes the ranges
        // it lets through untouched (`core::space::passage`), so the code
        // pages outside its segments are plain memory to the fetch cache and
        // the engine admits blocks there as it does on the memory map.
        assert!(
            stats.retired > stats.interpreted,
            "{case:?}: {engine} ran nearly nothing in blocks: {stats:?}"
        );
    }
    for (engine, skip, b) in &others {
        if *skip {
            assert_eq!(
                b.cpu.idle_stats().0,
                on.cpu.idle_stats().0,
                "{case:?}: {engine} skipped a different number of times"
            );
        }
    }
    let [ms, passes, _, timeouts] = counters(&on.machine);
    assert!(
        ms >= 5,
        "{case:?}: only {ms} SysTicks — the firmware did not come up"
    );
    assert!(passes > 1, "{case:?}: the loop did not go round");
    if case.mode & 4 != 0 {
        assert!(timeouts > 0, "{case:?}: no UART reply timed out");
    }
    assert_eq!(off.cpu.idle_stats().0, 0, "skipping is off");
    on.cpu.idle_stats().0
}

fn cases(bus: Bus) -> Vec<Case> {
    let mut out: Vec<Case> = [1, 2, 4, 7]
        .into_iter()
        .map(|mode| Case {
            bus,
            mode,
            brr: false,
        })
        .collect();
    out.extend([4, 7].map(|mode| Case {
        bus,
        mode,
        brr: true,
    }));
    out
}

/// Every case on `bus`, requiring that the skipping machine skipped.
fn skip_and_agree(bus: Bus) {
    for case in cases(bus) {
        let skips = agree(case);
        // SPI1 alone is the exception, and not for want of a steady `SR`:
        // the catalog wires it (`link = "wired"`), where every `SCK` edge is
        // an event — at `PCLK/16`, one every eight cycles — so a skip has no
        // room before the next one. Its polls are steady; there is just
        // nothing between them to skip.
        if case.mode != 2 {
            assert!(skips > 0, "{case:?}: nothing was skipped");
        }
    }
}

#[test]
fn status_polls_on_the_memory_map_skip_and_change_nothing() {
    skip_and_agree(Bus::Mem);
}

#[test]
fn status_polls_behind_the_firewall_skip_and_change_nothing() {
    // The firewall's bus filter answers for what it lets through untouched
    // (`st.firewall`'s `steady_read`/`plain_write`), so the same loops are
    // skipped behind it.
    skip_and_agree(Bus::Fw);
}
