//! Idle skipping through the STM32L4 Firewall's bus filter.
//!
//! On a board with a firewall the core's space holds nothing but the
//! firewall's `bus` window, so every load, store and fetch the core makes is a
//! call into the filter. `core::idle` confirms a loop only when every load and
//! fetch is steady and every store plain, and a device that does not say so is
//! neither — so until the filter answered those questions, no loop on such a
//! board could be skipped, with the firewall switched on or off (#87).
//!
//! Each case runs the same program on two copies of the board, idle skipping
//! off and on, in step, and after every slice requires the same cycle count,
//! program counter and whole-machine state hash — which includes the
//! firewall's own state: open or closed, how far through the call gate. Then
//! it requires the skipping copy to have skipped, which is what the filter's
//! answers bought.
//!
//! The cases are the three states a loop can run in: the firewall disabled
//! (`FWDIS` set, the state every firmware boots in), enabled and closed with
//! the loop outside every segment, and open with the loop inside the protected
//! code, entered through the call gate. One loop pushes and pops a register
//! each iteration, so its stores are judged too.
//!
//! Encodings from the ARMv7-M Architecture Reference Manual (DDI 0403); the
//! firewall's rules from ST RM0351 §4. No emulator source of any licence was
//! consulted.

#![cfg(all(
    feature = "cpu-arm-v7m",
    feature = "dev-stm32-firewall",
    feature = "dev-stm32-exti",
    feature = "dev-stm32-rcc"
))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::{ArmV7m, Engine};
use rsemu::machine::{Machine, catalog};

/// The board, which is not in the catalog and is included by path.
const BOARD: &str = include_str!("../machines/tests/stm32l4-firewall.machine");

/// The engines every case runs: the interpreter, and the translated ones the
/// build has, each held to the interpreter's hash after every slice.
#[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
const ENGINES: &[Engine] = &[Engine::Interp, Engine::Jit, Engine::JitHost];
#[cfg(not(all(feature = "cpu-arm-v7m-lift", feature = "jit")))]
const ENGINES: &[Engine] = &[Engine::Interp];

const FLASH: u32 = 0x0800_0000;
const SRAM: u32 = 0x2000_0000;
const STACK: u32 = SRAM + 0x8000;
/// The word each loop waits on; nothing ever clears it. SysTick's handler
/// counts in the word two above it.
const FLAG: u32 = SRAM + 0x4000;

/// Unprotected flash, where the outside loops live.
const OUTSIDE: u32 = FLASH + 0x400;
const SYSTICK_HANDLER: u32 = FLASH + 0x300;
const FAULT: u32 = FLASH + 0x380;

/// `SYSCFG_CFGR1`, whose bit 0 is `FWDIS` (RM0351 §9.2.2).
const CFGR1: u64 = 0x4001_0004;
/// The firewall's registers (RM0351 §4.4).
const FW: u64 = 0x4001_1c00;
/// `RCC_APB2ENR` and its `FWEN` (RM0351 §6.4.16).
const APB2ENR: u64 = 0x4002_1060;
const FWEN: u64 = 1 << 7;

/// The code segment: 0x08001000, 0x400 bytes. The non-volatile data segment:
/// 0x08002000, 0x200 bytes.
const CSSA: u32 = 0x1000;
const CSL: u32 = 0x400;
const NVDSSA: u32 = 0x2000;
const NVDSL: u32 = 0x200;
const CODE: u32 = FLASH + CSSA;

const SYST_CSR: u32 = 0xe000_e010;

/// ```text
/// 0: ldr  r6, [r1]
/// 2: cmp  r6, #0
/// 4: bne  0
/// 6: b    .
/// ```
const POLL: [u16; 4] = [0x680e, 0x2e00, 0xd1fc, 0xe7fe];

/// The same, with a register pushed and popped first: two stores and a load
/// of the stack each iteration, which leave memory as they found it.
///
/// ```text
/// 0: push {r0}
/// 2: pop  {r0}
/// 4: ldr  r6, [r1]
/// 6: cmp  r6, #0
/// 8: bne  0
/// a: b    .
/// ```
const STACKED: [u16; 6] = [0xb401, 0xbc01, 0x680e, 0x2e00, 0xd1fa, 0xe7fe];

/// What state the firewall is in while the loop runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fence {
    /// `FWDIS` still set: nothing is checked.
    Disabled,
    /// Enabled and closed; the loop is in unprotected flash.
    Closed,
    /// Enabled, and the loop is in the code segment, behind the call gate.
    Open,
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
}

fn store(m: &Machine, space: &str, addr: u64, value: u64) {
    m.space(space)
        .expect("the space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .expect("a legal store");
}

fn code(m: &Machine, at: u32, halfwords: &[u16]) {
    for (i, half) in halfwords.iter().enumerate() {
        m.space("mem")
            .expect("mem")
            .write(
                u64::from(at) + 2 * i as u64,
                Width::U16,
                u64::from(*half),
                MemAttrs::DEFAULT,
            )
            .expect("flash is RAM on this board");
    }
}

fn board(fence: Fence, program: &[u16], skip: bool, engine: Engine) -> Board {
    board_from(BOARD, fence, program, skip, 10_006, engine)
}

/// [`board`] from `source`, with SysTick reloading at `reload`.
fn board_from(
    source: &str,
    fence: Fence,
    program: &[u16],
    skip: bool,
    reload: u32,
    engine: Engine,
) -> Board {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?.with_engine(engine));
        cpu.set_idle_skip(skip);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings);
    options.realize.media.insert("firmware", vec![0u8; 0x100]);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build("stm32l4-firewall", source, &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"));
    let cpu = cores.all().pop().expect("one core");

    // Vectors at the flash alias at zero: every exception to a `b .`, SysTick
    // to a handler that counts.
    store(&machine, "mem", 0, u64::from(STACK));
    store(&machine, "mem", 4, u64::from(OUTSIDE | 1));
    for n in 2..16 {
        store(&machine, "mem", n * 4, u64::from(FAULT | 1));
    }
    store(&machine, "mem", 15 * 4, u64::from(SYSTICK_HANDLER | 1));
    code(&machine, FAULT, &[0xe7fe]);
    //     ldr  r5, [r1, #8]
    //     adds r5, #1
    //     str  r5, [r1, #8]
    //     bx   lr
    code(&machine, SYSTICK_HANDLER, &[0x688d, 0x3501, 0x608d, 0x4770]);
    store(&machine, "mem", u64::from(FLAG), 1);

    // The protected routine: the gate's three words — a dummy first word, then
    // the two the sequence fetches back to back — and the loop after them.
    let start = if fence == Fence::Open {
        code(&machine, CODE, &[0xbf00; 6]);
        code(&machine, CODE + 12, program);
        CODE + 4
    } else {
        code(&machine, OUTSIDE, program);
        OUTSIDE
    };

    if fence != Fence::Disabled {
        // RM0351 §4.3.5, over the core's own bus: the clock, the segments,
        // then `FWDIS` cleared.
        store(&machine, "cpubus", APB2ENR, FWEN);
        store(&machine, "cpubus", FW, u64::from(CSSA));
        store(&machine, "cpubus", FW + 0x04, u64::from(CSL));
        store(&machine, "cpubus", FW + 0x08, u64::from(NVDSSA));
        store(&machine, "cpubus", FW + 0x0c, u64::from(NVDSL));
        store(&machine, "cpubus", CFGR1, 0);
    }

    cpu.step();
    cpu.set_pc(start);
    cpu.set_reg(13, STACK);
    cpu.set_reg(1, FLAG);
    if fence != Fence::Open {
        // SysTick every `reload + 1` cycles: the skip has to stop short of
        // each wrap. Not in the protected code, which RM0351 §4.3.2 says must not
        // be interruptible — the handler's fetch would close the firewall.
        cpu.with_sys(|s| {
            assert!(s.write_word(SYST_CSR + 4, reload));
            assert!(s.write_word(SYST_CSR + 8, 0));
            assert!(s.write_word(SYST_CSR, 0b111));
        });
    }
    Board { machine, cpu }
}

/// Slice lengths in nanoseconds, none a multiple of another, so the two
/// copies are compared at every sort of place in a skip.
const SLICE_NS: [u64; 4] = [271_000, 1_000, 1_733_000, 97_300];
const SLICES: usize = 24;

/// Run `program` in `fence` with skipping off and on, in step; return the
/// skipping copy's skips and the SysTick count.
fn agree(fence: Fence, program: &[u16]) -> (u64, u32) {
    let mut off = board(fence, program, false, Engine::Interp);
    let mut on = board(fence, program, true, Engine::Interp);
    // The translated engines, skipping off and on, held to the interpreter.
    let mut others: Vec<(Engine, bool, Board)> = ENGINES[1..]
        .iter()
        .flat_map(|&e| {
            [
                (e, false, board(fence, program, false, e)),
                (e, true, board(fence, program, true, e)),
            ]
        })
        .collect();
    for n in 0..SLICES {
        let slice = SLICE_NS[n % SLICE_NS.len()];
        for b in [&mut off, &mut on]
            .into_iter()
            .chain(others.iter_mut().map(|(_, _, b)| b))
        {
            b.machine
                .run_for(GlobalTime::from_nanos(slice))
                .expect("it runs");
        }
        for (engine, skip, b) in &others {
            assert_eq!(
                (off.cpu.cycles(), off.cpu.pc()),
                (b.cpu.cycles(), b.cpu.pc()),
                "{fence:?}: (cycles, pc) after slice {n}, interp and {engine:?} skip {skip}"
            );
            assert_eq!(
                off.machine.state_hash().expect("deterministic"),
                b.machine.state_hash().expect("deterministic"),
                "{fence:?}: the state hash after slice {n}, interp and {engine:?} skip {skip}"
            );
            if *skip {
                assert_eq!(
                    on.cpu.idle_stats().0,
                    b.cpu.idle_stats().0,
                    "{fence:?}: {engine:?} skipped a different number of times"
                );
            }
        }
        assert_eq!(
            (off.cpu.cycles(), off.cpu.pc()),
            (on.cpu.cycles(), on.cpu.pc()),
            "{fence:?}: (cycles, pc) after slice {n}, off and on"
        );
        assert_eq!(
            off.machine.state_hash().expect("deterministic"),
            on.machine.state_hash().expect("deterministic"),
            "{fence:?}: the state hash after slice {n}"
        );
    }
    let pc = on.cpu.pc();
    assert_ne!(pc, FAULT, "{fence:?}: the core faulted");
    let lo = if fence == Fence::Open {
        CODE + 12
    } else {
        OUTSIDE
    };
    assert!(
        (lo..lo + 2 * program.len() as u32).contains(&pc),
        "{fence:?}: the core left its loop, pc {pc:#x}"
    );
    assert_eq!(off.cpu.idle_stats().0, 0, "skipping is off");
    let ticks = on
        .machine
        .space("mem")
        .expect("mem")
        .read(u64::from(FLAG + 8), Width::U32, MemAttrs::DEBUG)
        .expect("RAM") as u32;
    (on.cpu.idle_stats().0, ticks)
}

#[test]
fn a_poll_loop_behind_a_disabled_firewall_is_skipped() {
    for program in [&POLL[..], &STACKED[..]] {
        let (skips, ticks) = agree(Fence::Disabled, program);
        assert!(skips > 0, "no skips: {program:x?}");
        assert!(ticks > 0, "SysTick never ran: {program:x?}");
    }
}

#[test]
fn a_poll_loop_outside_a_closed_firewall_is_skipped() {
    for program in [&POLL[..], &STACKED[..]] {
        let (skips, ticks) = agree(Fence::Closed, program);
        assert!(skips > 0, "no skips: {program:x?}");
        assert!(ticks > 0, "SysTick never ran: {program:x?}");
    }
}

#[test]
fn a_poll_loop_inside_an_open_firewall_is_skipped_and_stays_open() {
    for program in [&POLL[..], &STACKED[..]] {
        let (skips, _) = agree(Fence::Open, program);
        assert!(skips > 0, "no skips: {program:x?}");
    }
}

/// What the filter's answers are worth, in host time per virtual second of a
/// poll loop under a 1 kHz SysTick on an 80 MHz core: skipping off and on,
/// behind the firewall and — the same board with the core given `mem`
/// directly — without it.
///
/// ```text
/// cargo test --release --test stm32l4_firewall_idle -- --ignored --nocapture
/// ```
#[test]
#[ignore = "a measurement, not a check"]
fn poll_loop_wall_time() {
    const VIRTUAL_MS: u64 = 250;
    let fast = BOARD.replace("osc msi = 4000000 Hz", "osc msi = 80000000 Hz");
    let direct = fast.replace("space         = cpubus", "space         = mem");
    assert!(
        fast != BOARD && direct != fast,
        "the board file no longer says what this edits"
    );
    for (name, source, fence) in [
        ("no firewall in the path", direct.as_str(), Fence::Disabled),
        ("firewall disabled", fast.as_str(), Fence::Disabled),
        ("firewall closed", fast.as_str(), Fence::Closed),
    ] {
        for skip in [false, true] {
            let mut b = board_from(source, fence, &POLL, skip, 79_999, Engine::Interp);
            let start = std::time::Instant::now();
            b.machine
                .run_for(GlobalTime::from_nanos(VIRTUAL_MS * 1_000_000))
                .expect("it runs");
            let wall = start.elapsed().as_secs_f64() * 1000.0 / VIRTUAL_MS as f64;
            println!(
                "{name}, skip {skip}: {wall:.3} s per virtual second, {} skips",
                b.cpu.idle_stats().0
            );
        }
    }
}
