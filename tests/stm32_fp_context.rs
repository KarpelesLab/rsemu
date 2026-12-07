//! The floating-point context across an exception taken between a `VCMP`
//! and its `VMRS`, on the boards the report came from (#206): the
//! `stm32f427` (Cortex-M4F) and the `stm32h743` (Cortex-M7, double
//! precision), each with `engine = "interp"`, `"jit"` and `"jit-host"`.
//!
//! The program is the built corpus's `fp-context` test
//! (`src/cpu/arm/v7m/fpcontext.S`): handlers with and without floating
//! point, nested, tail-chained, two at once, a refused lazy push, and
//! SysTick landing anywhere in a compare-and-branch loop — under every
//! `FPCCR` configuration. Here it runs from each board's flash, with its
//! NVIC, SysTick and memory map, where the unit-level corpus runs on a bare
//! core. The `engine` property is what a `.machine` file names, so it is
//! subject to `Engine::effective` (`jit` runs the interpreter, and `jit-host`
//! where the host has no backend); the translated engines themselves are held
//! to the interpreter on the same program, instruction budget by instruction
//! budget, by `conformance::built_corpus_agrees_under_the_translated_engines`.
//!
//! Like the corpus it is assembled at test time, never vendored: `clang
//! --target=thumbv7em-none-eabi` and `llvm-objcopy -O binary`. Where either
//! is missing the test says so and passes (`RSEMU_V7M_CLANG` and
//! `RSEMU_V7M_OBJCOPY` name others).

#![cfg(any(feature = "machine-stm32f427", feature = "machine-stm32h743"))]

use std::path::PathBuf;
use std::process::Command;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The test body, shared with the corpus.
const BODY: &str = include_str!("../src/cpu/arm/v7m/fpcontext.S");

/// Where the result word is: `0` while running, `1` on success, `(n << 1) | 1`
/// when check `n` fails, `0xFFFFFFFF` on an unexpected exception (whose
/// number and stacked PC are then at `LOG`).
const TOHOST: u64 = 0x2000_0000;
const LOG: u64 = 0x2000_0008;

/// The corpus prologue's contract (`cpu::arm::v7m::conformance::PROLOGUE`),
/// for an image in flash at `0x08000000`: the vector table holds absolute
/// flash addresses, so it is right whether the core fetches it through a
/// boot alias at zero (the F427) or from `0x08000000` (the H743).
/// `LSP_BAD` is the address the refused lazy push is aimed at: one nothing
/// on either board answers, which the test confirms before it runs.
const PROLOGUE: &str = r#"
    .syntax unified
    .thumb
    .cpu cortex-m4
    .text

    .equ FLASH,       0x08000000
    .equ TOHOST,      0x20000000
    .equ HANDLER_PTR, 0x20000004
    .equ LOG,         0x20000008
    .equ STACK_TOP,   0x20010000
    .equ LSP_BAD,     0xe0100000

    .word STACK_TOP
    .word FLASH + 0x201
    .rept 30
    .word FLASH + 0x81
    .endr

    .macro LOADC reg, val
    movw \reg, #((\val) & 0xffff)
    movt \reg, #(((\val) >> 16) & 0xffff)
    .endm

    .macro CHECK n, reg, val
    LOADC r12, \val
    cmp \reg, r12
    beq 9000f
    movs r0, #\n
    b fail
9000:
    .endm

    .macro CHECKF n, val
    mrs r12, apsr
    LOADC r11, 0xf8000000
    and r12, r12, r11
    LOADC r11, \val
    cmp r12, r11
    beq 9001f
    movs r0, #\n
    b fail
9001:
    .endm

    .org 0x80
vector_entry:
    LOADC r12, HANDLER_PTR
    ldr r12, [r12]
    cmp r12, #0
    beq default_handler
    bx r12

default_handler:
    mrs r0, ipsr
    LOADC r1, LOG
    str r0, [r1]
    ldr r0, [sp, #24]
    str r0, [r1, #4]
    LOADC r0, 0xffffffff
    LOADC r1, TOHOST
    str r0, [r1]
default_hang:
    b default_hang

    .org 0x200
_start:
    @ Nothing installed yet, and the coprocessor on.
    LOADC r0, HANDLER_PTR
    movs r1, #0
    str r1, [r0]
    LOADC r0, 0xe000ed88
    ldr r1, [r0]
    orr r1, r1, #0x00f00000
    str r1, [r0]
    dsb
    isb
"#;

const EPILOGUE: &str = r#"
pass:
    movs r0, #1
    b done
fail:
    lsls r0, r0, #1
    adds r0, r0, #1
done:
    LOADC r1, TOHOST
    str r0, [r1]
hang:
    b hang
"#;

fn tool(var: &str, default: &str) -> Option<String> {
    let candidate = std::env::var(var).unwrap_or_else(|_| default.to_string());
    let ok = Command::new(&candidate)
        .arg("--version")
        .output()
        .is_ok_and(|o| o.status.success());
    ok.then_some(candidate)
}

/// The flash image, or `None` (having said why) where the tools are missing.
fn image(board: &str) -> Option<Vec<u8>> {
    let (Some(clang), Some(objcopy)) = (
        tool("RSEMU_V7M_CLANG", "clang"),
        tool("RSEMU_V7M_OBJCOPY", "llvm-objcopy"),
    ) else {
        println!(
            "stm32_fp_context: no `clang` and `llvm-objcopy`, so the program was not \
             built and did not run"
        );
        return None;
    };
    let dir: PathBuf =
        std::env::temp_dir().join(format!("rsemu-fp-context-{board}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a scratch directory");
    let src = dir.join("fpcontext.S");
    let obj = dir.join("fpcontext.o");
    let bin = dir.join("fpcontext.bin");
    std::fs::write(&src, format!("{PROLOGUE}{BODY}{EPILOGUE}")).expect("the source");
    let out = Command::new(&clang)
        .args([
            "--target=thumbv7em-none-eabi",
            "-mcpu=cortex-m4",
            "-mthumb",
            "-mfpu=fpv4-sp-d16",
            "-c",
            "-o",
        ])
        .arg(&obj)
        .arg(&src)
        .output()
        .expect("clang runs");
    assert!(
        out.status.success(),
        "the program does not assemble: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    // Everything is in `.text` and position-independent but for the
    // absolute vector entries, so no link is needed: the corpus's loader,
    // which refuses any relocation, takes the same body.
    let out = Command::new(&objcopy)
        .args(["-O", "binary", "-j", ".text"])
        .arg(&obj)
        .arg(&bin)
        .output()
        .expect("llvm-objcopy runs");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let bytes = std::fs::read(&bin).expect("the image");
    let _ = std::fs::remove_dir_all(&dir);
    Some(bytes)
}

fn boot(board: &str, engine: &str, image: &[u8]) -> Machine {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_param("engine", engine.to_string());
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("something answers")
}

/// Run the program on `board` under each engine until it reports.
fn run(board: &str) {
    let Some(image) = image(board) else {
        return;
    };
    // The translated engines exist only with `cpu-arm-v7m-lift` and `jit`;
    // without them the core refuses the property (it does not fall back), so
    // a board feature alone gets the interpreter and nothing else.
    let engines: &[&str] = if cfg!(all(feature = "cpu-arm-v7m-lift", feature = "jit")) {
        &["interp", "jit", "jit-host"]
    } else {
        &["interp"]
    };
    for &engine in engines {
        let mut m = boot(board, engine, &image);
        // (f) needs an address the core's bus refuses.
        assert!(
            m.space("mem")
                .expect("the memory space")
                .write(0xe010_0000, Width::U32, 0, MemAttrs::DEFAULT)
                .is_err(),
            "{board}: LSP_BAD answers, so the refused lazy push would not be refused"
        );
        let mut result = 0;
        for _ in 0..400 {
            m.run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            result = peek(&m, TOHOST);
            if result != 0 {
                break;
            }
        }
        match result {
            1 => {}
            0 => panic!("{board} on {engine}: no result"),
            0xffff_ffff => panic!(
                "{board} on {engine}: unexpected exception {} at {:#010x}",
                peek(&m, LOG),
                peek(&m, LOG + 4)
            ),
            n => panic!("{board} on {engine}: check {} failed", n >> 1),
        }
    }
}

#[cfg(feature = "machine-stm32f427")]
#[test]
fn the_fp_context_survives_every_exception_path_on_the_stm32f427() {
    run("stm32f427");
}

#[cfg(feature = "machine-stm32h743")]
#[test]
fn the_fp_context_survives_every_exception_path_on_the_stm32h743() {
    run("stm32h743");
}
