//! The RP2350's flash window as plain memory (`rp.qmi`, "Speed"): taken
//! exactly while a read of it could not tell, and dropped **before the next
//! instruction** when a register write makes it tellable.
//!
//! `rp.qmi`'s unit tests put every transition through the registers and look
//! at the mapping. These put them through a processor, because the promise is
//! about instructions: a core executing from RAM loads from the window, writes
//! the register that changes what the window is, and loads again — and the
//! second load, the very next instruction, has to see the change. Then the
//! one a cache could get wrong: a function executed from flash, reprogrammed
//! through direct mode by code in RAM, and executed again.
//!
//! Every case runs on two boards that differ in one thing — whether the QMI
//! was given its space and a clock, and so maps the flash, or answers every
//! access itself — and requires the same registers, the same cycle count and
//! the same faults from both. The device's own path is the oracle.
//!
//! The machine is written inline and the programs are assembled by hand
//! (Armv8-M Architecture Reference Manual, DDI 0553, for the encodings; the
//! RP2350 datasheet §12.14 and §4.4 for the registers; Winbond's W25Q data
//! sheet for the two flash commands). No emulator source of any licence was
//! consulted.

#![cfg(all(
    feature = "cpu-arm-v8m",
    feature = "dev-rp2350",
    feature = "dev-flash-spinor"
))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::space::{MemAttrs, Perms};
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = r#"
machine "rp2350-xip" {
  osc xosc = 12000000 Hz
  space mem { width = 32 }

  object clk_sys "clock" { clock = xosc * 25 / 2 }

  object cpu0 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
  }

@CPU1@
  object sram  "ram"          { size = 64K }
  object flash "flash.spinor" { size = 64K, bus = "qspi", cs = 0, image = "firmware" }
  object qmi   "rp.qmi"       { bus = "qspi"@QMI@ }

  map mem 0x00000000 size 64K        = sram
  map mem 0x10000000 size 0x04000000 = qmi.xip
  map mem 0x14000000 size 0x04000000 = qmi.xip-nocache
  map mem 0x1c000000 size 0x04000000 = qmi.xip-notrans
  map mem 0x400c8000 size 0x4000     = qmi.xip-ctrl
  map mem 0x400d0000 size 0x4000     = qmi
}
"#;

const STACK: u32 = 0x8000;
const CODE: u32 = 0x1000;
const FAULT: u32 = 0x3000;
/// Constants a program loads through `r4`.
const TABLE: u32 = 0x4000;

const XIP: u32 = 0x1000_0000;
const QMI: u32 = 0x400d_0000;
const XIP_CTRL: u32 = 0x400c_8000;

/// The flash, 64 KiB of it: a function at offset 0 and a word that names its
/// own offset everywhere else.
fn image() -> Vec<u8> {
    let mut image: Vec<u8> = (0..0x1_0000u32)
        .step_by(4)
        .flat_map(|n| (0xf1a5_0000 | n).to_le_bytes())
        .collect();
    //     movs r5, #1
    //     bx   lr
    image[..4].copy_from_slice(&[0x01, 0x25, 0x70, 0x47]);
    image
}

/// What the flash holds at `offset`, where it is not the function.
const fn flash_word(offset: u32) -> u32 {
    0xf1a5_0000 | offset
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
}

impl Board {
    /// Whether the window's first page is plain memory to a reader.
    fn mapped(&self, addr: u64) -> bool {
        self.machine
            .space("mem")
            .expect("mem")
            .direct_span(addr, 0x1000, Perms::EXEC)
            .is_some()
    }

    fn run(&mut self, nanos: u64) {
        self.machine
            .run_for(GlobalTime::from_nanos(nanos))
            .expect("it runs");
    }

    fn peek(&self, addr: u64) -> u64 {
        self.machine
            .space("mem")
            .expect("mem")
            .read(addr, Width::U32, MemAttrs::DEBUG)
            .expect("mapped")
    }
}

/// The board with `program` at [`CODE`] in RAM and `table` at [`TABLE`],
/// about to execute its first instruction with `r0` the window, `r1` the
/// QMI's registers, `r2` their XOR alias, `r4` the table, `r6` the function
/// in flash and `r3` as given. `fast` is whether the QMI may map the flash.
fn board(fast: bool, program: &[u16], table: &[u32], r3: u32) -> Board {
    board_with(fast, false, program, table, r3)
}

/// A second core on the same crystal, as an RP2350 has. It spins at the
/// fault handler's `b .` and touches nothing; what it changes is the
/// scheduler's round, which two processors on one clock share.
const SECOND_CORE: &str = r#"
  object cpu1 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
  }
"#;

/// [`board`], with or without [`SECOND_CORE`].
fn board_with(fast: bool, second: bool, program: &[u16], table: &[u32], r3: u32) -> Board {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings);
    options.realize.media.insert("firmware", image());
    let registry = catalog::registry().expect("a registry");
    let source = BOARD
        .replace(
            "@QMI@",
            if fast {
                ", clock = clk_sys, space = mem"
            } else {
                ""
            },
        )
        .replace("@CPU1@", if second { SECOND_CORE } else { "" });
    let machine = rsemu::machine::build("rp2350-xip.machine", &source, &registry, &options)
        .unwrap_or_else(|e| panic!("the fixture does not realize: {e}"));
    let mut all = cores.all();
    let cpu = all.remove(0);
    let other = all.pop();
    let space = cpu.space().expect("a bound core has a space");
    let word = |addr: u32, value: u32| {
        space
            .write_bytes(
                u64::from(addr),
                &value.to_le_bytes(),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .expect("RAM");
    };
    word(0, STACK);
    word(4, CODE | 1);
    for n in 2..16 {
        word(n * 4, FAULT | 1);
    }
    for (i, half) in program.iter().chain(&[0xe7fe]).enumerate() {
        space
            .write_bytes(
                u64::from(CODE) + 2 * i as u64,
                &half.to_le_bytes(),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .expect("RAM");
    }
    space
        .write_bytes(
            u64::from(FAULT),
            &0xe7feu16.to_le_bytes(),
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("RAM");
    for (i, value) in table.iter().enumerate() {
        word(TABLE + 4 * i as u32, *value);
    }
    if let Some(other) = other {
        other.step();
        other.set_pc(FAULT);
    }
    cpu.step();
    cpu.set_pc(CODE);
    cpu.set_reg(0, XIP);
    cpu.set_reg(1, QMI);
    cpu.set_reg(2, QMI + 0x1000);
    cpu.set_reg(3, r3);
    cpu.set_reg(4, TABLE);
    cpu.set_reg(5, 0x5555_5555);
    cpu.set_reg(6, XIP | 1);
    cpu.set_reg(7, 0x7777_7777);
    let board = Board { machine, cpu };
    assert_eq!(
        board.mapped(u64::from(XIP)),
        fast,
        "a board that gave the QMI its space starts with the flash mapped"
    );
    board
}

/// Run `program` for a millisecond on both boards and require them to end in
/// the same place. Returns the mapping board.
fn both(program: &[u16], table: &[u32], r3: u32) -> Board {
    let mut slow = board(false, program, table, r3);
    let mut fast = board(true, program, table, r3);
    for b in [&mut slow, &mut fast] {
        b.run(1_000_000);
    }
    let regs = |b: &Board| -> Vec<u32> { (0..16u8).map(|n| b.cpu.reg(n)).collect() };
    assert_eq!(
        regs(&slow),
        regs(&fast),
        "the registers, device path and mapped"
    );
    assert_eq!(slow.cpu.cycles(), fast.cpu.cycles(), "the cycle count");
    assert_eq!(slow.cpu.pc(), fast.cpu.pc());
    assert!(!slow.mapped(u64::from(XIP)), "no space, no mapping");
    fast
}

/// The end of every program: `b .` at the halfword after the last one.
fn end_of(program: &[u16]) -> u32 {
    CODE + 2 * program.len() as u32
}

#[test]
fn a_changed_atrans_is_what_the_next_instruction_reads() {
    //     ldr  r5, [r0]
    //     str  r3, [r1, #0x34]     ; ATRANS0
    //     ldr  r7, [r0]
    //     ldr  r6, [r0, #4]
    let program = [0x6805, 0x634b, 0x6807, 0x6846];
    // Sixteen sectors from the flash's third.
    let b = both(&program, &[], (0x010 << 16) | 0x002);
    assert_eq!(b.cpu.pc(), end_of(&program));
    assert_eq!(b.cpu.reg(5), 0x4770_2501, "the function, before");
    assert_eq!(
        b.cpu.reg(7),
        flash_word(0x2000),
        "translated, one instruction on"
    );
    assert_eq!(b.cpu.reg(6), flash_word(0x2004));
    // Still plain memory: a translated pane is a window onto the array at
    // another offset. The part is 64 KiB and repeats, so the span ends where
    // the array does and the device answers the rest: the repeat, and past
    // `SIZE` the fault.
    assert!(b.mapped(u64::from(XIP)));
    assert!(b.mapped(u64::from(XIP) + 0xd000));
    assert!(!b.mapped(u64::from(XIP) + 0xe000));
    assert_eq!(
        b.peek(u64::from(XIP) + 0xdffc),
        u64::from(flash_word(0xfffc))
    );
    assert_eq!(
        b.peek(u64::from(XIP) + 0xfffc),
        u64::from(flash_word(0x1ffc))
    );
    assert!(!b.mapped(u64::from(XIP) + 0x1_0000));
    // The untranslated window is not translated, mapped or not.
    assert!(b.mapped(0x1c00_0000));
    assert_eq!(b.peek(0x1c00_0008), u64::from(flash_word(8)));
}

/// The boot ROM launching an image from a partition: it writes `ATRANS0` to
/// roll the partition to the start of the window and reads the image's
/// vector table through it. On a board with two processors on one crystal
/// the scheduler ends the writer's round at an event only if the event is
/// placed where the *writer* stands, and this device's used to be placed
/// where the round began: the write ran on to the end of the round with the
/// old pane still mapped, and the ROM loaded a stack pointer from the
/// partition table at the start of the flash.
#[test]
fn a_changed_atrans_is_what_the_next_instruction_reads_beside_a_second_core() {
    //     ldr  r5, [r0]
    //     str  r3, [r1, #0x34]     ; ATRANS0
    //     ldr  r7, [r0]
    //     ldr  r6, [r0, #4]
    let program = [0x6805, 0x634b, 0x6807, 0x6846];
    let r3 = (0x010 << 16) | 0x002;
    let mut slow = board_with(false, true, &program, &[], r3);
    let mut fast = board_with(true, true, &program, &[], r3);
    for b in [&mut slow, &mut fast] {
        b.run(1_000_000);
    }
    for b in [&slow, &fast] {
        assert_eq!(b.cpu.pc(), end_of(&program));
        assert_eq!(b.cpu.reg(5), 0x4770_2501, "the function, before");
        assert_eq!(
            b.cpu.reg(7),
            flash_word(0x2000),
            "translated, one instruction on"
        );
        assert_eq!(b.cpu.reg(6), flash_word(0x2004));
    }
    assert_eq!(slow.cpu.cycles(), fast.cpu.cycles(), "the cycle count");
}

#[test]
fn a_load_past_a_shrunk_pane_faults_at_once() {
    //     ldr  r5, [r0, #8]
    //     str  r3, [r1, #0x34]     ; ATRANS0: SIZE 0
    //     ldr  r7, [r0, #8]
    let program = [0x6885, 0x634b, 0x6887];
    let b = both(&program, &[], 0);
    assert_eq!(b.cpu.reg(5), flash_word(8));
    assert_eq!(b.cpu.pc(), FAULT, "past SIZE is a bus error");
    assert_eq!(b.cpu.reg(7), 0x7777_7777, "and the load did not happen");
    assert!(!b.mapped(u64::from(XIP)));
}

#[test]
fn direct_mode_takes_the_window_away_and_gives_it_back() {
    //     ldr  r5, [r0, #8]
    //     movs r3, #1
    //     str  r3, [r1]            ; DIRECT_CSR = EN
    //     ldr  r7, [r0, #8]        ; a bus error
    let program = [0x6885, 0x2301, 0x600b, 0x6887];
    let b = both(&program, &[], 0);
    assert_eq!(b.cpu.reg(5), flash_word(8));
    assert_eq!(
        b.cpu.pc(),
        FAULT,
        "the window faults while direct mode is on"
    );
    assert_eq!(b.cpu.reg(7), 0x7777_7777);
    assert!(!b.mapped(u64::from(XIP)));
    assert!(!b.mapped(0x1c00_0000));

    //     movs r3, #1
    //     str  r3, [r1]            ; on
    //     movs r3, #0
    //     str  r3, [r1]            ; and off again
    //     ldr  r7, [r0, #8]
    let program = [0x2301, 0x600b, 0x2300, 0x600b, 0x6887];
    let b = both(&program, &[], 0);
    assert_eq!(b.cpu.pc(), end_of(&program));
    assert_eq!(b.cpu.reg(7), flash_word(8));
    assert!(
        b.mapped(u64::from(XIP)),
        "mapped again once direct mode is off"
    );
}

#[test]
fn a_read_command_the_flash_does_not_answer_reads_all_ones() {
    //     ldr  r5, [r0, #8]
    //     str  r3, [r1, #0x14]     ; M0_RCMD
    //     ldr  r7, [r0, #8]
    //     movs r3, #0xeb
    //     str  r3, [r1, #0x14]
    //     ldr  r6, [r0, #8]
    let program = [0x6885, 0x614b, 0x6887, 0x23eb, 0x614b, 0x6886];
    // A page program where the read opcode goes.
    let b = both(&program, &[], 0x02);
    assert_eq!(b.cpu.pc(), end_of(&program));
    assert_eq!(b.cpu.reg(5), flash_word(8));
    assert_eq!(
        b.cpu.reg(7),
        0xffff_ffff,
        "an undriven bus, one instruction on"
    );
    assert_eq!(b.cpu.reg(6), flash_word(8), "and the array again");
    assert!(b.mapped(u64::from(XIP)));
}

/// The one a cache of anything fetched would get wrong.
#[test]
fn code_reprogrammed_through_direct_mode_is_what_executes_next() {
    const NOPUSH: u32 = 1 << 20;
    //     blx  r6                  ; the function in flash: r5 = 1
    //     mov  r7, r5
    //     movs r3, #5              ; EN | ASSERT_CS0N, through the XOR alias
    //     str  r3, [r2]
    //     ldr  r3, [r4]            ; 06h, write enable
    //     str  r3, [r1, #4]        ; DIRECT_TX
    //     movs r3, #5
    //     str  r3, [r2]            ; end of frame
    //     str  r3, [r2]            ; and the next one
    //     ldr  r3, [r4, #4]        ; 02h, page program
    //     str  r3, [r1, #4]
    //     ldr  r3, [r4, #8]        ; address 000000h, and the byte: 00h
    //     str  r3, [r1, #4]
    //     str  r3, [r1, #4]
    //     str  r3, [r1, #4]
    //     str  r3, [r1, #4]
    //     movs r3, #5
    //     str  r3, [r2]
    //     blx  r6                  ; `movs r5, #1` is `movs r5, #0` now
    let program = [
        0x47b0, 0x462f, 0x2305, 0x6013, 0x6823, 0x604b, 0x2305, 0x6013, 0x6013, 0x6863, 0x604b,
        0x68a3, 0x604b, 0x604b, 0x604b, 0x604b, 0x2305, 0x6013, 0x47b0,
    ];
    let table = [NOPUSH | 0x06, NOPUSH | 0x02, NOPUSH];
    let b = both(&program, &table, 0);
    assert_eq!(b.cpu.pc(), end_of(&program));
    assert_eq!(b.cpu.reg(7), 1, "the function as the image has it");
    assert_eq!(b.cpu.reg(5), 0, "and as it was reprogrammed");
    assert_eq!(b.peek(u64::from(XIP)), 0x4770_2500);
    assert!(b.mapped(u64::from(XIP)));
}

#[test]
fn touching_the_access_counter_starts_it_counting_every_access() {
    //     ldr  r5, [r0, #8]        ; not counted: nobody has asked
    //     str  r3, [r2, #0x10]     ; CTR_ACC, write to clear
    //     ldr  r5, [r0, #8]
    //     ldr  r5, [r0, #8]
    //     ldr  r5, [r0, #8]
    //     ldr  r7, [r2, #0x10]
    let program = [0x6885, 0x6113, 0x6885, 0x6885, 0x6885, 0x6917];
    let mut boards = [false, true].map(|fast| {
        let mut b = board(fast, &program, &[], 0);
        b.cpu.set_reg(2, XIP_CTRL);
        b.run(1_000_000);
        b
    });
    for b in &boards {
        assert_eq!(b.cpu.pc(), end_of(&program));
        assert_eq!(b.cpu.reg(7), 3, "three loads since the clear");
        assert!(
            !b.mapped(u64::from(XIP)),
            "a counted window is the device's"
        );
    }
    assert_eq!(boards[0].cpu.cycles(), boards[1].cpu.cycles());
    // Until the QMI is reset: then nobody is measuring again.
    for b in &mut boards {
        b.machine.reset(ResetKind::Cold);
        assert_eq!(b.peek(u64::from(XIP_CTRL) + 0x10), 0);
    }
    assert!(boards[1].mapped(u64::from(XIP)));
}

/// What is mapped is derived from the registers, so a snapshot does not
/// carry it and a restored machine works it out again.
#[test]
fn a_restored_machine_maps_what_its_registers_say() {
    //     str  r3, [r1, #0x34]     ; ATRANS0
    //     ldr  r7, [r0]
    let program = [0x634b, 0x6807];
    for (r3, mapped) in [((0x010 << 16) | 0x002, true), (0, false)] {
        let mut saved = board(true, &program, &[], r3);
        saved.run(1_000_000);
        let snapshot = saved.machine.save().expect("it saves");
        // A fresh board, which starts with the reset translation mapped.
        let mut restored = board(true, &[], &[], 0);
        restored.machine.load(&snapshot).expect("it loads");
        assert_eq!(restored.mapped(u64::from(XIP)), mapped);
        assert_eq!(
            restored.mapped(u64::from(XIP)),
            saved.mapped(u64::from(XIP))
        );
        if mapped {
            assert_eq!(restored.peek(u64::from(XIP)), u64::from(flash_word(0x2000)));
            assert!(!restored.mapped(u64::from(XIP) + 0x1_0000));
        }
        assert_eq!(
            saved.machine.state_hash().expect("deterministic"),
            restored.machine.state_hash().expect("deterministic")
        );
    }
}

/// The catalog board under the real boot ROM and pico-sdk firmware, where the
/// corpus has been fetched (`RSEMU_RP2350_DIR`): a machine restored from a
/// snapshot taken anywhere — in the ROM's flash probing, where direct mode
/// comes and goes, in the image's start, in its loops — is in the state that
/// was saved and goes on exactly as the one that was never stopped. What is
/// mapped is not in the snapshot, so this is the registers being enough to
/// work it out from.
///
/// `system` and `resets` were once left out of the list: restored some 90 ms
/// in — after their watchdog reboot — each went on differently from the
/// machine that was never stopped. That was the clock tree and nothing to do
/// with the flash (`tests/rp2350_resume.rs`, which holds every fixture to
/// this at every instant and says what it was); they are here because
/// `system` is the one that programs the flash through direct mode.
#[cfg(feature = "machine-rp2350a")]
#[test]
fn the_catalog_board_resumes_from_a_snapshot_taken_anywhere() {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR").map(std::path::PathBuf::from) else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipped");
        return;
    };
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the A2 ROM");
    let build = |firmware: &[u8]| -> Machine {
        let entry = catalog::machine("rp2350a").expect("this build ships the board");
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        options.realize.media.insert("bootrom", rom.clone());
        options.realize.media.insert("firmware", firmware.to_vec());
        let registry = catalog::registry().expect("a registry");
        rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"))
    };
    let hash = |m: &Machine| m.state_hash().expect("deterministic");
    for name in [
        "hello",
        "timing",
        "perf_busy",
        "system",
        "resets",
        "multicore",
        "perf_dual",
        "perf_pingpong",
    ] {
        let firmware = std::fs::read(dir.join(format!("build-sdk/{name}.bin"))).expect(name);
        let mut straight = build(&firmware);
        // Slices that fall inside rounds, for half a second.
        for n in 0..40u64 {
            straight
                .run_for(GlobalTime::from_nanos(9_870_000 + 1_000 * n))
                .expect("it runs");
            let mut resumed = build(&firmware);
            resumed
                .load(&straight.save().expect("it saves"))
                .expect("it loads");
            assert_eq!(
                hash(&straight),
                hash(&resumed),
                "{name}: as saved, slice {n}"
            );
            for m in [&mut straight, &mut resumed] {
                m.run_for(GlobalTime::from_nanos(3_333_000))
                    .expect("it runs");
            }
            assert_eq!(
                hash(&straight),
                hash(&resumed),
                "{name}: 3 ms on, slice {n}"
            );
        }
    }
}
