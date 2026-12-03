//! Idle skipping (`core::idle`, the `idle-skip` property of `cpu.arm.v7m`)
//! changes what a run costs the host and **nothing else**: the same board
//! running the same program with it off and with it on is in the same state
//! at every instant anybody can look.
//!
//! The board is the shape that matters for an RP2350 — two Cortex-M33 cores
//! on one crystal and an `rp.timer` on a tick derived from it — and the one
//! where skipping has the least to hold on to: a crystal two processors share
//! gives neither a live view of the timer
//! (`Scheduler::arm_live_cursors`, "Not on a shared crystal"), so a sleeping
//! core's skip is bounded by the round, by the tick at which its own position
//! reaches the alarm (`TickCursor::next_device_event`), and by its SysTick.
//! The same programs run on one core alone as well, where the scheduler does
//! arm a live view and a skip stops at the timer's event through it.
//!
//! Each case is run twice, in step, a slice of guest time at a time — slices
//! chosen to fall inside scheduling rounds rather than on them — and after
//! every slice the two machines' state hashes, cycle counters and program
//! counters must be equal. The hash is the whole machine: both cores'
//! registers and system blocks (SysTick's counter among them), the timer, the
//! RAM, the clock forest and the scheduler. Each case then checks that it
//! was not vacuous: the programs made progress, and the skipping machine
//! really did skip.
//!
//! What the cases cover between them:
//!
//! * `WFI` ended by an alarm's interrupt, on the alarm's tick;
//! * `WFE` ended by the other core's `SEV`;
//! * a skip that a device's interrupt for the *other* core falls inside;
//! * a sleep longer than a scheduling round, so that skips end on budget
//!   boundaries, and a SysTick interrupt arriving while its core is asleep
//!   or in its loop;
//! * a loop polling a flag in RAM that an interrupt handler clears — a
//!   confirmed idle loop rather than a sleep — and `b .`;
//! * the same kind of loop executed from the flash window — skipped, whether
//!   the QMI answers each fetch itself or has mapped the flash as plain
//!   memory — and the same loop once firmware has touched `CTR_ACC`, when
//!   every fetch is counted: not a fixed point, and never skipped.
//!
//! The machine is written inline: it is a statement about the seam, not a
//! board. The programs are assembled by hand (Armv8-M Architecture Reference
//! Manual, DDI 0553, for the encodings; the RP2350 datasheet §12.8 for the
//! timer). No emulator source of any licence was consulted.

#![cfg(all(
    feature = "cpu-arm-v8m",
    feature = "dev-rp2350",
    feature = "dev-flash-spinor"
))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::{Machine, catalog};

/// The board, less its second core: `SECOND_CORE` goes where the marker is.
const BOARD: &str = r#"
machine "rp2350-idle-skip" {
  osc xosc = 12000000 Hz
  space mem { width = 32 }

  # 150 MHz and a microsecond, both off the one crystal, as pico-sdk leaves
  # an RP2350.
  object clk_sys     "clock" { clock = xosc * 25 / 2 }
  object tick_timer0 "clock" { clock = xosc / 12 }

  object cpu0 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
  }
  @SECOND_CORE@

  object sram   "ram"      { size = 64K }
  object timer0 "rp.timer" { clock = tick_timer0 }
  map mem 0x00000000 size 64K    = sram
  map mem 0x400b0000 size 0x4000 = timer0

  # Flash behind the QSPI memory interface, as on the chip. Without a space
  # every access to the window is the device's to answer; with one it maps
  # the flash as plain memory while nobody could tell (`rp.qmi`, "Speed").
  object flash "flash.spinor" { size = 64K, bus = "qspi", cs = 0, image = "firmware" }
  object qmi   "rp.qmi"       { bus = "qspi"@QMI@ }
  map mem 0x10000000 size 0x04000000 = qmi.xip
  map mem 0x400c8000 size 0x4000     = qmi.xip-ctrl

  wire timer0.irq0 -> cpu0.irq0
  @SECOND_WIRES@
}
"#;

const SECOND_CORE: &str = r#"object cpu1 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
  }"#;

const SECOND_WIRES: &str = r#"wire timer0.irq2 -> cpu1.irq2
  wire cpu0.txev -> cpu1.rxev
  wire cpu1.txev -> cpu0.rxev"#;

const STACK: u32 = 0x8000;
const CORE0: u32 = 0x1000;
const CORE1: u32 = 0x2000;
const FAULT: u32 = 0x3000;
const ALARM0_HANDLER: u32 = 0x3100;
const ALARM2_HANDLER: u32 = 0x3200;
const SYSTICK_HANDLER: u32 = 0x3300;
/// A word of RAM each core's polling loop waits on. Two words above it is
/// the core's count of SysTick interrupts.
const FLAG0: u32 = 0x4000;
const FLAG1: u32 = 0x4004;

/// The flash window, and the QMI's count of accesses to it.
const XIP: u32 = 0x1000_0000;
const QMI_CTR_ACC: u64 = 0x400c_8010;

const TIMER0: u32 = 0x400b_0000;
const TIMER_INTE: u64 = 0x400b_0040;
const SYST_CSR: u32 = 0xe000_e010;
const NVIC_ISER0: u32 = 0xe000_e100;

/// What a core does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Program {
    /// Arm an alarm `us` microseconds on, sleep in `wfi` until its handler
    /// has run, count one, `sev`, and again.
    Sleeper(u32),
    /// The same, waiting in a loop on a word of RAM the handler clears.
    Poller(u32),
    /// `wfe`, count one, and again: woken by the other core's `sev`.
    Waiter,
    /// `wfi` for ever, with nothing enabled.
    Asleep,
    /// `b .`
    Busy,
    /// A loop on a word of RAM nothing ever clears, **executed from the
    /// flash window**.
    FlashLoop,
}

impl Program {
    /// The alarm's interval, for the two programs that arm one.
    fn interval(self) -> Option<u32> {
        match self {
            Program::Sleeper(us) | Program::Poller(us) => Some(us),
            _ => None,
        }
    }
}

/// The program for one core: `alarm` is the alarm it arms (0 for core 0, 2
/// for core 1), whose `ALARMn` register is at `0x10 + 4 * alarm`.
///
/// `r0` is the timer, `r1` the core's flag word, `r7` the interval, `r4` the
/// count of waits finished and `r6` the wait's own flag.
fn code(program: Program, alarm: u16) -> Vec<u16> {
    // str r3, [r0, #0x10 + 4 * alarm]
    let arm = 0x6103 + (alarm << 6);
    match program {
        //  0: ldr  r2, [r0, #0x28]     ; TIMERAWL
        //  2: adds r3, r2, r7
        //  4: str  r3, [r0, #ALARMn]
        //  6: movs r6, #1
        //  8: wfi
        //  a: cmp  r6, #0              ; cleared by the alarm's handler
        //  c: bne  8
        //  e: adds r4, #1
        // 10: sev
        // 12: b    0
        Program::Sleeper(_) => vec![
            0x6a82, 0x19d3, arm, 0x2601, 0xbf30, 0x2e00, 0xd1fc, 0x3401, 0xbf40, 0xe7f5,
        ],
        //  0: ldr  r2, [r0, #0x28]     ; TIMERAWL
        //  2: adds r3, r2, r7
        //  4: movs r6, #1
        //  6: str  r6, [r1]            ; the flag, before the alarm can fire
        //  8: str  r3, [r0, #ALARMn]
        //  a: ldr  r6, [r1]
        //  c: cmp  r6, #0              ; cleared by the alarm's handler
        //  e: bne  a
        // 10: adds r4, #1
        // 12: sev
        // 14: b    0
        Program::Poller(_) => vec![
            0x6a82, 0x19d3, 0x2601, 0x600e, arm, 0x680e, 0x2e00, 0xd1fc, 0x3401, 0xbf40, 0xe7f4,
        ],
        //  0: wfe
        //  2: adds r4, #1
        //  4: b    0
        Program::Waiter => vec![0xbf20, 0x3401, 0xe7fc],
        //  0: wfi
        //  2: b    0
        Program::Asleep => vec![0xbf30, 0xe7fd],
        Program::Busy => vec![0xe7fe],
        //  0: ldr  r6, [r1]
        //  2: cmp  r6, #0
        //  4: beq  0
        //  6: b    .
        Program::FlashLoop => vec![0x680e, 0x2e00, 0xd0fc, 0xe7fe],
    }
}

/// The handler for alarm `alarm`: acknowledge it, and clear both of the
/// things a wait may be watching — `r6`, which is not stacked and so stays
/// cleared in the interrupted code, and the core's flag word.
///
/// ```text
///     movs r5, #(1 << alarm)
///     str  r5, [r0, #0x3c]        ; INTR
///     movs r6, #0
///     str  r6, [r1]
///     bx   lr
/// ```
fn handler(alarm: u16) -> [u16; 5] {
    [0x2500 | (1 << alarm), 0x63c5, 0x2600, 0x600e, 0x4770]
}

struct Board {
    machine: Machine,
    cpus: Vec<Arc<ArmV7m>>,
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

/// How the flash is reached and whether its accesses are being counted.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Flash {
    /// The QMI has its space and a clock, and maps the flash as plain
    /// memory whenever a read could not tell.
    mapped: bool,
    /// Firmware has written `CTR_ACC`, so every window access is counted.
    counted: bool,
}

/// The board with `programs` on its cores — one or two of them — and idle
/// skipping `skip` on every core, booted to the first instruction of each
/// program. `systick` is each core's `SYST_RVR`: SysTick runs on the
/// processor clock and interrupts as often as that says.
fn board_with(programs: &[Program], skip: bool, systick: u32, flash: Flash) -> Board {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        cpu.set_idle_skip(skip);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings);
    // The flash holds the one program that runs from it, at offset zero.
    let image: Vec<u8> = code(Program::FlashLoop, 0)
        .iter()
        .flat_map(|half| half.to_le_bytes())
        .collect();
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    let two = programs.len() == 2;
    let source = BOARD
        .replace(
            "@QMI@",
            if flash.mapped {
                ", clock = clk_sys, space = mem"
            } else {
                ""
            },
        )
        .replace("@SECOND_CORE@", if two { SECOND_CORE } else { "" })
        .replace("@SECOND_WIRES@", if two { SECOND_WIRES } else { "" });
    let machine = rsemu::machine::build("rp2350-idle-skip.machine", &source, &registry, &options)
        .unwrap_or_else(|e| panic!("the fixture does not realize: {e}"));
    let cpus = cores.all();
    assert_eq!(cpus.len(), programs.len());

    let cpu0 = &cpus[0];
    word(cpu0, 0, STACK);
    word(cpu0, 4, CORE0 | 1);
    for n in 2..16 {
        word(cpu0, n * 4, FAULT | 1);
    }
    word(cpu0, 15 * 4, SYSTICK_HANDLER | 1);
    word(cpu0, 16 * 4, ALARM0_HANDLER | 1);
    word(cpu0, 18 * 4, ALARM2_HANDLER | 1);
    load(cpu0, FAULT, &[0xe7fe]); // b .
    load(cpu0, ALARM0_HANDLER, &handler(0));
    load(cpu0, ALARM2_HANDLER, &handler(2));
    // SysTick: count one in the core's own word. It wakes `wfi` and `wfe`
    // as any interrupt does, and every wait here checks why it woke.
    //
    //     ldr  r5, [r1, #8]
    //     adds r5, #1
    //     str  r5, [r1, #8]
    //     bx   lr
    load(cpu0, SYSTICK_HANDLER, &[0x688d, 0x3501, 0x608d, 0x4770]);
    let mut inte = 0;
    for (n, (cpu, program)) in cpus.iter().zip(programs).enumerate() {
        let alarm = 2 * n as u16;
        let (base, flag) = [(CORE0, FLAG0), (CORE1, FLAG1)][n];
        let base = if *program == Program::FlashLoop {
            XIP
        } else {
            load(cpu, base, &code(*program, alarm));
            base
        };
        // The reset sequence, then to this core's own program and stack.
        cpu.step();
        cpu.set_pc(base);
        cpu.set_reg(13, STACK - 0x1000 * n as u32);
        cpu.set_reg(0, TIMER0);
        cpu.set_reg(1, flag);
        cpu.with_sys(|s| {
            // `SYST_RVR`, `SYST_CVR`, then `SYST_CSR` = ENABLE | TICKINT |
            // CLKSOURCE.
            assert!(s.write_word(SYST_CSR + 4, systick));
            assert!(s.write_word(SYST_CSR + 8, 0));
            assert!(s.write_word(SYST_CSR, 0b111));
        });
        if let Some(us) = program.interval() {
            cpu.set_reg(7, us);
            cpu.with_sys(|s| assert!(s.write_word(NVIC_ISER0, 1 << alarm)));
            inte |= 1 << alarm;
        }
    }
    machine
        .space("mem")
        .expect("mem")
        .write(
            TIMER_INTE,
            Width::U32,
            inte,
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("INTE");
    if flash.counted {
        // "Write any value to clear": how firmware starts a measurement.
        machine
            .space("mem")
            .expect("mem")
            .write(
                QMI_CTR_ACC,
                Width::U32,
                0,
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .expect("CTR_ACC");
    }
    Board { machine, cpus }
}

/// How many slices each case runs for, and the lengths they cycle through,
/// in nanoseconds: none a multiple of the one-millisecond round, so that the
/// two machines are compared in the middle of rounds as well as at their
/// ends, and one longer than a round.
const SLICES: usize = 60;
const SLICE_NS: [u64; 4] = [271_000, 1_000, 1_733_000, 97_300];

/// Run `programs` with idle skipping off and on, in step, and require the
/// two machines to agree after every slice. Returns each core's count of
/// finished waits (`r4`) and of skips made, from the skipping machine.
fn agree(programs: &[Program], systick: u32) -> Vec<(u32, u64)> {
    agree_with(programs, systick, Flash::default())
}

/// [`agree`] on a board whose flash is reached as `flash` says.
fn agree_with(programs: &[Program], systick: u32, flash: Flash) -> Vec<(u32, u64)> {
    let mut off = board_with(programs, false, systick, flash);
    let mut on = board_with(programs, true, systick, flash);
    let mut at = 0u64;
    for n in 0..SLICES {
        let slice = SLICE_NS[n % SLICE_NS.len()];
        at += slice;
        for b in [&mut off, &mut on] {
            b.machine
                .run_for(GlobalTime::from_nanos(slice))
                .expect("it runs");
        }
        for (core, (a, b)) in off.cpus.iter().zip(&on.cpus).enumerate() {
            assert_eq!(
                (a.cycles(), a.pc(), a.reg(4), a.is_asleep()),
                (b.cycles(), b.pc(), b.reg(4), b.is_asleep()),
                "{programs:?}: core {core} (cycles, pc, r4, asleep) at {at} ns, off and on"
            );
        }
        assert_eq!(
            off.machine.state_hash().expect("deterministic"),
            on.machine.state_hash().expect("deterministic"),
            "{programs:?}: the state hash at {at} ns, slice {n}"
        );
    }
    for cpu in &off.cpus {
        assert_eq!(cpu.idle_stats().0, 0, "skipping is off");
        assert_ne!(cpu.pc(), FAULT, "{programs:?}: a core faulted");
    }
    on.cpus
        .iter()
        .map(|cpu| (cpu.reg(4), cpu.idle_stats().0))
        .collect()
}

/// SysTick reload values: one that does not wrap in the length of a case,
/// and one that wraps every 1.33 ms — inside the longer sleeps and at no
/// fixed place in a round, so a skip has to stop short of the wrap and the
/// interrupt has to wake the core on it.
const SYSTICKS: [u32; 2] = [0x00ff_ffff, 200_003];

/// The guest time a case runs for, in microseconds.
fn span_us() -> u64 {
    (0..SLICES)
        .map(|n| SLICE_NS[n % SLICE_NS.len()])
        .sum::<u64>()
        / 1000
}

/// How many `us`-long waits fit in a case, less a few for the edges and the
/// handful of cycles each wait spends awake.
fn waits(us: u32) -> u32 {
    (span_us() / (u64::from(us) + 2)) as u32 - 2
}

#[test]
fn wfi_ended_by_an_alarm() {
    for systick in SYSTICKS {
        // Inside a round, a round exactly, and across several.
        for us in [50, 333, 1_000, 2_250] {
            for other in [Program::Asleep, Program::Busy] {
                let got = agree(&[Program::Sleeper(us), other], systick);
                assert!(got[0].0 >= waits(us), "{us} us, {other:?}: {got:?}");
                assert!(got[0].1 > 0 && got[1].1 > 0, "{us} us, {other:?}: {got:?}");
            }
            // Alone on its crystal: the live-view path.
            let got = agree(&[Program::Sleeper(us)], systick);
            assert!(got[0].0 >= waits(us) && got[0].1 > 0, "{us} us: {got:?}");
        }
    }
}

#[test]
fn wfe_ended_by_the_other_cores_sev() {
    for us in [50, 333, 2_250] {
        let got = agree(&[Program::Sleeper(us), Program::Waiter], SYSTICKS[1]);
        // Core 1 counts one for each `sev`, a round late at the worst.
        assert!(got[0].0 >= waits(us), "{us} us: {got:?}");
        assert!(
            got[1].0 >= waits(us).min(span_us() as u32 / 1000) / 2,
            "{us} us: {got:?}"
        );
        assert!(got[0].1 > 0 && got[1].1 > 0, "{us} us: {got:?}");
        // And the other way round: core 0 woken by core 1.
        let got = agree(&[Program::Waiter, Program::Sleeper(us)], SYSTICKS[1]);
        assert!(got[1].0 >= waits(us), "{us} us: {got:?}");
        assert!(got[0].1 > 0 && got[1].1 > 0, "{us} us: {got:?}");
    }
}

#[test]
fn two_sleepers_each_inside_the_others_skips() {
    for systick in SYSTICKS {
        for (a, b) in [(333, 470), (50, 2_250), (1_000, 1_000), (2_250, 77)] {
            let got = agree(&[Program::Sleeper(a), Program::Sleeper(b)], systick);
            assert!(
                got[0].0 >= waits(a) / 2 && got[1].0 >= waits(b) / 2,
                "{a}/{b}: {got:?}"
            );
            assert!(got[0].1 > 0 && got[1].1 > 0, "{a}/{b}: {got:?}");
        }
    }
}

#[test]
fn a_loop_on_a_flag_in_ram() {
    for systick in SYSTICKS {
        for us in [50, 333, 2_250] {
            for other in [Program::Busy, Program::Poller(470), Program::Sleeper(470)] {
                let got = agree(&[Program::Poller(us), other], systick);
                assert!(got[0].0 >= waits(us) / 2, "{us} us, {other:?}: {got:?}");
                assert!(got[0].1 > 0 && got[1].1 > 0, "{us} us, {other:?}: {got:?}");
            }
            let got = agree(&[Program::Poller(us)], systick);
            assert!(got[0].0 >= waits(us) && got[0].1 > 0, "{us} us: {got:?}");
        }
    }
}

/// The programs a loop in flash is tried beside.
const BESIDE_FLASH: [&[Program]; 3] = [
    &[Program::FlashLoop],
    &[Program::FlashLoop, Program::Asleep],
    &[Program::FlashLoop, Program::Sleeper(333)],
];

/// `CTR_ACC` after a millisecond of `programs`, read as a debugger reads it.
fn counted_after_1ms(programs: &[Program], flash: Flash) -> u64 {
    let mut b = board_with(programs, true, SYSTICKS[1], flash);
    b.machine
        .run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    b.machine
        .space("mem")
        .expect("mem")
        .read(QMI_CTR_ACC, Width::U32, MemAttrs::DEBUG)
        .expect("CTR_ACC")
}

/// A loop executed from the flash window is as idle as the same loop in RAM
/// while nobody is counting its fetches — whether the QMI answers each one
/// or has mapped the flash as plain memory — and skipping it changes
/// nothing: `agree` compares the whole machine after every slice.
#[test]
fn a_loop_in_flash_is_skipped() {
    for mapped in [false, true] {
        let flash = Flash {
            mapped,
            counted: false,
        };
        for programs in BESIDE_FLASH {
            for systick in SYSTICKS {
                let got = agree_with(programs, systick, flash);
                assert!(
                    got.iter().all(|core| core.1 > 0),
                    "{flash:?} {programs:?}: {got:?}"
                );
            }
            // Nobody asked, so nothing was counted.
            assert_eq!(
                counted_after_1ms(programs, flash),
                0,
                "{flash:?} {programs:?}"
            );
        }
    }
}

/// A loop that reads nothing but RAM is still not idle when **fetching** it
/// has an effect: once firmware has touched `CTR_ACC` the RP2350's flash
/// window counts every access in it, which firmware can read. Skipped, the
/// loop left that count short by one for every instruction not fetched —
/// the one difference the `timing` fixture's state hash showed between a
/// run with idle skipping and a run without, when the window always
/// counted.
#[test]
fn a_loop_whose_fetches_are_counted_is_not_skipped() {
    for mapped in [false, true] {
        let flash = Flash {
            mapped,
            counted: true,
        };
        for programs in BESIDE_FLASH {
            let got = agree_with(programs, SYSTICKS[1], flash);
            assert_eq!(
                got[0].1, 0,
                "{flash:?} {programs:?}: skips on the core in flash"
            );
            if let Some(other) = got.get(1) {
                assert!(
                    other.1 > 0,
                    "{flash:?} {programs:?}: the other core still skips"
                );
            }
            // And the count is what makes the difference: it is in the hash
            // `agree` compared, and it moved. 150 000 cycles of a
            // three-instruction loop, each instruction a fetch: tens of
            // thousands of accesses.
            let counted = counted_after_1ms(programs, flash);
            assert!(
                counted > 30_000,
                "{flash:?} {programs:?}: CTR_ACC = {counted}"
            );
        }
    }
}
