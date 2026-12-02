//! **The RISC-V twin of `tests/rp2350_resets.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! `RESETS` on the `rp2350a-riscv` board: each bit of `RESETS.RESET` holds the
//! block it names in reset, and no other.
//!
//! The unit tests under `src/dev/rp2/` pulse each class's `reset` input by
//! hand. What they cannot show is that the machine file joins the 26 wires
//! to the right blocks — that bit 18 is SPI0 and not SPI1 — and that a
//! snapshot and a machine reset leave every block agreeing with `RESET`
//! again. The first half of this file does that with bus accesses alone and
//! needs no corpus.
//!
//! The second half is real firmware and runs when `RSEMU_RP2350_DIR` names
//! the corpus `scripts/fetch-testdata.sh rp2350` leaves behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_resets -- --nocapture
//! ```
//!
//! `tests/fixtures/rp2350-sdk/resets.c` configures UART1, SPI0, I2C0, PWM,
//! the ADC, PIO0, TIMER1 and two GPIOs away from their reset values, pulses
//! each one's reset with pico-sdk's `reset_block` and `unreset_block_wait`,
//! prints the registers before and after, runs each driver's `init` again
//! and uses the peripheral, and ends with a `watchdog_reboot` through the
//! boot ROM.

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::riscv::Hart;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const RESETS: u64 = 0x4002_0000;
const RESET_DONE: u64 = RESETS + 0x8;
const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;
/// `RESETS_RESET_BITS`.
const ALL: u32 = 0x1fff_ffff;

struct Board {
    machine: Machine,
    cpus: Vec<Arc<Hart>>,
    console: Arc<CharPort>,
    uart1: Arc<CharPort>,
}

/// Build the catalog's `rp2350a-riscv` around `rom` and a flash holding `firmware`,
/// as silicon `revision`, with 1.65 V on ADC channel 0.
fn board(rom: Vec<u8>, firmware: Vec<u8>, revision: u64) -> Board {
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
    let cores: Arc<Captured<Hart>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.riscv", move |props| {
        let cpu = Arc::new(Hart::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings)
        .with_param("revision", revision.to_string())
        .with_param("adc0-mv", "1650");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let uart1 = ports::open(&options.realize.hosts, "uart1").expect("UART1 opened it");
    Board {
        machine,
        cpus: cores.all(),
        console,
        uart1,
    }
}

/// The board with nothing to run: an empty ROM and a blank flash. Every test
/// in the first half drives the bus itself and never runs a core.
fn bare() -> Machine {
    board(vec![0; 32 * 1024], vec![0xff; 4096], 2).machine
}

fn rd(m: &Machine, addr: u64) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(
            addr,
            Width::U32,
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

fn wr(m: &Machine, addr: u64, value: u32) {
    m.space("mem")
        .expect("the memory space")
        .write(
            addr,
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
}

/// One resettable block: its bit, a register that tells its states apart,
/// what the test writes there, what that reads back, and its reset value.
struct Probe {
    bit: u32,
    name: &'static str,
    reg: u64,
    write: u32,
    reads: u32,
    reset: u32,
}

const fn probe(
    bit: u32,
    name: &'static str,
    reg: u64,
    write: u32,
    reads: u32,
    reset: u32,
) -> Probe {
    Probe {
        bit,
        name,
        reg,
        write,
        reads,
        reset,
    }
}

/// Every block wired to a reset line, with a register whose reset value,
/// held value (zero) and written value are three different numbers wherever
/// the block has such a register. SYSINFO and TBMAN are read-only: held is
/// zero and anything else is the constant.
const PROBES: [Probe; 26] = [
    probe(0, "adc DIV", 0x400a_0010, 0x1200, 0x1200, 0),
    probe(1, "busctrl BUS_PRIORITY", 0x4006_8000, 0x1001, 0x1001, 0),
    probe(2, "dma TIMER0", 0x5000_0440, 0x0001_0004, 0x0001_0004, 0),
    probe(4, "i2c0 IC_TAR", 0x4009_0004, 0x03c, 0x03c, 0x055),
    probe(5, "i2c1 IC_TAR", 0x4009_8004, 0x03d, 0x03d, 0x055),
    probe(6, "io_bank0 GPIO0_CTRL", 0x4002_8004, 5, 5, 0x1f),
    probe(7, "io_qspi GPIO_QSPI_SCLK_CTRL", 0x4003_0014, 5, 5, 0x1f),
    // Written with ISO set, so that the pad reset's sparing of ISO does not
    // enter into it: the last test below is about that.
    probe(9, "pads_bank0 GPIO0", 0x4003_8004, 0x1cb, 0x1cb, 0x116),
    probe(10, "pads_qspi SCLK", 0x4004_0004, 0x1cb, 0x1cb, 0x156),
    probe(
        11,
        "pio0 SM0_CLKDIV",
        0x5020_00c8,
        0x0002_0000,
        0x0002_0000,
        0x0001_0000,
    ),
    probe(
        12,
        "pio1 SM0_CLKDIV",
        0x5030_00c8,
        0x0003_0000,
        0x0003_0000,
        0x0001_0000,
    ),
    probe(
        13,
        "pio2 SM0_CLKDIV",
        0x5040_00c8,
        0x0004_0000,
        0x0004_0000,
        0x0001_0000,
    ),
    probe(
        14,
        "pll_sys PRIM",
        0x4005_000c,
        0x0005_2000,
        0x0005_2000,
        0x0007_7000,
    ),
    probe(
        15,
        "pll_usb PRIM",
        0x4005_800c,
        0x0005_5000,
        0x0005_5000,
        0x0007_7000,
    ),
    probe(16, "pwm CH0_TOP", 0x400a_8010, 0x1234, 0x1234, 0xffff),
    // CSR: DMA_SIZE = 1 and BSWAP clear, under WDATA_RDY and SUM_VLD.
    probe(17, "sha256 CSR", 0x400f_8000, 0x0100, 0x0106, 0x1206),
    probe(18, "spi0 SSPCPSR", 0x4008_0010, 2, 2, 0),
    probe(19, "spi1 SSPCPSR", 0x4008_8010, 4, 4, 0),
    probe(20, "syscfg DBGFORCE", 0x4000_800c, 0xe, 0xe, 0x6),
    probe(21, "sysinfo PACKAGE_SEL", 0x4000_0004, 0, 1, 1),
    probe(22, "tbman PLATFORM", 0x4016_0000, 0, 1, 1),
    probe(23, "timer0 DBGPAUSE", 0x400b_002c, 0, 1, 7),
    probe(24, "timer1 DBGPAUSE", 0x400b_802c, 2, 3, 7),
    probe(25, "trng SAMPLE_CNT1", 0x400f_0130, 17, 17, 0xffff),
    probe(26, "uart0 UARTIFLS", 0x4007_0034, 0x09, 0x09, 0x12),
    probe(27, "uart1 UARTIFLS", 0x4007_8034, 0x1b, 0x1b, 0x12),
];

#[test]
fn every_block_is_deaf_until_its_own_bit_clears() {
    let m = bare();
    assert_eq!(rd(&m, RESETS), ALL, "everything starts in reset");
    assert_eq!(rd(&m, RESET_DONE), 0);
    for p in &PROBES {
        assert_eq!(rd(&m, p.reg), 0, "{}: held in reset at power-on", p.name);
        wr(&m, p.reg, p.write);
    }
    // Release them one at a time, lowest bit first.
    for (i, p) in PROBES.iter().enumerate() {
        wr(&m, RESETS + CLR, 1 << p.bit);
        assert_ne!(rd(&m, RESET_DONE) & (1 << p.bit), 0);
        assert_eq!(
            rd(&m, p.reg),
            p.reset,
            "{}: at its reset value, and the write while held was dropped",
            p.name
        );
        wr(&m, p.reg, p.write);
        assert_eq!(rd(&m, p.reg), p.reads, "{}: answers now", p.name);
        for later in &PROBES[i + 1..] {
            assert_eq!(
                rd(&m, later.reg),
                0,
                "{} came out of reset with {}",
                later.name,
                p.name
            );
        }
        for earlier in &PROBES[..i] {
            assert_eq!(rd(&m, earlier.reg), earlier.reads, "{}", earlier.name);
        }
    }
    // The three bits with nothing behind them here still follow.
    wr(&m, RESETS + CLR, ALL);
    assert_eq!(rd(&m, RESET_DONE), ALL);
}

#[test]
fn setting_a_bit_resets_that_block_and_no_other() {
    let m = bare();
    wr(&m, RESETS + CLR, ALL);
    for p in &PROBES {
        wr(&m, p.reg, p.write);
    }
    for p in &PROBES {
        // `reset_block`: the SET alias.
        wr(&m, RESETS + SET, 1 << p.bit);
        assert_eq!(rd(&m, RESETS), 1 << p.bit);
        assert_eq!(rd(&m, p.reg), 0, "{}: held", p.name);
        for other in PROBES.iter().filter(|o| o.bit != p.bit) {
            assert_eq!(
                rd(&m, other.reg),
                other.reads,
                "{} was disturbed by resetting {}",
                other.name,
                p.name
            );
        }
        // `unreset_block_wait`: the CLR alias, then RESET_DONE.
        wr(&m, RESETS + CLR, 1 << p.bit);
        assert_eq!(rd(&m, RESET_DONE), ALL);
        assert_eq!(rd(&m, p.reg), p.reset, "{}: back at reset", p.name);
        wr(&m, p.reg, p.write);
    }
    // A plain write of the whole register resets everything at once.
    wr(&m, RESETS, ALL);
    wr(&m, RESETS, 0);
    for p in &PROBES {
        assert_eq!(rd(&m, p.reg), p.reset, "{}", p.name);
    }
}

#[test]
fn a_snapshot_and_a_machine_reset_leave_the_blocks_agreeing_with_reset() {
    let (spi0, spi1, uart1) = (&PROBES[16], &PROBES[17], &PROBES[25]);
    assert_eq!((spi0.bit, spi1.bit, uart1.bit), (18, 19, 27));

    // SPI0 released and configured, SPI1 released and then reset again,
    // everything else as it powers on.
    let mut saved = bare();
    wr(&saved, RESETS + CLR, (1 << spi0.bit) | (1 << spi1.bit));
    wr(&saved, spi0.reg, spi0.write);
    wr(&saved, spi1.reg, spi1.write);
    wr(&saved, RESETS + SET, 1 << spi1.bit);
    let bytes = saved.save().expect("it saves");

    // Into a machine that stands somewhere else entirely: SPI0 held, SPI1
    // and UART1 released and configured.
    let mut restored = bare();
    wr(&restored, RESETS + CLR, (1 << spi1.bit) | (1 << uart1.bit));
    wr(&restored, spi1.reg, 0xfe);
    wr(&restored, uart1.reg, uart1.write);
    restored.load(&bytes).expect("it loads");

    for m in [&saved, &restored] {
        assert_eq!(rd(m, RESETS), ALL & !(1 << spi0.bit));
        assert_eq!(rd(m, spi0.reg), spi0.reads, "released, with its state");
        assert_eq!(rd(m, spi1.reg), 0, "held");
        assert_eq!(rd(m, uart1.reg), 0, "held");
        wr(m, spi1.reg, 0x40);
        wr(m, RESETS + CLR, (1 << spi1.bit) | (1 << uart1.bit));
        assert_eq!(rd(m, spi1.reg), spi1.reset, "and at reset when let go");
        assert_eq!(rd(m, uart1.reg), uart1.reset);
    }
    assert_eq!(
        saved.state_hash().expect("a hash"),
        restored.state_hash().expect("a hash"),
        "the two went on identically"
    );

    // A reset of the machine reaches RESETS, and through it every block.
    wr(&saved, RESETS + CLR, ALL);
    for p in &PROBES {
        wr(&saved, p.reg, p.write);
    }
    saved.reset(ResetKind::Warm);
    assert_eq!(rd(&saved, RESETS), ALL);
    for p in &PROBES {
        assert_eq!(rd(&saved, p.reg), 0, "{}: held after the reset", p.name);
    }
    wr(&saved, RESETS + CLR, ALL);
    for p in &PROBES {
        assert_eq!(rd(&saved, p.reg), p.reset, "{}", p.name);
    }
}

/// A machine that has been running and is rewound is **in the saved state**
/// the moment the load returns — not after its blocks have been reset and
/// released again, which is all the test above asks.
///
/// That one loads into a machine that stands somewhere else, but neither of
/// its machines has run, and that hid a defect: whether a block is held was
/// left out of the snapshot and worked out from the wires `Machine::load`
/// delivers again, so a block released in the running machine and held in
/// the snapshot saw its line rise at the end of the load and was reset *at
/// the instant of the load* — over the state that had just been restored.
/// At time zero that is the state it had. Later it is not: a PIO state
/// machine's divider restarts at the tick of its reset.
#[test]
fn a_machine_that_has_run_is_in_the_saved_state_when_it_is_rewound() {
    let run = |m: &mut Machine, micros: u64| {
        m.run_for(GlobalTime::from_nanos(micros * 1_000))
            .expect("it runs");
    };
    // A ROM with something to execute, so that the cores' clock moves: a
    // vector table and `b .` (Armv8-M ARM, DDI 0553, B3.30 for the table).
    let spinning = || {
        let mut rom = vec![0u8; 32 * 1024];
        rom[..4].copy_from_slice(&0x2000_1000u32.to_le_bytes());
        rom[4..8].copy_from_slice(&0x0000_0009u32.to_le_bytes());
        rom[8..10].copy_from_slice(&0xe7feu16.to_le_bytes());
        board(rom, vec![0xff; 4096], 2).machine
    };
    let mut m = spinning();
    run(&mut m, 2_100);
    // Everything held, two milliseconds in: long enough that "now" is not
    // the tick everything was reset on.
    let held = m.save().expect("it saves");

    wr(&m, RESETS + CLR, ALL);
    for p in &PROBES {
        wr(&m, p.reg, p.write);
    }
    run(&mut m, 1_000);
    // Everything released and written to, a millisecond later.
    let released = m.save().expect("it saves");

    // Back: every line rises on the way.
    m.load(&held).expect("it loads");
    assert!(
        m.save().expect("it saves") == held,
        "rewound over released blocks, the machine is not the one that was saved"
    );
    for p in &PROBES {
        assert_eq!(rd(&m, p.reg), 0, "{}: held again", p.name);
    }
    // And it goes on as a machine that was built for the snapshot does.
    let mut fresh = spinning();
    fresh.load(&held).expect("it loads");
    for b in [&mut m, &mut fresh] {
        run(b, 700);
        wr(b, RESETS + CLR, ALL);
        run(b, 300);
    }
    assert_eq!(
        m.state_hash().expect("a hash"),
        fresh.state_hash().expect("a hash")
    );

    // Forward: every line falls on the way, into blocks that were held.
    let mut other = spinning();
    run(&mut other, 300);
    other.load(&released).expect("it loads");
    assert!(
        other.save().expect("it saves") == released,
        "loaded over held blocks, the machine is not the one that was saved"
    );
    for p in &PROBES {
        assert_eq!(rd(&other, p.reg), p.reads, "{}: with its state", p.name);
    }
}

/// The pins: IO_BANK0 and PADS_BANK0 reset separately, and neither reaches
/// the SIO or a pad's `ISO` bit (datasheet §9.7).
#[test]
fn the_io_and_pad_resets_are_separate_and_an_isolated_pin_holds_through_both() {
    const IO_BANK0: u64 = 0x4002_8000;
    const PADS_BANK0: u64 = 0x4003_8000;
    const SIO: u64 = 0xd000_0000;
    const GPIO_IN: u64 = SIO + 0x04;
    const GPIO_OUT: u64 = SIO + 0x10;
    const GPIO_OUT_SET: u64 = SIO + 0x18;
    const GPIO_OE: u64 = SIO + 0x30;
    const GPIO_OE_SET: u64 = SIO + 0x38;
    const XOR: u64 = 0x1000;
    const IO: u32 = 1 << 6;
    const PADS: u32 = 1 << 9;
    let ctrl = |gpio: u64| IO_BANK0 + 4 + 8 * gpio;
    let pad = |gpio: u64| PADS_BANK0 + 4 + 4 * gpio;

    let m = bare();
    wr(&m, RESETS + CLR, IO | PADS);
    // `gpio_init` + `gpio_set_dir(OUT)` + `gpio_put(1)` on GPIO 2, 3 and 4.
    for gpio in [2, 3, 4] {
        wr(&m, pad(gpio) + XOR, (rd(&m, pad(gpio)) ^ 0x40) & 0xc0);
        wr(&m, ctrl(gpio), 5);
        wr(&m, pad(gpio) + CLR, 0x100);
    }
    wr(&m, GPIO_OE_SET, 0b11100);
    wr(&m, GPIO_OUT_SET, 0b11100);
    assert_eq!(rd(&m, GPIO_IN) & 0b11100, 0b11100);
    // What the boot ROM does before it resets either: isolate. GPIO2 only.
    wr(&m, pad(2) + SET, 0x100);

    // IO_BANK0 alone: the mux forgets, the pads and the SIO do not.
    wr(&m, RESETS + SET, IO);
    assert_eq!(rd(&m, ctrl(3)), 0, "held");
    wr(&m, RESETS + CLR, IO);
    assert_eq!(rd(&m, ctrl(2)), 0x1f);
    assert_eq!(rd(&m, ctrl(3)), 0x1f);
    assert_eq!(rd(&m, pad(3)), 0x056, "the pad was not reset");
    assert_eq!(rd(&m, GPIO_OUT) & 0b11100, 0b11100, "nor the SIO");
    assert_eq!(rd(&m, GPIO_OE) & 0b11100, 0b11100);
    assert_eq!(
        rd(&m, GPIO_IN) & 0b11100,
        0b00100,
        "GPIO3 and 4 fell to their pull-downs; isolated GPIO2 still drives"
    );
    // GPIO4 gets its function back, GPIO3 stays on none.
    wr(&m, ctrl(4), 5);
    assert_eq!(rd(&m, GPIO_IN) & 0b11100, 0b10100);

    // PADS_BANK0 alone: every control but ISO.
    wr(&m, RESETS + SET, PADS);
    assert_eq!(rd(&m, pad(4)), 0, "held");
    wr(&m, RESETS + CLR, PADS);
    assert_eq!(rd(&m, pad(2)), 0x116, "isolated before, isolated after");
    assert_eq!(rd(&m, pad(4)), 0x016, "un-isolated before and after");
    assert_eq!(rd(&m, pad(9)), 0x116, "a pad nobody touched");
    assert_eq!(rd(&m, ctrl(4)), 5, "the mux was not reset");
    // The input buffers of the transparent pads are off again. GPIO2's
    // latch still holds the input enable it was isolated with, and its
    // output with it.
    assert_eq!(rd(&m, GPIO_IN) & 0b11100, 0b00100);
    for gpio in [2, 3, 4] {
        wr(&m, pad(gpio) + SET, 0x40);
    }
    // GPIO4 was driving all along, through a pad with its output enabled.
    assert_eq!(rd(&m, GPIO_IN) & 0b11100, 0b10100);
    // Let go of the isolation and GPIO2 takes what the core now presents:
    // no function, so its pull-down.
    wr(&m, pad(2) + CLR, 0x100);
    assert_eq!(rd(&m, GPIO_IN) & 0b11100, 0b10000);
}

// ---------------------------------------------------------------------------
// real firmware
// ---------------------------------------------------------------------------

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join("build-sdk-riscv").is_dir() {
        eprintln!(
            "{} has no build-sdk-riscv: skipping (scripts/fetch-testdata.sh rp2350 builds it \
             where a RISC-V toolchain is to be had)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

impl Board {
    /// Run until `needle` has appeared on the console or `ms` of guest time
    /// have passed; returns everything printed.
    fn run_until(&mut self, needle: &str, ms: u64) -> String {
        let mut out = String::new();
        for _ in 0..ms {
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            out.push_str(&String::from_utf8_lossy(&self.console.drain()));
            if out.contains(needle) {
                break;
            }
        }
        out
    }

    /// Where each core is, for a failure message.
    fn whereabouts(&self) -> String {
        self.cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                format!(
                    "core {n}: pc={:#010x} ra={:#010x}",
                    cpu.pc(),
                    cpu.x(1) as u32
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }
}

/// What `resets.c` prints, line for line. Every "after" and "rebooted" line
/// is the block's reset values as the datasheet's register listings give
/// them; the "before" lines are what the drivers programmed.
const EXPECTED: &[&str] = &[
    "rp2350: resets",
    // `runtime_init_post_clock_resets` released everything.
    "reset_done 1fffffff",
    // uart_init(9600) at clk_peri = 150 MHz, 7E2 with FIFOs, RXIM.
    "uart1 before: ibrd=976 fbrd=36 lcr_h=5e cr=301 imsc=10 dmacr=3",
    // spi_init(1 MHz): prescale 2, SCR 74; 16-bit, CPOL, CPHA; SSE.
    "spi0 before: cr0=4acf cr1=2 cpsr=2 dmacr=3 sr=03",
    // i2c_init(400 kHz): fast mode, a 375-cycle period split 150/225.
    "i2c0 before: con=165 tar=03c fs_hcnt=150 fs_lcnt=225 enable=1",
    "pwm before: csr=01 div=048 top=270f cc=09c40000 en=008 inte=008",
    // EN, READY, AINSEL = 2; FIFO EN with THRESH = 2, and EMPTY, which is a
    // live flag and not storage; DIV = 99.0.
    "adc before: cs=00002101 fcs=02000101 div=006300 inte=1",
    // Running at SM0, parked on the `jmp 3`, with one word pushed.
    "pio0 before: ctrl=1 clkdiv=00080000 pinctrl=040000a0 fstat=0f000e00 addr=3 inte=100",
    "timer1 before: armed=4 inte=4 intr=0 alarm2=*",
    "uart1 after: ibrd=0 fbrd=0 lcr_h=00 cr=300 imsc=00 dmacr=0",
    "uart1 again: ibrd=81 fbrd=24 lcr_h=70 cr=301 imsc=00 dmacr=3",
    "spi0 held: sr=00 periphid0=00 reset_done=0",
    "spi0 after: cr0=0000 cr1=0 cpsr=0 dmacr=0 sr=03",
    // Nothing on the bus: MISO reads its pull-up.
    "spi0 again: rx=ff periphid0=22",
    // IC_CON 0x65, IC_TAR 0x055, and the DW_apb_i2c fast-mode defaults.
    "i2c0 after: con=065 tar=055 fs_hcnt=6 fs_lcnt=13 enable=0",
    "i2c0 again: read=nack",
    "pwm counting: yes",
    "pwm after: csr=00 div=010 top=ffff cc=00000000 en=000 inte=000",
    "pwm stopped: yes",
    "pwm again: counting",
    // FCS.EMPTY again: the FIFO of a reset ADC is empty.
    "adc after: cs=00000000 fcs=00000100 div=000000 inte=0",
    // 1.65 V against 3.3 V, twelve bits.
    "adc again: 2048",
    "pio0 rx before: 21",
    "pio0 after: ctrl=0 clkdiv=00010000 pinctrl=14000000 fstat=0f000f00 addr=0 inte=0",
    "pio0 again: rx=21",
    "timer1 after: armed=0 inte=0 intr=0 alarm2=0",
    "timer1 restarted: yes",
    "timer1 again: alarm at its time",
    // GPIO15 an SIO output driving high; GPIO16 on PWM, pulled up, 12 mA.
    "io before: out=05 func=04 inte=f0000000 pin=1",
    "pads before: out=056 func=07a idle=116",
    "io after: out=1f func=1f inte=00000000 pin=0",
    "io spared: sio_out=1 sio_oe=1 pad=056",
    "io again: pin=1",
    // Reset values, but ISO as it was: clear on the two firmware used.
    "pads after: out=016 func=016 idle=116 pin=0",
    "pads spared: io=05",
    "pads again: pin=1",
    "rebooting",
    "rebooted: watchdog=1",
    "uart1 rebooted: ibrd=0 fbrd=0 lcr_h=00 cr=300 imsc=00 dmacr=0",
    "spi0 rebooted: cr0=0000 cr1=0 cpsr=0 dmacr=0 sr=03",
    "i2c0 rebooted: con=065 tar=055 fs_hcnt=6 fs_lcnt=13 enable=0",
    "pwm rebooted: csr=00 div=010 top=ffff cc=00000000 en=000 inte=000",
    "adc rebooted: cs=00000000 fcs=00000100 div=000000 inte=0",
    "pio0 rebooted: ctrl=0 clkdiv=00010000 pinctrl=14000000 fstat=0f000f00 addr=0 inte=0",
    "timer1 rebooted: armed=0 inte=0 intr=0 alarm2=0",
    // Both pads had been taken out of isolation, and a watchdog reboot does
    // not put them back: the pad registers are reset through `RESETS`, which
    // spares `ISO` (datasheet §9.7). Only the switched core losing power, or
    // a power-on, isolates a pad again.
    "pads rebooted: out=016 func=016",
    "io rebooted: out=1f func=1f",
    "done",
];

/// `EXPECTED` against what was printed; a `*` ends a line whose tail is a
/// time.
fn compare(rom: &str, out: &str, whereabouts: &str) {
    let lines: Vec<&str> = out.lines().collect();
    for (n, want) in EXPECTED.iter().enumerate() {
        let got = lines.get(n).copied().unwrap_or("<nothing>");
        let same = match want.strip_suffix('*') {
            Some(prefix) => got.starts_with(prefix),
            None => got == *want,
        };
        assert!(
            same,
            "{rom}: line {n}\n  expected {want:?}\n       got {got:?}\n\n{out}\n{whereabouts}"
        );
    }
    assert_eq!(lines.len(), EXPECTED.len(), "{rom}: {out}");
}

#[test]
fn pico_sdk_resets_each_peripheral_and_finds_it_at_its_reset_values() {
    let Some(dir) = corpus() else {
        return;
    };
    for (rom, revision) in [("bootrom-a2", 2), ("bootrom-a4", 3)] {
        let firmware = std::fs::read(dir.join("build-sdk-riscv/resets.bin"))
            .unwrap_or_else(|e| panic!("resets.bin: {e} (rerun scripts/fetch-testdata.sh rp2350)"));
        let image =
            std::fs::read(dir.join(rom).join("bootrom-combined.bin")).expect("the ROM image");
        let mut b = board(image, firmware, revision);
        let out = b.run_until("done\r\n", 4000);
        compare(rom, &out, &b.whereabouts());
        // UART1 came back from its reset still attached to its port: what
        // `uart_puts` sent after the second `uart_init` arrived. stdio's
        // CRLF translation is UART0's; `uart_puts` on UART1 has its own.
        let said = String::from_utf8_lossy(&b.uart1.drain()).replace('\r', "");
        assert_eq!(said, "uart1 alive\n", "{rom}");
    }
}
