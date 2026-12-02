//! **The RISC-V twin of `tests/rp2350_pio.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! The RP2350's PIO blocks under pico-sdk's own driver, watched from the
//! pins.
//!
//! `tests/fixtures/rp2350-sdk/pio.c` runs six small programs (`pio.pio`,
//! assembled by the SDK's pioasm) on the catalog's `rp2350a-riscv`. Three of them
//! exist to be measured from outside: the test hangs a probe on
//! `io_bank0.gpio2`, `gpio3` and `gpio6`, stamps every edge with the
//! `clk_sys` tick the PIO stands on when it drives it, and then
//!
//! * checks the square wave's period to the tick, at a fractional divider;
//! * decodes the UART transmitter's waveform back into the bytes sent;
//! * decodes the WS2812 stream back into its pixels from the pulse widths.
//!
//! The other three report on the console: a word shifted from one state
//! machine to another over two pins (out through the mux, back through the
//! input synchronisers), interrupts from PIO1 counted by a handler, and the
//! FIFOs and forced instructions of PIO2.
//!
//! Like `tests/rp2350_sdk.rs`, the firmware test runs when `RSEMU_RP2350_DIR`
//! names the fetched corpus:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_pio -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::device::Device;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink, WireSource};
use rsemu::cpu::riscv::Hart;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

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

struct Board {
    machine: Machine,
    cpus: Vec<Arc<Hart>>,
    console: Arc<CharPort>,
}

/// Build the catalog's `rp2350a-riscv` around `rom` and a flash holding `firmware`.
fn board(rom: Vec<u8>, firmware: Vec<u8>) -> Board {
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
        .with_bindings(bindings);
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    Board {
        machine,
        cpus: cores.all(),
        console,
    }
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
                    "core {n}: pc={:#010x} ra={:#010x} sp={:#010x} a0={:#x} a1={:#x}",
                    cpu.pc(),
                    cpu.x(1) as u32,
                    cpu.x(2) as u32,
                    cpu.x(10) as u32,
                    cpu.x(11) as u32,
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

    fn rd(&self, addr: u64) -> u32 {
        self.machine
            .space("mem")
            .expect("the memory space")
            .read(
                addr,
                Width::U32,
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
    }

    fn wr(&self, addr: u64, value: u32) {
        self.machine
            .space("mem")
            .expect("the memory space")
            .write(
                addr,
                Width::U32,
                u64::from(value),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
    }

    /// Hang a probe on `io_bank0.gpio{pin}`: the pin's own wire, as a board
    /// file's `wire io_bank0.gpioN -> something.in` would make it.
    fn tap(&self, pin: u32) -> Tap {
        let pio = Arc::clone(self.machine.device("pio0").expect("pio0").device());
        let io = self.machine.device("io_bank0").expect("io_bank0").device();
        let id = WireIdAllocator::new().alloc();
        let probe = Arc::new(Probe {
            pio,
            edges: Mutex::new(Vec::new()),
        });
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        io.connect(
            &format!("gpio{pin}"),
            WireSource::new(Arc::clone(&wire), id),
        )
        .expect("the bank drives its pins");
        Tap { _wire: wire, probe }
    }
}

/// Every level a pin's wire was driven to, with the `clk_sys` tick the PIO
/// group stood on at that moment. The group drives each pad change standing
/// on the tick it happens at, so for a PIO-driven pin this is the edge's
/// time, exactly.
#[derive(Debug)]
struct Probe {
    pio: Arc<dyn Device>,
    edges: Mutex<Vec<(u64, bool)>>,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.edges
            .lock()
            .unwrap()
            .push((self.pio.current_tick(), level.is_high()));
    }
}

struct Tap {
    _wire: Arc<Wire>,
    probe: Arc<Probe>,
}

impl Tap {
    /// The level changes, in order: `(tick, new level)`.
    fn edges(&self) -> Vec<(u64, bool)> {
        let mut out: Vec<(u64, bool)> = Vec::new();
        for &(tick, level) in self.probe.edges.lock().unwrap().iter() {
            if out.last().is_none_or(|last| last.1 != level) {
                out.push((tick, level));
            }
        }
        // The first entry is where the wire stood, not a change.
        out.remove(0);
        out
    }

    /// The high pulses: `(rise, fall)`.
    fn pulses(&self) -> Vec<(u64, u64)> {
        let edges = self.edges();
        let mut out = Vec::new();
        let mut rise = None;
        for (tick, level) in edges {
            match (level, rise) {
                (true, _) => rise = Some(tick),
                (false, Some(at)) => {
                    out.push((at, tick));
                    rise = None;
                }
                (false, None) => {}
            }
        }
        out
    }
}

const RESETS: u64 = 0x4002_0000;
const IO_BANK0: u64 = 0x4002_8000;
const PADS_BANK0: u64 = 0x4003_8000;
const SIO_GPIO_IN: u64 = 0xd000_0004;
const PIO: [u64; 3] = [0x5020_0000, 0x5030_0000, 0x5040_0000];
const XOR: u64 = 0x1000;
const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

const CTRL: u64 = 0x000;
const FSTAT: u64 = 0x004;
const IRQ: u64 = 0x030;
const IRQ_FORCE: u64 = 0x034;
const DBG_PADOUT: u64 = 0x03c;
const DBG_CFGINFO: u64 = 0x044;
const SM0_CLKDIV: u64 = 0x0c8;
const SM0_INSTR: u64 = 0x0d8;
const SM0_PINCTRL: u64 = 0x0dc;
const IRQ0_INTE: u64 = 0x170;
const IRQ0_INTS: u64 = 0x178;

/// The three blocks answer where the datasheet puts them, run as one group,
/// and reach the pins through the function mux. No firmware: the registers
/// are driven from here.
#[test]
fn the_blocks_are_mapped_joined_and_muxed_to_the_pins() {
    let b = board(vec![0; 32 * 1024], Vec::new());
    // No ROM and no SDK ran, so nothing has released a reset: every block is
    // still held, and reads zero. `unreset_block_wait` for IO_BANK0,
    // PADS_BANK0 and the three PIOs, as `runtime_init_early_resets` does.
    assert_eq!(b.rd(PIO[0] + DBG_CFGINFO), 0, "held in reset at power-on");
    b.wr(RESETS + CLR, (1 << 6) | (1 << 9) | (7 << 11));
    for base in PIO {
        assert_eq!(b.rd(base + DBG_CFGINFO), 0x1020_0404);
        assert_eq!(b.rd(base + FSTAT), 0x0f00_0f00);
        assert_eq!(b.rd(base + SM0_CLKDIV), 0x0001_0000);
        b.wr(base + SET + IRQ0_INTE, 1 << 8);
        b.wr(base + IRQ_FORCE, 1);
        assert_eq!(b.rd(base + IRQ0_INTS), 1 << 8);
        b.wr(base + CLR + IRQ, 1);
        assert_eq!(b.rd(base + IRQ0_INTS), 0);
    }
    // One write to PIO1's CTRL enables state machine 2 of all three
    // (NEXT_PIO_MASK, PREV_PIO_MASK, NEXTPREV_SM_ENABLE).
    b.wr(PIO[1] + CTRL, (1 << 2) | (4 << 16) | (4 << 20) | (1 << 24));
    assert_eq!(PIO.map(|base| b.rd(base + CTRL)), [4, 4, 4]);
    b.wr(PIO[0] + CTRL, (4 << 16) | (4 << 20) | (1 << 25));
    assert_eq!(PIO.map(|base| b.rd(base + CTRL)), [0, 0, 0]);

    // gpio_set_function(7, GPIO_FUNC_PIO2), then set pindirs/pins by forced
    // instruction: the level shows on the pin, where the SIO reads it.
    let pad = PADS_BANK0 + 4 + 4 * 7;
    b.wr(pad + XOR, (b.rd(pad) ^ 0x40) & 0xc0);
    b.wr(IO_BANK0 + 4 + 8 * 7, 8);
    b.wr(pad + CLR, 0x100);
    b.wr(PIO[2] + SM0_PINCTRL, (1 << 26) | (7 << 5));
    b.wr(PIO[2] + SM0_INSTR, 0xe081); // set pindirs, 1
    assert_eq!(b.rd(SIO_GPIO_IN) & (1 << 7), 0);
    b.wr(PIO[2] + SM0_INSTR, 0xe001); // set pins, 1
    assert_eq!(b.rd(PIO[2] + DBG_PADOUT), 1 << 7);
    assert_eq!(b.rd(SIO_GPIO_IN) & (1 << 7), 1 << 7);
    assert_eq!(
        b.rd(IO_BANK0 + 8 * 7) & (3 << 8 | 3 << 12),
        1 << 9 | 1 << 13
    );
    // PIO1 driving the same pad register bit changes nothing: the pin is
    // PIO2's.
    b.wr(PIO[2] + SM0_INSTR, 0xe000); // set pins, 0
    b.wr(PIO[1] + SM0_PINCTRL, (1 << 26) | (7 << 5));
    b.wr(PIO[1] + SM0_INSTR, 0xe081);
    b.wr(PIO[1] + SM0_INSTR, 0xe001);
    assert_eq!(b.rd(SIO_GPIO_IN) & (1 << 7), 0);
    b.wr(IO_BANK0 + 4 + 8 * 7, 7);
    assert_eq!(b.rd(SIO_GPIO_IN) & (1 << 7), 1 << 7);
}

/// Decode an 8N1 waveform: `bit256` is one bit time in 1/256ths of a tick.
fn decode_uart(edges: &[(u64, bool)], bit256: u64) -> Vec<u8> {
    let level_at = |tick256: u64| {
        edges
            .iter()
            .take_while(|(tick, _)| tick * 256 <= tick256)
            .last()
            .is_none_or(|(_, level)| *level)
    };
    let mut bytes = Vec::new();
    let mut after = 0u64;
    for &(tick, level) in edges {
        let start = tick * 256;
        if level || start < after {
            continue;
        }
        // A start bit: sample the middle of each of the eight that follow.
        let mut byte = 0u8;
        for bit in 0..8 {
            if level_at(start + bit256 * (2 * bit + 3) / 2) {
                byte |= 1 << bit;
            }
        }
        assert!(level_at(start + bit256 * 19 / 2), "a stop bit");
        bytes.push(byte);
        after = start + bit256 * 19 / 2;
    }
    bytes
}

/// `pio.c` on the stock board.
#[test]
fn pico_sdk_drives_the_pio_blocks() {
    let Some(dir) = corpus() else { return };
    let firmware = std::fs::read(dir.join("build-sdk-riscv/pio.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let mut b = board(rom, firmware);
    let square = b.tap(2);
    let uart = b.tap(3);
    let leds = b.tap(6);
    // stdio translates `\n` to CRLF. The last line, not the "... done"s
    // before it.
    let out = b.run_until("\ndone\r\n", 4000);
    let lines: Vec<&str> = out.lines().collect();
    let expected = [
        "rp2350: pio",
        "pio version 1, 32 instructions",
        "square done",
        "uart done",
        // Each word went out of one state machine and into another, a bit
        // at a time, over GP4 and GP5.
        "link: cafef00d 12345678 80000001",
        // Five `irq wait 0`, five handler runs, and the program at `halt`.
        "irqs 5, flags 0, pc 3",
        // set x, 21 / in x, 32 and then mov isr, ~x / push, by SMx_INSTR.
        "exec 21 ffffffea",
        "complement: fffffffe ffffdfff fbffffff",
        // Ten words into a machine nobody reads from: four results queued,
        // a fifth stalled in the shifter, a sixth pulled, four waiting.
        "levels tx 4 rx 4, full 1, stalled 1",
        "drained tx 0 rx 0",
        "ws2812 done",
        "done",
    ];
    assert_eq!(lines, expected, "console: {out:?}\n{}", b.whereabouts());

    // ---- the square wave: clk_sys / 125.5, two cycles high, two low ----
    // The divider alternates periods of 125 and 126 ticks, so two cycles are
    // always 251 and four always 502: no jitter at all at this divisor.
    let pulses = square.pulses();
    // The firmware lets it run for a busy-wait of 2 ms, which the board's
    // timer resolves to within a scheduling round: 300 to 600 periods.
    assert!(
        (250..650).contains(&pulses.len()),
        "about 2 ms of a 502-tick period: {} pulses",
        pulses.len()
    );
    // The last pulse is cut short by the firmware stopping the machine.
    let whole = &pulses[..pulses.len() - 1];
    for pair in whole.windows(2) {
        assert_eq!(pair[1].0 - pair[0].0, 502, "rise to rise, at {:?}", pair[0]);
    }
    for pulse in whole {
        assert_eq!(pulse.1 - pulse.0, 251, "high time, at {pulse:?}");
    }

    // ---- the UART: 8 cycles a bit at clk_sys / (162 + 195/256) ----
    let bit256 = 8 * (162 * 256 + 195);
    let edges = uart.edges();
    let bytes = decode_uart(&edges, bit256);
    assert_eq!(
        String::from_utf8_lossy(&bytes),
        "PIO says hi\n",
        "decoded from {} edges",
        edges.len()
    );
    // And every edge inside a character is a whole number of bit times
    // from the one before, to within the divider's one tick of jitter.
    let first_start = edges.iter().position(|e| !e.1).expect("a start bit");
    let mut exact = 0;
    for pair in edges[first_start..].windows(2) {
        let gap = (pair[1].0 - pair[0].0) * 256;
        let bits = (gap + bit256 / 2) / bit256;
        if (1..=9).contains(&bits) {
            assert!(
                gap.abs_diff(bits * bit256) <= 256,
                "an edge {} ticks after the last, which is not {bits} bit times",
                gap / 256
            );
            exact += 1;
        }
    }
    assert!(exact > 40, "{exact} edges checked");

    // ---- WS2812: ten cycles a bit at clk_sys / 18.75 ----
    // High for three cycles (56.25 ticks) is a zero, six (112.5) a one.
    let pulses = leds.pulses();
    assert_eq!(pulses.len(), 72, "three pixels of 24 bits");
    let mut pixels = [0u32; 3];
    for (i, pulse) in pulses.iter().enumerate() {
        let high = pulse.1 - pulse.0;
        let one = match high {
            56 | 57 => false,
            112 | 113 => true,
            other => panic!("bit {i}: high for {other} ticks"),
        };
        pixels[i / 24] = (pixels[i / 24] << 1) | u32::from(one);
        if i > 0 {
            let period = pulse.0 - pulses[i - 1].0;
            assert!(
                (187..=188).contains(&period),
                "bit {i}: {period} ticks after the last"
            );
        }
    }
    assert_eq!(pixels, [0x00ff00, 0x123456, 0xa5c30f]);
}
