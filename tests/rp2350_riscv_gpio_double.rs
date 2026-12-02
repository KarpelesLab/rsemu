//! GPIO and `double` arithmetic under a stock pico-sdk program on the
//! `rp2350a-riscv` board, behind the real boot ROM: the RISC-V twin of
//! `tests/rp2350_coproc.rs`, on the same fixture source
//! (`tests/fixtures/rp2350-sdk/gpio_dcp.c`).
//!
//! On Arm that fixture is a test of two coprocessors. **A Hazard3 has
//! neither**, and that is what this file is about: the same C program has to
//! come out the same through the other route pico-sdk takes on RISC-V.
//!
//! * `hardware_gpio`'s inline functions are loads and stores of the SIO's
//!   GPIO registers, so the pin half is the Arm test's, assertion for
//!   assertion: the test watches the pins from outside and plays the outside
//!   world on one of them.
//! * Every `double` operation is the compiler's soft-float library and
//!   newlib's `sqrt` and `fma`, executed by the interpreter an instruction at
//!   a time — a few million instructions of add-with-carry, shifts,
//!   `clz` and multiplies, which is as good a test of RV32IM and Zbb as
//!   anything here. The fixture prints the bit pattern of every result of
//!   add, subtract, multiply, divide, compare, `fma`, `sqrt` and the
//!   conversions over tables of operands, and this test computes each one
//!   with the host's `f64` and compares them **exactly**.
//!
//! "Exactly" has no exception here. The Arm part's coprocessor flushes
//! denormals to zero (datasheet §3.6.2.9), and `tests/rp2350_coproc.rs`
//! models that in its expected values; software floating point is IEEE 754
//! with gradual underflow, which is what the host computes.
//!
//! Like `tests/rp2350_riscv.rs` this needs the corpus
//! (`scripts/fetch-testdata.sh rp2350`) and runs when `RSEMU_RP2350_DIR`
//! names it:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_gpio_double -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::device::Device;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::core::wire::Level;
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

/// What the fixture expects on the board: GP2 jumpered to GP3, GP6 to GP12,
/// and GP10 on one net with GP11 — GP10 being the pin this test drives.
const JUMPERS: &str = "
  wire io_bank0.gpio2  -> io_bank0.gpio3
  wire io_bank0.gpio6  -> io_bank0.gpio12
  wire io_bank0.gpio10 -> io_bank0.gpio11
";

const GPIO_IN: u64 = 0xd000_0004;
const GPIO_OUT: u64 = 0xd000_0010;
const GPIO_OE: u64 = 0xd000_0030;

struct Board {
    machine: Machine,
    cpus: Vec<Arc<Hart>>,
    console: Arc<CharPort>,
    out: String,
}

/// The catalog's `rp2350a-riscv` with [`JUMPERS`] soldered on, around `rom` and a
/// flash holding `firmware`.
fn board(rom: Vec<u8>, firmware: Vec<u8>) -> Board {
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
    let end = entry.source.rfind('}').expect("a machine block");
    let source = format!("{}{JUMPERS}{}", &entry.source[..end], &entry.source[end..]);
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
    let machine = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    Board {
        machine,
        cpus: cores.all(),
        console,
        out: String::new(),
    }
}

impl Board {
    /// Run until a whole line starting with `prefix` has been printed, or
    /// `ms` of guest time have passed; returns that line.
    fn line(&mut self, prefix: &str, ms: u64) -> String {
        for _ in 0..=ms {
            if let Some(line) = self
                .out
                .split_inclusive('\n')
                .find(|l| l.starts_with(prefix) && l.ends_with('\n'))
            {
                return line.trim_end().to_string();
            }
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            self.out
                .push_str(&String::from_utf8_lossy(&self.console.drain()));
        }
        panic!(
            "no `{prefix}` line after {ms} ms. Console: {:?}\n{}",
            self.out,
            self.whereabouts()
        );
    }

    /// Where each core is, for a failure message.
    fn whereabouts(&self) -> String {
        self.cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                format!(
                    "core {n}: pc={:#010x} ra={:#010x} sp={:#010x} a0={:#x} a1={:#x} mcause={:#x}",
                    cpu.pc(),
                    cpu.x(1) as u32,
                    cpu.x(2) as u32,
                    cpu.x(10) as u32,
                    cpu.x(11) as u32,
                    cpu.csrs().mcause,
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

    /// How many exceptions — not interrupts — the cores have taken. The
    /// fixture takes none: an instruction this core did not implement would
    /// be one, and so would a wild access. The `ebreak` pico-sdk's `_exit`
    /// sits in once `main` has returned is not counted.
    fn exceptions(&self) -> u64 {
        self.cpus
            .iter()
            .flat_map(|cpu| cpu.exceptions().unwrap_or_default())
            .filter(|e| !e.asynchronous && e.name != "breakpoint")
            .map(|e| e.count)
            .sum()
    }

    /// A SIO register, read from outside either core.
    fn sio(&self, addr: u64) -> u32 {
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

    /// The net `io_bank0.<pin>` drives, and the id it drives it with.
    fn net(&self, pin: &str) -> (Arc<rsemu::core::wire::Wire>, rsemu::core::wire::WireId) {
        let bank = self.machine.device_index("io_bank0").expect("the bank");
        self.machine
            .nets()
            .iter()
            .find_map(|net| {
                let source = net
                    .sources()
                    .iter()
                    .find(|s| s.device == bank && s.port == pin)?;
                Some((Arc::clone(net.wire()), source.id))
            })
            .unwrap_or_else(|| panic!("no net is driven by {pin}"))
    }

    /// What `io_bank0.<pin>` is putting on its net.
    fn pin_drives_high(&self, pin: &str) -> bool {
        let (wire, id) = self.net(pin);
        wire.level_of(id) == Some(Level::High)
    }

    /// Be the outside world on `io_bank0.<pin>`, a pin the firmware leaves
    /// alone: hold its net at `level`.
    fn hold(&self, pin: &str, level: bool) {
        let (wire, id) = self.net(pin);
        wire.set(id, Level::from_bool(level));
    }
}

fn start() -> Option<Board> {
    let dir = corpus()?;
    let firmware =
        std::fs::read(dir.join("build-sdk-riscv/gpio_dcp.bin")).expect("the built fixture");
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    let mut b = board(rom, firmware);
    b.line("rp2350: gpio_dcp", 2000);
    Some(b)
}

// ---------------------------------------------------------------------------
// GPIO
// ---------------------------------------------------------------------------

/// GP6..GP9, GP12 and GP3: the pins the fixture reports.
const GROUP: u32 = 0xf << 6;
const ECHO: u32 = 1 << 12;
const LOOP_IN: u32 = 1 << 3;
const LOOP_OUT: u32 = 1 << 2;

#[test]
fn the_sio_registers_move_the_pins_and_read_them() {
    let Some(mut b) = start() else { return };

    // `gpio_put` on GP2 reaches GP3 through the jumper, and `gpio_get` reads
    // it: a bit write and an input read, both through the SIO's registers.
    assert_eq!(b.line("loop 1", 100), "loop 1 -> 1");
    assert_eq!(b.line("loop 0", 100), "loop 0 -> 0");

    // GP6 and GP8 high, by `gpio_set_dir_masked` and `gpio_put_masked`.
    assert_eq!(b.line("A ", 100), "A in 00001140 echo 1 dir 10 level 10");
    // The firmware is now waiting on GP11. From outside: the SIO's registers
    // hold what the firmware wrote, the pads carry it, and GP6 is driving
    // the net GP12 hangs on.
    assert_eq!(b.sio(GPIO_OE) & (GROUP | ECHO | LOOP_OUT), GROUP | LOOP_OUT);
    assert_eq!(b.sio(GPIO_OUT) & (GROUP | LOOP_OUT), 0x5 << 6);
    assert_eq!(b.sio(GPIO_IN) & (GROUP | ECHO | LOOP_IN), 0x1140);
    assert!(b.pin_drives_high("gpio6"));
    assert!(!b.pin_drives_high("gpio2"));

    // Raise GP10: the firmware sees it on GP11 and goes on.
    b.hold("gpio10", true);
    assert_eq!(b.line("B ", 100), "B in 000010c0 echo 1 host 1");
    assert_eq!(
        b.sio(GPIO_OUT) & GROUP,
        0x3 << 6,
        "xor, then set 6 and clr 9"
    );
    assert_eq!(b.sio(GPIO_IN) & (GROUP | ECHO), 0x10c0);
    assert!(b.pin_drives_high("gpio6"));

    b.hold("gpio10", false);
    assert_eq!(b.line("C ", 100), "C in 00001248 loop 1 host 0 dir 01");
    assert_eq!(b.sio(GPIO_OE) & GROUP, 0xd << 6, "GP7 is an input again");
    assert_eq!(b.sio(GPIO_IN) & (GROUP | ECHO | LOOP_IN), 0x1248);
    assert!(b.pin_drives_high("gpio2"));

    b.hold("gpio10", true);
    assert_eq!(b.line("D ", 100), "D in 00000280");
    assert_eq!(b.sio(GPIO_IN) & (GROUP | ECHO), 0x280);
    assert!(!b.pin_drives_high("gpio6"));
    assert_eq!(b.exceptions(), 0, "{}", b.whereabouts());
}

// ---------------------------------------------------------------------------
// Doubles
// ---------------------------------------------------------------------------

/// `operands` in the fixture.
const OPERANDS: [u64; 22] = [
    0x0000000000000000,
    0x8000000000000000,
    0x3ff0000000000000,
    0xbff8000000000000,
    0x4008000000000000,
    0x3fb999999999999a,
    0x3ff0000000000001,
    0x3fefffffffffffff,
    0x419d6f34547e6b75,
    0xbefa36e2eb1c432d,
    0x7fefffffffffffff,
    0x7fe1ccf385ebc8a0,
    0x0010000000000000,
    0x80159283b3d6b1c5,
    0x0000000000000001,
    0x000fffffffffffff,
    0x7ff0000000000000,
    0xfff0000000000000,
    0x7ff8000000000000,
    0x4340000000000001,
    0x3ca0000000000000,
    0xc01c000000000000,
];

/// `fma_operands` in the fixture.
const FMA_OPERANDS: [u64; 9] = [
    0x3ff8000000000000,
    0xc008000000000000,
    0x3fb999999999999a,
    0x3ff0000000000001,
    0xbfefffffffffffff,
    0x4341c37937e08000,
    0xbc9cd2b297d889bc,
    0x0000000000000000,
    0x7ff0000000000000,
];

/// `unary` in the fixture.
const UNARY: [u64; 37] = [
    0x0000000000000000,
    0x8000000000000000,
    0x3ff0000000000000,
    0x4000000000000000,
    0x4010000000000000,
    0x3fe0000000000000,
    0xbfe0000000000000,
    0x3fefffffffffffff,
    0x4002666666666666,
    0xc002666666666666,
    0x4004000000000000,
    0x400c000000000000,
    0x41dfffffffc00000,
    0x41dfffffffe00000,
    0x41e0000000000000,
    0xc1e0000000000000,
    0xc1e0000000200000,
    0x41efffffffe00000,
    0x41f0000000000000,
    0x42a0000000000000,
    0x43dfffffffffffff,
    0xc3d0000000000001,
    0x43e0000000000000,
    0x43f0000000000000,
    0x47efffffe0000000,
    0x47effffff0000000,
    0x3ff0000010000000,
    0x3ff0000030000000,
    0x380fffffc0000000,
    0x3810000000000000,
    0x419d6f34547e6b75,
    0x7fefffffffffffff,
    0x0010000000000000,
    0x000fffffffffffff,
    0x7ff0000000000000,
    0xfff0000000000000,
    0x7ff8000000000000,
];

/// `integers` in the fixture.
const INTEGERS: [i64; 16] = [
    0,
    1,
    -1,
    2147483647,
    -2147483648,
    123456789,
    -987654321,
    4294967295,
    16777217,
    9007199254740993,
    9007199254740995,
    -9007199254740993,
    i64::MAX,
    i64::MIN,
    1152921504606846977,
    -4611686018427387905,
];

/// `singles` in the fixture.
const SINGLES: [u32; 12] = [
    0x00000000, 0x80000000, 0x3f800000, 0xc0490fdb, 0x7f7fffff, 0x00800000, 0x3dcccccd, 0x7f800000,
    0xff800000, 0x7fc00000, 0x4b800001, 0x33800000,
];

/// What the Arm twin of this test flushes — a denormal operand or result —
/// is left alone here: software floating point has gradual underflow, and so
/// does the host. Kept as a function so the two files read alike.
fn flush(x: f64) -> f64 {
    x
}

/// A product or quotient, rounded once as IEEE 754 rounds it.
fn scaled(x: f64, y: f64, op: impl Fn(f64, f64) -> f64) -> f64 {
    op(x, y)
}

/// Bit-for-bit, except that any NaN is a NaN.
#[track_caller]
fn same(got: u64, want: f64, what: &str) {
    let g = f64::from_bits(got);
    assert!(
        got == want.to_bits() || (g.is_nan() && want.is_nan()),
        "{what}: the firmware computed {got:#018x} ({g:e}), the host {:#018x} ({want:e})",
        want.to_bits()
    );
}

fn hex(field: &str) -> u64 {
    u64::from_str_radix(field, 16).unwrap_or_else(|e| panic!("`{field}`: {e}"))
}

#[test]
fn double_arithmetic_in_software_is_correctly_rounded() {
    let Some(mut b) = start() else { return };
    // Let it through the GPIO part.
    b.line("A ", 100);
    b.hold("gpio10", true);
    b.line("B ", 100);
    b.hold("gpio10", false);
    b.line("C ", 100);
    b.hold("gpio10", true);
    b.line("done", 20_000);
    assert_eq!(b.exceptions(), 0, "{}", b.whereabouts());
    let out = b.out.clone();
    let lines: Vec<Vec<&str>> = out
        .lines()
        .map(|l| l.split_whitespace().collect())
        .collect();
    let of = |tag: &str| -> Vec<&Vec<&str>> {
        lines.iter().filter(|l| l.first() == Some(&tag)).collect()
    };

    // -- every pairing: + - * / and the comparisons --------------------------
    let binary = of("b");
    assert_eq!(binary.len(), OPERANDS.len() * OPERANDS.len());
    for l in binary {
        let (i, j): (usize, usize) = (l[1].parse().unwrap(), l[2].parse().unwrap());
        let (x, y) = (f64::from_bits(OPERANDS[i]), f64::from_bits(OPERANDS[j]));
        let (fx, fy) = (flush(x), flush(y));
        let at = format!("{x:e} and {y:e}");
        same(hex(l[3]), flush(fx + fy), &format!("sum of {at}"));
        same(hex(l[4]), flush(fx - fy), &format!("difference of {at}"));
        same(
            hex(l[5]),
            scaled(x, y, |a, b| a * b),
            &format!("product of {at}"),
        );
        same(
            hex(l[6]),
            scaled(x, y, |a, b| a / b),
            &format!("quotient of {at}"),
        );
        let want = u64::from(fx < fy)
            | u64::from(fx <= fy) << 1
            | u64::from(fx == fy) << 2
            | u64::from(fx >= fy) << 3
            | u64::from(fx > fy) << 4
            | u64::from(fx != fy) << 5
            | u64::from(fx.is_nan() || fy.is_nan()) << 6;
        assert_eq!(hex(l[7]), want, "comparisons of {at}");
    }

    // -- fma: on this platform, a multiply and then an add --------------------
    // Not a fused one. pico-sdk supplies its own `fma` on Arm (the
    // coprocessor's); on RISC-V the image links newlib's generic one, which
    // is `__muldf3` then `__adddf3` — two roundings (see `<fma>` in
    // `build-sdk-riscv/gpio_dcp.dis`). So that is what the host computes
    // here: the test is of the processor, not of newlib's choice.
    let fused = of("f");
    assert_eq!(fused.len(), FMA_OPERANDS.len() * FMA_OPERANDS.len());
    for l in fused {
        let (i, j): (usize, usize) = (l[1].parse().unwrap(), l[2].parse().unwrap());
        let (x, y) = (
            f64::from_bits(FMA_OPERANDS[i]),
            f64::from_bits(FMA_OPERANDS[j]),
        );
        for (k, z) in FMA_OPERANDS.iter().map(|&z| f64::from_bits(z)).enumerate() {
            same(
                hex(l[3 + k]),
                x * y + z,
                &format!("fma({x:e}, {y:e}, {z:e})"),
            );
        }
    }

    // -- sqrt, and the conversions out of double ------------------------------
    let unary = of("u");
    assert_eq!(unary.len(), UNARY.len());
    for l in unary {
        let x = f64::from_bits(UNARY[l[1].parse::<usize>().unwrap()]);
        let fx = flush(x);
        same(hex(l[2]), fx.sqrt(), &format!("sqrt({x:e})"));
        let single = fx as f32;
        let got = f32::from_bits(hex(l[5]) as u32);
        assert!(
            got.to_bits() == single.to_bits() || (got.is_nan() && single.is_nan()),
            "(float){x:e}: {:#010x}, the host {:#010x}",
            got.to_bits(),
            single.to_bits()
        );
        // C leaves a NaN's conversion to an integer undefined; the rest
        // saturate, which Rust's `as` does too.
        if !x.is_nan() {
            assert_eq!(hex(l[3]) as u32, fx as i32 as u32, "(int32_t){x:e}");
            assert_eq!(hex(l[4]) as u32, fx as u32, "(uint32_t){x:e}");
            assert_eq!(hex(l[6]), fx as i64 as u64, "(int64_t){x:e}");
            assert_eq!(hex(l[7]), fx as u64, "(uint64_t){x:e}");
        }
    }

    // -- and into it ----------------------------------------------------------
    let integers = of("i");
    assert_eq!(integers.len(), INTEGERS.len());
    for l in integers {
        let n = INTEGERS[l[1].parse::<usize>().unwrap()];
        same(
            hex(l[2]),
            f64::from(n as i32),
            &format!("(double)(int32_t){n}"),
        );
        same(
            hex(l[3]),
            f64::from(n as u32),
            &format!("(double)(uint32_t){n}"),
        );
        same(hex(l[4]), n as f64, &format!("(double)(int64_t){n}"));
        same(
            hex(l[5]),
            n as u64 as f64,
            &format!("(double)(uint64_t){n}"),
        );
    }
    let singles = of("s");
    assert_eq!(singles.len(), SINGLES.len());
    for l in singles {
        let f = f32::from_bits(SINGLES[l[1].parse::<usize>().unwrap()]);
        same(hex(l[2]), f64::from(f), &format!("(double){f:e}f"));
    }

    // -- printf's digits, which are more of the same arithmetic --------------
    let printed = of("p");
    assert_eq!(printed.len(), 1, "{out}");
    let values: Vec<f64> = printed[0][1..].iter().map(|v| v.parse().unwrap()).collect();
    let wants = [1.0 / 3.0, 0.1 + 0.2, 3f64.sqrt(), 1.0 / 3e300];
    assert_eq!(values.len(), wants.len());
    for (got, want) in values.iter().zip(wants) {
        assert!(
            ((got - want) / want).abs() < 1e-6,
            "printf gave {got:e} for {want:e}: {:?}",
            printed[0]
        );
    }
}
