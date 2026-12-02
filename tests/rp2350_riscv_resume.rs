//! **The RISC-V twin of `tests/rp2350_resume.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! `rp2350a-riscv` resumes from its own snapshot, taken at any instant of any
//! firmware in the corpus, and goes on exactly as the machine that was never
//! stopped.
//!
//! The per-device round-trip tests show that a chunk a device writes loads
//! back into the same bytes. That is necessary and a long way from enough: a
//! machine has state that is in no chunk it re-saves differently — what a
//! device *derives* on load, what the scheduler and the clock forest keep on
//! a device's behalf — and a restored machine whose snapshot is byte for byte
//! the saved one can still be a different machine a millisecond later. The
//! board's two worst cases were exactly that (`core::clock`,
//! `a_restore_keeps_the_unit_of_a_tree_re_rated_and_put_back` and its
//! neighbours). So this file asks the only question that settles it: run the
//! real boot ROM and real pico-sdk firmware, stop *everywhere*, restore, and
//! compare with the machine that kept going.
//!
//! For every `.bin` in the corpus (`RSEMU_RP2350_DIR`, as
//! `tests/rp2350_sdk.rs`):
//!
//! * one machine runs straight through, in slices of irregular length — a
//!   fraction of a millisecond to a few of them through the first 150 ms,
//!   where the ROM, the clock bring-up and most of what a fixture does
//!   happen, and longer after — and its state hash and console output are
//!   noted at every slice boundary;
//! * at **every** boundary a snapshot is taken and loaded into a machine
//!   that has a history of its own (the one that resumed the previous
//!   snapshot — which is what a rewind is), which must then be in the saved
//!   state, and match the straight machine's hash and console output at each
//!   of the next several boundaries;
//! * at every few boundaries the same snapshot is loaded into a freshly
//!   built machine — what another process does with a snapshot file — which
//!   is held to the straight machine at every boundary **to the end of the
//!   run**;
//! * and at others it is loaded into a machine built with `idle-skip` the
//!   other way round, which must be indistinguishable: the skip is derived,
//!   so the two kinds of machine take each other's snapshots.
//!
//! A failure names the fixture, the instant of the snapshot, the first
//! boundary that differs and each device chunk that differs there.
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_resume -- --nocapture
//! ```
//!
//! `RSEMU_RP2350_RESUME=<name>[,<name>…]` restricts it to some fixtures.

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::{Path, PathBuf};
use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::state::StateReader;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// What `tests/rp2350_coproc.rs` solders on for `gpio_dcp`.
const JUMPERS: &str = "
  wire io_bank0.gpio2  -> io_bank0.gpio3
  wire io_bank0.gpio6  -> io_bank0.gpio12
  wire io_bank0.gpio10 -> io_bank0.gpio11
";

/// What `tests/rp2350_spi_i2c.rs` puts on the buses for `bus`.
#[cfg(feature = "dev-at24c")]
const TARGETS: &str = r#"
  object eeprom "atmel.at24c" { clock = xtal / 12000, bus = "i2c0", chip = 0, write-ticks = 5 }
  object nor    "flash.spinor" { size = 1M, bus = "spi0", cs = 0 }
  wire io_bank0.gpio17 -> spi0.csn0 { pull = "up" }
"#;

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

/// Everything a board of one fixture is built from.
struct Recipe {
    name: String,
    source: String,
    rom: Vec<u8>,
    firmware: Vec<u8>,
}

impl Recipe {
    /// The catalog board with what fixture `name` expects around it, or
    /// `None` for a fixture this build cannot give its board.
    fn new(dir: &Path, name: &str) -> Option<Recipe> {
        let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
        let extra = match name {
            "gpio_dcp" => JUMPERS,
            #[cfg(feature = "dev-at24c")]
            "bus" => TARGETS,
            #[cfg(not(feature = "dev-at24c"))]
            "bus" => {
                eprintln!("bus: needs `dev-at24c`: skipped");
                return None;
            }
            _ => "",
        };
        let end = entry.source.rfind('}').expect("a machine block");
        let source = format!("{}{extra}{}", &entry.source[..end], &entry.source[end..]);
        Some(Recipe {
            name: name.to_string(),
            source,
            rom: std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the A2 ROM"),
            firmware: std::fs::read(dir.join(format!("build-sdk-riscv/{name}.bin")))
                .expect("a .bin"),
        })
    }

    /// A machine at power-on. `idle_skip` is the cores' `idle-skip`.
    fn build(&self, idle_skip: bool) -> Board {
        let source = if idle_skip {
            self.source.clone()
        } else {
            assert!(self.source.contains("idle-skip = true"));
            self.source.replace("idle-skip = true", "idle-skip = false")
        };
        let mut options = catalog::build_options()
            .expect("the catalog agrees with itself")
            .with_param("adc0-mv", "1650")
            .with_param("adc1-mv", "825");
        options.realize.media.insert("bootrom", self.rom.clone());
        options
            .realize
            .media
            .insert("firmware", self.firmware.clone());
        let registry = catalog::registry().expect("a registry");
        let machine = rsemu::machine::build("rp2350a-riscv", &source, &registry, &options)
            .unwrap_or_else(|e| panic!("{}: the board does not realize: {e}", self.name));
        let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
        Board { machine, console }
    }
}

struct Board {
    machine: Machine,
    console: Arc<CharPort>,
}

impl Board {
    fn run(&mut self, nanos: u64) -> String {
        self.machine
            .run_for(GlobalTime::from_nanos(nanos))
            .expect("it runs");
        String::from_utf8_lossy(&self.console.drain()).into_owned()
    }

    fn save(&self) -> Vec<u8> {
        self.machine.save().expect("it saves")
    }

    /// Become the machine `snapshot` was taken of. Whatever this board's
    /// UART had sent the host before is not that machine's.
    fn resume(&mut self, snapshot: &[u8]) {
        self.machine.load(snapshot).expect("it loads");
        let _ = self.console.drain();
    }
}

/// FNV-1a, as `Machine::state_hash` — over a snapshot already in hand.
fn hash(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

/// Which chunks of two snapshots differ, and where: the first thing anyone
/// asks of a failure here.
fn difference(straight: &[u8], resumed: &[u8]) -> String {
    let a = StateReader::new(straight).expect("a snapshot");
    let b = StateReader::new(resumed).expect("a snapshot");
    let mut out = String::new();
    for chunk in a.chunks() {
        let (_, _, x) = a.load_raw(chunk.path).expect("its own chunk");
        let Ok((_, _, y)) = b.load_raw(chunk.path) else {
            out.push_str(&format!("  {}: missing\n", chunk.path));
            continue;
        };
        if x == y {
            continue;
        }
        let first = x.iter().zip(y).position(|(p, q)| p != q);
        let count = x.iter().zip(y).filter(|(p, q)| p != q).count();
        out.push_str(&format!(
            "  {} ({}): {} and {} bytes, {count} differ, the first at {first:?}\n",
            chunk.path,
            chunk.class,
            x.len(),
            y.len()
        ));
        if let Some(first) = first {
            let from = first.saturating_sub(8);
            let to = (first + 24).min(x.len()).min(y.len());
            out.push_str(&format!(
                "    straight {:02x?}\n    resumed  {:02x?}\n",
                &x[from..to],
                &y[from..to]
            ));
        }
    }
    out
}

/// Slice lengths for a run of `total` nanoseconds: irregular, so that a
/// boundary falls anywhere in a scheduling round, and short while the ROM
/// and the fixture's start-up are running.
fn slices(total: u64) -> Vec<u64> {
    let mut seed = 0x2350_u64;
    let mut out = Vec::new();
    let mut at = 0;
    while at < total {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let roll = seed >> 33;
        let nanos = if at < 150_000_000 {
            90_000 + roll % 2_400_000
        } else {
            2_000_000 + roll % 21_000_000
        };
        out.push(nanos);
        at += nanos;
    }
    out
}

/// Where a resumed machine came from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    /// It had been running something else: the machine that resumed an
    /// earlier snapshot and was some boundaries past it. What a rewind does.
    Rewound,
    /// Built for this snapshot, as another process would.
    Fresh,
    /// One that had been running, built with `idle-skip` the other way
    /// round from the machine that saved.
    Crossed,
}

impl Kind {
    fn what(self, saver_skips: bool) -> &'static str {
        match (self, saver_skips) {
            (Kind::Rewound, _) => "a machine that had been running",
            (Kind::Fresh, _) => "a freshly built machine",
            (Kind::Crossed, true) => "a machine without idle-skip, from one with",
            (Kind::Crossed, false) => "a machine with idle-skip, from one without",
        }
    }
}

/// A machine resumed from the straight one's snapshot and running beside it.
struct Follower {
    board: Board,
    kind: Kind,
    /// The boundary it was resumed at, and the instant.
    from: usize,
    at: u64,
    /// How many more boundaries it is held to.
    left: usize,
}
/// The names of the fixtures to run: every `.bin` the corpus has.
fn fixtures(dir: &Path) -> Vec<String> {
    let only = std::env::var("RSEMU_RP2350_RESUME").ok();
    let mut names: Vec<String> = std::fs::read_dir(dir.join("build-sdk-riscv"))
        .expect("the corpus has a build-sdk-riscv directory")
        .filter_map(|entry| {
            let path = entry.expect("a directory entry").path();
            if path.extension()? != "bin" {
                return None;
            }
            path.file_stem()?.to_str().map(String::from)
        })
        .filter(|name| {
            only.as_deref()
                .is_none_or(|only| only.split(',').any(|o| o == name))
        })
        .collect();
    names.sort();
    names
}

/// How long a fixture is run for: until it has said `done` and a little
/// longer, or this long. The `perf_*` loads never finish.
fn length(name: &str) -> u64 {
    match name {
        // A second of sleeping and of alarms, most of it skipped.
        "timing" => 2_600_000_000,
        _ if name.starts_with("perf_") => 320_000_000,
        _ => 900_000_000,
    }
}

/// The guarantee, for one fixture and one kind of machine saving.
fn resumes_everywhere(recipe: &Recipe, saver_skips: bool) {
    let name = &recipe.name;
    let mut straight = recipe.build(saver_skips);
    let mut followers: Vec<Follower> = Vec::new();
    // Machines with a history, waiting for the next snapshot to resume over
    // it; built as they are first needed.
    let mut idle: Vec<(Kind, Board)> = Vec::new();
    let mut seen = String::new();
    let (mut resumed, mut fresh, mut crossed) = (0, 0, 0);
    // Nothing more to learn once the fixture has finished and idled a while.
    let mut left = usize::MAX;
    let mut now = 0;
    for (n, nanos) in slices(length(name)).into_iter().enumerate() {
        let printed = straight.run(nanos);
        seen.push_str(&printed);
        let snapshot = straight.save();
        let expected = hash(&snapshot);
        now = straight.machine.now().as_nanos();

        // Everything resumed earlier is the straight machine here too.
        let mut going = Vec::with_capacity(followers.len());
        for mut f in followers {
            let what = f.kind.what(saver_skips);
            let said = f.board.run(nanos);
            let state = f.board.save();
            assert!(
                hash(&state) == expected,
                "{name}: {what}: restored at {} ns (boundary {}), it has parted from the \
                 machine that was never stopped by {now} ns (boundary {n}):\n{}",
                f.at,
                f.from,
                difference(&snapshot, &state)
            );
            assert_eq!(
                said, printed,
                "{name}: {what}: restored at {} ns, the console in the slice ending at {now} ns",
                f.at
            );
            f.left -= 1;
            if f.left > 0 {
                going.push(f);
            } else if f.kind != Kind::Fresh {
                idle.push((f.kind, f.board));
            }
        }
        followers = going;

        // And this boundary is resumed from: always by a machine with a
        // history; to the end by a fresh one from the first few boundaries
        // and then every ninth; across `idle-skip` now and then, less far
        // by the machine without it, which is the slow one.
        let mut spawn = vec![(Kind::Rewound, 6)];
        if n < 4 || n % 9 == 4 {
            spawn.push((Kind::Fresh, usize::MAX));
        }
        if saver_skips && n % 7 == 3 {
            spawn.push((Kind::Crossed, 3));
        }
        if !saver_skips && n % 14 == 3 {
            spawn.push((Kind::Crossed, 12));
        }
        for (kind, span) in spawn {
            let mut board = match idle.iter().position(|(k, _)| *k == kind) {
                Some(i) if kind != Kind::Fresh => idle.swap_remove(i).1,
                _ => recipe.build(saver_skips != (kind == Kind::Crossed)),
            };
            board.resume(&snapshot);
            let loaded = board.save();
            assert!(
                loaded == snapshot,
                "{name}: {}: restored at {now} ns (boundary {n}), it is not in the saved \
                 state:\n{}",
                kind.what(saver_skips),
                difference(&snapshot, &loaded)
            );
            match kind {
                Kind::Rewound => resumed += 1,
                Kind::Fresh => fresh += 1,
                Kind::Crossed => crossed += 1,
            }
            followers.push(Follower {
                board,
                kind,
                from: n,
                at: now,
                left: span,
            });
        }

        if left == usize::MAX && (seen.contains("\ndone\r\n") || seen.starts_with("done\r\n")) {
            left = 12;
        }
        left = left.saturating_sub(1);
        if left == 0 {
            break;
        }
    }
    eprintln!(
        "{name}{}: to {now} ns: {resumed} snapshots, each resumed by a machine that had been \
         running; {fresh} of them by a fresh one, to the end; {crossed} across idle-skip; \
         console {seen:?}",
        if saver_skips {
            ""
        } else {
            " (saved without idle-skip)"
        },
    );
}

/// Every fixture in the corpus, snapshots taken by the catalog board.
#[test]
fn every_fixture_resumes_from_a_snapshot_taken_at_any_boundary() {
    let Some(dir) = corpus() else { return };
    let names = fixtures(&dir);
    assert!(!names.is_empty(), "no fixture in {}", dir.display());
    for name in names {
        let Some(recipe) = Recipe::new(&dir, &name) else {
            continue;
        };
        resumes_everywhere(&recipe, true);
    }
}

/// The same from the other side: snapshots a board *without* `idle-skip`
/// takes, resumed by itself and by the catalog board. It runs every cycle of
/// every wait, so it is given the fixtures that reboot, launch a core and
/// reset their peripherals, and not the whole corpus.
#[test]
fn snapshots_taken_without_idle_skip_resume_the_same_way() {
    let Some(dir) = corpus() else { return };
    for name in fixtures(&dir) {
        if !matches!(name.as_str(), "hello" | "system" | "resets") {
            continue;
        }
        let recipe = Recipe::new(&dir, &name).expect("these need nothing extra");
        resumes_everywhere(&recipe, false);
    }
}
