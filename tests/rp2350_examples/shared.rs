//! What `tests/rp2350_examples.rs` and `tests/rp2350_riscv_examples.rs` share:
//! the list of pico-examples programs each board must keep running, the
//! runner, and the survey that produced the list.
//!
//! pico-examples (BSD-3-Clause) is Raspberry Pi's own collection of programs
//! for the part; `scripts/fetch-testdata.sh rp2350` clones it at the tag
//! matching the pinned pico-sdk and builds all of it for `pico2`, for both
//! pairs of processors, into `build-examples/` and `build-examples-riscv/`.
//! None of it is in this repository.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::realize::Bindings;
use rsemu::machine::{Machine, catalog};

/// Something that can say where the processors are, for a failure message
/// or a survey row.
pub(crate) type Probe = Box<dyn Fn() -> String + Send>;

/// One program the boards must keep running.
pub(crate) struct Example {
    /// The image, relative to the build directory, without `.bin`.
    pub(crate) path: &'static str,
    /// How long to give it, in guest milliseconds.
    pub(crate) ms: u64,
    /// What must appear on its console, in this order.
    pub(crate) expect: &'static [&'static str],
    /// Its stdio is the USB serial port rather than UART0.
    pub(crate) usb: bool,
    /// What to type at it once it has printed something.
    pub(crate) input: &'static str,
    /// Boards it does not apply to (`"rp2350a-riscv"` for an Arm-only one).
    pub(crate) not_on: &'static [&'static str],
}

/// A default to spell the table against.
pub(crate) const EXAMPLE: Example = Example {
    path: "",
    ms: 2000,
    expect: &[],
    usb: false,
    input: "",
    not_on: &[],
};

include!("table.rs");

/// The corpus directory holding `build`, or `None` (with a note).
pub(crate) fn corpus(build: &str) -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join(build).is_dir() {
        eprintln!(
            "{} has no {build}: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

/// A board running one image.
pub(crate) struct Board {
    pub(crate) machine: Machine,
    pub(crate) console: Arc<CharPort>,
    pub(crate) usb: Option<Arc<CharPort>>,
    pub(crate) probe: Probe,
    pub(crate) text: String,
}

/// Build the catalog machine `name` around `rom` and `firmware`. `capture`
/// gets the bindings before the build, to keep hold of the processors.
/// Accesses to unmapped addresses are logged, which changes nothing else.
pub(crate) fn board(
    name: &str,
    rom: Vec<u8>,
    firmware: Vec<u8>,
    usb: bool,
    capture: &dyn Fn(&mut Bindings) -> Probe,
) -> Board {
    let entry = catalog::machine(name).expect("this build ships the board");
    let mut bindings = catalog::bindings().expect("this build's bindings");
    let probe = capture(&mut bindings);
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings);
    if usb {
        options = options.with_param("usb-console", "true");
    }
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let plain = "space mem { width = 32 }";
    assert!(entry.source.contains(plain), "{name}: the space line moved");
    let source = entry
        .source
        .replace(plain, "space mem { width = 32, log-unassigned = true }");
    let machine = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{name} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let usb = usb.then(|| ports::open(&options.realize.hosts, "usb-console").expect("the host"));
    Board {
        machine,
        console,
        usb,
        probe,
        text: String::new(),
    }
}

impl Board {
    /// Run for `ms` guest milliseconds, or until every needle has appeared
    /// in order; `input` is typed once the first output has been seen.
    pub(crate) fn run(&mut self, ms: u64, expect: &[&str], input: &str) -> bool {
        let mut typed = input.is_empty();
        for _ in 0..ms {
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            let port = self.usb.as_ref().unwrap_or(&self.console);
            self.text.push_str(&String::from_utf8_lossy(&port.drain()));
            if !typed && !self.text.is_empty() {
                port.feed(input.as_bytes());
                typed = true;
            }
            if !expect.is_empty() && in_order(&self.text, expect) {
                return true;
            }
        }
        in_order(&self.text, expect)
    }

    /// The pages of unmapped address space that were accessed, with counts.
    pub(crate) fn unmapped(&self) -> Vec<(u64, u64)> {
        self.machine
            .space("mem")
            .expect("the bus")
            .unassigned_pages()
    }
}

/// Whether every needle occurs in `text`, each after the one before.
pub(crate) fn in_order(text: &str, needles: &[&str]) -> bool {
    let mut at = 0;
    for n in needles {
        match text[at..].find(n) {
            Some(i) => at += i + n.len(),
            None => return false,
        }
    }
    true
}

/// Run `job(i)` for every `i` below `count` on four threads.
fn four_at_a_time(count: usize, job: &(dyn Fn(usize) + Sync)) {
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if i >= count {
                        break;
                    }
                    job(i);
                }
            });
        }
    });
}

/// Run every listed example that applies to `name` and check its console.
pub(crate) fn run_listed(
    name: &str,
    build: &str,
    capture: &(dyn Fn(&mut Bindings) -> Probe + Sync),
) {
    let Some(dir) = corpus(build) else { return };
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    let todo: Vec<&Example> = EXAMPLES
        .iter()
        .filter(|e| !e.not_on.contains(&name))
        .collect();
    let failures = std::sync::Mutex::new(Vec::new());
    four_at_a_time(todo.len(), &|i| {
        let e = todo[i];
        let bin = dir.join(build).join(format!("{}.bin", e.path));
        let Ok(firmware) = std::fs::read(&bin) else {
            let line = format!("{}: no {}", e.path, bin.display());
            failures.lock().unwrap().push(line);
            return;
        };
        let mut b = board(name, rom.clone(), firmware, e.usb, capture);
        if !b.run(e.ms, e.expect, e.input) {
            let line = format!(
                "{}: wanted {:?}, console {:?}\n{}",
                e.path,
                e.expect,
                b.text,
                (b.probe)()
            );
            failures.lock().unwrap().push(line);
        }
        let unmapped = b.unmapped();
        if !unmapped.is_empty() {
            let line = format!("{}: unmapped accesses at {unmapped:x?}", e.path);
            failures.lock().unwrap().push(line);
        }
    });
    let failures = failures.into_inner().unwrap();
    assert!(
        failures.is_empty(),
        "{name}: {} of {} examples failed:\n{}",
        failures.len(),
        todo.len(),
        failures.join("\n")
    );
}

fn images(dir: &Path, root: &Path, out: &mut Vec<String>) {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            let skip = [
                "CMakeFiles",
                "_deps",
                "pico-sdk",
                "pioasm",
                "pioasm-install",
            ];
            if !skip.iter().any(|s| path.ends_with(s)) {
                images(&path, root, out);
            }
        } else if path.extension().is_some_and(|e| e == "bin") {
            let rel = path.strip_prefix(root).expect("under the root");
            out.push(rel.with_extension("").to_string_lossy().into_owned());
        }
    }
}

/// The survey: run **every** image under `build` for the number of guest
/// milliseconds `RSEMU_RP2350_EXAMPLES_SURVEY` gives, and print for each
/// what it printed, the unmapped pages it touched and where it ended. Not
/// an assertion — this is how the list in `table.rs` is drawn up.
/// `RSEMU_RP2350_EXAMPLES_ONLY` narrows it to paths containing a string, and
/// `RSEMU_RP2350_EXAMPLES_USB` listens on the USB serial port instead.
pub(crate) fn survey(name: &str, build: &str, capture: &(dyn Fn(&mut Bindings) -> Probe + Sync)) {
    let Some(ms) = std::env::var("RSEMU_RP2350_EXAMPLES_SURVEY")
        .ok()
        .and_then(|v| v.parse::<u64>().ok())
    else {
        return;
    };
    let Some(dir) = corpus(build) else { return };
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    let root = dir.join(build);
    let mut all = Vec::new();
    images(&root, &root, &mut all);
    all.sort();
    if let Ok(only) = std::env::var("RSEMU_RP2350_EXAMPLES_ONLY") {
        all.retain(|p| p.contains(&only));
    }
    let usb_all = std::env::var_os("RSEMU_RP2350_EXAMPLES_USB").is_some();
    let rows = std::sync::Mutex::new(Vec::new());
    four_at_a_time(all.len(), &|i| {
        let path = &all[i];
        let firmware = std::fs::read(root.join(format!("{path}.bin"))).expect("just listed");
        let listed = EXAMPLES.iter().find(|e| e.path == path);
        let usb = usb_all || listed.is_some_and(|e| e.usb);
        let input = listed.map_or("", |e| e.input);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut b = board(name, rom.clone(), firmware, usb, capture);
            b.run(ms, &[], input);
            let text: String = b.text.chars().take(500).collect();
            format!(
                "== {path}\n   console ({} bytes): {text:?}\n   unmapped: {:x?}\n   {}",
                b.text.len(),
                b.unmapped(),
                (b.probe)().replace('\n', "\n   ")
            )
        }));
        let row = result.unwrap_or_else(|_| format!("== {path}\n   PANIC"));
        rows.lock().unwrap().push((path.clone(), row));
    });
    let mut rows = rows.into_inner().unwrap();
    rows.sort();
    for (_, row) in rows {
        println!("{row}");
    }
}
