//! The `rsemu` command-line tool.
//!
//! The subcommand surface is fixed by `ROADMAP.md` §2 so that it does not drift
//! as components land. Commands whose machinery does not exist yet say exactly
//! that and exit non-zero, rather than pretending to work.
//!
//! This is the one place in the tree that opens a file. Everything below it is
//! `no_std`: a machine description arrives as text and a ROM image arrives as
//! bytes bound to a named media slot, so the emulation core never learns what a
//! path is (`CLAUDE.md`, and [`MediaTable`](rsemu::machine::MediaTable)).

use std::num::NonZeroUsize;
use std::path::Path;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::{Duration, Instant};

use rsemu::core::HostObjects;
use rsemu::core::clock::GlobalTime;
use rsemu::core::record::Recorder;
use rsemu::core::sched::ThreadingMode;
use rsemu::host::chardev::{CharDevice, CharPort, ports};
use rsemu::host::terminal::Terminal;
use rsemu::machine::{Machine, catalog};

const USAGE: &str = "\
rsemu — a multiplatform emulator built bottom-up on a generic framework

USAGE:
    rsemu <COMMAND> [OPTIONS]

COMMANDS:
    run <machine>       Run a machine description
    debug <machine>     Run it under a debugger, stopped, on :1234
    monitor <machine>   Run it under the monitor console, stopped, at a prompt
    machines            List machines this build can emulate
    devices             List registered device classes
    describe <class>    Show a device class: properties, defaults, buses
    convert <machine>   Convert a machine file between its text and JSON forms

RUN OPTIONS:
    <machine>           A path to a .machine file, or a name from `rsemu machines`
    --cart <file>       Bind the `cart` media slot (a NES cartridge)
    --rom <file>        Bind the `rom` media slot
    --monitor <name>    Bind the `rom` slot to one of rsemu's own monitor
                        images instead of a file: `rsmon` (the default, ours,
                        MIT) or `wozmon` (the 1976 Woz Monitor, public domain)
    --disk <file>       Bind the `disk` media slot
    --bios <file>       Bind the `bios` media slot: a PC's system firmware.
                        Unbound, `pc-at` gets rsemu's own minimal legacy BIOS,
                        assembled from this repository rather than shipped as
                        a blob. Point this at somebody else's image and it
                        wins. Running a firmware binary as a guest is ordinary
                        use whatever its licence; redistributing it is not,
                        which is why the only one in the repository is ours
    --vgabios <file>    Bind the `vgabios` media slot: a video option ROM
    --floppy <file>     Bind the `floppy` media slot: a raw diskette image
    --floppy2 <file>    Bind the `floppy2` media slot: the second drive on a
                        board that has one, which a compact Macintosh needs
                        `-p drives=2` for. Unbound is an empty drive.
    --hd0 <file>        Bind the `hd0` media slot: a raw hard disk image for
                        the first IDE bay. Unbound is an empty bay.
    --hd1 <file>        Bind the `hd1` media slot: the second IDE bay
    --scsi0 <file>      Bind the `scsi0` media slot: a raw hard disk image for
                        address 0 of an A4000T's SCSI cable. Unbound is a cable
                        with nothing on it.
    --cd0 <file>        Bind the `cd0` media slot: a disc for the CD32's
                        drive, as ISO 9660 user data or as raw 2352-byte
                        frames. Unbound is an empty tray.
    --cdrom <file>      Bind the `cdrom` media slot: an ISO 9660 image for the
                        CD-ROM drive. Unbound is a drive with no disc in it.
    --flash0 <file>     Bind the `flash0` media slot: a NOR flash bank's
                        contents. `riscv-virt` boots UEFI out of it.
    --flash1 <file>     Bind the `flash1` media slot: the second NOR bank,
                        which is where UEFI keeps its variables.
    --initrd <file>     Bind the `initrd` media slot: a ramdisk staged in
                        guest RAM, which the generated device tree then points
                        the kernel at
    --media <n>=<file>  Bind any media slot by name. A plain path is read as a
                        file; a source that needs decoding on the way in is
                        named with a scheme:
                          kickstart:<file>            an Amiga Kickstart ROM,
                            plain or AMIROMTYPE1-keyed. A keyed image is
                            decoded with the `rom.key` beside it, or with
                            `,key=<file>`. The checksum is verified.
                          kickstart:<dvd.iso>,rom=<name>
                            the same, straight out of an Amiga Forever disc
                            image, key included, nothing extracted by hand.
                            Omit `rom=` to be told which ROMs it holds.
                          adf:<file>                  an Amiga ADF disk,
                            checked for its length, with a line saying
                            whether its boot block will boot. The guest's
                            writes stay in the session; `--drive df0=` is
                            the spelling that writes them back.
                          adf:<dvd.iso>,disk=<name>
                            the same, out of an Amiga Forever disc image.
                            Omit `disk=` to be told which disks it holds.
    --drive <n>=<file>[,<opt>…]
                        Back a media slot with the image *file* rather than a
                        copy of its bytes: the guest's writes go to the file,
                        the capacity comes from the image, and a structured
                        format is understood -- raw (sparse), qcow2, DMG,
                        DiskCopy 4.2 and LUKS, all through `fstool`. So
                        `--hd0 disk.img` runs a 64 MiB disk out of 64 MiB of
                        RAM and discards what the guest wrote, and
                        `--drive hd0=disk.qcow2` runs a sparse one off the
                        disk and keeps it. Options, comma separated after the
                        path: `ro` opens it read-only and write protects the
                        drive; `new=<size>` creates the image instead of
                        opening it (a `.qcow2` extension makes a qcow2, any
                        other a sparse raw file); `cluster=<size>` sets a new
                        qcow2's allocation granularity (default 64K, as
                        qemu-img); `password=<word>` unlocks an
                        encrypted container; `snapshot=capture|reference|refuse`
                        chooses what a machine snapshot does about the bytes
                        (default `reference` -- the image stays outside the
                        snapshot, which is the only honest answer for a big
                        one). Needs a build with `dev-blk`
    -p <name>=<value>   Override a `param` declared in the machine file
    --threading <mode>  How guest execution is spread over host threads
                        (ROADMAP.md 4.2). `deterministic` (the default) is one
                        thread, round-robin, and bit-reproducible.
                        `parallel[:N]` is a thread per CPU with a rendezvous
                        barrier per quantum -- faster on a machine with more
                        than one CPU, and NOT reproducible, so a state hash is
                        refused in it. N is the worker count; without it, one
                        per runnable, capped at what the host has.
                        A machine file can select the mode itself with a
                        `threading` statement -- a claim about the board's
                        hardware, not about this run -- and this flag overrides
                        it. No shipped machine declares one. See
                        docs/techniques/parallel-execution.md
    --accel <backend>   Run the machine's processors on the host's own silicon
                        instead of interpreting them. `kvm` is the one backend,
                        and it needs a build with `accel-kvm`, Linux, x86-64
                        and a readable /dev/kvm. The machine file is used
                        verbatim -- what changes is what is underneath its
                        `cpu.x86` objects -- so the same board runs both ways
                        and can be compared. It implies `accel` threading,
                        where virtual time is read off the host clock rather
                        than counted out of the board's oscillators, and it is
                        therefore NOT reproducible: no state hash, no
                        --record-input, and a guest that measures anything
                        against the machine file gets host time.
                        `rsemu run q35-linux --media kernel=bzImage --accel kvm`
                        boots a stock kernel in about three seconds where the
                        interpreter takes sixteen minutes
    --for <duration>    How much virtual time to run, as `1s`, `500ms`, `2m`
                        (default 1s, or forever with a console attached)
    --console <name>    Attach this terminal to a named character port. A
                        machine that opens exactly one is picked up on its own,
                        so `rsemu run apple1` is interactive already
    --headless          Do not attach a terminal, whatever the machine opened
    --capture <name>[=<file>]
                        Drain the character port <name> to <file>, or to stdout
                        when no file is given, while the machine runs UNPACED --
                        as fast as the host can rather than at wall-clock speed,
                        which is what an attached console runs at. Repeat it to
                        capture several ports at once; how long to run is --for,
                        as it is for every other loop. Without --console it
                        implies no terminal, so
                        `--capture debug=boot.log --for 1400s` takes a
                        firmware's whole debug log in the time it takes to
                        simulate rather than in 1400 seconds of yours.
                        Every character port this machine opened that nothing
                        is watching is drained and DISCARDED, here and in every
                        other loop: an unattached port is a cable nobody plugged
                        in, and leaving it to fill would hold a 16550's THRE
                        clear at 64 KiB and stall the guest. The summary says
                        how many bytes went that way
    --trace <what>[=<file>]
                        Write a table of counters describing what the run did
                        to <file>, or to stdout when no file is given. <what>
                        is a channel: `sched` (how many scheduler rounds, how
                        long each was, what came due in them), `cpu` (per
                        processor: blocks entered, how many by following a
                        patched exit, translations made and thrown away, guest
                        instructions retired inside a block against interpreted
                        one at a time), `clock` (per-clock-domain tick totals),
                        `mmio` (per device aperture: how many reads and how
                        many writes it answered), or `all`. Repeat it to send
                        channels to different files; channels naming the same
                        destination share one table.
                        The output is two whitespace-separated columns, sorted
                        by name, under a `#` header — a person reads it as a
                        table and a script pulls a row out of it with one awk
                        pattern on the first field. It contains no
                        wall clock and no timestamp, deliberately: the trace of
                        a deterministic run is itself deterministic, so `diff`
                        between two of them is a real answer. Host time is
                        callgrind's business; this says what the *guest* did.
                        Tracing never changes what the guest does or when --
                        the state hash is identical with it on and off, which
                        `tests/cli_trace.rs` asserts. Needs a build with the
                        `trace` feature; without it the flag is refused rather
                        than ignored
    --spin-detect       Report a processor that is spinning on a load whose
                        value never changes -- firmware polling a status bit on
                        a peripheral that is not modelled, which is the most
                        common way a board bring-up hangs and which otherwise
                        produces no output at all. One line per loop when the
                        run ends, naming the processor, the instruction, the
                        address, the value and how many iterations. The run is
                        not stopped: `--for` already bounds it, and a diagnostic
                        that ended a run early would be one more thing to
                        explain. Changes nothing the guest does or when
                        (`core::spin`), and costs the interpreter one field
                        test per load when it is off
    --screenshot <file> Write the machine's display to a PNG when the run ends,
                        however the run was driven -- headless, with a console
                        attached, under a debugger, or serving VNC. Needs a
                        build with `display-png` and a machine with a display;
                        a machine with neither is refused before it starts,
                        rather than running and writing nothing
    --record-audio <f>  Write the machine's sound to a RIFF/WAVE file when the
                        run ends, again however it was driven. Needs a machine
                        with an audio device: a NES, a Game Boy, a Master
                        System or an Amiga, and a machine with none is refused
                        before it starts. The device is drained as the run
                        goes, so a recording is as long as the run; if
                        a ring ever did overflow the file says how much it lost
                        rather than shortening quietly
    --audio-rate <hz>   Sample rate for --record-audio (default 44100)
    --record-input <f>  Write every input that crossed into the machine, and
                        the virtual instant it was delivered at, to <f>. The
                        host-object table is sealed for the build, so every
                        input door the board opens -- a console, a controller,
                        a network port -- is recorded, and a board with an
                        input nothing can record refuses to build rather than
                        producing a log with a stream missing. Needs
                        deterministic threading, because nothing else replays
    --replay-input <f>  Drive the machine from <f> instead of from the keyboard
                        or the network, at the instants it records. Live input
                        is discarded, so the run is the recorded one, bit for
                        bit; a recording of a differently shaped board is
                        refused with a diff

    --gdb <addr>        Listen for GDB on <addr> and hold the machine stopped
                        until it attaches. `1234`, `:1234` and `host:1234` all
                        work; a bare port binds the loopback interface only,
                        because the far end can read and write all of guest
                        memory. `rsemu debug` implies `--gdb :1234`
    --vnc <addr>        Serve the machine's display over VNC (RFB, RFC 6143) and
                        take keyboard and pointer input from whoever connects.
                        `5900`, `:5900` and `host:5900` all work; a bare port
                        binds the loopback interface only, because there is no
                        authentication. The machine runs at wall-clock speed
    --window            Show the machine's display in a native window, with its
                        keys and mouse as input; the machine runs at wall-clock
                        speed, as under --vnc. Needs a build with `window`
                        (the one opt-in GUI dependency, `minifb`).
    --scale <n>         The window's size: 1, 2 or 4 times the display.
    --mon               Drop into the monitor console: the machine is held
                        stopped at a prompt that answers what a debugger has no
                        packet for -- the device tree and one device's whole
                        current state, the memory map, every clock domain's rate
                        and position, the wire graph, the scheduler's queue,
                        guest memory read and written through MemAttrs::debug so
                        an inspection never pops a FIFO, snapshots, rewind, and
                        the --trace counters live rather than at the end.
                        `help` at the prompt lists them. `rsemu monitor` implies
                        it. Spelled `--mon` because `--monitor <name>` above is
                        a guest ROM image and means something else entirely.
                        The console takes this terminal's keyboard, so the
                        guest's own console is not attached to it -- one
                        keyboard, one reader; use --capture to watch what the
                        guest writes. Needs a build with `monitor`
    -q, --quiet         Print less. A headless run prints only its summary --
                        virtual time reached, clock ticks, the state hash --
                        and not the description of the machine before it. A
                        session with a console, a debugger, the monitor or a
                        display attached prints neither, so that what is on
                        stdout is what the guest wrote and nothing else.
                        Warnings and errors are never silenced

OPTIONS:
    -h, --help          Print this help
    -V, --version       Print version and build configuration
";

/// The media slots that have a flag of their own: `--cart <file>` is
/// `--media cart=<file>`, and exists because nobody types the long form.
///
/// One list, read by the argument parser *and* by `rsemu machines`, so the
/// listing cannot advertise a flag the parser does not take. Every other slot
/// is reached with `--media <slot>=<file>`.
const MEDIA_FLAGS: &[&str] = &[
    "cart", "rom", "disk", "bios", "vgabios", "floppy", "floppy2", "flash0", "flash1", "initrd",
    "hd0", "hd1", "scsi0", "cd0", "cdrom",
];

/// How `rsemu run` spells binding `slot` to a file.
fn media_flag(slot: &str) -> String {
    if MEDIA_FLAGS.contains(&slot) {
        format!("--{slot} <file>")
    } else {
        format!("--media {slot}=<file>")
    }
}

fn main() -> ExitCode {
    // Hand-rolled argument parsing: the dependency policy has no room for a
    // CLI crate, and the surface is small enough that it does not need one.
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(first) = args.first().map(String::as_str) else {
        print!("{USAGE}");
        return ExitCode::from(2);
    };

    match first {
        "-h" | "--help" | "help" => {
            print!("{USAGE}");
            ExitCode::SUCCESS
        }
        "-V" | "--version" | "version" => {
            println!("{}", rsemu::build_info());
            ExitCode::SUCCESS
        }
        // The listing commands take what they say they take and nothing more.
        // `rsemu machines nes`, `rsemu devices --json` and `rsemu describe ram
        // rom` each used to run as though the rest had not been typed, which
        // reads as a filter that matched everything or a flag that worked.
        "machines" => match surplus("machines", &args[1..]) {
            Some(code) => code,
            None => machines(),
        },
        "devices" => match surplus("devices", &args[1..]) {
            Some(code) => code,
            None => devices(),
        },
        "describe" => match surplus("describe <class>", args.get(2..).unwrap_or(&[])) {
            Some(code) => code,
            None => describe(args.get(1).map(String::as_str)),
        },
        "run" => run(&args[1..]),
        #[cfg(feature = "gdb")]
        "debug" => debug(&args[1..]),
        // The help lists `debug` whatever the build, so a build without the
        // stub names the feature rather than calling a documented command
        // unknown — what `monitor` below and `--gdb` have always done.
        #[cfg(not(feature = "gdb"))]
        "debug" => {
            eprintln!("rsemu: debug needs a build with the `gdb` feature");
            ExitCode::from(2)
        }
        // Matched whatever the build, so that a binary without the feature
        // says which feature to rebuild with rather than "unknown command" —
        // the same rule `--trace` and `host::media`'s missing schemes follow.
        "monitor" => monitor_command(&args[1..]),
        "convert" => {
            eprintln!(
                "rsemu: {}",
                rsemu::Error::Unimplemented("the JSON projection (ROADMAP.md §5)")
            );
            ExitCode::from(2)
        }
        other => {
            eprintln!("rsemu: unknown command `{other}`\n");
            eprint!("{USAGE}");
            ExitCode::from(2)
        }
    }
}

// ---------------------------------------------------------------------------
// introspection
// ---------------------------------------------------------------------------

/// Refuse arguments a command has no use for.
///
/// `usage` is the command as it should have been typed. `None` when there is
/// nothing left over, which is the only case the command goes on to run in.
fn surplus(usage: &str, rest: &[String]) -> Option<ExitCode> {
    let first = rest.first()?;
    eprintln!("rsemu: unexpected argument `{first}`; usage: rsemu {usage}");
    Some(ExitCode::from(2))
}

/// `rsemu machines` — the shipped catalog, filtered to what this build has.
fn machines() -> ExitCode {
    let machines = catalog::machines();
    if machines.is_empty() {
        // A machine is a feature set, so an empty catalog is a correct answer
        // about this build rather than a failure.
        println!("no machines in this build; rebuild with a `machine-*` feature");
        return ExitCode::SUCCESS;
    }
    for entry in machines {
        println!("{:<13} {}", entry.name, entry.summary);
        if !entry.media.is_empty() {
            // Spelled the way `run` takes them, which is not `--<slot>` for
            // every slot: `--kernel`, `--firmware` and `--kickstart` were
            // printed here for years and are not options.
            let slots: Vec<String> = entry.media.iter().map(|s| media_flag(s)).collect();
            // "media", not "needs": a slot with no default is an error naming
            // itself when the machine is built, and `apple1` binds its own
            // monitor ROM when nothing else does.
            println!("{:<13} media {}", "", slots.join(", "));
        }
    }
    ExitCode::SUCCESS
}

/// `rsemu devices` — every class the registry can construct.
fn devices() -> ExitCode {
    let registry = match catalog::registry() {
        Ok(r) => r,
        Err(e) => return fail(&e),
    };
    if registry.is_empty() {
        println!("no device classes in this build");
        return ExitCode::SUCCESS;
    }
    for class in registry.classes() {
        println!("{:<16} {}", class.name, class.summary);
    }
    ExitCode::SUCCESS
}

/// `rsemu describe <class>` — one class, its version and its properties.
fn describe(class: Option<&str>) -> ExitCode {
    let Some(name) = class else {
        eprintln!("rsemu: describe needs a class name; `rsemu devices` lists them");
        return ExitCode::from(2);
    };
    let registry = match catalog::registry() {
        Ok(r) => r,
        Err(e) => return fail(&e),
    };
    let Some(class) = registry.get(name) else {
        // The registry composes the "is its feature enabled?" message and the
        // near-miss suggestion; reproducing them here would be a second copy.
        let e = registry
            .create(name, &rsemu::core::props::Props::new())
            .expect_err("a class that is not there cannot construct");
        return fail(&e);
    };
    println!("{} (v{})", class.name, class.version);
    println!("  {}", class.summary);
    if class.properties.is_empty() {
        println!("  no properties");
        return ExitCode::SUCCESS;
    }
    println!("  properties:");
    for p in class.properties {
        println!(
            "    {:<10} {:<10} {:<9} {}",
            p.name,
            p.kind.as_str(),
            if p.required { "required" } else { "optional" },
            p.summary
        );
    }
    ExitCode::SUCCESS
}

// ---------------------------------------------------------------------------
// run
// ---------------------------------------------------------------------------

/// Everything `rsemu run` was told.
struct RunArgs {
    machine: String,
    /// Media slot to file path, in the order they were given.
    media: Vec<(String, String)>,
    /// `--drive <slot>=<file>[,ro][,new=<size>]`: media slots backed by the
    /// host file itself rather than by a copy of its bytes in RAM.
    #[cfg(feature = "dev-blk")]
    drives: Vec<Drive>,
    /// A built-in monitor image for the `rom` slot, if the user named one.
    monitor: Option<String>,
    params: Vec<(String, String)>,
    span: GlobalTime,
    /// Whether `--for` was given. Without it an interactive machine runs until
    /// the user stops it, and a headless one runs for a second.
    ///
    /// It is also what tells [`interact`] the run has an end of its own, so
    /// that the end-of-input guess for a piped session does not shorten a span
    /// the user asked for in so many words (`tests/cli_span.rs`).
    span_given: bool,
    /// The character port to attach this terminal to, if the user named one.
    console: Option<String>,
    /// Whether the user asked for no terminal at all.
    headless: bool,
    /// `--capture <name>[=<file>]`: character ports whose output is drained to
    /// a file, or to stdout where the path is `None`, in the order they were
    /// given.
    ///
    /// Deliberately *only* a destination. How long to run is `--for` and what
    /// crosses **into** the machine is the record/replay seam's business
    /// (`--record-input`); a flag that also carried a duration or a stop
    /// condition would be a second way to say something the CLI already says.
    capture: Vec<(String, Option<String>)>,
    /// `--trace <what>[=<file>]`: counter channels and where each one's table
    /// goes, in the order they were given.
    ///
    /// Spelled the same way `--capture` is, and for the same reason: both are
    /// "this named thing, to this destination", and a second vocabulary for the
    /// same shape is a second thing to remember. Unresolved here — the channel
    /// names are checked by [`Traces::open`] before the machine runs, along
    /// with whether this build can trace at all.
    trace: Vec<(String, Option<String>)>,
    /// Whether `--spin-detect` was given, and at what streak length.
    ///
    /// `None` is off, which is the default and costs nothing: no detector is
    /// built, so every core's watch stays disarmed. There is no way to type a
    /// different threshold, deliberately —
    /// [`DEFAULT_THRESHOLD`](rsemu::core::spin::DEFAULT_THRESHOLD) is chosen so
    /// that no ordinary loop reaches it, and a caller who genuinely needs
    /// another number is writing Rust against `Machine::arm_spin_detector`
    /// rather than typing a command line.
    spin: Option<u64>,
    /// Where to write a PNG of the display when the run ends, if `--screenshot`
    /// was given.
    screenshot: Option<String>,
    /// Where to write a WAV of the sound when the run ends, if `--record-audio`
    /// was given.
    record_audio: Option<String>,
    /// The rate `--record-audio` writes at.
    audio_rate: u32,
    quiet: bool,
    /// How guest execution is spread over host threads (§4.2), and how many
    /// pool workers to ask for.
    ///
    /// `None` workers means *one per runnable*, which is what "a thread per
    /// CPU" means and which the count is only known after the machine is
    /// built.
    threading: (ThreadingMode, Option<usize>),
    /// Whether `--threading` was typed, so that `--accel` can refuse to
    /// silently overrule it.
    threading_given: bool,
    /// Which acceleration backend to run the machine's processors on, if
    /// `--accel` was given.
    ///
    /// A [`String`] rather than an enumeration because the set of backends is
    /// a property of the *build* — `accel-kvm` on Linux/x86-64 is the only one
    /// that exists — and a build without any still has to recognise the flag
    /// and say why it cannot honour it, rather than answering "unknown
    /// option".
    accel: Option<String>,
    /// Whether `--mon` was given: the monitor console owns when this machine
    /// advances.
    ///
    /// A `bool` and not an address, unlike `gdb` and `vnc`: the console is this
    /// process's own terminal rather than a socket, so there is nothing to bind
    /// and nothing to choose. Not feature-gated, because a build without
    /// `monitor` still has to recognise the flag and say which feature would
    /// have honoured it.
    mon: bool,
    /// Where to listen for a debugger, if `--gdb` was given.
    #[cfg(feature = "gdb")]
    gdb: Option<String>,
    /// Where to listen for VNC clients, if `--vnc` was given.
    #[cfg(feature = "vnc")]
    vnc: Option<String>,
    /// Whether to show the display in a native window (`--window`).
    #[cfg(feature = "window")]
    window: bool,
    /// The window's scale (`--scale`), 1, 2 or 4.
    #[cfg(feature = "window")]
    scale: u32,
    /// Where to write the input log, if `--record-input` was given.
    ///
    /// Not VNC's any more. The recorder these two build is put in
    /// `RealizeOptions::recorder`, so `machine::realize` seals the
    /// host-object table against it and wires every input door the board opened
    /// — a console included, which is what made `--record-input` on a terminal
    /// session record nothing at all.
    record_input: Option<String>,
    /// Where to read one from, if `--replay-input` was given.
    replay_input: Option<String>,
}

fn run(args: &[String]) -> ExitCode {
    // Before anything is opened, so that every path from here to `finish` is
    // one a Ctrl-C ends *through* rather than *around*. `Unavailable` is not an
    // error: a host with no facility for it keeps the disposition it always
    // had, which is what happened before this existed.
    let _ = rsemu::host::signal::arm();

    // `rsemu run --help` is what a person types when `rsemu run` has just
    // told them an option is unknown, and answering *that* with "unknown
    // option `--help`" sends them nowhere. There is one help text and it is
    // mostly about `run`, so this prints it.
    if args.iter().any(|a| a == "-h" || a == "--help") {
        print!("{USAGE}");
        return ExitCode::SUCCESS;
    }

    let parsed = match parse_run(args) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("rsemu: {e}");
            return ExitCode::from(2);
        }
    };

    // Read every image before building anything, so a typo'd path fails before
    // a machine is half assembled. A plain path is a file, which is what a
    // media specification has always been; `host::media` is what lets one name
    // a source that needs decoding on the way in, such as a keyed Amiga
    // Kickstart or one still inside its DVD image.
    let mut images: Vec<(String, Vec<u8>)> = Vec::new();
    for (slot, path) in &parsed.media {
        match rsemu::host::media::read(path) {
            Ok(loaded) => {
                // A source with something to report says it once, naming the
                // slot: what was decoded is not visible anywhere else, and
                // "checksum verified" is the sentence the user asked for by
                // pointing at a container in the first place.
                if let Some(note) = loaded.note {
                    eprintln!("rsemu: {slot}: {note}");
                }
                images.push((slot.clone(), loaded.bytes));
            }
            Err(e) => {
                eprintln!("rsemu: {e}");
                return ExitCode::FAILURE;
            }
        }
    }

    // A machine that wants a `rom` and was given no file gets a built-in one,
    // so `rsemu run apple1` and `rsemu run beneater-6502` work with no
    // arguments and no image of unclear provenance. Media nothing asked for is
    // ignored, so a machine with no `rom` slot is unaffected.
    if !images.iter().any(|(slot, _)| slot == "rom") {
        match builtin_rom(parsed.monitor.as_deref(), &parsed.machine) {
            Ok(Some(image)) => images.push((String::from("rom"), image)),
            Ok(None) => {}
            Err(e) => {
                eprintln!("rsemu: {e}");
                return ExitCode::from(2);
            }
        }
    }

    // Same for a `firmware` slot. `spi-panel` is a demonstration board rather
    // than a product, so `rsemu run spi-panel` with no arguments draws its own
    // test picture instead of executing an empty ROM.
    if !images.iter().any(|(slot, _)| slot == "firmware")
        && let Some(image) = builtin_firmware(&parsed.machine)
    {
        images.push((String::from("firmware"), image));
    }

    // And for the NOR flash banks a `riscv-virt` has: nothing bound means a
    // board with blank parts on it, which is what a factory ships and what a
    // UEFI build will format for itself. Naming the slots explicitly on every
    // run to say "empty" would be ceremony, and an unbound slot is an error by
    // design (`machine::realize`). The same goes for a PC's two IDE bays: no
    // bytes bound is an empty bay, which is what most PCs of the period had in
    // at least one of them.
    // `floppy` and `vgabios` are the same claim about a PC: an empty drive and
    // an empty option-ROM socket are both ordinary configurations, and a board
    // that refused to assemble without a diskette would be describing no
    // machine anyone ever owned.
    // `nvme0` is on the list for the same reason `hd0` is: an NVMe controller
    // with no bytes bound is a drive whose capacity comes from the board's
    // `disk` parameter and whose contents are zeroes, which is a blank disk
    // and an ordinary machine. Without it `rsemu run q35-linux` refused to
    // start over an empty bay it had been given no way to name — `--drive
    // nvme0=…` was the only spelling that worked, and it needs a file.
    // `df0` is an Amiga's internal drive, and the `floppy` argument again: an
    // A500 with nothing in DF0 is the one at the insert-disk screen, and
    // `amiga.floppy` reads no bytes as no disk. `--drive df0=disk.adf` still
    // finds the slot, because the drive looks its medium up by the slot's name.
    // `ext` is the A500's extended-ROM window, which exists for AROS's second
    // ROM half and which a real A500 does not have: no bytes is no ROM there,
    // and the board is exactly the one without the window. On `amiga-cd32` the
    // same slot is the *other half of the machine's own ROM* and a run without
    // it gets a machine that halts early, which is a real configuration —
    // a CD32 with one part missing — and not something to refuse to assemble.
    // `cd0` is the CD32's tray, and the `df0` argument once more: no bytes is
    // no disc, which is the console showing its boot animation, and it is what
    // a CD32 does when you switch it on with nothing in it. `cdrom` is the
    // PC's CD-ROM drive: no bytes is an open tray, and the guest is told
    // `MEDIUM NOT PRESENT` rather than finding no drive.
    // `scsi0` is an A4000T's SCSI cable at address 0, and the `hd0` argument
    // on a different port: no bytes is an address nobody answers at, which is
    // that machine with its SCSI drive taken out — it still has its IDE one.
    // `flash` and `kwi` are alphard-navi's two ways in: its NOR dump, or a map
    // card's LOADING.KWI booted directly. Either one alone is a working
    // machine, so neither may be required — an empty `flash` is an erased
    // chip, and an empty `kwi` leaves the board booting its flash.
    //
    // Only a list here; the binding is further down, once the description has
    // been read, because a slot is given its empty image only on a machine
    // that *names* it. Binding all seventeen to every machine made the error
    // for a forgotten `--cart` end in a list of seventeen "bound slots" the
    // user had never heard of.
    const EMPTY_WHEN_UNBOUND: &[&str] = &[
        "flash0", "flash1", "initrd", "disk", "hd0", "hd1", "scsi0", "floppy", "floppy2",
        "vgabios", "nvme0", "df0", "ext", "cd0", "cdrom", "flash", "kwi",
    ];

    // A path wins over a catalog name, so a user editing a copy of a shipped
    // file gets their copy.
    //
    // Read *before* the firmware below is chosen, and that order is
    // load-bearing rather than tidy: rsemu's own BIOS publishes MP and ACPI
    // tables describing the board it is about to be put in, so it is assembled
    // from this text (`fw::pcbios::image_for_machine`). A user who adds a
    // second processor to their copy gets firmware that says so.
    let (name, source) = match load_description(&parsed.machine) {
        Ok(pair) => pair,
        Err(e) => {
            eprintln!("rsemu: {e}");
            return ExitCode::from(2);
        }
    };

    // A PC's system firmware, if this build has one and the user named none.
    // `rsemu` ships exactly one piece of firmware and this is where it is
    // offered (`fw::pcbios`); `--bios` still wins, because the slot is the
    // user's and always will be (`docs/platforms/pc-at.md`).
    // Which boards it is offered to is `catalog::has_generated_bios`'s to say,
    // for this front end, the C ABI and the browser alike.
    if !images
        .iter()
        .any(|(slot, _)| slot == catalog::GENERATED_BIOS_SLOT)
        && let Some(image) = catalog::generated_bios(&parsed.machine, &name, &source)
    {
        images.push((String::from(catalog::GENERATED_BIOS_SLOT), image));
    }

    let mut options = match catalog::build_options() {
        Ok(o) => o,
        Err(e) => return fail(&e),
    };
    for (key, value) in &parsed.params {
        options = options.with_param(key.clone(), value.clone());
    }
    let registry = match catalog::registry() {
        Ok(r) => r,
        Err(e) => return fail(&e),
    };

    // Which media slots this description names, asked *before* the build so
    // that the three things below are said in terms of the command line
    // rather than discovered inside `realize`. A description that does not
    // resolve fails here with the report the build would have given: the same
    // text, the same `file:line:col`, the same caret.
    let (named, optional) = match rsemu::machine::resolve_file_with(
        &name,
        &source,
        &mut &options.includes,
        &options.resolve,
    ) {
        Ok(resolved) => (
            rsemu::machine::media_slots(&resolved, &registry),
            rsemu::machine::optional_media_slots(&resolved, &registry),
        ),
        Err(e) => return fail(&e),
    };
    // A slot the file marks optional (`image = "sysmem?"`) may be bound and
    // need not be: it counts as named, and never as missing.
    let names = |slot: &str| named.iter().chain(&optional).any(|n| n == slot);

    // A `--drive` backs its slot with the file itself, and the device finds it
    // by the slot's *name* — which it only learns from a media binding. So a
    // drive binds its slot, empty, exactly as `EMPTY_WHEN_UNBOUND` does for the
    // slots on that list. Without this `--drive` worked only for those:
    // `rsemu run ahci-mini --drive sata0=disk.img` was refused with "nothing is
    // bound to `sata0`" by the very flag that binds it.
    #[cfg(feature = "dev-blk")]
    for drive in &parsed.drives {
        if names(&drive.slot) && !images.iter().any(|(bound, _)| *bound == drive.slot) {
            images.push((drive.slot.clone(), Vec::new()));
        }
    }
    for slot in EMPTY_WHEN_UNBOUND {
        if names(slot) && !images.iter().any(|(bound, _)| bound == slot) {
            images.push((String::from(*slot), Vec::new()));
        }
    }

    // A slot the machine names and nothing filled. `realize` refuses this too,
    // but it can only name the slot; this names the flag.
    let missing: Vec<&str> = named
        .iter()
        .map(String::as_str)
        .filter(|slot| !images.iter().any(|(bound, _)| bound == slot))
        .collect();
    if !missing.is_empty() {
        let slots: Vec<String> = missing.iter().map(|s| format!("`{s}`")).collect();
        let flags: Vec<String> = missing.iter().map(|s| media_flag(s)).collect();
        eprintln!(
            "rsemu: {name}: nothing is bound to the media slot{} {}, and the machine cannot \
             start without {}; give it with {}",
            if missing.len() == 1 { "" } else { "s" },
            slots.join(", "),
            if missing.len() == 1 { "it" } else { "them" },
            flags.join(" ")
        );
        return ExitCode::from(2);
    }

    // And the opposite mistake: a file given to a slot no device here has.
    // It used to be dropped without a word — `--media kernal=bzImage` built a
    // machine with no kernel in it, `--cart game.nes` on a board with no
    // cartridge port ran as if the flag had not been typed. A warning rather
    // than a refusal, as for a `--drive` nothing picked up below: the machine
    // is a valid one, it is just not the one that was asked for.
    for (slot, path) in &parsed.media {
        if !names(slot) {
            eprintln!(
                "rsemu: warning: {path} was given to the media slot `{slot}`, which no device \
                 in this machine names, so it is not used; the slots here are {}",
                list(&named)
            );
        }
    }

    for (slot, bytes) in &images {
        options
            .realize
            .media
            .insert(slot.as_str(), bytes.as_slice());
    }
    // `--threading` is the *run* speaking, so it goes in the slot that
    // overrides the board; without the flag the machine file's own `threading`
    // statement decides, and a file that says nothing gets the default. Setting
    // `scheduler.mode` unconditionally would make `--accel`'s implied mode and
    // the default alike silently outrank a board that asked for parallel.
    if parsed.threading_given || parsed.threading.0 == ThreadingMode::Accel {
        options.realize.threading = Some(parsed.threading.0);
    } else {
        options.realize.scheduler.mode = parsed.threading.0;
    }

    // `--accel`. The backend is opened *before* the build and kept alive past
    // it: `AccelCpus` replaces the binding for `cpu.x86`, so what the machine
    // file's `object cpu0 "cpu.x86"` constructs is an accelerated processor
    // rather than an interpreted one, and the board text is untouched. The
    // host object holds its processors weakly, so this binding is what keeps
    // the VM open for the length of the run (`accel::cpu`).
    let _accel = match open_accel(&parsed, &mut options) {
        Ok(handle) => handle,
        Err(e) => return fail(&e),
    };

    // A host gets a typed handle on a display device at the one moment the
    // concrete type exists: construction. Installed unconditionally rather than
    // only under `--screenshot`, so that asking for a screenshot after the fact
    // is never the thing that changes how the machine was built.
    if let Err(e) = install_capture(&mut options, &parsed) {
        return fail(&e);
    }

    // `--trace`, resolved before anything is built so that a misspelt channel
    // or a build with the counters compiled out is a refusal now. The
    // per-processor channel needs its own interception — a core keeps its
    // statistics inside itself and there is no route from a `dyn Device` to a
    // concrete one — so that goes in here, alongside the display capture and
    // for exactly the same reason.
    let traces = match Traces::open(&parsed) {
        Ok(traces) => traces,
        Err(e) => {
            eprintln!("rsemu: {e}");
            return ExitCode::from(2);
        }
    };
    if traces.wants_cpu()
        && let Err(e) = rsemu::host::trace::install(&mut options)
    {
        return fail(&e);
    }

    // `--drive` images open here: before the build, so a drive finds its medium
    // waiting under the media slot the machine file names, and so a path that
    // does not exist fails before anything is realized.
    #[cfg(feature = "dev-blk")]
    if let Err(e) = install_drives(&options, &parsed) {
        return fail(&e);
    }

    // The record/replay seam, opened **before** the build rather than attached
    // after it. That is the whole difference between a mechanism and an engaged
    // one: `machine::realize` seals the host-object table against this recorder
    // once every device has been constructed, so a console the machine file
    // named — which this binary cannot know the name of — is wired to it, and a
    // board with an input nothing can record refuses to build.
    let recorder = match open_recorder(&parsed) {
        Ok(r) => r,
        Err(status) => return status,
    };
    if let Some(recorder) = &recorder {
        options.realize.recorder = Some(Arc::clone(recorder));
    }

    let mut machine = match rsemu::machine::build(&name, &source, &registry, &options) {
        Ok(m) => m,
        // Front-end failures already carry `file:line:col` and a caret; realize
        // failures name the instance. Either way `{e}` is the whole report.
        Err(e) => return fail(&e),
    };

    // A `--drive` nothing picked up is almost always a typo in the slot name,
    // and it fails *silently*: the machine builds, the bay is empty, and the
    // guest reports no disk. Say so rather than letting the user wonder why
    // their image did not boot.
    #[cfg(feature = "dev-blk")]
    for slot in rsemu::dev::medium::names(&options.realize.hosts) {
        if rsemu::dev::medium::get(&options.realize.hosts, &slot)
            .is_ok_and(|found| found.is_some_and(|s| s.is_occupied()))
        {
            eprintln!(
                "rsemu: warning: --drive {slot}=… was never picked up; no device in this \
                 machine names the `{slot}` media slot"
            );
        }
    }

    // The pool goes in *after* the build, because `--threading parallel` with
    // no count means one worker per runnable and there is no way to count them
    // before the machine exists. Realizing twice to find out is not an option:
    // a `RealizeOptions`'s host objects are deliberately shared between builds,
    // so a second realize would open the same character port twice.
    //
    // Asked of the *machine* rather than of the flag, because the machine file
    // can select the mode now: a board that said `threading parallel` with no
    // flag on the command line would otherwise get a pool-less scheduler, which
    // runs every job inline in submission order and is parallel in name only.
    if machine.threading_mode() == ThreadingMode::Parallel {
        let workers = parsed.threading.1.unwrap_or_else(|| {
            let runnables = machine
                .devices()
                .iter()
                .filter(|d| d.runnable().is_some())
                .count();
            // Never more than the host has: a worker per runnable on a
            // four-core box running an eight-CPU guest is eight threads
            // fighting over four cores, which is slower than four.
            let hosted = std::thread::available_parallelism().map_or(1, NonZeroUsize::get);
            runnables.min(hosted)
        });
        machine
            .scheduler_mut()
            .set_pool(Arc::new(rsemu::core::sync::Pool::new(workers)));
    }

    // The spin detector, armed before anything runs so the first quantum is
    // watched like every other one. After the pool, because handing it out
    // walks the device list and a `--threading parallel` machine has just had
    // that list read for a different reason.
    if let Some(threshold) = parsed.spin {
        machine.arm_spin_detector(threshold);
    }

    if !parsed.quiet {
        describe_machine(&machine);
    }

    // What the run owes the user, resolved *before* it starts and taken exactly
    // once. Every part of that is forced:
    //
    // * the display and the sound chip are handed over by
    //   [`Captured::take`](rsemu::core::hosts::Captured::take), which empties
    //   the table — so a screenshot and a VNC session cannot each go and fetch
    //   their own, and whoever asks second gets "this machine has no display";
    // * a console sound chip's output ring holds a fraction of a second, so a
    //   recording is drained as the run goes rather than lifted out at the end
    //   (`open_recording`), and every loop below therefore needs the stream in
    //   its hand before it starts;
    // * and a flag that *cannot* be honoured says so now rather than after a
    //   person has watched an emulator run for an hour.
    // `mut` for the VNC branch, which takes the box rather than borrowing it;
    // a build without that feature never moves out of it.
    #[allow(unused_mut)]
    let mut scanout = take_scanout(&options.realize.hosts, &machine);
    let mut audio = open_recording(&parsed, &options.realize.hosts, &machine);
    if let Err(e) = check_outputs(&parsed, scanout.is_some(), audio.is_some()) {
        eprintln!("rsemu: {e}");
        return finish(&machine, ExitCode::from(2));
    }

    // Which character port a terminal gets, if any. Resolved **once**, before
    // the four loops rather than inside each of them, because the answer is
    // half of what `Drains` needs: a port a terminal is already draining must
    // not also be drained here.
    //
    // Not asked at all when a VNC session is about to start, and that is not an
    // optimisation: `--vnc` on a board with three character ports must not fail
    // with "pick one with --console", because that session attaches a terminal
    // to none of them. It wires a keyboard, a pad and a pointer; a board's
    // *serial* console is nobody's in that loop, so it is drained and discarded
    // like any other unwatched port rather than left to fill.
    // A monitor session owns this terminal's keyboard, so the guest's console
    // is not attached to it: a `CharPort` hands each byte to whoever asks
    // first, and a prompt and a guest reading one stdin would each get half of
    // what was typed. The port is drained and discarded like any other
    // unwatched one, or captured with `--capture`.
    let console = if serving_vnc(&parsed) || parsed.mon {
        None
    } else {
        match console_port(&parsed, &options.realize.hosts) {
            Ok(console) => console,
            Err(e) => {
                eprintln!("rsemu: {e}");
                return finish(&machine, ExitCode::from(2));
            }
        }
    };

    // And what happens to every other one. Also before the loops: a `--capture`
    // naming a port this machine never opened, or a path that cannot be
    // written, is a refusal now rather than a discovery ten minutes into a
    // firmware boot.
    let attached = console.as_ref().map(|c| c.name.as_str());
    let mut drains = match Drains::open(&parsed, &options.realize.hosts, attached) {
        Ok(drains) => drains,
        Err(e) => {
            eprintln!("rsemu: {e}");
            return finish(&machine, ExitCode::from(2));
        }
    };

    // Counting starts *here*: after the build, after the reset a build performs,
    // and before any loop below advances virtual time. A round the machine's own
    // construction ran is not something the run did, and a trace that included
    // it would answer a slightly different question every time a device's reset
    // changed.
    traces.start();
    let traced = Traced {
        traces: &traces,
        hosts: &options.realize.hosts,
    };

    // The monitor console owns when the machine advances, for the same reason a
    // debugger does — so it goes ahead of the console loop, which would
    // otherwise own that. `parse_run` has already refused `--mon` together with
    // `--gdb` or `--vnc`, so at most one of these three branches is ever live.
    #[cfg(feature = "monitor")]
    if parsed.mon {
        let status = monitor_session(
            &mut machine,
            &parsed,
            &options.realize.hosts,
            audio.as_mut(),
            &mut drains,
        );
        return deliver(
            &machine,
            &parsed,
            scanout.as_deref(),
            audio.as_ref(),
            &mut drains,
            traced,
            status,
        );
    }

    // A debugger, if one was asked for, owns when the machine advances — so it
    // is checked before the console loop, which would otherwise own that.
    #[cfg(feature = "gdb")]
    if let Some(addr) = parsed.gdb.clone() {
        let port = console.as_ref().map(|c| &c.port);
        let status = debug_session(
            &mut machine,
            &addr,
            port,
            &parsed,
            audio.as_mut(),
            &mut drains,
        );
        return deliver(
            &machine,
            &parsed,
            scanout.as_deref(),
            audio.as_ref(),
            &mut drains,
            traced,
            status,
        );
    }

    // A remote frontend owns when the machine advances, for the same reason a
    // debugger does — so it is checked before the console loop. It is the one
    // branch that delivers its own outputs, because the session owns the screen
    // and the sound it was handed for as long as it runs.
    #[cfg(feature = "window")]
    if parsed.window {
        let status = window_session(
            &mut machine,
            &parsed,
            &options.realize.hosts,
            scanout.take(),
            &mut drains,
        );
        let status = if traces.finish(&machine, &options.realize.hosts, parsed.quiet) {
            status
        } else {
            ExitCode::FAILURE
        };
        return finish(&machine, status);
    }

    #[cfg(feature = "vnc")]
    if parsed.vnc.is_some() {
        let status = vnc_session(
            &mut machine,
            &parsed,
            &options.realize.hosts,
            scanout.take(),
            audio.take(),
            &mut drains,
        );
        // This branch delivers its own outputs, but a trace is not one of the
        // session's — it describes the run, and the run happened here like any
        // other.
        let status = if traces.finish(&machine, &options.realize.hosts, parsed.quiet) {
            status
        } else {
            ExitCode::FAILURE
        };
        return finish(&machine, status);
    }

    // A machine that opened a character port has a console; attach this
    // terminal to it and hand the keyboard over.
    if let Some(console) = &console {
        let status = interact(&mut machine, console, &parsed, audio.as_mut(), &mut drains);
        return deliver(
            &machine,
            &parsed,
            scanout.as_deref(),
            audio.as_ref(),
            &mut drains,
            traced,
            status,
        );
    }

    if let Err(e) = run_headless(&mut machine, parsed.span, audio.as_mut(), &mut drains) {
        eprintln!("rsemu: {e}");
        summarise(&machine);
        return deliver(
            &machine,
            &parsed,
            scanout.as_deref(),
            audio.as_ref(),
            &mut drains,
            traced,
            ExitCode::FAILURE,
        );
    }
    summarise(&machine);
    deliver(
        &machine,
        &parsed,
        scanout.as_deref(),
        audio.as_ref(),
        &mut drains,
        traced,
        ExitCode::SUCCESS,
    )
}

/// Hand over what the run produced, whichever loop drove it.
///
/// **Both files, always**: a `--screenshot` that failed must not be the reason
/// a recording is silently skipped, and neither failure may skip the drive
/// flush [`finish`] performs.
fn deliver(
    machine: &Machine,
    args: &RunArgs,
    scanout: Option<&dyn rsemu::host::display::Scanout>,
    audio: Option<&rsemu::host::audio::AudioStream>,
    drains: &mut Drains,
    traced: Traced<'_>,
    status: ExitCode,
) -> ExitCode {
    // First, because it is the one that has a machine's own tail in it: a
    // slice's worth of output is still sitting in a port when the loop breaks.
    let captured = drains.finish(args.quiet);
    let drew = write_screenshot(args, scanout);
    let played = write_recording(args, audio);
    let logged = write_input_log(args, machine.recorder());
    let traced_ok = traced.traces.finish(machine, traced.hosts, args.quiet);
    let status = if drew && played && logged && captured && traced_ok {
        status
    } else {
        ExitCode::FAILURE
    };
    finish(machine, status)
}

/// Open the record/replay seam the flags asked for, if either did.
///
/// Before the build, because that is when it has to exist: the recorder goes
/// into `RealizeOptions::recorder` and `machine::realize` seals the
/// host-object table against it, which is what wires a board's console and
/// controllers up without this binary having to know their names. Attaching one
/// afterwards — which is all `--vnc --record-input` used to do — records
/// whatever the frontend saw and nothing else.
fn open_recorder(args: &RunArgs) -> Result<Option<Arc<Recorder>>, ExitCode> {
    match (&args.record_input, &args.replay_input) {
        (Some(_), Some(_)) => {
            eprintln!("rsemu: --record-input and --replay-input are mutually exclusive");
            Err(ExitCode::from(2))
        }
        (Some(_), None) => Ok(Some(Arc::new(Recorder::recording()))),
        (None, Some(path)) => {
            let bytes = std::fs::read(path).map_err(|e| {
                eprintln!("rsemu: --replay-input: cannot read {path}: {e}");
                ExitCode::FAILURE
            })?;
            let log = rsemu::core::record::InputLog::decode(&bytes).map_err(|e| {
                eprintln!("rsemu: --replay-input {path}: {e}");
                ExitCode::from(2)
            })?;
            if !args.quiet {
                eprintln!("  replaying {} input events from {path}", log.len());
            }
            Ok(Some(Arc::new(Recorder::replaying(log))))
        }
        (None, None) => Ok(None),
    }
}

/// Write `--record-input`'s log, reporting whether the run should still count
/// as a success.
///
/// The same shape as `write_recording` and for the same reason: a run that
/// was asked for a recording and could not write one has not done what it was
/// asked, whichever loop drove it.
fn write_input_log(args: &RunArgs, recorder: Option<&Arc<Recorder>>) -> bool {
    let Some(path) = args.record_input.as_deref() else {
        return true;
    };
    let Some(recorder) = recorder else {
        eprintln!("rsemu: --record-input {path}: no recorder was attached to this machine");
        return false;
    };
    let bytes = match recorder.log().encode() {
        Ok(bytes) => bytes,
        Err(e) => {
            eprintln!("rsemu: --record-input {path}: {e}");
            return false;
        }
    };
    if let Err(e) = std::fs::write(path, bytes) {
        eprintln!("rsemu: --record-input {path}: {e}");
        return false;
    }
    true
}

/// Whether the flags that produce a file can produce one at all.
///
/// Checked once the machine exists and before it runs: both answers depend on
/// what the description built, and neither improves by waiting.
///
/// **A flag that cannot be honoured is refused, not ignored.** `--screenshot`
/// and `--record-audio` used to reach the end of a *headless* run and fail
/// there, and to be dropped on the floor by every other loop — so
/// `rsemu run pc-at --screenshot x.png` exited zero having written nothing, and
/// adding `--headless` to the same command line wrote a PNG. Whether a terminal
/// happened to be attached is not a thing a person asking for a picture is
/// thinking about, and exiting zero having done none of what was asked is the
/// one behaviour with nothing to be said for it.
///
/// The cost is that a console-only machine changes answer: `rsemu run apple1
/// --screenshot x.png` now exits 2 saying it has no display, where before it
/// ran happily and wrote nothing. That is the same answer `--headless` has
/// always given it (`tests/cli_screenshot.rs`), arriving before the run instead
/// of after it.
fn check_outputs(args: &RunArgs, display: bool, audio: bool) -> Result<(), String> {
    let _ = display;
    if let Some(path) = &args.screenshot {
        #[cfg(not(feature = "display-png"))]
        return Err(format!(
            "--screenshot {path}: this build has no PNG encoder; rebuild with the \
             `display-png` feature"
        ));
        #[cfg(feature = "display-png")]
        if !display {
            return Err(format!(
                "--screenshot {path}: this machine has no display, so there is no picture to \
                 write"
            ));
        }
    }
    if let Some(path) = &args.record_audio
        && !audio
    {
        return Err(format!(
            "--record-audio {path}: this machine has no audio device this build can hear"
        ));
    }
    // And whether the file itself can be written. All three of these are
    // written when the run *ends*, so a directory that does not exist used to
    // be discovered then: `--for 1400s --record-input /typo/session.trace`
    // simulated the whole span and reported "No such file or directory" with
    // nothing to show for it.
    for (flag, path) in [
        ("--screenshot", &args.screenshot),
        ("--record-audio", &args.record_audio),
        ("--record-input", &args.record_input),
    ] {
        if let Some(path) = path {
            check_writable(flag, path)?;
        }
    }
    Ok(())
}

/// Whether an output file can be created, asked before the run rather than
/// after it.
///
/// The probe opens `path` for writing without truncating it, and removes the
/// file again if the probe is what created it — so a run that is refused, or
/// fails for a reason of its own, leaves no empty file behind and never
/// shortens one that was already there. Anything that exists and is not a
/// regular file is left alone: opening a FIFO for writing waits for a reader,
/// and `/dev/stdout` needs no asking.
fn check_writable(flag: &str, path: &str) -> Result<(), String> {
    let existed = match std::fs::metadata(path) {
        Ok(meta) if !meta.is_file() && !meta.is_dir() => return Ok(()),
        Ok(_) => true,
        Err(_) => false,
    };
    match std::fs::OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .open(path)
    {
        Ok(file) => {
            drop(file);
            if !existed {
                let _ = std::fs::remove_file(path);
            }
            Ok(())
        }
        Err(e) => Err(format!("{flag} {path}: cannot be written: {e}")),
    }
}

/// Whether the host has asked this run to stop — and, if it has, the
/// machine's own request that it do so.
///
/// **This is the main-path half of the signal path.** `host::signal`'s handler
/// stores a signal number and returns; every decision is here, at a point one
/// of the four run loops was already going to pause at. Nothing in this
/// function runs in async-signal context.
///
/// What it does with the answer is
/// [`SafePoint::request`](rsemu::core::sched::SafePoint::request), which is
/// `ROADMAP.md` §4.7's own call: a signal *asks* the machine to stop through
/// the mechanism that already exists — a generation bump and a world exit flag
/// every runnable checks at its next block boundary — rather than performing a
/// stop of its own. A stop a wasm build could not express is not a stop this
/// binary may invent.
///
/// The request is made only where the run ends immediately afterwards. A
/// machine that carried on would have seen a raised exit flag and a bumped
/// generation, and what a deterministic run hashes to is not something a host
/// signal is allowed to change.
fn interrupted(machine: &Machine) -> bool {
    let Some(signal) = rsemu::host::signal::caught() else {
        return false;
    };
    // Once, however many loops ask: the four of them each ask once, but a
    // predicate is a predicate and one that printed per call would be noise.
    static SAID: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
    if !SAID.swap(true, std::sync::atomic::Ordering::Relaxed) {
        // The terminal first, before anything slow. The handler is one-shot by
        // design (`host::signal`): a second signal of the same kind kills the
        // process outright, no `Drop` runs, and a console session used to
        // leave the shell behind it in raw mode — no echo, no line editing —
        // if somebody pressed twice while a drive was flushing. Restored
        // here, the kill leaves a terminal that works.
        rsemu::host::terminal::restore();
        // A leading return in case a raw-mode console left the cursor mid-line.
        eprintln!("\rrsemu: {signal} — stopping, and flushing what the guest wrote");
    }
    machine.safe_point().request();
    true
}

/// End a run: push what the guest wrote out to the host, and report.
///
/// **Every way out of a run goes through here**, including the failing ones. A
/// guest that was never asked to flush has promised nothing, and a drive is
/// entitled to hold a write in its cache — but that entitlement lasts as long
/// as the machine does, and when the process exits there is nobody left to
/// write those bytes. On a qcow2 it is worse than staleness: the data cluster
/// and the L2 entry that finds it are both in the image, and losing one of them
/// leaves a hole where a sector used to be.
///
/// A machine that crashed still flushes. What the guest managed to write before
/// it died is not made better by throwing it away, and `--drive` is how a user
/// asked for a disk that outlives the run.
///
/// A flush failure turns a successful run into a failing exit, because the run
/// did not do what the user asked: the bytes are not on disk.
fn finish(machine: &Machine, status: ExitCode) -> ExitCode {
    report_spin(machine);
    match machine.flush() {
        Ok(()) => status,
        Err(e) => {
            eprintln!("rsemu: flushing at exit: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Say what `--spin-detect` found, if it was given and it found anything.
///
/// On stderr rather than stdout, and after the run rather than during it: this
/// is a diagnostic *about* the run and not output of it, and a guest's console
/// is often what is on stdout. Every exit path goes through [`finish`], so a
/// run that was interrupted, or driven from a debugger, or serving VNC, reports
/// the same way a headless one does.
fn report_spin(machine: &Machine) {
    let Some(detector) = machine.spin_detector() else {
        return;
    };
    let events = detector.events();
    if events.is_empty() {
        return;
    }
    eprintln!("rsemu: a processor stopped making progress:");
    for event in &events {
        eprintln!("rsemu:   {event}");
    }
    let dropped = detector.dropped();
    if dropped > 0 {
        eprintln!("rsemu:   ...and {dropped} more that did not fit");
    }
}

/// Wrap the machine's bindings so a display or audio device hands the host a
/// handle.
///
/// One arm per device family that publishes a scanout or a sample stream,
/// exactly like the registration lists in `machine::catalog`: a family that is
/// not named here is not in the build, and that is visible by reading the code.
#[allow(unused_variables, unused_mut)]
/// One `--drive <slot>=<file>[,ro][,new=<size>][,snapshot=<policy>]`.
///
/// The file-backed counterpart of `--hd0`, and deliberately a separate flag
/// rather than a change to it: `--hd0 disk.img` copies the file's bytes into a
/// buffer and throws the guest's writes away when the run ends, and `--drive
/// hd0=disk.img` writes *through* to the file. Those are different contracts,
/// and quietly upgrading one to the other would make an existing command line
/// modify a file it never used to touch.
#[cfg(feature = "dev-blk")]
#[derive(Debug)]
struct Drive {
    slot: String,
    path: String,
    options: rsemu::dev::blk::ImageOptions,
}

#[cfg(feature = "dev-blk")]
impl Drive {
    fn parse(spec: &str) -> Result<Drive, String> {
        let (head, rest) = spec.split_once('=').ok_or_else(|| {
            format!("--drive wants <slot>=<file>[,ro][,new=<size>], got `{spec}`")
        })?;
        // The path comes first and options follow it, so a comma inside a
        // filename is only ambiguous for a name that also ends in `,ro` — say
        // so rather than guessing.
        let mut parts = rest.split(',');
        let path = parts.next().unwrap_or("").to_string();
        if path.is_empty() {
            return Err(format!("--drive {head}= needs a file"));
        }
        let mut options = rsemu::dev::blk::ImageOptions::new();
        for opt in parts {
            match opt.split_once('=') {
                None if opt == "ro" || opt == "readonly" => options = options.read_only(true),
                Some(("new", size)) => {
                    let bytes = rsemu::core::props::parse_size(size)
                        .map_err(|e| format!("--drive {head}: new={size}: {e}"))?;
                    options = options.create(bytes);
                }
                Some(("snapshot", policy)) => {
                    let chosen =
                        rsemu::dev::medium::Snapshot::from_name(policy).ok_or_else(|| {
                            format!(
                                "--drive {head}: snapshot={policy}: one of `capture`, `reference` \
                             or `refuse`"
                            )
                        })?;
                    options = options.snapshot(chosen);
                }
                Some(("password", word)) => options = options.password(word),
                Some(("cluster", size)) => {
                    let bytes = rsemu::core::props::parse_size(size)
                        .map_err(|e| format!("--drive {head}: cluster={size}: {e}"))?;
                    let bytes = u32::try_from(bytes)
                        .map_err(|_| format!("--drive {head}: cluster={size} is implausible"))?;
                    options = options.cluster(bytes);
                }
                _ => return Err(format!("--drive {head}: `{opt}` is not a drive option")),
            }
        }
        Ok(Drive {
            slot: head.to_string(),
            path,
            options,
        })
    }
}

/// Open every `--drive` image and install it under the media slot it names.
///
/// Before the machine is built, so the drive finds its medium waiting when it
/// is constructed — and so a bad path fails before anything is realized.
#[cfg(feature = "dev-blk")]
fn install_drives(options: &rsemu::machine::BuildOptions, args: &RunArgs) -> rsemu::Result<()> {
    use std::sync::Arc;
    for drive in &args.drives {
        let image =
            rsemu::dev::blk::Image::open(std::path::Path::new(&drive.path), &drive.options)?;
        rsemu::dev::blk::install(&options.realize.hosts, &drive.slot, Arc::new(image))?;
    }
    Ok(())
}

/// Wrap the machine's bindings so a display or audio device hands the host a
/// handle.
///
/// One arm per device family that publishes a scanout or a sample stream,
/// exactly like the registration lists in `machine::catalog`: a family that is
/// not named here is not in the build, and that is visible by reading the code.
#[allow(unused_variables, unused_mut)]
fn install_capture(
    options: &mut rsemu::machine::BuildOptions,
    args: &RunArgs,
) -> rsemu::Result<()> {
    #[cfg(feature = "dev-nes")]
    rsemu::host::display::nes::capture::install(options)?;
    #[cfg(feature = "dev-pc")]
    rsemu::host::display::pc::capture::install(options)?;
    #[cfg(feature = "dev-gb")]
    rsemu::host::display::gb::capture::install(options)?;
    #[cfg(feature = "dev-sms")]
    rsemu::host::display::sms::capture::install(options)?;
    #[cfg(feature = "dev-snes")]
    rsemu::host::display::snes::capture::install(options)?;
    #[cfg(feature = "dev-lcdc")]
    rsemu::host::display::lcd::capture::install(options)?;
    #[cfg(feature = "dev-amiga")]
    rsemu::host::display::amiga::capture::install(options)?;
    #[cfg(feature = "dev-mac")]
    rsemu::host::display::mac::capture::install(options)?;
    #[cfg(feature = "dev-rcar")]
    rsemu::host::display::rcar::capture::install(options)?;
    #[cfg(feature = "dev-bcm2835")]
    rsemu::host::display::bcm2835::capture::install(options)?;
    #[cfg(any(
        feature = "dev-ssd1306",
        feature = "dev-ssd16xx",
        feature = "dev-ssd1322",
        feature = "dev-st77xx",
        feature = "dev-uc81xx",
        feature = "dev-ili9488",
        feature = "dev-sharp-memlcd",
        feature = "dev-stm32-ltdc",
        feature = "dev-dsi-panel"
    ))]
    rsemu::host::display::panel::capture::install(options)?;
    // The pointer. Unconditional for the same reason a display is: the
    // interception constructs the same device from the same properties and
    // keeps an `Arc`, so whether a frontend is listening cannot change what was
    // built.
    #[cfg(feature = "dev-usb-hid")]
    rsemu::host::input::mouse::capture::install(options)?;
    #[cfg(feature = "dev-bu21023")]
    rsemu::host::input::touch::capture::install(options)?;
    #[cfg(feature = "dev-navi")]
    rsemu::host::input::navi::capture::install(options)?;
    #[cfg(feature = "dev-nes")]
    rsemu::host::audio::nes::capture::install(options, ring_for(args))?;
    // The other three sound chips, and unlike the NES's these are installed
    // only when somebody asked for sound. The reason is the same one that makes
    // `ring_for` return zero: the interception's one effect on the machine is to
    // switch the chip's `record` flag on, which every one of those machine files
    // leaves off, so installing it on a run that is not recording would fill a
    // ring nobody reads. Nothing guest-visible either way — `host::audio::tests`
    // hashes a recorded Game Boy against an unrecorded one, and
    // `dev::amiga::paula`'s tests hash a recorded Paula against an unrecorded
    // one.
    #[cfg(feature = "dev-gb")]
    if args.record_audio.is_some() {
        rsemu::host::audio::gb::capture::install(options)?;
    }
    #[cfg(feature = "dev-sms")]
    if args.record_audio.is_some() {
        rsemu::host::audio::sms::capture::install(options)?;
    }
    #[cfg(feature = "dev-snes")]
    if args.record_audio.is_some() {
        rsemu::host::audio::snes::capture::install(options)?;
    }
    #[cfg(feature = "dev-amiga")]
    if args.record_audio.is_some() {
        rsemu::host::audio::amiga::capture::install(options)?;
    }
    // And the Macintosh's, for one reason more than the others: `mac.sound`
    // names a scheduler event per sample while it is recording, so installing
    // this on a run nobody is listening to would cost 22 254 rounds a second
    // for a ring nobody drains.
    #[cfg(feature = "dev-mac")]
    if args.record_audio.is_some() {
        rsemu::host::audio::mac::capture::install(options)?;
    }
    Ok(())
}

/// How deep the NES APU's output ring has to be for this run.
///
/// Headroom, now, rather than the whole answer. A headless recording used to be
/// one `run_for(span)` with nothing between it and the file, so the ring had to
/// hold the entire run and a recording was capped at what the device would
/// allocate (`dev::apu::MAX_SAMPLE_BUFFER`, about 18 seconds). It is drained
/// every [`DRAIN_SLICE`] now — the two console chips have a fixed ring of a
/// fraction of a second and left no other option — so the size below is far
/// more than a slice needs and simply means the NES can never be the one that
/// overflows.
///
/// Zero when nothing is being recorded, which leaves whatever the machine
/// description asked for untouched.
///
/// Only the audio interception calls it, so a build with no sound chip in it
/// has no use for the function — and the compiler is right to say so rather
/// than being told to be quiet, exactly as with `take_scanout`.
#[cfg(feature = "dev-nes")]
fn ring_for(args: &RunArgs) -> u64 {
    if args.record_audio.is_none() {
        return 0;
    }
    // One sample per APU cycle at a little under 1 MHz, so a nanosecond of
    // virtual time is under a thousandth of a sample. Dividing by 1000 is
    // therefore an over-estimate by about 12%, which is the direction to err.
    args.span.as_nanos() / 1_000
}

/// The display of the machine just built, if it has one this build can see.
///
/// `hosts` is the table the machine was built against, which is where its
/// constructors left their handles — one table per build, so this can only
/// return this machine's screen.
///
/// `machine` is here for the one adapter that cannot answer without it. A
/// generic `lcd.scanout` engine does not know its own frame rate: the rate is a
/// property of the clock forest rather than of the device, and a device cannot
/// reach the forest from `&self`. So the realized machine is handed in and
/// `lcd::capture::take` resolves the domain's exact rational frequency out of it
/// (`host::display::lcd`). Every other adapter ignores it, which is why it is
/// `unused_variables` on a build with none of them.
///
/// Called once per run, before the loops, because [`Captured::take`] empties
/// the table: two callers each fetching their own would leave the second one
/// believing the machine has no display. So `run` takes it and hands out a
/// borrow — or, to the VNC session, the box itself.
///
/// A build with no display adapter in it compiles to `None`, which is the right
/// answer rather than an absent function: `--screenshot` on such a build has to
/// say something, and the something is decided by `check_outputs`.
#[allow(unused_variables)]
fn take_scanout(
    hosts: &HostObjects,
    machine: &Machine,
) -> Option<Box<dyn rsemu::host::display::Scanout>> {
    // `take_clocked` rather than `take`: a VGA's frame period is its own
    // clock domain's, and the guest changes it with every mode set.
    #[cfg(feature = "dev-pc")]
    if let Some(s) = rsemu::host::display::pc::capture::take_clocked(hosts, machine) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-nes")]
    if let Some(s) = rsemu::host::display::nes::capture::take(hosts) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-gb")]
    if let Some(s) = rsemu::host::display::gb::capture::take(hosts) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-sms")]
    if let Some(s) = rsemu::host::display::sms::capture::take_vdp(hosts) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-snes")]
    if let Some(s) = rsemu::host::display::snes::capture::take(hosts) {
        return Some(Box::new(s));
    }
    // Denise needs the machine for the same reason `lcd` does: its frame
    // period is a field's colour clocks at its 7M domain's rate, which is the
    // clock forest's to say.
    #[cfg(feature = "dev-amiga")]
    if let Some(s) = rsemu::host::display::amiga::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    // The Macintosh's video circuit needs the machine for the same reason: its
    // frame period is 370 scan lines of its dot clock, and the clock forest is
    // what knows what that is in nanoseconds.
    #[cfg(feature = "dev-mac")]
    if let Some(s) = rsemu::host::display::mac::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    // An R-Car's Display Unit needs the machine for its dot clock's rate: the
    // frame is `(HCR + 1) x (VCR + 1)` dots of it.
    #[cfg(feature = "dev-rcar")]
    if let Some(s) = rsemu::host::display::rcar::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    // The generic one: a board with a console's own video chip *and* an
    // `lcd.scanout` engine is showing the console, and the engine is whatever
    // else it happens to have.
    #[cfg(feature = "dev-lcdc")]
    if let Some(s) = rsemu::host::display::lcd::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    // A smart panel — an ST7789, an SSD1306 — that keeps its own display RAM.
    // After the RGB engine, so a board whose controller feeds a panel shows
    // what the engine scans out, as it did before panels were captured here.
    #[cfg(any(
        feature = "dev-ssd1306",
        feature = "dev-ssd16xx",
        feature = "dev-ssd1322",
        feature = "dev-st77xx",
        feature = "dev-uc81xx",
        feature = "dev-ili9488",
        feature = "dev-sharp-memlcd",
        feature = "dev-stm32-ltdc",
        feature = "dev-dsi-panel"
    ))]
    if let Some(s) = rsemu::host::display::panel::capture::take(hosts) {
        return Some(Box::new(s));
    }
    // Last: a BCM2835's framebuffer, which needs the machine for its frame
    // clock's rate (one tick of the mailbox's domain is one frame). A Pi with
    // a display HAT is showing the HAT: SeedSigner draws on its ST7789 over
    // SPI and leaves the VideoCore's framebuffer alone.
    #[cfg(feature = "dev-bcm2835")]
    if let Some(s) = rsemu::host::display::bcm2835::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    None
}

/// Write `--screenshot`'s PNG, reporting whether the run should still count as
/// a success.
///
/// Returns true when nothing was asked for. A `--screenshot` that could not be
/// honoured is an error rather than a silence: the user asked for a file and
/// there has to be one, or a reason.
///
/// The screen arrives as an argument rather than being fetched from the host
/// table, because by now somebody else may be holding it — a VNC session is,
/// for as long as it runs. `check_outputs` has already refused the two cases
/// this cannot serve, so the arms below are what is left: an encoder that
/// failed, and a file that would not open.
fn write_screenshot(args: &RunArgs, scanout: Option<&dyn rsemu::host::display::Scanout>) -> bool {
    let Some(path) = args.screenshot.as_deref() else {
        return true;
    };
    #[cfg(not(feature = "display-png"))]
    {
        let _ = (path, scanout);
        eprintln!("rsemu: --screenshot needs a build with the `display-png` feature");
        false
    }
    #[cfg(feature = "display-png")]
    {
        use rsemu::host::display::{Surface, png};
        let Some(scanout) = scanout else {
            eprintln!("rsemu: --screenshot: this machine has no display");
            return false;
        };
        let mut surface = Surface::for_scanout(scanout);
        scanout.capture(&mut surface);
        let bytes = match png::encode(&surface) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("rsemu: --screenshot: {e}");
                return false;
            }
        };
        match std::fs::write(path, &bytes) {
            Ok(()) => {
                if !args.quiet {
                    println!(
                        "screenshot  {path} ({}x{}, {} bytes)",
                        surface.width(),
                        surface.height(),
                        bytes.len()
                    );
                }
                true
            }
            Err(e) => {
                eprintln!("rsemu: cannot write {path}: {e}");
                false
            }
        }
    }
}

/// The sound of the machine just built, if it has any this build can hear.
///
/// `machine` for the reason `take_scanout` takes it, and for three of the four
/// chips rather than one: a Game Boy's APU, a Master System's PSG and an
/// Amiga's Paula do not know their own sample rate, because it is their clock
/// domain's frequency divided by a constant and a device cannot reach the clock
/// forest from `&self`. The PSG's is not even the same between regions —
/// 44 744.32 Hz on an NTSC console and 44 336.19 on a PAL one — and neither is
/// an integer, nor is a PAL Amiga's 110 840.46875, which is exactly what
/// `StreamInfo`'s rational is for.
#[allow(unused_variables)]
fn take_audio(
    hosts: &HostObjects,
    machine: &Machine,
) -> Option<Box<dyn rsemu::host::audio::AudioSource>> {
    #[cfg(feature = "dev-nes")]
    if let Some(s) = rsemu::host::audio::nes::capture::take(hosts) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-gb")]
    if let Some(s) = rsemu::host::audio::gb::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-sms")]
    if let Some(s) = rsemu::host::audio::sms::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-snes")]
    if let Some(s) = rsemu::host::audio::snes::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    #[cfg(feature = "dev-amiga")]
    if let Some(s) = rsemu::host::audio::amiga::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    // The Macintosh's sound circuit needs the machine for the same reason: one
    // sample a scan line is `clk / 704`, and the clock forest is what knows
    // what that is in hertz.
    #[cfg(feature = "dev-mac")]
    if let Some(s) = rsemu::host::audio::mac::capture::take(hosts, machine) {
        return Some(Box::new(s));
    }
    None
}

/// How far a headless recording lets the machine run between drains.
///
/// Ten milliseconds of *virtual* time. The bound that matters is the shallowest
/// output ring in the tree: a Game Boy's is 8 192 frames at 32 768 Hz, which is
/// a quarter of a second, a Master System's is about a third, and an Amiga's is
/// 32 768 frames at 110 840 Hz, which is a third too. Ten milliseconds is
/// twenty-five times inside the tightest of those, so a slow host or an
/// unusually productive slice still cannot overflow one.
///
/// Nothing about this is a wall-clock cadence. It is how far the machine is
/// advanced per turn, and `Machine::run_for` is additive (`ROADMAP.md` §11.6):
/// the run reaches the same state cut into slices as taken whole, which
/// `tests/run_for_additive.rs` asserts and `tests/cli_record_audio.rs` asserts
/// again for this specific path by hashing a recorded run against an unrecorded
/// one.
const DRAIN_SLICE: GlobalTime = GlobalTime::from_nanos(10_000_000);

/// Open `--record-audio`'s stream, before the run rather than after it.
///
/// **Before**, because the two console sound chips cannot hold a whole run. The
/// NES's APU takes a `sample-buffer` property and the host sizes it for the
/// span; a `gb.apu` and an `sms.psg` have a fixed ring of a fraction of a second
/// and no property at all, so the only way to record more than that is to take
/// the samples as the run produces them. That is a change in how the machine is
/// *driven* and not in what it does — see [`DRAIN_SLICE`].
///
/// `None` when nothing was asked for, and also when this machine has no audio
/// device — `check_outputs` turns the second of those into a refusal, before
/// the run rather than after it.
///
/// Every loop gets one, not just the headless one: a console, a debugger and a
/// VNC session all advance the machine in slices no longer than
/// [`DRAIN_SLICE`], so all three can drain a ring that holds a quarter of a
/// second.
fn open_recording(
    args: &RunArgs,
    hosts: &HostObjects,
    machine: &Machine,
) -> Option<rsemu::host::audio::AudioStream> {
    use rsemu::host::audio::{AudioStream, SampleFormat};
    args.record_audio.as_ref()?;
    let source = take_audio(hosts, machine)?;
    let mut stream = AudioStream::new(source, args.audio_rate, SampleFormat::S16);
    // Nothing may be trimmed on the way to a file: the default queue limit is
    // two seconds and a recording is not that.
    stream.set_limit_frames(u64::MAX);
    Some(stream)
}

/// Run the machine for `span`, draining `audio` as it goes if anything is
/// listening, and stopping early if the host asks.
///
/// **Sliced whether or not anything is recording**, which it did not used to
/// be: the no-audio path was one `run_for` for the whole span, and a
/// `--for 8h` inside a single call has no boundary at which a `SIGINT` could
/// be noticed. `Machine::run_for` is additive (§11.6) — the same span taken in
/// pieces reaches the same state, which `tests/run_for_additive.rs` asserts and
/// `tests/cli_record_audio.rs` asserts again by hashing this very loop against
/// an unsliced run — so cutting it costs the run nothing and buys it an exit.
fn run_headless(
    machine: &mut Machine,
    span: GlobalTime,
    mut audio: Option<&mut rsemu::host::audio::AudioStream>,
    drains: &mut Drains,
) -> rsemu::Result<()> {
    let end = machine.now().saturating_add(span);
    while machine.now() < end {
        if interrupted(machine) {
            break;
        }
        let next = end.min(machine.now().saturating_add(DRAIN_SLICE));
        machine.run_until(next)?;
        if let Some(stream) = audio.as_mut() {
            stream.pull();
        }
        // The character ports, on the same cadence and for a sharper reason
        // than the sound: a ring that overflows loses samples, while a port
        // that fills stops the guest (`Drains`). This loop is also the one
        // `--capture` runs in, and it is **unpaced** — there is no sleep in it
        // — which is the whole difference between capturing a firmware's log
        // in the time it takes to simulate and capturing it in real time.
        drains.pump();
    }
    // Whatever the last slice left in the ring.
    if let Some(stream) = audio.as_mut() {
        stream.pull();
    }
    Ok(())
}

/// Write `--record-audio`'s WAV, reporting whether the run should still count
/// as a success.
///
/// Returns true when nothing was asked for. As with `--screenshot`, a
/// recording that could not be made is an error rather than a silence — and as
/// with `--screenshot`, the case that has nothing to record was refused before
/// the run by `check_outputs`.
fn write_recording(args: &RunArgs, stream: Option<&rsemu::host::audio::AudioStream>) -> bool {
    let Some(path) = args.record_audio.as_deref() else {
        return true;
    };
    use rsemu::host::audio::wav;

    let Some(stream) = stream else {
        eprintln!("rsemu: --record-audio: this machine has no audio device");
        return false;
    };

    let bytes = wav::encode(stream.info(), stream.buffer());
    match std::fs::write(path, &bytes) {
        Ok(()) => {
            let frames = stream.buffer().frames();
            if !args.quiet {
                let ms = frames.saturating_mul(1000) / u64::from(args.audio_rate.max(1));
                println!(
                    "audio       {path} ({} Hz, {frames} frames, {}.{:03} s, {} bytes)",
                    args.audio_rate,
                    ms / 1000,
                    ms % 1000,
                    bytes.len()
                );
            }
            let lost = stream.dropped();
            if lost > 0 {
                eprintln!(
                    "rsemu: --record-audio: {lost} samples were lost. The device's output ring \
                     filled before the host drained it, so the file is its *tail* — a ring keeps \
                     the newest. Record a shorter --for."
                );
            }
            true
        }
        Err(e) => {
            eprintln!("rsemu: cannot write {path}: {e}");
            false
        }
    }
}

/// `rsemu monitor <machine>`: `run` with the console in charge.
///
/// A subcommand as well as a flag, and for the same reason `debug` is one:
/// "run this board and let me steer it" is a thing people do often enough to
/// deserve a word rather than an option. The word is `monitor` because
/// `ROADMAP.md` §8 and `src/lib.rs` have both called it that all along — and
/// the *flag* is `--mon`, because `rsemu run --monitor <name>` was already
/// taken, by the built-in ROM images a 6502 board can boot (`rsmon`, `wozmon`).
/// Two meanings of one word on one command line is a bug waiting for somebody
/// to type it, so the run flag gets the shorter spelling and this gets the
/// longer one.
///
/// Not feature-gated: a build without `monitor` reaches `parse_run`, which says
/// which feature would have honoured it. "Unknown command" would be the wrong
/// sentence.
fn monitor_command(args: &[String]) -> ExitCode {
    let mut args = args.to_vec();
    if !args.iter().any(|a| a == "--mon") {
        args.push(String::from("--mon"));
    }
    run(&args)
}

/// Run a machine with the monitor console in charge of when it advances.
///
/// The machine starts stopped, at a prompt, exactly as `rsemu debug` starts it
/// stopped waiting for a debugger — for the same reason, too: a console that
/// had to race a free-running guest to look at it would be answering questions
/// about a machine that had already moved on.
///
/// # What drives the machine
///
/// Only `Monitor::advance`, and only through `Machine::run_until` in
/// ten-millisecond slices — the same call and the same slice `run_headless`
/// uses, and the same place `drains.pump()` goes. The scheduler still owns
/// time: nothing here sleeps, nothing reads the wall clock, and the machine
/// advances exactly as far as a command asked it to.
///
/// # Why stdin is read cooked
///
/// The console wants lines, not keystrokes, and `Terminal` exists to put stdin
/// in *raw* mode so a guest can have the keystrokes. Using it here would mean
/// re-implementing line editing to undo it. So the prompt reads `std::io::stdin`
/// as it comes, which also makes `printf 'devices\nquit\n' | rsemu monitor …` a
/// session — which is how `tests/cli_monitor.rs` drives one, with no TTY
/// anywhere.
/// Whether a shutdown signal has arrived, and nothing else.
///
/// [`interrupted`] without the machine, for the one place that cannot lend it:
/// the monitor's `step <n>` asks from inside a command that holds the machine.
#[cfg(feature = "monitor")]
fn signal_caught() -> bool {
    rsemu::host::signal::caught().is_some()
}

#[cfg(feature = "monitor")]
fn monitor_session(
    machine: &mut Machine,
    args: &RunArgs,
    hosts: &HostObjects,
    mut audio: Option<&mut rsemu::host::audio::AudioStream>,
    drains: &mut Drains,
) -> ExitCode {
    use std::io::{BufRead, Write};

    use rsemu::host::gdb::DebugTarget;
    use rsemu::host::monitor::{Env, Flow, Monitor};
    use rsemu::machine::Timeline;

    // Rewind is periodic snapshot plus replay (§4.5), so it needs a recorder on
    // the machine and a timeline holding the keyframes. Both are attached here
    // rather than on demand, because a timeline started at the moment somebody
    // typed `rewind` would have no history to reach back through.
    //
    // Only under deterministic threading: `Machine::set_recorder` refuses
    // anything else, and it is right to — a parallel or accelerated run cannot
    // be replayed, so a keyframe would restore to a machine that then diverged.
    // A session without one says so when `rewind` is typed.
    let mut timeline = match machine.recorder() {
        Some(recorder) => Some(Timeline::with_default_cadence(Arc::clone(recorder))),
        None if machine.threading_mode().is_deterministic() => {
            let recorder = Arc::new(Recorder::recording());
            match machine.set_recorder(Arc::clone(&recorder)) {
                Ok(()) => Some(Timeline::with_default_cadence(recorder)),
                Err(_) => None,
            }
        }
        None => None,
    };

    let mut monitor = Monitor::new();
    let mut target = rsemu::host::gdb::MachineTarget::new(machine, rsemu::host::gdb::arch::all());
    // The devices are told, exactly as a debugger tells them: a board's debug
    // unit turns this into the freeze lines that stop a watchdog resetting the
    // machine while somebody is reading it.
    target.set_debug_halted(true);
    let deadline = args
        .span_given
        .then(|| target.machine().now().saturating_add(args.span));
    // The pointer, for scripted input: the board's sinks behind a feed on a
    // channel of this session's own, registered on the recorder before the
    // first run so `pointer` is recorded like a VNC client's events.
    let input = timeline.as_ref().and_then(|t| {
        let recorder = Arc::clone(t.recorder());
        let feed = Arc::new(rsemu::host::input::Feed::new());
        for sink in input_sinks(hosts) {
            feed.attach(sink);
        }
        let channel = rsemu::host::input::channel("mon");
        recorder
            .register(channel.clone(), rsemu::host::input::sink(&feed))
            .ok()
            .map(|()| (recorder, channel))
    });
    let mut env = Env {
        hosts: Some(hosts),
        timeline: timeline.as_mut(),
        deadline,
        input,
        // Asked between the instructions of a `step <n>`. Only the flag: the
        // machine is borrowed by the command while it runs, and the loop below
        // makes the safe-point request once the command has handed it back.
        interrupted: Some(&signal_caught),
    };

    if !args.quiet {
        eprint!("{}", monitor.banner(&target));
        if let Some(end) = deadline {
            eprintln!(
                "  --for bounds this session at {} ns",
                end.as_nanos_nearest()
            );
        }
        eprintln!();
    }

    let stdin = std::io::stdin();
    let mut input = stdin.lock();
    let mut line = String::new();
    let mut status = ExitCode::SUCCESS;
    loop {
        if interrupted(target.machine()) {
            break;
        }
        if !args.quiet {
            print!("{}", monitor.prompt());
            let _ = std::io::stdout().flush();
        }
        line.clear();
        match input.read_line(&mut line) {
            // End of input is `quit`. A piped script that forgot to say so
            // still ends its session rather than hanging on a closed pipe.
            Ok(0) => break,
            Ok(_) => {}
            Err(e) => {
                eprintln!("rsemu: cannot read a command: {e}");
                status = ExitCode::FAILURE;
                break;
            }
        }
        let response = monitor.execute(&mut target, &mut env, &line);
        print!("{}", response.text);
        let _ = std::io::stdout().flush();
        match response.flow {
            Flow::Stay => {}
            Flow::Quit => break,
            Flow::Advance(span) => {
                let text = monitor.advance(&mut target, &mut env, span, |m| {
                    if interrupted(m) {
                        return false;
                    }
                    // Once a slice, as in every other loop and for the sharper
                    // of the two reasons: a character port nobody is draining
                    // fills at 64 KiB and then stalls the guest.
                    if let Some(stream) = audio.as_mut() {
                        stream.pull();
                    }
                    drains.pump();
                    true
                });
                print!("{text}");
                let _ = std::io::stdout().flush();
            }
        }
    }
    target.set_debug_halted(false);

    if !args.quiet {
        println!();
        summarise(target.machine());
    }
    status
}

/// `rsemu debug <machine>`: `run` with a debugger attached (`ROADMAP.md` §2).
///
/// The only difference from `run --gdb` is the default: `debug` with no
/// `--gdb` listens on `:1234`, which is the port every GDB user already has in
/// their fingers.
#[cfg(feature = "gdb")]
fn debug(args: &[String]) -> ExitCode {
    let mut args = args.to_vec();
    if !args.iter().any(|a| a == "--gdb") {
        args.push(String::from("--gdb"));
        args.push(String::from(":1234"));
    }
    run(&args)
}

/// Run a machine with the gdbstub in charge of when it advances.
///
/// The machine is held stopped until a debugger attaches, so `target remote`
/// lands on the reset vector rather than wherever a free-running guest had got
/// to. A console, if the machine opened one, is pumped between session turns —
/// so a guest can be typed at and stepped through at the same time.
#[cfg(feature = "gdb")]
fn debug_session(
    machine: &mut Machine,
    addr: &str,
    port: Option<&Arc<CharPort>>,
    args: &RunArgs,
    mut audio: Option<&mut rsemu::host::audio::AudioStream>,
    drains: &mut Drains,
) -> ExitCode {
    use rsemu::host::gdb::{ExitReason, GdbServer};

    let mut server = match GdbServer::bind(addr) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("rsemu: cannot listen on `{addr}`: {e}");
            return ExitCode::FAILURE;
        }
    };
    if !args.quiet {
        match server.local_addr() {
            Ok(bound) => eprintln!("  gdbstub listening on {bound} — the machine is stopped"),
            Err(_) => eprintln!("  gdbstub listening — the machine is stopped"),
        }
        eprintln!("  attach with: gdb -ex 'target remote {addr}'");
        eprintln!("  once attached, `monitor help` lists rsemu's own commands");
        // Which devices became GDB threads, and — the hour-saving part — which
        // of them upstream GDB has no architecture for. A target description
        // tells GDB what the registers *are*; it still needs a gdbarch to know
        // what the machine *is*, and for a 6502 it has none.
        //
        // What it does then is worth being exact about, because it was
        // overstated here until somebody measured it (GDB 16.3):
        // `target remote` **succeeds**. GDB warns "Architecture rejected
        // target-supplied description", falls back to *its own host*
        // architecture's register layout, and then reads the `g` packet
        // through that layout — so a 6502 session connects and reports
        // "Truncated register 1 in remote 'g' packet. The program has no
        // registers now." A session that looks connected and answers nonsense
        // is worse than one that refuses, which is why this is printed before
        // anybody attaches.
        let mut thread = 0u32;
        for entry in machine.devices() {
            // `for_cpu`, not `for_class`: one class can have two register
            // views — `cpu.x86`'s 32-bit and 64-bit ones — and the banner has
            // to name the same one the session will serve.
            let bits = entry
                .space_index()
                .and_then(|i| machine.spaces().get(i))
                .map(|entry| entry.space().bits());
            let Some(arch) = rsemu::host::gdb::arch::for_cpu(entry.class().name, bits) else {
                continue;
            };
            thread += 1;
            match arch.architecture {
                Some(name) => eprintln!(
                    "  thread {thread}: {} ({}), gdb architecture `{name}`",
                    entry.path(),
                    entry.class().name
                ),
                None => eprintln!(
                    "  thread {thread}: {} ({}) — upstream gdb has no architecture for\n    \
                     this core, so it rejects the target description, falls back to its\n    \
                     own host layout, and reads the registers wrong. The protocol is\n    \
                     served in full to any client that reads the description rather than\n    \
                     insisting on a gdbarch.",
                    entry.path(),
                    entry.class().name
                ),
            }
        }
        eprintln!();
    }

    let terminal = port.map(|_| Terminal::open());
    let status =
        match rsemu::host::gdb::serve(machine, rsemu::host::gdb::arch::all(), &mut server, |m| {
            // A debugger owns when the machine advances, but not whether the
            // process may be asked to stop: `SIGTERM` ends a session that no
            // client is driving just as it ends a free-running one.
            if interrupted(m) {
                return false;
            }
            // Once a turn, which under a client that has said `continue` is once
            // per free-running slice — ten milliseconds of virtual time, the same
            // bound `DRAIN_SLICE` is chosen for. A halted machine produces no
            // samples, so a session spent single-stepping simply drains nothing.
            if let Some(stream) = audio.as_mut() {
                stream.pull();
            }
            drains.pump();
            if let (Some(term), Some(port)) = (terminal.as_ref(), port) {
                term.pump(port);
                if term.interrupted() {
                    return false;
                }
            }
            true
        }) {
            Ok(ExitReason::Killed | ExitReason::Stopped) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("rsemu: {e}");
                ExitCode::FAILURE
            }
        };
    if let Some(term) = terminal {
        term.flush();
    }
    if !args.quiet {
        println!();
        summarise(machine);
    }
    status
}

/// Which character port this terminal should attach to, if any.
///
/// The machine has already been built, so every port its devices asked for is
/// open in `hosts` — the table that build used, and nobody else's. One is
/// unambiguous; several need `--console` to choose between them, because
/// guessing would put the keyboard on the wrong device.
///
/// `--capture` with no `--console` is a run with **no terminal**: the point of
/// a capture is that the machine is not paced to wall clock, and a terminal is
/// what paces it. Naming both is allowed and means exactly what it says — type
/// at one port, capture another — and the run is paced again, because a person
/// is watching it.
fn console_port(args: &RunArgs, hosts: &HostObjects) -> Result<Option<Console>, String> {
    let opened = |name: &str| {
        ports::get(hosts, name).ok().flatten().map(|port| Console {
            name: name.to_string(),
            port,
        })
    };
    // A port that was named is checked whether or not a terminal ends up on
    // it. `--headless --console nosuch` used to run to the end and exit 0,
    // because the name was only looked at on the path `--headless` skips —
    // and a script that drops `--headless` later inherits a typo nobody saw.
    let named = match &args.console {
        Some(name) => Some(opened(name).ok_or_else(|| {
            format!(
                "--console {name}: no character port named `{name}`; this machine opened {}",
                list(&ports::names(hosts))
            )
        })?),
        None => None,
    };
    if args.headless || (args.console.is_none() && !args.capture.is_empty()) {
        return Ok(None);
    }
    if named.is_some() {
        return Ok(named);
    }
    let names = ports::names(hosts);
    match names.len() {
        0 => Ok(None),
        1 => Ok(opened(&names[0])),
        _ => Err(format!(
            "this machine has {} character ports ({}); pick one with --console, or --headless",
            names.len(),
            list(&names)
        )),
    }
}

/// The character port a terminal was attached to, and the name it answers to.
///
/// The name is not decoration: it is half of the port's record/replay channel
/// (`chardev:console`), and a recorded session posts what the user typed on
/// that channel instead of pushing it into the port. Nothing outside the
/// machine file knows it — which is exactly why the seal has to do the wiring
/// and this loop only has to find the name afterwards.
struct Console {
    name: String,
    port: Arc<CharPort>,
}

/// Whether this run serves a remote frontend rather than attaching a terminal.
///
/// A build without `vnc` cannot, and says so at compile time rather than
/// carrying a flag it would never set.
fn serving_vnc(args: &RunArgs) -> bool {
    #[cfg(feature = "window")]
    if args.window {
        return true;
    }
    #[cfg(feature = "vnc")]
    {
        args.vnc.is_some()
    }
    #[cfg(not(feature = "vnc"))]
    {
        let _ = args;
        false
    }
}

/// What happens to every character port the machine opened.
///
/// # Why a run has to touch ports nobody asked about
///
/// A `CharPort` holds [`PORT_CAPACITY`](rsemu::host::chardev::PORT_CAPACITY)
/// bytes and then pushes back, and pushing back is not a formality: a
/// `uart.ns16550` whose port will not take a byte holds it in the transmit
/// register with `THRE` clear, which is what the real part does and which stops
/// a guest that waits for the bit. Every loop here used to drain the one port a
/// terminal was attached to and nothing else, so `--console debug` on a board
/// with three of them left COM1 filling — the guest stalling after 64 KiB of a
/// stream *nobody had asked to see*, at whatever point in the boot that fell.
///
/// So an unwatched port is **drained and discarded**, which is the honest model
/// as well as the safe one: a serial line with nothing plugged into it does not
/// stall the transmitter, the bytes go on the floor. Refusing to run would make
/// a three-port board unusable, and copying every port to stdout would
/// interleave two streams into one that neither describes. The bytes are
/// counted so a discarded stream is visible in the summary rather than silent —
/// the same argument `pc.debugcon`'s `dropped` counter is there for.
struct Drains {
    /// `--capture`'s ports, in the order they were named.
    captures: Vec<Capture>,
    /// Every other open port: drained, counted, thrown away.
    discards: Vec<Discard>,
    /// Scratch, so a pump that runs a hundred times a virtual second allocates
    /// nothing.
    buf: Vec<u8>,
    /// Whether a capture failed to write. The run still finishes — the machine
    /// is mid-flight and what it has produced is worth more than a prompt
    /// return — but it finishes non-zero, as `--screenshot` and
    /// `--record-audio` do.
    failed: bool,
}

/// One `--capture`: a port, somewhere to put what it says, and how much has
/// gone there.
struct Capture {
    name: String,
    port: Arc<CharPort>,
    /// Where the bytes are going, for the summary line. `None` is stdout.
    path: Option<String>,
    sink: Box<dyn std::io::Write>,
    bytes: u64,
}

/// One port nothing is listening to.
struct Discard {
    name: String,
    port: Arc<CharPort>,
    bytes: u64,
}

impl Drains {
    /// Resolve `--capture` against the ports this machine actually opened, and
    /// file every other one under "discard".
    ///
    /// `attached` is the port a terminal has, if a console session is about to
    /// start: it is neither captured nor discarded, because the terminal is
    /// already draining it.
    ///
    /// Errors here happen **before** the run: a mistyped port name or an
    /// unwritable path must not be discovered after a person has watched a
    /// firmware boot for ten minutes.
    fn open(args: &RunArgs, hosts: &HostObjects, attached: Option<&str>) -> Result<Drains, String> {
        let mut captures = Vec::new();
        for (name, path) in &args.capture {
            let Some(port) = ports::get(hosts, name).ok().flatten() else {
                return Err(format!(
                    "--capture {name}: no character port named `{name}`; this machine opened {}",
                    list(&ports::names(hosts))
                ));
            };
            let sink: Box<dyn std::io::Write> = match path {
                Some(path) => {
                    let file = std::fs::File::create(path)
                        .map_err(|e| format!("--capture {name}={path}: {e}"))?;
                    Box::new(std::io::BufWriter::new(file))
                }
                None => Box::new(std::io::stdout()),
            };
            captures.push(Capture {
                name: name.clone(),
                port,
                path: path.clone(),
                sink,
                bytes: 0,
            });
        }
        let watched =
            |name: &str| Some(name) == attached || args.capture.iter().any(|(had, _)| had == name);
        let mut discards = Vec::new();
        for name in ports::names(hosts) {
            if watched(&name) {
                continue;
            }
            if let Ok(Some(port)) = ports::get(hosts, &name) {
                discards.push(Discard {
                    name,
                    port,
                    bytes: 0,
                });
            }
        }
        let drains = Drains {
            captures,
            discards,
            buf: Vec::new(),
            failed: false,
        };
        if !args.quiet {
            drains.announce();
        }
        Ok(drains)
    }

    /// Say what is being watched and what is being thrown away, before the run
    /// rather than after it.
    fn announce(&self) {
        if self.captures.is_empty() {
            return;
        }
        for capture in &self.captures {
            match &capture.path {
                Some(path) => eprintln!("  capturing `{}` to {path}", capture.name),
                None => eprintln!("  capturing `{}` to stdout", capture.name),
            }
        }
        if self.discards.is_empty() {
            eprintln!();
        } else {
            let names: Vec<String> = self.discards.iter().map(|d| d.name.clone()).collect();
            eprintln!(
                "  {} drained and discarded, so nothing fills and stalls the guest\n",
                list(&names)
            );
        }
    }

    /// Move whatever the guest has written since the last visit.
    ///
    /// Called once a slice by every loop — ten milliseconds of virtual time,
    /// the bound [`DRAIN_SLICE`] is already chosen for — which is far inside
    /// the 64 KiB a port holds for any device in this tree.
    fn pump(&mut self) {
        for capture in &mut self.captures {
            self.buf.clear();
            capture.port.drain_into(&mut self.buf);
            if self.buf.is_empty() {
                continue;
            }
            capture.bytes += self.buf.len() as u64;
            // Flushed every slice that wrote something: a capture is watched
            // live -- `tail -f`, or a terminal beside a window -- and a buffer
            // that only empties at 8 KiB or at exit shows a kernel log as
            // nothing at all.
            let wrote = capture
                .sink
                .write_all(&self.buf)
                .and_then(|()| capture.sink.flush());
            if let Err(e) = wrote {
                // Once, not once a slice: a full disk would otherwise print a
                // line per ten milliseconds of guest time for the rest of the
                // run.
                if !self.failed {
                    eprintln!("rsemu: --capture {}: {e}", capture.name);
                }
                self.failed = true;
            }
        }
        for discard in &mut self.discards {
            self.buf.clear();
            discard.port.drain_into(&mut self.buf);
            discard.bytes += self.buf.len() as u64;
        }
    }

    /// The last pump, the flush, and the report — reporting whether the run
    /// should still count as a success.
    fn finish(&mut self, quiet: bool) -> bool {
        self.pump();
        for capture in &mut self.captures {
            if let Err(e) = capture.sink.flush() {
                eprintln!("rsemu: --capture {}: {e}", capture.name);
                self.failed = true;
            }
            if !quiet {
                let where_to = capture.path.as_deref().unwrap_or("stdout");
                println!(
                    "capture     {where_to} (`{}`, {} bytes)",
                    capture.name, capture.bytes
                );
            }
        }
        // Only when something was actually thrown away: a board whose other
        // ports stayed silent has nothing to report, and most do.
        if !quiet {
            for discard in &self.discards {
                if discard.bytes > 0 {
                    println!(
                        "discarded   {} bytes the guest wrote to `{}`, which nothing was \
                         listening to",
                        discard.bytes, discard.name
                    );
                }
            }
        }
        !self.failed
    }
}

/// What `--trace` asked for, resolved against this build.
///
/// The counterpart of [`Drains`] for counters instead of characters, and
/// resolved at the same moment and for the same reason: a channel this build
/// does not have, or a file that cannot be written, is a refusal *before* the
/// machine starts rather than a discovery ten minutes into a firmware boot.
#[derive(Debug, Default)]
struct Traces {
    /// One entry per destination — `None` is stdout — with the channels whose
    /// rows go into it. Channels sharing a destination share one table, because
    /// a table is named rows and rows do not collide.
    outputs: Vec<(Option<String>, Vec<rsemu::core::trace::Channel>)>,
    /// Every channel named, once each, in the order `Channel::ALL` lists them.
    channels: Vec<rsemu::core::trace::Channel>,
}

/// `--trace`'s tables, and the capture table they read the processors out of.
///
/// One parameter rather than two, because [`deliver`] already carries every
/// other output a run owes and a ninth argument is the point at which nobody
/// reads a signature any more.
#[derive(Debug, Clone, Copy)]
struct Traced<'a> {
    traces: &'a Traces,
    hosts: &'a rsemu::core::hosts::HostObjects,
}

impl Traces {
    /// Resolve `--trace` against the channels this build knows.
    ///
    /// # Why the refusals are here and not later
    ///
    /// All three of them describe something that cannot be made true by
    /// running: a channel nobody has heard of, a build with the counters
    /// compiled out, and an accelerated processor that keeps no translation
    /// statistics because it is not translating. `--screenshot` on a machine
    /// with no display took the same decision and for the same reason
    /// (`check_outputs`): a flag that cannot be honoured is refused, not
    /// ignored.
    fn open(args: &RunArgs) -> Result<Traces, String> {
        use rsemu::core::trace::Channel;

        let mut out = Traces::default();
        // A monitor session turns every channel on with no destination: its
        // `trace` command reads the counters where they stand, so the run needs
        // them *counting* from the first instant, and it needs nothing written
        // at the end. Enabling them here rather than at the prompt is what
        // makes the numbers cover the whole session instead of the part after
        // somebody asked. It costs the run what `--trace all` costs it and
        // changes nothing the guest does — `tests/cli_trace.rs` is the
        // standing proof of that, and `tests/cli_monitor.rs` checks the same
        // hash through this path.
        if args.mon && rsemu::host::trace::available() {
            out.channels = Channel::ALL.to_vec();
            if args.accel.is_some() {
                out.channels
                    .retain(|ch| !Self::NOT_UNDER_ACCEL.contains(ch));
            }
        }
        if args.trace.is_empty() {
            return Ok(out);
        }
        if !rsemu::host::trace::available() {
            return Err(String::from(
                "--trace: this build has no counters; rebuild with the `trace` feature",
            ));
        }
        for (what, path) in &args.trace {
            // `all` is a wildcard and means "every channel this run can
            // report", so a channel the run cannot answer is dropped from it
            // with a word on stderr. A channel somebody *named* is refused
            // instead, because that is a flag that cannot be honoured and
            // `--screenshot` on a machine with no display set the precedent.
            let wildcard = what == "all";
            let mut named: Vec<Channel> = if wildcard {
                Channel::ALL.to_vec()
            } else {
                let ch = Channel::from_name(what).ok_or_else(|| {
                    let known = Channel::ALL
                        .iter()
                        .map(|c| format!("`{}` ({})", c.name(), c.summary()))
                        .collect::<Vec<String>>()
                        .join(", ");
                    format!("--trace {what}: this build knows {known}, and `all`")
                })?;
                vec![ch]
            };
            if args.accel.is_some() && named.contains(&Channel::CPU) {
                if !wildcard {
                    return Err(String::from(
                        "--trace cpu with --accel: an accelerated processor runs on the host's \
                         own silicon and translates nothing, so it keeps none of these counters; \
                         trace `sched` or `clock`, or drop --accel",
                    ));
                }
                eprintln!(
                    "rsemu: --trace all with --accel: leaving out `cpu`, because an accelerated \
                     processor translates nothing and keeps none of those counters"
                );
                named.retain(|ch| *ch != Channel::CPU);
            }
            // The same refusal for the same reason: the host's silicon delivers
            // an accelerated guest's exceptions through the guest's own tables,
            // and no core of ours sees one go by. A count of zero would read as
            // "the guest took no interrupts", which is a lie rather than a gap.
            if args.accel.is_some() && named.contains(&Channel::EXC) {
                if !wildcard {
                    return Err(String::from(
                        "--trace exc with --accel: an accelerated guest's exceptions are \
                         delivered by the host's own silicon, so nothing here sees them to \
                         count; trace `sched` or `clock`, or drop --accel",
                    ));
                }
                eprintln!(
                    "rsemu: --trace all with --accel: leaving out `exc`, because an accelerated \
                     guest's exceptions are delivered by the host's silicon and never seen here"
                );
                named.retain(|ch| *ch != Channel::EXC);
            }
            for ch in &named {
                if !out.channels.contains(ch) {
                    out.channels.push(*ch);
                }
            }
            match out.outputs.iter_mut().find(|(to, _)| to == path) {
                Some((_, channels)) => channels.extend(named),
                None => out.outputs.push((path.clone(), named)),
            }
        }
        // Sorted so the enable order — and therefore nothing at all, since the
        // counters do not care — is stable, and so `# channels` in the header
        // reads the same whichever order the flags were typed in.
        out.channels.sort_unstable();
        Ok(out)
    }

    /// The channels an accelerated run cannot answer: `cpu` because nothing is
    /// translated, `exc` because nothing here sees an exception delivered.
    const NOT_UNDER_ACCEL: [rsemu::core::trace::Channel; 2] = [
        rsemu::core::trace::Channel::CPU,
        rsemu::core::trace::Channel::EXC,
    ];

    /// Whether the per-processor counters were asked for, which is the only
    /// channel that needs its constructors intercepted before the build.
    fn wants_cpu(&self) -> bool {
        self.channels.contains(&rsemu::core::trace::Channel::CPU)
    }

    /// Start counting.
    ///
    /// Called after the machine is built and before it runs, so that nothing a
    /// *construction* did — a reset, a ROM load — is counted as something the
    /// run did.
    fn start(&self) {
        rsemu::host::trace::enable(&self.channels);
    }

    /// Write every table, reporting whether the run should still count as a
    /// success.
    ///
    /// Returns true when nothing was asked for. As with `--screenshot`, a table
    /// that could not be written is an error rather than a silence.
    fn finish(
        &self,
        machine: &Machine,
        hosts: &rsemu::core::hosts::HostObjects,
        quiet: bool,
    ) -> bool {
        let mut ok = true;
        for (path, channels) in &self.outputs {
            let text = rsemu::host::trace::collect(machine, hosts, channels).render();
            match path {
                Some(path) => match std::fs::write(path, text.as_bytes()) {
                    Ok(()) => {
                        if !quiet {
                            println!("trace       {path} ({} bytes)", text.len());
                        }
                    }
                    Err(e) => {
                        eprintln!("rsemu: --trace {path}: {e}");
                        ok = false;
                    }
                },
                None => print!("{text}"),
            }
        }
        ok
    }
}

/// `a`, `b` and `c`, or "none".
fn list(names: &[String]) -> String {
    if names.is_empty() {
        return String::from("none");
    }
    names
        .iter()
        .map(|n| format!("`{n}`"))
        .collect::<Vec<String>>()
        .join(", ")
}

/// How much virtual time to advance between two visits to the terminal.
///
/// Ten milliseconds: short enough that a keystroke is picked up before the eye
/// notices, long enough that the scheduler is not the bottleneck.
const SLICE: GlobalTime = GlobalTime::from_nanos(10_000_000);

/// How many quiet slices after end-of-input before a piped session gives up.
///
/// Two virtual seconds: long enough for a paced 60-character-a-second display
/// to finish a screenful it was still emitting when the script ran out.
const IDLE_SLICES: u32 = 200;

/// Run the machine with the terminal attached, until the user stops it.
///
/// Virtual time is held to real time by sleeping off whatever the slice did not
/// use. Nothing below `host/` reads a clock (`CLAUDE.md`); this is `host/`'s
/// job, and it is why an Apple 1 here feels like an Apple 1 rather than
/// finishing a screenful of output before the terminal has drawn a line.
///
/// `audio` is drained once a slice, if `--record-audio` was given. That costs
/// nothing to arrange here because [`SLICE`] and [`DRAIN_SLICE`] are the same
/// ten milliseconds of virtual time — this loop was already cut finely enough
/// for the shallowest ring in the tree, it simply was not emptying it.
fn interact(
    machine: &mut Machine,
    console: &Console,
    args: &RunArgs,
    mut audio: Option<&mut rsemu::host::audio::AudioStream>,
    drains: &mut Drains,
) -> ExitCode {
    let port = &console.port;
    // How a keystroke reaches the guest, and the one place a console session
    // differs under a recording. With no recorder the terminal feeds the port
    // directly, as it always has. With one, the bytes are *posted* and the
    // machine delivers them at its next round boundary, so the instant they
    // arrive at is a point on the guest's timeline rather than an artefact of
    // when this loop happened to run — and in `--replay-input` the post is
    // discarded, so live typing cannot quietly turn a replay into a new run.
    let recorded = machine
        .recorder()
        .map(|recorder| (Arc::clone(recorder), ports::channel(&console.name)))
        .filter(|(recorder, channel)| recorder.knows(channel));
    let typed = |bytes: &[u8]| -> usize {
        match &recorded {
            Some((recorder, channel)) => match recorder.post(channel, bytes) {
                Ok(_) => bytes.len(),
                Err(e) => {
                    eprintln!("\r\nrsemu: {e}");
                    0
                }
            },
            None => port.feed(bytes),
        }
    };
    let term = Terminal::open();
    if !args.quiet {
        if term.is_raw() {
            eprintln!("  console attached — Ctrl-C to stop\n");
        } else {
            eprintln!(
                "  console attached, cooked mode — stdin could not be put in raw mode.\n  \
                 On a terminal that means input arrives a line at a time and is\n  \
                 echoed twice, once by the host and once by the guest.\n"
            );
        }
    }

    let deadline = args
        .span_given
        .then(|| machine.now().saturating_add(args.span));
    let started = Instant::now();
    let mut elapsed = GlobalTime::ZERO;
    let mut idle = 0u32;

    let status = loop {
        // Two mechanisms for one keystroke, and they cover disjoint cases: in
        // raw mode the kernel hands Ctrl-C to the guest as a byte and the
        // terminal eats it, and in cooked mode it is a `SIGINT` the terminal
        // never sees. `SIGTERM` and `SIGHUP` only ever arrive the second way.
        if term.interrupted() || interrupted(machine) {
            break ExitCode::SUCCESS;
        }
        if deadline.is_some_and(|d| machine.now() >= d) {
            break ExitCode::SUCCESS;
        }
        let mut moved = term.typed(typed) + term.printed(port);
        // Never past the deadline: `--for 25ms` taken in whole ten-millisecond
        // slices stopped at 30, and a screenshot or a state hash taken there is
        // from a later point on the guest's timeline than the one asked for —
        // and a different one from what `--headless` reaches with the same
        // flag, which clamps its last slice the same way (`run_headless`).
        let slice_end = machine.now().saturating_add(SLICE);
        let slice_end = deadline.map_or(slice_end, |d| d.min(slice_end));
        if let Err(e) = machine.run_until(slice_end) {
            eprintln!("\r\nrsemu: {e}");
            break ExitCode::FAILURE;
        }
        moved += term.typed(typed) + term.printed(port);
        if let Some(stream) = audio.as_mut() {
            stream.pull();
        }
        // Every port this terminal is *not* on. Without this, `--console debug`
        // on a three-port board left COM1 filling until the 16550 held `THRE`
        // clear and the guest stopped — a stall caused by watching the wrong
        // stream (`Drains`).
        drains.pump();

        // A script on stdin has an end; a person does not. Once the input is
        // exhausted *and* the machine has gone quiet, there is nobody left to
        // wait for, so `printf … | rsemu run apple1` finishes rather than
        // hanging on a machine that will never be typed at again.
        //
        // **Not when `--for` gave the run an end of its own.** The guess is for
        // a session with no deadline; applied on top of one it silently
        // shortens the run, and every output taken afterwards is from the wrong
        // point on the guest's timeline. `rsemu run amiga-a500 --for 12s
        // --screenshot x.png` with stdin not a terminal stopped at two virtual
        // seconds — before Kickstart 1.3 draws anything — and wrote a blank
        // grey screen, exit zero, no warning. A machine that has gone quiet is
        // not a machine that has finished: an Amiga waiting on its own timers
        // moves nothing through a serial port for the whole boot.
        // `tests/cli_span.rs`.
        if deadline.is_none() && term.at_eof() && moved == 0 {
            idle += 1;
            if idle >= IDLE_SLICES {
                break ExitCode::SUCCESS;
            }
        } else {
            idle = 0;
        }

        // Hold virtual time to real time. A slice that took longer than its
        // own span to simulate simply does not sleep, and the machine runs
        // slow rather than jumping.
        elapsed = elapsed.saturating_add(SLICE);
        let target = Duration::from_nanos(elapsed.as_nanos());
        if let Some(wait) = target.checked_sub(started.elapsed()) {
            std::thread::sleep(wait);
        }
    };

    // Restore the terminal before anything else is printed on it.
    term.flush();
    drop(term);
    if !args.quiet {
        println!();
        summarise(machine);
    }
    status
}

/// Serve the machine over VNC until the user stops it.
///
/// The frontend loop lives in `host::vnc::session`, not here: the binary's job
/// is to find the machine's screen, decide which input sinks it has, and hand
/// the loop a stop condition. Ctrl-C on the emulator's own terminal ends it.
///
/// **Which sinks a machine gets is decided by what it opened, not by a flag.**
/// A character port literally named `keyboard` is what `pc.kbc` opens, and a
/// pad port is what `nes.ports` opens; a machine with a serial console does not
/// get scan codes typed into it, because a serial console is not a keyboard.
/// The input sinks a live frontend feeds: whichever of a keyboard, pads and
/// pointers this board opened. Shared by `--vnc` and `--window`.
#[cfg(any(feature = "vnc", feature = "window", feature = "monitor"))]
fn input_sinks(hosts: &HostObjects) -> Vec<Arc<dyn rsemu::host::input::InputSink>> {
    let mut sinks: Vec<Arc<dyn rsemu::host::input::InputSink>> = Vec::new();

    // The keyboard, if this machine has one.
    if let Ok(Some(port)) = rsemu::host::chardev::ports::get(hosts, "keyboard") {
        sinks.push(Arc::new(rsemu::host::input::KeyboardSink::new(port)));
    }
    // The controllers, if it has those instead. Whichever console's they are:
    // all three families file their port under the same `pad` host kind, so the
    // loop this replaced — list the kind, ask for a NES-typed pad — got a Game
    // Boy's and a Master System's *names* and then failed the downcast in
    // silence, which is a screen with no buttons. `host::input::Pads` asks each
    // family for its own type.
    #[cfg(any(
        feature = "dev-nes",
        feature = "dev-gb",
        feature = "dev-sms",
        feature = "dev-snes"
    ))]
    if let Some(pad) = rsemu::host::input::PadSink::open(hosts, 0) {
        sinks.push(Arc::new(pad));
    }
    // The pointer, if it has one of those. Nothing in `machines/` does yet — a
    // USB controller and a display are not on the same board in this tree — so
    // this is the half of the path that lives in `host/`, wired where it will
    // be needed. `tests/vnc_pointer.rs` drives it with a mouse built by hand.
    #[cfg(feature = "dev-usb-hid")]
    if let Some(mouse) = rsemu::host::input::MouseSink::open(hosts) {
        sinks.push(Arc::new(mouse));
    }
    // An Amiga's keyboard and mouse. Their devices open named host objects of
    // their own, and these sinks deliver into them downstream of the session's
    // channel, so what a person does is recorded once, as keysyms and pointer
    // positions, and replays through the same translation.
    #[cfg(feature = "dev-amiga")]
    if let Some(keyboard) = rsemu::host::input::amiga::AmigaKeyboardSink::open(hosts) {
        sinks.push(Arc::new(keyboard));
    }
    #[cfg(feature = "dev-amiga")]
    if let Some(mouse) = rsemu::host::input::amiga::AmigaMouseSink::open(hosts) {
        sinks.push(Arc::new(mouse));
    }
    // And a Macintosh's mouse, the same way. There is no keyboard half: nothing
    // in this tree turns a keysym into one of the Guide's transition codes yet
    // (`docs/platforms/mac-plus.md`'s ledger).
    #[cfg(feature = "dev-mac")]
    if let Some(mouse) = rsemu::host::input::mac::MacMouseSink::open(hosts) {
        sinks.push(Arc::new(mouse));
    }
    // A touch screen: the pointer's left button is the finger.
    #[cfg(feature = "dev-bu21023")]
    if let Some(touch) = rsemu::host::input::touch::TouchSink::open(hosts) {
        sinks.push(Arc::new(touch));
    }
    // A capacitive touch panel's port, the same way: finger 0 follows the
    // pointer while its left button is held.
    #[cfg(feature = "dev-ft6x06")]
    if let Some(touch) = rsemu::host::input::touch::PanelSink::open(hosts) {
        sinks.push(Arc::new(touch));
    }
    #[cfg(feature = "dev-gt911")]
    if let Some(touch) = rsemu::host::input::touch::Gt911Sink::open(hosts) {
        sinks.push(Arc::new(touch));
    }
    #[cfg(feature = "dev-cst3xx")]
    if let Some(touch) = rsemu::host::input::touch::Cst3xxSink::open(hosts) {
        sinks.push(Arc::new(touch));
    }
    // The navi's buttons, on function keys.
    #[cfg(feature = "dev-navi")]
    if let Some(keys) = rsemu::host::input::navi::NaviKeySink::open(hosts) {
        sinks.push(Arc::new(keys));
    }
    // A board's own buttons — a keypad matrix, a HAT's joystick — by name.
    #[cfg(feature = "dev-keypad-matrix")]
    if let Some(keys) = rsemu::host::input::keypad::KeypadSink::open(hosts) {
        sinks.push(Arc::new(keys));
    }
    // The keys a board laid over an STM32 TSC's electrodes, by the same names.
    #[cfg(feature = "dev-stm32-tsc")]
    if let Some(keys) = rsemu::host::input::tsc::TscKeySink::open(hosts) {
        sinks.push(Arc::new(keys));
    }
    sinks
}

/// `--window`: the display in a native window, the same loop as `--vnc`.
#[cfg(feature = "window")]
fn window_session(
    machine: &mut Machine,
    args: &RunArgs,
    hosts: &HostObjects,
    scanout: Option<Box<dyn rsemu::host::display::Scanout>>,
    drains: &mut Drains,
) -> ExitCode {
    use rsemu::host::window::WindowSession;

    let Some(scanout) = scanout else {
        eprintln!("rsemu: --window: this machine has no display to show");
        return ExitCode::from(2);
    };
    let mut session = match WindowSession::open(machine.name(), scanout, args.scale) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("rsemu: --window: {e}");
            return ExitCode::from(2);
        }
    };
    for sink in input_sinks(hosts) {
        session = session.with_sink(sink);
    }
    if let Some(recorder) = machine.recorder().map(Arc::clone)
        && let Err(e) = session.attach(&recorder)
    {
        eprintln!("rsemu: {e}");
        return ExitCode::FAILURE;
    }
    if !args.quiet {
        eprintln!("  window open -- close it or Ctrl-C to stop\n");
    }
    let term = Terminal::open();
    let deadline = args
        .span_given
        .then(|| machine.now().saturating_add(args.span));
    let status = session.run(machine, |m| {
        drains.pump();
        !term.interrupted() && !interrupted(m) && !deadline.is_some_and(|d| m.now() >= d)
    });
    drop(term);
    if let Err(e) = status {
        eprintln!("rsemu: {e}");
        return ExitCode::FAILURE;
    }
    let logged = write_input_log(args, machine.recorder());
    let captured = drains.finish(args.quiet);
    if !args.quiet {
        summarise(machine);
    }
    let drew = write_screenshot(args, Some(session.scanout()));
    if drew && logged && captured {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

#[cfg(feature = "vnc")]
fn vnc_session(
    machine: &mut Machine,
    args: &RunArgs,
    hosts: &HostObjects,
    scanout: Option<Box<dyn rsemu::host::display::Scanout>>,
    audio: Option<rsemu::host::audio::AudioStream>,
    drains: &mut Drains,
) -> ExitCode {
    use rsemu::host::vnc::{VncServer, VncSession};

    let addr = args.vnc.as_deref().unwrap_or(":5900");
    let Some(scanout) = scanout else {
        eprintln!("rsemu: --vnc: this machine has no display to serve");
        return ExitCode::from(2);
    };
    let server = match VncServer::bind(addr) {
        Ok(s) => s.named(machine.name()),
        Err(e) => {
            eprintln!("rsemu: --vnc {addr}: {e}");
            return ExitCode::from(2);
        }
    };
    let where_it_landed = match server.local_addr() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("rsemu: --vnc: {e}");
            return ExitCode::FAILURE;
        }
    };

    let mut session = VncSession::new(server, scanout);
    for sink in input_sinks(hosts) {
        session = session.with_sink(sink);
    }

    // Recording and replaying are `core::record`'s, not this frontend's, and
    // the recorder is already attached: `run` opened it before the build so
    // that `machine::realize` could seal the host-object table onto it — which
    // is what gets this board's console and controllers into the log without
    // this function naming any of them. What is left here is the one channel
    // with *no* host object behind it, the frontend's own, which cannot be
    // registered any earlier because a session cannot exist before the machine
    // it draws. The recorder's channel list stays open until the first round
    // boundary for exactly this case.
    if let Some(recorder) = machine.recorder().map(Arc::clone)
        && let Err(e) = session.attach(&recorder)
    {
        eprintln!("rsemu: {e}");
        return ExitCode::FAILURE;
    }

    // Sound, if the user asked for it. **This is where the headless
    // "make the ring big enough for the whole run" argument stops applying**:
    // the session drains the device every slice, so the ring holds one frame's
    // worth rather than the whole run and a recording is no longer capped at
    // about eighteen seconds. The stream itself is opened by `open_recording`
    // like every other loop's, so all four of them lift the queue limit, warn
    // about dropped samples and print the same line.
    if let Some(stream) = audio {
        session = session.with_audio(stream);
    }

    if !args.quiet {
        eprintln!("  vnc://{where_it_landed} — Ctrl-C to stop\n");
    }

    let term = Terminal::open();
    let deadline = args
        .span_given
        .then(|| machine.now().saturating_add(args.span));
    let status = session.run(machine, |m| {
        // A VNC session's keyboard is a port too, and a board that also has a
        // serial console has one nobody here is reading (`Drains`).
        drains.pump();
        !term.interrupted() && !interrupted(m) && !deadline.is_some_and(|d| m.now() >= d)
    });
    drop(term);

    if let Err(e) = status {
        eprintln!("rsemu: {e}");
        return ExitCode::FAILURE;
    }
    let logged = write_input_log(args, machine.recorder());
    let captured = drains.finish(args.quiet);
    if !args.quiet {
        summarise(machine);
    }
    // The same two writers every other loop ends with. The session still holds
    // the screen it was handed, so the picture comes from there rather than
    // from the host table, which it emptied on the way in.
    let drew = write_screenshot(args, Some(session.scanout()));
    let played = write_recording(args, session.audio());
    if drew && played && logged && captured {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

/// A machine description by path, or by catalog name.
fn load_description(what: &str) -> Result<(String, String), String> {
    let path = Path::new(what);
    if path.is_file() {
        let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read {what}: {e}"))?;
        return Ok((what.to_string(), text));
    }
    if let Some(entry) = catalog::machine(what) {
        return Ok((entry.name.to_string(), entry.source.to_string()));
    }
    // A name that looks like a path deserves the filesystem's complaint rather
    // than "not in the catalog", which would send the reader the wrong way.
    if what.contains('/') || what.ends_with(".machine") {
        return Err(format!("no such machine file: {what}"));
    }
    Err(format!(
        "no machine named `{what}`; `rsemu machines` lists this build's catalog"
    ))
}

/// The monitor image to bind to an unfilled `rom` slot.
///
/// `--monitor` names one explicitly; without it each board gets its own
/// default, which is always rsemu's own (`ROADMAP.md` §1 — the machine has to
/// demonstrate itself with nothing whose licence anyone has to think about).
/// `Ok(None)` means this build has no image to offer, which is not an error:
/// the machine may not want a `rom` slot at all.
/// The image a machine's `firmware` slot falls back to, if it has one.
///
/// Unlike [`builtin_rom`] there is no monitor to choose between: this is one
/// board's own demonstration program.
fn builtin_firmware(machine: &str) -> Option<Vec<u8>> {
    let stem = machine
        .rsplit('/')
        .next()
        .unwrap_or(machine)
        .strip_suffix(".machine")
        .unwrap_or_else(|| machine.rsplit('/').next().unwrap_or(machine));
    match stem {
        #[cfg(feature = "machine-spi-panel")]
        "spi-panel" => Some(rsemu::dev::lcd::demo::PANEL_DEMO.to_vec()),
        _ => {
            let _ = stem;
            None
        }
    }
}

fn builtin_rom(monitor: Option<&str>, machine: &str) -> Result<Option<Vec<u8>>, String> {
    // The Woz Monitor is only ported to one of these boards, so `wozmon` is
    // answered from the module that has it rather than per machine.
    #[cfg(feature = "dev-wdc")]
    if monitor == Some("wozmon") {
        return Ok(Some(rsemu::dev::wdc::WOZMON_IMAGE.to_vec()));
    }
    if let Some(name) = monitor
        && name != "rsmon"
    {
        return Err(format!(
            "--monitor {name}: this build has `rsmon`{}",
            if cfg!(feature = "dev-wdc") {
                " and `wozmon`"
            } else {
                ""
            }
        ));
    }
    let stem = machine
        .rsplit('/')
        .next()
        .unwrap_or(machine)
        .strip_suffix(".machine")
        .unwrap_or_else(|| machine.rsplit('/').next().unwrap_or(machine));
    match stem {
        #[cfg(feature = "dev-wdc")]
        "beneater-6502" => Ok(Some(rsemu::dev::wdc::RSMON_IMAGE.to_vec())),
        #[cfg(feature = "dev-apple1")]
        "apple1" => Ok(Some(rsemu::dev::apple1::RSMON.to_vec())),
        _ => Ok(None),
    }
}

fn parse_run(args: &[String]) -> Result<RunArgs, String> {
    let mut out = RunArgs {
        machine: String::new(),
        media: Vec::new(),
        #[cfg(feature = "dev-blk")]
        drives: Vec::new(),
        screenshot: None,
        trace: Vec::new(),
        spin: None,
        // 44 100 rather than 48 000: it is what a `.wav` is expected to be, and
        // every player on earth opens one without resampling it again.
        record_audio: None,
        audio_rate: 44_100,
        monitor: None,
        mon: false,
        params: Vec::new(),
        // One second of virtual time: long enough to prove a machine runs,
        // short enough that a broken one does not hang a terminal. There is no
        // "until the user quits" yet — that needs the host window (phase 3).
        span: GlobalTime::from_nanos(1_000_000_000),
        span_given: false,
        console: None,
        headless: false,
        capture: Vec::new(),
        quiet: false,
        // Deterministic unless asked otherwise: reproducibility is the default
        // a person gets, and giving it up has to be a thing they typed.
        threading: (ThreadingMode::Deterministic, None),
        threading_given: false,
        accel: None,
        #[cfg(feature = "gdb")]
        gdb: None,
        #[cfg(feature = "vnc")]
        vnc: None,
        #[cfg(feature = "window")]
        window: false,
        #[cfg(feature = "window")]
        scale: 1,
        record_input: None,
        replay_input: None,
    };
    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        let mut value = |name: &str| -> Result<String, String> {
            i += 1;
            args.get(i)
                .cloned()
                .ok_or_else(|| format!("{name} needs a value"))
        };
        match arg {
            // One arm, because every one of these is `--<slot> <file>` and a
            // list is easier to extend than a match with a line each. They
            // exist at all because `--media bios=…` is correct and nobody
            // types it.
            flag if flag
                .strip_prefix("--")
                .is_some_and(|slot| MEDIA_FLAGS.contains(&slot)) =>
            {
                let slot = arg.trim_start_matches('-').to_string();
                let path = value(arg)?;
                out.media.push((slot, path));
            }
            "--media" => {
                let spec = value(arg)?;
                let (slot, path) = spec
                    .split_once('=')
                    .ok_or_else(|| format!("--media wants <name>=<file>, got `{spec}`"))?;
                out.media.push((slot.to_string(), path.to_string()));
            }
            #[cfg(feature = "dev-blk")]
            "--drive" => {
                let spec = value(arg)?;
                out.drives.push(Drive::parse(&spec)?);
            }
            #[cfg(not(feature = "dev-blk"))]
            "--drive" => {
                return Err(String::from(
                    "--drive needs a build with the `dev-blk` feature",
                ));
            }
            "-p" | "--param" => {
                let spec = value(arg)?;
                let (key, val) = spec
                    .split_once('=')
                    .ok_or_else(|| format!("-p wants <name>=<value>, got `{spec}`"))?;
                out.params.push((key.to_string(), val.to_string()));
            }
            "--for" => {
                let text = value(arg)?;
                let d = rsemu::core::props::parse_duration(&text)
                    .map_err(|e| format!("--for {text}: {e}"))?;
                // The timeline is in 2^-64-second units and durations are in
                // picoseconds; nanoseconds is the unit both agree on.
                out.span = GlobalTime::from_nanos(d.as_picos() / 1_000);
                out.span_given = true;
            }
            "--monitor" => out.monitor = Some(value(arg)?),
            "--mon" => out.mon = true,
            #[cfg(feature = "gdb")]
            "--gdb" => out.gdb = Some(value(arg)?),
            #[cfg(feature = "vnc")]
            "--vnc" => out.vnc = Some(value(arg)?),
            #[cfg(feature = "window")]
            "--window" => out.window = true,
            #[cfg(feature = "window")]
            "--scale" => {
                let v = value(arg)?;
                out.scale = match v.as_str() {
                    "1" => 1,
                    "2" => 2,
                    "4" => 4,
                    _ => return Err(format!("--scale wants 1, 2 or 4, got `{v}`")),
                };
            }
            #[cfg(not(feature = "vnc"))]
            "--vnc" => return Err(String::from("--vnc needs a build with the `vnc` feature")),
            #[cfg(not(feature = "window"))]
            "--window" | "--scale" => {
                return Err(format!("{arg} needs a build with the `window` feature"));
            }
            #[cfg(not(feature = "gdb"))]
            "--gdb" => return Err(String::from("--gdb needs a build with the `gdb` feature")),
            "--record-input" => out.record_input = Some(value(arg)?),
            "--replay-input" => out.replay_input = Some(value(arg)?),
            "--console" => out.console = Some(value(arg)?),
            "--headless" => out.headless = true,
            "--capture" => {
                let spec = value(arg)?;
                let (name, path) = match spec.split_once('=') {
                    Some((name, path)) => (name, Some(path.to_string())),
                    None => (spec.as_str(), None),
                };
                if name.is_empty() {
                    return Err(format!("--capture wants <port>[=<file>], got `{spec}`"));
                }
                if out.capture.iter().any(|(had, _)| had == name) {
                    return Err(format!("--capture {name}: named twice"));
                }
                // Two ports interleaved on one stream cannot be told apart
                // afterwards, and the fix is one character long.
                if path.is_none()
                    && let Some((other, _)) = out.capture.iter().find(|(_, to)| to.is_none())
                {
                    return Err(format!(
                        "--capture {name} and --capture {other} both go to stdout; give one of \
                         them a file"
                    ));
                }
                out.capture.push((name.to_string(), path));
            }
            "--trace" => {
                let spec = value(arg)?;
                let (what, path) = match spec.split_once('=') {
                    Some((what, path)) => (what, Some(path.to_string())),
                    None => (spec.as_str(), None),
                };
                if what.is_empty() {
                    return Err(format!("--trace wants <what>[=<file>], got `{spec}`"));
                }
                // Unlike `--capture`, two channels going to one destination is
                // not an error and not even unusual: they merge into one table,
                // because a table is named rows and rows do not collide. What
                // *is* refused is asking for the same channel twice, which can
                // only be a mistake — the second would silently win.
                if out.trace.iter().any(|(had, _)| had == what) {
                    return Err(format!("--trace {what}: named twice"));
                }
                out.trace.push((what.to_string(), path));
            }
            "--spin-detect" => out.spin = Some(rsemu::core::spin::DEFAULT_THRESHOLD),
            "--screenshot" => out.screenshot = Some(value(arg)?),
            "--record-audio" => out.record_audio = Some(value(arg)?),
            "--audio-rate" => {
                let text = value(arg)?;
                let hz: u32 = text
                    .parse()
                    .map_err(|_| format!("--audio-rate {text}: not a number of hertz"))?;
                if !(8_000..=384_000).contains(&hz) {
                    return Err(format!("--audio-rate {hz}: outside 8000..=384000 Hz"));
                }
                out.audio_rate = hz;
            }
            "--threading" => {
                let text = value(arg)?;
                out.threading = parse_threading(&text)?;
                out.threading_given = true;
            }
            "--accel" => {
                let text = value(arg)?;
                out.accel = Some(parse_accel(&text)?);
            }
            "-q" | "--quiet" => out.quiet = true,
            other if other.starts_with('-') => {
                return Err(format!("unknown option `{other}`"));
            }
            other => {
                if !out.machine.is_empty() {
                    return Err(format!("`{other}`: only one machine at a time"));
                }
                out.machine = other.to_string();
            }
        }
        i += 1;
    }
    if out.machine.is_empty() {
        return Err(String::from(
            "run needs a machine; `rsemu machines` lists this build's catalog",
        ));
    }
    // `--accel` decides the threading mode, because the two are one decision
    // rather than two. `ThreadingMode::Accel` is what makes virtual time come
    // off the host clock, and an accelerated board without it is the boot
    // failure `tests/kvm_q35_linux.rs` documents at length: a guest that runs
    // for a host millisecond between exits advances the board's clocks by
    // nothing, so every delay loop in a kernel takes no virtual time and every
    // frequency it calibrates comes out forty-four times too high.
    //
    // A `--threading` that was actually typed is therefore refused rather than
    // overruled: a person who asked for `parallel` and got `accel` would have
    // no way to tell.
    // Two listeners on one port is not a shared view of it: a `CharPort` hands
    // each byte to whoever asks first, so a terminal and a capture on the same
    // name would each get half the log.
    if let Some(console) = &out.console
        && out.capture.iter().any(|(name, _)| name == console)
    {
        return Err(format!(
            "--console {console} and --capture {console} are two listeners on one port, and a \
             port gives each byte to whichever asks first; capture a different port, or drop \
             --console"
        ));
    }
    // Three things that each own when the machine advances, and only one of
    // them can. Refused here rather than silently ranked, because a person who
    // asked for both would have no way to tell which one they got.
    if out.mon {
        if !cfg!(feature = "monitor") {
            return Err(String::from(
                "--mon needs a build with the `monitor` feature; this one has no monitor console",
            ));
        }
        #[cfg(feature = "gdb")]
        if out.gdb.is_some() {
            return Err(String::from(
                "--mon and --gdb both own when the machine advances; run one or the other",
            ));
        }
        #[cfg(feature = "vnc")]
        if out.vnc.is_some() {
            return Err(String::from(
                "--mon and --vnc both own when the machine advances; run one or the other",
            ));
        }
    }
    if out.accel.is_some() {
        if out.threading_given && out.threading.0 != ThreadingMode::Accel {
            return Err(format!(
                "--accel runs the machine in `accel` threading, where virtual time is read off \
                 the host clock; --threading {} cannot also apply",
                out.threading.0
            ));
        }
        out.threading = (ThreadingMode::Accel, out.threading.1);
    }
    Ok(out)
}

/// Which acceleration backend `--accel` named.
///
/// # Why this is a host flag and not `engine = "kvm"` in the machine file
///
/// `engine` became a board *parameter* this round so that every JIT the tree
/// had grown was reachable from the command line, and the obvious next step
/// looks like adding `"kvm"` to its list. It is the wrong place, for three
/// reasons that are all the same reason:
///
/// * **A machine file describes a machine, not a host.** `engine = "jit"` and
///   `engine = "interp"` are two implementations of the *same* processor —
///   same `variant`, same `CPUID`, same answers, bit for bit, which is what
///   `tests/x86_engines.rs` asserts. A vCPU is not: it answers `CPUID` from
///   the host's silicon (`accel::kvm::board_cpuid`), it cannot be replayed,
///   and its `Machine::state_hash` means nothing. Putting it in the file would
///   make the file's promise depend on who opened it.
/// * **It does not exist on most targets.** `accel` is `cfg`-gated to
///   Linux/x86-64. A board file naming `kvm` would be a board that does not
///   build on macOS, on wasm, or on an ARM host — and boards are the one part
///   of this tree that is meant to be portable text.
/// * **The backend is a host object.** An accelerated processor arrives
///   through `Bindings::replace` from an `AccelCpus` opened *before* the
///   machine exists (`accel::cpu`). `machine/` is `no_std` and cannot open
///   `/dev/kvm`; something on this side of the seam has to, and this flag is
///   that something.
///
/// So the board stays `q35-linux-smp` either way and the *run* is what is
/// accelerated — which is also what makes `rsemu run q35-linux-smp` and
/// `rsemu run q35-linux-smp --accel kvm` the same machine, one measured
/// against the other.
fn parse_accel(text: &str) -> Result<String, String> {
    match text {
        "kvm" => Ok(String::from("kvm")),
        other => Err(format!(
            "--accel {other}: this build knows `kvm` (Linux/x86-64, `--features accel-kvm`)"
        )),
    }
}

/// Open the backend `--accel` named, and put it in front of the board's
/// processors.
///
/// [`AccelCpus::install`](rsemu::accel::cpu::AccelCpus::install) replaces the
/// binding for `cpu.x86`, so the machine file is used verbatim — `engine =
/// "interp"` and all — and what changes is what is underneath it. The returned
/// handle is what keeps the VM and its vCPUs open: the host object holds its
/// processors weakly, so the machine's devices do not keep it alive
/// (`accel::cpu`).
///
/// No pool is asked for. Under `ThreadingMode::Accel` a scheduler round is
/// **one guest exit long**, and a round costs a couple of microseconds per
/// *dispatched* runnable against work that is a single `KVM_RUN` — so the
/// default (`SchedulerConfig::workers` of zero, every job run inline on the
/// driver thread) is what the boot in `tests/kvm_q35_linux_smp.rs` measured,
/// and handing this mode a thread per processor is a performance question
/// nobody has answered yet rather than a thing to do by analogy with
/// `--threading parallel`.
#[cfg(all(feature = "accel-kvm", target_os = "linux", target_arch = "x86_64"))]
fn open_accel(
    parsed: &RunArgs,
    options: &mut rsemu::machine::BuildOptions,
) -> Result<Option<Arc<rsemu::accel::cpu::AccelCpus>>, rsemu::Error> {
    if parsed.accel.is_none() {
        return Ok(None);
    }
    // `parse_accel` has already refused anything but `kvm`, and `parse_run`
    // has already put the machine in `ThreadingMode::Accel` — which
    // `AccelCpus::open` checks for itself, because a backend that trusted its
    // caller about reproducibility would be the wrong place to find out.
    let accel = rsemu::accel::cpu::AccelCpus::open(parsed.threading.0)?;
    accel.install(&mut options.bindings);
    Ok(Some(accel))
}

/// The same, in a build with no acceleration backend in it.
///
/// The flag is still parsed, so that `--accel kvm` on a build without the
/// feature — or on a host that is not Linux/x86-64 — says which build would
/// have it rather than `unknown option`.
#[cfg(not(all(feature = "accel-kvm", target_os = "linux", target_arch = "x86_64")))]
fn open_accel(
    parsed: &RunArgs,
    _options: &mut rsemu::machine::BuildOptions,
) -> Result<Option<()>, rsemu::Error> {
    match parsed.accel.as_deref() {
        None => Ok(None),
        Some(backend) => Err(rsemu::Error::Accel(format!(
            "--accel {backend}: this build has no acceleration backend; it needs \
             `--features accel-kvm` on Linux/x86-64"
        ))),
    }
}

/// `deterministic`, `parallel`, or `parallel:<workers>`.
///
/// `accel` is still absent here, and now for a smaller reason than before:
/// `--accel <backend>` is the flag that selects it, because the mode without a
/// backend under it would slave an *interpreted* board's clocks to the wall
/// and call it acceleration.
fn parse_threading(text: &str) -> Result<(ThreadingMode, Option<usize>), String> {
    let (name, workers) = match text.split_once(':') {
        Some((name, count)) => {
            let n: usize = count
                .parse()
                .map_err(|_| format!("--threading {text}: `{count}` is not a worker count"))?;
            (name, Some(n))
        }
        None => (text, None),
    };
    match name {
        "deterministic" => {
            if workers.is_some() {
                return Err(String::from(
                    "--threading deterministic takes no worker count: it is one thread by \
                     definition",
                ));
            }
            Ok((ThreadingMode::Deterministic, None))
        }
        "parallel" => Ok((ThreadingMode::Parallel, workers)),
        "accel" => Err(String::from(
            "--threading accel is not selected here: it is what `--accel <backend>` puts the \
             machine in, because the mode on its own would slave an interpreted board's clocks \
             to the wall and call it acceleration",
        )),
        other => Err(format!(
            "--threading {other}: expected `deterministic` or `parallel[:<workers>]`"
        )),
    }
}

/// What was assembled, before it starts running.
fn describe_machine(machine: &Machine) {
    println!("machine \"{}\"", machine.name());
    for space in machine.spaces() {
        println!("  space  {:<8} {} bits", space.name(), space.space().bits());
    }
    for device in machine.devices() {
        let clock = match device.domain() {
            Some(_) => "clocked",
            None => "",
        };
        println!(
            "  object {:<8} {:<16} {clock}",
            device.path(),
            device.class().name
        );
    }
    describe_media(machine);
}

/// The removable bays a built machine has, and what is in each.
///
/// Printed beside the object list because it answers the question the object
/// list raises and the `--media`/`--drive` flags cannot: *which* of these is a
/// drive, what is the name to put a disk in it, and did the file the command
/// line named actually land there. A board with nothing removable prints
/// nothing, which is most of the catalog.
///
/// `rsemu monitor <machine>` has the same list as `media`, and `insert` and
/// `eject` change it while the machine runs.
#[cfg(feature = "dev-medium")]
fn describe_media(machine: &Machine) {
    for device in rsemu::dev::medium::attached(machine) {
        let bays = device.port.bays();
        let one = bays.len() == 1;
        for bay in bays {
            let name = if one {
                device.path.clone()
            } else {
                format!("{}:{}", device.path, bay.name)
            };
            match bay.medium {
                None => println!("  media  {name:<8} empty            {}", bay.summary),
                Some(held) => println!(
                    "  media  {name:<8} {:<16} {}",
                    if held.write_protected {
                        "write protected"
                    } else {
                        "writable"
                    },
                    held.describe
                ),
            }
        }
    }
}

#[cfg(not(feature = "dev-medium"))]
fn describe_media(_machine: &Machine) {}

/// Where the machine got to.
fn summarise(machine: &Machine) {
    println!(
        "ran to {} ns of virtual time",
        machine.now().as_nanos_nearest()
    );
    // A space built with `log-unassigned = true` says which pages nothing
    // answered: the list a board's bring-up works from.
    for entry in machine.spaces() {
        let pages = entry.space().unassigned_pages();
        if pages.is_empty() {
            continue;
        }
        println!(
            "  unassigned in `{}`: {} page(s), {} access(es)",
            entry.name(),
            pages.len(),
            entry.space().unassigned_log().count
        );
        for (page, n) in pages {
            println!("    {page:#010x}  {n}");
        }
    }
    for device in machine.devices() {
        let Some(domain) = device.domain() else {
            continue;
        };
        if let Ok(ticks) = machine.clocks().ticks(domain) {
            println!("  {:<8} {ticks} ticks", device.path());
        }
    }
    if !machine.threading_mode().is_deterministic() {
        // Not an error, and not a number either: §4.2 says a parallel run is
        // non-deterministic, so printing a hash here would invite somebody to
        // paste it into a test. Say what happened instead.
        println!(
            "state hash: not reproducible under `{}` threading",
            machine.threading_mode()
        );
        return;
    }
    match machine.state_hash() {
        // The regression method of §0 in one number: run deterministically for
        // N virtual units and compare this.
        Ok(hash) => println!("state hash {hash:#018x}"),
        Err(e) => eprintln!("rsemu: cannot hash state: {e}"),
    }
}

/// Print an error the way §5 promises and exit non-zero.
fn fail(e: &rsemu::Error) -> ExitCode {
    eprintln!("rsemu: {e}");
    ExitCode::FAILURE
}
