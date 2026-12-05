//! What a Cortex-M4 firmware that polls its peripherals costs the host.
//!
//! GitHub issue #87 measured a wallet bootloader on `stm32l476` at about
//! ×0.05 of real time and named where the time went: every access the core
//! makes going through `st.firewall`'s filter, and status polls — RNG
//! `SR.DRDY`, SPI `SR.TXE`/`BSY`, USART `ISR.TC`/`RXNE` — that idle skipping
//! (`core::idle`) could not confirm. That firmware is proprietary; this one
//! is a few hundred bytes assembled here and does the same things on the
//! same board, so the numbers can be reproduced by anybody.
//!
//! # What it runs
//!
//! The catalog `stm32l476`, built as `rsemu run` builds it, with the
//! firewall placed two ways ([`Bus`]):
//!
//! | bus | where the core is |
//! | --- | --- |
//! | `mem` | on the memory map directly; the firewall's registers are mapped and it is enabled, but nothing filters |
//! | `fw` | behind `fw.bus`, as the part has it: every fetch, load and store is judged |
//!
//! and with the core's `idle-skip` off and on. The firmware ([`IMAGE`])
//! switches the core to 80 MHz on the PLL, enables the RNG, SPI1, UART4 and
//! the firewall (three small segments nothing here touches), starts SysTick
//! at 1 kHz, and loops; the word at offset `0x40` picks what each pass does:
//!
//! | workload | bit | what a pass does |
//! | --- | --- | --- |
//! | `rng` | 0 | eight words from the RNG, polling `SR.DRDY` for each |
//! | `spi` | 1 | sixteen bytes out of SPI1 at `PCLK/16`, polling `SR.TXE` for each, then `SR.BSY`, then draining `RXNE` |
//! | `uart` | 2 | a byte out of UART4, polling `ISR.TC`; then a wait for a reply (`ISR.RXNE`) that never comes, timed out on two SysTicks |
//! | `all` | 0–2 | all three |
//!
//! # What it reports
//!
//! **Host seconds per virtual second**, the issue's own measure, with the
//! real-time ratio beside it, and guest cycles per wall second. Median,
//! minimum and maximum over the runs.
//!
//! # Running it
//!
//! ```text
//! cargo bench --bench l4_status_polls
//! cargo bench --bench l4_status_polls -- --runs 5 --millis 200 --only fw
//! cargo bench --bench l4_status_polls -- --smoke
//! cargo bench --bench l4_status_polls -- --dump /tmp/poll.bin
//! cargo bench --bench l4_status_polls --features jit,jit-x86 -- --engine jit-host
//! ```
//!
//! `--engine` sets the board's `engine` parameter — `interp`, `jit` or
//! `jit-host` (the last two need `cpu-arm-v7m-lift` and `jit`). Behind the
//! firewall's filter every fetch is a device access, so the translated
//! engines admit no block there and the `fw` rows are the interpreter's
//! whichever is asked for (`cpu::arm::v7m::engine`).
//!
//! # Why it checks the guest
//!
//! Each run asserts the loop went round and, on the `uart` workloads, that
//! the reply timed out on SysTick — a firmware that faulted is a `b .`, which
//! is fast, and would read as a speed-up.
//!
//! # The firmware
//!
//! Assembled with GNU `as` for `-mcpu=cortex-m4 -mthumb` and linked at
//! `0x08000000`; `--dump` writes it out for `arm-none-eabi-objdump -D -b
//! binary -m arm -M force-thumb --adjust-vma=0x08000000`.
//!
//! ```text
//! vectors: .word 0x20018000, reset, spin × 13, systick
//! mode:    .word 7                       ; offset 0x40, the workload bits
//! spin:    b    spin
//! systick: ldr  r0, =0x20000000          ; the millisecond count
//!          ldr  r1, [r0] ; adds r1, #1 ; str r1, [r0] ; bx lr
//! reset:   FLASH_ACR.LATENCY = 4
//!          RCC_PLLCFGR = 0x01002801      ; MSI /1 ×40 /2 = 80 MHz, PLLREN
//!          RCC_CR.PLLON, wait PLLRDY; RCC_CFGR.SW = PLL, wait SWS
//!          AHB2ENR.RNGEN, APB1ENR1.UART4EN, APB2ENR.SPI1EN|FWEN|SYSCFGEN
//!          FW_CSSA = 0x70000, FW_CSL = 0x100, FW_NVDSSA = 0x71000,
//!          FW_NVDSL = 0x100, FW_VDSSA = 0x8000, FW_VDSL = 0x400
//!          SYSCFG_CFGR1.FWDIS = 0        ; the firewall is on
//!          SysTick: RVR = 79999, CVR = 0, CSR = 7
//!          RNG_CR = RNGEN; SPI1_CR2 = 0x1700; SPI1_CR1 = 0x035c
//!          UART4_CR1 = TE | RE | UE
//!          r4 = RNG, r5 = SPI1, r6 = UART4, r7 = 0x20000000, r8 = mode
//! loop:    tst r8, #1 ; beq spi
//!          movs r2, #8
//! rngw:    ldr r1, [r4, #4] ; tst r1, #1 ; beq rngw        ; SR.DRDY
//!          ldr r1, [r4, #8] ; ldr r3, [r7, #8] ; eors r3, r1 ; str r3, [r7, #8]
//!          subs r2, #1 ; bne rngw
//! spi:     tst r8, #2 ; beq uart
//!          movs r2, #16
//! spiw:    ldr r1, [r5, #8] ; tst r1, #2 ; beq spiw         ; SR.TXE
//!          strb r2, [r5, #12] ; subs r2, #1 ; bne spiw
//! spib:    ldr r1, [r5, #8] ; tst r1, #0x80 ; bne spib      ; SR.BSY
//! spid:    ldr r1, [r5, #8] ; tst r1, #1 ; beq uart         ; SR.RXNE
//!          ldrb r1, [r5, #12] ; b spid
//! uart:    tst r8, #4 ; beq next
//!          movs r1, #0x55 ; str r1, [r6, #0x28]             ; TDR
//! uatc:    ldr r1, [r6, #0x1c] ; tst r1, #0x40 ; beq uatc   ; ISR.TC
//!          ldr r2, [r7] ; adds r2, #2
//! uarx:    ldr r1, [r6, #0x1c] ; tst r1, #0x20 ; bne got    ; ISR.RXNE
//!          ldr r1, [r7] ; cmp r1, r2 ; bne uarx
//!          ldr r1, [r7, #12] ; adds r1, #1 ; str r1, [r7, #12] ; b next
//! got:     ldr r1, [r6, #0x24]
//! next:    ldr r1, [r7, #4] ; adds r1, #1 ; str r1, [r7, #4] ; b loop
//! ```

use std::time::Instant;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The firmware, as halfwords: what `as` makes of the listing above.
const IMAGE: &[u16] = &[
    0x8000, 0x2001, 0x0053, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, 0x0047, 0x0800, //
    0x0007, 0x0000, 0xe7fe, 0xf04f, 0x5000, 0x6801, 0x3101, 0x6001, //
    0x4770, 0x484a, 0x6801, 0xf021, 0x0107, 0xf041, 0x0104, 0x6001, //
    0x4847, 0x4948, 0x60c1, 0x6801, 0xf041, 0x7180, 0x6001, 0x6801, //
    0xf011, 0x7f00, 0xd0fb, 0x6881, 0xf041, 0x0103, 0x6081, 0x6881, //
    0xf001, 0x010c, 0x290c, 0xd1fa, 0x6cc1, 0xf441, 0x2180, 0x64c1, //
    0x6d81, 0xf441, 0x2100, 0x6581, 0x6e01, 0xf241, 0x0281, 0x4311, //
    0x6601, 0x4839, 0xf44f, 0x21e0, 0x6001, 0xf44f, 0x7180, 0x6041, //
    0xf44f, 0x21e2, 0x6081, 0x60c1, 0xf44f, 0x4100, 0x6101, 0xf44f, //
    0x6180, 0x6141, 0x4831, 0x6801, 0xf021, 0x0101, 0x6001, 0x4830, //
    0x4930, 0x6041, 0x2100, 0x6081, 0x2107, 0x6001, 0x4c2e, 0x2104, //
    0x6021, 0x4d2e, 0xf241, 0x7100, 0x6069, 0xf240, 0x315c, 0x6029, //
    0x4e2b, 0x210d, 0x6031, 0xf04f, 0x5700, 0x482a, 0xf8d0, 0x8000, //
    0xf018, 0x0f01, 0xd00a, 0x2208, 0x6861, 0xf011, 0x0f01, 0xd0fb, //
    0x68a1, 0x68bb, 0x404b, 0x60bb, 0x3a01, 0xd1f5, 0xf018, 0x0f02, //
    0xd011, 0x2210, 0x68a9, 0xf011, 0x0f02, 0xd0fb, 0x732a, 0x3a01, //
    0xd1f8, 0x68a9, 0xf011, 0x0f80, 0xd1fb, 0x68a9, 0xf011, 0x0f01, //
    0xd001, 0x7b29, 0xe7f9, 0xf018, 0x0f04, 0xd013, 0x2155, 0x62b1, //
    0x69f1, 0xf011, 0x0f40, 0xd0fb, 0x683a, 0x3202, 0x69f1, 0xf011, //
    0x0f20, 0xd106, 0x6839, 0x4291, 0xd1f8, 0x68f9, 0x3101, 0x60f9, //
    0xe000, 0x6a71, 0x6879, 0x3101, 0x6079, 0xe7c1, 0x2000, 0x4002, //
    0x1000, 0x4002, 0x2801, 0x0100, 0x1c00, 0x4001, 0x0004, 0x4001, //
    0xe010, 0xe000, 0x387f, 0x0001, 0x0800, 0x5006, 0x3000, 0x4001, //
    0x4c00, 0x4000, 0x0040, 0x0800,
];

/// Where the workload bits sit in the image.
const MODE: usize = 0x40;

/// The firmware's counters: milliseconds, passes, the RNG's running XOR,
/// UART timeouts.
const COUNTERS: u32 = 0x2000_0000;

/// `SYSCFG_CFGR1`, whose bit 0 is `FWDIS`.
const SYSCFG_CFGR1: u32 = 0x4001_0004;

/// The core's rate once the firmware has the PLL up.
const HCLK: u64 = 80_000_000;

/// Where the core sits.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Bus {
    /// On `mem`, beside a firewall that filters nothing.
    Mem,
    /// Behind `fw.bus`.
    Fw,
}

impl Bus {
    fn name(self) -> &'static str {
        match self {
            Bus::Mem => "mem",
            Bus::Fw => "fw",
        }
    }
}

const WORKLOADS: &[(&str, u32)] = &[("rng", 1), ("spi", 2), ("uart", 4), ("all", 7)];

/// The catalog `stm32l476` with a firewall placed on `bus`, and the core's
/// idle skipping as `idle`.
fn source(bus: Bus, idle: bool) -> String {
    let entry = catalog::machine("stm32l476").expect("this build ships the board");
    let mut text = entry.source.to_owned();
    let cpu = "    space         = mem\n    part          = \"cortex-m4f\"\n";
    assert!(text.contains(cpu), "the catalog board's core moved");
    let space = if bus == Bus::Fw { "cpubus" } else { "mem" };
    text = text.replacen(
        cpu,
        &format!(
            "    space         = {space}\n    idle-skip     = {idle}\n    part          = \"cortex-m4f\"\n"
        ),
        1,
    );
    let end = text.rfind('}').expect("a machine block");
    let mut extra = String::from(
        "  object fw \"st.firewall\" { space = mem }\n\
         \x20 map mem 0x40011c00 size 0x24 = fw\n\
         \x20 wire syscfg.fwdis -> fw.fwdis\n\
         \x20 wire rcc.apb2en7  -> fw.clken\n\
         \x20 wire fw.reset     -> rcc.fwrst\n",
    );
    if bus == Bus::Fw {
        extra.push_str("  space cpubus { width = 32 }\n  map cpubus 0 size 4G = fw.bus\n");
    }
    text.insert_str(end, &extra);
    text
}

fn image(mode: u32) -> Vec<u8> {
    let mut bytes: Vec<u8> = IMAGE.iter().flat_map(|h| h.to_le_bytes()).collect();
    bytes[MODE..MODE + 4].copy_from_slice(&mode.to_le_bytes());
    bytes
}

fn boot(bus: Bus, idle: bool, mode: u32, engine: &str) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .resolve
        .params
        .push((String::from("engine"), String::from(engine)));
    options.realize.media.insert("firmware", image(mode));
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build("stm32l476", &source(bus, idle), &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"))
}

fn word(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn counters(m: &Machine) -> [u64; 4] {
    [0, 4, 8, 12].map(|o| word(m, COUNTERS + o))
}

fn cpu_ticks(m: &Machine) -> u64 {
    let domain = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    m.clocks().ticks(domain).expect("the forest knows it")
}

fn cpu_hz(m: &Machine) -> u64 {
    let domain = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    let f = m.clocks().domain_frequency(domain).expect("a frequency");
    f.num() / f.den()
}

fn nanos(ns: u64) -> GlobalTime {
    GlobalTime::from_nanos(ns)
}

/// Virtual time the firmware gets to set itself up in, in milliseconds.
const WARM_UP_MS: u64 = 10;

/// What a run must have done: gone round, with the firewall on, and timed
/// its UART replies out on SysTick.
fn check(label: &str, m: &Machine, mode: u32, before: [u64; 4], ms: u64) {
    let now = counters(m);
    assert_eq!(cpu_hz(m), HCLK, "{label}: the core's rate");
    assert_eq!(word(m, SYSCFG_CFGR1) & 1, 0, "{label}: the firewall is off");
    let ticks = now[0] - before[0];
    assert!(
        ticks.abs_diff(ms) <= 1,
        "{label}: {ticks} SysTicks in {ms} ms"
    );
    assert!(now[1] > before[1], "{label}: the loop did not go round");
    if mode & 4 != 0 {
        assert!(now[3] > before[3], "{label}: no UART reply timed out");
    }
}

struct Measured {
    /// Host seconds per virtual second.
    cost: Vec<f64>,
    /// Guest cycles per wall second.
    rate: Vec<f64>,
    /// Passes of the loop per virtual second.
    passes: u64,
}

fn measure(args: &Args, bus: Bus, idle: bool, mode: u32, label: &str) -> Measured {
    let (runs, ms) = if args.smoke {
        (1, 5)
    } else {
        (args.runs, args.millis)
    };
    let mut m = boot(bus, idle, mode, &args.engine);
    m.run_for(nanos(WARM_UP_MS * 1_000_000)).expect("it runs");
    let mut out = Measured {
        cost: Vec::new(),
        rate: Vec::new(),
        passes: 0,
    };
    for _ in 0..runs {
        let before = counters(&m);
        let ticks = cpu_ticks(&m);
        let started = Instant::now();
        m.run_for(nanos(ms * 1_000_000)).expect("it runs");
        let wall = started.elapsed().as_secs_f64();
        out.cost.push(wall * 1000.0 / ms as f64);
        out.rate.push((cpu_ticks(&m) - ticks) as f64 / wall);
        check(label, &m, mode, before, ms);
        out.passes = (counters(&m)[1] - before[1]) * 1000 / ms;
    }
    out
}

/// `(median, min, max)`.
fn spread(samples: &[f64]) -> (f64, f64, f64) {
    let mut s = samples.to_vec();
    s.sort_by(f64::total_cmp);
    (s[s.len() / 2], s[0], s[s.len() - 1])
}

fn main() {
    let args = Args::parse(std::env::args().skip(1));
    if let Some(path) = &args.dump {
        std::fs::write(path, image(7)).expect("the image is written");
        println!("wrote {path}");
        return;
    }
    let (runs, ms) = if args.smoke {
        (1, 5)
    } else {
        (args.runs, args.millis)
    };
    println!("rsemu STM32L476 status-poll benchmark (issue #87)");
    println!("  profile   {}", profile());
    println!("  engine    {}", args.engine);
    println!(
        "  {runs} run(s) of {ms} ms of virtual time per row, after {WARM_UP_MS} ms of warm-up, core at 80 MHz"
    );
    println!();
    println!(
        "  {:<14} {:>27}   {:>8}   {:>23}   {:>9}",
        "bus/idle/load", "host s / virtual s (min-max)", "x real", "M cycles / wall s", "passes/s"
    );
    let mut ran = 0;
    for bus in [Bus::Mem, Bus::Fw] {
        for idle in [false, true] {
            for &(name, mode) in WORKLOADS {
                let label = format!(
                    "{}/{}/{name}",
                    bus.name(),
                    if idle { "skip" } else { "spin" }
                );
                if args.only.as_deref().is_some_and(|o| !label.contains(o)) {
                    continue;
                }
                ran += 1;
                let got = measure(&args, bus, idle, mode, &label);
                let (cost, lo, hi) = spread(&got.cost);
                let (rate, _, _) = spread(&got.rate);
                println!(
                    "  {label:<14} {cost:>9.3} ({lo:>7.3} - {hi:>7.3})   {:>8.3}   {:>23.2}   {:>9}",
                    1.0 / cost,
                    rate / 1e6,
                    got.passes
                );
            }
        }
    }
    if ran == 0 {
        println!("`--only {}` matched no row", args.only.unwrap_or_default());
        std::process::exit(1);
    }
}

fn profile() -> &'static str {
    if cfg!(debug_assertions) {
        "DEBUG — every number below is meaningless; use `cargo bench`"
    } else {
        "optimised (debug assertions off)"
    }
}

struct Args {
    runs: usize,
    millis: u64,
    only: Option<String>,
    smoke: bool,
    dump: Option<String>,
    engine: String,
}

impl Args {
    fn parse<I: Iterator<Item = String>>(mut args: I) -> Args {
        let mut out = Args {
            runs: 3,
            millis: 100,
            only: None,
            smoke: false,
            dump: None,
            engine: String::from("interp"),
        };
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--runs" => out.runs = number(args.next(), "--runs").max(1) as usize,
                "--millis" => out.millis = number(args.next(), "--millis").max(1),
                "--only" => out.only = args.next(),
                "--dump" => out.dump = args.next(),
                "--engine" => {
                    out.engine = args.next().unwrap_or_else(|| {
                        eprintln!("--engine takes `interp`, `jit` or `jit-host`");
                        std::process::exit(2);
                    });
                }
                "--smoke" => out.smoke = true,
                // `cargo bench` passes this to every bench target.
                "--bench" => {}
                other => {
                    eprintln!("unknown argument `{other}`");
                    std::process::exit(2);
                }
            }
        }
        out
    }
}

fn number(value: Option<String>, flag: &str) -> u64 {
    value.and_then(|v| v.parse().ok()).unwrap_or_else(|| {
        eprintln!("{flag} takes a number");
        std::process::exit(2);
    })
}
