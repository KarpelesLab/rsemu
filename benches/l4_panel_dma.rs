//! What a Coldcard-Mk3-like display loop costs the host: whole SSD1306
//! frames sent over a wired SPI by DMA (#87, #114, #124).
//!
//! The Mk3's firmware draws its 128×64 panel with one DMA1 channel 3 transfer
//! of 1024 bytes from SRAM into `SPI1_DR` (#114 has the register writes). This
//! bench does the same on the catalog `stm32l496` — the Mk3's part — with
//! the panel on SPI1, `CS̅` and `D/C̅` on GPIOA as the board has them, and the
//! frame redrawn back to back: the SPI is busy for the whole run, which is the
//! case a wired link pays for most. The firmware is a few hundred bytes
//! assembled here; it is not Coinkite's.
//!
//! # What it runs
//!
//! The firmware ([`IMAGE`]) puts the core on the PLL at 80 MHz, starts
//! SysTick at 1 kHz, sets SPI1 up as an eight-bit master at `PCLK/8` with
//! `TXDMAEN` (a byte every 0.8 µs, the Mk3's rate), fills a frame buffer at
//! `0x20001000`, and loops: `CS̅` low, DMA1 channel 3 armed as the Mk3 arms it
//! (`CSELR = 0x100`, `CNDTR3 = 1024`, `CCR3 = 0x9f`), a wait for the transfer,
//! a wait on `SR.BSY`, `CS̅` high, a count. The word at offset `0x78` picks
//! how it waits:
//!
//! | wait | word | how |
//! | --- | --- | --- |
//! | `poll` | 0 | a loop on `DMA1_ISR.TCIF3` |
//! | `wfi` | 1 | `WFI`, woken by the channel 3 interrupt (and SysTick) |
//!
//! Each wait runs with the core's `idle-skip` off (`spin`) and on (`skip`),
//! under three ways of delivering SPI1's frames:
//!
//! | link | what |
//! | --- | --- |
//! | `edges` | wired, one scheduler event per `SCK` edge (`Stm32Spi::deliver_per_edge`) |
//! | `frames` | wired, as the wiring allows: one event per frame |
//! | `trans` | `link = "transactional"`: one event per frame, the issue's reference point |
//!
//! On the transactional row the panel sits on SPI1's named bus, selected by
//! the peripheral rather than by GPIOA — that link has no wire a GPIO could
//! select it with (#124) — so it is a cost reference, not the Mk3's wiring;
//! the SPI and the DMA do the same work.
//!
//! # What it reports
//!
//! Host seconds per virtual second, median of the runs with the minimum and
//! maximum, and frames drawn per virtual second — which must not depend on
//! the link.
//!
//! ```text
//! cargo bench --bench l4_panel_dma
//! cargo bench --bench l4_panel_dma -- --runs 5 --millis 200 --only frames
//! cargo bench --bench l4_panel_dma -- --smoke
//! cargo bench --bench l4_panel_dma --features jit,jit-x86 -- --engine jit-host
//! ```
//!
//! `--engine` sets the board's `engine` parameter — `interp` (the default),
//! `jit` or `jit-host` (the last two need `cpu-arm-v7m-lift` and `jit`). The
//! `stm32l496`'s core sits behind the firewall's filter, so this is also the
//! bench for a translated core there.
//!
//! # The firmware
//!
//! Assembled with GNU `as` for `-mcpu=cortex-m4 -mthumb` and linked at
//! `0x08000000`. Register addresses and bits from ST RM0351 (RCC §6.4, GPIO
//! §8.5, DMA §11.6, SPI §42.6) and the ARMv7-M ARM (SysTick, NVIC). No
//! emulator source of any licence was consulted.
//!
//! ```text
//! vectors: .word 0x20040000, reset, spin × 13, systick, spin × 13, dma1ch3
//! mode:    .word 0                         ; offset 0x78
//! systick: [0x20000000] += 1
//! dma1ch3: DMA1_IFCR = CGIF3 ; [0x20000010] = 1
//! reset:   FLASH_ACR.LATENCY = 4
//!          RCC_PLLCFGR = 0x01002801 ; PLLON, wait PLLRDY ; SW = PLL, wait SWS
//!          AHB1ENR.DMA1EN, AHB2ENR.GPIOAEN, APB2ENR.SPI1EN
//!          GPIOA_MODER = 0xabfffd7f (PA3, PA4 out) ; BSRR = PA3 | PA4
//!          SysTick: RVR = 79999, CVR = 0, CSR = 7
//!          mode != 0: NVIC_ISER0 = 1 << 13 (DMA1_Channel3)
//!          256 words of pattern at 0x20001000
//!          SPI1_CR2 = 0x1702 (DS8, FRXTH, TXDMAEN) ; SPI1_CR1 = 0x354
//! loop:    BSRR = PA4 << 16 ; CCR3 = 0 ; [0x20000010] = 0
//!          CSELR = 0x100 ; CNDTR3 = 1024 ; CPAR3 = SPI1_DR ; CMAR3 = 0x20001000
//!          CCR3 = 0x9f
//!          mode != 0: until [0x20000010]: wfi
//!          mode == 0: until ISR.TCIF3
//!          until !SR.BSY ; BSRR = PA4 ; CCR3 = 0 ; IFCR = CGIF3
//!          [0x20000004] += 1 ; b loop
//! ```

use std::sync::Arc;
use std::time::Instant;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::stm32::spi::Stm32Spi;
use rsemu::machine::{Machine, catalog};

/// The firmware, as halfwords: what `as` makes of the listing above.
const IMAGE: &[u16] = &[
    0x0000, 0x2004, 0x009d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, //
    0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, //
    0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, //
    0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, 0x007f, 0x0800, //
    0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, //
    0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, //
    0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, 0x007d, 0x0800, //
    0x007d, 0x0800, 0x008b, 0x0800, 0x0000, 0x0000, 0xe7fe, 0xf04f, //
    0x5000, 0x6801, 0x3101, 0x6001, 0x4770, 0x4844, 0xf44f, 0x7180, //
    0x6001, 0xf04f, 0x5000, 0x2101, 0x6101, 0x4770, 0x4840, 0x6801, //
    0xf021, 0x0107, 0xf041, 0x0104, 0x6001, 0x483e, 0x493e, 0x60c1, //
    0x6801, 0xf041, 0x7180, 0x6001, 0x6801, 0xf011, 0x7f00, 0xd0fb, //
    0x6881, 0xf041, 0x0103, 0x6081, 0x6881, 0xf001, 0x010c, 0x290c, //
    0xd1fa, 0x6c81, 0xf041, 0x0101, 0x6481, 0x6cc1, 0xf041, 0x0101, //
    0x64c1, 0x6e01, 0xf441, 0x5180, 0x6601, 0xf04f, 0x4690, 0x492f, //
    0x6031, 0x2118, 0x61b1, 0x482e, 0x492e, 0x6041, 0x2100, 0x6081, //
    0x2107, 0x6001, 0x482c, 0xf8d0, 0x8000, 0xf1b8, 0x0f00, 0xd003, //
    0x482a, 0xf44f, 0x5100, 0x6001, 0x4829, 0x492a, 0x4a2a, 0xf44f, //
    0x7380, 0xf840, 0x1b04, 0x4411, 0x3b01, 0xd1fa, 0x4c27, 0xf241, //
    0x7102, 0x6061, 0xf44f, 0x7155, 0x6021, 0x4d25, 0xf04f, 0x5700, //
    0xf44f, 0x1180, 0x61b1, 0x2100, 0x6329, 0x6139, 0xf44f, 0x7180, //
    0xf8c5, 0x10a8, 0xf44f, 0x6180, 0x6369, 0x491e, 0x63a9, 0x4918, //
    0x63e9, 0x219f, 0x6329, 0xf1b8, 0x0f00, 0xd003, 0x6939, 0xb929, //
    0xbf30, 0xe7fb, 0x6829, 0xf411, 0x7f00, 0xd0fb, 0x68a1, 0xf011, //
    0x0f80, 0xd1fb, 0x2110, 0x61b1, 0x2100, 0x6329, 0xf44f, 0x7180, //
    0x6069, 0x6879, 0x3101, 0x6079, 0xe7d2, 0x0000, 0x0004, 0x4002, //
    0x2000, 0x4002, 0x1000, 0x4002, 0x2801, 0x0100, 0xfd7f, 0xabff, //
    0xe010, 0xe000, 0x387f, 0x0001, 0x0078, 0x0800, 0xe100, 0xe000, //
    0x1000, 0x2000, 0x5580, 0x0b30, 0x0304, 0x0102, 0x3000, 0x4001, //
    0x0000, 0x4002, 0x300c, 0x4001, //
];

/// Where the wait word sits in the image.
const MODE: usize = 0x78;

/// The firmware's counters: milliseconds, frames drawn.
const COUNTERS: u32 = 0x2000_0000;

/// The core's rate once the firmware has the PLL up.
const HCLK: u64 = 80_000_000;

/// Virtual time the firmware gets to set itself up in, in milliseconds.
const WARM_UP_MS: u64 = 5;

const BOARD: &str = "stm32l496";

/// How SPI1's frames reach the panel.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Link {
    Edges,
    Frames,
    Transactional,
}

impl Link {
    fn name(self) -> &'static str {
        match self {
            Link::Edges => "edges",
            Link::Frames => "frames",
            Link::Transactional => "trans",
        }
    }
}

const LINKS: [Link; 3] = [Link::Edges, Link::Frames, Link::Transactional];
const WAITS: [(&str, u32); 2] = [("poll", 0), ("wfi", 1)];

/// The catalog board with the core's idle skipping as `idle`, and the panel
/// wired as the Mk3 has it — or, transactionally, SPI1 alone.
fn source(link: Link, idle: bool) -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut text = entry.source.to_owned();
    let cpu = "    part          = \"cortex-m4f\"\n";
    assert!(text.contains(cpu), "the catalog board's core moved");
    text = text.replacen(cpu, &format!("    idle-skip     = {idle}\n{cpu}"), 1);
    let wired = "object spi1 \"stm32.spi\" { clock = pclk2, variant = \"f7\", link = \"wired\" }";
    assert!(text.contains(wired), "the catalog board's SPI1 moved");
    let end = text.rfind('}').expect("a machine block");
    if link == Link::Transactional {
        // The panel on SPI1's named bus, selected by the peripheral and not by
        // GPIOA: that link has no wire for a GPIO to select it with.
        text.insert_str(
            end,
            "  object oled \"solomon.ssd1306\" { interface = \"spi4\", bus = \"spi1\", cs = 0 }\n\
             \x20 wire gpioa.p3  -> oled.dc\n",
        );
        text = text.replacen(
            wired,
            "object spi1 \"stm32.spi\" { clock = pclk2, variant = \"f7\", link = \"transactional\", bus = \"spi1\" }",
            1,
        );
    } else {
        text.insert_str(
            end,
            "  object oled \"solomon.ssd1306\" { interface = \"spi4\" }\n\
             \x20 wire spi1.sck  -> oled.sck\n\
             \x20 wire spi1.mosi -> oled.mosi\n\
             \x20 wire gpioa.p4  -> oled.cs\n\
             \x20 wire gpioa.p3  -> oled.dc\n",
        );
    }
    text
}

fn image(mode: u32) -> Vec<u8> {
    let mut bytes: Vec<u8> = IMAGE.iter().flat_map(|h| h.to_le_bytes()).collect();
    bytes[MODE..MODE + 4].copy_from_slice(&mode.to_le_bytes());
    bytes
}

fn boot(link: Link, idle: bool, mode: u32, engine: &str) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .resolve
        .params
        .push((String::from("engine"), String::from(engine)));
    let per_edge = link == Link::Edges;
    options.bindings.replace("stm32.spi", move |props| {
        let spi = Arc::new(Stm32Spi::new(props)?);
        spi.deliver_per_edge(per_edge);
        Ok(spi)
    });
    options.realize.media.insert("firmware", image(mode));
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(BOARD, &source(link, idle), &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"))
}

fn word(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn counters(m: &Machine) -> [u64; 2] {
    [0, 4].map(|o| word(m, COUNTERS + o))
}

fn cpu_hz(m: &Machine) -> u64 {
    let domain = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    let f = m.clocks().domain_frequency(domain).expect("a frequency");
    f.num() / f.den()
}

struct Measured {
    /// Host seconds per virtual second.
    cost: Vec<f64>,
    /// Frames drawn per virtual second, in the last run.
    frames: u64,
}

fn measure(args: &Args, link: Link, idle: bool, mode: u32, label: &str) -> Measured {
    let (runs, ms) = if args.smoke {
        (1, 5)
    } else {
        (args.runs, args.millis)
    };
    let mut m = boot(link, idle, mode, &args.engine);
    m.run_for(GlobalTime::from_nanos(WARM_UP_MS * 1_000_000))
        .expect("it runs");
    let mut out = Measured {
        cost: Vec::new(),
        frames: 0,
    };
    for _ in 0..runs {
        let before = counters(&m);
        let started = Instant::now();
        m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
            .expect("it runs");
        let wall = started.elapsed().as_secs_f64();
        out.cost.push(wall * 1000.0 / ms as f64);
        let now = counters(&m);
        assert_eq!(cpu_hz(&m), HCLK, "{label}: the core's rate");
        assert!(
            (now[0] - before[0]).abs_diff(ms) <= 1,
            "{label}: {} SysTicks in {ms} ms",
            now[0] - before[0]
        );
        assert!(now[1] > before[1], "{label}: no frame was drawn");
        out.frames = (now[1] - before[1]) * 1000 / ms;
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
    let (runs, ms) = if args.smoke {
        (1, 5)
    } else {
        (args.runs, args.millis)
    };
    println!("rsemu STM32L496 SSD1306-by-DMA benchmark (issues #87, #124)");
    println!("  profile   {}", profile());
    println!("  engine    {}", args.engine);
    println!(
        "  {runs} run(s) of {ms} ms of virtual time per row, after {WARM_UP_MS} ms of warm-up, core at 80 MHz"
    );
    println!();
    println!(
        "  {:<18} {:>27}   {:>8}   {:>9}",
        "wait/idle/link", "host s / virtual s (min-max)", "x real", "frames/s"
    );
    let mut ran = 0;
    for &(wait, mode) in &WAITS {
        for idle in [false, true] {
            for link in LINKS {
                let label = format!(
                    "{wait}/{}/{}",
                    if idle { "skip" } else { "spin" },
                    link.name()
                );
                if args.only.as_deref().is_some_and(|o| !label.contains(o)) {
                    continue;
                }
                ran += 1;
                let got = measure(&args, link, idle, mode, &label);
                let (cost, lo, hi) = spread(&got.cost);
                println!(
                    "  {label:<18} {cost:>9.3} ({lo:>7.3} - {hi:>7.3})   {:>8.3}   {:>9}",
                    1.0 / cost,
                    got.frames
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
    engine: String,
}

impl Args {
    fn parse<I: Iterator<Item = String>>(mut args: I) -> Args {
        let mut out = Args {
            runs: 3,
            millis: 50,
            only: None,
            smoke: false,
            engine: String::from("interp"),
        };
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--runs" => out.runs = number(args.next(), "--runs").max(1) as usize,
                "--millis" => out.millis = number(args.next(), "--millis").max(1),
                "--only" => out.only = args.next(),
                "--smoke" => out.smoke = true,
                "--engine" => {
                    out.engine = args.next().unwrap_or_else(|| {
                        eprintln!("--engine takes `interp`, `jit` or `jit-host`");
                        std::process::exit(2);
                    });
                }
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
