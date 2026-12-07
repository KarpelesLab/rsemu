//! A DMA stream fed through DMAMUX1 and waiting on its request costs the
//! stm32h747 nothing: the controller takes no turn, and a lazily advanced
//! device on the crystal the M7 runs from keeps its live view of the core
//! (rsemu #203).
//!
//! On an H7 every stream's request comes through DMAMUX1. Before #203 a
//! stream fed that way was never served on demand, so one enabled stream —
//! waiting or not — made DMA1 a runnable every round on the HSE crystal
//! beside the M7, and on a crystal two runnables share nothing is caught up
//! past a round's start (`Scheduler::arm_live_cursors`). Every device that
//! asks "where am I?" after a catch-up — `atmel.at24c`, `maxim.ds28c36`,
//! `st.st25dv`, `st.sysboot` — then saw the round's first tick.
//!
//! The witness here is a probe of the test's own: a lazily advanced device
//! on the M7's own clock, with one input pin wired from `PD13`, which on
//! every edge catches itself up, records its own tick and asks whether the
//! round it is in shares its crystal with another runnable
//! (`LazyHandle::crowded`) — the round in which nothing is given a live
//! view. The firmware toggles the pin some 80 000 core cycles apart, long
//! enough for the toggling to span many rounds, and records `DWT_CYCCNT`
//! before each edge: the probe must see an uncrowded round at every edge,
//! and a tick that moves with the core's cycles.
//!
//! Sources: the clock tree is RM0399 §8.7 (`PLLCKSELR`, `PLL1DIVR`,
//! `PLLCFGR`, `D1CFGR`, `CFGR`), the DWT DDI 0403 C1.8, the DMA's stream
//! registers RM0399 §16.5, DMAMUX1's `CxCR` §18.6 and its request numbers
//! Table 121 (`spi1_rx_dma` = 37, `adc1_dma` = 9).

#![cfg(feature = "machine-stm32h747")]

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use rsemu::core::error::Result;
use rsemu::core::sched::{AccessKind, LazyHandle};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::core::wire::{Level, WireId, WireSink};
use rsemu::machine::realize::Instance;
use rsemu::machine::{Machine, catalog};

/// The DWT's register block: `CTRL` at +0, `CYCCNT` at +4 (DDI 0403 C1.8).
const DWT: u32 = 0xe000_1000;
/// `DEMCR` (DDI 0403 C1.6.5): `TRCENA` (24) is the DWT's master switch.
const DEMCR: u32 = 0xe000_edfc;
const RCC: u32 = 0x5802_4400;
const PWR: u32 = 0x5802_4800;
const FLASH_ACR: u32 = 0x5200_2000;
const DMA1: u32 = 0x4002_0000;
const DMAMUX1: u32 = 0x4002_0800;
/// SPI1's `RXDR` and ADC1's `DR`: where the waiting stream would read from.
const SPI1_RXDR: u32 = 0x4001_3030;
const ADC1_DR: u32 = 0x4002_2040;

/// `GPIOD`'s base (`D3_AHB1PERIPH_BASE + 0x0C00`).
const GPIOD: u32 = 0x5802_0c00;
/// Where the firmware records `CYCCNT` at each edge.
const RECORD: u32 = 0x2000_1000;
/// Where it leaves its "finished" marker.
const MARKER: u32 = 0x2000_0100;
const DONE_MARK: u32 = 0xa5;
/// How many edges, two per turn, and how many turns of the delay loop
/// between two.
const SAMPLES: u16 = 64;
const DELAY: u32 = 20_000;

const FLASH: u32 = 0x0800_0000;
const ENTRY: u32 = 0x400;
const STACK: u32 = 0x2002_0000;

/// The board: the stm32h747 with the probe on the M7's clock.
const BOARD: &str = r#"
include "stm32h747.machine"
machine "stm32h747-probe" extends "stm32h747" {
  object probe "test.probe" { clock = cpuclk }
  wire gpiod.p13 -> probe.in
}
"#;

// ---------------------------------------------------------------------------
// The probe
// ---------------------------------------------------------------------------

/// A lazily advanced device with one input, `in`, that records its own tick
/// after catching up at each edge.
#[derive(Debug)]
struct Probe {
    shared: Arc<ProbeShared>,
    pin: Arc<ProbePin>,
}

#[derive(Debug, Default)]
struct ProbeShared {
    ticks: AtomicU64,
    handle: Mutex<Option<LazyHandle>>,
    /// Per edge: the tick, and whether the round shared the crystal.
    edges: Mutex<Vec<(u64, bool)>>,
}

#[derive(Debug)]
struct ProbePin {
    shared: Arc<ProbeShared>,
}

impl WireSink for ProbePin {
    fn set_level(&self, _src: WireId, _line: u32, _level: Level) {
        let handle = self.shared.handle.lock().expect("not poisoned").clone();
        let crowded = handle.is_some_and(|handle| {
            let _ = handle.sync(AccessKind::Guest);
            handle.crowded()
        });
        let now = self.shared.ticks.load(Ordering::Relaxed);
        self.shared
            .edges
            .lock()
            .expect("not poisoned")
            .push((now, crowded));
    }
}

impl Probe {
    fn new() -> Probe {
        let shared = Arc::new(ProbeShared::default());
        let pin = Arc::new(ProbePin {
            shared: Arc::clone(&shared),
        });
        Probe { shared, pin }
    }
}

impl Device for Probe {
    fn class(&self) -> &'static DeviceClass {
        &PROBE_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {}

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        (port == "in").then(|| SinkPin {
            sink: Arc::clone(&self.pin) as Arc<dyn WireSink>,
            line: 0,
        })
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.ticks.fetch_max(tick, Ordering::Relaxed);
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.shared.handle.lock().expect("not poisoned") = Some(handle);
    }
}

impl Instance for Probe {}

static PROBE_CLASS: DeviceClass = DeviceClass {
    name: "test.probe",
    version: 1,
    summary: "a lazily advanced wire sink that records its own tick at each edge",
    properties: &[],
    construct: |_| -> Result<Box<dyn Device>> { Ok(Box::new(Probe::new())) },
};

// ---------------------------------------------------------------------------
// A very small Thumb-2 assembler (DDI 0403 A7.7), as the SWI tests keep it.
// ---------------------------------------------------------------------------

/// `MOVW Rd, #imm16` — T3, A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `MOVT Rd, #imm16` — T1, A7.7.79.
fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

/// `STR Rt, [Rn, #imm5*4]` — T1, A7.7.158.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]` — T1, A7.7.42.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

/// `MOVS Rd, #imm8` — T1, A7.7.76.
fn movs(d: u16, imm8: u16) -> u16 {
    0x2000 | (d << 8) | imm8
}

/// `ADDS Rdn, #imm8` — T2, A7.7.3.
fn adds_imm8(dn: u16, imm8: u16) -> u16 {
    0x3000 | (dn << 8) | imm8
}

/// `SUBS Rdn, #imm8` — T2, A7.7.174.
fn subs_imm8(dn: u16, imm8: u16) -> u16 {
    0x3800 | (dn << 8) | imm8
}

/// `ANDS Rdn, Rm` — T1, A7.7.9.
fn ands(dn: u16, m: u16) -> u16 {
    0x4000 | (m << 3) | dn
}

/// `CMP Rn, Rm` — T1, A7.7.28.
fn cmp_reg(n: u16, m: u16) -> u16 {
    0x4280 | (m << 3) | n
}

/// A conditional branch, `imm8` signed and doubled from `PC` = here + 4.
fn bcond(cond: u16, at: usize, target: usize) -> u16 {
    let delta = (target as isize - (at as isize + 2)) as i16;
    assert!((-128..128).contains(&delta), "branch out of range");
    0xd000 | (cond << 8) | (delta as u16 & 0xff)
}

const NE: u16 = 1;

struct Asm {
    code: Vec<u16>,
}

impl Asm {
    fn at(&self) -> usize {
        self.code.len()
    }

    fn push(&mut self, half: u16) {
        self.code.push(half);
    }

    fn li(&mut self, r: u16, value: u32) {
        self.code.extend(movw(r, value as u16));
        self.code.extend(movt(r, (value >> 16) as u16));
    }

    /// `*addr = value`, through `r5` and `r6`.
    fn poke(&mut self, addr: u32, value: u32) {
        self.li(5, addr);
        self.li(6, value);
        self.push(str_imm(6, 5, 0));
    }

    /// Spin until `*addr & mask == mask`, through `r4`-`r6`.
    fn wait_set(&mut self, addr: u32, mask: u32) {
        self.li(5, addr);
        self.li(4, mask);
        let top = self.at();
        self.push(ldr_imm(6, 5, 0));
        self.push(ands(6, 4));
        self.push(cmp_reg(6, 4));
        let at = self.at();
        self.push(bcond(NE, at, top));
    }
}

/// What DMA1 stream 0 is left waiting on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Waiting {
    /// No stream enabled.
    Nothing,
    /// `spi1_rx_dma` (37), with SPI1 off: a request whose driver announces
    /// its rises, so the stream is served on demand.
    Spi1Rx,
    /// `adc1_dma` (9), with the ADC off: a driver that does not, so the
    /// stream keeps the controller's turn.
    Adc1,
}

/// The firmware: PLL1 to 400 MHz from the HSE, DMA1 stream 0 left waiting
/// on `waiting`, then `PD13` toggled `SAMPLES` times, `CYCCNT` recorded
/// just before each edge.
fn firmware(waiting: Waiting) -> Vec<u8> {
    let mut a = Asm { code: Vec::new() };
    // The LDO as the supply (`HAL_PWREx_ConfigSupply`), and wait for it.
    a.poke(PWR + 0x0c, 0x02);
    a.wait_set(PWR + 0x04, 1 << 13);
    // HSE on.
    a.poke(RCC, 0x0000_c025 | (1 << 16));
    a.wait_set(RCC, 1 << 17);
    // PLL1 from the HSE: /5 = 5 MHz, x160 = 800 MHz VCO, P /2 = 400 MHz.
    a.poke(RCC + 0x28, 0x0202_0000 | (5 << 4) | 2);
    a.poke(RCC + 0x30, 159 | (1 << 9) | (3 << 16) | (1 << 24));
    a.poke(RCC + 0x2c, 0x01ff_0008);
    a.poke(RCC, 0x0000_c025 | (1 << 16) | (1 << 24));
    a.wait_set(RCC, 1 << 25);
    // HCLK = CPU clock / 2, APB3 / 2.
    a.poke(RCC + 0x18, 0x48);
    a.poke(FLASH_ACR, 0x24);
    // SYSCLK from PLL1, and wait for SWS to say so.
    a.poke(RCC + 0x10, 3);
    a.wait_set(RCC + 0x10, 3 << 3);
    let source = match waiting {
        Waiting::Nothing => None,
        Waiting::Spi1Rx => Some((37, SPI1_RXDR)),
        Waiting::Adc1 => Some((9, ADC1_DR)),
    };
    if let Some((line, from)) = source {
        // DMA1 on; DMAMUX1 channel 0 to the request; stream 0 from the
        // peripheral's data register into AXI SRAM, sixteen bytes, enabled.
        a.poke(RCC + 0xd8, 1);
        a.poke(DMAMUX1, line);
        a.poke(DMA1 + 0x18, from);
        a.poke(DMA1 + 0x1c, 0x2400_0000);
        a.poke(DMA1 + 0x14, 16);
        a.poke(DMA1 + 0x10, (1 << 10) | 1);
    }
    // GPIOD's clock (`RCC_AHB4ENR.GPIODEN`); `PD13` an output (MODER,
    // RM0399 §12.4.1: `01` in bits 27:26, every other pin left analog).
    a.poke(RCC + 0xe0, 1 << 3);
    a.poke(GPIOD, 0xf7ff_ffff);
    // The cycle counter.
    a.poke(DEMCR, 1 << 24);
    a.poke(DWT, 1);
    a.li(0, GPIOD);
    a.li(1, DWT);
    a.li(7, RECORD);
    // BSRR's set and reset bits for pin 13 (RM0399 §12.4.7).
    a.li(3, 1 << 13);
    a.li(6, 1 << 29);
    a.push(movs(2, SAMPLES / 2));
    let top = a.at();
    for level in [3, 6] {
        a.push(ldr_imm(5, 1, 4));
        a.push(str_imm(5, 7, 0));
        a.push(str_imm(level, 0, 0x18));
        a.push(adds_imm8(7, 4));
        a.li(4, DELAY);
        let spin = a.at();
        a.push(subs_imm8(4, 1));
        let at = a.at();
        a.push(bcond(NE, at, spin));
    }
    a.push(subs_imm8(2, 1));
    let at = a.at();
    a.push(bcond(NE, at, top));
    a.li(6, MARKER);
    a.push(movs(5, DONE_MARK as u16));
    a.push(str_imm(5, 6, 0));
    a.push(0xe7fe); // b .

    let mut image = vec![0u8; ENTRY as usize + a.code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&((FLASH + ENTRY) | 1).to_le_bytes());
    for (i, half) in a.code.iter().enumerate() {
        let at = ENTRY as usize + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

fn peek32(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .expect("a mapped word") as u32
}

/// One edge: `CYCCNT` just before it, and the probe's tick and crowding at
/// it.
type Edge = (u32, (u64, bool));

/// Run the firmware to its marker and return the machine and its
/// `(CYCCNT, probe tick)` pair at every edge.
fn run(waiting: Waiting) -> (Machine, Vec<Edge>) {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware(waiting));
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
    let built: Arc<Mutex<Option<Arc<ProbeShared>>>> = Arc::new(Mutex::new(None));
    let keep = Arc::clone(&built);
    options
        .bindings
        .bind("test.probe", move |_| {
            let probe = Probe::new();
            *keep.lock().expect("not poisoned") = Some(Arc::clone(&probe.shared));
            Ok(Arc::new(probe))
        })
        .expect("the probe is a new class");
    let mut registry = catalog::registry().expect("a registry");
    registry
        .add(&PROBE_CLASS)
        .expect("the probe is a new class");
    let mut machine =
        match rsemu::machine::build("stm32h747-probe.machine", BOARD, &registry, &options) {
            Ok(m) => m,
            Err(e) => panic!("the board does not realize: {e}"),
        };
    let mut elapsed = 0u64;
    while peek32(&machine, MARKER) != DONE_MARK && elapsed < 50_000_000 {
        machine
            .run_for(GlobalTime::from_nanos(100_000))
            .expect("it runs");
        elapsed += 100_000;
    }
    assert_eq!(
        peek32(&machine, MARKER),
        DONE_MARK,
        "{waiting:?}: the firmware never finished"
    );
    let probe = built
        .lock()
        .expect("not poisoned")
        .clone()
        .expect("the board built the probe");
    // The last `SAMPLES`: the pin's level is also delivered as the board
    // comes up and as `MODER` makes it an output.
    let edges = probe.edges.lock().expect("not poisoned").clone();
    assert!(
        edges.len() >= usize::from(SAMPLES),
        "{waiting:?}: every edge"
    );
    let edges = edges[edges.len() - usize::from(SAMPLES)..].to_vec();
    let pairs = (0..u32::from(SAMPLES))
        .map(|i| peek32(&machine, RECORD + i * 4))
        .zip(edges)
        .collect();
    (machine, pairs)
}

/// Whether DMA1 would sit out a round ([`Device::run_idle`]).
fn dma1_idle(m: &Machine) -> bool {
    m.device("dma1")
        .expect("the board has DMA1")
        .device()
        .run_idle()
}

/// Every edge reached the probe in a round that gave its crystal to the
/// core alone, and its tick is where the core stood: between two edges the
/// probe moved as many ticks as the core counted cycles, give or take one at
/// each end.
fn assert_probe_follows_the_core(waiting: Waiting, pairs: &[Edge]) {
    for (i, &(_, (_, crowded))) in pairs.iter().enumerate() {
        assert!(
            !crowded,
            "{waiting:?}: edge {i} reached the probe in a round another runnable shared"
        );
    }
    for (i, w) in pairs.windows(2).enumerate() {
        let cycles = u64::from(w[1].0.wrapping_sub(w[0].0));
        let ticks = w[1].1.0 - w[0].1.0;
        assert!(cycles > 1_000, "{waiting:?}: the delay loop barely ran");
        assert!(
            ticks.abs_diff(cycles) <= 2,
            "{waiting:?}: sample {i}: the probe moved {ticks} ticks over {cycles} core cycles; \
             {pairs:?}"
        );
    }
}

#[test]
fn the_probe_follows_the_core_with_no_stream_enabled() {
    let (machine, pairs) = run(Waiting::Nothing);
    assert!(dma1_idle(&machine));
    assert_probe_follows_the_core(Waiting::Nothing, &pairs);
}

/// rsemu #203: the stream is enabled and armed, and still costs no turn —
/// the probe on the core's crystal follows the core exactly as with no
/// stream at all.
#[test]
fn a_stream_waiting_through_the_dmamux_leaves_the_core_its_live_view() {
    let (machine, pairs) = run(Waiting::Spi1Rx);
    assert_eq!(
        peek32(&machine, DMA1 + 0x10) & 1,
        1,
        "the stream is still enabled"
    );
    assert_eq!(peek32(&machine, DMA1 + 0x14), 16, "and has moved nothing");
    assert_probe_follows_the_core(Waiting::Spi1Rx, &pairs);
    assert!(dma1_idle(&machine), "DMA1 takes no turn for it");
}

/// A request whose driver does not announce its rises keeps the turn it
/// always had: nothing else would serve it.
#[test]
fn a_stream_waiting_on_a_silent_request_keeps_its_turn() {
    let (machine, _) = run(Waiting::Adc1);
    assert_eq!(peek32(&machine, DMA1 + 0x10) & 1, 1);
    assert!(!dma1_idle(&machine), "DMA1 still takes its turn");
}
