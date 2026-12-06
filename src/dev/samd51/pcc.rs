//! The SAM D5x parallel capture controller (`samd51.pcc`; DS60001507N §52).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `MR`: `PCEN` (0), `DSIZE` (5:4), `SCALE` (8), `ALWYS` (9), `HALFS` (10), `FRSTS` (11), `ISIZE` (18:16), `CID` (31:30) |
//! | `0x04`, `0x08`, `0x0c` | `IER`, `IDR`, `IMR`: `DRDY` (0), `OVRE` (1) |
//! | `0x10` | `ISR`: `DRDY`, `OVRE` — a read clears `OVRE` |
//! | `0x14` | `RHR`: the captured data — a read clears `DRDY` |
//! | `0xe0`, `0xe4` | `WPMR` (`WPEN`, `WPKEY` `"PCC"`), `WPSR` (`WPVS`, `WPVSRC`; a read clears `WPVS`) |
//!
//! # Capture (§52.6.1)
//!
//! With `PCEN` set the PCC samples `DATA` at each rising edge of the sensor
//! clock: only while `DEN1` and `DEN2` are both high, unless `ALWYS`; with
//! `HALFS`, only every other qualifying datum, the even ones or the odd
//! (`FRSTS`). Each datum is `ISIZE`'s 8, 10, 12 or 14 bits, shifted up to 16
//! with `SCALE` (`0x123` at 10 bits reads `0x48C0`, Figure 52-5). `DSIZE`
//! data are packed into `RHR`, the first in the low bits — bytes for 8-bit
//! data, half-words otherwise — and the full word sets `DRDY`; one that
//! arrives while `DRDY` is still set overwrites `RHR` and sets `OVRE`. `CID`
//! re-initialises the packing and the half-sampling parity on a falling
//! edge of the enables it selects. Disabling clears both flags.
//!
//! Two ways to feed it, either or both:
//!
//! * **Pins.** The inputs `clk`, `d0`…`d13`, `den1` and `den2`, which a board
//!   wires from the PORT's function-K selections (`PCC/CLK`, `PCC/DATA[n]`,
//!   `PCC/DENn`); a datum is taken on each rising edge of `clk`.
//! * **A host link.** With `link = "<name>"` the block opens a [`PccLink`]
//!   under that name ([`LINK`]), a queue a host fills with
//!   [`PccLink::push`]. While `PCEN` is set the block takes one queued datum
//!   per tick of its `clock` — the sensor's pixel clock, as the board gives
//!   it — and while the queue is empty it looks again every 1024 ticks.
//!
//! `dma-rx` (`PCC_DMAC_ID_RX`, 80) is `DRDY`, so a DMAC channel reading `RHR`
//! drains it; the interrupt (NVIC 129) is `IMR & ISR`. `MR` is refused, with
//! `WPSR.WPVS` and the register's offset, while `WPMR.WPEN` is set
//! (§52.5.8); the PAC does not guard this block's registers, which carry no
//! "PAC Write-Protection" property.
//!
//! # Determinism
//!
//! What a host queues on the link is input the guest sees, so it is held to
//! the same two rules every such input is (`ROADMAP.md` §4.5):
//!
//! * **It crosses the record/replay seam.** [`LINK`] is a door: a recorder
//!   registers [`channel`] for the link's name, and a recorded payload —
//!   [`RECORD_BYTES`] per datum, [`record`] encodes one — is queued through
//!   [`sink`] at the instant it was recorded. A sealed host table wires the
//!   sink by itself.
//! * **What is queued is machine state.** The queue is part of this
//!   block's snapshot, so a snapshot taken with data waiting restores with
//!   the same data waiting, and the run that follows is the same run.
//!
//! The resynchronisation latency of a few CPU clocks is not modelled.
//!
//! Sources: the DS chapter above; offsets from the SAMD51 DFP's
//! `component/pcc.h`, the DMA trigger and interrupt numbers from
//! `instance/pcc.h` and `samd51j20a.h`, the pins from `pio/samd51j20a.h`
//! (Apache-2.0, © Microchip Technology Inc.). No emulator source of any
//! licence was consulted.

use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::Arc;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::hosts::{HostKind, HostObjects};
use crate::core::props::{Props, ValueKind};
use crate::core::record::{Channel, FnSink, InputSink};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.pcc";
const STATE_VERSION: u32 = 2;

/// The host-object kind a [`PccLink`] is filed under. A door: what a host
/// pushes is input the guest sees, and a recorded payload is delivered
/// through [`sink`].
pub const LINK: HostKind = HostKind::door("samd51.pcc", make_sink);

/// How many bytes one recorded datum is: `DATA` as a little-endian `u16`,
/// then `DEN1` in bit 0 and `DEN2` in bit 1. A longer payload is several,
/// queued in order; a trailing partial one is discarded.
pub const RECORD_BYTES: usize = 3;

/// One datum, encoded for [`channel`].
#[must_use]
pub fn record(sample: PccSample) -> [u8; RECORD_BYTES] {
    let [d0, d1] = sample.data.to_le_bytes();
    [d0, d1, u8::from(sample.den1) | u8::from(sample.den2) << 1]
}

fn decode(bytes: &[u8]) -> impl Iterator<Item = PccSample> + '_ {
    bytes.as_chunks::<RECORD_BYTES>().0.iter().map(|[d0, d1, en]| {
        PccSample::with_enables(u16::from_le_bytes([*d0, *d1]), en & 1 != 0, en & 2 != 0)
    })
}

/// The record/replay channel the link called `name` is fed through:
/// `samd51.pcc:<name>`.
#[must_use]
pub fn channel(name: &str) -> Channel {
    Channel::new(LINK, name)
}

/// The [`InputSink`] that queues a recorded payload on `link`. No rewind
/// hook: the queue is part of the snapshot a rewind restores.
#[must_use]
pub fn sink(link: &Arc<PccLink>) -> Arc<dyn InputSink> {
    let link = Arc::clone(link);
    Arc::new(FnSink::new("samd51.pcc", move |payload: &[u8]| {
        link.queue.lock().extend(decode(payload));
    }))
}

fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
    Some(sink(&Arc::clone(object).downcast::<PccLink>().ok()?))
}

const PCEN: u32 = 1 << 0;
const SCALE: u32 = 1 << 8;
const ALWYS: u32 = 1 << 9;
const HALFS: u32 = 1 << 10;
const FRSTS: u32 = 1 << 11;
const MR_MASK: u32 = 0xc007_0f31;
const DRDY: u32 = 1 << 0;
const OVRE: u32 = 1 << 1;
const WPEN: u32 = 1 << 0;
/// `WPKEY`: "PCC" in ASCII (§52.8.7).
const WPKEY: u32 = 0x50_4343;

/// The input lines.
const L_CLK: u32 = 0;
const L_DATA: u32 = 1;
const L_DEN1: u32 = 15;
const L_DEN2: u32 = 16;

/// How often an enabled block with an empty link looks again, in ticks.
const POLL_TICKS: u64 = 1024;

/// One datum a host feeds the sensor side: the data lines and the two
/// enables, as at one rising edge of the sensor clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct PccSample {
    /// `DATA[13:0]`.
    pub data: u16,
    /// `DEN1`.
    pub den1: bool,
    /// `DEN2`.
    pub den2: bool,
}

impl PccSample {
    /// A datum with both enables high.
    #[must_use]
    pub const fn new(data: u16) -> PccSample {
        PccSample {
            data,
            den1: true,
            den2: true,
        }
    }

    /// A datum with the enables given.
    #[must_use]
    pub const fn with_enables(data: u16, den1: bool, den2: bool) -> PccSample {
        PccSample { data, den1, den2 }
    }
}

/// The sensor side of a PCC, as a host reaches it: a queue of data the
/// block clocks in one per tick of its `clock`.
#[derive(Debug, Default)]
pub struct PccLink {
    queue: Mutex<VecDeque<PccSample>>,
}

impl PccLink {
    /// An empty link.
    #[must_use]
    pub fn new() -> PccLink {
        PccLink {
            queue: Mutex::with_rank(LockRank::LEAF, VecDeque::new()),
        }
    }

    /// Queue a datum.
    pub fn push(&self, sample: PccSample) {
        self.queue.lock().push_back(sample);
    }

    /// How many data are queued.
    #[must_use]
    pub fn pending(&self) -> usize {
        self.queue.lock().len()
    }

    fn pop(&self) -> Option<PccSample> {
        self.queue.lock().pop_front()
    }

    /// The queue, encoded as [`record`] does, for a snapshot.
    fn encoded(&self) -> alloc::vec::Vec<u8> {
        self.queue.lock().iter().flat_map(|s| record(*s)).collect()
    }

    /// Replace the queue with an encoded one, from a snapshot.
    fn restore(&self, bytes: &[u8]) {
        *self.queue.lock() = decode(bytes).collect();
    }
}

/// The link called `name` in `hosts`, created on first mention: how a host
/// reaches the block a machine file gave `link = name`.
///
/// # Errors
///
/// If something else claimed the name under [`LINK`].
pub fn open_link(hosts: &HostObjects, name: &str) -> Result<Arc<PccLink>> {
    hosts.open(LINK, name, PccLink::new)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    mr: u32,
    imr: u32,
    isr: u32,
    rhr: u32,
    wpmr: u32,
    wpsr: u32,
    /// The input pins' levels.
    pins: u32,
    /// Data packed so far, and how many.
    acc: u32,
    packed: u32,
    /// Qualifying data seen, for `HALFS`.
    index: u32,
    tick: u64,
}

impl State {
    fn fresh(tick: u64, pins: u32) -> State {
        State {
            mr: 0,
            imr: 0,
            isr: 0,
            rhr: 0,
            wpmr: 0,
            wpsr: 0,
            pins,
            acc: 0,
            packed: 0,
            index: 0,
            tick,
        }
    }

    fn enabled(&self) -> bool {
        self.mr & PCEN != 0
    }

    fn isize_bits(&self) -> u32 {
        8 + 2 * (self.mr >> 16 & 3)
    }

    /// How many data make a word.
    fn per_word(&self) -> u32 {
        match self.mr >> 4 & 3 {
            0 => 1,
            1 => 2,
            // Four data only for 8-bit input (§52.8.1).
            _ if self.isize_bits() == 8 => 4,
            _ => 2,
        }
    }

    /// The datum the sensor drives at one clock edge.
    fn sample(&mut self, s: PccSample) {
        if !self.enabled() {
            return;
        }
        if self.mr & ALWYS == 0 && !(s.den1 && s.den2) {
            return;
        }
        let index = self.index;
        self.index = self.index.wrapping_add(1);
        if self.mr & HALFS != 0 && index & 1 != u32::from(self.mr & FRSTS != 0) {
            return;
        }
        let bits = self.isize_bits();
        let mut v = u32::from(s.data) & ((1 << bits) - 1);
        let lane = if bits == 8 {
            8
        } else {
            if self.mr & SCALE != 0 {
                v <<= 16 - bits;
            }
            16
        };
        self.acc |= v << (lane * self.packed);
        self.packed += 1;
        if self.packed >= self.per_word() {
            if self.isr & DRDY != 0 {
                self.isr |= OVRE;
            }
            self.rhr = self.acc;
            self.isr |= DRDY;
            self.acc = 0;
            self.packed = 0;
        }
    }

    fn reinit(&mut self) {
        self.acc = 0;
        self.packed = 0;
        self.index = 0;
    }

    fn pin(&self, line: u32) -> bool {
        self.pins >> line & 1 != 0
    }

    fn pin_sample(&self) -> PccSample {
        PccSample {
            data: (self.pins >> L_DATA & 0x3fff) as u16,
            den1: self.pin(L_DEN1),
            den2: self.pin(L_DEN2),
        }
    }
}

/// A SAM D5x PCC.
#[derive(Debug)]
pub struct Pcc {
    state: Mutex<State>,
    link: Option<Arc<PccLink>>,
    /// The DMA request level last driven: derived.
    driven: AtomicU32,
}

impl Pcc {
    /// `ISR` as it stands, without a read's side effect.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.state.lock().isr
    }

    fn drive(&self, s: &State, ctx: &mut Ctx<'_>, force: bool) {
        let now = u32::from(s.isr & DRDY != 0);
        if self.driven.swap(now, Ordering::Relaxed) != now || force {
            ctx.drive(0, Level::from_bool(now != 0));
        }
    }
}

impl Peripheral for Pcc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, _offset: u32) -> u32 {
        // No register here carries "PAC Write-Protection": WPMR guards MR.
        u32::MAX
    }

    fn read(&self, ctx: &mut Ctx<'_>, offset: u32, _mask: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        let v = match offset {
            0x00 => s.mr,
            0x0c => s.imr,
            0x10 => {
                let v = s.isr;
                if !debug {
                    s.isr &= !OVRE;
                }
                v
            }
            0x14 => {
                let v = s.rhr;
                if !debug {
                    s.isr &= !DRDY;
                }
                v
            }
            0xe0 => s.wpmr,
            0xe4 => {
                let v = s.wpsr;
                if !debug {
                    s.wpsr &= !1;
                }
                v
            }
            _ => 0,
        };
        if !debug {
            self.drive(&s, ctx, false);
        }
        v
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        match offset {
            0x00 => {
                if s.wpmr & WPEN != 0 {
                    s.wpsr = 1 | offset << 8;
                } else {
                    let was = s.enabled();
                    // The configuration is fixed while enabled (§52.6.2).
                    let writable = if was { PCEN } else { MR_MASK };
                    s.mr = merge(s.mr, value, mask & writable) & MR_MASK;
                    if !s.enabled() {
                        s.isr = 0;
                        s.reinit();
                    } else if !was {
                        s.reinit();
                    }
                }
            }
            0x04 => s.imr |= value & mask & 3,
            0x08 => s.imr &= !(value & mask & 3),
            0xe0 if mask == u32::MAX && value >> 8 == WPKEY => s.wpmr = value & WPEN,
            _ => {}
        }
        self.drive(&s, ctx, false);
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        u32::from(s.isr & s.imr != 0)
    }

    fn outputs(&self) -> &[&'static str] {
        &["dma-rx"]
    }

    fn input(&self, port: &str) -> Option<u32> {
        match port {
            "clk" => Some(L_CLK),
            "den1" => Some(L_DEN1),
            "den2" => Some(L_DEN2),
            _ => crate::machine::validate::port_index(port, "d", 14).map(|n| L_DATA + n),
        }
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let mut s = self.state.lock();
        let was = s.pin(line);
        let high = level.is_high();
        s.pins = s.pins & !(1 << line) | u32::from(high) << line;
        let cid = s.mr >> 30;
        let fell = was && !high;
        if fell && ((line == L_DEN1 && cid & 1 != 0) || (line == L_DEN2 && cid & 2 != 0)) {
            s.reinit();
        }
        if line == L_CLK && high && !was {
            let sample = s.pin_sample();
            s.sample(sample);
        }
        self.drive(&s, ctx, false);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let s = self.state.lock();
        self.drive(&s, ctx, true);
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let link = self.link.as_ref()?;
        let s = self.state.lock();
        if !s.enabled() {
            return None;
        }
        Some(s.tick + if link.pending() > 0 { 1 } else { POLL_TICKS })
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        let ticks = to - s.tick;
        s.tick = to;
        if let Some(link) = &self.link
            && s.enabled()
        {
            for _ in 0..ticks {
                let Some(sample) = link.pop() else { break };
                s.sample(sample);
            }
        }
        self.drive(&s, ctx, false);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick, s.pins);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.mr, s.imr, s.isr, s.rhr, s.wpmr, s.wpsr, s.pins, s.acc, s.packed, s.index] {
            w.write_u32(v)?;
        }
        w.write_u64(s.tick)?;
        // The data the link still holds: guest-visible input to come.
        w.write_bytes(&self.link.as_ref().map(|l| l.encoded()).unwrap_or_default())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0, 0);
        s.mr = r.read_u32()? & MR_MASK;
        s.imr = r.read_u32()? & 3;
        s.isr = r.read_u32()? & 3;
        s.rhr = r.read_u32()?;
        s.wpmr = r.read_u32()? & WPEN;
        s.wpsr = r.read_u32()? & 0xffff01;
        s.pins = r.read_u32()? & 0x1ffff;
        s.acc = r.read_u32()?;
        s.packed = r.read_u32()?.min(3);
        s.index = r.read_u32()?;
        s.tick = r.read_u64()?;
        let queued = r.read_bytes()?;
        if let Some(link) = &self.link {
            link.restore(queued);
        }
        self.driven.store(s.isr & DRDY, Ordering::Relaxed);
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.pcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x PCC: parallel data captured from pins or a host link into RHR, with a DMA request",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Pcc>> {
    periph::build(props, |r, props| {
        let link = match r.optional_str("link")? {
            Some(name) => Some(props.host(LINK, name, PccLink::new)?),
            None => None,
        };
        Ok(Pcc {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, 0)),
            link,
            driven: AtomicU32::new(0),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .prop(PropSchema::new("link", ValueKind::Str))
        .port("dma-rx", PortDir::Out)
        .port("clk", PortDir::In)
        .port_bank(String::from("d"), PortDir::In, 14)
        .port("den1", PortDir::In)
        .port("den2", PortDir::In)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn pcc() -> (Block<Pcc>, Arc<PccLink>) {
        let hosts = Arc::new(HostObjects::new());
        let b = build(&Props::new().with("link", "cam").with_hosts(Arc::clone(&hosts))).unwrap();
        let link = open_link(&hosts, "cam").unwrap();
        (b, link)
    }

    fn feed(b: &Block<Pcc>, link: &PccLink, data: &[(u16, bool)]) {
        for &(d, den) in data {
            link.push(PccSample::with_enables(d, den, den));
        }
        periph::run_for(b, data.len() as u64);
    }

    #[test]
    fn four_bytes_pack_into_rhr_while_the_enables_are_high() {
        // Figure 52-3: DSIZE 4, ALWYS 0.
        let (b, link) = pcc();
        b.poke(0x00, 2 << 4);
        b.poke(0x00, 2 << 4 | PCEN);
        feed(&b, &link, &[(0x01, false), (0x12, false), (0x23, true), (0x34, true), (0x45, true), (0x56, true), (0x67, false)]);
        assert_eq!(b.peripheral().status() & DRDY, DRDY);
        assert_eq!(b.peek(0x14), 0x5645_3423);
        assert_eq!(b.peripheral().status() & DRDY, 0, "the read clears DRDY");
    }

    #[test]
    fn ten_bit_data_scaled_and_half_sampled() {
        // Figure 52-8: ISIZE 10 bits, DSIZE 2, ALWYS, SCALE.
        let (b, link) = pcc();
        b.poke(0x00, 1 << 16 | ALWYS | SCALE | 1 << 4);
        b.poke(0x00, 1 << 16 | ALWYS | SCALE | 1 << 4 | PCEN);
        feed(&b, &link, &[(0x101, false), (0x112, false)]);
        assert_eq!(b.peek(0x14), 0x4480_4040);
        // Figure 52-9: HALFS, FRSTS 0, 8-bit, DSIZE 4.
        b.poke(0x00, 0);
        b.poke(0x00, HALFS | 2 << 4 | PCEN);
        feed(&b, &link, &[(0x01, true), (0x12, true), (0x23, true), (0x34, true), (0x45, true), (0x56, true), (0x67, true)]);
        assert_eq!(b.peek(0x14), 0x6745_2301);
    }

    #[test]
    fn an_unread_word_overruns() {
        let (b, link) = pcc();
        b.poke(0x00, PCEN);
        feed(&b, &link, &[(1, true), (2, true)]);
        assert_eq!(b.peripheral().status(), DRDY | OVRE);
        assert_eq!(b.debug_peek_n(0x10, 4), DRDY | OVRE, "a debugger's read clears nothing");
        assert_eq!(b.peek(0x10), DRDY | OVRE);
        assert_eq!(b.peripheral().status(), DRDY, "a read clears OVRE");
        assert_eq!(b.peek(0x14), 2);
    }

    #[test]
    fn the_pins_clock_data_in() {
        let (b, _link) = pcc();
        b.poke(0x00, ALWYS | PCEN);
        b.shared().run(|p, ctx| {
            p.set_input(ctx, L_DATA, Level::High);
            p.set_input(ctx, L_DATA + 7, Level::High);
            p.set_input(ctx, L_CLK, Level::High);
        });
        assert_eq!(b.peek(0x14), 0x81);
    }

    #[test]
    fn mr_is_write_protected_by_wpmr() {
        let (b, _link) = pcc();
        b.poke(0xe0, WPKEY << 8 | WPEN);
        b.poke(0x00, PCEN);
        assert_eq!(b.peek(0x00), 0);
        assert_eq!(b.peek(0xe4), 1);
        assert_eq!(b.peek(0xe4), 0, "WPVS clears on read");
        b.poke(0xe0, 0x1234 << 8);
        assert_eq!(b.peek(0xe0), WPEN, "the wrong key changes nothing");
    }

    #[test]
    fn a_snapshot_with_data_queued_restores_the_queue() {
        let (a, link_a) = pcc();
        a.poke(0x00, 1 << 4 | PCEN);
        for d in [0x11, 0x22, 0x33] {
            link_a.push(PccSample::new(d));
        }
        let (b, link_b) = pcc();
        periph::round_trip(&a, &b);
        assert_eq!(link_b.pending(), 3, "the queue came with the snapshot");
        periph::run_for(&a, 3);
        periph::run_for(&b, 3);
        assert_eq!(a.peek(0x14), b.peek(0x14));
        assert_eq!(b.peek(0x14), 0x2211);
    }

    #[test]
    fn a_recorded_payload_queues_data() {
        let (b, link) = pcc();
        let mut payload = alloc::vec::Vec::new();
        payload.extend_from_slice(&record(PccSample::new(0x5a)));
        payload.extend_from_slice(&record(PccSample::with_enables(0x3c, false, true)));
        payload.push(0xff); // a partial record, dropped
        sink(&link).deliver(&payload);
        assert_eq!(link.pending(), 2);
        b.poke(0x00, ALWYS | 1 << 4 | PCEN);
        periph::run_for(&b, 2);
        assert_eq!(b.peek(0x14), 0x3c5a);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, link) = pcc();
        a.poke(0x00, 1 << 4 | PCEN);
        feed(&a, &link, &[(7, true)]);
        let (b, link_b) = pcc();
        periph::round_trip(&a, &b);
        feed(&b, &link_b, &[(9, true)]);
        assert_eq!(b.peek(0x14), 0x0907);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x00), 0);
    }
}
