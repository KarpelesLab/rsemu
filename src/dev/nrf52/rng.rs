//! The nRF52 random number generator (`nrf.rng`; nRF52832 PS v1.4 §23,
//! nRF52840 PS v1.7 §6.21).
//!
//! Started, it writes a new byte to `VALUE` and generates `VALRDY` until it
//! is stopped; the `VALRDY_STOP` shortcut makes it produce exactly one.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x000`, `0x004` | `TASKS_START`, `TASKS_STOP` |
//! | `0x100` | `EVENTS_VALRDY` |
//! | `0x200` | `SHORTS`: bit 0 `VALRDY_STOP` |
//! | `0x504`, `0x508` | `CONFIG` (bit 0 `DERCEN`, bias correction), `VALUE` |
//!
//! # Where the numbers come from
//!
//! Not from the host: a machine run twice must hash the same (`ROADMAP.md`
//! §0). The bytes are [`core::rand::Stream`](crate::core::rand::Stream),
//! started from [`derive_seed`] of the board's `seed` and this object's path,
//! as `st.rng` does it — so two RNGs on one board differ, and a run with the
//! same seed sees the same bytes. A reset rewinds the stream.
//!
//! # Entropy meter
//!
//! The block publishes an [`EntropyMeter`] as [`ExportId::ENTROPY_METER`].
//! `VALUE` is a register, not a FIFO: the generator overwrites it whether or
//! not anyone reads it, and a second read returns the same byte. So the meter
//! counts the first bus read of each new byte as one draw and one delivered
//! byte, and nothing for a re-read, a byte overwritten unread, or a debugger's
//! read. Whether the current byte has been read is meter state only: it is
//! not guest-visible and not saved, so a restored machine counts the byte it
//! resumes with as already read.
//!
//! # Time base
//!
//! One tick of the domain is one 16 MHz cycle. A byte takes 30 µs (480
//! ticks), or four times that with bias correction on: the order of the PS's
//! typical figures for one byte, which vary with the noise source, so a
//! driver that times its waits finds the value where it expects it.
//!
//! Sources: the PS sections above; offsets from `nrf52840.svd` (nrfx v4.7.1,
//! BSD-3-Clause, © Nordic Semiconductor ASA). No emulator source of any
//! licence was consulted.

use alloc::sync::Arc;

use crate::core::device::{DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind};
use crate::core::entropy::EntropyMeter;
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "nrf.rng";
const STATE_VERSION: u32 = 1;

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const VALRDY: u32 = 0x100;
const CONFIG: u32 = 0x504;
const VALUE: u32 = 0x508;

/// Ticks of 16 MHz per byte without bias correction.
const BYTE_TICKS: u64 = 480;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    running: bool,
    config: u32,
    value: u32,
    stream: Stream,
    /// When the byte under way is ready.
    due: u64,
    tick: u64,
    /// `value` is a byte the generator made that no bus read has taken yet.
    /// For the meter only; not saved.
    unread: bool,
}

/// An nRF52 RNG.
#[derive(Debug)]
pub struct Rng {
    seed: u64,
    state: Mutex<State>,
    /// Bytes the guest has read out of `VALUE`, published as
    /// [`ExportId::ENTROPY_METER`]. Observation only: never read here, never
    /// saved, untouched by reset.
    meter: Arc<EntropyMeter>,
}

impl Rng {
    fn fresh(&self, stream: Stream) -> State {
        State {
            running: false,
            config: 0,
            value: 0,
            stream,
            due: 0,
            tick: 0,
            unread: false,
        }
    }

    /// What this block has handed the guest so far.
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.meter
    }

    fn byte_ticks(s: &State) -> u64 {
        if s.config & 1 != 0 { 4 * BYTE_TICKS } else { BYTE_TICKS }
    }
}

impl Peripheral for Rng {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, _ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        match offset {
            START if !s.running => {
                s.running = true;
                s.due = s.tick + Self::byte_ticks(&s);
            }
            STOP => s.running = false,
            _ => {}
        }
    }

    fn read(&self, offset: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        match offset {
            CONFIG => s.config,
            VALUE => {
                if !debug && s.unread {
                    s.unread = false;
                    self.meter.deliver(1);
                }
                s.value
            }
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        if offset == CONFIG {
            self.state.lock().config = value & 1;
        }
    }

    fn short(&self, bit: u32) -> Option<(u32, u32)> {
        (bit == 0).then_some((VALRDY, STOP))
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        let stream = Stream::new(derive_seed(self.seed, ctx.path()));
        let mut s = self.state.lock();
        let tick = s.tick;
        *s = self.fresh(stream);
        s.tick = tick;
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let mut stream = s.stream;
        stream.rewind();
        let tick = s.tick;
        *s = self.fresh(stream);
        s.tick = tick;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_bool(s.running)?;
        w.write_u32(s.config)?;
        w.write_u32(s.value)?;
        s.stream.save(w)?;
        w.write_u64(s.due)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let running = r.read_bool()?;
        let config = r.read_u32()? & 1;
        let value = r.read_u32()? & 0xff;
        let mut stream = Stream::new(0);
        stream.load(r)?;
        let mut s = self.fresh(stream);
        s.running = running;
        s.config = config;
        s.value = value;
        s.due = r.read_u64()?;
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.meter.answer(which)
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        s.running.then_some(s.due)
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if s.running && to >= s.due {
            s.tick = s.due;
            s.value = u32::from(s.stream.next_u64() as u8);
            s.unread = true;
            s.due = s.tick + Self::byte_ticks(&s);
            ctx.fire(VALRDY);
            return;
        }
        s.tick = to;
    }
}

/// The `nrf.rng` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 RNG: a byte every 30 us (120 us with bias correction) from a seeded stream, VALRDY and its STOP shortcut",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed; the stream is derived from it and this object's path (default 1)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Rng>> {
    periph::build(props, |r, _| {
        let seed: u64 = r.or("seed", 1u64)?;
        // A stream that realize replaces with the path-derived one; a block
        // built without a machine (a test) keeps this one.
        let stream = Stream::new(derive_seed(seed, ""));
        let rng = Rng {
            seed,
            state: Mutex::with_rank(LockRank::DEVICE, State {
                running: false,
                config: 0,
                value: 0,
                stream,
                due: 0,
                tick: 0,
                unread: false,
            }),
            meter: Arc::new(EntropyMeter::new()),
        };
        Ok(rng)
    })
}

glue!(build, periph::schema(CLASS_NAME).prop(PropSchema::new("seed", ValueKind::Uint)));

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn rng(seed: u64) -> Block<Rng> {
        build(&Props::new().with("seed", seed)).unwrap()
    }

    fn draw(r: &Block<Rng>, n: usize) -> alloc::vec::Vec<u32> {
        r.poke(0x200, 1); // VALRDY_STOP
        (0..n)
            .map(|_| {
                r.poke(VALRDY, 0);
                r.poke(START, 1);
                run_for(r, BYTE_TICKS);
                assert_eq!(r.peek(VALRDY), 1);
                assert_eq!(r.next_event_tick(), None, "the shortcut stopped it");
                r.peek(VALUE)
            })
            .collect()
    }

    #[test]
    fn values_are_reproducible_from_the_seed() {
        let a = draw(&rng(7), 16);
        assert_eq!(a, draw(&rng(7), 16));
        assert_ne!(a, draw(&rng(8), 16));
        assert!(a.iter().all(|v| *v < 256));
        // A reset rewinds the stream.
        let r = rng(7);
        let first = draw(&r, 4);
        r.reset(ResetKind::Warm);
        assert_eq!(draw(&r, 4), first);
    }

    #[test]
    fn bias_correction_is_slower() {
        let r = rng(1);
        r.poke(CONFIG, 1);
        r.poke(START, 1);
        run_for(&r, BYTE_TICKS);
        assert_eq!(r.peek(VALRDY), 0);
        run_for(&r, 3 * BYTE_TICKS);
        assert_eq!(r.peek(VALRDY), 1);
    }

    #[test]
    fn a_fresh_value_read_counts_one_delivered_byte_and_a_debug_peek_counts_nothing() {
        let r = rng(5);
        let meter = Arc::clone(r.peripheral().entropy_meter());
        r.poke(0x200, 1); // VALRDY_STOP
        r.poke(START, 1);
        run_for(&r, BYTE_TICKS);
        assert_eq!(r.debug_peek(VALRDY), 1);
        // A debugger looks at the new byte as often as it likes.
        let v = r.debug_peek(VALUE);
        assert_eq!(r.debug_peek(VALUE), v);
        assert_eq!(meter.read(), crate::core::EntropyReading::default());
        // `CONFIG` and the event are not the generator.
        let _ = r.peek(CONFIG);
        let _ = r.peek(VALRDY);
        assert_eq!(meter.draws(), 0);

        assert_eq!(r.peek(VALUE), v);
        assert_eq!((meter.draws(), meter.delivered(), meter.internal()), (1, 1, 0));
        // `VALUE` is a register, not a FIFO: re-reading it draws nothing.
        assert_eq!(r.peek(VALUE), v);
        assert_eq!(meter.draws(), 1);

        // Two bytes made while nobody reads: only the one read counts.
        r.poke(0x200, 0);
        r.poke(START, 1);
        run_for(&r, 2 * BYTE_TICKS);
        r.poke(STOP, 1);
        let _ = r.peek(VALUE);
        assert_eq!((meter.draws(), meter.delivered()), (2, 2));

        // Reset does not clear it: it describes the run, not the machine.
        r.reset(ResetKind::Cold);
        assert_eq!(meter.delivered(), 2);
        let export = Device::export(&r, ExportId::ENTROPY_METER).expect("published");
        let published = EntropyMeter::from_export(&export).expect("an entropy meter");
        assert!(Arc::ptr_eq(&published, &meter));
        assert!(Device::export(&r, ExportId::TIMEBASE).is_none());
    }

    #[test]
    fn a_snapshot_round_trips_mid_stream() {
        let a = rng(3);
        draw(&a, 3);
        let b = rng(99);
        periph::round_trip(&a, &b);
        assert_eq!(draw(&a, 5), draw(&b, 5));
    }
}
