//! The SAM D5x true random number generator (`samd51.trng`; DS60001507N §44).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `ENABLE` (1), `RUNSTDBY` (6) |
//! | `0x04` | `EVCTRL`: `DATARDYEO` (0), enable-protected |
//! | `0x08`, `0x09`, `0x0a` | `INTENCLR`, `INTENSET`, `INTFLAG`: `DATARDY` (0) |
//! | `0x20` | `DATA` |
//!
//! "When the TRNG is enabled, the peripheral starts providing new 32-bit
//! random numbers every 84 CLK_TRNG_APB clock cycles" (§44.6.1), setting
//! `INTFLAG.DATARDY`, which "is cleared by writing a '1' to the flag or by
//! reading the DATA register" (§44.8.5). The block is lazily advanced on its
//! `clock`, which a board gives as the APB clock; each new word is an event
//! only while `DATARDY`'s interrupt is enabled — with it off a new word is a
//! read-side change, which [`Device::next_read_change_tick`] does not need to
//! bound, so the block simply counts the words a later read catches up on.
//!
//! # Where the numbers come from
//!
//! Not from the host: a machine run twice must hash the same (`ROADMAP.md`
//! §0). The words are [`core::rand::Stream`](crate::core::rand::Stream),
//! started from [`derive_seed`] of the board's `seed` and this object's path,
//! so two runs with the same seed read the same words and a reset rewinds
//! the stream.
//!
//! # Entropy meter
//!
//! Published as [`ExportId::ENTROPY_METER`]. `DATA` is a register the
//! generator overwrites, not a FIFO: the first bus read of each new word
//! counts one draw of four bytes, and a re-read, a word overwritten unread or
//! a debugger's read counts nothing.
//!
//! The data-ready event output (`EVCTRL.DATARDYEO`) is storage: no event
//! system user here consumes it.
//!
//! [`Device::next_read_change_tick`]: crate::core::device::Device::next_read_change_tick

use alloc::sync::Arc;

use crate::core::device::{DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind};
use crate::core::entropy::EntropyMeter;
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "samd51.trng";
const STATE_VERSION: u32 = 1;

const CTRLA: u32 = 0x00;
const EVCTRL: u32 = 0x04;
const INTS: u32 = 0x08;
const DATA: u32 = 0x20;

const ENABLE: u32 = 1 << 1;
const RUNSTDBY: u32 = 1 << 6;
const DATARDY: u32 = 1;

/// APB cycles per word (§44.6.1).
pub const WORD_TICKS: u64 = 84;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    evctrl: u32,
    ints: Ints,
    data: u32,
    stream: Stream,
    /// When the next word lands, while enabled.
    due: u64,
    tick: u64,
    /// `data` is a word no bus read has taken yet. For the meter only; not
    /// saved.
    unread: bool,
}

impl State {
    fn fresh(stream: Stream, tick: u64) -> State {
        State {
            ctrla: 0,
            evctrl: 0,
            ints: Ints::default(),
            data: 0,
            stream,
            due: 0,
            tick,
            unread: false,
        }
    }

    fn enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }
}

/// A SAM D5x TRNG.
#[derive(Debug)]
pub struct Trng {
    seed: u64,
    state: Mutex<State>,
    meter: Arc<EntropyMeter>,
}

impl Trng {
    fn new(seed: u64) -> Trng {
        Trng {
            seed,
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(Stream::new(seed), 0)),
            meter: Arc::new(EntropyMeter::new()),
        }
    }

    /// What this block has handed the guest so far.
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.meter
    }
}

impl Peripheral for Trng {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG (§44.5.8).
        periph::exempt_ranges(offset, &[(0x0a, 0x0b)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        match offset {
            CTRLA => s.ctrla,
            EVCTRL => s.evctrl,
            INTS => s.ints.en | s.ints.en << 8 | s.ints.flag << 16,
            DATA => {
                if !debug {
                    s.ints.flag &= !DATARDY;
                    if s.unread {
                        s.unread = false;
                        self.meter.deliver(4);
                    }
                }
                s.data
            }
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        match offset {
            CTRLA => {
                let was = s.enabled();
                s.ctrla = merge(s.ctrla, value, mask) & (ENABLE | RUNSTDBY);
                if s.enabled() && !was {
                    s.due = s.tick + WORD_TICKS;
                }
            }
            // Enable-protected (§44.8.2).
            EVCTRL if !s.enabled() => s.evctrl = merge(s.evctrl, value, mask) & 1,
            INTS => {
                if mask & 0xff != 0 {
                    s.ints.clear_enable(value & DATARDY);
                }
                if mask & 0xff00 != 0 {
                    s.ints.set_enable(value >> 8, DATARDY);
                }
                if mask & 0x00ff_0000 != 0 {
                    s.ints.ack(value >> 16 & DATARDY);
                }
            }
            _ => {}
        }
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        let mut s = self.state.lock();
        *s = State::fresh(Stream::new(derive_seed(self.seed, ctx.path())), s.tick);
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let mut stream = s.stream;
        stream.rewind();
        *s = State::fresh(stream, s.tick);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.ctrla)?;
        w.write_u32(s.evctrl)?;
        s.ints.save(w)?;
        w.write_u32(s.data)?;
        s.stream.save(w)?;
        w.write_u64(s.due)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ctrla = r.read_u32()? & (ENABLE | RUNSTDBY);
        let evctrl = r.read_u32()? & 1;
        let ints = Ints::load(r, DATARDY)?;
        let data = r.read_u32()?;
        let mut stream = Stream::new(0);
        stream.load(r)?;
        let due = r.read_u64()?;
        let tick = r.read_u64()?;
        let mut s = State::fresh(stream, tick);
        s.ctrla = ctrla;
        s.evctrl = evctrl;
        s.ints = ints;
        s.data = data;
        s.due = due;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        // A word is an event only when it can raise the interrupt; otherwise
        // the read that wants it catches the block up.
        (s.enabled() && s.ints.en & DATARDY != 0 && s.ints.flag & DATARDY == 0)
            .then_some(s.due.max(s.tick + 1))
    }

    fn advance(&self, _ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if !s.enabled() {
            s.tick = to;
            return;
        }
        if s.due <= to {
            // Every word but the last is overwritten unread, but each was
            // drawn: the stream's position is the count of words generated,
            // whenever a catch-up happens to land.
            let words = (to - s.due) / WORD_TICKS + 1;
            s.stream.skip(words - 1);
            s.data = s.stream.next_u32();
            s.due += words * WORD_TICKS;
            s.ints.flag |= DATARDY;
            s.unread = true;
        }
        s.tick = to;
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.meter.answer(which)
    }
}

/// The `samd51.trng` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x TRNG: a seeded 32-bit word every 84 APB cycles, DATARDY interrupt",
    properties: &[PropertySpec {
        name: "seed",
        kind: ValueKind::Uint,
        required: false,
        summary: "the board's seed; the words are derived from it and the object's path",
    }],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Trng>> {
    periph::build(props, |r, _| Ok(Trng::new(r.or("seed", 1u64)?)))
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN]).prop(PropSchema::new("seed", ValueKind::Uint))
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn trng() -> Block<Trng> {
        build(&Props::new().with("seed", 7u64)).unwrap()
    }

    #[test]
    fn a_word_arrives_84_cycles_after_enable_and_a_read_clears_datardy() {
        let t = trng();
        t.poke_n(INTS + 1, 1, DATARDY); // INTENSET
        t.poke_n(CTRLA, 1, ENABLE);
        assert_eq!(t.next_event_tick(), Some(WORD_TICKS));
        periph::run_for(&t, WORD_TICKS - 1);
        assert_eq!(t.irq(), 0);
        periph::run_for(&t, 1);
        assert_eq!(t.irq(), 1);
        assert_eq!(t.peek_n(INTS + 2, 1), DATARDY);
        // A debugger's look at DATA leaves the flag.
        let word = t.debug_peek_n(DATA, 4);
        assert_eq!(t.irq(), 1);
        assert_eq!(t.peek(DATA), word);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.peripheral().entropy_meter().read().delivered, 4);
    }

    #[test]
    fn the_same_seed_gives_the_same_words() {
        let words = |t: &Block<Trng>| {
            t.poke_n(CTRLA, 1, ENABLE);
            (0..4)
                .map(|_| {
                    periph::run_for(t, WORD_TICKS);
                    t.peek(DATA)
                })
                .collect::<alloc::vec::Vec<_>>()
        };
        let a = words(&trng());
        assert_eq!(a, words(&trng()));
        assert_ne!(a[0], a[1]);
        let other = build(&Props::new().with("seed", 8u64)).unwrap();
        assert_ne!(a, words(&other));
    }

    #[test]
    fn evctrl_is_enable_protected() {
        let t = trng();
        t.poke_n(CTRLA, 1, ENABLE);
        t.poke_n(EVCTRL, 1, 1);
        assert_eq!(t.peek_n(EVCTRL, 1), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = trng();
        a.poke_n(CTRLA, 1, ENABLE);
        periph::run_for(&a, 200);
        let b = trng();
        periph::round_trip(&a, &b);
        assert_eq!(b.debug_peek_n(DATA, 4), a.debug_peek_n(DATA, 4));
    }
}
