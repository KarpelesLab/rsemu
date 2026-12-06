//! One of the ST31's three 16-bit down-counters, `st31.timer`.
//!
//! `docs/platforms/st31h320.md`, "Timers". TIM1/2/3 at `0x4000_2000`/`2080`/`2100`, on
//! IRQ 5/6/7 (confirmed on the ST31H320).
//!
//! | Offset | Register | Reset |
//! | --- | --- | --- |
//! | `0x00` | `TIMx_VAL` (r) | 0 |
//! | `0x04` | `TIMx_LOAD` | 0, writable only while not running |
//! | `0x08` | `TIMx_CTRL` (w) | `SWRST`, `RESUME`, `PAUSE`, `STOP`, `START` |
//! | `0x0C` | `TIMx_CONFIG` | `PRE_DIV[19:16]`, `CLK_SEL[11:8]`, `AUTORELOAD_EN[0]`; writable only while not running |
//! | `0x10` | `TIMx_STAT` (r) | `0x2` (stopped) |
//! | `0x14` | `TIMx_FLAG` | `COUNT_DONE`, rc |
//! | `0x18` | reserved | reads 0 (observed) |
//! | `0x1C` | `TIMx_IT_EN` | 0, writable only while not running |
//!
//! # Counting
//!
//! The counter decrements once per `2^PRE_DIV` ticks of the selected clock:
//! the CPU clock (`CLK_SEL = 0`), the external CLK pin (1) or STABLE_CLOCK
//! (2, half the AutoRun oscillator, observed). `CLK_SEL = 3` is the RF
//! clock, absent on the ST31H320: the timer never starts, `STAT` reads 0 and
//! a `STOP` does not bring it back (observed); only `SWRST` or a reset does.
//!
//! `START` loads `VAL` from `LOAD` (a `LOAD` of 0 does not start) and counts;
//! reaching 0 sets `COUNT_DONE` and either stops (`STAT` back to `0x2`) or,
//! with `AUTORELOAD_EN`, reloads `LOAD` on the same edge and goes on — so the
//! period is `LOAD` decrements. A counting timer reads `STAT = 0x9`
//! (`RUNNING | RESUMED`), a paused one `0x5` (observed).
//!
//! `irq` rises when `COUNT_DONE` sets while `IT_EN` is set, and stays up
//! until software writes `TIMx_FLAG` (the handler clearing the flag). A count
//! that ends while `IT_EN` is clear raises nothing, then or later: "events
//! occurring while masked are lost".
//!
//! # Time
//!
//! Lazily advanced on the CPU clock domain (`clock`), one tick per CPU cycle.
//! The other two sources are derived exactly from it: STABLE_CLOCK is one
//! tick per two, and the CLK pin `ext-hz / cpu-hz` ticks per tick, both by
//! integer arithmetic (a device cannot learn its domain's frequency, so the
//! two rates are properties).

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

use super::common::{self, Common, Lazy};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.timer";
const STATE_VERSION: u32 = 1;
/// The decoded window.
pub const REGISTER_BYTES: u64 = 0x20;

const CTRL_START: u32 = 1 << 0;
const CTRL_STOP: u32 = 1 << 1;
const CTRL_PAUSE: u32 = 1 << 2;
const CTRL_RESUME: u32 = 1 << 3;
const CTRL_SWRST: u32 = 1 << 4;

const STAT_RUNNING: u32 = 1 << 0;
const STAT_STOPPED: u32 = 1 << 1;
const STAT_PAUSED: u32 = 1 << 2;
const STAT_RESUMED: u32 = 1 << 3;

const CONFIG_MASK: u32 = 0x000f_0f01;

/// What the timer is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    Stopped,
    Counting,
    Paused,
    /// Started on the absent RF clock: neither running nor stopped.
    Wedged,
}

#[derive(Debug, Clone, Copy)]
struct State {
    load: u32,
    config: u32,
    flag: bool,
    it_en: bool,
    mode: Mode,
    /// `VAL` as of `origin`.
    val: u32,
    /// The source-clock count at `origin` (see [`State::source`]).
    origin_src: u64,
    /// `COUNT_DONE` rose while `IT_EN` was set and no `TIMx_FLAG` write has
    /// acknowledged it yet.
    irq_latch: bool,
    /// Standby: every clock is stopped and the counter stands still.
    frozen: bool,
    tick: u64,
}

impl State {
    fn reset(tick: u64) -> State {
        State {
            load: 0,
            config: 0,
            flag: false,
            it_en: false,
            mode: Mode::Stopped,
            val: 0,
            origin_src: 0,
            irq_latch: false,
            frozen: false,
            tick,
        }
    }

    fn prediv(&self) -> u32 {
        (self.config >> 16) & 0xf
    }

    fn clk_sel(&self) -> u32 {
        (self.config >> 8) & 0xf
    }

    fn autoreload(&self) -> bool {
        self.config & 1 != 0
    }

    fn stat(&self) -> u32 {
        match self.mode {
            Mode::Stopped => STAT_STOPPED,
            Mode::Counting => STAT_RUNNING | STAT_RESUMED,
            Mode::Paused => STAT_RUNNING | STAT_PAUSED,
            Mode::Wedged => 0,
        }
    }
}

struct Regs {
    common: Arc<Common>,
    state: Mutex<State>,
    lazy: Lazy,
    irq: Mutex<Option<WireSource>>,
    /// `(num, den)` of each source relative to the domain: CPU, CLK pin,
    /// STABLE.
    rates: [(u64, u64); 3],
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    fn rate(&self, st: &State) -> (u64, u64) {
        match st.clk_sel() {
            1 => self.rates[1],
            2 => self.rates[2],
            _ => self.rates[0],
        }
    }

    /// The selected clock's count at domain tick `t`.
    fn source(&self, st: &State, t: u64) -> u64 {
        let (num, den) = self.rate(st);
        common::scale_down(t, num, den)
    }

    /// Bring the counter to `st.tick`, from its last origin. Returns whether
    /// `COUNT_DONE` rose.
    fn update(&self, st: &mut State, target: u64) -> bool {
        let mut rose = false;
        if st.mode == Mode::Counting && !st.frozen {
            let shift = st.prediv();
            let now_src = self.source(st, target);
            let mut decs = (now_src - st.origin_src) >> shift;
            while decs > 0 {
                if u64::from(st.val) > decs {
                    st.val -= decs as u32;
                    st.origin_src += decs << shift;
                    decs = 0;
                } else {
                    let used = u64::from(st.val);
                    st.origin_src += used << shift;
                    decs -= used;
                    st.val = 0;
                    if !st.flag {
                        rose = true;
                        if st.it_en {
                            st.irq_latch = true;
                        }
                    }
                    st.flag = true;
                    if st.autoreload() && st.load != 0 {
                        st.val = st.load;
                    } else {
                        st.mode = Mode::Stopped;
                        decs = 0;
                    }
                }
            }
        }
        st.tick = st.tick.max(target);
        rose
    }

    /// The absolute domain tick the counter next reaches zero at.
    fn next_event(&self, st: &State) -> Option<u64> {
        if st.mode != Mode::Counting || st.val == 0 || st.frozen {
            return None;
        }
        let (num, den) = self.rate(st);
        let target_src = st.origin_src + (u64::from(st.val) << st.prediv());
        Some(common::scale_up(target_src, num, den).max(st.tick + 1))
    }

    fn publish(&self, st: &State) {
        self.lazy.publish(st.tick, self.next_event(st));
    }

    fn irq_level(st: &State) -> bool {
        st.irq_latch
    }

    fn drive_irq(&self) {
        let level = Regs::irq_level(&self.state.lock());
        let src = self.irq.lock().clone();
        if let Some(src) = src {
            src.set(Level::from_bool(level));
        }
    }

    fn advance_to(&self, target: u64) {
        let rose = {
            let mut st = self.state.lock();
            let rose = self.update(&mut st, target);
            self.publish(&st);
            rose
        };
        if rose {
            self.drive_irq();
        }
    }

    fn start_counting(&self, st: &mut State) {
        st.origin_src = self.source(st, st.tick);
    }

    fn read_reg(&self, offset: u64) -> Option<u32> {
        let st = self.state.lock();
        Some(match offset {
            0x00 => st.val,
            0x04 => st.load,
            0x08 => 0,
            0x0c => st.config,
            0x10 => st.stat(),
            0x14 => u32::from(st.flag),
            0x18 => 0,
            0x1c => u32::from(st.it_en),
            _ => return None,
        })
    }

    /// Returns `None` for an undecoded offset, else whether the irq may move.
    fn write_reg(&self, offset: u64, value: u32) -> Option<bool> {
        let mut st = self.state.lock();
        let idle = matches!(st.mode, Mode::Stopped);
        let mut irq = false;
        match offset {
            0x00 | 0x10 | 0x18 => {}
            0x04 => {
                if idle {
                    st.load = value & 0xffff;
                }
            }
            0x0c => {
                if idle {
                    st.config = value & CONFIG_MASK;
                }
            }
            0x1c => {
                if idle {
                    st.it_en = value & 1 != 0;
                    irq = true;
                }
            }
            0x14 => {
                // rc: writing 0 clears, writing 1 keeps (observed). Either
                // write is the handler acknowledging the interrupt.
                if value & 1 == 0 {
                    st.flag = false;
                }
                st.irq_latch = false;
                irq = true;
            }
            0x08 => {
                if value & CTRL_SWRST != 0 {
                    let tick = st.tick;
                    *st = State::reset(tick);
                    irq = true;
                } else if st.mode == Mode::Wedged {
                    // Only a reset brings an RF-clocked timer back.
                } else if value & CTRL_STOP != 0 {
                    st.mode = Mode::Stopped;
                } else if value & CTRL_START != 0 {
                    if st.clk_sel() == 3 {
                        st.mode = Mode::Wedged;
                        st.val = 0;
                    } else if st.load != 0 {
                        st.val = st.load;
                        st.mode = Mode::Counting;
                        self.start_counting(&mut st);
                    }
                } else if value & CTRL_PAUSE != 0 {
                    if st.mode == Mode::Counting {
                        st.mode = Mode::Paused;
                    }
                } else if value & CTRL_RESUME != 0 && st.mode == Mode::Paused {
                    st.mode = Mode::Counting;
                    self.start_counting(&mut st);
                }
            }
            _ => return None,
        }
        self.publish(&st);
        Some(irq)
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        if let Some(at) = self.lazy.sync(attrs) {
            self.advance_to(at);
        }
        let res = match self.read_reg(offset) {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.common.refuse(Some(dst), attrs),
        };
        self.lazy.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        if let Some(at) = self.lazy.sync(attrs) {
            self.advance_to(at);
        }
        let res = match self.write_reg(offset, common::word(src)) {
            Some(irq) => {
                if irq {
                    self.drive_irq();
                }
                Ok(())
            }
            None => self.common.refuse(None, attrs),
        };
        self.lazy.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// One ST31 16-bit timer.
#[derive(Debug)]
pub struct Timer {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl Timer {
    /// Validate `props` and build the timer.
    ///
    /// # Errors
    ///
    /// A property of the wrong kind or value, or an unknown one.
    pub fn new(props: &Props) -> Result<Timer> {
        let mut r = props.reader();
        let cpu_hz: u64 = r.or("cpu-hz", 27_500_000u64)?;
        let ext_hz: u64 = r.or("ext-hz", 7_500_000u64)?;
        r.touch("clock");
        r.finish()?;
        if cpu_hz == 0 || ext_hz == 0 {
            return Err(crate::core::error::Error::Property(
                alloc::string::String::from("`cpu-hz` and `ext-hz` must be non-zero"),
            ));
        }
        Ok(Timer::build(cpu_hz, ext_hz))
    }

    /// Build one directly.
    #[must_use]
    pub fn build(cpu_hz: u64, ext_hz: u64) -> Timer {
        let regs = Arc::new(Regs {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            lazy: Lazy::new(),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            rates: [(1, 1), (ext_hz, cpu_hz), (1, 2)],
        });
        let region = Arc::new(Region::io(
            "timer",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Timer { regs, region }
    }

    /// Advance to `tick` of the CPU clock domain (what the scheduler does).
    pub fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    /// `TIMx_VAL`.
    #[must_use]
    pub fn value(&self) -> u32 {
        self.regs.state.lock().val
    }

    /// Enter or leave standby (`standby`, the core's `sleepdeep`): "all clocks
    /// stop (timers do not run)", observed with 0 ticks of a STABLE timer
    /// across a sleep. The prescaler starts its divide afresh on wake.
    fn set_standby(regs: &Regs, on: bool) {
        regs.lazy.sync_marked();
        let mut st = regs.state.lock();
        let tick = st.tick;
        if on && !st.frozen {
            regs.update(&mut st, tick);
            st.frozen = true;
        } else if !on && st.frozen {
            st.frozen = false;
            // Re-base the source count so the stopped stretch is not counted.
            st.origin_src = regs.source(&st, tick);
        }
        regs.publish(&st);
    }

    fn warm_reset(regs: &Regs) {
        {
            let mut st = regs.state.lock();
            let tick = st.tick;
            let frozen = st.frozen;
            *st = State::reset(tick);
            st.frozen = frozen;
            regs.publish(&st);
        }
        regs.drive_irq();
    }
}

impl Device for Timer {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        Timer::warm_reset(&self.regs);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.regs.state.lock();
        w.write_u32(st.load)?;
        w.write_u32(st.config)?;
        w.write_bool(st.flag)?;
        w.write_bool(st.it_en)?;
        w.write_u8(match st.mode {
            Mode::Stopped => 0,
            Mode::Counting => 1,
            Mode::Paused => 2,
            Mode::Wedged => 3,
        })?;
        w.write_u32(st.val)?;
        w.write_u64(st.origin_src)?;
        w.write_u64(st.tick)?;
        w.write_bool(st.irq_latch)?;
        w.write_bool(st.frozen)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let st = State {
            load: r.read_u32()? & 0xffff,
            config: r.read_u32()? & CONFIG_MASK,
            flag: r.read_bool()?,
            it_en: r.read_bool()?,
            mode: match r.read_u8()? {
                1 => Mode::Counting,
                2 => Mode::Paused,
                3 => Mode::Wedged,
                _ => Mode::Stopped,
            },
            val: r.read_u32()? & 0xffff,
            origin_src: r.read_u64()?,
            tick: r.read_u64()?,
            irq_latch: false,
            frozen: false,
        };
        let st = State {
            irq_latch: r.read_bool()?,
            frozen: r.read_bool()?,
            ..st
        };
        {
            let mut live = self.regs.state.lock();
            *live = st;
            self.regs.publish(&live);
        }
        self.regs.drive_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "irq" {
            *self.regs.irq.lock() = Some(source);
            return Ok(());
        }
        common::ok_or_unknown(self.regs.common.connect(port, &source), port, CLASS_NAME)
    }

    fn announce(&self, port: &str) {
        if port == "irq" {
            self.regs.drive_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port == "standby" {
            let weak = Arc::downgrade(&self.regs);
            return Some(self.regs.common.input(
                sources,
                crate::core::wire::Resolve::Or,
                Arc::new(move |high| {
                    if let Some(regs) = weak.upgrade() {
                        Timer::set_standby(&regs, high);
                    }
                }),
            ));
        }
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    regs.lazy.sync_marked();
                    Timer::warm_reset(&regs);
                }
            })),
        )
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.lazy.tick()
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.lazy.next()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Timer {}

/// The `st31.timer` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 16-bit down-counter with prescaler, auto-reload and pause/resume",
    properties: &[
        PropertySpec {
            name: "cpu-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the CPU clock domain's rate, to derive the CLK-pin source (default 27.5 MHz)",
        },
        PropertySpec {
            name: "ext-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the external CLK pin's rate (default 7.5 MHz)",
        },
    ],
    construct: |props| Ok(Box::new(Timer::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Timer::new(props)?)))
}

/// What the validator should know about `st31.timer`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("cpu-hz", ValueKind::Uint))
            .prop(PropSchema::new("ext-hz", ValueKind::Uint))
            .prop(PropSchema::new("clock", ValueKind::Link))
            .region("")
            .region("regs")
            .port("irq", PortDir::Out)
            .port("standby", PortDir::In),
        false,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn peek(t: &Timer, off: u64) -> u32 {
        let mut b = [0u8; 4];
        t.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(t: &Timer, off: u64, v: u32) {
        t.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn a_snapshot_round_trips() {
        let t = Timer::build(27_500_000, 7_500_000);
        poke(&t, 0x0c, 3 << 16);
        poke(&t, 0x04, 10);
        poke(&t, 0x08, CTRL_START);
        t.advance_to(40);
        let fresh = Timer::build(27_500_000, 7_500_000);
        crate::dev::st31::common::assert_round_trip(&t, &fresh);
    }

    #[test]
    fn a_one_shot_on_stable_takes_twice_its_count() {
        let t = Timer::build(27_500_000, 7_500_000);
        assert_eq!(peek(&t, 0x10), 0x2);
        poke(&t, 0x0c, 2 << 8);
        poke(&t, 0x04, 100);
        poke(&t, 0x08, CTRL_START);
        assert_eq!(peek(&t, 0x10), 0x9);
        t.advance_to(199);
        assert_eq!(peek(&t, 0x14), 0);
        assert_eq!(peek(&t, 0x00), 1);
        t.advance_to(200);
        assert_eq!(peek(&t, 0x14), 1);
        assert_eq!(peek(&t, 0x10), 0x2);
        // rc: writing 1 keeps it, 0 clears it.
        poke(&t, 0x14, 1);
        assert_eq!(peek(&t, 0x14), 1);
        poke(&t, 0x14, 0);
        assert_eq!(peek(&t, 0x14), 0);
    }

    #[test]
    fn prescaler_pause_and_resume() {
        let t = Timer::build(27_500_000, 7_500_000);
        poke(&t, 0x0c, 3 << 16);
        poke(&t, 0x04, 10);
        poke(&t, 0x08, CTRL_START);
        t.advance_to(40);
        assert_eq!(peek(&t, 0x00), 5);
        poke(&t, 0x08, CTRL_PAUSE);
        assert_eq!(peek(&t, 0x10), 0x5);
        t.advance_to(400);
        assert_eq!(peek(&t, 0x00), 5);
        poke(&t, 0x08, CTRL_RESUME);
        t.advance_to(440);
        assert_eq!(peek(&t, 0x00), 0);
        assert_eq!(peek(&t, 0x14), 1);
    }

    #[test]
    fn autoreload_keeps_going_and_load_zero_does_not_start() {
        let t = Timer::build(27_500_000, 7_500_000);
        poke(&t, 0x08, CTRL_START);
        assert_eq!(peek(&t, 0x10), 0x2);
        poke(&t, 0x0c, 1);
        poke(&t, 0x04, 4);
        poke(&t, 0x08, CTRL_START);
        t.advance_to(10);
        assert_eq!(peek(&t, 0x10), 0x9);
        assert_eq!(peek(&t, 0x00), 2);
        // Read-only while running.
        poke(&t, 0x04, 9);
        assert_eq!(peek(&t, 0x04), 4);
    }

    #[test]
    fn the_rf_clock_wedges_the_timer() {
        let t = Timer::build(27_500_000, 7_500_000);
        poke(&t, 0x0c, 3 << 8);
        poke(&t, 0x04, 4);
        poke(&t, 0x08, CTRL_START);
        assert_eq!(peek(&t, 0x10), 0);
        poke(&t, 0x08, CTRL_STOP);
        assert_eq!(peek(&t, 0x10), 0);
        poke(&t, 0x08, CTRL_SWRST);
        assert_eq!(peek(&t, 0x10), 0x2);
    }

    #[test]
    fn the_clk_pin_is_counted_exactly() {
        // 7.5 MHz against 27.5 MHz: 3 ticks per 11 cycles.
        let t = Timer::build(27_500_000, 7_500_000);
        poke(&t, 0x0c, 1 << 8);
        poke(&t, 0x04, 300);
        poke(&t, 0x08, CTRL_START);
        t.advance_to(1100);
        assert_eq!(peek(&t, 0x00), 0);
        assert_eq!(peek(&t, 0x14), 1);
    }
}

#[cfg(test)]
mod edge_tests {
    use super::*;

    fn poke(t: &Timer, off: u64, v: u32) {
        t.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn an_end_while_masked_is_lost_and_one_enabled_raises_until_acknowledged() {
        let t = Timer::build(27_500_000, 7_500_000);
        poke(&t, 0x04, 10);
        poke(&t, 0x08, CTRL_START);
        t.advance_to(20);
        assert!(t.regs.state.lock().flag);
        poke(&t, 0x1c, 1);
        assert!(!Regs::irq_level(&t.regs.state.lock()), "masked event lost");
        poke(&t, 0x14, 0);
        poke(&t, 0x08, CTRL_START);
        t.advance_to(40);
        assert!(Regs::irq_level(&t.regs.state.lock()));
        poke(&t, 0x14, 0);
        assert!(!Regs::irq_level(&t.regs.state.lock()));
    }
}
