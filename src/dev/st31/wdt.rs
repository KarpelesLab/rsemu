//! The ST31 watchdog, `st31.wdt`, at `0x4000_2B00`.
//!
//! `docs/platforms/st31h320.md`, "Security controller and watchdog", "Watchdog timer":
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `WDT_VAL` | the 16-bit down-counter |
//! | `0x04` | `WDT_LOAD` | the load value; 0 does not start |
//! | `0x08` | `WDT_CTRL` (w) | `[1] STOP`, `[0] START` |
//! | `0x0C` | `WDT_CONFIG` | `[8] CLK_SEL` (0 CPU, 1 STABLE), `[1] RELOAD_CFG`, `[0] RELOAD_EN`; writable only while stopped |
//! | `0x10` | `WDT_STAT` | `[1] STOPPED`, `[0] RUNNING`; resets to RUNNING |
//!
//! The watchdog is **running when user code starts** and must be stopped
//! within about 300 cycles. Its load value at reset is undefined in the notes
//! (`0x0000_xxxx`); this model starts it from `0xFFFF` on the CPU clock, the
//! longest the hardware allows, because the vendor boot ROM's choice cannot be
//! read and a stand-in that cut the user code's margin would be the wrong side
//! to err on.
//!
//! Reaching 0 pulses `wdg-err` (to [`st31.sec`](super::sec), which logs
//! `WDG_ERR` and takes the reaction — a warm reset by default, observed) and
//! stops the counter.
//!
//! **Reload.** With `RELOAD_EN` and `RELOAD_CFG = 0`, writing `WDT_LOAD` with
//! the value it already holds re-arms the counter, and writing a different
//! value is itself a reaction. With `RELOAD_EN | RELOAD_CFG`, each accepted
//! step-counter update (`step`, from `st31.sec`) re-arms it. Without
//! `RELOAD_EN`, a `LOAD` write while running is ignored.
//!
//! Lazily advanced on the CPU clock domain; STABLE is one tick in two.

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::props::ValueKind;
use crate::core::sched::LazyHandle;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, Resolve, WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

use super::common::{self, Common, Lazy};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.wdt";
const STATE_VERSION: u32 = 1;
/// The decoded window.
pub const REGISTER_BYTES: u64 = 0x14;

/// What `WDT_LOAD` holds out of reset in this model.
pub const RESET_LOAD: u32 = 0xffff;

const CONFIG_RELOAD_EN: u32 = 1 << 0;
const CONFIG_RELOAD_CFG: u32 = 1 << 1;
const CONFIG_CLK_STABLE: u32 = 1 << 8;
const CONFIG_MASK: u32 = CONFIG_RELOAD_EN | CONFIG_RELOAD_CFG | CONFIG_CLK_STABLE;

#[derive(Debug, Clone, Copy)]
struct State {
    load: u32,
    config: u32,
    running: bool,
    /// Standby: the clocks are stopped.
    frozen: bool,
    /// `VAL` as of `origin`.
    val: u32,
    origin: u64,
    tick: u64,
}

impl State {
    fn reset(tick: u64) -> State {
        State {
            load: RESET_LOAD,
            config: 0,
            running: true,
            frozen: false,
            val: RESET_LOAD,
            origin: tick,
            tick,
        }
    }

    fn per_tick(&self) -> u64 {
        if self.config & CONFIG_CLK_STABLE != 0 {
            2
        } else {
            1
        }
    }

    /// Bring `val` to `target`. Returns whether it expired.
    fn update(&mut self, target: u64) -> bool {
        let mut fired = false;
        if self.frozen {
            self.origin = self.origin.max(target);
        } else if self.running && target > self.origin {
            let per = self.per_tick();
            let decs = (target - self.origin) / per;
            if decs >= u64::from(self.val) {
                self.val = 0;
                self.running = false;
                fired = true;
            } else {
                self.val -= decs as u32;
                self.origin += decs * per;
            }
        }
        self.tick = self.tick.max(target);
        fired
    }

    fn next_event(&self) -> Option<u64> {
        (self.running && !self.frozen)
            .then(|| (self.origin + u64::from(self.val) * self.per_tick()).max(self.tick + 1))
    }

    fn rearm(&mut self) {
        self.val = self.load;
        self.origin = self.tick;
        self.running = self.load != 0;
    }
}

struct Regs {
    common: Arc<Common>,
    state: Mutex<State>,
    lazy: Lazy,
    err: Mutex<Option<WireSource>>,
    /// The chip's reset is held (`rst` high).
    held: crate::core::sync::AtomicBool,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    fn publish(&self, st: &State) {
        self.lazy.publish(st.tick, st.next_event());
    }

    fn fire(&self) {
        let src = self.err.lock().clone();
        if let Some(src) = src {
            src.pulse(Level::High);
        }
    }

    fn advance_to(&self, target: u64) {
        let fired = {
            let mut st = self.state.lock();
            let fired = st.update(target);
            self.publish(&st);
            fired
        };
        if fired {
            self.fire();
        }
    }

    fn step(&self) {
        self.lazy.sync_marked();
        let mut st = self.state.lock();
        if st.running
            && st.config & (CONFIG_RELOAD_EN | CONFIG_RELOAD_CFG)
                == CONFIG_RELOAD_EN | CONFIG_RELOAD_CFG
        {
            st.rearm();
            self.publish(&st);
        }
    }

    fn read_reg(&self, offset: u64) -> Option<u32> {
        let st = self.state.lock();
        Some(match offset {
            0x00 => st.val,
            0x04 => st.load,
            0x08 => 0,
            0x0c => st.config,
            0x10 => {
                if st.running {
                    1
                } else {
                    2
                }
            }
            _ => return None,
        })
    }

    /// `None` for an undecoded offset, else whether a reaction is due.
    fn write_reg(&self, offset: u64, value: u32) -> Option<bool> {
        let mut st = self.state.lock();
        let mut fire = false;
        match offset {
            0x00 | 0x10 => {}
            0x04 => {
                let value = value & 0xffff;
                if !st.running {
                    st.load = value;
                } else if st.config & (CONFIG_RELOAD_EN | CONFIG_RELOAD_CFG) == CONFIG_RELOAD_EN {
                    if value == st.load {
                        st.rearm();
                    } else {
                        fire = true;
                    }
                }
            }
            0x08 => {
                if value & 2 != 0 {
                    st.running = false;
                } else if value & 1 != 0 && !st.running {
                    st.rearm();
                }
            }
            0x0c => {
                if !st.running {
                    st.config = value & CONFIG_MASK;
                }
            }
            _ => return None,
        }
        self.publish(&st);
        Some(fire)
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
            Some(fire) => {
                if fire {
                    self.fire();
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

/// The ST31 watchdog.
#[derive(Debug)]
pub struct Wdt {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl Wdt {
    /// Validate `props` and build the watchdog.
    ///
    /// # Errors
    ///
    /// An unknown property.
    pub fn new(props: &Props) -> Result<Wdt> {
        let mut r = props.reader();
        r.touch("clock");
        r.finish()?;
        Ok(Wdt::build())
    }

    /// Build one directly.
    #[must_use]
    pub fn build() -> Wdt {
        let regs = Arc::new(Regs {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            lazy: Lazy::new(),
            err: Mutex::with_rank(LockRank::WIRE, None),
            held: crate::core::sync::AtomicBool::new(false),
        });
        regs.publish(&regs.state.lock().clone());
        let region = Arc::new(Region::io(
            "wdt",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Wdt { regs, region }
    }

    /// Advance to `tick` of the CPU clock domain.
    pub fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    /// Whether the watchdog is counting.
    #[must_use]
    pub fn running(&self) -> bool {
        self.regs.state.lock().running
    }

    /// The chip's reset: while it is held (`rst` high) the watchdog stands
    /// still — nothing on the chip is clocked — and it comes out of reset
    /// running from its reset load, which is the moment the user-code
    /// deadline starts.
    fn warm_reset(regs: &Regs, held: bool) {
        let mut st = regs.state.lock();
        let tick = st.tick;
        *st = State::reset(tick);
        st.running = !held;
        regs.publish(&st);
    }
}

impl Device for Wdt {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let held = self.regs.held.load(crate::core::sync::Ordering::Acquire);
        Wdt::warm_reset(&self.regs, held);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.regs.state.lock();
        w.write_u32(st.load)?;
        w.write_u32(st.config)?;
        w.write_bool(st.running)?;
        w.write_u32(st.val)?;
        w.write_u64(st.origin)?;
        w.write_u64(st.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let st = State {
            load: r.read_u32()? & 0xffff,
            config: r.read_u32()? & CONFIG_MASK,
            running: r.read_bool()?,
            frozen: false,
            val: r.read_u32()? & 0xffff,
            origin: r.read_u64()?,
            tick: r.read_u64()?,
        };
        let mut live = self.regs.state.lock();
        *live = st;
        self.regs.publish(&live);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "wdg-err" {
            *self.regs.err.lock() = Some(source);
            return Ok(());
        }
        common::ok_or_unknown(self.regs.common.connect(port, &source), port, CLASS_NAME)
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port == "standby" {
            let weak = Arc::downgrade(&self.regs);
            return Some(self.regs.common.input(
                sources,
                Resolve::Or,
                Arc::new(move |high| {
                    if let Some(regs) = weak.upgrade() {
                        regs.lazy.sync_marked();
                        let mut st = regs.state.lock();
                        let tick = st.tick;
                        let _ = st.update(tick);
                        st.frozen = high;
                        if !high {
                            st.origin = st.origin.max(tick);
                        }
                        regs.publish(&st);
                    }
                }),
            ));
        }
        if port == "step" {
            let weak = Arc::downgrade(&self.regs);
            return Some(self.regs.common.input(
                sources,
                Resolve::Or,
                Arc::new(move |high| {
                    if high && let Some(regs) = weak.upgrade() {
                        regs.step();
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
                if let Some(regs) = weak.upgrade() {
                    regs.lazy.sync_marked();
                    regs.held.store(high, crate::core::sync::Ordering::Release);
                    Wdt::warm_reset(&regs, high);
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

impl Instance for Wdt {}

/// The `st31.wdt` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 watchdog: running out of reset, reloaded by LOAD rewrite or by the step counter",
    properties: &[],
    construct: |props| Ok(Box::new(Wdt::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Wdt::new(props)?)))
}

/// What the validator should know about `st31.wdt`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("clock", ValueKind::Link))
            .region("")
            .region("regs")
            .port("wdg-err", PortDir::Out)
            .port("step", PortDir::In)
            .port("standby", PortDir::In),
        false,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn peek(t: &Wdt, off: u64) -> u32 {
        let mut b = [0u8; 4];
        t.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(t: &Wdt, off: u64, v: u32) {
        t.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn a_snapshot_round_trips() {
        let w = Wdt::build();
        poke(&w, 0x08, 2);
        poke(&w, 0x04, 0x1234);
        crate::dev::st31::common::assert_round_trip(&w, &Wdt::build());
    }

    #[test]
    fn it_runs_out_of_reset_and_stops_on_request() {
        let w = Wdt::build();
        assert_eq!(peek(&w, 0x10), 1);
        w.advance_to(100);
        assert_eq!(peek(&w, 0x00), RESET_LOAD - 100);
        poke(&w, 0x08, 2);
        assert_eq!(peek(&w, 0x10), 2);
    }

    #[test]
    fn it_expires() {
        let w = Wdt::build();
        poke(&w, 0x08, 2);
        poke(&w, 0x04, 0x1000);
        poke(&w, 0x08, 1);
        w.advance_to(0x1000);
        assert!(!w.running());
        assert_eq!(peek(&w, 0x00), 0);
    }

    #[test]
    fn a_load_rewrite_reloads() {
        let w = Wdt::build();
        poke(&w, 0x08, 2);
        poke(&w, 0x0c, CONFIG_RELOAD_EN);
        poke(&w, 0x04, 100);
        poke(&w, 0x08, 1);
        w.advance_to(90);
        poke(&w, 0x04, 100);
        assert_eq!(peek(&w, 0x00), 100);
        w.advance_to(180);
        assert!(w.running());
    }
}
