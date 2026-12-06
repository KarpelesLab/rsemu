//! The ESP32-S3's system timer (SYSTIMER, `0x6002_3000`): two 52-bit
//! counters and three comparators.
//!
//! # What is modelled (ESP32-S3 TRM v1.8 chapter 11)
//!
//! * Two counter units counting the timer clock (16 MHz on every S3 — the
//!   crystal divided down, §11.3) while `TIMER_UNITn_WORK_EN` is set in
//!   `SYSTIMER_CONF` (unit 0's resets set, unit 1's clear). `UNITn_OP.UPDATE`
//!   latches the count into `UNITn_VALUE_HI/LO` and sets `VALUE_VALID`;
//!   `UNITn_LOAD` copies `UNITn_LOAD_HI/LO` into the count.
//! * Three comparators. `TARGETn_CONF.TIMER_UNIT_SEL` picks the unit;
//!   `COMPn_LOAD` makes the configuration effective — in target mode the
//!   alarm value is `TARGETn_HI/LO`, in period mode (`PERIOD_MODE`) it is
//!   the count at the load plus `PERIOD`, and every period after; a loaded
//!   comparator switched to period mode counts its period from the switch,
//!   the order ESP-IDF programs them in. With
//!   `TARGETn_WORK_EN` a comparator whose unit reaches (or has passed) its
//!   alarm value sets its `INT_RAW` bit; a period comparator re-arms one
//!   period on. `REAL_TARGETn_LO/HI` read the effective value.
//! * The interrupt quartet, and `target0`..`target2`, the matrix's sources
//!   57 to 59.
//!
//! The counters' stall-on-debug bits and the clock gate are stored: no
//! debugger halts these cores in a way the timer could see.
//!
//! # Time
//!
//! Lazily advanced on the timer clock (`clock =` 16 MHz): a count is ticks
//! since an epoch, and the scheduler hears only of the next alarm.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, IntBits, Lazy, NEVER, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::sched::LazyHandle;
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32s3.systimer";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x100;

const WORDS: usize = (WINDOW_LEN / 4) as usize;
const MASK: u64 = (1 << 52) - 1;

const CONF: u32 = 0x00;
const UNIT_OP: u32 = 0x04;
const UNIT_LOAD_HI: u32 = 0x0c;
const TARGET_HI: u32 = 0x1c;
const TARGET_CONF: u32 = 0x34;
const UNIT_VALUE_HI: u32 = 0x40;
const COMP_LOAD: u32 = 0x50;
const UNIT_LOAD: u32 = 0x5c;
const INT_ENA: u32 = 0x64;
const INT_RAW: u32 = 0x68;
const INT_CLR: u32 = 0x6c;
const INT_ST: u32 = 0x70;
const REAL_TARGET_LO: u32 = 0x74;
const DATE: u32 = 0xfc;
const UPDATE: u32 = 1 << 30;
const VALUE_VALID: u32 = 1 << 29;
const PERIOD_MODE: u32 = 1 << 30;
const UNIT_SEL: u32 = 1 << 31;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Unit {
    base: u64,
    epoch: u64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Comparator {
    /// The effective alarm value, set by `COMPn_LOAD`.
    target: u64,
    /// Whether a load has made it effective.
    loaded: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u32>,
    units: [Unit; 2],
    comps: [Comparator; 3],
    ints: IntBits,
}

impl State {
    fn reset(now: u64) -> State {
        let mut regs = alloc::vec![0u32; WORDS];
        regs[(CONF / 4) as usize] = 0x4600_0000;
        regs[(DATE / 4) as usize] = 0x0201_2251;
        State {
            regs,
            units: [Unit {
                base: 0,
                epoch: now,
            }; 2],
            comps: [Comparator::default(); 3],
            ints: IntBits::default(),
        }
    }

    fn reg(&self, off: u32) -> u32 {
        self.regs[(off / 4) as usize]
    }

    fn set(&mut self, off: u32, v: u32) {
        self.regs[(off / 4) as usize] = v;
    }

    fn working(&self, u: usize) -> bool {
        self.reg(CONF) & (1 << (30 - u)) != 0
    }

    fn value(&self, u: usize, now: u64) -> u64 {
        let unit = self.units[u];
        if self.working(u) {
            unit.base.wrapping_add(now.saturating_sub(unit.epoch)) & MASK
        } else {
            unit.base
        }
    }

    fn rebase(&mut self, u: usize, now: u64) {
        self.units[u] = Unit {
            base: self.value(u, now),
            epoch: now,
        };
    }

    fn comp_conf(&self, c: usize) -> u32 {
        self.reg(TARGET_CONF + 4 * c as u32)
    }

    fn comp_unit(&self, c: usize) -> usize {
        usize::from(self.comp_conf(c) & UNIT_SEL != 0)
    }

    fn comp_enabled(&self, c: usize) -> bool {
        self.reg(CONF) & (1 << (24 - c)) != 0 && self.comps[c].loaded
    }

    /// The tick comparator `c` fires at.
    fn alarm_at(&self, c: usize, now: u64) -> u64 {
        if !self.comp_enabled(c) {
            return NEVER;
        }
        let u = self.comp_unit(c);
        let v = self.value(u, now);
        let t = self.comps[c].target;
        if t <= v {
            return now;
        }
        if !self.working(u) {
            return NEVER;
        }
        now.saturating_add(t - v)
    }

    fn next(&self, now: u64) -> u64 {
        (0..3).map(|c| self.alarm_at(c, now)).min().unwrap_or(NEVER)
    }

    /// Make comparator `c`'s configuration effective.
    fn load_comp(&mut self, c: usize, now: u64) {
        let conf = self.comp_conf(c);
        let u = self.comp_unit(c);
        let target = if conf & PERIOD_MODE != 0 {
            self.value(u, now)
                .wrapping_add(u64::from(conf & 0x3ff_ffff))
                & MASK
        } else {
            let o = TARGET_HI + 8 * c as u32;
            (u64::from(self.reg(o) & 0xf_ffff) << 32) | u64::from(self.reg(o + 4))
        };
        self.comps[c] = Comparator {
            target,
            loaded: true,
        };
    }
}

struct Shared {
    state: Mutex<State>,
    lazy: Lazy,
    outs: [OutPin; 3],
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared").finish_non_exhaustive()
    }
}

impl Shared {
    fn publish(&self, s: &State) {
        self.lazy.publish(s.next(self.lazy.now()));
    }

    fn drive(&self) {
        let st = self.state.lock().ints.st();
        for (i, pin) in self.outs.iter().enumerate() {
            pin.drive(st & (1 << i) != 0);
        }
    }

    fn advance_to(&self, target: u64) {
        {
            let mut s = self.state.lock();
            loop {
                let now = self.lazy.now();
                let next = s.next(now);
                if next == NEVER || next > target {
                    break;
                }
                let at = next.max(now);
                self.lazy.set_now(at);
                for c in 0..3 {
                    if s.alarm_at(c, at) <= at {
                        s.ints.raw |= 1 << c;
                        let conf = s.comp_conf(c);
                        if conf & PERIOD_MODE != 0 && conf & 0x3ff_ffff != 0 {
                            s.comps[c].target =
                                s.comps[c].target.wrapping_add(u64::from(conf & 0x3ff_ffff)) & MASK;
                        } else {
                            // A target-mode alarm fires once.
                            s.comps[c].loaded = false;
                        }
                    }
                }
            }
            if target > self.lazy.now() {
                self.lazy.set_now(target);
            }
            self.publish(&s);
        }
        self.drive();
    }
}

struct Regs(Arc<Shared>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        let sh = &self.0;
        sh.lazy.sync(debug);
        let s = sh.state.lock();
        match offset {
            INT_ENA => s.ints.ena,
            INT_RAW => s.ints.raw,
            INT_ST => s.ints.st(),
            INT_CLR | COMP_LOAD..=0x60 => 0,
            o @ REAL_TARGET_LO..=0x88 => {
                let c = ((o - REAL_TARGET_LO) / 8) as usize;
                let t = s.comps[c].target;
                if (o - REAL_TARGET_LO).is_multiple_of(8) {
                    t as u32
                } else {
                    (t >> 32) as u32
                }
            }
            o => s.reg(o),
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let sh = &self.0;
        sh.lazy.sync(false);
        {
            let mut s = sh.state.lock();
            let now = sh.lazy.now();
            let v = value & mask;
            match offset {
                CONF => {
                    s.rebase(0, now);
                    s.rebase(1, now);
                    let n = merge(s.reg(CONF), value, mask);
                    s.set(CONF, n);
                }
                o @ (UNIT_OP | 0x08) => {
                    let u = ((o - UNIT_OP) / 4) as usize;
                    if v & UPDATE != 0 {
                        let c = s.value(u, now);
                        let hi = UNIT_VALUE_HI + 8 * u as u32;
                        s.set(hi, ((c >> 32) as u32) & 0xf_ffff);
                        s.set(hi + 4, c as u32);
                        let op = s.reg(o) | VALUE_VALID;
                        s.set(o, op);
                    }
                }
                o @ (UNIT_LOAD | 0x60) => {
                    let u = ((o - UNIT_LOAD) / 4) as usize;
                    if v & 1 != 0 {
                        let hi = UNIT_LOAD_HI + 8 * u as u32;
                        let load =
                            (u64::from(s.reg(hi) & 0xf_ffff) << 32) | u64::from(s.reg(hi + 4));
                        s.units[u] = Unit {
                            base: load,
                            epoch: now,
                        };
                    }
                }
                o @ COMP_LOAD..=0x58 => {
                    if v & 1 != 0 {
                        s.load_comp(((o - COMP_LOAD) / 4) as usize, now);
                    }
                }
                o @ TARGET_CONF..=0x3c => {
                    // ESP-IDF loads a comparator and only then switches it
                    // to period mode (`systimer_hal_set_alarm_period`, then
                    // `systimer_hal_select_alarm_mode`): a loaded
                    // comparator turned periodic counts its period from
                    // there.
                    let c = ((o - TARGET_CONF) / 4) as usize;
                    let was = s.reg(o);
                    let n = merge(was, value, mask);
                    s.set(o, n);
                    if was & PERIOD_MODE == 0 && n & PERIOD_MODE != 0 && s.comps[c].loaded {
                        s.load_comp(c, now);
                    }
                }
                INT_ENA => s.ints.ena = merge(s.ints.ena, value, mask) & 7,
                INT_CLR => s.ints.raw &= !v,
                INT_RAW | INT_ST | DATE | UNIT_VALUE_HI..=0x4c | REAL_TARGET_LO..=0x88 => {}
                o => {
                    let n = merge(s.reg(o), value, mask);
                    s.set(o, n);
                }
            }
            sh.publish(&s);
        }
        sh.drive();
    }
}

/// The ESP32-S3's system timer.
pub struct SysTimer {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for SysTimer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SysTimer").finish_non_exhaustive()
    }
}

impl Default for SysTimer {
    fn default() -> SysTimer {
        SysTimer::with_defaults()
    }
}

impl SysTimer {
    /// A timer out of reset.
    #[must_use]
    pub fn with_defaults() -> SysTimer {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            lazy: Lazy::default(),
            outs: Default::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::new(Regs(Arc::clone(&shared))))) as Arc<dyn MemOps>,
        ));
        SysTimer { shared, region }
    }

    /// Build one from properties; it takes none (the count rate is its
    /// clock domain).
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<SysTimer> {
        props.reader().finish()?;
        Ok(SysTimer::with_defaults())
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        Regs(Arc::clone(&self.shared)).read(offset & !3, true)
    }
}

/// The `esp32s3.systimer` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 system timer: two 52-bit counters, three comparators in target or period mode",
    properties: &[],
    construct: |props| Ok(Box::new(SysTimer::new(props)?)),
};

impl Device for SysTimer {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let now = self.shared.lazy.now();
            let mut s = self.shared.state.lock();
            *s = State::reset(now);
            self.shared.publish(&s);
        }
        self.shared.drive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match super::port_index(port, "target", 3) {
            Some(n) => {
                self.shared.outs[n].connect(source);
                Ok(())
            }
            None => Err(super::no_port(CLASS_NAME, port, "`target0`..`target2`")),
        }
    }

    fn announce(&self, _port: &str) {
        for p in &self.shared.outs {
            p.forget();
        }
        self.shared.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        for v in &s.regs {
            w.write_u32(*v)?;
        }
        for u in s.units {
            w.write_u64(u.base)?;
            w.write_u64(u.epoch)?;
        }
        for c in s.comps {
            w.write_u64(c.target)?;
            w.write_bool(c.loaded)?;
        }
        w.write_u32(s.ints.raw)?;
        w.write_u32(s.ints.ena)?;
        w.write_u64(self.shared.lazy.now())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(0);
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        for u in &mut s.units {
            u.base = r.read_u64()?;
            u.epoch = r.read_u64()?;
        }
        for c in &mut s.comps {
            c.target = r.read_u64()?;
            c.loaded = r.read_bool()?;
        }
        s.ints.raw = r.read_u32()?;
        s.ints.ena = r.read_u32()?;
        let now = r.read_u64()?;
        {
            let mut slot = self.shared.state.lock();
            *slot = s;
            self.shared.lazy.set_now(now);
            self.shared.publish(&slot);
        }
        for p in &self.shared.outs {
            p.forget();
        }
        self.shared.drive();
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.lazy.now()
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.lazy.next()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }
}

impl Instance for SysTimer {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(SysTimer::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir};
    ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port("target0", PortDir::Out)
        .port("target1", PortDir::Out)
        .port("target2", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    fn w(t: &SysTimer, off: u32, v: u32) {
        Regs(Arc::clone(&t.shared)).write(off, v, !0);
    }

    #[test]
    fn unit_0_counts_and_latches_on_update() {
        let t = SysTimer::with_defaults();
        t.advance_to(16_000);
        w(&t, UNIT_OP, UPDATE);
        assert_ne!(t.peek(UNIT_OP) & VALUE_VALID, 0);
        assert_eq!(t.peek(UNIT_VALUE_HI + 4), 16_000);
        // Unit 1 is not working out of reset.
        w(&t, 0x08, UPDATE);
        assert_eq!(t.peek(UNIT_VALUE_HI + 12), 0);
    }

    #[test]
    fn a_target_alarm_fires_once_and_a_period_alarm_repeats() {
        let t = SysTimer::with_defaults();
        let p0 = Probe::new();
        let p1 = Probe::new();
        t.connect("target0", probe_wire(&p0)).unwrap();
        t.connect("target1", probe_wire(&p1)).unwrap();
        w(&t, INT_ENA, 0b11);
        // Comparator 0: target 1000.
        w(&t, TARGET_HI + 4, 1000);
        w(&t, COMP_LOAD, 1);
        // Comparator 1: every 300.
        w(&t, TARGET_CONF + 4, PERIOD_MODE | 300);
        w(&t, COMP_LOAD + 4, 1);
        w(&t, CONF, 0x4600_0000 | (1 << 24) | (1 << 23));
        assert_eq!(t.next_event_tick(), Some(300));
        t.advance_to(299);
        assert!(!p1.high());
        t.advance_to(300);
        assert!(p1.high());
        w(&t, INT_CLR, 2);
        t.advance_to(600);
        assert!(p1.high(), "again a period on");
        t.advance_to(1000);
        assert!(p0.high());
        w(&t, INT_CLR, 1);
        t.advance_to(5000);
        assert!(!p0.high(), "a target alarm fires once");
        assert_eq!(t.peek(REAL_TARGET_LO), 1000);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let t = SysTimer::with_defaults();
        w(&t, TARGET_HI + 4, 5000);
        w(&t, COMP_LOAD, 1);
        w(&t, CONF, 0x4600_0000 | (1 << 24));
        t.advance_to(100);
        let restored = SysTimer::with_defaults();
        snapshot_round_trip(&t, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.next_event_tick(), Some(5000));
    }
}
