//! The RP2350 tick generators (`TICKS`, datasheet §8.5).
//!
//! Six generators, each three registers:
//!
//! | Offset | Generator | Feeds |
//! | --- | --- | --- |
//! | `0x00` | `PROC0` | core 0's SysTick reference |
//! | `0x0c` | `PROC1` | core 1's SysTick reference |
//! | `0x18` | `TIMER0` | [`rp.timer`](super::timer) TIMER0 |
//! | `0x24` | `TIMER1` | `rp.timer` TIMER1 |
//! | `0x30` | `WATCHDOG` | [`rp.watchdog`](super::watchdog) |
//! | `0x3c` | `RISCV` | the RISC-V platform timer |
//!
//! | `+0x0` | `CTRL` | `ENABLE` (bit 0, RW), `RUNNING` (bit 1, RO) |
//! | --- | --- | --- |
//! | `+0x4` | `CYCLES` | 9 bits: `clk_ref` cycles per tick |
//! | `+0x8` | `COUNT` | 9 bits, RO: cycles left before the next tick |
//!
//! Each generator divides `clk_ref` by `CYCLES`; the SDK's `tick_start`
//! writes 12 for a 12 MHz crystal, which is the 1 µs tick the system timers
//! count.
//!
//! # How a tick reaches its consumer
//!
//! Nothing here counts. A generator has two effects on the machine, through
//! two seams ([`tickin`](super::tickin) has the why):
//!
//! * **Rate.** A generator given an object name — `timer0 = "tick_timer0"` —
//!   re-rates that object's clock domain to *parent ÷ `CYCLES`* through
//!   [`ClockControl`], exactly as `st.rcc` drives `sysclk`. The machine file
//!   must hang the named `clock` object directly off `clk_ref`
//!   (`clock = clk_ref / 12`), because a rating is against the parent. The
//!   request is made whenever `CYCLES` is non-zero, enabled or not, and lands
//!   at the next scheduling boundary.
//! * **Gate.** Each generator drives an output pin of its own name, high
//!   while `ENABLE` is set and `CYCLES` is non-zero. The consumer's `enable`
//!   input takes it and counts only while it is high.
//!
//! ```text
//! object tick_timer0 "clock" { clock = clk_ref / 12 }
//! object ticks  "rp.ticks" { timer0 = "tick_timer0" }
//! object timer0 "rp.timer" { clock = tick_timer0 }
//! wire ticks.timer0 -> timer0.enable
//! ```
//!
//! Out of reset every generator is disabled and `CYCLES` is zero, so nothing
//! downstream counts until firmware starts its tick, and the domain keeps the
//! rate the machine file declared until `CYCLES` is written.
//!
//! # A stopped reference
//!
//! The generators divide `clk_ref`, and a board says when that clock is not
//! running at all with the `stop` input — `rp.clocks`' `dormant`, high while
//! the chip is in the DORMANT state (datasheet §6.5.3). While it is high
//! every output is low whatever the registers say, so the timers and the
//! watchdog stand still with everything else, and they go on from where
//! they were when it falls. The registers are not touched: `RUNNING` still
//! reads set, which nothing can read while the processors' clock is stopped
//! too. The other input, `restart`, is the power-on state machine's
//! ([`resetin::Strobed`](super::resetin::Strobed)): the generators restart
//! with the clock generators.
//!
//! ```text
//! wire clocks.dormant -> ticks.stop
//! wire psm.clocks     -> ticks.restart
//! ```
//!
//! # Not modelled
//!
//! * `COUNT` has no live phase: it reads `CYCLES` while the generator runs
//!   and zero while it does not. Nothing in the SDK reads it.
//! * `RUNNING` follows `ENABLE` in the same write; the hardware's
//!   resynchronisation delay is not shown. `tick_is_running` polls it.
//! * `ENABLE` with `CYCLES` = 0 is taken as a generator that produces no
//!   tick (the pin stays low, `RUNNING` still reads set). The datasheet does
//!   not say what a zero divisor does.
//! * The phase of the tick against `clk_ref`: a re-rate starts a fresh edge.
//!
//! Sources: the RP2350 datasheet §8.5; pico-sdk `hardware/regs/ticks.h` and
//! `hardware_ticks/ticks.c` (BSD-3-Clause). No emulator source of any licence
//! was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::clock::{ClockControl, DomainId};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireSource};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.ticks";
const STATE_VERSION: u32 = 1;

/// How many generators there are.
pub const GENERATORS: usize = 6;

/// The generators, in register order: the name of each one's property and
/// of its output pin.
pub const NAMES: [&str; GENERATORS] = ["proc0", "proc1", "timer0", "timer1", "watchdog", "riscv"];

/// Bytes per generator: `CTRL`, `CYCLES`, `COUNT`.
const STRIDE: u64 = 0xc;

const CTRL_ENABLE: u32 = 1 << 0;
const CTRL_RUNNING: u32 = 1 << 1;
const CYCLES_MASK: u32 = 0x1ff;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    enable: [bool; GENERATORS],
    cycles: [u32; GENERATORS],
}

impl State {
    const POWER_ON: State = State {
        enable: [false; GENERATORS],
        cycles: [0; GENERATORS],
    };

    /// Whether generator `g` is producing a tick.
    fn ticking(&self, g: usize) -> bool {
        self.enable[g] && self.cycles[g] != 0
    }
}

#[derive(Debug)]
struct Registers {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    state: Mutex<State>,
    /// Which object the machine file named for each generator. Wiring.
    named: Vec<(usize, String)>,
    /// The domains those names resolved to, filled in at bind.
    domains: Mutex<Vec<(usize, DomainId)>>,
    /// The clock-control seam, or `None` for a device nobody registered.
    control: Mutex<Option<Arc<ClockControl>>>,
    /// The per-generator output pins.
    outs: Mutex<[Option<WireSource>; GENERATORS]>,
}

/// The input that stops every tick while it is high: `clk_ref`, which the
/// generators divide, is not running (`rp.clocks`' `dormant`).
pub const STOP_PIN: &str = "stop";

const STROBE_RESTART: u32 = 0;
const STROBE_STOP: u32 = 1;

impl Registers {
    /// Make generator `g`'s rate and pin agree with the registers. Called
    /// with **no lock held**.
    fn publish(&self, g: usize) {
        let (cycles, ticking) = {
            let state = self.state.lock();
            (state.cycles[g], state.ticking(g))
        };
        if cycles != 0 {
            let domain = self
                .domains
                .lock()
                .iter()
                .find(|(i, _)| *i == g)
                .map(|(_, d)| *d);
            let control = self.control.lock().clone();
            if let (Some(domain), Some(control)) = (domain, control) {
                // One tick per `cycles` cycles of the parent, which the
                // machine file made `clk_ref`.
                control.request(domain, 1, u64::from(cycles));
            }
        }
        // A generator with no reference clock produces nothing, whatever
        // its registers say.
        let ticking = ticking && !self.strobes.high(STROBE_STOP);
        let out = self.outs.lock()[g].clone();
        if let Some(out) = out {
            out.set(Level::from_bool(ticking));
        }
    }

    fn publish_all(&self) {
        for g in 0..GENERATORS {
            self.publish(g);
        }
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let g = (offset / STRIDE) as usize;
        if g >= GENERATORS {
            return Ok(0);
        }
        let state = self.state.lock();
        Ok(match offset % STRIDE {
            0x0 if state.enable[g] => CTRL_ENABLE | CTRL_RUNNING,
            0x4 => state.cycles[g],
            0x8 if state.ticking(g) => state.cycles[g],
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        let g = (offset / STRIDE) as usize;
        if g >= GENERATORS {
            return Ok(());
        }
        {
            let mut state = self.state.lock();
            match offset % STRIDE {
                0x0 => {
                    let old = u32::from(state.enable[g]);
                    state.enable[g] = op.apply(old, wdata) & CTRL_ENABLE != 0;
                }
                0x4 => state.cycles[g] = op.apply(state.cycles[g], wdata) & CYCLES_MASK,
                _ => return Ok(()),
            }
        }
        // Outward, after the critical section.
        self.publish(g);
        Ok(())
    }
}

/// The RP2350 tick generators.
#[derive(Debug)]
pub struct Ticks {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Ticks {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is not a string, or is one this
    /// class does not know.
    pub fn new(props: &Props) -> Result<Ticks> {
        let mut r = props.reader();
        let mut named = Vec::new();
        for (g, name) in NAMES.iter().enumerate() {
            if let Some(object) = r.optional_str(name)? {
                named.push((g, String::from(object)));
            }
        }
        r.finish()?;
        Ok(Ticks::with_named(named))
    }

    fn with_named(named: Vec<(usize, String)>) -> Ticks {
        let regs = Arc::new(Registers {
            strobes: Strobes::new(),
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            named,
            domains: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            control: Mutex::with_rank(LockRank::LEAF, None),
            outs: Mutex::with_rank(LockRank::WIRE, [const { None }; GENERATORS]),
        });
        let region = Arc::new(Region::io(
            "ticks",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Ticks { regs, region }
    }
}

impl Default for Ticks {
    fn default() -> Ticks {
        Ticks::with_named(Vec::new())
    }
}

impl Strobed for Registers {
    /// `restart` — the block's stage of the power-on state machine
    /// restarted: what a warm reset does to it — or `stop` going high.
    fn strobe(&self, which: u32) {
        if which == STROBE_RESTART {
            *self.state.lock() = State::POWER_ON;
        }
        self.publish_all();
    }

    /// `stop` fell: the reference clock is back and the ticks with it.
    fn released(&self, _which: u32) {
        self.publish_all();
    }
}

impl Device for Ticks {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Every generator stops; the domains keep the rate they had, which
        // nothing counts until `CYCLES` and `ENABLE` are written again.
        *self.regs.state.lock() = State::POWER_ON;
        self.regs.publish_all();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for g in 0..GENERATORS {
            w.write_bool(state.enable[g])?;
            w.write_u32(state.cycles[g])?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::POWER_ON;
        for g in 0..GENERATORS {
            state.enable[g] = r.read_bool()?;
            state.cycles[g] = r.read_u32()? & CYCLES_MASK;
        }
        *self.regs.state.lock() = state;
        // The pins and the ratings are derived: say them again. (A rating
        // nothing here asks for any more — `CYCLES` back at zero — is the
        // machine's clock chunk's to restore, and it does.)
        self.regs.publish_all();
        Ok(())
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        let which = match port {
            RESTART_PIN => STROBE_RESTART,
            STOP_PIN => STROBE_STOP,
            _ => return None,
        };
        Some(self.regs.strobes.sink(&self.regs, which, sources))
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(g) = NAMES.iter().position(|n| *n == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("the tick generators drive {}", NAMES.join(", ")),
            });
        };
        self.regs.outs.lock()[g] = Some(source);
        self.regs.publish(g);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if let Some(g) = NAMES.iter().position(|n| *n == port) {
            self.regs.publish(g);
        }
    }

    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        *self.regs.control.lock() = Some(control);
        self.regs.publish_all();
    }
}

impl Instance for Ticks {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        let mut resolved = Vec::with_capacity(self.regs.named.len());
        for (g, name) in &self.regs.named {
            let peer = ctx.peer(name)?;
            let domain = peer.domain().ok_or_else(|| Error::Config {
                at: String::from(ctx.path()),
                message: format!(
                    "`{}` names `{name}`, which has no clock domain of its own; declare it as \
                     `object {name} \"clock\" {{ clock = clk_ref / 12 }}`",
                    NAMES[*g]
                ),
            })?;
            resolved.push((*g, domain));
        }
        *self.regs.domains.lock() = resolved;
        Ok(())
    }
}

/// The `rp.ticks` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 tick generators: re-rate and gate the tick each timer and the watchdog count",
    properties: &[
        PropertySpec {
            name: "proc0",
            kind: ValueKind::Str,
            required: false,
            summary: "the object whose clock domain is core 0's SysTick tick; it must hang \
                      directly off clk_ref",
        },
        PropertySpec {
            name: "proc1",
            kind: ValueKind::Str,
            required: false,
            summary: "the object whose clock domain is core 1's SysTick tick",
        },
        PropertySpec {
            name: "timer0",
            kind: ValueKind::Str,
            required: false,
            summary: "the object whose clock domain is TIMER0's tick",
        },
        PropertySpec {
            name: "timer1",
            kind: ValueKind::Str,
            required: false,
            summary: "the object whose clock domain is TIMER1's tick",
        },
        PropertySpec {
            name: "watchdog",
            kind: ValueKind::Str,
            required: false,
            summary: "the object whose clock domain is the watchdog's tick",
        },
        PropertySpec {
            name: "riscv",
            kind: ValueKind::Str,
            required: false,
            summary: "the object whose clock domain is the RISC-V platform timer's tick",
        },
    ],
    construct: |props| Ok(Box::new(Ticks::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ticks::new(props)?)))
}

/// What the validator should know about `rp.ticks`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)
        .port(STOP_PIN, crate::machine::validate::PortDir::In).region("").region("regs");
    for name in NAMES {
        schema = schema
            .prop(PropSchema::new(name, ValueKind::Str))
            .port(name, PortDir::Out);
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::props::Value;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const TIMER0_CTRL: u64 = 0x18;
    const TIMER0_CYCLES: u64 = 0x1c;
    const TIMER0_COUNT: u64 = 0x20;
    const WATCHDOG_CTRL: u64 = 0x30;

    fn read(dev: &Ticks, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Ticks, offset: u64, value: u32) {
        let ops = Aliased(Arc::clone(&dev.regs));
        ops.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn tick_start_raises_the_pin_and_tick_stop_drops_it() {
        let dev = Ticks::default();
        let (_w, timer0) = watch(&dev, "timer0");
        let (_w2, watchdog) = watch(&dev, "watchdog");
        assert_eq!(read(&dev, TIMER0_CTRL), 0);
        assert!(!timer0.is_high());

        // The SDK's `tick_start(TICK_TIMER0, 12)`.
        write(&dev, TIMER0_CYCLES, 12);
        assert!(!timer0.is_high(), "CYCLES alone starts nothing");
        write(&dev, TIMER0_CTRL, CTRL_ENABLE);
        assert_eq!(read(&dev, TIMER0_CTRL), CTRL_ENABLE | CTRL_RUNNING);
        assert_eq!(read(&dev, TIMER0_CYCLES), 12);
        assert_eq!(read(&dev, TIMER0_COUNT), 12);
        assert!(timer0.is_high());
        assert!(!watchdog.is_high(), "each generator is its own");

        // `tick_stop`: `hw_clear_bits(&ctrl, ENABLE)`.
        write(&dev, 0x3000 + TIMER0_CTRL, CTRL_ENABLE);
        assert_eq!(read(&dev, TIMER0_CTRL), 0);
        assert_eq!(read(&dev, TIMER0_COUNT), 0);
        assert!(!timer0.is_high());
    }

    #[test]
    fn a_zero_divisor_produces_no_tick() {
        let dev = Ticks::default();
        let (_w, watchdog) = watch(&dev, "watchdog");
        write(&dev, WATCHDOG_CTRL, 0xffff_ffff);
        assert_eq!(read(&dev, WATCHDOG_CTRL), CTRL_ENABLE | CTRL_RUNNING);
        assert!(!watchdog.is_high());
        write(&dev, WATCHDOG_CTRL + 4, 0xffff_ffff);
        assert_eq!(read(&dev, WATCHDOG_CTRL + 4), CYCLES_MASK);
        assert!(watchdog.is_high());
        // COUNT is read-only, and there is nothing past RISCV_COUNT.
        write(&dev, WATCHDOG_CTRL + 8, 5);
        assert_eq!(read(&dev, WATCHDOG_CTRL + 8), CYCLES_MASK);
        write(&dev, 0x48, 1);
        assert_eq!(read(&dev, 0x48), 0);
    }

    #[test]
    fn cycles_re_rates_the_named_domain() {
        let dev = Ticks::with_named(vec![(2, String::from("tick_timer0"))]);
        let mut forest = crate::core::clock::ClockForest::new();
        let osc = forest
            .add_oscillator("clk_ref", crate::core::clock::Rational::integer(12_000_000))
            .unwrap();
        let tick = forest.add_domain("tick_timer0", osc, 1, 12).unwrap();
        *dev.regs.domains.lock() = vec![(2, tick)];
        let control = Arc::new(ClockControl::new());
        Device::attach_clock_control(&dev, Arc::clone(&control));
        assert!(!control.is_pending(), "CYCLES = 0 asks for nothing");

        write(&dev, TIMER0_CYCLES, 24);
        let batch = control.take();
        assert_eq!(batch.len(), 1);
        forest.set_ratings(&batch).unwrap();
        assert_eq!(
            forest.domain_frequency(tick).unwrap(),
            crate::core::clock::Rational::integer(500_000)
        );
        // Another generator's CYCLES names no domain and asks for nothing.
        write(&dev, WATCHDOG_CTRL + 4, 12);
        assert!(!control.is_pending());
    }

    #[test]
    fn a_reset_stops_every_generator() {
        let dev = Ticks::default();
        let (_w, timer0) = watch(&dev, "timer0");
        write(&dev, TIMER0_CYCLES, 12);
        write(&dev, TIMER0_CTRL, 1);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(*dev.regs.state.lock(), State::POWER_ON);
        assert!(!timer0.is_high());
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Ticks::default();
        write(&saved, TIMER0_CYCLES, 12);
        write(&saved, TIMER0_CTRL, 1);
        write(&saved, WATCHDOG_CTRL + 4, 24);
        let restored = Ticks::default();
        let (_w, timer0) = watch(&restored, "timer0");
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        assert!(timer0.is_high(), "the pins are driven again on load");
    }

    #[test]
    fn the_class_takes_object_names_and_nothing_else() {
        let props = Props::new().with("timer0", Value::from("tick_timer0"));
        let dev = Ticks::new(&props).unwrap();
        assert_eq!(dev.regs.named, vec![(2, String::from("tick_timer0"))]);
        assert!(Ticks::new(&Props::new().with("timer2", Value::from("x"))).is_err());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named("riscv").map(|p| p.dir), Some(PortDir::Out));
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(Device::connect(&dev, "timer2", WireSource::new(wire, ids.alloc())).is_err());
    }
}
