//! The RP2350's RISC-V platform timer (`MTIME`, datasheet §3.1.8): a
//! 64-bit counter in the SIO, and one comparator per core.
//!
//! | SIO offset | Register | |
//! | --- | --- | --- |
//! | `0x1a4` | `MTIME_CTRL` | `EN` (bit 0), `FULLSPEED` (1), `DBGPAUSE_CORE0/1` (2, 3); resets to `0xd` |
//! | `0x1b0`, `0x1b4` | `MTIME`, `MTIMEH` | the shared counter, read and written a half at a time |
//! | `0x1b8`, `0x1bc` | `MTIMECMP`, `MTIMECMPH` | **this core's** comparator; reset all ones |
//!
//! "The per-core interrupt is asserted whenever the current time indicated in
//! the `MTIME` registers is greater than or equal to that core's `MTIMECMP`":
//! `irq0` and `irq1` are those two levels. On an RP2350 each goes to the
//! core's `SIO_IRQ_MTIMECMP` (system interrupt 29) and, on a Hazard3, to
//! `mip.mtip` as well. It is "usable equally by the Arm and RISC-V
//! processors".
//!
//! The SIO is a hot block — GPIO, the FIFOs, the spinlocks — and the timer
//! is the one thing in it that moves by itself, so it is a device of its
//! own, mapped over the SIO's addresses for these registers:
//!
//! ```text
//! object tick_riscv "clock"    { clock = clk_ref / 12 }
//! object ticks      "rp.ticks" { riscv = "tick_riscv", … }
//! object mtime      "rp.mtime" { clock = tick_riscv, processors = [cpu0, cpu1] }
//! map mem 0xd00001a4 size 0x1c = mtime { priority = 1 }
//! wire ticks.riscv   -> mtime.enable
//! wire psm.sio       -> mtime.restart
//! wire mtime.irq0    -> cpu0.irq29
//! wire mtime.irq1    -> cpu1.irq29
//! ```
//!
//! # Time base
//!
//! "The RISC-V timer can count either ticks from the system-level tick
//! generator, or system clock cycles, selected by the `MTIME_CTRL` register."
//! **One tick of this device's clock domain is one count**, as for
//! [`rp.timer`](super::timer): the domain is the `RISCV` tick generator's,
//! which [`rp.ticks`](super::ticks) re-rates to `clk_ref ÷ CYCLES` and whose
//! pin is the `enable` input. The counter moves while `enable` is high and
//! `EN` is set, and stands still otherwise — so, as on the part, it does not
//! move at all until firmware starts the `RISCV` tick
//! (`riscv_timer_set_enabled` leaves that to `runtime_init`'s tick setup).
//!
//! A read answers **where the reading processor stands**
//! ([`LazyHandle::reader_tick`]), and a comparator is published as the
//! device's next event, so the interrupt rises on the tick of the match and
//! the processor that armed it ends its round there — the same contract
//! `rp.timer` keeps.
//!
//! # Writes
//!
//! `MTIME`/`MTIMEH` replace their half of the counter where the block stands.
//! The datasheet's sequences — read `MTIMEH`, `MTIME`, `MTIMEH` again; write
//! all ones to `MTIMECMP`, then `MTIMECMPH`, then `MTIMECMP` — are the
//! firmware's and need nothing here. A narrow write is replicated across the
//! word (§2.1.5), as for the rest of the SIO. There are no atomic aliases.
//!
//! The timer "is present only in the Secure SIO" (§3.1.1): a Non-secure
//! access at these offsets — Arm Non-secure state, RISC-V U-mode — reaches
//! the Non-secure SIO, where nothing is, and reads zero. So does one from
//! core 1 while `ACCESSCTRL.FORCE_CORE_NS.CORE1` is set, which makes its
//! accesses Non-secure "no matter the core's internal state" to the SIO as
//! to everything else: `bank0` names the `rp.io-bank0` that ACCESSCTRL tells
//! which core that is ([`PinBank::non_secure`]), as the SIO's own banks do.
//! Without it an access is judged by the security it presents.
//!
//! # Not modelled
//!
//! * **`FULLSPEED`** is storage: the counter counts its tick. Counting
//!   clk_sys would put the block on a second clock domain; pico-sdk's
//!   `riscv_timer` leaves it clear.
//! * `DBGPAUSE_CORE0/1` are storage: a debug halt does not stop the counter.
//! * "If both cores write on the same cycle, core 1 takes precedence": two
//!   writes are never on one cycle here.
//!
//! The SIO's `restart` stage (the power-on state machine) puts the counter,
//! `MTIME_CTRL` and both comparators back to their reset values.
//!
//! Sources: the RP2350 datasheet §3.1.8 and the SIO register list (Tables
//! 80–84); pico-sdk `hardware/regs/sio.h` and `hardware_riscv_platform_timer`
//! (BSD-3-Clause). No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::pins::{PIN_BANK, PinBank};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::tickin::{self, TickInput, Ticked};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.mtime";
const STATE_VERSION: u32 = 1;

/// The interrupt outputs, one per core.
pub const IRQ_PINS: [&str; 2] = ["irq0", "irq1"];

/// Where the block's registers start in the SIO.
pub const SIO_OFFSET: u64 = 0x1a4;
/// How many bytes of the SIO it covers, `MTIME_CTRL` to `MTIMECMPH`.
pub const BYTES: u64 = 0x1c;

const MTIME_CTRL: u64 = 0x1a4 - SIO_OFFSET;
const MTIME: u64 = 0x1b0 - SIO_OFFSET;
const MTIMEH: u64 = 0x1b4 - SIO_OFFSET;
const MTIMECMP: u64 = 0x1b8 - SIO_OFFSET;
const MTIMECMPH: u64 = 0x1bc - SIO_OFFSET;

const CTRL_EN: u32 = 1 << 0;
const CTRL_MASK: u32 = 0xf;
const CTRL_RESET: u32 = 0xd;

/// "No event".
const NO_EVENT: u64 = u64::MAX;
/// The furthest ahead a comparator is published as an event.
const LOOK_AGAIN: u64 = 1 << 32;

/// The counter is kept as the value it had at an instant, `base` at tick
/// `epoch`, and counts from there while it counts: so a write that starts,
/// stops or sets it can take effect where the processor that made it
/// stands, which on a shared crystal is ahead of where the block was caught
/// up to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrl: u32,
    base: u64,
    epoch: u64,
    cmp: [u64; 2],
    /// The tick of its own domain this device has been advanced to.
    tick: u64,
}

impl State {
    const RESET: State = State {
        ctrl: CTRL_RESET,
        base: 0,
        epoch: 0,
        cmp: [u64::MAX; 2],
        tick: 0,
    };

    /// The two comparator levels against `time`.
    fn levels(&self, time: u64) -> [bool; 2] {
        [time >= self.cmp[0], time >= self.cmp[1]]
    }
}

struct Registers {
    state: Mutex<State>,
    /// The `RISCV` tick generator's `ENABLE`.
    tick_in: TickInput,
    /// The SIO's stage of the power-on state machine.
    strobes: Strobes,
    irqs: Mutex<[Option<WireSource>; 2]>,
    /// Which requester each core answers for.
    owners: [AtomicU32; 2],
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The furthest tick a read has been answered at; derived, as in
    /// [`rp.timer`](super::timer).
    shown: AtomicU64,
    /// The pin bank that knows which core `FORCE_CORE_NS` makes
    /// Non-secure, once bound (`bank0`).
    bank: Mutex<Option<Arc<PinBank>>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    /// Whether an access reaches the Secure SIO, where the timer is: made
    /// in Secure state, and not by the core `FORCE_CORE_NS` makes
    /// Non-secure.
    #[inline]
    fn secure(&self, attrs: MemAttrs) -> bool {
        attrs.secure
            && self
                .bank
                .lock()
                .as_ref()
                .is_none_or(|bank| !bank.non_secure(attrs))
    }

    fn counting(&self, state: &State) -> bool {
        self.tick_in.running() && state.ctrl & CTRL_EN != 0
    }

    /// The counter for somebody standing at tick `at`.
    fn time_at(&self, state: &State, at: u64) -> u64 {
        if self.counting(state) {
            state.base.wrapping_add(at.saturating_sub(state.epoch))
        } else {
            state.base
        }
    }

    /// Make `at` the epoch, before something changes how the counter moves.
    fn rebase(&self, state: &mut State, at: u64) {
        state.base = self.time_at(state, at);
        state.epoch = at;
    }

    /// The comparator levels where the block stands.
    fn levels(&self, state: &State) -> [bool; 2] {
        state.levels(self.time_at(state, state.tick))
    }

    fn cpu_of(&self, attrs: MemAttrs) -> usize {
        let id = attrs.requester.0;
        if id == RequesterId::ANONYMOUS.0 {
            return 0;
        }
        self.owners
            .iter()
            .position(|owner| owner.load(Ordering::Relaxed) == id)
            .unwrap_or(0)
    }

    fn reader(&self, attrs: MemAttrs) -> u64 {
        match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        }
    }

    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let mut next = NO_EVENT;
        if self.counting(state) {
            let now = state.tick.max(state.epoch);
            let time = self.time_at(state, now);
            for cmp in state.cmp {
                // A comparator years away — all ones, its reset value — is
                // looked at again every 2^32 counts rather than published
                // as an instant no clock can reach.
                if cmp > time {
                    next = next.min(now.saturating_add((cmp - time).min(LOOK_AGAIN)));
                }
            }
        }
        self.next_event.store(next, Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Drive both outputs. **No lock held.**
    fn refresh_irq(&self) {
        let levels = {
            let state = self.state.lock();
            self.levels(&state)
        };
        let irqs = self.irqs.lock().clone();
        for (irq, level) in irqs.iter().zip(levels) {
            if let Some(irq) = irq {
                irq.set(Level::from_bool(level));
            }
        }
    }

    fn advance_to(&self, tick: u64) {
        let moved = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let before = self.levels(&state);
            state.tick = tick;
            self.republish(&state);
            self.levels(&state) != before
        };
        if moved {
            self.refresh_irq();
        }
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> u32 {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
        let at = self.reader(attrs);
        self.shown.fetch_max(at, Ordering::Relaxed);
        let cpu = self.cpu_of(attrs);
        let value = {
            let state = self.state.lock();
            let time = self.time_at(&state, at.max(state.tick));
            match offset {
                MTIME_CTRL => state.ctrl,
                MTIME => time as u32,
                MTIMEH => (time >> 32) as u32,
                MTIMECMP => state.cmp[cpu] as u32,
                MTIMECMPH => (state.cmp[cpu] >> 32) as u32,
                _ => 0,
            }
        };
        self.lazy.settle(self.next_event_tick());
        value
    }

    fn write_reg(&self, offset: u64, value: u32, attrs: MemAttrs) {
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let cpu = self.cpu_of(attrs);
        let at = self.reader(attrs);
        let low = |word: u64| (word & !0xffff_ffff) | u64::from(value);
        let high = |word: u64| (word & 0xffff_ffff) | (u64::from(value) << 32);
        {
            let mut state = self.state.lock();
            let at = at.max(state.tick);
            match offset {
                MTIME_CTRL => {
                    self.rebase(&mut state, at);
                    state.ctrl = value & CTRL_MASK;
                }
                MTIME => {
                    self.rebase(&mut state, at);
                    state.base = low(state.base);
                }
                MTIMEH => {
                    self.rebase(&mut state, at);
                    state.base = high(state.base);
                }
                MTIMECMP => state.cmp[cpu] = low(state.cmp[cpu]),
                MTIMECMPH => state.cmp[cpu] = high(state.cmp[cpu]),
                _ => {}
            }
            self.republish(&state);
        }
        self.refresh_irq();
        self.lazy.settle(self.next_event_tick());
    }

    /// Back to the reset values, keeping the cursor.
    fn restart(&self) {
        {
            let mut state = self.state.lock();
            let tick = state.tick;
            *state = State::RESET;
            state.tick = tick;
            state.epoch = tick;
            self.republish(&state);
        }
        self.shown.store(0, Ordering::Relaxed);
        self.refresh_irq();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        // "present only in the Secure SIO, as it is a Machine-mode
        // peripheral on RISC-V" (§3.1.1): the Non-secure SIO has nothing
        // at these offsets, which read zero there as its holes do.
        if !self.secure(attrs) {
            dst.fill(0);
            return Ok(());
        }
        let bytes = self.read_reg(offset & !3, attrs).to_le_bytes();
        dst.copy_from_slice(&bytes[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let value = match *src {
            [a] => u32::from_le_bytes([a, a, a, a]),
            [a, b] => u32::from_le_bytes([a, b, a, b]),
            [a, b, c, d] => u32::from_le_bytes([a, b, c, d]),
            _ => return Err(BusError::BadAccess),
        };
        if self.secure(attrs) {
            self.write_reg(offset & !3, value, attrs);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

impl Ticked for Registers {
    fn tick_input(&self) -> &TickInput {
        &self.tick_in
    }

    fn before_tick_change(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        // Stop where the last reader stood, as `rp.timer` does: a reader
        // must never see the counter go back.
        let mut state = self.state.lock();
        let at = self.shown.load(Ordering::Relaxed).max(state.tick);
        self.rebase(&mut state, at);
    }

    fn after_tick_change(&self) {
        let state = self.state.lock();
        self.republish(&state);
    }
}

impl Strobed for Registers {
    fn strobe(&self, _which: u32) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        self.restart();
    }
}

/// The RISC-V platform timer.
#[derive(Debug)]
pub struct Mtime {
    regs: Arc<Registers>,
    region: RegionRef,
    processors: Vec<String>,
    /// The `bank0` property: the `rp.io-bank0` that knows `FORCE_CORE_NS`.
    bank0: Option<String>,
}

impl Mtime {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a `processors` list that does not name two
    /// cores, or a property this class does not know.
    pub fn new(props: &Props) -> Result<Mtime> {
        let mut r = props.reader();
        let processors = match r.optional_list("processors")? {
            Some(items) => items
                .iter()
                .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                .collect::<Result<Vec<String>>>()?,
            None => Vec::new(),
        };
        let bank0 = r.optional_link("bank0")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        if !processors.is_empty() && processors.len() != 2 {
            return Err(Error::Property(format!(
                "`processors` names {} processor(s); the timer has one comparator per core of two",
                processors.len()
            )));
        }
        Ok(Mtime {
            processors,
            bank0,
            ..Mtime::default()
        })
    }

    /// Judge accesses by `bank`'s Non-secure view as well as by their own
    /// security: the core `FORCE_CORE_NS` names reaches the Non-secure SIO.
    /// What [`Instance::bind`] does with `bank0`.
    pub fn attach_bank(&self, bank: Arc<PinBank>) {
        *self.regs.bank.lock() = Some(bank);
    }

    /// Say that `requester`'s accesses are core `cpu`'s.
    pub fn attach_processor(&self, cpu: usize, requester: RequesterId) -> bool {
        if cpu >= 2 || requester == RequesterId::ANONYMOUS {
            return false;
        }
        if self.regs.owners[1 - cpu].load(Ordering::Relaxed) == requester.0 {
            return false;
        }
        self.regs.owners[cpu].store(requester.0, Ordering::Relaxed);
        true
    }
}

impl Default for Mtime {
    fn default() -> Mtime {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            tick_in: TickInput::new(),
            strobes: Strobes::new(),
            irqs: Mutex::with_rank(LockRank::WIRE, [None, None]),
            owners: [AtomicU32::new(0), AtomicU32::new(0)],
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            shown: AtomicU64::new(0),
            bank: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region = Arc::new(Region::io(
            "mtime",
            BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Mtime {
            regs,
            region,
            processors: Vec::new(),
            bank0: None,
        }
    }
}

impl Device for Mtime {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.restart();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.ctrl)?;
        w.write_u64(state.base)?;
        w.write_u64(state.epoch)?;
        w.write_u64(state.cmp[0])?;
        w.write_u64(state.cmp[1])?;
        w.write_u64(state.tick)?;
        w.write_bool(self.regs.tick_in.level())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.shown.store(0, Ordering::Relaxed);
        let state = State {
            ctrl: r.read_u32()? & CTRL_MASK,
            base: r.read_u64()?,
            epoch: r.read_u64()?,
            cmp: [r.read_u64()?, r.read_u64()?],
            tick: r.read_u64()?,
        };
        self.regs.tick_in.restore(r.read_bool()?);
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(i) = IRQ_PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("the platform timer drives {}", IRQ_PINS.join(" and ")),
            });
        };
        self.regs.irqs.lock()[i] = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if IRQ_PINS.contains(&port) {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port == RESTART_PIN {
            return Some(self.regs.strobes.sink(&self.regs, 0, sources));
        }
        tickin::sink(&self.regs, port, sources)
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Mtime {
    /// Resolve `processors` to requester ids.
    ///
    /// # Errors
    ///
    /// If `processors` names something this machine does not have, or one
    /// core twice.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        for (cpu, path) in self.processors.iter().enumerate() {
            let peer = ctx.peer(path)?;
            if !self.attach_processor(cpu, peer.requester()) {
                return Err(Error::Config {
                    at: ctx.path().to_string(),
                    message: format!(
                        "`processors` names `{path}` for core {cpu}, but it already answers for \
                         the other core"
                    ),
                });
            }
        }
        if let Some(path) = &self.bank0 {
            self.attach_bank(ctx.export_as::<PinBank>(path, PIN_BANK)?);
        }
        Ok(())
    }
}

/// The `rp.mtime` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 RISC-V platform timer: the SIO's 64-bit MTIME counting its tick, and a \
              comparator per core",
    properties: &[
        PropertySpec {
            name: "processors",
            kind: ValueKind::List,
            required: false,
            summary: "the two cores, in core order: whose MTIMECMP an access reaches",
        },
        PropertySpec {
            name: "bank0",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 that knows which core FORCE_CORE_NS makes Non-secure \
                      (default: an access is as Secure as it says)",
        },
    ],
    construct: |props| Ok(Box::new(Mtime::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Mtime::new(props)?)))
}

/// What the validator should know about `rp.mtime`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("processors", ValueKind::List))
        .prop(PropSchema::new("bank0", ValueKind::Link))
        .region("")
        .region("regs")
        .port(tickin::ENABLE_PIN, PortDir::In)
        .port(RESTART_PIN, PortDir::In);
    for pin in IRQ_PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::rp2::tickin::probe::watch;

    const CORE0: MemAttrs = MemAttrs {
        secure: true,
        privileged: true,
        ..MemAttrs::DEFAULT
    };

    fn rd(dev: &Mtime, sio_offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs
            .read(sio_offset - SIO_OFFSET, &mut b, CORE0)
            .unwrap();
        u32::from_le_bytes(b)
    }

    fn rd_as(dev: &Mtime, sio_offset: u64, attrs: MemAttrs) -> u32 {
        let mut b = [0u8; 4];
        dev.regs
            .read(sio_offset - SIO_OFFSET, &mut b, attrs)
            .unwrap();
        u32::from_le_bytes(b)
    }

    fn wr_as(dev: &Mtime, sio_offset: u64, value: u32, attrs: MemAttrs) {
        dev.regs
            .write(sio_offset - SIO_OFFSET, &value.to_le_bytes(), attrs)
            .unwrap();
    }

    fn wr(dev: &Mtime, sio_offset: u64, value: u32) {
        wr_as(dev, sio_offset, value, CORE0);
    }

    fn run(dev: &Mtime, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `riscv_timer_get_mtime`: high, low, high again.
    fn mtime(dev: &Mtime) -> u64 {
        loop {
            let hi = rd(dev, 0x1b4);
            let lo = rd(dev, 0x1b0);
            if rd(dev, 0x1b4) == hi {
                return (u64::from(hi) << 32) | u64::from(lo);
            }
        }
    }

    /// `riscv_timer_set_mtimecmp`: all ones low, the high half, the low.
    fn set_cmp(dev: &Mtime, attrs: MemAttrs, value: u64) {
        wr_as(dev, 0x1b8, u32::MAX, attrs);
        wr_as(dev, 0x1bc, (value >> 32) as u32, attrs);
        wr_as(dev, 0x1b8, value as u32, attrs);
    }

    fn two_cores() -> (Mtime, MemAttrs) {
        let dev = Mtime::default();
        assert!(dev.attach_processor(0, RequesterId(1)));
        assert!(dev.attach_processor(1, RequesterId(2)));
        assert!(!dev.attach_processor(0, RequesterId(2)), "one core each");
        let core1 = MemAttrs {
            requester: RequesterId(2),
            ..CORE0
        };
        (dev, core1)
    }

    /// The timer is only in the Secure SIO: the Non-secure one reads zero
    /// here and ignores a write.
    #[test]
    fn non_secure_code_finds_no_timer() {
        let dev = Mtime::default();
        let ns = CORE0.with_secure(false);
        assert_eq!(rd_as(&dev, 0x1a4, ns), 0);
        assert_eq!(rd_as(&dev, 0x1b8, ns), 0);
        wr_as(&dev, 0x1b8, 5, ns);
        assert_eq!(rd(&dev, 0x1b8), u32::MAX);
    }

    /// `FORCE_CORE_NS.CORE1` makes core 1 Non-secure to the SIO whatever
    /// its own state: it finds no timer either, and core 0 still does.
    #[test]
    fn the_core_force_core_ns_names_finds_no_timer() {
        use crate::core::space::RequesterId;
        let dev = Mtime::default();
        let bank = PinBank::bank0(30);
        dev.attach_bank(Arc::clone(&bank));
        let core1 = CORE0.with_requester(RequesterId(7));
        wr(&dev, 0x1b8, 5);
        assert_eq!(rd_as(&dev, 0x1b8, core1), 5, "not forced yet");
        bank.set_security(0, RequesterId(7));
        assert_eq!(rd_as(&dev, 0x1b8, core1), 0);
        wr_as(&dev, 0x1b8, 9, core1);
        assert_eq!(rd(&dev, 0x1b8), 5, "its write went nowhere");
        assert_eq!(rd_as(&dev, 0x1b8, CORE0.with_requester(RequesterId(6))), 5);
        bank.set_security(0, RequesterId::ANONYMOUS);
        assert_eq!(rd_as(&dev, 0x1b8, core1), 5);
    }

    #[test]
    fn reset_values_and_the_counter_counting_its_tick() {
        let dev = Mtime::default();
        assert_eq!(rd(&dev, 0x1a4), 0xd);
        assert_eq!((rd(&dev, 0x1b8), rd(&dev, 0x1bc)), (u32::MAX, u32::MAX));
        assert_eq!(mtime(&dev), 0);
        run(&dev, 1000);
        assert_eq!(mtime(&dev), 1000, "an unwired tick runs");
        // EN clear stops it, and it goes on from there.
        wr(&dev, 0x1a4, 0xc);
        run(&dev, 500);
        assert_eq!(mtime(&dev), 1000);
        wr(&dev, 0x1a4, 0xd);
        run(&dev, 7);
        assert_eq!(mtime(&dev), 1007);
        // Writes replace a half at a time, and the count carries.
        wr(&dev, 0x1b0, 0xffff_fff0);
        wr(&dev, 0x1b4, 5);
        run(&dev, 0x20);
        assert_eq!(mtime(&dev), 0x6_0000_0010);
        // A byte write is replicated.
        dev.regs.write(MTIME_CTRL, &[0x0c], CORE0).unwrap();
        assert_eq!(rd(&dev, 0x1a4), 0xc);
    }

    #[test]
    fn a_wired_tick_gates_the_counter() {
        let dev = Mtime::default();
        tickin::drive(&*dev.regs, false);
        run(&dev, 100);
        assert_eq!(mtime(&dev), 0, "no tick, no count");
        tickin::drive(&*dev.regs, true);
        run(&dev, 100);
        assert_eq!(mtime(&dev), 100);
    }

    #[test]
    fn each_core_has_its_comparator_and_its_line() {
        let (dev, core1) = two_cores();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");
        assert!(!irq0.is_high() && !irq1.is_high());
        set_cmp(&dev, CORE0, 100);
        set_cmp(&dev, core1, 250);
        assert_eq!(rd(&dev, 0x1b8), 100);
        assert_eq!(rd_as(&dev, 0x1b8, core1), 250);
        assert_eq!(Device::next_event_tick(&dev), Some(100));
        Device::advance_to(&dev, 99);
        assert!(!irq0.is_high());
        Device::advance_to(&dev, 100);
        assert!(irq0.is_high(), "MTIME >= MTIMECMP, on the tick");
        assert!(!irq1.is_high());
        assert_eq!(Device::next_event_tick(&dev), Some(250));
        Device::advance_to(&dev, 250);
        assert!(irq1.is_high());
        // Moving the comparator ahead drops the line: it is a level.
        set_cmp(&dev, CORE0, 1000);
        assert!(!irq0.is_high());
        // A comparator out of reach is looked at again after 2^32 counts.
        set_cmp(&dev, core1, u64::MAX);
        assert_eq!(Device::next_event_tick(&dev), Some(1000));
        set_cmp(&dev, CORE0, u64::MAX);
        assert_eq!(Device::next_event_tick(&dev), Some(250 + (1 << 32)));
        // The all-ones-first sequence never makes a spurious match.
        assert_eq!(irq0.rises(), 1);
    }

    #[test]
    fn a_snapshot_resumes_the_count_and_the_comparators() {
        let (saved, core1) = two_cores();
        set_cmp(&saved, CORE0, 5000);
        set_cmp(&saved, core1, 7000);
        run(&saved, 1234);
        let (restored, _) = two_cores();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        let after = *restored.regs.state.lock();
        assert_eq!(before, after);
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
    }

    #[test]
    fn the_restart_strobe_and_a_reset_restore_the_reset_values() {
        let dev = Mtime::default();
        wr(&dev, 0x1a4, 0x3);
        set_cmp(&dev, CORE0, 10);
        run(&dev, 50);
        Strobed::strobe(&*dev.regs, 0);
        assert_eq!(rd(&dev, 0x1a4), 0xd);
        assert_eq!(mtime(&dev), 0);
        assert_eq!(rd(&dev, 0x1b8), u32::MAX);
        run(&dev, 3);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(mtime(&dev), 0);
    }

    #[test]
    fn the_class_agrees_with_its_schema() {
        let schema = &schemas()[0];
        assert!(schema.port_named("irq1").is_some());
        assert!(schema.port_named(tickin::ENABLE_PIN).is_some());
        let mut registry = crate::core::Registry::new();
        register(&mut registry).unwrap();
    }
}
