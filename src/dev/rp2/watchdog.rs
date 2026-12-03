//! The RP2350 watchdog (`WATCHDOG`, datasheet §12.9).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CTRL` | `TIME` (23:0, RO: the counter), `PAUSE_JTAG`/`PAUSE_DBG0`/`PAUSE_DBG1` (24–26), `ENABLE` (30), `TRIGGER` (31, self-clearing) |
//! | `0x04` | `LOAD` | write-only: loads the counter |
//! | `0x08` | `REASON` | `TIMER` (0), `FORCE` (1): why the last reset happened |
//! | `0x0c`… | `SCRATCH0`…`SCRATCH7` | storage that survives a watchdog reset |
//!
//! The counter goes down by one per tick while `CTRL.ENABLE` is set. When it
//! reaches zero, or when `TRIGGER` is written, the watchdog resets the
//! machine.
//!
//! # The reset, and what survives it
//!
//! The watchdog does not reset anything itself. It **pulses its `reset`
//! output**, and the chip's three reset controllers each decide from their
//! own `WDSEL` what that restarts ([`rp.psm`](super::psm) has the tree):
//!
//! ```text
//! wire watchdog.reset    -> psm.watchdog       # system resets, stage by stage
//! wire watchdog.reset    -> resets.watchdog    # subsystem resets, block by block
//! wire powman.chip-reset -> watchdog.chip-reset
//! wire cpu0.sysresetreq  -> watchdog.core-reset
//! ```
//!
//! So a watchdog event with nothing selected resets nothing but this block,
//! one with only `RESETS.WDSEL` bits resets those peripherals under running
//! processors, and pico-sdk's `watchdog_reboot` (`PSM.WDSEL` = everything
//! but the oscillators) is the reboot it is on the part. The pulse is made
//! **after** the state lock is released, since a chip-level reset calls back
//! in here.
//!
//! | | this watchdog firing | `chip-reset` | `core-reset` | power-on |
//! | --- | --- | --- | --- | --- |
//! | `REASON` | `TIMER` or `FORCE` | 0 | 0 | 0 |
//! | `SCRATCH0`…`7` | kept | 0 | kept | 0 |
//! | `CTRL`, the counter | reset | reset | kept | reset |
//!
//! `chip-reset` is §7.3.1: "All chip-level reset sources … also reset the
//! system watchdog peripheral. This includes watchdog scratch registers" —
//! which is how a watchdog event that POWMAN's `WDSEL` turns into a
//! chip-level reset loses the scratch a PSM-level one keeps (§7.2's note).
//! `core-reset` is the datasheet's "a debugger warm reset of either core
//! (SYSRESETREQ or hartreset) will also clear the watchdog reason register".
//!
//! The first column's last row is this model's reading: nothing documents
//! what a watchdog event that restarts no chip-level domain does to `CTRL`,
//! and a counter left enabled at zero would fire for ever. pico-examples'
//! `hello_watchdog` returns from `main` after a timeout reboot without
//! touching the watchdog and is not reset again, so the block comes back
//! disabled.
//!
//! ## A board with no reset tree
//!
//! With nothing wired to `reset` the device asks for a warm reset of the
//! whole machine instead ([`RealizeCtx::machine_reset`]), performed at the
//! next quantum boundary by calling [`Device::reset`] on every device with
//! [`ResetKind::Warm`] — this one included, which keeps `REASON` through it
//! by remembering that it fired; that flag is in the snapshot. Any other
//! warm reset of the machine clears `REASON` and keeps the scratch.
//!
//! This is what the boot ROM's watchdog boot vector rests on: it reads
//! `REASON` first thing (zero means a cold boot, and it wipes its own state),
//! and later checks `SCRATCH4`…`7` for `0xb007c0d3`, the entry point and
//! stack with `SCRATCH2`…`3` as parameters. The SDK's `watchdog_reboot` and
//! `rom_reboot` write those, then `LOAD` and `ENABLE` (or `TRIGGER`).
//!
//! # Time base
//!
//! One tick of this device's clock domain is one count: the machine file
//! puts it on the WATCHDOG tick generator's domain and wires that generator's
//! pin to `enable` ([`tickin`]).
//!
//! ```text
//! object tick_watchdog "clock" { clock = clk_ref / 12 }
//! object watchdog "rp.watchdog" { clock = tick_watchdog }
//! map mem 0x400d8000 size 0x4000 = watchdog
//! wire ticks.watchdog -> watchdog.enable
//! ```
//!
//! # Where an access happens
//!
//! As [`rp.timer`](super::timer), and for its reason: on a crystal two
//! processors share the block stands where the round began, and the
//! processor writing `LOAD` may be most of a round further on. A countdown
//! starts at the instruction that started it, so the three accesses that
//! are about *when* are placed where their processor stands
//! ([`LazyHandle::reader_tick`], `writer_tick`), without moving the block:
//! `CTRL.TIME` reads the count as of the read, and a `LOAD`, or a `CTRL`
//! write that sets or clears `ENABLE`, begins or ends the countdown at the
//! write — the distance from the block to the writer is folded into the
//! count, so the reset is `LOAD` ticks after the instruction that wrote it
//! rather than up to a round sooner.
//!
//! # Not modelled, and assumptions
//!
//! * `PAUSE_*` are storage: a debug halt does not stop the counter.
//! * A counter that is enabled at zero fires on the next tick, not inside
//!   the write. `LOAD = n` fires `n` ticks later. (RP2040's erratum E1, two
//!   decrements per tick, does not apply to RP2350.)
//! * Having fired, the block is disabled (above).
//!
//! Sources: the RP2350 datasheet §12.9 and §5.2.4; pico-sdk
//! `hardware/regs/watchdog.h` and `hardware_watchdog/watchdog.c`
//! (BSD-3-Clause); pico-bootrom-rp2350 (BSD-3-Clause) for what the ROM reads.
//! No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, MachineReset, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, Strobed, Strobes};
use crate::dev::rp2::tickin::{self, TickInput, Ticked};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "rp.watchdog";
const STATE_VERSION: u32 = 1;

/// The output pulsed when the watchdog fires.
pub const RESET_PIN: &str = "reset";
/// The input a chip-level reset arrives on: everything here is cleared.
pub const CHIP_RESET_PIN: &str = "chip-reset";
/// The input a core's own warm reset (`SYSRESETREQ`, `hartreset`) arrives
/// on: `REASON` is cleared.
pub const CORE_RESET_PIN: &str = "core-reset";

const STROBE_CHIP_RESET: u32 = 0;
const STROBE_CORE_RESET: u32 = 1;

const CTRL: u64 = 0x00;
const LOAD: u64 = 0x04;
const REASON: u64 = 0x08;
const SCRATCH0: u64 = 0x0c;
const SCRATCH7: u64 = 0x28;

const CTRL_TIME: u32 = 0x00ff_ffff;
const CTRL_PAUSE: u32 = 0x0700_0000;
const CTRL_ENABLE: u32 = 1 << 30;
const CTRL_TRIGGER: u32 = 1 << 31;

const REASON_TIMER: u32 = 1 << 0;
const REASON_FORCE: u32 = 1 << 1;

const NO_EVENT: u64 = u64::MAX;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `CTRL`'s writable bits: the pauses and `ENABLE`.
    ctrl: u32,
    /// The down counter, `CTRL.TIME`.
    count: u32,
    reason: u32,
    /// This watchdog fired and the reset it asked for has not arrived yet.
    fired: bool,
    scratch: [u32; 8],
    /// The tick of its own domain this device has been advanced to.
    tick: u64,
}

impl State {
    const POWER_ON: State = State {
        ctrl: CTRL_PAUSE,
        count: 0,
        reason: 0,
        fired: false,
        scratch: [0; 8],
        tick: 0,
    };

    /// Record why, and stop. With a reset tree (`wired`) the block is back
    /// at its reset state at once, less `REASON` and the scratch; without
    /// one it waits for the machine's reset, which does the same.
    fn fire(&mut self, reason: u32, wired: bool) {
        if self.fired {
            return;
        }
        self.reason = reason;
        if wired {
            self.ctrl = State::POWER_ON.ctrl;
            self.count = 0;
        } else {
            self.fired = true;
        }
    }
}

struct Registers {
    state: Mutex<State>,
    tick_in: TickInput,
    /// The machine's reset request, taken at realize.
    machine: Mutex<Option<Arc<MachineReset>>>,
    reset_out: Mutex<Option<WireSource>>,
    /// Whether `reset` is connected: the board has a reset tree.
    wired: AtomicBool,
    strobes: Strobes,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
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
    fn counting(&self, state: &State) -> bool {
        self.tick_in.running() && state.ctrl & CTRL_ENABLE != 0 && !state.fired
    }

    /// How many ticks a processor standing at tick `at` of this device's
    /// domain is past the device, while the counter moves.
    fn ahead(&self, state: &State, at: u64) -> u32 {
        if self.counting(state) {
            u32::try_from(at.saturating_sub(state.tick)).unwrap_or(u32::MAX)
        } else {
            0
        }
    }

    /// Where the processor making an access stands in this device's domain;
    /// zero, which is behind everything, for a debug access or with no
    /// scheduler. Called with **no lock held**: it takes leaf locks of its
    /// own.
    fn reader(&self, attrs: MemAttrs) -> u64 {
        match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        }
    }

    /// [`Registers::reader`] for a write: zero as well when catch-up has
    /// already put the device where its writer stands
    /// ([`LazyHandle::writer_tick`]), which is every board with one
    /// processor.
    fn writer(&self, attrs: MemAttrs) -> u64 {
        self.lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0))
            .unwrap_or(0)
    }

    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = if self.counting(state) {
            // A counter found at zero fires on the next tick.
            state.tick.saturating_add(u64::from(state.count.max(1)))
        } else {
            NO_EVENT
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Say that the watchdog fired: to the reset tree if the board has one,
    /// and otherwise to the machine. **Never called with the state lock
    /// held**: a reset reaches this device too.
    fn reset_machine(&self) {
        let out = self.reset_out.lock().clone();
        if let Some(out) = out {
            resetin::pulse(&out);
            return;
        }
        let machine = self.machine.lock().clone();
        if let Some(machine) = machine {
            machine.request();
        }
    }

    fn wired(&self) -> bool {
        self.wired.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        let fired = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            state.tick = tick;
            let mut fired = false;
            if self.counting(&state) {
                if elapsed >= u64::from(state.count.max(1)) {
                    state.count = 0;
                    state.fire(REASON_TIMER, self.wired());
                    fired = true;
                } else {
                    // `elapsed < count`, so it fits.
                    state.count -= elapsed as u32;
                }
            }
            self.republish(&state);
            fired
        };
        if fired {
            self.reset_machine();
        }
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// Read one register for a processor standing at tick `at` of this
    /// device's domain.
    fn read_register(&self, offset: u64, at: u64) -> u32 {
        let state = self.state.lock();
        match offset {
            // The count as the reader sees it; the device stays where it is.
            // (The count itself may be above the field while a writer's
            // lead is folded into it, hence the clamp.)
            CTRL => {
                let count = state.count.saturating_sub(self.ahead(&state, at));
                state.ctrl | count.min(CTRL_TIME)
            }
            REASON => state.reason,
            SCRATCH0..=SCRATCH7 => state.scratch[((offset - SCRATCH0) / 4) as usize],
            // `LOAD` is write-only; the rest is a hole.
            _ => 0,
        }
    }

    /// Write one register, from a processor standing at tick `at` of this
    /// device's domain. Returns whether the machine is to be reset.
    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp, at: u64) -> bool {
        let mut state = self.state.lock();
        let mut trigger = false;
        match offset {
            CTRL => {
                // The counter stops where the writer stands, having counted
                // that far, and starts there, with that far still to go
                // before the device's own ticks begin to count.
                let was = self.ahead(&state, at);
                state.count = state.count.saturating_sub(was);
                state.ctrl = op.apply(state.ctrl, wdata) & (CTRL_PAUSE | CTRL_ENABLE);
                let now = self.ahead(&state, at);
                state.count = state.count.saturating_add(now);
                // A self-clearing strobe: it acts when the write leaves it
                // set, and never reads back. The SDK sets it through the SET
                // alias.
                if op.apply(0, wdata) & CTRL_TRIGGER != 0 && !state.fired {
                    state.fire(REASON_FORCE, self.wired());
                    trigger = true;
                }
            }
            // Loaded where the writer stands: that many ticks from there.
            LOAD => {
                let ahead = self.ahead(&state, at);
                state.count = (op.apply(0, wdata) & CTRL_TIME).saturating_add(ahead);
            }
            SCRATCH0..=SCRATCH7 => {
                let i = ((offset - SCRATCH0) / 4) as usize;
                state.scratch[i] = op.apply(state.scratch[i], wdata);
            }
            _ => {}
        }
        self.republish(&state);
        trigger
    }
}

impl Strobed for Registers {
    fn strobe(&self, which: u32) {
        // Dropped if this is the watchdog's own event coming back round the
        // tree, where the catch-up is already running.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        let mut state = self.state.lock();
        match which {
            STROBE_CHIP_RESET => {
                let tick = state.tick;
                *state = State::POWER_ON;
                state.tick = tick;
            }
            STROBE_CORE_RESET => state.reason = 0,
            _ => {}
        }
        self.republish(&state);
    }
}

impl Ticked for Registers {
    fn tick_input(&self) -> &TickInput {
        &self.tick_in
    }

    fn before_tick_change(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn after_tick_change(&self) {
        let state = self.state.lock();
        self.republish(&state);
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        // No read has a side effect, so a debug read only skips the catch-up.
        self.sync(attrs);
        let at = self.reader(attrs);
        let value = self.read_register(offset, at);
        self.settle();
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write could reset the machine; refused.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let at = self.writer(attrs);
        let trigger = self.write_register(offset, wdata, op, at);
        if trigger {
            self.reset_machine();
        }
        self.settle();
        Ok(())
    }
}

/// The RP2350 watchdog.
#[derive(Debug)]
pub struct Watchdog {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Watchdog {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Watchdog> {
        props.reader().finish()?;
        Ok(Watchdog::default())
    }
}

impl Default for Watchdog {
    fn default() -> Watchdog {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            tick_in: TickInput::new(),
            machine: Mutex::with_rank(LockRank::LEAF, None),
            reset_out: Mutex::with_rank(LockRank::WIRE, None),
            wired: AtomicBool::new(false),
            strobes: Strobes::new(),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
        });
        let region = Arc::new(Region::io(
            "watchdog",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Watchdog { regs, region }
    }
}

impl Device for Watchdog {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.regs.machine.lock() = Some(ctx.machine_reset()?);
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        let mut state = self.regs.state.lock();
        let mut next = State::POWER_ON;
        next.tick = state.tick;
        if !kind.is_power_on() {
            // A soft reset: the scratch registers persist, and `REASON` says
            // which watchdog event it was — or nothing, if it was not ours.
            next.scratch = state.scratch;
            if state.fired {
                next.reason = state.reason;
            }
        }
        *state = next;
        self.regs.republish(&state);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.ctrl)?;
        w.write_u32(state.count)?;
        w.write_u32(state.reason)?;
        w.write_bool(state.fired)?;
        for word in state.scratch {
            w.write_u32(word)?;
        }
        w.write_u64(state.tick)?;
        w.write_bool(self.regs.tick_in.level())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::POWER_ON;
        state.ctrl = r.read_u32()? & (CTRL_PAUSE | CTRL_ENABLE);
        state.count = r.read_u32()? & CTRL_TIME;
        state.reason = r.read_u32()? & (REASON_TIMER | REASON_FORCE);
        state.fired = r.read_bool()?;
        for word in &mut state.scratch {
            *word = r.read_u32()?;
        }
        state.tick = r.read_u64()?;
        self.regs.tick_in.restore(r.read_bool()?);
        let mut held = self.regs.state.lock();
        *held = state;
        self.regs.republish(&held);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != RESET_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("the watchdog drives one pin, `{RESET_PIN}`"),
            });
        }
        *self.regs.reset_out.lock() = Some(source);
        self.regs.wired.store(true, Ordering::Relaxed);
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let which = match port {
            CHIP_RESET_PIN => STROBE_CHIP_RESET,
            CORE_RESET_PIN => STROBE_CORE_RESET,
            _ => return tickin::sink(&self.regs, port, sources),
        };
        Some(self.regs.strobes.sink(&self.regs, which, sources))
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // Between events a catch-up only counts down, exactly; the reset it
        // can cause is its event, and a strobe or tick change syncs first.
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
        // So that an access can be placed where its processor stands.
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Watchdog {}

/// The `rp.watchdog` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 watchdog: a countdown that pulses the reset tree (or resets the \
              machine, with none wired), REASON, and scratch registers that survive it",
    properties: &[],
    construct: |props| Ok(Box::new(Watchdog::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Watchdog::new(props)?)))
}

/// What the validator should know about `rp.watchdog`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port(tickin::ENABLE_PIN, PortDir::In)
            .port(CHIP_RESET_PIN, PortDir::In)
            .port(CORE_RESET_PIN, PortDir::In)
            .port(RESET_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Deferred;
    use crate::core::hosts::HostObjects;
    use crate::core::space::{MemOps, RequesterId};
    use crate::dev::rp2::tickin::probe::watch;

    const MAGIC: u32 = 0xb007_c0d3;

    fn read(dev: &Watchdog, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Watchdog, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Watchdog, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// A realized watchdog and the machine's reset request.
    fn realized() -> (Watchdog, Arc<MachineReset>) {
        let dev = Watchdog::default();
        let hosts = HostObjects::new();
        let mut deferred = Deferred::new();
        let mut ctx = RealizeCtx::new("watchdog", RequesterId::default(), &mut deferred, &hosts);
        Device::realize(&dev, &mut ctx).unwrap();
        let machine = MachineReset::open(&hosts).unwrap();
        (dev, machine)
    }

    /// The SDK's `_watchdog_enable(delay_ms, false)`.
    fn sdk_enable(dev: &Watchdog, delay_ms: u32) {
        write(dev, 0x3000 + CTRL, CTRL_ENABLE);
        write(dev, 0x3000 + CTRL, CTRL_PAUSE);
        if delay_ms == 0 {
            write(dev, 0x2000 + CTRL, CTRL_TRIGGER);
        } else {
            write(dev, LOAD, delay_ms * 1000);
            write(dev, 0x2000 + CTRL, CTRL_ENABLE);
        }
    }

    #[test]
    fn countdown_kick_and_reset() {
        let (dev, machine) = realized();
        let (_w, reset) = watch(&dev, RESET_PIN);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE);
        assert_eq!(read(&dev, REASON), 0, "a power-on is not a watchdog reset");

        sdk_enable(&dev, 2);
        assert_eq!(read(&dev, CTRL), CTRL_ENABLE | 2000);
        assert_eq!(read(&dev, LOAD), 0, "write-only");
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 2000)
        );
        run(&dev, 1500);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 500);

        // `watchdog_update`: the kick.
        write(&dev, LOAD, 2000);
        run(&dev, 1999);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 1);
        assert_eq!(reset.rises(), 0);
        assert!(machine.take().is_none());

        run(&dev, 1);
        assert_eq!(reset.rises(), 1);
        assert!(
            machine.take().is_none(),
            "a board with a reset tree decides for itself what restarts"
        );
        assert_eq!(read(&dev, REASON), REASON_TIMER);
        // Having fired it is disabled: it does not fire again.
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 5000);
        assert_eq!(reset.rises(), 1);
    }

    use crate::dev::rp2::resetin::testkit::strobe;

    #[test]
    fn a_chip_level_reset_clears_what_a_core_reset_and_its_own_event_keep() {
        let (dev, _machine) = realized();
        let (_w, reset) = watch(&dev, RESET_PIN);
        write(&dev, SCRATCH0, 0x1234_5678);
        write(&dev, 0x2000 + CTRL, CTRL_TRIGGER);
        assert_eq!(reset.rises(), 1);
        assert_eq!(read(&dev, REASON), REASON_FORCE);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678, "scratch survives the event");

        // SYSRESETREQ on a core: the reason goes, the scratch stays.
        strobe(&dev, CORE_RESET_PIN);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);

        // A chip-level reset: everything goes, a running countdown too.
        sdk_enable(&dev, 5);
        write(&dev, 0x2000 + CTRL, CTRL_TRIGGER);
        assert_eq!(read(&dev, REASON), REASON_FORCE);
        sdk_enable(&dev, 5);
        strobe(&dev, CHIP_RESET_PIN);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(read(&dev, SCRATCH0), 0);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE);
        assert_eq!(Device::next_event_tick(&dev), None);
    }

    #[test]
    fn a_countdown_starts_where_its_writer_stands() {
        let (dev, machine) = realized();
        sdk_enable(&dev, 2);
        run(&dev, 100);
        let regs = &dev.regs;
        let at = Device::current_tick(&dev) + 300;

        // A processor 300 ticks into the round sees 300 fewer left.
        assert_eq!(regs.read_register(CTRL, at) & CTRL_TIME, 1600);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 1900, "the device did not move");

        // Its kick lasts 2000 ticks from where *it* stands, and it reads
        // the whole count back.
        assert!(!regs.write_register(LOAD, 2000, AliasOp::Write, at));
        assert_eq!(regs.read_register(CTRL, at) & CTRL_TIME, 2000);
        assert_eq!(Device::next_event_tick(&dev), Some(at + 2000));

        // Disabled there, the counter holds what was left there; enabled
        // again further on, it counts from there.
        run(&dev, 300);
        let at = Device::current_tick(&dev) + 50;
        assert!(!regs.write_register(CTRL, CTRL_ENABLE, AliasOp::Clear, at));
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 1950);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1000);
        let at = Device::current_tick(&dev) + 70;
        assert!(!regs.write_register(CTRL, CTRL_ENABLE, AliasOp::Set, at));
        assert_eq!(regs.read_register(CTRL, at) & CTRL_TIME, 1950);
        assert_eq!(Device::next_event_tick(&dev), Some(at + 1950));
        run(&dev, 70 + 1949);
        assert!(machine.take().is_none(), "one tick short");
        run(&dev, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm));
    }

    #[test]
    fn watchdog_reboot_keeps_scratch_and_reason_across_its_reset() {
        let (dev, machine) = realized();
        // `watchdog_reboot(pc, sp, 0)`.
        let (pc, sp) = (0x2000_0101u32, 0x2008_2000u32);
        write(&dev, 0x3000 + CTRL, CTRL_ENABLE);
        write(&dev, SCRATCH0 + 4 * 2, 0x1111_1111);
        write(&dev, SCRATCH0 + 4 * 4, MAGIC);
        write(&dev, SCRATCH0 + 4 * 5, pc ^ MAGIC.wrapping_neg());
        write(&dev, SCRATCH0 + 4 * 6, sp);
        write(&dev, SCRATCH0 + 4 * 7, pc);
        sdk_enable(&dev, 0);
        assert_eq!(machine.take(), Some(ResetKind::Warm));
        assert_eq!(read(&dev, CTRL) & CTRL_TRIGGER, 0, "self-clearing");

        // What the machine does next.
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, REASON), REASON_FORCE);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE, "stopped again");
        // The boot ROM's `try_vector` check on SCRATCH4…7.
        let word = |i: u64| read(&dev, SCRATCH0 + 4 * i);
        assert_eq!(word(4), MAGIC);
        assert_eq!(word(5) ^ word(4).wrapping_neg(), word(7));
        assert_eq!((word(6), word(7), word(2)), (sp, pc, 0x1111_1111));

        // A warm reset that was not the watchdog's clears REASON only.
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(word(4), MAGIC);
        // A power-on clears the scratch registers too.
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(word(4), 0);
        assert_eq!(*dev.regs.state.lock(), State::POWER_ON);
    }

    #[test]
    fn a_timeout_reads_timer_after_the_reset() {
        let (dev, _machine) = realized();
        write(&dev, SCRATCH0, 0xdead_beef);
        sdk_enable(&dev, 1);
        run(&dev, 1000);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, REASON), REASON_TIMER);
        assert_eq!(read(&dev, SCRATCH0), 0xdead_beef);
        // A wake from a powered-down core is a power-on for this block.
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(read(&dev, SCRATCH0), 0);
    }

    #[test]
    fn the_counter_waits_for_enable_and_for_its_tick() {
        let (dev, machine) = realized();
        tickin::drive(&*dev.regs, false);
        write(&dev, LOAD, 100);
        run(&dev, 500);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 100, "not enabled");
        write(&dev, 0x2000 + CTRL, CTRL_ENABLE);
        assert_eq!(Device::next_event_tick(&dev), None, "and no tick");
        run(&dev, 500);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 100);
        // `watchdog_start_tick`.
        tickin::drive(&*dev.regs, true);
        run(&dev, 60);
        // `watchdog_disable` pauses it where it is.
        write(&dev, 0x3000 + CTRL, CTRL_ENABLE);
        run(&dev, 500);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE | 40);
        assert!(machine.take().is_none());
        // Enabled at zero: the next tick.
        write(&dev, LOAD, 0);
        write(&dev, 0x2000 + CTRL, CTRL_ENABLE);
        assert!(machine.take().is_none());
        run(&dev, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm));
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let (dev, machine) = realized();
        sdk_enable(&dev, 1);
        assert_eq!(
            dev.regs.read_reg(CTRL, MemAttrs::DEBUG).unwrap(),
            CTRL_ENABLE | 1000
        );
        assert!(
            dev.regs
                .write_reg(CTRL, CTRL_TRIGGER, AliasOp::Write, MemAttrs::DEBUG)
                .is_err()
        );
        assert!(machine.take().is_none());
    }

    #[test]
    fn a_snapshot_mid_count_fires_at_the_same_tick() {
        let (saved, _m) = realized();
        tickin::drive(&*saved.regs, true);
        write(&saved, SCRATCH0 + 4 * 4, MAGIC);
        sdk_enable(&saved, 3);
        run(&saved, 1234);

        let (restored, machine) = realized();
        tickin::drive(&*restored.regs, false);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&saved) + 3000 - 1234)
        );
        run(&restored, 3000 - 1234 - 1);
        assert!(machine.take().is_none());
        run(&restored, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm));

        // And one taken between the event and the reset still knows why.
        let (third, _m3) = realized();
        crate::dev::rp2::round_trip(&restored, &third);
        Device::reset(&third, ResetKind::Warm);
        assert_eq!(read(&third, REASON), REASON_TIMER);
        assert_eq!(read(&third, SCRATCH0 + 4 * 4), MAGIC);
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("regs").is_some());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(RESET_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(dev.connect("irq", WireSource::new(wire, ids.alloc())).is_err());
        assert!(dev.sink("enable", &[ids.alloc()]).is_some());
    }
}
