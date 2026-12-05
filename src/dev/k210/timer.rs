//! The K210's general-purpose timers, `k210.timer` (TIMER0–2; DW_apb_timers).
//!
//! Three identical blocks at `0x502D0000`, `0x502E0000` and `0x502F0000`, each
//! a Synopsys DW_apb_timers with four 32-bit down-counters. The SDK's PWM
//! driver drives the same channels, which is what `load_count2` is for.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00 + 0x14·n` | `load_count` | the value channel `n` counts down from |
//! | `0x04 + 0x14·n` | `current_value` | the counter, read-only |
//! | `0x08 + 0x14·n` | `control` | enable, mode (free-running / user-defined), interrupt mask, PWM |
//! | `0x0c + 0x14·n` | `eoi` | reading it clears channel `n`'s interrupt |
//! | `0x10 + 0x14·n` | `intr_stat` | channel `n`'s interrupt, after the mask |
//! | `0xa0` | `intr_stat` | all four, after the masks |
//! | `0xa4` | `eoi` | reading it clears all four |
//! | `0xa8` | `raw_intr_stat` | all four, before the masks |
//! | `0xac` | `comp_version` | the DesignWare component version |
//! | `0xb0`… | `load_count2[4]` | the second reload value, for PWM |
//!
//! # Counting
//!
//! **One tick of this device's clock domain is one count.** The machine file
//! puts each block on its timer clock, which `k210.sysctl` re-rates
//! (`clock = <timer clock>`; the SDK's `timer_set_interval` reads the same
//! frequency back with `sysctl_clock_get_freq(SYSCTL_CLOCK_TIMER0 + n)`).
//!
//! Enabling a channel loads `load_count` into the counter; every count takes
//! one off, and the count after zero is the *rollover*: the channel's raw
//! interrupt sets and the counter reloads — `load_count` in user-defined mode,
//! `0xffff_ffff` in free-running mode. A period is therefore `load_count + 1`
//! counts (DW_apb_timers databook, "Timer operation"). A `load_count` written
//! while the channel runs is used at the next reload. There is no one-shot
//! mode in the hardware: the SDK's "single shot" disables the channel from
//! its interrupt handler.
//!
//! Nothing ticks per count. The block is lazily advanced: a register access
//! catches it up, and the nearest rollover of a channel whose interrupt can
//! still change a line is published as its next event, so the line rises on
//! the tick of the rollover. `current_value` is read where the reading
//! processor stands ([`LazyHandle::reader_tick`]), as `rp.timer` and the
//! CLINT read their counters, so a polling loop does not see a staircase.
//!
//! # Interrupts
//!
//! Two outputs, as the SDK's `timer.c` draws the hierarchy: `irq0` carries
//! channels 0 and 1 (PLIC TIMERnA), `irq1` channels 2 and 3 (TIMERnB). Each
//! is high while either of its channels has an unmasked raw interrupt. Reading
//! a channel's `eoi` clears that channel; reading the block's `eoi` clears all
//! four. A debug read of either clears nothing.
//!
//! # PWM
//!
//! With `control.PWM_ENABLE` set in user-defined mode the reload alternates:
//! the enable loads `load_count`, the first rollover `load_count2`, the next
//! `load_count` again, so one PWM period is `load_count + load_count2 + 2`
//! counts — what the SDK's `pwm_set_frequency` programs, `load_count2` being
//! the duty share. The `timer_N_toggle` output itself is **not modelled**: a
//! wire toggling at PWM rates would cost a scheduler event per edge, and
//! nothing on the K210 reads it but a pad. `current_value` and the interrupt
//! timing follow the alternation.
//!
//! # Not modelled, and assumptions
//!
//! * `[?]` Which half comes first in PWM mode (`load_count`, then
//!   `load_count2`) is a choice; the databook's toggle polarity is not
//!   observable without the output.
//! * `[?]` A disabled channel keeps the value it stopped at, and keeps an
//!   interrupt it had until `eoi` is read.
//! * `[?]` `comp_version` reads `0x3231_312a` ("211*"), a plausible
//!   DW_apb_timers version; no public K210 document states the value.
//! * The `TIMER_0N100_PWM_MODE` and `TIM_NEWMODE` options are not decoded:
//!   `control` keeps the four bits `timer.h` defines.
//!
//! # Sources
//!
//! * The Synopsys DW_apb_timers databook, for the counting, reload and
//!   interrupt behaviour.
//! * The Kendryte standalone SDK (Copyright 2018 Canaan Inc., Apache-2.0):
//!   `lib/drivers/include/timer.h` for the register layout and `control`
//!   bits, `timer.c` and `pwm.c` for how firmware drives them, and
//!   `lib/bsp/include/platform.h` for the addresses. No SDK code is
//!   reproduced.
//!
//! No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "k210.timer";
const STATE_VERSION: u32 = 1;

/// How much address space a block's window covers: the 64 KiB slot
/// `platform.h` gives each timer.
pub const WINDOW_LEN: u64 = 0x1_0000;

/// Channels per block.
pub const CHANNELS: usize = 4;

/// The two interrupt outputs: channels 0/1 ("A") and 2/3 ("B").
pub const IRQ_PINS: [&str; 2] = ["irq0", "irq1"];

const CHANNEL_STRIDE: u64 = 0x14;
const LOAD_COUNT: u64 = 0x00;
const CURRENT_VALUE: u64 = 0x04;
const CONTROL: u64 = 0x08;
const CH_EOI: u64 = 0x0c;
const CH_INTR_STAT: u64 = 0x10;
const INTR_STAT: u64 = 0xa0;
const EOI: u64 = 0xa4;
const RAW_INTR_STAT: u64 = 0xa8;
const COMP_VERSION: u64 = 0xac;
const LOAD_COUNT2: u64 = 0xb0;
const LOAD_COUNT2_END: u64 = LOAD_COUNT2 + 4 * CHANNELS as u64;

/// `TIMER_CR_ENABLE`.
const CR_ENABLE: u32 = 1 << 0;
/// `TIMER_CR_USER_MODE`: reload from `load_count` rather than run free.
const CR_USER_MODE: u32 = 1 << 1;
/// `TIMER_CR_INTERRUPT_MASK`: one masks the channel's interrupt.
const CR_INTERRUPT_MASK: u32 = 1 << 2;
/// `TIMER_CR_PWM_ENABLE`.
const CR_PWM_ENABLE: u32 = 1 << 3;
const CR_BITS: u32 = 0xf;

/// `[?]` See the module documentation.
const VERSION: u32 = 0x3231_312a;

/// "No event": nothing that could change a line is counting.
const NO_EVENT: u64 = u64::MAX;

/// One DW_apb_timers channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Channel {
    load: u32,
    load2: u32,
    control: u32,
    /// The counter, at the block's tick.
    current: u32,
    /// The raw interrupt.
    raw: bool,
    /// In PWM mode: whether the count in progress was loaded from
    /// `load_count2`.
    second_half: bool,
}

impl Channel {
    const RESET: Channel = Channel {
        load: 0,
        load2: 0,
        control: 0,
        current: 0,
        raw: false,
        second_half: false,
    };

    fn enabled(&self) -> bool {
        self.control & CR_ENABLE != 0
    }

    fn pwm(&self) -> bool {
        self.control & (CR_PWM_ENABLE | CR_USER_MODE) == CR_PWM_ENABLE | CR_USER_MODE
    }

    /// The interrupt after the mask.
    fn status(&self) -> bool {
        self.raw && self.control & CR_INTERRUPT_MASK == 0
    }

    /// The rollover: the raw interrupt sets and the counter reloads.
    fn roll(&mut self) {
        self.raw = true;
        if self.control & CR_USER_MODE == 0 {
            self.current = u32::MAX;
        } else if self.pwm() {
            self.second_half = !self.second_half;
            self.current = if self.second_half {
                self.load2
            } else {
                self.load
            };
        } else {
            self.current = self.load;
        }
    }

    /// Counts until the next rollover.
    fn until_roll(&self) -> u64 {
        u64::from(self.current) + 1
    }

    /// Count `elapsed` ticks.
    fn count(&mut self, mut elapsed: u64) {
        if !self.enabled() || elapsed == 0 {
            return;
        }
        if elapsed < self.until_roll() {
            self.current -= elapsed as u32;
            return;
        }
        elapsed -= self.until_roll();
        self.roll();
        // Whole cycles bring the channel back to where it is now.
        let cycle = if self.control & CR_USER_MODE == 0 {
            1 << 32
        } else if self.pwm() {
            u64::from(self.load) + u64::from(self.load2) + 2
        } else {
            u64::from(self.load) + 1
        };
        elapsed %= cycle;
        while elapsed >= self.until_roll() {
            elapsed -= self.until_roll();
            self.roll();
        }
        self.current -= elapsed as u32;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    channels: [Channel; CHANNELS],
    /// The tick of its own domain this block has been advanced to.
    tick: u64,
}

impl State {
    const RESET: State = State {
        channels: [Channel::RESET; CHANNELS],
        tick: 0,
    };

    fn raw(&self) -> u32 {
        bits(|i| self.channels[i].raw)
    }

    fn status(&self) -> u32 {
        bits(|i| self.channels[i].status())
    }
}

fn bits(f: impl Fn(usize) -> bool) -> u32 {
    (0..CHANNELS).fold(0, |acc, i| acc | (u32::from(f(i)) << i))
}

struct Registers {
    state: Mutex<State>,
    irqs: Mutex<[Option<WireSource>; 2]>,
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
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let mut next = NO_EVENT;
        for ch in &state.channels {
            // A rollover moves a line only for an unmasked channel whose
            // interrupt is not already up.
            if ch.enabled() && ch.control & CR_INTERRUPT_MASK == 0 && !ch.raw {
                next = next.min(state.tick.saturating_add(ch.until_roll()));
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

    /// Drive both outputs. Called with **no lock held**.
    fn refresh_irq(&self) {
        let status = self.state.lock().status();
        let irqs = self.irqs.lock().clone();
        for (i, irq) in irqs.iter().enumerate() {
            if let Some(irq) = irq {
                irq.set(Level::from_bool(status & (0b11 << (2 * i)) != 0));
            }
        }
    }

    fn advance_to(&self, tick: u64) {
        let changed = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            let before = state.status();
            state.tick = tick;
            for ch in &mut state.channels {
                ch.count(elapsed);
            }
            self.republish(&state);
            state.status() != before
        };
        if changed {
            self.refresh_irq();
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

    /// Where the processor making a read stands in this block's domain; zero
    /// for a debug read or with no scheduler. No lock held.
    fn reader(&self, attrs: MemAttrs) -> u64 {
        match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        }
    }

    /// Read one register for a processor standing at tick `at`. Returns the
    /// value and whether an interrupt was acknowledged.
    fn read_register(&self, offset: u64, attrs: MemAttrs, at: u64) -> (u32, bool) {
        let mut state = self.state.lock();
        if offset < CHANNELS as u64 * CHANNEL_STRIDE {
            let i = (offset / CHANNEL_STRIDE) as usize;
            let ch = &mut state.channels[i];
            return match offset % CHANNEL_STRIDE {
                LOAD_COUNT => (ch.load, false),
                CURRENT_VALUE => {
                    // The counter as the reader sees it; the block stays
                    // where it is.
                    let mut seen = *ch;
                    seen.count(at.saturating_sub(state.tick));
                    (seen.current, false)
                }
                CONTROL => (ch.control, false),
                CH_EOI => {
                    let acked = !attrs.debug && ch.raw;
                    if acked {
                        ch.raw = false;
                        self.republish(&state);
                    }
                    (0, acked)
                }
                CH_INTR_STAT => (u32::from(ch.status()), false),
                _ => (0, false),
            };
        }
        match offset {
            INTR_STAT => (state.status(), false),
            EOI => {
                let acked = !attrs.debug && state.raw() != 0;
                if acked {
                    for ch in &mut state.channels {
                        ch.raw = false;
                    }
                    self.republish(&state);
                }
                (0, acked)
            }
            RAW_INTR_STAT => (state.raw(), false),
            COMP_VERSION => (VERSION, false),
            LOAD_COUNT2..LOAD_COUNT2_END => (
                state.channels[((offset - LOAD_COUNT2) / 4) as usize].load2,
                false,
            ),
            _ => (0, false),
        }
    }

    fn write_register(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        if offset < CHANNELS as u64 * CHANNEL_STRIDE {
            let ch = &mut state.channels[(offset / CHANNEL_STRIDE) as usize];
            match offset % CHANNEL_STRIDE {
                LOAD_COUNT => ch.load = value,
                CONTROL => {
                    let was = ch.enabled();
                    ch.control = value & CR_BITS;
                    if ch.enabled() && !was {
                        ch.current = ch.load;
                        ch.second_half = false;
                    }
                }
                // `current_value`, `eoi` and `intr_stat` are read-only:
                // the SDK's `eoi = eoi` acknowledges with the read.
                _ => {}
            }
        } else if (LOAD_COUNT2..LOAD_COUNT2_END).contains(&offset) {
            state.channels[((offset - LOAD_COUNT2) / 4) as usize].load2 = value;
        }
        self.republish(&state);
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let (word, lane) = split(offset, dst.len())?;
        self.sync(attrs);
        let at = self.reader(attrs);
        let (value, acked) = self.read_register(word, attrs, at);
        if acked {
            self.refresh_irq();
        }
        self.settle();
        put_lane(dst, value, lane);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let (word, lane) = split(offset, src.len())?;
        if attrs.debug {
            // A debug write would start a channel or move an interrupt;
            // refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let value = if src.len() == 4 {
            get_lane(src, 0, 0)
        } else {
            let (old, _) = self.read_register(word, MemAttrs::DEBUG, 0);
            get_lane(src, old, lane)
        };
        self.write_register(word, value);
        self.refresh_irq();
        self.settle();
        Ok(())
    }
}

/// Reduce an access of one, two or four bytes, naturally aligned, to the
/// offset of its 32-bit register and its byte lane. The K210's peripherals
/// are 32-bit registers; the SDK's bit-field structs may still compile to a
/// narrower access.
pub(crate) fn split(offset: u64, len: usize) -> MemResult<(u64, usize)> {
    if !matches!(len, 1 | 2 | 4) || !offset.is_multiple_of(len as u64) {
        return Err(BusError::BadAccess);
    }
    Ok((offset & !3, (offset & 3) as usize))
}

/// The bytes of `value` an access at `lane` returns.
pub(crate) fn put_lane(dst: &mut [u8], value: u32, lane: usize) {
    dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
}

/// `old` with the bytes of a write at `lane` put in.
pub(crate) fn get_lane(src: &[u8], old: u32, lane: usize) -> u32 {
    let mut bytes = old.to_le_bytes();
    bytes[lane..lane + src.len()].copy_from_slice(src);
    u32::from_le_bytes(bytes)
}

/// One K210 timer block: four DW_apb_timers channels.
#[derive(Debug)]
pub struct Timer {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Timer {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Timer> {
        props.reader().finish()?;
        Ok(Timer::default())
    }
}

impl Default for Timer {
    fn default() -> Timer {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            irqs: Mutex::with_rank(LockRank::WIRE, [const { None }; 2]),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
        });
        let region = Arc::new(Region::io(
            "k210.timer",
            WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Timer { regs, region }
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
        {
            let mut state = self.regs.state.lock();
            let tick = state.tick;
            *state = State::RESET;
            state.tick = tick;
            self.regs.republish(&state);
        }
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for ch in &state.channels {
            w.write_u32(ch.load)?;
            w.write_u32(ch.load2)?;
            w.write_u32(ch.control)?;
            w.write_u32(ch.current)?;
            w.write_bool(ch.raw)?;
            w.write_bool(ch.second_half)?;
        }
        w.write_u64(state.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::RESET;
        for ch in &mut state.channels {
            ch.load = r.read_u32()?;
            ch.load2 = r.read_u32()?;
            ch.control = r.read_u32()? & CR_BITS;
            ch.current = r.read_u32()?;
            ch.raw = r.read_bool()?;
            ch.second_half = r.read_bool()?;
        }
        state.tick = r.read_u64()?;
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
                message: format!("a K210 timer drives {}", IRQ_PINS.join(", ")),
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

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // Between rollovers that move a line, catch-up only counts.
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

impl Instance for Timer {}

/// The `k210.timer` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "K210 TIMER0-2: four DW_apb_timers down-counters, interrupts on irq0 (0/1) and irq1 (2/3)",
    properties: &[],
    construct: |props| Ok(Box::new(Timer::new(props)?)),
};

/// Add this module's classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this module's classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Timer::new(props)?)))
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME).region("").region("regs");
    for pin in IRQ_PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    vec![schema]
}

/// A probe on a device's output, for this family's tests.
#[cfg(test)]
pub(crate) mod probe {
    use alloc::sync::Arc;

    use crate::core::device::Device;
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink, WireSource};

    /// The level last driven, and how many times it rose.
    #[derive(Debug, Default)]
    pub(crate) struct Probe {
        high: AtomicU32,
        rises: AtomicU32,
    }

    impl Probe {
        pub(crate) fn is_high(&self) -> bool {
            self.high.load(Ordering::Relaxed) != 0
        }

        pub(crate) fn rises(&self) -> u32 {
            self.rises.load(Ordering::Relaxed)
        }
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            let was = self
                .high
                .swap(u32::from(level.is_high()), Ordering::Relaxed);
            if was == 0 && level.is_high() {
                self.rises.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    /// Connect a probe to `port` of `dev`.
    pub(crate) fn watch(dev: &dyn Device, port: &str) -> (Arc<Wire>, Arc<Probe>) {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let sink = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(port, WireSource::new(Arc::clone(&wire), id))
            .unwrap();
        (wire, sink)
    }
}

#[cfg(test)]
mod tests {
    use super::probe::watch;
    use super::*;

    fn read(dev: &Timer, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn peek(dev: &Timer, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEBUG).unwrap();
        u32::from_le_bytes(b)
    }

    fn write(dev: &Timer, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Timer, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    fn ch(n: u64, reg: u64) -> u64 {
        n * CHANNEL_STRIDE + reg
    }

    #[test]
    fn a_user_mode_channel_fires_every_load_plus_one_counts() {
        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        run(&dev, 7);
        write(&dev, ch(1, LOAD_COUNT), 99);
        // The SDK's `timer_set_enable(.., 1)`: user mode, enabled, unmasked.
        write(&dev, ch(1, CONTROL), CR_USER_MODE | CR_ENABLE);
        assert_eq!(read(&dev, ch(1, CURRENT_VALUE)), 99);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 100)
        );
        run(&dev, 99);
        assert_eq!(read(&dev, ch(1, CURRENT_VALUE)), 0);
        assert!(!irq0.is_high(), "one count short");
        run(&dev, 1);
        assert!(irq0.is_high(), "on the rollover");
        assert_eq!(read(&dev, ch(1, CURRENT_VALUE)), 99, "reloaded");
        assert_eq!(read(&dev, INTR_STAT), 0b10);
        assert_eq!(read(&dev, ch(1, CH_INTR_STAT)), 1);
        assert_eq!(read(&dev, RAW_INTR_STAT), 0b10);
        // Pending: no event until it is acknowledged.
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 30);
        // The channel's `eoi` clears it, and the period runs on.
        assert_eq!(read(&dev, ch(1, CH_EOI)), 0);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, RAW_INTR_STAT), 0);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 70)
        );
        run(&dev, 70);
        assert!(irq0.is_high(), "periodic, at 200");
    }

    #[test]
    fn a_single_shot_is_the_handler_disabling_the_channel() {
        let dev = Timer::default();
        let (_w, irq1) = watch(&dev, "irq1");
        write(&dev, ch(2, LOAD_COUNT), 9);
        write(&dev, ch(2, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 10);
        assert!(irq1.is_high());
        // `timer_set_enable(.., 0)` then `readl(&channel.eoi)`.
        write(&dev, ch(2, CONTROL), CR_INTERRUPT_MASK);
        read(&dev, ch(2, CH_EOI));
        assert!(!irq1.is_high());
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1000);
        assert_eq!(read(&dev, RAW_INTR_STAT), 0);
        assert_eq!(read(&dev, ch(2, CURRENT_VALUE)), 9, "stopped where it was");
    }

    #[test]
    fn the_two_lines_split_by_channel_and_the_mask_gates_them() {
        let dev = Timer::default();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");
        for (n, load) in [(0, 4), (1, 9), (2, 14), (3, 19)] {
            write(&dev, ch(n, LOAD_COUNT), load);
        }
        write(
            &dev,
            ch(3, CONTROL),
            CR_USER_MODE | CR_ENABLE | CR_INTERRUPT_MASK,
        );
        write(&dev, ch(2, CONTROL), CR_USER_MODE | CR_ENABLE);
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 5);
        assert!(irq0.is_high() && !irq1.is_high());
        run(&dev, 10);
        assert!(irq1.is_high());
        run(&dev, 5);
        // Channel 3 rolled over: raw, but masked.
        assert_eq!(read(&dev, RAW_INTR_STAT), 0b1101);
        assert_eq!(read(&dev, INTR_STAT), 0b0101);
        assert_eq!(read(&dev, ch(3, CH_INTR_STAT)), 0);
        // Channel 2's eoi leaves line A alone.
        read(&dev, ch(2, CH_EOI));
        assert!(irq0.is_high() && !irq1.is_high());
        // The block's eoi clears everything.
        read(&dev, EOI);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, RAW_INTR_STAT), 0);
    }

    #[test]
    fn free_running_reloads_all_ones() {
        let dev = Timer::default();
        write(&dev, ch(0, LOAD_COUNT), 3);
        write(&dev, ch(0, CONTROL), CR_ENABLE);
        run(&dev, 4);
        assert_eq!(read(&dev, RAW_INTR_STAT), 1);
        assert_eq!(read(&dev, ch(0, CURRENT_VALUE)), u32::MAX);
        run(&dev, 10);
        assert_eq!(read(&dev, ch(0, CURRENT_VALUE)), u32::MAX - 10);
    }

    #[test]
    fn the_sdk_interval_arithmetic_gives_its_period() {
        // `timer_set_interval(.., 1 ms)` on a 26 MHz timer clock, whose
        // step (38.46 ns) is not a whole number of nanoseconds.
        let clk: u64 = 26_000_000;
        let ns: u64 = 1_000_000;
        let min_step = 1e9 / clk as f64;
        let value = (ns as f64 / min_step) as u32;
        let returned = (min_step * f64::from(value)) as u64;
        assert_eq!(value, 26_000);
        assert_eq!(returned, 1_000_000);

        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, ch(0, LOAD_COUNT), value);
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, u64::from(value));
        assert!(!irq0.is_high());
        run(&dev, 1);
        assert!(irq0.is_high(), "load_count + 1 counts: 1 ms and one count");
    }

    #[test]
    fn pwm_alternates_the_two_reloads() {
        let dev = Timer::default();
        // `pwm_set_frequency` with 10 periods at 30 %: 7 and 3.
        write(&dev, ch(3, LOAD_COUNT), 7);
        write(&dev, LOAD_COUNT2 + 12, 3);
        write(
            &dev,
            ch(3, CONTROL),
            CR_INTERRUPT_MASK | CR_PWM_ENABLE | CR_USER_MODE | CR_ENABLE,
        );
        assert_eq!(peek(&dev, LOAD_COUNT2 + 12), 3);
        assert_eq!(Device::next_event_tick(&dev), None, "masked: no events");
        run(&dev, 8);
        assert_eq!(read(&dev, ch(3, CURRENT_VALUE)), 3);
        run(&dev, 4);
        assert_eq!(read(&dev, ch(3, CURRENT_VALUE)), 7);
        // Many whole periods later, the same phase.
        run(&dev, 12 * 1000 + 2);
        assert_eq!(read(&dev, ch(3, CURRENT_VALUE)), 5);
    }

    #[test]
    fn debug_reads_have_no_side_effects_and_debug_writes_are_refused() {
        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, ch(0, LOAD_COUNT), 0);
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 1);
        assert!(irq0.is_high());
        assert_eq!(peek(&dev, ch(0, CH_EOI)), 0);
        assert_eq!(peek(&dev, EOI), 0);
        assert!(irq0.is_high());
        assert_eq!(peek(&dev, RAW_INTR_STAT), 1);
        assert_eq!(peek(&dev, COMP_VERSION), VERSION);
        assert!(dev.regs.write(CONTROL, &[0; 4], MemAttrs::DEBUG).is_err());
        // A byte write merges into the register.
        dev.regs
            .write(ch(1, LOAD_COUNT) + 1, &[0x12], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, ch(1, LOAD_COUNT)), 0x1200);
        assert!(dev.regs.write(1, &[0; 2], MemAttrs::DEFAULT).is_err());
    }

    #[test]
    fn a_snapshot_mid_countdown_fires_at_the_same_tick() {
        let saved = Timer::default();
        write(&saved, ch(2, LOAD_COUNT), 999);
        write(&saved, ch(2, CONTROL), CR_USER_MODE | CR_ENABLE);
        write(&saved, ch(0, LOAD_COUNT), 3);
        write(&saved, ch(0, CONTROL), CR_ENABLE | CR_INTERRUPT_MASK);
        run(&saved, 400);

        let restored = Timer::default();
        let (_w, irq1) = watch(&restored, "irq1");
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::RESET);
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&restored) + 600)
        );
        run(&restored, 599);
        assert!(!irq1.is_high());
        run(&restored, 1);
        assert!(irq1.is_high());
    }

    #[test]
    fn a_reset_stops_everything_and_drops_the_lines() {
        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 1);
        assert!(irq0.is_high());
        Device::reset(&dev, ResetKind::Warm);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, ch(0, CONTROL)), 0);
        assert_eq!(Device::current_tick(&dev), 1);
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("").is_some());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named("irq1").map(|p| p.dir), Some(PortDir::Out));
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(
            dev.connect("irq2", WireSource::new(wire, ids.alloc()))
                .is_err()
        );
    }
}
