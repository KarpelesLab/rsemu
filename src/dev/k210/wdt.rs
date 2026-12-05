//! The K210's watchdogs, `k210.wdt` (WDT0 at `0x50400000`, WDT1 at
//! `0x50410000`; DW_apb_wdt).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `cr` | `WDT_EN`, `RMOD` (0 reset, 1 interrupt first), `RPL` |
//! | `0x04` | `torr` | `TOP` (bits 3:0) and `TOP_INIT` (bits 7:4) |
//! | `0x08` | `ccvr` | the counter, read-only |
//! | `0x0c` | `crr` | write `0x76` to restart the counter |
//! | `0x10` | `stat` | the interrupt |
//! | `0x14` | `eoi` | reading it clears the interrupt |
//! | `0x1c` | `prot_level` | storage |
//! | `0xe4`…`0xf4` | `comp_param_5`…`comp_param_1` | the configuration, read-only |
//! | `0xf8`, `0xfc` | `comp_version`, `comp_type` | read-only |
//!
//! # Counting
//!
//! **One tick of this device's clock domain is one count** (the machine file
//! puts each watchdog on its own clock; the SDK reads it back as
//! `SYSCTL_CLOCK_WDT0/1`). A timeout period is `2^(16 + i)` counts for a
//! `TOP`/`TOP_INIT` field of `i`: the DW_apb_wdt fixed-period table, which is
//! also what the SDK's `wdt_init` assumes when it returns
//! `2^(top + 16 + 1)` clocks as the time to reset in interrupt mode.
//!
//! Setting `WDT_EN` loads the `TOP_INIT` period; a restart — `0x76` written
//! to `crr`, the only value that does anything — loads the `TOP` period and
//! clears the interrupt. When the counter runs out:
//!
//! * in reset mode (`RMOD` = 0), the watchdog resets the system;
//! * in interrupt mode, the interrupt sets and the counter reloads the `TOP`
//!   period — unless the interrupt is still pending from the last timeout, in
//!   which case the system is reset. Reading `eoi` clears the interrupt
//!   without restarting the counter.
//!
//! Nothing ticks per count: the timeout is the block's next event, and a
//! register access catches it up. `ccvr` is read where the reading processor
//! stands, as the K210 timers' `current_value` is.
//!
//! # The reset
//!
//! A watchdog reset on the K210 resets the whole chip. With the `reset`
//! output connected, the watchdog **pulses it** and the machine decides what
//! it reaches; with it unconnected — `machines/k210.machine` — it asks for a
//! warm reset of the whole machine ([`RealizeCtx::machine_reset`]), taken at
//! the next quantum boundary, which calls [`Device::reset`] on every device,
//! this one included. Either way the watchdog puts itself back to its reset
//! state first, so a reset it caused does not leave it counting.
//!
//! `irq` is the interrupt output (PLIC 21 for WDT0, 22 for WDT1), high while
//! `stat` is set.
//!
//! # Not modelled, and assumptions
//!
//! * `[?]` `WDT_EN` can be cleared again: the DW_apb_wdt databook makes it
//!   sticky until reset, but the SDK's `wdt_stop` clears it, and Canaan wrote
//!   that driver for this part. A cleared `WDT_EN` stops the counter.
//! * `RPL` (the reset pulse length) and `prot_level` are storage: the reset
//!   here is a request, not a pulse of a length.
//! * `[?]` The `comp_param_*` and `comp_version` values describe a 32-bit
//!   counter with the fixed `TOP` table and dual periods, which is what the
//!   SDK assumes; no public K210 document gives the read values.
//!   `comp_type` is the DW_apb_wdt identifier, `0x44570120`.
//!
//! # Sources
//!
//! * The Synopsys DW_apb_wdt databook: counter, restart key, timeout table,
//!   response modes.
//! * The Kendryte standalone SDK (Copyright 2018 Canaan Inc., Apache-2.0):
//!   `lib/drivers/include/wdt.h` for the register layout, `wdt.c` for how
//!   firmware drives it, `platform.h` and `plic.h` for the addresses and
//!   interrupt numbers. No SDK code is reproduced.
//!
//! No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, MachineReset, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

use super::timer::{get_lane, put_lane, split};

const CLASS_NAME: &str = "k210.wdt";
const STATE_VERSION: u32 = 1;

/// How much address space the window covers: the 64 KiB slot `platform.h`
/// gives each watchdog.
pub const WINDOW_LEN: u64 = 0x1_0000;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";
/// The output pulsed when the watchdog resets the system.
pub const RESET_PIN: &str = "reset";

const CR: u64 = 0x00;
const TORR: u64 = 0x04;
const CCVR: u64 = 0x08;
const CRR: u64 = 0x0c;
const STAT: u64 = 0x10;
const EOI: u64 = 0x14;
const PROT_LEVEL: u64 = 0x1c;
const COMP_PARAM_5: u64 = 0xe4;
const COMP_PARAM_4: u64 = 0xe8;
const COMP_PARAM_3: u64 = 0xec;
const COMP_PARAM_2: u64 = 0xf0;
const COMP_PARAM_1: u64 = 0xf4;
const COMP_VERSION: u64 = 0xf8;
const COMP_TYPE: u64 = 0xfc;

/// `WDT_CR_ENABLE`.
const CR_ENABLE: u32 = 1 << 0;
/// `WDT_CR_RMOD_INTERRUPT`.
const CR_RMOD_INTERRUPT: u32 = 1 << 1;
/// `WDT_EN`, `RMOD` and `RPL`.
const CR_BITS: u32 = 0x1f;
/// `WDT_CRR_MASK`: the restart key.
const RESTART_KEY: u32 = 0x76;
/// `WDT_PROT_LEVEL_MASK`.
const PROT_LEVEL_BITS: u32 = 0x7;
/// `[?]` The databook's default protection level.
const PROT_LEVEL_RESET: u32 = 0x2;

/// `[?]` `WDT_CNT_WIDTH` = 32 (encoded as width − 16), `APB_DATA_WIDTH` =
/// 32 bits, `WDT_USE_FIX_TOP`, `WDT_DUAL_TOP`.
const PARAM_1: u32 = (16 << 24) | (2 << 8) | (1 << 6) | (1 << 2);
/// `[?]` `CP_WDT_CNT_RST`: the counter's reset value.
const PARAM_2: u32 = 0xffff;
/// `[?]` `CD_WDT_TOP_RST`.
const PARAM_3: u32 = 0;
/// `[?]` `CP_WDT_USER_TOP_INIT_MAX`.
const PARAM_4: u32 = 0;
/// `[?]` `CP_WDT_USER_TOP_MAX`.
const PARAM_5: u32 = 0;
/// `[?]` "110*".
const VERSION: u32 = 0x3131_302a;
/// The DW_apb_wdt component type.
const TYPE: u32 = 0x4457_0120;

/// "No event": the watchdog is not counting.
const NO_EVENT: u64 = u64::MAX;

/// The timeout period for a `TOP` field of `top`.
fn period(top: u32) -> u64 {
    1 << (16 + (top & 0xf))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cr: u32,
    torr: u32,
    /// The counter at the block's tick.
    count: u32,
    /// `stat`.
    int: bool,
    prot_level: u32,
    tick: u64,
}

/// What a stretch of counting did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Outcome {
    Quiet,
    Interrupt,
    Reset,
}

impl State {
    const RESET: State = State {
        cr: 0,
        torr: 0,
        count: PARAM_2,
        int: false,
        prot_level: PROT_LEVEL_RESET,
        tick: 0,
    };

    fn enabled(&self) -> bool {
        self.cr & CR_ENABLE != 0
    }

    fn top(&self) -> u32 {
        self.torr & 0xf
    }

    fn top_init(&self) -> u32 {
        (self.torr >> 4) & 0xf
    }

    fn until_timeout(&self) -> u64 {
        u64::from(self.count) + 1
    }

    /// Count `elapsed` ticks. A reset ends the counting: the caller puts the
    /// block back to its reset state.
    fn count(&mut self, mut elapsed: u64) -> Outcome {
        let mut outcome = Outcome::Quiet;
        if !self.enabled() {
            return outcome;
        }
        while elapsed >= self.until_timeout() {
            elapsed -= self.until_timeout();
            if self.cr & CR_RMOD_INTERRUPT == 0 || self.int {
                return Outcome::Reset;
            }
            self.int = true;
            outcome = Outcome::Interrupt;
            self.count = (period(self.top()) - 1) as u32;
        }
        self.count -= elapsed as u32;
        outcome
    }

    /// The block's reset state, at the same tick.
    fn reset_in_place(&mut self) {
        let tick = self.tick;
        *self = State::RESET;
        self.tick = tick;
    }
}

struct Registers {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    reset_out: Mutex<Option<WireSource>>,
    machine: Mutex<Option<Arc<MachineReset>>>,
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
        let next = if state.enabled() {
            state.tick.saturating_add(state.until_timeout())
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

    /// Drive `irq`. Called with **no lock held**.
    fn refresh_irq(&self) {
        let int = self.state.lock().int;
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(int));
        }
    }

    /// Reset the system. Called with **no lock held**: a machine reset
    /// reaches this device too.
    fn fire_reset(&self) {
        let out = self.reset_out.lock().clone();
        if let Some(out) = out {
            out.set(Level::High);
            out.set(Level::Low);
            return;
        }
        let machine = self.machine.lock().clone();
        if let Some(machine) = machine {
            machine.request();
        }
    }

    fn advance_to(&self, tick: u64) {
        let outcome = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            state.tick = tick;
            let outcome = state.count(elapsed);
            if outcome == Outcome::Reset {
                state.reset_in_place();
            }
            self.republish(&state);
            outcome
        };
        if outcome != Outcome::Quiet {
            self.refresh_irq();
        }
        if outcome == Outcome::Reset {
            self.fire_reset();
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

    fn reader(&self, attrs: MemAttrs) -> u64 {
        match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        }
    }

    /// Read one register for a processor at tick `at`; the value, and
    /// whether the interrupt was cleared.
    fn read_register(&self, offset: u64, attrs: MemAttrs, at: u64) -> (u32, bool) {
        let mut state = self.state.lock();
        let value = match offset {
            CR => state.cr,
            TORR => state.torr,
            CCVR => {
                // Where the reader stands, without moving the block. Past a
                // timeout the block has not reached, the reader sees the
                // counter as reloaded.
                let mut seen = *state;
                match seen.count(at.saturating_sub(state.tick)) {
                    Outcome::Reset => 0,
                    _ => seen.count,
                }
            }
            STAT => u32::from(state.int),
            EOI => {
                let acked = !attrs.debug && state.int;
                if acked {
                    state.int = false;
                    self.republish(&state);
                }
                return (0, acked);
            }
            PROT_LEVEL => state.prot_level,
            COMP_PARAM_5 => PARAM_5,
            COMP_PARAM_4 => PARAM_4,
            COMP_PARAM_3 => PARAM_3,
            COMP_PARAM_2 => PARAM_2,
            COMP_PARAM_1 => PARAM_1,
            COMP_VERSION => VERSION,
            COMP_TYPE => TYPE,
            // `crr` is write-only; the rest is a hole.
            _ => 0,
        };
        (value, false)
    }

    fn write_register(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        match offset {
            CR => {
                let was = state.enabled();
                state.cr = value & CR_BITS;
                if state.enabled() && !was {
                    state.count = (period(state.top_init()) - 1) as u32;
                }
            }
            TORR => state.torr = value & 0xff,
            CRR if value == RESTART_KEY => {
                state.count = (period(state.top()) - 1) as u32;
                state.int = false;
            }
            PROT_LEVEL => state.prot_level = value & PROT_LEVEL_BITS,
            _ => {}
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
            // A debug write would feed the dog or start it.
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

/// One K210 watchdog.
#[derive(Debug)]
pub struct Wdt {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Wdt {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Wdt> {
        props.reader().finish()?;
        Ok(Wdt::default())
    }
}

impl Default for Wdt {
    fn default() -> Wdt {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            reset_out: Mutex::with_rank(LockRank::WIRE, None),
            machine: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
        });
        let region = Arc::new(Region::io(
            "k210.wdt",
            WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Wdt { regs, region }
    }
}

impl Device for Wdt {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.regs.machine.lock() = Some(ctx.machine_reset()?);
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            state.reset_in_place();
            self.regs.republish(&state);
        }
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.cr)?;
        w.write_u32(state.torr)?;
        w.write_u32(state.count)?;
        w.write_bool(state.int)?;
        w.write_u32(state.prot_level)?;
        w.write_u64(state.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::RESET;
        state.cr = r.read_u32()? & CR_BITS;
        state.torr = r.read_u32()? & 0xff;
        state.count = r.read_u32()?;
        state.int = r.read_bool()?;
        state.prot_level = r.read_u32()? & PROT_LEVEL_BITS;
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
        match port {
            IRQ_PIN => {
                *self.regs.irq.lock() = Some(source);
                self.regs.refresh_irq();
            }
            RESET_PIN => {
                source.set(Level::Low);
                *self.regs.reset_out.lock() = Some(source);
            }
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!("a K210 watchdog drives {IRQ_PIN} and {RESET_PIN}"),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // Between timeouts a catch-up only counts down.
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

impl Instance for Wdt {}

/// The `k210.wdt` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "K210 WDT0/WDT1: a DW_apb_wdt that interrupts, then resets the machine",
    properties: &[],
    construct: |props| Ok(Box::new(Wdt::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Wdt::new(props)?)))
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(RESET_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::super::timer::probe::watch;
    use super::*;
    use crate::core::device::Deferred;
    use crate::core::hosts::HostObjects;
    use crate::core::space::RequesterId;

    fn read(dev: &Wdt, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn peek(dev: &Wdt, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEBUG).unwrap();
        u32::from_le_bytes(b)
    }

    fn write(dev: &Wdt, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Wdt, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// The SDK's `wdt_init` after its sysctl calls: interrupt mode, `TOP`
    /// in both fields, then `wdt_enable`.
    fn sdk_start(dev: &Wdt, top: u32) {
        let cr = read(dev, CR);
        write(dev, CR, (cr & !CR_RMOD_INTERRUPT) | CR_RMOD_INTERRUPT);
        write(dev, TORR, (top << 4) | top);
        write(dev, CRR, RESTART_KEY);
        let cr = read(dev, CR);
        write(dev, CR, cr | CR_ENABLE);
    }

    fn realized() -> (Wdt, Arc<MachineReset>) {
        let dev = Wdt::default();
        let hosts = HostObjects::new();
        let mut deferred = Deferred::new();
        let mut ctx = RealizeCtx::new("wdt", RequesterId::default(), &mut deferred, &hosts);
        Device::realize(&dev, &mut ctx).unwrap();
        (dev, MachineReset::open(&hosts).unwrap())
    }

    #[test]
    fn a_timeout_interrupts_and_the_next_resets_the_machine() {
        let (dev, machine) = realized();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_start(&dev, 0);
        let p = period(0);
        assert_eq!(read(&dev, CCVR), (p - 1) as u32);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + p)
        );
        run(&dev, p - 1);
        assert!(!irq.is_high());
        run(&dev, 1);
        assert!(irq.is_high(), "the first timeout interrupts");
        assert_eq!(read(&dev, STAT), 1);
        assert_eq!(machine.take(), None);
        run(&dev, p - 1);
        assert_eq!(machine.take(), None);
        run(&dev, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm), "the second resets");
        assert!(!irq.is_high());
        assert_eq!(read(&dev, CR), 0, "and the watchdog with it");
        assert_eq!(Device::next_event_tick(&dev), None);
    }

    #[test]
    fn the_restart_key_postpones_the_timeout_and_a_wrong_key_does_not() {
        let (dev, machine) = realized();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_start(&dev, 1);
        let p = period(1);
        run(&dev, p - 10);
        write(&dev, CRR, 0x75);
        write(&dev, CRR, 0x76 << 8);
        assert_eq!(read(&dev, CCVR), 9, "a wrong key changes nothing");
        // `wdt_feed`.
        write(&dev, CRR, RESTART_KEY);
        assert_eq!(read(&dev, CCVR), (p - 1) as u32);
        run(&dev, p - 1);
        assert!(!irq.is_high());
        run(&dev, 1);
        assert!(irq.is_high());
        // Feeding also clears the interrupt.
        write(&dev, CRR, RESTART_KEY);
        assert!(!irq.is_high());
        run(&dev, p);
        assert!(irq.is_high());
        // `wdt_clear_interrupt`: eoi = eoi. The counter is not restarted.
        let eoi = read(&dev, EOI);
        write(&dev, EOI, eoi);
        assert!(!irq.is_high());
        run(&dev, p);
        assert!(irq.is_high());
        assert_eq!(machine.take(), None);
    }

    #[test]
    fn reset_mode_resets_at_the_first_timeout_through_the_pin() {
        let dev = Wdt::default();
        let (_w, reset) = watch(&dev, RESET_PIN);
        write(&dev, TORR, 0x20);
        write(&dev, CR, CR_ENABLE);
        // `TOP_INIT` sets the first period.
        let p = period(2);
        run(&dev, p - 1);
        assert_eq!(reset.rises(), 0);
        run(&dev, 1);
        assert_eq!(reset.rises(), 1);
        assert!(!reset.is_high(), "a pulse");
    }

    #[test]
    fn a_stopped_watchdog_does_not_count() {
        let (dev, machine) = realized();
        sdk_start(&dev, 0);
        run(&dev, 100);
        // `wdt_stop`.
        write(&dev, CRR, RESTART_KEY);
        let cr = read(&dev, CR);
        write(&dev, CR, cr & !CR_ENABLE);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1 << 30);
        assert_eq!(machine.take(), None);
    }

    #[test]
    fn debug_reads_have_no_side_effects() {
        let dev = Wdt::default();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_start(&dev, 0);
        run(&dev, period(0));
        assert!(irq.is_high());
        assert_eq!(peek(&dev, EOI), 0);
        assert!(irq.is_high());
        assert_eq!(peek(&dev, STAT), 1);
        assert_eq!(peek(&dev, COMP_TYPE), TYPE);
        assert_eq!(peek(&dev, PROT_LEVEL), PROT_LEVEL_RESET);
        assert!(
            dev.regs
                .write(CRR, &[0x76, 0, 0, 0], MemAttrs::DEBUG)
                .is_err()
        );
        read(&dev, EOI);
        assert!(!irq.is_high());
    }

    #[test]
    fn a_snapshot_mid_countdown_times_out_at_the_same_tick() {
        let saved = Wdt::default();
        sdk_start(&saved, 0);
        run(&saved, 1000);
        let restored = Wdt::default();
        let (_w, irq) = watch(&restored, IRQ_PIN);
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::RESET);
        let left = period(0) - 1000;
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&restored) + left)
        );
        run(&restored, left - 1);
        assert!(!irq.is_high());
        run(&restored, 1);
        assert!(irq.is_high());
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(RESET_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        assert!(Wdt::new(&Props::new().with("top", 3u64)).is_err());
    }
}
