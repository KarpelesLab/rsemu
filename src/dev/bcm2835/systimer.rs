//! The BCM2835 System Timer: a 64-bit free-running counter and four 32-bit
//! compare channels.
//!
//! # Register map (*BCM2835 ARM Peripherals* §12.1)
//!
//! ```text
//!   0x00  CS   M3..M0: match detected since last cleared; write 1 to clear
//!   0x04  CLO  the counter, low 32 bits
//!   0x08  CHI  the counter, high 32 bits
//!   0x0c  C0   compare 0
//!   0x10  C1   compare 1
//!   0x14  C2   compare 2
//!   0x18  C3   compare 3
//! ```
//!
//! The block is at bus address `0x7e003000`, ARM physical `0x20003000`; the
//! region is `0x1c` bytes. `CLO` and `CHI` are described as read-only in the
//! text (the table says RW): writes to them are ignored here. Only 32-bit
//! accesses are accepted, as §12.1 gives every register as 32 bits.
//!
//! # Matching
//!
//! "Whenever the lower 32-bits of the free-running counter matches one of the
//! compare values the corresponding bit in the system timer control/status
//! register is set." So `Mn` is set on the count at which `CLO` *becomes*
//! `Cn` — a compare written equal to the counter's present value matches
//! the next time the counter comes round to it, 2³² counts later, not at
//! once. `Mn` stays set until software writes a one to it, and each flag is
//! one output (`m0`–`m3`), high while set: the interrupt controller's GPU
//! sources 0–3 (errata p113: "IRQ 0-3 are system timer interrupts 0-3").
//!
//! # Time
//!
//! **Lazily advanced** on this device's own clock domain, one tick per count
//! — the machine file binds `clock =` the timer's 1 MHz reference. The
//! counter is `tick − epoch`, where `epoch` is the tick of the last reset, so
//! nothing is stepped per count and nothing reads the host clock. The only
//! instant the scheduler is told about is the next match of a channel whose
//! flag is clear; a channel whose flag is already set cannot change its
//! output until software clears it, so it costs nothing.
//!
//! "The free running counter is ... stopped whenever the processor is
//! stopped in debug mode": there is no debug halt in this machine for it to
//! stop for.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 12 ("System Timer");
//! the public BCM2835 datasheet errata (elinux.org), entry p113. No Linux
//! driver, firmware or emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::Width;
use crate::core::wire::{Level, WireSource};
use crate::machine::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.systimer";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers: `CS` through `C3`.
pub const REGISTER_WINDOW_LEN: u64 = 0x1c;

/// How many compare channels there are.
pub const CHANNELS: usize = 4;

/// The match outputs, one per channel.
pub const MATCH_PINS: [&str; CHANNELS] = ["m0", "m1", "m2", "m3"];

const CS: u64 = 0x00;
const CLO: u64 = 0x04;
const CHI: u64 = 0x08;
const C0: u64 = 0x0c;

/// Tick value meaning "no event".
const NEVER: u64 = u64::MAX;

/// Everything under the lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Regs {
    /// The tick at which the counter read zero.
    epoch: u64,
    /// `M3..M0`.
    cs: u8,
    compare: [u32; CHANNELS],
}

impl Regs {
    /// Out of reset at tick `now`: the counter at zero, nothing matched.
    const fn reset(now: u64) -> Regs {
        Regs {
            epoch: now,
            cs: 0,
            compare: [0; CHANNELS],
        }
    }

    fn counter(&self, now: u64) -> u64 {
        now.wrapping_sub(self.epoch)
    }

    /// The first tick strictly after `now` at which `CLO` becomes `Cn`.
    fn next_match(&self, n: usize, now: u64) -> u64 {
        let clo = self.counter(now) as u32;
        let delta = self.compare[n].wrapping_sub(clo);
        let delta = if delta == 0 {
            1u64 << 32
        } else {
            u64::from(delta)
        };
        now.saturating_add(delta)
    }

    fn levels(&self) -> [bool; CHANNELS] {
        core::array::from_fn(|n| self.cs & (1 << n) != 0)
    }

    fn next_event(&self, now: u64) -> u64 {
        (0..CHANNELS)
            .filter(|&n| self.cs & (1 << n) == 0)
            .map(|n| self.next_match(n, now))
            .min()
            .unwrap_or(NEVER)
    }
}

/// What the register block and the device share.
struct Shared {
    regs: Mutex<Regs>,
    outs: Mutex<[Option<WireSource>; CHANNELS]>,
    lazy: Mutex<Option<LazyHandle>>,
    /// The tick reached. The scheduler reads it with its slot lock held, so
    /// it may not be behind a lock.
    tick: AtomicU64,
    /// [`Regs::next_event`], republished with every change.
    next_event: AtomicU64,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        match self.regs.try_lock() {
            Some(regs) => s.field("regs", &*regs),
            None => s.field("regs", &"<in use>"),
        };
        s.field("tick", &self.tick.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn publish(&self, regs: &Regs) {
        let now = self.tick.load(Ordering::Relaxed);
        self.next_event
            .store(regs.next_event(now), Ordering::Relaxed);
    }

    /// Drive the four outputs. Never called with the register lock held.
    fn drive(&self, levels: [bool; CHANNELS]) {
        let outs = self.outs.lock().clone();
        for (out, level) in outs.iter().zip(levels) {
            if let Some(out) = out {
                out.set(Level::from_bool(level));
            }
        }
    }

    fn advance_to(&self, target: u64) {
        let levels = {
            let mut regs = self.regs.lock();
            let now = self.tick.load(Ordering::Relaxed);
            if target > now {
                for n in 0..CHANNELS {
                    if regs.cs & (1 << n) == 0 && regs.next_match(n, now) <= target {
                        regs.cs |= 1 << n;
                    }
                }
                self.tick.store(target, Ordering::Relaxed);
            }
            self.publish(&regs);
            regs.levels()
        };
        self.drive(levels);
    }

    fn sync(&self, attrs: MemAttrs) {
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else {
            return;
        };
        let kind = if attrs.debug {
            AccessKind::Debug
        } else {
            AccessKind::Guest
        };
        let _ = handle.sync(kind);
    }
}

struct Port {
    shared: Arc<Shared>,
}

impl fmt::Debug for Port {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Port").finish_non_exhaustive()
    }
}

impl MemOps for Port {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        // First, and outside every lock this device owns.
        self.shared.sync(attrs);
        let now = self.shared.tick.load(Ordering::Relaxed);
        let regs = *self.shared.regs.lock();
        let v = match offset & !3 {
            CS => u32::from(regs.cs),
            CLO => regs.counter(now) as u32,
            CHI => (regs.counter(now) >> 32) as u32,
            o @ C0..=0x18 => regs.compare[((o - C0) / 4) as usize],
            _ => 0,
        };
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Clearing a match flag or moving a compare changes the guest's
            // interrupts; a debugger cannot do either harmlessly.
            return Err(BusError::BadAccess);
        }
        self.shared.sync(attrs);
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let levels = {
            let mut regs = self.shared.regs.lock();
            match offset & !3 {
                CS => regs.cs &= !(v as u8 & 0xf),
                o @ C0..=0x18 => regs.compare[((o - C0) / 4) as usize] = v,
                // CLO and CHI are read-only.
                _ => {}
            }
            self.shared.publish(&regs);
            regs.levels()
        };
        self.shared.drive(levels);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, crate::core::value::Endian::Little)
    }
}

/// The System Timer.
pub struct SysTimer {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for SysTimer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SysTimer")
            .field("shared", &self.shared)
            .finish_non_exhaustive()
    }
}

impl Default for SysTimer {
    fn default() -> Self {
        SysTimer::with_defaults()
    }
}

impl SysTimer {
    /// A timer in its reset state.
    #[must_use]
    pub fn with_defaults() -> SysTimer {
        let shared = Arc::new(Shared {
            regs: Mutex::with_rank(LockRank::DEVICE, Regs::reset(0)),
            outs: Mutex::with_rank(LockRank::WIRE, [const { None }; CHANNELS]),
            lazy: Mutex::new(None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
        });
        {
            let regs = shared.regs.lock();
            shared.publish(&regs);
        }
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::new(Port {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        SysTimer { shared, region }
    }

    /// Build one from machine-description properties. It takes none: the
    /// count rate is the device's clock domain, bound with `clock = …`.
    ///
    /// # Errors
    ///
    /// If any property was given at all.
    pub fn new(props: &Props) -> Result<SysTimer> {
        props.reader().finish()?;
        Ok(SysTimer::with_defaults())
    }

    /// The 64-bit counter as of the tick reached, without catching up.
    #[must_use]
    pub fn counter(&self) -> u64 {
        let now = self.shared.tick.load(Ordering::Relaxed);
        self.shared.regs.lock().counter(now)
    }

    /// Whether channel `n`'s match flag (and so its output) is set.
    #[must_use]
    pub fn matched(&self, n: usize) -> bool {
        self.shared.regs.lock().levels()[n]
    }
}

/// The `bcm2835.systimer` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 System Timer: a 64-bit free-running counter and four compare channels",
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
        // The counter restarts from zero at the tick of the reset; the tick
        // itself is the clock domain's and is not rewound.
        {
            let now = self.shared.tick.load(Ordering::Relaxed);
            let mut regs = self.shared.regs.lock();
            *regs = Regs::reset(now);
            self.shared.publish(&regs);
        }
        self.shared.drive([false; CHANNELS]);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = MATCH_PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: String::from(port),
                message: String::from("the system timer drives `m0`..`m3`, one per channel"),
            });
        };
        self.shared.outs.lock()[n] = Some(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if MATCH_PINS.contains(&port) {
            let levels = self.shared.regs.lock().levels();
            self.shared.drive(levels);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let regs = *self.shared.regs.lock();
        w.write_u64(regs.epoch)?;
        w.write_u8(regs.cs)?;
        for c in regs.compare {
            w.write_u32(c)?;
        }
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut regs = Regs::reset(0);
        regs.epoch = r.read_u64()?;
        regs.cs = r.read_u8()? & 0xf;
        for c in &mut regs.compare {
            *c = r.read_u32()?;
        }
        let tick = r.read_u64()?;
        let levels = {
            let mut slot = self.shared.regs.lock();
            *slot = regs;
            self.shared.tick.store(tick, Ordering::Relaxed);
            self.shared.publish(&slot);
            slot.levels()
        };
        self.shared.drive(levels);
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        let next = self.shared.next_event.load(Ordering::Relaxed);
        (next != NEVER).then_some(next)
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.shared.lazy.lock() = Some(handle);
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
    let mut schema = ClassSchema::new(CLASS_NAME).region("").region("regs");
    for pin in MATCH_PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    schema
}

#[cfg(test)]
mod tests;
