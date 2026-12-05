//! The BCM2835 ARM Timer: an SP804-derived down-counter on the APB clock,
//! with Broadcom's pre-divider and a free-running counter added.
//!
//! # Register map (*BCM2835 ARM Peripherals* §14.2)
//!
//! The registers are at offsets `0x400`–`0x423` of the block at bus address
//! `0x7e00b000`; this device's region is those nine registers, `0x24` bytes,
//! with its offset 0 at the block's `0x400` — mapped at ARM physical
//! `0x2000b400`.
//!
//! ```text
//!   0x00  Load         written: reload Value at once; reads back
//!   0x04  Value        the counter (read-only)
//!   0x08  Control      see below; reset 0x003e0020
//!   0x0c  IRQ clear    write: clear the pending bit; reads 0x544d5241 ("ARMT")
//!   0x10  RAW IRQ      bit 0: the pending bit
//!   0x14  Masked IRQ   bit 0: pending AND interrupt enable
//!   0x18  Reload       Load without the immediate reload
//!   0x1c  Pre-divider  bits 9:0, reset 0x7d
//!   0x20  Free running the free-running counter (read-only)
//! ```
//!
//! The errata (p198) correct the document's addresses for RAW (`0x410`) and
//! masked (`0x414`), and (p197) say control bit 1 selects a **32-bit**
//! counter, not 23-bit, and that bits 31:24 are the unused ones.
//!
//! `Control`: bit 1 counter width (0 = 16-bit, 1 = 32-bit), bits 3:2 the
//! prescale (`/1`, `/16`, `/256`, and `11` = `/1` per §14.2), bit 5 interrupt
//! enable, bit 7 timer enable, bit 8 halt in debug (stored; nothing halts),
//! bit 9 free-running counter enable, bits 23:16 the free-running counter's
//! own pre-scaler. Bits 0 (one-shot) and 6 (periodic) are stored and have no
//! effect: "The timer is always in wrapping mode" / "always in free running
//! mode".
//!
//! # Counting
//!
//! The count clock is `APB / (pre-divider + 1)` (§14.2), then the prescale.
//! "It is counted down each timer clock until the value 0 is reached. Then
//! the value register is re-loaded from the timer load register and the
//! interrupt pending bit is set." So Value runs `Load, Load − 1, …, 0`, and
//! the count clock after the one that found it at zero reloads it and sets
//! the pending bit — a period of `Load + 1` count clocks, which is SP804's
//! periodic behaviour too. In 16-bit mode the counter is the low half of
//! Load.
//!
//! The divider's phase restarts when the timer is enabled and when the
//! pre-divider or prescale changes, so the first count clock lands exactly
//! one count period later — deterministic, and off from silicon by less
//! than one count clock at the change, never cumulatively. A Load write
//! keeps the phase.
//!
//! The free-running counter "is incremented immediately after it is
//! enabled", at `APB / (pre-scaler + 1)`, and is never reset; disabling it
//! freezes it.
//!
//! The interrupt output `irq` is the masked bit, which the interrupt
//! controller sees as ARM source 0 (basic pending bit 0).
//!
//! # Time
//!
//! **Lazily advanced** on this device's clock domain, one tick per APB
//! cycle — the machine file binds `clock =` the core clock, 250 MHz on a
//! Raspberry Pi (errata, introduction). Counter values are integer
//! arithmetic from an anchor, and the scheduler is told only about the next
//! reload that would change the output: enabled, interrupt enabled, pending
//! clear.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 14 ("Timer (ARM
//! side)"); the public BCM2835 datasheet errata (elinux.org), entries p196,
//! p197 and p198. No Linux driver, firmware or emulator source of any licence
//! was consulted.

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
pub const CLASS_NAME: &str = "bcm2835.armtimer";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers: Load to Free running.
pub const REGISTER_WINDOW_LEN: u64 = 0x24;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

const LOAD: u64 = 0x00;
const VALUE: u64 = 0x04;
const CONTROL: u64 = 0x08;
const IRQ_CLEAR: u64 = 0x0c;
const RAW_IRQ: u64 = 0x10;
const MASKED_IRQ: u64 = 0x14;
const RELOAD: u64 = 0x18;
const PREDIV: u64 = 0x1c;
const FREE_RUNNING: u64 = 0x20;

/// What the IRQ clear register reads: "ARMT", byte-reversed.
pub const IRQ_CLEAR_READ: u32 = 0x544d_5241;

/// `Control` out of reset (§14.2).
const CONTROL_RESET: u32 = 0x003e_0020;
/// `Control`'s bits that exist: 23:0 (errata p197: 31:24 are unused).
const CONTROL_MASK: u32 = 0x00ff_03ff;
const CTL_32BIT: u32 = 1 << 1;
const CTL_IE: u32 = 1 << 5;
const CTL_ENABLE: u32 = 1 << 7;
const CTL_FRC_ENABLE: u32 = 1 << 9;

/// The pre-divider out of reset: divide by 126.
const PREDIV_RESET: u32 = 0x7d;

/// Tick value meaning "no event".
const NEVER: u64 = u64::MAX;

/// Everything under the lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Regs {
    load: u32,
    /// Value as of `anchor`.
    count: u32,
    /// The tick of the timer's last count clock, or of its start.
    anchor: u64,
    control: u32,
    pending: bool,
    prediv: u32,
    /// The free-running counter as of `frc_anchor`.
    frc: u32,
    frc_anchor: u64,
}

impl Regs {
    const RESET: Regs = Regs {
        load: 0,
        count: 0,
        anchor: 0,
        control: CONTROL_RESET,
        pending: false,
        prediv: PREDIV_RESET,
        frc: 0,
        frc_anchor: 0,
    };

    fn mask(&self) -> u32 {
        if self.control & CTL_32BIT != 0 {
            u32::MAX
        } else {
            0xffff
        }
    }

    /// APB ticks per count clock.
    fn divider(&self) -> u64 {
        let prescale = match (self.control >> 2) & 3 {
            1 => 16,
            2 => 256,
            _ => 1,
        };
        (u64::from(self.prediv) + 1) * prescale
    }

    fn running(&self) -> bool {
        self.control & CTL_ENABLE != 0
    }

    fn clocks(&self, now: u64) -> u64 {
        now.saturating_sub(self.anchor) / self.divider()
    }

    /// Value and the number of reloads after `clocks` count clocks.
    fn after(&self, clocks: u64) -> (u32, u64) {
        let count = u64::from(self.count);
        if clocks <= count {
            return ((count - clocks) as u32, 0);
        }
        let past = clocks - count - 1;
        let top = u64::from(self.load & self.mask());
        let period = top + 1;
        ((top - past % period) as u32, 1 + past / period)
    }

    fn value(&self, now: u64) -> u32 {
        if self.running() {
            self.after(self.clocks(now)).0
        } else {
            self.count
        }
    }

    /// Move the anchor to the last count clock at or before `now`.
    fn rebase(&mut self, now: u64) {
        if self.running() {
            let clocks = self.clocks(now);
            self.count = self.after(clocks).0;
            self.anchor = self.anchor.saturating_add(clocks * self.divider());
        }
    }

    fn frc_divider(&self) -> u64 {
        u64::from((self.control >> 16) & 0xff) + 1
    }

    fn frc_value(&self, now: u64) -> u32 {
        if self.control & CTL_FRC_ENABLE == 0 {
            return self.frc;
        }
        let clocks = now.saturating_sub(self.frc_anchor) / self.frc_divider();
        self.frc.wrapping_add(clocks as u32)
    }

    fn frc_rebase(&mut self, now: u64) {
        if self.control & CTL_FRC_ENABLE != 0 {
            let clocks = now.saturating_sub(self.frc_anchor) / self.frc_divider();
            self.frc = self.frc.wrapping_add(clocks as u32);
            self.frc_anchor = self.frc_anchor.saturating_add(clocks * self.frc_divider());
        }
    }

    fn level(&self) -> bool {
        self.pending && self.control & CTL_IE != 0
    }

    fn next_event(&self, now: u64) -> u64 {
        if !self.running() || self.control & CTL_IE == 0 || self.pending {
            return NEVER;
        }
        let (_, done) = self.after(self.clocks(now));
        let period = u64::from(self.load & self.mask()) + 1;
        let clock = (u64::from(self.count) + 1).saturating_add(done.saturating_mul(period));
        self.anchor
            .saturating_add(clock.saturating_mul(self.divider()))
    }

    fn read(&self, offset: u64, now: u64) -> u32 {
        match offset {
            LOAD | RELOAD => self.load,
            VALUE => self.value(now),
            CONTROL => self.control,
            IRQ_CLEAR => IRQ_CLEAR_READ,
            RAW_IRQ => u32::from(self.pending),
            MASKED_IRQ => u32::from(self.level()),
            PREDIV => self.prediv,
            FREE_RUNNING => self.frc_value(now),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, v: u32, now: u64) {
        match offset {
            LOAD => {
                self.rebase(now);
                self.load = v;
                self.count = v & self.mask();
            }
            RELOAD => {
                self.rebase(now);
                self.load = v;
            }
            CONTROL => {
                self.rebase(now);
                self.frc_rebase(now);
                let old = self.control;
                let new = v & CONTROL_MASK;
                let old_div = self.divider();
                let old_frc_div = self.frc_divider();
                self.control = new;
                if (old & CTL_ENABLE == 0 && new & CTL_ENABLE != 0) || self.divider() != old_div {
                    self.anchor = now;
                }
                if (old & CTL_FRC_ENABLE == 0 && new & CTL_FRC_ENABLE != 0)
                    || self.frc_divider() != old_frc_div
                {
                    self.frc_anchor = now;
                }
                // A change of width truncates the count to the new one.
                self.count &= self.mask();
            }
            IRQ_CLEAR => self.pending = false,
            PREDIV => {
                self.rebase(now);
                let old = self.divider();
                self.prediv = v & 0x3ff;
                if self.divider() != old {
                    self.anchor = now;
                }
            }
            // Value, RAW, masked and the free-running counter are read-only.
            _ => {}
        }
    }
}

/// What the register block and the device share.
struct Shared {
    regs: Mutex<Regs>,
    irq: Mutex<Option<WireSource>>,
    lazy: Mutex<Option<LazyHandle>>,
    tick: AtomicU64,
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

    fn drive(&self, level: bool) {
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(level));
        }
    }

    fn advance_to(&self, target: u64) {
        let level = {
            let mut regs = self.regs.lock();
            let now = self.tick.load(Ordering::Relaxed);
            if target > now {
                if regs.running() {
                    let (_, before) = regs.after(regs.clocks(now));
                    let (_, after) = regs.after(regs.clocks(target));
                    if after > before {
                        regs.pending = true;
                    }
                }
                self.tick.store(target, Ordering::Relaxed);
            }
            self.publish(&regs);
            regs.level()
        };
        self.drive(level);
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
        self.shared.sync(attrs);
        let now = self.shared.tick.load(Ordering::Relaxed);
        let v = self.shared.regs.lock().read(offset & !3, now);
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debugger write would move the guest's time or interrupts.
            return Err(BusError::BadAccess);
        }
        self.shared.sync(attrs);
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let now = self.shared.tick.load(Ordering::Relaxed);
        let level = {
            let mut regs = self.shared.regs.lock();
            regs.write(offset & !3, v, now);
            self.shared.publish(&regs);
            regs.level()
        };
        self.shared.drive(level);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, crate::core::value::Endian::Little)
    }
}

/// The ARM Timer.
pub struct ArmTimer {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for ArmTimer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ArmTimer")
            .field("shared", &self.shared)
            .finish_non_exhaustive()
    }
}

impl Default for ArmTimer {
    fn default() -> Self {
        ArmTimer::with_defaults()
    }
}

impl ArmTimer {
    /// A timer in its reset state.
    #[must_use]
    pub fn with_defaults() -> ArmTimer {
        let shared = Arc::new(Shared {
            regs: Mutex::with_rank(LockRank::DEVICE, Regs::RESET),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            lazy: Mutex::new(None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::new(Port {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        ArmTimer { shared, region }
    }

    /// Build one from machine-description properties. It takes none: the
    /// APB clock is the device's clock domain, bound with `clock = …`.
    ///
    /// # Errors
    ///
    /// If any property was given at all.
    pub fn new(props: &Props) -> Result<ArmTimer> {
        props.reader().finish()?;
        Ok(ArmTimer::with_defaults())
    }

    /// Value as of the tick reached, without catching up.
    #[must_use]
    pub fn value(&self) -> u32 {
        let now = self.shared.tick.load(Ordering::Relaxed);
        self.shared.regs.lock().value(now)
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.shared.regs.lock().level()
    }
}

/// The `bcm2835.armtimer` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 ARM Timer: SP804-style down-counter, pre-divider and free-running counter",
    properties: &[],
    construct: |props| Ok(Box::new(ArmTimer::new(props)?)),
};

impl Device for ArmTimer {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut regs = self.shared.regs.lock();
            *regs = Regs::RESET;
            self.shared.publish(&regs);
        }
        self.shared.drive(false);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: String::from(port),
                message: String::from("the ARM timer drives `irq`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            let level = self.shared.regs.lock().level();
            self.shared.drive(level);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let r = *self.shared.regs.lock();
        w.write_u32(r.load)?;
        w.write_u32(r.count)?;
        w.write_u64(r.anchor)?;
        w.write_u32(r.control)?;
        w.write_u8(u8::from(r.pending))?;
        w.write_u32(r.prediv)?;
        w.write_u32(r.frc)?;
        w.write_u64(r.frc_anchor)?;
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let regs = Regs {
            load: r.read_u32()?,
            count: r.read_u32()?,
            anchor: r.read_u64()?,
            control: r.read_u32()? & CONTROL_MASK,
            pending: r.read_u8()? != 0,
            prediv: r.read_u32()? & 0x3ff,
            frc: r.read_u32()?,
            frc_anchor: r.read_u64()?,
        };
        let tick = r.read_u64()?;
        let level = {
            let mut slot = self.shared.regs.lock();
            *slot = regs;
            self.shared.tick.store(tick, Ordering::Relaxed);
            self.shared.publish(&slot);
            slot.level()
        };
        self.shared.drive(level);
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

impl Instance for ArmTimer {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(ArmTimer::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir};
    ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use alloc::vec::Vec;

    fn port(t: &ArmTimer) -> Port {
        Port {
            shared: Arc::clone(&t.shared),
        }
    }

    fn read(t: &ArmTimer, offset: u64) -> u32 {
        let mut buf = [0u8; 4];
        port(t).read(offset, &mut buf, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(buf)
    }

    fn write(t: &ArmTimer, offset: u64, value: u32) {
        port(t)
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    fn with_irq() -> (ArmTimer, Arc<Probe>) {
        let t = ArmTimer::with_defaults();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        t.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        (t, probe)
    }

    #[test]
    fn registers_come_out_of_reset_with_the_documented_values() {
        let t = ArmTimer::with_defaults();
        assert_eq!(read(&t, CONTROL), 0x003e_0020);
        assert_eq!(read(&t, PREDIV), 0x7d);
        assert_eq!(read(&t, IRQ_CLEAR), 0x544d_5241, "\"ARMT\"");
        assert_eq!(read(&t, RAW_IRQ), 0);
        assert_eq!(t.next_event_tick(), None);
    }

    #[test]
    fn the_period_is_load_plus_one_count_clocks_of_apb_over_the_dividers() {
        // Pre-divider 0 and prescale /16: sixteen APB ticks a count clock.
        let (t, probe) = with_irq();
        write(&t, PREDIV, 0);
        write(&t, LOAD, 9);
        write(&t, CONTROL, CTL_32BIT | (1 << 2) | CTL_IE | CTL_ENABLE);
        assert_eq!(t.next_event_tick(), Some(160));
        t.advance_to(159);
        assert_eq!(read(&t, VALUE), 0);
        assert_eq!(read(&t, RAW_IRQ), 0);
        t.advance_to(160);
        assert_eq!(read(&t, VALUE), 9, "reloaded");
        assert_eq!(read(&t, RAW_IRQ), 1);
        assert_eq!(read(&t, MASKED_IRQ), 1);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        write(&t, IRQ_CLEAR, 0);
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
        assert_eq!(t.next_event_tick(), Some(320));
    }

    #[test]
    fn the_reset_predivider_divides_by_126() {
        let t = ArmTimer::with_defaults();
        write(&t, LOAD, 1000);
        write(&t, CONTROL, CTL_32BIT | CTL_ENABLE);
        t.advance_to(126 * 3 + 125);
        assert_eq!(read(&t, VALUE), 997);
    }

    #[test]
    fn reload_waits_for_the_next_wrap_and_sixteen_bit_mode_truncates() {
        let t = ArmTimer::with_defaults();
        write(&t, PREDIV, 0);
        write(&t, LOAD, 0x1_0004);
        write(&t, CONTROL, CTL_ENABLE); // 16-bit, /1
        assert_eq!(read(&t, VALUE), 4, "the low half of Load");
        write(&t, RELOAD, 2);
        t.advance_to(3);
        assert_eq!(read(&t, VALUE), 1, "Reload does not reload at once");
        t.advance_to(5);
        assert_eq!(read(&t, VALUE), 2, "but the wrap takes it");
        assert_eq!(read(&t, RAW_IRQ), 1, "raw sets with the interrupt off");
        assert_eq!(read(&t, MASKED_IRQ), 0);
    }

    #[test]
    fn the_free_running_counter_counts_on_its_own_prescaler() {
        let t = ArmTimer::with_defaults();
        // Pre-scaler 0x3e: APB / 63.
        write(&t, CONTROL, CONTROL_RESET | CTL_FRC_ENABLE);
        t.advance_to(63 * 10 + 5);
        assert_eq!(read(&t, FREE_RUNNING), 10);
        write(&t, CONTROL, CONTROL_RESET);
        t.advance_to(100_000);
        assert_eq!(read(&t, FREE_RUNNING), 10, "frozen while disabled");
    }

    #[test]
    fn a_debug_read_is_harmless_and_a_debug_write_refused() {
        let t = ArmTimer::with_defaults();
        let mut b = [0u8; 4];
        port(&t).read(CONTROL, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(u32::from_le_bytes(b), CONTROL_RESET);
        assert!(
            port(&t)
                .write(CONTROL, &[0, 0, 0, 0], MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(read(&t, CONTROL), CONTROL_RESET);
    }

    fn snapshot(t: &ArmTimer) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("at", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("at", CLASS.name, CLASS.version).unwrap();
            t.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = ArmTimer::with_defaults();
        write(&saved, PREDIV, 3);
        write(&saved, LOAD, 500);
        write(
            &saved,
            CONTROL,
            CONTROL_RESET | CTL_32BIT | CTL_ENABLE | CTL_FRC_ENABLE,
        );
        saved.advance_to(12_345);
        let bytes = snapshot(&saved);
        let restored = ArmTimer::with_defaults();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("at", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        restored.load(&mut chunk.reader()).unwrap();
        let want = *saved.shared.regs.lock();
        assert_eq!(*restored.shared.regs.lock(), want);
        assert_eq!(snapshot(&restored), bytes, "identical state bytes");
        saved.advance_to(99_999);
        restored.advance_to(99_999);
        assert_eq!(restored.value(), saved.value());
        assert_eq!(read(&restored, FREE_RUNNING), read(&saved, FREE_RUNNING));
        assert_eq!(restored.next_event_tick(), saved.next_event_tick());
    }

    #[test]
    fn a_board_binds_the_apb_clock_and_the_scheduler_raises_the_interrupt() {
        use crate::core::clock::GlobalTime;

        let mut options = crate::machine::BuildOptions::new();
        options.classes.insert(schema());
        for s in crate::machine::builtin::schemas() {
            options.classes.insert(s);
        }
        bind(&mut options.bindings).unwrap();
        crate::machine::builtin::bind(&mut options.bindings).unwrap();
        let mut registry = crate::core::Registry::new();
        register(&mut registry).unwrap();
        crate::machine::builtin::register(&mut registry).unwrap();

        let text = concat!(
            "machine \"m\" {\n",
            "  osc apb = 250000000 Hz\n",
            "  space mem { width = 32 }\n",
            "  object sram \"ram\" { size = 4K }\n",
            "  object timer \"bcm2835.armtimer\" { clock = apb }\n",
            "  map mem 0x00000000 size 4K = sram\n",
            "  map mem 0x2000b400 size 0x24 = timer\n",
            "}\n"
        );
        let mut machine = crate::machine::build("t.machine", text, &registry, &options)
            .expect("the board builds");
        let space = Arc::clone(machine.space("mem").expect("mem"));
        let base = 0x2000_b400u64;
        let poke = |offset: u64, value: u32| {
            space
                .write(
                    base + offset,
                    Width::U32,
                    u64::from(value),
                    MemAttrs::DEFAULT,
                )
                .unwrap();
        };
        let peek = |offset: u64| -> u32 {
            space
                .read(base + offset, Width::U32, MemAttrs::DEFAULT)
                .unwrap() as u32
        };
        // 250 MHz / (249 + 1) = 1 MHz count clock; Load 999 is a millisecond.
        poke(PREDIV, 249);
        poke(LOAD, 999);
        poke(CONTROL, CTL_32BIT | CTL_IE | CTL_ENABLE);
        machine.run_for(GlobalTime::from_nanos(500_000)).unwrap();
        assert_eq!(peek(RAW_IRQ), 0);
        let v = peek(VALUE);
        assert!((495..=505).contains(&v), "half a millisecond: {v}");
        machine.run_for(GlobalTime::from_nanos(500_100)).unwrap();
        assert_eq!(peek(MASKED_IRQ), 1, "the interrupt landed");
    }
}
