//! The BCM2835 power manager's watchdog and reset-status registers.
//!
//! # What is documented, and what is behaviour
//!
//! Broadcom's *BCM2835 ARM Peripherals* does not describe the power manager
//! (bus `0x7E100000`) at all; it is the block every Raspberry Pi operating
//! system restarts the board through, and what is known about it publicly is
//! its behaviour. This is a model of that behaviour and nothing more, and the
//! numbers it uses are the ones a guest writes:
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x1c` | `PM_RSTC` | reset control: bits 5–4 (`WRCFG`) set to `0b10` arm a **full reset** when the watchdog expires; any other value disarms it |
//! | `0x20` | `PM_RSTS` | reset status: stored, and **kept across the watchdog's reset** — software leaves the partition to boot next in it before restarting |
//! | `0x24` | `PM_WDOG` | the watchdog's 20-bit count: a write loads and restarts it, a read returns what is left |
//!
//! Like the clock manager's (Peripherals §6.3), every write must carry the
//! password `0x5a` in bits 31–24 or it is ignored, and the password reads back
//! as zero. The rest of the 4 KiB block is storage with the same rule — the
//! power-domain switches the firmware owns, which nothing here acts on.
//!
//! # Time
//!
//! The watchdog counts in ticks of about 16 µs (2¹⁶ per second). The device
//! is **lazily advanced** on its own clock domain, **one tick per count**: a
//! machine file binds `clock = ` a 65 536 Hz oscillator (or whatever rate it
//! wants the count to run at). The expiry is the one instant the scheduler is
//! told about, so an armed watchdog lands exactly when due and a disarmed one
//! costs nothing.
//!
//! On expiry with `WRCFG` armed the device asks for a **warm reset of the
//! whole machine** (`MachineReset`, the request `watchdog.pin` with `scope =
//! "machine"` makes), clears `WRCFG` and counts the expiry. A warm reset
//! clears `PM_RSTC` and `PM_WDOG` and keeps `PM_RSTS`; only a cold start
//! clears that too.
//!
//! # Sources
//!
//! There is no Broadcom document for this block. The password convention is
//! the clock manager's (Peripherals §6.3, Tables 6-34 and 6-35); the register
//! offsets, the `WRCFG` full-reset code and the 16 µs count are the block's
//! observable behaviour as the Raspberry Pi community describes it. No
//! driver, firmware or emulator source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, MachineReset, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.pm";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x1000;

/// The password, bits 31–24 of every write.
pub const PASSWORD: u32 = 0x5a00_0000;

/// `PM_RSTC`.
pub const RSTC: u64 = 0x1c;
/// `PM_RSTS`.
pub const RSTS: u64 = 0x20;
/// `PM_WDOG`.
pub const WDOG: u64 = 0x24;

/// `PM_RSTC.WRCFG`: what the watchdog's expiry does.
pub const WRCFG_MASK: u32 = 0x30;
/// `WRCFG` = full reset.
pub const WRCFG_FULL_RESET: u32 = 0x20;
/// The watchdog count's width.
pub const WDOG_MASK: u32 = 0x000f_ffff;

const WORDS: usize = (REGISTER_WINDOW_LEN / 4) as usize;
const NEVER: u64 = u64::MAX;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// Every word, password stripped. `PM_WDOG`'s slot holds the loaded
    /// count; the live one is computed.
    words: Vec<u32>,
    /// The tick `PM_WDOG` was loaded at.
    loaded_at: u64,
    /// How many times the watchdog has fired.
    fired: u64,
}

impl State {
    fn new() -> State {
        State {
            words: vec![0; WORDS],
            loaded_at: 0,
            fired: 0,
        }
    }

    fn get(&self, offset: u64) -> u32 {
        self.words[(offset / 4) as usize]
    }

    fn armed(&self) -> bool {
        self.get(RSTC) & WRCFG_MASK == WRCFG_FULL_RESET
    }

    /// The expiry tick, or [`NEVER`].
    fn deadline(&self) -> u64 {
        if self.armed() {
            self.loaded_at.saturating_add(u64::from(self.get(WDOG)))
        } else {
            NEVER
        }
    }

    fn remaining(&self, now: u64) -> u32 {
        let load = u64::from(self.get(WDOG));
        if !self.armed() {
            return load as u32;
        }
        load.saturating_sub(now.saturating_sub(self.loaded_at)) as u32
    }
}

struct Shared {
    state: Mutex<State>,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
    machine: Mutex<Option<Arc<MachineReset>>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("tick", &self.tick.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn publish(&self, s: &State) {
        self.next_event.store(s.deadline(), Ordering::Relaxed);
    }

    fn sync(&self, attrs: MemAttrs) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            let kind = if attrs.debug {
                AccessKind::Debug
            } else {
                AccessKind::Guest
            };
            let _ = handle.sync(kind);
        }
    }

    fn advance_to(&self, target: u64) {
        let fire = {
            let mut s = self.state.lock();
            let now = self.tick.load(Ordering::Relaxed);
            let deadline = s.deadline();
            let fire = target > now && target >= deadline;
            if fire {
                // Expired: the reset happens, and the watchdog with it.
                let i = (RSTC / 4) as usize;
                s.words[i] &= !WRCFG_MASK;
                s.fired += 1;
            }
            if target > now {
                self.tick.store(target, Ordering::Relaxed);
            }
            self.publish(&s);
            fire
        };
        if fire {
            let machine = self.machine.lock().clone();
            if let Some(machine) = machine {
                machine.request();
            }
        }
    }
}

struct Port {
    shared: Arc<Shared>,
}

impl fmt::Debug for Port {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Port")
    }
}

impl MemOps for Port {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        self.shared.sync(attrs);
        let now = self.shared.tick.load(Ordering::Relaxed);
        let offset = offset & !3;
        let v = {
            let s = self.shared.state.lock();
            if offset == WDOG {
                s.remaining(now)
            } else {
                s.get(offset)
            }
        };
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Arming or feeding the watchdog moves the guest's future.
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        if v & 0xff00_0000 != PASSWORD {
            return Ok(());
        }
        self.shared.sync(attrs);
        let now = self.shared.tick.load(Ordering::Relaxed);
        let offset = offset & !3;
        let mut s = self.shared.state.lock();
        let v = v & 0x00ff_ffff;
        if offset == WDOG {
            s.words[(WDOG / 4) as usize] = v & WDOG_MASK;
            s.loaded_at = now;
        } else {
            s.words[(offset / 4) as usize] = v;
        }
        self.shared.publish(&s);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The power manager.
#[derive(Debug)]
pub struct Pm {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Pm {
    /// Build the block. It takes no properties: the count rate is its clock
    /// domain.
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<Pm> {
        props.reader().finish()?;
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::new()),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: Mutex::with_rank(LockRank::LEAF, None),
            machine: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::new(Port {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Ok(Pm { shared, region })
    }

    /// How many times the watchdog has expired.
    #[must_use]
    pub fn fired(&self) -> u64 {
        self.shared.state.lock().fired
    }

    /// `PM_RSTS` as stored: what a restarting guest left for the next boot.
    #[must_use]
    pub fn rsts(&self) -> u32 {
        self.shared.state.lock().get(RSTS)
    }
}

/// The `bcm2835.pm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 power manager: the watchdog that resets the board, and the reset status it leaves",
    properties: &[],
    construct: |props| Ok(Box::new(Pm::new(props)?)),
};

impl Device for Pm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.shared.machine.lock() = Some(ctx.machine_reset()?);
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        let mut s = self.shared.state.lock();
        let (rsts, fired) = (s.get(RSTS), s.fired);
        *s = State::new();
        s.fired = fired;
        if kind != ResetKind::Cold {
            // The reset status is how a reboot says where to boot next.
            s.words[(RSTS / 4) as usize] = rsts;
        }
        self.shared.publish(&s);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        let used: Vec<(usize, u32)> = s
            .words
            .iter()
            .enumerate()
            .filter(|(_, v)| **v != 0)
            .map(|(i, v)| (i, *v))
            .collect();
        w.write_u32(used.len() as u32)?;
        for (i, v) in used {
            w.write_u16(i as u16)?;
            w.write_u32(v)?;
        }
        w.write_u64(s.loaded_at)?;
        w.write_u64(s.fired)?;
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new();
        let n = r.read_u32()?;
        for _ in 0..n {
            let i = r.read_u16()? as usize;
            let v = r.read_u32()?;
            let slot = s.words.get_mut(i).ok_or_else(|| Error::Config {
                at: String::from(CLASS_NAME),
                message: alloc::format!("a snapshot names register word {i}, past the block"),
            })?;
            *slot = v;
        }
        s.loaded_at = r.read_u64()?;
        s.fired = r.read_u64()?;
        let tick = r.read_u64()?;
        let mut slot = self.shared.state.lock();
        *slot = s;
        self.shared.tick.store(tick, Ordering::Relaxed);
        self.shared.publish(&slot);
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

impl Instance for Pm {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pm::new(props)?)))
}

/// What the validator should know about `bcm2835.pm`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    crate::machine::validate::ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(p: &Pm, off: u64, v: u32) {
        let port = Port {
            shared: Arc::clone(&p.shared),
        };
        port.write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(p: &Pm, off: u64) -> u32 {
        let port = Port {
            shared: Arc::clone(&p.shared),
        };
        let mut b = [0u8; 4];
        port.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn the_watchdog_counts_down_and_fires_once_armed() {
        let p = Pm::new(&Props::new()).unwrap();
        w(&p, WDOG, PASSWORD | 1000);
        assert_eq!(p.next_event_tick(), None, "loaded but not armed");
        w(&p, RSTC, PASSWORD | WRCFG_FULL_RESET);
        assert_eq!(p.next_event_tick(), Some(1000));
        p.shared.advance_to(400);
        assert_eq!(r(&p, WDOG), 600);
        p.shared.advance_to(999);
        assert_eq!(p.fired(), 0);
        p.shared.advance_to(1000);
        assert_eq!(p.fired(), 1);
        assert_eq!(r(&p, RSTC) & WRCFG_MASK, 0, "disarmed by firing");
        assert_eq!(p.next_event_tick(), None);
    }

    #[test]
    fn feeding_restarts_the_count_and_a_wrong_password_is_ignored() {
        let p = Pm::new(&Props::new()).unwrap();
        w(&p, WDOG, PASSWORD | 100);
        w(&p, RSTC, PASSWORD | WRCFG_FULL_RESET);
        p.shared.advance_to(90);
        w(&p, WDOG, PASSWORD | 100);
        assert_eq!(p.next_event_tick(), Some(190));
        w(&p, WDOG, 100); // no password
        assert_eq!(p.next_event_tick(), Some(190));
        w(&p, RSTC, PASSWORD);
        assert_eq!(p.next_event_tick(), None, "WRCFG cleared disarms");
    }

    #[test]
    fn rsts_survives_a_warm_reset_and_not_a_cold_one() {
        let p = Pm::new(&Props::new()).unwrap();
        w(&p, RSTS, PASSWORD | 0x555);
        w(&p, WDOG, PASSWORD | 7);
        p.reset(ResetKind::Warm);
        assert_eq!(p.rsts(), 0x555);
        assert_eq!(r(&p, WDOG), 0);
        p.reset(ResetKind::Cold);
        assert_eq!(p.rsts(), 0);
    }

    #[test]
    fn a_debug_read_has_no_effect_and_a_debug_write_is_refused() {
        let p = Pm::new(&Props::new()).unwrap();
        let port = Port {
            shared: Arc::clone(&p.shared),
        };
        let attrs = MemAttrs {
            debug: true,
            ..MemAttrs::DEFAULT
        };
        let mut b = [0u8; 4];
        port.read(WDOG, &mut b, attrs).unwrap();
        assert!(
            port.write(WDOG, &(PASSWORD | 5).to_le_bytes(), attrs)
                .is_err()
        );
    }

    #[test]
    fn state_round_trips() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
        let save = |d: &Pm| {
            let mut shape = MachineShape::new();
            shape.add_device("pm", CLASS_NAME).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut ch = wr.chunk("pm", CLASS_NAME, STATE_VERSION).unwrap();
                d.save(&mut ch).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let p = Pm::new(&Props::new()).unwrap();
        p.shared.advance_to(50);
        w(&p, WDOG, PASSWORD | 500);
        w(&p, RSTC, PASSWORD | WRCFG_FULL_RESET);
        w(&p, RSTS, PASSWORD | 0x15);
        let bytes = save(&p);
        let other = Pm::new(&Props::new()).unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("pm", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(save(&other), bytes);
        assert_eq!(other.next_event_tick(), Some(550));
    }

    /// The whole path: a described board, a guest arming the watchdog
    /// through the bus, and the scheduler resetting the machine when it
    /// expires.
    #[test]
    fn an_expiry_resets_the_whole_machine() {
        use crate::core::clock::GlobalTime;
        let mut options = crate::machine::BuildOptions::new();
        options.classes.insert(schema());
        bind(&mut options.bindings).unwrap();
        let mut registry = crate::core::Registry::new();
        register(&mut registry).unwrap();
        let text = concat!(
            "machine \"m\" {\n",
            "  osc wd = 65536 Hz\n",
            "  space mem { width = 32 }\n",
            "  object pm \"bcm2835.pm\" { clock = wd }\n",
            "  map mem 0x20100000 size 4K = pm\n",
            "}\n"
        );
        let mut machine =
            crate::machine::build("t.machine", text, &registry, &options).expect("builds");
        let space = Arc::clone(machine.space("mem").unwrap());
        let poke = |off: u64, v: u32| {
            space
                .write(
                    0x2010_0000 + off,
                    Width::U32,
                    u64::from(v),
                    MemAttrs::DEFAULT,
                )
                .unwrap();
        };
        poke(RSTS, PASSWORD | 0x3f);
        // About 10 ms.
        poke(WDOG, PASSWORD | 655);
        poke(RSTC, PASSWORD | WRCFG_FULL_RESET);
        machine.run_for(GlobalTime::from_nanos(5_000_000)).unwrap();
        assert_eq!(machine.requested_resets(), 0);
        machine.run_for(GlobalTime::from_nanos(10_000_000)).unwrap();
        assert_eq!(machine.requested_resets(), 1);
        assert_eq!(
            machine.last_requested_reset(),
            Some(ResetKind::Warm),
            "a warm reset of the board"
        );
        let rsts = space
            .read(0x2010_0000 + RSTS, Width::U32, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(rsts, 0x3f, "the boot partition survives");
    }
}
