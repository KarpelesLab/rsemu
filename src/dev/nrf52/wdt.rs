//! The nRF52 watchdog (`nrf.wdt`; nRF52832 PS v1.4 §26, nRF52840 PS v1.7
//! §6.36).
//!
//! A down-counter of the 32.768 kHz LFCLK, loaded with `CRV` when started and
//! on every reload: the timeout is `(CRV + 1) / 32768` seconds. A reload needs
//! *every* request register enabled in `RREN` to have been written with the
//! magic `0x6E524635`; `REQSTATUS` shows the ones still owed. Once started the
//! watchdog cannot be stopped, and `CRV`, `RREN` and `CONFIG` no longer take
//! writes.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x000` | `TASKS_START` |
//! | `0x100` | `EVENTS_TIMEOUT` |
//! | `0x400`, `0x404` | `RUNSTATUS`, `REQSTATUS` (reset 1) |
//! | `0x504`, `0x508`, `0x50c` | `CRV` (reset `0xffffffff`), `RREN` (reset 1), `CONFIG` (reset 1) |
//! | `0x600 + 4n` | `RR[n]` |
//!
//! At the timeout the block generates `TIMEOUT` and, two LFCLK cycles later,
//! resets the chip: the `reset` output rises, and on an nRF52 board it goes
//! to `nrf.power`'s `dog` input, which records `RESETREAS.DOG` and resets the
//! machine — the watchdog with it, which drops the line.
//!
//! `CONFIG.SLEEP` and `CONFIG.HALT` are storage: the counter runs through
//! sleep and through a debugger's halt.
//!
//! # Time base
//!
//! One tick of the object's domain is one LFCLK cycle (`clock = lfclk`);
//! lazily advanced, the timeout and the reset after it are its events.
//!
//! Sources: the PS sections above; offsets and reset values from
//! `nrf52840.svd` (nrfx v4.7.1, BSD-3-Clause, © Nordic Semiconductor ASA). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "nrf.wdt";
const STATE_VERSION: u32 = 1;

const START: u32 = 0x000;
const TIMEOUT: u32 = 0x100;
const RUNSTATUS: u32 = 0x400;
const REQSTATUS: u32 = 0x404;
const CRV: u32 = 0x504;
const RREN: u32 = 0x508;
const CONFIG: u32 = 0x50c;
const RR: u32 = 0x600;

/// What a reload request register must be written with.
pub const RELOAD: u32 = 0x6e52_4635;
/// LFCLK cycles from `TIMEOUT` to the reset.
const RESET_DELAY: u64 = 2;

const OUTPUTS: [&str; 1] = ["reset"];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    running: bool,
    crv: u32,
    rren: u32,
    config: u32,
    reqstatus: u32,
    /// The tick the counter reaches zero on, while running.
    deadline: u64,
    /// The tick the reset is due on, once timed out.
    reset_at: Option<u64>,
    resetting: bool,
    tick: u64,
}

impl State {
    const RESET: State = State {
        running: false,
        crv: 0xffff_ffff,
        rren: 1,
        config: 1,
        reqstatus: 1,
        deadline: 0,
        reset_at: None,
        resetting: false,
        tick: 0,
    };

    fn reload(&mut self) {
        self.deadline = self.tick + u64::from(self.crv) + 1;
        self.reqstatus = self.rren;
    }
}

/// An nRF52 watchdog.
#[derive(Debug)]
pub struct Wdt {
    state: Mutex<State>,
}

impl Peripheral for Wdt {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, _ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        if offset == START && !s.running {
            s.running = true;
            s.reload();
        }
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            RUNSTATUS => u32::from(s.running),
            REQSTATUS => s.reqstatus,
            CRV => s.crv,
            RREN => s.rren,
            CONFIG => s.config,
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        let mut s = self.state.lock();
        match offset {
            CRV if !s.running => s.crv = value.max(0xf),
            RREN if !s.running => {
                s.rren = value & 0xff;
                s.reqstatus = s.rren;
            }
            CONFIG if !s.running => s.config = value & 0b1001,
            RR..0x620 if value == RELOAD && s.running => {
                s.reqstatus &= !(1 << ((offset - RR) / 4));
                if s.reqstatus == 0 {
                    s.reload();
                }
            }
            _ => {}
        }
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let resetting = self.state.lock().resetting;
        ctx.drive(0, Level::from_bool(resetting));
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let tick = s.tick;
        *s = State::RESET;
        s.tick = tick;
        // `Block::reset` then announces, which drops the `reset` line.
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_bool(s.running)?;
        w.write_u32(s.crv)?;
        w.write_u32(s.rren)?;
        w.write_u32(s.config)?;
        w.write_u32(s.reqstatus)?;
        w.write_u64(s.deadline)?;
        w.write_u64(s.reset_at.unwrap_or(u64::MAX))?;
        w.write_bool(s.resetting)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        s.running = r.read_bool()?;
        s.crv = r.read_u32()?;
        s.rren = r.read_u32()? & 0xff;
        s.config = r.read_u32()? & 0b1001;
        s.reqstatus = r.read_u32()? & 0xff;
        s.deadline = r.read_u64()?;
        s.reset_at = Some(r.read_u64()?).filter(|t| *t != u64::MAX);
        s.resetting = r.read_bool()?;
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        match s.reset_at {
            Some(at) if !s.resetting => Some(at),
            Some(_) => None,
            None if s.running => Some(s.deadline),
            None => None,
        }
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if let Some(at) = s.reset_at {
            if !s.resetting && to >= at {
                s.tick = at;
                s.resetting = true;
                ctx.drive(0, Level::High);
                return;
            }
        } else if s.running && to >= s.deadline {
            s.tick = s.deadline;
            s.reset_at = Some(s.deadline + RESET_DELAY);
            ctx.fire(TIMEOUT);
            return;
        }
        s.tick = to;
    }
}

/// The `nrf.wdt` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 WDT: an LFCLK down-counter with eight reload request registers, TIMEOUT and the chip reset",
    properties: &[COMMON_PROPERTIES[0], COMMON_PROPERTIES[1]],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Wdt>> {
    periph::build(props, |_, _| {
        Ok(Wdt {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME).port(OUTPUTS[0], PortDir::Out));

#[cfg(test)]
mod tests {
    use alloc::sync::Arc;

    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn wdt() -> Block<Wdt> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn reloads_need_every_enabled_request() {
        let w = wdt();
        w.poke(CRV, 99);
        w.poke(RREN, 0b101);
        w.poke(START, 1);
        w.poke(CRV, 5);
        assert_eq!(w.peek(CRV), 99, "locked once running");
        run_for(&w, 90);
        w.poke(RR, RELOAD);
        assert_eq!(w.peek(REQSTATUS), 0b100);
        w.poke(RR + 8, 0x1234);
        assert_eq!(w.peek(REQSTATUS), 0b100, "only the magic reloads");
        w.poke(RR + 8, RELOAD);
        assert_eq!(w.peek(REQSTATUS), 0b101, "reloaded, and owed again");
        assert_eq!(w.next_event_tick(), Some(90 + 100));
        run_for(&w, 100);
        assert_eq!(w.peek(TIMEOUT), 1);
        assert_eq!(w.next_event_tick(), Some(192));
        run_for(&w, 2);
        assert!(w.peripheral().state.lock().resetting);
    }

    #[test]
    fn the_reset_line_rises_at_the_timeout_and_falls_with_the_reset() {
        use crate::core::device::ResetKind;
        use crate::core::wire::{Wire, WireIdAllocator, WireSource};

        let w = wdt();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let wire = Wire::builder().source(id).build_shared();
        w.connect("reset", WireSource::new(Arc::clone(&wire), id)).unwrap();
        w.poke(CRV, 15);
        w.poke(START, 1);
        run_for(&w, 16 + RESET_DELAY);
        assert!(wire.resolve_net().is_high());
        w.reset(ResetKind::Warm);
        assert!(!wire.resolve_net().is_high());
        assert_eq!(w.peek(RUNSTATUS), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = wdt();
        a.poke(CRV, 1000);
        a.poke(START, 1);
        run_for(&a, 10);
        let b = wdt();
        periph::round_trip(&a, &b);
        assert_eq!(b.next_event_tick(), Some(1001));
    }
}
