//! The nRF52 CLOCK and POWER blocks (`nrf.power`; nRF52832 PS v1.4 §17–18,
//! nRF52840 PS v1.7 §5.3–5.4).
//!
//! One class, because they are one block: both answer at `0x40000000`
//! (instance 0), their registers interleave in that page, `INTENSET` at
//! `0x304` holds both blocks' bits and they share the `POWER_CLOCK` interrupt.
//!
//! | | CLOCK | POWER |
//! | --- | --- | --- |
//! | tasks | `HFCLKSTART` 0x000, `HFCLKSTOP` 0x004, `LFCLKSTART` 0x008, `LFCLKSTOP` 0x00c, `CAL` 0x010, `CTSTART` 0x014, `CTSTOP` 0x018 | `CONSTLAT` 0x078, `LOWPWR` 0x07c |
//! | events | `HFCLKSTARTED` 0x100, `LFCLKSTARTED` 0x104, `DONE` 0x10c, `CTTO` 0x110, `CTSTARTED` 0x128, `CTSTOPPED` 0x12c | `POFWARN` 0x108, `SLEEPENTER` 0x114, `SLEEPEXIT` 0x118, `USB*` 0x11c–0x124 |
//! | status | `HFCLKRUN`/`HFCLKSTAT` 0x408/0x40c, `LFCLKRUN`/`LFCLKSTAT`/`LFCLKSRCCOPY` 0x414–0x41c | `RESETREAS` 0x400 |
//!
//! # What is modelled
//!
//! * **The clocks start at once.** `HFCLKSTART` sets `HFCLKSTAT` to the
//!   crystal, running, and generates `HFCLKSTARTED` inside the write;
//!   `LFCLKSTART` copies `LFCLKSRC` into `LFCLKSRCCOPY` and `LFCLKSTAT` and
//!   generates `LFCLKSTARTED`. The oscillators' start-up times (hundreds of
//!   microseconds for the HFXO, a quarter of a second for the LFXO) are not
//!   waited for: no rate in the machine depends on which source was picked,
//!   and every driver waits for the event, which then simply comes first time.
//!   `CAL` generates `DONE`; `CTSTART` generates `CTSTARTED` and `CTTO` at
//!   once, `CTSTOP` `CTSTOPPED`.
//! * **`RESETREAS`** latches what reset the chip, write one to clear: `DOG`
//!   from the `dog` input (wire the watchdog's `reset` to it) and `SREQ` from
//!   `sreq` (wire the core's `sysresetreq`). Either input's rising edge also
//!   requests a reset of the machine — the nRF52 has no reset controller
//!   besides this — and a warm reset keeps `RESETREAS`, `GPREGRET` and
//!   `GPREGRET2`, which is what makes them the bootloader's mailbox.
//! * Everything else at `0x400` and above — `LFCLKSRC`, `CTIV`, `TRACECONFIG`,
//!   `HFXODEBOUNCE`, `LFRCMODE`, `POFCON`, `DCDCEN`, `DCDCEN0`, `RAM[n].POWER`
//!   with its set/clear aliases, `RAMON`/`RAMONB` — is storage with the
//!   MDK's reset values.
//!
//! Not modelled: `SYSTEMOFF` is accepted and stops nothing (a core in System
//! OFF waits for a wake-up source the board would have to model), the power
//! failure comparator never warns, and `SLEEPENTER`/`SLEEPEXIT` are never
//! generated. The 52840's USB supply events and registers read as no supply.
//!
//! Sources: the PS sections above; offsets, fields and reset values from
//! `nrf52.svd` and `nrf52840.svd` (nrfx v4.7.1, BSD-3-Clause, © Nordic
//! Semiconductor ASA). No emulator source of any licence was consulted.

use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, MachineReset, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "nrf.power";
const STATE_VERSION: u32 = 1;

const HFCLKSTART: u32 = 0x000;
const HFCLKSTOP: u32 = 0x004;
const LFCLKSTART: u32 = 0x008;
const LFCLKSTOP: u32 = 0x00c;
const CAL: u32 = 0x010;
const CTSTART: u32 = 0x014;
const CTSTOP: u32 = 0x018;

const HFCLKSTARTED: u32 = 0x100;
const LFCLKSTARTED: u32 = 0x104;
const DONE: u32 = 0x10c;
const CTTO: u32 = 0x110;
const CTSTARTED: u32 = 0x128;
const CTSTOPPED: u32 = 0x12c;

const RESETREAS: u32 = 0x400;
const HFCLKRUN: u32 = 0x408;
const HFCLKSTAT: u32 = 0x40c;
const LFCLKRUN: u32 = 0x414;
const LFCLKSTAT: u32 = 0x418;
const LFCLKSRCCOPY: u32 = 0x41c;
const SYSTEMOFF: u32 = 0x500;
const GPREGRET: u32 = 0x51c;
const GPREGRET2: u32 = 0x520;
const LFCLKSRC: u32 = 0x518;
const RAM: u32 = 0x900;

/// `RESETREAS.DOG`.
pub const RESET_DOG: u32 = 1 << 1;
/// `RESETREAS.SREQ`.
pub const RESET_SREQ: u32 = 1 << 2;

/// Storage from `0x400` to the end of the page, one word per register.
const WORDS: usize = 0x300;

/// The inputs: the watchdog's reset and the core's `SYSRESETREQ`.
const INPUTS: [&str; 2] = ["dog", "sreq"];

fn reset_words() -> Vec<u32> {
    let mut w = vec![0u32; WORDS];
    let mut set = |offset: u32, value: u32| w[((offset - 0x400) / 4) as usize] = value;
    set(0x528, 0x10); // HFXODEBOUNCE
    set(0x524, 0x3); // RAMON (52832)
    set(0x554, 0x3); // RAMONB (52832)
    for n in 0..9 {
        set(RAM + 0x10 * n, 0xffff); // RAM[n].POWER
    }
    w
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    words: Vec<u32>,
    /// The inputs' levels, for edge detection.
    inputs: [bool; 2],
}

impl State {
    fn reset() -> State {
        State {
            words: reset_words(),
            inputs: [false; 2],
        }
    }

    fn get(&self, offset: u32) -> u32 {
        self.words[((offset - 0x400) / 4) as usize]
    }

    fn set(&mut self, offset: u32, value: u32) {
        self.words[((offset - 0x400) / 4) as usize] = value;
    }
}

/// The nRF52's CLOCK and POWER.
#[derive(Debug)]
pub struct Power {
    state: Mutex<State>,
    machine: Mutex<Option<Arc<MachineReset>>>,
}

impl Power {
    fn new() -> Power {
        Power {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            machine: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    /// `RESETREAS`, for a test.
    #[must_use]
    pub fn resetreas(&self) -> u32 {
        self.state.lock().get(RESETREAS)
    }
}

impl Peripheral for Power {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        match offset {
            HFCLKSTART => {
                s.set(HFCLKRUN, 1);
                s.set(HFCLKSTAT, 1 << 16 | 1);
                ctx.fire(HFCLKSTARTED);
            }
            HFCLKSTOP => {
                // Back to the internal oscillator, which runs whenever
                // something asks for HFCLK — and the core always does.
                s.set(HFCLKRUN, 0);
                s.set(HFCLKSTAT, 1 << 16);
            }
            LFCLKSTART => {
                let src = s.get(LFCLKSRC) & 3;
                s.set(LFCLKRUN, 1);
                s.set(LFCLKSRCCOPY, src);
                s.set(LFCLKSTAT, 1 << 16 | src);
                ctx.fire(LFCLKSTARTED);
            }
            LFCLKSTOP => {
                s.set(LFCLKRUN, 0);
                let src = s.get(LFCLKSTAT) & 3;
                s.set(LFCLKSTAT, src);
            }
            CAL => ctx.fire(DONE),
            CTSTART => {
                ctx.fire(CTSTARTED);
                ctx.fire(CTTO);
            }
            CTSTOP => ctx.fire(CTSTOPPED),
            _ => {}
        }
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        if offset < 0x400 {
            return 0;
        }
        let s = self.state.lock();
        match offset {
            SYSTEMOFF => 0,
            o if (RAM..RAM + 0x90).contains(&o) => s.get(RAM + (o - RAM) / 0x10 * 0x10),
            o => s.get(o),
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        if offset < 0x400 {
            return;
        }
        let mut s = self.state.lock();
        match offset {
            RESETREAS => {
                let v = s.get(RESETREAS) & !value;
                s.set(RESETREAS, v);
            }
            HFCLKRUN | HFCLKSTAT | LFCLKRUN | LFCLKSTAT | LFCLKSRCCOPY | SYSTEMOFF => {}
            GPREGRET | GPREGRET2 => s.set(offset, value & 0xff),
            o if (RAM..RAM + 0x90).contains(&o) => {
                let base = RAM + (o - RAM) / 0x10 * 0x10;
                let v = s.get(base);
                let v = match (o - RAM) % 0x10 {
                    0 => value,
                    4 => v | value,
                    8 => v & !value,
                    _ => v,
                };
                s.set(base, v);
            }
            o => s.set(o, value),
        }
    }

    fn input(&self, port: &str) -> Option<u32> {
        INPUTS.iter().position(|p| *p == port).map(|i| i as u32)
    }

    fn set_input(&self, _ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let rose = {
            let mut s = self.state.lock();
            let i = line as usize;
            let rose = level.is_high() && !s.inputs[i];
            s.inputs[i] = level.is_high();
            if rose {
                let bit = if i == 0 { RESET_DOG } else { RESET_SREQ };
                let v = s.get(RESETREAS) | bit;
                s.set(RESETREAS, v);
            }
            rose
        };
        if rose {
            let machine = self.machine.lock().clone();
            if let Some(machine) = machine {
                machine.request();
            }
        }
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.machine.lock() = Some(ctx.machine_reset()?);
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        let mut s = self.state.lock();
        let kept = [s.get(RESETREAS), s.get(GPREGRET), s.get(GPREGRET2)];
        let inputs = s.inputs;
        *s = State::reset();
        s.inputs = inputs;
        if !kind.is_power_on() {
            s.set(RESETREAS, kept[0]);
            s.set(GPREGRET, kept[1]);
            s.set(GPREGRET2, kept[2]);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        for word in &s.words {
            w.write_u32(*word)?;
        }
        w.write_bool(s.inputs[0])?;
        w.write_bool(s.inputs[1])
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        for word in &mut s.words {
            *word = r.read_u32()?;
        }
        s.inputs = [r.read_bool()?, r.read_bool()?];
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `nrf.power` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 CLOCK and POWER: oscillator start tasks, RESETREAS and the retained registers, the reset inputs",
    properties: &[COMMON_PROPERTIES[0], COMMON_PROPERTIES[1]],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Power>> {
    periph::build(props, |_, _| Ok(Power::new()))
}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If the name is taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(build(props)?)))
}

/// What the validator should know about `nrf.power`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        periph::schema(CLASS_NAME)
            .port(INPUTS[0], PortDir::In)
            .port(INPUTS[1], PortDir::In),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn power() -> Block<Power> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn the_clocks_start_inside_the_task() {
        let p = power();
        p.poke(0x304, 1 | 2);
        p.poke(LFCLKSRC, 1);
        p.poke(LFCLKSTART, 1);
        assert_eq!(p.peek(LFCLKSTARTED), 1);
        assert_eq!(p.peek(LFCLKSTAT), 1 << 16 | 1);
        assert_eq!(p.peek(LFCLKSRCCOPY), 1);
        assert!(p.shared().common().irq());
        p.poke(HFCLKSTART, 1);
        assert_eq!(p.peek(HFCLKSTARTED), 1);
        assert_eq!(p.peek(HFCLKSTAT), 0x1_0001);
    }

    #[test]
    fn a_warm_reset_keeps_the_reason_and_the_retained_registers() {
        let p = power();
        p.poke(GPREGRET, 0x1b1);
        assert_eq!(p.peek(GPREGRET), 0xb1);
        p.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(p.peek(RESETREAS), RESET_DOG);
        p.reset(ResetKind::Warm);
        assert_eq!(p.peek(RESETREAS), RESET_DOG);
        assert_eq!(p.peek(GPREGRET), 0xb1);
        p.poke(RESETREAS, RESET_DOG);
        assert_eq!(p.peek(RESETREAS), 0);
        p.poke(RAM + 0x24, 0xffff);
        assert_eq!(p.peek(RAM + 0x20), 0xffff);
        p.reset(ResetKind::Cold);
        assert_eq!(p.peek(GPREGRET), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = power();
        a.poke(LFCLKSRC, 2);
        a.poke(LFCLKSTART, 1);
        a.poke(GPREGRET2, 7);
        let b = power();
        periph::round_trip(&a, &b);
    }
}
