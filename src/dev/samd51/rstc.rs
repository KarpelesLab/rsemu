//! The SAM D5x reset controller (`samd51.rstc`; DS60001507N §16).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `RCAUSE`: `POR` (0), `BODCORE` (1), `BODVDD` (2), `NVM` (3), `EXT` (4), `WDT` (5), `SYST` (6), `BACKUP` (7) |
//! | `0x02` | `BKUPEXIT`: `RTC` (1), `BBPS` (2), `HIB` (7) |
//!
//! `RCAUSE` holds the source of the last reset, one bit, read-only. Each
//! source the board can raise is an input pin: `sysresetreq` (the core's
//! `AIRCR.SYSRESETREQ`, cause `SYST`), `wdt` (the watchdog's `reset`
//! output, cause `WDT`) and `ext` (the `RESETN` pad, cause `EXT`). A rising
//! edge files the cause and asks for a warm reset of the whole machine at
//! the next quantum boundary ([`MachineReset`]) — every peripheral back to
//! its reset state, the core back to its vector table, RAM kept — and the
//! firmware that comes back up reads the cause here.
//!
//! A power-on ([`ResetKind::is_power_on`]) reads `POR`; a warm reset nothing
//! here asked for — the host's reset button — reads `EXT`, the pad it
//! stands for. `BKUPEXIT` reads zero: backup and hibernate are never
//! entered (see `samd51.pm`).
//!
//! Sources: the DS section above; offsets from the SAMD51 DFP's
//! `component/rstc.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence was consulted.

use alloc::sync::Arc;

use crate::core::device::{DeviceClass, MachineReset, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.rstc";
const STATE_VERSION: u32 = 1;

/// `RCAUSE.POR`.
pub const POR: u32 = 1 << 0;
/// `RCAUSE.EXT`.
pub const EXT: u32 = 1 << 4;
/// `RCAUSE.WDT`.
pub const WDT: u32 = 1 << 5;
/// `RCAUSE.SYST`.
pub const SYST: u32 = 1 << 6;

/// The inputs, and the cause each files.
const INPUTS: [(&str, u32); 3] = [("sysresetreq", SYST), ("wdt", WDT), ("ext", EXT)];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    rcause: u32,
    /// The cause filed by an input, for the reset it asked for.
    pending: u32,
    /// The inputs' levels, for edge detection.
    inputs: [bool; 3],
}

/// A SAM D5x RSTC.
#[derive(Debug)]
pub struct Rstc {
    state: Mutex<State>,
    machine: Mutex<Option<Arc<MachineReset>>>,
}

impl Rstc {
    /// `RCAUSE`, for a test.
    #[must_use]
    pub fn rcause(&self) -> u32 {
        self.state.lock().rcause
    }
}

impl Peripheral for Rstc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        if offset == 0 { self.state.lock().rcause } else { 0 }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, _offset: u32, _value: u32, _mask: u32) {}

    fn irq_lines(&self) -> &'static [&'static str] {
        &[]
    }

    fn irq(&self) -> u32 {
        0
    }

    fn steady(&self, _offset: u32) -> bool {
        true
    }

    fn input(&self, port: &str) -> Option<u32> {
        INPUTS.iter().position(|(p, _)| *p == port).map(|i| i as u32)
    }

    fn set_input(&self, _ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let rose = {
            let mut s = self.state.lock();
            let i = line as usize;
            let rose = level.is_high() && !s.inputs[i];
            s.inputs[i] = level.is_high();
            if rose {
                s.pending = INPUTS[i].1;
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
        s.rcause = if kind.is_power_on() {
            POR
        } else if s.pending != 0 {
            s.pending
        } else {
            EXT
        };
        s.pending = 0;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.rcause)?;
        w.write_u32(s.pending)?;
        for i in s.inputs {
            w.write_bool(i)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let rcause = r.read_u32()? & 0xff;
        let pending = r.read_u32()? & 0xff;
        let inputs = [r.read_bool()?, r.read_bool()?, r.read_bool()?];
        *self.state.lock() = State {
            rcause,
            pending,
            inputs,
        };
        Ok(())
    }
}

/// The `samd51.rstc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x reset controller: RCAUSE, and the reset inputs that reset the machine",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Rstc>> {
    periph::build(props, |_, _| {
        Ok(Rstc {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    rcause: POR,
                    pending: 0,
                    inputs: [false; 3],
                },
            ),
            machine: Mutex::with_rank(LockRank::WIRE, None),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[])
        .port("sysresetreq", PortDir::In)
        .port("wdt", PortDir::In)
        .port("ext", PortDir::In)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    #[test]
    fn a_reset_reads_the_cause_that_asked_for_it() {
        let r = build(&Props::new()).unwrap();
        assert_eq!(r.peek_n(0, 1), POR);
        r.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek_n(0, 1), SYST);
        r.shared().run(|p, ctx| p.set_input(ctx, 0, Level::Low));
        r.shared().run(|p, ctx| p.set_input(ctx, 1, Level::High));
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek_n(0, 1), WDT);
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek_n(0, 1), EXT, "a reset nobody here asked for is the pad");
        r.reset(ResetKind::Cold);
        assert_eq!(r.peek_n(0, 1), POR);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.shared().run(|p, ctx| p.set_input(ctx, 2, Level::High));
        a.reset(ResetKind::Warm);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().rcause(), EXT);
    }
}
