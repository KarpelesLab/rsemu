//! The SAM D5x power manager (`samd51.pm`; DS60001507N §18).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `IORET` (2) |
//! | `0x01` | `SLEEPCFG`: `SLEEPMODE` (2:0), reset 2 (IDLE) |
//! | `0x04`, `0x05`, `0x06` | `INTENCLR`, `INTENSET`, `INTFLAG`: `SLEEPRDY` (0) |
//! | `0x08`, `0x09`, `0x0a` | `STDBYCFG`, `HIBCFG`, `BKUPCFG` |
//! | `0x12` | `PWSAKDLY` |
//!
//! "A write to SLEEPCFG.SLEEPMODE … is effective when INTFLAG.SLEEPRDY is
//! set" (§18.6.3.3): the write takes effect at once here, and the flag is
//! set with it. The sleep modes themselves are the core's business: `WFI`
//! waits for an interrupt whatever `SLEEPMODE` says, so standby, hibernate,
//! backup and off are idle here, with every clock still running and every
//! register kept. That is the deviation, and the reason firmware that sleeps
//! to save power still runs.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/pm.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral};

const CLASS_NAME: &str = "samd51.pm";
const STATE_VERSION: u32 = 1;

const SLEEPRDY: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    sleepcfg: u32,
    ints: Ints,
    stdbycfg: u32,
    hibcfg: u32,
    bkupcfg: u32,
    pwsakdly: u32,
}

impl State {
    const RESET: State = State {
        ctrla: 0,
        sleepcfg: 2,
        ints: Ints { en: 0, flag: 0 },
        stdbycfg: 0,
        hibcfg: 0,
        bkupcfg: 0,
        pwsakdly: 0,
    };
}

/// A SAM D5x PM.
#[derive(Debug)]
pub struct Pm {
    state: Mutex<State>,
}

/// Each register's byte in its word: (word, shift, writable bits).
fn lane(offset: u32, byte: u32) -> Option<(usize, u32)> {
    match (offset, byte) {
        (0x00, 0) => Some((0, 0x04)),
        (0x00, 1) => Some((1, 0x07)),
        (0x04, 0) => Some((2, 1)),
        (0x04, 1) => Some((3, 1)),
        (0x04, 2) => Some((4, 1)),
        (0x08, 0) => Some((5, 0x33)),
        (0x08, 1) => Some((6, 0x0f)),
        (0x08, 2) => Some((7, 0x03)),
        (0x10, 2) => Some((8, 0xff)),
        _ => None,
    }
}

impl Pm {
    fn get(s: &State, reg: usize) -> u32 {
        match reg {
            0 => s.ctrla,
            1 => s.sleepcfg,
            2 | 3 => s.ints.en,
            4 => s.ints.flag,
            5 => s.stdbycfg,
            6 => s.hibcfg,
            7 => s.bkupcfg,
            _ => s.pwsakdly,
        }
    }
}

impl Peripheral for Pm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG (§18.5.7).
        periph::exempt_ranges(offset, &[(0x06, 0x07)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        (0..4)
            .filter_map(|b| lane(offset, b).map(|(reg, _)| Pm::get(&s, reg) << (8 * b)))
            .fold(0, |a, v| a | v)
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        for b in 0..4 {
            if mask >> (8 * b) & 0xff == 0 {
                continue;
            }
            let Some((reg, bits)) = lane(offset, b) else {
                continue;
            };
            let v = value >> (8 * b) & bits;
            match reg {
                0 => s.ctrla = v,
                1 => {
                    s.sleepcfg = v;
                    s.ints.flag |= SLEEPRDY;
                }
                2 => s.ints.clear_enable(v),
                3 => s.ints.set_enable(v, SLEEPRDY),
                4 => s.ints.ack(v),
                5 => s.stdbycfg = v,
                6 => s.hibcfg = v,
                7 => s.bkupcfg = v,
                _ => s.pwsakdly = v,
            }
        }
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn steady(&self, offset: u32) -> bool {
        offset < 0x14
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for reg in 0..9 {
            if reg != 3 {
                w.write_u32(Pm::get(&s, reg))?;
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            ctrla: r.read_u32()? & 0x04,
            sleepcfg: r.read_u32()? & 0x07,
            ints: Ints {
                en: r.read_u32()? & 1,
                flag: r.read_u32()? & 1,
            },
            stdbycfg: r.read_u32()? & 0x33,
            hibcfg: r.read_u32()? & 0x0f,
            bkupcfg: r.read_u32()? & 0x03,
            pwsakdly: r.read_u32()? & 0xff,
        };
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.pm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x power manager: sleep-mode configuration and SLEEPRDY (every sleep mode idles)",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Pm>> {
    periph::build(props, |_, _| {
        Ok(Pm {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &[periph::IRQ_PIN]));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sleepcfg_write_is_ready_at_once() {
        let pm = build(&Props::new()).unwrap();
        assert_eq!(pm.peek_n(0x01, 1), 2);
        pm.poke_n(0x05, 1, SLEEPRDY);
        pm.poke_n(0x01, 1, 4);
        assert_eq!(pm.peek_n(0x01, 1), 4);
        assert_eq!(pm.peek_n(0x06, 1), SLEEPRDY);
        assert_eq!(pm.irq(), 1);
        pm.poke_n(0x06, 1, SLEEPRDY);
        assert_eq!(pm.irq(), 0);
        // A byte to INTENCLR leaves its neighbours alone.
        assert_eq!(pm.peek_n(0x05, 1), 1);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke_n(0x01, 1, 5);
        a.poke_n(0x12, 1, 0x83);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x12, 1), 0x83);
    }
}
