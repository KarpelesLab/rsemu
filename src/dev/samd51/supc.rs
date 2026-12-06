//! The SAM D5x supply controller (`samd51.supc`; DS60001507N §19).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00`, `0x04`, `0x08` | `INTENCLR`, `INTENSET`, `INTFLAG`: `BOD33RDY` (0), `BOD33DET` (1), `B33SRDY` (2), `VREGRDY` (8), `VCORERDY` (10) |
//! | `0x0c` | `STATUS`: the same bits |
//! | `0x10` | `BOD33` |
//! | `0x18` | `VREG`, reset `0x02` (enabled, LDO) |
//! | `0x1c` | `VREF` |
//! | `0x20` | `BBPS` |
//! | `0x24` | `BKOUT`: `EN`, `CLR`, `SET`, `RTCTGL` per output |
//! | `0x28` | `BKIN` |
//!
//! The supply is ideal: it never browns out, the regulator and the core
//! voltage are always ready, and the BOD33 is ready once enabled — so
//! `STATUS` reads `VREGRDY | VCORERDY | B33SRDY`, plus `BOD33RDY` while
//! `BOD33.ENABLE` is set, and `BOD33DET` never. The ready interrupt flags
//! are set with them, the way the part sets them when a ready bit rises.
//! Switching `VREG.SEL` to the buck converter changes nothing measurable.
//!
//! `BKOUT`'s `CLROUT`/`SETOUT` bits act on the two backup outputs, whose
//! levels read back in the `SETOUT` field; the pins themselves are not wired.
//! `BKIN` reads low.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/supc.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge};

const CLASS_NAME: &str = "samd51.supc";
const STATE_VERSION: u32 = 1;

const BOD33RDY: u32 = 1 << 0;
const BOD33DET: u32 = 1 << 1;
const B33SRDY: u32 = 1 << 2;
const VREGRDY: u32 = 1 << 8;
const VCORERDY: u32 = 1 << 10;
const INT_MASK: u32 = 0x507;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ints: Ints,
    bod33: u32,
    vreg: u32,
    vref: u32,
    bbps: u32,
    bkout: u32,
}

impl State {
    const RESET: State = State {
        // The part comes out of reset with its supplies up, and the flags
        // that say so already raised.
        ints: Ints {
            en: 0,
            flag: B33SRDY | VREGRDY | VCORERDY,
        },
        bod33: 0,
        vreg: 0x02,
        vref: 0,
        bbps: 0,
        bkout: 0,
    };

    fn status(&self) -> u32 {
        let mut s = B33SRDY | VREGRDY | VCORERDY;
        if self.bod33 & 2 != 0 {
            s |= BOD33RDY;
        }
        s
    }
}

/// A SAM D5x SUPC.
#[derive(Debug)]
pub struct Supc {
    state: Mutex<State>,
}

impl Peripheral for Supc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG (§19.5.8).
        periph::exempt_ranges(offset, &[(0x08, 0x0c)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            0x00 | 0x04 => s.ints.en,
            0x08 => s.ints.flag,
            0x0c => s.status(),
            0x10 => s.bod33,
            0x18 => s.vreg,
            0x1c => s.vref,
            0x20 => s.bbps,
            0x24 => s.bkout,
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let v = value & mask;
        match offset {
            0x00 => s.ints.clear_enable(v),
            0x04 => s.ints.set_enable(v, INT_MASK),
            0x08 => s.ints.ack(v),
            0x10 => {
                let was = s.status();
                s.bod33 = merge(s.bod33, value, mask) & 0xffff_7ffe;
                let rose = s.status() & !was;
                s.ints.flag |= rose;
            }
            0x18 => s.vreg = merge(s.vreg, value, mask) & 0x0701_0086,
            0x1c => s.vref = merge(s.vref, value, mask) & 0x000f_00ce,
            0x20 => s.bbps = merge(s.bbps, value, mask) & 0x5,
            0x24 => {
                // ENOUT (1:0) and RTCTGLOUT (25:24) are storage; CLROUT
                // (9:8) and SETOUT (17:16) are strobes on the outputs'
                // levels, which are kept in the SETOUT field.
                let keep = merge(s.bkout, value, mask & 0x0300_0003) & 0x0300_0003;
                let mut out = s.bkout & 0x0003_0000;
                out &= !((v >> 8 & 3) << 16);
                out |= v & 0x0003_0000;
                s.bkout = keep | out;
            }
            _ => {}
        }
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["other", "boddet"]
    }

    fn irq(&self) -> u32 {
        let p = self.state.lock().ints.pending();
        u32::from(p & !BOD33DET != 0) | u32::from(p & BOD33DET != 0) << 1
    }

    fn steady(&self, offset: u32) -> bool {
        offset < 0x2c
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        s.ints.save(w)?;
        for v in [s.bod33, s.vreg, s.vref, s.bbps, s.bkout] {
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            ints: Ints::load(r, INT_MASK)?,
            bod33: r.read_u32()? & 0xffff_7ffe,
            vreg: r.read_u32()? & 0x0701_0086,
            vref: r.read_u32()? & 0x000f_00ce,
            bbps: r.read_u32()? & 0x5,
            bkout: r.read_u32()? & 0x0303_0003,
        };
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.supc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x supply controller: BOD33, the regulator and references, all ready, never browning out",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Supc>> {
    periph::build(props, |_, _| {
        Ok(Supc {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &["other", "boddet"]));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_supplies_are_ready_and_bod33_becomes_ready_when_enabled() {
        let s = build(&Props::new()).unwrap();
        assert_eq!(s.peek(0x0c), B33SRDY | VREGRDY | VCORERDY);
        s.poke(0x08, INT_MASK);
        s.poke(0x04, BOD33RDY);
        s.poke(0x10, 2);
        assert_eq!(s.peek(0x0c) & BOD33RDY, BOD33RDY);
        assert_eq!(s.irq(), 1);
        s.poke(0x08, BOD33RDY);
        assert_eq!(s.irq(), 0);
        assert_eq!(s.peek(0x18), 2);
    }

    #[test]
    fn bkout_sets_and_clears_the_outputs() {
        let s = build(&Props::new()).unwrap();
        s.poke(0x24, 3 << 16);
        assert_eq!(s.peek(0x24), 3 << 16);
        s.poke(0x24, 1 << 8);
        assert_eq!(s.peek(0x24), 2 << 16);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x10, 2);
        a.poke(0x1c, 0x4);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x1c), 4);
    }
}
