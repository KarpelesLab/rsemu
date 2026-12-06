//! The SAM D5x RAM error-correction monitor (`samd51.ramecc`; DS60001507N
//! §17).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00`, `0x01`, `0x02` | `INTENCLR`, `INTENSET`, `INTFLAG`: `SINGLEE` (0), `DUALE` (1) |
//! | `0x03` | `STATUS`: `ECCDIS` |
//! | `0x04` | `ERRADDR` |
//! | `0x0f` | `DBGCTRL`: `ECCDIS`, `ECCELOG` |
//!
//! Emulated RAM does not flip bits, so no error is ever corrected or
//! detected: the flags and `ERRADDR` stay zero. `STATUS.ECCDIS` reads the
//! factory user row's "RAM ECCDIS" fuse as the default user row sets it
//! (Table 9-2: ECC disabled), and `DBGCTRL` is storage.
//!
//! Sources: the DS section above; offsets from the SAMD51 DFP's
//! `component/ramecc.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral};

const CLASS_NAME: &str = "samd51.ramecc";
const STATE_VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    inten: u32,
    dbgctrl: u32,
}

/// A SAM D5x RAMECC.
#[derive(Debug)]
pub struct Ramecc {
    state: Mutex<State>,
}

impl Peripheral for Ramecc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG and STATUS (§17.5.8).
        periph::exempt_ranges(offset, &[(0x02, 0x04)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            // INTENCLR, INTENSET, INTFLAG (never set) and STATUS.ECCDIS.
            0x00 => s.inten | s.inten << 8 | 1 << 24,
            0x0c => s.dbgctrl << 24,
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        match offset {
            0x00 => {
                if mask & 0xff != 0 {
                    s.inten &= !(value & 3);
                }
                if mask & 0xff00 != 0 {
                    s.inten |= value >> 8 & 3;
                }
            }
            0x0c if mask & 0xff00_0000 != 0 => s.dbgctrl = value >> 24 & 3,
            _ => {}
        }
    }

    fn irq(&self) -> u32 {
        0
    }

    fn steady(&self, _offset: u32) -> bool {
        true
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State { inten: 0, dbgctrl: 0 };
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.inten)?;
        w.write_u32(s.dbgctrl)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            inten: r.read_u32()? & 3,
            dbgctrl: r.read_u32()? & 3,
        };
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.ramecc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x RAMECC: the RAM ECC monitor, which never sees an error",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Ramecc>> {
    periph::build(props, |_, _| {
        Ok(Ramecc {
            state: Mutex::with_rank(LockRank::DEVICE, State { inten: 0, dbgctrl: 0 }),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &[periph::IRQ_PIN]));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_error_is_ever_flagged() {
        let r = build(&Props::new()).unwrap();
        r.poke_n(0x01, 1, 3);
        assert_eq!(r.peek_n(0x01, 1), 3);
        assert_eq!(r.peek_n(0x02, 1), 0);
        assert_eq!(r.peek_n(0x03, 1), 1, "ECCDIS");
        assert_eq!(r.irq(), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke_n(0x01, 1, 2);
        a.poke_n(0x0f, 1, 1);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x0f, 1), 1);
    }
}
