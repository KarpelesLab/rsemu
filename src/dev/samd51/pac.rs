//! The SAM D5x peripheral access controller (`samd51.pac`; DS60001507N
//! §27).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `WRCTRL`: `PERID` (15:0), `KEY` (23:16): 1 off, 2 clear, 3 set, 4 set and lock |
//! | `0x04` | `EVCTRL`: `ERREO` |
//! | `0x08`, `0x09` | `INTENCLR`, `INTENSET`: `ERR` |
//! | `0x10`…`0x20` | `INTFLAGAHB`, `INTFLAGA`…`INTFLAGD`: access errors, write one to clear |
//! | `0x34`…`0x40` | `STATUSA`…`STATUSD`: one bit per peripheral, set while it is write-protected |
//!
//! `WRCTRL` keeps the protection state the way §27.6.2 describes it: `PERID`
//! is 32 × bridge + the peripheral's index on it, `SET` protects, `CLR`
//! unprotects, `SETLCK` protects until the next reset, and a `CLR` of a
//! locked peripheral is refused. `STATUSx` read it back, starting from the
//! DFP's reset values (the NVMCTRL and the DSU protected).
//!
//! **Enforcement is not modelled**: a write to a protected peripheral goes
//! through, rather than being discarded with an error flag here. Doing it
//! would put the PAC in front of every peripheral's bus path; firmware
//! that protects and then writes on purpose is rare, and the deviation is
//! said here instead. The error flags therefore never set.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/pac.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral};

const CLASS_NAME: &str = "samd51.pac";
const STATE_VERSION: u32 = 1;

/// `STATUSA`…`STATUSD` at reset.
const STATUS_RESET: [u32; 4] = [0x1_0000, 0x02, 0, 0];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    evctrl: u32,
    inten: u32,
    status: [u32; 4],
    locked: [u32; 4],
}

impl State {
    const RESET: State = State {
        evctrl: 0,
        inten: 0,
        status: STATUS_RESET,
        locked: [0; 4],
    };
}

/// A SAM D5x PAC.
#[derive(Debug)]
pub struct Pac {
    state: Mutex<State>,
}

impl Pac {
    /// Whether peripheral `perid` is write-protected.
    #[must_use]
    pub fn protected(&self, perid: u32) -> bool {
        let s = self.state.lock();
        s.status.get((perid / 32) as usize).is_some_and(|w| w >> (perid % 32) & 1 != 0)
    }
}

impl Peripheral for Pac {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            0x04 => s.evctrl,
            0x08 => s.inten | s.inten << 8,
            o @ 0x34..=0x40 => s.status[((o - 0x34) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        match offset {
            0x00 if mask == u32::MAX => {
                let perid = value & 0xffff;
                let (word, bit) = ((perid / 32) as usize, 1 << (perid % 32));
                if word >= 4 {
                    return;
                }
                match value >> 16 & 0xff {
                    2 if s.locked[word] & bit == 0 => s.status[word] &= !bit,
                    3 => s.status[word] |= bit,
                    4 => {
                        s.status[word] |= bit;
                        s.locked[word] |= bit;
                    }
                    _ => {}
                }
            }
            0x04 if mask & 0xff != 0 => s.evctrl = value & 1,
            0x08 => {
                if mask & 0xff != 0 && value & 1 != 0 {
                    s.inten = 0;
                }
                if mask & 0xff00 != 0 && value >> 8 & 1 != 0 {
                    s.inten = 1;
                }
            }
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
        *self.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.evctrl)?;
        w.write_u32(s.inten)?;
        for v in s.status.iter().chain(&s.locked) {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        s.evctrl = r.read_u32()? & 1;
        s.inten = r.read_u32()? & 1;
        for v in s.status.iter_mut().chain(s.locked.iter_mut()) {
            *v = r.read_u32()?;
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.pac` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x PAC: the write-protection state per peripheral (not enforced)",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Pac>> {
    periph::build(props, |_, _| {
        Ok(Pac {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &[periph::IRQ_PIN]));

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    #[test]
    fn set_clear_and_lock_follow_wrctrl() {
        let p = build(&Props::new()).unwrap();
        assert_eq!(p.peek(0x34), 0x1_0000);
        // SERCOM2 is peripheral 9 on bridge B: PERID 41.
        p.poke(0x00, 3 << 16 | 41);
        assert!(p.peripheral().protected(41));
        p.poke(0x00, 2 << 16 | 41);
        assert!(!p.peripheral().protected(41));
        p.poke(0x00, 4 << 16 | 41);
        p.poke(0x00, 2 << 16 | 41);
        assert!(p.peripheral().protected(41), "locked until reset");
        p.reset(ResetKind::Warm);
        assert!(!p.peripheral().protected(41));
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x00, 4 << 16 | 70);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert!(b.peripheral().protected(70));
    }
}
