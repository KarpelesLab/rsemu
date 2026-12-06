//! The SAM D5x event system (`samd51.evsys`; DS60001507N §31).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST` |
//! | `0x04` | `SWEVT`: a software event on each channel written one |
//! | `0x08` | `PRICTRL` |
//! | `0x10` | `INTPEND`: `ID` (5:0), `OVR` (8), `EVD` (9), `READY` (14), `BUSY` (15) |
//! | `0x14`, `0x18`, `0x1c` | `INTSTATUS`, `BUSYCH`, `READYUSR` |
//! | `0x20 + 8n` | channel *n*: `CHANNEL` (`EVGEN`, `PATH`, `EDGSEL`, …; reset `0x8000`), `CHINTENCLR`/`SET`/`FLAG` (`OVR` 0, `EVD` 1), `CHSTATUS` (`RDYUSR`, `BUSYCH`) |
//! | `0x120 + 4m` | `USER[m]`: the channel (plus one) user *m* listens to |
//!
//! The channel and user multiplexers are kept as written, and a software
//! event (`SWEVT`) on a channel in the synchronous or resynchronised path
//! sets its `EVD` flag — or `OVR`, if `EVD` was still set — the way an event
//! from a generator does (§31.6.2.6, §31.6.2.7). **No event is routed**: no
//! modelled block generates one onto a channel or acts on one from it, so
//! a firmware's event wiring is configuration that does nothing, and a block
//! waiting for an event action (a TC started by an event, an ADC triggered by
//! one) waits. The channels are always ready, never busy.
//!
//! The interrupt lines are `ch0`…`ch3`, channels 0 to 3's, and `other`,
//! channels 4 to 11's (EVSYS_0 … EVSYS_OTHER, NVIC 36 to 40); channels 12
//! and up have no interrupt.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/evsys.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};

const CLASS_NAME: &str = "samd51.evsys";
const STATE_VERSION: u32 = 1;

/// The channels.
pub const CHANNELS: usize = 32;
/// The channels with an interrupt.
const INT_CHANNELS: usize = 12;
/// The users.
pub const USERS: usize = 67;

const OVR: u32 = 1 << 0;
const EVD: u32 = 1 << 1;
const PATH_ASYNC: u32 = 2;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    prictrl: u32,
    intpend_id: u32,
    channel: [u32; CHANNELS],
    inten: [u32; CHANNELS],
    flag: [u32; CHANNELS],
    user: Vec<u32>,
}

impl State {
    fn fresh() -> State {
        State {
            prictrl: 0,
            intpend_id: 0,
            channel: [0x8000; CHANNELS],
            inten: [0; CHANNELS],
            flag: [0; CHANNELS],
            user: vec![0; USERS],
        }
    }

    fn pending(&self, n: usize) -> u32 {
        self.flag[n] & self.inten[n]
    }

    fn intstatus(&self) -> u32 {
        (0..INT_CHANNELS)
            .filter(|&n| self.pending(n) != 0)
            .fold(0, |m, n| m | 1 << n)
    }
}

/// A SAM D5x EVSYS.
#[derive(Debug)]
pub struct Evsys {
    state: Mutex<State>,
}

fn layout(at: u32) -> Option<periph::Place> {
    if (0x20..0x120).contains(&at) {
        let n = (at - 0x20) / 8;
        let base = 0x20 + 8 * n;
        let id = 0x100 + 8 * n;
        return Some(match at - base {
            0..=3 => (id, base, 4),
            4 => (id + 1, base + 4, 1),
            5 => (id + 2, base + 5, 1),
            6 => (id + 3, base + 6, 1),
            _ => (id + 4, base + 7, 1),
        });
    }
    if (0x120..0x120 + 4 * USERS as u32).contains(&at) {
        let m = (at - 0x120) / 4;
        return Some((0x400 + m, 0x120 + 4 * m, 4));
    }
    Some(match at {
        0x00 => (0, 0x00, 1),
        0x04..=0x07 => (1, 0x04, 4),
        0x08 => (2, 0x08, 1),
        0x10 | 0x11 => (3, 0x10, 2),
        0x14..=0x17 => (4, 0x14, 4),
        0x18..=0x1b => (5, 0x18, 4),
        0x1c..=0x1f => (6, 0x1c, 4),
        _ => return None,
    })
}

impl Peripheral for Evsys {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTPEND and each channel's CHINTFLAG (§31.4.8).
        periph::exempt_where(offset, |b| {
            (0x10..0x12).contains(&b) || (0x20..0x120).contains(&b) && (b - 0x20) % 8 == 6
        })
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            0x400.. => s.user[(id - 0x400) as usize],
            0x100.. => {
                let n = ((id - 0x100) / 8) as usize;
                match (id - 0x100) % 8 {
                    0 => s.channel[n],
                    1 | 2 => s.inten[n],
                    3 => s.flag[n],
                    // RDYUSR: every user is ready.
                    _ => 1,
                }
            }
            2 => s.prictrl,
            3 => {
                let n = (0..INT_CHANNELS)
                    .find(|&n| s.flag[n] != 0)
                    .unwrap_or(s.intpend_id as usize);
                n as u32 | s.flag[n] << 8 | 1 << 14
            }
            4 => s.intstatus(),
            6 => u32::MAX,
            _ => 0,
        })
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0x400.. => s.user[(id - 0x400) as usize] = v & 0x3f,
            0x100.. => {
                let n = ((id - 0x100) / 8) as usize;
                match (id - 0x100) % 8 {
                    0 => s.channel[n] = merge(s.channel[n], v, m) & 0xcf7f,
                    1 => s.inten[n] &= !v,
                    2 if n < INT_CHANNELS => s.inten[n] |= v & (OVR | EVD),
                    3 => s.flag[n] &= !v,
                    _ => {}
                }
            }
            0 if v & 1 != 0 => *s = State::fresh(),
            1 => {
                for n in 0..CHANNELS {
                    if v >> n & 1 != 0 && s.channel[n] >> 8 & 3 != PATH_ASYNC {
                        s.flag[n] |= if s.flag[n] & EVD != 0 { OVR } else { EVD };
                    }
                }
            }
            2 => s.prictrl = v & 0x9f,
            3 => {
                if m & 0x3f != 0 {
                    s.intpend_id = v & 0x1f;
                }
                let n = s.intpend_id as usize;
                s.flag[n] &= !(v >> 8 & 3);
            }
            _ => {}
        });
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["ch0", "ch1", "ch2", "ch3", "other"]
    }

    fn irq(&self) -> u32 {
        let p = self.state.lock().intstatus();
        (p & 0xf) | u32::from(p & 0xff0 != 0) << 4
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::fresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        w.write_u32(s.prictrl)?;
        w.write_u32(s.intpend_id)?;
        for n in 0..CHANNELS {
            w.write_u32(s.channel[n])?;
            w.write_u32(s.inten[n])?;
            w.write_u32(s.flag[n])?;
        }
        for u in &s.user {
            w.write_u32(*u)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh();
        s.prictrl = r.read_u32()? & 0x9f;
        s.intpend_id = r.read_u32()? & 0x1f;
        for n in 0..CHANNELS {
            s.channel[n] = r.read_u32()? & 0xcf7f;
            s.inten[n] = r.read_u32()? & 3;
            s.flag[n] = r.read_u32()? & 3;
        }
        for u in &mut s.user {
            *u = r.read_u32()? & 0x3f;
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.evsys` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x EVSYS: channel and user multiplexers and software events (no event is routed)",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Evsys>> {
    periph::build(props, |_, _| {
        Ok(Evsys {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh()),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &["ch0", "ch1", "ch2", "ch3", "other"]));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_software_event_sets_evd_then_ovr() {
        let e = build(&Props::new()).unwrap();
        assert_eq!(e.peek(0x20), 0x8000);
        e.poke(0x20 + 8 * 5, 0x8000 | 1 << 8 | 0x12); // channel 5: resync path
        e.poke_n(0x20 + 8 * 5 + 5, 1, EVD);
        e.poke(0x04, 1 << 5);
        assert_eq!(e.peek_n(0x20 + 8 * 5 + 6, 1), EVD);
        assert_eq!(e.irq(), 1 << 4, "channel 5 is on `other`");
        e.poke(0x04, 1 << 5);
        assert_eq!(e.peek_n(0x20 + 8 * 5 + 6, 1), EVD | OVR);
        assert_eq!(e.peek_n(0x10, 2) & 0x3f, 5, "INTPEND names it");
        e.poke_n(0x10, 2, 5 | 3 << 8);
        assert_eq!(e.irq(), 0);
    }

    #[test]
    fn the_asynchronous_path_has_no_flag() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x20, 0x8000 | PATH_ASYNC << 8);
        e.poke(0x04, 1);
        assert_eq!(e.peek_n(0x26, 1), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x120 + 4 * 66, 7);
        a.poke(0x28, 0x8000 | 0x20);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x120 + 4 * 66), 7);
    }
}
