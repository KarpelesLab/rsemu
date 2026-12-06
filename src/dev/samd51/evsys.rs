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
//! # Events
//!
//! An event is a wire. A generator — a TC's overflow, an EIC line, an RTC
//! period — is an output of its block that **pulses** (high, then straight
//! back low) for each event, or for the few generators that are levels
//! (an EIC line on a level sense), follows the level. Each reaches an input
//! here named for its generator number, `gen1`…`gen119` (`CHANNELn.EVGEN`,
//! the DS's list under §31.7.8), and each user is an output here,
//! `user0`…`user66` (`USERm`, Table 31-2), wired to the block that acts on
//! it. A user acts on the rising edge of what it is given — or, where the
//! block's own chapter says so, follows its level.
//!
//! A channel routes the generator `EVGEN` names to every user whose `USERm`
//! selects it (§31.5.2.6):
//!
//! * **Asynchronous** (`PATH = 2`, and every channel from 12 up, which have
//!   no other path): the generator's signal goes straight through, level
//!   and all, with no flag.
//! * **Synchronous or resynchronised** (channels 0–11): the channel detects
//!   the edges `EDGSEL` asks for on the generator's signal, sets
//!   `CHINTFLAG.EVD`, and pulses its users once per edge.
//!   `NO_EVT_OUTPUT` passes nothing.
//!
//! A software event (`SWEVT`) is an event on the channel from no generator:
//! `EVD`, on a synchronous channel, and a pulse to the users either way
//! (§31.5.2.12).
//!
//! Every user takes an event the moment it arrives — there is no clock
//! domain to cross and no latency (§31.5.2.8 allows up to three
//! `GCLK_EVSYS_CHANNEL_n` cycles, which are not modelled), so users are
//! always ready, channels are never busy, `CHSTATUS.RDYUSR` reads one on a
//! synchronous channel and `OVR` never rises (§31.5.2.9: it needs a user
//! that is not ready). The generators' levels are part of the snapshot, so
//! a restored machine's re-announced lines detect no edge.
//!
//! The interrupt lines are `ch0`…`ch3`, channels 0 to 3's, and `other`,
//! channels 4 to 11's (EVSYS_0 … EVSYS_OTHER, NVIC 36 to 40); channels 12
//! and up have no interrupt.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/evsys.h`, the channel and generator counts from
//! `instance/evsys.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.


use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.evsys";
const STATE_VERSION: u32 = 2;

/// The channels.
pub const CHANNELS: usize = 32;
/// The channels with a synchronous path, and with an interrupt.
const SYNC_CHANNELS: usize = 12;
/// The users.
pub const USERS: usize = 67;
/// One more than the highest generator number `EVGEN`'s seven bits can
/// name (`TRNG_READY` is `0x73`, the CCL's four the last).
pub const GENERATORS: u32 = 128;

const OVR: u32 = 1 << 0;
const EVD: u32 = 1 << 1;
const PATH_ASYNC: u32 = 2;
/// `CHANNELn`'s writable bits on a channel with a synchronous path, and on
/// one without (`ONDEMAND` and `RUNSTDBY` read zero there, §31.7.8).
const CHANNEL_MASK: u32 = 0xcf7f;
const CHANNEL_ASYNC_MASK: u32 = 0x0f7f;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    prictrl: u32,
    intpend_id: u32,
    channel: [u32; CHANNELS],
    inten: [u32; CHANNELS],
    flag: [u32; CHANNELS],
    user: Vec<u32>,
    /// The generators' levels, bit *g* for `gen<g>`.
    gens: u128,
}

impl State {
    fn fresh(gens: u128) -> State {
        let mut channel = [0; CHANNELS];
        channel[..SYNC_CHANNELS].fill(0x8000);
        State {
            prictrl: 0,
            intpend_id: 0,
            channel,
            inten: [0; CHANNELS],
            flag: [0; CHANNELS],
            user: vec![0; USERS],
            gens,
        }
    }

    fn pending(&self, n: usize) -> u32 {
        self.flag[n] & self.inten[n]
    }

    fn intstatus(&self) -> u32 {
        (0..SYNC_CHANNELS)
            .filter(|&n| self.pending(n) != 0)
            .fold(0, |m, n| m | 1 << n)
    }

    fn asynchronous(&self, n: usize) -> bool {
        n >= SYNC_CHANNELS || self.channel[n] >> 8 & 3 == PATH_ASYNC
    }

    fn evgen(&self, n: usize) -> u32 {
        self.channel[n] & 0x7f
    }

    fn gen_level(&self, g: u32) -> bool {
        g != 0 && self.gens >> g & 1 != 0
    }

    /// The users listening to channel `n`.
    fn users_of(&self, n: usize) -> Vec<u32> {
        (0..USERS as u32)
            .filter(|&m| self.user[m as usize] == n as u32 + 1)
            .collect()
    }

    /// The level user `m` is held at: its channel's generator, through an
    /// asynchronous channel; low otherwise, between pulses.
    fn user_level(&self, m: usize) -> bool {
        match self.user[m] {
            0 => false,
            ch => {
                let n = (ch - 1) as usize;
                n < CHANNELS && self.asynchronous(n) && self.gen_level(self.evgen(n))
            }
        }
    }
}

/// A SAM D5x EVSYS.
#[derive(Debug)]
pub struct Evsys {
    state: Mutex<State>,
}

impl Evsys {
    /// Drive every user to the level its channel holds it at.
    fn levels(s: &State, ctx: &mut Ctx<'_>) {
        for m in 0..USERS {
            ctx.drive(m as u32, Level::from_bool(s.user_level(m)));
        }
    }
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
                    // RDYUSR: every user is ready; zero on the
                    // asynchronous path.
                    _ => u32::from(!s.asynchronous(n)),
                }
            }
            2 => s.prictrl,
            3 => {
                let n = (0..SYNC_CHANNELS)
                    .find(|&n| s.flag[n] != 0)
                    .unwrap_or(s.intpend_id as usize);
                n as u32 | s.flag[n] << 8 | 1 << 14
            }
            4 => s.intstatus(),
            6 => (0..SYNC_CHANNELS)
                .filter(|&n| !s.asynchronous(n))
                .fold(0, |m, n| m | 1 << n),
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let mut routing = false;
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0x400.. => {
                s.user[(id - 0x400) as usize] = v & 0x3f;
                routing = true;
            }
            0x100.. => {
                let n = ((id - 0x100) / 8) as usize;
                match (id - 0x100) % 8 {
                    0 => {
                        let valid = if n < SYNC_CHANNELS { CHANNEL_MASK } else { CHANNEL_ASYNC_MASK };
                        s.channel[n] = merge(s.channel[n], v, m) & valid;
                        routing = true;
                    }
                    1 => s.inten[n] &= !v,
                    2 if n < SYNC_CHANNELS => s.inten[n] |= v & (OVR | EVD),
                    3 => s.flag[n] &= !v,
                    _ => {}
                }
            }
            0 if v & 1 != 0 => {
                let gens = s.gens;
                *s = State::fresh(gens);
                routing = true;
            }
            1 => {
                for n in 0..CHANNELS {
                    if v >> n & 1 == 0 {
                        continue;
                    }
                    if !s.asynchronous(n) {
                        s.flag[n] |= EVD;
                    }
                    for u in s.users_of(n) {
                        ctx.pulse(u);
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
        if routing {
            Evsys::levels(&s, ctx);
        }
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["ch0", "ch1", "ch2", "ch3", "other"]
    }

    fn irq(&self) -> u32 {
        let p = self.state.lock().intstatus();
        (p & 0xf) | u32::from(p & 0xff0 != 0) << 4
    }

    fn outputs(&self) -> &[&'static str] {
        &USER_NAMES
    }

    fn input(&self, port: &str) -> Option<u32> {
        crate::machine::validate::port_index(port, "gen", GENERATORS).filter(|&g| g != 0)
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let mut s = self.state.lock();
        let bit = 1u128 << line;
        let (was, now) = (s.gens & bit != 0, level.is_high());
        if was == now {
            return;
        }
        s.gens ^= bit;
        for n in 0..CHANNELS {
            if s.evgen(n) != line {
                continue;
            }
            if s.asynchronous(n) {
                for u in s.users_of(n) {
                    ctx.drive(u, level);
                }
                continue;
            }
            let fire = match s.channel[n] >> 10 & 3 {
                1 => now,
                2 => !now,
                3 => true,
                _ => false,
            };
            if fire {
                s.flag[n] |= EVD;
                for u in s.users_of(n) {
                    ctx.pulse(u);
                }
            }
        }
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        Evsys::levels(&self.state.lock(), ctx);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let gens = s.gens;
        *s = State::fresh(gens);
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
        w.write_u64(s.gens as u64)?;
        w.write_u64((s.gens >> 64) as u64)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.prictrl = r.read_u32()? & 0x9f;
        s.intpend_id = r.read_u32()? & 0x1f;
        for n in 0..CHANNELS {
            let valid = if n < SYNC_CHANNELS { CHANNEL_MASK } else { CHANNEL_ASYNC_MASK };
            s.channel[n] = r.read_u32()? & valid;
            s.inten[n] = r.read_u32()? & 3;
            s.flag[n] = r.read_u32()? & 3;
        }
        for u in &mut s.user {
            *u = r.read_u32()? & 0x3f;
        }
        let lo = r.read_u64()?;
        let hi = r.read_u64()?;
        s.gens = (u128::from(lo) | u128::from(hi) << 64) & !1;
        *self.state.lock() = s;
        Ok(())
    }
}

/// The user outputs, `user0`…`user66`.
const USER_NAMES: [&str; USERS] = [
    "user0", "user1", "user2", "user3", "user4", "user5", "user6", "user7", "user8", "user9",
    "user10", "user11", "user12", "user13", "user14", "user15", "user16", "user17", "user18",
    "user19", "user20", "user21", "user22", "user23", "user24", "user25", "user26", "user27",
    "user28", "user29", "user30", "user31", "user32", "user33", "user34", "user35", "user36",
    "user37", "user38", "user39", "user40", "user41", "user42", "user43", "user44", "user45",
    "user46", "user47", "user48", "user49", "user50", "user51", "user52", "user53", "user54",
    "user55", "user56", "user57", "user58", "user59", "user60", "user61", "user62", "user63",
    "user64", "user65", "user66",
];

/// The `samd51.evsys` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x EVSYS: 32 channels routing generator events to users, edge detection, software events",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Evsys>> {
    periph::build(props, |_, _| {
        Ok(Evsys {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &["ch0", "ch1", "ch2", "ch3", "other"])
        .port_bank(alloc::string::String::from("gen"), PortDir::In, GENERATORS)
        .port_bank(alloc::string::String::from("user"), PortDir::Out, USERS as u32)
);

#[cfg(test)]
mod tests {
    use super::*;

    fn generator(e: &Block<Evsys>, g: u32, high: bool) {
        e.shared().input(|p, ctx| p.set_input(ctx, g, Level::from_bool(high)));
    }

    #[test]
    fn a_software_event_sets_evd() {
        let e = build(&Props::new()).unwrap();
        assert_eq!(e.peek(0x20), 0x8000);
        assert_eq!(e.peek(0x20 + 8 * 12), 0, "channel 12 is asynchronous only");
        e.poke(0x20 + 8 * 5, 0x8000 | 1 << 8 | 0x12); // channel 5: resync path
        e.poke_n(0x20 + 8 * 5 + 5, 1, EVD);
        e.poke(0x04, 1 << 5);
        assert_eq!(e.peek_n(0x20 + 8 * 5 + 6, 1), EVD);
        assert_eq!(e.irq(), 1 << 4, "channel 5 is on `other`");
        e.poke(0x04, 1 << 5);
        assert_eq!(e.peek_n(0x20 + 8 * 5 + 6, 1), EVD, "users are always ready: no overrun");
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
        assert_eq!(e.peek_n(0x27, 1), 0, "RDYUSR reads zero asynchronously");
    }

    #[test]
    fn edges_are_detected_as_edgsel_says() {
        let e = build(&Props::new()).unwrap();
        // Channel 0 on generator 0x49 (TC0_OVF), falling edges only.
        e.poke(0x20, 0x8000 | 2 << 10 | 0x49);
        generator(&e, 0x49, true);
        assert_eq!(e.peek_n(0x26, 1), 0);
        generator(&e, 0x49, false);
        assert_eq!(e.peek_n(0x26, 1), EVD);
        // A re-announced level that has not moved detects nothing.
        e.poke_n(0x26, 1, EVD);
        generator(&e, 0x49, false);
        assert_eq!(e.peek_n(0x26, 1), 0);
    }

    #[test]
    fn an_asynchronous_user_follows_the_level() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x120 + 4 * 44, 14); // TC0 EVU on channel 13
        e.poke(0x20 + 8 * 13, 0x12); // EIC_EXTINT0
        generator(&e, 0x12, true);
        assert!(e.peripheral().state.lock().user_level(44));
        generator(&e, 0x12, false);
        assert!(!e.peripheral().state.lock().user_level(44));
    }

    #[test]
    fn a_debug_read_has_no_side_effect() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x04, 1);
        assert_eq!(e.debug_peek_n(0x10, 2), e.peek_n(0x10, 2));
        assert_eq!(e.peek_n(0x26, 1), EVD);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x120 + 4 * 66, 7);
        a.poke(0x28, 0x8000 | 0x20);
        generator(&a, 0x20, true);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x120 + 4 * 66), 7);
        assert_eq!(b.peripheral().state.lock().gens, 1 << 0x20);
    }
}
