//! The SAM D5x basic timer/counter (`samd51.tc`; DS60001507N §48).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `MODE` (3:2), `PRESCALER` (10:8), … |
//! | `0x04`, `0x05` | `CTRLBCLR`, `CTRLBSET`: `DIR` (0), `LUPD` (1), `ONESHOT` (2), `CMD` (7:5) |
//! | `0x06` | `EVCTRL` |
//! | `0x08`, `0x09`, `0x0a` | `INTENCLR`, `INTENSET`, `INTFLAG`: `OVF` (0), `ERR` (1), `MC0` (4), `MC1` (5) |
//! | `0x0b` | `STATUS`: `STOP` (0), `SLAVE` (1), `PERBUFV` (3), `CCBUFV0/1` (5:4) |
//! | `0x0c`, `0x0d`, `0x0f` | `WAVE` (`WAVEGEN`), `DRVCTRL`, `DBGCTRL` |
//! | `0x10` | `SYNCBUSY`: always zero |
//! | `0x14` | `COUNT`: 8, 16 or 32 bits as `MODE` says |
//! | `0x1b`, `0x2f` | `PER`, `PERBUF` (8-bit mode only) |
//! | `0x1c`…, `0x30`… | `CC0`, `CC1`, `CCBUF0`, `CCBUF1`, packed at the mode's width |
//!
//! # Counting (§48.6.2)
//!
//! The counter runs on `GCLK_TCx`, the object's `clock` (a generic-clock
//! channel a `samd51.clocks` re-rates), divided by `PRESCALER` (1, 2, 4, 8,
//! 16, 64, 256 or 1024). Counting up it goes from zero to `TOP` and, at the
//! next count, back to zero with `INTFLAG.OVF`; counting down (`DIR`) from
//! `TOP` to zero and back to `TOP`, likewise. `TOP` is `CC0` in the match
//! modes (`MFRQ`, `MPWM`), `PER` in 8-bit mode, and the counter's maximum
//! otherwise. `MCx` is set whenever the counter reaches `CCx`. With
//! `ONESHOT` the counter stops at the overflow, setting `STATUS.STOP`.
//!
//! `CCBUFx` and `PERBUF` are copied into `CCx` and `PER` at each overflow
//! unless `LUPD` is set, and at the `UPDATE` command (§48.6.2.7). The other
//! commands: `RETRIGGER` restarts from zero (or `TOP` counting down) — or,
//! stopped, resumes from `COUNT`; `STOP` stops, clearing the counter; and
//! `READSYNC` is not needed, as `COUNT` always reads the counter.
//!
//! The block is lazily advanced: an overflow or a match is an event only
//! when its interrupt is enabled and its flag is clear; otherwise a read
//! catches the counter up and finds whatever flags the counts it skipped
//! set. The prescaler's phase is kept, so a timer read mid-count is exact.
//!
//! # Not modelled
//!
//! The 32-bit mode (`COUNT32`) counts 32 bits in this instance, but the
//! odd-numbered partner it borrows on the part is not told it is a client.
//! The waveform outputs `WO[x]` are not driven onto pins, capture and the
//! event inputs and outputs (`EVCTRL`) are storage, and there are no DMA
//! requests.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/tc.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge, read_regs, write_regs};

const CLASS_NAME: &str = "samd51.tc";
const STATE_VERSION: u32 = 1;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
/// `CTRLA` bits that may change while enabled.
const CTRLA_LIVE: u32 = SWRST | ENABLE;
const CTRLA_MASK: u32 = 0x1b33_0fff;

const DIR: u32 = 1 << 0;
const LUPD: u32 = 1 << 1;
const ONESHOT: u32 = 1 << 2;

const OVF: u32 = 1 << 0;
const MC0: u32 = 1 << 4;
const INT_MASK: u32 = 0x33;

const STOP: u32 = 1 << 0;
const PERBUFV: u32 = 1 << 3;
const CCBUFV0: u32 = 1 << 4;

const CMD_RETRIGGER: u32 = 1;
const CMD_STOP: u32 = 2;
const CMD_UPDATE: u32 = 3;

// Register identifiers for the layout.
const R_CTRLA: u32 = 0;
const R_CTRLBCLR: u32 = 1;
const R_CTRLBSET: u32 = 2;
const R_EVCTRL: u32 = 3;
const R_INTENCLR: u32 = 4;
const R_INTENSET: u32 = 5;
const R_INTFLAG: u32 = 6;
const R_STATUS: u32 = 7;
const R_WAVE: u32 = 8;
const R_DRVCTRL: u32 = 9;
const R_DBGCTRL: u32 = 10;
const R_SYNCBUSY: u32 = 11;
const R_COUNT: u32 = 12;
const R_PER: u32 = 13;
const R_CC0: u32 = 14;
const R_CC1: u32 = 15;
const R_PERBUF: u32 = 16;
const R_CCBUF0: u32 = 17;
const R_CCBUF1: u32 = 18;

/// The prescaler's divisors.
const PRESCALE: [u64; 8] = [1, 2, 4, 8, 16, 64, 256, 1024];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    evctrl: u32,
    ints: Ints,
    status: u32,
    wave: u32,
    drvctrl: u32,
    dbgctrl: u32,
    count: u32,
    per: u32,
    cc: [u32; 2],
    perbuf: u32,
    ccbuf: [u32; 2],
    /// Clock ticks since the counter last moved.
    sub: u64,
    tick: u64,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            evctrl: 0,
            ints: Ints::default(),
            status: STOP,
            wave: 0,
            drvctrl: 0,
            dbgctrl: 0,
            count: 0,
            per: 0xff,
            cc: [0; 2],
            perbuf: 0xff,
            ccbuf: [0; 2],
            sub: 0,
            tick,
        }
    }

    /// The counter's width in bytes: `MODE` 0 is 16 bits, 1 is 8, 2 is 32.
    fn width(&self) -> u32 {
        match self.ctrla >> 2 & 3 {
            1 => 1,
            2 => 4,
            _ => 2,
        }
    }

    fn max(&self) -> u32 {
        match self.width() {
            1 => 0xff,
            2 => 0xffff,
            _ => u32::MAX,
        }
    }

    fn top(&self) -> u32 {
        if self.wave & 1 != 0 {
            // MFRQ and MPWM.
            self.cc[0]
        } else if self.width() == 1 {
            self.per
        } else {
            self.max()
        }
    }

    fn counting(&self) -> bool {
        self.ctrla & ENABLE != 0 && self.status & STOP == 0
    }

    fn period(&self) -> u64 {
        PRESCALE[(self.ctrla >> 8 & 7) as usize]
    }

    fn down(&self) -> bool {
        self.ctrlb & DIR != 0
    }

    /// Counts from here to the overflow.
    fn counts_to_wrap(&self) -> u64 {
        let (c, top) = (u64::from(self.count), u64::from(self.top()));
        if self.down() {
            c + 1
        } else if c <= top {
            top - c + 1
        } else {
            u64::from(self.max()) - c + 1
        }
    }

    /// Counts from here until the counter next equals `v`, if it does
    /// before or at the next overflow.
    fn counts_to_value(&self, v: u32) -> Option<u64> {
        let (c, v, top) = (u64::from(self.count), u64::from(v), u64::from(self.top()));
        let wrap = self.counts_to_wrap();
        let d = if self.down() {
            if v < c {
                c - v
            } else if v == top {
                wrap
            } else {
                return None;
            }
        } else if v > c && (v <= top || c > top) {
            v - c
        } else if v == 0 {
            wrap
        } else {
            return None;
        };
        (d <= wrap).then_some(d)
    }

    /// The overflow: wrap, update the buffers, stop if one-shot.
    fn wrap(&mut self) {
        self.ints.flag |= OVF;
        if self.ctrlb & LUPD == 0 {
            self.update();
        }
        self.count = if self.down() { self.top() } else { 0 };
        if self.ctrlb & ONESHOT != 0 {
            self.status |= STOP;
        }
    }

    /// Copy the valid buffers into their registers.
    fn update(&mut self) {
        for i in 0..2 {
            if self.status & (CCBUFV0 << i) != 0 {
                self.cc[i] = self.ccbuf[i];
                self.status &= !(CCBUFV0 << i);
            }
        }
        if self.status & PERBUFV != 0 {
            self.per = self.perbuf;
            self.status &= !PERBUFV;
        }
    }

    /// Move the counter on by `n` counts, setting every flag they pass.
    fn run(&mut self, mut n: u64) {
        while n > 0 && self.counting() {
            let wrap = self.counts_to_wrap();
            for i in 0..2 {
                if self.counts_to_value(self.cc[i]).is_some_and(|d| d <= n.min(wrap)) {
                    self.ints.flag |= MC0 << i;
                }
            }
            if n < wrap {
                let c = u64::from(self.count);
                self.count = if self.down() { c - n } else { c + n } as u32;
                return;
            }
            n -= wrap;
            self.wrap();
            // Whole periods at once: the buffers have been applied, so every
            // period from here on is the same.
            let period = u64::from(self.top()) + 1;
            if n > period && self.counting() {
                let periods = (n - 1) / period;
                n -= periods * period;
                for i in 0..2 {
                    if self.cc[i] <= self.top() {
                        self.ints.flag |= MC0 << i;
                    }
                }
                if periods > 0 {
                    self.ints.flag |= OVF;
                }
            }
        }
    }

    /// Counts until the first flag that would raise the interrupt.
    fn counts_to_event(&self) -> Option<u64> {
        let armed = self.ints.en & !self.ints.flag;
        let mut best: Option<u64> = None;
        let mut take = |d: u64| best = Some(best.map_or(d, |b| b.min(d)));
        if armed & OVF != 0 {
            take(self.counts_to_wrap());
        }
        for i in 0..2 {
            if armed & (MC0 << i) != 0 {
                match self.counts_to_value(self.cc[i]) {
                    Some(d) => take(d),
                    // Past the next overflow, the buffers may change the
                    // match: stop at the overflow and look again.
                    None => take(self.counts_to_wrap()),
                }
            }
        }
        best
    }

    fn command(&mut self, cmd: u32) {
        match cmd {
            CMD_RETRIGGER => {
                if self.status & STOP == 0 {
                    self.count = if self.down() { self.top() } else { 0 };
                }
                self.status &= !STOP;
                self.sub = 0;
            }
            CMD_STOP => {
                self.status |= STOP;
                self.count = if self.down() { self.top() } else { 0 };
            }
            CMD_UPDATE => self.update(),
            _ => {}
        }
    }
}

/// A SAM D5x TC.
#[derive(Debug)]
pub struct Tc {
    state: Mutex<State>,
}

impl Tc {
    /// The counter, for a test.
    #[must_use]
    pub fn count(&self) -> u32 {
        self.state.lock().count
    }
}

fn layout(width: u32) -> impl Fn(u32) -> Option<periph::Place> {
    move |at| {
        let fixed = match at {
            0x00..=0x03 => Some((R_CTRLA, 0x00, 4)),
            0x04 => Some((R_CTRLBCLR, 0x04, 1)),
            0x05 => Some((R_CTRLBSET, 0x05, 1)),
            0x06 | 0x07 => Some((R_EVCTRL, 0x06, 2)),
            0x08 => Some((R_INTENCLR, 0x08, 1)),
            0x09 => Some((R_INTENSET, 0x09, 1)),
            0x0a => Some((R_INTFLAG, 0x0a, 1)),
            0x0b => Some((R_STATUS, 0x0b, 1)),
            0x0c => Some((R_WAVE, 0x0c, 1)),
            0x0d => Some((R_DRVCTRL, 0x0d, 1)),
            0x0f => Some((R_DBGCTRL, 0x0f, 1)),
            0x10..=0x13 => Some((R_SYNCBUSY, 0x10, 4)),
            _ => None,
        };
        if fixed.is_some() {
            return fixed;
        }
        let w = width;
        let within = |base: u32| (base..base + w).contains(&at);
        if within(0x14) {
            Some((R_COUNT, 0x14, w))
        } else if w == 1 && at == 0x1b {
            Some((R_PER, 0x1b, 1))
        } else if within(0x1c) {
            Some((R_CC0, 0x1c, w))
        } else if within(0x1c + w) {
            Some((R_CC1, 0x1c + w, w))
        } else if w == 1 && at == 0x2f {
            Some((R_PERBUF, 0x2f, 1))
        } else if within(0x30) {
            Some((R_CCBUF0, 0x30, w))
        } else if within(0x30 + w) {
            Some((R_CCBUF1, 0x30 + w, w))
        } else {
            None
        }
    }
}

impl Peripheral for Tc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG, STATUS, COUNT, PER, CCx, PERBUF and CCBUFx in every
        // counter width (§48.5.8).
        periph::exempt_ranges(offset, &[(0x0a, 0x0c), (0x14, 0x38)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout(s.width()), |id| match id {
            R_CTRLA => s.ctrla,
            R_CTRLBCLR | R_CTRLBSET => s.ctrlb,
            R_EVCTRL => s.evctrl,
            R_INTENCLR | R_INTENSET => s.ints.en,
            R_INTFLAG => s.ints.flag,
            R_STATUS => s.status,
            R_WAVE => s.wave,
            R_DRVCTRL => s.drvctrl,
            R_DBGCTRL => s.dbgctrl,
            R_COUNT => s.count,
            R_PER => s.per,
            R_CC0 => s.cc[0],
            R_CC1 => s.cc[1],
            R_PERBUF => s.perbuf,
            R_CCBUF0 => s.ccbuf[0],
            R_CCBUF1 => s.ccbuf[1],
            _ => 0,
        })
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let width = s.width();
        let max = s.max();
        write_regs(offset, value, mask, layout(width), |id, v, m| match id {
            R_CTRLA => {
                if v & m & SWRST != 0 {
                    let (tick, dbg) = (s.tick, s.dbgctrl);
                    *s = State::fresh(tick);
                    s.dbgctrl = dbg;
                    return;
                }
                let was = s.ctrla & ENABLE != 0;
                let writable = if was { CTRLA_LIVE } else { CTRLA_MASK };
                s.ctrla = merge(s.ctrla, v, m & writable) & CTRLA_MASK & !SWRST;
                let now = s.ctrla & ENABLE != 0;
                if now && !was {
                    s.status &= !STOP;
                    s.sub = 0;
                } else if was && !now {
                    s.status |= STOP;
                }
            }
            R_CTRLBCLR => {
                s.ctrlb &= !(v & 7);
                s.command(v >> 5 & 7);
            }
            R_CTRLBSET => {
                s.ctrlb |= v & 7;
                s.command(v >> 5 & 7);
            }
            R_EVCTRL => s.evctrl = merge(s.evctrl, v, m) & 0x3137,
            R_INTENCLR => s.ints.clear_enable(v),
            R_INTENSET => s.ints.set_enable(v, INT_MASK),
            R_INTFLAG => s.ints.ack(v),
            // STOP and SLAVE are read-only; the buffer-valid bits clear on
            // a written one.
            R_STATUS => s.status &= !(v & 0x38),
            R_WAVE => s.wave = v & 3,
            R_DRVCTRL => s.drvctrl = v & 3,
            R_DBGCTRL => s.dbgctrl = v & 1,
            R_COUNT => {
                s.count = merge(s.count, v, m) & max;
                s.sub = 0;
            }
            R_PER => s.per = v & 0xff,
            R_CC0 | R_CC1 => {
                let i = (id - R_CC0) as usize;
                s.cc[i] = merge(s.cc[i], v, m) & max;
            }
            R_PERBUF => {
                s.perbuf = v & 0xff;
                s.status |= PERBUFV;
            }
            R_CCBUF0 | R_CCBUF1 => {
                let i = (id - R_CCBUF0) as usize;
                s.ccbuf[i] = merge(s.ccbuf[i], v, m) & max;
                s.status |= CCBUFV0 << i;
            }
            _ => {}
        });
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.ctrla, s.ctrlb, s.evctrl] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        for v in [
            s.status, s.wave, s.drvctrl, s.dbgctrl, s.count, s.per, s.cc[0], s.cc[1], s.perbuf,
            s.ccbuf[0], s.ccbuf[1],
        ] {
            w.write_u32(v)?;
        }
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.ctrlb = r.read_u32()? & 7;
        s.evctrl = r.read_u32()? & 0x3137;
        s.ints = Ints::load(r, INT_MASK)?;
        s.status = r.read_u32()? & 0x3b;
        s.wave = r.read_u32()? & 3;
        s.drvctrl = r.read_u32()? & 3;
        s.dbgctrl = r.read_u32()? & 1;
        let max = s.max();
        s.count = r.read_u32()? & max;
        s.per = r.read_u32()? & 0xff;
        s.cc = [r.read_u32()? & max, r.read_u32()? & max];
        s.perbuf = r.read_u32()? & 0xff;
        s.ccbuf = [r.read_u32()? & max, r.read_u32()? & max];
        s.sub = r.read_u64()?;
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        if !s.counting() {
            return None;
        }
        let counts = s.counts_to_event()?;
        let ticks = counts.checked_mul(s.period())?.checked_sub(s.sub)?;
        s.tick.checked_add(ticks.max(1))
    }

    fn advance(&self, _ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if !s.counting() {
            s.tick = to;
            return;
        }
        let period = s.period();
        let total = s.sub + (to - s.tick);
        let counts = total / period;
        s.sub = total % period;
        s.tick = to;
        s.run(counts);
        if !s.counting() {
            s.sub = 0;
        }
    }
}

/// The `samd51.tc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x TC: an 8-, 16- or 32-bit counter on its generic clock, prescaler, \
              compare matches, overflow, one-shot and double buffering",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Tc>> {
    periph::build(props, |_, _| {
        Ok(Tc {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &[periph::IRQ_PIN]));

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn tc() -> Block<Tc> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn match_frequency_mode_overflows_every_cc0_plus_one_counts() {
        let t = tc();
        // COUNT16, MFRQ, CC0 = 99, prescaler /4, OVF interrupt.
        t.poke_n(0x0c, 1, 1);
        t.poke_n(0x1c, 2, 99);
        t.poke_n(0x09, 1, OVF);
        t.poke(0x00, 2 << 8 | ENABLE);
        assert_eq!(t.next_event_tick(), Some(400));
        periph::run_for(&t, 399);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.peek_n(0x14, 2), 99);
        periph::run_for(&t, 1);
        assert_eq!(t.irq(), 1);
        assert_eq!(t.peek_n(0x14, 2), 0);
        t.poke_n(0x0a, 1, OVF);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.next_event_tick(), Some(800));
    }

    #[test]
    fn a_compare_match_sets_its_flag_and_a_long_run_sets_both() {
        const MC1: u32 = 1 << 5;
        let t = tc();
        t.poke_n(0x1e, 2, 10); // CC1
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        assert_eq!(t.peek_n(0x0a, 1), MC1);
        periph::run_for(&t, 0x2_0000);
        assert_eq!(t.peek_n(0x0a, 1), MC1 | OVF | MC0);
    }

    #[test]
    fn one_shot_stops_at_the_overflow_and_retrigger_restarts() {
        let t = tc();
        // COUNT8, PER = 9, one-shot.
        t.poke(0x00, 1 << 2);
        t.poke_n(0x1b, 1, 9);
        t.poke_n(0x05, 1, ONESHOT);
        t.poke(0x00, 1 << 2 | ENABLE);
        periph::run_for(&t, 100);
        assert_eq!(t.peek_n(0x0b, 1) & STOP, STOP);
        assert_eq!(t.peek_n(0x14, 1), 0);
        assert_eq!(t.peek_n(0x0a, 1) & OVF, OVF);
        t.poke_n(0x05, 1, CMD_RETRIGGER << 5);
        periph::run_for(&t, 5);
        assert_eq!(t.peek_n(0x14, 1), 5);
    }

    #[test]
    fn counting_down_reloads_top_and_buffers_apply_at_the_overflow() {
        let t = tc();
        t.poke_n(0x0c, 1, 1); // MFRQ
        t.poke_n(0x1c, 2, 4);
        t.poke_n(0x05, 1, DIR);
        t.poke(0x14, 4);
        t.poke(0x00, ENABLE);
        t.poke_n(0x30, 2, 7); // CCBUF0
        periph::run_for(&t, 4);
        assert_eq!(t.peek_n(0x14, 2), 0);
        assert_eq!(t.peek_n(0x1c, 2), 4, "not yet");
        periph::run_for(&t, 1);
        assert_eq!(t.peek_n(0x0a, 1) & OVF, OVF);
        assert_eq!(t.peek_n(0x1c, 2), 7, "CCBUF0 applied at the underflow");
        assert_eq!(t.peek_n(0x14, 2), 7, "reloaded with the new TOP");
    }

    #[test]
    fn mode_and_prescaler_are_enable_protected() {
        let t = tc();
        t.poke(0x00, ENABLE);
        t.poke(0x00, ENABLE | 1 << 2 | 7 << 8);
        assert_eq!(t.peek(0x00), ENABLE);
        t.poke(0x00, SWRST);
        assert_eq!(t.peek(0x00), 0);
        assert_eq!(t.peek_n(0x0b, 1), STOP);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = tc();
        a.poke(0x00, 3 << 8 | ENABLE);
        periph::run_for(&a, 1234);
        let b = tc();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().count(), a.peripheral().count());
    }
}
