//! The SAM D5x timer/counter for control applications (`samd51.tcc`;
//! DS60001507N §49), as a counter.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `RESOLUTION`, `PRESCALER` (10:8), … |
//! | `0x04`, `0x05` | `CTRLBCLR`, `CTRLBSET`: `DIR`, `LUPD`, `ONESHOT`, `IDXCMD`, `CMD` (7:5) |
//! | `0x08` | `SYNCBUSY`: always zero |
//! | `0x0c`…`0x20` | `FCTRLA`, `FCTRLB`, `WEXCTRL`, `DRVCTRL`, `DBGCTRL`, `EVCTRL` |
//! | `0x24`, `0x28`, `0x2c` | `INTENCLR`, `INTENSET`, `INTFLAG`: `OVF` (0), `TRG`, `CNT`, `ERR`, `UFS`, `DFS`, faults, `MC0-5` (21:16) |
//! | `0x30` | `STATUS`: `STOP`, `PERBUFV`, `CCBUFV0-5`, … |
//! | `0x34` | `COUNT` |
//! | `0x38`, `0x3c` | `PATT`, `WAVE` (`WAVEGEN` 2:0) |
//! | `0x40`, `0x44 + 4n` | `PER` (reset all ones), `CCn` |
//! | `0x64`, `0x6c`, `0x70 + 4n` | `PATTBUF`, `PERBUF`, `CCBUFn` |
//!
//! The counter is `width` bits (24 on TCC0 and TCC1, 16 on the rest) with
//! `cc` compare channels, on `GCLK_TCCx` (the object's `clock`) divided by
//! `PRESCALER` (1, 2, 4, 8, 16, 64, 256, 1024). It counts as the TC does
//! (see [`tc`](super::tc)): from zero to `TOP` — `PER`, or `CC0` in match
//! frequency (`WAVEGEN` 1) — and round with `OVF`, down with `DIR`; `MCn` is
//! set when the counter reaches `CCn`; `ONESHOT` stops at the overflow;
//! `PERBUF`/`CCBUFn` are applied at the overflow unless `LUPD`, and by the
//! `UPDATE` command; `RETRIGGER` and `STOP` act as on the TC. Lazily
//! advanced, an enabled interrupt's flag being the only event.
//!
//! **Not modelled**: the waveform outputs and every PWM feature built on
//! them (dual slope, dead time, pattern generation, output matrix, the
//! fault inputs and recoverable faults, dithering), capture, the event
//! inputs and outputs, and the DMA requests. Those registers are storage.
//!
//! The interrupt lines are `other` (every flag but the matches) and `mc0`…
//! `mc5`, as the NVIC table gives each TCC (TCC0_OTHER, TCC0_MC0…).
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/tcc.h` and the counter sizes from `instance/tcc*.h`
//! (Apache-2.0, © Microchip Technology Inc.). No emulator source of any
//! licence was consulted.

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "samd51.tcc";
const STATE_VERSION: u32 = 1;

/// The most compare channels a TCC has.
pub const MAX_CC: usize = 6;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CTRLA_MASK: u32 = 0x3f80_ff7f;

const DIR: u32 = 1 << 0;
const LUPD: u32 = 1 << 1;
const ONESHOT: u32 = 1 << 2;

const OVF: u32 = 1 << 0;
const MC0: u32 = 1 << 16;
const INT_MASK: u32 = 0x003f_fc0f;

const STOP: u32 = 1 << 0;
const PERBUFV: u32 = 1 << 7;
const CCBUFV0: u32 = 1 << 16;

const PRESCALE: [u64; 8] = [1, 2, 4, 8, 16, 64, 256, 1024];

const IRQS: [&str; 7] = ["other", "mc0", "mc1", "mc2", "mc3", "mc4", "mc5"];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    regs: [u32; 6], // FCTRLA, FCTRLB, WEXCTRL, DRVCTRL, DBGCTRL, EVCTRL
    inten: u32,
    flag: u32,
    status: u32,
    count: u32,
    patt: u32,
    wave: u32,
    per: u32,
    cc: [u32; MAX_CC],
    pattbuf: u32,
    perbuf: u32,
    ccbuf: [u32; MAX_CC],
    sub: u64,
    tick: u64,
}

impl State {
    fn fresh(tick: u64, max: u32) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            regs: [0; 6],
            inten: 0,
            flag: 0,
            status: STOP,
            count: 0,
            patt: 0,
            wave: 0,
            per: max,
            cc: [0; MAX_CC],
            pattbuf: 0,
            perbuf: max,
            ccbuf: [0; MAX_CC],
            sub: 0,
            tick,
        }
    }

    fn top(&self, max: u32) -> u32 {
        if self.wave & 7 == 1 { self.cc[0] & max } else { self.per & max }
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

    fn counts_to_wrap(&self, max: u32) -> u64 {
        let (c, top) = (u64::from(self.count), u64::from(self.top(max)));
        if self.down() {
            c + 1
        } else if c <= top {
            top - c + 1
        } else {
            u64::from(max) - c + 1
        }
    }

    fn counts_to_value(&self, v: u32, max: u32) -> Option<u64> {
        let (c, v, top) = (u64::from(self.count), u64::from(v & max), u64::from(self.top(max)));
        let wrap = self.counts_to_wrap(max);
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

    fn update(&mut self, ccs: usize) {
        for i in 0..ccs {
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

    fn wrap(&mut self, ccs: usize, max: u32) {
        self.flag |= OVF;
        if self.ctrlb & LUPD == 0 {
            self.update(ccs);
        }
        self.count = if self.down() { self.top(max) } else { 0 };
        if self.ctrlb & ONESHOT != 0 {
            self.status |= STOP;
        }
    }

    fn run(&mut self, mut n: u64, ccs: usize, max: u32) {
        while n > 0 && self.counting() {
            let wrap = self.counts_to_wrap(max);
            for i in 0..ccs {
                if self.counts_to_value(self.cc[i], max).is_some_and(|d| d <= n.min(wrap)) {
                    self.flag |= MC0 << i;
                }
            }
            if n < wrap {
                let c = u64::from(self.count);
                self.count = if self.down() { c - n } else { c + n } as u32;
                return;
            }
            n -= wrap;
            self.wrap(ccs, max);
            let period = u64::from(self.top(max)) + 1;
            if n > period && self.counting() {
                let periods = (n - 1) / period;
                n -= periods * period;
                for i in 0..ccs {
                    if self.cc[i] & max <= self.top(max) {
                        self.flag |= MC0 << i;
                    }
                }
            }
        }
    }

    fn counts_to_event(&self, ccs: usize, max: u32) -> Option<u64> {
        let armed = self.inten & !self.flag;
        let mut best: Option<u64> = None;
        let mut take = |d: u64| best = Some(best.map_or(d, |b| b.min(d)));
        if armed & OVF != 0 {
            take(self.counts_to_wrap(max));
        }
        for i in 0..ccs {
            if armed & (MC0 << i) != 0 {
                match self.counts_to_value(self.cc[i], max) {
                    Some(d) => take(d),
                    None => take(self.counts_to_wrap(max)),
                }
            }
        }
        best
    }

    fn command(&mut self, cmd: u32, ccs: usize, max: u32) {
        match cmd {
            1 => {
                if self.status & STOP == 0 {
                    self.count = if self.down() { self.top(max) } else { 0 };
                }
                self.status &= !STOP;
                self.sub = 0;
            }
            2 => {
                self.status |= STOP;
                self.count = if self.down() { self.top(max) } else { 0 };
            }
            3 => self.update(ccs),
            _ => {}
        }
    }
}

/// A SAM D5x TCC.
#[derive(Debug)]
pub struct Tcc {
    ccs: usize,
    max: u32,
    state: Mutex<State>,
}

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00..=0x03 => (0, 0x00, 4),
        0x04 => (1, 0x04, 1),
        0x05 => (2, 0x05, 1),
        0x08..=0x0b => (3, 0x08, 4),
        0x0c..=0x0f => (4, 0x0c, 4),
        0x10..=0x13 => (5, 0x10, 4),
        0x14..=0x17 => (6, 0x14, 4),
        0x18..=0x1b => (7, 0x18, 4),
        0x1e => (8, 0x1e, 1),
        0x20..=0x23 => (9, 0x20, 4),
        0x24..=0x27 => (10, 0x24, 4),
        0x28..=0x2b => (11, 0x28, 4),
        0x2c..=0x2f => (12, 0x2c, 4),
        0x30..=0x33 => (13, 0x30, 4),
        0x34..=0x37 => (14, 0x34, 4),
        0x38 | 0x39 => (15, 0x38, 2),
        0x3c..=0x3f => (16, 0x3c, 4),
        0x40..=0x43 => (17, 0x40, 4),
        0x44..=0x5b => {
            let n = (at - 0x44) / 4;
            (0x20 + n, 0x44 + 4 * n, 4)
        }
        0x64 | 0x65 => (18, 0x64, 2),
        0x6c..=0x6f => (19, 0x6c, 4),
        0x70..=0x87 => {
            let n = (at - 0x70) / 4;
            (0x30 + n, 0x70 + 4 * n, 4)
        }
        _ => return None,
    })
}

impl Peripheral for Tcc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG, STATUS, PATT, WAVE, PER, CCx, PATTBUF, PERBUF and
        // CCBUFx; COUNT stays protected (§49.5.8).
        periph::exempt_ranges(offset, &[(0x2c, 0x34), (0x38, 0x5c), (0x64, 0x68), (0x6c, 0x88)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        let ccs = self.ccs as u32;
        read_regs(offset, mask, layout, |id| match id {
            0 => s.ctrla,
            1 | 2 => s.ctrlb,
            4..=7 => s.regs[(id - 4) as usize],
            8 => s.regs[4],
            9 => s.regs[5],
            10 | 11 => s.inten,
            12 => s.flag,
            13 => s.status,
            14 => s.count,
            15 => s.patt,
            16 => s.wave,
            17 => s.per,
            18 => s.pattbuf,
            19 => s.perbuf,
            i if (0x20..0x20 + ccs).contains(&i) => s.cc[(i - 0x20) as usize],
            i if (0x30..0x30 + ccs).contains(&i) => s.ccbuf[(i - 0x30) as usize],
            _ => 0,
        })
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let (ccs, max) = (self.ccs, self.max);
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0 => {
                if v & SWRST != 0 {
                    *s = State::fresh(s.tick, max);
                    return;
                }
                let was = s.ctrla & ENABLE != 0;
                let writable = if was { ENABLE } else { CTRLA_MASK };
                s.ctrla = merge(s.ctrla, v, m & writable) & CTRLA_MASK;
                let now = s.ctrla & ENABLE != 0;
                if now && !was {
                    s.status &= !STOP;
                    s.sub = 0;
                } else if was && !now {
                    s.status |= STOP;
                }
            }
            1 => {
                s.ctrlb &= !(v & 0x1f);
                s.command(v >> 5 & 7, ccs, max);
            }
            2 => {
                s.ctrlb |= v & 0x1f;
                s.command(v >> 5 & 7, ccs, max);
            }
            4..=7 => {
                let i = (id - 4) as usize;
                s.regs[i] = merge(s.regs[i], v, m);
            }
            8 => s.regs[4] = v & 1,
            9 => s.regs[5] = merge(s.regs[5], v, m),
            10 => s.inten &= !v,
            11 => s.inten |= v & INT_MASK,
            12 => s.flag &= !v,
            13 => s.status &= !(v & 0x003f_f0bc),
            14 => {
                s.count = merge(s.count, v, m) & max;
                s.sub = 0;
            }
            15 => s.patt = merge(s.patt, v, m),
            16 => s.wave = merge(s.wave, v, m),
            17 => s.per = merge(s.per, v, m) & max,
            18 => s.pattbuf = merge(s.pattbuf, v, m),
            19 => {
                s.perbuf = merge(s.perbuf, v, m) & max;
                s.status |= PERBUFV;
            }
            i if (0x20..0x20 + ccs as u32).contains(&i) => {
                let n = (i - 0x20) as usize;
                s.cc[n] = merge(s.cc[n], v, m) & max;
            }
            i if (0x30..0x30 + ccs as u32).contains(&i) => {
                let n = (i - 0x30) as usize;
                s.ccbuf[n] = merge(s.ccbuf[n], v, m) & max;
                s.status |= CCBUFV0 << n;
            }
            _ => {}
        });
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &IRQS
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        let p = s.flag & s.inten;
        u32::from(p & 0xffff != 0) | (p >> 16 & 0x3f) << 1
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick, self.max);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.ctrla, s.ctrlb, s.inten, s.flag, s.status, s.count, s.patt, s.wave, s.per, s.pattbuf,
            s.perbuf,
        ] {
            w.write_u32(v)?;
        }
        for v in s.regs.iter().chain(&s.cc).chain(&s.ccbuf) {
            w.write_u32(*v)?;
        }
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let max = self.max;
        let mut s = State::fresh(0, max);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.ctrlb = r.read_u32()? & 0x1f;
        s.inten = r.read_u32()? & INT_MASK;
        s.flag = r.read_u32()? & INT_MASK;
        s.status = r.read_u32()?;
        s.count = r.read_u32()? & max;
        s.patt = r.read_u32()?;
        s.wave = r.read_u32()?;
        s.per = r.read_u32()? & max;
        s.pattbuf = r.read_u32()?;
        s.perbuf = r.read_u32()? & max;
        let mut words = [0u32; 6 + 2 * MAX_CC];
        for w in &mut words {
            *w = r.read_u32()?;
        }
        s.regs.copy_from_slice(&words[..6]);
        s.cc.copy_from_slice(&words[6..6 + MAX_CC]);
        s.ccbuf.copy_from_slice(&words[6 + MAX_CC..]);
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
        let counts = s.counts_to_event(self.ccs, self.max)?;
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
        s.sub = total % period;
        s.tick = to;
        s.run(total / period, self.ccs, self.max);
        if !s.counting() {
            s.sub = 0;
        }
    }
}

/// The `samd51.tcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x TCC as a counter: 16 or 24 bits, PER, compare matches, overflow, buffers (no waveforms)",
    properties: &[
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the counter's bits: 24 (TCC0, TCC1) or 16 (TCC2-4, the default)",
        },
        PropertySpec {
            name: "cc",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many compare channels: 6 (TCC0), 4 (TCC1), 3 (TCC2), 2 (TCC3-4, the default)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Tcc>> {
    periph::build(props, |r, _| {
        let width = r.or_range("width", 16u64, 16..=24)?;
        let ccs = r.or_range("cc", 2u64, 1..=MAX_CC as u64)? as usize;
        let max = if width == 24 { 0x00ff_ffff } else { 0xffff };
        Ok(Tcc {
            ccs,
            max,
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, max)),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &IRQS)
        .prop(PropSchema::new("width", ValueKind::Uint).range(16, 24))
        .prop(PropSchema::new("cc", ValueKind::Uint).range(1, MAX_CC as u64))
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    #[test]
    fn per_sets_the_period_and_a_match_its_own_line() {
        let t = build(&Props::new().with("width", 24u64).with("cc", 6u64)).unwrap();
        assert_eq!(t.peek(0x40), 0x00ff_ffff, "PER resets to the counter's top");
        t.poke(0x40, 99);
        t.poke(0x44 + 4 * 2, 50); // CC2
        t.poke(0x28, OVF | MC0 << 2);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 50);
        assert_eq!(t.irq(), 1 << 3, "mc2");
        t.poke(0x2c, MC0 << 2);
        periph::run_for(&t, 50);
        assert_eq!(t.irq(), 1, "the overflow on `other`");
        assert_eq!(t.peek(0x34), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x40, 1000);
        a.poke(0x00, 2 << 8 | ENABLE);
        periph::run_for(&a, 777);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x34), a.peek(0x34));
        assert_eq!(b.current_tick(), a.current_tick());
    }
}
