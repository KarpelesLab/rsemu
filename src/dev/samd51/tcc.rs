//! The SAM D5x timer/counter for control applications (`samd51.tcc`;
//! DS60001507N §49).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `RESOLUTION`, `PRESCALER` (10:8), `CPTENx` (29:24), … |
//! | `0x04`, `0x05` | `CTRLBCLR`, `CTRLBSET`: `DIR`, `LUPD`, `ONESHOT`, `IDXCMD`, `CMD` (7:5) |
//! | `0x08` | `SYNCBUSY`: always zero |
//! | `0x0c`, `0x10` | `FCTRLA`, `FCTRLB`: storage |
//! | `0x14` | `WEXCTRL`: `OTMX` (1:0), `DTIENx` (11:8), `DTLS` (23:16), `DTHS` (31:24) |
//! | `0x18` | `DRVCTRL`: `NREx` (7:0), `NRVx` (15:8), `INVENx` (23:16), `FILTERVALn` |
//! | `0x1e`, `0x20` | `DBGCTRL`, `EVCTRL`: `EVACT0` (2:0), `EVACT1` (5:3), `CNTSEL` (7:6), `OVFEO`, `TRGEO`, `CNTEO`, `TCINVx`, `TCEIx`, `MCEIx` (21:16), `MCEOx` (29:24) |
//! | `0x24`, `0x28`, `0x2c` | `INTENCLR`, `INTENSET`, `INTFLAG`: `OVF` (0), `TRG`, `CNT`, `ERR`, `UFS`, `DFS`, faults, `MC0-5` (21:16) |
//! | `0x30` | `STATUS`: `STOP`, `FAULTxIN`, `FAULTx`, `PERBUFV`, `PATTBUFV`, `CCBUFV0-5`, `CMP0-5` |
//! | `0x34` | `COUNT` |
//! | `0x38`, `0x3c` | `PATT` (`PGEx`, `PGVx`), `WAVE` (`WAVEGEN` 2:0, `CIPEREN`, `CICCENx`, `POLx` 21:16, `SWAPx` 27:24) |
//! | `0x40`, `0x44 + 4n` | `PER` (reset all ones), `CCn` |
//! | `0x64`, `0x6c`, `0x70 + 4n` | `PATTBUF`, `PERBUF`, `CCBUFn` |
//!
//! The counter is `width` bits (24 on TCC0 and TCC1, 16 on the rest) with
//! `cc` compare channels and `wo` waveform outputs, on `GCLK_TCCx` (the
//! object's `clock`) divided by `PRESCALER` (1, 2, 4, 8, 16, 64, 256, 1024).
//!
//! # Counting (§49.6.2.4)
//!
//! Single slope — `NFRQ`, `MFRQ`, `NPWM` — counts as the TC does (see
//! [`counter`](super::counter)): from zero to `TOP` — `PER`, or `CC0` in
//! `MFRQ` — and round with `OVF`, down with `DIR`. Dual slope — `DSCRITICAL`,
//! `DSBOTTOM`, `DSBOTH`, `DSTOP` — counts from ZERO up to `PER` and back down,
//! `CTRLB.DIR` following the ramp; `OVF` rises at ZERO, at TOP or at both as
//! Table 49-2 says. `MCn` is set when the counter reaches `CCn` (on both
//! ramps of a dual slope — the `CCx[MSB]` ramp selection is not modelled).
//! The UPDATE condition — the wrap of a single slope, ZERO of a dual one, and
//! TOP too in `DSBOTH` with a circular buffer on — copies `PERBUF`, `CCBUFn`
//! and `PATTBUF` in unless `LUPD`, or swaps a register with its buffer when
//! `CIPEREN`/`CICCENn` is set (§49.6.3.2). `ONESHOT` stops at the overflow.
//! `RETRIGGER` restarts (setting `TRG`), or resumes a stopped counter;
//! `STOP` stops, keeping `COUNT`; `UPDATE` forces the update.
//!
//! `CNT` (the flag and the event) rises at the start of each cycle, or with
//! `CNTSEL = END` when the counter reaches TOP (ZERO, counting a single slope
//! down); `BETWEEN` and `BOUNDARY` act as `BEGIN`.
//!
//! # Waveforms (§49.6.2.5, §49.6.3.8)
//!
//! Each compare channel's waveform generator gives `NFRQ`'s toggle at each
//! `CCx` match (`MFRQ`: `WO[0]` at each update), starting at `POLx`; a
//! single slope's PWM, set at the start of a cycle and cleared at the match
//! (counting down, set at the match and cleared at ZERO); a dual slope's,
//! set at the match counting up and cleared at it counting down —
//! `DSCRITICAL` taking the down-ramp match from `CC(x + cc/2)` — each
//! inverted by `POLx` (Table 49-3). `STATUS.CMPx` reads it. Then the
//! waveform extension, on the TCCs that have it:
//!
//! 1. **OTMX** distributes the channels over the outputs as Table 49-4 says
//!    (`otmx = true`).
//! 2. **Dead time** (`dti = true`, slices 0-3 with `DTIENx`): `WO[x]` is the
//!    low side, high `DTLS` clock cycles after `OTMX[x]` rises; `WO[x+wo/2]`
//!    the high side, high `DTHS` cycles after it falls. Both are low in
//!    between.
//! 3. **SWAP** (`SWAPx`, with `dti`) exchanges the slice's pair.
//! 4. **Pattern** (`PGEx`/`PGVx`, with `dti`): a `PGEx` output is `PGVx`.
//! 5. `INVENx` inverts.
//! 6. In the non-recoverable state — stopped (by `STOP`, a one-shot or the
//!    disable, not by a pause) or faulted — an output with `NREx` is `NRVx`.
//!
//! The outputs `wo0`…`wo7` carry `WO[x]`; a board wires them to the PORT's
//! peripheral-function inputs. An edge — and a dead-time expiry — is an
//! event of the lazy scheduler, at its exact tick, only while an output is
//! wired.
//!
//! # Events (§49.6.5.3)
//!
//! The generators `ev-ovf`, `ev-trg`, `ev-cnt` and `ev-mc0`…`ev-mc5` pulse
//! on each overflow, retrigger, counter event and match or capture whose
//! `xxEO` is set, scheduled only while wired. The users are `ev0` and `ev1`
//! (`TCCx_EV0/1`) and `mcev0`…`mcev5` (`TCCx_MCx`). With `TCEIx`, the active
//! edge of `EVx` is its rising edge, or falling with `TCINVx`:
//!
//! | `EVACT0` | | `EVACT1` | |
//! | --- | --- | --- | --- |
//! | `RETRIGGER` | restart; enabling does not start | `RETRIGGER` | restart; enabling does not start |
//! | `COUNTEV` | count one, instead of the clock | `DIR` | the event's level is `DIR` |
//! | `START` | start a stopped counter; enabling does not start | `STOP` | pause: stop, keeping the waveforms |
//! | `INC` | count one up, instead of the clock | `DEC` | count one down |
//! | `COUNT` | count the clock while the event is active | `PPW` | period into `CC0` and restart; pulse width into `CC1` on the other edge |
//! | `STAMP` | capture `COUNT` into the capture channels | `PWP` | the same into `CC1` and `CC0` |
//! | `FAULT` | non-recoverable fault 0 | `FAULT` | non-recoverable fault 1 |
//!
//! A fault stops the counter and sets `FAULTx` (status and flag); writing
//! `FAULTx` clears it once `FAULTxIN` is low, and counting resumes. A
//! rising edge on `mcevx` with `MCEIx` captures into a channel with
//! `CPTENx`. A capture stores `COUNT` in `CCx` and sets `MCx`, or sets `ERR`
//! while `MCx` is still set; the `CCBUFx` capture FIFO is not modelled.
//!
//! **Not modelled**: recoverable faults (`FCTRLA`/`FCTRLB` are storage, and
//! a match-channel event in compare mode does nothing), dithering
//! (`RESOLUTION`), the ramp modes (`WAVE.RAMP`), the non-recoverable fault
//! filters, the debug fault state, host/client synchronisation (`MSYNC`) and
//! the DMA requests.
//!
//! The interrupt lines are `other` (every flag but the matches) and `mc0`…
//! `mc5`, as the NVIC table gives each TCC (TCC0_OTHER, TCC0_MC0…).
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/tcc.h`, and the counter sizes, channel and output counts
//! and extension features from `instance/tcc*.h` (Apache-2.0, © Microchip
//! Technology Inc.). No emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::counter::{Edge, Slope};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.tcc";
const STATE_VERSION: u32 = 2;

/// The most compare channels a TCC has.
pub const MAX_CC: usize = 6;
/// The most waveform outputs a TCC has.
pub const MAX_WO: usize = 8;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CTRLA_MASK: u32 = 0x3f80_ff7f;

const DIR: u32 = 1 << 0;
const LUPD: u32 = 1 << 1;
const ONESHOT: u32 = 1 << 2;

const OVF: u32 = 1 << 0;
const TRG: u32 = 1 << 1;
const CNT: u32 = 1 << 2;
const ERR: u32 = 1 << 3;
const FAULT0: u32 = 1 << 14;
const MC0: u32 = 1 << 16;
const INT_MASK: u32 = 0x003f_fc0f;

const STOP: u32 = 1 << 0;
const PATTBUFV: u32 = 1 << 5;
const PERBUFV: u32 = 1 << 7;
const FAULT0IN: u32 = 1 << 10;
const S_FAULT0: u32 = 1 << 14;
const CCBUFV0: u32 = 1 << 16;
const CMP0: u32 = 1 << 24;
/// `STATUS` bits a written one clears.
const STATUS_W1C: u32 = 0x003f_00ac;

const WEXCTRL_MASK: u32 = 0xffff_0f03;
const EVCTRL_MASK: u32 = 0x3f3f_f7ff;
const WAVE_MASK: u32 = 0x0f3f_0fb7;
const OVFEO: u32 = 1 << 8;
const TRGEO: u32 = 1 << 9;
const CNTEO: u32 = 1 << 10;
const TCINV0: u32 = 1 << 12;
const TCEI0: u32 = 1 << 14;
const MCEI0: u32 = 1 << 16;
const MCEO0: u32 = 1 << 24;

const CNTSEL_END: u32 = 1;

const NFRQ: u32 = 0;
const MFRQ: u32 = 1;
#[cfg(test)]
const NPWM: u32 = 2;
const DSCRITICAL: u32 = 4;
const DSBOTTOM: u32 = 5;
const DSBOTH: u32 = 6;
const DSTOP: u32 = 7;

// EVACT0 and EVACT1.
const EV_RETRIGGER: u32 = 1;
const EV0_COUNTEV: u32 = 2;
const EV0_START: u32 = 3;
const EV0_INC: u32 = 4;
const EV0_COUNT: u32 = 5;
const EV0_STAMP: u32 = 6;
const EV1_DIR: u32 = 2;
const EV1_STOP: u32 = 3;
const EV1_DEC: u32 = 4;
const EV1_PPW: u32 = 5;
const EV1_PWP: u32 = 6;
const EV_FAULT: u32 = 7;

const PRESCALE: [u64; 8] = [1, 2, 4, 8, 16, 64, 256, 1024];

const IRQS: [&str; 7] = ["other", "mc0", "mc1", "mc2", "mc3", "mc4", "mc5"];

/// The outputs besides the interrupts, by line.
const OUTPUTS: [&str; 17] = [
    "ev-ovf", "ev-trg", "ev-cnt", "ev-mc0", "ev-mc1", "ev-mc2", "ev-mc3", "ev-mc4", "ev-mc5", "wo0",
    "wo1", "wo2", "wo3", "wo4", "wo5", "wo6", "wo7",
];
const L_EV_OVF: u32 = 0;
const L_EV_TRG: u32 = 1;
const L_EV_CNT: u32 = 2;
const L_EV_MC0: u32 = 3;
const L_WO0: u32 = 9;
const LISTEN_WO: u32 = 0xff << L_WO0;

/// What a TCC instance has, from its `instance/tccN.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Shape {
    ccs: usize,
    wos: usize,
    max: u32,
    otmx: bool,
    /// Dead-time insertion, and with it SWAP and the pattern generator.
    dti: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    fctrl: [u32; 2],
    wexctrl: u32,
    drvctrl: u32,
    dbgctrl: u32,
    evctrl: u32,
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
    /// The `NFRQ`/`MFRQ` waveform levels, bit *x* for channel *x*.
    toggle: u32,
    /// The levels of the `ev0`, `ev1` and `mcevx` inputs, bits 0, 1, 2+x.
    ev_in: u32,
    /// Stopped by an `EVACT1 = STOP` pause, not into the non-recoverable
    /// state.
    paused: bool,
    /// Each dead-time slice's input as last seen, and the tick it changed.
    dti_in: u32,
    dti_at: [u64; 4],
    sub: u64,
    tick: u64,
}

impl State {
    fn fresh(tick: u64, max: u32) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            fctrl: [0; 2],
            wexctrl: 0,
            drvctrl: 0,
            dbgctrl: 0,
            evctrl: 0,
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
            toggle: 0,
            ev_in: 0,
            paused: false,
            dti_in: 0,
            dti_at: [0; 4],
            sub: 0,
            tick,
        }
    }

    fn wavegen(&self) -> u32 {
        self.wave & 7
    }

    fn dual(&self) -> bool {
        self.wavegen() >= DSCRITICAL
    }

    fn top(&self, max: u32) -> u32 {
        if self.wavegen() == MFRQ { self.cc[0] & max } else { self.per & max }
    }

    fn slope(&self, max: u32) -> Slope {
        Slope {
            top: u64::from(self.top(max)),
            max: u64::from(max),
            dual: self.dual(),
        }
    }

    fn down(&self) -> bool {
        self.ctrlb & DIR != 0
    }

    fn evact(&self, i: u32) -> u32 {
        self.evctrl >> (3 * i) & 7
    }

    fn ev_on(&self, i: u32) -> bool {
        self.evctrl & (TCEI0 << i) != 0
    }

    /// Whether event input `i` is at its active level.
    fn ev_active(&self, i: u32) -> bool {
        (self.ev_in >> i & 1 != 0) != (self.evctrl & (TCINV0 << i) != 0)
    }

    fn faulted(&self) -> bool {
        self.status & (S_FAULT0 | S_FAULT0 << 1) != 0
    }

    fn counting(&self) -> bool {
        self.ctrla & ENABLE != 0 && self.status & STOP == 0 && !self.faulted()
    }

    /// Counting on the prescaled clock.
    fn clocked(&self) -> bool {
        if !self.counting() {
            return false;
        }
        if self.ev_on(0) {
            match self.evact(0) {
                EV0_COUNTEV | EV0_INC => return false,
                EV0_COUNT => return self.ev_active(0),
                _ => {}
            }
        }
        true
    }

    fn period(&self) -> u64 {
        PRESCALE[(self.ctrla >> 8 & 7) as usize]
    }

    fn capture(&self, x: usize) -> bool {
        self.ctrla >> (24 + x) & 1 != 0
    }

    fn bottom(&self, max: u32) -> u32 {
        if self.down() && !self.dual() { self.top(max) } else { 0 }
    }

    /// Turn a dual slope standing at an end.
    fn normalise(&mut self, max: u32) {
        let slope = self.slope(max);
        let down = slope.settle(u64::from(self.count), self.down());
        self.ctrlb = self.ctrlb & !DIR | u32::from(down);
    }

    fn circular(&self) -> bool {
        self.wave & 0x0f80 != 0
    }

    fn update(&mut self, shape: &Shape) {
        for x in 0..shape.ccs {
            if x < 4 && self.wave >> (8 + x) & 1 != 0 {
                core::mem::swap(&mut self.cc[x], &mut self.ccbuf[x]);
            } else if self.status & (CCBUFV0 << x) != 0 {
                self.cc[x] = self.ccbuf[x];
            }
            self.status &= !(CCBUFV0 << x);
        }
        if self.wave >> 7 & 1 != 0 {
            core::mem::swap(&mut self.per, &mut self.perbuf);
        } else if self.status & PERBUFV != 0 {
            self.per = self.perbuf;
        }
        if self.status & PATTBUFV != 0 {
            self.patt = self.pattbuf;
        }
        self.status &= !(PERBUFV | PATTBUFV);
    }

    /// What the edge the counter just landed on does; the events it raised.
    fn at_edge(&mut self, edge: Edge, shape: &Shape) -> u32 {
        let wave = self.wavegen();
        let (ovf, update, begin) = match edge {
            Edge::None => return 0,
            Edge::Wrap => (true, true, true),
            Edge::Top => (
                wave == DSTOP || wave == DSBOTH,
                wave == DSBOTH && self.circular(),
                false,
            ),
            Edge::Zero => (wave != DSTOP, true, true),
        };
        let mut ev = 0;
        if ovf {
            self.flag |= OVF;
            ev |= OVF;
        }
        if update && self.ctrlb & LUPD == 0 {
            self.update(shape);
            if edge == Edge::Wrap && self.down() {
                self.count = self.top(shape.max);
            }
        }
        if wave == MFRQ && edge == Edge::Wrap {
            self.toggle ^= 1;
        }
        if begin && self.evctrl >> 6 & 3 != CNTSEL_END {
            self.flag |= CNT;
            ev |= CNT;
        }
        if ovf && self.ctrlb & ONESHOT != 0 {
            self.status |= STOP;
        }
        ev
    }

    /// The value `CNTSEL = END` fires on.
    fn end_value(&self, max: u32) -> u32 {
        if self.dual() || !self.down() { self.top(max) } else { 0 }
    }

    /// Move the counter on by `n` counts, setting every flag they pass; the
    /// events on the last count.
    fn run(&mut self, mut n: u64, shape: &Shape) -> u32 {
        let max = shape.max;
        let mut last = 0;
        while n > 0 && self.counting() {
            let slope = self.slope(max);
            let (c, down) = (u64::from(self.count), self.down());
            let d = n.min(slope.edge(c, down));
            let mut ev = 0;
            let wave = self.wavegen();
            for x in 0..shape.ccs {
                if self.capture(x) {
                    continue;
                }
                if let Some(k) = slope.dist(c, down, u64::from(self.cc[x] & max))
                    && k <= d
                {
                    self.flag |= MC0 << x;
                    if wave == NFRQ || (wave == MFRQ && x != 0) {
                        self.toggle ^= 1 << x;
                    }
                    if k == d {
                        ev |= MC0 << x;
                    }
                }
            }
            if self.evctrl >> 6 & 3 == CNTSEL_END
                && let Some(k) = slope.dist(c, down, u64::from(self.end_value(max)))
                && k <= d
            {
                self.flag |= CNT;
                if k == d {
                    ev |= CNT;
                }
            }
            let (to, dir, edge) = slope.go(c, down, d);
            self.count = to as u32;
            self.ctrlb = self.ctrlb & !DIR | u32::from(dir);
            ev |= self.at_edge(edge, shape);
            n -= d;
            if edge != Edge::None {
                // Whole pairs of cycles at once: every one is the same from
                // here, and an even number leaves each toggle and circular
                // buffer where it was.
                let cycle = 2 * self.slope(max).cycle();
                if n > cycle && self.counting() && self.ctrlb & ONESHOT == 0 {
                    n -= n / cycle * cycle;
                    if wave != DSTOP || self.wavegen() == DSTOP {
                        self.flag |= OVF | CNT;
                    }
                    for x in 0..shape.ccs {
                        if !self.capture(x) && self.cc[x] & max <= self.top(max) {
                            self.flag |= MC0 << x;
                        }
                    }
                }
            }
            if n == 0 {
                last = ev;
            }
        }
        last
    }

    fn watched(&self, listen: u32, ccs: usize) -> u32 {
        let mc_mask = ((1u32 << ccs) - 1) << 16;
        let mut w = self.inten & !self.flag & (OVF | CNT | mc_mask);
        let on = |eo: u32, line: u32| self.evctrl & eo != 0 && listen >> line & 1 != 0;
        if on(OVFEO, L_EV_OVF) {
            w |= OVF;
        }
        if on(CNTEO, L_EV_CNT) {
            w |= CNT;
        }
        for x in 0..ccs as u32 {
            if on(MCEO0 << x, L_EV_MC0 + x) {
                w |= MC0 << x;
            }
        }
        w
    }

    fn counts_to_point(&self, listen: u32, shape: &Shape) -> Option<u64> {
        let watch = self.watched(listen, shape.ccs);
        let wave = listen & LISTEN_WO != 0;
        if watch == 0 && !wave {
            return None;
        }
        let max = shape.max;
        let slope = self.slope(max);
        let (c, down) = (u64::from(self.count), self.down());
        let mut best = slope.edge(c, down);
        let mut take = |v: u32| {
            if let Some(d) = slope.dist(c, down, u64::from(v & max)) {
                best = best.min(d);
            }
        };
        for (x, &cc) in self.cc.iter().enumerate().take(shape.ccs) {
            if wave || watch & (MC0 << x) != 0 {
                take(cc);
            }
        }
        if watch & CNT != 0 && self.evctrl >> 6 & 3 == CNTSEL_END {
            take(self.end_value(max));
        }
        if wave {
            take(0);
            take(self.top(max));
        }
        Some(best)
    }

    /// Channel `x`'s waveform generator output, `POLx` applied.
    fn wg(&self, x: usize, shape: &Shape) -> bool {
        if self.ctrla & ENABLE == 0 || self.capture(x) {
            return false;
        }
        let pol = self.wave >> (16 + x) & 1 != 0;
        let c = self.count;
        let max = shape.max;
        match self.wavegen() {
            NFRQ | MFRQ => self.toggle >> x & 1 != 0,
            DSCRITICAL | DSBOTTOM | DSBOTH | DSTOP => {
                let critical = self.wavegen() == DSCRITICAL && x < shape.ccs / 2;
                let up_cc = self.cc[x] & max;
                let down_cc = if critical { self.cc[x + shape.ccs / 2] & max } else { up_cc };
                let level = if self.down() { c > down_cc } else { c >= up_cc };
                level != pol
            }
            _ => {
                let cc = self.cc[x] & max;
                let level = if self.down() { c != 0 && c <= cc } else { c < cc };
                level != pol
            }
        }
    }

    /// The output matrix: which channel output `i` takes (Table 49-4).
    fn otmx(&self, i: usize, shape: &Shape) -> usize {
        let mode = if shape.otmx { self.wexctrl & 3 } else { 0 };
        match mode {
            1 => i % (shape.ccs / 2).max(1),
            2 => 0,
            3 => usize::from(i != 0).min(shape.ccs - 1),
            _ => i % shape.ccs,
        }
    }

    /// Note each dead-time slice whose input changed, at the present tick.
    fn track_dti(&mut self, shape: &Shape) {
        if !shape.dti {
            return;
        }
        for x in 0..(shape.wos / 2).min(4) {
            let now = u32::from(self.wg(self.otmx(x, shape), shape));
            if self.dti_in >> x & 1 != now {
                self.dti_in ^= 1 << x;
                self.dti_at[x] = self.tick;
            }
        }
    }

    /// Clock cycles of dead time after slice `x`'s input went to `high`.
    fn dead_time(&self, high: bool) -> u64 {
        u64::from(if high { self.wexctrl >> 16 & 0xff } else { self.wexctrl >> 24 })
    }

    /// The tick the next dead time ends at, if one is running.
    fn dti_next(&self, shape: &Shape) -> Option<u64> {
        if !shape.dti {
            return None;
        }
        (0..(shape.wos / 2).min(4))
            .filter(|&x| self.wexctrl >> (8 + x) & 1 != 0)
            .map(|x| self.dti_at[x] + self.dead_time(self.dti_in >> x & 1 != 0))
            .filter(|&at| at > self.tick)
            .min()
    }

    fn nonrecoverable(&self) -> bool {
        (self.status & STOP != 0 && !self.paused) || self.faulted()
    }

    /// `WO[0]`…`WO[wo-1]`, bit *i* for output *i*.
    fn outputs(&self, shape: &Shape) -> u32 {
        let n = shape.wos;
        let half = n / 2;
        let mut o = 0u32;
        for i in 0..n {
            o |= u32::from(self.wg(self.otmx(i, shape), shape)) << i;
        }
        if shape.dti {
            for x in 0..half.min(4) {
                if self.wexctrl >> (8 + x) & 1 != 0 {
                    let high = self.dti_in >> x & 1 != 0;
                    let done = self.tick >= self.dti_at[x] + self.dead_time(high);
                    let ls = high && done;
                    let hs = !high && done;
                    o = o & !(1 << x | 1 << (x + half)) | u32::from(ls) << x | u32::from(hs) << (x + half);
                }
                if self.wave >> (24 + x) & 1 != 0 {
                    let (a, b) = (o >> x & 1, o >> (x + half) & 1);
                    o = o & !(1 << x | 1 << (x + half)) | b << x | a << (x + half);
                }
            }
            let pge = self.patt & 0xff;
            o = o & !pge | (self.patt >> 8) & pge;
        }
        o ^= self.drvctrl >> 16 & 0xff;
        if self.nonrecoverable() {
            let nre = self.drvctrl & 0xff;
            o = o & !nre | (self.drvctrl >> 8) & nre;
        }
        o & ((1u32 << n) - 1)
    }

    fn retrigger(&mut self, max: u32) -> u32 {
        if self.status & STOP == 0 && !self.faulted() {
            self.count = self.bottom(max);
            self.ctrlb &= if self.dual() { !DIR } else { !0 };
        }
        self.status &= !STOP;
        self.paused = false;
        self.sub = 0;
        self.flag |= TRG;
        TRG
    }

    fn command(&mut self, cmd: u32, shape: &Shape) -> u32 {
        match cmd {
            1 => self.retrigger(shape.max),
            2 => {
                self.status |= STOP;
                self.paused = false;
                0
            }
            3 => {
                self.update(shape);
                0
            }
            _ => 0,
        }
    }

    fn capture_into(&mut self, x: usize, v: u32) -> u32 {
        if !self.capture(x) {
            return 0;
        }
        let flag = MC0 << x;
        if self.flag & flag != 0 {
            self.flag |= ERR;
            0
        } else {
            self.cc[x] = v;
            self.flag |= flag;
            flag
        }
    }

    /// Count one, up or down, as an event does; the events it raised.
    fn count_one(&mut self, down: bool, shape: &Shape) -> u32 {
        if !self.counting() {
            return 0;
        }
        let dir = self.ctrlb & DIR;
        if !self.dual() {
            self.ctrlb = self.ctrlb & !DIR | u32::from(down);
        }
        let ev = self.run(1, shape);
        if !self.dual() {
            self.ctrlb = self.ctrlb & !DIR | dir;
        }
        ev
    }

    fn fault(&mut self, i: u32) {
        self.status |= S_FAULT0 << i;
        self.flag |= FAULT0 << i;
    }

    /// Input `line` went to `level`; the events it caused.
    fn input(&mut self, line: u32, level: bool, shape: &Shape) -> u32 {
        let was = self.ev_in >> line & 1 != 0;
        if was == level {
            return 0;
        }
        self.ev_in ^= 1 << line;
        let max = shape.max;
        if line >= 2 {
            let x = (line - 2) as usize;
            if level && self.evctrl & (MCEI0 << x) != 0 {
                return self.capture_into(x, self.count);
            }
            return 0;
        }
        let i = line;
        let active = self.ev_active(i);
        self.status = self.status & !(FAULT0IN << i) | u32::from(active) << (10 + i);
        if !self.ev_on(i) || self.ctrla & ENABLE == 0 {
            return 0;
        }
        let count = self.count;
        match (i, self.evact(i)) {
            (_, EV_RETRIGGER) if active => self.retrigger(max),
            (_, EV_FAULT) if active => {
                self.fault(i);
                0
            }
            (0, EV0_COUNTEV) if active => self.count_one(self.down(), shape),
            (0, EV0_START) if active => {
                if self.status & STOP != 0 && !self.faulted() {
                    self.status &= !STOP;
                    self.paused = false;
                    self.sub = 0;
                }
                0
            }
            (0, EV0_INC) if active => self.count_one(false, shape),
            (0, EV0_STAMP) if active => {
                (0..shape.ccs).fold(0, |ev, x| ev | self.capture_into(x, count))
            }
            (1, EV1_DIR) => {
                if !self.dual() {
                    self.ctrlb = self.ctrlb & !DIR | u32::from(active);
                }
                0
            }
            (1, EV1_STOP) if active => {
                if self.status & STOP == 0 {
                    self.status |= STOP;
                    self.paused = true;
                }
                0
            }
            (1, EV1_DEC) if active => self.count_one(true, shape),
            (1, act @ (EV1_PPW | EV1_PWP)) => {
                let (period, width) = if act == EV1_PPW { (0, 1) } else { (1, 0) };
                if active {
                    let ev = self.capture_into(period, count);
                    self.count = self.bottom(max);
                    self.sub = 0;
                    ev
                } else {
                    self.capture_into(width, count)
                }
            }
            _ => 0,
        }
    }
}

/// A SAM D5x TCC.
#[derive(Debug)]
pub struct Tcc {
    shape: Shape,
    state: Mutex<State>,
    /// Which of [`OUTPUTS`] are wired: derived from the machine, never saved.
    listen: AtomicU32,
}

impl Tcc {
    fn listen(&self) -> u32 {
        self.listen.load(Ordering::Relaxed)
    }

    /// `WO[0]`…`WO[wo-1]` as they stand, for a test.
    #[must_use]
    pub fn wo(&self) -> u32 {
        self.state.lock().outputs(&self.shape)
    }

    /// Pulse the event outputs `ev` names that are on, and drive the
    /// waveform outputs.
    fn emit(&self, s: &mut State, ctx: &mut Ctx<'_>, ev: u32) {
        for (bit, eo, line) in [(OVF, OVFEO, L_EV_OVF), (TRG, TRGEO, L_EV_TRG), (CNT, CNTEO, L_EV_CNT)] {
            if ev & bit != 0 && s.evctrl & eo != 0 {
                ctx.pulse(line);
            }
        }
        for x in 0..self.shape.ccs as u32 {
            if ev & (MC0 << x) != 0 && s.evctrl & (MCEO0 << x) != 0 {
                ctx.pulse(L_EV_MC0 + x);
            }
        }
        let listen = self.listen();
        if listen & LISTEN_WO != 0 {
            s.track_dti(&self.shape);
            let o = s.outputs(&self.shape);
            for i in 0..self.shape.wos as u32 {
                if listen >> (L_WO0 + i) & 1 != 0 {
                    ctx.drive(L_WO0 + i, Level::from_bool(o >> i & 1 != 0));
                }
            }
        }
    }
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
        let shape = &self.shape;
        let ccs = shape.ccs as u32;
        read_regs(offset, mask, layout, |id| match id {
            0 => s.ctrla,
            1 | 2 => s.ctrlb,
            4 => s.fctrl[0],
            5 => s.fctrl[1],
            6 => s.wexctrl,
            7 => s.drvctrl,
            8 => s.dbgctrl,
            9 => s.evctrl,
            10 | 11 => s.inten,
            12 => s.flag,
            13 => {
                let cmp = (0..shape.ccs).fold(0, |m, x| m | u32::from(s.wg(x, shape)) << x);
                s.status | (cmp * CMP0)
            }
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

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let shape = self.shape;
        let max = shape.max;
        let ccs = shape.ccs;
        let mut ev = 0;
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0 => {
                if v & SWRST != 0 {
                    let ev_in = s.ev_in;
                    *s = State::fresh(s.tick, max);
                    s.ev_in = ev_in;
                    return;
                }
                let was = s.ctrla & ENABLE != 0;
                let writable = if was { ENABLE } else { CTRLA_MASK };
                s.ctrla = merge(s.ctrla, v, m & writable) & CTRLA_MASK;
                let now = s.ctrla & ENABLE != 0;
                if now && !was {
                    let waits = (s.ev_on(0) && matches!(s.evact(0), EV_RETRIGGER | EV0_START))
                        || (s.ev_on(1) && s.evact(1) == EV_RETRIGGER);
                    if !waits {
                        s.status &= !STOP;
                    }
                    s.paused = false;
                    s.sub = 0;
                    // NFRQ and MFRQ start at POLx (§49.6.2.5.8).
                    s.toggle = s.wave >> 16 & 0x3f;
                } else if was && !now {
                    s.status |= STOP;
                    s.paused = false;
                }
            }
            1 => {
                s.ctrlb &= !(v & 0x1f);
                ev |= s.command(v >> 5 & 7, &shape);
            }
            2 => {
                s.ctrlb |= v & 0x1f;
                ev |= s.command(v >> 5 & 7, &shape);
            }
            4 | 5 => {
                let i = (id - 4) as usize;
                s.fctrl[i] = merge(s.fctrl[i], v, m);
            }
            6 => s.wexctrl = merge(s.wexctrl, v, m) & WEXCTRL_MASK,
            7 => s.drvctrl = merge(s.drvctrl, v, m),
            8 => s.dbgctrl = v & 5,
            9 => s.evctrl = merge(s.evctrl, v, m) & EVCTRL_MASK,
            10 => s.inten &= !v,
            11 => s.inten |= v & INT_MASK,
            12 => s.flag &= !v,
            13 => {
                s.status &= !(v & STATUS_W1C);
                // A fault clears once its input has gone (§49.8.13).
                for i in 0..2 {
                    if v & (S_FAULT0 << i) != 0 && s.status & (FAULT0IN << i) == 0 {
                        s.status &= !(S_FAULT0 << i);
                    }
                }
            }
            14 => {
                s.count = merge(s.count, v, m) & max;
                s.sub = 0;
            }
            15 => s.patt = merge(s.patt, v, m) & 0xffff,
            16 => s.wave = merge(s.wave, v, m) & WAVE_MASK,
            17 => s.per = merge(s.per, v, m) & max,
            18 => {
                s.pattbuf = merge(s.pattbuf, v, m) & 0xffff;
                s.status |= PATTBUFV;
            }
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
        s.normalise(max);
        self.emit(&mut s, ctx, ev);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &IRQS
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        let p = s.flag & s.inten;
        u32::from(p & 0xffff != 0) | (p >> 16 & 0x3f) << 1
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        match port {
            "ev0" => Some(0),
            "ev1" => Some(1),
            _ => {
                let n: u32 = port.strip_prefix("mcev")?.parse().ok()?;
                ((n as usize) < self.shape.ccs && alloc::format!("mcev{n}") == port).then_some(2 + n)
            }
        }
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let mut s = self.state.lock();
        let ev = s.input(line, level.is_high(), &self.shape);
        s.normalise(self.shape.max);
        self.emit(&mut s, ctx, ev);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let listen = (0..OUTPUTS.len() as u32)
            .filter(|&l| ctx.connected(l))
            .fold(0, |m, l| m | 1 << l);
        self.listen.store(listen, Ordering::Relaxed);
        for line in L_EV_OVF..L_WO0 {
            ctx.drive(line, Level::Low);
        }
        let mut s = self.state.lock();
        self.emit(&mut s, ctx, 0);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let ev_in = s.ev_in;
        *s = State::fresh(s.tick, self.shape.max);
        s.ev_in = ev_in;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.ctrla, s.ctrlb, s.fctrl[0], s.fctrl[1], s.wexctrl, s.drvctrl, s.dbgctrl, s.evctrl,
            s.inten, s.flag, s.status, s.count, s.patt, s.wave, s.per, s.pattbuf, s.perbuf,
            s.toggle, s.ev_in, s.dti_in,
        ] {
            w.write_u32(v)?;
        }
        for v in s.cc.iter().chain(&s.ccbuf) {
            w.write_u32(*v)?;
        }
        w.write_bool(s.paused)?;
        for t in s.dti_at {
            w.write_u64(t)?;
        }
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let max = self.shape.max;
        let mut s = State::fresh(0, max);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.ctrlb = r.read_u32()? & 0x1f;
        s.fctrl = [r.read_u32()?, r.read_u32()?];
        s.wexctrl = r.read_u32()? & WEXCTRL_MASK;
        s.drvctrl = r.read_u32()?;
        s.dbgctrl = r.read_u32()? & 5;
        s.evctrl = r.read_u32()? & EVCTRL_MASK;
        s.inten = r.read_u32()? & INT_MASK;
        s.flag = r.read_u32()? & INT_MASK;
        s.status = r.read_u32()? & 0x003f_ffbf;
        s.count = r.read_u32()? & max;
        s.patt = r.read_u32()? & 0xffff;
        s.wave = r.read_u32()? & WAVE_MASK;
        s.per = r.read_u32()? & max;
        s.pattbuf = r.read_u32()? & 0xffff;
        s.perbuf = r.read_u32()? & max;
        s.toggle = r.read_u32()? & 0x3f;
        s.ev_in = r.read_u32()? & 0xff;
        s.dti_in = r.read_u32()? & 0xf;
        for v in s.cc.iter_mut() {
            *v = r.read_u32()? & max;
        }
        for v in s.ccbuf.iter_mut() {
            *v = r.read_u32()? & max;
        }
        s.paused = r.read_bool()?;
        for t in &mut s.dti_at {
            *t = r.read_u64()?;
        }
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
        let listen = self.listen();
        let dti = if listen & LISTEN_WO != 0 { s.dti_next(&self.shape) } else { None };
        let point = if s.clocked() {
            s.counts_to_point(listen, &self.shape).and_then(|counts| {
                let ticks = counts.checked_mul(s.period())?.checked_sub(s.sub)?;
                s.tick.checked_add(ticks.max(1))
            })
        } else {
            None
        };
        match (point, dti) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        let shape = self.shape;
        let listen = self.listen();
        let dti = if listen & LISTEN_WO != 0 { s.dti_next(&shape) } else { None };
        if !s.clocked() {
            match dti {
                Some(at) if at <= to => s.tick = at,
                _ => s.tick = to,
            }
            self.emit(&mut s, ctx, 0);
            return;
        }
        let period = s.period();
        // Stop at whichever comes first of the next count something waits
        // for and the end of a dead time, so each goes out at its own tick.
        let point = s
            .counts_to_point(listen, &shape)
            .map(|d| (d, s.tick + d * period - s.sub));
        let stop = match (point, dti) {
            (Some((_, at)), Some(d)) => at.min(d),
            (Some((_, at)), None) => at,
            (None, Some(d)) => d,
            (None, None) => u64::MAX,
        };
        if stop <= to {
            if let Some((d, at)) = point
                && at == stop
            {
                s.tick = at;
                s.sub = 0;
                let ev = s.run(d, &shape);
                self.emit(&mut s, ctx, ev);
                return;
            }
            // A dead time ends before the next point: count up to it.
            let total = s.sub + (stop - s.tick);
            s.sub = total % period;
            s.tick = stop;
            s.run(total / period, &shape);
            self.emit(&mut s, ctx, 0);
            return;
        }
        let total = s.sub + (to - s.tick);
        s.sub = total % period;
        s.tick = to;
        s.run(total / period, &shape);
        self.emit(&mut s, ctx, 0);
    }
}

/// The `samd51.tcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x TCC: 16 or 24 bits, single- and dual-slope waveforms, output matrix, \
              dead time, pattern, capture, events and non-recoverable faults",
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
        PropertySpec {
            name: "wo",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many waveform outputs: 8 (TCC0, TCC1), 3 (TCC2), 2 (TCC3-4); the default is `cc`",
        },
        PropertySpec {
            name: "otmx",
            kind: ValueKind::Bool,
            required: false,
            summary: "the output matrix (TCC0-2); default false",
        },
        PropertySpec {
            name: "dti",
            kind: ValueKind::Bool,
            required: false,
            summary: "dead-time insertion, output swap and pattern generation (TCC0, TCC1); default false",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Tcc>> {
    periph::build(props, |r, _| {
        let width = r.or_range("width", 16u64, 16..=24)?;
        let ccs = r.or_range("cc", 2u64, 1..=MAX_CC as u64)? as usize;
        let wos = r.or_range("wo", ccs as u64, 1..=MAX_WO as u64)? as usize;
        let otmx = r.or("otmx", false)?;
        let dti = r.or("dti", false)?;
        let max = if width == 24 { 0x00ff_ffff } else { 0xffff };
        Ok(Tcc {
            shape: Shape { ccs, wos, max, otmx, dti },
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, max)),
            listen: AtomicU32::new(0),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &IRQS)
        .prop(PropSchema::new("width", ValueKind::Uint).range(16, 24))
        .prop(PropSchema::new("cc", ValueKind::Uint).range(1, MAX_CC as u64))
        .prop(PropSchema::new("wo", ValueKind::Uint).range(1, MAX_WO as u64))
        .prop(PropSchema::new("otmx", ValueKind::Bool))
        .prop(PropSchema::new("dti", ValueKind::Bool))
        .port("ev-ovf", PortDir::Out)
        .port("ev-trg", PortDir::Out)
        .port("ev-cnt", PortDir::Out)
        .port_bank(alloc::string::String::from("ev-mc"), PortDir::Out, MAX_CC as u32)
        .port_bank(alloc::string::String::from("wo"), PortDir::Out, MAX_WO as u32)
        .port_bank(alloc::string::String::from("ev"), PortDir::In, 2)
        .port_bank(alloc::string::String::from("mcev"), PortDir::In, MAX_CC as u32)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn tcc0() -> Block<Tcc> {
        build(
            &Props::new()
                .with("width", 24u64)
                .with("cc", 6u64)
                .with("wo", 8u64)
                .with("otmx", true)
                .with("dti", true),
        )
        .unwrap()
    }

    fn listen_all(t: &Block<Tcc>) {
        t.peripheral().listen.store(u32::MAX, Ordering::Relaxed);
        t.shared().reschedule();
    }

    /// Run `t` from event to event for `ticks`, adding up how long each of
    /// `WO[0..8]` was high.
    fn duty(t: &Block<Tcc>, ticks: u64) -> [u64; 8] {
        let mut high = [0u64; 8];
        let end = t.current_tick() + ticks;
        while t.current_tick() < end {
            let o = t.peripheral().wo();
            let from = t.current_tick();
            let next = t.next_event_tick().unwrap_or(end).min(end);
            t.advance_to(next);
            for (i, h) in high.iter_mut().enumerate() {
                if o >> i & 1 != 0 {
                    *h += t.current_tick() - from;
                }
            }
        }
        high
    }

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
    fn npwm_gives_the_duty_cycle_cc_over_per() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 25); // CC0
        t.poke(0x48, 75); // CC1
        t.poke(0x00, ENABLE);
        let high = duty(&t, 10_000);
        assert_eq!(high[0], 2500);
        assert_eq!(high[1], 7500);
        // OTMX 0 puts CC0 and CC1 on WO[6] and WO[7] as well.
        assert_eq!(high[6], 2500);
        assert_eq!(high[7], 7500);
    }

    #[test]
    fn polarity_and_inversion_invert() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM | 1 << 16); // POL0
        t.poke(0x40, 99);
        t.poke(0x44, 25);
        t.poke(0x18, 1 << 17); // INVEN1
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 750);
        assert_eq!(high[1], 1000, "CC1 = 0 is always low, inverted");
    }

    #[test]
    fn dual_slope_is_centred_and_sets_dir_on_the_way_down() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, DSBOTTOM);
        t.poke(0x40, 100);
        t.poke(0x44, 30);
        t.poke(0x28, OVF);
        t.poke(0x00, ENABLE);
        let high = duty(&t, 2000);
        // High from 30 up to TOP and back down to 30: 2 × 70 of every 200.
        assert_eq!(high[0], 1400);
        periph::run_for(&t, 150);
        assert_eq!(t.peek(0x34), 50);
        assert_eq!(t.peek_n(0x04, 1) & DIR, DIR, "on the down ramp");
        assert_eq!(t.irq(), 1, "the overflow at ZERO");
    }

    #[test]
    fn dead_time_separates_the_two_sides() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        // DTIEN0, DTLS = 5, DTHS = 3.
        t.poke(0x14, 1 << 8 | 5 << 16 | 3 << 24);
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 450, "the low side loses DTLS of each 50");
        assert_eq!(high[4], 470, "the high side loses DTHS");
    }

    #[test]
    fn swap_pattern_and_the_stop_state() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM | 1 << 24); // SWAP0
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x14, 1 << 8); // DTIEN0, no dead time
        t.poke(0x00, ENABLE);
        assert_eq!(t.peripheral().wo() & 0x11, 0x10, "LS and HS exchanged");
        t.poke(0x38, 0x0202); // PGE1, PGV1
        assert_eq!(t.peripheral().wo() >> 1 & 1, 1);
        // NRE2/NRV2 take over once stopped.
        t.poke(0x18, 1 << 2 | 1 << 10);
        assert_eq!(t.peripheral().wo() >> 2 & 1, 0);
        t.poke_n(0x05, 1, 2 << 5); // STOP
        assert_eq!(t.peripheral().wo() >> 2 & 1, 1);
        assert_eq!(t.peek(0x34), 0, "STOP keeps COUNT");
    }

    #[test]
    fn nfrq_starts_at_pol_and_toggles() {
        let t = tcc0();
        t.poke(0x3c, NFRQ | 1 << 16);
        t.poke(0x40, 9);
        t.poke(0x44, 4);
        t.poke(0x00, ENABLE);
        assert_eq!(t.peripheral().wo() & 1, 1);
        periph::run_for(&t, 4);
        assert_eq!(t.peripheral().wo() & 1, 0);
        assert_eq!(t.peek(0x30) & CMP0, 0, "STATUS.CMP0 follows");
        periph::run_for(&t, 10);
        assert_eq!(t.peripheral().wo() & 1, 1);
    }

    #[test]
    fn event_actions_retrigger_count_and_fault() {
        let t = tcc0();
        let pulse = |line| {
            t.shared().input(|p, ctx| {
                p.set_input(ctx, line, Level::High);
                p.set_input(ctx, line, Level::Low);
            });
        };
        // EV0 counts events, EV1 is a fault.
        t.poke(0x20, TCEI0 | TCEI0 << 1 | EV0_COUNTEV | EV_FAULT << 3);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x34), 0);
        pulse(0);
        pulse(0);
        assert_eq!(t.peek(0x34), 2);
        pulse(1);
        assert_eq!(t.peek(0x30) & S_FAULT0 << 1, S_FAULT0 << 1);
        assert_eq!(t.peek(0x2c) & FAULT0 << 1, FAULT0 << 1);
        pulse(0);
        assert_eq!(t.peek(0x34), 2, "a fault stops the counter");
        t.poke(0x30, S_FAULT0 << 1);
        pulse(0);
        assert_eq!(t.peek(0x34), 3);
    }

    #[test]
    fn a_match_event_pulses_while_listened() {
        let t = tcc0();
        t.poke(0x20, MCEO0);
        t.poke(0x40, 9);
        t.poke(0x44, 3);
        t.poke(0x00, ENABLE);
        assert_eq!(t.next_event_tick(), None, "nothing wired");
        listen_all(&t);
        assert_eq!(t.next_event_tick(), Some(3));
    }

    #[test]
    fn a_capture_event_stores_count() {
        let t = tcc0();
        t.poke(0x20, MCEI0 << 1);
        t.poke(0x00, 1 << 25 | ENABLE); // CPTEN1
        periph::run_for(&t, 42);
        t.shared().input(|p, ctx| p.set_input(ctx, 3, Level::High));
        assert_eq!(t.peek(0x48), 42);
        assert_eq!(t.peek(0x2c) & MC0 << 1, MC0 << 1);
    }

    #[test]
    fn a_debug_read_has_no_side_effect() {
        let t = tcc0();
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 9);
        assert_eq!(t.debug_peek_n(0x34, 4), 9);
        assert_eq!(t.current_tick(), 9);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = tcc0();
        a.poke(0x40, 1000);
        a.poke(0x3c, DSBOTH | 1 << 7);
        a.poke(0x14, 0x0302_0f01);
        a.poke(0x00, 2 << 8 | ENABLE);
        periph::run_for(&a, 777);
        let b = tcc0();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x34), a.peek(0x34));
        assert_eq!(b.current_tick(), a.current_tick());
    }
}
