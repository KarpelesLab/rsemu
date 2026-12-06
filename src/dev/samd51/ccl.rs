//! The SAM D5x configurable custom logic (`samd51.ccl`; DS60001507N §41).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRL`: `SWRST`, `ENABLE`, `RUNSTDBY` |
//! | `0x04`, `0x05` | `SEQCTRL0`, `SEQCTRL1`: `SEQSEL` (3:0) — off, D flip-flop, JK flip-flop, D latch, RS latch |
//! | `0x08 + 4n` | `LUTCTRLn`: `ENABLE` (1), `FILTSEL` (5:4), `EDGESEL` (7), `INSEL0`–`2` (8 to 19), `INVEI` (20), `LUTEI` (21), `LUTEO` (22), `TRUTH` (31:24) |
//!
//! # The logic
//!
//! Four lookup tables, each `TRUTH[IN[2] IN[1] IN[0]]` (Table 41-1) of three
//! inputs, each input chosen by its `INSELy` (§41.6.2.4):
//!
//! | `INSEL` | LUT *x*'s input *y* is |
//! | --- | --- |
//! | `MASK` | zero |
//! | `FEEDBACK` | the output of sequencer *x*/2 |
//! | `LINK` | LUT (*x*+1) mod 4's output |
//! | `EVENT` | a strobe on each rising edge of event input *x* (falling with `INVEI`), with `LUTEI` |
//! | `IO` | pin `IN[3x+y]` |
//! | `AC` | comparator *x*'s output |
//! | `TC` / `ALTTC` | `TCx/WO[0]` / `TC(x+1)/WO[0]` |
//! | `TCC` | `TCCx/WO[y]` |
//! | `SERCOM` | `SERCOMx`'s transmit line |
//!
//! Each is an input pin of this block: `io0`…`io11` (the board wires every
//! pin that carries `CCL/IN[n]` through the PORT's function-N selection),
//! `ev0`…`ev3` (the event users `CCL_LUTIN_0`…`3`), `ac0`…`ac3`,
//! `tc0`…`tc4`, `tcc0_wo0`…`tcc3_wo2` and `sercom0`…`sercom3`. A LUT
//! answers while both `CTRL.ENABLE` and its `ENABLE` are set, and reads zero
//! otherwise. Linked LUTs are settled by iterating the four tables to a fixed
//! point (a ring of `LINK`s that oscillates is stopped after a few passes,
//! which the silicon would not do but which only a nonsense configuration
//! can tell).
//!
//! `EDGESEL` turns a table's output into a pulse on its rising edge
//! (§41.6.2.6). The **sequencers** (§41.6.2.7) take the even LUT's output as
//! D, J or S and the odd one's as G, K or R, and replace the even LUT's
//! output. The two flip-flops change only on a rising edge of `GCLK_CCL`,
//! the block's `clock` (Tables 41-2 and 41-3): the D flip-flop takes D if G
//! is high, the JK flip-flop sets, clears, holds or toggles; so a D that
//! changes is seen at the next edge and not before, and a JK with J and K
//! high toggles on every edge. The D latch is transparent while G is high
//! and the RS latch sets and clears as their inputs change (Tables 41-4,
//! 41-5). A disabled even LUT clears its sequencer at once. `OUTn` is a pin output `out0`…
//! `out3` (to `CCL/OUT[n]` on function N) and, with `LUTEO`, an event output
//! `ev-out0`…`ev-out3` at the same level (`CCL_LUTOUT_n`, generators
//! 116–119).
//!
//! # Not modelled
//!
//! The filter and synchroniser (`FILTSEL`) delay an output by two to five
//! `GCLK_CCL` cycles; here they add none. The SERCOM
//! inputs are pins nothing in this tree drives (a SERCOM's transmitter is a
//! character port, not a line). `ac0`…`ac3` are whatever the board wires:
//! on the samd51j20a, comparator *n* % 2's output (§41.6.2.4's formula for
//! a part with two comparators).
//!
//! Sources: the DS chapter above; offsets from the SAMD51 DFP's
//! `component/ccl.h`, the generator and user numbers from §31 and the pins
//! from `pio/samd51j20a.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use alloc::string::String;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.ccl";
const STATE_VERSION: u32 = 1;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CTRL_MASK: u32 = 0x42;
const LUT_ENABLE: u32 = 1 << 1;
const EDGESEL: u32 = 1 << 7;
const INVEI: u32 = 1 << 20;
const LUTEI: u32 = 1 << 21;
const LUTEO: u32 = 1 << 22;
const LUTCTRL_MASK: u32 = 0xff7f_ffb2;

const SEQ_DFF: u32 = 1;
const SEQ_JK: u32 = 2;
const SEQ_LATCH: u32 = 3;
const SEQ_RS: u32 = 4;

const IN_MASK: u32 = 0;
const IN_FEEDBACK: u32 = 1;
const IN_LINK: u32 = 2;
const IN_EVENT: u32 = 3;
const IN_IO: u32 = 4;
const IN_AC: u32 = 5;
const IN_TC: u32 = 6;
const IN_ALTTC: u32 = 7;
const IN_TCC: u32 = 8;
const IN_SERCOM: u32 = 9;

/// The input lines.
const L_IO: u32 = 0;
const L_EV: u32 = 12;
const L_AC: u32 = 16;
const L_TC: u32 = 20;
const L_TCC: u32 = 25;
const L_SERCOM: u32 = 37;
const INPUTS: u32 = 41;

/// The output lines: `out0`…`out3`, then `ev-out0`…`ev-out3`.
const OUTPUTS: [&str; 8] = [
    "out0", "out1", "out2", "out3", "ev-out0", "ev-out1", "ev-out2", "ev-out3",
];
const L_EV_OUT: u32 = 4;

/// Passes a `LINK` chain gets to settle.
const SETTLE_PASSES: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrl: u32,
    seqctrl: [u32; 2],
    lutctrl: [u32; 4],
    /// Every input line's level, bit *n* for line *n*.
    inputs: u64,
    /// Each LUT's table output as last settled (before the edge detector).
    truth: u8,
    /// Each LUT's output as last settled (after the edge detector).
    lut: u8,
    /// The sequencers' outputs.
    seq: u8,
    tick: u64,
}

impl State {
    fn fresh(tick: u64, inputs: u64) -> State {
        State {
            ctrl: 0,
            seqctrl: [0; 2],
            lutctrl: [0; 4],
            inputs,
            truth: 0,
            lut: 0,
            seq: 0,
            tick,
        }
    }

    fn input(&self, line: u32) -> bool {
        self.inputs >> line & 1 != 0
    }

    fn lut_on(&self, x: usize) -> bool {
        self.ctrl & ENABLE != 0 && self.lutctrl[x] & LUT_ENABLE != 0
    }

    fn seqsel(&self, n: usize) -> u32 {
        self.seqctrl[n] & 0xf
    }

    /// Input `y` of LUT `x`; `strobe` has bit *x* set while LUT *x*'s event
    /// strobe is high.
    fn lut_input(&self, x: usize, y: usize, lut: u8, strobe: u8) -> bool {
        let sel = self.lutctrl[x] >> (8 + 4 * y) & 0xf;
        match sel {
            IN_MASK => false,
            IN_FEEDBACK => self.seq >> (x / 2) & 1 != 0,
            IN_LINK => lut >> ((x + 1) % 4) & 1 != 0,
            IN_EVENT => strobe >> x & 1 != 0,
            IN_IO => self.input(L_IO + 3 * x as u32 + y as u32),
            IN_AC => self.input(L_AC + x as u32),
            IN_TC => self.input(L_TC + x as u32),
            IN_ALTTC => self.input(L_TC + x as u32 + 1),
            IN_TCC => self.input(L_TCC + 3 * x as u32 + y as u32),
            IN_SERCOM => self.input(L_SERCOM + x as u32),
            _ => false,
        }
    }

    /// Settle the tables and the sequencers. `strobe` is the event strobes
    /// standing; `edges` says whether a rising table output is a pulse now
    /// (the first phase of a change) or has already been one.
    fn settle(&mut self, strobe: u8, edges: bool) {
        let mut truth = self.truth;
        let mut lut = self.lut;
        for _ in 0..SETTLE_PASSES {
            let mut next_truth = 0u8;
            for x in 0..4 {
                if !self.lut_on(x) {
                    continue;
                }
                let idx = (0..3).fold(0u32, |i, y| i | u32::from(self.lut_input(x, y, lut, strobe)) << y);
                if self.lutctrl[x] >> (24 + idx) & 1 != 0 {
                    next_truth |= 1 << x;
                }
            }
            let mut next_lut = 0u8;
            for x in 0..4 {
                let t = next_truth >> x & 1 != 0;
                let out = if self.lutctrl[x] & EDGESEL != 0 {
                    edges && t && self.truth >> x & 1 == 0
                } else {
                    t
                };
                if out {
                    next_lut |= 1 << x;
                }
            }
            let stable = next_truth == truth && next_lut == lut;
            truth = next_truth;
            lut = next_lut;
            if stable {
                break;
            }
        }
        self.truth = truth;
        self.lut = lut;
        for n in 0..2 {
            let (a, b) = (lut >> (2 * n) & 1 != 0, lut >> (2 * n + 1) & 1 != 0);
            let q = self.seq >> n & 1 != 0;
            let next = if !self.lut_on(2 * n) {
                false
            } else {
                match self.seqsel(n) {
                    // The flip-flops change only on a clock edge, in
                    // `advance`; the latches are transparent.
                    SEQ_DFF | SEQ_JK => q,
                    SEQ_LATCH => {
                        if b {
                            a
                        } else {
                            q
                        }
                    }
                    SEQ_RS => match (a, b) {
                        (true, false) => true,
                        (false, true) => false,
                        _ => q,
                    },
                    _ => false,
                }
            };
            self.seq = self.seq & !(1 << n) | u8::from(next) << n;
        }
    }

    /// `OUT[3:0]`: each LUT's output, the even ones replaced by their
    /// sequencer's.
    fn outputs(&self) -> u8 {
        let mut out = self.lut;
        for n in 0..2 {
            if self.lut_on(2 * n) && self.seqsel(n) != 0 {
                out = out & !(1 << (2 * n)) | (self.seq >> n & 1) << (2 * n);
            }
        }
        out
    }

    /// What flip-flop `n` holds after the next `GCLK_CCL` rising edge
    /// (Tables 41-2 and 41-3), or `None` if it is not a flip-flop.
    fn clocked(&self, n: usize) -> Option<bool> {
        if !self.lut_on(2 * n) {
            return None;
        }
        let (a, b) = (self.lut >> (2 * n) & 1 != 0, self.lut >> (2 * n + 1) & 1 != 0);
        let q = self.seq >> n & 1 != 0;
        match self.seqsel(n) {
            SEQ_DFF => Some(if b { a } else { q }),
            SEQ_JK => Some(match (a, b) {
                (false, false) => q,
                (false, true) => false,
                (true, false) => true,
                (true, true) => !q,
            }),
            _ => None,
        }
    }

    /// The flip-flops the next clock edge changes.
    fn pending(&self) -> u8 {
        (0..2)
            .filter(|&n| self.clocked(n).is_some_and(|next| next != (self.seq >> n & 1 != 0)))
            .fold(0, |m, n| m | 1 << n)
    }

    /// The sequencers toggling on every clock: JK with J and K both high.
    fn toggling(&self) -> u8 {
        (0..2)
            .filter(|&n| {
                self.lut_on(2 * n) && self.seqsel(n) == SEQ_JK && self.lut >> (2 * n) & 3 == 3
            })
            .fold(0, |m, n| m | 1 << n)
    }
}

/// A SAM D5x CCL.
#[derive(Debug)]
pub struct Ccl {
    state: Mutex<State>,
    /// The output levels last driven, `OUT` in the low nibble and the event
    /// outputs above: derived, re-driven by `announce`.
    driven: AtomicU32,
    /// Which outputs are wired: configuration, refreshed by `announce`.
    listen: AtomicU32,
}

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00 => (0, 0x00, 1),
        0x04 => (1, 0x04, 1),
        0x05 => (2, 0x05, 1),
        0x08..=0x17 => {
            let n = (at - 0x08) / 4;
            (3 + n, 0x08 + 4 * n, 4)
        }
        _ => return None,
    })
}

impl Ccl {
    /// Whether a toggling sequencer drives an output something listens to,
    /// or feeds a LUT.
    fn heard(&self, s: &State, toggling: u8) -> bool {
        let listened = self.listen.load(Ordering::Relaxed);
        (0..2).any(|n| {
            toggling >> n & 1 != 0
                && (listened >> (2 * n) & 1 != 0
                    || listened >> (L_EV_OUT + 2 * n as u32) & 1 != 0
                    || (0..4).any(|x| (0..3).any(|y| s.lutctrl[x] >> (8 + 4 * y) & 0xf == IN_FEEDBACK)))
        })
    }

    /// `OUT[3:0]` as they stand, for a test or a host.
    #[must_use]
    pub fn outputs_now(&self) -> u8 {
        self.state.lock().outputs()
    }

    /// Drive every output whose level moved, and pulse the ones a phase
    /// raised and the next dropped.
    fn drive(&self, s: &State, ctx: &mut Ctx<'_>, force: bool) {
        let out = u32::from(s.outputs());
        let ev = (0..4)
            .filter(|&x| s.lutctrl[x] & LUTEO != 0 && out >> x & 1 != 0)
            .fold(0u32, |m, x| m | 1 << x);
        let now = out | ev << L_EV_OUT;
        let was = self.driven.swap(now, Ordering::Relaxed);
        for line in 0..OUTPUTS.len() as u32 {
            if force || (was ^ now) >> line & 1 != 0 {
                ctx.drive(line, Level::from_bool(now >> line & 1 != 0));
            }
        }
    }

    /// Settle after a change, as one phase, or as two when an event strobe
    /// or an edge detector makes a pulse of it.
    fn change(&self, s: &mut State, ctx: &mut Ctx<'_>, strobe: u8) {
        s.settle(strobe, true);
        self.drive(s, ctx, false);
        if strobe != 0 || (0..4).any(|x| s.lutctrl[x] & EDGESEL != 0 && s.lut >> x & 1 != 0) {
            s.settle(0, false);
            self.drive(s, ctx, false);
        }
    }
}

impl Peripheral for Ccl {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            0 => s.ctrl,
            1 | 2 => s.seqctrl[(id - 1) as usize],
            3..=6 => s.lutctrl[(id - 3) as usize],
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0 => {
                if v & SWRST != 0 {
                    *s = State::fresh(s.tick, s.inputs);
                    return;
                }
                s.ctrl = merge(s.ctrl, v, m) & CTRL_MASK;
            }
            1 | 2 => {
                // Enable-protected while the even LUT runs (§41.8.2).
                let n = (id - 1) as usize;
                if s.lutctrl[2 * n] & LUT_ENABLE == 0 {
                    s.seqctrl[n] = v & 0xf;
                }
            }
            3..=6 => {
                let x = (id - 3) as usize;
                let on = s.lutctrl[x] & LUT_ENABLE != 0;
                // Everything but ENABLE is enable-protected, and may be
                // written with ENABLE going to one (§41.6.2.1).
                let writable = if on { LUT_ENABLE } else { LUTCTRL_MASK };
                s.lutctrl[x] = merge(s.lutctrl[x], v, m & writable) & LUTCTRL_MASK;
            }
            _ => {}
        });
        self.change(&mut s, ctx, 0);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &[]
    }

    fn irq(&self) -> u32 {
        0
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        use crate::machine::validate::port_index;
        if let Some(n) = port_index(port, "io", 12) {
            return Some(L_IO + n);
        }
        if let Some(n) = port_index(port, "ev", 4) {
            return Some(L_EV + n);
        }
        if let Some(n) = port_index(port, "ac", 4) {
            return Some(L_AC + n);
        }
        if let Some(n) = port_index(port, "tc", 5) {
            return Some(L_TC + n);
        }
        if let Some(n) = port_index(port, "sercom", 4) {
            return Some(L_SERCOM + n);
        }
        let rest = port.strip_prefix("tcc")?;
        let (n, wo) = rest.split_once("_wo")?;
        let (n, wo): (u32, u32) = (n.parse().ok()?, wo.parse().ok()?);
        (n < 4 && wo < 3 && alloc::format!("tcc{n}_wo{wo}") == port).then_some(L_TCC + 3 * n + wo)
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        if line >= INPUTS {
            return;
        }
        let mut s = self.state.lock();
        let was = s.input(line);
        let high = level.is_high();
        s.inputs = s.inputs & !(1 << line) | u64::from(high) << line;
        let mut strobe = 0u8;
        if (L_EV..L_EV + 4).contains(&line) {
            let x = (line - L_EV) as usize;
            let invert = s.lutctrl[x] & INVEI != 0;
            let edge = if invert { was && !high } else { !was && high };
            if edge && s.lutctrl[x] & LUTEI != 0 {
                strobe |= 1 << x;
            }
        }
        self.change(&mut s, ctx, strobe);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let listen = (0..OUTPUTS.len() as u32)
            .filter(|&l| ctx.connected(l))
            .fold(0, |m, l| m | 1 << l);
        self.listen.store(listen, Ordering::Relaxed);
        let s = self.state.lock();
        self.drive(&s, ctx, true);
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        // A flip-flop the next edge changes is an event, once; a toggling
        // JK is one every clock only while something listens to it, and is
        // otherwise caught up to its parity when something touches the block.
        let toggling = s.toggling();
        let settling = s.pending() & !toggling;
        let heard = self.heard(&s, toggling);
        (settling != 0 || heard).then_some(s.tick + 1)
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        let toggling = s.toggling();
        if s.pending() & !toggling == 0 && !self.heard(&s, toggling) {
            // Nothing but unheard toggling: every edge in one step.
            let edges = to - s.tick;
            s.tick = to;
            if toggling != 0 && edges & 1 == 1 {
                s.seq ^= toggling;
                self.change(&mut s, ctx, 0);
            }
            return;
        }
        // One edge: every flip-flop takes its next state at once, and what
        // that changes settles before the next.
        s.tick += 1;
        let mut seq = s.seq;
        for n in 0..2 {
            if let Some(next) = s.clocked(n) {
                seq = seq & !(1 << n) | u8::from(next) << n;
            }
        }
        if seq != s.seq {
            s.seq = seq;
            self.change(&mut s, ctx, 0);
        }
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick, s.inputs);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.ctrl)?;
        for v in s.seqctrl.iter().chain(&s.lutctrl) {
            w.write_u32(*v)?;
        }
        w.write_u64(s.inputs)?;
        w.write_u32(u32::from(s.truth) | u32::from(s.lut) << 8 | u32::from(s.seq) << 16)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0, 0);
        s.ctrl = r.read_u32()? & CTRL_MASK;
        for v in s.seqctrl.iter_mut() {
            *v = r.read_u32()? & 0xf;
        }
        for v in s.lutctrl.iter_mut() {
            *v = r.read_u32()? & LUTCTRL_MASK;
        }
        s.inputs = r.read_u64()? & ((1 << INPUTS) - 1);
        let packed = r.read_u32()?;
        s.truth = packed as u8 & 0xf;
        s.lut = (packed >> 8) as u8 & 0xf;
        s.seq = (packed >> 16) as u8 & 3;
        s.tick = r.read_u64()?;
        // The levels a restored block drives are announced, not changed.
        let out = u32::from(s.outputs());
        let ev = (0..4)
            .filter(|&x| s.lutctrl[x] & LUTEO != 0 && out >> x & 1 != 0)
            .fold(0u32, |m, x| m | 1 << x);
        self.driven.store(out | ev << L_EV_OUT, Ordering::Relaxed);
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.ccl` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x CCL: four lookup tables with D/JK flip-flops and latches, on pins and events",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Ccl>> {
    periph::build(props, |_, _| {
        Ok(Ccl {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, 0)),
            driven: AtomicU32::new(0),
            listen: AtomicU32::new(0),
        })
    })
}

fn schema() -> crate::machine::validate::ClassSchema {
    let mut s = periph::schema(CLASS_NAME, &[])
        .port_bank(String::from("out"), PortDir::Out, 4)
        .port_bank(String::from("ev-out"), PortDir::Out, 4)
        .port_bank(String::from("io"), PortDir::In, 12)
        .port_bank(String::from("ev"), PortDir::In, 4)
        .port_bank(String::from("ac"), PortDir::In, 4)
        .port_bank(String::from("tc"), PortDir::In, 5)
        .port_bank(String::from("sercom"), PortDir::In, 4);
    for n in 0..4 {
        s = s.port_bank(alloc::format!("tcc{n}_wo"), PortDir::In, 3);
    }
    s
}

glue!(build, schema());

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn ccl() -> Block<Ccl> {
        build(&Props::new()).unwrap()
    }

    fn set(c: &Block<Ccl>, line: u32, high: bool) {
        c.shared()
            .run(|p, ctx| p.set_input(ctx, line, Level::from_bool(high)));
    }

    #[test]
    fn a_lut_is_its_truth_table_over_the_pins() {
        let c = ccl();
        // LUT0: IN0 and IN1 from pins, IN2 masked, an AND: TRUTH = 0b1000.
        c.poke(0x08, 0x08 << 24 | IN_IO << 12 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        assert_eq!(c.peripheral().outputs_now(), 0);
        set(&c, L_IO, true);
        assert_eq!(c.peripheral().outputs_now(), 0);
        set(&c, L_IO + 1, true);
        assert_eq!(c.peripheral().outputs_now(), 1);
        // CTRL.ENABLE off: the LUT reads zero.
        c.poke_n(0x00, 1, 0);
        assert_eq!(c.peripheral().outputs_now(), 0);
    }

    #[test]
    fn lutctrl_is_enable_protected() {
        let c = ccl();
        c.poke(0x0c, 0x55 << 24 | LUT_ENABLE);
        c.poke(0x0c, 0xaa << 24 | LUT_ENABLE);
        assert_eq!(c.peek(0x0c) >> 24, 0x55, "TRUTH held while enabled");
        c.poke(0x0c, 0);
        c.poke(0x0c, 0xaa << 24);
        assert_eq!(c.peek(0x0c) >> 24, 0xaa);
    }

    #[test]
    fn linked_luts_and_an_rs_latch() {
        let c = ccl();
        // LUT1 = IN3 (pin 3), passed through: TRUTH 0b10 on IN0 of LUT1.
        c.poke(0x0c, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        // LUT0 = LINK (LUT1's output) on IN0: S follows LUT1.
        // LUT0's sequencer is an RS latch with R = LUT1 too: set both, the
        // latch holds; so drive R from pin 4 instead: LUT1 = IN4 (IN1).
        c.poke(0x0c, 0);
        c.poke(0x0c, 0x0c << 24 | IN_IO << 12 | LUT_ENABLE); // LUT1 = IN4
        c.poke(0x08, 0x02 << 24 | IN_IO << 8); // LUT0 = IN0, disabled
        c.poke_n(0x04, 1, SEQ_RS);
        c.poke(0x08, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        set(&c, L_IO, true); // S
        set(&c, L_IO, false);
        assert_eq!(c.peripheral().outputs_now() & 1, 1, "set, and held");
        set(&c, L_IO + 4, true); // R
        assert_eq!(c.peripheral().outputs_now() & 1, 0, "reset");
        // LINK: LUT2 copies LUT3, LUT3 is pin 9.
        c.poke(0x14, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke(0x10, 0x02 << 24 | IN_LINK << 8 | LUT_ENABLE);
        set(&c, L_IO + 9, true);
        assert_eq!(c.peripheral().outputs_now() >> 2 & 3, 3);
    }

    #[test]
    fn an_event_input_is_a_strobe() {
        let c = ccl();
        // LUT0 = the event on IN0, LUTEI, with the LUT's output on its event
        // output; the strobe ends with the delivery, so OUT reads low after.
        c.poke(0x08, LUTEO | LUTEI | 0x02 << 24 | IN_EVENT << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        set(&c, L_EV, true);
        assert_eq!(c.peripheral().outputs_now(), 0, "a strobe, not a level");
        assert!(c.peripheral().state.lock().input(L_EV));
    }

    #[test]
    fn a_d_flip_flop_takes_d_only_at_the_clock_edge() {
        let c = ccl();
        // D = pin IN0 through LUT0, G = pin IN3 through LUT1.
        c.poke(0x0c, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x04, 1, SEQ_DFF);
        c.poke(0x08, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        set(&c, L_IO, true);
        set(&c, L_IO + 3, true);
        assert_eq!(c.peripheral().outputs_now() & 1, 0, "no edge yet");
        periph::run_for(&c, 1);
        assert_eq!(c.peripheral().outputs_now() & 1, 1, "captured at the edge");
        // G low: D falling is not taken, at any edge.
        set(&c, L_IO + 3, false);
        set(&c, L_IO, false);
        periph::run_for(&c, 3);
        assert_eq!(c.peripheral().outputs_now() & 1, 1, "held");
        // G high again: the next edge takes D.
        set(&c, L_IO + 3, true);
        assert_eq!(c.peripheral().outputs_now() & 1, 1);
        periph::run_for(&c, 1);
        assert_eq!(c.peripheral().outputs_now() & 1, 0);
    }

    #[test]
    fn a_jk_flip_flop_toggles_on_the_clock() {
        let c = ccl();
        // J = K = 1: LUT0 and LUT1 tables of all ones.
        c.poke(0x0c, 0xff << 24 | LUT_ENABLE);
        c.poke_n(0x04, 1, SEQ_JK);
        c.poke(0x08, 0xff << 24 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        let before = c.peripheral().outputs_now() & 1;
        c.peripheral().listen.store(1, Ordering::Relaxed);
        c.shared().reschedule();
        periph::run_for(&c, 3);
        assert_ne!(c.peripheral().outputs_now() & 1, before, "three edges, toggled");
        periph::run_for(&c, 2);
        assert_ne!(c.peripheral().outputs_now() & 1, before, "two more, the same");
    }

    #[test]
    fn a_snapshot_round_trips_and_debug_reads_change_nothing() {
        let a = ccl();
        a.poke(0x08, 0x08 << 24 | IN_IO << 12 | IN_IO << 8 | LUT_ENABLE);
        a.poke_n(0x00, 1, ENABLE);
        set(&a, L_IO, true);
        set(&a, L_IO + 1, true);
        let before = a.peek(0x08);
        assert_eq!(a.debug_peek_n(0x08, 4), before);
        let b = ccl();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().outputs_now(), 1);
        assert_eq!(b.peek(0x08), before);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x08), 0);
    }
}
