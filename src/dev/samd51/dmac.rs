//! The SAM D5x direct memory access controller (`samd51.dmac`;
//! DS60001507N §22).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRL`: `SWRST`, `DMAENABLE`, `LVLEN0-3` |
//! | `0x02`…`0x0d` | `CRCCTRL`, `CRCDATAIN`, `CRCCHKSUM`, `CRCSTATUS`, `DBGCTRL` |
//! | `0x10` | `SWTRIGCTRL`: one software trigger per channel |
//! | `0x14` | `PRICTRL0` (reset `0x40404040`) |
//! | `0x20` | `INTPEND`: `ID` (4:0) and the selected channel's flags and status |
//! | `0x24`, `0x28`, `0x2c` | `INTSTATUS`, `BUSYCH`, `PENDCH` |
//! | `0x30` | `ACTIVE` |
//! | `0x34`, `0x38` | `BASEADDR`, `WRBADDR` |
//! | `0x40 + 0x10n` | channel *n*: `CHCTRLA` (`ENABLE`, `TRIGSRC` 14:8, `TRIGACT` 21:20, `BURSTLEN` 27:24), `CHCTRLB` (`CMD`), `CHPRILVL`, `CHEVCTRL`, `CHINTENCLR`/`SET`/`FLAG` (`TERR`, `TCMPL`, `SUSP`), `CHSTATUS` (`PEND`, `BUSY`, `FERR`) |
//!
//! # Transfers (§22.6.2)
//!
//! A channel's first descriptor is the 16 bytes at `BASEADDR + 16n` —
//! `BTCTRL`, `BTCNT`, `SRCADDR`, `DSTADDR`, `DESCADDR` — and the descriptor
//! of the block under way lives at `WRBADDR + 16n`, where the DMAC writes it
//! back as it goes. Both are read and written over the object's `space`, as
//! the part's fetch and write-back buses do. `SRCADDR` and `DSTADDR` are the
//! addresses *after* the block, when they increment (§22.6.2.7): the next
//! beat of a block with `BTCNT` beats left is at
//! `end − BTCNT × BEATSIZE × step`, where the step is `2^STEPSIZE` beats on
//! the side `STEPSEL` picks and one beat on the other. So a descriptor
//! written back mid-block resumes where it stopped.
//!
//! A channel acts on a trigger — a software trigger (`SWTRIGCTRL`), or the
//! peripheral request `TRIGSRC` names, arriving on the input `trigN` where
//! *N* is the DFP's `*_DMAC_ID_*` number — with `TRIGACT`'s action: a whole
//! block (0), a burst of `BURSTLEN + 1` beats (2) or the whole transaction,
//! every linked block (3). A peripheral request is a level: while it is high
//! and the channel has work, the action is repeated, so a SERCOM's `DRE`
//! feeds a transmit buffer for as long as there is room and data. Its rising
//! edge is also latched until an action on that trigger acknowledges it,
//! which is what a request "cleared by hardware on DMA acknowledge" (a TC's
//! or TCC's overflow and match, §48.6.4, §49.6.5.1) needs: such a block
//! pulses its line, and the pulse is served though it is over by the time
//! the controller gets to it.
//!
//! At the end of a block the write-back descriptor's `VALID` is cleared;
//! `BLOCKACT` sets `TCMPL` (INT, BOTH) and suspends the channel (SUSPEND,
//! BOTH); then the next descriptor is fetched from `DESCADDR`, or, with none,
//! the channel is disabled. A descriptor fetched with `VALID` clear suspends
//! the channel with `FERR` and `SUSP`; a bus error on a beat disables it with
//! `TERR`. `CHCTRLB.CMD` suspends (1) and resumes (2).
//!
//! An action completes inside one call: there is no bandwidth, arbitration
//! or priority to model when nothing else contends for time, so `PRICTRL0`,
//! `CHPRILVL`, `THRESHOLD` and the quality-of-service fields are storage and
//! `ACTIVE` reads idle. A software trigger, or a register write that enables
//! a channel whose request is already up, is served inside that write. A
//! **peripheral request is served one tick of the controller's `clock`
//! after it rises**, as a lazy event, and the channel is served again and
//! again while it stays high — never inside the wire delivery that brought
//! the request. That is not timing for its own sake: a net that is already
//! delivering records a nested change and hands it on only once the outer
//! delivery returns (`core::wire`, "Re-entrancy and cycles"), so a loop run
//! inside the delivery of `trig81` would see the AES's write request still
//! high after the very beat that dropped it, and feed the engine a block it
//! had no room for. From the scheduler, every level is where it stands.
//!
//! A request that arrives from the transfer itself — a peripheral the DMAC
//! writes raising another request — is taken by the loop that is already
//! running rather than by a nested one. A peripheral request that never
//! falls, on a descriptor list that loops forever, would keep the part's DMAC
//! busy forever; here a loop gives up after [`MAX_ACTIONS`] actions and the
//! channel is served again on the next tick.
//!
//! # Events (§22.6.3.5, §22.6.3.6)
//!
//! Channels 0–7 are the event users `DMAC_CH0`…`7`, the inputs `ev0`…`ev7`.
//! With `CHEVCTRL.EVIE`, a rising edge does `EVACT`'s action:
//!
//! | `EVACT` | Action |
//! | --- | --- |
//! | `TRIG` | with no `TRIGSRC`, a trigger (`PEND`); with a peripheral, the next request served needs it |
//! | `CTRIG` | the next peripheral request served needs it |
//! | `CBLOCK` | a block starts only once one has arrived; it is used up when the block completes |
//! | `SUSPEND`, `RESUME` | as `CHCTRLB.CMD` |
//! | `SSKIP` | resume a suspended channel, or skip the next block's suspend |
//! | `INCPRI` | nothing: there is no priority to raise |
//!
//! Like a peripheral request, a trigger an event raises is served a tick
//! later, from the scheduler. Channels 0–3 are the generators `DMAC_CH0`…`3`,
//! the outputs `ev-ch0`…`ev-ch3`: with `EVOE`, `EVOMODE = DEFAULT` pulses at
//! the end of each block or beat as the descriptor's `BTCTRL.EVOSEL` says,
//! and `EVOMODE = TRIGACT` once per trigger action, whose level would last
//! as long as the action, which takes no time here.
//!
//! # The CRC engine (§22.6.3.8–§22.6.3.10)
//!
//! `CRCCTRL.CRCSRC` feeds it from the I/O interface (1: each `CRCDATAIN`
//! write, `CRCBEATSIZE` bytes of it, low byte first) or from channel *n*
//! (`0x20 + n`: every beat that channel reads, low byte first). `CRCPOLY`
//! picks CRC-16 (CCITT, `0x1021`) or CRC-32 (IEEE 802.3, `0x04C11DB7`);
//! `CRCCHKSUM` is the register the engine runs on, zero at reset, and it is
//! the initial value too, so firmware writes `0xFFFF` or `0xFFFFFFFF` there
//! before it enables the engine for the usual presets.
//!
//! **The bit order is pinned down by the data sheet's own numbers, not by
//! its prose.** The text says only that a CRC-32 checksum "is bit reversed
//! and complemented" when read. The memory CRC monitor table settles what
//! that means: a block followed by its expected CRC-32, low byte first,
//! leaves the CRC magic number `0x2144DF1C` in `CRCCHKSUM`. That is the
//! complement of `0xDEBB20E3`, the residue of the reflected IEEE CRC-32
//! (each byte taken least significant bit first) — so the CRC-32 engine
//! here is that one: the register holds the CRC in the shift order of a
//! most-significant-bit-first circuit fed each byte bit-reversed, and a
//! read with `CRCBUSY` clear returns it bit-reversed and complemented,
//! which is exactly the standard CRC-32 output. With `0xFFFFFFFF` written
//! first, "123456789" reads `0xCBF43926`. The CRC-16 row agrees the other
//! way: a block followed by its CRC-16 high byte first leaves zero, the
//! residue of a CRC-CCITT taken most significant bit first and read as it
//! stands — "123456789" gives `0x29B1` from `0xFFFF`, `0x31C3` from zero.
//! While `CRCBUSY` is set a CRC-32 reads the raw register, as §22.8.4 says.
//!
//! `CRCBUSY` follows §22.8.5: from the I/O interface a `CRCDATAIN` write
//! sets it and a written one clears it; with a channel as the source it is
//! that channel's `ENABLE`. `CRCZERO` is set when a computation completes —
//! the I/O interface's `CRCBUSY` cleared, or the channel's transaction
//! ended — with the checksum reading zero, and cleared, with `CRCERR`, when
//! a source is selected. `CRCCTRL` and `CRCCHKSUM` are enable-protected: with
//! a source selected, only a write that deselects it is taken.
//!
//! `CRCMODE` gives the source channel a memory CRC mode, in which its beats
//! are read and not written. Fetching the channel's first descriptor (from
//! `BASEADDR`) loads `CRCCHKSUM` with that descriptor's `DSTADDR`, the
//! `CHKINIT`. `CRCGEN` computes over the list and ends as any transaction
//! does. `CRCMON` compares the checksum at the end of the list with zero
//! (CRC-16) or the magic number (CRC-32): on a match it sets `TCMPL` and
//! goes back to the first descriptor for the next trigger; on a mismatch it
//! disables the channel with `TERR` and `CHSTATUS.CRCERR` (and
//! `CRCSTATUS.CRCERR`).
//!
//! The five interrupt lines are `ch0`…`ch3` — the interrupts of channels 0
//! to 3 — and `other`, every other channel's (DMAC_0 … DMAC_OTHER, NVIC 31 to
//! 35).
//!
//! Sources: the DS section above; offsets, reset values and descriptor
//! layout from the SAMD51 DFP's `component/dmac.h` (Apache-2.0, © Microchip
//! Technology Inc.). No emulator source of any licence was consulted.

use alloc::vec::Vec;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.dmac";
const STATE_VERSION: u32 = 4;

/// The input line of event user `DMAC_CHk`: `EV_INPUT + k`.
const EV_INPUT: u32 = 0x60;
/// The channels with an event input, and with an event output.
const EV_IN_CHANNELS: u32 = 8;
const EV_OUTPUTS: [&str; 4] = ["ev-ch0", "ev-ch1", "ev-ch2", "ev-ch3"];

const EVIE: u32 = 1 << 6;
const EVOE: u32 = 1 << 7;
const EVACT_TRIG: u32 = 1;
const EVACT_CTRIG: u32 = 2;
const EVACT_CBLOCK: u32 = 3;
const EVACT_SUSPEND: u32 = 4;
const EVACT_RESUME: u32 = 5;
const EVACT_SSKIP: u32 = 6;
const EVOSEL_BLOCK: u16 = 1;
const EVOSEL_BEAT: u16 = 3;

/// The channels.
pub const CHANNELS: usize = 32;
/// The highest trigger source number (`QSPI_DMAC_ID_TX` is 84).
pub const MAX_TRIGGER: u32 = 0x55;
/// How many actions one trigger may run before the loop stops.
pub const MAX_ACTIONS: usize = 1 << 16;

const SWRST: u32 = 1 << 0;
const DMAENABLE: u32 = 1 << 1;

const CH_SWRST: u32 = 1 << 0;
const CH_ENABLE: u32 = 1 << 1;
const CHCTRLA_MASK: u32 = 0x3f33_7f42;

const TERR: u32 = 1 << 0;
const TCMPL: u32 = 1 << 1;
const SUSP: u32 = 1 << 2;

const PEND: u32 = 1 << 0;
const BUSY: u32 = 1 << 1;
const FERR: u32 = 1 << 2;
const CH_CRCERR: u32 = 1 << 3;

const CRCBUSY: u32 = 1 << 0;
const CRCZERO: u32 = 1 << 1;
const CRCERR: u32 = 1 << 2;
const CRCSRC_IO: u32 = 1;
const CRCMODE_GEN: u32 = 3;
const CRCMODE_MON: u32 = 2;
/// What `CRCCHKSUM` reads after a CRC-32 over a block and its own CRC
/// (§22.6.3.10).
const CRC32_MAGIC: u32 = 0x2144_df1c;

const VALID: u16 = 1 << 0;

const TRIGACT_BURST: u32 = 2;
const TRIGACT_TRANSACTION: u32 = 3;

/// One transfer descriptor, as it sits in SRAM.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Desc {
    btctrl: u16,
    btcnt: u16,
    src: u32,
    dst: u32,
    next: u32,
}

impl Desc {
    fn from_bytes(b: &[u8; 16]) -> Desc {
        let w = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        Desc {
            btctrl: u16::from_le_bytes([b[0], b[1]]),
            btcnt: u16::from_le_bytes([b[2], b[3]]),
            src: w(4),
            dst: w(8),
            next: w(12),
        }
    }

    fn to_bytes(self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[0..2].copy_from_slice(&self.btctrl.to_le_bytes());
        b[2..4].copy_from_slice(&self.btcnt.to_le_bytes());
        b[4..8].copy_from_slice(&self.src.to_le_bytes());
        b[8..12].copy_from_slice(&self.dst.to_le_bytes());
        b[12..16].copy_from_slice(&self.next.to_le_bytes());
        b
    }

    fn beat(&self) -> u32 {
        1 << (self.btctrl >> 8 & 3).min(2)
    }

    fn blockact(&self) -> u16 {
        self.btctrl >> 3 & 3
    }

    /// The addresses of the next beat.
    fn addresses(&self) -> (u32, u32) {
        let beat = self.beat();
        let step = 1u32 << (self.btctrl >> 13 & 7);
        let stepsel = self.btctrl >> 12 & 1 != 0;
        let left = u32::from(self.btcnt);
        let src = if self.btctrl >> 10 & 1 != 0 {
            let s = if stepsel { step } else { 1 };
            self.src.wrapping_sub(left.wrapping_mul(beat).wrapping_mul(s))
        } else {
            self.src
        };
        let dst = if self.btctrl >> 11 & 1 != 0 {
            let s = if stepsel { 1 } else { step };
            self.dst.wrapping_sub(left.wrapping_mul(beat).wrapping_mul(s))
        } else {
            self.dst
        };
        (src, dst)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Channel {
    ctrla: u32,
    ctrlb: u32,
    prilvl: u32,
    evctrl: u32,
    inten: u32,
    flag: u32,
    status: u32,
    suspended: bool,
    /// The descriptor of the block under way, once fetched.
    ongoing: Option<Desc>,
}

impl Channel {
    fn enabled(&self) -> bool {
        self.ctrla & CH_ENABLE != 0
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    ctrl: u32,
    crcctrl: u32,
    crcdatain: u32,
    crcchksum: u32,
    crcstatus: u32,
    dbgctrl: u32,
    swtrig: u32,
    prictrl0: u32,
    intpend_id: u32,
    baseaddr: u32,
    wrbaddr: u32,
    ch: [Channel; CHANNELS],
    /// The trigger inputs' levels.
    triggers: [bool; MAX_TRIGGER as usize + 1],
    /// Trigger inputs that rose since an action on them last acknowledged
    /// them, bit *n* for `trigN`.
    tlatch: u128,
    /// A transfer loop is running: a request that arrives now is the loop's
    /// to take. Never saved: a snapshot is taken between accesses.
    running: bool,
    /// The tick of `clock` the controller stands at.
    tick: u64,
    /// The event inputs' levels.
    ev_in: u32,
    /// Channels holding an event a `TRIG`, `CTRIG` or `CBLOCK` action waits
    /// for.
    ev_latch: u32,
    /// Channels whose next block suspend an `SSKIP` event skips.
    sskip: u32,
}

impl State {
    fn fresh() -> State {
        State {
            ctrl: 0,
            crcctrl: 0,
            crcdatain: 0,
            crcchksum: 0,
            crcstatus: 0,
            dbgctrl: 0,
            swtrig: 0,
            prictrl0: 0x4040_4040,
            intpend_id: 0,
            baseaddr: 0,
            wrbaddr: 0,
            ch: [Channel::default(); CHANNELS],
            triggers: [false; MAX_TRIGGER as usize + 1],
            tlatch: 0,
            running: false,
            tick: 0,
            ev_in: 0,
            ev_latch: 0,
            sskip: 0,
        }
    }

    /// The `CRCSRC` field.
    fn crcsrc(&self) -> u32 {
        self.crcctrl >> 8 & 0x3f
    }

    /// The channel the CRC engine takes its data from, if one.
    fn crc_channel(&self) -> Option<usize> {
        let src = self.crcsrc();
        (src >= 0x20).then(|| (src - 0x20) as usize)
    }

    /// Channel `n`'s memory CRC mode (`CRCGEN` or `CRCMON`), if it is the
    /// CRC source in one.
    fn crc_memory_mode(&self, n: usize) -> Option<u32> {
        let mode = self.crcctrl >> 14 & 3;
        (self.crc_channel() == Some(n) && matches!(mode, CRCMODE_MON | CRCMODE_GEN)).then_some(mode)
    }

    fn crc32(&self) -> bool {
        self.crcctrl >> 2 & 3 == 1
    }

    /// `CRCSTATUS.CRCBUSY`.
    fn crc_busy(&self) -> bool {
        match self.crc_channel() {
            Some(n) => self.ch[n].enabled(),
            None => self.crcstatus & CRCBUSY != 0,
        }
    }

    /// Run the engine over `bytes`.
    fn crc_feed(&mut self, bytes: &[u8]) {
        for &b in bytes {
            if self.crc32() {
                let mut r = self.crcchksum ^ u32::from(b.reverse_bits()) << 24;
                for _ in 0..8 {
                    r = if r & 0x8000_0000 != 0 { r << 1 ^ 0x04c1_1db7 } else { r << 1 };
                }
                self.crcchksum = r;
            } else {
                let mut r = (self.crcchksum as u16) ^ u16::from(b) << 8;
                for _ in 0..8 {
                    r = if r & 0x8000 != 0 { r << 1 ^ 0x1021 } else { r << 1 };
                }
                self.crcchksum = u32::from(r);
            }
        }
    }

    /// What `CRCCHKSUM` reads: a CRC-32 bit-reversed and complemented once
    /// the engine is not busy, anything else as it stands.
    fn crc_readout(&self) -> u32 {
        if self.crc32() {
            if self.crc_busy() {
                self.crcchksum
            } else {
                !self.crcchksum.reverse_bits()
            }
        } else {
            self.crcchksum & 0xffff
        }
    }

    /// A computation completed: `CRCZERO` says whether the checksum is zero.
    fn crc_complete(&mut self) {
        let zero = if self.crc32() {
            !self.crcchksum.reverse_bits() == 0
        } else {
            self.crcchksum & 0xffff == 0
        };
        self.crcstatus = self.crcstatus & !CRCZERO | if zero { CRCZERO } else { 0 };
    }

    /// Channel `n`'s event action, if its event input is on.
    fn evact(&self, n: usize) -> Option<u32> {
        let c = &self.ch[n];
        (n < EV_IN_CHANNELS as usize && c.evctrl & EVIE != 0).then_some(c.evctrl & 7)
    }

    fn intstatus(&self) -> u32 {
        (0..CHANNELS)
            .filter(|&n| self.ch[n].flag & self.ch[n].inten != 0)
            .fold(0, |m, n| m | 1 << n)
    }

    /// Whether channel `n` has a trigger waiting to be served.
    fn wants(&self, n: usize) -> bool {
        let c = &self.ch[n];
        if self.ctrl & DMAENABLE == 0 || !c.enabled() || c.suspended {
            return false;
        }
        let latched = self.ev_latch >> n & 1 != 0;
        if self.evact(n) == Some(EVACT_CBLOCK) && !latched {
            return false;
        }
        if self.swtrig >> n & 1 != 0 || c.status & PEND != 0 {
            return true;
        }
        let src = c.ctrla >> 8 & 0x7f;
        let request = src != 0
            && (self.triggers.get(src as usize).copied().unwrap_or(false)
                || self.tlatch >> src & 1 != 0);
        match self.evact(n) {
            // A peripheral request is served only with an event to go with it.
            Some(EVACT_TRIG | EVACT_CTRIG) => request && latched,
            _ => request,
        }
    }
}

/// What one action does to the bus, worked out under the lock and carried
/// out without it.
#[derive(Debug)]
enum Step {
    /// Fetch the descriptor at this address for channel `n`.
    Fetch(u32),
    /// Move one beat.
    Beat { src: u32, dst: u32, size: u32 },
}

/// A SAM D5x DMAC.
#[derive(Debug)]
pub struct Dmac {
    state: Mutex<State>,
}

fn layout(at: u32) -> Option<periph::Place> {
    if at >= 0x40 {
        let n = (at - 0x40) / 0x10;
        if n as usize >= CHANNELS {
            return None;
        }
        let base = 0x40 + n * 0x10;
        let id = 0x100 + n * 8;
        return Some(match at - base {
            0x0..=0x3 => (id, base, 4),
            0x4 => (id + 1, base + 4, 1),
            0x5 => (id + 2, base + 5, 1),
            0x6 => (id + 3, base + 6, 1),
            0xc => (id + 4, base + 0xc, 1),
            0xd => (id + 5, base + 0xd, 1),
            0xe => (id + 6, base + 0xe, 1),
            0xf => (id + 7, base + 0xf, 1),
            _ => return None,
        });
    }
    Some(match at {
        0x00 | 0x01 => (0, 0x00, 2),
        0x02 | 0x03 => (1, 0x02, 2),
        0x04..=0x07 => (2, 0x04, 4),
        0x08..=0x0b => (3, 0x08, 4),
        0x0c => (4, 0x0c, 1),
        0x0d => (5, 0x0d, 1),
        0x10..=0x13 => (6, 0x10, 4),
        0x14..=0x17 => (7, 0x14, 4),
        0x20 | 0x21 => (8, 0x20, 2),
        0x24..=0x27 => (9, 0x24, 4),
        0x28..=0x2b => (10, 0x28, 4),
        0x2c..=0x2f => (11, 0x2c, 4),
        0x30..=0x33 => (12, 0x30, 4),
        0x34..=0x37 => (13, 0x34, 4),
        0x38..=0x3b => (14, 0x38, 4),
        _ => return None,
    })
}

impl Dmac {
    /// Serve every channel that wants it, until none does. Called with no
    /// lock held; returns at once if a loop is already running further up.
    fn serve(&self, ctx: &mut Ctx<'_>) {
        {
            let mut s = self.state.lock();
            if s.running {
                return;
            }
            s.running = true;
        }
        let mut actions = 0;
        loop {
            let next = {
                let s = self.state.lock();
                (0..CHANNELS).find(|&n| s.wants(n))
            };
            let Some(n) = next else { break };
            if actions == MAX_ACTIONS {
                break;
            }
            actions += 1;
            self.action(ctx, n);
        }
        self.state.lock().running = false;
    }

    /// Run one trigger action on channel `n`.
    fn action(&self, ctx: &mut Ctx<'_>, n: usize) {
        let (trigact, burst) = {
            let mut s = self.state.lock();
            s.swtrig &= !(1 << n);
            let c = &mut s.ch[n];
            c.status = c.status & !PEND | BUSY;
            let out = (c.ctrla >> 20 & 3, (c.ctrla >> 24 & 0xf) + 1);
            // The acknowledge: a latched request is taken.
            let src = c.ctrla >> 8 & 0x7f;
            s.tlatch &= !(1u128 << src);
            if matches!(s.evact(n), Some(EVACT_TRIG | EVACT_CTRIG)) {
                s.ev_latch &= !(1 << n);
            }
            if n < EV_OUTPUTS.len() && s.ch[n].evctrl & (EVOE | 0x30) == (EVOE | 0x10) {
                ctx.pulse(n as u32);
            }
            out
        };
        let mut beats_left = match trigact {
            TRIGACT_BURST => burst,
            // A block (0), a transaction (3), and the reserved code 1, which
            // acts as a block here.
            _ => u32::MAX,
        };
        loop {
            // What to do next, decided under the lock.
            let step = {
                let mut s = self.state.lock();
                let base = s.baseaddr;
                let c = &mut s.ch[n];
                if !c.enabled() || c.suspended {
                    None
                } else {
                    match c.ongoing {
                        None => Some(Step::Fetch(base.wrapping_add(16 * n as u32))),
                        // A block with no beats left completes.
                        Some(d) if d.btcnt == 0 => None,
                        Some(d) => {
                            let (src, dst) = d.addresses();
                            Some(Step::Beat {
                                src,
                                dst,
                                size: d.beat(),
                            })
                        }
                    }
                }
            };
            match step {
                None => {
                    let done = self.complete_block(ctx, n);
                    if !done || trigact != TRIGACT_TRANSACTION {
                        break;
                    }
                }
                Some(Step::Fetch(at)) => {
                    if !self.fetch(ctx, n, at) {
                        break;
                    }
                }
                Some(Step::Beat { src, dst, size }) => {
                    let mut buf = [0u8; 4];
                    let buf = &mut buf[..size as usize];
                    let memory_crc = self.state.lock().crc_memory_mode(n).is_some();
                    let ok = ctx.bus_read(src, buf) && (memory_crc || ctx.bus_write(dst, buf));
                    let mut s = self.state.lock();
                    if ok && s.crc_channel() == Some(n) {
                        s.crc_feed(buf);
                    }
                    let c = &mut s.ch[n];
                    if !ok {
                        // §22.6.2.9: the channel is disabled, the count is
                        // not decremented, and the descriptor written back.
                        c.flag |= TERR;
                        c.ctrla &= !CH_ENABLE;
                        c.status &= !BUSY;
                        let d = c.ongoing;
                        let wrb = s.wrbaddr.wrapping_add(16 * n as u32);
                        drop(s);
                        if let Some(d) = d {
                            ctx.bus_write(wrb, &d.to_bytes());
                        }
                        return;
                    }
                    if let Some(d) = c.ongoing.as_mut() {
                        if n < EV_OUTPUTS.len()
                            && c.evctrl & (EVOE | 0x30) == EVOE
                            && d.btctrl >> 1 & 3 == EVOSEL_BEAT
                        {
                            ctx.pulse(n as u32);
                        }
                        d.btcnt -= 1;
                        if d.btcnt == 0 {
                            continue;
                        }
                    }
                    beats_left = beats_left.saturating_sub(1);
                    if beats_left == 0 {
                        // The burst is done: write the count back.
                        let d = c.ongoing;
                        let wrb = s.wrbaddr.wrapping_add(16 * n as u32);
                        drop(s);
                        if let Some(d) = d {
                            ctx.bus_write(wrb, &d.to_bytes());
                        }
                        break;
                    }
                }
            }
        }
        let mut s = self.state.lock();
        s.ch[n].status &= !BUSY;
    }

    /// Fetch the descriptor at `at` into channel `n`, writing it to the
    /// write-back section. False if it was not valid.
    fn fetch(&self, ctx: &mut Ctx<'_>, n: usize, at: u32) -> bool {
        let mut raw = [0u8; 16];
        let read = ctx.bus_read(at, &mut raw);
        let d = Desc::from_bytes(&raw);
        let wrb = {
            let mut s = self.state.lock();
            let wrb = s.wrbaddr.wrapping_add(16 * n as u32);
            let c = &mut s.ch[n];
            if !read || d.btctrl & VALID == 0 {
                c.suspended = true;
                c.flag |= SUSP;
                c.status |= FERR;
                c.status &= !BUSY;
                return false;
            }
            c.ongoing = Some(d);
            if s.crc_memory_mode(n).is_some() && at == s.baseaddr.wrapping_add(16 * n as u32) {
                s.crcchksum = d.dst;
            }
            wrb
        };
        ctx.bus_write(wrb, &d.to_bytes());
        true
    }

    /// The block on channel `n` has no beats left: finish it, and fetch the
    /// next. True if the channel goes straight on to another block.
    fn complete_block(&self, ctx: &mut Ctx<'_>, n: usize) -> bool {
        let (wrb, d) = {
            let mut s = self.state.lock();
            let wrb = s.wrbaddr.wrapping_add(16 * n as u32);
            let c = &mut s.ch[n];
            let Some(mut d) = c.ongoing else { return false };
            d.btctrl &= !VALID;
            let act = d.blockact();
            // A monitored list's end says TCMPL or TERR by its compare.
            let monitor_end = d.next == 0 && s.crc_memory_mode(n) == Some(CRCMODE_MON);
            let c = &mut s.ch[n];
            if act & 1 != 0 && !monitor_end {
                c.flag |= TCMPL;
            }
            if n < EV_OUTPUTS.len()
                && c.evctrl & (EVOE | 0x30) == EVOE
                && d.btctrl >> 1 & 3 == EVOSEL_BLOCK
            {
                ctx.pulse(n as u32);
            }
            if act & 2 != 0 {
                if s.sskip >> n & 1 != 0 {
                    s.sskip &= !(1 << n);
                } else {
                    let c = &mut s.ch[n];
                    c.suspended = true;
                    c.flag |= SUSP;
                }
            }
            s.ev_latch &= !(1 << n);
            let crc_end = d.next == 0 && s.crc_channel() == Some(n);
            let monitor = s.crc_memory_mode(n) == Some(CRCMODE_MON);
            let c = &mut s.ch[n];
            c.ongoing = None;
            if d.next == 0 {
                c.ctrla &= !CH_ENABLE;
            }
            if crc_end {
                s.crc_complete();
            }
            if crc_end && monitor {
                // §22.6.3.10: compare at the end of the list.
                let expect = if s.crc32() { CRC32_MAGIC } else { 0 };
                let matched = s.crc_readout() == expect;
                let c = &mut s.ch[n];
                if matched {
                    // Back to the first descriptor, for the next trigger.
                    c.ctrla |= CH_ENABLE;
                    c.flag |= TCMPL;
                } else {
                    c.flag |= TERR;
                    c.status |= CH_CRCERR;
                    s.crcstatus |= CRCERR;
                }
            }
            (wrb, d)
        };
        ctx.bus_write(wrb, &d.to_bytes());
        if d.next == 0 {
            return false;
        }
        if !self.fetch(ctx, n, d.next) {
            return false;
        }
        !self.state.lock().ch[n].suspended
    }

    fn read_ch(s: &State, n: usize, reg: u32) -> u32 {
        let c = &s.ch[n];
        match reg {
            0 => c.ctrla,
            1 => c.ctrlb,
            2 => c.prilvl,
            3 => c.evctrl,
            4 | 5 => c.inten,
            6 => c.flag,
            _ => c.status,
        }
    }

    fn write_ch(s: &mut State, n: usize, reg: u32, v: u32, m: u32) {
        let c = &mut s.ch[n];
        match reg {
            0 => {
                if v & CH_SWRST != 0 && !c.enabled() {
                    *c = Channel::default();
                    return;
                }
                let was = c.enabled();
                // Everything but ENABLE is enable-protected.
                let writable = if was { CH_ENABLE } else { CHCTRLA_MASK };
                c.ctrla = merge(c.ctrla, v, m & writable) & CHCTRLA_MASK;
                if c.enabled() && !was {
                    c.ongoing = None;
                    c.suspended = false;
                    c.status &= !FERR;
                } else if was && !c.enabled() {
                    c.status &= !(PEND | BUSY);
                }
            }
            1 => {
                c.ctrlb = 0;
                match v & 3 {
                    1 => {
                        c.suspended = true;
                        c.flag |= SUSP;
                    }
                    2 => {
                        c.suspended = false;
                        c.status &= !FERR;
                    }
                    _ => {}
                }
            }
            2 => c.prilvl = v & 3,
            3 => c.evctrl = v & 0xf7,
            4 => c.inten &= !v,
            5 => c.inten |= v & 7,
            6 => c.flag &= !v,
            7 => c.status &= !(v & CH_CRCERR),
            _ => {}
        }
    }
}

impl Peripheral for Dmac {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTPEND and each channel's CHINTFLAG (§22.5.8).
        periph::exempt_where(offset, |b| {
            (0x20..0x22).contains(&b) || (0x40..0x240).contains(&b) && (b - 0x40) % 0x10 == 0x0e
        })
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| {
            if id >= 0x100 {
                let n = ((id - 0x100) / 8) as usize;
                return Dmac::read_ch(&s, n, (id - 0x100) % 8);
            }
            match id {
                0 => s.ctrl,
                1 => s.crcctrl,
                2 => s.crcdatain,
                3 => s.crc_readout(),
                4 => s.crcstatus & !CRCBUSY | u32::from(s.crc_busy()),
                5 => s.dbgctrl,
                6 => s.swtrig,
                7 => s.prictrl0,
                8 => {
                    // The lowest channel with an interrupt pending, its
                    // flags and its status.
                    let n = (0..CHANNELS)
                        .find(|&n| s.ch[n].flag != 0)
                        .unwrap_or(s.intpend_id as usize);
                    let c = &s.ch[n];
                    let st = c.status;
                    n as u32
                        | c.flag << 8
                        | u32::from(st & CH_CRCERR != 0) << 12
                        | u32::from(st & FERR != 0) << 13
                        | u32::from(st & BUSY != 0) << 14
                        | u32::from(st & PEND != 0) << 15
                }
                9 => s.intstatus(),
                10 => (0..CHANNELS)
                    .filter(|&n| s.ch[n].status & BUSY != 0)
                    .fold(0, |m, n| m | 1 << n),
                11 => (0..CHANNELS)
                    .filter(|&n| s.ch[n].status & PEND != 0)
                    .fold(0, |m, n| m | 1 << n),
                13 => s.baseaddr,
                14 => s.wrbaddr,
                _ => 0,
            }
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        {
            let mut s = self.state.lock();
            write_regs(offset, value, mask, layout, |id, v, m| {
                if id >= 0x100 {
                    let n = ((id - 0x100) / 8) as usize;
                    Dmac::write_ch(&mut s, n, (id - 0x100) % 8, v, m);
                    return;
                }
                match id {
                    0 => {
                        if v & SWRST != 0 && s.ctrl & DMAENABLE == 0 {
                            let triggers = s.triggers;
                            *s = State::fresh();
                            s.triggers = triggers;
                        } else {
                            s.ctrl = merge(s.ctrl, v, m) & 0x0f02;
                        }
                    }
                    1 => {
                        let new = merge(s.crcctrl, v, m) & 0xff0f;
                        // Enable-protected: with a source selected, only
                        // deselecting it is taken.
                        if s.crcsrc() == 0 || new >> 8 & 0x3f == 0 {
                            if s.crcsrc() == 0 && new >> 8 & 0x3f != 0 {
                                s.crcstatus &= !(CRCZERO | CRCERR | CRCBUSY);
                            }
                            s.crcctrl = new;
                        }
                    }
                    2 => {
                        s.crcdatain = merge(s.crcdatain, v, m);
                        if s.crcsrc() == CRCSRC_IO {
                            let n = 1usize << (s.crcctrl & 3).min(2);
                            let bytes = s.crcdatain.to_le_bytes();
                            s.crc_feed(&bytes[..n]);
                            s.crcstatus |= CRCBUSY;
                        }
                    }
                    3 => {
                        if s.crcsrc() == 0 {
                            s.crcchksum = merge(s.crcchksum, v, m);
                        }
                    }
                    4 => {
                        if s.crcsrc() == CRCSRC_IO && v & CRCBUSY != 0 && s.crcstatus & CRCBUSY != 0 {
                            s.crcstatus &= !CRCBUSY;
                            s.crc_complete();
                        }
                    }
                    5 => s.dbgctrl = v & 1,
                    6 => s.swtrig |= v & m,
                    7 => s.prictrl0 = merge(s.prictrl0, v, m),
                    8 => {
                        // ID selects the channel; the flag bits clear its
                        // flags.
                        let n = (v & 0x1f) as usize;
                        if m & 0x1f != 0 {
                            s.intpend_id = n as u32;
                        }
                        let n = s.intpend_id as usize;
                        s.ch[n].flag &= !(v >> 8 & 7);
                        if v >> 12 & 1 != 0 {
                            s.ch[n].status &= !CH_CRCERR;
                        }
                    }
                    13 => s.baseaddr = merge(s.baseaddr, v, m) & !0xf,
                    14 => s.wrbaddr = merge(s.wrbaddr, v, m) & !0xf,
                    _ => {}
                }
            });
        }
        self.serve(ctx);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["ch0", "ch1", "ch2", "ch3", "other"]
    }

    fn irq(&self) -> u32 {
        let pending = self.state.lock().intstatus();
        (pending & 0xf) | u32::from(pending & !0xf != 0) << 4
    }

    fn outputs(&self) -> &[&'static str] {
        &EV_OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        if let Some(k) = crate::machine::validate::port_index(port, "ev", EV_IN_CHANNELS) {
            return Some(EV_INPUT + k);
        }
        let n: u32 = port.strip_prefix("trig")?.parse().ok()?;
        ((1..=MAX_TRIGGER).contains(&n) && alloc::format!("trig{n}") == port).then_some(n)
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        if line >= EV_INPUT {
            let n = (line - EV_INPUT) as usize;
            let mut s = self.state.lock();
            let rose = level.is_high() && s.ev_in >> n & 1 == 0;
            s.ev_in = s.ev_in & !(1 << n) | u32::from(level.is_high()) << n;
            if !rose {
                return;
            }
            let src = s.ch[n].ctrla >> 8 & 0x7f;
            match s.evact(n) {
                Some(EVACT_TRIG) if src == 0 => {
                    if s.ch[n].enabled() {
                        s.ch[n].status |= PEND;
                    }
                }
                Some(EVACT_TRIG | EVACT_CTRIG | EVACT_CBLOCK) => s.ev_latch |= 1 << n,
                Some(EVACT_SUSPEND) => {
                    let c = &mut s.ch[n];
                    if c.enabled() {
                        c.suspended = true;
                        c.flag |= SUSP;
                    }
                }
                Some(EVACT_RESUME) => {
                    let c = &mut s.ch[n];
                    c.suspended = false;
                    c.flag &= !SUSP;
                    c.status &= !FERR;
                }
                Some(EVACT_SSKIP) => {
                    if s.ch[n].suspended {
                        let c = &mut s.ch[n];
                        c.suspended = false;
                        c.flag &= !SUSP;
                    } else {
                        s.sskip |= 1 << n;
                    }
                }
                _ => {}
            }
            // Served from `advance`, a tick on, as a peripheral request is.
            return;
        }
        {
            let mut s = self.state.lock();
            let rose = level.is_high() && !s.triggers[line as usize];
            s.triggers[line as usize] = level.is_high();
            if rose {
                s.tlatch |= 1u128 << line;
            }
            if rose && s.running {
                // Taken by the loop that is running: mark the channels it
                // triggers pending, so the loop sees them.
                for c in s.ch.iter_mut() {
                    if c.enabled() && c.ctrla >> 8 & 0x7f == line {
                        c.status |= PEND;
                    }
                }
            }
        }
        // Served from `advance`, a tick on, once this delivery is over;
        // see the module docs.
        let _ = ctx;
    }

    const LAZY: bool = true;

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        (0..CHANNELS)
            .any(|n| s.wants(n))
            .then_some(s.tick + 1)
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        {
            let mut s = self.state.lock();
            if to <= s.tick {
                return;
            }
            s.tick = to;
        }
        self.serve(ctx);
    }

    fn bind(&self, ctx: &crate::machine::realize::BindCtx<'_>) -> Result<()> {
        if ctx.space().is_none() {
            return Err(crate::core::error::Error::Config {
                at: alloc::string::String::from(ctx.path()),
                message: alloc::string::String::from(
                    "a DMAC needs `space = …`: it fetches descriptors and moves data over a bus",
                ),
            });
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let (triggers, ev_in) = (s.triggers, s.ev_in);
        *s = State::fresh();
        s.triggers = triggers;
        s.ev_in = ev_in;
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        for line in 0..EV_OUTPUTS.len() as u32 {
            ctx.drive(line, Level::Low);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        for v in [
            s.ctrl, s.crcctrl, s.crcdatain, s.crcchksum, s.crcstatus, s.dbgctrl, s.swtrig,
            s.prictrl0, s.intpend_id, s.baseaddr, s.wrbaddr,
        ] {
            w.write_u32(v)?;
        }
        for c in &s.ch {
            for v in [c.ctrla, c.ctrlb, c.prilvl, c.evctrl, c.inten, c.flag, c.status] {
                w.write_u32(v)?;
            }
            w.write_bool(c.suspended)?;
            match c.ongoing {
                Some(d) => {
                    w.write_bool(true)?;
                    w.write_bytes(&d.to_bytes())?;
                }
                None => w.write_bool(false)?,
            }
        }
        let triggers: Vec<u8> = s.triggers.iter().map(|t| u8::from(*t)).collect();
        w.write_bytes(&triggers)?;
        w.write_u64(s.tick)?;
        w.write_u32(s.ev_in)?;
        w.write_u32(s.ev_latch)?;
        w.write_u32(s.sskip)?;
        w.write_u64(s.tlatch as u64)?;
        w.write_u64((s.tlatch >> 64) as u64)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh();
        s.ctrl = r.read_u32()? & 0x0f02;
        s.crcctrl = r.read_u32()? & 0xff0f;
        s.crcdatain = r.read_u32()?;
        s.crcchksum = r.read_u32()?;
        s.crcstatus = r.read_u32()? & 7;
        s.dbgctrl = r.read_u32()? & 1;
        s.swtrig = r.read_u32()?;
        s.prictrl0 = r.read_u32()?;
        s.intpend_id = r.read_u32()? & 0x1f;
        s.baseaddr = r.read_u32()? & !0xf;
        s.wrbaddr = r.read_u32()? & !0xf;
        for c in &mut s.ch {
            c.ctrla = r.read_u32()? & CHCTRLA_MASK;
            c.ctrlb = r.read_u32()?;
            c.prilvl = r.read_u32()? & 3;
            c.evctrl = r.read_u32()? & 0xf7;
            c.inten = r.read_u32()? & 7;
            c.flag = r.read_u32()? & 7;
            c.status = r.read_u32()? & 0xf;
            c.suspended = r.read_bool()?;
            c.ongoing = if r.read_bool()? {
                let b = r.read_bytes()?;
                let raw: [u8; 16] = b.try_into().map_err(|_| crate::core::error::Error::Config {
                    at: alloc::string::String::from(CLASS_NAME),
                    message: alloc::string::String::from("a descriptor in the snapshot is not 16 bytes"),
                })?;
                Some(Desc::from_bytes(&raw))
            } else {
                None
            };
        }
        let triggers = r.read_bytes()?;
        for (t, v) in s.triggers.iter_mut().zip(triggers) {
            *t = *v != 0;
        }
        s.tick = r.read_u64()?;
        s.ev_in = r.read_u32()? & 0xff;
        s.ev_latch = r.read_u32()? & 0xff;
        s.sskip = r.read_u32()? & 0xff;
        let lo = u128::from(r.read_u64()?);
        let hi = u128::from(r.read_u64()?);
        s.tlatch = (lo | hi << 64) & ((1u128 << (MAX_TRIGGER + 1)) - 1);
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.dmac` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x DMAC: 32 channels of linked descriptors in SRAM, software and peripheral triggers",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Dmac>> {
    periph::build(props, |_, _| {
        Ok(Dmac {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &["ch0", "ch1", "ch2", "ch3", "other"])
        .port_bank(alloc::string::String::from("trig"), PortDir::In, MAX_TRIGGER + 1)
        .port_bank(alloc::string::String::from("ev"), PortDir::In, EV_IN_CHANNELS)
        .port_bank(alloc::string::String::from("ev-ch"), PortDir::Out, EV_OUTPUTS.len() as u32)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};
    use alloc::sync::Arc;

    /// A DMAC on a space with 64 KiB of RAM at 0x20000000.
    fn dmac() -> (Block<Dmac>, Arc<AddressSpace>) {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let ram = Arc::new(RamStore::new(0x1_0000));
        space
            .topology()
            .map(Region::ram("ram", ram), 0x2000_0000)
            .unwrap();
        let d = build(&Props::new()).unwrap();
        d.attach_bus(&space, RequesterId(7));
        (d, space)
    }

    fn put(space: &AddressSpace, at: u32, bytes: &[u8]) {
        space.write_bytes(u64::from(at), bytes, MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u32, len: usize) -> Vec<u8> {
        let mut b = alloc::vec![0u8; len];
        space.read_bytes(u64::from(at), &mut b, MemAttrs::DEFAULT).unwrap();
        b
    }

    fn desc(btctrl: u16, btcnt: u16, src: u32, dst: u32, next: u32) -> [u8; 16] {
        Desc {
            btctrl,
            btcnt,
            src,
            dst,
            next,
        }
        .to_bytes()
    }

    const BASE: u32 = 0x2000_0000;
    const WRB: u32 = 0x2000_0200;

    #[test]
    fn a_software_triggered_block_copies_memory_and_completes() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, b"hello, samd51!!!");
        // Word beats, both sides incrementing, BLOCKACT = INT: SRCADDR and
        // DSTADDR are the ends.
        let btctrl = VALID | 1 << 3 | 2 << 8 | 1 << 10 | 1 << 11;
        put(&space, BASE, &desc(btctrl, 4, 0x2000_1010, 0x2000_2010, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke_n(0x4d, 1, TCMPL); // CHINTENSET
        d.poke(0x40, CH_ENABLE); // TRIGSRC 0, TRIGACT block
        assert_eq!(get(&space, 0x2000_2000, 16), [0; 16], "nothing until triggered");
        d.poke(0x10, 1); // SWTRIG0
        assert_eq!(get(&space, 0x2000_2000, 16), b"hello, samd51!!!");
        assert_eq!(d.peek_n(0x4e, 1), TCMPL);
        assert_eq!(d.irq(), 1, "channel 0's line");
        assert_eq!(d.peek(0x40) & CH_ENABLE, 0, "the last block disables the channel");
        let wb = Desc::from_bytes(&get(&space, WRB, 16).try_into().unwrap());
        assert_eq!(wb.btctrl & VALID, 0, "written back invalid");
        assert_eq!(wb.btcnt, 0);
        assert_eq!(d.peek(0x10), 0, "the software trigger cleared");
    }

    #[test]
    fn a_burst_action_moves_burstlen_beats_and_linked_blocks_follow() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, &[1, 2, 3, 4, 5, 6]);
        // Byte beats from an incrementing source to a fixed destination:
        // the last byte written wins.
        let btctrl = VALID | 1 << 10;
        put(&space, BASE, &desc(btctrl, 4, 0x2000_1004, 0x2000_3000, 0x2000_0400));
        put(&space, 0x2000_0400, &desc(btctrl | 1 << 3, 2, 0x2000_1006, 0x2000_3001, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        // Burst of two beats per trigger.
        d.poke(0x40, CH_ENABLE | TRIGACT_BURST << 20 | 1 << 24);
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_3000, 1), [2]);
        let wb = Desc::from_bytes(&get(&space, WRB, 16).try_into().unwrap());
        assert_eq!(wb.btcnt, 2, "the count written back mid-block");
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_3000, 1), [4]);
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_3001, 1), [6], "the linked block");
        assert_eq!(d.peek_n(0x4e, 1), TCMPL);
    }

    #[test]
    fn a_peripheral_request_is_served_while_it_stays_high() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, &[9, 8, 7]);
        let btctrl = VALID | 1 << 10;
        put(&space, BASE, &desc(btctrl, 3, 0x2000_1003, 0x2000_3000, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        // Trigger 5 (SERCOM0 TX), one beat a burst.
        d.poke(0x40, CH_ENABLE | 5 << 8 | TRIGACT_BURST << 20);
        d.shared().run(|p, ctx| p.set_input(ctx, 5, Level::High));
        assert_eq!(get(&space, 0x2000_3000, 1), [0], "nothing inside the delivery");
        periph::run_for(&d, 1);
        assert_eq!(get(&space, 0x2000_3000, 1), [7], "a tick later, all three while it stayed high");
        assert_eq!(d.peek(0x40) & CH_ENABLE, 0);
    }

    #[test]
    fn an_invalid_descriptor_suspends_with_a_fetch_error() {
        let (d, space) = dmac();
        put(&space, BASE, &desc(0, 4, 0, 0, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        d.poke(0x10, 1);
        assert_eq!(d.peek_n(0x4e, 1), SUSP);
        assert_eq!(d.peek_n(0x4f, 1) & FERR, FERR);
    }

    fn event(d: &Block<Dmac>, k: u32) {
        d.shared().input(|p, ctx| {
            p.set_input(ctx, EV_INPUT + k, Level::High);
            p.set_input(ctx, EV_INPUT + k, Level::Low);
        });
    }

    #[test]
    fn an_event_triggers_a_channel_and_a_block_end_is_an_event() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, &[1, 2, 3, 4]);
        // A block of four beats, EVOSEL = BLOCK.
        put(&space, BASE, &desc(VALID | EVOSEL_BLOCK << 1 | 1 << 10 | 1 << 11, 4, 0x2000_1004, 0x2000_2004, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke_n(0x46, 1, EVOE | EVIE | EVACT_TRIG);
        d.poke(0x40, CH_ENABLE);
        event(&d, 0);
        assert_eq!(crate::core::device::Device::next_event_tick(&d), Some(1), "served a tick later");
        let drives = d.shared().run(|p, ctx| {
            p.advance(ctx, 1);
            alloc::format!("{ctx:?}")
        });
        assert_eq!(get(&space, 0x2000_2000, 4), [1, 2, 3, 4]);
        assert!(drives.contains("(0, High), (0, Low)"), "ev-ch0 pulsed: {drives}");
    }

    #[test]
    fn suspend_and_resume_events() {
        let (d, _) = dmac();
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke_n(0x46, 1, EVIE | EVACT_SUSPEND);
        d.poke(0x40, CH_ENABLE);
        event(&d, 0);
        assert_eq!(d.peek_n(0x4e, 1) & SUSP, SUSP);
        d.poke(0x40, 0);
        d.poke_n(0x46, 1, EVIE | EVACT_RESUME);
        d.poke(0x40, CH_ENABLE);
        event(&d, 0);
        assert_eq!(d.peek_n(0x4e, 1) & SUSP, 0);
    }

    /// Feed `data` through `CRCDATAIN` a byte at a time, clearing
    /// `CRCBUSY` after each, and read the checksum.
    fn crc_io(d: &Block<Dmac>, poly: u32, init: u32, data: &[u8]) -> u32 {
        d.poke_n(0x02, 2, 0);
        d.poke(0x08, init);
        d.poke_n(0x02, 2, CRCSRC_IO << 8 | poly << 2);
        for &b in data {
            d.poke_n(0x04, 1, u32::from(b));
            assert_eq!(d.peek_n(0x0c, 1) & CRCBUSY, CRCBUSY);
            d.poke_n(0x0c, 1, CRCBUSY);
        }
        d.peek(0x08)
    }

    #[test]
    fn the_io_interface_gives_the_standard_check_values() {
        let (d, _) = dmac();
        // The "123456789" check values: CRC-32 (IEEE), and CRC-CCITT from
        // 0xFFFF and from zero.
        assert_eq!(crc_io(&d, 1, 0xffff_ffff, b"123456789"), 0xcbf4_3926);
        assert_eq!(crc_io(&d, 0, 0xffff, b"123456789"), 0x29b1);
        assert_eq!(crc_io(&d, 0, 0, b"123456789"), 0x31c3);
    }

    #[test]
    fn a_crc32_reads_raw_while_busy_and_crczero_follows_completion() {
        let (d, _) = dmac();
        d.poke(0x08, 0xffff_ffff);
        // CRC-32, words, from the I/O interface: "1234" in one write.
        d.poke_n(0x02, 2, CRCSRC_IO << 8 | 1 << 2 | 2);
        d.poke(0x04, u32::from_le_bytes(*b"1234"));
        let raw = d.peek(0x08);
        d.poke_n(0x0c, 1, CRCBUSY);
        assert_eq!(d.peek(0x08), !raw.reverse_bits(), "reversed and complemented once done");
        assert_eq!(d.peek(0x08), 0x9be3_e0a3, "CRC-32 of \"1234\"");
        assert_eq!(d.peek_n(0x0c, 1) & CRCZERO, 0);
        // Enable-protected: the checksum cannot be written with a source on.
        d.poke(0x08, 0);
        assert_eq!(d.peek(0x08), 0x9be3_e0a3);
        // A CRC-16 over data followed by its own CRC, high byte first, is
        // zero.
        let mut msg = b"123456789".to_vec();
        msg.extend_from_slice(&[0x29, 0xb1]);
        assert_eq!(crc_io(&d, 0, 0xffff, &msg), 0);
        assert_eq!(d.peek_n(0x0c, 1) & CRCZERO, CRCZERO);
    }

    #[test]
    fn a_channel_feeds_the_crc_as_it_copies() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, b"123456789");
        // Byte beats, both incrementing.
        let btctrl = VALID | 1 << 10 | 1 << 11;
        put(&space, BASE, &desc(btctrl, 9, 0x2000_1009, 0x2000_2009, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke(0x08, 0xffff_ffff);
        d.poke_n(0x02, 2, 0x20 << 8 | 1 << 2); // channel 0, CRC-32
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        assert_eq!(d.peek_n(0x0c, 1) & CRCBUSY, CRCBUSY, "busy while the channel is on");
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_2000, 9), b"123456789", "the data still moves");
        assert_eq!(d.peek_n(0x0c, 1) & CRCBUSY, 0);
        assert_eq!(d.peek(0x08), 0xcbf4_3926);
    }

    #[test]
    fn crcgen_reads_without_writing_from_chkinit() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, b"123456789");
        put(&space, 0x2000_2000, &[0xaa; 9]);
        let btctrl = VALID | 1 << 3 | 1 << 10;
        // DSTADDR is CHKINIT.
        put(&space, BASE, &desc(btctrl, 9, 0x2000_1009, 0xffff, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x02, 2, CRCMODE_GEN << 14 | 0x20 << 8); // CRC-16
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        d.poke(0x10, 1);
        assert_eq!(d.peek(0x08), 0x29b1);
        assert_eq!(d.peek_n(0x4e, 1), TCMPL);
        // CHKINIT (0xffff) is unmapped: a write there would have ended the
        // block with TERR rather than TCMPL.
    }

    #[test]
    fn crcmon_passes_a_good_block_and_flags_a_corrupt_one() {
        let (d, space) = dmac();
        // "123456789" and its CRC-32, low byte first: the magic number.
        let mut data = b"123456789".to_vec();
        data.extend_from_slice(&0xcbf4_3926u32.to_le_bytes());
        put(&space, 0x2000_1000, &data);
        let btctrl = VALID | 1 << 3 | 1 << 10;
        put(&space, BASE, &desc(btctrl, 13, 0x2000_100d, 0xffff_ffff, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x02, 2, CRCMODE_MON << 14 | 0x20 << 8 | 1 << 2);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        d.poke(0x10, 1);
        assert_eq!(d.peek_n(0x4e, 1), TCMPL, "a match");
        assert_eq!(d.peek(0x40) & CH_ENABLE, CH_ENABLE, "and the channel stays on");
        d.poke_n(0x4e, 1, TCMPL);
        // Corrupt one byte: the next pass, from CHKINIT again, fails.
        put(&space, 0x2000_1004, b"X");
        d.poke(0x10, 1);
        assert_eq!(d.peek_n(0x4e, 1), TERR);
        assert_eq!(d.peek_n(0x4f, 1) & CH_CRCERR, CH_CRCERR);
        assert_eq!(d.peek_n(0x0c, 1) & CRCERR, CRCERR);
        assert_eq!(d.peek(0x40) & CH_ENABLE, 0);
        assert_eq!(d.peek(0x20) >> 12 & 1, 1, "INTPEND.CRCERR");
        d.poke_n(0x4f, 1, CH_CRCERR);
        assert_eq!(d.peek_n(0x4f, 1) & CH_CRCERR, 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, space) = dmac();
        put(&space, BASE, &desc(VALID | 1 << 10, 4, 0x2000_1004, 0x2000_3000, 0));
        a.poke(0x34, BASE);
        a.poke(0x38, WRB);
        a.poke_n(0x00, 2, DMAENABLE);
        a.poke(0x40, CH_ENABLE | TRIGACT_BURST << 20);
        a.poke(0x10, 1);
        let (b, _) = dmac();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x40), a.peek(0x40));
    }
}
