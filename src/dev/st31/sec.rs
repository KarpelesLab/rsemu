//! The ST31 security block and reset controller, `st31.sec`.
//!
//! The registers at `0x4000_2180` (`docs/platforms/st31h320.md`, "Registers",
//! the notes' system/IO and security chapters):
//!
//! | Offset | Register | Reset |
//! | --- | --- | --- |
//! | `0x00` | reserved | reads `0xFFFF_FFFF` (observed) |
//! | `0x04` | `TRNG_VAL` | a random byte; `TRNG_BUSY` for 128 CPU cycles after a read |
//! | `0x08` | `TRNG_SRC` | the raw noise shift register (shifts left, observed) |
//! | `0x0C` | `SEC_ICR` | 0 at power-on; most bits kept across a warm reset |
//! | `0x10` | `SEC_CTRL` | `0x0002_4202`; `HW_RST_EN` and `INF_SW_RST` kept across a warm reset |
//! | `0x14` | `SEC_IO` | 0 |
//! | `0x18` | `SEC_STAT` | `0xDEx` pattern |
//! | `0x1C`…`0x28` | `TRNG_BUF0..3` | filled ≈2048 cycles after `TRNG_BUF_START` |
//! | `0x2C` | `SEC_STEP_COUNT_INC` | `0x7FF` |
//! | `0x30` | `SEC_STEP_COUNT_CLEAR_EN` | 0 |
//! | `0x34` | `PF_ENC_INDEX` | `0xFFFF_FFFF` on the ST31H320 (observed) |
//!
//! # The reset controller
//!
//! Everything that resets the chip goes through here, because `SEC_ICR` is
//! where the cause is recorded and `SEC_CTRL` is where the reaction is
//! chosen.
//!
//! * **Security events** arrive as pulses on `addr-err` (any block's bad
//!   address), `wdg-err` (the watchdog) and from inside this block (a wrong
//!   step-counter value). Each sets its `SEC_ICR` bit and takes the reaction
//!   `SEC_CTRL` selects: reset-and-run (a warm reset), `NMI_EN` (an NMI
//!   pulse), or `SAFESTATE_EN` (an NMI, then — 8192 CPU cycles later — an
//!   infinite reset). The notes' security chapter, "Reaction model".
//! * **Software reset**: `SEC_CTRL.SW_RST_REQ` written 1. With `INF_SW_RST`
//!   clear it is a warm reset with no cause flag (observed); with it set the
//!   chip goes mute until power is cycled (observed). Whether a pulse on the
//!   RST pin also releases an infinite reset could not be tested on silicon;
//!   this model lets the RST pin's rising edge release it, which is what a
//!   board whose host recovers the chip by toggling RST needs.
//! * **The RST pin** (`rst-pin`, a level; unwired reads high): with
//!   `SEC_CTRL.HW_RST_EN` set a low level holds the chip in reset and the
//!   rising edge releases it. With it clear, the edges only set
//!   `SEC_STAT.RST_FALL`/`RST_RISE` and raise `irq` (IRQ0) as `SEC_IO`
//!   enables.
//!
//! **Power-on.** `HW_RST_EN` resets to 0, yet an ISO 7816 card is silent
//! while the reader holds RST low and answers a fixed delay after it rises
//! (a logic capture of a working board shows the ATR 823 clocks after
//! RST rises). The
//! vendor boot ROM that decides this is not readable, so the model takes the
//! card's view: after a power-on the chip stays in reset until the RST pin is
//! first seen high. That is a stand-in for hidden ROM behaviour, not a
//! documented fact.
//!
//! A chip-level reset drives `chip-rst` high (every block's `rst` input and
//! the core's `hold`) for as long as the chip is held, and on release pulses
//! `cpu-reset` so the core runs its reset sequence through the ROM vector
//! table — the same path as power-on.
//!
//! # The step counter
//!
//! `S(k+1) = 2·S(k) + 1` from 0 up to `0xFFFF_FFFF`; only the next value is
//! accepted. `SEC_STEP_COUNT_CLEAR_EN` then the current value clears it to 0.
//! Anything else sets `STEP_COUNT_ERR` (bit 27) and reacts (observed). Every
//! accepted write pulses `step`, which the watchdog takes as a reload when it
//! is configured to.
//!
//! # The TRNG
//!
//! A seeded [`Stream`]: the board's `seed` mixed with this instance's path,
//! so a run is reproducible. `TRNG_BUSY` stays set 128 CPU cycles after a
//! `TRNG_VAL` read, and a buffer fill takes 2048 cycles, the documented
//! figures (135 and 2060 measured). `TRNG_ERR` never sets.
//!
//! The block publishes an [`EntropyMeter`] as [`ExportId::ENTROPY_METER`], so
//! `Machine::entropy_meter("se.sec")` (or whatever the instance path is) finds
//! it: a `TRNG_VAL` read is one draw of one byte, and a completed buffer fill
//! one draw of sixteen, counted when the fill lands in `TRNG_BUF0..3`. Debug
//! reads draw nothing. `TRNG_SRC`, the raw noise register, is not counted: it
//! does not draw on the conditioned stream.
//!
//! # Time
//!
//! The block is lazily advanced on the CPU clock (`clock`), one tick per CPU
//! cycle.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

use super::common;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.sec";
const STATE_VERSION: u32 = 1;
/// The decoded window.
pub const REGISTER_BYTES: u64 = 0x38;

/// `SEC_ICR` bits.
pub mod icr {
    /// A bad address.
    pub const ADDR_ERR: u32 = 1 << 0;
    /// A program/erase of a protected sector or special area.
    pub const NVM_PROTECT_ERR: u32 = 1 << 4;
    /// Watchdog expiry.
    pub const WDG_ERR: u32 = 1 << 8;
    /// RAM parity.
    pub const RAM_PAR_ERR: u32 = 1 << 11;
    /// A wrong step-counter value.
    pub const STEP_COUNT_ERR: u32 = 1 << 27;
    /// The two laser detector chains.
    pub const LASER: u32 = 3 << 28;
    /// The software scratch bits.
    pub const WARM_RST: u32 = 3 << 6;
    /// What a warm reset forces to zero: bits 31:30 and 25
    /// (`00-- --0- ---- ---- ---- ---- ---- -x--`).
    pub const WARM_CLEARS: u32 = (3 << 30) | (1 << 25);
    /// `LPU_ERR`, read-only (and never set: no LPU on the ST31H320).
    pub const LPU_ERR: u32 = 1 << 21;
}

/// `SEC_CTRL` bits.
pub mod ctrl {
    /// NMI reaction.
    pub const NMI_EN: u32 = 1 << 0;
    /// Start a TRNG buffer fill (self-clearing).
    pub const TRNG_BUF_START: u32 = 1 << 4;
    /// Safe-state reaction.
    pub const SAFESTATE_EN: u32 = 1 << 7;
    /// Software reset request.
    pub const SW_RST_REQ: u32 = 1 << 8;
    /// The next software reset is infinite.
    pub const INF_SW_RST: u32 = 1 << 9;
    /// The RST pin resets the chip.
    pub const HW_RST_EN: u32 = 1 << 10;
    /// Reset the TRNG buffers (self-clearing).
    pub const TRNG_BUF_RES: u32 = 1 << 12;
    /// Force the laser detectors to test their outputs.
    pub const LASER_TEST: u32 = 1 << 16;
    /// Reset value.
    pub const RESET: u32 = 0x0002_4202;
    /// The bits that survive a warm reset.
    pub const KEPT: u32 = HW_RST_EN | INF_SW_RST;
    /// The bits that read back: 21:0 less the two self-clearing ones and the
    /// write-only request.
    pub const MASK: u32 = 0x003f_ffff & !(TRNG_BUF_START | TRNG_BUF_RES | SW_RST_REQ);
}

/// `SEC_STAT` bits.
pub mod stat {
    /// `TRNG_VAL` was read less than 128 cycles ago.
    pub const TRNG_BUSY: u32 = 1 << 0;
    /// The RST pin's level.
    pub const RST_VALUE: u32 = 1 << 1;
    /// A rising edge on RST.
    pub const RST_RISE: u32 = 1 << 2;
    /// A falling edge on RST.
    pub const RST_FALL: u32 = 1 << 3;
    /// TRNG stuck (never set here).
    pub const TRNG_ERR: u32 = 1 << 4;
    /// The four buffer-ready flags.
    pub const BUF_READY: u32 = 0xf << 5;
    /// Reserved bits that read 1.
    pub const FIXED: u32 = 3 << 10;
    /// The bits a write of 0 clears.
    pub const RC: u32 = RST_RISE | RST_FALL | TRNG_ERR;
}

/// CPU cycles `TRNG_BUSY` stays set after a `TRNG_VAL` read.
pub const TRNG_BUSY_CYCLES: u64 = 128;
/// CPU cycles a four-word buffer fill takes.
pub const TRNG_FILL_CYCLES: u64 = 2048;
/// CPU cycles between the NMI of a safe-state reaction and the infinite reset.
pub const SAFE_STATE_CYCLES: u64 = 8192;
/// The step counter's reset value.
pub const STEP_RESET: u32 = 0x7ff;

/// What the controller has to do outward once the state lock is released.
#[derive(Debug, Default, Clone, Copy)]
struct Effects {
    /// Drive `chip-rst` to this level.
    hold: Option<bool>,
    /// Run a full warm reset (hold, release, core reset).
    warm: bool,
    /// Pulse `cpu-reset`.
    cpu_reset: bool,
    /// Pulse `nmi`.
    nmi: bool,
    /// Pulse `step`.
    step: bool,
    /// Re-drive `irq`.
    irq: bool,
    /// A buffer fill landed: sixteen bytes for the entropy meter.
    filled: bool,
}

#[derive(Debug, Clone)]
struct State {
    icr: u32,
    ctrl: u32,
    io: u32,
    /// The RC flags and buffer-ready bits of `SEC_STAT`.
    stat: u32,
    trng_bufs: [u32; 4],
    step: u32,
    step_clear_en: bool,
    /// The tick `TRNG_BUSY` clears at.
    busy_until: u64,
    /// The tick a running buffer fill completes at.
    fill_at: Option<u64>,
    /// The tick a safe-state reaction becomes an infinite reset at.
    safe_at: Option<u64>,
    /// The chip is in an infinite reset.
    mute: bool,
    /// Power-on: waiting for the RST pin to be seen high.
    boot_wait: bool,
    /// The chip is currently held in reset (what `chip-rst` drives).
    held: bool,
    /// The RST pin's level.
    rst_pin: bool,
    tick: u64,
    stream: Stream,
}

impl State {
    fn power_on(seed: u64, rst_pin: bool) -> State {
        State {
            icr: 0,
            ctrl: ctrl::RESET,
            io: 0,
            // TRNG_BUF_READY[8:5] read 1 out of reset: the documented POR/RST
            // pattern is 0xDEx, and the ST31H320 reads 0xDE2 (RST high).
            stat: stat::BUF_READY,
            trng_bufs: [0; 4],
            step: STEP_RESET,
            step_clear_en: false,
            busy_until: 0,
            fill_at: None,
            safe_at: None,
            mute: false,
            boot_wait: true,
            held: false,
            rst_pin,
            tick: 0,
            stream: Stream::new(seed),
        }
    }

    /// The registers' warm-reset values; the cause flags and the two kept
    /// `SEC_CTRL` bits stay.
    fn warm(&mut self) {
        self.icr &= !icr::WARM_CLEARS;
        self.ctrl = (ctrl::RESET & !ctrl::KEPT) | (self.ctrl & ctrl::KEPT);
        self.io = 0;
        self.stat = stat::BUF_READY;
        self.trng_bufs = [0; 4];
        self.step = STEP_RESET;
        self.step_clear_en = false;
        self.busy_until = 0;
        self.fill_at = None;
        self.safe_at = None;
    }

    /// Whether the chip should be held in reset now.
    fn should_hold(&self) -> bool {
        self.mute || (!self.rst_pin && (self.boot_wait || self.ctrl & ctrl::HW_RST_EN != 0))
    }

    fn sec_stat(&self) -> u32 {
        let mut v = stat::FIXED | (self.stat & (stat::RC | stat::BUF_READY));
        if self.rst_pin {
            v |= stat::RST_VALUE;
        }
        if self.tick < self.busy_until {
            v |= stat::TRNG_BUSY;
        }
        v
    }

    fn irq_level(&self) -> bool {
        self.ctrl & ctrl::HW_RST_EN == 0
            && !self.held
            && ((self.stat & stat::RST_FALL != 0 && self.io & 0b010 != 0)
                || (self.stat & stat::RST_RISE != 0 && self.io & 0b001 != 0))
    }

    /// Record `cause` and take the configured reaction.
    fn react(&mut self, cause: u32, fx: &mut Effects) {
        self.icr |= cause;
        if self.held {
            return;
        }
        if self.ctrl & ctrl::SAFESTATE_EN != 0 {
            // In safe state "further alarms are only logged".
            if self.safe_at.is_none() {
                fx.nmi = true;
                self.safe_at = Some(self.tick + SAFE_STATE_CYCLES);
            }
        } else if self.ctrl & ctrl::NMI_EN != 0 {
            fx.nmi = true;
        } else {
            fx.warm = true;
        }
    }

    fn next_event(&self) -> Option<u64> {
        let mut at: Option<u64> = None;
        let mut take = |t: u64| {
            if t > self.tick {
                at = Some(at.map_or(t, |a: u64| a.min(t)));
            }
        };
        take(self.busy_until);
        if let Some(t) = self.fill_at {
            take(t);
        }
        if let Some(t) = self.safe_at {
            take(t);
        }
        at
    }

    /// Advance to `target`; returns effects of what came due.
    fn advance(&mut self, target: u64, fx: &mut Effects) {
        if target <= self.tick {
            return;
        }
        self.tick = target;
        if let Some(t) = self.fill_at
            && t <= target
        {
            for w in &mut self.trng_bufs {
                *w = self.stream.next_u32();
            }
            self.stat |= stat::BUF_READY;
            self.fill_at = None;
            fx.filled = true;
        }
        if let Some(t) = self.safe_at
            && t <= target
        {
            self.safe_at = None;
            self.mute = true;
            fx.hold = Some(true);
        }
    }

    /// The raw noise register: a new bit enters at bit 0 every 16 cycles.
    fn trng_src(&self, seed: u64) -> u32 {
        let step = self.tick / 16;
        let mut v = 0u32;
        for i in 0..8u64 {
            let bit = crate::core::rand::derive_seed(seed ^ (step - step.min(i)), "trng-src") & 1;
            v |= (bit as u32) << i;
        }
        v
    }
}

struct Regs {
    common: Arc<common::Common>,
    state: Mutex<State>,
    seed: Mutex<u64>,
    chip_rst: Mutex<Option<WireSource>>,
    cpu_reset: Mutex<Option<WireSource>>,
    nmi: Mutex<Option<WireSource>>,
    irq: Mutex<Option<WireSource>>,
    step_out: Mutex<Option<WireSource>>,
    io_en: Mutex<Option<WireSource>>,
    lazy: LazyLink,
    tick: AtomicU64,
    next_event: AtomicU64,
    /// Whether anything drives `rst-pin`; an undriven pin reads high.
    rst_wired: core::sync::atomic::AtomicBool,
    /// What the TRNG has handed out; observation only, in no snapshot.
    meter: Arc<EntropyMeter>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Regs");
        match self.state.try_lock() {
            Some(st) => s.field("state", &*st),
            None => s.field("state", &"<locked>"),
        };
        s.finish_non_exhaustive()
    }
}

impl Regs {
    fn publish(&self, st: &State) {
        self.tick.store(st.tick, Ordering::Relaxed);
        self.next_event
            .store(st.next_event().unwrap_or(u64::MAX), Ordering::Relaxed);
    }

    fn drive(slot: &Mutex<Option<WireSource>>, level: bool) {
        let src = slot.lock().clone();
        if let Some(src) = src {
            src.set(Level::from_bool(level));
        }
    }

    fn pulse(slot: &Mutex<Option<WireSource>>) {
        let src = slot.lock().clone();
        if let Some(src) = src {
            src.pulse(Level::High);
        }
    }

    /// Carry out `fx`, with no lock held.
    fn apply(&self, fx: Effects) {
        if fx.filled {
            self.meter.deliver(16);
        }
        if fx.warm {
            {
                let mut st = self.state.lock();
                st.warm();
                st.held = true;
                self.publish(&st);
            }
            Regs::drive(&self.chip_rst, true);
            // Still held if the RST pin or an infinite reset says so.
            let release = {
                let mut st = self.state.lock();
                let keep = st.should_hold();
                st.held = keep;
                !keep
            };
            if release {
                Regs::drive(&self.chip_rst, false);
                Regs::pulse(&self.cpu_reset);
            }
            self.refresh_irq();
        } else if let Some(hold) = fx.hold {
            if hold {
                {
                    let mut st = self.state.lock();
                    st.warm();
                    st.held = true;
                    self.publish(&st);
                }
                Regs::drive(&self.chip_rst, true);
            } else {
                self.state.lock().held = false;
                Regs::drive(&self.chip_rst, false);
                Regs::pulse(&self.cpu_reset);
            }
            self.refresh_irq();
        }
        if fx.cpu_reset {
            Regs::pulse(&self.cpu_reset);
        }
        if fx.nmi {
            Regs::pulse(&self.nmi);
        }
        if fx.step {
            Regs::pulse(&self.step_out);
        }
        if fx.irq {
            self.refresh_irq();
        }
    }

    /// Re-drive the two levels that follow the registers: `irq` (IRQ0) and
    /// `io-en` (`SEC_IO.IO_EN_OUT`).
    fn refresh_irq(&self) {
        let (level, io_en) = {
            let st = self.state.lock();
            (st.irq_level(), st.io & 0b100 != 0)
        };
        Regs::drive(&self.irq, level);
        Regs::drive(&self.io_en, io_en);
    }

    fn advance_to(&self, target: u64) {
        let mut fx = Effects::default();
        {
            let mut st = self.state.lock();
            st.advance(target, &mut fx);
            self.publish(&st);
        }
        self.apply(fx);
    }

    fn sync(&self, attrs: MemAttrs) {
        if attrs.debug {
            return;
        }
        let at = self.lazy.accessor_tick(attrs.requester.0);
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        if let Some(at) = at {
            self.advance_to(at);
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    /// A security event from outside: `cause` is its `SEC_ICR` bit.
    fn event(&self, cause: u32) {
        let mut fx = Effects::default();
        {
            let mut st = self.state.lock();
            st.react(cause, &mut fx);
            self.publish(&st);
        }
        self.apply(fx);
    }

    /// The RST pin moved.
    fn rst_pin(&self, high: bool) {
        let mut fx = Effects::default();
        {
            let mut st = self.state.lock();
            if st.rst_pin == high {
                return;
            }
            st.rst_pin = high;
            // An edge is an event for software only while the pin is not the
            // chip's reset: with HW_RST_EN set (or before the first release)
            // the same edge is the reset itself, and firmware may arm IRQ0
            // before it sets HW_RST_EN, so a flag latched by the edge
            // that released the chip would be a fatal interrupt.
            if !st.held && !st.boot_wait && st.ctrl & ctrl::HW_RST_EN == 0 {
                st.stat |= if high { stat::RST_RISE } else { stat::RST_FALL };
            }
            fx.irq = true;
            if high {
                st.boot_wait = false;
                // The rising edge releases an infinite reset too (see the
                // module documentation).
                st.mute = false;
            }
            let hold = st.should_hold();
            if hold != st.held {
                fx.hold = Some(hold);
            }
            self.publish(&st);
        }
        self.apply(fx);
    }

    fn read_reg(&self, offset: u64) -> Option<u32> {
        let mut st = self.state.lock();
        let seed = *self.seed.lock();
        Some(match offset {
            0x00 => 0xffff_ffff,
            0x04 => {
                let v = u32::from(st.stream.next_u32() as u8);
                st.busy_until = st.tick + TRNG_BUSY_CYCLES;
                self.publish(&st);
                self.meter.deliver(1);
                v
            }
            0x08 => st.trng_src(seed),
            0x0c => st.icr,
            0x10 => st.ctrl & ctrl::MASK,
            0x14 => st.io,
            0x18 => st.sec_stat(),
            0x1c => st.trng_bufs[0],
            0x20 => st.trng_bufs[1],
            0x24 => st.trng_bufs[2],
            0x28 => st.trng_bufs[3],
            0x2c => st.step,
            0x30 => u32::from(st.step_clear_en),
            0x34 => 0xffff_ffff,
            _ => return None,
        })
    }

    fn peek_reg(&self, offset: u64) -> Option<u32> {
        let st = self.state.lock();
        Some(match offset {
            0x04 => 0,
            0x08 => 0,
            0x0c => st.icr,
            0x10 => st.ctrl & ctrl::MASK,
            0x14 => st.io,
            0x18 => st.sec_stat(),
            0x2c => st.step,
            0x30 => u32::from(st.step_clear_en),
            0x00 | 0x34 => 0xffff_ffff,
            0x1c..=0x28 => st.trng_bufs[((offset - 0x1c) / 4) as usize],
            _ => return None,
        })
    }

    fn write_reg(&self, offset: u64, value: u32, fx: &mut Effects) -> bool {
        let mut st = self.state.lock();
        match offset {
            0x00 | 0x04 | 0x08 | 0x34 => {}
            0x0c => {
                // rc: a 0 clears, a 1 is ignored; WARM_RST is plain rw.
                let rc = !icr::WARM_RST & !icr::LPU_ERR;
                st.icr = (st.icr & !rc & !icr::WARM_RST)
                    | (st.icr & rc & value)
                    | (value & icr::WARM_RST);
            }
            0x10 => {
                let old = st.ctrl;
                st.ctrl = value & ctrl::MASK;
                if value & ctrl::LASER_TEST != 0 {
                    st.icr |= icr::LASER;
                }
                if value & ctrl::TRNG_BUF_RES != 0 {
                    st.trng_bufs = [0; 4];
                    st.stat &= !stat::BUF_READY;
                    st.fill_at = None;
                }
                if value & ctrl::TRNG_BUF_START != 0 {
                    st.stat &= !stat::BUF_READY;
                    st.fill_at = Some(st.tick + TRNG_FILL_CYCLES);
                }
                if value & ctrl::SW_RST_REQ != 0 {
                    if old & ctrl::INF_SW_RST != 0 && value & ctrl::INF_SW_RST != 0 {
                        st.mute = true;
                        fx.hold = Some(true);
                    } else {
                        fx.warm = true;
                    }
                }
                // HW_RST_EN set while the pin is low holds the chip at once.
                if st.should_hold() && !st.held {
                    fx.hold = Some(true);
                }
            }
            0x14 => {
                st.io = value & 0x7;
                fx.irq = true;
            }
            0x18 => {
                st.stat &= !(stat::RC & !value);
                fx.irq = true;
            }
            0x2c => {
                let next = st.step.wrapping_mul(2).wrapping_add(1);
                if st.step_clear_en && value == st.step {
                    st.step = 0;
                    st.step_clear_en = false;
                    fx.step = true;
                } else if st.step != u32::MAX && value == next {
                    st.step = next;
                    fx.step = true;
                } else {
                    st.react(icr::STEP_COUNT_ERR, fx);
                }
            }
            0x30 => st.step_clear_en = value & 1 != 0,
            _ => return false,
        }
        self.publish(&st);
        true
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        self.sync(attrs);
        let value = if attrs.debug {
            self.peek_reg(offset)
        } else {
            self.read_reg(offset)
        };
        let res = match value {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.common.refuse(Some(dst), attrs),
        };
        self.lazy.settle(self.next_event_tick());
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let mut fx = Effects::default();
        let known = self.write_reg(offset, common::word(src), &mut fx);
        self.apply(fx);
        let res = if known {
            Ok(())
        } else {
            self.common.refuse(None, attrs)
        };
        self.lazy.settle(self.next_event_tick());
        res
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// Every address nothing else decodes: a bad address (`ADDR_ERR` and the
/// reaction). A board maps it under everything, at a negative priority.
struct Trap(alloc::sync::Weak<Regs>);

impl fmt::Debug for Trap {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Trap").finish_non_exhaustive()
    }
}

impl Trap {
    fn hit(&self, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        if let Some(regs) = self.0.upgrade() {
            regs.event(icr::ADDR_ERR);
        }
        Ok(())
    }
}

impl MemOps for Trap {
    fn read(&self, _offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        self.hit(attrs)
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        self.hit(attrs)
    }
}

/// The size of the `trap` region: the whole 32-bit space.
pub const TRAP_BYTES: u64 = 1 << 32;

/// The ST31 security block and reset controller.
#[derive(Debug)]
pub struct Sec {
    regs: Arc<Regs>,
    region: RegionRef,
    trap: RegionRef,
    board_seed: u64,
    pins: Mutex<Vec<Arc<Pin>>>,
}

impl Sec {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// A property of the wrong kind, or an unknown one.
    pub fn new(props: &Props) -> Result<Sec> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 1u64)?;
        r.touch("clock");
        r.finish()?;
        Ok(Sec::build(seed))
    }

    /// Build one directly.
    #[must_use]
    pub fn build(seed: u64) -> Sec {
        let regs = Arc::new(Regs {
            common: Arc::new(common::Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on(seed, true)),
            seed: Mutex::with_rank(LockRank::LEAF, seed),
            chip_rst: Mutex::with_rank(LockRank::WIRE, None),
            cpu_reset: Mutex::with_rank(LockRank::WIRE, None),
            nmi: Mutex::with_rank(LockRank::WIRE, None),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            step_out: Mutex::with_rank(LockRank::WIRE, None),
            io_en: Mutex::with_rank(LockRank::WIRE, None),
            lazy: LazyLink::new(),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
            rst_wired: core::sync::atomic::AtomicBool::new(false),
            meter: Arc::new(EntropyMeter::new()),
        });
        let region = Arc::new(Region::io(
            "sec",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let trap = Arc::new(Region::io(
            "sec.trap",
            TRAP_BYTES,
            Arc::new(Trap(Arc::downgrade(&regs))) as Arc<dyn MemOps>,
        ));
        Sec {
            regs,
            region,
            trap,
            board_seed: seed,
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        }
    }

    /// `SEC_ICR`.
    #[must_use]
    pub fn icr(&self) -> u32 {
        self.regs.state.lock().icr
    }

    /// `SEC_CTRL`.
    #[must_use]
    pub fn ctrl(&self) -> u32 {
        self.regs.state.lock().ctrl
    }

    /// Whether the chip is held in reset.
    #[must_use]
    pub fn held(&self) -> bool {
        self.regs.state.lock().held
    }

    /// What the TRNG has handed out (see "The TRNG" above).
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.regs.meter
    }

    /// Raise a security event from outside the register file.
    pub fn event(&self, cause: u32) {
        self.regs.event(cause);
    }

    fn input(
        &self,
        sources: &[WireId],
        action: impl Fn(&Regs, bool) + Send + Sync + 'static,
    ) -> SinkPin {
        let pin = Arc::new(Pin {
            regs: Arc::downgrade(&self.regs),
            inputs: FanIn::new(sources),
            action: Box::new(action),
        });
        self.pins.lock().push(Arc::clone(&pin));
        SinkPin { sink: pin, line: 0 }
    }
}

/// What an input does when its resolved level changes.
type PinAction = Box<dyn Fn(&Regs, bool) + Send + Sync>;

/// One of the block's inputs.
pub struct Pin {
    regs: alloc::sync::Weak<Regs>,
    inputs: FanIn,
    action: PinAction,
}

impl fmt::Debug for Pin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Pin").finish_non_exhaustive()
    }
}

impl WireSink for Pin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        if let Some(regs) = self.regs.upgrade() {
            (self.action)(&regs, self.inputs.resolve(Resolve::Or).is_high());
        }
    }
}

impl Device for Sec {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        let seed = derive_seed(self.board_seed, ctx.path());
        *self.regs.seed.lock() = seed;
        let rst = !self
            .regs
            .rst_wired
            .load(core::sync::atomic::Ordering::Relaxed)
            || self.regs.state.lock().rst_pin;
        *self.regs.state.lock() = State::power_on(seed, rst);
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        let seed = *self.regs.seed.lock();
        {
            let mut st = self.regs.state.lock();
            if kind.is_power_on() {
                let tick = st.tick;
                let pin = st.rst_pin;
                *st = State::power_on(seed, pin);
                st.tick = tick;
            } else {
                st.warm();
            }
            st.held = st.should_hold();
            self.regs.publish(&st);
        }
        let held = self.regs.state.lock().held;
        Regs::drive(&self.regs.chip_rst, held);
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.regs.state.lock().clone();
        w.write_u32(st.icr)?;
        w.write_u32(st.ctrl)?;
        w.write_u32(st.io)?;
        w.write_u32(st.stat)?;
        for b in st.trng_bufs {
            w.write_u32(b)?;
        }
        w.write_u32(st.step)?;
        w.write_bool(st.step_clear_en)?;
        w.write_u64(st.busy_until)?;
        w.write_u64(st.fill_at.unwrap_or(u64::MAX))?;
        w.write_u64(st.safe_at.unwrap_or(u64::MAX))?;
        w.write_bool(st.mute)?;
        w.write_bool(st.boot_wait)?;
        w.write_bool(st.held)?;
        w.write_bool(st.rst_pin)?;
        w.write_u64(st.tick)?;
        st.stream.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = self.regs.state.lock();
        st.icr = r.read_u32()?;
        st.ctrl = r.read_u32()?;
        st.io = r.read_u32()?;
        st.stat = r.read_u32()?;
        for b in &mut st.trng_bufs {
            *b = r.read_u32()?;
        }
        st.step = r.read_u32()?;
        st.step_clear_en = r.read_bool()?;
        st.busy_until = r.read_u64()?;
        st.fill_at = Some(r.read_u64()?).filter(|&t| t != u64::MAX);
        st.safe_at = Some(r.read_u64()?).filter(|&t| t != u64::MAX);
        st.mute = r.read_bool()?;
        st.boot_wait = r.read_bool()?;
        st.held = r.read_bool()?;
        st.rst_pin = r.read_bool()?;
        st.tick = r.read_u64()?;
        st.stream.load(r)?;
        self.regs.publish(&st);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "trap" => Some(Arc::clone(&self.trap)),
            _ => None,
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.regs.meter.answer(which)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let slot = match port {
            "chip-rst" => &self.regs.chip_rst,
            "cpu-reset" => &self.regs.cpu_reset,
            "nmi" => &self.regs.nmi,
            "irq" => &self.regs.irq,
            "step" => &self.regs.step_out,
            "io-en" => &self.regs.io_en,
            _ => {
                return common::ok_or_unknown(
                    self.regs.common.connect(port, &source),
                    port,
                    CLASS_NAME,
                );
            }
        };
        *slot.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        match port {
            "chip-rst" => {
                let held = self.regs.state.lock().held;
                Regs::drive(&self.regs.chip_rst, held);
            }
            "irq" | "io-en" => self.regs.refresh_irq(),
            _ => {}
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        match port {
            "addr-err" => Some(self.input(sources, |r, high| {
                if high {
                    r.event(icr::ADDR_ERR);
                }
            })),
            "wdg-err" => Some(self.input(sources, |r, high| {
                if high {
                    r.event(icr::WDG_ERR);
                }
            })),
            "nvm-err" => Some(self.input(sources, |r, high| {
                if high {
                    r.event(icr::NVM_PROTECT_ERR);
                }
            })),
            "rst-pin" => {
                self.regs
                    .rst_wired
                    .store(!sources.is_empty(), core::sync::atomic::Ordering::Relaxed);
                Some(self.input(sources, |r, high| r.rst_pin(high)))
            }
            _ => None,
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Sec {}

/// The `st31.sec` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 security block: TRNG, SEC_ICR/SEC_CTRL, step counter and the chip's reset controller",
    properties: &[PropertySpec {
        name: "seed",
        kind: ValueKind::Uint,
        required: false,
        summary: "what the TRNG stream is drawn from, mixed with the instance path (default 1)",
    }],
    construct: |props| Ok(Box::new(Sec::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sec::new(props)?)))
}

/// What the validator should know about `st31.sec`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("clock", ValueKind::Link))
        .region("")
        .region("regs")
        .region("trap")
        .port("addr-err", PortDir::In)
        .port("wdg-err", PortDir::In)
        .port("nvm-err", PortDir::In)
        .port("rst-pin", PortDir::In)
        .port("chip-rst", PortDir::Out)
        .port("cpu-reset", PortDir::Out)
        .port("nmi", PortDir::Out)
        .port("irq", PortDir::Out)
        .port("step", PortDir::Out)
        .port("io-en", PortDir::Out)
}

/// A short name for the reaction a `SEC_CTRL` value selects, for traces.
#[must_use]
pub fn reaction_name(ctrl_value: u32) -> String {
    String::from(if ctrl_value & ctrl::SAFESTATE_EN != 0 {
        "safe-state"
    } else if ctrl_value & ctrl::NMI_EN != 0 {
        "nmi"
    } else {
        "reset-and-run"
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn peek(s: &Sec, off: u64) -> u32 {
        let mut b = [0u8; 4];
        s.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(s: &Sec, off: u64, v: u32) {
        s.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn a_snapshot_round_trips() {
        let s = Sec::build(1);
        poke(&s, 0x14, 0x3);
        let _ = peek(&s, 0x04);
        crate::dev::st31::common::assert_round_trip(&s, &Sec::build(1));
    }

    #[test]
    fn reset_values() {
        let s = Sec::build(1);
        assert_eq!(peek(&s, 0x10), 0x0002_4202);
        assert_eq!(peek(&s, 0x2c), 0x7ff);
        assert_eq!(peek(&s, 0x18) & !0x1f, 0xde0);
        assert_eq!(peek(&s, 0x34), 0xffff_ffff);
    }

    #[test]
    fn the_step_counter_counts_and_clears() {
        let s = Sec::build(1);
        poke(&s, 0x2c, 0xfff);
        assert_eq!(peek(&s, 0x2c), 0xfff);
        poke(&s, 0x30, 1);
        poke(&s, 0x2c, 0xfff);
        assert_eq!(peek(&s, 0x2c), 0);
        poke(&s, 0x2c, 1);
        assert_eq!(peek(&s, 0x2c), 1);
        assert_eq!(s.icr(), 0);
        poke(&s, 0x2c, 5);
        assert_eq!(s.icr() & icr::STEP_COUNT_ERR, icr::STEP_COUNT_ERR);
        // The warm reset that followed put the counter back.
        assert_eq!(peek(&s, 0x2c), 0x7ff);
    }

    #[test]
    fn icr_bits_are_cleared_by_zero_and_warm_rst_is_kept() {
        let s = Sec::build(1);
        poke(&s, 0x0c, 0x40);
        s.event(icr::ADDR_ERR);
        assert_eq!(s.icr(), 0x41);
        poke(&s, 0x0c, 0x40);
        assert_eq!(s.icr(), 0x40);
    }

    #[test]
    fn laser_test_sets_both_flags() {
        let s = Sec::build(1);
        poke(&s, 0x10, ctrl::RESET | ctrl::LASER_TEST);
        assert_eq!(s.icr() & icr::LASER, icr::LASER);
    }

    #[test]
    fn a_buffer_fill_takes_2048_cycles() {
        let s = Sec::build(1);
        poke(&s, 0x10, ctrl::RESET | ctrl::TRNG_BUF_START);
        assert_eq!(peek(&s, 0x18) & stat::BUF_READY, 0);
        s.regs.advance_to(2047);
        assert_eq!(peek(&s, 0x18) & stat::BUF_READY, 0);
        s.regs.advance_to(2048);
        assert_eq!(peek(&s, 0x18) & stat::BUF_READY, stat::BUF_READY);
    }

    #[test]
    fn the_entropy_meter_counts_trng_val_reads_and_buffer_fills() {
        let s = Sec::build(1);
        let meter = Arc::clone(s.entropy_meter());
        let exported = Device::export(&s, ExportId::ENTROPY_METER).expect("an export");
        assert!(Arc::ptr_eq(
            &EntropyMeter::from_export(&exported).expect("a meter"),
            &meter
        ));
        // A debug read draws nothing, and neither does TRNG_SRC.
        let mut b = [0u8; 4];
        s.regs.read(0x04, &mut b, MemAttrs::DEBUG).unwrap();
        let _ = peek(&s, 0x08);
        assert_eq!((meter.draws(), meter.delivered()), (0, 0));
        let _ = peek(&s, 0x04);
        let _ = peek(&s, 0x04);
        assert_eq!((meter.draws(), meter.delivered()), (2, 2));
        poke(&s, 0x10, ctrl::RESET | ctrl::TRNG_BUF_START);
        assert_eq!(meter.delivered(), 2, "not until the fill lands");
        s.regs.advance_to(TRNG_FILL_CYCLES);
        assert_eq!((meter.draws(), meter.delivered()), (3, 18));
    }

    #[test]
    fn trng_busy_follows_a_read() {
        let s = Sec::build(1);
        let _ = peek(&s, 0x04);
        assert_ne!(peek(&s, 0x18) & stat::TRNG_BUSY, 0);
        s.regs.advance_to(TRNG_BUSY_CYCLES);
        assert_eq!(peek(&s, 0x18) & stat::TRNG_BUSY, 0);
    }

    #[test]
    fn an_unknown_error_message_names_the_class() {
        let e = common::Common::unknown_port("x", CLASS_NAME);
        assert!(matches!(e, crate::core::error::Error::Config { .. }));
    }
}
