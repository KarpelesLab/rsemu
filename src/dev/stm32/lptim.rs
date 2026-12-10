//! The STM32U5 low-power timer, LPTIM.
//!
//! One class, `st.lptim`: a sixteen-bit up-counter on its own **kernel
//! clock**, the one `RCC_CCIPR3` (LPTIM1, LPTIM3/LPTIM4) or `RCC_CCIPR1`
//! (LPTIM2) selects rather than the APB clock its registers sit on. It is the
//! timer a U5 keeps running in Stop mode, and a bootloader that wants a
//! millisecond timebase which survives every PLL change builds it here: the
//! counter on HSI16, `CCR1` at 16000, and `CNT` read in a loop.
//!
//! # The registers
//!
//! `LPTIM_TypeDef` in ST CMSIS `stm32u5g9xx.h` (Apache-2.0); bit positions
//! from its `LPTIM_*_Pos`, behaviour from RM0456 Rev 7 §56:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `ISR` | the flags below; read-only |
//! | `0x04` | `ICR` | write one to clear the matching `ISR` flag |
//! | `0x08` | `DIER` | interrupt (and DMA request) enables; `DIEROK` when the write lands |
//! | `0x0C` | `CFGR` | clock source, prescaler (`PRESC[11:9]`, /1 … /128), `PRELOAD`, trigger and encoder fields |
//! | `0x10` | `CR` | `ENABLE`, `SNGSTRT`, `CNTSTRT`, `COUNTRST`, `RSTARE` |
//! | `0x14` | `CCR1` | channel 1 compare; `CMP1OK` when the write lands |
//! | `0x18` | `ARR` | auto-reload, reset value 1; `ARROK` when the write lands |
//! | `0x1C` | `CNT` | the counter |
//! | `0x24` | `CFGR2` | input selections: storage |
//! | `0x28` | `RCR` | repetition count; `REPOK` when the write lands |
//! | `0x2C` | `CCMR1` | the channels' mode bits: storage |
//! | `0x34` | `CCR2` | channel 2 compare; `CMP2OK` when the write lands |
//!
//! `ISR`: `CC1IF` 0, `ARRM` 1, `EXTTRIG` 2, `CMP1OK` 3, `ARROK` 4, `UP` 5,
//! `DOWN` 6, `UE` 7, `REPOK` 8, `CC2IF` 9, `CC1OF` 12, `CC2OF` 13, `CMP2OK`
//! 19, `DIEROK` 24.
//!
//! # Counting
//!
//! With `ENABLE` set, `CNTSTRT` starts the counter running for good and
//! `SNGSTRT` for one shot. It counts kernel clock ticks divided by
//! `2^PRESC` from zero up to `ARR` and wraps to zero:
//!
//! * reaching `CCRx` sets `CCxIF`;
//! * reaching `ARR` sets `ARRM`, and decrements the repetition counter —
//!   or, when it is already zero, is the **update event**: `UE` sets, the
//!   repetition counter reloads from `RCR`, the preloaded `ARR`/`CCRx` are
//!   transferred (`CFGR.PRELOAD`), and a one-shot run stops;
//! * `COUNTRST` zeroes the counter, `RSTARE` makes every `CNT` read zero it
//!   (except a debugger's), and clearing `ENABLE` stops and zeroes it.
//!
//! A write to `ARR`, `CCR1`, `CCR2`, `RCR` or `DIER` crosses into the
//! kernel clock domain before it completes, and the completion is the `*OK`
//! flag firmware polls: "a few kernel clock cycles" (§56.4), which the
//! model makes [`SYNC_TICKS`]. With `PRELOAD` clear `ARR` and `CCRx` take
//! effect at the write; with it set, at the next update event — or at the
//! write, while the counter is stopped and there is no event to wait for.
//!
//! `irq` is high while any flag with an interrupt enable is set in both
//! `ISR` and `DIER`; on a U5 it is the timer's `LPTIMx_IRQn`.
//!
//! # Time
//!
//! The device is [lazily advanced](crate::core::sched) on its clock domain,
//! which a machine file makes the kernel clock RCC selects:
//!
//! ```text
//! object lptim1clk "clock" { clock = pclk3 }
//! object rcc "st.rcc" { ..., lptim1clk = "lptim1clk" }
//! object lptim1 "st.lptim" { clock = lptim1clk }
//! ```
//!
//! One tick of that domain is one kernel clock cycle. **There is no loop per
//! tick**: a catch-up works the counter forward arithmetically, whole periods
//! at a time, so `CNT` read after a second at 16 MHz costs what one read
//! costs. Only an instant that moves `irq` — a flag whose enable is set
//! becoming set, or a write completing — is published as the
//! [`next_event_tick`](crate::core::Device::next_event_tick). A guest access
//! is applied where its maker stands ([`LazyLink::accessor_tick`]), as in
//! [`st.iwdg`](super::iwdg).
//!
//! # The clock gate
//!
//! `enable` and `reset` are `RCC_APB3ENR`/`RCC_APB3RSTR` bits 11, 12 and 13
//! for LPTIM1, LPTIM3 and LPTIM4 (`RCC_APB3ENR_LPTIMxEN_Pos`). Ungated the
//! registers read zero and ignore writes, and the counter does not count
//! ([`gate`]).
//!
//! # Not modelled
//!
//! The external clock and the encoder (`CFGR.CKSEL`, `COUNTMODE`, `ENC`: the
//! counter stands still), the external trigger (`TRIGEN` is storage and a
//! software start always works), input capture and the `CCxOF` overcaptures,
//! the waveform outputs, the DMA requests, the debug freeze, and an LSI or
//! LSE kernel clock that is not running (RCC leaves the domain at the rate
//! it had). Writes the manual calls unpredictable — `CFGR` while enabled, a
//! second write before the first one's `*OK` — simply take effect.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §56 (LPTIM) and §11.8 (`RCC_CCIPR3`), and ST CMSIS
//! `stm32u5g9xx.h` (cmsis-device-u5, Apache-2.0) for the offsets, the bit
//! positions and the interrupt numbers. No emulator, HAL or firmware source
//! was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.lptim";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes the registers occupy: through `CCR2` at `+0x34`.
pub const REGISTER_BYTES: u64 = 0x38;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

/// How many kernel clock cycles a write to `ARR`, `CCRx`, `RCR` or `DIER`
/// takes to land and raise its `*OK` flag. RM0456 §56.4 gives no figure
/// beyond "a few"; three keeps a polling loop spinning, as it does on the
/// part, without making a slow kernel clock slower than it is.
pub const SYNC_TICKS: u64 = 3;

const ISR: u64 = 0x00;
const ICR: u64 = 0x04;
const DIER: u64 = 0x08;
const CFGR: u64 = 0x0c;
const CR: u64 = 0x10;
const CCR1: u64 = 0x14;
const ARR: u64 = 0x18;
const CNT: u64 = 0x1c;
const CFGR2: u64 = 0x24;
const RCR: u64 = 0x28;
const CCMR1: u64 = 0x2c;
const CCR2: u64 = 0x34;

/// `ISR.CC1IF`: the counter reached `CCR1`.
pub const ISR_CC1IF: u32 = 1 << 0;
/// `ISR.ARRM`: the counter reached `ARR`.
pub const ISR_ARRM: u32 = 1 << 1;
/// `ISR.CMP1OK`: a `CCR1` write landed.
pub const ISR_CMP1OK: u32 = 1 << 3;
/// `ISR.ARROK`: an `ARR` write landed.
pub const ISR_ARROK: u32 = 1 << 4;
/// `ISR.UE`: an update event.
pub const ISR_UE: u32 = 1 << 7;
/// `ISR.REPOK`: an `RCR` write landed.
pub const ISR_REPOK: u32 = 1 << 8;
/// `ISR.CC2IF`: the counter reached `CCR2`.
pub const ISR_CC2IF: u32 = 1 << 9;
/// `ISR.CMP2OK`: a `CCR2` write landed.
pub const ISR_CMP2OK: u32 = 1 << 19;
/// `ISR.DIEROK`: a `DIER` write landed.
pub const ISR_DIEROK: u32 = 1 << 24;

/// Every `ISR` flag the part has, and so every bit `ICR` clears.
const ISR_MASK: u32 = 0x3ff | (1 << 12) | (1 << 13) | ISR_CMP2OK | ISR_DIEROK;
/// The `ISR` flags with an interrupt enable at the same bit of `DIER`.
const IRQ_FLAGS: u32 = 0x3ff | (1 << 12) | (1 << 13) | ISR_CMP2OK;
/// `DIER`: the interrupt enables, `CC1DE` 16, `UEDE` 23 and `CC2DE` 25.
const DIER_MASK: u32 = IRQ_FLAGS | (1 << 16) | (1 << 23) | (1 << 25);
/// `CFGR`: `CKSEL` … `ENC` (`LPTIM_CFGR_*_Msk`).
const CFGR_MASK: u32 = 0x01fe_eedf;
/// `CFGR.CKSEL`: an external clock on `LPTIM_IN1`.
const CFGR_CKSEL: u32 = 1 << 0;
/// `CFGR.PRELOAD`: `ARR` and `CCRx` wait for the update event.
const CFGR_PRELOAD: u32 = 1 << 22;
/// `CFGR.COUNTMODE`: count `LPTIM_IN1` edges rather than kernel ticks.
const CFGR_COUNTMODE: u32 = 1 << 23;
/// `CFGR.ENC`: encoder mode.
const CFGR_ENC: u32 = 1 << 24;
/// `CFGR2`: `IN1SEL`, `IN2SEL`, `IC1SEL`, `IC2SEL`.
const CFGR2_MASK: u32 = 0x0033_0033;
/// `CCMR1`: both channels' `CCxSEL`, `CCxE`, `CCxP`, `ICxPSC`, `ICxF`.
const CCMR1_MASK: u32 = 0x330f_330f;

const CR_ENABLE: u32 = 1 << 0;
const CR_SNGSTRT: u32 = 1 << 1;
const CR_CNTSTRT: u32 = 1 << 2;
const CR_COUNTRST: u32 = 1 << 3;
const CR_RSTARE: u32 = 1 << 4;

/// The counter, `ARR` and `CCRx` are sixteen bits.
const WIDTH: u64 = 0x1_0000;

/// The counter is stopped.
const MODE_OFF: u8 = 0;
/// `SNGSTRT`: one run to the update event.
const MODE_SINGLE: u8 = 1;
/// `CNTSTRT`: running for good.
const MODE_CONTINUOUS: u8 = 2;

/// Which `*OK` flag each pending write raises, in [`State::ok_at`] order.
const OK_FLAGS: [u32; 5] = [ISR_ARROK, ISR_CMP1OK, ISR_CMP2OK, ISR_REPOK, ISR_DIEROK];
const OK_ARR: usize = 0;
const OK_CMP1: usize = 1;
const OK_REP: usize = 3;
const OK_DIER: usize = 4;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Everything the guest can see or change, plus the counter's position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    isr: u32,
    dier: u32,
    cfgr: u32,
    cfgr2: u32,
    ccmr1: u32,
    /// `CR.ENABLE`.
    enable: bool,
    /// `CR.RSTARE`.
    rstare: bool,
    /// [`MODE_OFF`], [`MODE_SINGLE`] or [`MODE_CONTINUOUS`].
    mode: u8,
    /// The active auto-reload.
    arr: u32,
    /// The active compare values.
    ccr: [u32; 2],
    /// `RCR.REP`.
    rcr: u32,
    /// A preloaded `ARR` waiting for the update event (`PRELOAD`).
    arr_pre: Option<u32>,
    /// Preloaded `CCRx` values waiting for the update event.
    ccr_pre: [Option<u32>; 2],
    /// The counter.
    cnt: u32,
    /// Kernel ticks counted towards the next increment, below `2^PRESC`.
    phase: u32,
    /// The repetition counter: arrivals at `ARR` left before an update event.
    rep: u32,
    /// The counter stood at `ARR` when an update event transferred a new
    /// one, so its next increment is the wrap to zero whatever it holds.
    wrap_next: bool,
    /// Where the device has advanced to, in its own clock domain.
    tick: u64,
    /// The tick each pending write lands at, raising its `*OK` flag.
    ok_at: [Option<u64>; 5],
}

impl Default for State {
    fn default() -> State {
        State {
            isr: 0,
            dier: 0,
            cfgr: 0,
            cfgr2: 0,
            ccmr1: 0,
            enable: false,
            rstare: false,
            mode: MODE_OFF,
            // "LPTIM_ARR ... Reset value: 0x0000 0001" (RM0456 §56.7).
            arr: 1,
            ccr: [0; 2],
            rcr: 0,
            arr_pre: None,
            ccr_pre: [None; 2],
            cnt: 0,
            phase: 0,
            rep: 0,
            wrap_next: false,
            tick: 0,
            ok_at: [None; 5],
        }
    }
}

/// How many increments from `c` the counter first stands at `v`, along the
/// path it takes while `ARR` is `arr`; `None` if it never does.
///
/// Below or at `ARR` the counter runs `c+1 … ARR, 0, 1 …`; above it (an `ARR`
/// written under a running counter) it runs on to `0xFFFF` and wraps through
/// zero to `ARR` first, after which it is back on the short path.
fn steps_to(c: u64, v: u64, arr: u64) -> Option<u64> {
    let p = arr + 1;
    if c <= arr {
        if v > arr {
            return None;
        }
        let s = (v + p - c) % p;
        return Some(if s == 0 { p } else { s });
    }
    // Above ARR: up to 0xFFFF, through zero, to ARR.
    let first = (v + WIDTH - c) % WIDTH;
    let d = WIDTH - c + arr;
    if first != 0 && first <= d {
        return Some(first);
    }
    // Not on the way down to ARR: after it, if it is on the short path.
    (v <= arr).then(|| d + v + 1)
}

impl State {
    /// `2^PRESC`, the prescaler's division.
    fn div(&self) -> u64 {
        1 << ((self.cfgr >> 9) & 0x7)
    }

    /// Whether the counter is counting kernel ticks.
    fn counting(&self, clocked: bool) -> bool {
        clocked
            && self.enable
            && self.mode != MODE_OFF
            && self.cfgr & (CFGR_CKSEL | CFGR_COUNTMODE | CFGR_ENC) == 0
    }

    /// Where the counter stands for the path it takes: at `ARR` while the
    /// wrap an update event left pending is still to come.
    fn pos(&self) -> u64 {
        if self.wrap_next {
            u64::from(self.arr)
        } else {
            u64::from(self.cnt)
        }
    }

    /// Increments until the counter next stands at `ARR`.
    fn until_arr(&self) -> u64 {
        let (c, a) = (self.pos(), u64::from(self.arr));
        match c.cmp(&a) {
            core::cmp::Ordering::Less => a - c,
            core::cmp::Ordering::Equal => a + 1,
            core::cmp::Ordering::Greater => WIDTH - c + a,
        }
    }

    /// The counter reached `ARR`: `ARRM`, and the update event when the
    /// repetition counter is spent.
    fn arrive(&mut self) {
        self.isr |= ISR_ARRM;
        if self.rep > 0 {
            self.rep -= 1;
            return;
        }
        self.isr |= ISR_UE;
        self.rep = self.rcr;
        if let Some(arr) = self.arr_pre.take() {
            self.arr = arr;
            // The update event is the overflow: the counter goes on to zero
            // from the old ARR it reads, not up from it to the new one.
            self.wrap_next = self.cnt != arr;
        }
        for (ccr, pre) in self.ccr.iter_mut().zip(self.ccr_pre.iter_mut()) {
            if let Some(v) = pre.take() {
                *ccr = v;
            }
        }
        if self.mode == MODE_SINGLE {
            self.mode = MODE_OFF;
        }
    }

    /// Count `k` increments.
    ///
    /// One turn per arrival at `ARR` until nothing can change between
    /// arrivals — no preload pending, running for good — and whole periods
    /// after that in one step. Bounded by the repetition counter (at most
    /// 256 turns) rather than by `k`.
    fn count(&mut self, mut k: u64) {
        while k > 0 && self.mode != MODE_OFF {
            let (c, arr) = (self.pos(), u64::from(self.arr));
            let d = self.until_arr();
            let j = k.min(d);
            self.wrap_next = false;
            for (i, flag) in [ISR_CC1IF, ISR_CC2IF].into_iter().enumerate() {
                if steps_to(c, u64::from(self.ccr[i]), arr).is_some_and(|s| s <= j) {
                    self.isr |= flag;
                }
            }
            let wrap = if c <= arr { arr + 1 } else { WIDTH };
            // In range: below `wrap`, which is at most 0x10000.
            self.cnt = ((c + j) % wrap) as u32;
            k -= j;
            if j < d {
                break;
            }
            self.arrive();
            // An update event that just transferred a new `ARR` leaves the
            // counter off it; the next turn takes it the long way.
            let settled = self.mode == MODE_CONTINUOUS
                && self.pos() == u64::from(self.arr)
                && self.arr_pre.is_none()
                && self.ccr_pre.iter().all(Option::is_none);
            if !settled {
                continue;
            }
            // From ARR, whole periods: every value is reached in each.
            let p = u64::from(self.arr) + 1;
            let q = k / p;
            if q == 0 {
                continue;
            }
            for (i, flag) in [ISR_CC1IF, ISR_CC2IF].into_iter().enumerate() {
                if self.ccr[i] <= self.arr {
                    self.isr |= flag;
                }
            }
            self.isr |= ISR_ARRM;
            self.cnt = self.arr;
            self.wrap_next = false;
            let (r, period) = (u64::from(self.rep), u64::from(self.rcr) + 1);
            if q > r {
                self.isr |= ISR_UE;
                let after = (q - r - 1) % period;
                // At most RCR, which is eight bits.
                self.rep = (u64::from(self.rcr) - after) as u32;
            } else {
                self.rep = (r - q) as u32;
            }
            k -= q * p;
        }
    }

    /// Advance `n` kernel ticks.
    fn step(&mut self, n: u64, clocked: bool) {
        let end = self.tick + n;
        if self.counting(clocked) {
            let div = self.div();
            let total = u64::from(self.phase) + n;
            // Below `div`, which is at most 128.
            self.phase = (total % div) as u32;
            self.count(total / div);
        }
        self.tick = end;
        for (at, flag) in self.ok_at.iter_mut().zip(OK_FLAGS) {
            if at.is_some_and(|t| t <= end) {
                *at = None;
                self.isr |= flag;
            }
        }
    }

    /// Kernel ticks until the next instant that can move `irq`: a write
    /// landing, or an enabled flag that is clear becoming set.
    fn next_event(&self, clocked: bool) -> Option<u64> {
        let take = |soonest: Option<u64>, delta: u64| Some(soonest.map_or(delta, |s| s.min(delta)));
        let mut soonest: Option<u64> = None;
        for at in self.ok_at.iter().flatten() {
            soonest = take(soonest, at.saturating_sub(self.tick));
        }
        if !self.counting(clocked) {
            return soonest;
        }
        let want = self.dier & !self.isr & IRQ_FLAGS;
        let div = self.div();
        // Ticks until the `s`-th increment from here (`s` ≥ 1).
        let ticks = |s: u64| s * div - u64::from(self.phase);
        let d = self.until_arr();
        let (c, arr) = (self.pos(), u64::from(self.arr));
        if want & ISR_ARRM != 0 {
            soonest = take(soonest, ticks(d));
        }
        if want & ISR_UE != 0 {
            soonest = take(soonest, ticks(d + u64::from(self.rep) * (arr + 1)));
        }
        // A one-shot run that stops at this arrival reaches nothing after it.
        let stops = self.mode == MODE_SINGLE && self.rep == 0;
        for (i, flag) in [ISR_CC1IF, ISR_CC2IF].into_iter().enumerate() {
            if want & flag == 0 {
                continue;
            }
            if let Some(s) = steps_to(c, u64::from(self.ccr[i]), arr)
                && !(stops && s > d)
            {
                soonest = take(soonest, ticks(s));
            }
        }
        soonest
    }

    /// Whether `irq` is high.
    fn irq(&self) -> bool {
        self.isr & self.dier & IRQ_FLAGS != 0
    }

    /// Arm the `*OK` flag at `slot`.
    fn sync_write(&mut self, slot: usize) {
        self.ok_at[slot] = Some(self.tick + SYNC_TICKS);
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// `RCC_APB3ENR`/`RCC_APB3RSTR`'s bits.
    gate: ClockGate,
    /// The interrupt output.
    irq_out: Mutex<Option<WireSource>>,
    /// The catch-up handle the read and write paths sync through.
    lazy: LazyLink,
    /// [`State::tick`], republished on every change: the scheduler asks
    /// [`Device::current_tick`] holding a leaf lock, so that call may not
    /// take one.
    tick: AtomicU64,
    /// The absolute tick of the next event, or [`u64::MAX`] for none.
    next_event: AtomicU64,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("gate", &self.gate);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    /// Republish what the lock-free lazy surface reads.
    fn publish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let at = match state.next_event(self.gate.live()) {
            Some(delta) => state.tick.saturating_add(delta.max(1)),
            None => u64::MAX,
        };
        self.next_event.store(at, Ordering::Relaxed);
    }

    /// Drive `irq` to what `ISR` and `DIER` say. **Never called with the
    /// state lock held**: the line reaches the interrupt controller.
    fn refresh_irq(&self) {
        let level = Level::from_bool(self.state.lock().irq());
        let source = self.irq_out.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    /// Advance to `target` of the kernel clock domain, one event at a time
    /// so that `irq` moves on the tick it is due on.
    fn advance_to(&self, target: u64) {
        loop {
            let (reached, moved) = {
                let mut state = self.state.lock();
                if target <= state.tick {
                    return;
                }
                let before = state.irq();
                let span = target - state.tick;
                let clocked = self.gate.live();
                let step = state.next_event(clocked).unwrap_or(span).clamp(1, span);
                state.step(step, clocked);
                self.publish(&state);
                (state.tick >= target, state.irq() != before)
            };
            if moved {
                self.refresh_irq();
            }
            if reached {
                return;
            }
        }
    }

    /// Catch the timer up before an access; a debug access advances nothing.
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

    /// The end of an access: its maker ends its round at a new next event.
    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// The absolute tick of the next event, as the scheduler is told it.
    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    /// Read one register. `debug` reads have no side effect.
    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        let mut state = self.state.lock();
        let value = match offset {
            ISR => state.isr,
            DIER => state.dier,
            CFGR => state.cfgr,
            // The start strobes and `COUNTRST` act at the write and read 0.
            CR => u32::from(state.enable) | if state.rstare { CR_RSTARE } else { 0 },
            CCR1 => state.ccr[0],
            ARR => state.arr,
            CNT => {
                let cnt = state.cnt;
                if state.rstare && !debug {
                    // "RSTARE: Reset after read enable ... any read access to
                    // LPTIM_CNT register asynchronously resets LPTIM_CNT".
                    state.cnt = 0;
                    state.phase = 0;
                    state.wrap_next = false;
                }
                cnt
            }
            CFGR2 => state.cfgr2,
            RCR => state.rcr,
            CCMR1 => state.ccmr1,
            CCR2 => state.ccr[1],
            // `ICR` is write-only; the rest is reserved.
            _ => 0,
        };
        self.publish(&state);
        value
    }

    /// Write one register.
    fn write_register(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        let preload = state.cfgr & CFGR_PRELOAD != 0 && state.mode != MODE_OFF;
        match offset {
            ICR => state.isr &= !(value & ISR_MASK),
            DIER => {
                state.dier = value & DIER_MASK;
                state.sync_write(OK_DIER);
            }
            CFGR => {
                state.cfgr = value & CFGR_MASK;
                let div = state.div();
                // Below `div`, at most 128.
                state.phase = (u64::from(state.phase) % div) as u32;
            }
            CR => {
                let enable = value & CR_ENABLE != 0;
                if !enable {
                    // Disabled, the counter stops and is reset.
                    state.mode = MODE_OFF;
                    state.cnt = 0;
                    state.phase = 0;
                    state.wrap_next = false;
                } else {
                    let start = if value & CR_CNTSTRT != 0 {
                        Some(MODE_CONTINUOUS)
                    } else if value & CR_SNGSTRT != 0 {
                        Some(MODE_SINGLE)
                    } else {
                        None
                    };
                    if let Some(mode) = start {
                        if state.mode == MODE_OFF {
                            state.rep = state.rcr;
                            state.phase = 0;
                        }
                        state.mode = mode;
                    }
                    if value & CR_COUNTRST != 0 {
                        state.cnt = 0;
                        state.phase = 0;
                        state.wrap_next = false;
                    }
                }
                state.enable = enable;
                state.rstare = value & CR_RSTARE != 0;
            }
            ARR => {
                let v = value & 0xffff;
                if preload {
                    state.arr_pre = Some(v);
                } else {
                    state.arr = v;
                }
                state.sync_write(OK_ARR);
            }
            CCR1 | CCR2 => {
                let i = usize::from(offset == CCR2);
                let v = value & 0xffff;
                if preload {
                    state.ccr_pre[i] = Some(v);
                } else {
                    state.ccr[i] = v;
                }
                state.sync_write(OK_CMP1 + i);
            }
            RCR => {
                state.rcr = value & 0xff;
                if state.mode == MODE_OFF {
                    state.rep = state.rcr;
                }
                state.sync_write(OK_REP);
            }
            CFGR2 => state.cfgr2 = value & CFGR2_MASK,
            CCMR1 => state.ccmr1 = value & CCMR1_MASK,
            // `ISR` and `CNT` are read-only.
            _ => {}
        }
        self.publish(&state);
    }

    /// [`MemOps::read`], less the note that ends it.
    fn read_access(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        let value = if self.gate.live() {
            self.sync(attrs);
            self.read_register(offset & !3, attrs.debug)
        } else {
            // Unclocked or held in reset: the block reads zero.
            0
        };
        let bytes = value.to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    /// [`MemOps::write`], less the note that ends it.
    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if !self.gate.live() {
            return Ok(());
        }
        self.sync(attrs);
        self.write_register(offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
        self.refresh_irq();
        Ok(())
    }

    /// Back to the reset values, keeping the tick: it is the clock domain's
    /// position, not the timer's state.
    fn reset_state(&self) {
        {
            let mut state = self.state.lock();
            let tick = state.tick;
            *state = State {
                tick,
                ..State::default()
            };
            self.publish(&state);
        }
        self.refresh_irq();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let res = self.read_access(offset, dst, attrs);
        self.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let res = self.write_access(offset, src, attrs);
        self.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// `LPTIMxRST`: the block back to its reset values.
    fn gate_reset(&self) {
        self.reset_state();
    }

    /// `LPTIMxEN` moved: the counter gains or loses its clock from here on,
    /// so its next event is worked out again (caught up first, in
    /// [`Gated::gate_edge`]).
    fn gate_enable(&self, high: bool) {
        self.gate.set_enable(high);
        let state = self.state.lock();
        self.publish(&state);
    }

    /// The ticks before an edge count by the level they had: catch up, and
    /// note the timer reached, since the write was to `st.rcc`.
    fn gate_edge(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32U5 low-power timer.
#[derive(Debug)]
pub struct Lptim {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Default for Lptim {
    fn default() -> Lptim {
        Lptim::build()
    }
}

impl Lptim {
    /// Validate `props` and build the timer.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property this class does not know was given.
    pub fn new(props: &Props) -> Result<Lptim> {
        let mut r = props.reader();
        r.touch("clock");
        r.finish()?;
        Ok(Lptim::build())
    }

    fn build() -> Lptim {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            gate: ClockGate::new(),
            irq_out: Mutex::with_rank(LockRank::WIRE, None),
            lazy: LazyLink::new(),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
        });
        let region = Arc::new(Region::io(
            "lptim",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Lptim { regs, region }
    }

    /// What `CNT` holds, without the read's side effect.
    #[must_use]
    pub fn counter(&self) -> u32 {
        self.regs.state.lock().cnt
    }

    /// What `ISR` holds.
    #[must_use]
    pub fn isr(&self) -> u32 {
        self.regs.state.lock().isr
    }

    /// The tick the timer has been advanced to, in its own domain.
    #[must_use]
    pub fn tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    /// Advance to `tick` of the kernel clock domain — what
    /// [`Device::advance_to`] does, for a test with no scheduler.
    pub fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    /// Drive the clock gate's `enable` directly, for a test with no RCC.
    pub fn set_clock_enable(&self, high: bool) {
        self.regs.gate_edge();
        self.regs.gate_enable(high);
    }
}

impl Device for Lptim {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.reset_state();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for word in [s.isr, s.dier, s.cfgr, s.cfgr2, s.ccmr1] {
            w.write_u32(word)?;
        }
        w.write_bool(s.enable)?;
        w.write_bool(s.rstare)?;
        w.write_u8(s.mode)?;
        for word in [s.arr, s.ccr[0], s.ccr[1], s.rcr] {
            w.write_u32(word)?;
        }
        for pre in [s.arr_pre, s.ccr_pre[0], s.ccr_pre[1]] {
            w.write_bool(pre.is_some())?;
            w.write_u32(pre.unwrap_or(0))?;
        }
        w.write_u32(s.cnt)?;
        w.write_u32(s.phase)?;
        w.write_u32(s.rep)?;
        w.write_bool(s.wrap_next)?;
        // The cursor in the clock domain, which the scheduler restores with
        // the domain: without it the next catch-up would count the whole run.
        w.write_u64(s.tick)?;
        for at in s.ok_at {
            w.write_bool(at.is_some())?;
            w.write_u64(at.unwrap_or(0))?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State {
            isr: r.read_u32()?,
            dier: r.read_u32()?,
            cfgr: r.read_u32()?,
            cfgr2: r.read_u32()?,
            ccmr1: r.read_u32()?,
            enable: r.read_bool()?,
            rstare: r.read_bool()?,
            mode: r.read_u8()?,
            arr: r.read_u32()?,
            ..State::default()
        };
        s.ccr = [r.read_u32()?, r.read_u32()?];
        s.rcr = r.read_u32()?;
        let mut pre = [None; 3];
        for p in &mut pre {
            let some = r.read_bool()?;
            let v = r.read_u32()?;
            *p = some.then_some(v);
        }
        s.arr_pre = pre[0];
        s.ccr_pre = [pre[1], pre[2]];
        s.cnt = r.read_u32()?;
        s.phase = r.read_u32()?;
        s.rep = r.read_u32()?;
        s.wrap_next = r.read_bool()?;
        s.tick = r.read_u64()?;
        for at in &mut s.ok_at {
            let some = r.read_bool()?;
            let t = r.read_u64()?;
            *at = some.then_some(t);
        }
        let sixteen = |v: u32| v <= 0xffff;
        let pres = [s.arr_pre, s.ccr_pre[0], s.ccr_pre[1]];
        if s.mode > MODE_CONTINUOUS
            || !sixteen(s.arr)
            || !sixteen(s.cnt)
            || !s.ccr.iter().copied().all(sixteen)
            || !pres.iter().flatten().copied().all(sixteen)
            || s.rcr > 0xff
            || s.rep > 0xff
            || u64::from(s.phase) >= s.div()
        {
            return Err(Error::State(format!(
                "snapshot has an LPTIM with mode {}, ARR {:#x}, CNT {:#x}, RCR {}, phase {}",
                s.mode, s.arr, s.cnt, s.rcr, s.phase
            )));
        }
        {
            let mut live = self.regs.state.lock();
            *live = s;
            self.regs.publish(&live);
        }
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: String::from(port),
                message: String::from("an LPTIM drives `irq`"),
            });
        }
        *self.regs.irq_out.lock() = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.regs, port, sources)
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

    /// Yes. Short of its next event a catch-up counts and sets flags whose
    /// interrupt is not enabled, which no one sees until an access — and
    /// an access catches the timer up first. The event moves only through
    /// a register access (caught up and settled through the link) or the
    /// clock gate (caught up and noted in `gate_edge`).
    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl Instance for Lptim {}

/// The `st.lptim` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 low-power timer: the sixteen-bit counter on its kernel clock, compare, \
              auto-reload, repetition and the write-completion flags",
    properties: &[],
    construct: |props| Ok(Box::new(Lptim::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Lptim::new(props)?)))
}

/// What the validator should know about `st.lptim`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        // `LPTIM1_IRQn` 67, `LPTIM3_IRQn` 98, `LPTIM4_IRQn` 110 on a U5.
        .port(IRQ_PIN, PortDir::Out);
    // `RCC_APB3ENR`/`RCC_APB3RSTR` bits 11-13 for LPTIM1/3/4.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
