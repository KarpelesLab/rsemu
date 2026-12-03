//! The RP2350 ADC and temperature sensor (`ADC`, datasheet §12.4).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CS` | `EN`, `TS_EN`, `START_ONCE` (self-clearing), `START_MANY`, `READY`, `ERR`, `ERR_STICKY`, `AINSEL`, `RROBIN` |
//! | `0x04` | `RESULT` | the last conversion, 12 bits |
//! | `0x08` | `FCS` | the sample FIFO: `EN`, `SHIFT`, `ERR`, `DREQ_EN`, `EMPTY`, `FULL`, `UNDER`/`OVER` (write one to clear), `LEVEL`, `THRESH` |
//! | `0x0c` | `FIFO` | reading pops a sample |
//! | `0x10` | `DIV` | the pacing timer of free-running mode, 16.8 |
//! | `0x14`… | `INTR`, `INTE`, `INTF`, `INTS` | the one interrupt: FIFO level at or above `THRESH` |
//!
//! # Time
//!
//! **One tick of this device's clock domain is one cycle of `clk_adc`**, and
//! a conversion takes 96 of them (§12.4.3): `CS.READY` drops for exactly
//! that long after `START_ONCE`. The machine file puts the device on the
//! clock object `rp.clocks` re-rates:
//!
//! ```text
//! object adc "rp.adc" { clock = clk_adc, channel0-mv = 1650 }
//! map mem 0x400a0000 size 0x4000 = adc
//! wire adc.irq  -> cpu0.irq35        # ADC_IRQ_FIFO
//! wire adc.dreq -> dma.dreq48        # DREQ_ADC
//! ```
//!
//! In free-running mode (`START_MANY`) the pacing timer triggers once per
//! `1 + INT + FRAC/256` cycles — the interval alternating between `INT + 1`
//! and `INT + 2` as a first-order delta-sigma would — and a trigger that
//! arrives during a conversion is ignored, so `DIV = 0` is back-to-back
//! conversions, one every 96 cycles (§12.4.3.2). The first conversion starts
//! with the write that sets `START_MANY`, and the pacing timer restarts
//! there.
//!
//! The device is lazily advanced: an access catches it up, and the end of
//! the conversion in progress (or the next pacing trigger) is its next
//! event, so the FIFO fills, `irq` rises and `dreq` rises on the cycle they
//! would. Nothing polls, and an ADC that is not converting costs nothing.
//!
//! A conversion starts at the instruction that started it. On a board
//! whose crystal two processors share, neither has a live view of this
//! device, which then stands where the round began; the write is placed at
//! the writer's own position instead (`LazyHandle::writer_tick`), so the
//! 96 cycles — and a free-running capture's first sample — are counted from
//! there.
//!
//! # What is sampled
//!
//! There is no analogue world behind the pins, so each external channel has
//! a level in millivolts: the `channelN-mv` property, changed at run time
//! with [`Adc::set_millivolts`]. A conversion is
//! `min(4095, mv × 4096 / vref-mv)` in integers, sampled when the conversion
//! completes. The temperature sensor's channel (4 on an RP2350A, 8 on a B:
//! `channels` says which) returns the code for `temperature-mc`
//! milli-degrees through §12.4.6's `V = 0.706 − 0.001721 × (T − 27)` —
//! 876 at the default 27 °C and 3.3 V — and reads zero while `CS.TS_EN` is
//! clear, the bias source being off. A channel beyond the temperature
//! sensor reads zero.
//!
//! # Outputs
//!
//! * `irq` — `INTS`: `(INTR | INTF) & INTE`, where `INTR.FIFO` is
//!   `FCS.EN && LEVEL >= THRESH` (NVIC 35).
//! * `dreq` — a level for the DMA controller's `dreq48`: `FCS.DREQ_EN`, at
//!   least one sample in the FIFO, and `LEVEL >= THRESH`. High means "a read
//!   of `FIFO` now returns a sample", which is what [`dma`](super::dma)
//!   asks of every request line.
//!
//! # Not modelled, and assumptions
//!
//! * **Conversion errors.** `CS.ERR` and `ERR_STICKY` never set, and
//!   `FIFO.ERR` is never set whatever `FCS.ERR` says.
//! * **The power-up sequence.** `READY` follows `EN` at once; hardware takes
//!   "a few clock cycles".
//! * `CS.EN` clear abandons a conversion in progress. `START_ONCE` while a
//!   conversion is in progress is ignored.
//! * `INTR` at reset is zero although `0 >= THRESH`: it is taken to be
//!   gated by `FCS.EN`. The datasheet gives the reset value and not the
//!   equation.
//! * `RROBIN` advances `AINSEL` to the next set bit above it, wrapping
//!   (§12.4.3.3's worked example).
//! * The pads' digital input-enable has no effect.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.ADC` (bit 0;
//! [`resetin`]), which `adc_init` pulses. Its rising edge
//! puts `CS`, `FCS`, `DIV`, `INTE` and `INTF` back to their reset values,
//! empties the FIFO, abandons a conversion in progress and drops `irq` and
//! `dreq`; a held block reads zero and drops writes. What the inputs and the
//! temperature sensor *read* is the outside world's and is not touched.
//!
//! Sources: the RP2350 datasheet §12.4; pico-sdk `hardware/regs/adc.h` and
//! `hardware_adc` (BSD-3-Clause). No emulator source of any licence was
//! consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.adc";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// The interrupt output (`ADC_IRQ_FIFO`).
pub const IRQ_PIN: &str = "irq";
/// The data request output (`DREQ_ADC`).
pub const DREQ_PIN: &str = "dreq";

/// How many `clk_adc` cycles a conversion takes (§12.4.3).
pub const CONVERSION_CYCLES: u64 = 96;
/// The sample FIFO's depth (§12.4.3.4).
pub const FIFO_DEPTH: usize = 8;
/// The most external channels a package has (QFN-80).
pub const MAX_CHANNELS: usize = 8;

const CS: u64 = 0x00;
const RESULT: u64 = 0x04;
const FCS: u64 = 0x08;
const FIFO: u64 = 0x0c;
const DIV: u64 = 0x10;
const INTR: u64 = 0x14;
const INTE: u64 = 0x18;
const INTF: u64 = 0x1c;
const INTS: u64 = 0x20;

const CS_EN: u32 = 1 << 0;
const CS_TS_EN: u32 = 1 << 1;
const CS_START_ONCE: u32 = 1 << 2;
const CS_START_MANY: u32 = 1 << 3;
const CS_READY: u32 = 1 << 8;
const CS_ERR_STICKY: u32 = 1 << 10;
const CS_AINSEL_SHIFT: u32 = 12;
const CS_RROBIN_SHIFT: u32 = 16;
/// The plain read/write fields of `CS`.
const CS_RW: u32 = CS_EN | CS_TS_EN | CS_START_MANY | (0xf << 12) | (0x1ff << 16);

const FCS_EN: u32 = 1 << 0;
const FCS_SHIFT: u32 = 1 << 1;
const FCS_DREQ_EN: u32 = 1 << 3;
const FCS_EMPTY: u32 = 1 << 8;
const FCS_FULL: u32 = 1 << 9;
const FCS_UNDER: u32 = 1 << 10;
const FCS_OVER: u32 = 1 << 11;
const FCS_LEVEL_SHIFT: u32 = 16;
const FCS_THRESH_SHIFT: u32 = 24;
/// The plain read/write fields of `FCS`: `EN`, `SHIFT`, `ERR`, `DREQ_EN`,
/// `THRESH`.
const FCS_RW: u32 = 0x0f00_000f;

const DIV_MASK: u32 = 0x00ff_ffff;

const DEFAULT_VREF_MV: u64 = 3300;
const DEFAULT_TEMP_MC: i64 = 27_000;

/// "No event": nothing is converting and nothing is waiting to.
const NO_EVENT: u64 = u64::MAX;

/// Where the converter is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Nothing in progress and nothing scheduled.
    Idle,
    /// Free-running, between conversions: the next starts at this tick.
    Waiting(u64),
    /// A conversion completes at this tick.
    Converting(u64),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// The read/write fields of `CS`.
    cs: u32,
    result: u16,
    /// The read/write fields of `FCS`.
    fcs: u32,
    under: bool,
    over: bool,
    fifo: [u16; FIFO_DEPTH],
    level: u8,
    div: u32,
    inte: bool,
    intf: bool,
    phase: Phase,
    /// The pacing timer's next trigger, and its fractional accumulator.
    trig_next: u64,
    trig_frac: u32,
    /// What each external channel reads, in millivolts.
    mv: [u32; MAX_CHANNELS],
    /// The die temperature, in milli-degrees Celsius.
    temp_mc: i32,
    /// The tick of its own domain this device has been advanced to.
    tick: u64,
}

/// What does not change after construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Config {
    /// External channels: 4 (QFN-60) or 8 (QFN-80). The temperature sensor
    /// is the channel after them.
    channels: u8,
    vref_mv: u32,
    mv: [u32; MAX_CHANNELS],
    temp_mc: i32,
}

impl State {
    fn power_on(config: &Config) -> State {
        State {
            cs: 0,
            result: 0,
            fcs: 0,
            under: false,
            over: false,
            fifo: [0; FIFO_DEPTH],
            level: 0,
            div: 0,
            inte: false,
            intf: false,
            phase: Phase::Idle,
            trig_next: 0,
            trig_frac: 0,
            mv: config.mv,
            temp_mc: config.temp_mc,
            tick: 0,
        }
    }

    fn ainsel(&self) -> u32 {
        (self.cs >> CS_AINSEL_SHIFT) & 0xf
    }

    fn rrobin(&self) -> u32 {
        (self.cs >> CS_RROBIN_SHIFT) & 0x1ff
    }

    fn thresh(&self) -> u8 {
        ((self.fcs >> FCS_THRESH_SHIFT) & 0xf) as u8
    }

    fn converting(&self) -> bool {
        matches!(self.phase, Phase::Converting(_))
    }

    fn intr(&self) -> bool {
        self.fcs & FCS_EN != 0 && self.level >= self.thresh()
    }

    fn ints(&self) -> bool {
        (self.intr() || self.intf) && self.inte
    }

    fn dreq(&self) -> bool {
        self.fcs & FCS_DREQ_EN != 0 && self.level > 0 && self.level >= self.thresh()
    }

    fn next_event(&self) -> u64 {
        match self.phase {
            Phase::Idle => NO_EVENT,
            Phase::Waiting(at) | Phase::Converting(at) => at,
        }
    }

    /// The pacing timer's next interval: `INT + 1`, or `INT + 2` when the
    /// fraction carries.
    fn interval(&mut self) -> u64 {
        self.trig_frac += self.div & 0xff;
        let carry = self.trig_frac >> 8;
        self.trig_frac &= 0xff;
        u64::from(self.div >> 8) + 1 + u64::from(carry)
    }

    /// Start a conversion at `now`.
    fn start(&mut self, now: u64) {
        self.phase = Phase::Converting(now + CONVERSION_CYCLES);
    }

    /// `START_MANY` has just been set at `now`: the pacing timer restarts.
    fn start_pacing(&mut self, now: u64) {
        self.trig_frac = 0;
        self.trig_next = now + self.interval();
    }

    /// The 12-bit code channel `ainsel` reads.
    fn sample(&self, config: &Config) -> u16 {
        let ainsel = self.ainsel() as usize;
        let channels = usize::from(config.channels);
        let vref = u64::from(config.vref_mv);
        let code = if ainsel < channels {
            u64::from(self.mv[ainsel]) * 4096 / vref
        } else if ainsel == channels && self.cs & CS_TS_EN != 0 {
            // §12.4.6: Vbe = 0.706 V at 27 °C, −1.721 mV per degree. In
            // microvolts, from milli-degrees.
            let uv = 706_000 - 1721 * (i64::from(self.temp_mc) - 27_000) / 1000;
            uv.max(0) as u64 * 4096 / (vref * 1000)
        } else {
            0
        };
        code.min(4095) as u16
    }

    /// The conversion that was in progress completes at `at`.
    fn complete(&mut self, at: u64, config: &Config) {
        let code = self.sample(config);
        self.result = code;
        if self.fcs & FCS_EN != 0 {
            if usize::from(self.level) == FIFO_DEPTH {
                self.over = true;
            } else {
                let value = if self.fcs & FCS_SHIFT != 0 { code >> 4 } else { code };
                self.fifo[usize::from(self.level)] = value;
                self.level += 1;
            }
        }
        let rrobin = self.rrobin();
        if rrobin != 0 {
            let mut next = self.ainsel();
            loop {
                next = (next + 1) % 9;
                if rrobin & (1 << next) != 0 {
                    break;
                }
            }
            self.cs = (self.cs & !(0xf << CS_AINSEL_SHIFT)) | (next << CS_AINSEL_SHIFT);
        }
        if self.cs & CS_START_MANY == 0 {
            self.phase = Phase::Idle;
            return;
        }
        // Triggers that arrived during the conversion were ignored.
        if self.div & 0xff == 0 && self.trig_next < at {
            let period = u64::from(self.div >> 8) + 1;
            self.trig_next += (at - self.trig_next).div_ceil(period) * period;
        }
        while self.trig_next < at {
            self.trig_next += self.interval();
        }
        self.phase = Phase::Waiting(self.trig_next);
    }

    /// Take the event due at `at`.
    fn event(&mut self, at: u64, config: &Config) {
        match self.phase {
            Phase::Converting(_) => {
                self.complete(at, config);
                // A trigger on the very cycle the conversion ended starts
                // the next one there.
                if self.phase == Phase::Waiting(at) {
                    self.event(at, config);
                }
            }
            Phase::Waiting(_) => {
                self.start(at);
                self.trig_next = at + self.interval();
            }
            Phase::Idle => {}
        }
    }

    fn pop(&mut self) -> u16 {
        if self.level == 0 {
            self.under = true;
            return 0;
        }
        let value = self.fifo[0];
        self.fifo.copy_within(1.., 0);
        self.level -= 1;
        value
    }
}

struct Registers {
    config: Config,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    dreq: Mutex<Option<WireSource>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The `RESETS` line.
    reset: ResetInput,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("config", &self.config);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        self.next_event.store(state.next_event(), Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Drive `irq` and `dreq`. Called with **no lock held**.
    fn refresh_outputs(&self) {
        let (ints, dreq) = {
            let state = self.state.lock();
            (state.ints(), state.dreq())
        };
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(ints));
        }
        let line = self.dreq.lock().clone();
        if let Some(line) = line {
            line.set(Level::from_bool(dreq));
        }
    }

    fn advance_to(&self, tick: u64) {
        let fired = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let mut fired = false;
            loop {
                let at = state.next_event();
                if at > tick {
                    break;
                }
                state.event(at, &self.config);
                fired = true;
            }
            state.tick = tick;
            self.republish(&state);
            fired
        };
        if fired {
            self.refresh_outputs();
        }
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn read_register(&self, offset: u64, attrs: MemAttrs) -> u32 {
        let mut state = self.state.lock();
        match offset {
            CS => {
                let ready = state.cs & CS_EN != 0 && !state.converting();
                state.cs | if ready { CS_READY } else { 0 }
            }
            RESULT => u32::from(state.result),
            FCS => {
                let mut v = state.fcs | (u32::from(state.level) << FCS_LEVEL_SHIFT);
                if state.level == 0 {
                    v |= FCS_EMPTY;
                }
                if usize::from(state.level) == FIFO_DEPTH {
                    v |= FCS_FULL;
                }
                if state.under {
                    v |= FCS_UNDER;
                }
                if state.over {
                    v |= FCS_OVER;
                }
                v
            }
            // A debugger's read does not pop.
            FIFO if attrs.debug => u32::from(state.fifo[0]) * u32::from(state.level != 0),
            FIFO => u32::from(state.pop()),
            DIV => state.div,
            INTR => u32::from(state.intr()),
            INTE => u32::from(state.inte),
            INTF => u32::from(state.intf),
            INTS => u32::from(state.ints()),
            _ => 0,
        }
    }

    /// `writer` is where the processor making the write stands, when that
    /// is not where this device does (`LazyHandle::writer_tick`): a
    /// conversion starts at the instruction that started it.
    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp, writer: Option<u64>) {
        let mut state = self.state.lock();
        let now = writer.map_or(state.tick, |w| w.max(state.tick));
        match offset {
            CS => {
                let was_many = state.cs & CS_START_MANY != 0;
                state.cs = op.apply(state.cs, wdata) & CS_RW;
                // A self-clearing strobe: the written one itself, and a
                // write through the CLR alias is not a request to start.
                let once = op != AliasOp::Clear && wdata & CS_START_ONCE != 0;
                // `ERR_STICKY` (write one to clear) never sets: nothing to do
                // for `wdata & CS_ERR_STICKY`.
                let _ = CS_ERR_STICKY;
                let many = state.cs & CS_START_MANY != 0;
                if state.cs & CS_EN == 0 {
                    state.phase = Phase::Idle;
                } else {
                    if many && !was_many {
                        state.start_pacing(now);
                    }
                    match state.phase {
                        Phase::Converting(_) => {}
                        _ if once || (many && !was_many) => state.start(now),
                        Phase::Waiting(_) if !many => state.phase = Phase::Idle,
                        _ => {}
                    }
                }
            }
            FCS => {
                state.fcs = op.apply(state.fcs, wdata) & FCS_RW;
                if wdata & FCS_UNDER != 0 {
                    state.under = false;
                }
                if wdata & FCS_OVER != 0 {
                    state.over = false;
                }
            }
            DIV => state.div = op.apply(state.div, wdata) & DIV_MASK,
            INTE => state.inte = op.apply(u32::from(state.inte), wdata) & 1 != 0,
            INTF => state.intf = op.apply(u32::from(state.intf), wdata) & 1 != 0,
            _ => {}
        }
        self.republish(&state);
    }
}

impl Registers {
    /// Every register back to its reset value, for a machine reset or the
    /// `RESETS` line. Called with no lock held.
    fn reset_registers(&self) {
        // The cursor is this device's place in its domain, not chip state;
        // the levels are the outside world's, and a reset does not move them.
        {
            let mut state = self.state.lock();
            let (tick, mv, temp_mc) = (state.tick, state.mv, state.temp_mc);
            *state = State::power_on(&self.config);
            state.tick = tick;
            state.mv = mv;
            state.temp_mc = temp_mc;
            self.republish(&state);
        }
        self.refresh_outputs();
    }
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // Whatever the block was doing up to this instant, it did.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        self.reset_registers();
    }
}

impl RegBlock for Registers {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        self.sync(attrs);
        let value = self.read_register(offset, attrs);
        if offset == FIFO && !attrs.debug {
            self.refresh_outputs();
        }
        self.settle();
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write would start a conversion; refused rather than
            // guessed at.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let writer = self
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        self.write_register(offset, wdata, op, writer);
        self.refresh_outputs();
        self.settle();
        Ok(())
    }
}

/// The RP2350 ADC.
#[derive(Debug)]
pub struct Adc {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Adc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or out of
    /// range, or is one this class does not know.
    pub fn new(props: &Props) -> Result<Adc> {
        let mut r = props.reader();
        let channels = r.or("channels", 4u64)?;
        if channels != 4 && channels != 8 {
            return Err(Error::Property(format!(
                "`channels` is {channels}: an RP2350A has 4 ADC inputs and an RP2350B has 8"
            )));
        }
        let vref_mv = r.or_range("vref-mv", DEFAULT_VREF_MV, 1..=100_000)? as u32;
        let mut mv = [0u32; MAX_CHANNELS];
        for (n, level) in mv.iter_mut().enumerate() {
            *level = r.or_range(&format!("channel{n}-mv"), 0u64, 0..=100_000)? as u32;
        }
        let temp_mc = r.or("temperature-mc", DEFAULT_TEMP_MC)?;
        let temp_mc = i32::try_from(temp_mc)
            .map_err(|_| Error::Property(format!("`temperature-mc` is {temp_mc}: out of range")))?;
        r.finish()?;
        Ok(Adc::with_config(Config {
            channels: channels as u8,
            vref_mv,
            mv,
            temp_mc,
        }))
    }

    fn with_config(config: Config) -> Adc {
        let regs = Arc::new(Registers {
            config,
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on(&config)),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            dreq: Mutex::with_rank(LockRank::WIRE, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
        });
        let region = Arc::new(Region::io(
            "adc",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Adc { regs, region }
    }

    /// Set what external channel `channel` reads, in millivolts. Takes
    /// effect at the next conversion to complete. A channel the package does
    /// not have is ignored.
    pub fn set_millivolts(&self, channel: usize, mv: u32) {
        if channel < usize::from(self.regs.config.channels) {
            self.regs.state.lock().mv[channel] = mv;
        }
    }

    /// What external channel `channel` reads, in millivolts.
    #[must_use]
    pub fn millivolts(&self, channel: usize) -> Option<u32> {
        (channel < usize::from(self.regs.config.channels))
            .then(|| self.regs.state.lock().mv[channel])
    }

    /// Set the die temperature the sensor reports, in milli-degrees Celsius.
    pub fn set_temperature_mc(&self, mc: i32) {
        self.regs.state.lock().temp_mc = mc;
    }
}

impl Default for Adc {
    fn default() -> Adc {
        Adc::with_config(Config {
            channels: 4,
            vref_mv: DEFAULT_VREF_MV as u32,
            mv: [0; MAX_CHANNELS],
            temp_mc: DEFAULT_TEMP_MC as i32,
        })
    }
}

impl Device for Adc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let state = *self.regs.state.lock();
        w.write_u32(state.cs)?;
        w.write_u16(state.result)?;
        w.write_u32(state.fcs)?;
        w.write_bool(state.under)?;
        w.write_bool(state.over)?;
        for sample in state.fifo {
            w.write_u16(sample)?;
        }
        w.write_u8(state.level)?;
        w.write_u32(state.div)?;
        w.write_bool(state.inte)?;
        w.write_bool(state.intf)?;
        let (tag, at) = match state.phase {
            Phase::Idle => (0, 0),
            Phase::Waiting(at) => (1, at),
            Phase::Converting(at) => (2, at),
        };
        w.write_u8(tag)?;
        w.write_u64(at)?;
        w.write_u64(state.trig_next)?;
        w.write_u32(state.trig_frac)?;
        for mv in state.mv {
            w.write_u32(mv)?;
        }
        w.write_u32(state.temp_mc as u32)?;
        w.write_u64(state.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let mut state = State::power_on(&self.regs.config);
        state.cs = r.read_u32()? & CS_RW;
        state.result = r.read_u16()? & 0xfff;
        state.fcs = r.read_u32()? & FCS_RW;
        state.under = r.read_bool()?;
        state.over = r.read_bool()?;
        for sample in &mut state.fifo {
            *sample = r.read_u16()?;
        }
        state.level = r.read_u8()?;
        if usize::from(state.level) > FIFO_DEPTH {
            return Err(Error::State(format!(
                "snapshot has {} sample(s) in an {FIFO_DEPTH}-entry ADC FIFO",
                state.level
            )));
        }
        state.div = r.read_u32()? & DIV_MASK;
        state.inte = r.read_bool()?;
        state.intf = r.read_bool()?;
        let tag = r.read_u8()?;
        let at = r.read_u64()?;
        state.phase = match tag {
            0 => Phase::Idle,
            1 => Phase::Waiting(at),
            2 => Phase::Converting(at),
            other => {
                return Err(Error::State(format!("ADC phase tag {other} is not one")));
            }
        };
        state.trig_next = r.read_u64()?;
        state.trig_frac = r.read_u32()? & 0xff;
        for mv in &mut state.mv {
            *mv = r.read_u32()?;
        }
        state.temp_mc = r.read_u32()? as i32;
        state.tick = r.read_u64()?;
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        self.regs.refresh_outputs();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.regs, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            IRQ_PIN => *self.regs.irq.lock() = Some(source),
            DREQ_PIN => *self.regs.dreq.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!("an ADC drives `{IRQ_PIN}` and `{DREQ_PIN}`"),
                });
            }
        }
        self.regs.refresh_outputs();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | DREQ_PIN) {
            self.regs.refresh_outputs();
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // A conversion completes at its event, and the pacing timer moves
        // only there; between events only the tick does.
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
        // So that a write can be placed where its writer stands.
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Adc {}

/// The `rp.adc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 ADC: 96-cycle conversions of host-set levels, free-running pacing, the \
              sample FIFO with its interrupt and DREQ, the temperature sensor",
    properties: &[
        PropertySpec {
            name: "channels",
            kind: ValueKind::Uint,
            required: false,
            summary: "external inputs: 4 (RP2350A, default) or 8 (RP2350B); the temperature \
                      sensor is the channel after them",
        },
        PropertySpec {
            name: "vref-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the reference voltage in millivolts (default 3300)",
        },
        PropertySpec {
            name: "channel0-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 0 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "channel1-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 1 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "channel2-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 2 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "channel3-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 3 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "channel4-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 4 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "channel5-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 5 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "channel6-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 6 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "channel7-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what channel 7 reads, in millivolts (default 0)",
        },
        PropertySpec {
            name: "temperature-mc",
            kind: ValueKind::Int,
            required: false,
            summary: "the die temperature in milli-degrees Celsius (default 27000)",
        },
    ],
    construct: |props| Ok(Box::new(Adc::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Adc::new(props)?)))
}

/// What the validator should know about `rp.adc`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("channels", ValueKind::Uint).range(4, 8))
        .prop(PropSchema::new("vref-mv", ValueKind::Uint).range(1, 100_000))
        .prop(PropSchema::new("temperature-mc", ValueKind::Int))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(DREQ_PIN, PortDir::Out)
        .port(resetin::RESET_PIN, PortDir::In);
    for n in 0..MAX_CHANNELS {
        schema = schema
            .prop(PropSchema::new(format!("channel{n}-mv"), ValueKind::Uint).range(0, 100_000));
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    fn read(dev: &Adc, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Adc, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Adc, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `adc_read()`: start once, spin on `READY`, counting the cycles.
    fn adc_read(dev: &Adc) -> (u32, u64) {
        write(dev, SET + CS, CS_START_ONCE);
        let mut cycles = 0;
        while read(dev, CS) & CS_READY == 0 {
            run(dev, 1);
            cycles += 1;
        }
        (read(dev, RESULT), cycles)
    }

    fn select(dev: &Adc, ainsel: u32) {
        write(dev, CLR + CS, 0xf << CS_AINSEL_SHIFT);
        write(dev, SET + CS, ainsel << CS_AINSEL_SHIFT);
    }

    #[test]
    fn a_one_shot_conversion_takes_96_cycles_and_reads_the_level() {
        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        assert_eq!(read(&dev, CS) & CS_READY, 0, "not enabled, not ready");
        write(&dev, CS, CS_EN);
        assert_ne!(read(&dev, CS) & CS_READY, 0);
        assert_eq!(adc_read(&dev), (2048, CONVERSION_CYCLES));
        assert_eq!(read(&dev, CS) & CS_START_ONCE, 0, "self-clearing");
        dev.set_millivolts(0, 3300);
        assert_eq!(adc_read(&dev).0, 4095, "full scale saturates");
        dev.set_millivolts(1, 825);
        select(&dev, 1);
        assert_eq!(adc_read(&dev).0, 1024);
        assert_eq!(dev.millivolts(1), Some(825));
        assert_eq!(dev.millivolts(4), None);
        // No FIFO: nothing was queued.
        assert_ne!(read(&dev, FCS) & FCS_EMPTY, 0);
    }

    #[test]
    fn the_temperature_sensor_inverts_the_datasheet_formula() {
        let dev = Adc::default();
        write(&dev, CS, CS_EN);
        select(&dev, 4);
        assert_eq!(adc_read(&dev).0, 0, "the bias source is off");
        write(&dev, SET + CS, CS_TS_EN);
        assert_eq!(adc_read(&dev).0, 876, "0.706 V at 27 °C");
        // §12.4.6's note: 891 is 20.1 °C.
        dev.set_temperature_mc(20_100);
        assert_eq!(adc_read(&dev).0, 891);
        select(&dev, 7);
        assert_eq!(adc_read(&dev).0, 0, "no such channel on an RP2350A");
    }

    #[test]
    fn free_running_fills_the_fifo_at_the_paced_rate_and_requests() {
        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        let (_wi, irq) = watch(&dev, IRQ_PIN);
        let (_wd, dreq) = watch(&dev, DREQ_PIN);
        write(&dev, CS, CS_EN);
        // `adc_fifo_setup(true, true, 4, false, false)` and 1 kS/s... scaled
        // down: one conversion per 480 cycles.
        write(&dev, FCS, FCS_EN | FCS_DREQ_EN | (4 << FCS_THRESH_SHIFT));
        write(&dev, DIV, 479 << 8);
        write(&dev, INTE, 1);
        write(&dev, SET + CS, CS_START_MANY);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 96)
        );
        run(&dev, 95);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 0);
        run(&dev, 1);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 1);
        assert_ne!(read(&dev, CS) & CS_READY, 0, "between conversions");
        // The second starts at 480 and ends at 576; the fourth at 1536.
        run(&dev, 480 - 96);
        assert_eq!(read(&dev, CS) & CS_READY, 0);
        run(&dev, 96 + 2 * 480 - 1);
        assert!(!irq.is_high() && !dreq.is_high(), "three samples, threshold four");
        run(&dev, 1);
        assert!(irq.is_high() && dreq.is_high());
        assert_eq!(read(&dev, INTR), 1);
        assert_eq!(read(&dev, FIFO), 2048);
        assert!(!irq.is_high() && !dreq.is_high(), "draining below THRESH clears it");
        assert_eq!(read(&dev, INTS), 0);
        // Stop, and let the FIFO overflow first.
        run(&dev, 480 * 10);
        let fcs = read(&dev, FCS);
        assert_ne!(fcs & FCS_FULL, 0);
        assert_ne!(fcs & FCS_OVER, 0);
        write(&dev, CLR + CS, CS_START_MANY);
        run(&dev, 96);
        assert_eq!(Device::next_event_tick(&dev), None);
        write(&dev, FCS, fcs & FCS_RW | FCS_OVER);
        assert_eq!(read(&dev, FCS) & FCS_OVER, 0, "write one to clear");
        for _ in 0..FIFO_DEPTH {
            assert_eq!(read(&dev, FIFO), 2048);
        }
        assert_eq!(read(&dev, FCS) & FCS_UNDER, 0);
        assert_eq!(read(&dev, FIFO), 0);
        assert_ne!(read(&dev, FCS) & FCS_UNDER, 0, "a read of an empty FIFO");
    }

    #[test]
    fn back_to_back_round_robin_with_shift() {
        let props = Props::new()
            .with("channel0-mv", 3300u64)
            .with("channel1-mv", 1650u64)
            .with("channel2-mv", 825u64);
        let dev = Adc::new(&props).unwrap();
        write(&dev, CS, CS_EN);
        write(&dev, FCS, FCS_EN | FCS_SHIFT | (1 << FCS_THRESH_SHIFT));
        // §12.4.3.3's example: AINSEL 0, RROBIN 0x06.
        write(&dev, SET + CS, CS_START_MANY | (0x06 << CS_RROBIN_SHIFT));
        run(&dev, 96 * 5);
        let got: Vec<u32> = (0..5).map(|_| read(&dev, FIFO)).collect();
        assert_eq!(got, [0xff, 0x80, 0x40, 0x80, 0x40]);
        assert_eq!((read(&dev, CS) >> CS_AINSEL_SHIFT) & 0xf, 1);
        // A debugger's read pops nothing and advances nothing.
        run(&dev, 96);
        let peek = dev.regs.read_reg(FIFO, MemAttrs::DEBUG).unwrap();
        assert_eq!(peek, 0x80);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 1);
        assert!(dev.regs.write_reg(CS, 0, AliasOp::Write, MemAttrs::DEBUG).is_err());
    }

    #[test]
    fn a_fractional_divider_alternates_the_interval() {
        let dev = Adc::default();
        write(&dev, CS, CS_EN);
        write(&dev, FCS, FCS_EN);
        // 199.5 + 1 cycles on average: intervals of 200 and 201.
        write(&dev, DIV, (199 << 8) | 0x80);
        write(&dev, SET + CS, CS_START_MANY);
        // Starts at 0, 200, 401, 601, 802: the fifth ends at 898.
        run(&dev, 897);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 4);
        run(&dev, 1);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 5);
    }

    #[test]
    fn a_snapshot_mid_conversion_completes_on_the_same_cycle() {
        let saved = Adc::new(&Props::new().with("channel3-mv", 100u64)).unwrap();
        write(&saved, CS, CS_EN | (3 << CS_AINSEL_SHIFT));
        write(&saved, FCS, FCS_EN | FCS_DREQ_EN | (1 << FCS_THRESH_SHIFT));
        write(&saved, DIV, 999 << 8);
        write(&saved, SET + CS, CS_START_MANY);
        run(&saved, 1040);
        saved.set_millivolts(3, 200);

        let restored = Adc::default();
        let (_w, dreq) = watch(&restored, DREQ_PIN);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::power_on(&saved.regs.config));
        assert!(dreq.is_high(), "one sample was already waiting");
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(read(&restored, FIFO), 124);
        assert!(!dreq.is_high());
        run(&restored, 55);
        assert!(!dreq.is_high());
        run(&restored, 1);
        assert!(dreq.is_high());
        assert_eq!(read(&restored, FIFO), 248);
    }

    #[test]
    fn a_reset_keeps_the_levels_and_drops_the_lines() {
        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        write(&dev, CS, CS_EN);
        write(&dev, INTE, 1);
        write(&dev, INTF, 1);
        assert!(irq.is_high());
        Device::reset(&dev, ResetKind::Warm);
        assert!(!irq.is_high());
        assert_eq!(read(&dev, CS), 0);
        assert_eq!(dev.millivolts(0), Some(1650));
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err());
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("").is_some());
        assert!(Adc::new(&Props::new().with("channels", 5u64)).is_err());
        assert!(Adc::new(&Props::new().with("channel9-mv", 5u64)).is_err());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named(DREQ_PIN).map(|p| p.dir), Some(PortDir::Out));
        assert_eq!(schema.port_named(IRQ_PIN).map(|p| p.dir), Some(PortDir::Out));
    }


    #[test]
    fn the_resets_line_restores_the_registers_and_spares_the_levels() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        let pin = line::released(&dev);
        write(&dev, CS, CS_EN);
        write(&dev, DIV, 0x1234);
        write(&dev, FCS, FCS_EN);
        write(&dev, INTE, 1);
        write(&dev, INTF, 1);
        write(&dev, SET + CS, CS_START_ONCE);
        run(&dev, 10);
        assert!(irq.is_high());

        // `reset_block(RESET_ADC)`, in the middle of a conversion.
        line::set(&pin, true);
        assert!(!irq.is_high());
        assert_eq!(Device::next_event_tick(&dev), None, "nothing converting");
        assert_eq!(line::rd(&dev, CS), 0, "a held block reads zero");
        line::wr(&dev, CS, CS_EN);
        run(&dev, 2 * CONVERSION_CYCLES);

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &Adc::default());
        // The input is the outside world's, and the ADC works again.
        assert_eq!(dev.millivolts(0), Some(1650));
        write(&dev, CS, CS_EN);
        assert_eq!(adc_read(&dev), (2048, CONVERSION_CYCLES));
    }
}
