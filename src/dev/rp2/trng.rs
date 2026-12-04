//! The RP2350 true random number generator (`TRNG`, datasheet §12.12).
//!
//! An Arm TRNG block: a ring oscillator sampled into a 192-bit entropy
//! holding register (EHR). The registers start at `+0x100`:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x100` | `RNG_IMR` | interrupt **mask**: a set bit disables. Resets to `0xf` |
//! | `0x104` | `RNG_ISR` | `EHR_VALID` (0), `AUTOCORR_ERR` (1), `CRNGT_ERR` (2), `VN_ERR` (3). Read-only |
//! | `0x108` | `RNG_ICR` | write ones to clear `RNG_ISR` bits. Reads zero |
//! | `0x10c` | `TRNG_CONFIG` | ring oscillator chain length, 2 bits. Storage |
//! | `0x110` | `TRNG_VALID` | bit 0: the EHR holds a collected value |
//! | `0x114`… | `EHR_DATA0`…`5` | the 192 collected bits; zero until a collection completes |
//! | `0x12c` | `RND_SOURCE_ENABLE` | bit 0 starts the entropy source |
//! | `0x130` | `SAMPLE_CNT1` | clocks between samples. Resets to `0xffff` |
//! | `0x134` | `AUTOCORR_STATISTIC` | reads zero; any write "resets" it |
//! | `0x138` | `TRNG_DEBUG_CONTROL` | the three bypass bits (3:1). Storage |
//! | `0x140` | `TRNG_SW_RESET` | bit 0 resets the block. **Reads zero** |
//! | `0x1b4` | `RNG_DEBUG_EN_INPUT` | bit 0. Storage |
//! | `0x1b8` | `TRNG_BUSY` | bit 0: a collection is running |
//! | `0x1bc` | `RST_BITS_COUNTER` | any write, with the source disabled, drops the collected value |
//! | `0x1c0` | `RNG_VERSION` | reads zero, the documented reset value |
//! | `0x1e0`… | `RNG_BIST_CNTR_0`…`2` | read zero |
//!
//! # What it does
//!
//! Setting `RND_SOURCE_ENABLE` starts a collection (`TRNG_BUSY` = 1). When
//! it completes the EHR fills, `TRNG_VALID` and `RNG_ISR.EHR_VALID` set and
//! `TRNG_BUSY` drops. Reading the *last* result register, `EHR_DATA5`,
//! clears the EHR and `TRNG_VALID` (§12.12.3) and — the source still being
//! enabled — starts the next collection.
//!
//! `RNG_ISR.EHR_VALID` is an interrupt status bit: once set it stays set
//! until `RNG_ICR` or a software reset clears it, through an `EHR_DATA5`
//! read and through the source being disabled. The boot ROM depends on
//! exactly that. Its loop writes `RNG_ICR` *while* a collection is running,
//! waits for `TRNG_BUSY` to drop, and on its last pass leaves the result
//! unread, disables the source, and later requires `RNG_ISR == 1`.
//!
//! That sequence is also why **a collection cannot complete inside the
//! access that started it**: the `RNG_ICR` write that follows would clear a
//! flag the ROM is about to require. Hardware has the same ordering for the
//! same reason — 192 samples take a couple of hundred cycles and the ROM's
//! `RNG_ICR` write lands a dozen cycles in. So a collection takes time, in
//! one of two ways:
//!
//! | `bit-ticks` | A collection completes |
//! | --- | --- |
//! | *n* > 0 (default 1) | `192 × max(SAMPLE_CNT1, 1) × n` ticks of this device's clock domain after it starts. The device is lazily advanced: the guest's poll is what catches it up, and the `irq` output rises on time |
//! | 0 | at the first read of `TRNG_BUSY`, `RNG_ISR`, `TRNG_VALID` or an `EHR_DATA` register after it starts. No clock domain is needed, but nothing happens until firmware looks, so **`irq` cannot wake a core that is waiting for it** |
//!
//! A write to `SAMPLE_CNT1` restarts a running collection (the boot ROM
//! source notes that hardware does so). Both the boot ROM and pico-sdk's
//! `pico_rand` write `SAMPLE_CNT1 = 0`, bypass the decorrelators through
//! `TRNG_DEBUG_CONTROL`, and poll `TRNG_BUSY`; both run in either mode.
//!
//! # The data
//!
//! Every EHR word comes from a SplitMix64 generator (Steele, Lea and Flood,
//! "Fast splittable pseudorandom number generators", OOPSLA 2014; the
//! constants are Vigna's public-domain reference) seeded by the `seed`
//! property. The same seed gives the same sequence on every host and every
//! run, and a reset of the device starts it again. `TRNG_SW_RESET` does not
//! reseed it. **Nothing here is random**, and nothing reads the host.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.TRNG` (bit 25;
//! [`resetin`]), which the boot ROM pulses before its first
//! collection. Its rising edge does what `TRNG_SW_RESET` does — every
//! register back to its reset value, a collection in progress abandoned,
//! the EHR cleared, `irq` dropped — and like it does **not** rewind the
//! generator, which stands in for a noise source no reset of the block
//! reaches. A held block reads zero and drops writes.
//!
//! # Not modelled
//!
//! * The entropy tests. No collection ever fails: `AUTOCORR_ERR`,
//!   `CRNGT_ERR` and `VN_ERR` are never raised, `AUTOCORR_STATISTIC` and the
//!   BIST counters read zero, and the bypass bits change nothing.
//! * `TRNG_CONFIG` and `RNG_DEBUG_EN_INPUT` are storage; the ring oscillator
//!   has no frequency.
//! * The von Neumann decorrelator's effect on timing: a collection takes the
//!   same number of ticks with or without `VNC_BYPASS`.
//!
//! Sources: the RP2350 datasheet §12.12; pico-sdk `hardware/regs/trng.h`
//! and `pico_rand/rand.c` (BSD-3-Clause); pico-bootrom-rp2350
//! `varm_boot_path.c` (BSD-3-Clause) for the sequence the boot ROM runs.
//! None of their code is reproduced.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::entropy::EntropyMeter;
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

const CLASS_NAME: &str = "rp.trng";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// The name of the interrupt output.
pub const IRQ_PIN: &str = "irq";

const RNG_IMR: u64 = 0x100;
const RNG_ISR: u64 = 0x104;
const RNG_ICR: u64 = 0x108;
const TRNG_CONFIG: u64 = 0x10c;
const TRNG_VALID: u64 = 0x110;
const EHR_DATA0: u64 = 0x114;
const EHR_DATA5: u64 = 0x128;
const RND_SOURCE_ENABLE: u64 = 0x12c;
const SAMPLE_CNT1: u64 = 0x130;
const AUTOCORR_STATISTIC: u64 = 0x134;
const TRNG_DEBUG_CONTROL: u64 = 0x138;
const TRNG_SW_RESET: u64 = 0x140;
const RNG_DEBUG_EN_INPUT: u64 = 0x1b4;
const TRNG_BUSY: u64 = 0x1b8;
const RST_BITS_COUNTER: u64 = 0x1bc;

/// `RNG_ISR.EHR_VALID`.
const INT_EHR_VALID: u32 = 1 << 0;
/// `RNG_ISR.AUTOCORR_ERR`: "cannot be cleared by SW".
const INT_AUTOCORR_ERR: u32 = 1 << 1;
/// The four interrupt bits.
const INT_MASK: u32 = 0xf;
/// `TRNG_DEBUG_CONTROL`: the three bypass bits; bit 0 is reserved.
const DEBUG_CONTROL_MASK: u32 = 0xe;

/// How many bits a collection gathers.
const EHR_BITS: u64 = 192;

/// "No deadline": no collection is being timed.
const NO_DEADLINE: u64 = u64::MAX;

/// The default `bit-ticks`: one tick per sample at `SAMPLE_CNT1` ≤ 1, which
/// on clk_sys is the boot ROM's "one ROSC bit into EHR every cycle".
const DEFAULT_BIT_TICKS: u64 = 1;

/// The default `seed`. Arbitrary; any value works, zero included.
const DEFAULT_SEED: u64 = 0x5eed_2350_7a11_0001;

/// Everything the guest can see or change, plus the device's own position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    imr: u32,
    isr: u32,
    config: u32,
    /// The entropy holding register; zero unless `valid`.
    ehr: [u32; 6],
    /// `TRNG_VALID`: the EHR holds a collected value.
    valid: bool,
    source_enable: bool,
    sample_cnt1: u32,
    debug_control: u32,
    debug_en_input: u32,
    /// `TRNG_BUSY`: a collection is running.
    collecting: bool,
    /// When it completes, in timed mode.
    done_at: u64,
    /// The SplitMix64 state.
    prng: u64,
    /// The tick this device has been advanced to.
    tick: u64,
}

impl State {
    fn power_on(seed: u64) -> State {
        State {
            imr: INT_MASK,
            isr: 0,
            config: 0,
            ehr: [0; 6],
            valid: false,
            source_enable: false,
            sample_cnt1: 0xffff,
            debug_control: 0,
            debug_en_input: 0,
            collecting: false,
            done_at: NO_DEADLINE,
            prng: seed,
            tick: 0,
        }
    }

    /// The registers back to reset, keeping what is not a register: the
    /// generator's position and the device's place in time.
    fn sw_reset(&mut self) {
        *self = State {
            prng: self.prng,
            tick: self.tick,
            ..State::power_on(0)
        };
    }

    /// One SplitMix64 step.
    fn next_u64(&mut self) -> u64 {
        // The generator is defined modulo 2^64.
        self.prng = self.prng.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.prng;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Begin gathering 192 bits. `bit_ticks` of zero leaves it untimed.
    fn start(&mut self, bit_ticks: u64) {
        self.collecting = true;
        self.done_at = if bit_ticks == 0 {
            NO_DEADLINE
        } else {
            let per_bit = u64::from(self.sample_cnt1.max(1)).saturating_mul(bit_ticks);
            self.tick.saturating_add(EHR_BITS.saturating_mul(per_bit))
        };
    }

    fn stop(&mut self) {
        self.collecting = false;
        self.done_at = NO_DEADLINE;
    }

    /// The collection finishes: the EHR fills and `EHR_VALID` rises.
    fn complete(&mut self) {
        self.stop();
        for pair in 0..3 {
            let bits = self.next_u64();
            self.ehr[2 * pair] = bits as u32;
            self.ehr[2 * pair + 1] = (bits >> 32) as u32;
        }
        self.valid = true;
        self.isr |= INT_EHR_VALID;
    }

    fn pending(&self) -> bool {
        self.isr & !self.imr & INT_MASK != 0
    }
}

/// The register block.
struct Registers {
    state: Mutex<State>,
    seed: u64,
    bit_ticks: u64,
    /// The `irq` output, once a board connects it.
    irq: Mutex<Option<WireSource>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The `RESETS` line.
    reset: ResetInput,
    /// Every `EHR_DATA` word the guest has read out of a full EHR, published
    /// as [`ExportId::ENTROPY_METER`]. Observation only: never read here,
    /// never saved, untouched by reset.
    meter: Arc<EntropyMeter>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("bit-ticks", &self.bit_ticks);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    /// Catch the device up before answering an access. No lock held.
    fn sync(&self, attrs: MemAttrs) {
        if attrs.debug || self.bit_ticks == 0 {
            // A debug access advances nothing; an untimed device has no
            // clock to catch up with.
            return;
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
    }

    /// The other half of [`Registers::sync`], at the end of the access.
    fn settle(&self) {
        if self.bit_ticks != 0 {
            self.lazy.settle(self.next_event_tick());
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    /// Republish what the lock-free lazy surface reads.
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = if state.done_at <= state.tick {
            u64::MAX
        } else {
            state.done_at
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Drive `irq` to what `RNG_ISR & ~RNG_IMR` says. **No lock held.**
    fn refresh_irq(&self) {
        let level = Level::from_bool(self.state.lock().pending());
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    /// Simulate forward: a timed collection finishes.
    fn advance_to(&self, tick: u64) {
        {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            state.tick = tick;
            if state.collecting && state.done_at <= tick {
                state.complete();
            }
            self.republish(&state);
        }
        self.refresh_irq();
    }

    fn read_locked(&self, state: &mut State, offset: u64, debug: bool) -> u32 {
        if !debug
            && self.bit_ticks == 0
            && state.collecting
            && matches!(offset, RNG_ISR | TRNG_VALID | TRNG_BUSY | EHR_DATA0..=EHR_DATA5)
        {
            // Untimed: the collection is over the moment firmware looks.
            state.complete();
        }
        match offset {
            RNG_IMR => state.imr,
            RNG_ISR => state.isr,
            TRNG_CONFIG => state.config,
            TRNG_VALID => u32::from(state.valid),
            EHR_DATA0..=EHR_DATA5 => {
                let value = state.ehr[((offset - EHR_DATA0) / 4) as usize];
                if state.valid && !debug {
                    // A collected word, read by the guest: 32 random bits
                    // delivered. An empty EHR reads zero and draws nothing.
                    self.meter.deliver(4);
                }
                if offset == EHR_DATA5 && state.valid && !debug {
                    // Reading the last word empties the EHR, and a source
                    // that is still enabled starts filling it again.
                    state.ehr = [0; 6];
                    state.valid = false;
                    if state.source_enable {
                        state.start(self.bit_ticks);
                    }
                }
                value
            }
            RND_SOURCE_ENABLE => u32::from(state.source_enable),
            SAMPLE_CNT1 => state.sample_cnt1,
            TRNG_DEBUG_CONTROL => state.debug_control,
            RNG_DEBUG_EN_INPUT => state.debug_en_input,
            TRNG_BUSY => u32::from(state.collecting),
            // RNG_ICR, AUTOCORR_STATISTIC, TRNG_SW_RESET, RST_BITS_COUNTER,
            // RNG_VERSION, the BIST counters and every hole.
            _ => 0,
        }
    }

    fn write_locked(&self, state: &mut State, offset: u64, wdata: u32, op: AliasOp) {
        // What a register that always reads zero sees of a write: the
        // strobes (`RNG_ICR`, `TRNG_SW_RESET`).
        let strobe = op.apply(0, wdata);
        match offset {
            RNG_IMR => state.imr = op.apply(state.imr, wdata) & INT_MASK,
            RNG_ICR => state.isr &= !(strobe & INT_MASK & !INT_AUTOCORR_ERR),
            TRNG_CONFIG => state.config = op.apply(state.config, wdata) & 0x3,
            RND_SOURCE_ENABLE => {
                let enable = op.apply(u32::from(state.source_enable), wdata) & 1 != 0;
                if enable && !state.source_enable && !state.valid {
                    state.start(self.bit_ticks);
                } else if !enable {
                    state.stop();
                }
                state.source_enable = enable;
            }
            SAMPLE_CNT1 => {
                state.sample_cnt1 = op.apply(state.sample_cnt1, wdata);
                if state.collecting {
                    // "Writing to this register seems to restart the
                    // sampling" — the boot ROM's own note on the hardware.
                    state.start(self.bit_ticks);
                }
            }
            TRNG_DEBUG_CONTROL => {
                state.debug_control = op.apply(state.debug_control, wdata) & DEBUG_CONTROL_MASK;
            }
            TRNG_SW_RESET => {
                if strobe & 1 != 0 {
                    state.sw_reset();
                }
            }
            RNG_DEBUG_EN_INPUT => {
                state.debug_en_input = op.apply(state.debug_en_input, wdata) & 1;
            }
            RST_BITS_COUNTER => {
                // "Writing any value ... RND_SOURCE_ENABLE must be unset."
                if !state.source_enable {
                    state.ehr = [0; 6];
                    state.valid = false;
                }
            }
            // "Any write to the register resets the counter", which never
            // left zero.
            AUTOCORR_STATISTIC => {}
            // RNG_ISR, TRNG_VALID and TRNG_BUSY are read-only.
            _ => {}
        }
    }
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // A collection that completed before this instant completed.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        // What `TRNG_SW_RESET` does, and for the same reason: the
        // generator's position stands in for the noise source, which is not
        // a register and which no reset of the block rewinds.
        {
            let mut state = self.state.lock();
            state.sw_reset();
            self.republish(&state);
        }
        self.refresh_irq();
    }
}

impl RegBlock for Registers {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        self.sync(attrs);
        let value = {
            let mut state = self.state.lock();
            let value = self.read_locked(&mut state, offset, attrs.debug);
            self.republish(&state);
            value
        };
        if !attrs.debug {
            self.refresh_irq();
            self.settle();
        }
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write could start a collection or clear a flag the
            // guest is about to test; refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        {
            let mut state = self.state.lock();
            self.write_locked(&mut state, offset, wdata, op);
            self.republish(&state);
        }
        self.refresh_irq();
        self.settle();
        Ok(())
    }
}

/// The RP2350 true random number generator.
#[derive(Debug)]
pub struct Trng {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Trng {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or is one
    /// this class does not know.
    pub fn new(props: &Props) -> Result<Trng> {
        let mut r = props.reader();
        let seed = r.or("seed", DEFAULT_SEED)?;
        let bit_ticks = r.or("bit-ticks", DEFAULT_BIT_TICKS)?;
        r.finish()?;
        Ok(Trng::with_config(seed, bit_ticks))
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn with_config(seed: u64, bit_ticks: u64) -> Trng {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on(seed)),
            seed,
            bit_ticks,
            irq: Mutex::with_rank(LockRank::WIRE, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
            meter: Arc::new(EntropyMeter::new()),
        });
        let region = Arc::new(Region::io(
            "trng",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Trng { regs, region }
    }
}

impl Device for Trng {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            let tick = state.tick;
            *state = State::power_on(self.regs.seed);
            state.tick = tick;
            self.regs.republish(&state);
        }
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let state = *self.regs.state.lock();
        for word in [
            state.imr,
            state.isr,
            state.config,
            state.sample_cnt1,
            state.debug_control,
            state.debug_en_input,
        ] {
            w.write_u32(word)?;
        }
        for word in state.ehr {
            w.write_u32(word)?;
        }
        w.write_bool(state.valid)?;
        w.write_bool(state.source_enable)?;
        w.write_bool(state.collecting)?;
        w.write_u64(state.done_at)?;
        w.write_u64(state.prng)?;
        w.write_u64(state.tick)
        // The `irq` wire is wiring, not chip state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let mut state = State::power_on(self.regs.seed);
        state.imr = r.read_u32()? & INT_MASK;
        state.isr = r.read_u32()? & INT_MASK;
        state.config = r.read_u32()? & 0x3;
        state.sample_cnt1 = r.read_u32()?;
        state.debug_control = r.read_u32()? & DEBUG_CONTROL_MASK;
        state.debug_en_input = r.read_u32()? & 1;
        for word in &mut state.ehr {
            *word = r.read_u32()?;
        }
        state.valid = r.read_bool()?;
        state.source_enable = r.read_bool()?;
        state.collecting = r.read_bool()?;
        state.done_at = r.read_u64()?;
        state.prng = r.read_u64()?;
        state.tick = r.read_u64()?;
        if state.collecting && (state.valid || !state.source_enable) {
            return Err(Error::State(
                "TRNG snapshot is collecting with a full EHR or a disabled source".to_string(),
            ));
        }
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.regs.meter.answer(which)
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.regs, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("the TRNG drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.regs.irq.lock() = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn is_lazy(&self) -> bool {
        // A timed collection ends at a tick, and the guest's poll of
        // `TRNG_BUSY` is what has to see it end. Untimed, there is no tick.
        self.regs.bit_ticks != 0
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // A collection completes at its event, and only there is a random
        // draw made; between events the interrupt is re-driven unchanged.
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
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Trng {}

/// The `rp.trng` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 TRNG: 192-bit collections with BUSY/VALID/ISR and the interrupt, filled \
              from a seeded integer generator",
    properties: &[
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "seed of the generator every EHR word comes from; the same seed gives the \
                      same sequence",
        },
        PropertySpec {
            name: "bit-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks of this device's clock domain per sample at SAMPLE_CNT1 <= 1 \
                      (default 1); 0 needs no clock and completes a collection when firmware \
                      first reads its status",
        },
    ],
    construct: |props| Ok(Box::new(Trng::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Trng::new(props)?)))
}

/// What the validator should know about `rp.trng`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("seed", ValueKind::Uint))
            .prop(PropSchema::new("bit-ticks", ValueKind::Uint))
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::sha256::Sha256;

    const SET: u64 = 0x2000;

    fn read(dev: &Trng, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Trng, offset: u64, value: u32) {
        dev.regs
            .write_reg(offset, value, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &Trng, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    #[test]
    fn reset_values() {
        let dev = Trng::with_config(1, 1);
        for (offset, value) in [
            (RNG_IMR, 0xf),
            (RNG_ISR, 0),
            (RNG_ICR, 0),
            (TRNG_CONFIG, 0),
            (TRNG_VALID, 0),
            (EHR_DATA0, 0),
            (EHR_DATA5, 0),
            (RND_SOURCE_ENABLE, 0),
            (SAMPLE_CNT1, 0xffff),
            (AUTOCORR_STATISTIC, 0),
            (TRNG_DEBUG_CONTROL, 0),
            (TRNG_SW_RESET, 0),
            (RNG_DEBUG_EN_INPUT, 0),
            (TRNG_BUSY, 0),
            (RST_BITS_COUNTER, 0),
            (0x1c0, 0),
            (0x1e0, 0),
            (0x000, 0),
        ] {
            assert_eq!(read(&dev, offset), value, "reset of {offset:#x}");
        }
    }

    #[test]
    fn masks() {
        let dev = Trng::with_config(1, 1);
        for offset in [RNG_IMR, TRNG_CONFIG, TRNG_DEBUG_CONTROL, RNG_DEBUG_EN_INPUT] {
            write(&dev, offset, 0xffff_ffff);
        }
        write(&dev, RNG_ISR, 0xffff_ffff);
        write(&dev, TRNG_VALID, 0xffff_ffff);
        assert_eq!(read(&dev, RNG_IMR), 0xf);
        assert_eq!(read(&dev, TRNG_CONFIG), 0x3);
        assert_eq!(read(&dev, TRNG_DEBUG_CONTROL), 0xe);
        assert_eq!(read(&dev, RNG_DEBUG_EN_INPUT), 0x1);
        assert_eq!(read(&dev, RNG_ISR), 0);
        assert_eq!(read(&dev, TRNG_VALID), 0);
        // The software reset reads zero and puts the registers back.
        write(&dev, SAMPLE_CNT1, 17);
        write(&dev, TRNG_SW_RESET, 1);
        assert_eq!(read(&dev, TRNG_SW_RESET), 0);
        assert_eq!(read(&dev, TRNG_CONFIG), 0);
        assert_eq!(read(&dev, SAMPLE_CNT1), 0xffff);
    }

    #[test]
    fn a_timed_collection_takes_its_ticks_and_ehr_data5_starts_the_next() {
        let dev = Trng::with_config(7, 2);
        write(&dev, SAMPLE_CNT1, 3);
        write(&dev, RND_SOURCE_ENABLE, 1);
        assert_eq!(read(&dev, TRNG_BUSY), 1);
        assert_eq!(Device::next_event_tick(&dev), Some(192 * 3 * 2));
        tick(&dev, 192 * 3 * 2 - 1);
        assert_eq!(read(&dev, TRNG_BUSY), 1);
        assert_eq!(read(&dev, TRNG_VALID), 0);
        assert_eq!(read(&dev, EHR_DATA0), 0);
        tick(&dev, 1);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        assert_eq!(read(&dev, TRNG_VALID), 1);
        assert_eq!(read(&dev, RNG_ISR), 1);
        assert_eq!(Device::next_event_tick(&dev), None);

        let first: Vec<u32> = (0..6).map(|i| read(&dev, EHR_DATA0 + 4 * i)).collect();
        assert!(first.iter().all(|w| *w != 0));
        // Reading EHR_DATA5 emptied the EHR and restarted the source; the
        // interrupt status stays until RNG_ICR.
        assert_eq!(read(&dev, TRNG_VALID), 0);
        assert_eq!(read(&dev, EHR_DATA0), 0);
        assert_eq!(read(&dev, TRNG_BUSY), 1);
        assert_eq!(read(&dev, RNG_ISR), 1);
        write(&dev, RNG_ICR, 1);
        assert_eq!(read(&dev, RNG_ISR), 0);
        tick(&dev, 192 * 3 * 2);
        let second: Vec<u32> = (0..6).map(|i| read(&dev, EHR_DATA0 + 4 * i)).collect();
        assert_ne!(first, second);

        // The same seed gives the same words.
        let again = Trng::with_config(7, 0);
        write(&again, RND_SOURCE_ENABLE, 1);
        let replay: Vec<u32> = (0..6).map(|i| read(&again, EHR_DATA0 + 4 * i)).collect();
        assert_eq!(first, replay);
    }

    #[test]
    fn disabling_the_source_stops_a_collection_and_keeps_the_flags() {
        let dev = Trng::with_config(1, 1);
        write(&dev, SAMPLE_CNT1, 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        tick(&dev, 100);
        write(&dev, RND_SOURCE_ENABLE, 0);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        tick(&dev, 1000);
        assert_eq!(read(&dev, RNG_ISR), 0);
        // A completed one survives the disable; RST_BITS_COUNTER then drops
        // the value but not the interrupt status.
        write(&dev, RND_SOURCE_ENABLE, 1);
        tick(&dev, 192);
        write(&dev, RST_BITS_COUNTER, 0);
        assert_eq!(read(&dev, TRNG_VALID), 1);
        write(&dev, RND_SOURCE_ENABLE, 0);
        assert_eq!(read(&dev, TRNG_VALID), 1);
        assert_eq!(read(&dev, RNG_ISR), 1);
        write(&dev, RST_BITS_COUNTER, 0);
        assert_eq!(read(&dev, TRNG_VALID), 0);
        assert_eq!(read(&dev, EHR_DATA0), 0);
        assert_eq!(read(&dev, RNG_ISR), 1);
    }

    #[test]
    fn each_ehr_data_read_of_a_full_ehr_is_one_metered_draw() {
        let dev = Trng::with_config(3, 0);
        let meter = Device::export(&dev, ExportId::ENTROPY_METER)
            .and_then(|e| EntropyMeter::from_export(&e))
            .expect("the TRNG publishes a meter");
        // Nothing collected yet: an `EHR_DATA` read is zero and no draw.
        assert_eq!(read(&dev, EHR_DATA0), 0);
        assert_eq!(meter.draws(), 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        // A debugger looking at the whole EHR draws nothing.
        for i in 0..6 {
            dev.regs
                .read_reg(EHR_DATA0 + 4 * i, MemAttrs::DEBUG)
                .expect("a debug read");
        }
        assert_eq!(meter.draws(), 0);
        // Untimed, the first guest look completes the collection.
        for i in 0..6 {
            read(&dev, EHR_DATA0 + 4 * i);
        }
        assert_eq!(meter.read().draws, 6);
        assert_eq!(meter.delivered(), 24);
        assert_eq!(meter.internal(), 0);
    }

    #[test]
    fn a_debug_read_neither_completes_nor_consumes() {
        let dev = Trng::with_config(1, 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        let debug = |offset| dev.regs.read_reg(offset, MemAttrs::DEBUG).unwrap();
        assert_eq!(debug(TRNG_BUSY), 1);
        assert_eq!(debug(RNG_ISR), 0);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        let last = debug(EHR_DATA5);
        assert_ne!(last, 0);
        assert_eq!(debug(TRNG_VALID), 1);
        assert_eq!(read(&dev, EHR_DATA5), last);
        assert_eq!(debug(TRNG_VALID), 0);
        assert_eq!(
            dev.regs
                .write_reg(RNG_ICR, 1, AliasOp::Write, MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
    }

    #[test]
    fn the_interrupt_follows_isr_and_the_mask() {
        let dev = Trng::with_config(1, 1);
        write(&dev, SAMPLE_CNT1, 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        tick(&dev, 192);
        // Masked out of reset.
        assert!(!dev.regs.state.lock().pending());
        // hw_clear_bits(&trng_hw->rng_imr, EHR_VALID_INT_MASK)
        dev.regs
            .write_reg(RNG_IMR, 1, AliasOp::Clear, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RNG_IMR), 0xe);
        assert!(dev.regs.state.lock().pending());
        write(&dev, RNG_ICR, 0xf);
        assert!(!dev.regs.state.lock().pending());
    }

    /// The boot ROM's step 3 (`varm_boot_path.c`, NOTES-bootrom §2.3), access
    /// for access, against this TRNG and the SHA-256 beside it. `step` runs
    /// after every access, which is where a timed device's clock moves.
    fn boot_rom_sequence(trng: &Trng, sha: &Sha256, step: &dyn Fn()) {
        let t = Aliased(Arc::clone(&trng.regs));
        let rd = |offset: u64| {
            let mut w = [0u8; 4];
            t.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
            step();
            u32::from_le_bytes(w)
        };
        let wr = |offset: u64, value: u32| {
            t.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
            step();
        };
        let sha_region = sha.ops();
        let sha_rd = |offset: u64| {
            let mut w = [0u8; 4];
            sha_region.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
            u32::from_le_bytes(w)
        };
        let sha_wr = |offset: u64, value: u32| {
            sha_region
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };

        wr(TRNG_SW_RESET, 1);
        let mut counter = rd(TRNG_SW_RESET);
        assert_eq!(counter, 0, "TRNG_SW_RESET must read 0");
        sha_wr(0x0, 0x1207);
        wr(SAMPLE_CNT1, counter);
        counter += 201;
        let mut blocks = 0;
        loop {
            wr(TRNG_DEBUG_CONTROL, 0xff);
            wr(RND_SOURCE_ENABLE, 0xff);
            wr(RNG_ICR, 0xff);
            let mut polls = 0;
            while rd(TRNG_BUSY) != 0 {
                polls += 1;
                assert!(polls < 10_000, "TRNG_BUSY never dropped");
            }
            counter -= 1;
            if counter == 0 {
                break;
            }
            // EHR_DATA0..5, then RND_SOURCE_ENABLE and SAMPLE_CNT1 as padding.
            let mut any = 0;
            for i in 0..8 {
                let word = rd(EHR_DATA0 + 4 * i);
                if i < 6 {
                    any |= word;
                }
                sha_wr(0x4, word);
            }
            assert_ne!(any, 0, "the EHR was read empty");
            wr(TRNG_CONFIG, sha_rd(0x8));
            blocks += 1;
        }
        wr(TRNG_CONFIG, 0);
        wr(RND_SOURCE_ENABLE, 0);
        assert_eq!(blocks, 200);

        // Step 4 reads SUM0-7 as salts; step 6 requires exactly EHR_VALID.
        assert_eq!(sha_rd(0x0) & 0x6, 0x6, "SHA-256 ready with a valid sum");
        let sums: Vec<u32> = (0..8).map(|i| sha_rd(0x8 + 4 * i)).collect();
        assert!(sums.iter().all(|w| *w != 0));
        assert_eq!(rd(RNG_ISR), 1, "RNG_ISR must read exactly EHR_VALID");
        assert_eq!(rd(TRNG_BUSY), 0);
        assert_eq!(rd(TRNG_SW_RESET), 0);
    }

    #[test]
    fn the_boot_rom_sequence_ends_with_isr_1_on_a_clock() {
        let trng = Trng::with_config(DEFAULT_SEED, DEFAULT_BIT_TICKS);
        let sha = Sha256::default();
        // Four ticks an access: an APB access costs about that.
        boot_rom_sequence(&trng, &sha, &|| tick(&trng, 4));
    }

    #[test]
    fn the_boot_rom_sequence_ends_with_isr_1_untimed() {
        let trng = Trng::with_config(DEFAULT_SEED, 0);
        let sha = Sha256::default();
        assert!(!Device::is_lazy(&trng));
        boot_rom_sequence(&trng, &sha, &|| {});
    }

    #[test]
    fn pico_rand_gets_fresh_words_every_call() {
        // capture_additional_trng_samples(), three times over.
        let dev = Trng::with_config(3, 0);
        let mut seen = Vec::new();
        for _ in 0..3 {
            write(&dev, SAMPLE_CNT1, 0);
            write(&dev, TRNG_DEBUG_CONTROL, 0xffff_ffff);
            write(&dev, RND_SOURCE_ENABLE, 0xffff_ffff);
            write(&dev, RNG_ICR, 0xffff_ffff);
            while read(&dev, TRNG_BUSY) != 0 {}
            let words: Vec<u32> = (0..6).map(|i| read(&dev, EHR_DATA0 + 4 * i)).collect();
            write(&dev, TRNG_CONFIG, 0x1234_5678);
            assert!(!seen.contains(&words));
            seen.push(words);
        }
    }

    #[test]
    fn the_set_alias_enables_the_source() {
        let dev = Trng::with_config(1, 0);
        Aliased(Arc::clone(&dev.regs))
            .write(SET + RND_SOURCE_ENABLE, &[1, 0, 0, 0], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RND_SOURCE_ENABLE), 1);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        assert_eq!(read(&dev, RNG_ISR), 1);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Trng::with_config(11, 1);
        write(&saved, SAMPLE_CNT1, 2);
        write(&saved, RNG_IMR, 0xa);
        write(&saved, TRNG_CONFIG, 2);
        write(&saved, RND_SOURCE_ENABLE, 1);
        tick(&saved, 400);
        // One value collected and consumed, the next under way.
        for i in 0..6 {
            read(&saved, EHR_DATA0 + 4 * i);
        }
        tick(&saved, 10);
        let restored = Trng::with_config(11, 1);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert!(before.collecting);
        assert_eq!(
            Device::next_event_tick(&saved),
            Device::next_event_tick(&restored)
        );
        // And they go on to produce the same words.
        tick(&saved, 400);
        tick(&restored, 400);
        assert_eq!(read(&saved, EHR_DATA0), read(&restored, EHR_DATA0));
        assert_ne!(read(&saved, EHR_DATA0), 0);

        Device::reset(&saved, ResetKind::Cold);
        let mut expect = State::power_on(11);
        expect.tick = saved.regs.state.lock().tick;
        assert_eq!(*saved.regs.state.lock(), expect);
    }


    #[test]
    fn the_resets_line_resets_the_registers_and_not_the_generator() {
        use crate::dev::rp2::resetin::testkit as line;
        use crate::dev::rp2::tickin::probe::watch;

        let collect = |dev: &Trng| -> Vec<u32> {
            write(dev, RND_SOURCE_ENABLE, 1);
            (0..6).map(|i| read(dev, EHR_DATA0 + 4 * i)).collect()
        };
        let dev = Trng::with_config(7, 0);
        let (_w, irq) = watch(&dev, IRQ_PIN);
        let pin = line::released(&dev);
        let first = collect(&dev);
        write(&dev, SAMPLE_CNT1, 17);
        write(&dev, TRNG_CONFIG, 3);
        write(&dev, RNG_IMR, 0);
        assert!(irq.is_high(), "EHR_VALID, unmasked");

        // What the boot ROM does first: SET then CLR of RESETS.RESET.TRNG.
        line::set(&pin, true);
        assert!(!irq.is_high());
        assert_eq!(line::rd(&dev, SAMPLE_CNT1), 0, "a held block reads zero");
        line::wr(&dev, RND_SOURCE_ENABLE, 1);
        line::set(&pin, false);
        line::assert_reset_registers(&dev, &Trng::with_config(7, 0));
        assert_eq!(read(&dev, SAMPLE_CNT1), 0xffff);
        assert_eq!(read(&dev, RNG_IMR), 0xf);
        assert_eq!(read(&dev, TRNG_BUSY), 0, "the held write started nothing");

        // The noise source is not a register: the next collection is the
        // generator's next, exactly as after `TRNG_SW_RESET`.
        let second = collect(&dev);
        assert_ne!(first, second);
        let reference = Trng::with_config(7, 0);
        assert_eq!(collect(&reference), first);
        write(&reference, TRNG_SW_RESET, 1);
        assert_eq!(collect(&reference), second);
    }
}
