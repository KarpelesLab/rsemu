//! A timer group (TIMG0/TIMG1): two 64-bit general-purpose timers with
//! alarms, the main system watchdog (MWDT), and the RTC slow-clock
//! calibration counter.
//!
//! # The timers (ESP32 TRM v5.9 chapter 10, ESP32-S3 TRM v1.8 chapter 12)
//!
//! Each counts the APB clock divided by `Tx_DIVIDER` (§10.2.1: 1 and 2 both
//! divide by 2, 0 divides by 65536), up or down by `Tx_INCREASE`, while
//! `Tx_EN` is set. `TxUPDATE` latches the count into `TxLO`/`TxHI`;
//! `TxLOAD` copies `TxLOADLO`/`TxLOADHI` into the count. With `Tx_ALARM_EN`
//! an alarm fires when the count reaches `TxALARMLO`/`TxALARMHI` — or at once
//! if it is already past (§10.2.3) — sets the timer's `INT_RAW` bit, clears
//! `ALARM_EN`, and with `AUTORELOAD` reloads the count. The S3's counter is
//! 54 bits wide.
//!
//! # The ESP32's LAC timer
//!
//! The ESP32's groups have a third 64-bit timer, `LACT` (`TIMG_LACTCONFIG`
//! `0x70` .. `TIMG_LACTLOAD` `0x94`, ESP-IDF's `soc/timer_group_reg.h`):
//! the timer ESP-IDF's `esp_timer` counts time with on that chip
//! (`esp_timer_impl_lac.c`). Its registers are a general timer's laid out
//! from `0x74` — the count at `0x78`, `UPDATE` at `0x80`, the alarm, the
//! load value and `LOAD` after it — with its configuration at `0x70` and
//! `TIMG_LACTRTC` (the light-sleep step length, stored) at `0x74`; the
//! configuration's `EN`, `INCREASE`, `AUTORELOAD`, `DIVIDER`, `LEVEL_INT_EN`
//! and `ALARM_EN` are a general timer's bits, and its interrupt is bit 3 of
//! the quartet. It runs as the other two do; the light-sleep compensation
//! bits (`LAC_EN`, `CPST_EN`, `RTC_ONLY`) are stored.
//!
//! The interrupt outputs `t0`, `t1`, `wdt` and (ESP32) `lact` are the masked
//! status bits —
//! the level sources the interrupt matrix routes (ESP32: `TG_T0_LEVEL_INT`
//! and friends, gated by each timer's `LEVEL_INT_EN`; the ESP32's separate
//! edge sources are not driven).
//!
//! # The watchdog (ESP32 TRM chapter 11, S3 TRM chapter 13)
//!
//! With `WDT_EN` the MWDT runs its four stages in a loop on the APB clock
//! divided by `WDT_CLK_PRESCALE`, each lasting `WDT_STGn_HOLD` ticks and
//! then doing its action: an interrupt, a CPU reset (MWDT0 resets the PRO
//! CPU and MWDT1 the APP CPU, §11.3.2: the `cpu-reset` output, to be wired
//! to that core's `reset`), or a reset of the main system (a warm machine
//! reset). A write to `WDTFEED` returns it to stage 0. Every watchdog
//! register but the key is write-protected unless `WDTWPROTECT` holds
//! `0x50D83AA1` (§11.3.3). The reason is recorded for `RTC_CNTL_RESET_STATE`
//! (`RESET_REASON_CORE_MWDT0`/`1`, `RESET_REASON_CPU0_MWDT0`, ...).
//!
//! **Flash boot protection** (§11.3.4) is the mask ROM's flash-boot path
//! arming the watchdog for the second-stage bootloader to disarm. This
//! board's direct boot stands in for both, so it is never armed:
//! `WDT_FLASHBOOT_MOD_EN` is stored and the watchdog runs only with `WDT_EN`.
//!
//! # Calibration
//!
//! `RTCCALICFG.RTC_CALI_START` counts `RTC_CALI_MAX` cycles of the slow clock
//! in crystal cycles, as ESP-IDF's clock calibration expects: the result is
//! ready at once in `RTCCALICFG1.RTC_CALI_VALUE`, computed from the board's
//! `xtal-hz` and the clock `RTC_CALI_CLK_SEL` (bits 14:13) picks — 0 the RTC
//! slow clock (`slow-hz`), 1 the fast RC oscillator over 256 (8.5 MHz on the
//! ESP32, 17.5 MHz on the S3: ESP-IDF's `SOC_CLK_RC_FAST_FREQ_APPROX`, which
//! its crystal estimate divides by), 2 the 32.768 kHz crystal — exact
//! arithmetic, not a measurement. With `RTC_CALI_START_CYCLING` (bit 12; set
//! out of reset on the S3) the calibration runs continuously, so `RDY`
//! reads set.
//!
//! # Time
//!
//! Lazily advanced on the APB clock (the machine file binds `clock =` the
//! 80 MHz APB): a count is the ticks since an epoch divided by the divider,
//! and the scheduler is told only of the next alarm or watchdog stage.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, IntBits, Lazy, NEVER, OutPin, ResetCause, Window, merge};
use crate::core::device::{Device, DeviceClass, MachineReset, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.timg";

const STATE_VERSION: u32 = 2;

/// The register window.
pub const WINDOW_LEN: u64 = 0x100;

const WORDS: usize = (WINDOW_LEN / 4) as usize;
const TIMER_STRIDE: u32 = 0x24;
const CONFIG: u32 = 0x00;
const LO: u32 = 0x04;
const HI: u32 = 0x08;
const UPDATE: u32 = 0x0c;
const ALARMLO: u32 = 0x10;
const LOADLO: u32 = 0x18;
const LOAD: u32 = 0x20;
const WDTCONFIG0: u32 = 0x48;
const WDTCONFIG1: u32 = 0x4c;
const WDTCONFIG2: u32 = 0x50;
const WDTFEED: u32 = 0x60;
const WDTWPROTECT: u32 = 0x64;
const RTCCALICFG: u32 = 0x68;
const RTCCALICFG1: u32 = 0x6c;
/// The watchdog's write key (§11.3.3).
pub const WDT_KEY: u32 = 0x50d8_3aa1;

const EN: u32 = 1 << 31;
const INCREASE: u32 = 1 << 30;
const AUTORELOAD: u32 = 1 << 29;
const ALARM_EN: u32 = 1 << 10;
const LEVEL_INT_EN: u32 = 1 << 11;
const CALI_START: u32 = 1 << 31;
const CALI_RDY: u32 = 1 << 15;
const CALI_START_CYCLING: u32 = 1 << 12;

/// `INT_RAW` bits.
const INT_T0: u32 = 1 << 0;
const INT_WDT: u32 = 1 << 2;
/// The ESP32's LAC timer's: `TIMG_LACT_INT_RAW`.
const INT_LACT: u32 = 1 << 3;
/// The ESP32's LAC timer: its configuration, and the base its other
/// registers sit at in a general timer's layout.
const LACT_CONFIG: u32 = 0x70;
const LACT_BASE: u32 = 0x74;
/// The LAC timer's index in [`State::count`].
const LACT: usize = 2;

/// The timers `chip`'s groups have: the LAC timer on the ESP32 only.
const fn timers(chip: Chip) -> usize {
    match chip {
        Chip::Esp32 => 3,
        Chip::Esp32S3 => 2,
    }
}

/// Timer `t`'s register base, in a general timer's layout.
const fn base(t: usize) -> u32 {
    if t == LACT {
        LACT_BASE
    } else {
        t as u32 * TIMER_STRIDE
    }
}

/// Timer `t`'s configuration register.
const fn config_off(t: usize) -> u32 {
    if t == LACT {
        LACT_CONFIG
    } else {
        base(t) + CONFIG
    }
}

/// Timer `t`'s bit in the interrupt quartet.
const fn int_bit(t: usize) -> u32 {
    if t == LACT { INT_LACT } else { INT_T0 << t }
}

/// Non-zero reset values (`soc/timer_group_reg.h`, ESP32).
const RESET_ESP32: &[(u32, u32)] = &[
    (0x000, 0x6000_2000),
    (0x024, 0x6000_2000),
    (0x048, 0x0004_c000),
    (0x04c, 0x0001_0000),
    (0x050, 0x018c_ba80),
    (0x054, 0x07ff_ffff),
    (0x058, 0x000f_ffff),
    (0x05c, 0x000f_ffff),
    (0x064, 0x50d8_3aa1),
    (0x068, 0x0001_3000),
    (0x070, 0x6000_2300),
    (0x0f8, 0x0160_4290),
];

/// Non-zero reset values (`soc/timer_group_reg.h`, ESP32-S3).
const RESET_S3: &[(u32, u32)] = &[
    (0x000, 0x6000_2000),
    (0x024, 0x6000_2000),
    (0x048, 0x0004_c000),
    (0x04c, 0x0001_0000),
    (0x050, 0x018c_ba80),
    (0x054, 0x07ff_ffff),
    (0x058, 0x000f_ffff),
    (0x05c, 0x000f_ffff),
    (0x064, 0x50d8_3aa1),
    (0x068, 0x0001_3000),
    (0x080, 0xffff_ff98),
    (0x0f8, 0x0200_3071),
];

/// Where the interrupt quartet sits: `(ena, raw, st, clr)`.
const fn int_regs(chip: Chip) -> (u32, u32, u32, u32) {
    match chip {
        Chip::Esp32 => (0x98, 0x9c, 0xa0, 0xa4),
        Chip::Esp32S3 => (0x70, 0x74, 0x78, 0x7c),
    }
}

/// One general-purpose timer's count, as an epoch and the value then.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Count {
    /// The value at `epoch`.
    base: u64,
    /// The tick the value was `base` at, plus whole divider periods.
    epoch: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u32>,
    count: [Count; 3],
    ints: IntBits,
    /// The watchdog's stage and the tick it began.
    stage: u8,
    stage_start: u64,
}

impl State {
    fn reset(chip: Chip, now: u64) -> State {
        let mut regs = alloc::vec![0u32; WORDS];
        let table = match chip {
            Chip::Esp32 => RESET_ESP32,
            Chip::Esp32S3 => RESET_S3,
        };
        for &(off, v) in table {
            regs[(off / 4) as usize] = v;
        }
        State {
            regs,
            count: [Count {
                base: 0,
                epoch: now,
            }; 3],
            ints: IntBits::default(),
            stage: 0,
            stage_start: now,
        }
    }

    fn reg(&self, off: u32) -> u32 {
        self.regs[(off / 4) as usize]
    }

    fn set(&mut self, off: u32, v: u32) {
        self.regs[(off / 4) as usize] = v;
    }

    fn config(&self, t: usize) -> u32 {
        self.reg(config_off(t))
    }

    /// The divider in APB ticks per count (§10.2.1).
    fn divider(&self, t: usize) -> u64 {
        match (self.config(t) >> 13) & 0xffff {
            0 => 65536,
            1 | 2 => 2,
            d => u64::from(d),
        }
    }

    fn mask(chip: Chip) -> u64 {
        match chip {
            Chip::Esp32 => u64::MAX,
            Chip::Esp32S3 => (1 << 54) - 1,
        }
    }

    fn pair(&self, t: usize, lo: u32) -> u64 {
        let b = base(t);
        u64::from(self.reg(b + lo)) | (u64::from(self.reg(b + lo + 4)) << 32)
    }

    /// Timer `t`'s count at `now`.
    fn value(&self, chip: Chip, t: usize, now: u64) -> u64 {
        let c = self.count[t];
        if self.config(t) & EN == 0 {
            return c.base;
        }
        let n = now.saturating_sub(c.epoch) / self.divider(t);
        let v = if self.config(t) & INCREASE != 0 {
            c.base.wrapping_add(n)
        } else {
            c.base.wrapping_sub(n)
        };
        v & Self::mask(chip)
    }

    /// Fold the elapsed counts into the base, keeping the divider phase.
    fn rebase(&mut self, chip: Chip, t: usize, now: u64) {
        let v = self.value(chip, t, now);
        let enabled = self.config(t) & EN != 0;
        let div = self.divider(t);
        let c = &mut self.count[t];
        if enabled {
            let n = now.saturating_sub(c.epoch) / div;
            c.epoch = c.epoch.saturating_add(n.saturating_mul(div));
        } else {
            c.epoch = now;
        }
        c.base = v;
    }

    /// The tick timer `t`'s alarm fires at, if armed.
    fn alarm_at(&self, chip: Chip, t: usize, now: u64) -> u64 {
        let cfg = self.config(t);
        if cfg & EN == 0 || cfg & ALARM_EN == 0 {
            return NEVER;
        }
        let alarm = self.pair(t, ALARMLO) & Self::mask(chip);
        let v = self.value(chip, t, now);
        let c = self.count[t];
        let up = cfg & INCREASE != 0;
        let counts = if up {
            if alarm <= v {
                return now;
            }
            alarm - c.base
        } else {
            if alarm >= v {
                return now;
            }
            c.base.wrapping_sub(alarm) & Self::mask(chip)
        };
        c.epoch
            .saturating_add(counts.saturating_mul(self.divider(t)))
            .max(now)
    }

    /// The watchdog's current stage's end, if running.
    fn wdt_at(&self) -> u64 {
        if self.reg(WDTCONFIG0) & EN == 0 {
            return NEVER;
        }
        let prescale = u64::from((self.reg(WDTCONFIG1) >> 16).max(1));
        let hold = u64::from(self.reg(WDTCONFIG2 + 4 * u32::from(self.stage)));
        self.stage_start
            .saturating_add(hold.max(1).saturating_mul(prescale))
    }

    /// The action of stage `stage`: 0 none, 1 interrupt, 2 CPU, 3 system.
    fn action(&self) -> u32 {
        (self.reg(WDTCONFIG0) >> (29 - 2 * u32::from(self.stage))) & 3
    }

    fn next_event(&self, chip: Chip, now: u64) -> u64 {
        (0..timers(chip))
            .map(|t| self.alarm_at(chip, t, now))
            .fold(self.wdt_at(), u64::min)
    }

    fn unlocked(&self) -> bool {
        self.reg(WDTWPROTECT) == WDT_KEY
    }

    /// The four outputs: `t0`, `t1`, `wdt`, `lact` (the ESP32's).
    fn levels(&self, chip: Chip) -> [bool; 4] {
        let st = self.ints.st();
        let gate = |t: usize| chip != Chip::Esp32 || self.config(t) & LEVEL_INT_EN != 0;
        [
            st & INT_T0 != 0 && gate(0),
            st & (INT_T0 << 1) != 0 && gate(1),
            st & INT_WDT != 0,
            chip == Chip::Esp32 && st & INT_LACT != 0 && gate(LACT),
        ]
    }
}

/// What a step of time made the watchdog do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Action {
    None,
    Cpu,
    System,
}

struct Shared {
    chip: Chip,
    index: usize,
    xtal_hz: u64,
    slow_hz: u64,
    state: Mutex<State>,
    lazy: Lazy,
    outs: [OutPin; 4],
    cpu_reset: OutPin,
    cause: Arc<ResetCause>,
    machine: Mutex<Option<Arc<MachineReset>>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("chip", &self.chip)
            .field("index", &self.index)
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn drive(&self) {
        let levels = self.state.lock().levels(self.chip);
        for (pin, high) in self.outs.iter().zip(levels) {
            pin.drive(high);
        }
    }

    fn publish(&self, s: &State) {
        self.lazy.publish(s.next_event(self.chip, self.lazy.now()));
    }

    fn advance_to(&self, target: u64) {
        loop {
            let action = {
                let mut s = self.state.lock();
                let now = self.lazy.now();
                let next = s.next_event(self.chip, now);
                if next > target || next == NEVER {
                    if target > now {
                        self.lazy.set_now(target);
                    }
                    self.publish(&s);
                    break;
                }
                let at = next.max(now);
                self.lazy.set_now(at);
                self.fire(&mut s, at)
            };
            self.act(action);
            self.drive();
        }
        self.drive();
    }

    /// Whatever falls due at `at`.
    fn fire(&self, s: &mut State, at: u64) -> Action {
        for t in 0..timers(self.chip) {
            if s.alarm_at(self.chip, t, at) <= at {
                s.rebase(self.chip, t, at);
                s.ints.raw |= int_bit(t);
                let cfg_off = config_off(t);
                let cfg = s.reg(cfg_off) & !ALARM_EN;
                s.set(cfg_off, cfg);
                if cfg & AUTORELOAD != 0 {
                    s.count[t].base = s.pair(t, LOADLO) & State::mask(self.chip);
                }
            }
        }
        if s.wdt_at() <= at {
            let action = s.action();
            s.stage = (s.stage + 1) % 4;
            s.stage_start = at;
            match action {
                1 => s.ints.raw |= INT_WDT,
                2 => return Action::Cpu,
                3 => return Action::System,
                _ => {}
            }
        }
        Action::None
    }

    fn act(&self, action: Action) {
        match action {
            Action::None => {}
            Action::Cpu => {
                // MWDT0 resets the PRO CPU, MWDT1 the APP CPU (§11.3.2).
                let code = if self.index == 0 { 0x0b } else { 0x11 };
                self.cause.set(self.index, code);
                self.cpu_reset.drive(true);
                self.cpu_reset.drive(false);
            }
            Action::System => {
                self.cause
                    .set_all(if self.index == 0 { 0x07 } else { 0x08 });
                let machine = self.machine.lock().clone();
                if let Some(m) = machine {
                    m.request();
                }
            }
        }
    }
}

struct Regs(Arc<Shared>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        let sh = &self.0;
        sh.lazy.sync(debug);
        let s = sh.state.lock();
        let (ena, raw, st, clr) = int_regs(sh.chip);
        match offset {
            o if o == ena => s.ints.ena,
            o if o == raw => s.ints.raw,
            o if o == st => s.ints.st(),
            o if o == clr => 0,
            UPDATE | LOAD | WDTFEED => 0,
            o if o == TIMER_STRIDE + UPDATE || o == TIMER_STRIDE + LOAD => 0,
            o if sh.chip == Chip::Esp32 && (o == LACT_BASE + UPDATE || o == LACT_BASE + LOAD) => 0,
            // A cycling calibration (`RTC_CALI_START_CYCLING`, bit 12) has
            // always just finished a round.
            RTCCALICFG if s.reg(RTCCALICFG) & CALI_START_CYCLING != 0 => {
                s.reg(RTCCALICFG) | CALI_RDY
            }
            o => s.reg(o),
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let sh = &self.0;
        sh.lazy.sync(false);
        {
            let mut s = sh.state.lock();
            let now = sh.lazy.now();
            let (ena, raw, st, clr) = int_regs(sh.chip);
            match offset {
                o if o == ena => s.ints.ena = merge(s.ints.ena, value, mask),
                o if o == clr => s.ints.raw &= !(value & mask),
                o if o == raw || o == st => {}
                o if o < 2 * TIMER_STRIDE
                    || (sh.chip == Chip::Esp32
                        && (LACT_CONFIG..=LACT_BASE + LOAD).contains(&o)
                        && o != LACT_BASE) =>
                {
                    let t = if o < 2 * TIMER_STRIDE {
                        (o / TIMER_STRIDE) as usize
                    } else {
                        LACT
                    };
                    let b = base(t);
                    // The LAC timer's configuration sits below its base.
                    let rel = if o == config_off(t) { CONFIG } else { o - b };
                    match rel {
                        CONFIG => {
                            s.rebase(sh.chip, t, now);
                            let v = merge(s.reg(o), value, mask);
                            s.set(o, v);
                            s.count[t].epoch = now;
                        }
                        UPDATE => {
                            let v = s.value(sh.chip, t, now);
                            s.set(b + LO, v as u32);
                            s.set(b + HI, (v >> 32) as u32);
                        }
                        LOAD => {
                            let v = s.pair(t, LOADLO) & State::mask(sh.chip);
                            s.count[t] = Count {
                                base: v,
                                epoch: now,
                            };
                        }
                        LO | HI => {}
                        _ => {
                            let v = merge(s.reg(o), value, mask);
                            s.set(o, v);
                        }
                    }
                }
                WDTWPROTECT => {
                    let v = merge(s.reg(WDTWPROTECT), value, mask);
                    s.set(WDTWPROTECT, v);
                }
                o @ WDTCONFIG0..=WDTFEED => {
                    if s.unlocked() {
                        if o == WDTFEED {
                            s.stage = 0;
                            s.stage_start = now;
                        } else {
                            let was = s.reg(WDTCONFIG0) & EN;
                            let v = merge(s.reg(o), value, mask);
                            s.set(o, v);
                            if o == WDTCONFIG0 && was == 0 && v & EN != 0 {
                                s.stage = 0;
                                s.stage_start = now;
                            }
                        }
                    }
                }
                RTCCALICFG => {
                    let v = merge(s.reg(RTCCALICFG), value, mask);
                    let mut stored = v & !CALI_RDY;
                    if v & CALI_START != 0 {
                        let cycles = u64::from((v >> 16) & 0x7fff);
                        // The calibrated clock as a ratio num/den hertz.
                        let (num, den) = match (v >> 13) & 3 {
                            1 => (
                                match sh.chip {
                                    Chip::Esp32 => 8_500_000,
                                    Chip::Esp32S3 => 17_500_000,
                                },
                                256,
                            ),
                            2 => (32_768, 1),
                            _ => (sh.slow_hz.max(1), 1),
                        };
                        let xtal = cycles * sh.xtal_hz * den / num;
                        s.set(RTCCALICFG1, ((xtal as u32) & 0x01ff_ffff) << 7);
                        stored |= CALI_RDY;
                    }
                    s.set(RTCCALICFG, stored);
                }
                RTCCALICFG1 => {}
                o => {
                    if o == 0xf8 {
                        return;
                    }
                    let v = merge(s.reg(o), value, mask);
                    s.set(o, v);
                }
            }
            sh.publish(&s);
        }
        sh.drive();
    }
}

/// A timer group.
pub struct Timg {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for Timg {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Timg")
            .field("shared", &self.shared)
            .finish_non_exhaustive()
    }
}

impl Timg {
    /// Build one from properties: `chip`, `index` (0 for TIMG0, 1 for
    /// TIMG1), `xtal-hz` (default 40 MHz) and `slow-hz` (the RTC slow clock,
    /// default 150 kHz on the ESP32 and 136 kHz on the S3).
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<Timg> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        let index = r.or_range("index", 0u64, 0..=1)? as usize;
        let xtal_hz = r.or("xtal-hz", 40_000_000u64)?;
        let slow_default = match chip {
            Chip::Esp32 => 150_000,
            Chip::Esp32S3 => 136_000,
        };
        let slow_hz = r.or("slow-hz", slow_default)?;
        r.finish()?;
        let cause = ResetCause::attach(props)?;
        Ok(Timg::build(chip, index, xtal_hz, slow_hz, cause))
    }

    fn build(chip: Chip, index: usize, xtal_hz: u64, slow_hz: u64, cause: Arc<ResetCause>) -> Timg {
        let shared = Arc::new(Shared {
            chip,
            index,
            xtal_hz,
            slow_hz,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip, 0)),
            lazy: Lazy::default(),
            outs: Default::default(),
            cpu_reset: OutPin::default(),
            cause,
            machine: Mutex::new(None),
        });
        {
            let s = shared.state.lock();
            shared.publish(&s);
        }
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::new(Regs(Arc::clone(&shared))))) as Arc<dyn MemOps>,
        ));
        Timg { shared, region }
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        Regs(Arc::clone(&self.shared)).read(offset & !3, true)
    }
}

/// The `esp32.timg` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 timer group: two 64-bit timers with alarms, the main watchdog, slow-clock calibration",
    properties: &[
        PropertySpec {
            name: "chip",
            kind: ValueKind::Str,
            required: false,
            summary: "the register layout: `esp32` (default) or `esp32s3`",
        },
        PropertySpec {
            name: "index",
            kind: ValueKind::Uint,
            required: false,
            summary: "0 for TIMG0, 1 for TIMG1: which reset reasons its watchdog reports",
        },
        PropertySpec {
            name: "xtal-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the crystal, for slow-clock calibration (default 40000000)",
        },
        PropertySpec {
            name: "slow-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the RTC slow clock, for calibration (default 150000, 136000 on the S3)",
        },
    ],
    construct: |props| Ok(Box::new(Timg::new(props)?)),
};

impl Device for Timg {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.shared.machine.lock() = Some(ctx.machine_reset()?);
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let now = self.shared.lazy.now();
            let mut s = self.shared.state.lock();
            *s = State::reset(self.shared.chip, now);
            self.shared.publish(&s);
        }
        self.shared.drive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "t0" => self.shared.outs[0].connect(source),
            "t1" => self.shared.outs[1].connect(source),
            "wdt" => self.shared.outs[2].connect(source),
            "lact" => self.shared.outs[3].connect(source),
            "cpu-reset" => self.shared.cpu_reset.connect(source),
            _ => {
                return Err(super::no_port(
                    CLASS_NAME,
                    port,
                    "`t0`, `t1`, `wdt`, `lact` and `cpu-reset`",
                ));
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        for p in &self.shared.outs {
            p.forget();
        }
        self.shared.cpu_reset.forget();
        self.shared.cpu_reset.drive(false);
        self.shared.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        for v in &s.regs {
            w.write_u32(*v)?;
        }
        for c in s.count {
            w.write_u64(c.base)?;
            w.write_u64(c.epoch)?;
        }
        w.write_u32(s.ints.raw)?;
        w.write_u32(s.ints.ena)?;
        w.write_u8(s.stage)?;
        w.write_u64(s.stage_start)?;
        w.write_u64(self.shared.lazy.now())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(self.shared.chip, 0);
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        for c in &mut s.count {
            c.base = r.read_u64()?;
            c.epoch = r.read_u64()?;
        }
        s.ints.raw = r.read_u32()?;
        s.ints.ena = r.read_u32()?;
        s.stage = r.read_u8()?;
        if s.stage > 3 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: watchdog stage {}",
                s.stage
            )));
        }
        s.stage_start = r.read_u64()?;
        let now = r.read_u64()?;
        {
            let mut slot = self.shared.state.lock();
            *slot = s;
            self.shared.lazy.set_now(now);
            self.shared.publish(&slot);
        }
        for p in &self.shared.outs {
            p.forget();
        }
        self.shared.drive();
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.lazy.now()
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.lazy.next()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }
}

impl Instance for Timg {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Timg::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .prop(PropSchema::new("index", ValueKind::Uint).range(0, 1))
        .prop(PropSchema::new("xtal-hz", ValueKind::Uint))
        .prop(PropSchema::new("slow-hz", ValueKind::Uint))
        .region("")
        .region("regs")
        .port("t0", PortDir::Out)
        .port("t1", PortDir::Out)
        .port("wdt", PortDir::Out)
        .port("lact", PortDir::Out)
        .port("cpu-reset", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    fn timg(chip: Chip) -> (Timg, Arc<Probe>) {
        let t = Timg::build(
            chip,
            0,
            40_000_000,
            150_000,
            Arc::new(ResetCause::default()),
        );
        let p = Probe::new();
        t.connect("t0", probe_wire(&p)).unwrap();
        t.announce("");
        (t, p)
    }

    fn w(t: &Timg, off: u32, v: u32) {
        Regs(Arc::clone(&t.shared)).write(off, v, !0);
    }

    #[test]
    fn the_counter_counts_divided_ticks_and_latches_on_update() {
        let (t, _) = timg(Chip::Esp32);
        // Divider 80: one count per microsecond at 80 MHz.
        w(&t, CONFIG, EN | INCREASE | (80 << 13));
        t.advance_to(8000);
        w(&t, UPDATE, 0);
        assert_eq!(t.peek(LO), 100);
        assert_eq!(t.peek(HI), 0);
        // Divider 1 divides by 2, 0 by 65536.
        assert_eq!(State::reset(Chip::Esp32, 0).divider(0), 2);
        let mut s = State::reset(Chip::Esp32, 0);
        s.set(CONFIG, 0);
        assert_eq!(s.divider(0), 65536);
    }

    #[test]
    fn an_alarm_raises_the_interrupt_clears_alarm_en_and_reloads() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let (t, irq) = timg(chip);
            let (ena, raw, _, clr) = int_regs(chip);
            w(&t, ena, 1);
            w(&t, ALARMLO, 50);
            w(&t, LOADLO, 7);
            w(
                &t,
                CONFIG,
                EN | INCREASE | AUTORELOAD | ALARM_EN | LEVEL_INT_EN | (2 << 13),
            );
            assert_eq!(t.next_event_tick(), Some(100));
            t.advance_to(99);
            assert!(!irq.high());
            t.advance_to(100);
            assert!(irq.high());
            assert_eq!(t.peek(raw) & 1, 1);
            assert_eq!(t.peek(CONFIG) & ALARM_EN, 0, "ALARM_EN clears itself");
            w(&t, UPDATE, 0);
            assert_eq!(t.peek(LO), 7, "reloaded");
            w(&t, clr, 1);
            assert!(!irq.high());
            assert_eq!(t.next_event_tick(), None, "disarmed");
        }
    }

    #[test]
    fn the_esp32s_lac_timer_counts_latches_and_alarms() {
        let (t, _) = timg(Chip::Esp32);
        let lact = Probe::new();
        t.connect("lact", probe_wire(&lact)).unwrap();
        let (ena, raw, _, clr) = int_regs(Chip::Esp32);
        // As esp_timer sets it up: divider 40 (2 MHz at 80 MHz), counting up.
        w(&t, LACT_CONFIG, EN | INCREASE | (40 << 13));
        t.advance_to(4000);
        w(&t, LACT_BASE + UPDATE, 0);
        assert_eq!(t.peek(LACT_BASE + LO), 100);
        // An alarm at count 150, which is tick 6000.
        w(&t, ena, INT_LACT);
        w(&t, LACT_BASE + ALARMLO, 150);
        w(&t, LACT_BASE + ALARMLO + 4, 0);
        w(
            &t,
            LACT_CONFIG,
            EN | INCREASE | ALARM_EN | LEVEL_INT_EN | (40 << 13),
        );
        t.advance_to(5999);
        assert!(!lact.high());
        t.advance_to(6000);
        assert!(lact.high());
        assert_eq!(t.peek(raw) & INT_LACT, INT_LACT);
        assert_eq!(t.peek(raw) & INT_WDT, 0, "not the watchdog's bit");
        w(&t, clr, INT_LACT);
        assert!(!lact.high());
        // The S3's groups have none: 0x70 is its interrupt enable.
        let (s3, _) = timg(Chip::Esp32S3);
        w(&s3, 0x70, 1);
        assert_eq!(s3.next_event_tick(), None);
    }

    #[test]
    fn an_alarm_already_passed_fires_at_once() {
        let (t, irq) = timg(Chip::Esp32S3);
        w(&t, 0x70, 1);
        w(&t, CONFIG, EN | INCREASE | (2 << 13));
        t.advance_to(1000);
        w(&t, ALARMLO, 10);
        w(&t, CONFIG, EN | INCREASE | ALARM_EN | (2 << 13));
        t.advance_to(1000);
        assert!(irq.high());
    }

    #[test]
    fn the_watchdog_is_write_protected_and_fires_its_stages() {
        let (t, _) = timg(Chip::Esp32);
        let wdt = Probe::new();
        t.connect("wdt", probe_wire(&wdt)).unwrap();
        w(&t, 0x98, INT_WDT);
        w(&t, WDTWPROTECT, 0);
        w(&t, WDTCONFIG0, EN | (1 << 29));
        assert_eq!(t.peek(WDTCONFIG0) & EN, 0, "locked");
        w(&t, WDTWPROTECT, WDT_KEY);
        w(&t, WDTCONFIG1, 1 << 16);
        w(&t, WDTCONFIG2, 1000);
        w(&t, WDTCONFIG0, EN | (1 << 29));
        t.advance_to(999);
        assert!(!wdt.high());
        w(&t, WDTFEED, 1);
        t.advance_to(1500);
        assert!(!wdt.high(), "fed at 999");
        t.advance_to(1999);
        assert!(wdt.high(), "stage 0 interrupts");
    }

    #[test]
    fn calibration_counts_the_slow_clock_in_crystal_cycles() {
        let (t, _) = timg(Chip::Esp32);
        w(&t, RTCCALICFG, CALI_START | (1024 << 16));
        assert_ne!(t.peek(RTCCALICFG) & CALI_RDY, 0);
        assert_eq!(
            u64::from(t.peek(RTCCALICFG1) >> 7),
            1024 * 40_000_000 / 150_000
        );
        // The fast RC oscillator over 256, which ESP-IDF's crystal estimate
        // counts: 40 MHz / (8.5 MHz / 256).
        w(&t, RTCCALICFG, CALI_START | (100 << 16) | (1 << 13));
        assert_eq!(
            u64::from(t.peek(RTCCALICFG1) >> 7),
            100 * 40_000_000 * 256 / 8_500_000
        );
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (t, _) = timg(Chip::Esp32);
        w(&t, ALARMLO, 5000);
        w(&t, CONFIG, EN | INCREASE | ALARM_EN | (3 << 13));
        t.advance_to(300);
        let (restored, _) = timg(Chip::Esp32);
        snapshot_round_trip(&t, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.next_event_tick(), t.next_event_tick());
    }
}
