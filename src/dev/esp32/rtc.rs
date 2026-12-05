//! RTC_CNTL, the low-power management block: reset reasons, software
//! resets, the RTC watchdog, the RTC timer, the retention registers, and a
//! minimal answer to a sleep request.
//!
//! # What is modelled (ESP32 TRM v5.9 chapter 9, ESP32-S3 TRM v1.8 chapter
//! 10, and the RTC watchdog of ESP32 chapter 11 / S3 chapter 13)
//!
//! * `RTC_CNTL_RESET_STATE`: `RESET_CAUSE_PROCPU` (bits 5:0) and
//!   `RESET_CAUSE_APPCPU` (bits 11:6) from the board's
//!   [`ResetCause`](super::ResetCause) — power-on after a cold start, and
//!   whatever the watchdogs and the software resets below recorded.
//! * `RTC_CNTL_OPTIONS0`: `SW_SYS_RST` (bit 31) resets the whole machine
//!   (warm: RTC_CNTL and the retention registers survive, reason 3);
//!   `SW_PROCPU_RST` (bit 5) and `SW_APPCPU_RST` (bit 4) pulse `pro-reset`
//!   and `app-reset`, for the cores' `reset` inputs (reason 0x0c). All three
//!   read back zero.
//! * `RTC_CNTL_SW_CPU_STALL`: a core is stalled while its `SW_STALL_*_C1`
//!   field holds 0x21 and `OPTIONS0`'s `SW_STALL_*_C0` holds 2, driving
//!   `pro-stall`/`app-stall` for the cores' `hold` inputs.
//! * The RTC timer: a 48-bit count of the RTC slow clock, latched into
//!   `TIME0`/`TIME1` (S3: `TIME_LOW0`/`TIME_HIGH0`) by `TIME_UPDATE`, which
//!   also sets `TIME_VALID`.
//! * The RTC watchdog (RWDT): with `WDT_EN`, four stages of `WDTCONFIG1..4`
//!   slow-clock cycles each, in a loop, each doing its 3-bit action — an
//!   interrupt (`INT_RAW` bit 3), a CPU reset of the cores `WDT_PROCPU_RESET_EN`
//!   and `WDT_APPCPU_RESET_EN` name (reason 0x0d), a core reset (warm, reason
//!   9) or a system reset (warm here too, reason 0x10). `WDTFEED` bit 31
//!   returns it to stage 0, and everything but the key is write-protected
//!   unless `WDTWPROTECT` holds `0x50D83AA1`. Flash boot protection is not
//!   armed, for the reason `esp32.timg` gives.
//! * `STORE0`..`STORE7`, the retention registers ESP-IDF keeps its RTC
//!   clock calibration and boot hints in: stored, and kept across warm
//!   resets — only a cold start clears them.
//! * The interrupt quartet, and `irq` (the RTC_CORE source).
//! * **Sleep, minimally**: a sleep request (`STATE0.SLEEP_EN`) is answered at
//!   once with a wake-up — `SLEEP_EN` clears and `SLP_WAKEUP` (`INT_RAW` bit
//!   0) is raised. Light and deep sleep, their wake-up sources and the power
//!   domains are not modelled.
//! * Everything else — the analog, clock-source, regulator and pad
//!   registers — is stored with `soc/rtc_cntl_reg.h`'s reset values. The
//!   S3's super watchdog is stored and never fires.
//!
//! # Time
//!
//! Lazily advanced on the RTC slow clock (`clock =` the 150 kHz RC on the
//! ESP32, 136 kHz on the S3): the timer is ticks since the last cold start,
//! and the scheduler is told only of the watchdog's next stage.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, IntBits, Lazy, NEVER, OutPin, POWER_ON, ResetCause, Window, merge};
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
pub const CLASS_NAME: &str = "esp32.rtc-cntl";

const STATE_VERSION: u32 = 1;

/// The register window (RTC IO follows at `0x400`).
pub const WINDOW_LEN: u64 = 0x400;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

const OPTIONS0: u32 = 0x00;
const TIME_UPDATE: u32 = 0x0c;
const TIME_LO: u32 = 0x10;
const TIME_HI: u32 = 0x14;
const STATE0: u32 = 0x18;
const SW_SYS_RST: u32 = 1 << 31;
const SW_PROCPU_RST: u32 = 1 << 5;
const SW_APPCPU_RST: u32 = 1 << 4;
const TIME_UPDATE_BIT: u32 = 1 << 31;
const TIME_VALID: u32 = 1 << 30;
const SLEEP_EN: u32 = 1 << 31;
/// The RTC watchdog's write key.
pub const WDT_KEY: u32 = 0x50d8_3aa1;

const INT_SLP_WAKEUP: u32 = 1 << 0;
const INT_WDT: u32 = 1 << 3;

/// Where a chip's registers are.
#[derive(Debug, Clone, Copy)]
struct Layout {
    reset_state: u32,
    int_ena: u32,
    wdtconfig0: u32,
    sw_cpu_stall: u32,
    store: [u32; 8],
    resets: &'static [(u32, u32)],
}

const ESP32: Layout = Layout {
    reset_state: 0x34,
    int_ena: 0x3c,
    wdtconfig0: 0x8c,
    sw_cpu_stall: 0xac,
    store: [0x4c, 0x50, 0x54, 0x58, 0xb0, 0xb4, 0xb8, 0xbc],
    resets: &[
        (0x000, 0x1c49_2000),
        (0x018, 0x0030_0000),
        (0x01c, 0x2814_0403),
        (0x020, 0x0108_0000),
        (0x024, 0x1416_0a08),
        (0x028, 0x1020_0a08),
        (0x02c, 0x1214_8001),
        (0x030, 0x0080_0000),
        (0x034, 0x0000_3000),
        (0x038, 0x0000_6000),
        (0x070, 0x0000_2210),
        (0x074, 0x02a0_0000),
        (0x07c, 0xa900_2400),
        (0x080, 0x0001_2925),
        (0x084, 0x0015_5550),
        (0x088, 0xaaaa_5000),
        (0x08c, 0x0000_4c80),
        (0x090, 0x0001_f400),
        (0x094, 0x0001_3880),
        (0x098, 0x0000_0fff),
        (0x09c, 0x0000_0fff),
        (0x0a4, 0x50d8_3aa1),
        (0x0d4, 0x13ff_0000),
        (0x13c, 0x0160_4280),
    ],
};

const ESP32S3: Layout = Layout {
    reset_state: 0x38,
    int_ena: 0x40,
    wdtconfig0: 0x98,
    sw_cpu_stall: 0xbc,
    store: [0x50, 0x54, 0x58, 0x5c, 0xc0, 0xc4, 0xc8, 0xcc],
    resets: &[
        (0x000, 0x1c00_a000),
        (0x01c, 0x2814_0403),
        (0x020, 0x0108_0000),
        (0x024, 0x1416_0a08),
        (0x028, 0x1020_0a08),
        (0x02c, 0x0000_8000),
        (0x030, 0x1020_0a08),
        (0x034, 0x0044_0000),
        (0x038, 0x0000_3000),
        (0x03c, 0x0006_0000),
        (0x060, 0x0006_6c80),
        (0x074, 0x1158_321c),
        (0x078, 0x0040_0000),
        (0x07c, 0x0ab0_be0a),
        (0x080, 0x0001_0800),
        (0x084, 0xa000_0000),
        (0x088, 0x0000_0925),
        (0x090, 0x0054_5010),
        (0x094, 0xaa80_5080),
        (0x098, 0x0001_3214),
        (0x09c, 0x0003_0d40),
        (0x0a0, 0x0001_3880),
        (0x0a4, 0x0000_0fff),
        (0x0a8, 0x0000_0fff),
        (0x0b0, 0x50d8_3aa1),
        (0x0b4, 0x04b0_0000),
        (0x0b8, 0x8f1d_312a),
        (0x0e8, 0x43ff_0010),
        (0x0f8, 0x0ff0_0000),
        (0x100, 0x0010_0200),
        (0x104, 0x008a_0810),
        (0x108, 0x1000_0100),
        (0x10c, 0x0008_40cc),
        (0x110, 0xf000_0102),
        (0x114, 0x7800_0000),
        (0x118, 0x5000_0000),
        (0x11c, 0x96aa_8800),
        (0x124, 0x007f_ffff),
        (0x134, 0x0000_c800),
        (0x140, 0x2834_0000),
        (0x148, 0x0000_0007),
        (0x1fc, 0x0210_1271),
    ],
};

const fn layout(chip: Chip) -> Layout {
    match chip {
        Chip::Esp32 => ESP32,
        Chip::Esp32S3 => ESP32S3,
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u32>,
    ints: IntBits,
    /// The tick of the last cold start: the RTC timer counts from here.
    epoch: u64,
    stage: u8,
    stage_start: u64,
}

impl State {
    fn reset(chip: Chip, now: u64) -> State {
        let lay = layout(chip);
        let mut regs = alloc::vec![0u32; WORDS];
        for &(off, v) in lay.resets {
            regs[(off / 4) as usize] = v;
        }
        State {
            regs,
            ints: IntBits::default(),
            epoch: now,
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

    fn wdt_at(&self, lay: Layout) -> u64 {
        if self.reg(lay.wdtconfig0) & (1 << 31) == 0 {
            return NEVER;
        }
        let hold = u64::from(self.reg(lay.wdtconfig0 + 4 + 4 * u32::from(self.stage)));
        self.stage_start.saturating_add(hold.max(1))
    }

    fn action(&self, lay: Layout) -> u32 {
        (self.reg(lay.wdtconfig0) >> (28 - 3 * u32::from(self.stage))) & 7
    }

    fn unlocked(&self, lay: Layout) -> bool {
        self.reg(lay.wdtconfig0 + 0x18) == WDT_KEY
    }

    /// `(pro, app)` stalled.
    fn stalls(&self, lay: Layout) -> (bool, bool) {
        let c0 = self.reg(OPTIONS0);
        let c1 = self.reg(lay.sw_cpu_stall);
        let pro = (c1 >> 26) & 0x3f == 0x21 && (c0 >> 2) & 3 == 2;
        let app = (c1 >> 20) & 0x3f == 0x21 && c0 & 3 == 2;
        (pro, app)
    }
}

/// What a step made happen outside the block.
#[derive(Debug, Clone, Copy, Default)]
struct Effects {
    pro_reset: bool,
    app_reset: bool,
    machine: bool,
}

struct Shared {
    chip: Chip,
    state: Mutex<State>,
    lazy: Lazy,
    irq: OutPin,
    pro_reset: OutPin,
    app_reset: OutPin,
    pro_stall: OutPin,
    app_stall: OutPin,
    cause: Arc<ResetCause>,
    machine: Mutex<Option<Arc<MachineReset>>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn lay(&self) -> Layout {
        layout(self.chip)
    }

    fn publish(&self, s: &State) {
        self.lazy.publish(s.wdt_at(self.lay()));
    }

    fn drive(&self) {
        let (level, (pro, app)) = {
            let s = self.state.lock();
            (s.ints.level(), s.stalls(self.lay()))
        };
        self.irq.drive(level);
        self.pro_stall.drive(pro);
        self.app_stall.drive(app);
    }

    fn act(&self, e: Effects) {
        if e.pro_reset {
            self.pro_reset.drive(true);
            self.pro_reset.drive(false);
        }
        if e.app_reset {
            self.app_reset.drive(true);
            self.app_reset.drive(false);
        }
        if e.machine {
            let machine = self.machine.lock().clone();
            if let Some(m) = machine {
                m.request();
            }
        }
    }

    fn advance_to(&self, target: u64) {
        loop {
            let effects = {
                let mut s = self.state.lock();
                let lay = self.lay();
                let now = self.lazy.now();
                let at = s.wdt_at(lay);
                if at == NEVER || at > target {
                    if target > now {
                        self.lazy.set_now(target);
                    }
                    self.publish(&s);
                    break;
                }
                let at = at.max(now);
                self.lazy.set_now(at);
                let action = s.action(lay);
                s.stage = (s.stage + 1) % 4;
                s.stage_start = at;
                let mut e = Effects::default();
                let cfg = s.reg(lay.wdtconfig0);
                match action {
                    1 => s.ints.raw |= INT_WDT,
                    2 => {
                        e.pro_reset = cfg & (1 << 9) != 0;
                        e.app_reset = cfg & (1 << 8) != 0;
                        if e.pro_reset {
                            self.cause.set(0, 0x0d);
                        }
                        if e.app_reset {
                            self.cause.set(1, 0x0d);
                        }
                    }
                    3 => {
                        self.cause.set_all(0x09);
                        e.machine = true;
                    }
                    4 => {
                        self.cause.set_all(0x10);
                        e.machine = true;
                    }
                    _ => {}
                }
                self.publish(&s);
                e
            };
            self.act(effects);
            self.drive();
        }
        self.drive();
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
        let lay = sh.lay();
        sh.lazy.sync(debug);
        let s = sh.state.lock();
        match offset {
            o if o == lay.reset_state => {
                (s.reg(o) & !0xfff) | (sh.cause.get(0) & 0x3f) | ((sh.cause.get(1) & 0x3f) << 6)
            }
            o if o == lay.int_ena => s.ints.ena,
            o if o == lay.int_ena + 4 => s.ints.raw,
            o if o == lay.int_ena + 8 => s.ints.st(),
            o if o == lay.int_ena + 12 => 0,
            OPTIONS0 => s.reg(OPTIONS0) & !(SW_SYS_RST | SW_PROCPU_RST | SW_APPCPU_RST),
            TIME_UPDATE => s.reg(TIME_UPDATE) & !TIME_UPDATE_BIT,
            o if o == lay.wdtconfig0 + 0x14 => 0,
            o => s.reg(o),
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let sh = &self.0;
        let lay = sh.lay();
        sh.lazy.sync(false);
        let effects = {
            let mut s = sh.state.lock();
            let now = sh.lazy.now();
            let mut e = Effects::default();
            let v = value & mask;
            match offset {
                o if o == lay.reset_state => {
                    let keep = merge(s.reg(o), value, mask) & !0xfff;
                    s.set(o, keep);
                }
                o if o == lay.int_ena => s.ints.ena = merge(s.ints.ena, value, mask),
                o if o == lay.int_ena + 12 => s.ints.raw &= !v,
                o if o == lay.int_ena + 4 || o == lay.int_ena + 8 => {}
                OPTIONS0 => {
                    let stored = merge(s.reg(OPTIONS0), value, mask)
                        & !(SW_SYS_RST | SW_PROCPU_RST | SW_APPCPU_RST);
                    s.set(OPTIONS0, stored);
                    if v & SW_SYS_RST != 0 {
                        sh.cause.set_all(0x03);
                        e.machine = true;
                    }
                    if v & SW_PROCPU_RST != 0 {
                        sh.cause.set(0, 0x0c);
                        e.pro_reset = true;
                    }
                    if v & SW_APPCPU_RST != 0 {
                        sh.cause.set(1, 0x0c);
                        e.app_reset = true;
                    }
                }
                TIME_UPDATE => {
                    let stored = merge(s.reg(TIME_UPDATE), value, mask) & !TIME_UPDATE_BIT;
                    s.set(TIME_UPDATE, stored);
                    if v & TIME_UPDATE_BIT != 0 {
                        let t = now.saturating_sub(s.epoch) & ((1 << 48) - 1);
                        s.set(TIME_LO, t as u32);
                        s.set(TIME_HI, (t >> 32) as u32);
                        let valid = s.reg(TIME_UPDATE) | TIME_VALID;
                        s.set(TIME_UPDATE, valid);
                    }
                }
                TIME_LO | TIME_HI => {}
                STATE0 => {
                    let stored = merge(s.reg(STATE0), value, mask);
                    if stored & SLEEP_EN != 0 {
                        s.set(STATE0, stored & !SLEEP_EN);
                        s.ints.raw |= INT_SLP_WAKEUP;
                    } else {
                        s.set(STATE0, stored);
                    }
                }
                o if o == lay.wdtconfig0 + 0x18 => {
                    let key = merge(s.reg(o), value, mask);
                    s.set(o, key);
                }
                o if (lay.wdtconfig0..lay.wdtconfig0 + 0x18).contains(&o) => {
                    if s.unlocked(lay) {
                        if o == lay.wdtconfig0 + 0x14 {
                            if v & (1 << 31) != 0 {
                                s.stage = 0;
                                s.stage_start = now;
                            }
                        } else {
                            let was = s.reg(lay.wdtconfig0) & (1 << 31);
                            let stored = merge(s.reg(o), value, mask);
                            s.set(o, stored);
                            if o == lay.wdtconfig0 && was == 0 && stored & (1 << 31) != 0 {
                                s.stage = 0;
                                s.stage_start = now;
                            }
                        }
                    }
                }
                o => {
                    let stored = merge(s.reg(o), value, mask);
                    s.set(o, stored);
                }
            }
            sh.publish(&s);
            e
        };
        sh.act(effects);
        sh.drive();
    }
}

/// RTC_CNTL.
pub struct RtcCntl {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for RtcCntl {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RtcCntl")
            .field("shared", &self.shared)
            .finish_non_exhaustive()
    }
}

impl RtcCntl {
    fn build(chip: Chip, cause: Arc<ResetCause>) -> RtcCntl {
        let shared = Arc::new(Shared {
            chip,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip, 0)),
            lazy: Lazy::default(),
            irq: OutPin::default(),
            pro_reset: OutPin::default(),
            app_reset: OutPin::default(),
            pro_stall: OutPin::default(),
            app_stall: OutPin::default(),
            cause,
            machine: Mutex::new(None),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::new(Regs(Arc::clone(&shared))))) as Arc<dyn MemOps>,
        ));
        RtcCntl { shared, region }
    }

    /// Build one from properties: `chip`.
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<RtcCntl> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        r.finish()?;
        Ok(RtcCntl::build(chip, ResetCause::attach(props)?))
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        Regs(Arc::clone(&self.shared)).read(offset & !3, true)
    }
}

/// The `esp32.rtc-cntl` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 RTC_CNTL: reset reasons, software resets and stalls, the RTC watchdog and timer, retention registers",
    properties: &[PropertySpec {
        name: "chip",
        kind: ValueKind::Str,
        required: false,
        summary: "the register layout: `esp32` (default) or `esp32s3`",
    }],
    construct: |props| Ok(Box::new(RtcCntl::new(props)?)),
};

impl Device for RtcCntl {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.shared.machine.lock() = Some(ctx.machine_reset()?);
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let now = self.shared.lazy.now();
            let lay = self.shared.lay();
            let mut s = self.shared.state.lock();
            if kind.is_power_on() {
                *s = State::reset(self.shared.chip, now);
                self.shared.cause.set_all(POWER_ON);
            } else {
                // A warm reset reaches the digital core, not the RTC
                // domain: the timer keeps counting and the retention
                // registers keep their contents; the watchdog's own stage
                // restarts.
                let keep = s.clone();
                *s = State::reset(self.shared.chip, keep.epoch);
                for off in lay.store {
                    s.set(off, keep.reg(off));
                }
                s.stage_start = now;
            }
            self.shared.publish(&s);
        }
        self.shared.drive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let sh = &self.shared;
        match port {
            "irq" => sh.irq.connect(source),
            "pro-reset" => sh.pro_reset.connect(source),
            "app-reset" => sh.app_reset.connect(source),
            "pro-stall" => sh.pro_stall.connect(source),
            "app-stall" => sh.app_stall.connect(source),
            _ => {
                return Err(super::no_port(
                    CLASS_NAME,
                    port,
                    "`irq`, `pro-reset`, `app-reset`, `pro-stall` and `app-stall`",
                ));
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        let sh = &self.shared;
        for p in [
            &sh.irq,
            &sh.pro_reset,
            &sh.app_reset,
            &sh.pro_stall,
            &sh.app_stall,
        ] {
            p.forget();
        }
        sh.pro_reset.drive(false);
        sh.app_reset.drive(false);
        sh.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        for v in &s.regs {
            w.write_u32(*v)?;
        }
        w.write_u32(s.ints.raw)?;
        w.write_u32(s.ints.ena)?;
        w.write_u64(s.epoch)?;
        w.write_u8(s.stage)?;
        w.write_u64(s.stage_start)?;
        w.write_u32(self.shared.cause.get(0))?;
        w.write_u32(self.shared.cause.get(1))?;
        w.write_u64(self.shared.lazy.now())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(self.shared.chip, 0);
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        s.ints.raw = r.read_u32()?;
        s.ints.ena = r.read_u32()?;
        s.epoch = r.read_u64()?;
        s.stage = r.read_u8()?;
        if s.stage > 3 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: watchdog stage {}",
                s.stage
            )));
        }
        s.stage_start = r.read_u64()?;
        let (c0, c1) = (r.read_u32()?, r.read_u32()?);
        let now = r.read_u64()?;
        self.shared.cause.set(0, c0);
        self.shared.cause.set(1, c1);
        {
            let mut slot = self.shared.state.lock();
            *slot = s;
            self.shared.lazy.set_now(now);
            self.shared.publish(&slot);
        }
        self.shared.irq.forget();
        self.shared.pro_stall.forget();
        self.shared.app_stall.forget();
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

impl Instance for RtcCntl {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(RtcCntl::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
        .port("pro-reset", PortDir::Out)
        .port("app-reset", PortDir::Out)
        .port("pro-stall", PortDir::Out)
        .port("app-stall", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    fn rtc(chip: Chip) -> RtcCntl {
        let r = RtcCntl::build(chip, Arc::new(ResetCause::default()));
        r.announce("");
        r
    }

    fn w(r: &RtcCntl, off: u32, v: u32) {
        Regs(Arc::clone(&r.shared)).write(off, v, !0);
    }

    #[test]
    fn reset_reasons_come_from_the_shared_record() {
        let r = rtc(Chip::Esp32);
        assert_eq!(r.peek(0x34) & 0xfff, 0x41, "power-on on both cores");
        r.shared.cause.set(1, 0x0c);
        assert_eq!((r.peek(0x34) >> 6) & 0x3f, 0x0c);
        assert_eq!(
            r.peek(0x34) & 0x3000,
            0x3000,
            "the vector selects reset to 1"
        );
    }

    #[test]
    fn a_software_cpu_reset_pulses_the_core_and_records_why() {
        let r = rtc(Chip::Esp32S3);
        let app = Probe::new();
        r.connect("app-reset", probe_wire(&app)).unwrap();
        w(&r, OPTIONS0, SW_APPCPU_RST);
        assert_eq!(app.rises(), 1);
        assert!(!app.high());
        assert_eq!(r.shared.cause.get(1), 0x0c);
        assert_eq!(r.peek(OPTIONS0) & SW_APPCPU_RST, 0);
    }

    #[test]
    fn the_timer_latches_the_slow_clock() {
        let r = rtc(Chip::Esp32);
        r.advance_to(150_000);
        w(&r, TIME_UPDATE, TIME_UPDATE_BIT);
        assert_eq!(r.peek(TIME_LO), 150_000);
        assert_ne!(r.peek(TIME_UPDATE) & TIME_VALID, 0);
    }

    #[test]
    fn the_watchdog_interrupts_and_a_stall_holds_a_core() {
        let r = rtc(Chip::Esp32);
        let irq = Probe::new();
        let stall = Probe::new();
        r.connect("irq", probe_wire(&irq)).unwrap();
        r.connect("app-stall", probe_wire(&stall)).unwrap();
        w(&r, 0x3c, INT_WDT);
        w(&r, 0x90, 300);
        w(&r, 0x8c, (1 << 31) | (1 << 28));
        r.advance_to(299);
        assert!(!irq.high());
        r.advance_to(300);
        assert!(irq.high());
        w(&r, 0xac, 0x21 << 20);
        w(&r, OPTIONS0, 2);
        assert!(stall.high());
        w(&r, OPTIONS0, 0);
        assert!(!stall.high());
        // Locked, the watchdog takes no writes.
        w(&r, 0xa4, 0);
        w(&r, 0x8c, 0);
        assert_ne!(r.peek(0x8c) & (1 << 31), 0);
    }

    #[test]
    fn a_warm_reset_keeps_the_retention_registers_and_a_cold_one_clears_them() {
        let r = rtc(Chip::Esp32);
        w(&r, 0x4c, 0xdead_beef);
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek(0x4c), 0xdead_beef);
        r.reset(ResetKind::Cold);
        assert_eq!(r.peek(0x4c), 0);
    }

    #[test]
    fn a_sleep_request_wakes_at_once() {
        let r = rtc(Chip::Esp32S3);
        w(&r, STATE0, SLEEP_EN);
        assert_eq!(r.peek(STATE0) & SLEEP_EN, 0);
        assert_eq!(r.peek(0x44) & INT_SLP_WAKEUP, INT_SLP_WAKEUP);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let r = rtc(Chip::Esp32);
        w(&r, 0xb4, 7);
        w(&r, 0x8c, 1 << 31);
        r.advance_to(1000);
        let restored = rtc(Chip::Esp32);
        snapshot_round_trip(&r, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.peek(0xb4), 7);
    }
}
