//! The ESP32's and ESP32-S3's LED PWM controller (`esp32.ledc`), as a
//! register model.
//!
//! The ESP32's is at `0x3ff59000`, the S3's at `0x60019000`, both 4 KiB;
//! `chip` names the part. The layouts differ:
//!
//! | | ESP32 (TRM v5.9 §28.3) | ESP32-S3 (TRM v1.8 §35.4) |
//! | --- | --- | --- |
//! | channels | 8 high-speed at `0x000 + 0x14·n`, 8 low-speed at `0x0a0 + 0x14·n` | 8 low-speed at `0x000 + 0x14·n` |
//! | timers (`CONF`, `VALUE`) | 4 high-speed at `0x140 + 8·x`, 4 low-speed at `0x160 + 8·x` | 4 at `0x0a0 + 8·x` |
//! | `INT_RAW`/`ST`/`ENA`/`CLR` | `0x180`-`0x18c` | `0x0c0`-`0x0cc` |
//! | `CONF`, `DATE` | `0x190`, `0x1fc` | `0x0d0`, `0x0fc` |
//! | duty-change-end interrupt of channel *n* | bit 8 + *n* (the low-speed channels are *n* = 8..15) | bit 4 + *n* |
//!
//! A channel's five words are `CONF0`, `HPOINT`, `DUTY`, `CONF1` and the
//! read-only `DUTY_R`. Channels are numbered here as the `out` ports are:
//! on the ESP32, 0..7 are the high-speed channels and 8..15 the low-speed
//! ones; on the S3, 0..7.
//!
//! # What is modelled
//!
//! No timer counts and no waveform is generated. What a duty write does is
//! modelled — when it takes effect, what `DUTY_R` then reads, and the
//! duty-change-end interrupt — and each channel drives an `out<n>` level:
//! **high while the channel's output is enabled and its current duty is not
//! zero**, and the channel's idle level (`IDLE_LV`, `CONF0` bit 3) while the
//! output is disabled (`SIG_OUT_EN`, bit 2). That is what a backlight's
//! enable needs; a brightness reads [`Ledc::duty`].
//!
//! A duty update takes effect:
//!
//! * on an ESP32 high-speed channel, when `DUTY_START` (`CONF1` bit 31) is
//!   written set, which hardware clears again (§28.4, Register 28.4);
//! * on an ESP32 low-speed channel, when `DUTY_START` and `PARA_UP` (`CONF0`
//!   bit 4, which "updates `LEDC_LSCHn_HPOINT` and `LEDC_LSCHn_DUTY`") are
//!   both set; `DUTY_START` clears, `PARA_UP` is R/W and stays;
//! * on the S3, when `PARA_UP` (write-only, reads zero) is written, which
//!   also latches `SIG_OUT_EN` (§35.3.3, Register 35.1). `DUTY_START` there
//!   enables fading and is not cleared (Register 35.2).
//!
//! A fade (`DUTY_NUM` steps of `DUTY_SCALE`, up if `DUTY_INC`) completes at
//! once: `DUTY_R` reads the duty's integer part (bits 24:4 on the ESP32,
//! 18:4 on the S3) moved by `DUTY_NUM · DUTY_SCALE`, saturating at zero and
//! at the field's top, and the duty-change-end interrupt is raised. On the
//! ESP32 every duty update is such a "fade" (an update with no steps is a
//! fade of length zero); on the S3 the interrupt is raised only when
//! `DUTY_START` asks for one, because there only a fade ends.
//!
//! The S3's timer `PARA_UP` (bit 25) and the channels' `OVF_CNT_RESET`
//! (`CONF0` bit 16) are write-only and read zero. Timer `VALUE` registers
//! read zero. The timer-overflow and overflow-count interrupts never set;
//! their enables and the rest of the configuration are stored.
//!
//! # Sources
//!
//! Espressif, *ESP32 Technical Reference Manual* v5.9, chapter 28 (LED PWM
//! Controller): §28.2.2-§28.2.4 and the register descriptions and reset
//! values of §28.4; *ESP32-S3 Technical Reference Manual* v1.8, chapter 35:
//! §35.3.2-§35.3.5 and §35.5. Offsets, bit positions and S3 reset values
//! from ESP-IDF v5.2 `soc/ledc_reg.h` for both parts (Copyright 2017-2020
//! Espressif Systems (Shanghai) PTE LTD, Apache-2.0), read as data. No
//! driver, ROM or emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, IntBits, OutPin, Window, merge, port_index};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.ledc";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

/// The most channels a part has (the ESP32's sixteen).
pub const MAX_CHANNELS: usize = 16;

/// The stored registers: `0x000`-`0x1fc`.
const WORDS: usize = 0x200 / 4;

/// A channel's `CONF0`, from its first word.
pub const CONF0: u32 = 0x00;
/// A channel's `HPOINT`.
pub const HPOINT: u32 = 0x04;
/// A channel's `DUTY`.
pub const DUTY: u32 = 0x08;
/// A channel's `CONF1`.
pub const CONF1: u32 = 0x0c;
/// A channel's read-only `DUTY_R`.
pub const DUTY_R: u32 = 0x10;

const SIG_OUT_EN: u32 = 1 << 2;
const IDLE_LV: u32 = 1 << 3;
const PARA_UP: u32 = 1 << 4;
const S3_OVF_CNT_RESET: u32 = 1 << 16;
const S3_OVF_CNT_RESET_ST: u32 = 1 << 17;
const S3_TIMER_PARA_UP: u32 = 1 << 25;

const DUTY_START: u32 = 1 << 31;
const DUTY_INC: u32 = 1 << 30;

/// Where a part keeps things.
#[derive(Debug, Clone, Copy)]
struct Layout {
    channels: usize,
    /// The first timer's `CONF`; timers are eight bytes apart, all of them
    /// contiguous (the ESP32's low-speed four follow its high-speed four).
    timers: u32,
    timer_count: u32,
    int_raw: u32,
    date: u32,
    int_mask: u32,
    /// Bit of channel 0's duty-change-end interrupt.
    end_bit: u32,
    /// `DUTY`'s width, and the top of its integer part.
    duty_mask: u32,
    duty_max: u32,
}

impl Layout {
    const fn of(chip: Chip) -> Layout {
        match chip {
            Chip::Esp32 => Layout {
                channels: 16,
                timers: 0x140,
                timer_count: 8,
                int_raw: 0x180,
                date: 0x1fc,
                int_mask: 0x00ff_ffff,
                end_bit: 8,
                duty_mask: 0x01ff_ffff,
                duty_max: 0x001f_ffff,
            },
            Chip::Esp32S3 => Layout {
                channels: 8,
                timers: 0x0a0,
                timer_count: 4,
                int_raw: 0x0c0,
                date: 0x0fc,
                int_mask: 0x000f_ffff,
                end_bit: 4,
                duty_mask: 0x0007_ffff,
                duty_max: 0x7fff,
            },
        }
    }

    /// Channel `n`'s first word.
    const fn channel(chip: Chip, n: usize) -> u32 {
        match chip {
            Chip::Esp32 if n >= 8 => 0x0a0 + 0x14 * (n as u32 - 8),
            _ => 0x14 * n as u32,
        }
    }

    /// The channel and register a channel-block offset is, if it is one.
    fn which_channel(chip: Chip, offset: u32) -> Option<(usize, u32)> {
        let (base, first) = match (chip, offset) {
            (Chip::Esp32, 0x000..0x0a0) => (0x000, 0),
            (Chip::Esp32, 0x0a0..0x140) => (0x0a0, 8),
            (Chip::Esp32S3, 0x000..0x0a0) => (0x000, 0),
            _ => return None,
        };
        let rel = offset - base;
        Some((first + (rel / 0x14) as usize, rel % 0x14))
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    words: Vec<u32>,
    int: IntBits,
    /// Each channel's output enable as in force (latched by the S3's
    /// `PARA_UP`; the live bit on the ESP32).
    out_en: [bool; MAX_CHANNELS],
}

impl State {
    fn reset(chip: Chip) -> State {
        let l = Layout::of(chip);
        let mut words = alloc::vec![0u32; WORDS];
        for n in 0..l.channels {
            // DUTY_INC resets to 1.
            words[((Layout::channel(chip, n) + CONF1) / 4) as usize] = DUTY_INC;
        }
        let timer_rst = match chip {
            Chip::Esp32 => 1 << 24,
            Chip::Esp32S3 => 1 << 23,
        };
        for x in 0..l.timer_count {
            words[((l.timers + 8 * x) / 4) as usize] = timer_rst;
        }
        if chip == Chip::Esp32S3 {
            words[(l.date / 4) as usize] = 0x1904_0200;
        }
        State {
            words,
            int: IntBits::default(),
            out_en: [false; MAX_CHANNELS],
        }
    }

    fn word(&self, off: u32) -> u32 {
        self.words[(off / 4) as usize]
    }

    fn word_mut(&mut self, off: u32) -> &mut u32 {
        &mut self.words[(off / 4) as usize]
    }

    /// Put channel `n`'s duty into effect, fading if asked; raise its
    /// duty-change-end interrupt when `end`.
    fn apply(&mut self, chip: Chip, n: usize, fade: bool, end: bool) {
        let l = Layout::of(chip);
        let base = Layout::channel(chip, n);
        let duty = self.word(base + DUTY) & l.duty_mask;
        let conf1 = self.word(base + CONF1);
        let now = if fade {
            let int = duty >> 4;
            let delta = ((conf1 >> 20) & 0x3ff) * (conf1 & 0x3ff);
            let int = if conf1 & DUTY_INC != 0 {
                int.saturating_add(delta).min(l.duty_max)
            } else {
                int.saturating_sub(delta)
            };
            int << 4 | (duty & 0xf)
        } else {
            duty
        };
        *self.word_mut(base + DUTY_R) = now;
        if end {
            self.int.raw |= 1 << (l.end_bit + n as u32);
        }
    }

    /// Channel `n`'s output level.
    fn level(&self, chip: Chip, n: usize) -> bool {
        let base = Layout::channel(chip, n);
        if self.out_en[n] {
            self.word(base + DUTY_R) != 0
        } else {
            self.word(base + CONF0) & IDLE_LV != 0
        }
    }

    /// The ESP32's rule for when a duty write takes effect.
    fn esp32_update(&mut self, n: usize) {
        let base = Layout::channel(Chip::Esp32, n);
        let start = self.word(base + CONF1) & DUTY_START != 0;
        let low_speed_ready = n < 8 || self.word(base + CONF0) & PARA_UP != 0;
        if start && low_speed_ready {
            self.apply(Chip::Esp32, n, true, true);
            *self.word_mut(base + CONF1) &= !DUTY_START;
        }
    }
}

struct Regs {
    chip: Chip,
    state: Mutex<State>,
    irq: OutPin,
    outs: [OutPin; MAX_CHANNELS],
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Regs {
    fn refresh(&self) {
        let chip = self.chip;
        let channels = Layout::of(chip).channels;
        let (irq, levels) = {
            let s = self.state.lock();
            let levels: [bool; MAX_CHANNELS] =
                core::array::from_fn(|n| n < channels && s.level(chip, n));
            (s.int.level(), levels)
        };
        self.irq.drive(irq);
        for (pin, high) in self.outs.iter().zip(levels).take(channels) {
            pin.drive(high);
        }
    }

    fn forget(&self) {
        self.irq.forget();
        for p in &self.outs {
            p.forget();
        }
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let l = Layout::of(self.chip);
        let s = self.state.lock();
        if offset >= 0x200 {
            return 0;
        }
        if offset >= l.timers && offset < l.timers + 8 * l.timer_count && offset & 4 != 0 {
            // The counters are not modelled.
            return 0;
        }
        match offset.wrapping_sub(l.int_raw) {
            0x0 => s.int.raw,
            0x4 => s.int.st(),
            0x8 => s.int.ena,
            0xc => 0,
            _ => s.word(offset),
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let chip = self.chip;
        let l = Layout::of(chip);
        if offset >= 0x200 {
            return;
        }
        {
            let mut s = self.state.lock();
            let written = value & mask;
            match offset.wrapping_sub(l.int_raw) {
                0x0 | 0x4 => return,
                0x8 => s.int.ena = merge(s.int.ena, value, mask) & l.int_mask,
                0xc => s.int.raw &= !written,
                _ => {
                    if let Some((n, reg)) = Layout::which_channel(chip, offset) {
                        if reg == DUTY_R {
                            return;
                        }
                        let slot = s.word_mut(offset);
                        let mut v = merge(*slot, value, mask);
                        if chip == Chip::Esp32S3 && reg == CONF0 {
                            v &= !(PARA_UP | S3_OVF_CNT_RESET | S3_OVF_CNT_RESET_ST);
                        }
                        *slot = v;
                        match chip {
                            Chip::Esp32 => {
                                if reg == CONF0 {
                                    s.out_en[n] = v & SIG_OUT_EN != 0;
                                }
                                if reg == CONF0 || reg == CONF1 {
                                    s.esp32_update(n);
                                }
                            }
                            Chip::Esp32S3 => {
                                if reg == CONF0 && written & PARA_UP != 0 {
                                    s.out_en[n] = v & SIG_OUT_EN != 0;
                                    let fade = s.word(offset - CONF0 + CONF1) & DUTY_START != 0;
                                    s.apply(chip, n, fade, fade);
                                }
                            }
                        }
                    } else if offset >= l.timers && offset < l.timers + 8 * l.timer_count {
                        if offset & 4 != 0 {
                            return;
                        }
                        let slot = s.word_mut(offset);
                        let mut v = merge(*slot, value, mask);
                        if chip == Chip::Esp32S3 {
                            v &= !S3_TIMER_PARA_UP;
                        }
                        *slot = v;
                    } else {
                        let slot = s.word_mut(offset);
                        *slot = merge(*slot, value, mask);
                    }
                }
            }
        }
        self.refresh();
    }
}

/// The LED PWM controller.
pub struct Ledc {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Ledc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Ledc")
            .field("regs", &self.regs)
            .finish_non_exhaustive()
    }
}

impl Ledc {
    /// Build one from properties: `chip`.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a malformed or unknown property.
    pub fn new(props: &Props) -> Result<Ledc> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        r.finish()?;
        Ok(Ledc::with_chip(chip))
    }

    /// The controller of `chip`, out of reset.
    #[must_use]
    pub fn with_chip(chip: Chip) -> Ledc {
        let regs = Arc::new(Regs {
            chip,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip)),
            irq: OutPin::default(),
            outs: Default::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Ledc { regs, region }
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }

    /// Channel `n`'s duty in effect (`DUTY_R`, with its four fraction bits),
    /// or `None` past the part's channels.
    #[must_use]
    pub fn duty(&self, n: usize) -> Option<u32> {
        let chip = self.regs.chip;
        (n < Layout::of(chip).channels).then(|| {
            self.regs
                .state
                .lock()
                .word(Layout::channel(chip, n) + DUTY_R)
        })
    }

    /// Channel `n`'s `out` level, or `None` past the part's channels.
    #[must_use]
    pub fn output(&self, n: usize) -> Option<bool> {
        let chip = self.regs.chip;
        (n < Layout::of(chip).channels).then(|| self.regs.state.lock().level(chip, n))
    }
}

/// The `esp32.ledc` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 LED PWM controller: timers, channels, duty updates and fades, per-channel output levels",
    properties: &[PropertySpec {
        name: "chip",
        kind: ValueKind::Str,
        required: false,
        summary: "\"esp32\" (default, 8 high- and 8 low-speed channels) or \"esp32s3\" (8 channels)",
    }],
    construct: |props| Ok(Box::new(Ledc::new(props)?)),
};

impl Device for Ledc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::reset(self.regs.chip);
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let channels = Layout::of(self.regs.chip).channels;
        if port == IRQ_PIN {
            self.regs.irq.connect(source);
        } else if let Some(n) = port_index(port, "out", channels) {
            self.regs.outs[n].connect(source);
        } else {
            let have = alloc::format!("`irq` and `out0`..`out{}`", channels - 1);
            return Err(super::no_port(CLASS_NAME, port, &have));
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.forget();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        w.write_seq_len(s.words.len() as u64)?;
        for v in &s.words {
            w.write_u32(*v)?;
        }
        w.write_u32(s.int.raw)?;
        w.write_u32(s.int.ena)?;
        for b in s.out_en {
            w.write_bool(b)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let l = Layout::of(self.regs.chip);
        let n = r.read_seq_len(4)?;
        if n != WORDS as u64 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: {n} registers, expected {WORDS}"
            )));
        }
        let mut s = State::reset(self.regs.chip);
        for v in s.words.iter_mut() {
            *v = r.read_u32()?;
        }
        s.int.raw = r.read_u32()? & l.int_mask;
        s.int.ena = r.read_u32()? & l.int_mask;
        for b in s.out_en.iter_mut() {
            *b = r.read_bool()?;
        }
        *self.regs.state.lock() = s;
        self.regs.forget();
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Ledc {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ledc::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port_bank("out", PortDir::Out, MAX_CHANNELS as u32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    fn w(d: &Ledc, off: u32, v: u32) {
        d.regs.write(off, v, !0);
    }

    fn r(d: &Ledc, off: u32) -> u32 {
        d.regs.read(off, false)
    }

    #[test]
    fn reset_values_follow_the_documents() {
        let e = Ledc::with_chip(Chip::Esp32);
        assert_eq!(e.peek(0x0c), DUTY_INC, "HSCH0_CONF1");
        assert_eq!(e.peek(0xac), DUTY_INC, "LSCH0_CONF1");
        assert_eq!(e.peek(0x140), 1 << 24, "HSTIMER0_CONF: RST");
        assert_eq!(e.peek(0x178), 1 << 24, "LSTIMER3_CONF: RST");
        let s = Ledc::with_chip(Chip::Esp32S3);
        assert_eq!(s.peek(0x0c), DUTY_INC);
        assert_eq!(s.peek(0xa0), 1 << 23, "TIMER0_CONF: RST");
        assert_eq!(s.peek(0xfc), 0x1904_0200, "DATE");
        assert_eq!(s.duty(8), None);
    }

    #[test]
    fn an_s3_channel_takes_its_duty_on_para_up() {
        let d = Ledc::with_chip(Chip::Esp32S3);
        let out = Probe::new();
        let irq = Probe::new();
        d.connect("out2", probe_wire(&out)).unwrap();
        d.connect(IRQ_PIN, probe_wire(&irq)).unwrap();
        d.announce("");
        let base = 0x14 * 2;
        w(&d, base + DUTY, 100 << 4);
        w(&d, base + CONF0, SIG_OUT_EN);
        assert_eq!(r(&d, base + DUTY_R), 0, "not until PARA_UP");
        assert!(!out.high());
        w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
        assert_eq!(r(&d, base + DUTY_R), 100 << 4);
        assert_eq!(r(&d, base + CONF0), SIG_OUT_EN, "PARA_UP reads 0");
        assert!(out.high());
        assert_eq!(r(&d, 0xc0), 0, "no fade, no end interrupt");

        // A fade: ten steps of two, upward.
        w(&d, 0xc8, 1 << (4 + 2));
        w(
            &d,
            base + CONF1,
            DUTY_START | DUTY_INC | 10 << 20 | 1 << 10 | 2,
        );
        w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
        assert_eq!(d.duty(2), Some(120 << 4));
        assert_eq!(r(&d, 0xc0), 1 << 6);
        assert_eq!(r(&d, 0xc4), 1 << 6);
        assert!(irq.high());
        assert_ne!(r(&d, base + CONF1) & DUTY_START, 0, "R/W on the S3");
        w(&d, 0xcc, 1 << 6);
        assert!(!irq.high());
        assert_eq!(irq.rises(), 1);

        // Duty zero: low. Output disabled with IDLE_LV: high.
        w(&d, base + DUTY, 0);
        w(&d, base + CONF1, DUTY_INC);
        w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
        assert!(!out.high());
        w(&d, base + CONF0, IDLE_LV | PARA_UP);
        assert!(out.high());
        assert_eq!(d.output(2), Some(true));
    }

    #[test]
    fn esp32_duty_start_and_low_speed_para_up() {
        let d = Ledc::with_chip(Chip::Esp32);
        let hs1 = Layout::channel(Chip::Esp32, 1);
        w(&d, 0x188, !0);
        assert_eq!(r(&d, 0x188), 0x00ff_ffff, "ENA keeps the 24 sources");
        w(&d, hs1 + DUTY, 0x55 << 4 | 3);
        w(&d, hs1 + CONF0, SIG_OUT_EN);
        assert_eq!(d.output(1), Some(false));
        // A downward fade of 3 x 5 from 0x55.
        w(&d, hs1 + CONF1, DUTY_START | 3 << 20 | 1 << 10 | 5);
        assert_eq!(d.duty(1), Some((0x55 - 15) << 4 | 3));
        assert_eq!(r(&d, hs1 + CONF1) & DUTY_START, 0, "cleared by hardware");
        assert_eq!(r(&d, 0x180), 1 << 9);
        assert_eq!(d.output(1), Some(true));

        // Low-speed channel 0 (out8) waits for PARA_UP too.
        let ls0 = Layout::channel(Chip::Esp32, 8);
        assert_eq!(ls0, 0xa0);
        w(&d, ls0 + DUTY, 7 << 4);
        w(&d, ls0 + CONF1, DUTY_START | DUTY_INC | 1 << 20 | 1 << 10);
        assert_eq!(d.duty(8), Some(0));
        w(&d, ls0 + CONF0, SIG_OUT_EN | PARA_UP);
        assert_eq!(d.duty(8), Some(7 << 4));
        assert_eq!(r(&d, 0x180) & 1 << 16, 1 << 16);
        assert_eq!(r(&d, ls0 + CONF0) & PARA_UP, PARA_UP, "R/W on the ESP32");
        // DUTY_R, VALUE and INT_RAW ignore writes.
        w(&d, ls0 + DUTY_R, 0);
        w(&d, 0x164, 5);
        w(&d, 0x180, 0);
        assert_eq!(d.duty(8), Some(7 << 4));
        assert_eq!(r(&d, 0x164), 0);
        assert_ne!(r(&d, 0x180), 0);
        w(&d, 0x18c, !0);
        assert_eq!(r(&d, 0x180), 0);
    }

    #[test]
    fn ports_follow_the_part() {
        let s = Ledc::with_chip(Chip::Esp32S3);
        assert!(s.connect("out7", probe_wire(&Probe::new())).is_ok());
        assert!(s.connect("out8", probe_wire(&Probe::new())).is_err());
        let e = Ledc::with_chip(Chip::Esp32);
        assert!(e.connect("out15", probe_wire(&Probe::new())).is_ok());
        assert!(Ledc::new(&Props::new().with("chip", "esp32s3")).is_ok());
    }

    #[test]
    fn a_snapshot_round_trips() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let d = Ledc::with_chip(chip);
            let base = Layout::channel(chip, 3);
            w(&d, base + DUTY, 0x40 << 4);
            w(&d, base + CONF1, DUTY_START | DUTY_INC);
            w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
            w(&d, base + HPOINT, 9);
            let restored = Ledc::with_chip(chip);
            snapshot_round_trip(&d, &restored, CLASS_NAME, STATE_VERSION);
            assert_eq!(restored.duty(3), Some(0x40 << 4));
            assert_eq!(restored.output(3), Some(true));
            assert_eq!(restored.peek(base + HPOINT), 9);
        }
    }
}
