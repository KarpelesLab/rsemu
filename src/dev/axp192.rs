//! `xpowers.axp192`: an X-Powers AXP192 or AXP173 power-management IC on
//! I²C, as its host sees it.
//!
//! A single-cell PMIC with a charger, three buck converters (two and an LDO on
//! the AXP173), three LDOs, a fuel-gauge ADC, a coulomb counter and a power key
//! (`PEK`). A board firmware programs its rails at start-up — the M5StickV's
//! backlight is on LDO2/LDO3 — reads the battery and VBUS through the ADC,
//! watches the key through `N_IRQ`, and writes `32h` bit 7 to switch the
//! board off. The battery here is **fixed**: what the ADC reads is the board's
//! properties, and nothing charges or drains.
//!
//! # Registers
//!
//! Seven-bit address `0x34` (data sheet §9.10). The first byte of a write sets
//! the register pointer; the pointer moves on after every byte, read or
//! written, and wraps from `0xFF` to `0x00`.
//!
//! | Reg | Here |
//! | --- | --- |
//! | `00` | power status, read-only: `ACIN` present and usable (7:6), `VBUS` present and usable and above `VHOLD` (5:3), the battery current's direction (2, 1 = charging), and the start-up source (0) — from the properties |
//! | `01` | charge status, read-only: charging (6) and battery present (5), from the properties |
//! | `06`–`0B` | the data buffer: storage, kept across a cold reset as long as power is present — here, always |
//! | `10` | bits 2 and 0 mirror `12h`'s `EXTEN` and `DC-DC2` |
//! | `12` | the output enables: `EXTEN` (6), `DC-DC2` (4), `LDO3` (3), `LDO2` (2), `DC-DC3` — **`LDO4` on the AXP173** — (1), `DC-DC1` (0) |
//! | `23`, `26`, `27`, `28` | `DC-DC2`, `DC-DC1`, `DC-DC3` (`LDO4` on the AXP173) and `LDO2`/`LDO3` voltages — see [`Axp192::rail_mv`] |
//! | `32` | writing bit 7 shuts the part down: every output but `LDO1` goes off |
//! | `36` | `PEK` timing: power-on (7:6), long press (5:4), automatic power-off (3) and its time (1:0) |
//! | `40`–`43`, `4A` | IRQ enables 1–5 |
//! | `44`–`47`, `4D` | IRQ status 1–5, write one to clear |
//! | `56`–`7F` | ADC results, read-only — see *ADC* |
//! | `82`, `83` | ADC enables |
//! | `B0`–`B7` | the coulomb counter's charge and discharge counts |
//! | `B8` | coulomb counter control: enable (7); pause (6) and clear (5) act and read back zero |
//! | other | storage, with the data sheet's reset values |
//!
//! The AXP173 has no `35h`, `64h`–`6Bh`, `85h`–`87h` or `90h`–`9Eh` (its
//! backup battery, GPIO ADC and GPIO registers): they read zero and drop
//! writes. Neither part has an identity register, so the `variant` property is
//! the only thing that tells them apart.
//!
//! # ADC
//!
//! Each channel reads what its property says, converted with the data sheet's
//! step (§9.7) — battery voltage 1.1 mV, battery current 0.5 mA, `ACIN` and
//! `VBUS` voltage 1.7 mV, `ACIN` current 0.625 mA, `VBUS` current 0.375 mA,
//! internal temperature −144.7 °C + 0.1 °C, `APS` voltage 1.4 mV — while its
//! enable bit in `82h`/`83h` is set, and zero while it is clear. A 12-bit
//! result is split high eight bits first, low four in bits 3:0 of the second
//! register; a 13-bit current, low five in bits 4:0. The data sheet says which
//! register holds the high bits and how many low bits there are, not where in
//! the second register they sit: the low-aligned reading is this model's.
//! `70h`–`72h`, the battery power, is the product of the raw voltage and
//! current, which is what the data sheet's formula (`× 1.1 × 0.5 / 1000` mW)
//! divides back out.
//!
//! # The power key and `N_IRQ`
//!
//! The `PEK` is a person's finger, so it reaches the part through the
//! record/replay seam (`ROADMAP.md` §4.5) as `focaltech.ft6x06`'s fingers do:
//! the part's state lives in a **named host object**, [`Pmic`], opened from
//! `new(props)` by the `key` property (default `"pek"`), with
//! [`pek::channel`] and [`pek::sink`] for the recorder.
//!
//! A press released before the long-press time (`36h` bits 5:4: 1, 1.5, 2 or
//! 2.5 s) latches the short-press flag (`46h` bit 1) on release; one held that
//! long latches the long-press flag (`46h` bit 0) when the time is reached. With
//! `36h` bit 3 set, holding it to the power-off time (bits 1:0: 4, 6, 8 or
//! 10 s) shuts the part down by itself. A part that is off powers back on when
//! the key is held for the power-on time (bits 7:6: 128 ms, 512 ms, 1 s or
//! 2 s), with its registers at their reset values. (§9.1, and the `36h` table.)
//!
//! `irq` is `N_IRQ`, open drain and active low: low while any status bit is set
//! whose enable bit is set.
//!
//! **The scheduler owns the time** (`CLAUDE.md`): the part is *lazily
//! advanced* (`ROADMAP.md` §4.2) in a clock domain whose frequency is the
//! `clock-hz` property (default 1 kHz, a tick a millisecond), and has an event
//! only while the key is held.
//!
//! # The outputs as wires
//!
//! `dcdc1`, `dcdc2`, `dcdc3` (AXP192), `ldo4` (AXP173), `ldo2`, `ldo3` and
//! `exten` are output ports, high while that output is enabled, so a board can
//! hang a backlight or a sub-system's power on one.
//!
//! # Not modelled
//!
//! Charging, the battery's own dynamics, the coulomb counter counting (the
//! counts are storage the guest may clear), the warning levels, the GPIOs'
//! pins (`90h`–`97h` are storage), `N_OE`, the timer (`8Ah`), and every flag
//! but the power key's — a board raises one with [`Axp192::set_register`].
//!
//! # Sources
//!
//! X-Powers AXP192 data sheet V1.2 (Chinese, 2011; hosted by M5Stack) and
//! AXP173 data sheet v1.12 (Chinese, 2010): §9.10 (the address and the
//! register summary with reset values), §9.7 (the ADC steps), §9.1 (`PEK`
//! power-on and power-off), and the register descriptions for `00h`, `01h`,
//! `10h`, `12h`, `23h`–`28h`, `32h`, `36h`, `40h`–`4Dh`, `56h`–`7Fh`,
//! `82h`/`83h` and `B0h`–`B8h`. No driver of any licence and no emulator
//! source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "xpowers.axp192";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The address both parts answer at.
pub const DEFAULT_ADDRESS: u8 = 0x34;

/// `N_IRQ`, active low.
pub const IRQ_PIN: &str = "irq";

/// The host power-key port a part opens when the machine file names none.
pub const DEFAULT_KEY_PORT: &str = "pek";

/// `next_event` when nothing is due.
const NO_EVENT: u64 = u64::MAX;

/// Which part.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// The AXP192: three DC-DCs.
    Axp192,
    /// The AXP173: `LDO4` where the AXP192 has `DC-DC3`, and no GPIOs.
    Axp173,
}

/// One of the outputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Rail {
    /// `DC-DC1`, 0.7–3.5 V in 25 mV steps (`26h`).
    Dcdc1,
    /// `DC-DC2`, 0.7–2.275 V in 25 mV steps (`23h`).
    Dcdc2,
    /// `DC-DC3`, 0.7–3.5 V in 25 mV steps (`27h`). AXP192 only.
    Dcdc3,
    /// `LDO2`, 1.8–3.3 V in 100 mV steps (`28h` bits 7:4).
    Ldo2,
    /// `LDO3`, 1.8–3.3 V in 100 mV steps (`28h` bits 3:0).
    Ldo3,
    /// `LDO4`, 0.7–3.5 V in 25 mV steps (`27h`). AXP173 only.
    Ldo4,
    /// `EXTEN`, the external enable: no voltage.
    Exten,
}

impl Rail {
    /// The output port this rail drives.
    const fn port(self) -> &'static str {
        match self {
            Rail::Dcdc1 => "dcdc1",
            Rail::Dcdc2 => "dcdc2",
            Rail::Dcdc3 => "dcdc3",
            Rail::Ldo2 => "ldo2",
            Rail::Ldo3 => "ldo3",
            Rail::Ldo4 => "ldo4",
            Rail::Exten => "exten",
        }
    }

    /// Its enable bit in `12h`.
    const fn enable(self) -> u8 {
        match self {
            Rail::Dcdc1 => 1 << 0,
            Rail::Dcdc3 | Rail::Ldo4 => 1 << 1,
            Rail::Ldo2 => 1 << 2,
            Rail::Ldo3 => 1 << 3,
            Rail::Dcdc2 => 1 << 4,
            Rail::Exten => 1 << 6,
        }
    }

    /// The rails `variant` has, in port order.
    fn of(variant: Variant) -> [Rail; 6] {
        let third = match variant {
            Variant::Axp173 => Rail::Ldo4,
            _ => Rail::Dcdc3,
        };
        [
            Rail::Dcdc1,
            Rail::Dcdc2,
            third,
            Rail::Ldo2,
            Rail::Ldo3,
            Rail::Exten,
        ]
    }
}

/// The register addresses this model gives behaviour.
pub mod reg {
    /// Power status.
    pub const POWER_STATUS: u8 = 0x00;
    /// Charge status.
    pub const CHARGE_STATUS: u8 = 0x01;
    /// `EXTEN` and `DC-DC2` switch, mirroring [`OUTPUT_CTRL`].
    pub const EXTEN_DCDC2: u8 = 0x10;
    /// The output enables.
    pub const OUTPUT_CTRL: u8 = 0x12;
    /// `DC-DC2` voltage.
    pub const DCDC2_V: u8 = 0x23;
    /// `DC-DC1` voltage.
    pub const DCDC1_V: u8 = 0x26;
    /// `DC-DC3` (AXP192) or `LDO4` (AXP173) voltage.
    pub const DCDC3_V: u8 = 0x27;
    /// `LDO2`/`LDO3` voltages.
    pub const LDO23_V: u8 = 0x28;
    /// Shutdown, battery detection, `CHGLED`.
    pub const SHUTDOWN: u8 = 0x32;
    /// `PEK` parameters.
    pub const PEK: u8 = 0x36;
    /// IRQ enable 1.
    pub const IRQ_EN1: u8 = 0x40;
    /// IRQ enable 3, where the power key's enables are.
    pub const IRQ_EN3: u8 = 0x42;
    /// IRQ enable 5.
    pub const IRQ_EN5: u8 = 0x4a;
    /// IRQ status 1.
    pub const IRQ_STAT1: u8 = 0x44;
    /// IRQ status 3, where the power key's flags are.
    pub const IRQ_STAT3: u8 = 0x46;
    /// IRQ status 5.
    pub const IRQ_STAT5: u8 = 0x4d;
    /// `ACIN` voltage, high byte.
    pub const ACIN_V: u8 = 0x56;
    /// `ACIN` current.
    pub const ACIN_I: u8 = 0x58;
    /// `VBUS` voltage.
    pub const VBUS_V: u8 = 0x5a;
    /// `VBUS` current.
    pub const VBUS_I: u8 = 0x5c;
    /// Internal temperature.
    pub const TEMP: u8 = 0x5e;
    /// Battery power, three bytes.
    pub const BAT_POWER: u8 = 0x70;
    /// Battery voltage.
    pub const BAT_V: u8 = 0x78;
    /// Battery charge current.
    pub const BAT_CHARGE_I: u8 = 0x7a;
    /// Battery discharge current.
    pub const BAT_DISCHARGE_I: u8 = 0x7c;
    /// `APS` voltage.
    pub const APS_V: u8 = 0x7e;
    /// ADC enable 1.
    pub const ADC_EN1: u8 = 0x82;
    /// ADC enable 2.
    pub const ADC_EN2: u8 = 0x83;
    /// The coulomb counter's charge count, four bytes.
    pub const COULOMB_CHARGE: u8 = 0xb0;
    /// The coulomb counter's control.
    pub const COULOMB_CTRL: u8 = 0xb8;
}

/// `46h`'s power-key flags (and `42h`'s enables).
pub mod irq3 {
    /// A short press.
    pub const PEK_SHORT: u8 = 1 << 1;
    /// A long press.
    pub const PEK_LONG: u8 = 1 << 0;
}

/// The data sheet's reset values (§9.10), the AXP192's. The AXP173's
/// missing registers are cleared by [`power_on`].
const RESET: [(u8, u8); 44] = [
    (0x06, 0xf0),
    (0x07, 0x0f),
    (0x08, 0x00),
    (0x09, 0xff),
    (0x10, 0x05),
    (0x12, 0x0f),
    (0x23, 0x16),
    (0x26, 0x68),
    (0x27, 0x48),
    (0x28, 0xcf),
    (0x30, 0x60),
    (0x31, 0x03),
    (0x32, 0x46),
    (0x33, 0xc8),
    (0x34, 0x41),
    (0x35, 0x22),
    (0x36, 0x5d),
    (0x37, 0x08),
    (0x38, 0xa5),
    (0x39, 0x1f),
    (0x3a, 0x68),
    (0x3b, 0x5f),
    (0x3c, 0xfc),
    (0x3d, 0x16),
    (0x40, 0xd8),
    (0x41, 0xff),
    (0x42, 0x3b),
    (0x43, 0xc1),
    (0x80, 0xe0),
    (0x82, 0x83),
    (0x83, 0x80),
    (0x84, 0x32),
    (0x86, 0xff),
    (0x8f, 0x01),
    (0x90, 0x07),
    (0x91, 0xa0),
    (0x92, 0x07),
    (0x93, 0x07),
    (0x94, 0x00),
    (0x95, 0x00),
    (0x96, 0x00),
    (0x97, 0x00),
    (0x8a, 0x00),
    (0x8b, 0x00),
];

/// Whether `variant` has register `r` at all.
fn present(variant: Variant, r: u8) -> bool {
    variant != Variant::Axp173 || !matches!(r, 0x35 | 0x64..=0x6b | 0x85..=0x87 | 0x90..=0x9e)
}

/// The register file a part comes up with.
fn power_on(variant: Variant) -> [u8; 256] {
    let mut regs = [0u8; 256];
    for (r, v) in RESET {
        if present(variant, r) {
            regs[usize::from(r)] = v;
        }
    }
    regs
}

/// What the board says the battery and supplies are: the ADC's inputs.
#[derive(Debug, Clone, Copy)]
struct Supply {
    battery_mv: u32,
    battery_present: bool,
    charging: bool,
    charge_ma: u32,
    discharge_ma: u32,
    vbus_mv: u32,
    vbus_ma: u32,
    acin_mv: u32,
    acin_ma: u32,
    aps_mv: u32,
    /// Tenths of a degree Celsius.
    die_temp: u32,
}

impl Default for Supply {
    fn default() -> Supply {
        Supply {
            battery_mv: 3900,
            battery_present: true,
            charging: false,
            charge_ma: 0,
            discharge_ma: 100,
            vbus_mv: 0,
            vbus_ma: 0,
            acin_mv: 0,
            acin_ma: 0,
            aps_mv: 3900,
            die_temp: 350,
        }
    }
}

/// The construction-time facts.
#[derive(Debug, Clone, Copy)]
struct Config {
    address: u8,
    variant: Variant,
    supply: Supply,
    /// Ticks per second.
    hz: u64,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            address: DEFAULT_ADDRESS,
            variant: Variant::Axp192,
            supply: Supply::default(),
            hz: 1000,
        }
    }
}

impl Config {
    /// `ms` milliseconds in ticks, at least one.
    fn ticks(&self, ms: u64) -> u64 {
        (self.hz * ms / 1000).max(1)
    }
}

/// A 12-bit result as its two registers.
const fn split12(raw: u32) -> [u8; 2] {
    let raw = if raw > 0xfff { 0xfff } else { raw };
    [(raw >> 4) as u8, (raw & 0x0f) as u8]
}

/// A 13-bit result as its two registers.
const fn split13(raw: u32) -> [u8; 2] {
    let raw = if raw > 0x1fff { 0x1fff } else { raw };
    [(raw >> 5) as u8, (raw & 0x1f) as u8]
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: [u8; 256],
    ptr: u8,
    select: bool,
    /// The key is held.
    pressed: bool,
    /// The tick it went down.
    pressed_at: u64,
    /// The long-press flag has been raised for this press.
    long_done: bool,
    /// The part is shut down.
    off: bool,
    ticks: u64,
}

impl State {
    fn new(variant: Variant) -> State {
        State {
            regs: power_on(variant),
            ptr: 0,
            select: false,
            pressed: false,
            pressed_at: 0,
            long_done: false,
            off: false,
            ticks: 0,
        }
    }

    /// The register as the host reads it: the status and ADC registers are
    /// worked out from the board's supply.
    fn value(&self, cfg: &Config, r: u8) -> u8 {
        if !present(cfg.variant, r) {
            return 0;
        }
        let s = &cfg.supply;
        let en1 = self.regs[usize::from(reg::ADC_EN1)];
        let en2 = self.regs[usize::from(reg::ADC_EN2)];
        let on = |bit: u8| en1 & bit != 0;
        let pair = |first: u8, bytes: [u8; 2]| bytes[usize::from(r - first)];
        let bat_v = s.battery_mv * 10 / 11;
        let bat_i = if s.charging {
            s.charge_ma
        } else {
            s.discharge_ma
        } * 2;
        match r {
            reg::POWER_STATUS => {
                let mut v = 0;
                if s.acin_mv > 0 {
                    v |= 0b11 << 6;
                }
                if s.vbus_mv > 0 {
                    v |= 0b111 << 3;
                }
                if s.charging {
                    v |= 1 << 2;
                }
                if s.acin_mv > 0 || s.vbus_mv > 0 {
                    v |= 1;
                }
                v
            }
            reg::CHARGE_STATUS => {
                (if s.charging { 1 << 6 } else { 0 }) | (if s.battery_present { 1 << 5 } else { 0 })
            }
            reg::EXTEN_DCDC2 => {
                let out = self.regs[usize::from(reg::OUTPUT_CTRL)];
                (self.regs[usize::from(r)] & !0x05)
                    | (if out & Rail::Exten.enable() != 0 {
                        0x04
                    } else {
                        0
                    })
                    | (if out & Rail::Dcdc2.enable() != 0 {
                        0x01
                    } else {
                        0
                    })
            }
            0x56 | 0x57 if on(1 << 5) => pair(reg::ACIN_V, split12(s.acin_mv * 10 / 17)),
            0x58 | 0x59 if on(1 << 4) => pair(reg::ACIN_I, split12(s.acin_ma * 8 / 5)),
            0x5a | 0x5b if on(1 << 3) => pair(reg::VBUS_V, split12(s.vbus_mv * 10 / 17)),
            0x5c | 0x5d if on(1 << 2) => pair(reg::VBUS_I, split12(s.vbus_ma * 8 / 3)),
            0x5e | 0x5f if en2 & (1 << 7) != 0 => pair(reg::TEMP, split12(s.die_temp + 1447)),
            0x70..=0x72 if on(1 << 7) && on(1 << 6) => {
                let p = (bat_v.min(0xfff) * bat_i.min(0x1fff)).min(0xff_ffff);
                let p = p.to_be_bytes();
                p[usize::from(r - reg::BAT_POWER) + 1]
            }
            0x78 | 0x79 if on(1 << 7) => pair(reg::BAT_V, split12(bat_v)),
            0x7a | 0x7b if on(1 << 6) => pair(
                reg::BAT_CHARGE_I,
                split13(if s.charging { bat_i } else { 0 }),
            ),
            0x7c | 0x7d if on(1 << 6) => pair(
                reg::BAT_DISCHARGE_I,
                split13(if s.charging { 0 } else { bat_i }),
            ),
            0x7e | 0x7f if on(1 << 1) => pair(reg::APS_V, split12(s.aps_mv * 5 / 7)),
            0x56..=0x7f => 0,
            _ => self.regs[usize::from(r)],
        }
    }

    fn write(&mut self, cfg: &Config, byte: u8) {
        let r = self.ptr;
        self.ptr = r.wrapping_add(1);
        if !present(cfg.variant, r) {
            return;
        }
        match r {
            reg::POWER_STATUS | reg::CHARGE_STATUS | 0x56..=0x7f => {}
            0x44..=0x47 | reg::IRQ_STAT5 => self.regs[usize::from(r)] &= !byte,
            reg::EXTEN_DCDC2 => {
                self.regs[usize::from(r)] = byte;
                let out = &mut self.regs[usize::from(reg::OUTPUT_CTRL)];
                *out = (*out & !(Rail::Exten.enable() | Rail::Dcdc2.enable()))
                    | (if byte & 0x04 != 0 {
                        Rail::Exten.enable()
                    } else {
                        0
                    })
                    | (if byte & 0x01 != 0 {
                        Rail::Dcdc2.enable()
                    } else {
                        0
                    });
            }
            reg::SHUTDOWN => {
                self.regs[usize::from(r)] = byte & 0x7f;
                if byte & 0x80 != 0 {
                    self.shut_down();
                }
            }
            reg::COULOMB_CTRL => {
                if byte & (1 << 5) != 0 {
                    for b in &mut self.regs[0xb0..0xb8] {
                        *b = 0;
                    }
                }
                // Pause and clear act and clear themselves.
                self.regs[usize::from(r)] = byte & !0x60;
            }
            _ => self.regs[usize::from(r)] = byte,
        }
    }

    /// Every output but `LDO1` off (`32h` bit 7, §9.1).
    fn shut_down(&mut self) {
        self.off = true;
        self.regs[usize::from(reg::OUTPUT_CTRL)] = 0;
    }

    /// Whether `N_IRQ` is low.
    fn asserted(&self) -> bool {
        (0..4).any(|i| self.regs[0x44 + i] & self.regs[0x40 + i] != 0)
            || self.regs[usize::from(reg::IRQ_STAT5)] & self.regs[usize::from(reg::IRQ_EN5)] != 0
    }

    /// The long-press time from `36h`, in ms.
    fn long_ms(&self) -> u64 {
        [1000, 1500, 2000, 2500][usize::from((self.regs[usize::from(reg::PEK)] >> 4) & 3)]
    }

    /// The automatic power-off time, in ms, if it is enabled.
    fn off_ms(&self) -> Option<u64> {
        let pek = self.regs[usize::from(reg::PEK)];
        (pek & (1 << 3) != 0).then(|| [4000, 6000, 8000, 10000][usize::from(pek & 3)])
    }

    /// The power-on time, in ms.
    fn on_ms(&self) -> u64 {
        [128, 512, 1000, 2000][usize::from(self.regs[usize::from(reg::PEK)] >> 6)]
    }

    /// The tick of the next thing the held key does, or [`NO_EVENT`].
    fn next_event(&self, cfg: &Config) -> u64 {
        if !self.pressed {
            return NO_EVENT;
        }
        let after = |ms: u64| self.pressed_at.saturating_add(cfg.ticks(ms));
        if self.off {
            return after(self.on_ms());
        }
        if !self.long_done {
            return after(self.long_ms());
        }
        self.off_ms().map_or(NO_EVENT, after)
    }

    /// Whatever falls due at `self.ticks`.
    fn fire(&mut self, cfg: &Config) {
        if self.off {
            // Back on, as from cold; the key is still held, and this press is
            // spent.
            let ticks = self.ticks;
            *self = State::new(cfg.variant);
            self.ticks = ticks;
            self.pressed = true;
            self.pressed_at = ticks;
            self.long_done = true;
            return;
        }
        if !self.long_done {
            self.long_done = true;
            self.regs[usize::from(reg::IRQ_STAT3)] |= irq3::PEK_LONG;
            return;
        }
        self.shut_down();
        self.pressed_at = self.ticks;
    }

    fn key(&mut self, down: bool) {
        if down == self.pressed {
            return;
        }
        self.pressed = down;
        if down {
            self.pressed_at = self.ticks;
            self.long_done = false;
        } else if !self.long_done && !self.off {
            self.regs[usize::from(reg::IRQ_STAT3)] |= irq3::PEK_SHORT;
        }
    }
}

// ---------------------------------------------------------------------------
// the PMIC: host object, register file and bus target in one
// ---------------------------------------------------------------------------

/// The PMIC's state, and the host's end of its power key.
///
/// A named host object (see [`pek`]), so the host and the device meet at it by
/// name before either exists. It is also the part's I²C target.
pub struct Pmic {
    cfg: Mutex<Config>,
    state: Mutex<State>,
    ticks: AtomicU64,
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
    irq: Mutex<Option<WireSource>>,
    rails: Mutex<Vec<(Rail, WireSource)>>,
}

impl fmt::Debug for Pmic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Pmic")
            .field("ticks", &self.ticks.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Default for Pmic {
    fn default() -> Pmic {
        Pmic::new()
    }
}

impl Pmic {
    /// An AXP192 at its defaults, the key released.
    #[must_use]
    pub fn new() -> Pmic {
        Pmic {
            cfg: Mutex::with_rank(LockRank::LEAF, Config::default()),
            state: Mutex::with_rank(LockRank::DEVICE, State::new(Variant::Axp192)),
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            rails: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    fn config(&self) -> Config {
        *self.cfg.lock()
    }

    fn configure(&self, cfg: Config) {
        *self.cfg.lock() = cfg;
        let mut s = self.state.lock();
        let ticks = s.ticks;
        *s = State::new(cfg.variant);
        s.ticks = ticks;
        self.publish(&s, &cfg);
    }

    /// Hold (`true`) or release the power key.
    ///
    /// The device end of the record/replay channel — see the [module
    /// docs](self).
    pub fn set_key(&self, down: bool) {
        self.sync();
        let cfg = self.config();
        {
            let mut s = self.state.lock();
            s.key(down);
            self.publish(&s, &cfg);
        }
        self.drive();
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    /// Whether the power key is held.
    #[must_use]
    pub fn key(&self) -> bool {
        self.state.lock().pressed
    }

    /// Whether `irq` is asserted (low).
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.state.lock().asserted()
    }

    /// Whether the part has shut itself down.
    #[must_use]
    pub fn is_off(&self) -> bool {
        self.state.lock().off
    }

    /// One register as a read would return it: a debugger's view, which moves
    /// no pointer.
    #[must_use]
    pub fn register(&self, r: u8) -> u8 {
        let cfg = self.config();
        self.state.lock().value(&cfg, r)
    }

    fn sync(&self) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            // A refusal is this part's own catch-up further up the stack.
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    fn publish(&self, s: &State, cfg: &Config) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        self.next_event.store(s.next_event(cfg), Ordering::Relaxed);
    }

    /// Put `irq` and the rails where the state says. Never with the state
    /// lock held.
    fn drive(&self) {
        let (low, out) = {
            let s = self.state.lock();
            (s.asserted(), s.regs[usize::from(reg::OUTPUT_CTRL)])
        };
        // Bind first: the guards must be gone before a wire reaches its sink.
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(!low));
        }
        let rails = self.rails.lock().clone();
        for (rail, source) in rails {
            source.set(Level::from_bool(out & rail.enable() != 0));
        }
    }

    /// Run the part until `target` domain ticks have passed in total.
    pub fn advance_to(&self, target: u64) {
        let cfg = self.config();
        loop {
            {
                let mut s = self.state.lock();
                if target < s.ticks {
                    return;
                }
                let next = s.next_event(&cfg);
                if next > target {
                    s.ticks = target;
                    self.publish(&s, &cfg);
                    return;
                }
                s.ticks = next;
                s.fire(&cfg);
                self.publish(&s, &cfg);
            }
            self.drive();
        }
    }
}

impl I2cSlave for Pmic {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.config().address) {
            return Ack::Nack;
        }
        // A repeated start into a read keeps the pointer the write set.
        self.state.lock().select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let cfg = self.config();
        {
            let mut s = self.state.lock();
            if s.select {
                s.select = false;
                s.ptr = byte;
            } else {
                s.write(&cfg, byte);
                self.publish(&s, &cfg);
            }
        }
        self.drive();
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let cfg = self.config();
        let s = self.state.lock();
        s.value(&cfg, s.ptr)
    }

    fn read_ack(&self, _ack: Ack) {
        let mut s = self.state.lock();
        s.ptr = s.ptr.wrapping_add(1);
    }

    fn stop(&self) {
        self.state.lock().select = false;
    }

    fn peek(&self) -> u8 {
        self.read()
    }
}

// ---------------------------------------------------------------------------
// the record/replay seam
// ---------------------------------------------------------------------------

/// The build's named power-key ports.
///
/// The same shape as `ft6x06::touch`: a *name* travels from the machine file
/// into the device constructor, and the host and the device resolve it
/// against the build's own [`HostObjects`](crate::core::hosts::HostObjects).
pub mod pek {
    use super::Pmic;
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a power-key port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("axp-pek", make_sink);

    /// The power-key port `name` refers to in `hosts`, creating it on first
    /// mention. The host side of the rendezvous.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object already holds
    /// that name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Pmic>> {
        hosts.open(KIND, name, Pmic::new)
    }

    /// The power-key port `name` refers to in the build these properties
    /// belong to. The device side; a `Props` that belongs to no build gets a
    /// private one.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Pmic>> {
        props.host(KIND, name, Pmic::new)
    }

    /// The power-key port called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Pmic>>> {
        hosts.get(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// The record/replay channel the power key called `name` is pressed
    /// through: `axp-pek:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `pmic`: one byte a
    /// movement, `0` for released and anything else for held, applied in
    /// order. A level, so no rewind hook: the snapshot holds it.
    #[must_use]
    pub fn sink(pmic: &Arc<Pmic>) -> Arc<dyn InputSink> {
        let pmic = Arc::clone(pmic);
        Arc::new(FnSink::new("axp-pek", move |payload: &[u8]| {
            for &down in payload {
                pmic.set_key(down != 0);
            }
        }))
    }

    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Pmic>().ok()?))
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An AXP192 or AXP173.
pub struct Axp192 {
    pmic: Arc<Pmic>,
    bus: Option<Arc<I2cBus>>,
}

impl fmt::Debug for Axp192 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Axp192")
            .field("pmic", &self.pmic)
            .finish_non_exhaustive()
    }
}

impl Axp192 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if the key port is already something else.
    pub fn new(props: &Props) -> Result<Axp192> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let variant = match r.or_enum("variant", "axp192", &["axp192", "axp173"])? {
            "axp173" => Variant::Axp173,
            _ => Variant::Axp192,
        };
        let d = Supply::default();
        let mv = 0..=20_000u64;
        let ma = 0..=4_000u64;
        let battery_mv = r.or_range("battery-mv", u64::from(d.battery_mv), mv.clone())? as u32;
        let battery_present = r.or("battery-present", d.battery_present)?;
        let charging = r.or("charging", d.charging)?;
        let charge_ma = r.or_range("charge-ma", u64::from(d.charge_ma), ma.clone())? as u32;
        let discharge_ma =
            r.or_range("discharge-ma", u64::from(d.discharge_ma), ma.clone())? as u32;
        let vbus_mv = r.or_range("vbus-mv", u64::from(d.vbus_mv), mv.clone())? as u32;
        let vbus_ma = r.or_range("vbus-ma", u64::from(d.vbus_ma), ma.clone())? as u32;
        let acin_mv = r.or_range("acin-mv", u64::from(d.acin_mv), mv.clone())? as u32;
        let acin_ma = r.or_range("acin-ma", u64::from(d.acin_ma), ma)? as u32;
        let aps_mv: Option<u64> = r.optional("aps-mv")?;
        let die_temp = r.or_range("die-temp", u64::from(d.die_temp), 0..=2648)? as u32;
        let hz = r.or_range("clock-hz", 1000u64, 1..=u64::from(u32::MAX))?;
        let port = r.or_str("key", DEFAULT_KEY_PORT)?.to_string();
        r.finish()?;
        // With nothing plugged in, IPSOUT is the battery; with a supply it is
        // the supply's.
        let aps_mv = match aps_mv {
            Some(v) => v.min(20_000) as u32,
            None if acin_mv > 0 => acin_mv,
            None if vbus_mv > 0 => vbus_mv,
            None => battery_mv,
        };

        let pmic = pek::attach(props, &port)?;
        pmic.configure(Config {
            address,
            variant,
            supply: Supply {
                battery_mv,
                battery_present,
                charging,
                charge_ma,
                discharge_ma,
                vbus_mv,
                vbus_ma,
                acin_mv,
                acin_ma,
                aps_mv,
                die_temp,
            },
            hz,
        });
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        Ok(Axp192 { pmic, bus })
    }

    /// One on `bus` with the default supply and a private key port: what a
    /// test builds.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>, variant: Variant) -> Axp192 {
        let pmic = Arc::new(Pmic::new());
        pmic.configure(Config {
            variant,
            ..Config::default()
        });
        Axp192 { pmic, bus }
    }

    /// The PMIC this device is: the host end of the power key.
    #[must_use]
    pub fn pmic(&self) -> &Arc<Pmic> {
        &self.pmic
    }

    /// Which part this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.pmic.config().variant
    }

    /// This part as a bus device.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.pmic) as Arc<dyn I2cSlave>
    }

    /// A register as a read would return it, without moving the pointer.
    #[must_use]
    pub fn register(&self, r: u8) -> u8 {
        self.pmic.register(r)
    }

    /// Place `value` in a register from the host side — an interrupt flag the
    /// model has no event for, a GPIO input — and put `irq` where the result
    /// says. The computed registers (`00h`, `01h`, the ADC) ignore it.
    pub fn set_register(&self, r: u8, value: u8) {
        self.pmic.state.lock().regs[usize::from(r)] = value;
        self.pmic.drive();
    }

    /// Whether `rail` is on, and at how many millivolts it is set (`0` for
    /// `EXTEN`). `None` for a rail this variant does not have.
    #[must_use]
    pub fn rail_mv(&self, rail: Rail) -> Option<(bool, u32)> {
        let variant = self.variant();
        if !Rail::of(variant).contains(&rail) {
            return None;
        }
        let s = self.pmic.state.lock();
        let r = |a: u8| u32::from(s.regs[usize::from(a)]);
        let mv = match rail {
            Rail::Dcdc1 => 700 + 25 * (r(reg::DCDC1_V) & 0x7f),
            Rail::Dcdc2 => 700 + 25 * (r(reg::DCDC2_V) & 0x3f),
            Rail::Dcdc3 | Rail::Ldo4 => 700 + 25 * (r(reg::DCDC3_V) & 0x7f),
            Rail::Ldo2 => 1800 + 100 * (r(reg::LDO23_V) >> 4),
            Rail::Ldo3 => 1800 + 100 * (r(reg::LDO23_V) & 0x0f),
            Rail::Exten => 0,
        };
        Some((r(reg::OUTPUT_CTRL) as u8 & rail.enable() != 0, mv))
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an X-Powers AXP192 or AXP173 I2C PMIC: rails, a fixed battery on its ADC, \
              IRQs and the power key from a host port",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus it sits on, by name",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "its seven-bit address (default 0x34)",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "\"axp192\" (default) or \"axp173\"",
        },
        PropertySpec {
            name: "battery-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the battery voltage the ADC reads, in mV (default 3900)",
        },
        PropertySpec {
            name: "battery-present",
            kind: ValueKind::Bool,
            required: false,
            summary: "01h bit 5 (default true)",
        },
        PropertySpec {
            name: "charging",
            kind: ValueKind::Bool,
            required: false,
            summary: "the battery is charging: 00h bit 2, 01h bit 6 (default false)",
        },
        PropertySpec {
            name: "charge-ma",
            kind: ValueKind::Uint,
            required: false,
            summary: "the charge current while `charging`, in mA (default 0)",
        },
        PropertySpec {
            name: "discharge-ma",
            kind: ValueKind::Uint,
            required: false,
            summary: "the discharge current while not, in mA (default 100)",
        },
        PropertySpec {
            name: "vbus-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the VBUS voltage, 0 for nothing plugged in (default 0)",
        },
        PropertySpec {
            name: "vbus-ma",
            kind: ValueKind::Uint,
            required: false,
            summary: "the VBUS current, in mA (default 0)",
        },
        PropertySpec {
            name: "acin-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the ACIN voltage, 0 for nothing plugged in (default 0)",
        },
        PropertySpec {
            name: "acin-ma",
            kind: ValueKind::Uint,
            required: false,
            summary: "the ACIN current, in mA (default 0)",
        },
        PropertySpec {
            name: "aps-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the APS (IPSOUT) voltage (default: the supply's, else the battery's)",
        },
        PropertySpec {
            name: "die-temp",
            kind: ValueKind::Uint,
            required: false,
            summary: "the internal temperature, in tenths of a degree C (default 350)",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the frequency of its clock domain, to time the power key (default 1 kHz)",
        },
        PropertySpec {
            name: "key",
            kind: ValueKind::Str,
            required: false,
            summary: "the host power-key port presses arrive through (default \"pek\")",
        },
    ],
    construct: |props| Ok(Box::new(Axp192::new(props)?)),
};

impl Device for Axp192 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // The PMIC is the board's power, not on its host's rail: only a cold
        // reset is a power-on. The key is the person's.
        if kind != ResetKind::Cold {
            return;
        }
        let cfg = self.pmic.config();
        {
            let mut s = self.pmic.state.lock();
            let mut fresh = State::new(cfg.variant);
            // The data buffer survives while any supply is present (§9.10).
            fresh.regs[0x06..0x0c].copy_from_slice(&s.regs[0x06..0x0c]);
            fresh.ticks = s.ticks;
            fresh.pressed = s.pressed;
            fresh.pressed_at = s.ticks;
            fresh.long_done = s.pressed;
            *s = fresh;
            self.pmic.publish(&s, &cfg);
        }
        self.pmic.drive();
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == IRQ_PIN {
            *self.pmic.irq.lock() = Some(source);
            return Ok(());
        }
        match Rail::of(self.variant())
            .into_iter()
            .find(|r| r.port() == port)
        {
            Some(rail) => {
                self.pmic.rails.lock().push((rail, source));
                Ok(())
            }
            None => Err(Error::Config {
                at: port.to_string(),
                message: alloc::format!(
                    "an {:?} drives `irq` and its outputs {:?}",
                    self.variant(),
                    Rail::of(self.variant()).map(Rail::port)
                ),
            }),
        }
    }

    fn announce(&self, _port: &str) {
        self.pmic.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.pmic.state.lock().clone();
        w.write_bytes(&s.regs)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        w.write_bool(s.pressed)?;
        w.write_u64(s.pressed_at)?;
        w.write_bool(s.long_done)?;
        w.write_bool(s.off)?;
        w.write_u64(s.ticks)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cfg = self.pmic.config();
        let mut s = State::new(cfg.variant);
        let regs = r.read_bytes()?;
        if regs.len() != s.regs.len() {
            return Err(Error::State(String::from(
                "an AXP192 snapshot with a different register file",
            )));
        }
        s.regs.copy_from_slice(regs);
        s.ptr = r.read_u8()?;
        s.select = r.read_bool()?;
        s.pressed = r.read_bool()?;
        s.pressed_at = r.read_u64()?;
        s.long_done = r.read_bool()?;
        s.off = r.read_bool()?;
        s.ticks = r.read_u64()?;
        {
            let mut st = self.pmic.state.lock();
            *st = s;
            self.pmic.publish(&st, &cfg);
        }
        self.pmic.drive();
        Ok(())
    }

    // -- lazily advanced (`ROADMAP.md` §4.2) ---------------------------------

    /// Yes: a held power key acts after times set in `36h`.
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.pmic.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.pmic.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.pmic.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.pmic.lazy.lock() = Some(handle);
    }
}

impl Instance for Axp192 {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Axp192::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["axp192", "axp173"]));
    for name in [
        "battery-mv",
        "vbus-mv",
        "acin-mv",
        "aps-mv",
        "charge-ma",
        "discharge-ma",
        "vbus-ma",
        "acin-ma",
    ] {
        schema = schema.prop(PropSchema::new(name, ValueKind::Uint));
    }
    schema = schema
        .prop(PropSchema::new("battery-present", ValueKind::Bool))
        .prop(PropSchema::new("charging", ValueKind::Bool))
        .prop(PropSchema::new("die-temp", ValueKind::Uint).range(0, 2648))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .prop(PropSchema::new("key", ValueKind::Str))
        .port(IRQ_PIN, PortDir::Out);
    for port in ["dcdc1", "dcdc2", "dcdc3", "ldo2", "ldo3", "ldo4", "exten"] {
        schema = schema.port(port, PortDir::Out);
    }
    schema
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    fn dev(variant: Variant) -> Axp192 {
        Axp192::with_bus(None, variant)
    }

    fn write(d: &Axp192, bytes: &[u8]) {
        let t = &d.pmic;
        assert_eq!(
            t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
            Ack::Ack
        );
        for b in bytes {
            assert_eq!(t.write(*b), Ack::Ack);
        }
        t.stop();
    }

    fn read(d: &Axp192, r: u8, n: usize) -> Vec<u8> {
        let t = &d.pmic;
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
        t.write(r);
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read);
        let mut out = Vec::new();
        for i in 0..n {
            out.push(t.read());
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
        }
        t.stop();
        out
    }

    #[test]
    fn the_register_defaults_follow_the_variant() {
        let a = dev(Variant::Axp192);
        assert_eq!(read(&a, reg::OUTPUT_CTRL, 1), [0x0f]);
        assert_eq!(read(&a, reg::DCDC2_V, 1), [0x16]);
        assert_eq!(read(&a, reg::DCDC1_V, 3), [0x68, 0x48, 0xcf]);
        assert_eq!(read(&a, reg::PEK, 1), [0x5d]);
        assert_eq!(read(&a, reg::IRQ_EN1, 4), [0xd8, 0xff, 0x3b, 0xc1]);
        assert_eq!(read(&a, reg::ADC_EN1, 2), [0x83, 0x80]);
        assert_eq!(read(&a, 0x35, 1), [0x22]);
        assert_eq!(read(&a, 0x90, 2), [0x07, 0xa0]);
        assert_eq!(read(&a, 0x06, 4), [0xf0, 0x0f, 0x00, 0xff]);
        assert_eq!(a.rail_mv(Rail::Dcdc1), Some((true, 3300)));
        assert_eq!(a.rail_mv(Rail::Dcdc2), Some((false, 1250)));
        assert_eq!(a.rail_mv(Rail::Dcdc3), Some((true, 2500)));
        assert_eq!(a.rail_mv(Rail::Ldo2), Some((true, 3000)));
        assert_eq!(a.rail_mv(Rail::Ldo3), Some((true, 3300)));
        assert_eq!(a.rail_mv(Rail::Ldo4), None);

        let b = dev(Variant::Axp173);
        assert_eq!(read(&b, reg::OUTPUT_CTRL, 1), [0x0f]);
        assert_eq!(read(&b, 0x35, 1), [0], "no backup battery");
        assert_eq!(read(&b, 0x90, 2), [0, 0], "no GPIOs");
        write(&b, &[0x90, 0x55]);
        assert_eq!(read(&b, 0x90, 1), [0]);
        assert_eq!(b.rail_mv(Rail::Ldo4), Some((true, 2500)));
        assert_eq!(b.rail_mv(Rail::Dcdc3), None);
    }

    #[test]
    fn a_voltage_set_reads_back_and_drives_its_rail() {
        let d = dev(Variant::Axp192);
        // LDO2 2.8 V, LDO3 3.0 V (the backlight); DC-DC1 3.35 V.
        write(&d, &[reg::LDO23_V, 0xac]);
        write(&d, &[reg::DCDC1_V, 106]);
        assert_eq!(read(&d, reg::LDO23_V, 1), [0xac]);
        assert_eq!(d.rail_mv(Rail::Ldo2), Some((true, 2800)));
        assert_eq!(d.rail_mv(Rail::Ldo3), Some((true, 3000)));
        assert_eq!(d.rail_mv(Rail::Dcdc1), Some((true, 3350)));
        // DC-DC2 on through 10h, which mirrors into 12h and back.
        write(&d, &[reg::EXTEN_DCDC2, 0x01]);
        assert_eq!(read(&d, reg::OUTPUT_CTRL, 1), [0x1f]);
        write(&d, &[reg::OUTPUT_CTRL, 0x5b]);
        assert_eq!(read(&d, reg::EXTEN_DCDC2, 1)[0] & 0x05, 0x05);
        assert_eq!(d.rail_mv(Rail::Ldo2), Some((false, 2800)));
    }

    #[test]
    fn the_adc_reads_the_board_supply_while_enabled() {
        let props = Props::new()
            .with("battery-mv", 4004u64)
            .with("discharge-ma", 120u64)
            .with("vbus-mv", 5100u64)
            .with("vbus-ma", 300u64)
            .with("die-temp", 400u64);
        let d = Axp192::new(&props).unwrap();
        // 4004 mV / 1.1 = 3640 = 0xE38.
        assert_eq!(read(&d, reg::BAT_V, 2), [0xe3, 0x08]);
        // The current and VBUS channels are off at reset (82h = 83h).
        assert_eq!(read(&d, reg::BAT_DISCHARGE_I, 2), [0, 0]);
        assert_eq!(read(&d, reg::VBUS_V, 2), [0, 0]);
        write(&d, &[reg::ADC_EN1, 0xff]);
        // 120 mA / 0.5 = 240 = 0b0_0111_1000_0 -> 7, 0x10.
        assert_eq!(read(&d, reg::BAT_DISCHARGE_I, 2), [7, 0x10]);
        assert_eq!(read(&d, reg::BAT_CHARGE_I, 2), [0, 0]);
        // 5100 / 1.7 = 3000 = 0xBB8.
        assert_eq!(read(&d, reg::VBUS_V, 2), [0xbb, 0x08]);
        // 300 / 0.375 = 800 = 0x320.
        assert_eq!(read(&d, reg::VBUS_I, 2), [0x32, 0x00]);
        // 40.0 C = (400 + 1447) = 1847 = 0x737.
        assert_eq!(read(&d, reg::TEMP, 2), [0x73, 0x07]);
        // VBUS present and usable, from it at start-up.
        assert_eq!(read(&d, reg::POWER_STATUS, 1), [0b0011_1001]);
        assert_eq!(read(&d, reg::CHARGE_STATUS, 1), [1 << 5]);
        let power = read(&d, reg::BAT_POWER, 3);
        assert_eq!(
            u32::from_be_bytes([0, power[0], power[1], power[2]]),
            3640 * 240
        );
        write(&d, &[reg::BAT_V, 0, 0]);
        assert_eq!(read(&d, reg::BAT_V, 1), [0xe3], "read-only");
    }

    #[test]
    fn a_short_and_a_long_press_raise_their_flags_on_irq() {
        let hosts = crate::core::hosts::HostObjects::new();
        let pmic = pek::open(&hosts, "pek").unwrap();
        pmic.configure(Config::default());
        let d = Axp192 {
            pmic: Arc::clone(&pmic),
            bus: None,
        };
        assert!(!d.pmic.interrupting());
        let sink = pek::sink(&pmic);
        sink.deliver(&[1]);
        d.advance_to(300);
        sink.deliver(&[0]);
        assert!(d.pmic.interrupting(), "42h enables both at reset");
        assert_eq!(read(&d, reg::IRQ_STAT3, 1), [irq3::PEK_SHORT]);
        write(&d, &[reg::IRQ_STAT3, irq3::PEK_SHORT]);
        assert!(!d.pmic.interrupting());

        // 36h = 5Dh: long press at 1.5 s; auto power-off on, at 6 s.
        sink.deliver(&[1]);
        assert_eq!(d.next_event_tick(), Some(1800));
        d.advance_to(1799);
        assert!(!d.pmic.interrupting());
        d.advance_to(1800);
        assert_eq!(read(&d, reg::IRQ_STAT3, 1), [irq3::PEK_LONG]);
        sink.deliver(&[0]);
        assert_eq!(
            read(&d, reg::IRQ_STAT3, 1),
            [irq3::PEK_LONG],
            "a long press is not also a short one"
        );
        // Masked: latched, no IRQ.
        write(&d, &[reg::IRQ_STAT3, 0xff]);
        write(&d, &[reg::IRQ_EN3, 0x00]);
        sink.deliver(&[1, 0]);
        assert!(!d.pmic.interrupting());
        assert_eq!(read(&d, reg::IRQ_STAT3, 1), [irq3::PEK_SHORT]);
    }

    #[test]
    fn shutdown_turns_the_rails_off_and_the_key_brings_them_back() {
        let d = dev(Variant::Axp192);
        write(&d, &[reg::SHUTDOWN, 0xc6]);
        assert!(d.pmic.is_off());
        assert_eq!(d.rail_mv(Rail::Dcdc1), Some((false, 3300)));
        // 36h = 5Dh: power-on after 512 ms held.
        d.pmic.set_key(true);
        d.advance_to(511);
        assert!(d.pmic.is_off());
        d.advance_to(512);
        assert!(!d.pmic.is_off());
        assert_eq!(read(&d, reg::OUTPUT_CTRL, 1), [0x0f]);
        d.pmic.set_key(false);
        assert!(!d.pmic.interrupting(), "the power-on press is spent");

        // Held to the power-off time, the part shuts itself down.
        d.pmic.set_key(true);
        d.advance_to(512 + 6000);
        assert!(d.pmic.is_off());
    }

    #[test]
    fn the_coulomb_counter_clears_and_its_strobes_read_zero() {
        let d = dev(Variant::Axp192);
        write(&d, &[reg::COULOMB_CHARGE, 1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(read(&d, reg::COULOMB_CHARGE, 8), [1, 2, 3, 4, 5, 6, 7, 8]);
        write(&d, &[reg::COULOMB_CTRL, 0xa0]);
        assert_eq!(read(&d, reg::COULOMB_CHARGE, 8), [0; 8]);
        assert_eq!(read(&d, reg::COULOMB_CTRL, 1), [0x80]);
    }

    fn save(d: &Axp192) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("pmic", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("pmic", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    }

    /// FNV-1a, so the round trip is stated as one number.
    fn hash(bytes: &[u8]) -> u64 {
        bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
            (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
        })
    }

    #[test]
    fn a_snapshot_round_trips() {
        let d = dev(Variant::Axp173);
        write(&d, &[reg::LDO23_V, 0xaa]);
        d.pmic.set_key(true);
        d.advance_to(700);
        // Mid-transfer: the pointer set, the register not yet written.
        d.pmic
            .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
        let bytes = save(&d);
        let back = dev(Variant::Axp173);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("pmic", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.pmic.state.lock().clone();
        assert_eq!(restored, *d.pmic.state.lock());
        assert_eq!(hash(&save(&back)), hash(&bytes));
        // The held key goes on to its long press in both.
        d.advance_to(1500);
        back.advance_to(1500);
        assert!(back.pmic.interrupting());
        assert_eq!(hash(&save(&back)), hash(&save(&d)));
    }

    #[test]
    fn a_warm_reset_keeps_the_rails_and_a_cold_one_keeps_the_buffer() {
        let d = dev(Variant::Axp192);
        write(&d, &[reg::LDO23_V, 0x00]);
        write(&d, &[0x06, 0x42]);
        d.reset(ResetKind::Warm);
        assert_eq!(read(&d, reg::LDO23_V, 1), [0x00]);
        d.reset(ResetKind::Cold);
        assert_eq!(read(&d, reg::LDO23_V, 1), [0xcf]);
        assert_eq!(read(&d, 0x06, 1), [0x42]);
    }
}
