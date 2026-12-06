//! An STM32 general-purpose I/O port.
//!
//! One class, `st.gpio`, instantiated once per port: an STM32F407 has eleven
//! of them, `GPIOA` through `GPIOK`, identical but for their reset values and
//! their base addresses. Both are properties, so the class knows nothing about
//! port letters and a board that adds a twelfth port writes another `object`
//! rather than another device.
//!
//! # The registers
//!
//! Ten of them in forty bytes, all 32-bit (RM0090 §8.4):
//!
//! | Offset | Register | What it does |
//! | --- | --- | --- |
//! | `0x00` | `MODER` | two bits per pin: input, output, alternate function, analogue |
//! | `0x04` | `OTYPER` | one bit per pin: push-pull or open-drain |
//! | `0x08` | `OSPEEDR` | two bits per pin: slew rate |
//! | `0x0C` | `PUPDR` | two bits per pin: pull-up, pull-down or neither |
//! | `0x10` | `IDR` | what the pins are at. Read-only |
//! | `0x14` | `ODR` | what the port drives, when a pin is an output |
//! | `0x18` | `BSRR` | atomic set and reset. Write-only |
//! | `0x1C` | `LCKR` | freeze a pin's configuration until the next reset |
//! | `0x20` | `AFRL` | `AFR[0]`: four bits each for pins 0–7 |
//! | `0x24` | `AFRH` | `AFR[1]`: four bits each for pins 8–15 |
//!
//! The **`u5`** variant (STM32U5, RM0456, "General-purpose I/Os (GPIO)"; ST CMSIS `stm32u585xx.h`
//! (Apache-2.0), `GPIO_TypeDef`) appends three more, for fifty-two bytes:
//!
//! | Offset | Register | What it does |
//! | --- | --- | --- |
//! | `0x28` | `BRR` | atomic reset alone: a one in bit *n* clears pin *n*. Write-only |
//! | `0x2C` | `HSLVR` | one bit per pin: the high-speed low-voltage pad option |
//! | `0x30` | `SECCFGR` | one bit per pin: secure or not. Reset `0x0000_FFFF` |
//!
//! `HAL_GPIO_WritePin` clears a pin through `BRR` on that family, so a port
//! without it has an LED that turns on and never off. `HSLVR` is stored and
//! read back and changes no level, like `OSPEEDR`. `SECCFGR` is stored and
//! read back and does nothing else: this model is TrustZone-disabled
//! (`TZEN = 0`, the option-byte default), where RM0456 has every pin
//! non-secure whatever the register says. Neither is frozen by `LCKR`, whose
//! list (the `GPIOx_LCKR` description) is the configuration registers. The `f4` variant
//! (the default) decodes none of the three — an F4 port is forty bytes — and
//! the U5's all-analogue reset (`MODER` `0xffff_ffff`, with `GPIOA` and
//! `GPIOB` keeping the debug pins) is the board's `moder-reset` as ever.
//!
//! The **`wb`** variant (STM32WB55/WB35, ST **RM0434** §10.5; `GPIO_TypeDef`
//! in ST CMSIS `stm32wb55xx.h` v1.12.4) is the ten plus `BRR` alone, for
//! forty-four bytes: RM0434's map stops at `GPIOx_BRR` (§10.5.11–12), so
//! `HSLVR`/`SECCFGR` read zero there and decode nothing. The ports' reset
//! values are the board's `moder-reset`/`ospeedr-reset`/`pupdr-reset`, from
//! RM0434 §10.5.1–4: `MODER` `0xABFF_FFFF` (A), `0xFFFF_FEBF` (B),
//! `0xFFFF_FFFF` (C, D), `0x0000_03FF` (E), `0x0000_00CF` (H); `OSPEEDR`
//! `0x0C00_0000` (A), `0x0000_00C0` (B); `PUPDR` `0x6400_0000` (A),
//! `0x0000_0100` (B); zero elsewhere.
//!
//! The **`l4`** variant (STM32L47x/L48x; `GPIO_TypeDef` in ST CMSIS
//! `stm32l476xx.h` v1.7.5, Apache-2.0) is the `wb` file plus one register,
//! for forty-eight bytes:
//!
//! | Offset | Register | What it does |
//! | --- | --- | --- |
//! | `0x2C` | `ASCR` | one bit per pin (`GPIO_ASCR_ASC0`…`ASC15`): the analog switch that connects the pad to the ADC |
//!
//! `ASCR` is stored and read back and changes no level: there is no ADC in
//! this tree for the switch to connect a pad to. ST's L4 HAL writes it from
//! `HAL_GPIO_Init` for every pin it puts in analog mode on these parts and
//! clears it in `HAL_GPIO_DeInit` (`stm32l4xx_hal_gpio.c` v1.13.6,
//! BSD-3-Clause), so a port without it takes a BusFault from an ordinary
//! `GPIO_MODE_ANALOG` init. RM0351 Rev 11 §8.5.12 has it at "Address offset:
//! 0x2C", "Reset value: 0x0000 0000", with the footnote "This register is only
//! applicable to STM32L47x/L48x devices". It is not frozen by `LCKR`: §8.4.6
//! lists what is — "The frozen registers are GPIOx_MODER, GPIOx_OTYPER,
//! GPIOx_OSPEEDR, GPIOx_PUPDR, GPIOx_AFRL and GPIOx_AFRH."
//!
//! The ports' reset values are the board's, from RM0351 Rev 11 §8.5.1–§8.5.4:
//! `MODER` `0xABFF_FFFF` (A), `0xFFFF_FEBF` (B), `0xFFFF_FFFF` (C–G) and
//! `0x0000_000F` (H, "On STM32L47x/L48x"); `OSPEEDR` `0x0C00_0000` (A);
//! `PUPDR` `0x6400_0000` (A), `0x0000_0100` (B); zero elsewhere.
//!
//! `BSRR` is the interesting one and the reason the port is usable from an
//! interrupt handler: a write of `1 << n` sets pin *n*, a write of
//! `1 << (n + 16)` clears it, and neither is a read-modify-write, so two
//! contexts touching different pins of one port cannot lose each other's
//! changes. `ODR` cannot do that and firmware that uses it is racy on real
//! hardware too. Where a single write asks for both, **set wins** — RM0090
//! §8.4.7, "if both BSx and BRx are set, the BSx bit has priority".
//!
//! `LCKR` is a three-write key sequence (§8.4.8): `LCKK` set with the mask,
//! `LCKK` clear with the same mask, `LCKK` set with the same mask, then a
//! read. Get it right and the named pins' `MODER`, `OTYPER`, `OSPEEDR`,
//! `PUPDR` and `AFR` bits stop accepting writes until reset. Get it wrong and
//! nothing happens, which is exactly the trap firmware falls into.
//!
//! # The pins
//!
//! Each of the sixteen pins is three things in this model:
//!
//! * an output, `p0` … `p15`, which a board wires to whatever is watching —
//!   an LED, a scope, another chip's input;
//! * an external input, `in0` … `in15`, for whatever is driving the pin from
//!   outside when the port is not;
//! * an **alternate-function input**, `af0` … `af15`, which is how a
//!   peripheral gets the pin.
//!
//! That last one is the mux. `MODER` decides which of the three drives the
//! output: `01` (output) drives `ODR`, `10` (alternate function) drives
//! whatever is on `af{n}`, and `00`/`11` (input and analogue) drive nothing,
//! so the pin follows `in{n}`. A machine file wires a USART's transmit pin to
//! `gpioa.af2` and firmware that has not yet set `MODER` and `AFR` sees
//! nothing come out of it — which is the behaviour that makes a missing
//! `GPIO_Init` look like the bug it is.
//!
//! `OTYPER` and `PUPDR` are load-bearing. A pad presents a
//! [`Drive`] rather than a level: push-pull drives
//! both rails, open-drain drives low and **lets go** of a one, and `PUPDR`'s
//! resistor is what holds the pin when no stage is driving it. `IDR` reads the
//! net back rather than the port's own intention wherever the pin is on a net
//! that resolves itself ([`NetMode::Resolved`](crate::core::wire::NetMode#variant.Resolved)), so
//! an open-drain output senses what somebody else is
//! doing to the line — which is how a wired-AND bus works and how a keypad
//! column is read. A pin on an ordinary per-sink net, or on no net
//! at all, keeps the older rule; every board predating tri-state is unaffected.
//!
//! With one addition, which is the pad's own resistor: a pin that nothing
//! outside the port can drive — no `in{n}` wired to it, no
//! [`Gpio::set_external`] — and that the port is not driving either (an
//! input, or an open-drain stage that let go of a one) reads its `PUPDR`
//! pull in `IDR`: one with a pull-up, zero with a pull-down. RM0090 §8.3.1
//! lists "input pull-up" and "input pull-down" as modes in their own right,
//! and Figure 26 puts the resistor between the pad and the Schmitt trigger.
//! A board need not put a pin on a net for its resistor to work.
//!
//! On such a net a board wires `p{n}` alone and the port both drives and senses
//! through it, which is what one pin of real silicon is. `in{n}` stays for the
//! older arrangement, where the two directions are two nets.
//!
//! In that arrangement an input pin's `p{n}` **follows `in{n}`**: it presents
//! the level `IDR` reads, as a strong drive, so the `SYSCFG` (or, on a U5 or
//! C0, `EXTI`) mux a board wires to `p{n}` sees every edge `IDR` does, at the
//! same instant. RM0090 §8.3 has one Schmitt trigger ahead of both `IDR` and
//! the EXTI input (Figure 26); a pin cannot show the two different levels.
//! Only an input does this: an output's `IDR` reads what the port drives, an
//! analogue pin reads zero and presents nothing, and a pin whose `in{n}` and
//! `p{n}` are one net (a keypad column, a button to `gnd`) shares its level
//! through the net already.
//!
//! # The clock
//!
//! Two *inputs* arrive from the reset and clock controller — `enable`, which
//! is this port's `RCC_AHB1ENR` bit (bit 0 is `GPIOAEN`, bit 7 `GPIOHEN`, and
//! an F429 runs to bit 10; RM0090 §7.3.10), and `reset`, which is the same bit
//! of `RCC_AHB1RSTR`. A board draws them or it does not; an undrawn `enable`
//! leaves the port clocked, so no board written before the gate existed
//! changes behaviour. [`gate`] has the rules.
//!
//! Only the **register block** is gated, and that is the whole of it: an
//! unclocked port answers zero to every read of `MODER`…`AFRH` and drops every
//! write, which is exactly the symptom a firmware that forgot its
//! `RCC_AHB1ENR` write sees — a port that will not configure, rather than a
//! HardFault that would have said why. The **pads** are wires rather than
//! registers, and they do not move: an unclocked port cannot change what it
//! drives, and nothing extra is needed to stop it, because the only routes to
//! `ODR` and `MODER` are writes the gate has already dropped. Nor does what it
//! drives evaporate — the output stage holds a configuration that was latched
//! into it, and clock-gating a port that is already set up is something
//! firmware does on purpose. An `af{n}` level still reaches the pad, for the
//! same reason seen from the other side: that is the *other* peripheral's
//! output crossing the mux, and whether it is clocked is its own gate's
//! business. `GPIOxRST` is what puts the pads back, through the configuration
//! registers it resets.
//!
//! What is **not** modelled: `AFR`'s *value*. Selecting AF7 rather than AF8 on
//! a pin picks which peripheral of several the mux connects, and this model
//! has one `af{n}` line rather than sixteen. The nibble is stored and reads
//! back, so firmware configures normally; a board that wires two peripherals
//! to one pin would need the selection honoured, and does not exist yet.
//! `OSPEEDR` is likewise stored and read back but changes no level: slew rate
//! is a property of an analogue net this model does not have.
//!
//! # Sources
//!
//! *STM32F405/415, STM32F407/417, STM32F427/437 and STM32F429/439 advanced
//! Arm-based 32-bit MCUs*, ST **RM0090** rev 21, §8 "General-purpose I/Os
//! (GPIO)" — §8.3 for the behaviour and §8.4 for the register map and reset
//! values. The `u5` additions are from ST **RM0456** (STM32U5), the GPIO
//! chapter, and the `GPIO_TypeDef` in ST CMSIS `stm32u585xx.h` (Apache-2.0)
//! for the offsets. No emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::BusError;
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Drive, FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema, port_index};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.gpio";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many pins a port has. Every STM32 port is sixteen wide, including the
/// ones the package bonds four of.
pub const PINS: u32 = 16;

/// How many bytes the ten registers occupy.
///
/// The port is *allocated* a kilobyte in the memory map; only these forty
/// bytes decode. A board maps `REGISTER_BYTES` and everything above reads as
/// whatever the space's unassigned policy says, which is more honest than
/// mirroring registers across an aperture the chip does not mirror them in.
pub const REGISTER_BYTES: u64 = 0x28;

/// How many bytes the `u5` variant's thirteen registers occupy.
pub const REGISTER_BYTES_U5: u64 = 0x34;

/// How many bytes the `wb` variant's eleven registers occupy: through `BRR`.
pub const REGISTER_BYTES_WB: u64 = 0x2c;

/// How many bytes the `l4` variant's twelve registers occupy: through `ASCR`.
pub const REGISTER_BYTES_L4: u64 = 0x30;

/// `SECCFGR`'s reset value on the U5: every pin secure (RM0456, `GPIOx_SECCFGR`).
const SECCFGR_RESET: u32 = 0xffff;

/// Which register file the port has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Variant {
    /// The F4/F7 port: ten registers, up to `AFRH`.
    #[default]
    F4,
    /// The STM32U5 port: the same ten plus `BRR`, `HSLVR` and `SECCFGR`.
    U5,
    /// The STM32WB port: the same ten plus `BRR` (RM0434 §10.5).
    Wb,
    /// The STM32L47x/L48x port: the WB's eleven plus `ASCR`
    /// (`GPIO_TypeDef`, ST CMSIS `stm32l476xx.h`).
    L4,
}

impl Variant {
    /// How many bytes of the port's kilobyte decode.
    #[must_use]
    pub fn register_bytes(self) -> u64 {
        match self {
            Variant::F4 => REGISTER_BYTES,
            Variant::U5 => REGISTER_BYTES_U5,
            Variant::Wb => REGISTER_BYTES_WB,
            Variant::L4 => REGISTER_BYTES_L4,
        }
    }

    /// Whether the port has `BRR` at `+0x28`.
    fn has_brr(self) -> bool {
        matches!(self, Variant::U5 | Variant::Wb | Variant::L4)
    }
}

/// `MODER` pin mode: input. The port drives nothing.
const MODE_INPUT: u32 = 0b00;
/// `MODER` pin mode: general-purpose output, driven by `ODR`.
const MODE_OUTPUT: u32 = 0b01;
/// `MODER` pin mode: alternate function, driven by the `af{n}` input.
const MODE_ALTERNATE: u32 = 0b10;
/// `MODER` pin mode: analogue. The Schmitt trigger and both pull resistors are
/// switched off (RM0090 §8.3.12).
const MODE_ANALOG: u32 = 0b11;

/// `PUPDR` pin setting: pull-up.
const PUPD_UP: u32 = 0b01;
/// `PUPDR` pin setting: pull-down.
const PUPD_DOWN: u32 = 0b10;

/// `LCKR`'s lock key, bit 16 (RM0090 §8.4.8).
const LCKK: u32 = 1 << 16;

/// The writable half of `LCKR`.
const LCK_MASK: u32 = 0xffff;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Everything the guest can see or change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    moder: u32,
    otyper: u32,
    ospeedr: u32,
    pupdr: u32,
    odr: u32,
    lckr: u32,
    afr: [u32; 2],
    /// How far through `LCKR`'s three-write key sequence we are, and with
    /// which mask. `None` is "not started".
    lock_step: Option<(u8, u32)>,
    /// Whether the configuration registers are frozen. Cleared only by reset.
    locked: bool,
    /// `HSLVR` (`u5` only).
    hslvr: u32,
    /// `l4`: `ASCR`, the analog switch control register. Stored only.
    ascr: u32,
    /// `SECCFGR` (`u5` only).
    seccfgr: u32,
}

/// The reset values of the four configuration registers.
///
/// Properties rather than constants because they differ per port and the class
/// does not know which port it is: `GPIOA` comes up with `PA13`–`PA15` in
/// alternate function for the debug port and `GPIOB` with `PB3`/`PB4`, while
/// every other port comes up all-input (RM0090 §8.4.1, §8.4.3, §8.4.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ResetValues {
    /// `MODER`'s reset value — `0xa800_0000` for `GPIOA`, `0x0000_0280` for
    /// `GPIOB`, zero elsewhere.
    pub moder: u32,
    /// `OSPEEDR`'s reset value — `0x0000_00c0` for `GPIOB`, zero elsewhere.
    pub ospeedr: u32,
    /// `PUPDR`'s reset value — `0x6400_0000` for `GPIOA`, `0x0000_0100` for
    /// `GPIOB`, zero elsewhere.
    pub pupdr: u32,
}

impl State {
    fn reset(values: &ResetValues) -> State {
        State {
            moder: values.moder,
            otyper: 0,
            ospeedr: values.ospeedr,
            pupdr: values.pupdr,
            odr: 0,
            lckr: 0,
            afr: [0; 2],
            lock_step: None,
            locked: false,
            hslvr: 0,
            ascr: 0,
            seccfgr: SECCFGR_RESET,
        }
    }

    /// The two `MODER` bits of pin `n`.
    fn mode(&self, n: u32) -> u32 {
        (self.moder >> (n * 2)) & 0b11
    }

    /// The two `PUPDR` bits of pin `n`.
    fn pupd(&self, n: u32) -> u32 {
        (self.pupdr >> (n * 2)) & 0b11
    }

    /// Whether pin `n`'s output stage is open-drain (`OTYPER` bit set).
    fn open_drain(&self, n: u32) -> bool {
        self.otyper & (1 << n) != 0
    }

    /// The weak drive pin `n`'s pull resistor contributes.
    ///
    /// RM0090 §8.3.10 and Table 23: the pull resistors are selectable in input,
    /// output and alternate-function mode alike — an open-drain output with a
    /// pull-up is the standard way to build an I²C or a keypad line — and
    /// §8.3.12 switches both of them off in analogue mode.
    fn pull(&self, n: u32) -> Drive {
        if self.mode(n) == MODE_ANALOG {
            return Drive::HiZ;
        }
        match self.pupd(n) {
            PUPD_UP => Drive::WeakHigh,
            PUPD_DOWN => Drive::WeakLow,
            _ => Drive::HiZ,
        }
    }

    /// What pin `n`'s pad presents to the net: its output stage where it has
    /// one, and its pull resistor where it does not.
    ///
    /// The whole of RM0090 Table 22, in one function. `MODER` picks which of
    /// `ODR` and the alternate function reaches the stage (or neither, for an
    /// input); `OTYPER` decides whether that stage is push-pull or open-drain,
    /// and an open-drain stage asked for a one simply **lets go**, which is the
    /// point of it; `PUPDR` is what holds the pin when nothing is driving.
    ///
    /// One [`Drive`] covers all three because a pull resistor only matters when
    /// the stage is not driving: a push-pull output overrules the resistor
    /// beside it in hardware, and [`Drive`]'s strength ordering says so.
    ///
    /// `held` is the outside world's hand on the pin, where an embedder has
    /// put one there: a driver strong enough to overrule the pull resistor,
    /// so a pin the port is not driving presents that level rather than its
    /// resistor's. Everything listening to the pin's net (the `SYSCFG` mux
    /// ahead of the EXTI, above all) then sees the level `IDR` reads.
    fn pad_drive(&self, n: u32, alternate: u32, held: Option<Level>) -> Drive {
        let bit = 1u32 << n;
        let released = |state: &State| match held {
            Some(level) if state.mode(n) != MODE_ANALOG => Drive::strong(level),
            _ => state.pull(n),
        };
        let driven = match self.mode(n) {
            MODE_OUTPUT => Some(Level::from_bool(self.odr & bit != 0)),
            MODE_ALTERNATE => Some(Level::from_bool(alternate & bit != 0)),
            // Input and analogue: the port drives nothing.
            _ => None,
        };
        match driven {
            Some(level) if self.open_drain(n) => match Drive::open_drain(level) {
                // Asked for a one, so the stage is off and the resistor is all
                // that is left.
                Drive::HiZ => released(self),
                stage => stage,
            },
            Some(level) => Drive::strong(level),
            None => released(self),
        }
    }
}

/// One bit per pin, all sixteen.
const PIN_MASK: u32 = (1 << PINS) - 1;

/// One bit per pin whose two-bit `MODER` field is `mode`.
fn mode_mask(moder: u32, mode: u32) -> u32 {
    // A field equal to `mode` is `0b11` once the two are XNORed, so ANDing
    // each field's two bits leaves a one in its even position; the rest packs
    // the sixteen even bits into the low half.
    let same = !(moder ^ (mode * 0x5555_5555));
    let mut x = same & (same >> 1) & 0x5555_5555;
    x = (x | (x >> 1)) & 0x3333_3333;
    x = (x | (x >> 2)) & 0x0f0f_0f0f;
    x = (x | (x >> 4)) & 0x00ff_00ff;
    (x | (x >> 8)) & PIN_MASK
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    reset_values: ResetValues,
    variant: Variant,
    /// Level driven from outside on each pin, and by an alternate-function
    /// peripheral on each pin. **Not guest state**: what is driving a pin from
    /// outside is the other device's business and it will drive it again
    /// (`ROADMAP.md` §4.5).
    ///
    /// Atomics rather than a lock: a pin level is one bit, it is read on every
    /// register access, and a device asserting a pin from inside a write the
    /// port itself issued must not have to enter the port's critical section
    /// to do it.
    pads: Pads,
    /// The sixteen pin outputs, connected at realize time.
    out: Mutex<[Option<WireSource>; PINS as usize]>,
    /// One bit per pin whose output is on a net that resolves itself — the
    /// pins [`Registers::pin_levels`] has to ask `out` about. Derived from
    /// `out` and written with it, under its lock; a wire's mode never changes
    /// once it is built.
    resolved: AtomicU32,
    /// This port's `RCC_AHB1ENR` and `RCC_AHB1RSTR` bits, as a board's wires
    /// deliver them.
    gate: ClockGate,
}

/// What is arriving on the pins from outside the port.
#[derive(Debug, Default)]
struct Pads {
    /// One bit per pin: the level an external driver is holding it at.
    external: AtomicU32,
    /// One bit per pin: the level the alternate-function peripheral is
    /// driving.
    alternate: AtomicU32,
    /// One bit per pin an embedder has taken hold of with
    /// [`Gpio::set_external`]: something outside the chip is driving that
    /// pin hard, at the level `external` holds. A level that arrives on an
    /// `in{n}` wire does not set it; a board's wires describe their own
    /// drivers.
    held: AtomicU32,
    /// One bit per pin whose `in{n}` is wired from a net of its own — one
    /// that does not also carry this port's `p{n}`. Where `IDR` reads that
    /// `in{n}` (an input on a pin whose `p{n}` net does not resolve itself),
    /// `p{n}` presents the same level, so the `SYSCFG`/`EXTI` mux tapping
    /// `p{n}` sees every edge `IDR` does. Derived from the wiring, never
    /// state.
    follow: AtomicU32,
    /// One bit per pin with an `in{n}` wired from anything at all: a pin
    /// something outside the port can drive. A pin with neither this nor
    /// `held` is driven by nobody but the port, so where the port lets go
    /// of it `IDR` reads its `PUPDR` resistor. Derived from the wiring,
    /// never state.
    wired: AtomicU32,
}

impl Pads {
    fn get(&self, kind: PadKind) -> u32 {
        match kind {
            PadKind::External => self.external.load(Ordering::Acquire),
            PadKind::Alternate => self.alternate.load(Ordering::Acquire),
        }
    }

    fn set(&self, kind: PadKind, n: u32, high: bool) {
        let slot = match kind {
            PadKind::External => &self.external,
            PadKind::Alternate => &self.alternate,
        };
        let bit = 1u32 << n;
        if high {
            slot.fetch_or(bit, Ordering::Release);
        } else {
            slot.fetch_and(!bit, Ordering::Release);
        }
    }
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.field("reset", &self.reset_values).finish()
    }
}

impl Registers {
    /// What `IDR` reads: the level each **pad** is at.
    ///
    /// RM0090 §8.3.10 is unambiguous that this is the pin and not the port's
    /// intention — "the data present on the I/O pin are sampled into the input
    /// data register every AHB1 clock cycle" — so where the pin is on a net
    /// that resolves itself ([`NetMode::Resolved`]), that net's level is the
    /// answer, whatever this port is driving. An open-drain output with a one in
    /// `ODR` therefore reads back whatever *somebody else* is doing to the line,
    /// which is how every wired-AND bus is sensed and how a keypad column is
    /// read.
    ///
    /// A pin whose net is [`NetMode::PerSink`], or that is not wired at all,
    /// keeps the older rule — `ODR`, the alternate function, or the `in{n}` pad
    /// — because such a net has no resolved level to report and every board in
    /// the tree predating tri-state depends on it. Where no `in{n}` is wired
    /// and no embedder holds the pin, though, nothing outside drives it, and a
    /// pin the port is not driving reads its pull resistor instead.
    ///
    /// Analogue mode reads zero either way: §8.3.12 disconnects the Schmitt
    /// trigger, and "read access to the input data register gets the value 0".
    ///
    /// # How it is computed
    ///
    /// Sixteen pins at once for the older rule, which is three masks of
    /// `MODER` ([`mode_mask`]) selecting between three words, and then one
    /// pin at a time for those on a resolved net — of which most boards have
    /// none, so an `IDR` read usually takes no lock but the caller's and asks
    /// no wire anything. `resolved` says which pins those are without taking
    /// `out`; a pin it names is still asked through `out`, under its lock, by
    /// the same test as before.
    fn pin_levels(&self, state: &State) -> u32 {
        let external = self.pads.get(PadKind::External);
        let alternate = self.pads.get(PadKind::Alternate);
        let output = mode_mask(state.moder, MODE_OUTPUT);
        let function = mode_mask(state.moder, MODE_ALTERNATE);
        let analog = mode_mask(state.moder, MODE_ANALOG);
        // Input: the pin is whatever the outside world has it at.
        let input = !(output | function | analog) & PIN_MASK;
        // A pin nothing outside the port can drive — no `in{n}` wired, no
        // embedder's hand on it — is held only by the pad's own resistor
        // wherever the port is not driving it (RM0090 §8.3.1's "input
        // pull-up"/"input pull-down" modes, §8.3.10 and Figure 26; RM0033
        // and RM0351 §8.3 say the same). So it reads its pull: one with a
        // pull-up, zero with a pull-down, and zero, as always, with none.
        let nobody = !(self.pads.held.load(Ordering::Acquire)
            | self.pads.wired.load(Ordering::Acquire))
            & PIN_MASK;
        let pull_up = mode_mask(state.pupdr, PUPD_UP) & nobody;
        let pull_down = mode_mask(state.pupdr, PUPD_DOWN) & nobody;
        let external = external | (pull_up & input);
        // An open-drain stage asked for a one lets go, and on such a pin the
        // resistor is all that is left. With no resistor the older rule
        // stands (it reads the one it was asked for).
        let released = state.otyper & ((state.odr & output) | (alternate & function));
        let mut levels = ((state.odr & output) | (alternate & function)) & !(released & pull_down);
        levels |= external & input;
        let mut resolved = self.resolved.load(Ordering::Relaxed) & !analog;
        if resolved != 0 {
            // Rank WIRE nests under rank DEVICE, which the caller holds;
            // nothing outward is called from here, only atomics are read.
            let out = self.out.lock();
            while resolved != 0 {
                let n = resolved.trailing_zeros();
                resolved &= resolved - 1;
                let level = out[n as usize]
                    .as_ref()
                    .filter(|source| source.wire().mode().is_resolved())
                    .map(WireSource::net_level);
                if let Some(level) = level {
                    let bit = 1u32 << n;
                    levels = (levels & !bit) | if level.is_high() { bit } else { 0 };
                }
            }
        }
        levels
    }

    /// What each pad presents to its net, one [`Drive`] per pin.
    ///
    /// Where `IDR` reads a pin's `in{n}` — input mode, on a `p{n}` that is
    /// not on a resolved net — the pad presents that level as a strong drive,
    /// as it does for a pin held by [`Gpio::set_external`]. The input stage
    /// in RM0090 §8.3 (Figure 26; RM0351 §8.3 on the L4) is one Schmitt
    /// trigger feeding both the input data register and the
    /// alternate-function/EXTI input, so whatever taps `p{n}` (the
    /// `SYSCFG_EXTICR` mux, RM0090 §9.2.3 and §12.2.5, RM0351 §9.2 and §14)
    /// has to see the level `IDR` reads, at the moment `IDR` changes. A pin
    /// on a resolved net already shares one level between its `IDR` and
    /// everything on the net, and an output pin's `IDR` reads what the port
    /// drives; neither follows `in{n}`.
    fn pin_drives(&self, state: &State) -> [Drive; PINS as usize] {
        let alternate = self.pads.get(PadKind::Alternate);
        let external = self.pads.get(PadKind::External);
        let input = mode_mask(state.moder, MODE_INPUT);
        let follow = self.pads.follow.load(Ordering::Acquire)
            & !self.resolved.load(Ordering::Acquire)
            & input;
        let held = self.pads.held.load(Ordering::Acquire) | follow;
        let mut out = [Drive::HiZ; PINS as usize];
        for (n, slot) in out.iter_mut().enumerate() {
            let bit = 1u32 << n;
            let hand = (held & bit != 0).then(|| Level::from_bool(external & bit != 0));
            *slot = state.pad_drive(n as u32, alternate, hand);
        }
        out
    }

    /// Drive the pin outputs to whatever the port now says.
    ///
    /// Called with **no lock held**: a sink is free to call back into this
    /// device, and the re-entrancy contract is that outward calls happen after
    /// the critical section rather than inside it (`CLAUDE.md`, "Concurrency").
    fn refresh_pins(&self) {
        let drives = {
            let state = self.state.lock();
            self.pin_drives(&state)
        };
        let sources: Vec<Option<WireSource>> = self.out.lock().clone().into_iter().collect();
        for (n, source) in sources.iter().enumerate() {
            let Some(source) = source else { continue };
            source.drive(drives[n]);
        }
    }

    /// Whether pin `n`'s configuration is frozen by `LCKR`.
    fn is_locked(state: &State, n: u32) -> bool {
        state.locked && state.lckr & (1 << n) != 0
    }

    /// Apply `value` to a two-bits-per-pin configuration register, leaving
    /// locked pins alone.
    fn write_paired(state: &State, old: u32, value: u32) -> u32 {
        let mut out = value;
        for n in 0..PINS {
            if Registers::is_locked(state, n) {
                let mask = 0b11 << (n * 2);
                out = (out & !mask) | (old & mask);
            }
        }
        out
    }

    /// The same for a one-bit-per-pin register.
    fn write_single(state: &State, old: u32, value: u32) -> u32 {
        let mut out = value & 0xffff;
        for n in 0..PINS {
            if Registers::is_locked(state, n) {
                let mask = 1 << n;
                out = (out & !mask) | (old & mask);
            }
        }
        out
    }

    /// The same for one of the two four-bits-per-pin alternate-function
    /// registers. `half` is 0 for pins 0–7 and 1 for pins 8–15.
    fn write_afr(state: &State, old: u32, value: u32, half: u32) -> u32 {
        let mut out = value;
        for slot in 0..8u32 {
            let n = half * 8 + slot;
            if Registers::is_locked(state, n) {
                let mask = 0xf << (slot * 4);
                out = (out & !mask) | (old & mask);
            }
        }
        out
    }

    /// `LCKR`'s three-write key sequence, then a read (RM0090 §8.4.8).
    ///
    /// Any write that does not continue the sequence abandons it. That is what
    /// makes the lock hard to arm by accident and easy to fail to arm on
    /// purpose.
    fn write_lckr(state: &mut State, value: u32) {
        if state.locked {
            return;
        }
        let mask = value & LCK_MASK;
        let key = value & LCKK != 0;
        state.lock_step = match (state.lock_step, key) {
            // Write 1: LCKK set.
            (None, true) => Some((1, mask)),
            // Write 2: LCKK clear, same mask.
            (Some((1, m)), false) if m == mask => Some((2, mask)),
            // Write 3: LCKK set, same mask. The next *read* commits it.
            (Some((2, m)), true) if m == mask => Some((3, mask)),
            // Anything else restarts, or gives up.
            (_, true) => Some((1, mask)),
            (_, false) => None,
        };
        // Only the mask is kept: `LCKK` reads back the *lock*, not the last
        // thing written to it, so a half-finished sequence never looks armed.
        state.lckr = mask;
    }

    /// Reading `LCKR` after the third write is what commits the lock.
    fn read_lckr(state: &mut State, debug: bool) -> u32 {
        // The read is the fourth step of the sequence and the one that
        // commits. A *debug* read must not: it would arm a lock nobody asked
        // for (`ROADMAP.md` §15, invariant 5).
        if !debug
            && !state.locked
            && let Some((3, mask)) = state.lock_step
        {
            state.locked = true;
            state.lckr = mask;
            state.lock_step = None;
        }
        state.lckr | if state.locked { LCKK } else { 0 }
    }

    /// Read one register. Returns the value and whether a pin level may have
    /// moved.
    fn read_register(&self, offset: u64, debug: bool) -> (u32, bool) {
        let mut state = self.state.lock();
        let value = match offset {
            0x00 => state.moder,
            0x04 => state.otyper,
            0x08 => state.ospeedr,
            0x0c => state.pupdr,
            // IDR is the pins themselves, not `ODR`: a pin shorted low reads
            // low however hard the port drives it high. Read-only, and it
            // clears nothing, so a debug read of it is free.
            0x10 => self.pin_levels(&state),
            0x14 => state.odr,
            // "These bits are write-only and can be accessed in word, half-word
            // or byte mode. A read to these bits returns the value 0x0000."
            0x18 => 0,
            0x1c => Registers::read_lckr(&mut state, debug),
            0x20 => state.afr[0],
            0x24 => state.afr[1],
            // `BRR` is write-only and reads zero, like `BSRR`.
            0x28 if self.variant.has_brr() => 0,
            0x2c if self.variant == Variant::U5 => state.hslvr,
            0x2c if self.variant == Variant::L4 => state.ascr,
            0x30 if self.variant == Variant::U5 => state.seccfgr,
            _ => 0,
        };
        // The only read with a side effect is `LCKR`'s commit, and it changes
        // no pin.
        (value, false)
    }

    /// Write one register. Returns whether a pin level may have moved.
    fn write_register(&self, offset: u64, value: u32) -> bool {
        let mut state = self.state.lock();
        match offset {
            0x00 => state.moder = Registers::write_paired(&state, state.moder, value),
            0x04 => state.otyper = Registers::write_single(&state, state.otyper, value),
            0x08 => state.ospeedr = Registers::write_paired(&state, state.ospeedr, value),
            0x0c => state.pupdr = Registers::write_paired(&state, state.pupdr, value),
            // IDR is read-only.
            0x10 => return false,
            0x14 => state.odr = value & 0xffff,
            0x18 => {
                // The atomic set/reset register. Reset first, then set, so a
                // write naming a pin in both halves leaves it set — "if both
                // BSx and BRx are set, the BSx bit has priority" (§8.4.7).
                let odr = (state.odr & !(value >> 16)) | (value & 0xffff);
                state.odr = odr & 0xffff;
            }
            0x1c => Registers::write_lckr(&mut state, value),
            0x20 => state.afr[0] = Registers::write_afr(&state, state.afr[0], value, 0),
            0x24 => state.afr[1] = Registers::write_afr(&state, state.afr[1], value, 1),
            // `BRR`: `BSRR`'s reset half on its own (RM0456, `GPIOx_BRR`;
            // RM0434 §10.5.11).
            0x28 if self.variant.has_brr() => state.odr &= !(value & 0xffff),
            0x2c if self.variant == Variant::U5 => {
                state.hslvr = value & 0xffff;
                return false;
            }
            0x30 if self.variant == Variant::U5 => {
                state.seccfgr = value & 0xffff;
                return false;
            }
            // `ASCR`: sixteen `ASCy` bits, stored. No pin moves.
            0x2c if self.variant == Variant::L4 => {
                state.ascr = value & 0xffff;
                return false;
            }
            _ => return false,
        }
        true
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // This port's `RCC_AHB1RSTR` bit: the configuration registers go back
        // to their reset values, `LCKR`'s lock included, exactly as at
        // `Device::reset` — and the pads follow them, because a port reset to
        // all-input is a port that has let go of its pins. The *pad* levels
        // arriving from outside are untouched, for the reason `Device::reset`
        // gives: they are other devices' state.
        *self.state.lock() = State::reset(&self.reset_values);
        self.refresh_pins();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if !self.gate.live() {
            // No `RCC_AHB1ENR` bit, or this port's `GPIOxRST` standing: the
            // block is not readable and the value that comes back is zero
            // ([`gate`](super::gate)), `IDR` included — there is no AHB1 clock
            // to sample the pins into it with. A debug read sees the same
            // nothing, because that is what the bus itself returns.
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        let (value, moved) = self.read_register(offset & !3, attrs.debug);
        let bytes = value.to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        if moved {
            self.refresh_pins();
        }
        Ok(())
    }

    fn steady_read(&self, offset: u64, len: u64) -> bool {
        // Only `LCKR`'s read has a side effect (it commits the key
        // sequence); `IDR` follows pads other devices and the host drive,
        // which move at events and between runs.
        len == 4 && offset & !3 != 0x1c
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `BSRR` or `ODR` would move a pin, and one to
            // `LCKR` would advance the key sequence. Neither can be made
            // harmless, so it is refused rather than guessed at
            // (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: the write is lost, so `ODR` does not move and
            // neither does any pad. `LCKR`'s key sequence does not advance
            // either — an unclocked port has nothing to advance it with.
            return Ok(());
        }
        let value = u32::from_le_bytes([*a, *b, *c, *d]);
        if self.write_register(offset & !3, value) {
            self.refresh_pins();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // "The peripheral registers can be written in word, half-word or byte
        // mode" is true of `BSRR` and `ODR` alone, and a narrow access to the
        // rest is an implementation-defined mess nobody's firmware does.
        // One width, aligned, is the honest model.
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 GPIO port.
#[derive(Debug)]
pub struct Gpio {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The input pins the machine layer has taken. The device keeps the strong
    /// reference: a net holds its sinks weakly, so a pin nothing else kept
    /// alive would die on handover and the wire would deliver to nothing.
    pins: Mutex<Vec<Arc<PadPin>>>,
}

impl Gpio {
    /// Validate `props` and build the port.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Gpio> {
        let mut r = props.reader();
        let moder = r.or_range("moder-reset", 0u64, 0..=u64::from(u32::MAX))? as u32;
        let ospeedr = r.or_range("ospeedr-reset", 0u64, 0..=u64::from(u32::MAX))? as u32;
        let pupdr = r.or_range("pupdr-reset", 0u64, 0..=u64::from(u32::MAX))? as u32;
        let variant = match r.or_enum("variant", "f4", &["f4", "l4", "u5", "wb"])? {
            "l4" => Variant::L4,
            "u5" => Variant::U5,
            "wb" => Variant::Wb,
            _ => Variant::F4,
        };
        r.finish()?;
        Ok(Gpio::with_variant(
            ResetValues {
                moder,
                ospeedr,
                pupdr,
            },
            variant,
        ))
    }

    /// Build an `f4` port with the given reset values — the route a test
    /// takes.
    #[must_use]
    pub fn with_reset(reset_values: ResetValues) -> Gpio {
        Gpio::with_variant(reset_values, Variant::F4)
    }

    /// Build a port of either register file with the given reset values.
    #[must_use]
    pub fn with_variant(reset_values: ResetValues, variant: Variant) -> Gpio {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(&reset_values)),
            reset_values,
            variant,
            pads: Pads::default(),
            out: Mutex::with_rank(LockRank::WIRE, [const { None }; PINS as usize]),
            resolved: AtomicU32::new(0),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "gpio",
            variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Gpio {
            regs,
            region,
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        }
    }

    /// Which register file this port has.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.regs.variant
    }

    /// What each pin is at, one bit per pin.
    #[must_use]
    pub fn pin_levels(&self) -> u32 {
        let state = self.regs.state.lock();
        self.regs.pin_levels(&state)
    }

    /// Drive pin `n` from outside the port.
    ///
    /// Ignored where `MODER` has made the pin an output — a port driving a pin
    /// wins over whatever is on the other end of it, which is what a short
    /// circuit is and what this model does not have.
    ///
    /// From the first call on, the pin's own wire (`p{n}`) carries this level
    /// as a strong drive wherever the port is not driving the pin itself, so
    /// it overrules a pull resistor there as it does in `IDR`. This is the
    /// one call an embedder needs for a button or an interrupt line: what
    /// the board wires to `p{n}` follows it. (A level arriving on an `in{n}`
    /// wire reaches `p{n}` too, but only on an input pin whose `p{n}` net
    /// does not resolve itself — the case where `IDR` reads it.)
    pub fn set_external(&self, n: u32, level: bool) {
        if n >= PINS {
            return;
        }
        self.regs.pads.held.fetch_or(1 << n, Ordering::Release);
        self.regs.pads.set(PadKind::External, n, level);
        self.regs.refresh_pins();
    }

    /// Work out which pins' `p{n}` follows their `in{n}`: those with an
    /// `in{n}` wire, none of whose nets also carries `p{n}`.
    ///
    /// A net that carries both is one copper trace seen from both ends, and
    /// the port presenting what it reads back from that trace would latch its
    /// own level: the keypad and button arrangement, which shares one
    /// resolved net between `p{n}`, `in{n}` and the mux already, is that.
    /// Called whenever the wiring changes, with no lock held.
    fn update_follow(&self) {
        let pins = self.pins.lock();
        // Rank WIRE nests under rank DEVICE, which `pins` is.
        let out = self.regs.out.lock();
        let mut wired = 0u32;
        let mut looped = 0u32;
        for pin in pins.iter().filter(|p| p.kind == PadKind::External) {
            let bit = 1u32 << pin.pin;
            if pin.inputs.sources().is_empty() {
                continue;
            }
            wired |= bit;
            let own = out[pin.pin as usize].as_ref().map(WireSource::id);
            if own.is_some_and(|id| pin.inputs.contains(id)) {
                looped |= bit;
            }
        }
        self.regs
            .pads
            .follow
            .store(wired & !looped, Ordering::Release);
        self.regs.pads.wired.store(wired, Ordering::Release);
    }

    /// Drive pin `n`'s alternate function.
    pub fn set_alternate(&self, n: u32, level: bool) {
        if n >= PINS {
            return;
        }
        self.regs.pads.set(PadKind::Alternate, n, level);
        self.regs.refresh_pins();
    }

    /// The alternate-function number `AFR` selects for pin `n`, 0–15.
    ///
    /// Stored and reported; nothing in this model routes on it. See the module
    /// documentation.
    #[must_use]
    pub fn alternate_function(&self, n: u32) -> u8 {
        if n >= PINS {
            return 0;
        }
        let state = self.regs.state.lock();
        let (half, slot) = if n < 8 { (0, n) } else { (1, n - 8) };
        ((state.afr[half] >> (slot * 4)) & 0xf) as u8
    }
}

impl Device for Gpio {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the region.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds of reset on an STM32 pull the port's reset, and it is what
        // clears `LCKR` — the lock is documented to survive everything else.
        // The *pad* levels are untouched: what is driving a pin from outside is
        // the other device's state, and inventing a level for an input is how
        // four chips got their reset wrong last week.
        *self.regs.state.lock() = State::reset(&self.regs.reset_values);
        self.regs.refresh_pins();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for value in [
            state.moder,
            state.otyper,
            state.ospeedr,
            state.pupdr,
            state.odr,
            state.lckr,
            state.afr[0],
            state.afr[1],
        ] {
            w.write_u32(value)?;
        }
        match state.lock_step {
            None => w.write_u8(0)?,
            Some((step, mask)) => {
                w.write_u8(step)?;
                w.write_u32(mask)?;
            }
        }
        w.write_bool(state.locked)?;
        // The `u5` registers follow, and only on a `u5`: the variant is a
        // construction property both ends agree on, so an `f4` snapshot keeps
        // the encoding it always had.
        if self.regs.variant == Variant::U5 {
            w.write_u32(state.hslvr)?;
            w.write_u32(state.seccfgr)?;
        }
        // And the `l4`'s one, on an `l4` alone, for the same reason.
        if self.regs.variant == Variant::L4 {
            w.write_u32(state.ascr)?;
        }
        Ok(())
        // The pad levels are deliberately absent: they are the levels *other*
        // devices are driving, and each will restore its own and drive them
        // again (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::reset(&self.regs.reset_values);
        state.moder = r.read_u32()?;
        state.otyper = r.read_u32()?;
        state.ospeedr = r.read_u32()?;
        state.pupdr = r.read_u32()?;
        state.odr = r.read_u32()?;
        state.lckr = r.read_u32()?;
        state.afr[0] = r.read_u32()?;
        state.afr[1] = r.read_u32()?;
        let step = r.read_u8()?;
        state.lock_step = match step {
            0 => None,
            1..=3 => Some((step, r.read_u32()?)),
            other => {
                return Err(Error::State(format!(
                    "snapshot is at step {other} of a three-write lock sequence"
                )));
            }
        };
        state.locked = r.read_bool()?;
        if self.regs.variant == Variant::U5 {
            state.hslvr = r.read_u32()? & 0xffff;
            state.seccfgr = r.read_u32()? & 0xffff;
        }
        if self.regs.variant == Variant::L4 {
            state.ascr = r.read_u32()? & 0xffff;
        }
        *self.regs.state.lock() = state;
        self.regs.refresh_pins();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let n = port_index(port, "p", PINS).ok_or_else(|| Error::Config {
            at: port.to_string(),
            message: format!("a GPIO port drives `p0`…`p{}`", PINS - 1),
        })?;
        {
            let resolved = source.wire().mode().is_resolved();
            let mut out = self.regs.out.lock();
            out[n as usize] = Some(source);
            if resolved {
                self.regs.resolved.fetch_or(1 << n, Ordering::Relaxed);
            } else {
                self.regs.resolved.fetch_and(!(1 << n), Ordering::Relaxed);
            }
        }
        self.update_follow();
        self.regs.refresh_pins();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port_index(port, "p", PINS).is_some() {
            self.regs.refresh_pins();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = gate::sink(&self.regs, port, sources) {
            return Some(pin);
        }
        let (n, kind) = match port_index(port, "in", PINS) {
            Some(n) => (n, PadKind::External),
            None => (port_index(port, "af", PINS)?, PadKind::Alternate),
        };
        let pin = Arc::new(PadPin::new(Arc::clone(&self.regs), n, kind, sources));
        self.pins.lock().push(Arc::clone(&pin));
        if kind == PadKind::External {
            self.update_follow();
        }
        Some(SinkPin { sink: pin, line: n })
    }
}

impl Instance for Gpio {}

/// The `st.gpio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 GPIO port: MODER/OTYPER/OSPEEDR/PUPDR, IDR/ODR, the atomic BSRR, LCKR and AFR",
    properties: &[
        PropertySpec {
            name: "moder-reset",
            kind: ValueKind::Uint,
            required: false,
            summary: "MODER's reset value (0xa8000000 for GPIOA, 0x280 for GPIOB, else 0)",
        },
        PropertySpec {
            name: "ospeedr-reset",
            kind: ValueKind::Uint,
            required: false,
            summary: "OSPEEDR's reset value (0xc0 for GPIOB, else 0)",
        },
        PropertySpec {
            name: "pupdr-reset",
            kind: ValueKind::Uint,
            required: false,
            summary: "PUPDR's reset value (0x64000000 for GPIOA, 0x100 for GPIOB, else 0)",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "register file: f4 (default, to AFRH), u5 (adds BRR, HSLVR, SECCFGR), wb \
                      (adds BRR) or l4 (adds BRR, ASCR)",
        },
    ],
    construct: |props| Ok(Box::new(Gpio::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpio::new(props)?)))
}

/// What the validator should know about `st.gpio`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("moder-reset", ValueKind::Uint).range(0, u64::from(u32::MAX)))
        .prop(PropSchema::new("ospeedr-reset", ValueKind::Uint).range(0, u64::from(u32::MAX)))
        .prop(PropSchema::new("pupdr-reset", ValueKind::Uint).range(0, u64::from(u32::MAX)))
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["f4", "l4", "u5", "wb"]))
        .region("")
        .region("regs")
        // `p{n}` is the pin; `in{n}` is what drives it from outside when the
        // port does not; `af{n}` is the peripheral the mux selects.
        .port_bank("p", PortDir::Out, PINS)
        .port_bank("in", PortDir::In, PINS)
        .port_bank("af", PortDir::In, PINS);
    // This port's `RCC_AHB1ENR` and `RCC_AHB1RSTR` bits.
    gate::ports(schema)
}

// ---------------------------------------------------------------------------
// Input pins
// ---------------------------------------------------------------------------

/// Which of a pin's two inputs a [`PadPin`] drives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PadKind {
    /// Whatever is on the other end of the pin.
    External,
    /// The peripheral `MODER`'s alternate-function mode selects.
    Alternate,
}

/// One of a port's input pins, as something a wire can drive.
///
/// Keeps a [`FanIn`] and wire-ORs its sources, because a wire hands each sink
/// the level of the *driver that changed* rather than the resolved level of
/// the net (§4.3).
///
/// It holds the register block, not the [`Gpio`]: the port owns the pin, and a
/// pin that owned the port back would be a reference cycle nothing could drop.
#[derive(Debug)]
pub struct PadPin {
    regs: Arc<Registers>,
    pin: u32,
    kind: PadKind,
    inputs: FanIn,
    resolve: Resolve,
}

impl PadPin {
    fn new(regs: Arc<Registers>, pin: u32, kind: PadKind, sources: &[WireId]) -> PadPin {
        PadPin {
            regs,
            pin,
            kind,
            inputs: FanIn::new(sources),
            resolve: Resolve::Or,
        }
    }

    /// Which pin of the port this is.
    #[must_use]
    pub fn pin(&self) -> u32 {
        self.pin
    }

    /// The per-source levels currently seen.
    #[must_use]
    pub fn inputs(&self) -> &FanIn {
        &self.inputs
    }
}

impl WireSink for PadPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(self.resolve).is_high();
        // The pad bit first, in one atomic, and the outward call after it: a
        // sink is free to call back into this port.
        self.regs.pads.set(self.kind, self.pin, high);
        self.regs.refresh_pins();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mode_mask_names_exactly_the_pins_in_that_mode() {
        // `pin_levels` picks sixteen pins' sources with these masks where it
        // used to ask `State::mode` pin by pin; the two have to agree for
        // every `MODER`, so walk a generator over a few thousand of them.
        let mut state = State::reset(&ResetValues::default());
        let mut moder = 0xa800_0000u32;
        for _ in 0..4096 {
            state.moder = moder;
            for mode in 0..4 {
                let want = (0..PINS)
                    .filter(|n| state.mode(*n) == mode)
                    .fold(0, |mask, n| mask | 1 << n);
                assert_eq!(mode_mask(moder, mode), want, "{moder:#010x} mode {mode}");
            }
            moder = moder.wrapping_mul(0x9e37_79b9).wrapping_add(0x7f4a_7c15);
        }
    }
    use crate::core::props::Value;
    use crate::core::registry::Registry;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::wire::{Pull, Wire, WireIdAllocator};

    /// A port with every register at zero — the reset state of `GPIOC`
    /// upwards.
    fn port() -> Gpio {
        Gpio::with_reset(ResetValues::default())
    }

    fn peek(gpio: &Gpio, offset: u64) -> u32 {
        let mut word = [0u8; 4];
        gpio.regs
            .read(offset, &mut word, MemAttrs::DEFAULT)
            .expect("a word read is legal");
        u32::from_le_bytes(word)
    }

    fn peek_debug(gpio: &Gpio, offset: u64) -> u32 {
        let mut word = [0u8; 4];
        gpio.regs
            .read(offset, &mut word, MemAttrs::DEBUG)
            .expect("a word read is legal");
        u32::from_le_bytes(word)
    }

    fn poke(gpio: &Gpio, offset: u64, value: u32) {
        gpio.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
    }

    /// Make pin `n` a push-pull output.
    fn as_output(gpio: &Gpio, n: u32) {
        let moder = peek(gpio, 0x00) | (MODE_OUTPUT << (n * 2));
        poke(gpio, 0x00, moder);
    }

    #[test]
    fn bsrr_sets_and_resets_without_a_read_modify_write() {
        let gpio = port();
        as_output(&gpio, 5);
        as_output(&gpio, 7);
        as_output(&gpio, 9);
        // A write of `1 << n` sets pin n...
        poke(&gpio, 0x18, 1 << 5);
        assert_eq!(peek(&gpio, 0x14), 1 << 5, "ODR");
        // ...and `1 << (n + 16)` clears it, leaving every other pin alone.
        poke(&gpio, 0x18, 1 << 7);
        poke(&gpio, 0x18, 1 << (5 + 16));
        assert_eq!(peek(&gpio, 0x14), 1 << 7);
        // "If both BSx and BRx are set, the BSx bit has priority" — RM0090
        // §8.4.7. Reset first, then set, is what produces that.
        poke(&gpio, 0x18, (1 << 9) | (1 << (9 + 16)));
        assert_eq!(peek(&gpio, 0x14), (1 << 7) | (1 << 9));
        // And it reads as zero: "these bits are write-only".
        assert_eq!(peek(&gpio, 0x18), 0);
    }

    #[test]
    fn moder_decides_which_of_the_three_drives_a_pin() {
        let gpio = port();
        // Input: the pin is whatever the outside world has it at, and `ODR`
        // does not reach it.
        poke(&gpio, 0x14, 0xffff);
        gpio.set_external(3, true);
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3, "IDR follows the pad");
        gpio.set_external(3, false);
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 0, "not ODR");

        // Output: `ODR` drives it, and the outside world does not.
        as_output(&gpio, 3);
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3);
        gpio.set_external(3, false);
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3, "the port wins");

        // Alternate function: the peripheral drives it. This is how a USART
        // gets its transmit pin, and why firmware that forgets `MODER` sees
        // nothing come out.
        poke(&gpio, 0x00, MODE_ALTERNATE << (3 * 2));
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 0);
        gpio.set_alternate(3, true);
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3);

        // Analogue drives nothing either.
        poke(&gpio, 0x00, 0b11 << (3 * 2));
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 0);
    }

    #[test]
    fn a_pin_output_reaches_a_wire() {
        #[derive(Debug, Default)]
        struct Probe {
            level: crate::core::sync::AtomicU32,
        }
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.level.store(
                    u32::from(level.is_high()),
                    crate::core::sync::Ordering::Relaxed,
                );
            }
        }

        let gpio = port();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(&gpio, "p13", WireSource::new(wire, id)).expect("a port drives p13");
        assert!(
            Device::connect(&gpio, "p16", dummy_source()).is_err(),
            "a port is sixteen pins wide"
        );

        let level = || probe.level.load(crate::core::sync::Ordering::Relaxed);
        as_output(&gpio, 13);
        poke(&gpio, 0x18, 1 << 13);
        assert_eq!(level(), 1);
        poke(&gpio, 0x18, 1 << (13 + 16));
        assert_eq!(level(), 0);
    }

    /// A pin an embedder holds presents that level on its own wire, pull
    /// resistor or not.
    ///
    /// The wire is what a board runs to the `SYSCFG` mux ahead of the EXTI.
    /// An input with its pull-up on used to present the resistor alone, so a
    /// line the outside world pulled low stayed high there while `IDR` read
    /// low, and the falling edge an interrupt line exists to make never
    /// reached the EXTI.
    #[test]
    fn a_pin_held_from_outside_overrules_its_pull_on_the_wire() {
        #[derive(Debug, Default)]
        struct Probe {
            level: crate::core::sync::AtomicU32,
        }
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.level.store(
                    u32::from(level.is_high()),
                    crate::core::sync::Ordering::Relaxed,
                );
            }
        }

        let gpio = port();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(&gpio, "p11", WireSource::new(wire, id)).expect("a port drives p11");
        let level = || probe.level.load(crate::core::sync::Ordering::Relaxed);

        // Input (the reset mode of this fixture), pull-up on pin 11.
        poke(&gpio, 0x00, 0);
        poke(&gpio, 0x0c, 0b01 << (11 * 2));
        assert_eq!(level(), 1, "nobody holds the pin: the resistor has it");

        gpio.set_external(11, false);
        assert_eq!(peek(&gpio, 0x10) & (1 << 11), 0, "IDR reads the hand");
        assert_eq!(level(), 0, "and so does the wire");
        gpio.set_external(11, true);
        assert_eq!(level(), 1);
        gpio.set_external(11, false);
        assert_eq!(level(), 0);

        // The port driving the pin itself still wins.
        as_output(&gpio, 11);
        poke(&gpio, 0x18, 1 << 11);
        assert_eq!(level(), 1, "an output stage overrules the hand");
        // An analogue pin presents nothing.
        poke(&gpio, 0x18, 1 << (11 + 16));
        poke(&gpio, 0x00, 0b11 << (11 * 2));
        gpio.set_external(11, true);
        assert_eq!(level(), 0, "the analogue switch is open");
    }

    #[test]
    fn an_input_pin_reaches_idr_and_survives_the_handover() {
        let gpio = port();
        let src = WireId::new(1);
        let pin = Device::sink(&gpio, "in9", &[src]).expect("in9");
        assert_eq!(pin.line, 9);
        // A net holds its sinks weakly, so the port has to own this one.
        let weak = Arc::downgrade(&pin.sink);
        drop(pin);
        let alive = weak.upgrade().expect("the port still owns the pin");
        alive.set_level(src, 0, Level::High);
        assert_eq!(peek(&gpio, 0x10), 1 << 9);

        let af = Device::sink(&gpio, "af9", &[src]).expect("af9");
        af.sink.set_level(src, 0, Level::High);
        // Still an input pin, so the alternate function is not selected and
        // changes nothing about what `IDR` reads.
        assert_eq!(peek(&gpio, 0x10), 1 << 9);
        assert!(Device::sink(&gpio, "in16", &[src]).is_none());
        assert!(
            Device::sink(&gpio, "p0", &[src]).is_none(),
            "p0 is an output"
        );
    }

    #[test]
    fn the_lock_needs_its_whole_key_sequence() {
        let gpio = port();
        // Two writes and a read is not the sequence, so nothing locks.
        poke(&gpio, 0x1c, LCKK | 0x0001);
        poke(&gpio, 0x1c, 0x0001);
        assert_eq!(peek(&gpio, 0x1c) & LCKK, 0, "not committed yet");
        poke(&gpio, 0x00, 0xffff_ffff);
        assert_eq!(peek(&gpio, 0x00), 0xffff_ffff, "still writable");

        // The whole sequence: set, clear, set, read.
        poke(&gpio, 0x00, 0);
        poke(&gpio, 0x1c, LCKK | 0x0003);
        poke(&gpio, 0x1c, 0x0003);
        poke(&gpio, 0x1c, LCKK | 0x0003);
        assert_eq!(peek(&gpio, 0x1c) & LCKK, LCKK, "committed by the read");

        // Pins 0 and 1 are frozen; everything above them is not.
        poke(&gpio, 0x00, 0xffff_ffff);
        assert_eq!(
            peek(&gpio, 0x00),
            0xffff_fff0,
            "the locked pins kept their MODER bits"
        );
        poke(&gpio, 0x04, 0xffff);
        assert_eq!(peek(&gpio, 0x04), 0xfffc);
        poke(&gpio, 0x20, 0xffff_ffff);
        assert_eq!(peek(&gpio, 0x20), 0xffff_ff00);
        // `ODR` is not a configuration register and is never locked.
        poke(&gpio, 0x14, 0xffff);
        assert_eq!(peek(&gpio, 0x14), 0xffff);

        // "This register is used to lock the configuration of the port bits
        // when a correct write sequence is applied… until the next MCU reset."
        Device::reset(&gpio, ResetKind::Cold);
        poke(&gpio, 0x00, 0xffff_ffff);
        assert_eq!(peek(&gpio, 0x00), 0xffff_ffff);
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let gpio = port();
        // Invariant 5. `LCKR`'s commit is the port's one read side effect, and
        // a debug read must not perform it.
        poke(&gpio, 0x1c, LCKK | 0x0001);
        poke(&gpio, 0x1c, 0x0001);
        poke(&gpio, 0x1c, LCKK | 0x0001);
        assert_eq!(peek_debug(&gpio, 0x1c) & LCKK, 0, "not committed by a peek");
        assert_eq!(peek(&gpio, 0x1c) & LCKK, LCKK, "committed by a real read");

        // A debug write to `BSRR` would move a pin and one to `LCKR` would
        // advance the sequence, so it is refused rather than guessed at.
        let gpio = port();
        assert_eq!(
            gpio.regs.write(0x18, &1u32.to_le_bytes(), MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(peek(&gpio, 0x14), 0);
    }

    #[test]
    fn a_reset_restores_the_ports_own_values_and_not_its_neighbours() {
        // `GPIOA` comes up with PA13–PA15 in alternate function for the debug
        // port; every port above B comes up all-input (RM0090 §8.4.1).
        let porta = Gpio::with_reset(ResetValues {
            moder: 0xa800_0000,
            ospeedr: 0,
            pupdr: 0x6400_0000,
        });
        assert_eq!(peek(&porta, 0x00), 0xa800_0000);
        assert_eq!(peek(&porta, 0x0c), 0x6400_0000);
        poke(&porta, 0x00, 0);
        Device::reset(&porta, ResetKind::Warm);
        assert_eq!(peek(&porta, 0x00), 0xa800_0000);
    }

    #[test]
    fn a_reset_does_not_invent_a_level_for_an_input_pin() {
        let gpio = port();
        gpio.set_external(4, true);
        Device::reset(&gpio, ResetKind::Cold);
        assert_eq!(
            peek(&gpio, 0x10) & (1 << 4),
            1 << 4,
            "whatever is driving a pin is still driving it"
        );
    }

    // -- the clock gate ----------------------------------------------------

    #[test]
    fn a_port_whose_clock_is_disabled_reads_as_zero_and_keeps_its_pins() {
        // GitHub issue #14, and what `gate` exists for: with this port's
        // `RCC_AHB1ENR` bit clear the block is not readable — every register
        // answers zero — and a write to it is not effective, which is the
        // firmware bug that looks like a port that will not configure.
        let gpio = port();
        let (wire, _other) = pin_on_a_resolved_net(&gpio, 5, Pull::Down);
        as_output(&gpio, 5);
        poke(&gpio, 0x18, 1 << 5);
        assert_eq!(wire.resolve_net(), Level::High);

        let id = WireId::new(1);
        let pin = Device::sink(&gpio, gate::ENABLE_PIN, &[id]).expect("a port has `enable`");
        // Drawing the wire is the assertion that the clock is RCC's to give,
        // and an `xxENR` bit resets low.
        assert_eq!(peek(&gpio, 0x00), 0, "the whole block reads as zero");
        assert_eq!(peek(&gpio, 0x14), 0, "ODR");
        assert_eq!(peek(&gpio, 0x10), 0, "IDR: nothing samples the pins now");
        assert_eq!(peek_debug(&gpio, 0x14), 0, "and so does a debug read");
        // The pad is a wire and not a register: it holds what the port was
        // driving when the clock went away.
        assert_eq!(wire.resolve_net(), Level::High, "the pad did not move");
        poke(&gpio, 0x18, 1 << (5 + 16));
        assert_eq!(
            wire.resolve_net(),
            Level::High,
            "and the write that would have moved it was not effective"
        );

        pin.sink.set_level(id, 0, Level::High);
        // The registers kept their values across the gating: removing a clock
        // is not a reset, and `GPIOxRST` is the pin that resets.
        assert_eq!(peek(&gpio, 0x14), 1 << 5);
        assert_eq!(peek(&gpio, 0x00), MODE_OUTPUT << (5 * 2));
        poke(&gpio, 0x18, 1 << (5 + 16));
        assert_eq!(wire.resolve_net(), Level::Low, "and the clock is back");
    }

    #[test]
    fn a_gated_port_still_lets_its_alternate_function_through() {
        // The `af{n}` input is the *other* peripheral's output crossing the
        // pad mux, and that peripheral has a gate of its own. A port whose
        // `GPIOxEN` is clear holds the configuration it was given, so the
        // alternate function keeps reaching the pin — which is what makes
        // clock-gating an already-configured port the harmless saving
        // firmware takes it for.
        let gpio = port();
        let (wire, _other) = pin_on_a_resolved_net(&gpio, 3, Pull::Down);
        poke(&gpio, 0x00, MODE_ALTERNATE << (3 * 2));
        let _enable = Device::sink(&gpio, gate::ENABLE_PIN, &[WireId::new(1)]);
        let src = WireId::new(2);
        let af = Device::sink(&gpio, "af3", &[src]).expect("af3");
        af.sink.set_level(src, 0, Level::High);
        assert_eq!(wire.resolve_net(), Level::High, "the mux is not clocked");
        assert_eq!(
            peek(&gpio, 0x10),
            0,
            "though `IDR` cannot be read to see it"
        );
    }

    #[test]
    fn an_unwired_enable_leaves_the_port_clocked() {
        // Every board written before the gate existed draws no `enable` wire,
        // and none of them may go deaf because this landed.
        let gpio = port();
        as_output(&gpio, 1);
        poke(&gpio, 0x18, 1 << 1);
        assert_eq!(peek(&gpio, 0x14), 1 << 1);
    }

    #[test]
    fn the_reset_pin_puts_the_register_file_back_and_lets_go_of_the_pins() {
        // This port's `RCC_AHB1RSTR` bit, as a level: the block is deaf while
        // it stands and comes back at its reset values when it is let go.
        let gpio = port();
        let (wire, _other) = pin_on_a_resolved_net(&gpio, 8, Pull::Down);
        as_output(&gpio, 8);
        poke(&gpio, 0x18, 1 << 8);
        assert_eq!(wire.resolve_net(), Level::High);

        let id = WireId::new(2);
        let pin = Device::sink(&gpio, gate::RESET_PIN, &[id]).expect("a port has `reset`");
        pin.sink.set_level(id, 0, Level::High);
        assert_eq!(peek(&gpio, 0x14), 0, "held in reset, the block is deaf");
        assert_eq!(
            wire.resolve_net(),
            Level::Low,
            "a port reset to all-input has let go of its pins"
        );
        poke(&gpio, 0x18, 1 << 8);
        pin.sink.set_level(id, 0, Level::Low);
        assert_eq!(peek(&gpio, 0x14), 0, "and what it kept is the reset value");
        assert_eq!(peek(&gpio, 0x00), 0, "MODER included");
    }

    #[test]
    fn only_a_full_word_is_a_legal_access() {
        let gpio = port();
        let mut byte = [0u8; 1];
        assert_eq!(
            gpio.regs.read(0x14, &mut byte, MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        assert_eq!(
            gpio.regs.constraints(),
            AccessConstraints::word(Width::U32, Endian::Little)
        );
    }

    #[test]
    fn the_alternate_function_nibble_reads_back() {
        let gpio = port();
        // AF7 on PA2 is USART2_TX on an STM32F407 (DS8626 Table 9).
        poke(&gpio, 0x20, 7 << (2 * 4));
        assert_eq!(gpio.alternate_function(2), 7);
        poke(&gpio, 0x24, 0xb << (5 * 4));
        assert_eq!(gpio.alternate_function(13), 0xb);
        assert_eq!(gpio.alternate_function(0), 0);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = port();
        as_output(&saved, 12);
        poke(&saved, 0x18, 1 << 12);
        poke(&saved, 0x04, 0x00f0);
        poke(&saved, 0x20, 0x0765_4321);
        poke(&saved, 0x1c, LCKK | 0x0001);
        poke(&saved, 0x1c, 0x0001);
        poke(&saved, 0x1c, LCKK | 0x0001);
        assert_eq!(peek(&saved, 0x1c) & LCKK, LCKK);

        let mut shape = MachineShape::new();
        shape.add_device("gpio", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();

        let restored = port();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();

        let before: Vec<u32> = (0..10).map(|i| peek_debug(&saved, i * 4)).collect();
        let after: Vec<u32> = (0..10).map(|i| peek_debug(&restored, i * 4)).collect();
        assert_eq!(before, after);
        // And the lock came across as a lock, not as a register value.
        poke(&restored, 0x00, 0xffff_ffff);
        assert_eq!(peek(&restored, 0x00), 0xffff_fffc);
    }

    fn u5_port() -> Gpio {
        Gpio::with_variant(ResetValues::default(), Variant::U5)
    }

    #[test]
    fn the_u5_brr_clears_pins_and_reads_zero() {
        let gpio = u5_port();
        assert_eq!(gpio.region.len(), REGISTER_BYTES_U5);
        poke(&gpio, 0x14, 0x00ff);
        poke(&gpio, 0x28, 0x0f0f_0011);
        assert_eq!(peek(&gpio, 0x14), 0x00ee, "only the low half is a pin mask");
        assert_eq!(peek(&gpio, 0x28), 0, "write-only");
    }

    #[test]
    fn the_u5_hslvr_and_seccfgr_store_and_survive_the_lock() {
        let gpio = u5_port();
        assert_eq!(peek(&gpio, 0x30), 0xffff, "every pin secure out of reset");
        assert_eq!(peek(&gpio, 0x2c), 0);
        poke(&gpio, 0x1c, LCKK | 0xffff);
        poke(&gpio, 0x1c, 0xffff);
        poke(&gpio, 0x1c, LCKK | 0xffff);
        assert_eq!(peek(&gpio, 0x1c) & LCKK, LCKK);
        poke(&gpio, 0x2c, 0x1_8001);
        poke(&gpio, 0x30, 0x00f0);
        assert_eq!(peek(&gpio, 0x2c), 0x8001);
        assert_eq!(peek(&gpio, 0x30), 0x00f0);
        Device::reset(&gpio, ResetKind::Cold);
        assert_eq!(peek(&gpio, 0x2c), 0);
        assert_eq!(peek(&gpio, 0x30), 0xffff);
    }

    #[test]
    fn an_f4_port_does_not_decode_the_u5_registers() {
        let gpio = port();
        assert_eq!(gpio.region.len(), REGISTER_BYTES);
        let props = Props::new().with("variant", Value::from("u5"));
        assert_eq!(Gpio::new(&props).unwrap().variant(), Variant::U5);
        assert!(Gpio::new(&Props::new().with("variant", Value::from("f7"))).is_err());
    }

    #[test]
    fn a_wb_port_has_brr_and_nothing_after_it() {
        // GPIOA of a WB55, with RM0434's reset values.
        let gpio = Gpio::new(
            &Props::new()
                .with("variant", Value::from("wb"))
                .with("moder-reset", Value::from(0xabff_ffffu64))
                .with("ospeedr-reset", Value::from(0x0c00_0000u64))
                .with("pupdr-reset", Value::from(0x6400_0000u64)),
        )
        .unwrap();
        assert_eq!(gpio.variant(), Variant::Wb);
        assert_eq!(gpio.region.len(), REGISTER_BYTES_WB);
        assert_eq!(peek(&gpio, 0x00), 0xabff_ffff);
        assert_eq!(peek(&gpio, 0x0c), 0x6400_0000);
        poke(&gpio, 0x14, 0x00ff);
        poke(&gpio, 0x28, 0x0003);
        assert_eq!(peek(&gpio, 0x14), 0x00fc, "BRR clears");
        assert_eq!(peek(&gpio, 0x28), 0, "write-only");
        // The snapshot is the f4's shape: BRR has no state.
        let mut shape = MachineShape::new();
        shape.add_device("gpio", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&gpio, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let restored = Gpio::with_variant(ResetValues::default(), Variant::Wb);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        for offset in (0..0x28).step_by(4) {
            assert_eq!(peek(&gpio, offset), peek(&restored, offset), "{offset:#x}");
        }
    }

    #[test]
    fn an_l4_port_has_brr_and_ascr_and_its_snapshot_round_trips() {
        // `GPIO_TypeDef` in `stm32l476xx.h`: BRR at 0x28, ASCR at 0x2C.
        let saved = Gpio::new(&Props::new().with("variant", Value::from("l4"))).unwrap();
        assert_eq!(saved.variant(), Variant::L4);
        assert_eq!(saved.region.len(), REGISTER_BYTES_L4);
        poke(&saved, 0x14, 0x00ff);
        poke(&saved, 0x28, 0x0003);
        assert_eq!(peek(&saved, 0x14), 0x00fc, "BRR clears");
        assert_eq!(peek(&saved, 0x28), 0, "write-only");
        assert_eq!(peek(&saved, 0x2c), 0, "ASCR resets to zero");
        // The lock does not freeze it, and only sixteen bits exist.
        poke(&saved, 0x1c, LCKK | 0xffff);
        poke(&saved, 0x1c, 0xffff);
        poke(&saved, 0x1c, LCKK | 0xffff);
        assert_eq!(peek(&saved, 0x1c) & LCKK, LCKK);
        poke(&saved, 0x2c, 0x1_8021);
        assert_eq!(peek(&saved, 0x2c), 0x8021);
        // A WB port has nothing there.
        let wb = Gpio::with_variant(ResetValues::default(), Variant::Wb);
        poke(&wb, 0x2c, 0xffff);
        assert_eq!(peek(&wb, 0x2c), 0);

        let mut shape = MachineShape::new();
        shape.add_device("gpio", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let restored = Gpio::with_variant(ResetValues::default(), Variant::L4);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        let before: Vec<u32> = (0..12).map(|i| peek_debug(&saved, i * 4)).collect();
        let after: Vec<u32> = (0..12).map(|i| peek_debug(&restored, i * 4)).collect();
        assert_eq!(before, after);
        assert_eq!(after[11], 0x8021);
        // A cold reset puts it back.
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(peek(&restored, 0x2c), 0);
    }

    #[test]
    fn a_u5_snapshot_round_trips_to_identical_state() {
        let saved = u5_port();
        poke(&saved, 0x2c, 0x0102);
        poke(&saved, 0x30, 0x0a0a);
        poke(&saved, 0x14, 0x0300);

        let mut shape = MachineShape::new();
        shape.add_device("gpio", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();

        let restored = u5_port();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();

        let before: Vec<u32> = (0..13).map(|i| peek_debug(&saved, i * 4)).collect();
        let after: Vec<u32> = (0..13).map(|i| peek_debug(&restored, i * 4)).collect();
        assert_eq!(before, after);
        assert_eq!(after[11], 0x0102);
    }

    #[test]
    fn a_property_this_class_does_not_know_is_a_typo() {
        let props = Props::new().with("moder-reset", Value::from(0xa800_0000u64));
        assert_eq!(peek(&Gpio::new(&props).unwrap(), 0x00), 0xa800_0000);
        let props = Props::new().with("moder_reset", Value::from(0u64));
        assert!(Gpio::new(&props).is_err());
    }

    #[test]
    fn the_class_is_registrable_and_constructs_through_the_registry() {
        let mut reg = Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err(), "twice is a collision");
        let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert_eq!(device.class().name, CLASS_NAME);
    }

    #[test]
    fn the_schema_and_the_device_agree_about_pins_and_regions() {
        let gpio = port();
        let schema = schema();
        let src = WireId::new(1);
        for n in [0u32, 15] {
            assert!(schema.port_named(&format!("p{n}")).is_some());
            assert!(schema.port_named(&format!("in{n}")).is_some());
            assert!(schema.port_named(&format!("af{n}")).is_some());
            assert!(Device::sink(&gpio, &format!("in{n}"), &[src]).is_some());
            assert!(Device::sink(&gpio, &format!("af{n}"), &[src]).is_some());
        }
        assert!(schema.port_named("p16").is_none());
        // And the two the clock gate brings.
        for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
            assert!(schema.port_named(pin).is_some());
            assert!(Device::sink(&gpio, pin, &[src]).is_some());
        }
        assert!(Device::region(&gpio, "").is_some());
        assert!(Device::region(&gpio, "regs").is_some());
        assert!(Device::region(&gpio, "pins").is_none());
    }

    /// A wire with one source, so a pin has something to drive.
    fn dummy_source() -> WireSource {
        let id = WireId::new(9);
        WireSource::new(Wire::builder().source(id).build_shared(), id)
    }

    // -- OTYPER, PUPDR and a net that resolves itself ----------------------

    /// A pin on a net that resolves itself, plus one other open-drain driver on
    /// the same net — the keypad column arrangement, in miniature.
    ///
    /// The port drives and senses through `p{n}` alone, which is what one pin of
    /// real silicon is.
    fn pin_on_a_resolved_net(gpio: &Gpio, n: u32, pull: Pull) -> (Arc<Wire>, WireSource) {
        let ids = WireIdAllocator::new();
        let port_id = ids.alloc();
        let other_id = ids.alloc();
        let wire = Wire::builder()
            .sources(&[port_id, other_id])
            .resolved(pull)
            .build_shared();
        Device::connect(
            gpio,
            &format!("p{n}"),
            WireSource::new(Arc::clone(&wire), port_id),
        )
        .expect("a port drives its pins");
        (Arc::clone(&wire), WireSource::new(wire, other_id))
    }

    /// Set pin `n`'s two `PUPDR` bits.
    fn set_pull(gpio: &Gpio, n: u32, bits: u32) {
        let pupdr = (peek(gpio, 0x0c) & !(0b11 << (n * 2))) | (bits << (n * 2));
        poke(gpio, 0x0c, pupdr);
    }

    /// Make pin `n`'s output stage open-drain.
    fn as_open_drain(gpio: &Gpio, n: u32) {
        poke(gpio, 0x04, peek(gpio, 0x04) | (1 << n));
    }

    #[test]
    fn an_input_with_a_pull_up_reads_high_when_nothing_drives_it() {
        // The defect this whole change exists for: before `PUPDR` was
        // load-bearing, a row pin configured input-with-pull-up read *low* with
        // nothing on the other end, so scanning firmware saw every key held.
        let gpio = port();
        let (_wire, other) = pin_on_a_resolved_net(&gpio, 4, Pull::None);
        set_pull(&gpio, 4, PUPD_UP);
        assert_eq!(
            peek(&gpio, 0x10) & (1 << 4),
            1 << 4,
            "IDR, through the pull-up"
        );
        // A switch to ground wins over the resistor, and letting go restores it.
        other.drive(Drive::Low);
        assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0);
        other.release();
        assert_eq!(peek(&gpio, 0x10) & (1 << 4), 1 << 4);
        // Pull-down, and the whole thing is upside down.
        set_pull(&gpio, 4, PUPD_DOWN);
        assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0);
        // No resistor at all: nothing holds the pin, and the net says so.
        set_pull(&gpio, 4, 0);
        assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0);
    }

    #[test]
    fn an_unwired_pin_reads_its_pull_resistor() {
        // #159. RM0090 §8.3.1 ("input pull-up", "input pull-down") and
        // §8.3.10/Figure 26: with nothing outside on the pin, the pad's own
        // resistor decides what IDR reads. Every register file has the same
        // pad.
        for variant in ["f4", "l4", "u5", "wb"] {
            let gpio = Gpio::new(&Props::new().with("variant", variant)).expect("a port");
            let idr = |n: u32| (peek(&gpio, 0x10) >> n) & 1;
            // Inputs (MODER 00), nothing wired to any pin.
            poke(&gpio, 0x00, 0);
            set_pull(&gpio, 2, PUPD_UP);
            set_pull(&gpio, 3, PUPD_DOWN);
            assert_eq!(idr(2), 1, "{variant}: input pull-up reads one");
            assert_eq!(idr(3), 0, "{variant}: input pull-down reads zero");
            assert_eq!(idr(5), 0, "{variant}: no pull reads zero, as before");
            assert_eq!(peek_debug(&gpio, 0x10) & (1 << 2), 1 << 2, "{variant}");

            // An open-drain output that let go of a one: the resistor again.
            as_output(&gpio, 3);
            as_open_drain(&gpio, 3);
            poke(&gpio, 0x18, 1 << 3);
            assert_eq!(idr(3), 0, "{variant}: released, pulled down");
            set_pull(&gpio, 3, PUPD_UP);
            assert_eq!(idr(3), 1, "{variant}: released, pulled up");
            set_pull(&gpio, 3, 0);
            assert_eq!(idr(3), 1, "{variant}: released, no pull: as before");
            set_pull(&gpio, 3, PUPD_DOWN);
            poke(&gpio, 0x18, 1 << (3 + 16));
            assert_eq!(idr(3), 0, "{variant}: the N-MOS holds it low");
            // A push-pull one overrules the resistor.
            poke(&gpio, 0x04, 0);
            poke(&gpio, 0x18, 1 << 3);
            assert_eq!(idr(3), 1, "{variant}: push-pull");

            // Analogue still reads zero, pull or not.
            poke(
                &gpio,
                0x00,
                (MODE_OUTPUT << (3 * 2)) | (MODE_ANALOG << (2 * 2)),
            );
            assert_eq!(idr(2), 0, "{variant}: analogue");
            poke(&gpio, 0x00, 0);

            // An embedder's hand on the pin overrules the resistor.
            gpio.set_external(2, false);
            assert_eq!(idr(2), 0, "{variant}: held low");
            gpio.set_external(2, true);
            assert_eq!(idr(2), 1, "{variant}: held high");

            // A pin with `in{n}` wired reads that wire, exactly as before,
            // pull-up or not.
            set_pull(&gpio, 6, PUPD_UP);
            assert_eq!(idr(6), 1);
            let src = WireId::new(1);
            let pin = Device::sink(&gpio, "in6", &[src]).expect("in6");
            assert_eq!(idr(6), 0, "{variant}: in6 is low and is the driver");
            pin.sink.set_level(src, 6, Level::High);
            assert_eq!(idr(6), 1);
            pin.sink.set_level(src, 6, Level::Low);
            assert_eq!(idr(6), 0);
        }
    }

    #[test]
    fn an_open_drain_output_lets_go_of_a_one_and_senses_the_line() {
        // RM0090 §8.3.10: with `OTYPER` set, "0 in the Output register
        // activates the N-MOS whereas a 1 in the Output register leaves the
        // port in Hi-Z". That is what makes a wired-AND bus, and what makes a
        // keypad row scan work.
        let gpio = port();
        let (wire, other) = pin_on_a_resolved_net(&gpio, 2, Pull::Up);
        as_output(&gpio, 2);
        as_open_drain(&gpio, 2);
        poke(&gpio, 0x18, 1 << 2);
        assert_eq!(
            wire.resolve_net(),
            Level::High,
            "the stage let go; the pull-up holds"
        );
        assert_eq!(peek(&gpio, 0x10) & (1 << 2), 1 << 2);
        // Somebody else pulling the line down is visible in IDR *even though*
        // this port is an output with a one in ODR. That read is the whole
        // point of an open-drain pin and was impossible before.
        other.drive(Drive::Low);
        assert_eq!(peek(&gpio, 0x10) & (1 << 2), 0);
        assert_eq!(
            peek(&gpio, 0x14) & (1 << 2),
            1 << 2,
            "ODR still reads back the one"
        );
        other.release();
        assert_eq!(peek(&gpio, 0x10) & (1 << 2), 1 << 2);
        // A zero in ODR turns the N-MOS on, and now the port holds the line.
        poke(&gpio, 0x18, 1 << (2 + 16));
        assert_eq!(wire.resolve_net(), Level::Low);
        assert_eq!(peek(&gpio, 0x10) & (1 << 2), 0);
        assert_eq!(wire.contention(), 0, "nobody ever fought for it");
    }

    #[test]
    fn a_push_pull_output_still_drives_both_rails() {
        let gpio = port();
        let (wire, _other) = pin_on_a_resolved_net(&gpio, 7, Pull::Down);
        as_output(&gpio, 7);
        set_pull(&gpio, 7, PUPD_DOWN);
        poke(&gpio, 0x18, 1 << 7);
        assert_eq!(
            wire.resolve_net(),
            Level::High,
            "a push-pull stage overrules every resistor beside it"
        );
        poke(&gpio, 0x18, 1 << (7 + 16));
        assert_eq!(wire.resolve_net(), Level::Low);
    }

    #[test]
    fn analogue_mode_disconnects_the_trigger_and_both_resistors() {
        // §8.3.12: in analogue mode the Schmitt trigger is deactivated, the
        // pull resistors are disabled, and "read access to the input data
        // register gets the value 0".
        let gpio = port();
        let (wire, other) = pin_on_a_resolved_net(&gpio, 11, Pull::Up);
        poke(&gpio, 0x00, 0b11 << (11 * 2));
        set_pull(&gpio, 11, PUPD_UP);
        assert_eq!(
            wire.drive_of(wire.sources()[0]),
            Some(Drive::HiZ),
            "the resistor is disconnected too"
        );
        other.drive(Drive::High);
        assert_eq!(
            peek(&gpio, 0x10) & (1 << 11),
            0,
            "IDR reads zero regardless"
        );
    }

    #[test]
    fn a_pin_on_an_ordinary_net_keeps_the_rule_it_always_had() {
        // Every board in the tree predates tri-state and wires `p{n}` to a
        // per-sink net. Nothing about those may move.
        let gpio = port();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let wire = Wire::builder().source(id).build_shared();
        Device::connect(&gpio, "p5", WireSource::new(Arc::clone(&wire), id)).expect("p5");
        as_output(&gpio, 5);
        set_pull(&gpio, 5, PUPD_DOWN);
        poke(&gpio, 0x18, 1 << 5);
        assert_eq!(
            peek(&gpio, 0x10) & (1 << 5),
            1 << 5,
            "IDR follows ODR, as it did before the net could resolve anything"
        );
        assert_eq!(wire.level_of(id), Some(Level::High));
        // And an input pin still follows `in{n}`.
        let gpio = port();
        let src = WireId::new(1);
        let pin = Device::sink(&gpio, "in3", &[src]).expect("in3");
        pin.sink.set_level(src, 3, Level::High);
        assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3);
    }

    // -- #116: an `in{n}` edge reaches whatever taps `p{n}` ----------------

    /// A sink that remembers the last level and counts rising edges, as the
    /// `SYSCFG` mux and the EXTI behind it would.
    #[derive(Debug, Default)]
    struct EdgeProbe {
        level: crate::core::sync::AtomicU32,
        rises: crate::core::sync::AtomicU32,
    }

    impl WireSink for EdgeProbe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            let high = u32::from(level.is_high());
            let was = self.level.swap(high, crate::core::sync::Ordering::Relaxed);
            if was == 0 && high == 1 {
                self.rises
                    .fetch_add(1, crate::core::sync::Ordering::Relaxed);
            }
        }
    }

    impl EdgeProbe {
        fn level(&self) -> u32 {
            self.level.load(crate::core::sync::Ordering::Relaxed)
        }
        fn rises(&self) -> u32 {
            self.rises.load(crate::core::sync::Ordering::Relaxed)
        }
    }

    /// `p{n}` on an ordinary net with a probe on it (the mux), and `in{n}`
    /// on a net of its own driven by `src` — the two-net arrangement of
    /// `wire tp.int -> gpioc.in4` beside `wire gpioc.p4 -> syscfg.pc4`.
    fn two_nets(gpio: &Gpio, n: u32) -> (WireSource, Arc<EdgeProbe>) {
        let ids = WireIdAllocator::new();
        let src_id = ids.alloc();
        let port_id = ids.alloc();
        let pin = Device::sink(gpio, &format!("in{n}"), &[src_id]).expect("in{n}");
        let into = Wire::builder()
            .source(src_id)
            .sink(pin.sink, pin.line)
            .build_shared();
        let probe = Arc::new(EdgeProbe::default());
        let out = Wire::builder()
            .source(port_id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(gpio, &format!("p{n}"), WireSource::new(out, port_id)).expect("p{n}");
        (WireSource::new(into, src_id), probe)
    }

    #[test]
    fn an_input_pin_presents_what_idr_reads_from_in_n() {
        // RM0090 §8.3, Figure 26: one Schmitt trigger feeds IDR and the EXTI
        // input, so the mux on `p4` has to see the edge IDR sees.
        let gpio = port();
        let (src, probe) = two_nets(&gpio, 4);
        set_pull(&gpio, 4, PUPD_UP);
        let idr = || (peek(&gpio, 0x10) >> 4) & 1;
        assert_eq!((idr(), probe.level()), (0, 0), "in4 is low; so is p4");

        src.raise();
        assert_eq!((idr(), probe.level()), (1, 1), "the edge reaches both");
        assert_eq!(probe.rises(), 1, "once");
        src.raise();
        assert_eq!(probe.rises(), 1, "a level held is no edge");
        src.lower();
        assert_eq!((idr(), probe.level()), (0, 0));
        src.raise();
        assert_eq!(probe.rises(), 2);

        // An output: IDR reads ODR, and so does the wire; in4 reaches neither.
        as_output(&gpio, 4);
        poke(&gpio, 0x18, 1 << (4 + 16));
        assert_eq!((idr(), probe.level()), (0, 0), "the port drives the pin");
        src.lower();
        src.raise();
        assert_eq!((idr(), probe.level()), (0, 0));
        assert_eq!(probe.rises(), 2, "no edge crossed an output pin");

        // Back to input, with in4 high: the pin takes it straight away.
        poke(&gpio, 0x00, 0);
        assert_eq!((idr(), probe.level()), (1, 1));

        // Analogue: IDR reads zero and the pad presents nothing.
        poke(&gpio, 0x00, MODE_ANALOG << (4 * 2));
        assert_eq!((idr(), probe.level()), (0, 0));
    }

    #[test]
    fn an_edge_carried_by_the_wire_and_the_embedder_is_one_edge() {
        // Both routes to the pad write the one `external` bit, so the same
        // edge arriving by both is one edge on `p{n}`, not two.
        let gpio = port();
        let (src, probe) = two_nets(&gpio, 9);
        src.raise();
        gpio.set_external(9, true);
        assert_eq!((probe.level(), probe.rises()), (1, 1));
        gpio.set_external(9, false);
        src.lower();
        assert_eq!(probe.level(), 0);
        src.raise();
        gpio.set_external(9, true);
        assert_eq!((probe.level(), probe.rises()), (1, 2));
    }

    #[test]
    fn a_pin_whose_in_and_p_share_a_net_does_not_latch_its_own_level() {
        // `p4` and `in4` on one per-sink net beside another driver: the pin
        // presenting what it reads back from that net would hold the net at
        // whatever it last saw, so it presents its resistor as before.
        let gpio = port();
        let ids = WireIdAllocator::new();
        let port_id = ids.alloc();
        let other_id = ids.alloc();
        let pin = Device::sink(&gpio, "in4", &[port_id, other_id]).expect("in4");
        let wire = Wire::builder()
            .sources(&[port_id, other_id])
            .sink(pin.sink, pin.line)
            .build_shared();
        Device::connect(&gpio, "p4", WireSource::new(Arc::clone(&wire), port_id)).expect("p4");
        let other = WireSource::new(Arc::clone(&wire), other_id);
        other.raise();
        assert_eq!(peek(&gpio, 0x10) & (1 << 4), 1 << 4);
        other.lower();
        assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0, "the pin let go with it");
        assert_eq!(wire.level_of(port_id), Some(Level::Low));
    }

    #[test]
    fn a_pin_on_a_resolved_net_does_not_follow_a_separate_in_n() {
        // IDR reads the resolved net there, not `in{n}`, so `p{n}` presenting
        // `in{n}` would drive the net to a level IDR never read.
        let gpio = port();
        let (wire, _other) = pin_on_a_resolved_net(&gpio, 6, Pull::Up);
        let src = WireId::new(100);
        let pin = Device::sink(&gpio, "in6", &[src]).expect("in6");
        pin.sink.set_level(src, 6, Level::Low);
        assert_eq!(wire.resolve_net(), Level::High, "the pull-up holds it");
        assert_eq!(peek(&gpio, 0x10) & (1 << 6), 1 << 6);
    }
}
