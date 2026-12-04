//! The STM32L4 analog-to-digital converters.
//!
//! One class, `st.adc`: the kilobyte an STM32L47x gives its three
//! successive-approximation ADCs and the registers they share. Firmware
//! measures a battery, a supply rail or a potentiometer through it, and a
//! board without one is a driver's enable sequence faulting on its first
//! write to `ADC_CR` — or, with plain memory there instead, spinning on an
//! `ADCAL` that never clears.
//!
//! # The register map
//!
//! ST CMSIS `stm32l476xx.h` (`ADC_TypeDef`, `ADC_Common_TypeDef`) for every
//! offset and field position. ADC1's file is at `0x000`, ADC2's at `0x100`,
//! ADC3's at `0x200`, and the common block at `0x300`:
//!
//! | Offset | Register | What is modelled |
//! | --- | --- | --- |
//! | `0x00` | `ISR` | `ADRDY` 0, `EOSMP` 1, `EOC` 2, `EOS` 3 are set by the model; all eleven flags (bits 10:0) are write-one-to-clear |
//! | `0x04` | `IER` | bits 10:0; the interrupt is `ISR & IER` |
//! | `0x08` | `CR` | `ADEN`, `ADDIS`, `ADSTART`, `ADSTP`, `ADCAL` act; `ADVREGEN`, `DEEPPWD`, `ADCALDIF` are stored, and writing `DEEPPWD` = 1 clears `ADVREGEN`; `JADSTART`, `JADSTP` are ignored |
//! | `0x0C` | `CFGR` | `CONT` 13, `ALIGN` 5 and `RES` 4:3 act; the rest is stored |
//! | `0x10` | `CFGR2` | `ROVSE` 0, `OVSR` 4:2, `OVSS` 8:5 act; the rest is stored |
//! | `0x14`, `0x18` | `SMPR1`, `SMPR2` | stored |
//! | `0x20`–`0x28` | `TR1`–`TR3` | stored |
//! | `0x30`–`0x3C` | `SQR1`–`SQR4` | `L` and `SQ1`…`SQ16` choose what is converted |
//! | `0x40` | `DR` | the result, sixteen bits; a read clears `EOC` |
//! | `0x4C` | `JSQR` | stored |
//! | `0x60`–`0x6C` | `OFR1`–`OFR4` | `OFFSET_EN` 31, `OFFSET_CH` 30:26 and `OFFSET` 11:0 act on regular conversions |
//! | `0x80`–`0x8C` | `JDR1`–`JDR4` | read zero |
//! | `0xA0`, `0xA4` | `AWD2CR`, `AWD3CR` | stored |
//! | `0xB0` | `DIFSEL` | stored |
//! | `0xB4` | `CALFACT` | `CALFACT_S` 6:0 and `CALFACT_D` 22:16; written by a calibration and by software |
//! | `0x300` | `CSR` | read-only: ADC1's `ISR` in bits 10:0, ADC2's in bits 26:16 |
//! | `0x308` | `CCR` | `VREFEN` 22, `CH17SEL` 23 and `CH18SEL` 24 act; the rest is stored |
//! | `0x30C` | `CDR` | reads zero |
//!
//! "Stored" means read back as written, reserved bits included, with no
//! effect on anything else. Every other offset in the kilobyte is a hole and
//! an access to it is refused, as is one to the file of an ADC the `adcs`
//! property leaves out. Access is by word.
//!
//! Out of reset `CR` is `0x2000_0000` (`DEEPPWD`: the converter is in deep
//! power-down), `CFGR` is `0x8000_0000` (`JQDIS`), `TR1` is `0x0FFF_0000` and
//! `TR2`/`TR3` are `0x00FF_0000` (the watchdog windows wide open); everything
//! else is zero.
//!
//! # What a driver does, and what happens here
//!
//! The enable sequence of the reference manual, which ST's HAL follows:
//! clear `DEEPPWD`, set `ADVREGEN` and wait for the regulator, set `ADCAL`
//! and poll until hardware clears it, set `ADEN` and poll `ISR.ADRDY`, program
//! the sequence and the sampling times, set `ADSTART`, poll `ISR.EOC`, read
//! `DR`.
//!
//! **Every wait is over at the write that starts it.** The regulator start-up
//! time, the calibration, the enable and the conversion itself are all
//! shorter than anything a guest can observe through a polling loop except by
//! counting its own iterations, so this model takes no time for any of them
//! and needs no clock:
//!
//! - **`ADCAL`** reads back zero at once and leaves a factor in `CALFACT`:
//!   `CALFACT_S` when `ADCALDIF` is clear in the same write, `CALFACT_D` when
//!   it is set. The factor is a fixed mid-range `0x20`; a real one differs
//!   from part to part and with temperature, and a driver only saves and
//!   restores it.
//! - **`ADEN`** sets `CR.ADEN` and `ISR.ADRDY`. **`ADDIS`** clears `ADEN`
//!   (and an `ADSTART` in progress) and reads back zero. `DEEPPWD` and
//!   `ADVREGEN` are not checked: an ADC enabled without its regulator is
//!   ready here all the same.
//! - **`ADSTART`**, on an enabled ADC, converts the first channel of the
//!   regular sequence and sets `EOSMP` and `EOC`. A disabled ADC ignores it.
//! - **A read of `DR`** returns the result and clears `EOC`, and *that* is
//!   when the next conversion of a sequence completes: `SQR1.L` + 1
//!   conversions are delivered one per `DR` read, the last of them with
//!   `EOS`. So a driver that polls `EOC` and reads `DR` once per rank sees
//!   each channel in order, and `OVR` never sets — the model never converts
//!   faster than it is read.
//! - At the end of the sequence `ADSTART` clears itself, unless
//!   `CFGR.CONT` is set: then the sequence starts over on the `DR` read that
//!   took its last result, and goes on until **`ADSTP`**, which clears
//!   `ADSTART` and reads back zero.
//!
//! # What is converted
//!
//! There is no analogue world behind the pins, so every channel has a level
//! in millivolts and a conversion is that level against the analog supply:
//! `min(4095, round(mv × 4095 / vdda-mv))`, twelve bits, right-aligned.
//!
//! - **ADC1's channel 0 is the internal reference**, VREFINT, while
//!   `CCR.VREFEN` is set: `vrefint-mv`, 1212 by default — the typical 1.212 V
//!   of the STM32L476 data sheet. With `VREFEN` clear the channel reads zero.
//!   At the default `vdda-mv` of 3000 the reference converts to `0x676`,
//!   which is `st.devinfo`'s default VREFINT_CAL, so
//!   firmware that divides one by the other computes a supply of 3.0 V; a
//!   board with another supply sets `vdda-mv` and gets that one back.
//! - **ADC1's and ADC3's channel 17 is the temperature sensor**, and their
//!   **channel 18 is VBAT**, each connected only while its enable in `CCR` is
//!   set: `CH17SEL` (bit 23; `TSEN` in CMSIS) and `CH18SEL` (bit 24;
//!   `VBATEN`). With the enable clear the channel reads zero, as VREFINT's
//!   does. The level is the channel's entry in `adc1-mv` or `adc3-mv` like
//!   any other — for channel 17 the sensor's output voltage, for channel 18
//!   **the voltage on the VBAT pin**, which the converter sees through the
//!   divide-by-three bridge `CH18SEL` switches in: 3000 mV of battery
//!   converts as 1000 mV, and a VBAT no list covers is the default level
//!   below, divided the same way. ADC2's channels 17 and 18 are DAC1's
//!   internal outputs on both families, not these, and are ordinary channels
//!   here. So are ADC3's channels 14 and 15, which carry the same two DAC1
//!   outputs on the L47x/L49x (RM0351 §18.4.11): no DAC is modelled
//!   behind them, so they read their list entries like a pad.
//! - **Any other channel** reads the entry of its number in `adc1-mv`,
//!   `adc2-mv` or `adc3-mv` — lists of millivolts indexed by channel, so
//!   `adc1-mv = [0, 0, 0, 0, 0, 1650]` puts 1.65 V on ADC1's channel 5. Entry
//!   0 of `adc1-mv` is the internal reference's place and is not used.
//! - A channel past the end of its list reads `default-mv`, and with that
//!   unset half of `vdda-mv`: mid-scale, `0x800`.
//!
//! `CFGR.RES` keeps the top 12, 10, 8 or 6 of those bits. With
//! `CFGR2.ROVSE` set the result goes through the oversampler: the sum of
//! 2^(`OVSR` + 1) conversions at that resolution — all equal here — shifted
//! right by `OVSS` and truncated to `DR`'s sixteen bits, always
//! right-aligned and with no offset. Otherwise the first `OFRy` enabled for
//! the channel is subtracted, on the twelve-bit scale, and the result is
//! signed; and `CFGR.ALIGN` left-aligns the data on the half-word (on the
//! byte at six bits), the sign in bit 15. RM0351 Rev 11 §18.4.26, Table 114
//! and Figures 96–99 are the layouts.
//!
//! A machine file writes:
//!
//! ```text
//! object adc "st.adc" { vdda-mv = 3300, adc1-mv = [0, 0, 0, 0, 0, 1650] }
//! map mem 0x50040000 size 0x400 = adc
//! wire adc.adc1-irq -> cpu.irq18      # ADC1_2_IRQn
//! wire adc.adc2-irq -> cpu.irq18
//! wire adc.adc3-irq -> cpu.irq47      # ADC3_IRQn
//! wire rcc.ahb2en13  -> adc.enable     # RCC_AHB2ENR.ADCEN
//! wire rcc.ahb2rst13 -> adc.reset      # RCC_AHB2RSTR.ADCRST
//! ```
//!
//! # Interrupts
//!
//! `adc1-irq`, `adc2-irq` and `adc3-irq` are level outputs, each high while
//! its ADC's `ISR & IER` is non-zero. On an STM32L476 the first two share
//! NVIC line 18 and the third has line 47.
//!
//! # The clock
//!
//! `enable` is `RCC_AHB2ENR.ADCEN`, bit 13, and `reset` is
//! `RCC_AHB2RSTR.ADCRST`, the same bit; one pair for all three ADCs.
//! [`gate`] has what a gated block does. A debug read
//! ([`MemAttrs::debug`]) of `DR` returns the result and changes nothing — it
//! does not clear `EOC` and does not let the next conversion through — and a
//! debug write is refused.
//!
//! # Not modelled
//!
//! - **Injected conversions.** `JADSTART` and `JADSTP` read back zero and
//!   start nothing; `JSQR` is stored; `JDR1`–`JDR4` read zero.
//! - **Differential inputs** (`DIFSEL`), **the analog watchdogs** (`AWD1`–
//!   `AWD3` never set), **external triggers** (`EXTEN`: a conversion starts
//!   on `ADSTART` whatever the trigger configuration), **discontinuous
//!   mode**, **dual mode** (`CCR.DUAL`, `CDR`) and **DMA** (`CFGR.DMAEN`:
//!   there is no request output).
//! - **The temperature sensor's physics**: channel 17 converts the level
//!   the board gives it, with no start-up time and no dependence on any
//!   temperature.
//! - **Sampling and conversion time**, as above, and so **overrun**.
//!
//! # Against the reference manual
//!
//! Cross-checked against ST **RM0351 Rev 11**, chapter 18. These agree:
//! every reset value in §18.7 and Table 124 (`CR` `0x2000_0000`, `CFGR`
//! `0x8000_0000`, `TR1` `0x0FFF_0000`, `TR2`/`TR3` `0x00FF_0000`, the rest
//! zero); the `ISR` flags, all `rc_w1`, with `EOC` also cleared by a read of
//! `DR` (§18.7.1, §18.4.23) and `EOS` only by a write (§18.4.24); `ADCAL`
//! clearing itself and filling `CALFACT_S` 6:0 or `CALFACT_D` 22:16 as
//! `ADCALDIF` says (§18.4.8, §18.7.22); `ADEN` setting `ADRDY`, and `ADDIS`
//! clearing `ADEN` but leaving `ADRDY`, which only software clears
//! (§18.4.9); `ADSTP` clearing `ADSTART` and restarting the sequence from
//! its first rank (§18.4.17); `SQR1.L` and the `SQ1`–`SQ16` positions
//! (§18.7.11–§18.7.14); `CSR` as ADC1's flags in 10:0 and ADC2's in 26:16
//! (§18.8.1); `CCR.VREFEN` at bit 22 gating VREFINT on ADC1's channel 0
//! (§18.4.34, §18.8.2); `CH17SEL` at 23 and `CH18SEL` at 24 gating the
//! temperature sensor and VBAT/3 on ADC1's and ADC3's channels 17 and 18
//! (§18.4.11, §18.4.32, §18.4.33, §18.8.2), with VBAT through a bridge
//! "divider by 3" that `CH18SEL` enables (§18.4.33); the oversampler's
//! ratio, shift and sixteen-bit truncation (§18.7.5, Table 118). The STM32L4+
//! manual, **RM0432 Rev 9** chapter 21, has the same reset values, the same
//! VREFINT channel and the same `CCR` enables (§21.4.11, §21.4.32–§21.4.34,
//! §21.7.2) — the sensor and VBAT on ADC1 only, there being no ADC3 — with
//! ADC1 alone on the L4R/L4S and ADC1 and ADC2 on the L4P/L4Q — `adcs = 1`
//! or `2`.
//!
//! Where the model knowingly differs from the manual, on paths that work as
//! they are:
//!
//! - **A disconnected internal channel reads zero.** The manuals say only
//!   that the analog source "must first be enabled" before it is converted
//!   (RM0351 §18.4.11 note; RM0432 §21.4.11) and do not give a code for the
//!   switch left open. Zero is what VREFINT already read here with `VREFEN`
//!   clear, and it is a value no working sensor, reference or battery
//!   produces, so a driver that forgot its enable sees that it did rather
//!   than a plausible reading.
//! - **The oversampler truncates where the manual rounds.** §18.4.30 rounds
//!   the shifted sum to nearest using the bits the shift drops (Table 118:
//!   2x of `0xFFF` shifted by two is `0x0800`); here it is truncated, which
//!   gives `0x07FF`. At most one count low, and only with `OVSS` non-zero.
//! - **A hardware trigger does not hold `ADSTART`.** In single mode with a
//!   hardware trigger selected, §18.4.15 leaves `ADSTART` set at `EOS` so
//!   the next trigger converts again; here every conversion starts at the
//!   `ADSTART` write, so `ADSTART` clears at `EOS` whatever `EXTEN` says.
//! - **Continuous mode is paced by the reader.** §18.4.14 restarts the
//!   sequence immediately and §18.4.26 raises `OVR` when a result is not
//!   read in time; here the next conversion completes at the read of `DR`,
//!   so `OVR` never sets.
//!
//! # Sources
//!
//! ST **RM0351** (the STM32L47x/L48x/L49x/L4Ax reference manual), the ADC
//! chapter, for the enable, calibration and conversion sequences, the flag
//! and self-clearing-bit behaviour, the oversampler, the data layouts and
//! the reset values. ST
//! CMSIS `stm32l476xx.h` (cmsis-device-l4 v1.7.5, Apache-2.0) for the
//! offsets, the field positions, the interrupt numbers and the RCC bits. ST
//! **DS10198** (the STM32L476xx data sheet) for VREFINT's typical value. No
//! emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, Reader, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.adc";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// ADC1's interrupt (`ADC1_2_IRQn`, NVIC 18 on an L476).
pub const ADC1_IRQ_PIN: &str = "adc1-irq";
/// ADC2's interrupt (the same NVIC line as ADC1's on an L476).
pub const ADC2_IRQ_PIN: &str = "adc2-irq";
/// ADC3's interrupt (`ADC3_IRQn`, NVIC 47 on an L476).
pub const ADC3_IRQ_PIN: &str = "adc3-irq";

/// The three outputs, by ADC.
const PINS: [&str; ADCS] = [ADC1_IRQ_PIN, ADC2_IRQ_PIN, ADC3_IRQ_PIN];

/// The property that lists each ADC's channel levels, by ADC.
const CHANNEL_PROPS: [&str; ADCS] = ["adc1-mv", "adc2-mv", "adc3-mv"];

/// The aperture: three register files and the common block.
pub const REGISTER_BYTES: u64 = 0x400;

/// How many ADCs the block can hold.
pub const ADCS: usize = 3;

/// How many channels a sequencer field can name: `SQx` is five bits.
pub const CHANNELS: usize = 32;

/// The distance between two ADCs' register files.
const ADC_STRIDE: u64 = 0x100;
/// Where the common block starts.
const COMMON_BASE: u64 = 0x300;

// The per-ADC registers, by offset in the ADC's own file.
const R_ISR: u64 = 0x00;
const R_IER: u64 = 0x04;
const R_CR: u64 = 0x08;
const R_CFGR: u64 = 0x0c;
const R_CFGR2: u64 = 0x10;
const R_SMPR1: u64 = 0x14;
const R_SMPR2: u64 = 0x18;
const R_TR1: u64 = 0x20;
const R_TR2: u64 = 0x24;
const R_TR3: u64 = 0x28;
const R_SQR1: u64 = 0x30;
const R_SQR2: u64 = 0x34;
const R_SQR3: u64 = 0x38;
const R_SQR4: u64 = 0x3c;
const R_DR: u64 = 0x40;
const R_JSQR: u64 = 0x4c;
const R_OFR1: u64 = 0x60;
const R_OFR2: u64 = 0x64;
const R_OFR3: u64 = 0x68;
const R_OFR4: u64 = 0x6c;
const R_JDR1: u64 = 0x80;
const R_JDR2: u64 = 0x84;
const R_JDR3: u64 = 0x88;
const R_JDR4: u64 = 0x8c;
const R_AWD2CR: u64 = 0xa0;
const R_AWD3CR: u64 = 0xa4;
const R_DIFSEL: u64 = 0xb0;
const R_CALFACT: u64 = 0xb4;

// The common registers, by offset from [`COMMON_BASE`].
const C_CSR: u64 = 0x00;
const C_CCR: u64 = 0x08;
const C_CDR: u64 = 0x0c;

/// `ISR.ADRDY`, bit 0: the ADC is enabled and ready.
const ISR_ADRDY: u32 = 1 << 0;
/// `ISR.EOSMP`, bit 1: end of the sampling phase.
const ISR_EOSMP: u32 = 1 << 1;
/// `ISR.EOC`, bit 2: a regular conversion's result is in `DR`.
const ISR_EOC: u32 = 1 << 2;
/// `ISR.EOS`, bit 3: that was the last conversion of the sequence.
const ISR_EOS: u32 = 1 << 3;
/// Every flag `ISR` has, `ADRDY` to `JQOVF`; `IER`'s enables are the same
/// bits.
const ISR_MASK: u32 = 0x7ff;

/// `CR.ADEN`, bit 0.
const CR_ADEN: u32 = 1 << 0;
/// `CR.ADDIS`, bit 1.
const CR_ADDIS: u32 = 1 << 1;
/// `CR.ADSTART`, bit 2.
const CR_ADSTART: u32 = 1 << 2;
/// `CR.ADSTP`, bit 4.
const CR_ADSTP: u32 = 1 << 4;
/// `CR.ADVREGEN`, bit 28.
const CR_ADVREGEN: u32 = 1 << 28;
/// `CR.DEEPPWD`, bit 29.
const CR_DEEPPWD: u32 = 1 << 29;
/// `CR.ADCALDIF`, bit 30: calibrate for differential inputs.
const CR_ADCALDIF: u32 = 1 << 30;
/// `CR.ADCAL`, bit 31.
const CR_ADCAL: u32 = 1 << 31;
/// The bits of `CR` that are plain read-write and kept as written.
const CR_STORED: u32 = CR_ADVREGEN | CR_DEEPPWD | CR_ADCALDIF;

/// `CR` out of reset: deep power-down.
const CR_RESET: u32 = CR_DEEPPWD;
/// `CFGR` out of reset: `JQDIS`, bit 31.
const CFGR_RESET: u32 = 1 << 31;
/// `TR1` out of reset: `HT1` at its maximum, `LT1` zero.
const TR1_RESET: u32 = 0x0fff_0000;
/// `TR2` and `TR3` out of reset: `HTx` at its maximum, `LTx` zero.
const TR23_RESET: u32 = 0x00ff_0000;

/// `CFGR.CONT`, bit 13: continuous conversion.
const CFGR_CONT: u32 = 1 << 13;
/// `CFGR.ALIGN`, bit 5: left-aligned data.
const CFGR_ALIGN: u32 = 1 << 5;
/// `CFGR.RES`, bits 4:3: 12, 10, 8 or 6 bits, two fewer per step.
const CFGR_RES_SHIFT: u32 = 3;
const CFGR_RES_MASK: u32 = 0x3;

/// `OFRy.OFFSET_EN`, bit 31.
const OFR_EN: u32 = 1 << 31;
/// `OFRy.OFFSET_CH`, bits 30:26.
const OFR_CH_SHIFT: u32 = 26;
/// `OFRy.OFFSET`, bits 11:0: subtracted from the data as a twelve-bit value.
const OFR_OFFSET_MASK: u32 = 0xfff;

/// `CFGR2.ROVSE`, bit 0: oversample regular conversions.
const CFGR2_ROVSE: u32 = 1 << 0;
/// `CFGR2.OVSR`, bits 4:2: the ratio is 2^(`OVSR` + 1).
const CFGR2_OVSR_SHIFT: u32 = 2;
const CFGR2_OVSR_MASK: u32 = 0x7;
/// `CFGR2.OVSS`, bits 8:5: the right shift.
const CFGR2_OVSS_SHIFT: u32 = 5;
const CFGR2_OVSS_MASK: u32 = 0xf;

/// `SQR1.L`, bits 3:0: the sequence's length, less one.
const SQR1_L_MASK: u32 = 0xf;
/// A sequencer field is five bits of channel number, and the fields are six
/// bits apart.
const SQ_MASK: u32 = 0x1f;
const SQ_STRIDE: u32 = 6;

/// `DR.RDATA`, bits 15:0.
const DR_MASK: u32 = 0xffff;

/// `CALFACT_S`, bits 6:0, and `CALFACT_D`, bits 22:16.
const CALFACT_MASK: u32 = 0x007f_007f;
/// Where `CALFACT_D` starts.
const CALFACT_D_SHIFT: u32 = 16;
/// The factor a calibration leaves: mid-range of the seven bits.
const CALFACT_VALUE: u32 = 0x20;

/// `CCR.VREFEN`, bit 22: connect VREFINT to ADC1's channel 0.
const CCR_VREFEN: u32 = 1 << 22;
/// `CCR.CH17SEL` (`TSEN` in CMSIS), bit 23: connect the temperature sensor to
/// channel 17 of ADC1 and ADC3. RM0351 §18.8.2, RM0432 §21.7.2.
const CCR_CH17SEL: u32 = 1 << 23;
/// `CCR.CH18SEL` (`VBATEN` in CMSIS), bit 24: connect VBAT/3 to channel 18 of
/// ADC1 and ADC3. RM0351 §18.8.2, RM0432 §21.7.2.
const CCR_CH18SEL: u32 = 1 << 24;
/// The temperature sensor's channel.
const CH_VTS: u32 = 17;
/// The VBAT monitoring channel.
const CH_VBAT: u32 = 18;
/// The bridge VBAT is seen through (RM0351 §18.4.33, RM0432 §21.4.33).
const VBAT_DIVIDER: u64 = 3;

/// Where ADC2's flags sit in `CSR`.
const CSR_SLAVE_SHIFT: u32 = 16;

/// The converter's full scale: twelve bits.
const FULL_SCALE: u64 = 4095;

/// The default analog supply: the 3.0 V VREFINT_CAL is taken at.
const DEFAULT_VDDA_MV: u32 = 3000;
/// VREFINT's typical level (DS10198: 1.212 V).
const DEFAULT_VREFINT_MV: u32 = 1212;
/// The largest level a property may give, comfortably above any supply.
const MAX_MV: u64 = 100_000;

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// What a board says about the block: how many ADCs, and what is on the pins.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Config {
    /// How many of the three ADCs the part has, from ADC1 up.
    pub adcs: usize,
    /// The analog supply and reference, VDDA, in millivolts.
    pub vdda_mv: u32,
    /// The internal reference on ADC1's channel 0, in millivolts.
    pub vrefint_mv: u32,
    /// What a channel no list covers reads, in millivolts; `None` is half of
    /// [`Config::vdda_mv`].
    pub default_mv: Option<u32>,
    /// Each ADC's channel levels in millivolts, indexed by channel number.
    pub channels: [Vec<u32>; ADCS],
}

impl Default for Config {
    fn default() -> Config {
        Config {
            adcs: ADCS,
            vdda_mv: DEFAULT_VDDA_MV,
            vrefint_mv: DEFAULT_VREFINT_MV,
            default_mv: None,
            channels: [Vec::new(), Vec::new(), Vec::new()],
        }
    }
}

impl Config {
    /// A level as the twelve-bit converter reads it against VDDA.
    fn code(&self, mv: u32) -> u32 {
        self.code_divided(mv, 1)
    }

    /// A level seen through a resistive divider of `divider`, rounded once
    /// at the end rather than once in millivolts and again in counts.
    fn code_divided(&self, mv: u32, divider: u64) -> u32 {
        let full = u64::from(self.vdda_mv.max(1)) * divider;
        ((u64::from(mv) * FULL_SCALE + full / 2) / full).min(FULL_SCALE) as u32
    }

    /// Whether ADC `adc` has the temperature sensor and VBAT on channels 17
    /// and 18: ADC1 and ADC3 (RM0351 §18.4.11). ADC2's are DAC1's outputs,
    /// and the L4+ has no ADC3 (RM0432 §21.4.11).
    fn has_sensors(adc: usize) -> bool {
        adc == 0 || adc == 2
    }

    /// The level the list, or the default, puts on a channel.
    fn level(&self, adc: usize, channel: u32) -> u32 {
        self.channels[adc]
            .get(channel as usize)
            .copied()
            .or(self.default_mv)
            .unwrap_or(self.vdda_mv / 2)
    }

    /// What channel `channel` of ADC `adc` converts to, given `CCR`.
    fn sample(&self, adc: usize, channel: u32, ccr: u32) -> u32 {
        if adc == 0 && channel == 0 {
            // VREFINT, and only while its buffer is switched on.
            return if ccr & CCR_VREFEN != 0 {
                self.code(self.vrefint_mv)
            } else {
                0
            };
        }
        if Self::has_sensors(adc) {
            // Each internal source is behind a switch in `CCR`; open, the
            // channel converts zero (see the module note).
            match channel {
                CH_VTS if ccr & CCR_CH17SEL == 0 => return 0,
                CH_VBAT if ccr & CCR_CH18SEL == 0 => return 0,
                CH_VBAT => return self.code_divided(self.level(adc, channel), VBAT_DIVIDER),
                _ => {}
            }
        }
        self.code(self.level(adc, channel))
    }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// One ADC's register file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Adc {
    isr: u32,
    ier: u32,
    cr: u32,
    cfgr: u32,
    cfgr2: u32,
    smpr: [u32; 2],
    tr: [u32; 3],
    sqr: [u32; 4],
    dr: u32,
    jsqr: u32,
    ofr: [u32; 4],
    awd2cr: u32,
    awd3cr: u32,
    difsel: u32,
    calfact: u32,
    /// Which conversion of the regular sequence `DR` holds, from zero.
    rank: u32,
}

impl Adc {
    /// The register file out of reset.
    const fn reset() -> Adc {
        Adc {
            isr: 0,
            ier: 0,
            cr: CR_RESET,
            cfgr: CFGR_RESET,
            cfgr2: 0,
            smpr: [0; 2],
            tr: [TR1_RESET, TR23_RESET, TR23_RESET],
            sqr: [0; 4],
            dr: 0,
            jsqr: 0,
            ofr: [0; 4],
            awd2cr: 0,
            awd3cr: 0,
            difsel: 0,
            calfact: 0,
            rank: 0,
        }
    }

    /// The rank of the sequence's last conversion: `SQR1.L`.
    const fn last_rank(&self) -> u32 {
        self.sqr[0] & SQR1_L_MASK
    }

    /// The channel conversion `rank` reads: `SQ1` for rank 0, up to `SQ16`.
    ///
    /// `SQR1` holds `L` and then `SQ1`–`SQ4`; `SQR2` and `SQR3` hold five
    /// fields each and `SQR4` the last two — so, counting `L` as field zero,
    /// field *n* is in register *n* / 5 at position *n* % 5.
    const fn channel(&self, rank: u32) -> u32 {
        let field = (rank & SQR1_L_MASK) + 1;
        (self.sqr[(field / 5) as usize] >> (SQ_STRIDE * (field % 5))) & SQ_MASK
    }

    /// A raw twelve-bit conversion of `channel` as `DR` presents it.
    ///
    /// RM0351 Rev 11 §18.4.22, §18.4.26 and §18.4.30: `CFGR.RES` drops two
    /// low bits per step; the oversampler accumulates those reduced values,
    /// ignores `ALIGN` and the offsets, and cuts the sum to `DR`'s sixteen
    /// bits; otherwise the first `OFRy` enabled for the channel is subtracted
    /// (on the twelve-bit scale, Table 114) and the result is signed, and
    /// `ALIGN` places the data as Figures 96–99 draw. At the reset values —
    /// twelve bits, right-aligned, no offset — this is `raw` unchanged.
    fn result(&self, raw: u32, channel: u32) -> u32 {
        // How many low bits the resolution drops: 0, 2, 4 or 6.
        let dropped = 2 * ((self.cfgr >> CFGR_RES_SHIFT) & CFGR_RES_MASK);
        let data = raw >> dropped;
        if self.cfgr2 & CFGR2_ROVSE != 0 {
            let ratio = 2u32 << ((self.cfgr2 >> CFGR2_OVSR_SHIFT) & CFGR2_OVSR_MASK);
            let shift = (self.cfgr2 >> CFGR2_OVSS_SHIFT) & CFGR2_OVSS_MASK;
            return ((data * ratio) >> shift) & DR_MASK;
        }
        let left = self.cfgr & CFGR_ALIGN != 0;
        // "If several offsets point to the same channel, only the offset
        // with the lowest y value is considered" (§18.7.17).
        let offset = self
            .ofr
            .iter()
            .find(|ofr| **ofr & OFR_EN != 0 && (**ofr >> OFR_CH_SHIFT) & SQ_MASK == channel);
        let Some(ofr) = offset else {
            // Unsigned (Figures 96 and 98).
            return if !left {
                data
            } else if dropped == 6 {
                // Six bits are left-aligned on the byte, not the half-word.
                (data << 2) & DR_MASK
            } else {
                (data << (4 + dropped)) & DR_MASK
            };
        };
        // Signed (Figures 97 and 99): the subtraction is on the twelve-bit
        // scale, and the difference keeps the resolution's bits. Both
        // operands are under 2^12, so neither cast can wrap.
        let diff = ((data << dropped) as i32 - (ofr & OFR_OFFSET_MASK) as i32) >> dropped;
        let placed = if !left {
            diff
        } else if dropped == 6 {
            // One bit up, the sign extended above it.
            diff << 1
        } else {
            // The sign in bit 15 and the data under it.
            diff << (3 + dropped)
        };
        placed.cast_unsigned() & DR_MASK
    }

    /// Whether this ADC's interrupt is asserted.
    const fn irq_pending(&self) -> bool {
        self.isr & self.ier != 0
    }
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    adc: [Adc; ADCS],
    /// The common `CCR`.
    ccr: u32,
}

impl State {
    /// The block out of reset.
    const fn reset() -> State {
        State {
            adc: [Adc::reset(); ADCS],
            ccr: 0,
        }
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// What the board said.
    config: Config,
    /// The interrupt outputs, by ADC, taken at realize.
    irq: Mutex<[Option<WireSource>; ADCS]>,
    /// `RCC_AHB2ENR.ADCEN` and `RCC_AHB2RSTR.ADCRST`, as a board's wires
    /// deliver them.
    gate: ClockGate,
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
    /// Drive every output to what the flags say.
    ///
    /// Called with **no lock of this device held**, as the re-entrancy
    /// contract requires.
    fn refresh_irq(&self) {
        let levels = {
            let state = self.state.lock();
            state.adc.map(|adc| adc.irq_pending())
        };
        let sources = self.irq.lock().clone();
        for (source, high) in sources.iter().zip(levels) {
            if let Some(source) = source {
                source.set(Level::from_bool(high));
            }
        }
    }

    /// Complete the conversion ADC `i`'s `rank` names.
    fn convert(&self, state: &mut State, i: usize) {
        let ccr = state.ccr;
        let adc = &mut state.adc[i];
        let channel = adc.channel(adc.rank);
        let raw = self.config.sample(i, channel, ccr);
        adc.dr = adc.result(raw, channel);
        adc.isr |= ISR_EOSMP | ISR_EOC;
        if adc.rank >= adc.last_rank() {
            adc.isr |= ISR_EOS;
            // Single mode: the sequence is over and `ADSTART` clears itself.
            // Continuous mode keeps it, and the `DR` read that takes this
            // result starts the sequence again.
            if adc.cfgr & CFGR_CONT == 0 {
                adc.cr &= !CR_ADSTART;
            }
        }
    }

    /// A guest's read of ADC `i`'s `DR`.
    fn take_result(&self, state: &mut State, i: usize) -> u32 {
        let adc = &mut state.adc[i];
        let value = adc.dr;
        adc.isr &= !ISR_EOC;
        if adc.cr & CR_ADSTART != 0 {
            // The sequence is still running, and the result just taken is
            // what the next conversion was waiting on.
            adc.rank = if adc.rank >= adc.last_rank() {
                0
            } else {
                adc.rank + 1
            };
            self.convert(state, i);
        }
        value
    }

    /// A write to ADC `i`'s `CR`: three stored bits and a set of commands,
    /// each of which is over by the time the write returns.
    fn write_cr(&self, state: &mut State, i: usize, value: u32) {
        let adc = &mut state.adc[i];
        adc.cr = (adc.cr & !CR_STORED) | (value & CR_STORED);
        if value & CR_DEEPPWD != 0 {
            // RM0351 Rev 11 §18.4.6: writing `DEEPPWD` = 1 switches the
            // regulator off and clears `ADVREGEN` with it.
            adc.cr &= !CR_ADVREGEN;
        }
        if value & CR_ADCAL != 0 {
            // The calibration runs and finishes: `ADCAL` is never seen set,
            // and the factor for the input mode asked for is in `CALFACT`.
            adc.calfact = if value & CR_ADCALDIF != 0 {
                (adc.calfact & !(CALFACT_MASK & !0xffff)) | (CALFACT_VALUE << CALFACT_D_SHIFT)
            } else {
                (adc.calfact & !(CALFACT_MASK & 0xffff)) | CALFACT_VALUE
            };
        }
        if value & CR_ADEN != 0 {
            adc.cr |= CR_ADEN;
            adc.isr |= ISR_ADRDY;
        }
        if value & CR_ADDIS != 0 {
            adc.cr &= !(CR_ADEN | CR_ADSTART);
            adc.rank = 0;
        }
        if value & CR_ADSTART != 0 && adc.cr & CR_ADEN != 0 && adc.cr & CR_ADSTART == 0 {
            adc.cr |= CR_ADSTART;
            adc.rank = 0;
            self.convert(state, i);
        }
        let adc = &mut state.adc[i];
        if value & CR_ADSTP != 0 {
            adc.cr &= !CR_ADSTART;
            adc.rank = 0;
        }
    }

    /// Read one register. Only `DR` has a side effect, and only when `debug`
    /// is false.
    fn read_register(&self, offset: u64, debug: bool) -> core::result::Result<u32, BusError> {
        let mut state = self.state.lock();
        if offset >= COMMON_BASE {
            return match offset - COMMON_BASE {
                C_CSR => {
                    let slave = if self.config.adcs > 1 {
                        state.adc[1].isr << CSR_SLAVE_SHIFT
                    } else {
                        0
                    };
                    Ok(state.adc[0].isr | slave)
                }
                C_CCR => Ok(state.ccr),
                C_CDR => Ok(0),
                _ => Err(BusError::BadAccess),
            };
        }
        let i = (offset / ADC_STRIDE) as usize;
        if i >= self.config.adcs {
            return Err(BusError::BadAccess);
        }
        let adc = &state.adc[i];
        Ok(match offset % ADC_STRIDE {
            R_ISR => adc.isr,
            R_IER => adc.ier,
            R_CR => adc.cr,
            R_CFGR => adc.cfgr,
            R_CFGR2 => adc.cfgr2,
            R_SMPR1 => adc.smpr[0],
            R_SMPR2 => adc.smpr[1],
            R_TR1 => adc.tr[0],
            R_TR2 => adc.tr[1],
            R_TR3 => adc.tr[2],
            R_SQR1 => adc.sqr[0],
            R_SQR2 => adc.sqr[1],
            R_SQR3 => adc.sqr[2],
            R_SQR4 => adc.sqr[3],
            // A debugger's memory window must not take the guest's result
            // away from it, nor let the next conversion through.
            R_DR if debug => adc.dr,
            R_DR => self.take_result(&mut state, i),
            R_JSQR => adc.jsqr,
            R_OFR1 => adc.ofr[0],
            R_OFR2 => adc.ofr[1],
            R_OFR3 => adc.ofr[2],
            R_OFR4 => adc.ofr[3],
            R_JDR1 | R_JDR2 | R_JDR3 | R_JDR4 => 0,
            R_AWD2CR => adc.awd2cr,
            R_AWD3CR => adc.awd3cr,
            R_DIFSEL => adc.difsel,
            R_CALFACT => adc.calfact,
            _ => return Err(BusError::BadAccess),
        })
    }

    /// Write one register.
    fn write_register(&self, offset: u64, value: u32) -> MemResult {
        let mut state = self.state.lock();
        if offset >= COMMON_BASE {
            return match offset - COMMON_BASE {
                C_CCR => {
                    state.ccr = value;
                    Ok(())
                }
                // Read-only, both of them.
                C_CSR | C_CDR => Ok(()),
                _ => Err(BusError::BadAccess),
            };
        }
        let i = (offset / ADC_STRIDE) as usize;
        if i >= self.config.adcs {
            return Err(BusError::BadAccess);
        }
        let adc = &mut state.adc[i];
        match offset % ADC_STRIDE {
            // Every flag is `rc_w1`.
            R_ISR => adc.isr &= !(value & ISR_MASK),
            R_IER => adc.ier = value & ISR_MASK,
            R_CR => self.write_cr(&mut state, i, value),
            R_CFGR => adc.cfgr = value,
            R_CFGR2 => adc.cfgr2 = value,
            R_SMPR1 => adc.smpr[0] = value,
            R_SMPR2 => adc.smpr[1] = value,
            R_TR1 => adc.tr[0] = value,
            R_TR2 => adc.tr[1] = value,
            R_TR3 => adc.tr[2] = value,
            R_SQR1 => adc.sqr[0] = value,
            R_SQR2 => adc.sqr[1] = value,
            R_SQR3 => adc.sqr[2] = value,
            R_SQR4 => adc.sqr[3] = value,
            R_JSQR => adc.jsqr = value,
            R_OFR1 => adc.ofr[0] = value,
            R_OFR2 => adc.ofr[1] = value,
            R_OFR3 => adc.ofr[2] = value,
            R_OFR4 => adc.ofr[3] = value,
            R_AWD2CR => adc.awd2cr = value,
            R_AWD3CR => adc.awd3cr = value,
            R_DIFSEL => adc.difsel = value,
            R_CALFACT => adc.calfact = value & CALFACT_MASK,
            // The data registers are read-only.
            R_DR | R_JDR1 | R_JDR2 | R_JDR3 | R_JDR4 => {}
            _ => return Err(BusError::BadAccess),
        }
        Ok(())
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB2RSTR.ADCRST`: all three register files and the common
        // block back to their reset values, which is what `Device::reset`
        // does.
        *self.state.lock() = State::reset();
        self.refresh_irq();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if offset >= REGISTER_BYTES {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // No `ADCEN`, or `ADCRST` standing: the block reads as zero
            // ([`gate`](super::gate)), and a read of `DR` takes nothing.
            dst.fill(0);
            return Ok(());
        }
        let bytes = self.read_register(offset, attrs.debug)?.to_le_bytes();
        for (slot, byte) in dst.iter_mut().zip(bytes) {
            *slot = byte;
        }
        if !attrs.debug {
            // Taking a result clears `EOC`, which may have been the interrupt.
            self.refresh_irq();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if offset >= REGISTER_BYTES {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write to `CR` could start a conversion and one to
            // `ISR` could drop a flag the guest has not seen. There is no
            // harmless version.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: nothing is enabled or converted at an unclocked
            // block.
            return Ok(());
        }
        let mut word = [0u8; 4];
        for (slot, byte) in word.iter_mut().zip(src) {
            *slot = *byte;
        }
        self.write_register(offset, u32::from_le_bytes(word))?;
        // Outside the critical section, as the re-entrancy contract requires.
        self.refresh_irq();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32L4 ADC block: up to three converters and their common registers.
#[derive(Debug)]
pub struct Adc123 {
    regs: Arc<Registers>,
    region: RegionRef,
}

/// Read a level in millivolts out of a property value.
fn millivolts(prop: &str, mv: u64) -> Result<u32> {
    if mv > MAX_MV {
        return Err(Error::Property(format!(
            "`{prop}` is a level in millivolts, at most {MAX_MV}; {mv} is not"
        )));
    }
    Ok(mv as u32)
}

/// Read one optional millivolt property.
fn optional_millivolts(r: &mut Reader<'_>, prop: &str) -> Result<Option<u32>> {
    match r.optional::<u64>(prop)? {
        Some(mv) => Ok(Some(millivolts(prop, mv)?)),
        None => Ok(None),
    }
}

impl Adc123 {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Adc123> {
        let mut r = props.reader();
        let mut config = Config {
            adcs: r.or_range("adcs", ADCS as u64, 1..=ADCS as u64)? as usize,
            ..Config::default()
        };
        if let Some(mv) = optional_millivolts(&mut r, "vdda-mv")? {
            if mv == 0 {
                return Err(Error::Property(String::from(
                    "`vdda-mv` is the supply conversions are measured against, and cannot be zero",
                )));
            }
            config.vdda_mv = mv;
        }
        if let Some(mv) = optional_millivolts(&mut r, "vrefint-mv")? {
            config.vrefint_mv = mv;
        }
        config.default_mv = optional_millivolts(&mut r, "default-mv")?;
        for (i, prop) in CHANNEL_PROPS.iter().enumerate() {
            let Some(items) = r.optional_list(prop)? else {
                continue;
            };
            if i >= config.adcs {
                return Err(Error::Property(format!(
                    "`{prop}` is for ADC{}, and `adcs` is {}",
                    i + 1,
                    config.adcs
                )));
            }
            if items.len() > CHANNELS {
                return Err(Error::Property(format!(
                    "`{prop}` lists {} channels, and a sequencer can name {CHANNELS}",
                    items.len()
                )));
            }
            config.channels[i] = items
                .iter()
                .map(|v| millivolts(prop, v.to_uint(prop)?))
                .collect::<Result<Vec<u32>>>()?;
        }
        r.touch("clock");
        r.finish()?;
        Ok(Adc123::build(config))
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn build(config: Config) -> Adc123 {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            config,
            irq: Mutex::with_rank(LockRank::WIRE, [None, None, None]),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "adc",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Adc123 { regs, region }
    }

    /// What the board said about the block.
    #[must_use]
    pub fn config(&self) -> &Config {
        &self.regs.config
    }

    /// The level ADC `adc`'s interrupt (0 for ADC1) is driven to.
    ///
    /// # Panics
    ///
    /// If `adc` is not below [`ADCS`].
    #[must_use]
    pub fn irq_level(&self, adc: usize) -> Level {
        Level::from_bool(self.regs.state.lock().adc[adc].irq_pending())
    }
}

impl Device for Adc123 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the region and the board's
        // `wire` statements reach the pins through `connect`.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds: AHB register state with no battery behind it. What the
        // channels read is the outside world's and is configuration.
        *self.regs.state.lock() = State::reset();
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        // All three files whatever `adcs` says, so the encoding does not
        // depend on a property.
        for adc in state.adc {
            let words = [adc.isr, adc.ier, adc.cr, adc.cfgr, adc.cfgr2]
                .into_iter()
                .chain(adc.smpr)
                .chain(adc.tr)
                .chain(adc.sqr)
                .chain([adc.dr, adc.jsqr])
                .chain(adc.ofr)
                .chain([adc.awd2cr, adc.awd3cr, adc.difsel, adc.calfact, adc.rank]);
            for word in words {
                w.write_u32(word)?;
            }
        }
        w.write_u32(state.ccr)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::reset();
        for (n, adc) in state.adc.iter_mut().enumerate() {
            adc.isr = r.read_u32()?;
            adc.ier = r.read_u32()?;
            adc.cr = r.read_u32()?;
            adc.cfgr = r.read_u32()?;
            adc.cfgr2 = r.read_u32()?;
            for slot in adc.smpr.iter_mut().chain(&mut adc.tr).chain(&mut adc.sqr) {
                *slot = r.read_u32()?;
            }
            adc.dr = r.read_u32()?;
            adc.jsqr = r.read_u32()?;
            for slot in &mut adc.ofr {
                *slot = r.read_u32()?;
            }
            adc.awd2cr = r.read_u32()?;
            adc.awd3cr = r.read_u32()?;
            adc.difsel = r.read_u32()?;
            adc.calfact = r.read_u32()?;
            adc.rank = r.read_u32()?;
            // What no sequence of writes produces: a flag or an enable
            // outside the eleven, a result wider than `DR`, a rank past the
            // sixteenth, or a command bit that never reads back set.
            let cr_readable = CR_ADEN | CR_ADSTART | CR_STORED;
            if (adc.isr | adc.ier) & !ISR_MASK != 0
                || adc.dr & !DR_MASK != 0
                || adc.calfact & !CALFACT_MASK != 0
                || adc.cr & !cr_readable != 0
                || adc.rank > SQR1_L_MASK
            {
                return Err(Error::State(format!(
                    "snapshot has ADC{} in a state no register write produces",
                    n + 1
                )));
            }
        }
        state.ccr = r.read_u32()?;
        *self.regs.state.lock() = state;
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: String::from(port),
                message: format!(
                    "an ADC block drives `{ADC1_IRQ_PIN}`, `{ADC2_IRQ_PIN}` and `{ADC3_IRQ_PIN}`"
                ),
            });
        };
        self.regs.irq.lock()[n] = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if PINS.contains(&port) {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`; the interrupts are outputs, and the analogue
        // inputs are properties rather than wires.
        gate::sink(&self.regs, port, sources)
    }
}

impl Instance for Adc123 {}

/// The `st.adc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32L4 ADC block: ADC1-3 and the common registers, converting what the board \
              puts on each channel",
    properties: &[
        PropertySpec {
            name: "adcs",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many ADCs the part has, 1 to 3 from ADC1 up (default 3)",
        },
        PropertySpec {
            name: "vdda-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the analog supply conversions are measured against, in millivolts \
                      (default 3000, where VREFINT_CAL is taken)",
        },
        PropertySpec {
            name: "vrefint-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the internal reference on ADC1 channel 0, in millivolts (default 1212, \
                      the data sheet's typical)",
        },
        PropertySpec {
            name: "default-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "what a channel no list covers reads, in millivolts (default half of \
                      vdda-mv: mid-scale)",
        },
        PropertySpec {
            name: "adc1-mv",
            kind: ValueKind::List,
            required: false,
            summary: "ADC1's channel levels in millivolts, indexed by channel number; entry 0 \
                      is VREFINT's place and is not used, entry 17 is the temperature sensor's \
                      output and entry 18 the VBAT pin (converted divided by three)",
        },
        PropertySpec {
            name: "adc2-mv",
            kind: ValueKind::List,
            required: false,
            summary: "ADC2's channel levels in millivolts, indexed by channel number",
        },
        PropertySpec {
            name: "adc3-mv",
            kind: ValueKind::List,
            required: false,
            summary: "ADC3's channel levels in millivolts, indexed by channel number; entry 17 \
                      is the temperature sensor's output and entry 18 the VBAT pin (converted \
                      divided by three)",
        },
    ],
    construct: |props| Ok(Box::new(Adc123::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Adc123::new(props)?)))
}

/// What the validator should know about `st.adc`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("adcs", ValueKind::Uint).range(1, ADCS as u64))
        .prop(PropSchema::new("vdda-mv", ValueKind::Uint).range(1, MAX_MV))
        .prop(PropSchema::new("vrefint-mv", ValueKind::Uint).range(0, MAX_MV))
        .prop(PropSchema::new("default-mv", ValueKind::Uint).range(0, MAX_MV));
    for prop in CHANNEL_PROPS {
        schema = schema.prop(PropSchema::new(prop, ValueKind::List));
    }
    schema = schema.region("").region("regs");
    for pin in PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    // `RCC_AHB2ENR.ADCEN` and `RCC_AHB2RSTR.ADCRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::props::Value;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicBool, Ordering};
    use crate::core::wire::{Wire, WireIdAllocator, WireSink};
    use alloc::vec;

    const ADC2: u64 = 0x100;
    const ADC3: u64 = 0x200;
    const CSR: u64 = 0x300;
    const CCR: u64 = 0x308;
    const CDR: u64 = 0x30c;

    /// A block with 1.95 V on ADC1 and ADC2's channel 14 and 0.3 V on ADC3's
    /// channel 6, at the default 3.0 V supply.
    fn adc() -> Adc123 {
        let mut ch14 = vec![0; 15];
        ch14[14] = 1950;
        Adc123::build(Config {
            channels: [ch14.clone(), ch14, vec![0, 0, 0, 0, 0, 0, 300]],
            ..Config::default()
        })
    }

    fn read(d: &Adc123, offset: u64) -> u32 {
        let mut buf = [0u8; 4];
        d.regs
            .read(offset, &mut buf, MemAttrs::DEFAULT)
            .expect("a word read is legal");
        u32::from_le_bytes(buf)
    }

    fn peek(d: &Adc123, offset: u64) -> u32 {
        let mut buf = [0u8; 4];
        d.regs
            .read(offset, &mut buf, MemAttrs::DEBUG)
            .expect("a debug word read is legal");
        u32::from_le_bytes(buf)
    }

    fn write(d: &Adc123, offset: u64, value: u32) {
        d.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
    }

    /// The enable sequence, on the ADC whose file starts at `base`.
    fn enable(d: &Adc123, base: u64) {
        write(d, base + R_CR, 0);
        write(d, base + R_CR, CR_ADVREGEN);
        write(d, base + R_CR, CR_ADVREGEN | CR_ADCAL);
        write(d, base + R_CR, CR_ADVREGEN | CR_ADEN);
    }

    /// `SQR1` for a sequence of the given channels (up to four).
    fn sqr1(channels: &[u32]) -> u32 {
        let mut value = channels.len() as u32 - 1;
        for (n, channel) in channels.iter().enumerate() {
            value |= channel << (SQ_STRIDE * (n as u32 + 1));
        }
        value
    }

    /// One single conversion of `channel`, polled the way a driver does.
    fn convert(d: &Adc123, base: u64, channel: u32) -> u32 {
        write(d, base + R_SQR1, sqr1(&[channel]));
        write(d, base + R_CR, CR_ADVREGEN | CR_ADSTART);
        assert_ne!(read(d, base + R_ISR) & ISR_EOC, 0, "EOC");
        read(d, base + R_DR)
    }

    #[derive(Debug, Default)]
    struct Probe {
        high: AtomicBool,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.high.store(level.is_high(), Ordering::Relaxed);
        }
    }

    impl Probe {
        fn high(&self) -> bool {
            self.high.load(Ordering::Relaxed)
        }
    }

    fn watch(d: &Adc123) -> Vec<Arc<Probe>> {
        let ids = WireIdAllocator::new();
        PINS.iter()
            .map(|pin| {
                let id = ids.alloc();
                let probe = Arc::new(Probe::default());
                let wire = Wire::builder()
                    .source(id)
                    .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                    .build_shared();
                Device::connect(d, pin, WireSource::new(wire, id)).expect("an ADC output");
                probe
            })
            .collect()
    }

    // -----------------------------------------------------------------------
    // The register face
    // -----------------------------------------------------------------------

    #[test]
    fn reset_values_are_the_manuals_on_all_three_adcs() {
        let d = adc();
        for base in [0, ADC2, ADC3] {
            assert_eq!(read(&d, base + R_CR), 0x2000_0000, "deep power-down");
            assert_eq!(read(&d, base + R_CFGR), 0x8000_0000, "JQDIS");
            assert_eq!(read(&d, base + R_TR1), 0x0fff_0000);
            assert_eq!(read(&d, base + R_TR2), 0x00ff_0000);
            assert_eq!(read(&d, base + R_TR3), 0x00ff_0000);
            for offset in [
                R_ISR, R_IER, R_CFGR2, R_SMPR1, R_SMPR2, R_SQR1, R_SQR2, R_SQR3, R_SQR4, R_DR,
                R_JSQR, R_OFR1, R_OFR4, R_JDR1, R_JDR4, R_AWD2CR, R_AWD3CR, R_DIFSEL, R_CALFACT,
            ] {
                assert_eq!(read(&d, base + offset), 0, "{offset:#x}");
            }
        }
        for offset in [CSR, CCR, CDR] {
            assert_eq!(read(&d, offset), 0);
        }
    }

    #[test]
    fn the_holes_between_registers_are_refused() {
        let d = adc();
        let mut buf = [0u8; 4];
        for offset in [
            0x1c, 0x2c, 0x44, 0x48, 0x50, 0x70, 0x90, 0xa8, 0xb8, 0x304, 0x310,
        ] {
            assert!(
                d.regs.read(offset, &mut buf, MemAttrs::DEFAULT).is_err(),
                "{offset:#x}"
            );
            assert!(
                d.regs.write(offset, &buf, MemAttrs::DEFAULT).is_err(),
                "{offset:#x}"
            );
        }
        assert!(d.regs.read(0x400, &mut buf, MemAttrs::DEFAULT).is_err());
    }

    #[test]
    fn configuration_registers_read_back_as_written() {
        let d = adc();
        for (n, offset) in [
            R_CFGR, R_CFGR2, R_SMPR1, R_SMPR2, R_TR1, R_TR2, R_TR3, R_SQR1, R_SQR2, R_SQR3, R_SQR4,
            R_JSQR, R_OFR1, R_OFR2, R_OFR3, R_OFR4, R_AWD2CR, R_AWD3CR, R_DIFSEL,
        ]
        .into_iter()
        .enumerate()
        {
            let value = 0x1234_5600 | n as u32;
            write(&d, ADC2 + offset, value);
            assert_eq!(read(&d, ADC2 + offset), value, "{offset:#x}");
            assert_ne!(read(&d, offset), value, "ADC1's is its own");
        }
        write(&d, CCR, 0x01c0_0000);
        assert_eq!(read(&d, CCR), 0x01c0_0000);
        // The data registers and the common status are read-only.
        for offset in [R_DR, R_JDR1, CSR, CDR] {
            write(&d, offset, 0xffff_ffff);
            assert_eq!(read(&d, offset), 0, "{offset:#x}");
        }
        write(&d, R_CALFACT, 0xffff_ffff);
        assert_eq!(read(&d, R_CALFACT), 0x007f_007f, "two seven-bit factors");
    }

    #[test]
    fn byte_and_halfword_accesses_are_refused() {
        let c = adc().regs.constraints();
        for width in [Width::U8, Width::U16] {
            for offset in [R_ISR, R_CR, R_DR, CCR] {
                assert!(c.check(offset, width, MemAttrs::DEFAULT).is_err());
            }
        }
        assert!(c.check(R_CR, Width::U32, MemAttrs::DEFAULT).is_ok());
    }

    // -----------------------------------------------------------------------
    // Enable and calibration
    // -----------------------------------------------------------------------

    #[test]
    fn the_enable_sequence_finishes_at_each_write() {
        let d = adc();
        // Out of deep power-down, then the regulator: both stored.
        write(&d, R_CR, 0);
        assert_eq!(read(&d, R_CR), 0);
        write(&d, R_CR, CR_ADVREGEN);
        assert_eq!(read(&d, R_CR), CR_ADVREGEN);
        // The calibration is over by the driver's first poll of `ADCAL`.
        write(&d, R_CR, CR_ADVREGEN | CR_ADCAL);
        assert_eq!(read(&d, R_CR), CR_ADVREGEN, "ADCAL reads back clear");
        assert_eq!(read(&d, R_CALFACT), 0x20, "the single-ended factor");
        // And the ADC is ready by its first poll of `ADRDY`.
        assert_eq!(read(&d, R_ISR), 0);
        write(&d, R_CR, CR_ADVREGEN | CR_ADEN);
        assert_eq!(read(&d, R_CR), CR_ADVREGEN | CR_ADEN);
        assert_eq!(read(&d, R_ISR), ISR_ADRDY);
        // `ADDIS` switches it off and reads back clear; `ADRDY` is the
        // guest's to clear.
        write(&d, R_CR, CR_ADVREGEN | CR_ADDIS);
        assert_eq!(read(&d, R_CR), CR_ADVREGEN);
        write(&d, R_ISR, ISR_ADRDY);
        assert_eq!(read(&d, R_ISR), 0);
    }

    #[test]
    fn a_differential_calibration_fills_the_other_factor() {
        let d = adc();
        write(&d, R_CALFACT, 0x0011_0055);
        write(&d, R_CR, CR_ADVREGEN | CR_ADCALDIF | CR_ADCAL);
        assert_eq!(read(&d, R_CALFACT), 0x0020_0055, "CALFACT_D only");
        assert_eq!(read(&d, R_CR), CR_ADVREGEN | CR_ADCALDIF);
        write(&d, R_CR, CR_ADVREGEN | CR_ADCAL);
        assert_eq!(read(&d, R_CALFACT), 0x0020_0020, "then CALFACT_S");
    }

    #[test]
    fn a_disabled_adc_ignores_adstart_and_the_injected_commands_do_nothing() {
        let d = adc();
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        assert_eq!(read(&d, R_CR), CR_ADVREGEN);
        assert_eq!(read(&d, R_ISR), 0, "no conversion");
        enable(&d, 0);
        // `JADSTART` and `JADSTP`, bits 3 and 5.
        write(&d, R_CR, CR_ADVREGEN | (1 << 3) | (1 << 5));
        assert_eq!(read(&d, R_CR), CR_ADVREGEN | CR_ADEN);
        assert_eq!(read(&d, R_ISR), ISR_ADRDY);
        assert_eq!(read(&d, R_JDR1), 0);
    }

    // -----------------------------------------------------------------------
    // Conversions
    // -----------------------------------------------------------------------

    #[test]
    fn a_single_conversion_sets_eoc_and_eos_and_reading_dr_clears_eoc() {
        let d = adc();
        enable(&d, 0);
        write(&d, R_SQR1, sqr1(&[14]));
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        assert_eq!(
            read(&d, R_ISR),
            ISR_ADRDY | ISR_EOSMP | ISR_EOC | ISR_EOS,
            "done at the write"
        );
        assert_eq!(
            read(&d, R_CR),
            CR_ADVREGEN | CR_ADEN,
            "ADSTART cleared itself at the end of the sequence"
        );
        // 1950 mV against 3000 mV, twelve bits.
        assert_eq!(read(&d, R_DR), 2662);
        assert_eq!(read(&d, R_ISR), ISR_ADRDY | ISR_EOSMP | ISR_EOS);
        assert_eq!(read(&d, R_DR), 2662, "the result stays in DR");
        // The flags are write-one-to-clear, and a zero clears nothing.
        write(&d, R_ISR, 0);
        assert_eq!(read(&d, R_ISR), ISR_ADRDY | ISR_EOSMP | ISR_EOS);
        write(&d, R_ISR, ISR_EOSMP | ISR_EOS);
        assert_eq!(read(&d, R_ISR), ISR_ADRDY);
    }

    #[test]
    fn a_channel_reads_its_millivolts_against_vdda() {
        let d = adc();
        enable(&d, 0);
        enable(&d, ADC2);
        enable(&d, ADC3);
        assert_eq!(convert(&d, 0, 14), 2662);
        assert_eq!(convert(&d, ADC2, 14), 2662, "ADC2 has a list of its own");
        assert_eq!(convert(&d, ADC3, 6), 410, "300 mV");
        assert_eq!(convert(&d, 0, 3), 0, "a listed channel at 0 mV");

        // The same pin on a 3.3 V supply reads lower, and a level above the
        // supply saturates.
        let d = Adc123::build(Config {
            vdda_mv: 3300,
            channels: [vec![0, 1950, 5000], Vec::new(), Vec::new()],
            ..Config::default()
        });
        enable(&d, 0);
        assert_eq!(convert(&d, 0, 1), 2420);
        assert_eq!(convert(&d, 0, 2), 4095);
    }

    #[test]
    fn a_channel_no_list_covers_reads_mid_scale_or_default_mv() {
        let d = adc();
        enable(&d, 0);
        enable(&d, ADC3);
        assert_eq!(convert(&d, 0, 15), 0x800, "past the end of adc1-mv");
        assert_eq!(convert(&d, ADC3, 31), 0x800);

        let d = Adc123::build(Config {
            default_mv: Some(750),
            ..Config::default()
        });
        enable(&d, ADC2);
        assert_eq!(convert(&d, ADC2, 9), 1024, "a quarter of 3000 mV");
    }

    #[test]
    fn adc1_channel_0_is_vrefint_while_vrefen_is_set() {
        let d = adc();
        enable(&d, 0);
        enable(&d, ADC2);
        assert_eq!(convert(&d, 0, 0), 0, "the buffer is off");
        write(&d, CCR, CCR_VREFEN);
        // 1.212 V at 3.0 V: the calibration word `st.devinfo` places.
        assert_eq!(convert(&d, 0, 0), 0x676);
        // ADC2's channel 0 is an ordinary one.
        assert_eq!(convert(&d, ADC2, 0), 0);

        // On another supply the reference reads what lets firmware compute
        // that supply back: 3000 mV × 0x676 / 1504 = 3299 mV.
        let d = Adc123::build(Config {
            vdda_mv: 3300,
            ..Config::default()
        });
        enable(&d, 0);
        write(&d, CCR, CCR_VREFEN);
        assert_eq!(convert(&d, 0, 0), 1504);
    }

    /// A block whose ADC1 and ADC3 have a sensor level on channel 17 and a
    /// battery on channel 18, and whose ADC2 has DAC levels in the same places.
    fn with_sensors() -> Adc123 {
        let mut levels = alloc::vec![0u32; 19];
        levels[17] = 750; // the sensor's VTS
        levels[18] = 3000; // the battery itself, before the bridge
        let mut dac = alloc::vec![0u32; 19];
        dac[17] = 1500;
        dac[18] = 2250;
        let d = Adc123::build(Config {
            channels: [levels.clone(), dac, levels],
            ..Config::default()
        });
        enable(&d, 0);
        enable(&d, ADC2);
        enable(&d, ADC3);
        d
    }

    #[test]
    fn the_temperature_sensor_is_connected_only_while_ch17sel_is_set() {
        let d = with_sensors();
        assert_eq!(convert(&d, 0, 17), 0, "the switch is open");
        assert_eq!(convert(&d, ADC3, 17), 0);
        // The other two enables do not close this one.
        write(&d, CCR, CCR_VREFEN | CCR_CH18SEL);
        assert_eq!(convert(&d, 0, 17), 0);
        write(&d, CCR, CCR_CH17SEL);
        assert_eq!(convert(&d, 0, 17), 1024, "750 mV at 3000");
        assert_eq!(convert(&d, ADC3, 17), 1024);
        write(&d, CCR, 0);
        assert_eq!(convert(&d, 0, 17), 0, "and open again");
    }

    #[test]
    fn vbat_is_connected_only_while_ch18sel_is_set_and_through_a_divide_by_three() {
        let d = with_sensors();
        assert_eq!(convert(&d, 0, 18), 0, "the bridge is off");
        assert_eq!(convert(&d, ADC3, 18), 0);
        write(&d, CCR, CCR_VREFEN | CCR_CH17SEL);
        assert_eq!(convert(&d, 0, 18), 0);
        write(&d, CCR, CCR_CH18SEL);
        // 3000 mV of battery is 1000 mV at the converter: a third of scale.
        assert_eq!(convert(&d, 0, 18), 1365);
        assert_eq!(convert(&d, ADC3, 18), 1365);
        write(&d, CCR, 0);
        assert_eq!(convert(&d, ADC3, 18), 0);

        // A battery above VDDA is what the bridge is for: 3.6 V on a 3.0 V
        // supply still converts, as 1.2 V.
        let mut levels = alloc::vec![0u32; 19];
        levels[18] = 3600;
        let d = Adc123::build(Config {
            channels: [levels, Vec::new(), Vec::new()],
            ..Config::default()
        });
        enable(&d, 0);
        write(&d, CCR, CCR_CH18SEL);
        assert_eq!(convert(&d, 0, 18), 1638);
    }

    #[test]
    fn adc2_channels_17_and_18_ignore_the_sensor_enables() {
        // They are DAC1's internal outputs, not the sensor and the battery.
        let d = with_sensors();
        assert_eq!(convert(&d, ADC2, 17), 2048);
        assert_eq!(convert(&d, ADC2, 18), 3071);
        write(&d, CCR, CCR_CH17SEL | CCR_CH18SEL);
        assert_eq!(convert(&d, ADC2, 17), 2048);
        assert_eq!(convert(&d, ADC2, 18), 3071, "and no bridge");
    }

    #[test]
    fn the_oversampler_sums_shifts_and_truncates() {
        let d = adc();
        enable(&d, 0);
        let rovse = |ovsr: u32, ovss: u32| {
            CFGR2_ROVSE | (ovsr << CFGR2_OVSR_SHIFT) | (ovss << CFGR2_OVSS_SHIFT)
        };
        // Sixteen conversions shifted back by four: the same twelve bits.
        write(&d, R_CFGR2, rovse(3, 4));
        assert_eq!(convert(&d, 0, 14), 2662);
        // Sixteen conversions unshifted: sixteen bits of result.
        write(&d, R_CFGR2, rovse(3, 0));
        assert_eq!(convert(&d, 0, 14), 2662 * 16);
        // 256 conversions unshifted overflow `DR` and are cut, not clamped.
        write(&d, R_CFGR2, rovse(7, 0));
        assert_eq!(convert(&d, 0, 14), (2662 * 256) & 0xffff);
        // With `ROVSE` clear the ratio and shift mean nothing.
        write(&d, R_CFGR2, rovse(7, 3) & !CFGR2_ROVSE);
        assert_eq!(convert(&d, 0, 14), 2662);
    }

    /// `CFGR` with `RES` = `res` and `ALIGN` as given.
    fn cfgr(res: u32, left: bool) -> u32 {
        CFGR_RESET | (res << CFGR_RES_SHIFT) | if left { CFGR_ALIGN } else { 0 }
    }

    #[test]
    fn resolution_and_alignment_follow_figures_96_and_98() {
        // 1.95 V of 3.0 V is 0xA66 at twelve bits.
        let d = adc();
        enable(&d, 0);
        for (res, right, left) in [
            (0, 0x0a66, 0xa660),
            (1, 0x0299, 0xa640),
            (2, 0x00a6, 0xa600),
            // Six bits left-align on the byte (Figure 98).
            (3, 0x0029, 0x00a4),
        ] {
            write(&d, R_CFGR, cfgr(res, false));
            assert_eq!(convert(&d, 0, 14), right, "RES {res}, right");
            write(&d, R_CFGR, cfgr(res, true));
            assert_eq!(convert(&d, 0, 14), left, "RES {res}, left");
        }
        // The oversampler sums the reduced values and ignores `ALIGN`
        // (§18.4.30): four ten-bit 0x299s, unshifted.
        write(&d, R_CFGR, cfgr(1, true));
        write(&d, R_CFGR2, CFGR2_ROVSE | (1 << CFGR2_OVSR_SHIFT));
        assert_eq!(convert(&d, 0, 14), 0x299 * 4);
    }

    #[test]
    fn an_offset_is_subtracted_signed_and_placed_as_figures_97_and_99_draw() {
        let d = adc();
        enable(&d, 0);
        let ofr = |channel: u32, offset: u32| OFR_EN | (channel << OFR_CH_SHIFT) | offset;
        // An offset for another channel, or one not enabled, does nothing.
        write(&d, R_OFR1, ofr(5, 0x100));
        write(&d, R_OFR2, (14 << OFR_CH_SHIFT) | 0x100);
        assert_eq!(convert(&d, 0, 14), 0x0a66);
        // The lowest enabled `OFRy` for the channel wins (§18.7.17).
        write(&d, R_OFR3, ofr(14, 0x100));
        write(&d, R_OFR4, ofr(14, 0x200));
        assert_eq!(convert(&d, 0, 14), 0x0966);
        // Past zero the result is negative, sign-extended to sixteen bits.
        write(&d, R_OFR3, ofr(14, 0xb00));
        assert_eq!(convert(&d, 0, 14), 0xff66, "-0x9A, right-aligned");
        write(&d, R_CFGR, cfgr(0, true));
        assert_eq!(convert(&d, 0, 14), 0xfb30, "-0x9A, the sign in bit 15");
        // Eight bits: (0xA60 - 0x100) >> 4.
        write(&d, R_OFR3, ofr(14, 0x100));
        write(&d, R_CFGR, cfgr(2, false));
        assert_eq!(convert(&d, 0, 14), 0x0096);
        write(&d, R_CFGR, cfgr(2, true));
        assert_eq!(convert(&d, 0, 14), 0x4b00);
        // Six bits: (0xA40 - 0xB00) >> 6 is -3.
        write(&d, R_OFR3, ofr(14, 0xb00));
        write(&d, R_CFGR, cfgr(3, false));
        assert_eq!(convert(&d, 0, 14), 0xfffd);
        write(&d, R_CFGR, cfgr(3, true));
        assert_eq!(convert(&d, 0, 14), 0xfffa);
        // The oversampler ignores offsets (§18.4.26): one 0x29, doubled.
        write(&d, R_CFGR2, CFGR2_ROVSE);
        assert_eq!(convert(&d, 0, 14), 0x29 * 2);
    }

    #[test]
    fn writing_deeppwd_clears_advregen() {
        let d = adc();
        write(&d, R_CR, CR_ADVREGEN);
        assert_eq!(read(&d, R_CR), CR_ADVREGEN);
        // RM0351 §18.4.6: back into deep power-down, regulator off.
        write(&d, R_CR, CR_DEEPPWD | CR_ADVREGEN);
        assert_eq!(read(&d, R_CR), CR_DEEPPWD);
        write(&d, R_CR, CR_ADVREGEN);
        assert_eq!(read(&d, R_CR), CR_ADVREGEN, "and out of it again");
    }

    #[test]
    fn a_sequence_delivers_one_conversion_per_dr_read_and_eos_with_the_last() {
        let d = Adc123::build(Config {
            channels: [
                vec![0, 100, 200, 300, 400, 500, 600],
                Vec::new(),
                Vec::new(),
            ],
            ..Config::default()
        });
        enable(&d, 0);
        // Six conversions: SQ1–SQ4 in SQR1, SQ5 and SQ6 in SQR2.
        write(&d, R_SQR1, (sqr1(&[6, 5, 4, 3]) & !SQR1_L_MASK) | 5);
        write(&d, R_SQR2, 2 | (1 << SQ_STRIDE));
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        let code = |mv: u32| d.config().code(mv);
        for (n, mv) in [600, 500, 400, 300, 200, 100].into_iter().enumerate() {
            let isr = read(&d, R_ISR);
            assert_ne!(isr & ISR_EOC, 0, "conversion {n}");
            assert_eq!(isr & ISR_EOS != 0, n == 5, "EOS with the last only");
            assert_eq!(
                read(&d, R_CR) & CR_ADSTART != 0,
                n != 5,
                "ADSTART until then"
            );
            assert_eq!(read(&d, R_DR), code(mv), "conversion {n}");
        }
        assert_eq!(read(&d, R_ISR) & ISR_EOC, 0, "and nothing after it");
    }

    #[test]
    fn the_sequencer_fields_reach_sq16() {
        let mut adc = Adc::reset();
        adc.sqr = [
            sqr1(&[1, 2, 3, 4]) | 15,
            5 | (6 << 6) | (7 << 12) | (8 << 18) | (9 << 24),
            10 | (11 << 6) | (12 << 12) | (13 << 18) | (14 << 24),
            15 | (16 << 6),
        ];
        assert_eq!(adc.last_rank(), 15);
        for rank in 0..16 {
            assert_eq!(adc.channel(rank), rank + 1, "SQ{}", rank + 1);
        }
    }

    #[test]
    fn continuous_mode_converts_again_on_each_dr_read_until_adstp() {
        let d = adc();
        enable(&d, 0);
        write(&d, R_CFGR, CFGR_CONT);
        write(&d, R_SQR1, sqr1(&[14, 3]));
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        for _ in 0..3 {
            assert_ne!(read(&d, R_ISR) & ISR_EOC, 0);
            assert_eq!(read(&d, R_DR), 2662, "channel 14");
            assert_ne!(read(&d, R_ISR) & (ISR_EOC | ISR_EOS), 0);
            assert_eq!(read(&d, R_DR), 0, "channel 3, and around again");
            assert_ne!(read(&d, R_CR) & CR_ADSTART, 0, "still running");
        }
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTP);
        assert_eq!(
            read(&d, R_CR),
            CR_ADVREGEN | CR_ADEN,
            "both read back clear"
        );
        write(&d, R_ISR, ISR_EOC | ISR_EOS);
        read(&d, R_DR);
        assert_eq!(read(&d, R_ISR) & ISR_EOC, 0, "stopped: no new conversion");
    }

    #[test]
    fn adstart_during_a_sequence_does_not_restart_it() {
        let d = adc();
        enable(&d, 0);
        write(&d, R_SQR1, sqr1(&[14, 3]));
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        assert_eq!(read(&d, R_DR), 2662);
        assert_eq!(read(&d, R_DR), 0, "the second rank, not the first again");
    }

    // -----------------------------------------------------------------------
    // The common status and the interrupts
    // -----------------------------------------------------------------------

    #[test]
    fn csr_mirrors_adc1_and_adc2() {
        let d = adc();
        enable(&d, 0);
        assert_eq!(read(&d, CSR), ISR_ADRDY);
        enable(&d, ADC2);
        write(&d, ADC2 + R_SQR1, sqr1(&[14]));
        write(&d, ADC2 + R_CR, CR_ADVREGEN | CR_ADSTART);
        assert_eq!(
            read(&d, CSR),
            ISR_ADRDY | ((ISR_ADRDY | ISR_EOSMP | ISR_EOC | ISR_EOS) << 16)
        );
        // ADC3 is not in it.
        let before = read(&d, CSR);
        enable(&d, ADC3);
        assert_eq!(read(&d, CSR), before);
    }

    #[test]
    fn each_adc_has_an_interrupt_that_follows_isr_and_ier() {
        let d = adc();
        let probes = watch(&d);
        enable(&d, 0);
        enable(&d, ADC3);
        assert!(!probes[0].high(), "ADRDY is set but not enabled");
        write(&d, R_IER, ISR_EOC);
        write(&d, ADC3 + R_IER, 0xffff_ffff);
        assert_eq!(read(&d, ADC3 + R_IER), 0x7ff, "eleven enables");
        assert!(probes[2].high(), "ADC3's ADRDY, now enabled");
        assert!(!probes[0].high() && !probes[1].high());

        write(&d, R_SQR1, sqr1(&[14]));
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        assert!(probes[0].high(), "end of conversion");
        assert_eq!(d.irq_level(0), Level::High);
        read(&d, R_DR);
        assert!(!probes[0].high(), "taking the result drops it");

        write(&d, ADC3 + R_ISR, ISR_ADRDY);
        assert!(!probes[2].high());
        assert_eq!(d.irq_level(1), Level::Low);
    }

    #[test]
    fn the_outputs_are_three_and_the_gate_adds_two_inputs() {
        let d = adc();
        let id = WireId::new(9);
        let dummy = || WireSource::new(Wire::builder().source(id).build_shared(), id);
        assert!(Device::connect(&d, "irq", dummy()).is_err());
        for pin in PINS {
            assert_eq!(schema().port_named(pin).map(|p| p.dir), Some(PortDir::Out));
            assert!(Device::sink(&d, pin, &[id]).is_none(), "an output");
        }
        for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
            assert!(schema().port_named(pin).is_some());
            assert!(Device::sink(&d, pin, &[id]).is_some());
        }
    }

    // -----------------------------------------------------------------------
    // `MemAttrs::debug`
    // -----------------------------------------------------------------------

    #[test]
    fn a_debug_read_of_dr_neither_clears_eoc_nor_advances_the_sequence() {
        let d = adc();
        enable(&d, 0);
        write(&d, R_SQR1, sqr1(&[14, 3]));
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        let before = *d.regs.state.lock();
        for _ in 0..10 {
            assert_eq!(peek(&d, R_DR), 2662);
            assert_ne!(peek(&d, R_ISR) & ISR_EOC, 0);
        }
        assert_eq!(
            *d.regs.state.lock(),
            before,
            "a memory window moved nothing"
        );
        // The guest then gets the result the debugger was looking at, and
        // the next rank after it.
        assert_eq!(read(&d, R_DR), 2662);
        assert_eq!(read(&d, R_DR), 0);
    }

    #[test]
    fn a_debug_write_is_refused() {
        let d = adc();
        enable(&d, 0);
        let start = (CR_ADVREGEN | CR_ADSTART).to_le_bytes();
        assert!(d.regs.write(R_CR, &start, MemAttrs::DEBUG).is_err());
        assert!(d.regs.write(R_ISR, &[0xff; 4], MemAttrs::DEBUG).is_err());
        assert_eq!(read(&d, R_ISR), ISR_ADRDY, "nothing started or cleared");
    }

    // -----------------------------------------------------------------------
    // The clock gate and reset
    // -----------------------------------------------------------------------

    #[test]
    fn a_gated_block_reads_zero_converts_nothing_and_drops_writes() {
        let d = adc();
        enable(&d, 0);
        write(&d, R_SQR1, sqr1(&[14]));
        write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
        let before = *d.regs.state.lock();
        let id = WireId::new(1);
        let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("`enable`");
        assert_eq!(read(&d, R_CR), 0);
        assert_eq!(read(&d, R_DR), 0);
        write(&d, R_ISR, ISR_MASK);
        write(&d, ADC2 + R_CR, CR_ADEN);
        assert_eq!(*d.regs.state.lock(), before, "nothing reached the block");
        pin.sink.set_level(id, 0, Level::High);
        assert_ne!(read(&d, R_ISR) & ISR_EOC, 0, "the result was kept");
        assert_eq!(read(&d, R_DR), 2662);
    }

    #[test]
    fn the_reset_pin_and_device_reset_restore_the_reset_values() {
        let d = adc();
        let probes = watch(&d);
        enable(&d, 0);
        write(&d, R_IER, ISR_ADRDY);
        write(&d, CCR, CCR_VREFEN);
        assert!(probes[0].high());
        let id = WireId::new(2);
        let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("`reset`");
        pin.sink.set_level(id, 0, Level::High);
        pin.sink.set_level(id, 0, Level::Low);
        assert_eq!(*d.regs.state.lock(), State::reset());
        assert!(!probes[0].high());

        enable(&d, ADC3);
        write(&d, ADC3 + R_SQR1, sqr1(&[6]));
        Device::reset(&d, ResetKind::Cold);
        assert_eq!(*d.regs.state.lock(), State::reset());
        // What is on the pins is not the block's to reset.
        enable(&d, ADC3);
        assert_eq!(convert(&d, ADC3, 6), 410);
    }

    // -----------------------------------------------------------------------
    // Snapshots and properties
    // -----------------------------------------------------------------------

    fn snapshot(d: &Adc123) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("adc", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("adc", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(d, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    }

    fn restore(d: &Adc123, bytes: &[u8]) -> Result<()> {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("adc", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(d, &mut chunk.reader())
    }

    #[test]
    fn a_snapshot_round_trips_to_an_identical_state() {
        let saved = adc();
        enable(&saved, 0);
        enable(&saved, ADC3);
        write(&saved, CCR, CCR_VREFEN | 0x0001_0000);
        write(&saved, R_IER, ISR_EOC);
        write(&saved, R_CFGR, CFGR_CONT);
        write(&saved, R_CFGR2, CFGR2_ROVSE | (1 << CFGR2_OVSR_SHIFT));
        write(&saved, R_SQR1, sqr1(&[14, 0, 3]));
        write(&saved, R_SQR3, 0x0123_4567);
        write(&saved, R_CR, CR_ADVREGEN | CR_ADSTART);
        read(&saved, R_DR);
        for (n, offset) in [
            R_SMPR1, R_SMPR2, R_TR1, R_TR2, R_TR3, R_JSQR, R_OFR1, R_OFR2, R_OFR3, R_OFR4,
            R_AWD2CR, R_AWD3CR, R_DIFSEL,
        ]
        .into_iter()
        .enumerate()
        {
            write(&saved, ADC2 + offset, 0xa5a5_0000 | n as u32);
        }
        write(&saved, ADC3 + R_CALFACT, 0x0012_0034);
        let bytes = snapshot(&saved);

        let restored = adc();
        let probes = watch(&restored);
        restore(&restored, &bytes).unwrap();
        let before = *saved.regs.state.lock();
        let after = *restored.regs.state.lock();
        assert_eq!(after, before);
        assert_eq!(after.adc[0].rank, 1, "mid-sequence");
        assert!(probes[0].high(), "the pending EOC survives and is driven");
        assert_eq!(snapshot(&restored), bytes, "the state hash");
        // And the sequence goes on from where it was: rank 2, then around.
        assert_eq!(read(&restored, R_DR), read(&saved, R_DR));
        assert_eq!(read(&restored, R_DR), read(&saved, R_DR));
        assert_eq!(snapshot(&restored), snapshot(&saved));
    }

    #[test]
    fn a_snapshot_no_write_could_produce_is_refused() {
        let d = adc();
        let mut shape = MachineShape::new();
        shape.add_device("adc", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("adc", CLASS_NAME, STATE_VERSION).unwrap();
            // `ISR` with a flag the register does not have.
            chunk.write_u32(1 << 11).unwrap();
            for _ in 1..(3 * 25 + 1) {
                chunk.write_u32(0).unwrap();
            }
        }
        let bytes = w.to_vec().unwrap();
        assert!(restore(&d, &bytes).is_err());
        assert_eq!(*d.regs.state.lock(), State::reset(), "and left untouched");
    }

    #[test]
    fn the_adcs_property_leaves_the_upper_files_out() {
        let d = Adc123::new(&Props::new().with("adcs", 1u64)).unwrap();
        let mut buf = [0u8; 4];
        assert_eq!(read(&d, R_CR), CR_RESET);
        for base in [ADC2, ADC3] {
            assert!(
                d.regs
                    .read(base + R_CR, &mut buf, MemAttrs::DEFAULT)
                    .is_err()
            );
            assert!(d.regs.write(base + R_CR, &buf, MemAttrs::DEFAULT).is_err());
        }
        enable(&d, 0);
        assert_eq!(read(&d, CSR), ISR_ADRDY, "the common block is still there");
    }

    #[test]
    fn the_class_takes_its_levels_from_properties() {
        let list = |mv: &[u64]| Value::List(mv.iter().map(|v| Value::Uint(*v)).collect());
        let d = Adc123::new(
            &Props::new()
                .with("vdda-mv", 3300u64)
                .with("vrefint-mv", 1200u64)
                .with("default-mv", 100u64)
                .with("adc1-mv", list(&[0, 1650]))
                .with("adc3-mv", list(&[3300])),
        )
        .unwrap();
        assert_eq!(
            *d.config(),
            Config {
                adcs: 3,
                vdda_mv: 3300,
                vrefint_mv: 1200,
                default_mv: Some(100),
                channels: [vec![0, 1650], Vec::new(), vec![3300]],
            }
        );
        enable(&d, 0);
        enable(&d, ADC3);
        assert_eq!(convert(&d, 0, 1), 0x800);
        assert_eq!(convert(&d, ADC3, 0), 4095);
        assert_eq!(convert(&d, ADC3, 1), 124, "default-mv");

        assert_eq!(
            *Adc123::new(&Props::new()).unwrap().config(),
            Config::default()
        );
        assert!(Adc123::new(&Props::new().with("clock", 80_000_000u64)).is_ok());
    }

    #[test]
    fn properties_out_of_range_are_refused() {
        let list = |mv: &[u64]| Value::List(mv.iter().map(|v| Value::Uint(*v)).collect());
        for props in [
            Props::new().with("adcs", 0u64),
            Props::new().with("adcs", 4u64),
            Props::new().with("vdda-mv", 0u64),
            Props::new().with("vdda-mv", 1_000_000u64),
            Props::new().with("default-mv", 1_000_000u64),
            Props::new().with("adc1-mv", list(&[1_000_000])),
            Props::new().with("adc1-mv", list(&[0; 33])),
            Props::new().with("adc1-mv", 5u64),
            Props::new().with("adc1-mv", Value::List(vec![Value::Bool(true)])),
            Props::new().with("adcs", 2u64).with("adc3-mv", list(&[1])),
            Props::new().with("channels", 19u64),
        ] {
            assert!(Adc123::new(&props).is_err(), "{props:?}");
        }
    }
}
